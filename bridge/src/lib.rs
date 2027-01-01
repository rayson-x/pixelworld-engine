//! The world inside Godot. Two nodes and nothing else: `World` owns the Rust world and steps it; a `Thing`
//! is one body of that world, placed by a scene and moved by the world. Everything a scene or a view may
//! ask is a method, property or signal here; WORLD.md says which are for what.

use std::collections::{HashMap, HashSet};
use std::time::Instant;

use godot::classes::image::Format;
use godot::classes::{INode3D, Image, ImageTexture, Node, Node3D};
use godot::prelude::*;
use world::ground::Layer;
use world::sky::{Climate, Pin};
use world::stuff::Phase;
use world::things::{Cast, Shape, Spec, ThingId};
use world::turf::RIDES;
use world::view::{PICTURES, SEAMS};
use world::Quantity;

mod carve;
mod frame;
mod numbers;
mod skin;
mod sound;
mod voice;
mod trace;
mod veil;
mod witness;
mod work;
mod turn;

struct Pixelworld;

#[gdextension]
unsafe impl ExtensionLibrary for Pixelworld {}

/// Things that have entered the tree and that no world has taken in yet wait in this group.
const WAITING: &str = "pixelworld_waiting";
/// The Things under a node in this group are the parts of one loose thing: they join each other and nothing
/// else, and move as one until their joints give.
const ASSEMBLY: &str = "assembly";

// ───────────────────────────────────────────────────────────────── Thing

#[derive(GodotClass)]
#[class(base=Node3D)]
pub struct Thing {
    departure: Option<Departure>,
    base: Base<Node3D>,
    /// Name of a row in content/stuff.toml.
    #[export]
    stuff: StringName,
    /// "box", "ball", "rod" (a cylinder along its own y) or "hull", the convex block wrapped round `hull`.
    #[export]
    shape: StringName,
    /// box: full size along x y z. ball: x is the diameter. rod: x is the diameter, y the length.
    #[export]
    size: Vector3,
    /// The points a "hull" is wrapped round, about the middle of the box that holds them.
    #[export]
    hull: PackedVector3Array,
    /// What is left of the width of a box or a rod at its top, along x and along z: (1, 0) a ridge along x,
    /// (0, 0) a point.
    #[export]
    top: Vector2,
    /// Metres its walls are thick when it is hollow. 0: solid.
    #[export]
    wall: f32,
    /// Joined at the start to whatever it touches.
    #[export]
    held: bool,
    /// Cubic metres of liquid it can carry.
    #[export]
    vessel: f32,
    /// How wet it starts, or how full if it is a vessel, 0..1.
    #[export]
    water: f32,
    /// A hint for the eye only; rules never read it.
    #[export]
    look: StringName,

    #[var]
    rigidity: f32,
    #[var]
    temp: f32,
    #[var]
    wet: f32,
    #[var]
    burning: f32,
    #[var]
    left: f32,
    #[var]
    charred: f32,
    #[var]
    charge: f32,
    /// Permanent magnetism, signed winding, flowing charge and the resulting pole.
    #[var(no_set)]
    magnet: f32,
    #[var(no_set)]
    turns: f32,
    #[var(no_set)]
    current: f32,
    #[var(no_set)]
    pole: f32,
    #[var]
    fill: f32,
    /// False while something still holds it in place; true once it has come loose and moves.
    /// (Not called `free`: every Godot object already has a method of that name.)
    #[var]
    loose: bool,
    /// Metres per second.
    #[var]
    vel: Vector3,
    /// Share of a join’s strength in use, including the internal joins of loose assemblies.
    #[var]
    strain: f32,
    /// Kilonewtons it carries, or the largest force through a join of a loose part.
    #[var]
    load: f32,
    /// Kilograms it weighs now, with the water soaked into it and the water it holds.
    #[var]
    mass: f32,
    /// Its number in the world, or -1 while no world has taken it in.
    #[var]
    id: i64,
    /// Share of its strength it still has, 1 → 0: fire eats it away long before `strain` shows it.
    #[var]
    sound: f32,
    /// The point of it, in its own frame, that flames reach hardest. Once it burns, where it caught.
    #[var]
    hot: Vector3,
}

#[godot_api]
impl INode3D for Thing {
    fn init(base: Base<Node3D>) -> Self {
        Thing {
            departure: None,
            base,
            stuff: StringName::from("wood"),
            shape: StringName::from("box"),
            size: Vector3::ONE,
            hull: PackedVector3Array::new(),
            top: Vector2::ONE,
            wall: 0.0,
            held: true,
            vessel: 0.0,
            water: 0.0,
            look: StringName::default(),
            rigidity: 0.,
            temp: 20.0,
            wet: 0.0,
            burning: 0.0,
            left: 1.0,
            charred: 0.0,
            charge: 0.0,
            magnet: 0.0,
            turns: 0.0,
            current: 0.0,
            pole: 0.0,
            fill: 0.0,
            loose: false,
            vel: Vector3::ZERO,
            strain: 0.0,
            load: 0.0,
            mass: 0.0,
            id: -1,
            sound: 1.0,
            hot: Vector3::ZERO,
        }
    }

    fn on_notification(&mut self, what: godot::classes::notify::Node3DNotification) {
        if matches!(what, godot::classes::notify::Node3DNotification::PREDELETE) {
            if let Some(d) = &self.departure { d.announce(); }
        }
    }

    fn ready(&mut self) {
        if self.id < 0 {
            self.base_mut().add_to_group(WAITING);
        }
    }
}

#[godot_api]
impl Thing {}

impl Thing {
    fn body(&self) -> Shape {
        let s = self.size;
        match self.shape.to_string().as_str() {
            "ball" => Shape::Ball { r: s.x * 0.5 },
            "rod" => Shape::Rod { r: s.x * 0.5, half: s.y * 0.5 },
            _ => Shape::Box { half: [s.x * 0.5, s.y * 0.5, s.z * 0.5] },
        }
    }

    fn cast(&self) -> Cast {
        let points = if self.shape == StringName::from("hull") { self.hull.as_slice() } else { &[] };
        Cast { top: [self.top.x, self.top.y], wall: self.wall.max(0.), hull: points.iter().map(|p| p.to_array().into()).collect() }
    }
}

// ───────────────────────────────────────────────────────────────── World

/// Ticks in which the gusts of all the ground the camera sees are shown once. They are tens of metres long and go by slowly.
const GUSTS: usize = 4;
/// Ticks in which all else is shown once: what nobody sees may be a little late.
const LATE: usize = 16;

struct Picture {
    image: Gd<Image>,
    texture: Gd<ImageTexture>,
    /// The step of motion each square of it shows.
    shown: Vec<u64>,
}

/// What the world cost since it was last asked, by part: the step of rules and motion, the pictures,
/// the Thing nodes, the events. The last two include whatever listens to their signals.
#[derive(Default)]
struct Cost {
    frames: u32,
    /// Milliseconds in all, by part.
    sum: [f64; Cost::PARTS.len()],
    /// The slowest frame, by part.
    worst: [f64; Cost::PARTS.len()],
    /// The most expensive world step need not have the most expensive frame.
    max_step: f64,
}

impl Cost {
    /// The first four are a frame's whole cost; the rest say where its `step` went.
    const PARTS: &'static [&'static str] = &[
        "step", "pictures", "things", "events", "step_moving", "step_breaking", "step_ground", "step_air",
        "step_things", "step_weighing", "step_charge", "step_terrain", "step_spray", "step_magnets", "step_phase",
    ];

    fn add(&mut self, frame: [f64; Cost::PARTS.len()]) {
        self.frames += 1;
        self.max_step = self.max_step.max(frame[0]);
        for (total, value) in self.sum.iter_mut().zip(frame) {
            *total += value;
        }
        if frame[..4].iter().sum::<f64>() > self.worst[..4].iter().sum::<f64>() {
            self.worst = frame;
        }
    }
}

#[derive(GodotClass)]
#[class(base=Node3D)]
pub struct World {
    base: Base<Node3D>,
    /// Cells along x and z. Set before anything else is called.
    #[export]
    cells: Vector2i,
    /// Metres along one side of a cell.
    #[export]
    cell_size: f32,
    #[export]
    seed: i64,
    /// False pauses the world.
    #[export]
    running: bool,
    #[export]
    time_scale: f32,
    /// How many stones lie about in the open from the start: 1 as many as the land has, 0 none.
    #[export]
    strewn: f32,

    sim: Option<world::World>,
    begun: bool,
    seen_tick: u64,
    painted: u64,
    /// Which cuts in the ground the pictures of them show.
    seamed: u32,
    /// Which prints in the snow the picture of them has.
    printed: u64,
    /// `World::turfs()` when "ride" was painted.
    ridden: u32,
    pictures: HashMap<&'static str, Picture>,
    /// What `wind_key` said when "wind" was last painted.
    blew: [f32; 5],
    /// Land a hand holds was on its way when the pictures were last painted.
    lifting: bool,
    /// Of each square of the ground how low and how high it lies, and whether the camera sees it. Empty: of all.
    spans: Vec<[f32; 2]>,
    sight: Vec<bool>,
    nodes: HashMap<ThingId, Gd<Thing>>,
    departures: Departures,
    unwatched: bool,
    names: Vec<StringName>,
    /// The number the world knows each `assembly` node by.
    assemblies: HashMap<InstanceId, u32>,
    cost: Cost,
    frame: frame::Frame,
    numbers: numbers::Numbers,
    ears: sound::Ears,
    /// Not fetched yet: the numbers of the two that met.
    impacts: Vec<(i64, i64, world::Impact)>,
    /// Milliseconds the last frame packet took to make.
    #[var(no_set)]
    frame_ms: f64,
    measured_step: Option<i64>,
    trace: Option<trace::Trace>,
    /// True while a session is played again: only what the session did changes the world, and whoever does it takes this
    /// away for as long as it takes.
    #[var]
    hush: bool,
    /// What `running` and `time_scale` were when last written down.
    paced: (bool, f32),
    /// Milliseconds the thread truly worked in the last step.
    worked: f64,
    /// Steps done when the world last went to the other thread.
    last_step: u64,
    motion_thread: Option<turn::Turn>,
    finished_turn: Option<turn::Finished>,
    wait_ms: f64,
}

/// What a cut came to, for the scripts.
fn told(c: world::Cut) -> VarDictionary {
    let mut d = VarDictionary::new();
    d.set("split", c.split as i64);
    d.set("snapped", c.snapped as i64);
    d.set("area", c.area);
    d.set("depth", c.depth);
    d.set("spent", c.spent);
    d.set("left", c.left);
    d.set("seam", c.seam);
    d.set("crag", c.crag);
    d.set("water", c.water);
    d.set("mown", c.mown);
    d
}

#[godot_api]
impl INode3D for World {
    fn init(base: Base<Node3D>) -> Self {
        world::bodies::crew(carve::keen);
        World {
            base,
            cells: Vector2i::new(128, 128),
            cell_size: 0.5,
            seed: 1,
            strewn: 1.,
            running: true,
            time_scale: 1.0,
            sim: None,
            begun: false,
            seen_tick: 0,
            painted: 0,
            seamed: 0,
            printed: 0,
            ridden: 0,
            pictures: HashMap::new(),
            blew: [f32::NAN; 5],
            lifting: false,
            spans: Vec::new(),
            sight: Vec::new(),
            nodes: HashMap::new(),
            departures: Default::default(),
            unwatched: false,
            names: Vec::new(),
            assemblies: HashMap::new(),
            cost: Cost::default(),
            frame: Default::default(),
            numbers: Default::default(),
            ears: Default::default(),
            impacts: Vec::new(),
            frame_ms: 0.0,
            measured_step: None,
            trace: None,
            hush: false,
            paced: (true, 1.),
            worked: 0.,
            last_step: 0,
            motion_thread: None,
            finished_turn: None,
            wait_ms: 0.,
        }
    }

    fn physics_process(&mut self, delta: f64) {
        if !self.begun {
            self.begin();
        }
        self.finish_motion();
        let pace = (self.running, self.time_scale);
        if pace != self.paced && !self.hush {
            self.paced = pace;
            if self.trace.is_some() { self.note("pace", &[pace.0.to_variant(), pace.1.to_variant()]); }
        }
        self.take_in_waiting();
        let ms = |since: Instant| since.elapsed().as_secs_f64() * 1000.0;
        let mut frame = [0.0; Cost::PARTS.len()];
        let done = self.finished_turn.take();
        let before = done.as_ref().map(|d| d.before).unwrap_or_else(|| self.sim().spent);
        let at = Instant::now();
        if self.running && done.is_none() {
            let dt = delta as f32 * self.time_scale;
            let start = self.measured_step.map(|_| work::instructions());
            let ran = world::trace::worked();
            self.sim().step(dt);
            self.worked = world::trace::worked() - ran;
            if let Some(start) = start {
                self.measured_step = Some((work::instructions() - start).max(0));
            }
        }
        frame[0] = if let Some(done) = done {
            self.measured_step = done.work;
            self.worked = done.worked;
            done.millis
        } else {
            self.wait_ms = 0.;
            ms(at)
        };
        let spent = self.sim().spent;
        let split = [
            spent.moving - before.moving,
            spent.breaking - before.breaking,
            spent.ground - before.ground,
            spent.air - before.air,
            spent.things - before.things,
            spent.weighing - before.weighing,
            spent.charge - before.charge,
            spent.terrain - before.terrain,
            spent.spray - before.spray,
            spent.magnets - before.magnets,
            spent.phase - before.phase,
        ];
        for (slot, seconds) in frame[4..].iter_mut().zip(split) {
            *slot = seconds * 1000.0;
        }
        let tick = self.sim().ticks();
        let ticked = tick != self.seen_tick;
        let at = Instant::now();
        if ticked {
            self.seen_tick = tick;
        }
        if !self.pictures.is_empty() && self.painted != self.sim.as_ref().unwrap().motion_steps() {
            self.refresh_pictures(None);
        }
        frame[1] = ms(at);
        // What a step of motion did (a thud, a snap, a shatter) is told in the frame it shows in.
        let at = Instant::now();
        self.tell_events();
        self.listen();
        frame[3] = ms(at);
        let at = Instant::now();
        self.step_frame(ticked, false);
        frame[2] = ms(at);
        self.cost.add(frame);
        if self.trace.as_ref().is_some_and(|t| t.level >= world::trace::Level::Slow) { self.trace_step(&frame); }
    }
}

/// A quantity by its name.
fn held(name: &StringName) -> Option<Quantity> {
    let q = match name.to_string().as_str() {
        "motion" => Quantity::Motion,
        "heat" => Quantity::Heat,
        "water" => Quantity::Water,
        "charge" => Quantity::Charge,
        other => {
            godot_error!("World: no quantity named {other}; use motion, heat, water or charge");
            return None;
        }
    };
    Some(q)
}

/// A call that changes the world: written down while a session is, and not heeded while one is played again.
macro_rules! noted {
    ($me:ident, $name:literal, $none:expr, $($arg:expr),*) => {
        if ($me.trace.is_some() || $me.hush) && !$me.note($name, &[$($arg.to_variant()),*]) { return $none; }
    };
}

#[godot_api]
impl World {
    /// Something happened at one moment. `what`: ignite burnout quench snap shatter thud splash strike
    /// boil freeze melt.
    #[signal]
    fn happened(what: StringName, at: Vector3, size: f32, stuff: StringName);

    /// A thing came to be while the world ran: a piece of something broken. Its number, see `thing`.
    #[signal]
    fn born(id: i64);

    /// The thing with this number is no more.
    #[signal]
    fn gone(id: i64);

    // ── building a scene ──

    /// Height of every cell in metres, row by row (index = z * cells.x + x).
    #[func]
    fn set_height(&mut self, heights: PackedFloat32Array) {
        noted!(self, "set_height", (), heights);
        let sim = self.sim();
        let n = sim.ground.height.len().min(heights.len());
        sim.ground.height[..n].copy_from_slice(&heights.as_slice()[..n]);
    }

    /// Lay a stuff on one layer ("soil", "cover", "pool") wherever `amounts` is above zero.
    /// cover: 0..1 of how thick it can grow. pool: depth in metres. soil: any value above zero.
    #[func]
    fn lay(&mut self, layer: StringName, stuff: StringName, amounts: PackedFloat32Array) {
        noted!(self, "lay", (), layer, stuff, amounts);
        let Some(layer) = layer_of(&layer) else {
            godot_error!("World.lay: no layer named {layer}; use soil, cover or pool");
            return;
        };
        let sim = self.sim();
        let id = sim.table.id(&stuff.to_string());
        if id == world::stuff::NONE {
            godot_error!("World.lay: no stuff named {stuff} in content/stuff.toml");
            return;
        }
        let n = sim.ground.height.len().min(amounts.len());
        for (i, amount) in amounts.as_slice()[..n].iter().enumerate() {
            if *amount > 0.0 {
                sim.lay(layer, id, i, *amount);
            }
        }
    }

    /// Lay a stuff on one layer over a disc: centre (x, z) and radius in metres.
    #[func]
    fn lay_disc(&mut self, layer: StringName, stuff: StringName, center: Vector2, radius: f32, amount: f32) {
        noted!(self, "lay_disc", (), layer, stuff, center, radius, amount);
        let Some(layer) = layer_of(&layer) else {
            godot_error!("World.lay_disc: no layer named {layer}; use soil, cover or pool");
            return;
        };
        let sim = self.sim();
        let id = sim.table.id(&stuff.to_string());
        if id == world::stuff::NONE {
            godot_error!("World.lay_disc: no stuff named {stuff} in content/stuff.toml");
            return;
        }
        let (w, h, cell) = (sim.ground.w, sim.ground.h, sim.ground.cell);
        for z in 0..h {
            for x in 0..w {
                let (cx, cz) = ((x as f32 + 0.5) * cell, (z as f32 + 0.5) * cell);
                if world::math::hypot(cx - center.x, cz - center.y) <= radius {
                    sim.lay(layer, id, z * w + x, amount);
                }
            }
        }
    }

    /// How wet every cell starts, 0..1: its soil and what grows on it.
    #[func]
    fn set_wet(&mut self, amounts: PackedFloat32Array) {
        noted!(self, "set_wet", (), amounts);
        let sim = self.sim();
        let n = sim.ground.height.len().min(amounts.len());
        for (i, wet) in amounts.as_slice()[..n].iter().enumerate() {
            sim.set_wet(i, *wet);
        }
    }

    /// Under so many metres of its own soil the ground is of `stuff`, wherever `skins` is above zero. Before the world begins.
    #[func]
    fn lay_under(&mut self, stuff: StringName, skins: PackedFloat32Array) {
        noted!(self, "lay_under", (), stuff, skins);
        let sim = self.sim();
        let id = sim.table.id(&stuff.to_string());
        for (i, &skin) in skins.as_slice().iter().enumerate().take(sim.ground.height.len()) {
            if skin > 0. && id != world::stuff::NONE { sim.ground.lay_under(id, i, skin); }
        }
    }

    /// Ground water comes up at (x, z), this many litres every second.
    #[func]
    fn spring(&mut self, at: Vector2, litres_per_second: f32) {
        noted!(self, "spring", (), at, litres_per_second);
        self.sim().spring(at.x, at.y, litres_per_second);
    }

    /// Take in every Thing under this node and join what touches. Runs by itself on the first physics
    /// frame if nobody called it.
    #[func]
    fn begin(&mut self) {
        if self.begun {
            return;
        }
        self.begun = true;
        // There has to be a world before anything can come into it.
        self.sim();
        self.take_in_waiting();
        self.strew();
        self.sim().begin();
    }

    /// Write this session down there from here on (`trace.rs`), and how much of it: `play`, or `play,breaking:all`
    /// (`world::trace::ask`). What went wrong, if it did.
    #[func]
    fn trace_to(&mut self, path: GString, words: GString) -> GString {
        self.trace = None;
        let level = match world::trace::ask(&words.to_string()) { Ok(level) => level, Err(why) => return (&why).into() };
        if level == world::trace::Level::Off { return GString::new(); }
        match trace::Trace::open(&path.to_string(), level) {
            Ok(trace) => self.trace = Some(trace),
            Err(why) => return (&why.to_string()).into(),
        }
        if level >= world::trace::Level::Slow { self.benchmark_work(); }
        GString::new()
    }

    /// How much is being written down: a place in off, error, slow, play, debug, all.
    #[func]
    fn trace_level(&self) -> i64 { self.trace.as_ref().map_or(0, |t| t.level as i64) }

    /// The numbers of the last frame of physics, in the order they are written.
    #[func]
    fn trace_now(&self) -> PackedFloat32Array { self.trace.as_ref().map(|t| t.now.as_slice().into()).unwrap_or_default() }

    /// Things put into the scene belong to the world from here, not from the next step.
    #[func]
    fn take_in(&mut self) {
        self.begin();
        self.sim();
        self.take_in_waiting();
    }

    /// One picture, for the session: numbers whose order is the caller's.
    #[func]
    fn trace_frame(&mut self, row: PackedFloat32Array) {
        let step = self.shown_step();
        if let Some(trace) = self.trace.as_mut().filter(|t| t.level >= world::trace::Level::Slow) {
            use std::fmt::Write;
            if row.as_slice().first().is_some_and(|ms| *ms > trace::SLOW) { trace.slow(); }
            let mut line = String::with_capacity(row.len() * 8);
            for x in row.as_slice() { let _ = write!(line, "{} ", (f64::from(*x) * 1000.).round() / 1000.); }
            trace.line('f', step, format_args!("{line}"));
        }
    }

    /// Words, for the session.
    #[func]
    fn trace_say(&mut self, words: GString) {
        let step = self.shown_step();
        if let Some(trace) = &mut self.trace { trace.line('t', step, format_args!("{}", words.to_string().replace('\n', " "))); }
    }

    /// Steps of motion done so far.
    #[func]
    fn steps(&mut self) -> i64 { self.sim().motion_steps() as i64 }

    // ── the hand ──

    /// Put heat (kilojoules), water (litres) or charge into everything within `radius` of `at`.
    #[func]
    fn give(&mut self, quantity: StringName, at: Vector3, radius: f32, amount: f32) {
        noted!(self, "give", (), quantity, at, radius, amount);
        let q = match quantity.to_string().as_str() {
            "heat" => Quantity::Heat,
            "water" => Quantity::Water,
            "charge" => Quantity::Charge,
            other => {
                godot_error!("World.give: no quantity named {other}; use heat, water or charge");
                return;
            }
        };
        self.ears.gives(q, amount, at);
        self.sim().give(q, [at.x, at.y, at.z], radius, amount);
    }

    /// The open hand: take a share (0..1) of `motion` or `heat` (kilojoules) or `charge` out of everything within `radius`
    /// of `at`, `most` of it at most. Returns what the hand got. Ask again every physics frame while it is held out.
    #[func]
    fn take(&mut self, quantity: StringName, at: Vector3, radius: f32, share: f32, most: f32) -> f32 {
        noted!(self, "take", 0., quantity, at, radius, share, most);
        let Some(q) = held(&quantity) else { return 0. };
        let got = self.sim().take(q, at.to_array(), radius, share, most);
        self.ears.gives(q, -got, at);
        got
    }

    /// The other way: give so much to one thing, or with null to what is within `radius` of `at`. Motion goes `way`.
    /// Returns what went in. The rest is still in the hand.
    #[func]
    fn give_to(&mut self, quantity: StringName, thing: Variant, at: Vector3, radius: f32, amount: f32, way: Vector3) -> f32 {
        noted!(self, "give_to", 0., quantity, thing, at, radius, amount, way);
        let Some(q) = held(&quantity) else { return 0. };
        let who = self.own_id(&thing);
        self.ears.gives(q, amount, at);
        self.sim().give_to(q, who, at.to_array(), radius, amount, way.to_array())
    }

    /// Things within `radius` of a point, by number, the nearest first.
    #[func]
    fn near(&mut self, at: Vector3, radius: f32) -> PackedInt64Array {
        let p = at.to_array();
        let mut all: Vec<(f32, ThingId)> = self.sim().things.iter().filter(|th| !th.spent)
            .map(|th| (Vector3::from_array(th.nearest(p)).distance_to(at), th.id)).filter(|n| n.0 <= radius).collect();
        all.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        all.into_iter().map(|n| self.numbers.of(n.1)).collect()
    }

    /// Every field at work now, as numbers: twelve for each. Its number, where it is (3) and how far it reaches; the way it
    /// pushes (3), metres per second squared; how it pushes outward from its middle; what it makes of speed, 1/s; how fast
    /// it fades outward; and what it is: 0 pushes all, 1 only iron, 2 turns what moves its way, 3 sends it back.
    #[func]
    fn fields(&mut self) -> PackedFloat32Array {
        let mut out = PackedFloat32Array::new();
        for (id, f) in self.sim().fields_now() {
            let (push, what) = match f.turn {
                Some(way) if way != [0.; 3] => (way, 2.),
                Some(way) => (way, 3.),
                None => (f.acceleration, if f.magnetic { 1. } else { 0. }),
            };
            for v in [id as f32, f.at[0], f.at[1], f.at[2], f.radius, push[0], push[1], push[2], f.radial, f.velocity, f.falloff, what] {
                out.push(v);
            }
        }
        out
    }

    /// Give an amount at each centre, in order, with a shared spatial query.
    #[func]
    fn give_batch(&mut self, quantity: StringName, points: PackedVector3Array, radius: f32, amount: f32) {
        noted!(self, "give_batch", (), quantity, points, radius, amount);
        let q = match quantity.to_string().as_str() {
            "heat" => Quantity::Heat,
            "water" => Quantity::Water,
            "charge" => Quantity::Charge,
            other => { godot_error!("World.give_batch: no quantity named {other}"); return; }
        };
        for group in points.as_slice().chunks(4096) {
            let at = group.iter().map(|p| p.to_array()).collect::<Vec<_>>();
            self.sim().give_batch(q, &at, radius, amount);
        }
    }

    /// Give iron a permanent pole, from -1 to 1. Zero takes it away.
    #[func]
    fn magnetize(&mut self, thing: Variant, strength: f32) -> bool {
        noted!(self, "magnetize", false, thing, strength);
        self.own_id(&thing).is_some_and(|id| self.sim().magnetize(id, strength))
    }

    /// Signed turns around an iron or copper body. Zero unwinds it.
    #[func]
    fn wind_coil(&mut self, thing: Variant, turns: f32) -> bool {
        noted!(self, "wind_coil", false, thing, turns);
        self.own_id(&thing).is_some_and(|id| self.sim().wind_coil(id, turns))
    }

    /// The region's climate. NAN restores the mild default for that key.
    #[func]
    fn climate_set(&mut self, key: StringName, value: f32) {
        noted!(self, "climate_set", (), key, value);
        let key = match key.to_string().as_str() {
            "temp" => Climate::Temp,
            "rain" => Climate::Rain,
            "storm" => Climate::Storm,
            "gust" => Climate::Gust,
            "interval" => Climate::Interval,
            other => {
                godot_error!("World.climate_set: no key named {other}");
                return;
            }
        };
        self.sim().climate_set(key, value.is_finite().then_some(value));
    }

    /// Pin part of the sky: "hour", "cloud", "rain", "storm", "wind_x", "wind_z", "temp". NAN hands it back.
    #[func]
    fn sky_set(&mut self, key: StringName, value: f32) {
        noted!(self, "sky_set", (), key, value);
        let pin = match key.to_string().as_str() {
            "hour" => Pin::Hour,
            "cloud" => Pin::Cloud,
            "rain" => Pin::Rain,
            "storm" => Pin::Storm,
            "wind_x" => Pin::WindX,
            "wind_z" => Pin::WindZ,
            "temp" => Pin::Temp,
            other => {
                godot_error!("World.sky_set: no key named {other}");
                return;
            }
        };
        self.sim().sky.pin(pin, if value.is_nan() { None } else { Some(value) });
    }

    #[func]
    fn hinge(&mut self, a: Variant, b: Variant, at: Vector3, axis: Vector3) -> u32 {
        noted!(self, "hinge", 0, a, b, at, axis);
        let (Some(a), Some(b)) = (self.own_id(&a), self.own_id(&b)) else { return 0 };
        self.sim().hinge(a, b, at.to_array(), axis.to_array())
    }

    #[func]
    fn unhook(&mut self, id: u32) -> bool {
        noted!(self, "unhook", false, id);
        self.sim().unhook(id)
    }

    #[func]
    fn joints(&mut self) -> i64 {
        self.sim().joints() as i64
    }

    #[func]
    fn spin(&mut self, thing: Variant) -> Vector3 {
        self.own_id(&thing).map_or(Vector3::ZERO, |id| Vector3::from_array(self.sim().spin(id)))
    }

    #[func]
    fn rope(&mut self, a: Variant, b: Variant, from: Vector3, to: Vector3, length: f32, radius: f32, stuff: StringName) -> PackedInt64Array {
        noted!(self, "rope", PackedInt64Array::new(), a, b, from, to, length, radius, stuff);
        let (Some(a), Some(b)) = (self.own_id(&a), self.own_id(&b)) else { return PackedInt64Array::new() };
        let sim = self.sim();
        let stuff = sim.table.id(&stuff.to_string());
        let ids = sim.rope(a, b, from.to_array(), to.to_array(), length, radius, stuff);
        let mut out = PackedInt64Array::new();
        for id in ids {
            self.numbers.came(id, id);
            out.push(self.numbers.of(id));
        }
        out
    }

    // ── 弯 ──

    /// Take hold of a thing at a place. If it stands and is long, thin and of one grain, as a tree is, it bends from now on
    /// where it is pulled. Returns the number to `pull` at, or -1: it stands firm.
    #[func]
    fn take_hold(&mut self, thing: Variant, at: Vector3) -> i64 {
        noted!(self, "take_hold", -1, thing, at);
        let Some(id) = self.own_id(&thing).and_then(|id| self.sim().take_hold(id, at.to_array())) else { return -1 };
        self.numbers.of(id)
    }

    /// Tie two things together with a rope `slack` times as long as they are apart. `slips`: round the second it is a loop that
    /// comes off when the thing runs ahead of it. Returns the rope's lengths.
    #[func]
    #[allow(clippy::too_many_arguments)]
    fn tie_up(&mut self, a: Variant, from: Vector3, b: Variant, to: Vector3, slack: f32, radius: f32, stuff: StringName, slips: bool) -> PackedInt64Array {
        noted!(self, "tie_up", PackedInt64Array::new(), a, from, b, to, slack, radius, stuff, slips);
        let (Some(a), Some(b)) = (self.own_id(&a), self.own_id(&b)) else { return PackedInt64Array::new() };
        let sim = self.sim();
        let stuff = sim.table.id(&stuff.to_string());
        let ids = sim.tie_up([(a, from.to_array()), (b, to.to_array())], slack, radius, stuff, slips);
        ids.iter().for_each(|&id| self.numbers.came(id, id));
        ids.iter().map(|&id| self.numbers.of(id)).collect()
    }

    /// Set the velocity of one loose part. The hand supplies the work.
    #[func]
    fn launch(&mut self, thing: Variant, velocity: Vector3) -> bool {
        noted!(self, "launch", false, thing, velocity);
        let Some(id) = self.own_id(&thing) else { return false };
        if let Some((kg, at)) = self.sim().things.get(id).map(|th| (th.mass(), th.pos)) { self.ears.sent(kg, velocity.length(), Vector3::from_array(at)); }
        self.sim().launch(id, velocity.to_array())
    }

    #[func]
    fn drain_impacts(&mut self) -> Array<VarDictionary> {
        let mut out = Array::new();
        self.note_impacts();
        for (id, target, h) in std::mem::take(&mut self.impacts) {
            let mut d = VarDictionary::new();
            d.set("id", id);
            d.set("target", target);
            d.set("at", Vector3::from_array(h.at));
            d.set("through", h.through);
            d.set("snapped", h.snapped as i64);
            d.set("area", h.area);
            d.set("before", h.before);
            d.set("after", h.after);
            d.set("work", h.work);
            d.set("impulse", h.impulse);
            d.set("kg", h.plug);
            d.set("split", h.split as i64);
            if let Some(c) = h.hole {
                d.set("entry", c.entry);
                d.set("exit", c.exit);
                d.set("depth", c.depth);
                d.set("section", c.area);
                d.set("fracture", c.work);
                d.set("empty", c.emptied as i64);
                d.set("units", c.units as i64);
            }
            out.push(&d);
        }
        out
    }

    #[func]
    fn stiffen(&mut self, thing: Variant, factor: f32) -> bool {
        noted!(self, "stiffen", false, thing, factor);
        self.own_id(&thing).is_some_and(|id| self.sim().stiffen(id, factor))
    }

    #[func]
    fn cut(&mut self, at: Vector3, normal: Vector3, radius: f32, kj: f32) -> VarDictionary {
        noted!(self, "cut", told(world::Cut::default()), at, normal, radius, kj);
        self.ears.call(voice::Call::Blade, radius, at);
        told(self.sim().cut([at.x, at.y, at.z], [normal.x, normal.y, normal.z], radius, kj))
    }

    /// A cut that goes through ground, water and grass as well. What it parts keeps its place for a beat and
    /// then goes where its own weight takes it.
    #[func]
    fn slash(&mut self, at: Vector3, normal: Vector3, radius: f32, kj: f32) -> VarDictionary {
        noted!(self, "slash", told(world::Cut::default()), at, normal, radius, kj);
        self.ears.call(voice::Call::Blade, radius, at);
        told(self.sim().slash([at.x, at.y, at.z], [normal.x, normal.y, normal.z], radius, kj))
    }

    /// Cut a ball of space along so many planes, one stroke after the other within so many seconds, each with so many
    /// kilojoules. A beat after the last all of it lets go. A plane: the way it faces (x, y, z), and how far off the
    /// middle it lies. The number of the rift.
    #[func]
    fn rift(&mut self, at: Vector3, radius: f32, planes: PackedVector4Array, seconds: f32, kj: f32) -> u32 {
        noted!(self, "rift", 0, at, radius, planes, seconds, kj);
        let planes: Vec<_> = planes.as_slice().iter().map(|p| ([p.x, p.y, p.z], p.w)).collect();
        self.sim().rift(at.to_array(), radius, &planes, seconds, kj)
    }

    /// The same, and it lets go so many seconds after the last of them. Within that beat it all hangs as it was; then every
    /// plane sends its two sides apart at so many metres a second, and what lies on a slope of it down that.
    #[func]
    fn rive(&mut self, at: Vector3, radius: f32, planes: PackedVector4Array, seconds: f32, kj: f32, beat: f32, apart: f32) -> u32 {
        noted!(self, "rive", 0, at, radius, planes, seconds, kj, beat, apart);
        let planes: Vec<_> = planes.as_slice().iter().map(|p| ([p.x, p.y, p.z], p.w)).collect();
        self.sim().rive(at.to_array(), radius, &planes, seconds, kj, beat, apart)
    }

    /// The rifts there are, each with what it has done so far as `slash` tells it: `strokes`, the planes in the order they
    /// are cut (the way it faces, and how far from the origin); `ages`, the seconds since each was cut, less than nothing for
    /// one yet to come; `left`: the seconds until all of it lets go, less than nothing after that, INF as long as it is cut.
    #[func]
    fn rifts(&mut self) -> Array<VarDictionary> {
        let sim = self.sim();
        let now = sim.motion_steps() as f32;
        let since = |step: u64| if step == u64::MAX { f32::NEG_INFINITY } else { (now - step as f32) * world::bodies::STEP };
        sim.rifts().iter().map(|r| {
            let mut d = told(r.done);
            let strokes: PackedVector4Array = r.slices.iter().map(|s| Vector4::new(s.n.x, s.n.y, s.n.z, s.n.dot(s.at))).collect();
            let ages: PackedFloat32Array = r.slices.iter().map(|s| since(s.when)).collect();
            d.set("id", r.id as i64);
            d.set("at", Vector3::new(r.at.x, r.at.y, r.at.z));
            d.set("radius", r.radius);
            d.set("strokes", &strokes);
            d.set("ages", &ages);
            d.set("left", -since(r.due));
            d
        }).collect()
    }

    /// Move a depth of one cell to another. Return the dry kilograms that moved.
    #[func]
    fn shift_soil(&mut self, from: Vector3, to: Vector3, depth: f32) -> f32 {
        noted!(self, "shift_soil", 0., from, to, depth);
        self.sim().shift_soil([from.x, from.y, from.z], [to.x, to.y, to.z], depth)
    }

    // ── hollow ground ──

    /// The hand takes a ball of ground out: a hollow is left, or a pit where nothing is over it. Returns the cubic metres.
    #[func]
    fn bore(&mut self, at: Vector3, radius: f32) -> f32 {
        noted!(self, "bore", 0., at, radius);
        let much = self.sim().bore(at.to_array(), radius);
        self.ears.digs(much, at);
        much
    }

    /// What the hand has dug and still holds: `stuff` it has most of, and the cubic metres of all of it (`much`).
    #[func]
    fn in_hand(&mut self) -> VarDictionary {
        let sim = self.sim();
        let (stuff, much) = sim.in_hand();
        let mut d = VarDictionary::new();
        d.set("stuff", &StringName::from(sim.table.get(stuff).name.as_str()));
        d.set("much", much);
        d
    }

    /// It lets go of so many cubic metres of that over a place. Returns how many it had.
    #[func]
    fn unload(&mut self, at: Vector3, much: f32) -> f32 {
        noted!(self, "unload", 0., at, much);
        let much = self.sim().unload(at.to_array(), much);
        self.ears.digs(much, at);
        much
    }

    /// The hand lifts the land in a circle as one, with all that stands on it, to hang so many metres over its bed. It
    /// has one at a time.
    #[func]
    fn raise(&mut self, at: Vector3, radius: f32, high: f32) -> bool {
        noted!(self, "raise", false, at, radius, high);
        let does = self.sim().raise(at.to_array(), radius, high);
        if does { self.ears.opens(radius, 0., at); }
        does
    }

    /// It is to hang so high from now on.
    #[func]
    fn raise_to(&mut self, high: f32) {
        noted!(self, "raise_to", (), high);
        self.sim().raise_to(high);
    }

    /// The hand lets go of the land it holds, and sends it down so many metres a second.
    #[func]
    fn drop_isle(&mut self, hard: f32) {
        noted!(self, "drop_isle", (), hard);
        self.sim().drop_isle(hard);
    }

    /// The land the hand holds: `at` the middle of its bed, `radius`, `up` metres over that, `goal` where it is meant to
    /// hang, `off` how far it is from where its underside is drawn. Empty: none.
    #[func]
    fn isle(&mut self) -> VarDictionary {
        let mut d = VarDictionary::new();
        if let Some((at, radius, up, goal, off)) = self.sim().isle() {
            d.set("at", Vector3::from_array(at));
            d.set("radius", radius);
            d.set("up", up);
            d.set("goal", goal);
            d.set("off", off);
        }
        d
    }

    /// Metres from a place to the land the hand holds, seen from above: 0 over it, INF if it holds none.
    #[func]
    fn isle_rim(&mut self, at: Vector3) -> f32 {
        self.sim().isle_rim(at.x, at.z)
    }

    /// The skins of the hollows in the ground that have changed since `stamp`: for each patch its number (`patch`) and the
    /// arrays of a mesh, empty where there is nothing any more; the surfaces of the water in them (`water`); and the newest
    /// stamp. `flows` goes up when water has run in them.
    #[func]
    fn caves(&mut self, stamp: i64) -> VarDictionary {
        let g = &self.sim().ground;
        let (tiles, newest) = g.shells_since(stamp.max(0) as u64);
        let mut d = VarDictionary::new();
        let mut out: Array<VarDictionary> = Array::new();
        for tile in tiles {
            let mut one = VarDictionary::new();
            one.set("patch", tile as i64);
            if let Some(s) = g.shell_of(tile) {
                let points: PackedVector3Array = s.at.iter().map(|p| Vector3::new(p.x, p.y, p.z)).collect();
                let normals: PackedVector3Array = s.normal.iter().map(|p| Vector3::new(p.x, p.y, p.z)).collect();
                let looks: PackedVector2Array = s.look.iter().map(|l| Vector2::new(l[0], l[1])).collect();
                // Godot winds with the clock.
                let tris: PackedInt32Array = s.tris.iter().flat_map(|t| [t[0] as i32, t[2] as i32, t[1] as i32]).collect();
                one.set("points", &points);
                one.set("normals", &normals);
                one.set("looks", &looks);
                let deeps: PackedVector2Array = s.deep.iter().map(|&d| Vector2::new(d, 0.)).collect();
                one.set("deeps", &deeps);
                one.set("tris", &tris);
            }
            out.push(&one);
        }
        d.set("patches", &out);
        d.set("stamp", newest as i64);
        d.set("flows", g.cave_flows() as i64);
        d
    }

    /// The surface of the water in the hollows of a patch: quads, four points each.
    #[func]
    fn cave_water(&mut self, patch: i64) -> PackedVector3Array {
        self.sim().ground.caved_water(patch.max(0) as usize).into_iter().flatten().map(|p| Vector3::new(p.x, p.y, p.z)).collect()
    }

    #[func]
    fn earth_mass(&mut self, stuff: StringName) -> f64 {
        let sim = self.sim();
        sim.earth_mass(sim.table.id(&stuff.to_string()))
    }

    /// Follow the original things and their pieces, from here on.
    #[func]
    fn watch_landings(&mut self, ids: PackedInt64Array) {
        let selected = ids.as_slice().iter().filter_map(|&x| self.numbers.holds(x)).collect::<Vec<_>>();
        self.sim().watch_landings(&selected);
    }

    #[func]
    fn landings(&mut self) -> VarDictionary {
        let e = self.sim().landings();
        let mut d = VarDictionary::new();
        d.set("before", e.before);
        d.set("crushed", e.crushed);
        d.set("after", e.after);
        d.set("broken", e.broken);
        d.set("ground", e.ground);
        d.set("loose", e.loose);
        d.set("heat", e.heat);
        d.set("down", e.down);
        d.set("up", e.up);
        d
    }

    /// Count the joins themselves. A single impact can break many of
    /// them, and only a few of them make sounds.
    #[func]
    fn broken_holds(&mut self, overloads_only: bool) -> i64 {
        let holds = &self.sim().holds;
        if overloads_only { holds.overloads as i64 } else { holds.snapped as i64 }
    }

    #[func]
    fn pending_blast_hits(&mut self) -> i64 {
        self.sim().pending_blast_hits() as i64
    }

    #[func]
    fn blast_witness(&mut self) -> GString {
        witness::blasts(self.sim())
    }

    /// Zero adds a field. Pass the returned id to move it or change its strength.
    #[func]
    fn field(&mut self, id: u32, at: Vector3, radius: f32, acceleration: Vector3, radial: f32, velocity: f32, falloff: f32, magnetic: bool, seconds: f32) -> u32 {
        noted!(self, "field", 0, id, at, radius, acceleration, radial, velocity, falloff, magnetic, seconds);
        if id == 0 { self.ears.opens(radius, seconds, at); }
        self.sim().field(id, world::Field {
            at: [at.x, at.y, at.z], radius, acceleration: [acceleration.x, acceleration.y, acceleration.z],
            radial, velocity, falloff, magnetic, seconds, turn: None,
        })
    }

    /// A place where motion is turned, not pushed: everything that moves there goes `way`, as fast as it went.
    /// With no way, what comes in goes back the way it came. Numbered and removed like any other field.
    #[func]
    fn turn_field(&mut self, id: u32, at: Vector3, radius: f32, way: Vector3, seconds: f32) -> u32 {
        noted!(self, "turn_field", 0, id, at, radius, way, seconds);
        if id == 0 { self.ears.opens(radius, seconds, at); }
        self.sim().field(id, world::Field { at: at.to_array(), radius, seconds, turn: Some(way.to_array()), ..Default::default() })
    }

    #[func]
    fn clear_field(&mut self, id: u32) -> bool {
        noted!(self, "clear_field", false, id);
        self.sim().clear_field(id)
    }

    /// Let loose so many megajoules at a point, all at once: a wave runs out from there.
    #[func]
    fn blast(&mut self, at: Vector3, megajoules: f32) {
        noted!(self, "blast", (), at, megajoules);
        self.sim().blast(at.to_array(), megajoules * 1000.);
    }

    // ── 引雷 ──

    /// A stroke of lightning comes down on a place, out of a clear sky if need be: on what stands highest there. `amount` of
    /// charge: one of a storm's own carries 100 to 140.
    #[func]
    fn bolt(&mut self, at: Vector3, amount: f32) {
        noted!(self, "bolt", (), at, amount);
        self.sim().bolt(at.to_array(), amount);
    }

    /// A sudden push (newton-seconds) on every thing within `radius` of `at`. It is a knock like any other:
    /// hard enough, it shatters a thing or tears it loose. How many things it reached; 0: there is nothing there.
    #[func]
    fn push(&mut self, at: Vector3, radius: f32, impulse: Vector3) -> i64 {
        noted!(self, "push", 0, at, radius, impulse);
        self.ears.call(voice::Call::Shove, (0.001 * impulse.length()).powf(0.4).min(1.), at);
        self.sim().push([at.x, at.y, at.z], radius, [impulse.x, impulse.y, impulse.z]) as i64
    }

    /// The hand: hold on to a loose thing and pull it toward a point for this physics frame, with
    /// `strength` newtons at most; ask again every physics frame for as long as the hand holds on. What
    /// is too heavy is dragged or rolled, not lifted. False when something still holds the thing.
    #[func]
    fn pull(&mut self, thing: Variant, to: Vector3, strength: f32) -> bool {
        noted!(self, "pull", false, thing, to, strength);
        let has = self.own_id(&thing).is_some_and(|id| self.sim().pull(id, [to.x, to.y, to.z], strength));
        if has { self.ears.holds(to); }
        has
    }

    /// Kilograms of all that moves as one with a thing: a whole table for any part of it. A thing that
    /// still stands weighs for itself alone.
    #[func]
    fn heft(&mut self, thing: Variant) -> f32 {
        self.own_id(&thing).map_or(0.0, |id| self.sim().weight_with(id))
    }

    /// What a standing thing rests on or hangs from, in turn, down to the ground: the Thing nodes by the
    /// fewest joints, the last of them joined to the ground itself. Empty for what is joined to the ground
    /// itself and for what is loose. A thing without a node is given by its number.
    #[func]
    fn way_down(&mut self, thing: Variant) -> VarArray {
        let mut out = VarArray::new();
        let Some(id) = self.own_id(&thing) else { return out };
        let sim = self.sim();
        let way = sim.holds.way_down(&sim.things, id);
        for id in way {
            match self.nodes.get(&id) {
                Some(node) => out.push(&node.to_variant()),
                None => out.push(&self.numbers.of(id).to_variant()),
            }
        }
        out
    }

    /// What pressed on a thing (or on what moves as one with it) in the last physics frame: one
    /// dictionary each with `thing` (the Thing node, null for the ground), `id` (its number, -1 for the
    /// ground) and `impulse` (newton-seconds).
    #[func]
    fn touching(&mut self, thing: Variant) -> Array<VarDictionary> {
        let mut out = Array::new();
        let Some(id) = self.own_id(&thing) else { return out };
        let touches = self.sim().touching(id);
        for (other, impulse) in touches {
            let mut d = VarDictionary::new();
            match other.and_then(|o| self.nodes.get(&o)) {
                Some(node) => d.set("thing", node),
                None => d.set("thing", &Variant::nil()),
            }
            d.set("id", other.map_or(-1, |id| self.numbers.of(id)));
            d.set("impulse", impulse);
            out.push(&d);
        }
        out
    }

    /// What a ray first meets: {hit, at, id, thing}. `id` is the thing's number, -1 for the ground; it goes
    /// wherever a Thing goes and answers to `thing()`. `thing` is the Thing node, null for the ground and
    /// for a thing that has none.
    #[func]
    fn ray(&mut self, from: Vector3, dir: Vector3) -> VarDictionary {
        let mut d = VarDictionary::new();
        match self.sim().ray([from.x, from.y, from.z], [dir.x, dir.y, dir.z]) {
            Some((p, id)) => {
                d.set("hit", true);
                d.set("at", Vector3::new(p[0], p[1], p[2]));
                d.set("id", id.map_or(-1, |id| self.numbers.of(id)));
                match id.and_then(|id| self.nodes.get(&id)) {
                    Some(node) => d.set("thing", node),
                    None => d.set("thing", &Variant::nil()),
                }
            }
            None => d.set("hit", false),
        }
        d
    }

    /// How strongly all that glows shines on a point, as far as nothing stands between: kilojoules on a square metre in a
    /// second. `who` is the number of a thing that stands there itself, -1 for none.
    #[func]
    fn glare(&mut self, at: Vector3, who: i64) -> f32 {
        let who = self.numbers.holds(who);
        self.sim().glare([at.x, at.y, at.z], who)
    }

    // ── 身体 ──

    /// Somebody of that kind (`content/folk.toml`) stands there, facing `yaw` (0: -z). The number of the body, 0: no such kind.
    #[func]
    fn folk(&mut self, kind: StringName, at: Vector3, yaw: f32) -> i64 {
        noted!(self, "folk", 0, kind, at, yaw);
        let who = self.sim().folk(&kind.to_string(), at.to_array(), yaw);
        self.folk_dress(who, None);
        who as i64
    }

    /// Nothing but the world knows it: the lengths it is drawn with are taken off it, or put on again. What burns on it is drawn all the same.
    #[func]
    fn folk_bare(&mut self, who: i64, bare: bool) {
        noted!(self, "folk_bare", (), who, bare);
        self.folk_dress(who as u32, Some(bare));
    }

    fn folk_dress(&mut self, who: u32, bare: Option<bool>) {
        self.sim();
        let sim = self.sim.as_ref().unwrap();
        let Some(body) = sim.somebody(who) else { return };
        let kind = sim.folk_kind(body.kind);
        for (&id, part) in body.parts.iter().zip(&kind.parts) {
            let look = if bare == Some(true) { "limb_none".to_string() } else { format!("limb_{}{}", part.look, who % 4) };
            if bare.is_none() { self.numbers.came(id, id); }
            let Some(stuff) = sim.things.get(id).and_then(|t| self.names.get(t.place.stuff as usize)) else { continue };
            self.frame.leave(id);
            self.frame.take_in(sim, id, stuff.clone(), StringName::from(&look));
        }
    }

    /// From now on it goes that way, metres per second, until told another or let go; y > 0 is a jump.
    #[func]
    fn folk_go(&mut self, who: i64, velocity: Vector3) -> bool {
        noted!(self, "folk_go", false, who, velocity);
        self.sim().folk_go(who as u32, velocity.to_array())
    }

    /// It faces that way, wherever it goes.
    #[func]
    fn folk_face(&mut self, who: i64, yaw: f32) -> bool {
        noted!(self, "folk_face", false, who, yaw);
        self.sim().folk_face(who as u32, yaw)
    }

    /// It goes where it likes again.
    #[func]
    fn folk_let(&mut self, who: i64) -> bool {
        noted!(self, "folk_let", false, who);
        self.sim().folk_let(who as u32)
    }

    /// So much more is the matter with it (1 kills), or less.
    #[func]
    fn folk_hurt(&mut self, who: i64, much: f32) -> bool {
        noted!(self, "folk_hurt", false, who, much);
        self.sim().folk_hurt(who as u32, much)
    }

    /// It was never there.
    #[func]
    fn folk_gone(&mut self, who: i64) -> bool {
        noted!(self, "folk_gone", false, who);
        self.sim().folk_away(who as u32)
    }

    #[func]
    fn folks(&mut self) -> PackedInt64Array {
        self.sim().folks().iter().map(|s| s.id as i64).collect()
    }

    /// Whose part that thing is, 0: nobody's.
    #[func]
    fn folk_of(&mut self, thing: Variant) -> i64 {
        self.own_id(&thing).and_then(|id| self.sim().things.get(id).map(|t| t.limb as i64)).unwrap_or(0)
    }

    /// Name of a kind → what it is: `bones`, the names of its parts; `rest`, where each is when it stands at the origin facing -z;
    /// `tall`, `walk`, `run` in metres and metres per second.
    #[func]
    fn folk_kinds(&mut self) -> VarDictionary {
        let mut out = VarDictionary::new();
        for k in self.sim().folk_kinds() {
            let mut d = VarDictionary::new();
            d.set("bones", &k.parts.iter().map(|p| GString::from(&p.name)).collect::<PackedStringArray>());
            d.set("rest", &k.standing().into_iter().map(|(at, rot)| transform_of(at, rot)).collect::<Array<Transform3D>>());
            d.set("tall", k.tall);
            d.set("walk", k.walk);
            d.set("run", k.run);
            out.set(k.name.as_str(), &d);
        }
        out
    }

    /// How somebody is now. Empty: there is nobody of that number.
    #[func]
    fn folk_state(&mut self, who: i64) -> VarDictionary {
        let mut d = VarDictionary::new();
        self.sim();
        let sim = self.sim.as_ref().unwrap();
        let Some(s) = sim.somebody(who as u32) else { return d };
        let kind = sim.folk_kind(s.kind);
        d.set("kind", kind.name.as_str());
        d.set("state", s.state.name());
        d.set("secs", s.secs);
        d.set("hurt", s.hurt);
        d.set("breath", s.breath);
        d.set("burning", s.burning);
        d.set("wet", s.wet);
        d.set("shock", s.shock);
        d.set("hold", s.tone);
        d.set("yaw", s.yaw);
        d.set("beat", s.beat);
        d.set("velocity", Vector3::from_array(s.vel));
        let parts = || s.parts.iter().filter_map(|&id| sim.things.get(id));
        d.set("things", &parts().map(|t| self.numbers.of(t.id)).collect::<PackedInt64Array>());
        d.set("places", &parts().map(|t| transform_of(t.stood(), t.rot)).collect::<Array<Transform3D>>());
        d
    }

    // ── 石头 ──

    /// The hand reaches into what lies loose on the ground about a point: up to `most` kilograms of the nearest hard
    /// lumps there are one stone from now on. Its number, see `thing`; -1: there are none.
    #[func]
    fn gather(&mut self, at: Vector3, radius: f32, most: f32) -> i64 {
        noted!(self, "gather", -1, at, radius, most);
        self.begin();
        self.sim().gather([at.x, at.y, at.z], radius, most).map_or(-1, |id| self.numbers.of(id))
    }

    // ── reading the world ──

    /// How the thing with this number is now: the readings of a Thing node, by the same names. Empty once
    /// that thing is gone, even if the world has given its number to another.
    #[func]
    fn thing(&mut self, id: i64) -> VarDictionary {
        let mut d = VarDictionary::new();
        let Some(own) = self.numbers.holds(id) else { return d };
        self.sim();
        let sim = self.sim.as_ref().unwrap();
        let Some(th) = sim.things.get(own) else { return d };
        let p = &th.place;
        let at = |v: &Vec<f32>| v.get(own as usize).copied().unwrap_or(0.0);
        let look = match self.nodes.get(&own).filter(|n| n.is_instance_valid()) {
            Some(node) => node.bind().look.clone(),
            None => self.frame.look(own),
        };
        d.set("id", id);
        d.set("stuff", &self.names.get(p.stuff as usize).cloned().unwrap_or_default());
        d.set("look", &look);
        d.set("shape", &StringName::from(th.shape.name()));
        d.set("size", full(th.outer()));
        d.set("wall", th.wall);
        d.set("place", transform_of(th.stood(), th.rot));
        d.set("vel", Vector3::from_array(th.vel));
        d.set("loose", th.free);
        d.set("mass", th.mass());
        d.set("temp", p.temp);
        d.set("wet", p.wet(&sim.table).min(1.0));
        d.set("burning", th.blazes());
        if let Some(c) = &th.coat {
            d.set("coat", &self.names.get(c.stuff as usize).cloned().unwrap_or_default());
            d.set("coat_kg", c.mass);
        }
        d.set("left", p.left());
        d.set("sound", th.sound());
        d.set("charge", p.charge.min(1.0));
        d.set("pole", th.pole());
        d.set("fill", th.fill());
        d.set("iced", th.iced());
        d.set("strain", at(&sim.holds.strain));
        d.set("load", at(&sim.holds.load));
        d.set("whole_id", self.numbers.whole(own));
        d.set("whole_shape", &StringName::from(th.whole.name));
        d.set("whole_size", full(th.whole.half));
        d.set("whole_top", top(th));
        d.set("in_whole", Transform3D::new(Basis::IDENTITY, Vector3::from_array(th.sat())));
        d
    }

    /// Who makes the skins for the frame packet: `dresser(stuff, shape, size, look, hollow, variant, lean, torn)`
    /// gives the arrays of a mesh surface; `torn`: a piece of a vessel, broken at both ends. `layers`: the texture layer of each stuff, by its number. `cubes`: worn
    /// parts as their cells instead of a mesh.
    #[func]
    fn dress(&mut self, dresser: Callable, layers: PackedInt32Array, rings: i32, bark: i32, cubes: bool) {
        self.frame.dresser = Some(dresser);
        self.frame.layers = layers.to_vec();
        self.frame.rings = rings as f32;
        self.frame.bark = bark as f32;
        self.frame.cubes = cubes;
    }

    /// Before the first `frame`, for a picture that is got ready while another is on the screen: makes the shapes of
    /// what is there for so many milliseconds. True: all of them are made.
    #[func]
    fn dress_ahead(&mut self, ms: f64) -> bool {
        self.sim();
        self.frame.ahead(self.sim.as_ref().unwrap(), ms / 1000.)
    }

    /// An opt-in reader accepts [list, byte offset, bytes, ...] under
    /// "ranges" when a list keeps its length. A full packet resets it.
    #[func]
    fn frame_ranges(&mut self, enabled: bool) {
        self.frame.ranges = enabled;
        self.frame.again();
    }

    /// One logical page of the last frame, for repacking a grown texture.
    #[func]
    fn frame_page(&self, page: u32, store: StringName) -> PackedByteArray {
        self.frame.page(&store.to_string(), page as usize)
    }

    /// The frame packet: what changed about things since this was last asked, ready for the graphics card.
    /// `seconds` since then. Its layout is at the head of `frame.rs`. `all` gives every layer of the stores again. Only what
    /// is inside the planes of `frustum` (`Camera3D.get_frustum()`) is listed, and what the light, running
    /// along `light`, might throw a shadow from; no planes: everything.
    #[func]
    fn frame(&mut self, seconds: f32, all: bool, frustum: Array<Plane>, light: Vector3) -> VarDictionary {
        self.sim();
        let start = Instant::now();
        if all {
            self.frame.again();
        }
        let mut sight = frame::Sight {
            planes: frustum.iter_shared().map(|p| (p.normal.to_array(), p.d)).collect(),
            light: light.to_array(),
            low: 0.,
        };
        let sim = self.sim.as_ref().unwrap();
        self.sight.clear();
        let mut low = f32::INFINITY;
        self.sight.extend(self.spans.iter().enumerate().map(|(square, span)| {
            if !sim.shows(square) { return false; }
            let (at, r) = sim.square(square, *span);
            // A roof in the picture may stand on ground that is not.
            if sight.of(at, r + 12.) == Some(true) { low = low.min(span[0]); }
            // What grows there and what flies over it reads the pictures too.
            sight.of(at, r + 3.) == Some(true)
        }));
        // By whole metres: a cut or a trickle does not change what is listed.
        sight.low = if low.is_finite() { low.floor() } else { 0. };
        let blobs = blobs(sim, &sight);
        let mut out = self.frame.take(sim, seconds, sight);
        if !blobs.is_empty() { out.set("blobs", &blobs); }
        self.frame_ms = start.elapsed().as_secs_f64() * 1000.0;
        out
    }

    /// Bring the Thing nodes a scene placed up to where and how their things are, for a script that reads them. By
    /// itself the world leaves them as the scene put them.
    #[func]
    fn catch_up(&mut self) {
        self.sim();
        let sim = self.sim.as_ref().unwrap();
        for (id, node) in self.nodes.iter_mut().filter(|(_, node)| node.is_instance_valid()) {
            let Some(th) = sim.thing(*id) else { continue };
            node.set_global_transform(transform_of(th.stood(), th.rot));
            let p = &th.place;
            let at = |v: &Vec<f32>| v.get(*id as usize).copied().unwrap_or(0.0);
            let mut b = node.bind_mut();
            if let Some(stuff) = self.names.get(p.stuff as usize) { b.stuff = stuff.clone(); }
            b.size = full(th.outer());
            b.mass = th.mass();
            b.loose = th.free;
            b.vel = Vector3::from_array(th.vel);
            b.rigidity = sim.rigidity(*id);
            (b.temp, b.wet, b.burning, b.left, b.sound) = (p.temp, p.wet(&sim.table).min(1.0), p.burn, p.left(), p.sound());
            b.charred = if p.ash > 0.0 { 1.0 - p.left() } else { 0.0 };
            (b.charge, b.fill) = (p.charge.min(1.0), th.fill());
            (b.magnet, b.turns, b.current, b.pole) = (th.magnet, th.turns, th.current, th.pole());
            b.hot = Vector3::from_array(th.hot) - Vector3::from_array(th.origin);
            (b.strain, b.load) = (at(&sim.holds.strain), at(&sim.holds.load));
        }
    }

    /// One picture of the ground, kept up to date every step of the world: "height", "cover", "pool",
    /// "soil", "air", "wind"; the cuts in it: "seam", "seams"; the plants that went off with their ground:
    /// "ride", "rides"; what presses into the snow: "print". The channels are at the head of `world/src/view.rs`.
    #[func]
    fn texture(&mut self, name: StringName) -> Option<Gd<ImageTexture>> {
        let name = name.to_string();
        if !self.pictures.contains_key(name.as_str()) {
            self.sim();
            self.refresh_pictures(Some(&name));
        }
        let found = self.pictures.get(name.as_str()).map(|p| p.texture.clone());
        if found.is_none() {
            godot_error!("World.texture: no picture named {name}; use one of {PICTURES:?}");
        }
        found
    }

    /// The same picture as an Image, for reading cells in a script.
    #[func]
    fn image(&mut self, name: StringName) -> Option<Gd<Image>> {
        let name = name.to_string();
        if !self.pictures.contains_key(name.as_str()) {
            self.sim();
            self.refresh_pictures(Some(&name));
        }
        let found = self.pictures.get(name.as_str()).map(|p| p.image.clone());
        if found.is_none() {
            godot_error!("World.image: no picture named {name}; use one of {PICTURES:?}");
        }
        found
    }

    /// Pairs of points: source and tip of each live flame.
    #[func]
    fn flame_tips(&mut self) -> PackedVector3Array {
        let mut ends = PackedVector3Array::new();
        for (base, tip) in self.sim().flame_tips() {
            ends.push(Vector3::new(base[0], base[1], base[2]));
            ends.push(Vector3::new(tip[0], tip[1], tip[2]));
        }
        ends
    }

    /// What is in the air besides air, ready for a MultiMesh with colours and custom data: smoke under a roof, fog in a
    /// hollow. Twenty numbers for each: its place, along x as wide as it is to be drawn and along y as wide as it is to be
    /// seen, each against the side of a cube; its colour and how thick it is; how it goes, in metres per second, and how hot
    /// it is, 0..1, with 2 on top of how hard it burns. What is far along `toward` first. However much of it there is behind
    /// one another for an eye that looks along `toward`, something of what is behind it all is still to be seen: where there
    /// is too much of it, few of them are in the list, and those are larger.
    #[func]
    fn gas_cloud(&mut self, toward: Vector3) -> PackedFloat32Array {
        let sim = self.sim();
        let mut all: Vec<world::gas::Seen> = sim.gas.seen(&sim.table).collect();
        let far = |s: &world::gas::Seen| toward.dot(Vector3::from_array(s.at));
        all.sort_by(|a, b| far(b).total_cmp(&far(a)));
        let mut out = Vec::with_capacity(all.len() * 20);
        for (s, (grown, seen)) in all.iter().zip(veil::through(&all, toward)) {
            if seen <= 0. { continue; }
            let wide = world::gas::SIDE;
            let hot = ((s.temp - 250.) / 700.).clamp(0., 1.);
            out.extend([wide * grown, 0., 0., s.at[0], 0., wide * seen, 0., s.at[1], 0., 0., wide, s.at[2]]);
            out.extend([s.color[0], s.color[1], s.color[2], s.full.min(1.)]);
            out.extend([s.drift[0], s.drift[1], s.drift[2], if s.burn > 0.05 { 2. + s.burn } else { hot + if s.lies > 0.5 { -2. } else { 0. } }]);
        }
        out.as_slice().into()
    }

    /// Let so many kilograms of any stuff out at a point, going so fast. A gas goes into the air, all else falls. `temp`
    /// NAN: as warm as it has to be to stay what it is.
    #[func]
    fn pour(&mut self, stuff: StringName, at: Vector3, velocity: Vector3, kg: f32, temp: f32) {
        noted!(self, "pour", (), stuff, at, velocity, kg, temp);
        let sim = self.sim();
        let id = sim.table.id(&stuff.to_string());
        sim.pour(id, at.to_array(), velocity.to_array(), kg, (!temp.is_nan()).then_some(temp));
        let row = self.sim.as_ref().unwrap().table.get(id);
        self.ears.pours(row, kg, at);
    }

    /// How much dust can rise at a place, of all there is, 0..1: rain and water there lay it.
    #[func]
    fn dusty(&mut self, at: Vector3) -> f32 {
        self.sim().dusty([at.x, at.y, at.z])
    }

    /// Parcels of liquid in flight, before they join a pool or land on a thing. Not what drips or runs over an edge:
    /// that is in the frame packet.
    #[func]
    fn spray(&mut self) -> Array<VarDictionary> {
        let mut drops = Array::new();
        let sim = self.sim();
        let bodies = |p: &&world::Spray| sim.table.get(p.stuff).phase == world::stuff::Phase::Liquid && !p.drips(&sim.table);
        for p in sim.spray.iter().filter(bodies) {
            let mut d = VarDictionary::new();
            d.set("at", Vector3::new(p.at[0], p.at[1], p.at[2]));
            d.set("vel", Vector3::new(p.vel[0], p.vel[1], p.vel[2]));
            d.set("stuff", &StringName::from(sim.table.get(p.stuff).name.as_str()));
            d.set("kg", p.kg);
            d.set("temp", p.temp);
            drops.push(&d);
        }
        drops
    }

    /// The sky now: hour, sun, cloud, rain, wind, temp, humid.
    #[func]
    fn sky(&mut self) -> VarDictionary {
        let s = &self.sim().sky;
        let mut d = VarDictionary::new();
        d.set("hour", s.hour);
        d.set("sun", s.sun);
        d.set("cloud", s.cloud);
        d.set("rain", s.rain);
        d.set("storm", s.storm);
        d.set("built", s.built);
        d.set("bolt_from", Vector3::new(s.bolt_from[0], s.bolt_from[1], s.bolt_from[2]));
        d.set("wind", Vector3::new(s.wind.0, 0.0, s.wind.1));
        d.set("gust", s.gust);
        d.set("pulse", s.pulse);
        d.set("temp", s.temp);
        d.set("humid", s.humid);
        let sun = s.sun_dir();
        d.set("sun_dir", Vector3::new(sun[0], sun[1], sun[2]));
        d.set("snow", s.snow());
        d
    }

    // ── 本地的云 ──

    /// The clouds that hang over a place of their own, apart from the weather of the whole sky: twelve numbers for each.
    /// Its number; the middle of it, x y z; metres to its rim; how dark it is, 0..1; how hard it rains, 1: as the sky does in
    /// a downpour, below 0: what falls is snow; how near it is to letting its charge down, 0..1; the megawatts that go up
    /// into it; its kilograms of water; its charge; kilograms of smoke.
    #[func]
    fn clouds(&mut self) -> PackedFloat32Array {
        let all = &self.sim().clouds;
        let falls = if all.snowing() { -1. } else { 1. };
        let out: Vec<f32> = all.list.iter().flat_map(|c| {
            [c.id as f32, c.at[0], c.at[1], c.at[2], c.radius(), c.dark(), c.rain * falls, (c.charge / c.bears()).min(1.), c.churn, c.water, c.charge, c.soot]
        }).collect();
        out.as_slice().into()
    }

    /// The stuff table: one dictionary per row with id, name, phase, color, density (kg/m³).
    #[func]
    fn stuffs(&mut self) -> Array<VarDictionary> {
        let mut rows = Array::new();
        let table = &self.sim().table;
        for s in table.all() {
            let mut d = VarDictionary::new();
            d.set("id", s.id as i64);
            d.set("name", &StringName::from(s.name.as_str()));
            let phase = match s.phase {
                Phase::Solid => "solid",
                Phase::Liquid => "liquid",
                Phase::Gas => "gas",
                Phase::Plant => "plant",
            };
            d.set("phase", &StringName::from(phase));
            d.set("color", Color::from_rgb(s.color[0], s.color[1], s.color[2]));
            d.set("density", s.density);
            d.set("rigidity", s.rigidity);
            d.set("magnetic", s.magnetic);
            d.set("curie", s.curie);
            d.set("friction", s.friction);
            // Whether `height` counts its rubble.
            d.set("raises", world::grain(table, s.id));
            // Whether it lies in clods where it was turned up, or runs like sand.
            d.set("clods", world::cloddy(s));
            // It is rock: ground of it shows as blocks where it stands steep.
            d.set("rock", s.lumps == s.id);
            rows.push(&d);
        }
        rows
    }

    /// What is at a point of the ground right now, for a debug read-out.
    #[func]
    fn probe(&mut self, at: Vector3) -> VarDictionary {
        let sim = self.sim();
        let mut d = VarDictionary::new();
        let Some(i) = sim.ground.at(at.x, at.z) else {
            return d;
        };
        let (g, t) = (&sim.ground, &sim.table);
        d.set("soil", &StringName::from(t.get(g.soil[i].stuff).name.as_str()));
        d.set("charge", g.charge(i));
        d.set("soil_wet", g.soil[i].wet(t));
        d.set("soil_temp", g.soil[i].temp);
        d.set("mud", g.mud(t, i));
        d.set("frozen", g.frozen(t, i));
        d.set("cover", &StringName::from(t.get(g.cover[i].stuff).name.as_str()));
        d.set("cover_thick", g.thick(t, i));
        let (lying, lying_kg, _) = g.litter(t, i);
        d.set("lying", &StringName::from(t.get(lying).name.as_str()));
        d.set("lying_kg", lying_kg);
        d.set("cover_wet", g.cover[i].wet(t));
        d.set("cover_temp", g.cover[i].temp);
        d.set("cover_burning", g.cover[i].burn);
        d.set("pool", &StringName::from(t.get(g.pool[i].stuff).name.as_str()));
        d.set("pool_depth", g.depth(t, i));
        d.set("ice_depth", g.ice(i));
        d.set("pool_temp", g.pool[i].temp);
        d.set("blaze", g.blazes(i));
        let (x, z) = g.flow(t, i);
        d.set("flow", Vector3::new(x, 0., z));
        d.set("air_temp", sim.air.temp[i]);
        d.set("air_damp", sim.air.damp(i));
        d.set("smoke", sim.air.smoke[i]);
        let [x, y, z] = sim.air.plume_at(i);
        d.set("plume", Vector3::new(x, y, z));
        d.set("height", g.height[i]);
        d.set("dig_depth", g.dig_depth(t, i));
        let lies = g.drift.at(i);
        d.set("drift", &StringName::from(t.get(lies.stuff).name.as_str()));
        d.set("drift_depth", g.drifted(t, i));
        d.set("drift_temp", lies.temp);
        d.set("floor", g.floor_at(t, i, at.y));
        d
    }

    /// Where the world's water is and where it came from and went, in kilograms: `water` is all there is
    /// now (ground, things, air); `rained`, `sprung` (springs, and lakes and rivers that go on beyond the edge) and `given` (the hand) came in; `ran_off`
    /// (over the edge) and `risen` (into the open sky) went out. water - rained - sprung - given + ran_off
    /// + risen never changes.
    #[func]
    fn ledger(&mut self) -> VarDictionary {
        let sim = self.sim();
        let mut d = VarDictionary::new();
        d.set("water", sim.water());
        d.set("field_given", sim.field_work.given);
        d.set("field_taken", sim.field_work.taken);
        d.set("flow_given", sim.flow_work.given);
        d.set("flow_taken", sim.flow_work.taken);
        d.set("rained", sim.rained);
        d.set("sprung", sim.ground.sprung);
        d.set("given", sim.given);
        d.set("ran_off", sim.ground.ran_off);
        d.set("risen", sim.air.risen);
        d.set("charge", sim.charge());
        d.set("charge_given", sim.charge_given);
        d.set("struck", sim.struck);
        d.set("induced", sim.induced);
        d.set("induction_work", sim.induction_work);
        d.set("grounded", sim.grounded);
        d.set("joule_heat", sim.joule_heat);
        d
    }

    /// What the world cost each physics frame since this was last asked, in milliseconds: `step` (rules
    /// and motion), `pictures` (the ground and air textures), `things` (bringing the Thing nodes up to
    /// date), `events` (telling what happened); the last two include whatever listens to their signals.
    /// Where `step` went: `step_moving` (the physics library), `step_breaking` (what pressed on what, what
    /// broke), `step_ground`, `step_air`, `step_things` (their rules: heat, water, fire), `step_weighing`
    /// (what every hold carries), `step_charge` (current), `step_terrain` (ground motion), `step_spray`
    /// (flying liquid), `step_magnets` (magnets and induction), `step_phase` (ice and steam). `worst` is the slowest frame in all, and
    /// `worst_step` … `worst_step_phase` its parts. `frames` is how many frames this is the mean of.
    /// Asking starts the count afresh.
    #[func]
    fn cost(&mut self) -> VarDictionary {
        let cost = std::mem::take(&mut self.cost);
        let mut d = VarDictionary::new();
        d.set("frames", cost.frames as i64);
        d.set("wait_ms", self.wait_ms);
        d.set("worst", cost.worst[..4].iter().sum::<f64>());
        d.set("max_step", cost.max_step);
        if let Some(sim) = &self.sim {
            d.set("running", sim.ground.running() as i64);
        }
        if let Some(sim) = self.sim.as_mut() {
            let cells = std::mem::take(&mut sim.cell_cost);
            d.set("cell_builds", cells.builds as i64);
            d.set("cell_colliders", 1000. * cells.seconds);
            d.set("cell_max", 1000. * cells.worst);
            d.set("cell_skins", 1000. * cells.skin_seconds);
        }
        for (i, part) in Cost::PARTS.iter().enumerate() {
            d.set(*part, cost.sum[i] / cost.frames.max(1) as f64);
            d.set(format!("worst_{part}"), cost.worst[i]);
        }
        d
    }

    /// Read the process counter and enable per-step counts for this
    /// World. Zero means this host does not provide it.
    #[func]
    fn benchmark_work(&mut self) -> i64 {
        let n = work::instructions();
        if n > 0 { self.measured_step.get_or_insert(0); }
        n
    }

    /// Commit the next fixed 1/60 s step after the last view has read the
    /// packet and this step's inputs are final. The next physics callback
    /// publishes the result exactly once. False keeps normal stepping.
    #[func]
    fn start_after_picture(&mut self) -> bool {
        // What a session did has to come between the same steps again: none may run ahead.
        if self.time_scale != 1. || !self.running || self.hush || self.finished_turn.is_some() || self.sim.is_none() {
            return false;
        }
        self.begin();
        self.take_in_waiting();
        if self.motion_thread.is_none() { self.motion_thread = turn::Turn::new(); }
        let Some(worker) = self.motion_thread.as_mut() else { return false };
        let sim = self.sim.take().unwrap();
        self.last_step = sim.motion_steps();
        worker.start(sim, self.measured_step.is_some());
        true
    }

    /// Applications drawing more frequently than physics can show the
    /// previous packet until the next physics callback has published it.
    #[func]
    fn awaiting_picture(&self) -> bool {
        self.finished_turn.is_some() || self.motion_thread.as_ref().is_some_and(turn::Turn::pending)
    }

    #[func]
    fn benchmark_step(&self) -> i64 {
        self.measured_step.unwrap_or(0)
    }

    /// Replay a short stretch while a district is hidden and paused.
    /// Preserve the normal per-step recycling order, even if a piece
    /// breaks more than once. Old sounds and flashes stay in the past.
    #[func]
    fn replay_steps(&mut self, count: u32) -> u32 {
        if self.running || self.awaiting_picture() { return 0; }
        self.begin();
        self.take_in_waiting();
        let count = count.min(60);
        let mut changed = Vec::new();
        let mut refresh = false;
        for i in 0..count {
            let sim = self.sim.as_mut().unwrap();
            sim.step(world::bodies::STEP);
            sim.drain_events();
            let tick = sim.ticks();
            refresh |= self.seen_tick != tick;
            self.seen_tick = tick;
            if i + 1 < count && sim.things.born.is_empty() && sim.things.gone.is_empty() {
                // Nothing has changed hands. Preserve the per-step moved
                // flag used by the rules, but paint the last pose only.
                for th in sim.things.iter_mut() {
                    if std::mem::take(&mut th.moved) { changed.push(th.id); }
                }
                self.note_impacts();
            } else {
                for id in changed.drain(..) {
                    if let Some(th) = sim.things.get_mut(id) { th.moved = true; }
                }
                self.step_frame(refresh, true);
                refresh = false;
            }
        }
        if !self.pictures.is_empty() { self.refresh_pictures(None); }
        count
    }

    /// Bitwise checks of the physical state for replay tests. This walks
    /// the entire loaded region; do not ask the renderer to poll it.
    #[func]
    fn witness(&mut self) -> VarDictionary {
        witness::read(self.sim())
    }

    // ── 收起和放回 ──

    /// All of the world as bytes, for `restore`. None as long as something is under way that cannot be written down; `now`:
    /// then without that.
    #[func]
    fn stowed(&mut self, now: bool) -> PackedByteArray {
        self.begin();
        self.sim();
        let (frame, sim) = (&self.frame, self.sim.as_mut().unwrap());
        if !now && sim.unsettled() { return PackedByteArray::new(); }
        sim.save(&mut |id| frame.kept(id)).into()
    }

    /// The world is again as it was when that was written. Otherwise nothing happens, and why not is said.
    #[func]
    fn restore(&mut self, bytes: PackedByteArray) -> GString {
        self.begin();
        let before = self.sim().things.gone.len();
        if let Err(why) = self.sim().load(bytes.as_slice()) { return why.as_str().into(); }
        self.take_back(before);
        // Nothing of a wide land is where it was: all of it is painted anew.
        if self.sim().is_vast() { self.spans.clear(); self.sight.clear(); }
        GString::new()
    }

    // ── 大地图 ──

    /// A land far wider than what is worked out of it at a time (`cells` of more than 1024 x 1024): how it lies, instead of
    /// `set_height` and `lay`. Before the world begins. seed; high, hills, wide, rim, level: metres; wet: 0..1; earth, shore,
    /// rock, grass, water: stuffs; rivers, roads: [{line, half, deep}]; peaks: [Vector4(x, z, how wide, how high)].
    #[func]
    fn land(&mut self, how: VarDictionary) {
        let number = |d: &VarDictionary, key: &str, or: f32| d.get(key).and_then(|v| v.try_to::<f32>().ok().or_else(|| v.try_to::<i64>().ok().map(|n| n as f32))).unwrap_or(or);
        let ways = |key: &str| {
            how.get(key).and_then(|v| v.try_to::<VarArray>().ok()).map_or(Vec::new(), |all| all.iter_shared().filter_map(|v| v.try_to::<VarDictionary>().ok()).map(|d| {
                let line = d.get("line").and_then(|v| v.try_to::<PackedVector2Array>().ok()).unwrap_or_default();
                world::vast::Way { line: line.as_slice().iter().map(|p| [p.x, p.y]).collect(), half: number(&d, "half", 2.), deep: number(&d, "deep", 1.) }
            }).collect())
        };
        let (rivers, roads) = (ways("rivers"), ways("roads"));
        let peaks = how.get("peaks").and_then(|v| v.try_to::<VarArray>().ok()).map_or(Vec::new(), |all| {
            all.iter_shared().filter_map(|v| v.try_to::<Vector4>().ok()).map(|p| [p.x, p.y, p.z, p.w]).collect()
        });
        let of = |key: &str| number(&how, key, 0.);
        let sim = self.sim();
        if !sim.is_vast() { godot_error!("World.land: {} x {} cells are not wide enough", sim.ground.w, sim.ground.h); return; }
        let stuff = |key: &str| how.get(key).map_or(world::stuff::NONE, |v| sim.table.id(&v.to_string()));
        let land = world::vast::Land {
            seed: of("seed") as u32, high: of("high"), hills: of("hills"), wide: of("wide"), rim: of("rim"), level: of("level"), wet: of("wet"),
            earth: stuff("earth"), shore: stuff("shore"), rock: stuff("rock"), grass: stuff("grass"), water: stuff("water"), rivers, roads, peaks, ..Default::default()
        };
        sim.set_land(land);
    }

    /// What is under this node, which is not under the world, is a kit: `stand` and `sow` put it into the land as often as
    /// wanted, in any of these ways round, in eighths of a turn. It is put together once for each, in a small world.
    #[func]
    fn kit(&mut self, name: StringName, of: Gd<Node3D>, turns: PackedInt32Array) {
        let (cell, seed) = (self.cell_size.max(0.05), self.seed as u32);
        let mut assemblies: HashMap<InstanceId, u32> = HashMap::new();
        let mut parts = Vec::new();
        for node in of.find_children_ex("*").type_("Thing").owned(false).done().iter_shared() {
            let Ok(thing) = node.try_cast::<Thing>() else { continue };
            let (mut xf, mut above, mut assembly) = (thing.get_transform(), thing.get_parent(), 0);
            while let Some(node) = above {
                if assembly == 0 && node.is_in_group(ASSEMBLY) {
                    let next = assemblies.len() as u32 + 1;
                    assembly = *assemblies.entry(node.instance_id()).or_insert(next);
                }
                if node.instance_id() == of.instance_id() { break; }
                if let Ok(node) = node.clone().try_cast::<Node3D>() { xf = node.get_transform() * xf; }
                above = node.get_parent();
            }
            parts.push((thing, xf, assembly));
        }
        let Some(reach) = parts.iter().map(|p| (p.1.origin * Vector3::new(1., 0., 1.)).length() + p.0.bind().size.length()).reduce(f32::max) else {
            godot_error!("World.kit: there is no Thing in {name}");
            return;
        };
        let side = ((2. * reach + 4.) / cell / 16.).ceil() as usize * 16;
        let mid = Vector3::new(0.5 * side as f32 * cell, 0., 0.5 * side as f32 * cell);
        let number = self.sim().kit(&name.to_string());
        for &turn in turns.as_slice() {
            let mut small = world::World::new(side, side, cell, seed);
            let mut frame = frame::Frame::default();
            frame.learn(&small.table);
            let way = Transform3D::new(Basis::from_axis_angle(Vector3::UP, turn as f32 * std::f32::consts::FRAC_PI_4), mid);
            for (thing, xf, assembly) in &parts {
                let Some(spec) = spec_of(thing, &small.table, way * *xf, *assembly) else { continue };
                let id = small.add(spec);
                let (stuff, look) = { let b = thing.bind(); (b.stuff.clone(), b.look.clone()) };
                frame.take_in(&small, id, stuff, look);
            }
            self.sim().learn_kit(number, turn.rem_euclid(8) as u8, &mut small, mid.to_array(), &mut |id| frame.kept(id));
        }
    }

    /// A kit stands there, turned by so many degrees (by the nearest eighth of a turn there is of it), on ground that is flat
    /// and bare for so many metres about it. Before the world begins.
    #[func]
    fn stand(&mut self, kit: StringName, at: Vector2, turn: f32, clear: f32) {
        let sim = self.sim();
        let kit = sim.kit(&kit.to_string());
        sim.build(kit, [at.x, at.y], (turn / 45.).round().rem_euclid(8.) as u8, clear);
    }

    /// A kit grows all over the land: so many on ten thousand square metres, where the woods are from so thick to so thick (0..1),
    /// where it is no steeper than that, metres over a metre, and at least so many metres over the water.
    #[func]
    fn sow(&mut self, kit: StringName, many: f32, woods: Vector2, steep: f32, dry: f32) {
        let sim = self.sim();
        let kit = sim.kit(&kit.to_string());
        sim.sow(world::vast::Sown { kit, many, woods: [woods.x, woods.y], steep, dry });
    }

    /// Of a wide land: somebody is there, and what is about them comes. Before every step.
    #[func]
    fn roam(&mut self, at: Vector3) {
        if !self.sim().is_vast() { return; }
        noted!(self, "roam", (), at);
        self.begin();
        let (frame, sim) = (&self.frame, self.sim.as_mut().unwrap());
        let before = sim.things.gone.len();
        sim.roam(at.to_array(), &mut |id| frame.kept(id));
        self.take_back(before);
    }

    /// How high a wide land was made there, whether it is laid or not.
    #[func]
    fn land_height(&mut self, at: Vector2) -> f32 { self.sim().land().height(at.x, at.y) }

    /// How many things the world holds.
    #[func]
    fn thing_count(&mut self) -> i64 {
        self.sim().things.len() as i64
    }
}

impl World {
    /// A number can belong to a different thing in a second world, or after a break.
    fn own_id(&self, thing: &Variant) -> Option<ThingId> {
        if let Ok(number) = thing.try_to::<i64>() {
            return self.numbers.holds(number);
        }
        let thing = &thing.try_to::<Gd<Thing>>().ok()?;
        let id = self.numbers.holds(thing.bind().id)?;
        (self.nodes.get(&id) == Some(thing)).then_some(id)
    }

    /// Write a call down. False: a session is being played again, and this is not one of its calls.
    fn note(&mut self, name: &str, args: &[Variant]) -> bool {
        if self.hush { return false; }
        let step = self.sim().motion_steps();
        // A node means nothing next time; its number does.
        let all: VarArray = args.iter().map(|a| a.try_to::<Gd<Thing>>().map_or_else(|_| a.clone(), |t| t.bind().id.to_variant())).collect();
        if let Some(trace) = &mut self.trace { trace.call(step, name, &all); }
        true
    }

    /// What this frame of physics cost and what there was in the world, in this order: step, pictures, things, events, the
    /// parts of the step (`Cost::PARTS`), waited for the other thread, the packet, millions of instructions in the step
    /// (of all threads), milliseconds of the step in which its own thread truly worked,
    /// things, loose ones, awake ones, crumbs in the air, flames, squares with water running, load of the computer.
    fn trace_step(&mut self, frame: &[f64]) {
        use std::fmt::Write;
        let work = self.measured_step.unwrap_or(0) as f64 / 1e6;
        let (wait, packet) = (self.wait_ms, self.frame_ms);
        let sim = self.sim.as_ref().unwrap();
        let (step, many) = (sim.motion_steps(), sim.census());
        let mut line = String::with_capacity(200);
        for x in frame.iter().chain(&[wait, packet, work, self.worked]) { let _ = write!(line, "{} ", (x * 100.).round() / 100.); }
        for n in many { let _ = write!(line, "{n} "); }
        let load = trace::load();
        let Some(trace) = &mut self.trace else { return };
        trace.now.clear();
        trace.now.extend(line.split(' ').filter_map(|n| n.parse::<f32>().ok()));
        trace.now.push(load as f32);
        trace.line('s', step, format_args!("{line}{load:.0}"));
        trace.rules(step);
    }

    /// Steps of motion the picture shows: does not wait for the one under way.
    fn shown_step(&self) -> u64 { self.sim.as_ref().map_or(self.last_step, |s| s.motion_steps()) }

    fn finish_motion(&mut self) {
        if self.sim.is_some() { return; }
        let wait = Instant::now();
        if let Some((sim, stamp)) = self.motion_thread.as_mut().and_then(turn::Turn::finish) {
            self.sim = Some(*sim);
            self.finished_turn = Some(stamp);
            self.wait_ms = wait.elapsed().as_secs_f64() * 1000.;
        }
    }

    /// The Rust world, made on first use from `cells`, `cell_size` and `seed`.
    fn sim(&mut self) -> &mut world::World {
        if self.sim.is_none() { self.finish_motion(); }
        if self.sim.is_none() {
            let (w, h) = (self.cells.x.max(2) as usize, self.cells.y.max(2) as usize);
            let sim = world::World::new(w, h, self.cell_size.max(0.05), self.seed as u32);
            self.names = std::iter::once(StringName::default())
                .chain(sim.table.all().iter().map(|s| StringName::from(s.name.as_str())))
                .collect();
            self.frame.learn(&sim.table);
            self.sim = Some(sim);
        }
        self.sim.as_mut().unwrap()
    }

    /// The stones that lie about. No scene names them, so they have no nodes: their numbers do for everything.
    fn strew(&mut self) {
        let much = self.strewn;
        for id in self.sim().strew(much) {
            self.numbers.came(id, id);
            let sim = self.sim.as_ref().unwrap();
            let stuff = sim.things.get(id).map_or(0, |th| th.place.stuff);
            self.frame.take_in(sim, id, self.names[stuff as usize].clone(), StringName::default());
        }
    }

    /// Take in the Things under this node that no world holds yet.
    fn take_in_waiting(&mut self) {
        if !self.base().is_inside_tree() {
            return;
        }
        let tree = self.base().get_tree();
        let waiting = tree.get_nodes_in_group(WAITING);
        if waiting.is_empty() {
            return;
        }
        let me: Gd<Node> = self.to_gd().upcast();
        for mut node in waiting.iter_shared() {
            if !me.is_ancestor_of(&node) {
                continue;
            }
            node.remove_from_group(WAITING);
            let Ok(mut thing) = node.try_cast::<Thing>() else {
                continue;
            };
            let xf = thing.get_global_transform();
            if self.begun && self.hush && !thing.has_meta("again") { continue; }
            // A part of an assembly: the nearest node above it that is in the group, below this world.
            let mut assembly = 0;
            let mut above = thing.get_parent();
            while let Some(node) = above.filter(|node| *node != me) {
                if node.is_in_group(ASSEMBLY) {
                    let next = self.assemblies.len() as u32 + 1;
                    assembly = *self.assemblies.entry(node.instance_id()).or_insert(next);
                    break;
                }
                above = node.get_parent();
            }
            if self.begun && self.trace.is_some() && !self.hush {
                let mut is = VarDictionary::new();
                for key in ["stuff", "shape", "size", "hull", "top", "wall", "held", "vessel", "water", "look"] { is.set(key, &thing.get(key)); }
                if assembly > 0 { is.set("assembly", assembly); }
                self.note("add", &[is.to_variant(), xf.to_variant()]);
            }
            let Some(spec) = spec_of(&thing, &self.sim.as_ref().unwrap().table, xf, assembly) else { continue };
            let sim = self.sim.as_mut().unwrap();
            let id = sim.add(spec);
            self.numbers.came(id, id);
            if let Some(th) = sim.things.get(id) {
                let name = thing.get_name();
                let mut b = thing.bind_mut();
                b.id = self.numbers.of(id);
                b.mass = th.mass();
                b.rigidity = sim.rigidity(id);
                if let Shape::Hull(_) = th.shape {
                    b.size = full(th.whole.half);
                } else if b.shape == StringName::from("hull") {
                    b.shape = StringName::from("box");
                    let most = world::hull::POINTS;
                    godot_error!("Thing {name}: its {} points span no block (4 to {most} of them); it is the box of its size", b.hull.len());
                }
            }
            let (stuff, look) = {
                let mut b = thing.bind_mut();
                b.departure = Some(Departure {
                    key: self.numbers.of(id),
                    pending: std::sync::Arc::downgrade(&self.departures),
                });
                (b.stuff.clone(), b.look.clone())
            };
            self.frame.take_in(self.sim.as_ref().unwrap(), id, stuff, look);
            self.nodes.insert(id, thing);
        }
    }

    /// Paint only layers a reader has asked for. Once handed out, the same
    /// Image and ImageTexture continue to follow the world at every tick.
    fn refresh_pictures(&mut self, first: Option<&str>) {
        let sim = self.sim.as_ref().unwrap();
        let [w, h] = sim.chart().map(|n| n as i32);
        let now = sim.motion_steps();
        // Land a hand moves goes with what stands on it at every step, and once more where it stops.
        let goes = sim.isle_goes_on();
        let goes = first.is_none() && std::mem::replace(&mut self.lifting, goes) || goes;
        for name in PICTURES {
            // Paint the layers after the corresponding part of the rules.
            // A long frame may have crossed two or all three parts.
            let stage = match name {
                "soil" | "wind" => 1,
                "cover" | "plant" | "air" => 2,
                _ => 0, // the height and the water surface must change together
            };
            let due = goes && matches!(name, "height" | "caves") || (self.painted + 1..=sim.motion_steps()).any(|step| step % 3 == stage);
            if !first.map_or_else(|| due && self.pictures.contains_key(name), |wanted| name == wanted) {
                continue;
            }
            // Four 16-bit floats a cell: every phone can filter those.
            let known = self.pictures.contains_key(name);
            if !known {
                hang(&mut self.pictures, name, w, h, Format::RGBAH, &vec![0; (w * h * 8) as usize]);
            }
            let picture = self.pictures.get_mut(name).unwrap();
            let blows = name == "wind" && std::mem::replace(&mut self.blew, sim.wind_key()) != sim.wind_key();
            let all = cells_of(&mut picture.image, (w * h) as usize);
            let mut another = false;
            for (square, step) in sim.changes(name).enumerate() {
                if !sim.shows(square) {
                    if !known { picture.shown.push(0); }
                    continue;
                }
                if known {
                    let seen = self.sight.get(square).copied().unwrap_or(true);
                    let turn = |every: usize| (now / 3) as usize % every == square % every;
                    let busy = sim.crowded() && matches!(name, "cover" | "plant"); // a town comes down (`thrift`)
                    let new = step > picture.shown[square] && if seen { !busy || turn(3) } else { turn(LATE) };
                    if !new && !(blows && turn(if seen { GUSTS } else { LATE })) {
                        continue;
                    }
                    picture.shown[square] = now;
                } else {
                    picture.shown.push(now);
                }
                let mut span = [f32::INFINITY, f32::NEG_INFINITY];
                sim.paint_in(name, sim.columns(square), |i, pixel| {
                    span = [span[0].min(pixel[0]), span[1].max(pixel[0])];
                    let (i, pixel) = (sim.spot(i), halves(pixel));
                    another |= all[i] != pixel;
                    all[i] = pixel;
                });
                if name == "height" {
                    self.spans.resize(self.spans.len().max(square + 1), span);
                    self.spans[square] = span;
                }
            }
            if another || !known {
                picture.texture.update(&picture.image);
            }
        }
        // The cuts in the ground: painted when there is another, or one less.
        let turn = sim.ground.seams().2;
        let known = self.pictures.contains_key("seam");
        if first.map_or(known && turn != self.seamed, |name| name == "seam" || name == "seams") {
            self.seamed = turn;
            let (mut cells, mut table) = (Vec::new(), Vec::new());
            sim.seams(&mut cells, &mut table);
            hang(&mut self.pictures, "seam", w, h, Format::RGBA8, &cells);
            hang(&mut self.pictures, "seams", 2, SEAMS as i32, Format::RGBAF, raw(&table));
        }
        // What was pressed into the snow, finer than a cell.
        let (prints, turn) = sim.ground.drift.prints();
        let known = self.pictures.contains_key("print");
        if first.map_or(known && turn != self.printed, |name| name == "print") {
            self.printed = turn;
            let fine = world::drift::FINE as i32;
            let shown = if sim.is_vast() { sim.prints_shown() } else { Vec::new() };
            let prints = if sim.is_vast() { &shown[..] } else { prints };
            let mut cells = vec![[0u16; 4]; (w * h * fine * fine) as usize / 4];
            for (out, four) in cells.iter_mut().zip(prints.chunks_exact(4)) {
                *out = halves([four[0], four[1], four[2], four[3]]);
            }
            let data = unsafe { std::slice::from_raw_parts(cells.as_ptr() as *const u8, cells.len() * 8) };
            hang(&mut self.pictures, "print", w * fine, h * fine, Format::RH, data);
        }
        // The plants that went with their ground: where they are now, every time; which they are, when that is another.
        let turn = sim.turfs();
        let known = self.pictures.contains_key("ride");
        let another = first.map_or(known && turn != self.ridden, |name| name == "ride" || name == "rides");
        if another || first.is_none() && known && sim.things.iter().any(|th| th.turf.is_some()) {
            self.ridden = turn;
            let (mut cells, mut table) = (vec![0.; if another { (w * h * 4) as usize } else { 0 }], vec![0.; RIDES * 8]);
            sim.rides(another.then_some(&mut cells), &mut table);
            if another {
                hang(&mut self.pictures, "ride", w, h, Format::RGBAF, raw(&cells));
            }
            hang(&mut self.pictures, "rides", 2, RIDES as i32, Format::RGBAF, raw(&table));
        }
        if first.is_none() {
            self.painted = sim.motion_steps();
        }
    }

    fn tell_events(&mut self) {
        let events = self.sim.as_mut().unwrap().drain_events();
        self.ears.take(&events, self.sim.as_ref().unwrap());
        for e in events {
            if world::trace::debug(world::trace::Things) {
                let stuff = self.names.get(e.stuff as usize).map(|n| n.to_string()).unwrap_or_default();
                world::trace::say(world::trace::Things, format!("{} {stuff} {:.1} at {:.1?}", e.what.name(), e.size, e.at));
            }
            let what = StringName::from(e.what.name());
            let at = Vector3::new(e.at[0], e.at[1], e.at[2]);
            let stuff = self.names.get(e.stuff as usize).cloned().unwrap_or_default();
            self.signals().happened().emit(&what, at, e.size, &stuff);
        }
    }

    /// What was put away is no longer drawn, and what is back is, under the numbers it has now.
    fn take_back(&mut self, gone: usize) {
        let sim = self.sim.as_mut().unwrap();
        let back = sim.returned();
        for &id in &sim.things.gone[gone..] { self.frame.leave(id); }
        self.frame.put_back(sim, &self.names, &back);
        let mut whole = HashMap::new();
        for (id, _, _) in back {
            let Some(of) = self.sim.as_ref().unwrap().thing(id).map(|th| th.whole.id) else { continue };
            self.numbers.came(id, *whole.entry(of).or_insert(id));
        }
    }

    /// Who went and who came, with what each broke off, since this was last asked. The numbers of the gone are free.
    fn news(&mut self) -> (Vec<ThingId>, Vec<(ThingId, ThingId)>) {
        let things = &mut self.sim.as_mut().unwrap().things;
        let (gone, born) = (std::mem::take(&mut things.gone), std::mem::take(&mut things.born));
        things.recycle(&gone);
        self.note_impacts();
        born.iter().for_each(|&(id, from)| self.numbers.came(id, from));
        self.numbers.back(&gone);
        (gone, born)
    }

    /// What met what has to be told by number while the numbers still mean them. As many wait as in the world.
    fn note_impacts(&mut self) {
        for h in self.sim().drain_impacts() {
            if self.impacts.len() < 96 {
                self.impacts.push((self.numbers.of(h.id), self.numbers.of(h.target), h));
            }
        }
    }

    /// What the step did to things goes into the next frame packet, and what is gone takes its node with it.
    fn step_frame(&mut self, ticked: bool, replay: bool) {
        let old: Vec<i64> = if self.heard("gone") {
            // What came and went within the step was never told of as born.
            let fresh: HashSet<ThingId> = self.sim().things.born.iter().map(|b| b.0).collect();
            let gone: Vec<ThingId> = self.sim().things.gone.iter().copied().filter(|id| !fresh.contains(id)).collect();
            gone.into_iter().map(|id| self.numbers.of(id)).collect()
        } else {
            Vec::new()
        };
        let (gone, born) = self.news();
        let sim = self.sim.as_mut().unwrap();
        self.frame.step(sim, &self.names, ticked, &gone, &born, replay);
        for id in &gone {
            if let Some(mut node) = self.nodes.remove(id) {
                if node.is_instance_valid() {
                    node.queue_free();
                }
            }
        }
        // A scene can delete a node without notifying the simulation. A
        // PREDELETE is only a hint (and may even be cancelled). Always
        // validate against Godot and preserve the original removal order.
        let mut scan = self.unwatched;
        if ticked {
            {
                let mut pending = self.departures.lock().unwrap_or_else(|e| e.into_inner());
                scan |= pending.iter().any(|&key| self.numbers.holds(key).is_some_and(|id| self.nodes.contains_key(&id)));
                pending.clear();
            }
            if scan || checking_frames() {
                let lost: Vec<ThingId> = self.nodes.iter().filter(|(_, n)| !n.is_instance_valid()).map(|(id, _)| *id).collect();
                assert!(scan || lost.is_empty(), "missed node destruction: {lost:?}");
                for id in lost {
                    self.nodes.remove(&id);
                    self.sim().remove(id);
                }
            }
        }
        if self.heard("born") {
            for (id, _) in born {
                if self.sim().thing(id).is_some() { let id = self.numbers.of(id); self.signals().born().emit(id); }
            }
        }
        for id in old { self.signals().gone().emit(id); }
    }

    /// Does anyone listen to this signal? Most of what breaks is told to nobody.
    fn heard(&self, signal: &str) -> bool {
        self.base().has_connections(signal)
    }
}

/// What the world has to know of a Thing node to take it in, if it is that way round.
fn spec_of(thing: &Gd<Thing>, table: &world::stuff::Table, xf: Transform3D, assembly: u32) -> Option<Spec> {
    let b = thing.bind();
    let stuff = table.id(&b.stuff.to_string());
    if stuff == world::stuff::NONE {
        godot_error!("Thing {}: no stuff named {} in content/stuff.toml", thing.get_name(), b.stuff);
        return None;
    }
    let q = xf.basis.get_quaternion();
    Some(Spec {
        cast: b.cast(),
        stuff,
        shape: b.body(),
        pos: [xf.origin.x, xf.origin.y, xf.origin.z],
        rot: [q.x, q.y, q.z, q.w],
        held: b.held,
        vessel: b.vessel,
        water: b.water,
        assembly,
    })
}

/// Make a picture, or put something else on it: whoever has it sees that.
fn hang(pictures: &mut HashMap<&'static str, Picture>, name: &'static str, w: i32, h: i32, format: Format, data: &[u8]) {
    let data = PackedByteArray::from(data);
    match pictures.get_mut(name) {
        Some(p) => {
            p.image.set_data(w, h, false, format, &data);
            p.texture.update(&p.image);
        }
        None => {
            let image = Image::create_from_data(w, h, false, format, &data).expect("image");
            let texture = ImageTexture::create_from_image(&image).expect("texture");
            pictures.insert(name, Picture { image, texture, shown: Vec::new() });
        }
    }
}

/// The cells of a picture of four 16-bit floats a cell, where the image has them: to be painted there, not copied to it.
fn cells_of(image: &mut Gd<Image>, many: usize) -> &mut [[u16; 4]] {
    assert!(image.get_format() == Format::RGBAH && image.get_data_size() == many as i64 * 8);
    // SAFETY: that is as large as it is, and nobody else has the image while the world paints.
    unsafe {
        let at = godot::sys::interface_fn!(image_ptrw)(image.obj_sys());
        std::slice::from_raw_parts_mut(at.cast::<[u16; 4]>(), many)
    }
}

fn raw(floats: &[f32]) -> &[u8] {
    unsafe { std::slice::from_raw_parts(floats.as_ptr() as *const u8, floats.len() * 4) }
}

/// Four numbers as the nearest 16-bit ones: a cell of a picture. Where the processor can do it, by one instruction, for
/// some hundred thousand cells are painted a second.
#[cfg(target_arch = "aarch64")]
#[inline]
fn halves(cell: [f32; 4]) -> [u16; 4] {
    use std::arch::aarch64::*;
    // SAFETY: every processor of this kind has these, and both are as large as what they are read from.
    unsafe {
        let most = vdupq_n_f32(65504.);
        let cell = vmaxq_f32(vminq_f32(vld1q_f32(cell.as_ptr()), most), vnegq_f32(most));
        let out: uint16x4_t;
        std::arch::asm!("fcvtn {0:v}.4h, {1:v}.4s", out(vreg) out, in(vreg) cell, options(pure, nomem, nostack));
        std::mem::transmute(out)
    }
}

#[cfg(not(target_arch = "aarch64"))]
fn halves(cell: [f32; 4]) -> [u16; 4] {
    cell.map(half)
}

/// A 32-bit float as the nearest 16-bit one.
#[cfg(any(test, not(target_arch = "aarch64")))]
fn half(x: f32) -> u16 {
    let bits = x.to_bits();
    let sign = ((bits >> 16) & 0x8000) as u16;
    let exp = ((bits >> 23) & 0xff) as i32;
    let man = bits & 0x007f_ffff;
    if exp == 255 {
        return sign | 0x7c00 | if man != 0 { 0x0200 } else { 0 };
    }
    let e = exp - 127 + 15;
    if e >= 31 {
        return sign | 0x7bff;
    }
    if e <= 0 {
        if e < -10 {
            return sign;
        }
        let m = (man | 0x0080_0000) >> (1 - e);
        return sign | ((m + 0x1000) >> 13) as u16;
    }
    let h = sign as u32 | ((e as u32) << 10) | (man >> 13);
    (h + ((man >> 12) & 1)) as u16
}

fn layer_of(name: &StringName) -> Option<Layer> {
    match name.to_string().as_str() {
        "soil" => Some(Layer::Soil),
        "cover" => Some(Layer::Cover),
        "pool" => Some(Layer::Pool),
        _ => None,
    }
}

/// The full size of the box that just holds a shape, from half of it.
fn full(half: [f32; 3]) -> Vector3 {
    Vector3::new(half[0] * 2.0, half[1] * 2.0, half[2] * 2.0)
}

/// See `Thing::top`, of the unbroken thing.
fn top(th: &world::things::Thing) -> Vector2 {
    th.whole.form.as_ref().map_or(Vector2::ONE, |f| Vector2::new(f.top[0], f.top[1]))
}

fn transform_of(pos: [f32; 3], rot: [f32; 4]) -> Transform3D {
    let q = Quaternion::new(rot[0], rot[1], rot[2], rot[3]);
    Transform3D::new(Basis::from_quaternion(q), Vector3::new(pos[0], pos[1], pos[2]))
}

/// Move `seen` to `now` when they differ by more than `by`. True when it moved.
fn differs(seen: &mut f32, now: f32, by: f32) -> bool {
    if (*seen - now).abs() > by || (now == 0.0) != (*seen == 0.0) {
        *seen = now;
        true
    } else {
        false
    }
}

// The signal is just a reason to run the original validity scan. It never
// deletes anything by itself. Scene-tree exits and reparents do not count.
type Departures = std::sync::Arc<std::sync::Mutex<Vec<i64>>>;
struct Departure {
    key: i64,
    pending: std::sync::Weak<std::sync::Mutex<Vec<i64>>>,
}
impl Departure {
    fn announce(&self) {
        if let Some(queue) = self.pending.upgrade() {
            queue.lock().unwrap_or_else(|e| e.into_inner()).push(self.key);
        }
    }
}
impl Drop for Departure {
    fn drop(&mut self) { self.announce(); }
}

// For integration tests, compare every skipped record and every visible
// byte with the complete walk. Disabled in ordinary runs.
fn checking_frames() -> bool {
    static VERIFY: std::sync::OnceLock<bool> = std::sync::OnceLock::new();
    *VERIFY.get_or_init(|| std::env::var_os("PW_CHECK_FRAMES").is_some())
}

/// The liquid in the air that is a body of it and no drip, as far as it is in the picture, twelve numbers each: where it
/// is, its stuff; how wide a ball of it is, 0, 0, 0; the way it goes, and a number of its own, 0..1. The largest, where there is
/// more than a picture shows.
fn blobs(sim: &world::World, sight: &frame::Sight) -> PackedFloat32Array {
    const MOST: usize = 1500;
    let mut seen: Vec<&world::Spray> = sim.spray.iter()
        .filter(|p| sim.table.get(p.stuff).phase == world::stuff::Phase::Liquid && !p.drips(&sim.table) && sight.of(p.at, 0.3) == Some(true))
        .collect();
    if seen.len() > MOST {
        seen.sort_by(|a, b| b.kg.total_cmp(&a.kg).then(a.seed.cmp(&b.seed)));
        seen.truncate(MOST);
    }
    let mut out = Vec::with_capacity(seen.len() * 12);
    for p in seen {
        out.extend_from_slice(&p.at);
        out.extend([p.stuff as f32, (p.kg * 0.00024).cbrt().clamp(0.03, 0.3), 0., 0., 0.]);
        out.extend_from_slice(&p.vel);
        out.push((p.kg * 61.8034).rem_euclid(1.));
    }
    PackedFloat32Array::from(out)
}
