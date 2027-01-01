//! The world: one set of rules for everything in it. See WORLD.md.
//!
//! `World` is the whole interface. Outside code builds a world, steps it, reaches into it with a hand
//! (`give`, `push`) and reads what it looks like. It never changes a place directly.
//!
//!   stuff   the table of what things are made of
//!   place   anything that holds stuff and quantities, and the rules that act on places
//!   ground  the grid of cells: soil, pool and cover, one on another
//!   drift   what lies on it in a soft blanket: snow
//!   air     the air over the ground, moved by the wind
//!   gas     what is in the air where it is not just air: smoke under a roof, fog in a hollow
//!   sky     hour, sun, cloud, rain, wind
//!   clouds  what hot air and steam gather into over a place, and what comes down out of that
//!   things  the separate bodies: a plank, a rock, a trough
//!   touch   things meeting the air, the ground, the sky, flames and each other
//!   shine   what is hot warms what it faces across a gap
//!   charge  electric contacts, current, heat and the way down into the earth
//!   bodies  how things move and hit (the physics library, behind one door)
//!   holds   what holds what up
//!   breaks  knocks, shattering, coming loose, falling down

pub mod air;
mod aside;
pub mod math;
pub mod bodies;
mod bites;
mod breaks;
pub mod building;
pub mod opening;
mod landing;
mod lodging;
pub use landing::Landing;
mod bearing;
mod bedding;
mod bends;
mod bows;
mod flights;
mod joints;
mod jolt;
pub mod cells;
pub use flights::Impact;
mod charge;
pub mod clouds;
mod fields;
pub mod folk;
mod turning;
mod magnets;
pub use fields::{Field, Work};
pub mod gas;
pub mod ground;
pub mod heard;
pub mod holds;
pub mod hull;
mod facet;
mod cuts;
pub mod rifts;
mod seam;
pub use seam::Seam;
pub mod shear;
pub use cuts::Cut;
pub mod place;
mod coats;
pub mod sky;
mod storm;
pub mod stow;
mod frost;
mod melts;
pub mod drift;
mod firn;
mod steam;
pub mod stuff;
pub mod things;
pub mod turf;
mod spray;
mod springs;
mod statics;
mod strewn;
mod sharing;
mod sums;
mod ways;
mod weigh;
pub use spray::{Spray, DROP};
mod hollows;
mod isle;
mod banks;
mod terrain;
mod soils;
mod mud;
mod frozen;
mod slick;
mod feet;
mod clods;
mod heaps;
mod lumps;
pub use terrain::grain;
pub use clods::cloddy;
mod crater;
mod blast;
mod shade;
mod shine;
mod aero;
mod touch;
pub mod trace;
mod vessel;
mod palm;
mod giant;
mod thrift;
mod voxels;
mod wafts;
mod brands;
mod water;
mod pace;
pub mod squares;
pub mod view;
pub mod vast;

use rapier3d::math::Vector as V;

use air::Air;
use bodies::{Bodies, Touch, STEP};
use ground::{Ground, Layer};
use holds::Holds;
use pace::{AIR, LAND, WATER};
use sky::Sky;
use stuff::{StuffId, Table};
use things::{Spec, Thing, ThingId, Things};

/// Seconds between two steps of the rules.
pub const TICK: f32 = 1.0 / 20.0;
/// Most events kept from one step; a wildfire lights hundreds of cells a second and nobody needs each one.
const EVENTS: usize = 96;

/// Something that happened at one moment, for eyes and ears.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum What {
    Ignite,
    Burnout,
    Quench,
    Snap,
    Shatter,
    Thud,
    Splash,
    Strike,
    Boil,
    Freeze,
    Melt,
    Blast,
    Turn,
}

impl What {
    pub fn name(self) -> &'static str {
        match self {
            What::Ignite => "ignite",
            What::Burnout => "burnout",
            What::Quench => "quench",
            What::Snap => "snap",
            What::Shatter => "shatter",
            What::Thud => "thud",
            What::Splash => "splash",
            What::Strike => "strike",
            What::Boil => "boil",
            What::Freeze => "freeze",
            What::Melt => "melt",
            What::Blast => "blast",
            What::Turn => "turn",
        }
    }
}

/// Something that happened in an instant, for whoever shows or sounds it.
#[derive(Clone, Copy, Debug)]
pub struct Event {
    pub what: What,
    pub at: [f32; 3],
    /// How big, 1 being a middling one of its kind. Thud: newton-seconds / 100. Snap: kilonewtons the
    /// hold stood / 3. Shatter: kilograms that broke / 10. Splash: litres / 10. Strike: charge.
    /// Blast: megajoules. All others: kilograms
    /// of what caught fire, burnt out, was put out, froze or melted.
    pub size: f32,
    pub stuff: StuffId,
}

/// Kilograms that count as a middling shatter or splash: a full bucket, a big pot.
pub(crate) const BUCKET: f32 = 10.0;

/// What a hand can put into the world.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Quantity {
    /// Kilojoules. Negative takes heat away.
    Heat,
    /// Kilograms of water.
    Water,
    Charge,
    /// Kilojoules of going.
    Motion,
}

/// Seconds the world has spent so far in each part of its work; together nearly all a `step` takes.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Spent {
    /// Moving what is loose: the physics library.
    pub moving: f64,
    /// Sorting what pressed on what, and what the knocks broke and tore loose.
    pub breaking: f64,
    /// The rules of the ground, cell by cell: weather, heat, fire, water running, growth.
    pub ground: f64,
    /// The air over it: heat, damp and smoke carried and spread.
    pub air: f64,
    /// The rules of the things: heat, water, fire, what the flames reach, what the sky sees.
    pub things: f64,
    /// Weighing what every hold carries.
    pub weighing: f64,
    /// Electric contacts and current.
    pub charge: f64,
    /// Changing the terrain and refitting the surface that things move on.
    pub terrain: f64,
    pub spray: f64,
    pub magnets: f64,
    pub phase: f64,
}

pub struct World {
    pub cell_cost: cells::Cost,
    pub table: Table,
    pub ground: Ground,
    pub air: Air,
    pub gas: gas::Gas,
    pub sky: Sky,
    pub clouds: clouds::Clouds,
    pub things: Things,
    pub holds: Holds,
    /// Kilograms of rain that have fallen so far.
    pub rained: f32,
    /// Kilograms of water a hand has put in so far.
    pub given: f32,
    /// Charge put in by hand, charge drained to earth and kJ dissipated in the skin.
    pub charge_given: f64,
    /// Charge that has come down from the sky.
    pub struck: f64,
    /// Charge separated by motion, and the joules of motion spent to separate it.
    pub induced: f64,
    pub induction_work: f64,
    magnets: magnets::Magnets,
    pub grounded: f64,
    pub joule_heat: f64,
    current: charge::Current,
    nearby: charge::Nearby,
    pub spent: Spent,
    pace: pace::Pace,
    pub field_work: Work,
    pub spray: Vec<Spray>,
    /// The things that carry water.
    vessels: Vec<ThingId>,
    fields: fields::Fields,
    wafts: wafts::Wafts,
    notches: Vec<cuts::Notch>,
    strokes: Vec<cuts::Stroke>,
    rifts: Vec<rifts::Rift>,
    /// How many of them there ever were.
    riven: u32,
    /// See `turfs()`.
    turfs: u32,
    /// Planes cut so far.
    cuts: u32,
    joints: joints::Joints,
    /// What is bent now, what leans in the wind, the lengths there are of what bends, what pulled at what stands in the last
    /// step, and what was tried in vain (`springs.rs`).
    stems: Vec<springs::Stem>,
    masts: Vec<springs::Mast>,
    limbs: std::collections::HashSet<(ThingId, u32)>,
    tugs: Vec<(ThingId, rapier3d::math::Vector, rapier3d::math::Vector)>,
    tried: std::collections::HashMap<(ThingId, u32), u64>,
    folk: folk::Folk,
    /// Blows on what stands that have not run through all of it yet.
    jolts: Vec<jolt::Jolt>,
    /// By the number of the thing.
    sways: Vec<jolt::Sway>,
    /// How far what is loose is seen off its place with what it lies on, shifted and turned.
    rides: std::collections::BTreeMap<ThingId, [rapier3d::math::Vector; 2]>,
    pub flow_work: Work,
    impacts: Vec<Impact>,
    passing: Vec<(ThingId, Vec<ThingId>)>,
    /// What is running out from where it was let loose, and the bowls that are opening under it.
    waves: Vec<blast::Wave>,
    /// What they have for whom, one for each thing, that it has yet to feel.
    blows: Vec<blast::Met>,
    pits: Vec<crater::Pit>,
    /// What a hand has dug out and still holds, by its stuff.
    hand: std::collections::BTreeMap<StuffId, hollows::Handful>,
    isle: Option<isle::Isle>,
    /// The step loose pieces were last holed in, and how many.
    bored: (u64, u32),
    /// The same of things that went to bits, and what waits to.
    bits: (u64, u32),
    breaking: std::collections::VecDeque<(breaks::Knock, f32, u32)>,
    /// The bits that lie on the ground as they fell, what has lain longest first, and how often each number had been given.
    lain: Vec<(things::ThingId, u32)>,
    thrift: thrift::Thrift,
    /// By the number of the thing, blank between times: whether it is still to be gone through, and where in a list it is.
    waiting: Vec<bool>,
    slots: Vec<usize>,
    bodies: Bodies,
    touches: Vec<Touch>,
    /// What loose things lying on a held thing press on it with, by thing: kilonewtons, and the same times
    /// the x and the z of where they lie.
    pressed: Vec<[f32; 3]>,
    bearing: bearing::Bearing,
    bedding: bedding::Bedding,
    events: Vec<Event>,
    flames: Vec<place::Flame>,
    // Keep the last complete tick visible while the next one gathers flames.
    visible_flames: Vec<place::Flame>,
    bins: Vec<Vec<u32>>,
    shades: shade::Shade,
    shine: shine::Shine,
    palm: palm::Palm,
    /// What a hand has hold of for the coming step: a thing, where it is pulled to, newtons at most.
    pulled: Option<(ThingId, [f32; 3], f32)>,
    /// What the things that knocked held things out of their way in this step of motion are owed.
    backs: Vec<breaks::Back>,
    landings: landing::Watch,
    building: building::Arrival,
    stow: stow::Stow,
    vast: vast::Vast,
    begun: bool,
    shaded: bool,
    rng: u32,
    owed: f32,
    /// For how many ticks each thing was looked at in the last one (`touch`).
    looked: Vec<u32>,
    /// What has lain where it lies since long before the world began (`strewn`).
    lying: Vec<ThingId>,
    steps: u64,
    ticks: u64,
    /// Two in every step, one before its motion and one after: when to look whether anything is back that was worked out
    /// beside the world.
    beat: u64,
}

impl World {
    /// How many loose bodies move, or have yet to come to rest.
    /// How much there is of what costs: things, loose ones, awake ones, crumbs in the air, flames, squares where water runs.
    pub fn census(&self) -> [usize; 6] {
        [self.things.len(), self.things.motion.len(), self.awake(), self.spray.len(), self.visible_flames.len(), self.ground.awake().count()]
    }

    pub fn awake(&self) -> usize {
        self.bodies.awake()
    }

    /// A flat world of `w` × `h` cells of plain soil under a mild sky.
    pub fn new(w: usize, h: usize, cell: f32, seed: u32) -> World {
        trace::aloud();
        let table = Table::built_in();
        let sky = Sky::new(seed);
        let dirt = table.id("dirt");
        let ground = Ground::new(&table, w, h, cell, dirt, sky.temp);
        let air = Air::new(w, h, cell, sky.temp, sky.humid);
        World {
            gas: gas::Gas::new(&table),
            table,
            pace: pace::Pace::new(ground.squares()),
            ground,
            air,
            sky,
            clouds: Default::default(),
            things: Things::building(),
            holds: Holds::default(),
            rained: 0.0,
            given: 0.0,
            charge_given: 0.0,
            struck: 0.0,
            induced: 0.,
            induction_work: 0.,
            magnets: magnets::Magnets::default(),
            grounded: 0.0,
            joule_heat: 0.0,
            current: charge::Current::default(),
            nearby: charge::Nearby::default(),
            spent: Spent::default(),
            fields: fields::Fields::default(),
            wafts: Default::default(),
            notches: Vec::new(),
            strokes: Vec::new(),
            rifts: Vec::new(),
            riven: 0,
            turfs: 0,
            cuts: 0,
            joints: joints::Joints::default(),
            stems: Vec::new(),
            masts: Vec::new(),
            limbs: Default::default(),
            tugs: Vec::new(),
            tried: Default::default(),
            folk: Default::default(),
            jolts: Vec::new(),
            sways: Vec::new(),
            rides: Default::default(),
            flow_work: Work::default(),
            cell_cost: cells::Cost::default(),
            impacts: Vec::new(),
            passing: Vec::new(),
            waves: Vec::new(),
            blows: Vec::new(),
            pits: Vec::new(),
            hand: Default::default(),
            isle: None,
            bored: (0, 0),
            bits: (0, 0),
            breaking: Default::default(),
            lain: Vec::new(),
            thrift: Default::default(),
            waiting: Vec::new(),
            slots: Vec::new(),
            field_work: Work::default(),
            spray: Vec::new(),
            vessels: Vec::new(),
            bodies: Bodies::new(),
            touches: Vec::new(),
            pressed: Vec::new(),
            bearing: bearing::Bearing::default(),
            bedding: bedding::Bedding::default(),
            events: Vec::new(),
            flames: Vec::new(),
            visible_flames: Vec::new(),
            bins: Vec::new(),
            shades: Default::default(),
            shine: Default::default(),
            palm: Default::default(),
            pulled: None,
            backs: Vec::new(),
            landings: Default::default(),
            building: Default::default(),
            stow: Default::default(),
            vast: Default::default(),
            begun: false,
            shaded: false,
            rng: seed.wrapping_mul(2654435761).max(1),
            owed: 0.0,
            looked: Vec::new(),
            lying: Vec::new(),
            steps: 0,
            ticks: 0,
            beat: 0,
        }
    }

    /// Let `dt` seconds pass. Things move sixty times a second; the rules act twenty times a second, a
    /// third of them with each step of motion, so that no step is the heavy one.
    pub fn step(&mut self, dt: f32) {
        self.begin();
        self.owed += dt.min(0.25);
        let mut told = self.events.len();
        while self.owed >= STEP - 1e-6 {
            self.owed -= STEP;
            self.steps += 1;
            self.things.pass();
            self.ground.land.births.begin_step();
            if self.building.busy() { self.admit(); }
            self.run_rifts();
            self.part_ways();
            self.thrift();
            self.late_bits();
            self.magnetic_forces();
            self.balance();
            { let _work = trace::work(trace::Breaking, "waves", 0); self.run_waves(); }
            { let _work = trace::work(trace::Terrain, "pits", 0); self.open_pits(); }
            { let _work = trace::work(trace::Moving, "fields", 0); self.update_fields(); }
            self.answers();
            if self.steps % 64 == 0 { self.holds.tidy(); }
            self.run_stow();
            { let _work = trace::work(trace::Breaking, "jolts", 0); self.run_jolts(); }
            { let _work = trace::work(trace::Spray, "fly", self.spray.len()); self.fly(); }
            { let _work = trace::work(trace::Terrain, "isle", 0); self.run_isle(); }
            self.mire();
            { let _work = trace::work(trace::Terrain, "terrain", 0); self.terrain(); }
            self.mud_runs();
            { let _work = trace::work(trace::Terrain, "footing", 0); self.footing(); }
            self.tread();
            self.run_folk();
            { let _work = trace::work(trace::Moving, "motion", self.bodies.awake()); self.motion(); }
            self.run_stems();
            self.lean();
            self.answers();
            { let _work = trace::work(trace::Moving, "swing", 0); self.swing(); }
            self.tick(self.steps % 3);
            for e in self.events.get(told..).unwrap_or_default().iter().filter(|e| matches!(e.what, What::Shatter | What::Snap)) { self.gas.hears(e.at); }
            told = self.events.len();
            self.feel();
            // Include writes after the second half (objects, flames) and after air transport.
            self.notice(true);
        }
        self.pulled = None;
    }

    /// Where somebody has changed something since the last time. With `rouse` it is looked at in the next tick; without, it was
    /// the look itself.
    fn notice(&mut self, rouse: bool) {
        let World { ground: g, air: a, pace, steps, .. } = self;
        let squares = g.squares();
        let mut there = |parts: &[usize], at: usize| {
            parts.iter().for_each(|&part| pace.changed[part][at] = *steps);
            if rouse { pace.rouse(at, *steps); }
        };
        g.pool.marked(squares, |at| there(&[LAND, WATER], at));
        for layer in [&mut g.soil, &mut g.cover] {
            layer.marked(squares, |at| there(&[LAND], at));
        }
        for part in [&mut a.temp, &mut a.vapor, &mut a.smoke, &mut a.glow] {
            part.marked(squares, |at| there(&[AIR], at));
        }
        for look in [&mut g.height, &mut g.open, &mut g.green] {
            look.marked(squares, |at| there(&[LAND], at));
        }
        g.lie.marked(squares, |at| pace.changed[LAND][at] = *steps);
    }

    /// The rules of the ground, for some of the squares whose turn it is.
    fn look(&mut self, some: std::ops::Range<usize>) {
        let World { table: t, ground, air, sky, pace, events, flames, rained, shine, steps, .. } = self;
        let squares = ground.squares();
        shine.squares.resize(squares.all(), false);
        // A small shower on one square falls below the precision of a
        // whole city's running total. Round once per pass, not per roof.
        let mut rainfall = 0f64;
        for k in some {
            let (at, ticks) = (pace.due[k].at, pace.due[k].ticks);
            let columns = || squares.rows(at).flatten();
            let grow = pace.grows(at).map(|n| TICK * n as f32);
            let dt = TICK * ticks as f32;
            let weather = pace.weather(pace.due[k].elapsed, ticks);
            if *steps == 1 || *steps == 2 {
                pace.patches[at] = ground.uniform(at, t);
                pace.grouped[at] = pace.rest > 1 && !air.drawn(at) && pace.patches[at] != 0;
            }
            let (fell, change) = if pace.grouped[at] {
                let (rain, change, keep) = ground.grouped(at, pace.patches[at], t, &weather, air, dt, grow, events, flames);
                pace.grouped[at] = keep;
                (rain, change)
            } else {
                let result = ground.meet(columns(), t, &weather, air, dt, events, flames);
                if let Some(dt) = grow { ground.grow(columns(), t, sky.sun, dt); }
                result
            };
            rainfall += f64::from(fell);
            shine.squares[at] = std::mem::take(&mut ground.glows);
            pace.due[k].change = change;
            pace.changes(at, *steps);
        }
        *rained += rainfall as f32;
        self.notice(false);
    }

    /// One third of a step of the rules. First the sky, the weather on the ground and what the first half
    /// of the ground and the air pass between them; then the other half, so that no step has all of it, the things, their flames and what they carry; last what runs
    /// over the ground and through the air, and what grows. The step is counted when all three are done.
    fn tick(&mut self, third: u64) {
        let mut at = std::time::Instant::now();
        let mut lap = || {
            let now = std::time::Instant::now();
            let took = (now - at).as_secs_f64();
            at = now;
            took
        };
        let dt = TICK;
        match third {
            1 => {
                self.sky.step(dt);
                self.air.wind = self.sky.wind;
                self.air.gust = self.sky.gust;
                self.air.rain = self.sky.wets();
                self.air.fields(&self.ground, &self.fields, dt);
                self.air.shoved(&self.ground, dt);
                self.spent.air += lap();
                if !self.shaded && self.ticks % 10 == 0 {
                    self.shade();
                }
                self.spent.things += lap();
                if let Some(amount) = self.sky.discharge(dt) {
                    self.strike(amount);
                }
                self.cloud_turn(dt);
                self.conduct();
                self.spent.charge += lap();
                self.shine();
                self.spent.things += lap();
                self.notice(true);
                self.pace.begin(self.ticks, self.steps, &self.sky, &self.ground.near);
                self.flames.clear();
                self.look(0..self.pace.half);
                self.spent.ground += lap();
            }
            2 => {
                self.notice(true);
                self.look(self.pace.half..self.pace.due.len());
                self.spent.ground += lap();
                self.ground.turn_aside(&self.table, &mut self.air, dt, &mut self.events, &mut self.flames);
                self.melt(dt);
                self.spent.ground += lap();
                self.wedge();
                self.spent.phase += lap();
                let phase = self.spent.phase;
                self.things_meet();
                self.gas.flames(&mut self.flames);
                self.flames_reach(dt);
                std::mem::swap(&mut self.flames, &mut self.visible_flames);
                self.spent.things += (lap() - (self.spent.phase - phase)).max(0.);
                self.settle();
                self.spent.weighing += lap();
            }
            _ => {
                self.lodge();
                // Include the last move of a square that goes to sleep this tick.
                for at in self.ground.awake() {
                    self.pace.changed[WATER][at] = self.steps;
                    self.pace.grouped[at] = false;
                }
                self.fill_up();
                self.ground.run_under(&self.table, self.sky.temp - 6.0, dt, &self.fields);
                self.ground.seep(&self.table);
                self.wash();
                for at in self.ground.awake().chain(self.ground.fringe().iter().copied()) {
                    self.pace.changed[WATER][at] = self.steps;
                    self.pace.grouped[at] = false;
                }
                if self.ticks % 10 == 0 {
                    self.mend();
                }
                self.spent.ground += lap();
                self.notice(true);
                self.air.blow(dt);
                self.pace.parcels();
                self.air.step(self.ground.squares(), &mut self.pace.due, self.sky.temp, self.sky.humid, dt);
                if self.ticks == 0 {
                    // A new scene starts with its first half second of growth. In
                    // particular this decides what lies between a body and the soil.
                    self.notice(true);
                    self.ground.grow(self.ground.in_use(), &self.table, self.sky.sun, dt * 10.);
                    // Sprouts within a shared patch started alike. Growing
                    // them does not constitute an external disturbance.
                    self.notice(false);
                }
                self.pace.end(self.steps);
                self.snows(dt);
                self.wafts();
                self.brands(dt);
                self.gases(dt);
                self.spent.air += lap();
                if self.events.len() > EVENTS * 4 {
                    let drop = self.events.len() - EVENTS * 4;
                    self.events.drain(..drop);
                }
                self.ticks += 1;
            }
        }
    }

    /// Global values that can change wind everywhere, independently of local writes.
    pub fn wind_key(&self) -> [f32; 5] {
        self.air.wind_key()
    }

    /// The picture follows each part of the rules as it finishes.
    pub fn motion_steps(&self) -> u64 {
        self.steps
    }

    /// How many steps of the rules have run.
    pub fn ticks(&self) -> u64 {
        self.ticks
    }

    /// Put a thing into the world. One that is held joins whatever it touches that is already there, so
    /// put a whole building in before the next step.
    pub fn add(&mut self, spec: Spec) -> ThingId {
        let id = self.things.add(&self.table, &spec, self.sky.temp);
        if spec.vessel > 0. && !self.vessels.contains(&id) {
            self.vessels.push(id);
        }
        if self.begun {
            self.embody(id);
            self.holds.join(id, &self.things, &self.ground);
            self.shaded = false;
        }
        id
    }

    pub fn thing(&self, id: ThingId) -> Option<&Thing> {
        self.things.get(id)
    }

    /// Every thing that moves as one with this one, itself among them: a thing that stands or lies alone
    /// is alone; the parts of a loose table come together.
    pub fn moves_with(&self, id: ThingId) -> Vec<ThingId> {
        match self.things.get(id) {
            Some(th) if th.free => th.body.map_or(vec![id], |b| self.bodies.members(b)),
            Some(_) => vec![id],
            None => Vec::new(),
        }
    }

    /// Kilograms of all that moves as one with a thing; of itself alone while it stands. 0 for no such thing.
    pub fn weight_with(&self, id: ThingId) -> f32 {
        self.things.get(id).map_or(0.0, |th| self.heft(th))
    }

    /// What pressed on a thing, or on anything that moves as one with it, in the last step of motion:
    /// the other thing (`None`: the ground) and the newton-seconds that passed between them.
    pub fn touching(&self, id: ThingId) -> Vec<(Option<ThingId>, f32)> {
        let lot = self.moves_with(id);
        let mut out = Vec::new();
        for t in &self.touches {
            match (t.a.is_some_and(|a| lot.contains(&a)), t.b.is_some_and(|b| lot.contains(&b))) {
                (true, false) => out.push((t.b, t.impulse)),
                (false, true) => out.push((t.a, t.impulse)),
                _ => {}
            }
        }
        out
    }

    /// Take a thing out of the world, as if it had never been there. What it held up comes loose.
    pub fn remove(&mut self, id: ThingId) {
        self.end(id);
    }

    /// How near a held thing is to giving way: what it carries over what its holds can stand. 1: at the limit.
    pub fn strain(&self, id: ThingId) -> f32 {
        self.holds.strain.get(id as usize).copied().unwrap_or(0.0)
    }

    /// Kilograms of water in the world now: on and in the ground, in things, and in the air. Of what is under the skin
    /// of the ground only what went there or came from there since the beginning.
    pub fn water(&self) -> f32 {
        // Itself, and what its own lines make of it that is solid.
        let water = self.table.water;
        let solid = |s: StuffId| self.table.get(s).phase == stuff::Phase::Solid;
        let is: Vec<StuffId> = self.table.get(water).lines.iter().map(|l| l.into).filter(|&s| solid(s)).chain([water]).collect();
        // Grams of vapour still count alongside tonnes of soil and water.
        let carried = |p: &place::Place| {
            let mut kg = p.water as f64;
            if is.contains(&p.stuff) {
                kg += p.mass as f64;
            }
            if is.contains(&p.ash_of) {
                kg += p.ash as f64;
            }
            kg
        };
        let on = || self.ground.in_use();
        let mut kg: f64 = on().map(|i| self.air.vapor[i] as f64).sum::<f64>() + self.clouds.water();
        kg += self.table.get(water).lines.iter().map(|l| self.gas.mass(l.into) as f64).sum::<f64>();
        let flies = |p: &spray::Spray| if p.stuff == water { p.kg } else { p.wet * self.table.get(p.stuff).soak * p.kg };
        kg += self.ground.below + self.spray.iter().map(|p| flies(p) as f64).sum::<f64>();
        kg += self.pits.iter().map(|p| p.water() as f64).sum::<f64>();
        kg += self.ground.caved() + self.hand.values().map(|h| f64::from(h.water)).sum::<f64>();
        for layer in [&self.ground.soil, &self.ground.cover, &self.ground.pool] {
            kg += on().map(|i| carried(&layer[i])).sum::<f64>();
        }
        kg += self.ground.aside.values().map(carried).sum::<f64>();
        kg += self.ground.drift.all(self.table.get(water).flakes);
        let grown = |th: &things::Thing| th.turf.iter().flat_map(|t| &t.tufts).map(|t| carried(&t.place)).sum::<f64>();
        (kg + self.things.iter().map(|th| carried(&th.place) + grown(th)).sum::<f64>()) as f32
    }

    /// Ground water comes up at a point, `litres` every second.
    pub fn spring(&mut self, x: f32, z: f32, litres: f32) {
        if let Some(i) = self.ground.at(x, z) {
            self.ground.springs.push((i, litres));
        }
    }

    /// What a ray first meets: the point, and which thing it is (`None`: the ground).
    /// `dir` need not be a unit vector.
    pub fn ray(&self, from: [f32; 3], dir: [f32; 3]) -> Option<([f32; 3], Option<ThingId>)> {
        let len = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt();
        if len <= 0.0 {
            return None;
        }
        let d = [dir[0] / len, dir[1] / len, dir[2] / len];
        let along = |s: f32| [from[0] + d[0] * s, from[1] + d[1] * s, from[2] + d[2] * s];
        let under = |s: f32| {
            let p = along(s);
            self.ground.at(p[0], p[2]).is_some() && self.ground.inside(p)
        };
        let step = self.ground.cell * 0.5;
        let ground = (0..(400.0 / step) as usize).map(|k| k as f32 * step).find(|&s| under(s)).map(|s| {
            // Somewhere on the last stretch: halve it down to a tenth of a millimetre.
            (0..12).fold(((s - step).max(0.), s), |(over, in_it), _| {
                let mid = 0.5 * (over + in_it);
                if under(mid) { (over, mid) } else { (mid, in_it) }
            }).1
        });
        if let Some((far, id)) = self.bodies.ray(from, d, ground.unwrap_or(400.0)) {
            return Some((along(far), Some(id)));
        }
        let p = along(ground?);
        let y = if self.ground.hollow_near(p[0], p[2]) { p[1] } else { self.ground.height_at(p[0], p[2]) };
        Some(([p[0], y, p[2]], None))
    }

    /// Everything that happened since the last call.
    pub fn drain_events(&mut self) -> Vec<Event> {
        let mut told = std::mem::take(&mut self.events);
        if self.is_vast() { told.retain(|e| !matches!(e.what, What::Thud | What::Shatter | What::Snap) || !self.just_back(e.at)); }
        told
    }

    /// The hand: put an amount of a quantity into everything within `radius` of a point, shared by size.
    /// Ground counts when its surface is about that near the point, so a point up on a roof heats the roof.
    pub fn give(&mut self, q: Quantity, at: [f32; 3], radius: f32, amount: f32) {
        if q == Quantity::Motion {
            self.give_to(q, None, at, radius, amount, [0., 1., 0.]);
            return;
        }
        if self.spread(q, at, radius, amount, self.sky.temp, false) && q == Quantity::Water {
            self.given += amount;
        }
        if q == Quantity::Heat { self.gas.heat(at, radius, 0.3 * amount); }
    }

    /// The hand: hold on to a loose thing and pull it toward a point, with `strength` newtons at most, for
    /// the coming `step` only; a hand that keeps hold asks again before every step. It is a force like the
    /// wind's: what is too heavy for it is not lifted, only dragged or rolled, and what it carries knocks
    /// against whatever is in the way. False when there is no such thing or something still holds it.
    pub fn pull(&mut self, id: ThingId, to: [f32; 3], strength: f32) -> bool {
        let loose = self.things.get(id).is_some_and(|th| th.free);
        if loose {
            self.pulled = Some((id, to, strength.max(0.0)));
        }
        loose
    }

    /// The hand: a sudden push, in newton-seconds, on every thing within `radius` of a point, there where it is within it.
    /// It is a knock like any other: it can shatter a thing or tear it loose. How many it reached.
    pub fn push(&mut self, at: [f32; 3], radius: f32, impulse: [f32; 3]) -> usize {
        self.blow_drift(at, radius, impulse);
        self.blow_litter(at, radius, impulse);
        self.blow_air(at, radius, impulse);
        let (at, all) = (V::from(at), V::from(impulse).length());
        if all <= 0. {
            return 0;
        }
        let dir = V::from(impulse) / all;
        // Whom it lands on, how far off and where; what moves as one with that, and how heavy it is.
        let mut hit = Vec::new();
        for th in self.things.iter() {
            let near = V::from(th.nearest(at.into()));
            let (far, mid) = (near.distance(at), V::from(th.pos));
            if far <= radius {
                // The middle of what it has of it: with one no wider than a finger where that is, with one that takes
                // all of it in its own middle.
                let spot = near + (mid - near) * ((radius - far) / mid.distance(near).max(1e-6)).min(1.);
                hit.push((th.id, far, spot, th.body.filter(|_| th.free), self.heft(th).max(0.05)));
            }
        }
        // It is over once what it lands on first is out of its way. What is lighter goes no faster than that.
        let Some(first) = hit.iter().min_by(|a, b| a.1.total_cmp(&b.1)).map(|h| h.4) else { return 0 };
        let on = |heft: f32| all * (heft / first).min(1.);
        // What is loose is pushed first: all that moves as one is given it once, shared out by weight, and parts where
        // its holds cannot pass it on. Then the knock tries every thing it landed on: what stands is thrown by the knock
        // itself if that tears it loose.
        // Each thing occurs once in this scan. If every moving body has just one part,
        // the scan itself is the order of the blows. Keep both roundings of the mass share.
        if hit.iter().all(|h| h.3.is_none_or(|b| self.bodies.alone(b))) {
            for &(id, _, spot, body, heft) in &hit {
                let Some(body) = body else { continue };
                let part = self.things.get(id).unwrap().mass().max(0.05);
                self.bodies.strike(body, dir * (on(heft) * part / part), spot);
                self.sync(&[id]);
            }
        } else {
            // Only the parts in reach count. Add their masses in encounter order.
            let kg = |id: ThingId| self.things.get(id).unwrap().mass().max(0.05);
            let mut weights = std::collections::HashMap::new();
            for &(id, _, _, body, _) in &hit {
                if let Some(body) = body {
                    *weights.entry(body.key()).or_insert(0_f32) += kg(id);
                }
            }
            let pushes: Vec<(ThingId, V, V)> = hit.iter().filter_map(|&(id, _, spot, body, heft)| {
                let lot = weights[&body?.key()];
                Some((id, dir * (on(heft) * kg(id) / lot), spot))
            }).collect();
            self.shove(&pushes);
        }
        let reached = hit.len();
        for (id, _, _, _, heft) in hit {
            let size = on(heft);
            self.knocked(breaks::Knock { id, dir: dir.into(), speed: size / heft, impulse: size, felt: size, ..Default::default() });
        }
        reached
    }

    /// Set how wet one cell starts: its soil and what grows on it, 0..1. What grows there has stood in
    /// soil that wet, and is that green.
    pub fn set_wet(&mut self, i: usize, wet: f32) {
        let t = &self.table;
        for p in [&mut self.ground.soil[i], &mut self.ground.cover[i]] {
            if !p.is_empty() {
                p.water = wet.clamp(0.0, 1.0) * p.water_room(t);
            }
        }
        self.ground.green[i] = if self.ground.cover[i].is_empty() { 0.0 } else { ground::lush(wet) };
    }

    /// Lay a stuff on one layer of one cell. For building a scene.
    pub fn lay(&mut self, layer: Layer, stuff: StuffId, i: usize, amount: f32) {
        let temp = self.sky.temp;
        match layer {
            Layer::Soil => self.ground.set_soil(&self.table, i, stuff, temp),
            Layer::Cover => self.ground.set_cover(&self.table, i, stuff, amount, temp),
            Layer::Pool => self.ground.set_pool(&self.table, i, stuff, amount, temp),
        }
    }
}
