//! Rule 6 in motion: what cannot stand it, breaks. Things move, knock into each other, shatter, come loose
//! and fall; what stood on them follows. Loose things still joined to each other move as one, and part
//! where a knock is more than their joints can pass on.

use crate::bodies::{Body, Touch, STEP};
use crate::holds::{other_end, Holds, Parted};
use crate::hull::Hull;
use crate::place::Place;
use crate::stuff::NONE;
use crate::things::{rotate, Thing, ThingId};
use crate::weigh::{Gave, Scene};
use crate::{Event, What, World};
use rapier3d::math::{Matrix, Vector as V};

/// Seconds a knock lasts: its impulse over this time is the force that tries what holds a thing.
pub(crate) const KNOCK: f32 = 0.04;
/// What the cold takes of the blow a thing stands, at the most; so brittle (`Place::crisp`) what never broke before breaks, and
/// so many metres per second it then stands at the start.
const FROZEN: f32 = 0.7;
const SNAPS: f32 = 0.3;
const STIFFENED: f32 = 26.;
/// Cubic metres. A piece smaller than this is rubble on the ground, not a thing: ten litres, a roof tile
/// or a window pane smashes to bits, a trough breaks into shards. So is a piece smaller than this that breaks again.
const SMALLEST: f32 = 0.01;
pub(crate) const GRIT: f32 = 0.1;
/// Where no rubble can lie, on a floor or up in the air, what breaks goes to bits however small it is, from half a cup
/// on: cubic metres. So many bits may be on their way at a time, and so many things may go to bits in one step; past
/// that the next goes on as it is until there is room, and past half of it each goes to two. The share of the speed it
/// was hit with that they fly apart at, at the most.
const BIT: f32 = 1e-4;
const BITS: usize = 300;
const SPLITS: u32 = 8;
/// So many bits lie about as they fell, and a bit shorter than that, in metres, does not.
const LAIN: usize = 400;
const SHORT: f32 = 0.12;
const BURST: f32 = 0.3;
/// How much harder a piece of a cubic metre has to be hit than the whole it came off: what gave first was the weak of it.
/// What cracks takes work by the square metre, and the smaller the piece the more square metres to a kilogram: one a
/// tenth as long has to be hit three times as fast.
const PIECE: f32 = 2.0;
/// Cubic metres a crack runs through and loses none of its force. In what is larger it has farther to run.
const RUNS: f32 = 1.;
/// How many times what it holds together with (`strong`) a stuff presses back with where something is driven into it.
const DRIVEN: f32 = 4.;
/// Metres. What is no further behind a thing than this backs it.
const NEXT: f32 = 0.1;
/// Metres over the ground up to which what stands there lets no light in under it.
const LIGHT: f32 = 0.3;
/// Metres per second a tall thin thing is set going with when nothing steadies it any more.
const TIPS: f32 = 0.5;
/// How much of the standing blocks may be worked out within one step (`Sum::cost`): half a millisecond. A fence, a tree or a
/// shed is less than that. A house of five hundred parts is twice as much and is worked out beside the world: so what
/// brings a house down runs through it a step at a time.
const EFFORT: i64 = 40_000;
/// Metres. With the ground, or water, no further than this under it, a thing lies on it: there rubble
/// can lie. Higher up, what crumbles falls first.
pub(crate) const LIES: f32 = 0.4;
/// Metres. A floor no higher than this over the ground is as good as the ground.
const THIN: f32 = 0.03;
/// Metres per second squared, in one step: how fast what holds earth back comes to bear all through it. However hard
/// a knock is, it is over before it does; only what goes on holding squeezes.
const SOFT: f32 = 0.3;
/// What carries less than this share of what the most pressed place does is not what stopped a thing.
const BEARS: f32 = 0.1;
/// Metres per second. Two things closing slower than this are pressing on each other, not knocking.
pub(crate) const PRESSING: f32 = 0.3;
/// The share of its rise, fall and turning a thing wholly under water loses in one step of motion, and of its speed
/// past the water at most.
const SLOWED: f32 = 0.05;
const SWEPT: f32 = 0.15;
/// How hard a liquid takes along what swims in it, over its density, the faces it runs against and the square of the speed.
const TAKES: f32 = 0.55;
/// Metres per second past the water it lies in, from where on a thing takes it along.
const STIRS: f32 = 0.1;
/// Steps of the rules a new scene is given to settle before its holds are held to what they can carry.
pub(crate) const SETTLED: u64 = 20;
/// How big an event is told as: 1 is a middling one. A thud of this many newton-seconds (twenty kilograms
/// landing at five metres a second), a snapped hold that stood this many kilonewtons (a table leg's joint).
const THUD: f32 = 100.0;
pub(crate) const SNAP: f32 = 3.0;
/// How briskly a hand brings what it holds to where it wants it, per second, and the share of its turning
/// a held thing loses in a step: a hand steadies what it carries.
const BRISK: f32 = 8.0;
const STEADIED: f32 = 0.15;
/// How fast soft stuff stops turning where it lies: this over its strength is the share of its turning
/// it loses in a second. Leaves stop within a step or two, thatch in a few, wood and stone hardly at all.
pub(crate) const SAG: f32 = 60.0;

/// The hardest knock a thing took in one step of motion.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct Knock {
    pub id: ThingId,
    /// What hit it. `None`: the ground, or a hand.
    pub by: Option<ThingId>,
    /// Where in the world the two met, if that is known.
    pub at: Option<[f32; 3]>,
    /// The way it was pushed.
    pub dir: [f32; 3],
    /// Metres per second the two closed at. 0 for a hand's push, which is told as `speed` and `impulse`.
    pub closing: f32,
    /// Metres per second the knock would change its speed by; what lands on something softer than itself feels less.
    pub speed: f32,
    /// The same without that. It is as loud as this. 0 for a hand's push.
    pub bare: f32,
    /// Newton-seconds.
    pub impulse: f32,
    /// Newton-seconds that really passed into it in this step of motion, and no more than `impulse`:
    /// between things wedged against each other far more passes than their closing accounts for.
    pub felt: f32,
    /// Joules that were lost wherever it ran into something loose or the ground in this step of motion, how fast it did at
    /// the most, and the kilograms of all that moved as one with it.
    pub lost: f32,
    pub fast: f32,
    pub heft: f32,
}

/// What a thing that knocked a held thing out of its way is owed: it was stopped there as by a wall.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Back {
    /// The thing that hit.
    pub to: ThingId,
    /// Newton-seconds.
    pub push: [f32; 3],
    /// Metres per second the two closed at.
    pub closing: f32,
}

fn far(a: [f32; 3], b: [f32; 3]) -> f32 {
    (crate::math::square(a[0] - b[0]) + crate::math::square(a[1] - b[1]) + crate::math::square(a[2] - b[2])).sqrt()
}

impl World {
    /// The scene is built: give the ground its shape and every thing a body, and find what holds what.
    /// Called by the first step if nobody called it before.
    pub fn begin(&mut self) {
        self.begin_using(None);
    }

    pub(crate) fn begin_using(&mut self, opening: Option<&mut crate::opening::Opening>) -> bool {
        if self.begun {
            return false;
        }
        self.begun = true;
        self.things.built();
        self.ground.settled();
        self.steep();
        let reused = opening.is_some_and(|plan| plan.restore(self));
        if !reused {
            self.make_bodies();
            self.holds = Holds::find(&self.things, &self.ground);
            // What is joined together but not to the ground (a table, a cask) is loose from the start.
            self.settle();
            self.shade();
        }
        self.clear_floors(self.ground.in_use());
        self.bed_strewn();
        self.fill_first();
        self.remember();
        reused
    }

    pub(crate) fn make_bodies(&mut self) {
        self.bodies.set_ground(&self.ground);
        for id in self.things.ids() {
            self.embody(id);
        }
    }

    /// What was built or has stood a hand's breadth over the ground has kept the light from it: nothing grows there,
    /// nor at the edge of a floor.
    pub(crate) fn clear_floors(&mut self, columns: impl Iterator<Item = usize>) {
        let (cell, area) = (self.ground.cell, self.ground.area());
        for i in columns {
            let c = &self.ground.cover[i];
            if c.mass <= 0. || self.table.get(c.stuff).torn == NONE {
                continue;
            }
            let [x, y, z] = self.ground.center(i);
            let roofed = self.nearby.over(i).iter().filter_map(|&id| self.things.get(id)).any(|th| {
                let [a, b, c] = th.nearest([x, y, z]);
                let edge = if th.foot() > area { 0.5 * cell } else { 0.02 };
                crate::math::hypot(a - x, c - z) < edge && b - y < LIGHT
            });
            if roofed {
                self.ground.uproot(&self.table, i);
            }
        }
    }

    pub(crate) fn embody(&mut self, id: ThingId) {
        if let Some(th) = self.things.get_mut(id) {
            if th.free { self.ground.land.births.record(&th.shape); }
            self.nearby.put(&self.ground, th);
            let body = self.bodies.add(th);
            self.bodies.friction(body, self.table.get(th.place.stuff).friction, None);
            th.body = Some(body);
            th.weighed = th.mass();
            // A scene may edit a Thing between add and begin. Use the
            // same final state that decided whether the body is dynamic.
            if th.free || th.quiet != 0 { self.things.motion.insert(id); }
        }
    }

    /// One step of motion for everything loose, and what the knocks of that step break.
    pub(crate) fn motion(&mut self) {
        let mut any = false;
        let (mut fast, mut looked, mut loud, mut milled) = (Vec::new(), false, Vec::new(), Vec::new());
        let (mut streams, mut wakes) = (Vec::new(), Vec::new());
        let tied = self.joints.active();
        if tied { self.bind_again(); }
        self.giants();
        self.turn_about();
        let full = self.bodies.adrift() > BITS;
        for th in self.things.moving() {
            let (true, Some(b)) = (th.free, th.body) else { continue };
            if !any {
                self.bearing.begin(&self.things);
                any = true;
            }
            if th.spent {
                // As long as there is room it flies as it is.
                if full && !self.holds.seated(th.id) && self.fields.at(th.pos, th.vel, self.table.get(th.place.stuff).magnetic) != [0.; 3] {
                    milled.push(th.id);
                    continue;
                }
                self.bodies.crumble(b);
            }
            if self.holds.seated(th.id) { continue; }
            let tethered = tied && self.bodies.joined(b);
            if !tethered && self.swift(th, b) {
                let (id, spin) = (th.id, self.bodies.spin(b));
                if !std::mem::replace(&mut looked, true) {
                    self.bodies.flights();
                }
                if self.meets(id, spin.into()) {
                    fast.push((id, spin));
                    continue;
                }
                if let Some(sound) = crate::blast::Sonic::from_drag(th, th.vel.into()) {
                    loud.push((b, V::from(th.pos), sound));
                }
            }
            if self.fields.loaded() {
                let (force, moment) = self.fields.on(th, self.table.get(th.place.stuff).magnetic, self.bodies.spin(b).into());
                self.bodies.field(b, force, moment);
                self.bearing.apply(th.id, force, moment);
            }
            // The wind on it, and the liquid it lies in: lifted by as much of it as is under, slowed in
            // its rise, fall and turning, and taken along by what runs past it, the harder the faster
            // that runs past.
            let mut p: [f32; 3] = if tethered {
                let f = self.flow_on(th);
                if f.length_squared() > 1e-8 {
                    streams.push((th.id, f, f.dot(th.vel.into())));
                }
                (f + V::Y * th.place.borne(&self.table)).into()
            } else {
                th.load_at(th.vel.into()).into()
            };
            if let Some(bath) = th.bath {
                let tall = th.tall();
                let under = ((bath.top - th.base()) / (2.0 * tall).max(0.01)).clamp(0.0, 1.0);
                if under > 0.0 {
                    p[1] += bath.lift * under;
                    let past = V::new(bath.run[0] - th.vel[0], 0., bath.run[1] - th.vel[2]);
                    let slip = past.length();
                    let along = TAKES * bath.dense * th.faces(past) * STEP / th.mass().max(0.05);
                    if !tethered {
                        let push = self.bodies.drag(b, under * along.min(SWEPT), under * SLOWED, bath.run);
                        if slip > STIRS {
                            wakes.push((th.columns(&self.ground), push, [th.vel[0], th.vel[2]]));
                        }
                    }
                }
            }
            // What water bears up by most of its weight never lies quite still.
            let hangs = th.bath.is_some() && V::from(p).length() > 0.6 * 9.81 * th.mass();
            if !tethered && !hangs {
                self.bodies.bear(b, p.into());
            } else if p != [0.; 3] {
                self.bodies.force(b, p, true);
            }
            if p != [0.; 3] {
                self.bearing.apply(th.id, p.into(), V::ZERO);
            }
        }
        if !any {
            if !self.holds.compressed.is_empty() {
                self.bearing.begin(&self.things);
                self.bear();
            }
            // Nothing moves. But what shines looks out for what stands between, and finds it only in order.
            if self.shine.lit() && self.bodies.unsorted() {
                self.bodies.step(&self.ground, &mut Vec::new());
            }
            // Nothing touches anything, and what was pressed or struck goes on getting over it.
            self.touches.clear();
            for th in self.things.moving_mut() { th.quiet = th.quiet.saturating_sub(1); }
            if self.pressed.iter().any(|p| *p != [0.; 3]) {
                for p in &mut self.pressed { *p = p.map(|v| if v.abs() < 1e-4 { 0. } else { v * 0.8 }); }
                if self.fields.loaded() && self.fields.pressure_changed(&self.pressed) { self.holds.pressure_changed(&self.pressed); }
            }
            return;
        }
        self.bodies.give_way();
        for (on, push, by) in wakes {
            self.ground.shove(&self.table, &on, push, by);
        }
        for id in milled {
            self.mill(id);
        }
        self.carry();
        if !fast.is_empty() {
            let began = std::time::Instant::now();
            for &(id, spin) in &fast {
                self.fly_solid(id, spin.into());
            }
            // What stands is weighed once for all they broke.
            if self.holds.pending() { self.settle(); }
            // Sweeps and rebuilding what they hit precede the solver.
            self.spent.breaking += began.elapsed().as_secs_f64();
        }
        let mut touches = std::mem::take(&mut self.touches);
        let began = std::time::Instant::now();
        {
            let _work = crate::trace::work(crate::trace::Moving, "engine", self.bodies.awake());
            self.bodies.step(&self.ground, &mut touches);
            self.soles(&mut touches);
        }
        for (body, from, mut sound) in loud {
            if let Some((to, _, _, _)) = self.bodies.pose(body) {
                sound.along(self, from, to.into(), STEP);
            }
        }
        let stepped = std::time::Instant::now();
        self.brace(&mut touches);
        if crate::trace::debug(crate::trace::Breaking) && stepped.elapsed().as_secs_f64() > 0.004 {
            crate::trace::said!(Breaking, "brace: {:.1} ms for {} touches", stepped.elapsed().as_secs_f64() * 1000.0, touches.len());
        }
        self.bodies.field_work(&mut self.field_work);
        let moved_at = std::time::Instant::now();
        self.spent.moving += (moved_at - began).as_secs_f64();
        self.sag(&touches);
        let mut moved = false;
        for th in self.things.moving_mut() {
            th.quiet = th.quiet.saturating_sub(1);
            let (true, Some(b)) = (th.free, th.body) else { continue };
            if let Some((pos, rot, vel, still)) = self.bodies.pose(b) {
                th.was = th.vel;
                (th.pos, th.rot, th.vel, th.moved) = (pos, rot, vel, !still);
                if let Some(g) = th.cells.as_mut().filter(|g| g.earth) {
                    g.squeeze += (self.bodies.held_back(b) / STEP - g.squeeze).clamp_length_max(SOFT);
                }
                if !still {
                    self.nearby.moved(th.id);
                }
                moved |= !still;
            }
        }
        self.shaded &= !moved;
        for (id, f, before) in streams {
            if let Some(t) = self.things.get(id) {
                self.flow_work.record(before, f.dot(t.vel.into()));
            }
        }
        if tied { self.tension(); }
        if tied || !self.fields.reactions.is_empty() { self.bear_joints(); }
        let mut synced: Vec<(ThingId, [f32; 3])> = Vec::new();
        if crate::trace::debug(crate::trace::Breaking) {
            for th in self.things.iter().filter(|th| th.free) {
                if far(th.vel, th.was) > 20.0 {
                    crate::trace::said!(Breaking, "motion: #{} {} {:.1} kg, lot of {}, {:.1?} -> {:.1?} at {:.2?}", th.id, self.table.get(th.place.stuff).name, th.mass(), th.body.map_or(0, |b| self.bodies.members(b).len()), th.was, th.vel, th.pos);
                }
                synced.push((th.id, th.vel));
            }
            if self.steps % 1500 == 0 {
                for th in self.things.iter().filter(|th| th.free && th.moved) {
                    crate::trace::said!(Breaking, "up: #{} {} {:.1} kg, lot of {}, going {:.2} m/s at {:.2?}, pushed {:.1?}{}{}", th.id, self.table.get(th.place.stuff).name, th.mass(), th.body.map_or(0, |b| self.bodies.members(b).len()), far(th.vel, [0.0; 3]), th.pos, th.load_at(th.vel.into()), if th.spent { ", spent" } else { "" }, if th.bath.is_some() { ", in a bath" } else { "" });
                }
            }
        }
        let crushed = self.caught(&mut touches);
        let mut falls = self.arrive(&mut touches);
        self.blows(&touches, &mut falls, crushed);
        self.landed(falls);
        for (id, spin) in fast {
            if self.thing(id).is_some_and(|th| th.body.is_none()) {
                self.embody(id);
                self.bodies.set_spin(self.thing(id).unwrap().body.unwrap(), spin);
            }
        }
        if crate::trace::debug(crate::trace::Breaking) {
            for (id, was) in synced {
                let Some(th) = self.things.get(id) else { continue };
                let Some((_, _, vel, _)) = th.body.and_then(|b| self.bodies.pose(b)) else { continue };
                if far(vel, was) > 20.0 {
                    crate::trace::said!(Breaking, "blows: #{} {} {:.1} kg, lot of {}, {:.1?} -> {:.1?} at {:.2?}", th.id, self.table.get(th.place.stuff).name, th.mass(), th.body.map_or(0, |b| self.bodies.members(b).len()), was, vel, th.pos);
                }
            }
        }
        self.touches = touches;
        self.spent.breaking += moved_at.elapsed().as_secs_f64();
    }

    /// The hand's pull on what it holds: toward where it wants it as a spring would, checked so that it
    /// does not swing, bearing the thing's weight if it can, and never more than the hand's strength.
    fn carry(&mut self) {
        let Some((id, to, strength)) = self.pulled else { return };
        let Some((b, pos, vel)) = self.things.get(id).filter(|th| th.free).and_then(|th| Some((th.body?, th.pos, th.vel))) else { return };
        let own = self.bodies.heft(b).max(0.05);
        // What bends under it takes more to move than it weighs.
        let kg = own.max(self.stem_kg(id).min(5. * own));
        let mut f = [0, 1, 2].map(|i| kg * (BRISK * BRISK * (to[i] - pos[i]) - 2.0 * BRISK * vel[i]));
        let borne: f32 = self.bodies.members(b).into_iter().filter_map(|i| self.things.get(i)).map(|t| t.place.borne(&self.table)).sum();
        f[1] += own * 9.81 - borne;
        let size = (f[0] * f[0] + f[1] * f[1] + f[2] * f[2]).sqrt();
        if size > strength {
            f = f.map(|v| v * strength / size);
        }
        self.bodies.force(b, f, true);
        self.bearing.apply(id, f.into(), Default::default());
        self.bodies.sag(b, STEADIED);
    }

    /// What is soft sags where it lies on something, the softer the sooner: it does not roll on like a
    /// ball. Stiff stuff is left to turn as it will.
    fn sag(&mut self, touches: &[Touch]) {
        let _work = crate::trace::work(crate::trace::Moving, "sag", touches.len());
        let mut lying: Vec<ThingId> = touches.iter().flat_map(|t| [t.a, t.b]).flatten().collect();
        lying.sort_unstable();
        lying.dedup();
        for id in lying {
            let Some(th) = self.things.get(id).filter(|th| th.free) else { continue };
            let Some(b) = th.body else { continue };
            let share = (SAG / self.table.get(th.place.stuff).strong.max(1e-3) * STEP).min(0.5);
            if share > 0.01 {
                self.bodies.sag(b, share);
            }
        }
    }

    /// Only hard, unbroken pieces that cannot splinter, between a large
    /// moving weight and a fixed base. Pass the same reaction to both faces.
    fn brace(&mut self, touches: &mut [Touch]) {
        let _work = crate::trace::work(crate::trace::Moving, "brace", touches.len());
        use rapier3d::math::Vector;
        struct Seat {
            load: Body,
            id: ThingId,
            up: Vector,
            sum: Vector,
            faces: Vec<(usize, usize)>,
        }
        let mut seats: Vec<Seat> = Vec::new();
        for i in 0..touches.len() {
            let t = touches[i];
            let n = Vector::from(t.dir);
            let (Some(a), Some(b)) = (t.a, t.b) else { continue };
            for (id, by, up) in [(a, b, n), (b, a, -n)] {
                let Some(th) = self.things.get(id).filter(|t| t.free) else { continue };
                let s = self.table.get(th.place.stuff);
                if s.tough > 0. || s.strong < 1000. { continue; }
                if !th.body.is_some_and(|b| self.bodies.alone(b)) || Vector::from(th.vel).length() >= PRESSING { continue; }
                let Some(heavy) = self.things.get(by).filter(|t| t.free).and_then(|t| t.body) else { continue };
                if self.bodies.heft(heavy) < 50. * th.mass() { continue; }
                for j in 0..touches.len() {
                    let bottom = touches[j];
                    let (other, way) = if bottom.a == Some(id) {
                        (bottom.b, -Vector::from(bottom.dir))
                    } else if bottom.b == Some(id) {
                        (bottom.a, Vector::from(bottom.dir))
                    } else { continue };
                    if way.dot(up) < 0.995 { continue; }
                    let base = other.and_then(|id| self.things.get(id));
                    if base.is_some_and(|t| t.free) { continue; }
                    if let Some(at) = self.bodies.backed(th, heavy, way) {
                        if let Some(s) = seats.iter_mut().find(|s| s.load.with(&heavy) && s.up.dot(way) > 0.9999) {
                            s.faces.push((i, j));
                            s.sum += at;
                        } else {
                            seats.push(Seat { load: heavy, id: by, up: way, sum: at, faces: vec![(i, j)] });
                        }
                    }
                    break;
                }
            }
        }
        for s in seats {
            let count = s.faces.len() as f32;
            let level = self.things.get(s.id).filter(|_| count >= 3.).map(|t| t.rot);
            let extra = self.bodies.rest_on(s.load, s.sum / count, s.up, level) / count;
            for (i, j) in s.faces {
                touches[i].impulse += extra;
                touches[j].impulse += extra;
            }
        }
    }

    /// Sort what pressed on what into steady weight and knocks, and let the knocks do their work.
    fn blows(&mut self, touches: &[Touch], falls: &mut crate::landing::Falls, crushed: Vec<(Knock, f32)>) {
        let _work = crate::trace::work(crate::trace::Breaking, "blows", touches.len());
        self.pressed.resize(self.things.span(), [0.0; 3]);
        for p in self.pressed.iter_mut() {
            *p = p.map(|v| v * 0.8);
        }
        let mut hardest: Vec<Knock> = Vec::new();
        // The first contact fixes the order. Later contacts with that part
        // update the same slot without repeatedly walking the whole pile.
        let mut slots = std::mem::take(&mut self.slots);
        slots.resize(self.things.span(), usize::MAX);
        let (omit, flat) = self.seated(touches);
        for (i, tch) in touches.iter().chain(&flat).enumerate() {
            // A member of a turning body can be resting on its end even
            // while its middle is moving fast. Measure at the loaded point.
            let (closing, d) = (tch.closing, tch.dir);
            // What a push takes: itself times how fast the two came on in the mean, before it and after.
            let lost = if closing < PRESSING { 0. } else {
                let going = |id: Option<ThingId>| id.and_then(|id| self.things.get(id)?.body).map_or(V::ZERO, |b| self.bodies.going_at(b, tch.at.into()));
                0.5 * tch.impulse * (closing + (going(tch.a) - going(tch.b)).dot(d.into())).max(0.)
            };
            for (me, by, dir) in [(tch.a, tch.b, [-d[0], -d[1], -d[2]]), (tch.b, tch.a, d)] {
                let Some(th) = me.and_then(|id| self.things.get(id)) else { continue };
                if closing < PRESSING {
                    if omit.get(i) == Some(&true) { continue; }
                    if closing > -PRESSING {
                        self.bearing.touch(th, tch, dir);
                    }
                    // A loose thing lying on a held one presses on it with its weight, where it lies.
                    if !th.free && dir[1] < 0.0 {
                        let kn = 0.2 * tch.impulse * -dir[1] / STEP / 1000.0;
                        let at = tch.at;
                        let p = &mut self.pressed[th.id as usize];
                        *p = [p[0] + kn, p[1] + kn * at[0], p[2] + kn * at[2]];
                    }
                    continue;
                }
                let closing = closing * tch.share;
                let Some((bare, impulse)) = self.weigh(th, by, closing, dir) else { continue };
                let speed = self.cushioned(th, by, closing, dir, tch.at, bare);
                // Energy uses the square of the speed. Momentum has one
                // more factor of the square root of the mass fraction.
                let impulse = impulse * tch.share;
                let lost = if th.free && by.is_none_or(|id| self.things.get(id).is_some_and(|o| o.free)) { lost } else { 0. };
                let mut knock = Knock { id: th.id, by, at: Some(tch.at), dir, closing, speed, bare, impulse, felt: tch.impulse.min(impulse), lost, fast: tch.closing, heft: self.heft(th) };
                let slot = &mut slots[th.id as usize];
                if let Some(k) = hardest.get_mut(*slot) {
                    (k.lost, k.fast) = (k.lost + lost, k.fast.max(tch.closing));
                    (knock.lost, knock.fast) = (k.lost, k.fast);
                }
                match hardest.get_mut(*slot) {
                    // One blow, in however many places the library has the two meet: the ground is kept
                    // in tiles, and what lands on a seam is stopped by both sides of it together.
                    Some(k) if k.by == by && (0..3).map(|a| k.dir[a] * dir[a]).sum::<f32>() > 0.7 => {
                        let felt = (k.felt + knock.felt).min(k.impulse.max(impulse));
                        if speed > k.speed {
                            *k = knock;
                        }
                        k.felt = felt;
                    }
                    Some(k) if k.speed >= speed => {}
                    Some(k) => *k = knock,
                    None => {
                        *slot = hardest.len();
                        hardest.push(knock);
                    }
                }
            }
        }
        for k in &hardest { slots[k.id as usize] = usize::MAX; }
        self.slots = slots;
        if self.fields.loaded() && self.fields.pressure_changed(&self.pressed) {
            self.holds.pressure_changed(&self.pressed);
        }
        // What moves as one takes the knocks of a step together: all it was hit with, wherever it landed.
        let mut lots: Vec<(Body, Vec<(ThingId, f32)>, [f32; 3])> = Vec::new();
        for k in &hardest {
            let spent = self.breaks_in(k).unwrap_or_else(|| self.dent(k));
            if spent > 0. { falls.dent(k.id, spent * 0.001); }
            let Some(body) = self.things.get(k.id).filter(|th| th.free).and_then(|th| th.body) else { continue };
            if self.bodies.alone(body) { continue; }
            let push = [k.dir[0] * k.felt, k.dir[1] * k.felt, k.dir[2] * k.felt];
            match lots.iter_mut().find(|lot| lot.0.with(&body)) {
                Some(lot) => {
                    lot.1.push((k.id, k.felt));
                    lot.2 = [lot.2[0] + push[0], lot.2[1] + push[1], lot.2[2] + push[2]];
                }
                None => lots.push((body, vec![(k.id, k.felt)], push)),
            }
        }
        self.stopped(touches, &mut lots);
        self.holds.jolted.clear();
        for (body, hit, push) in lots {
            self.jarred(body, &hit, push);
        }
        for k in hardest {
            self.knocked(k);
        }
        self.give_back();
        for (k, takes) in crushed { self.shatter(k, takes); }
        self.bear();
    }

    /// The library stops all that moves as one as a single stone, however few places it came down on, and
    /// through whatever lay between it and the ground. All of that has to pass through the things that
    /// touched, however little their own knocks account for: `lots`, each with what the knocks landed on
    /// and how hard.
    fn stopped(&self, touches: &[Touch], lots: &mut [(Body, Vec<(ThingId, f32)>, [f32; 3])]) {
        let mut all: Vec<(V, Vec<(ThingId, f32)>)> = lots.iter().map(|lot| (self.bodies.checked(lot.0) * self.bodies.heft(lot.0), Vec::new())).collect();
        for t in touches {
            for (me, dir) in [(t.a, V::from(t.dir) * -1.), (t.b, V::from(t.dir))] {
                let Some(th) = me.and_then(|id| self.things.get(id)).filter(|th| th.free) else { continue };
                let Some(body) = th.body.filter(|&b| !self.bodies.alone(b)) else { continue };
                let Some(k) = lots.iter().position(|lot| lot.0.with(&body)) else { continue };
                let along = dir.dot(all[k].0.normalize_or_zero()) * t.impulse;
                if along <= 0. { continue; }
                match all[k].1.iter_mut().find(|m| m.0 == th.id) {
                    Some(m) => m.1 += along,
                    None => all[k].1.push((th.id, along)),
                }
            }
        }
        for (lot, (push, mut met)) in lots.iter_mut().zip(all) {
            let most = met.iter().map(|m| m.1).fold(0., f32::max);
            if push.length() <= V::from(lot.2).length() || most <= 0. { continue; }
            met.retain(|m| m.1 > BEARS * most);
            (lot.1, lot.2) = (met, push.into());
        }
    }

    /// What is caught between a weight coming on and something that does not give is crushed, if the
    /// weight has more in it than breaking the thing takes: its strength times how much of it there is.
    /// The weight goes on that much slower: the library stopped it there as on a wall, and it gets back all that but
    /// what the crushing took. What is not brittle is not crushed: it is pressed, and stays.
    /// What stands behind the thing does not give if it is the ground, or held, or itself pushed back
    /// from beyond. Returns the knocks that crush, and what each takes.
    fn caught(&mut self, touches: &mut [Touch]) -> Vec<(Knock, f32)> {
        let _work = crate::trace::work(crate::trace::Breaking, "caught", touches.len());
        // Every push on a loose thing in this step: on whom, by whom (the ground: none), which way.
        let mut pushes: Vec<(ThingId, Option<ThingId>, [f32; 3])> = Vec::new();
        for tch in &*touches {
            let d = tch.dir;
            for (me, by, dir) in [(tch.a, tch.b, [-d[0], -d[1], -d[2]]), (tch.b, tch.a, d)] {
                if let Some(th) = me.and_then(|id| self.things.get(id)).filter(|th| th.free) {
                    pushes.push((th.id, by, dir));
                }
            }
        }
        pushes.sort_unstable_by_key(|p| p.0);
        let on = |id: ThingId| {
            let from = pushes.partition_point(|p| p.0 < id);
            pushes[from..].iter().take_while(move |p| p.0 == id)
        };
        let against = |a: [f32; 3], b: [f32; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2] < -0.5;
        // What is crushed, by what, which way that came, how fast what is behind goes the same way, how much faster the
        // weight does, and what it takes.
        let mut crushed: Vec<(ThingId, ThingId, [f32; 3], f32, f32, f32)> = Vec::new();
        for group in pushes.chunk_by(|a, b| a.0 == b.0) {
            let Some(th) = self.things.get(group[0].0) else { continue };
            let s = self.table.get(th.place.stuff);
            if group.len() < 2 || s.tough <= 0.0 || th.spent {
                continue;
            }
            let takes = s.strong * th.sound() * (th.place.mass + th.place.ash) / s.density;
            let mut worst: Option<(ThingId, [f32; 3], f32, f32, f32)> = None;
            for &(_, by, dir) in group {
                let Some(weight) = by.and_then(|id| self.things.get(id)).filter(|w| w.free) else { continue };
                // The slowest of what stands against it on the far side, as far as that goes the same way.
                let mut behind: Option<f32> = None;
                for &(_, back, way) in group {
                    if !against(dir, way) {
                        continue;
                    }
                    let gives = match back.and_then(|id| self.things.get(id)) {
                        None => Some(0.0),
                        Some(a) if !a.free => Some(0.0),
                        Some(a) if on(a.id).any(|p| against(dir, p.2)) => Some(a.was[0] * dir[0] + a.was[1] * dir[1] + a.was[2] * dir[2]),
                        Some(_) => None,
                    };
                    if let Some(v) = gives {
                        behind = Some(behind.map_or(v, |b: f32| b.min(v)));
                    }
                }
                let Some(behind) = behind else { continue };
                let closing = weight.was[0] * dir[0] + weight.was[1] * dir[1] + weight.was[2] * dir[2] - behind;
                if closing <= PRESSING {
                    continue;
                }
                let has = 0.5 * self.heft(weight) * closing * closing / 1000.0;
                if has > takes && worst.is_none_or(|w| has > w.4) {
                    worst = Some((weight.id, dir, behind, closing, has));
                }
            }
            if let Some((by, dir, behind, closing, _)) = worst {
                crushed.push((th.id, by, dir, behind, closing, takes));
            }
        }
        let mut knocks = Vec::new();
        for (id, by, dir, behind, closing, takes) in crushed {
            let Some((body, mid)) = self.things.get(by).and_then(|w| Some((w.body?, V::from(w.pos)))) else { continue };
            // All that moves as one with the weight came down on it together.
            let whole = self.bodies.members(body);
            let between: Vec<usize> = (0..touches.len()).filter(|&i| match (touches[i].a, touches[i].b) {
                (Some(a), Some(b)) => a == id && whole.contains(&b) || b == id && whole.contains(&a),
                _ => false,
            }).collect();
            let (n, heft) = (V::from(dir), self.bodies.heft(body).max(0.05));
            let (passed, at) = between.iter().map(|&i| &touches[i]).fold((0., V::ZERO), |(sum, at), t| (sum + t.impulse, at + t.impulse * V::from(t.at)));
            let at = if passed > 0. { at / passed } else { mid };
            let there = self.bodies.heft_at(body, at, n).max(0.05);
            let left = (closing * closing - 2000. * takes / there).max(0.).sqrt();
            let costs = there * (closing - left);
            if crate::trace::debug(crate::trace::Breaking) {
                crate::trace::said!(Breaking, "caught: #{id} under #{by} of {heft:.0} kg closing at {closing:.1} m/s: it takes {takes:.1} kJ, {costs:.0} N s of {passed:.0}");
            }
            if passed > costs {
                let back = (there * (behind + left - self.bodies.going_at(body, at).dot(n))).clamp(0., passed - costs);
                self.bodies.strike(body, n * back, at);
                for &i in &between { touches[i].impulse *= 1. - back / passed; }
            } else {
                self.bodies.brake(body, dir, (costs - passed) / heft);
            }
            self.sync(&whole);
            knocks.push((Knock { id, by: Some(by), dir, closing, speed: 0.0005 * heft * closing * closing, impulse: heft * closing, ..Default::default() }, takes));
        }
        knocks
    }

    /// What knocked things out of its way in this step gets back what it lost against them, each push
    /// where it was lost; and all that moves as one together never more than brings it back to the speed
    /// it closed at.
    fn give_back(&mut self) {
        let backs = std::mem::take(&mut self.backs);
        let body_of = |things: &crate::things::Things, id: ThingId| things.get(id).filter(|th| th.free).and_then(|th| th.body);
        let mut lots: Vec<(Body, [f32; 3], f32)> = Vec::new();
        for b in &backs {
            let Some(body) = body_of(&self.things, b.to) else { continue };
            match lots.iter_mut().find(|lot| lot.0.with(&body)) {
                Some(lot) => (lot.1, lot.2) = ([lot.1[0] + b.push[0], lot.1[1] + b.push[1], lot.1[2] + b.push[2]], lot.2.max(b.closing)),
                None => lots.push((body, b.push, b.closing)),
            }
        }
        for b in &backs {
            let Some(body) = body_of(&self.things, b.to) else { continue };
            let Some(&(_, sum, closing)) = lots.iter().find(|lot| lot.0.with(&body)) else { continue };
            let size = (sum[0] * sum[0] + sum[1] * sum[1] + sum[2] * sum[2]).sqrt();
            let share = (self.bodies.heft(body) * closing / size.max(1e-6)).min(1.0);
            if crate::trace::debug(crate::trace::Breaking) && far(b.push, [0.0; 3]) * share / self.bodies.heft(body).max(0.05) > 10.0 {
                crate::trace::said!(Breaking, "give_back: to #{} heft {:.1} push {:.1?} share {share:.3} closing {closing:.2}", b.to, self.bodies.heft(body), b.push);
            }
            self.bodies.push(body, b.push.map(|v| v * share));
        }
        for (body, ..) in lots {
            self.sync(&self.bodies.members(body));
        }
    }

    /// A knock on something that moves as one: `hit`, the things of it the knock landed on, and in what
    /// proportion; `push`, all it was pushed with, newton-seconds. Where its holds cannot pass the knock on,
    /// it parts. What parts goes on as it went before the knock, but for what its holds passed on before they gave.
    fn jarred(&mut self, body: Body, hit: &[(ThingId, f32)], push: [f32; 3]) {
        let lot = self.bodies.members(body);
        let size = (push[0] * push[0] + push[1] * push[1] + push[2] * push[2]).sqrt();
        if lot.len() < 2 || size <= 0.0 {
            return;
        }
        let dir = [push[0] / size, push[1] / size, push[2] / size];
        let heft = self.bodies.heft(body).max(0.05);
        // How the whole would have gone on without the knock.
        let on = self.bodies.untouched(body);
        let on_it: Vec<ThingId> = hit.iter().map(|h| h.0).collect();
        let parted = self.gives(&lot, &on_it, dir, size / heft);
        if parted.is_empty() {
            return;
        }
        // A remaining body can share its old handle with its smaller self.
        // Its centre must now be the centre of the remaining parts.
        self.bodies.weighed();

        // The lots it goes on in: one thing of each, their weight, the newton-seconds that reached them, by
        // the knock itself and through their holds before those gave, and whether the knock landed on them.
        let landed: f32 = hit.iter().map(|h| h.1).sum::<f32>().max(1e-6);
        let mut parts: Vec<(Body, f32, f32, bool)> = Vec::new();
        let part_of = |things: &crate::things::Things, id: ThingId, parts: &mut Vec<(Body, f32, f32, bool)>| -> Option<usize> {
            let body = things.get(id)?.body?;
            Some(parts.iter().position(|p| p.0.with(&body)).unwrap_or_else(|| {
                parts.push((body, 0.0, 0.0, false));
                parts.len() - 1
            }))
        };
        for &id in &lot {
            let Some(i) = part_of(&self.things, id, &mut parts) else { continue };
            parts[i].1 += self.things.get(id).map_or(0.0, |th| th.mass().max(0.05));
            if let Some(h) = hit.iter().find(|h| h.0 == id) {
                parts[i].3 = true;
                if on.is_some() { parts[i].2 += size * h.1 / landed; }
            }
        }
        if parts.len() < 2 {
            return;
        }
        // A hold pulls until it has given as far as it does: the faster the two part, the less it passes on.
        let lasts = KNOCK.min(crate::jolt::DRAWS * heft / size);
        for p in &parted {
            let h = self.holds.list[p.hold];
            let near = if h.a == p.far { h.b } else { Some(h.a) };
            let (Some(far), Some(near)) = (part_of(&self.things, p.far, &mut parts), near.and_then(|id| part_of(&self.things, id, &mut parts))) else { continue };
            if far != near {
                let passed = p.stood * 1000.0 * lasts;
                parts[far].2 += passed;
                parts[near].2 -= passed;
            }
        }
        for &(body, kg, passed, landed) in &parts {
            if crate::trace::debug(crate::trace::Breaking) && kg > 5000. {
                crate::trace::said!(Breaking, "part: {kg:.0} kg of {heft:.0}, landed {landed}, passed {passed:.0} of {size:.0}, was going {:.2?}, free {:.2?}", self.bodies.going(body), on.map(|o| o.at(self.bodies.centre(body))));
            }
            if let Some(incoming) = on {
                // Each goes on as if it had touched nothing, but for what reached it.
                let most = size / heft;
                let share = (passed / kg / most).clamp(0., 1.);
                let spin = incoming.spin;
                let free = incoming.at(self.bodies.centre(body));
                let (going, turning) = if landed { (self.bodies.going(body), V::from(self.bodies.spin(body))) } else { (free + V::from(dir) * most, spin) };
                self.bodies.set_spin(body, (spin + (turning - spin) * share).into());
                self.bodies.launch(body, free + (going - free) * share);
                continue;
            }
            if landed {
                continue;
            }
            // Motion moved it with the whole. It takes back all of that but what reached it.
            let back = passed.max(0.0) - size * kg / heft;
            if crate::trace::debug(crate::trace::Breaking) && back.abs() / kg.max(0.05) > 10.0 {
                crate::trace::said!(Breaking, "jarred: part of {kg:.1} kg of a lot of {heft:.1} kg, push {size:.1}, passed {passed:.1}, back {back:.1}");
            }
            self.bodies.throw(body, [dir[0] * back, dir[1] * back, dir[2] * back]);
        }
        self.sync(&lot);
    }

    /// A push that landed on some things of a lot runs through it, so hard that it would speed all of it up by `fast`
    /// metres per second. The holds that cannot pass it on give, and each part goes on as it was going.
    fn gives(&mut self, lot: &[ThingId], hit: &[ThingId], dir: [f32; 3], fast: f32) -> Vec<Parted> {
        let parted = self.holds.jar(lot, hit, dir, fast / KNOCK, &self.things, &self.ground, &self.table);
        if crate::trace::debug(crate::trace::Breaking) && lot.len() > 20 {
            crate::trace::said!(Breaking, "jarred: lot of {}, {} hit, by {fast:.2} m/s along {dir:.2?}: {} holds gave", lot.len(), hit.len(), parted.len());
        }
        for p in parted.iter().take(6) {
            let h = self.holds.list[p.hold];
            if let (Some(a), Some(far)) = (self.things.get(h.a), self.things.get(p.far)) {
                self.events.push(Event { what: What::Snap, at: a.to_world(h.on_a), size: p.stood / SNAP, stuff: far.place.stuff });
            }
        }
        if !parted.is_empty() {
            let threads = self.torn_threads(&parted);
            self.regroup(lot);
            self.hang(threads);
        }
        parted
    }

    /// How hard a knock is, as the speed it would change a thing's by and in newton-seconds. It follows
    /// from how fast the two closed and how heavy each is: the energy lost if they went on together, told
    /// as the speed at which this thing alone would have hit a wall as hard. The ground does not give; what
    /// is held gives where its holds do, and is a wall only to what they can stop. What moves as one hits
    /// with the weight of all of it. None between two that stand. `dir`: the way this thing is pushed.
    fn weigh(&self, th: &Thing, by: Option<ThingId>, closing: f32, dir: [f32; 3]) -> Option<(f32, f32)> {
        let mass = self.heft(th).max(0.05);
        let other = by.and_then(|id| self.things.get(id));
        match (th.free, other.map(|o| (o, self.heft(o)))) {
            (true, Some((o, kg))) if o.free => Some((closing * (kg / (mass + kg)).sqrt(), closing * kg * mass / (mass + kg))),
            (true, Some((o, kg))) => {
                let held = self.grips(o.id, dir.map(|d| -d)) * 1000. * KNOCK;
                let on = (mass * closing - held).max(0.) / (mass + kg);
                Some(((closing * closing - (mass + kg) / mass * on * on).max(0.).sqrt(), mass * (closing - on)))
            }
            (true, None) => Some((closing, closing * mass)),
            (false, Some((o, kg))) if o.free => Some((closing * (kg / (mass + kg)).sqrt(), closing * kg)),
            (false, _) => None,
        }
    }

    /// A knock of so many metres per second, told as how fast it would have hit something hard to be hit as hard. What
    /// the thing ran into (`by`; none: the ground under it) presses back no harder than it holds together itself and than
    /// it takes to drive so much of it aside so fast. If this thing bears that, it is the other that gives and this one
    /// stays whole. With the motion it has left when it is through, it runs into what lies right behind, and so on until
    /// it is stopped or comes out in the open. What is hollow bears it with its walls alone. `at`: where the two meet.
    pub(crate) fn cushioned(&self, th: &Thing, by: Option<ThingId>, closing: f32, dir: [f32; 3], at: [f32; 3], speed: f32) -> f32 {
        let (t, limit) = (&self.table, self.limit(th));
        if limit <= 0. || speed <= limit {
            return speed;
        }
        let own = t.get(th.place.stuff);
        let solid = if th.vessel > 0. || th.wall > 0. { th.place.mass / (own.density * th.shape.volume()) } else { 1. };
        let bears = (1000. * own.strong * th.sound() * solid).max(1.);
        let (all, per) = (0.5 * closing * closing, th.seen(dir.into()) / self.heft(th).max(0.05));
        let (way, mut at) = (-V::from(dir), V::from(at));
        let (mut next, mut moves, mut hard, mut through) = (by, all, 0f32, vec![th.id]);
        loop {
            let layer = match next {
                Some(id) => self.things.get(id).map(|o| (o.place.stuff, DRIVEN * 1000. * t.get(o.place.stuff).strong * o.sound(), o.shape.volume() / o.seen(way).max(1e-4))),
                None => self.ground.at(at.x, at.z).and_then(|i| self.ground.stands(t, i)).map(|(stuff, holds)| (stuff, holds, f32::INFINITY)),
            };
            let Some((stuff, holds, deep)) = layer else { return speed };
            let left = speed * (moves / all).sqrt();
            hard = hard.max(left.min(limit * (holds + t.get(stuff).density * moves) / bears));
            moves -= holds * deep * per;
            if moves <= 0. || hard > limit {
                return hard;
            }
            // Only a thing has another side.
            through.extend(next);
            let Some(out) = next.and_then(|id| self.things.get(id)?.body).and_then(|b| self.bodies.out_of(b, at, way)) else { return hard };
            at = out;
            next = match self.bodies.close_behind(at, way, NEXT, &|id| !through.contains(&id)) {
                Some(id) => Some(id),
                None if self.ground.inside((at + way * NEXT).into()) => None,
                None => return hard,
            };
        }
    }

    /// Metres per second of a knock that a thing still takes whole: less the more it has burnt, more for a
    /// piece. Zero: its stuff does not shatter.
    pub(crate) fn limit(&self, th: &Thing) -> f32 {
        let firm = if th.piece { PIECE * crate::math::cbrt((RUNS / self.solid(th).max(BIT)).max(1.)).sqrt() } else { 1. };
        // Cold makes what breaks break sooner, and what only bends or folds breaks too once it is cold enough.
        let (tough, crisp) = (self.table.get(th.place.stuff).tough, th.place.crisp(&self.table));
        let tough = if tough > 0. { tough * (1. - FROZEN * crisp) } else if crisp > SNAPS && th.limb == 0 { STIFFENED * (1. - FROZEN * crisp) } else { 0. };
        tough * (0.4 + 0.6 * th.place.sound()) * firm
    }

    /// The same of one that cracks all of it through. A crack loses force on its way, so what is large takes more, but no
    /// more than it takes to crush all there is of it.
    pub(crate) fn cracks(&self, th: &Thing) -> f32 {
        let (limit, all) = (self.limit(th), self.solid(th));
        let crushed = (1000. * self.takes(th) * all / th.mass().max(1e-6)).sqrt();
        (limit * crate::math::cbrt((all / RUNS).max(1.))).min(crushed).max(limit)
    }

    /// How hard a knock is for a thing alone, metres per second, if it cracks all of it through. What another thing did to
    /// something that moves as one with more goes into where it was hit.
    fn cracked(&self, k: &Knock, limit: f32) -> Option<f32> {
        let th = self.thing(k.id)?;
        let struck = k.by.is_some() && k.closing > 0. && !th.earth();
        let (heft, mass) = (self.heft(th), th.mass().max(0.05));
        let mut speed = if struck { k.speed * (heft / mass).max(1.).sqrt() } else { k.speed };
        // All that stopped it at once counts together, and what moves as one with it came down through it.
        if let (Some(at), true) = (k.at, k.lost > 0.) {
            let all = (2. * k.lost * (heft / k.heft).min(1.) / mass).sqrt().min(k.fast);
            if all > speed.max(limit) { speed = speed.max(self.cushioned(th, k.by, k.closing, k.dir, at, all)); }
        }
        let hard = || !struck || k.at.is_some_and(|at| self.cushioned(th, k.by, k.closing, k.dir, at, k.closing) > limit);
        (speed > if th.earth() { limit } else { self.cracks(th) } && hard()).then_some(speed)
    }

    /// A knock on a thing: hard enough for its stuff, it shatters; harder than its holds, it comes loose;
    /// else it is heard, if it is hard enough to hear.
    pub(crate) fn knocked(&mut self, mut k: Knock) {
        let Some(th) = self.things.get(k.id) else { return };
        // What has just come back settles where it lay: that is no blow.
        if k.closing > 0. && self.holds.again.has(k.id) && k.by.is_none_or(|by| self.holds.again.has(by)) { return; }
        if k.closing > 0.0 {
            // Weighed afresh: what hit it, or it itself, may have parted from what it moved with since.
            if k.by.is_some_and(|id| self.things.get(id).is_none()) {
                // The other end shattered first. The blow still landed, but its pieces
                // have already taken away the motion that was left.
                // The measured impulse still tested the supports.
                k.impulse = 0.;
            } else {
                let Some((bare, impulse)) = self.weigh(th, k.by, k.closing, k.dir) else { return };
                k.speed = self.cushioned(th, k.by, k.closing, k.dir, k.at.unwrap_or(th.pos), bare);
                (k.bare, k.impulse, k.felt) = (bare, k.impulse.min(impulse), k.felt.min(impulse));
            }
        }
        let (loud, at, stuff, mass, free) = (th.quiet == 0, th.pos, th.place.stuff, th.mass(), th.free);
        let (limit, spent) = (self.limit(th), th.spent);
        // What does not break folds, and that takes most of the blow.
        if limit <= 0. && !spent && k.closing > 0. && k.at.is_some_and(|at| self.dented(k.id, at.into(), k.dir.into(), 0.0005 * k.impulse * k.closing).is_some()) { return; }
        // Newton-seconds that its holds pass on before they give: all it stands with feels them.
        let held = if free { 0. } else { self.grips(k.id, k.dir) * 1000.0 * KNOCK };
        if !free { self.passes(k.id, k.at.unwrap_or(at).into(), V::from(k.dir) * k.felt.min(held)); }
        if !self.notches.is_empty() && self.open_notch(k.id, k.felt) { return; }
        if limit > 0.0 && !spent {
            let large = k.by.is_some_and(|by| self.thing(k.id).is_some_and(|th| self.dwarfs(th, by, k.dir.into())));
            if let Some(speed) = self.cracked(&k, limit).filter(|_| !large) {
                return self.shatter(Knock { speed, ..k }, limit);
            }
            if self.bitten(&k, limit) { return; }
        }
        if !free {
            // What its holds took before they gave is gone into what they held it to: a knock that only
            // just tears a thing off leaves it hardly moving, a far harder one takes it along.
            // A weight landing across several supports does not hit each one with
            // its whole momentum. Only what actually passed here can tear it loose.
            if k.felt > held {
                k.impulse = k.felt.min(k.impulse);
                let vel = self.carry_on(&k, mass, held);
                self.events.push(Event { what: What::Snap, at, size: held / (1000. * KNOCK * SNAP), stuff });
                let last = self.last_thread(k.id, k.felt / held.max(1e-6));
                self.let_go(k.id, vel);
                self.hang(last.into_iter().collect());
                return;
            }
        }
        if loud && k.speed.max(k.bare) > if free { 1.5 } else { 0.5 } {
            // Heard where the two met: the end of it that hit, not its middle.
            let spot = self.things.get(k.id).map_or(at, |th| match k.by.and_then(|by| self.things.get(by)) {
                Some(other) => th.nearest(other.nearest(th.pos)),
                None => th.low(),
            });
            self.events.push(Event { what: What::Thud, at: spot, size: k.impulse / THUD, stuff });
            // The two of them make one thud, and neither another for a moment.
            for id in [Some(k.id), k.by].into_iter().flatten() {
                if let Some(th) = self.things.track_motion(id) {
                    th.quiet = 12;
                }
            }
        }
    }

    /// Kilograms of all that moves as one with a thing: itself alone while it stands.
    pub(crate) fn heft(&self, th: &Thing) -> f32 {
        match th.body {
            Some(b) if th.free => self.bodies.heft(b),
            _ => th.mass(),
        }
    }

    /// The loose things that move as one with a thing, itself left out.
    fn fellows(&self, id: ThingId) -> Vec<ThingId> {
        let Some(body) = self.things.get(id).filter(|th| th.free).and_then(|th| th.body) else { return Vec::new() };
        self.bodies.members(body).into_iter().filter(|&other| other != id).collect()
    }

    /// These held things have no way down to the ground any more: they are loose, and each lot of them
    /// still joined to each other moves as one.
    pub(crate) fn release(&mut self, ids: &[ThingId]) {
        let _work = crate::trace::work(crate::trace::Breaking, "release", ids.len());
        for &id in ids {
            self.from_droop(id);
            if let Some(th) = self.things.track_motion(id) {
                th.free = true;
                // The opening wind only sizes supports. A loose item
                // will sample the actual air around it.
                if self.steps == 0 { th.wind = None; }
            }
        }
        for &id in ids {
            // What tips over goes off the foot it stood on.
            for k in self.holds.of(id).to_vec() {
                let h = &self.holds.list[k];
                let stays = |o| self.things.get(o).is_none_or(|th| !th.free);
                if !h.broken && other_end(h, id).is_none_or(stays) { self.holds.sever(k, 1.); }
            }
        }
        self.regroup(ids);
        for &id in ids { self.holds.notify(id, crate::holds::Change::Connection); }
    }

    /// Bring what moves as one in line with what is joined, for loose things that have just come loose or
    /// may just have parted: every lot of them still joined to each other becomes one body.
    pub(crate) fn regroup(&mut self, ids: &[ThingId]) {
        if ids.is_empty() {
            return;
        }
        // A single loose part cannot split into multiple connected sets.
        if ids.len() == 1 {
            if self.things.get(ids[0]).is_some() { self.as_one(ids); }
            return;
        }
        for &id in ids {
            for k in self.holds.of(id).to_vec() {
                let h = &self.holds.list[k];
                if !h.broken && h.b.is_some_and(|b| self.reaches([h.a, b], h.on_a) == Some(false)) { self.holds.sever(k, 1.); }
            }
        }
        // Everything in it is taken off again below.
        let mut waiting = std::mem::take(&mut self.waiting);
        waiting.resize(self.things.span(), false);
        for &id in ids {
            waiting[id as usize] = self.things.get(id).is_some();
        }
        for &first in ids {
            if !std::mem::take(&mut waiting[first as usize]) {
                continue;
            }
            let mut lot = vec![first];
            let mut next = 0;
            while next < lot.len() {
                for other in self.holds.joined(lot[next]) {
                    if std::mem::take(&mut waiting[other as usize]) {
                        lot.push(other);
                    }
                }
                next += 1;
            }
            self.as_one(&lot);
        }
        self.waiting = waiting;
    }

    /// Make one body of these loose things, unless they are exactly one already.
    fn as_one(&mut self, lot: &[ThingId]) {
        let bodies: Vec<Body> = lot.iter().filter_map(|&id| self.things.get(id)?.body).collect();
        let Some(&first) = bodies.first() else { return };
        let same = bodies.len() == lot.len() && bodies.iter().all(|b| b.with(&first));
        if same && self.bodies.moves(first) && self.bodies.members(first).len() == lot.len() {
            return;
        }
        // It goes on as its parts were going, by weight, and turns with all they had of that.
        let (mut weight, mut vel) = (0.0, [0.0f32; 3]);
        for th in lot.iter().filter_map(|&id| self.things.get(id)) {
            let kg = th.mass().max(0.05);
            weight += kg;
            for (v, part) in vel.iter_mut().zip(th.vel) {
                *v += part * kg;
            }
        }
        let vel = vel.map(|v| v / weight);
        let spin = if same { self.bodies.spin(first) } else { self.turns(lot, vel.into()).into() };
        if crate::trace::debug(crate::trace::Breaking) && (far(vel, [0.0; 3]) > 10.0 || far(spin, [0.0; 3]) > 10.0) {
            crate::trace::said!(Breaking, "as_one: {} things of {weight:.1} kg go on at {vel:.1?} turning {spin:.1?}", lot.len());
        }
        for b in bodies {
            self.bodies.remove(b);
        }
        let members: Vec<&Thing> = lot.iter().filter_map(|&id| self.things.get(id)).collect();
        // A break has to replace its parent immediately. Debit this
        // step before admitting any work that can be deferred.
        for member in &members { self.ground.land.births.record(&member.shape); }
        let made = self.bodies.add_as_one(&members, vel, spin);
        for (&id, body) in lot.iter().zip(made) {
            if let Some(th) = self.things.track_motion(id) {
                self.bodies.friction(body, self.table.get(th.place.stuff).friction, None);
                (th.body, th.free, th.moved, th.weighed) = (Some(body), true, true, th.mass());
            }
        }
        // As the world opens everything stands the way it was put.
        if self.steps > 0 && vel == [0.; 3] && V::from(spin) == V::ZERO { self.topple(lot); }
        self.shaded = false;
    }

    /// These, one body, have just lost what held them up: do they stand?
    fn topple(&mut self, lot: &[ThingId]) {
        let Some(b) = self.thing(lot[0]).and_then(|th| th.body) else { return };
        let (mut push, mut weight) = (V::ZERO, 0.);
        for th in lot.iter().filter_map(|&id| self.things.get(id)) {
            push += th.load_at(V::ZERO) + self.fields.on(th, self.table.get(th.place.stuff).magnetic, V::ZERO).0;
            weight += th.mass().max(0.05);
        }
        self.bodies.topple(b, push / weight);
    }

    /// How these turn from when they move as one, their common middle going at `vel`: each went on turning about its own
    /// middle, and round that one, and none of it is lost.
    fn turns(&self, lot: &[ThingId], vel: V) -> V {
        let parts: Vec<(&Thing, f32)> = lot.iter().filter_map(|&id| self.things.get(id)).map(|th| (th, th.mass().max(0.05))).collect();
        let all: f32 = parts.iter().map(|p| p.1).sum();
        let mid = parts.iter().map(|&(th, kg)| V::from(th.pos) * (kg / all)).sum::<V>();
        // How far out it lies each way, and what that resists turning with, in square metres.
        let squared = |v: V| Matrix::from_cols(v * v.x, v * v.y, v * v.z);
        let resists = |m: Matrix| Matrix::from_diagonal(V::splat(m.x_axis.x + m.y_axis.y + m.z_axis.z)) - m;
        let (mut has, mut takes) = (V::ZERO, Matrix::ZERO);
        for (th, kg) in parts {
            let (share, off, half) = (kg / all, V::from(th.pos) - mid, th.shape.half());
            let own = (0..3).fold(Matrix::ZERO, |sum, a| {
                let mut side = [0.; 3];
                side[a] = half[a];
                sum + squared(rotate(th.rot, side).into()) * (share / 3.)
            });
            let spin = th.body.map_or(V::ZERO, |b| self.bodies.spin(b).into());
            has += resists(own) * spin + off.cross(V::from(th.vel) - vel) * share;
            takes += resists(own + squared(off) * share);
        }
        if takes.determinant() > 1e-12 { takes.inverse() * has } else { V::ZERO }
    }

    /// Loose things are pushed, each at a place of its own: newton-seconds. All that moves as one with one of them goes
    /// on and turns as that has it, and parts where its holds cannot pass the push on.
    pub(crate) fn shove(&mut self, pushes: &[(ThingId, V, V)]) {
        let mut lots: Vec<(Body, Vec<(ThingId, V, V)>)> = Vec::new();
        for &push in pushes {
            let Some(body) = self.things.get(push.0).filter(|th| th.free).and_then(|th| th.body) else { continue };
            match lots.iter_mut().find(|lot| lot.0.with(&body)) {
                Some(lot) => lot.1.push(push),
                None => lots.push((body, vec![push])),
            }
        }
        for (body, hit) in lots {
            let lot = self.bodies.members(body);
            let all = hit.iter().map(|h| h.1).sum::<V>();
            // The impact was solved against this mass and inertia. Give it
            // to that same body before separating any of the parts. A tiny
            // piece cannot receive the impulse paid for by the entire wall.
            for &(_, push, at) in &hit {
                self.bodies.strike(body, push, at);
            }
            self.sync(&lot);
            if lot.len() < 2 { continue; }
            let Some(dir) = all.try_normalize() else { continue };
            let on: Vec<_> = hit.iter().map(|h| h.0).collect();
            let fast = all.length() / self.bodies.heft(body).max(0.05);
            if !self.gives(&lot, &on, dir.into(), fast).is_empty() {
                // The last connected piece can retain the old body handle.
                // Recompute its centre before another impact in this step.
                self.bodies.weighed();
                self.sync(&lot);
            }
        }
    }

    /// What knocked a held thing out of the way was stopped by it for one step, as by a wall. The two go
    /// on together: the thing with all that moves as one with what hit it, at the speed the weight of both
    /// leaves them, never faster than they closed, and less by what the thing's holds took before they
    /// gave (`held`, newton-seconds). What hit it is owed what it lost against it in that step, but for
    /// that and for what the thing takes along. Returns the speed they go on with.
    pub(crate) fn carry_on(&mut self, k: &Knock, mass: f32, held: f32) -> [f32; 3] {
        let by = k.by.and_then(|b| self.things.get(b)).filter(|b| b.free);
        let heft = by.map_or(0.0, |b| self.heft(b));
        let v = (k.impulse - held).max(0.0) / (heft + mass);
        if crate::trace::debug(crate::trace::Breaking) && v > 10.0 {
            crate::trace::said!(Breaking, "carry_on: #{} of {mass:.1} kg hit by {:?} heft {heft:.1}: impulse {:.1} felt {:.1} held {held:.1} speed {:.1} -> v {v:.1}", k.id, k.by, k.impulse, k.felt, k.speed);
        }
        if let Some((id, body, at)) = by.and_then(|b| Some((b.id, b.body?, b.pos))) {
            // No more than stopping it there took: what passed between the two in a step is more than
            // that where one is wedged among others.
            let closing = if k.closing > 0.0 { k.closing } else { k.impulse / heft.max(0.05) };
            let back = (k.felt - held - mass * v).clamp(0.0, self.bodies.heft_at(body, at.into(), k.dir.into()) * closing);
            self.backs.push(Back { to: id, push: k.dir.map(|d| d * back), closing });
        }
        k.dir.map(|d| d * v)
    }

    /// A thing is torn off all it was joined to: from now on it moves on its own. What it leaves behind,
    /// if that was loose, goes on in as many lots as are still joined.
    pub(crate) fn let_go(&mut self, id: ThingId, vel: [f32; 3]) {
        let rest = self.fellows(id);
        self.from_droop(id);
        let Some(th) = self.things.track_motion(id) else { return };
        if th.free && rest.is_empty() {
            return;
        }
        (th.free, th.vel, th.moved) = (true, vel, true);
        if let Some(b) = th.body.take() {
            self.bodies.remove(b);
        }
        let own = self.bodies.add(th);
        self.bodies.friction(own, self.table.get(th.place.stuff).friction, None);
        th.body = Some(own);
        if vel == [0.; 3] { self.topple(&[id]); }
        self.holds.drop(id);
        self.regroup(&rest);
        self.shaded = false;
    }

    /// A thing ceases to be. What it moved as one with goes on in as many lots as are still joined.
    pub(crate) fn end(&mut self, id: ThingId) {
        self.shed_turf(id, false);
        let rest = self.fellows(id);
        self.holds.drop(id);
        self.holds.forget(id);
        self.forget_pole(id);
        self.nearby.remove(&self.ground, id);
        if let Some(th) = self.things.remove(id) {
            // A vanished place leaves its charge where it fell.
            if th.place.charge > 0.0 {
                if let Some(i) = self.ground.at(th.pos[0], th.pos[2]) {
                    self.electrify(self.surface(i), th.place.charge);
                } else {
                    self.grounded += th.place.charge as f64;
                }
            }
            if let Some(b) = th.body {
                self.bodies.remove(b);
            }
        }
        self.bodies.forget(id);
        self.bearing.forget(id);
        // A new piece can take this number next frame, never its old load.
        if let Some(p) = self.fields.contact.get_mut(id as usize) { *p = Default::default(); }
        if let Some(p) = self.pressed.get_mut(id as usize) { *p = [0.; 3]; }
        self.untie(id);
        self.notches.retain(|n| n.id != id);
        self.passing.retain_mut(|(a, lot)| {
            lot.retain(|&b| b != id);
            *a != id && !lot.is_empty()
        });
        self.regroup(&rest);
        self.shaded = false;
    }

    /// True when a thing has the ground, or the water on it, right under it, or a floor on that.
    pub(crate) fn low_down(&self, th: &Thing) -> bool {
        self.ground.at(th.pos[0], th.pos[2]).map_or(true, |i| { let (floor, deep) = self.ground.stand(&self.table, i, th.pos[1]); th.base() <= floor + deep + LIES })
    }

    /// True where rubble can lie: right under the thing is the ground, or the water on it, and nothing between them.
    pub(crate) fn lies(&self, th: &Thing) -> bool {
        self.low_down(th) && self.floor_under(th).is_none()
    }

    /// What is rubble from now on, in the order of all things, and whether that is heard. What broke past holding together
    /// lies where it came down, as it is. What is too short to be seen as more than a crumb, and what was never a piece of
    /// anything, is rubble as soon as it is down, and so is what has lain longest when more lies about than there is room for.
    pub(crate) fn swept(&mut self) -> Vec<(ThingId, bool)> {
        let mut lain = std::mem::take(&mut self.lain);
        let still = |th: &Thing| th.body.and_then(|b| self.bodies.pose(b)).is_none_or(|p| p.3);
        lain.retain(|&(id, given)| self.things.generation(id) == given && self.things.get(id).is_some_and(|th| th.spent && still(th)));
        let mut known = crate::things::Slots::default();
        for l in &lain { known.insert(l.0); }
        let mut down = Vec::new();
        for th in self.things.iter().filter(|th| th.spent && th.free && !known.has(th.id)) {
            let crumb = matches!(th.shape, crate::things::Shape::Ball { .. }) || self.table.get(th.place.stuff).strong < 1.
                || th.shape.half().into_iter().fold(0., f32::max) < 0.5 * SHORT;
            if (crumb || still(th)) && self.lies(th) {
                if crumb { down.push((th.id, true)) } else { lain.push((th.id, self.things.generation(th.id))) }
            }
        }
        let more = lain.len().saturating_sub(LAIN);
        down.extend(lain.drain(..more).map(|l| (l.0, false)));
        down.sort_unstable();
        self.lain = lain;
        down
    }

    /// How high up the top is of what lies between a thing and the ground, right under its middle as it came there: a
    /// floor, a bench, whatever holds together.
    fn floor_under(&self, th: &Thing) -> Option<f32> {
        let ([x, y, z], came) = (th.pos, -th.was[1].min(0.) * STEP);
        let i = self.ground.at(x, z)?;
        let (floor, deep) = self.ground.stand(&self.table, i, th.pos[1]);
        let ground = floor + deep + THIN;
        let between = |o: &&Thing| {
            let inside = [x, 0.5 * (o.base() + o.crest()), z];
            o.id != th.id && !(o.free && o.spent) && o.crest() > ground && o.crest() < y + came && V::from(o.nearest(inside)).distance_squared(inside.into()) < THIN * THIN
        };
        self.nearby.over(i).iter().filter_map(|&o| self.things.get(o)).filter(between).map(|o| o.crest()).max_by(f32::total_cmp)
    }

    /// A thing breaks all through, into two to five pieces by how hard it was hit, and more of what is large. What is too
    /// small for that goes to bits, and so does a small piece that breaks again: they hold nothing any more and lie where
    /// they come to rest (`swept`). With more bits on their way than there is room for it is rubble on the ground under it.
    /// Nothing is added and nothing lost: the pieces share its stuff, its heat and the water soaked into it; water it
    /// carried is thrown out.
    pub(crate) fn shatter(&mut self, k: Knock, limit: f32) {
        let _work = crate::trace::work(crate::trace::Breaking, "shatter", 1);
        let Some(th) = self.things.get(k.id).filter(|th| !th.spent) else { return };
        let over = k.speed / limit.max(0.05);
        // Ground that came up in one piece is never a heap on one spot: it falls into clods.
        if th.earth() {
            if th.free { self.crumble_ground(k.id, over); }
            return;
        }
        if self.not_worth_it(&k) { return; }
        let th = self.thing(k.id).unwrap();
        let (place, pos, foot, was, mass, held, solid, piece) = (th.place, th.pos, th.foot(), th.was, th.mass(), !th.free, self.solid(th), th.piece);
        // What slowly gave under a load cracks in two.
        let n = self.fewer(if over > 0. { self.many(k.id, over) } else { 2 }).min((solid / SMALLEST) as usize);
        let crumbles = n < 2 || piece && solid < GRIT;
        if crumbles { self.nearby.refresh(&self.ground, &self.things); }
        let lies = crumbles && self.lies(self.thing(k.id).unwrap());
        let bits = crumbles && solid > BIT;
        let room = bits && self.room_for_bits();
        if bits && (room || !lies) {
            self.events.push(Event { what: What::Shatter, at: pos, size: mass / crate::BUCKET, stuff: place.stuff });
        }
        if room { return self.to_bits(k, limit); }
        if crumbles && !lies {
            if held {
                let vel = self.carry_on(&k, mass, 0.0);
                self.let_go(k.id, vel);
            }
            if let Some(th) = self.things.get_mut(k.id) {
                th.spent = true;
            }
            if bits { self.breaking.push_back((k, limit, self.things.generation(k.id))); }
            return;
        }
        let vel = if held { self.carry_on(&k, mass, 0.) } else { self.thing(k.id).unwrap().vel };
        self.events.push(Event { what: What::Shatter, at: pos, size: mass / crate::BUCKET, stuff: place.stuff });
        let soaked = place.water.min(self.table.get(place.stuff).soak * (place.mass + place.ash));
        if place.water > soaked {
            // It has not felt the knock.
            self.spill(pos, was, place.water - soaked, place.mixed(&self.table).temp);
            self.things.get_mut(k.id).unwrap().place.water = soaked;
        }
        if crumbles {
            // Whole pieces take the charge with them. Only rubble leaves it on the ground.
            self.end(k.id);
            self.ground.strew(&self.table, pos, foot, &Place { water: soaked, ..place });
            return;
        }
        for id in self.apart(k.id, n, vel) {
            if k.impulse == 0. { continue; }
            let fling = V::new(self.rand() - 0.5, 0.5 * self.rand(), self.rand() - 0.5);
            let th = self.things.get_mut(id).unwrap();
            th.vel = (V::from(th.vel) + fling).into();
            if let Some(b) = th.body { self.bodies.launch(b, th.vel.into()); }
        }
    }

    /// A thing goes to so many pieces, loose, or what is hollow to its walls. One break is told once, as it happens.
    pub(crate) fn apart(&mut self, id: ThingId, n: usize, vel: [f32; 3]) -> Vec<ThingId> {
        let th = self.things.track_motion(id).unwrap();
        (th.free, th.vel) = (true, vel);
        let (walls, told) = (if th.wall > 0. { Hull::of(&th.shape).walls(th.wall).0 } else { Vec::new() }, self.events.len());
        let pieces = if walls.is_empty() {
            self.break_up(id, n, vel.into())
        } else {
            self.pieces(id, walls.into_iter().map(|(h, at)| (h, at, None)).collect(), false, 0.5 * SMALLEST, None)
        };
        let mut n = 0;
        self.events.retain(|e| { n += 1; n <= told || e.what != What::Shatter });
        pieces
    }

    /// What broke when too much else did goes to bits now, as far as there is room.
    pub(crate) fn late_bits(&mut self) {
        let _work = crate::trace::work(crate::trace::Breaking, "late_bits", 0);
        if !self.breaking.is_empty() { self.nearby.refresh(&self.ground, &self.things); }
        while let Some(&(k, limit, generation)) = self.breaking.front() {
            // Its number may be another's by now.
            let there = self.things.generation(k.id) == generation && self.thing(k.id).is_some_and(|t| t.spent && t.free);
            if there && !self.room_for_bits() { break; }
            self.breaking.pop_front();
            if there { self.to_bits(k, limit); }
        }
    }

    /// Whether one more thing may go to bits in this step.
    fn room_for_bits(&mut self) -> bool {
        if self.bits.0 != self.steps { self.bits = (self.steps, 0); }
        let room = self.bits.1 < SPLITS && self.bodies.adrift() < BITS;
        self.bits.1 += u32::from(room);
        room
    }

    /// A thing goes to pieces that hold nothing and press on nothing any more. They fly apart, the harder it was hit the
    /// faster, and lie where they come to rest, whatever that is on. What was hollow leaves its walls.
    fn to_bits(&mut self, k: Knock, limit: f32) {
        let th = self.thing(k.id).unwrap();
        // However fast it came, it got no further than the floor it broke on.
        if let Some(top) = self.floor_under(th).filter(|top| *top > th.base()) {
            let deep = top - th.base();
            self.things.get_mut(k.id).unwrap().pos[1] += deep;
        }
        let th = self.thing(k.id).unwrap();
        let (mid, mass, free, size) = (V::from(th.pos), th.mass(), th.free, crate::math::cbrt(th.shape.volume()));
        let vel = if free { th.vel } else { self.carry_on(&k, mass, 0.) };
        let few = k.impulse == 0. || 2 * self.bodies.adrift() > BITS;
        let n = if few { 2 } else { self.many(k.id, k.speed / limit.max(0.05)) };
        // What is caught between two great weights is not hit any harder than they close at.
        let hit = if k.closing > 0. { k.speed.min(k.closing) } else { k.speed };
        let fast = if k.impulse == 0. { 0. } else { BURST * hit };
        for id in self.apart(k.id, n, vel) {
            let own = 0.3 + 0.7 * self.rand();
            let Some(th) = self.things.get_mut(id) else { continue };
            let dir = V::from(k.dir);
            let off = V::from(th.pos) - mid;
            let out = off - dir * off.dot(dir);
            let v = V::from(th.vel) + (out * (2. / size)).clamp_length_max(1.) * (fast * own) + dir * (0.5 * fast * own);
            (th.spent, th.vel) = (true, v.into());
            if let Some(b) = th.body { self.bodies.launch(b, v); }
        }
    }

    /// Rule 6 at rest: weigh what every hold carries. The most overloaded give; whatever is left with no way
    /// down to the ground comes loose; and the rest is weighed again, as often as the step has room for.
    pub(crate) fn settle(&mut self) {
        let _work = crate::trace::work(crate::trace::Weighing, "settle", 0);
        self.holds.sift(&self.things, &self.table, &self.pressed, &self.fields);
        if self.holds.list.is_empty() || !self.holds.due(self.ticks, self.beat) {
            return;
        }
        // A scene is taken as built once it has had a second to settle.
        let fresh = self.ticks <= SETTLED && (!self.fields.loaded() || self.steps == 0);
        // All of it before anything can happen to it, however long that takes.
        let mut effort = if fresh { i64::MAX } else { EFFORT };
        loop {
            let scene = Scene { things: &self.things, ground: &self.ground, table: &self.table, pressed: &self.pressed, fields: &self.fields, fresh, beat: self.beat };
            let gave = self.holds.weigh_fields(scene, &mut effort);
            let quiet = gave.nothing();
            if quiet && !self.notches.is_empty() { self.try_notches(); }
            self.gave_way(gave);
            if quiet {
                self.droop_on();
                return;
            }
        }
    }

    /// The holds that gave are heard, what is large breaks through, and what has no way down any more is loose; what is
    /// tough goes on hanging by where it gave.
    pub(crate) fn gave_way(&mut self, gave: Gave) {
        if crate::trace::debug(crate::trace::Breaking) && !gave.nothing() { crate::trace::said!(Breaking, "gave: {} holds, {} things loose, {} tipped", gave.snapped.len(), gave.loose.len(), gave.tipped.len()); }
        for k in gave.snapped {
            let h = self.holds.list[k];
            let stuff = self.things.get(h.a).map_or(NONE, |th| th.place.stuff);
            let stood = self.holds.strength(k, &self.things, &self.ground, &self.table);
            self.events.push(Event { what: What::Snap, at: h.at, size: stood / SNAP, stuff });
        }
        for (parts, crack) in gave.cracked {
            self.breaks_through(&parts, crack);
        }
        if !gave.loose.is_empty() {
            let threads = if self.steps > 0 { self.threads(&gave.loose) } else { Vec::new() };
            self.release(&gave.loose);
            self.hang(threads);
        }
        // What nothing steadies any more tips over: a small push, the way it falls.
        for (id, way) in gave.tipped {
            let Some((body, heft, at, stuff)) = self.things.get(id).and_then(|th| Some((th.body?, self.heft(th), th.low(), th.place.stuff))) else { continue };
            self.bodies.push(body, [way[0] * heft * TIPS, 0.0, way[1] * heft * TIPS]);
            self.events.push(Event { what: What::Snap, at, size: 0.3, stuff });
        }
    }

    /// What was worked out beside the world and counts from this beat on.
    pub(crate) fn answers(&mut self) {
        self.beat += 1;
        if !self.crowded() && self.holds.answered(self.beat) {
            let start = std::time::Instant::now();
            self.settle();
            self.spent.weighing += start.elapsed().as_secs_f64();
        }
    }

    /// A number from 0 up to 1, the same run of them for the same seed.
    pub(crate) fn rand(&mut self) -> f32 {
        self.rng ^= self.rng << 13;
        self.rng ^= self.rng >> 17;
        self.rng ^= self.rng << 5;
        (self.rng >> 8) as f32 / (1u32 << 24) as f32
    }
}
