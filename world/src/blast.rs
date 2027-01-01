//! What is let loose in one spot faster than the air can make way for it runs out from there as a wave: what a
//! blow had left over once it broke what it broke, the air that something faster than sound tears open, a
//! hand. It presses on the broad side of what it meets, so that a pane is gone where a boulder does not stir;
//! it drives a bowl into the ground under it and throws the water off. It does not know what let it loose.
use crate::bodies::STEP;
use crate::breaks::Knock;
use crate::ground::FILM;
use crate::stuff::{StuffId, NONE};
use crate::things::{Shape, Thing, ThingId};
use crate::{Event, Spray, What, World};
use rapier3d::math::Vector as V;

/// Kilojoules. Less than this is a bang and no more: it stays where it was, as heat.
const LEAST: f32 = 20.;
/// Metres per second the front runs at, and how many of its own sizes out it is only heard.
const FRONT: f32 = 240.;
const FAR: f32 = 6.;
/// Pascal seconds on what stands a metre off from one kilojoule. It grows with the energy to the two thirds and
/// falls with the distance, as of any charge; about six times what real air passes on, to be seen.
const PUSH: f32 = 4.;
/// Metres per second nothing is blown faster than, and the part of the energy that can end up as motion.
pub(crate) const WIND: f32 = 60.;
const MOVES: f32 = 0.4;
/// The part of it that breaks what it meets, right there and spread evenly all round; and how many times what a cubic
/// metre has in it, of all the wave has run through, it presses on that with. Where that is less than what the stuff holds
/// together with it breaks nothing out, it only pushes. What is no wider than this share of its size it is soon round,
/// and presses on from behind as well: a wall goes where a post stays.
const TEARS_IN: f32 = 0.15;
const PRESSES: f32 = 5.;
const ROUND: f32 = 0.1;
/// How many things are blown in one step of motion: a great one works its way through a house in a few. What it breaks
/// a piece out of counts for so many.
const BLOWN: usize = 48;
const PIECE_OUT: usize = 16;
/// When several fronts compete for the step, a test that releases no
/// new body gets only a fraction of a birth's budget. Still bound the
/// number of cheap tests, even if a whole row of walls stands firm.
const CHECKS: usize = 16;
/// Metres per second of a push too soft to be worth telling.
const STIRS: f32 = 0.3;
/// How many waves the air torn open in one step of motion is told in.
const TEARS: usize = 16;
/// Metres per second sound runs at, kilograms in a cubic metre of air, and the part of a blow's rest that
/// stays in the thing as heat.
const SOUND: f32 = 340.;
const AIR: f32 = 1.2;
const WARMS: f32 = 0.2;
/// The part that goes into the ground it is let loose on, how deep a bowl it drives for its width, and what
/// share of it a pool of water gives way to, in pascals.
const DOWN: f32 = 0.5;
const BOWL: f32 = 0.36;
const WATER: f32 = 25_000.;

/// How many of its own sizes out it clears the air of what is in it, and how fast that goes from its middle; and the part of it
/// that heats the air right there.
const SWEEPS: [f32; 2] = [4., 16.];
const SCALDS: f32 = 0.2;

pub(crate) struct Wave {
    at: V,
    kj: f32,
    /// What it blows about first: the ground, or what was hit.
    stuff: StuffId,
    /// How far the front has come, what it can still set going, and whom it has met that has yet to feel it.
    out: f32,
    left: f32,
    met: Vec<Met>,
}

/// What the waves have for something they met: newton seconds, their moment, and the kilojoules that go into breaking it.
/// How heavy it is, how near to it the nearest of them was let loose, and where.
#[derive(Clone, Copy)]
pub(crate) struct Met {
    id: ThingId,
    generation: u32,
    push: V,
    twist: V,
    tears: f32,
    kg: f32,
    near: f32,
    from: V,
    /// How much of the push what it hangs together with has had already. It is owed the rest: nothing while it only waits
    /// for its turn, and what a later wave had for it once that has come by.
    had: V,
}

impl Met {
    /// Which share of the push it takes: a wind cannot make it faster than itself.
    fn most(&self) -> f32 {
        (WIND * self.kg / self.push.length().max(1e-6)).min(1.)
    }

    /// Several fronts on one thing are one push. They tear at the side that looks to the nearest.
    fn join(&mut self, other: &Met) {
        if other.near < self.near {
            (self.near, self.from) = (other.near, other.from);
        }
        self.push += other.push;
        self.twist += other.twist;
        self.tears += other.tears;
        self.had += other.had;
    }
}

mod streets;

/// Metres: the ball of air at rest that has as much in it.
pub(crate) fn size(kj: f32) -> f32 {
    crate::math::cbrt(kj / 100.)
}

impl Thing {
    /// Square metres of it seen along a direction of the world.
    pub(crate) fn seen(&self, dir: V) -> f32 {
        let h = self.shape.half();
        let d = V::from(self.turned_back(dir.into())).abs();
        let box_ = 4. * (d.x * h[1] * h[2] + d.y * h[0] * h[2] + d.z * h[0] * h[1]);
        match self.shape {
            Shape::Ball { r } => std::f32::consts::PI * r * r,
            Shape::Hull(ref hull) => hull.shown(self.turned_back(dir.into()).into()),
            _ => box_ * self.shape.round(),
        }
    }
}

/// Sound can spend only the work already lost to air drag this step.
/// The moving object may turn, stop, or meet several targets. Each piece
/// of its actual path draws from the same allowance.
pub(crate) struct Sonic {
    kj: f32,
    area: f32,
    points: usize,
}

impl Sonic {
    pub(crate) fn from_drag(th: &Thing, v: V) -> Option<Self> {
        if v.length_squared() <= SOUND * SOUND { return None; }
        let mass = th.mass();
        if mass <= 0. { return None; }
        let dv = th.wind_force(v) * (STEP / mass);
        // K(v) - K(v + dv), without subtracting two large squared speeds.
        let kj = -0.0005 * mass * dv.dot(2. * v + dv);
        if !(kj >= LEAST && kj.is_finite()) { return None; }
        Some(Self { kj, area: th.seen(v.normalize_or_zero()), points: TEARS })
    }

    pub(crate) fn along(&mut self, world: &mut World, from: V, to: V, seconds: f32) {
        if seconds <= 0. || self.points == 0 { return; }
        let path = to - from;
        let length = path.length();
        let speed = length / seconds;
        if !(speed > SOUND && speed.is_finite()) { return; }
        let work = (0.0005 * AIR * self.area * speed * speed * length).min(self.kj);
        let n = ((work / LEAST) as usize).min(self.points);
        if n == 0 { return; }
        let share = work / n as f32;
        self.points -= n;
        self.kj = (self.kj - work).max(0.);
        for k in 0..n {
            world.tear(from + path * ((k as f32 + 0.5) / n as f32), share);
        }
    }
}

impl World {
    /// Arrivals still waiting for a turn. Some targets may have broken
    /// or gone since the front went by. Count those checks as work too.
    pub fn pending_blast_hits(&self) -> usize {
        self.blows.len()
    }

    /// Feed the replay check in delivery order, including fronts still
    /// travelling. Two identical pictures can have different futures.
    /// This walks the whole queue. Use pending_blast_hits on the HUD.
    pub fn visit_blast_queue(&self, mut word: impl FnMut(u32)) {
        for w in &self.waves {
            word(w.stuff as u32);
            for v in [w.at.x, w.at.y, w.at.z, w.kj, w.out, w.left] { word(v.to_bits()); }
        }
        for m in &self.blows {
            word(m.id);
            word(m.generation);
            word(self.things.generation(m.id));
            for v in [m.push, m.twist, m.had].into_iter().flat_map(|v| v.to_array()).chain([m.tears]) { word(v.to_bits()); }
        }
    }

    /// Let loose so many kilojoules at a point, all at once.
    pub fn blast(&mut self, at: [f32; 3], kj: f32) {
        let stuff = self.ground.at(at[0], at[2]).map_or(NONE, |i| self.ground.soil[i].stuff);
        self.let_loose(at.into(), kj, stuff);
    }

    pub(crate) fn let_loose(&mut self, at: V, kj: f32, stuff: StuffId) {
        if !(kj >= LEAST) || !at.is_finite() {
            return;
        }
        // Two next to each other in the same step are one.
        if let Some(w) = self.waves.iter_mut().find(|w| w.out == 0. && w.at.distance(at) < 0.5 * size(w.kj + kj)) {
            w.at = (w.at * w.kj + at * kj) / (w.kj + kj);
            w.kj += kj;
            w.left = w.kj * MOVES;
        } else {
            self.waves.push(Wave { at, kj, stuff, out: 0., left: kj * MOVES, met: Vec::new() });
        }
    }

    /// What a blow had left once it broke what it broke, and dug what it dug. The nearer to the speed of
    /// sound it came the more of that bursts out, on the side it came from; what comes down broader than
    /// that would reach just lies there. The kilojoules that stay in what met are returned. `dir`: the way
    /// it went, `wide`: metres from its middle to its edge.
    pub(crate) fn burst(&mut self, at: V, dir: V, wide: f32, speed: f32, kj: f32, stuff: StuffId) -> f32 {
        let out = kj * (1. - WARMS) * (speed / SOUND).min(1.);
        if !(out >= LEAST) || size(out) < wide {
            return kj;
        }
        self.let_loose(at - dir * (0.4 * size(out)), out, stuff);
        kj - out
    }

    pub(crate) fn tear(&mut self, at: V, kj: f32) {
        self.let_loose(at, kj, NONE);
    }

    /// The fronts run on by one step of motion.
    pub(crate) fn run_waves(&mut self) {
        if self.waves.is_empty() && self.blows.is_empty() {
            return;
        }
        let began = std::time::Instant::now();
        let mut waves = std::mem::take(&mut self.waves);
        // New fronts have not travelled yet. Put simultaneous sources in
        // a stable spatial order, leaving the older queue's cursor intact.
        let fresh = waves.partition_point(|w| w.out > 0.);
        waves[fresh..].sort_by(|a, b| {
            a.at.x.total_cmp(&b.at.x)
                .then_with(|| a.at.z.total_cmp(&b.at.z))
                .then_with(|| a.at.y.total_cmp(&b.at.y))
                .then_with(|| a.kj.total_cmp(&b.kj))
        });
        for w in &mut waves {
            if w.out == 0. {
                self.events.push(Event { what: What::Blast, at: w.at.into(), size: w.kj * 0.001, stuff: w.stuff });
                self.air.plumes.add([w.at.x, w.at.z], w.kj * (1. - MOVES), 0., 0.);
                self.stirs(w.at, SWEEPS[0] * size(w.kj), SWEEPS[1], V::ZERO);
                self.gas.heat(w.at.into(), 0.6 * size(w.kj), SCALDS * w.kj);
                self.blast_litter(w.at, w.kj);
                self.crater(w.at, w.kj, w.stuff);
            }
        }
        // All waves encounter the same parts before any of those parts split. What they have for one thing is one blow, with
        // what it had not yet felt of earlier ones: there are never more of them than things, however many waves run.
        self.fronts(&mut waves);
        let mut blows = std::mem::take(&mut self.blows);
        for w in &mut waves { blows.append(&mut w.met); }
        let place = |a: &Met, b: &Met| a.near.total_cmp(&b.near).then_with(|| a.from.x.total_cmp(&b.from.x))
            .then_with(|| a.from.z.total_cmp(&b.from.z)).then_with(|| a.from.y.total_cmp(&b.from.y));
        blows.sort_by(|a, b| (a.id, a.generation).cmp(&(b.id, b.generation)).then_with(|| place(a, b)));
        blows.dedup_by(|b, a| {
            let same = (a.id, a.generation) == (b.id, b.generation);
            if same { a.join(b); }
            same
        });
        // What neither stirs it nor breaks anything out of it is over.
        blows.retain(|m| m.tears > 0. || m.push.length_squared() >= crate::math::square(STIRS * m.kg));
        // The nearest first. What breaks is dear, what stands firm costs next to nothing.
        blows.sort_by(|a, b| a.near.total_cmp(&b.near).then(a.id.cmp(&b.id)));
        // What hangs together loose is pushed by all of its parts at once, before any of them goes: its joins have to pass that on.
        // Those that have to wait for their turn stay in the queue, and have had it.
        let mut pushes = Vec::new();
        for m in blows.iter_mut().filter(|m| self.things.generation(m.id) == m.generation) {
            let Some(th) = self.thing(m.id).filter(|th| th.free && !th.spent && m.push.length_squared() >= crate::math::square(STIRS * m.kg)) else { continue };
            if th.body.is_none_or(|b| self.bodies.alone(b)) { continue; }
            let all = m.push * m.most();
            if all != m.had { pushes.push((m.id, all - m.had, V::from(th.pos))); }
            m.had = all;
        }
        self.shove(&pushes);
        let (mut left, mut felt) = (BLOWN * CHECKS, 0);
        while left > 0 && felt < blows.len() {
            left = left.saturating_sub(self.press(blows[felt]));
            felt += 1;
        }
        blows.drain(..felt);
        self.blows = blows;
        waves.retain(|w| w.out < FAR * size(w.kj));
        waves.append(&mut self.waves);
        self.waves = waves;
        self.spent.breaking += began.elapsed().as_secs_f64();
    }

    fn press(&mut self, m: Met) -> usize {
        if self.things.generation(m.id) != m.generation { return 1; }
        let Some(th) = self.thing(m.id).filter(|th| !th.spent) else { return 1 };
        let (free, limb) = (th.free, th.limb);
        if limb != 0 { self.folk.gusts.push((m.id, m.push.length())); }
        let born = self.things.born.len();
        self.blown(m.id, m.push * m.most(), m.twist * m.most(), m.had);
        if self.blasted(m.id, m.from, m.tears) { return PIECE_OUT * CHECKS; }
        if self.things.born.len() != born || !free && self.thing(m.id).is_none_or(|th| th.free) {
            return CHECKS;
        }
        1
    }

    /// The sum determining the remaining energy must visit parts in
    /// number order, even when independent fronts are worked in parallel.
    fn front_hits<'a>(things: &crate::things::Things, fields: &crate::fields::Fields, table: &crate::stuff::Table, w: &mut Wave,
                      from: f32, hard: f32, parts: impl Iterator<Item = &'a Thing>) {
        let to = w.out;
        let least = 0.4 * size(w.kj);
        // Whom with what, and kilojoules of motion.
        let mut met: Vec<(Met, f32)> = Vec::new();
        for th in parts.filter(|th| !th.spent) {
            let mid = V::from(th.pos);
            let distance = mid.distance(w.at);
            let radius = th.shape.reach();
            if distance > to + radius {
                continue;
            }
            // A convex fragment's nearest point can be expensive to find.
            // If the sphere enclosing it is fully behind this front, none
            // of its faces can be reached again. Allow a margin for the
            // rotation and use the original projection near the boundary.
            if distance + radius * 1.01 + 0.01 < from {
                let [x, y, z, s] = th.rot;
                if (x*x + y*y + z*z + s*s - 1.).abs() < 0.001 {
                    continue;
                }
            }
            let near = V::from(th.nearest(w.at.into())).distance(w.at);
            if near >= to || near < from || fields.sheltered(w.at, mid) {
                continue;
            }
            let (spots, n) = th.spots(0.8);
            let (mut push, mut twist) = (V::ZERO, V::ZERO);
            for &p in &spots[..n] {
                let away = V::from(p) - w.at;
                let r = away.length();
                let dir = away.try_normalize().unwrap_or(V::Y);
                let j = dir * (hard / r.max(least) * th.seen(dir) / n as f32);
                push += j;
                twist += (V::from(p) - mid).cross(j);
            }
            let kg = th.mass().max(0.01);
            let most = (WIND * kg / push.length().max(1e-6)).min(1.);
            // As much of it as there is of the thing to see from there, and farther off it only presses.
            let (r, all) = (near.max(least), 4. * std::f32::consts::PI);
            let takes = table.get(th.place.stuff).strong * th.sound();
            let tears = if PRESSES * w.kj * 3. / (all * r * r * r) > takes {
                let (wide, share) = (th.broad(), (th.seen((mid - w.at).try_normalize().unwrap_or(V::Y)) / (all * r * r)).min(0.5));
                TEARS_IN * w.kj * share * crate::math::square(least / r) * wide / (wide + ROUND * size(w.kj))
            } else { 0. };
            let hit = Met { id: th.id, generation: things.generation(th.id), push: push * most, twist: twist * most, tears, kg, near, from: w.at, had: V::ZERO };
            met.push((hit, 0.0005 * (push * most).length_squared() / kg));
        }
        // It cannot set more going than it has.
        let all: f32 = met.iter().map(|m| m.1).sum();
        let share = (w.left / all.max(1e-6)).min(1.).sqrt();
        w.left -= all * share * share;
        w.met.extend(met.into_iter().map(|(m, _)| Met { push: m.push * share, twist: m.twist * share, ..m }));
    }

    /// One thing takes what the wave has for it, as it would a knock: what stands is torn off only if that is
    /// more than its own holds can take in so short a time.
    /// `had`: so much of the push what it hangs together with has had already (`shove`).
    fn blown(&mut self, id: ThingId, push: V, twist: V, had: V) {
        let Some(th) = self.things.get_mut(id).filter(|th| !th.spent) else { return };
        let (kg, size) = (th.mass().max(0.01), push.length());
        if size < STIRS * kg {
            return;
        }
        let owed = push - had;
        if let Some(b) = th.body.filter(|_| th.free && owed != V::ZERO) {
            if self.bodies.alone(b) {
                th.vel = (V::from(th.vel) + owed / kg).into();
            }
            self.bodies.push(b, owed.into());
        }
        let th = self.thing(id).unwrap();
        let limit = self.limit(th);
        if !th.free || limit > 0. && size / kg > limit {
            self.knocked(Knock { id, dir: (push / size).into(), speed: size / kg, impulse: size, felt: size, ..Default::default() });
        }
        if let Some(b) = self.things.get(id).filter(|th| th.free).and_then(|th| th.body) {
            self.bodies.twist(b, twist);
        }
    }

    /// The ground gives as `stands` says it does, and the bowl is as big as the work that went into it.
    /// Where it was a liquid that went off all at once, that is out of the way then, and the ground under it stays.
    fn crater(&mut self, at: V, kj: f32, stuff: StuffId) {
        let Some(i) = self.ground.at(at.x, at.z) else { return };
        if at.y < self.ground.height[i] - crate::hollows::VOXEL { return self.burst_open(at, DOWN * kj * 1000.); }
        let deep = self.ground.depth(&self.table, i);
        let high = at.y - self.ground.height[i] - deep;
        let work = DOWN * kj * (1. - high.max(0.) / size(kj)).clamp(0., 1.) * 1000.;
        // Under what it does not crack through it is out of reach.
        let covers = |id| self.thing(id).is_some_and(|th| !th.spent && self.breaks_out(th, 0.001 * work) < self.solid(th));
        if work <= 0. || self.bodies.stands(at, -V::Y, high.max(0.) + deep, &covers).is_some() {
            return;
        }
        let steam = crate::melts::liquid(&self.table, stuff);
        let left = if deep > FILM { self.part_water(at, work, steam.then_some(stuff)) } else { work };
        if steam { return; }
        self.bowl([at.x, at.z], left, BOWL);
    }

    /// A pool gives way first: what stood there is thrown up and out. Returns the joules left for the ground.
    /// `only`: nothing but that.
    fn part_water(&mut self, at: V, work: f32, only: Option<StuffId>) -> f32 {
        let (g, t) = (&mut self.ground, &self.table);
        let wide = crate::math::cbrt(work / WATER / (0.5 * std::f32::consts::PI * BOWL));
        if wide < 0.5 * g.cell {
            return work;
        }
        let (mut spent, mut pushed) = (0., Vec::new());
        for (i, r) in g.about([at.x, at.z], wide) {
            let depth = g.depth(t, i);
            let take = (BOWL * wide * (1. - crate::math::square(r / wide))).min(depth - FILM);
            if take < 0.02 || only.is_some_and(|o| o != g.pool[i].stuff) {
                continue;
            }
            let p = &mut g.pool[i];
            let kg = p.mass * (take / depth);
            p.mass -= kg;
            let (stuff, temp) = (p.stuff, p.temp);
            spent += take * g.area() * WATER;
            let c = g.center(i);
            let out = V::new(c[0] - at.x, 0., c[2] - at.z).normalize_or_zero();
            let away = out * (1. + 4. * r / wide);
            let vel = away + V::Y * (3. + 4. * (1. - r / wide));
            // What stays goes the same way.
            pushed.push((i, [away.x, away.z]));
            self.spray.push(Spray { at: [c[0], c[1] + depth, c[2]], vel: vel.into(), kg, stuff, temp, wet: 0., seed: crate::spray::number(i, 0) });
        }
        for (i, by) in pushed {
            g.shove(t, &[i], by.map(|v| v * 1e4), by);
        }
        (work - spent).max(0.)
    }
}
