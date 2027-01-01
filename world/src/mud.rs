//! Earth that is soaked deep down holds to itself no more: it is mud. Where water stands on it, or runs over it, for
//! long enough, it goes soft from the top down. Mud lies hardly steeper than water, runs like thick soup, and takes along
//! what lies and stands on it; what is heavy goes down in it and pushes it out from under itself. With no water on it it
//! drains and sets from below; with a dry skin it is firm at once, and while it is frozen it does not stir. It is the
//! same earth all the time.
use crate::bodies::STEP;
use crate::clods::cloddy;
use crate::ground::{sinks, Ground, FILM};
use crate::holds::Change;
use crate::stuff::{Stuff, StuffId, Table};
use crate::terrain::{grain, off, Bed};
use crate::things::ThingId;
use crate::World;
use rapier3d::math::Vector as V;
use std::collections::{BTreeMap, BTreeSet};

/// A loose layer out of which this has been pressed, and no more, is mud.
pub(crate) const SOGGY: f32 = 0.004;
/// Steps of the world from one look at what is soaked to the next, and from one sinking of what stands in it to the next.
const LOOKS: u64 = 30;
const SETTLES: u64 = 6;
/// Metres a second earth that lets all water through goes soft downwards, under how many metres of mud it does so half as
/// fast, and how deep at most.
const SOAKS: f32 = 0.12;
const HALVES: f32 = 0.2;
const DEEPEST: f32 = 0.6;
/// How many times as fast as a film sinks in, much water gets into the skin.
const PRESSES: f32 = 60.;
/// Metres of water on earth that do not soak it, and how many more do so with all they can.
const FILMY: f32 = 0.012;
const STANDS: f32 = 0.03;
/// Square metres of water a second that run off over each metre of a slope and do not soak it, and how many more do so
/// with all they can.
const TRICKLES: f32 = 0.006;
const STREAMS: f32 = 0.02;
/// How wet the skin is that counts as rained on; the part of the land from which on it has rained, and that where it has
/// all over; metres of water that leaves standing in the dips.
const DAMP: f32 = 0.7;
const SHOWER: f32 = 0.4;
const RAINED: f32 = 0.8;
const PUDDLES: f32 = 0.1;
/// Metres it is less soft where no water stands on it than beside that.
const UNDER: f32 = 0.15;
/// The part of its friction that mud has, how much more it holds to itself the thinner it lies (the slope a metre of it
/// stands at for that), and the part of the speed of dry earth it runs at. So a hillside stands until it is soaked deep
/// enough, and then all of it goes at once; and a tongue of mud comes to rest thick.
const SLIPS: f32 = 0.11;
const STIFF: f32 = 0.08;
const CREEPS: f32 = 0.4;
/// Metres of anything loose on it that go along as if they were mud.
const CRUST: f32 = 0.06;
/// Metres a second it drains from below when there is no water on it, if it lets all water through; and how wet its skin
/// has to be for it to be mud at all.
const DRAINS: f32 = 0.015;
const SETS: f32 = 0.45;
/// Metres of water that do not keep it from draining.
const THIN: f32 = 0.006;
/// Metres a second from which on running mud carries off what has its foot in it, and how deep it has to be for that.
const CARRIES: f32 = 0.15;
const ROOTS: f32 = 0.25;
/// The part of its speed against the mud a loose thing on it loses in a step.
const CLINGS: f32 = 0.12;
/// Metres a second that what is heavy goes down in it, how wide at least that has to be, and how deep it goes: under that
/// the earth is firm.
const SINKS: f32 = 0.03;
const BROAD: f32 = 0.35;
const SWALLOWS: f32 = 0.55;
/// The part of what it stands on that has to be soft for a building to go down as it stands, and for it to lean.
const MOST: f32 = 0.6;
const SIDE: f32 = 0.2;
/// How much heavier it is than the earth it is of, with the water in it.
const SODDEN: f32 = 1.2;

#[derive(Default)]
pub(crate) struct Mires {
    /// The columns with mud; not `known` until they were looked for in what was put away.
    soft: BTreeSet<usize>,
    known: bool,
    /// How fast it ran from a column in this step, metres a second along x and z.
    runs: BTreeMap<usize, [f32; 2]>,
    /// The columns that came to have some, or none, since what stands on them was last told.
    turned: Vec<usize>,
}

impl Bed {
    pub(crate) fn mud(&self) -> bool { self.loose && self.packed > 0. && self.packed < 0.01 }
}

/// Whether a stuff goes soft when it is soaked: what holds to itself dry, drinks, and goes along with water.
pub(crate) fn softens(s: &Stuff) -> bool { s.wears > 0. && s.soak > 0. && cloddy(s) }

impl Ground {
    /// Metres of mud on top of a column, under no more than a crust.
    pub fn mud(&self, t: &Table, i: usize) -> f32 {
        if !self.land.mires.soft.contains(&i) { return 0.; }
        let (area, c) = (self.area(), &self.cover[i]);
        let (mut on, mut deep) = (if c.mass > 0. && grain(t, c.stuff) { c.mass / (area * t.get(c.stuff).density) } else { 0. }, 0.);
        for b in self.land.beds.get(&i).into_iter().flatten().rev() {
            let d = b.depth(t, area);
            if b.mud() { deep += d; } else if deep == 0. && b.loose { on += d; } else { break; }
            if on > CRUST { return 0.; }
        }
        deep
    }

    /// The same where it is not frozen.
    pub(crate) fn runny(&self, t: &Table, i: usize) -> f32 {
        if self.hard(t, i) { 0. } else { self.mud(t, i) }
    }

    /// The friction by which the loose top of a column lies, if it has so much as it is, and the part of its speed it runs
    /// with. None: it does not run.
    pub(crate) fn slips(&self, t: &Table, i: usize, friction: f32) -> Option<(f32, f32)> {
        if self.hard(t, i) { return None; }
        let deep = self.mud(t, i);
        if deep <= 0. { return Some((friction, 1.)); }
        Some(((SLIPS * friction + STIFF / deep.max(0.02)).min(friction), CREEPS))
    }

    /// So much of the loose top of a column is about to run to the next.
    pub(crate) fn goes(&mut self, t: &Table, from: usize, to: usize, deep: f32) {
        let soft = self.mud(t, from);
        if soft <= 0. { return; }
        let v = deep * self.cell / (soft.max(0.1) * STEP);
        let run = self.land.mires.runs.entry(from).or_insert([0.; 2]);
        if to / self.w == from / self.w { run[0] += if to > from { v } else { -v } } else { run[1] += if to > from { v } else { -v } }
    }

    /// A column has mud now.
    pub(crate) fn soggy(&mut self, i: usize) { if self.land.mires.soft.insert(i) { self.land.mires.turned.push(i); } }

    /// So many metres more of a column go soft, from the top down, as far as it is earth.
    fn goes_soft(&mut self, t: &Table, i: usize, by: f32) {
        let area = self.area();
        self.found(t, i, self.mud(t, i) + CRUST + by);
        let beds = self.column(t, i);
        let (mut left, mut deep, mut dy, mut k) = (by, 0., 0., beds.len());
        while k > 0 && left > 1e-5 && deep < DEEPEST {
            k -= 1;
            let (b, d) = (beds[k], beds[k].depth(t, area));
            if b.mud() { deep += d; continue; }
            if b.gap.high > 0. || !softens(t.get(b.stuff)) { break; }
            let part = left.min(DEEPEST - deep).min(d);
            let all = part >= d - 1e-4;
            let soft = Bed { kg: if all { b.kg } else { b.kg * f64::from(part / d) }, packed: SOGGY, loose: true, ..b };
            beds[k].kg -= soft.kg;
            dy += soft.depth(t, area) - part;
            match beds.get_mut(k + 1).filter(|m| m.mud() && m.stuff == b.stuff) {
                Some(m) => m.kg += soft.kg,
                None => beds.insert(k + 1, soft),
            }
            if all { beds.remove(k); }
            (left, deep) = (left - part, deep + part);
        }
        if left >= by { return; }
        self.soggy(i);
        self.rise(i, dy);
    }

    /// So many metres of the mud of a column are earth again, from below.
    fn sets_firm(&mut self, t: &Table, i: usize, mut by: f32) {
        let area = self.area();
        let Some(beds) = self.land.beds.get_mut(&i) else { return };
        let mut dy = 0.;
        while by > 1e-5 {
            let Some(mut k) = beds.iter().position(Bed::mud) else { break };
            let (b, d) = (beds[k], beds[k].depth(t, area));
            let all = by >= d - 1e-4;
            let firm = Bed { kg: if all { b.kg } else { b.kg * f64::from(by / d) }, packed: 0., loose: false, ..b };
            dy += firm.depth(t, area) - by.min(d);
            by -= d;
            beds[k].kg -= firm.kg;
            match k.checked_sub(1).filter(|&u| beds[u].stuff == b.stuff && !beds[u].loose && beds[u].packed == 0. && beds[u].gap.high <= 0.) {
                Some(u) => beds[u].kg += firm.kg,
                None => { beds.insert(k, firm); k += 1; }
            }
            if all { beds.remove(k); }
        }
        if dy != 0. { self.rise(i, dy); }
    }

    /// What is soaked goes soft, and what is not any more sets.
    fn soak(&mut self, t: &Table) {
        let dt = LOOKS as f32 * STEP;
        if !std::mem::replace(&mut self.land.mires.known, true) {
            self.land.mires.soft = self.land.beds.iter().filter(|(_, b)| b.iter().any(Bed::mud)).map(|(&i, _)| i).collect();
        }
        if self.washed.is_empty() { return; }
        // Where nearly all of the land is wet it has rained, and that stands in every dip: it is not what soaks earth through.
        let (mut land, mut wet) = (0usize, 0usize);
        for i in self.in_use().filter(|&i| !self.washed[i]) {
            land += 1;
            wet += usize::from(self.soil[i].wet(t) > DAMP);
        }
        let rain = ((wet as f32 / land.max(1) as f32 - SHOWER) / (RAINED - SHOWER)).clamp(0., 1.);
        let hard = |g: &Ground, i: usize| {
            let deep = if g.pool[i].stuff == t.water && g.ice(i) <= 0. { g.depth(t, i) } else { 0. };
            if deep <= FILM || g.hard(t, i) || g.land.hung.contains_key(&i) { return 0.; }
            let (x, z) = g.flow(t, i);
            let runs = (x * x + z * z).sqrt() * deep;
            ((deep - FILMY - PUDDLES * rain) / STANDS).max((runs - TRICKLES * (1. + 4. * rain)) / STREAMS).clamp(0., 1.)
        };
        // What water stood on as the world began, and about that, has long got used to it.
        let (w, h) = (self.w, self.h);
        let old = |g: &Ground, i: usize| {
            let (x, z) = (i % w, i / w);
            (z.saturating_sub(2)..(z + 3).min(h)).any(|z| (x.saturating_sub(2)..(x + 3).min(w)).any(|x| g.washed[z * w + x]))
        };
        let squares = self.squares();
        let on: BTreeSet<usize> = self.awake().flat_map(|at| squares.rows(at).flatten()).chain(self.land.mires.soft.iter().copied()).collect();
        let on: Vec<(usize, f32)> = on.into_iter().filter(|&i| !self.washed[i]).map(|i| (i, hard(self, i))).filter(|&(i, hard)| hard > 0. && !old(self, i)).collect();
        for (i, hard) in on {
            let area = self.area();
            sinks(t, area, &mut self.pool[i], &mut self.soil[i], PRESSES * hard * dt);
            let soil = &self.soil[i];
            if soil.wet(t) < 0.9 { continue; }
            let slower = 1. + self.mud(t, i) / HALVES;
            self.goes_soft(t, i, SOAKS * t.get(soil.stuff).seep.sqrt() * hard * dt / slower);
        }
        // And it gets in from the side, ever less deep: under what stands there and keeps it off, and under the sward of a
        // slope.
        let soft: Vec<usize> = self.land.mires.soft.iter().copied().collect();
        let mut shut = BTreeMap::new();
        for &i in soft.iter().filter(|&&i| self.depth(t, i) > FILM || self.soil[i].wet(t) > 0.95) {
            let deep = self.runny(t, i);
            for j in self.beside(i).into_iter().flatten().filter(|&j| self.height[j] < self.height[i] + deep && self.depth(t, j) <= FILM) {
                let most: &mut (f32, f32) = shut.entry(j).or_default();
                if deep > most.0 { *most = (deep, self.soil[i].temp); }
            }
        }
        for (&j, &(deep, temp)) in &shut {
            let more = deep - UNDER - self.mud(t, j);
            if more <= 0.01 || !softens(t.get(self.soil[j].stuff)) || self.hard(t, j) || old(self, j) { continue; }
            self.steep_skin(t, j, 1., temp);
            self.goes_soft(t, j, more.min(0.5 * SOAKS * dt));
        }
        for i in soft {
            let s = self.soil[i];
            if self.hard(t, i) { continue; }
            if s.wet(t) < SETS {
                self.sets_firm(t, i, f32::INFINITY);
            } else if self.depth(t, i) <= THIN && !shut.contains_key(&i) {
                self.sets_firm(t, i, DRAINS * t.get(s.stuff).seep.sqrt() * dt);
            }
            if !self.land.beds.get(&i).is_some_and(|b| b.iter().any(Bed::mud)) {
                self.land.mires.soft.remove(&i);
                self.land.mires.turned.push(i);
            }
        }
    }

    /// Mud goes out from under these columns, so many metres of it, to those around them.
    fn yields(&mut self, t: &Table, under: &BTreeSet<usize>, by: f32) {
        let out = under.iter().map(|&i| (i, by.min(self.mud(t, i) + CRUST))).collect();
        self.presses(t, &out);
    }

    /// So many metres of each of these columns go to those around them, mud as mud and the rest loose.
    pub(crate) fn presses(&mut self, t: &Table, under: &BTreeMap<usize, f32>) {
        let ring: BTreeSet<usize> = under.keys().flat_map(|&i| self.beside(i)).flatten().filter(|j| !under.contains_key(j)).collect();
        if ring.is_empty() { return; }
        let mut out: BTreeMap<(StuffId, bool), (f64, f32, f32)> = BTreeMap::new();
        for (&i, &by) in under {
            let mut left = by;
            while left > 1e-5 {
                let Some((b, water, temp)) = self.take(t, i, left) else { break };
                left -= b.depth(t, self.area());
                let lot = out.entry((b.stuff, b.mud())).or_default();
                *lot = (lot.0 + b.kg, lot.1 + water, temp);
            }
        }
        for ((stuff, mud), (kg, water, temp)) in out {
            let n = ring.len();
            for &j in &ring { self.lay_on(t, j, stuff, kg / n as f64, water / n as f32, temp, if mud { SOGGY } else { 0. }); }
        }
    }

    /// Kilograms on a square metre that the mud these columns are of bears up of what is in it down to there.
    fn bears(&self, t: &Table, under: &BTreeSet<usize>, low: f32) -> f32 {
        let (mut high, mut n) = (0., 0);
        for j in under.iter().flat_map(|&i| self.beside(i)).flatten().filter(|j| !under.contains(j)) { (high, n) = (high + self.height[j], n + 1); }
        let heavy = under.first().map_or(0., |&i| t.get(self.soil[i].stuff).density * SODDEN);
        let deep = (high / n.max(1) as f32 - low).max(0.);
        if deep < SWALLOWS { deep * heavy } else { f32::INFINITY }
    }
}

impl World {
    /// Before the ground is seen to (`terrain`): what goes soft, what sets, and what goes down in it.
    pub(crate) fn mire(&mut self) {
        if self.steps % LOOKS == 0 {
            self.ground.soak(&self.table);
            let turned = std::mem::take(&mut self.ground.land.mires.turned);
            if !turned.is_empty() { self.nearby.refresh(&self.ground, &self.things); }
            for i in turned {
                for &id in self.nearby.over(i) { if self.holds.foot(id).is_some() { self.holds.notify(id, Change::Support); } }
            }
        }
        if self.steps % SETTLES == 0 && !self.ground.land.mires.soft.is_empty() && !self.building.busy() { self.go_down(); }
    }

    fn go_down(&mut self) {
        self.nearby.refresh(&self.ground, &self.things);
        let by = SINKS * SETTLES as f32 * STEP;
        let (mut loose, mut held) = (BTreeSet::new(), BTreeSet::new());
        for &i in &self.ground.land.mires.soft {
            if self.ground.runny(&self.table, i) < 0.02 { continue; }
            for &id in self.nearby.over(i) {
                let Some(th) = self.things.get(id).filter(|th| !th.spent && th.base() < self.ground.height[i] + 0.06) else { continue };
                if !th.free { held.insert(id); } else if th.broad() >= BROAD && V::from(th.vel).length() < 0.6 { loose.insert(id); }
            }
        }
        for id in loose {
            let (g, t, th) = (&mut self.ground, &self.table, self.things.get(id).unwrap());
            let under: BTreeSet<usize> = th.columns(g).into_iter().filter(|&i| {
                let [x, _, z] = g.center(i);
                off(th, [x, th.pos[1], z]) < 0.5 * g.cell - 0.02 && th.base() < g.height[i] + 0.1
            }).collect();
            if under.is_empty() || g.bears(t, &under, th.base()) >= th.mass() / (under.len() as f32 * g.area()) { continue; }
            g.yields(t, &under, by);
            if let Some(b) = th.body { self.bodies.wake(b); }
        }
        let mut seen: BTreeSet<ThingId> = BTreeSet::new();
        let mut leans = Vec::new();
        for first in held {
            if self.holds.foot(first).is_none() || !seen.insert(first) { continue; }
            let (mut lot, mut next) = (vec![first], 0);
            while let Some(&id) = lot.get(next) {
                next += 1;
                lot.extend(self.holds.joined(id).filter(|&other| seen.insert(other)));
            }
            let (g, t) = (&mut self.ground, &self.table);
            let (mut under, mut kg, mut low) = (BTreeSet::new(), 0., f32::INFINITY);
            for &id in &lot {
                let Some(th) = self.things.get(id) else { continue };
                kg += th.mass();
                if self.holds.foot(id).is_none() { continue; }
                low = low.min(th.base());
                under.extend(th.columns(g).into_iter().filter(|&i| th.base() < g.height[i] + 0.1));
            }
            let soft: BTreeSet<usize> = under.iter().copied().filter(|&i| g.runny(t, i) > by).collect();
            let needs = kg / (under.len() as f32 * g.area());
            if (soft.len() as f32) < MOST * under.len() as f32 {
                // The rest holds it up: it goes down on the side that is soft.
                let gives = |&i: &usize| softens(t.get(g.soil[i].stuff)) && !g.hard(t, i);
                if soft.len() as f32 >= SIDE * under.len() as f32 && under.iter().all(gives) && g.bears(t, &soft, low) < needs { leans.push((lot, under, soft)); }
                continue;
            }
            if g.bears(t, &under, low) >= needs { continue; }
            // All the rest of what it stands on bears the more for it, and gives too, if it is earth.
            let firm: Vec<usize> = under.iter().copied().filter(|&i| g.runny(t, i) <= by).collect();
            if firm.iter().any(|&i| !softens(t.get(g.soil[i].stuff)) || g.hard(t, i)) { continue; }
            for i in firm { g.goes_soft(t, i, 1.5 * by); }
            g.yields(t, &under, by);
            for id in lot {
                let Some(th) = self.things.get_mut(id).filter(|th| !th.free) else { continue };
                th.pos[1] -= by;
                th.moved = true;
                if let Some(b) = th.body { self.bodies.lower(b, by); }
                self.nearby.moved(id);
                self.holds.lower(id, by);
            }
        }
        for (lot, under, soft) in leans { self.leans(&lot, &under, &soft, by); }
    }

    /// Mud that runs takes along what lies on it, and what has its foot in it; what comes onto it sticks.
    pub(crate) fn mud_runs(&mut self) {
        let runs = std::mem::take(&mut self.ground.land.mires.runs);
        if self.ground.land.mires.soft.is_empty() { return; }
        let (g, t) = (&self.ground, &self.table);
        if !runs.is_empty() { self.nearby.refresh(g, &self.things); }
        for (&i, v) in &runs {
            let fast = (v[0] * v[0] + v[1] * v[1]).sqrt();
            if fast < 0.02 { continue; }
            for &id in self.nearby.over(i) {
                let Some(th) = self.things.get(id).filter(|th| th.base() < g.height[i] + 0.1) else { continue };
                if th.free { if let Some(b) = th.body { self.bodies.wake(b); } continue; }
                let Some(k) = self.holds.foot(id).filter(|_| fast > CARRIES && g.mud(t, i) > ROOTS) else { continue };
                let at = self.holds.list[k].at;
                if g.at(at[0], at[2]) == Some(i) && self.holds.undo(k) { self.holds.notify(id, Change::Support); }
            }
        }
        for th in self.things.moving().filter(|th| !th.spent) {
            let (Some(b), Some(i)) = (th.body, g.at(th.pos[0], th.pos[2])) else { continue };
            if !g.land.mires.soft.contains(&i) || th.base() > g.height[i] + 0.06 || g.runny(t, i) <= 0. { continue; }
            self.bodies.drag(b, CLINGS, 0.5 * CLINGS, runs.get(&i).copied().unwrap_or_default());
        }
    }
}
