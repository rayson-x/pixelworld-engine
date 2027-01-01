//! What lies on the ground as a soft blanket: snow, and whatever else its row says can be pressed together (`packs`).
//! It lies on the ground and is no part of it: it raises nothing. What comes down on it sinks in until it is pressed firm
//! enough to bear that, and leaves its print; what goes through it pushes it along; heaped too steep it slides. It warms,
//! melts and wets what is under it by the lines of its row, and comes from the sky when it is cold enough (`flakes`).
//! Pressed on when it is firm, or frozen with its own melt in it, it is ice from then on (`firn`).
use crate::bodies::STEP;
use crate::ground::{Ground, RAIN, SUN};
use crate::place::{bathe, share_heat, turn, Flame, Place};
use crate::spray::Spray;
use crate::stuff::{Phase, StuffId, Table, NONE};
use crate::things::Shape;
use crate::{World, TICK};
use rapier3d::math::Vector as V;
use std::collections::{BTreeMap, BTreeSet};

/// Samples along one side of a column of what was pressed into it.
pub const FINE: usize = 4;
/// Metres: thinner than this it keeps no print and slides nowhere.
const THIN: f32 = 0.015;
/// How much more of it comes down than of rain: it is not to take all day.
const FALLS: f32 = 2.;
/// Each column is worked out once in so many ticks.
const TURNS: usize = 4;
/// The part of the sunshine that does not go back up off it.
const DARK: f32 = 0.25;
/// Metres of it that come down on a print and leave it half as deep.
const FILLS: f32 = 0.05;
/// Of what lies in the way of what goes through it, the part that goes along with that.
const GOES: f32 = 0.7;
/// Columns looked at for sliding in one tick.
const LOOKS: usize = 3000;
/// Metres of water that swallow it.
const DROWNS: f32 = 0.02;

/// So much of one stuff lying somewhere.
#[derive(Clone, Copy, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct Lies {
    pub stuff: StuffId,
    pub kg: f32,
    pub temp: f32,
}

#[derive(Default)]
pub struct Drifts {
    /// On the ground of each column, and on top of what stands over it, with how high that is. Empty until something does.
    on: Vec<Lies>,
    over: Vec<(Lies, f32)>,
    /// Metres that were pressed away, `FINE` samples along each side of a column.
    prints: Vec<f32>,
    dented: BTreeSet<usize>,
    steep: BTreeSet<usize>,
    /// The column it went on from the last time, so that each gets its turn when it is too much for one tick.
    from: usize,
    /// Columns where some lies.
    many: usize,
    /// Grows whenever a print is another, and the columns that look another way since that was last asked.
    pub(crate) version: u64,
    changed: Vec<usize>,
}

impl Drifts {
    fn open(&mut self, n: usize) {
        if self.on.is_empty() {
            self.on = crate::squares::blank(n);
            self.over = crate::squares::blank(n);
            self.prints = crate::squares::blank(n * FINE * FINE);
        }
    }

    pub(crate) fn lies(&self, i: usize) -> bool {
        self.on.get(i).is_some_and(|l| l.kg > 0.)
    }

    /// What lies on a column: nothing where there is none.
    pub fn at(&self, i: usize) -> Lies {
        self.on.get(i).copied().filter(|l| l.kg > 0.).unwrap_or_default()
    }

    /// Kilograms of a stuff in all of it.
    pub(crate) fn all(&self, stuff: StuffId) -> f64 {
        self.on.iter().chain(self.over.iter().map(|o| &o.0)).filter(|l| l.stuff == stuff).map(|l| l.kg as f64).sum()
    }

    fn put(&mut self, i: usize, l: Lies) {
        self.many += usize::from(l.kg > 0.);
        self.many -= usize::from(self.on[i].kg > 0.);
        self.on[i] = l;
        self.changed.push(i);
    }

    /// Where in the sheet of prints a sample of a column is, by the number of the column and the sample in it.
    fn sample(w: usize, i: usize, a: usize, b: usize) -> usize {
        ((i / w) * FINE + b) * w * FINE + (i % w) * FINE + a
    }

    /// Metres pressed away, `FINE` samples along each side of a column, row by row (none as long as nothing lay
    /// anywhere), and a number that is another whenever they are.
    pub fn prints(&self) -> (&[f32], u64) {
        (&self.prints, self.version)
    }
}

fn joined(a: Lies, b: Lies) -> Lies {
    let kg = a.kg + b.kg;
    Lies { stuff: if b.kg > a.kg { b.stuff } else { a.stuff }, kg, temp: (a.temp * a.kg + b.temp * b.kg) / kg.max(1e-6) }
}

/// What lies on top of a heap holds so much less steeply than the rest, and so do less metres of it than that.
const ROUND: f32 = 0.5;
const FOOT: f32 = 0.25;

impl Ground {
    /// Metres of it that lie on a column, prints not counted.
    pub fn drifted(&self, t: &Table, i: usize) -> f32 {
        self.drift.on.get(i).filter(|l| l.kg > 0.).map_or(0., |l| l.kg / (t.get(l.stuff).density * self.area()))
    }

    /// Metres of it on top of what stands over a column.
    pub fn capped(&self, t: &Table, i: usize) -> f32 {
        self.drift.over.get(i).map(|o| o.0).filter(|l| l.kg > 0.).map_or(0., |l| l.kg / (t.get(l.stuff).density * self.area()))
    }

    /// Metres of it that were pressed away on a column, on the average.
    pub(crate) fn pressed(&self, i: usize) -> f32 {
        if !self.drift.dented.contains(&i) { return 0.; }
        (0..FINE * FINE).map(|k| self.drift.prints[Drifts::sample(self.w, i, k % FINE, k / FINE)]).sum::<f32>() / (FINE * FINE) as f32
    }

    /// More of it comes to a column: it fills the prints there. `heaped`: all at once, so that it may slide.
    pub(crate) fn drift_in(&mut self, t: &Table, i: usize, more: Lies, heaped: bool) {
        if more.kg <= 0. || more.stuff == NONE { return; }
        self.drift.open(self.height.len());
        let all = joined(self.drift.on[i], more);
        self.drift.put(i, all);
        let new = more.kg / (t.get(more.stuff).density * self.area());
        if self.drift.dented.contains(&i) {
            let (keep, mut left) = (0.5f32.powf(new / FILLS), false);
            for k in 0..FINE * FINE {
                let d = &mut self.drift.prints[Drifts::sample(self.w, i, k % FINE, k / FINE)];
                *d = (*d * keep - 0.3 * new).max(0.);
                left |= *d > 0.;
            }
            if !left { self.drift.dented.remove(&i); }
            self.drift.version += 1;
        }
        if heaped { self.drift.steep.insert(i); }
    }

    /// Such a part of it is gone out of a column from under what was pressed into it: the prints are as much less deep.
    pub(crate) fn drift_sinks(&mut self, i: usize, part: f32) -> Lies {
        let some = self.drift_out(i, part);
        if self.drift.dented.contains(&i) {
            for k in 0..FINE * FINE { self.drift.prints[Drifts::sample(self.w, i, k % FINE, k / FINE)] *= 1. - part.min(1.); }
            self.drift.version += 1;
        }
        some
    }

    /// All of it on a column is pressed so many times as close as it fell, at least. It lies as it did, sloping from one
    /// column to the next (that is how `prints` are read), only thinner.
    pub(crate) fn drift_pressed(&mut self, t: &Table, i: usize, tight: f32) {
        let (x, z, most) = (i % self.w, i / self.w, 1. - 1. / t.get(self.drift.on[i].stuff).packs);
        let to = |at: usize, n: usize, step: usize| (at + step).saturating_sub(1).min(n - 1);
        let deep: [[f32; 3]; 3] = std::array::from_fn(|b| std::array::from_fn(|a| self.drifted(t, to(z, self.h, b) * self.w + to(x, self.w, a))));
        let off = |k: usize| { let by = (k as f32 + 0.5) / FINE as f32 - 0.5; (by.abs(), if by < 0. { 0 } else { 2 }) };
        let mut more = false;
        for k in 0..FINE * FINE {
            let ((fa, a), (fb, b)) = (off(k % FINE), off(k / FINE));
            let along = |row: [f32; 3]| row[1] + (row[a] - row[1]) * fa;
            let here = along(deep[1]) + (along(deep[b]) - along(deep[1])) * fb;
            let d = &mut self.drift.prints[Drifts::sample(self.w, i, k % FINE, k / FINE)];
            let now = d.min(here * most).max(here * (1. - 1. / tight));
            if (now - *d).abs() > 0.002 { (*d, more) = (now, true); }
        }
        if more {
            self.drift.dented.insert(i);
            self.drift.version += 1;
        }
    }

    /// Such a part of it goes from a column.
    pub(crate) fn drift_out(&mut self, i: usize, part: f32) -> Lies {
        let l = self.drift.on[i];
        let part = if part > 0.98 { 1. } else { part.max(0.) };
        self.drift.put(i, Lies { kg: l.kg * (1. - part), ..l });
        for j in self.beside(i).into_iter().flatten().filter(|&j| self.drift.on[j].kg > 0.) { self.drift.steep.insert(j); }
        Lies { kg: l.kg * part, ..l }
    }

    /// Bring what lies on a column together with heat that `gives` puts into it, and let its lines do the rest. What runs
    /// out of it wets the column.
    fn thaws(&mut self, t: &Table, i: usize, dt: f32, gives: impl FnOnce(&mut Ground, &mut Place)) -> crate::place::Left {
        let l = self.drift.on[i];
        let mut p = Place::of(l.stuff, l.kg, self.area(), l.temp);
        gives(self, &mut p);
        let left = turn(t, &mut p, true, dt);
        if p.is_empty() || p.mass < 1e-3 { p.mass = 0.; }
        self.drift.put(i, Lies { stuff: l.stuff, kg: p.mass, temp: p.temp });
        if left.liquid > 0. {
            self.pour(t, i, left.liquid_of, left.liquid, p.temp.max(0.5));
        }
        left
    }

    /// A flame over it: it takes that before the ground does.
    pub(crate) fn drift_lick(&mut self, t: &Table, i: usize, flame: &Flame, most: f32, dt: f32) {
        self.thaws(t, i, dt, |_, p| bathe(t, p, flame.temp, most, most * flame.area, dt));
    }

    /// Kilojoules put into a column: what of them it does not take.
    pub(crate) fn drift_warm(&mut self, t: &Table, i: usize, kj: f32) -> f32 {
        let l = self.drift.on[i];
        // All it needs to be gone, and what is given besides goes on into the ground.
        let line = t.get(l.stuff).lines.iter().find(|m| m.over && m.heat < 0.);
        let Some(line) = line.filter(|_| kj > 0.) else {
            self.thaws(t, i, TICK, |_, p| p.add_heat(t, kj));
            return 0.;
        };
        let warms = (line.at - l.temp).max(0.) * t.get(l.stuff).heat * l.kg;
        let melts = ((kj - warms).max(0.) / -line.heat).min(l.kg);
        let temp = if kj < warms { l.temp + kj / (t.get(l.stuff).heat * l.kg) } else { line.at };
        self.drift.put(i, Lies { kg: l.kg - melts, temp, ..l });
        if melts > 0. && t.get(line.into).phase == Phase::Liquid {
            self.pour(t, i, line.into, melts * line.keep, line.at + 1.);
        }
        (kj - warms - melts * -line.heat).max(0.)
    }

    /// Nothing of it lies steeper than its friction holds. On the lip of a drop some always holds on.
    fn slides(&mut self, t: &Table) {
        for _ in 0..LOOKS {
            let Some(i) = self.drift.steep.range(self.drift.from..).next().or(self.drift.steep.first()).copied() else { return };
            self.drift.steep.remove(&i);
            self.drift.from = i + 1;
            let l = self.drift.on[i];
            if l.kg <= 0. { continue; }
            let mut deep = self.drifted(t, i);
            // No heap is a cone: it is round on top, runs out thin at its foot, and no two places of it hold equally well.
            let top = |j: usize| self.height[j] + self.drifted(t, j);
            let round = if self.beside(i).into_iter().flatten().all(|j| top(j) < top(i)) { ROUND } else { 1. };
            let own = 0.8 + 0.4 * (crate::spray::number(i, 5) >> 16) as f32 / 65536.;
            let holds = t.get(l.stuff).friction * self.cell * own * round;
            let foot = 0.55 + 0.45 * (deep / FOOT).min(1.);
            // Across the corners as well, or a heap is a pyramid.
            let [a, b, c, d] = self.beside(i);
            let corner = |x: Option<usize>, z: Option<usize>, by: i32| x.and(z).map(|j| (j as i32 + by) as usize);
            let corners = [corner(a, c, -1), corner(b, c, 1), corner(a, d, -1), corner(b, d, 1)];
            for (k, j) in [a, b, c, d].into_iter().chain(corners).enumerate() {
                let Some(j) = j else { continue };
                let drop = self.height[i] - self.height[j];
                let lean = holds * if k < 4 { 1. } else { std::f32::consts::SQRT_2 } * if drop.abs() < 0.2 * self.cell { foot } else { 1. };
                let keep = if drop > lean { 0.3 * lean } else { 0. };
                let over = drop + deep - self.depth(t, j) - self.drifted(t, j) - lean;
                let goes = (0.3 * over).min(0.5 * (deep - keep));
                if goes > 0.004 {
                    let some = self.drift_out(i, goes / deep);
                    self.drift_in(t, j, some, true);
                    self.drift.steep.insert(i);
                    deep -= goes;
                }
            }
        }
    }
}

impl World {
    /// Snow falls, lies, melts and slides: a part of the columns in every tick.
    pub(crate) fn snows(&mut self, dt: f32) {
        let flakes = self.table.get(self.table.water).flakes;
        let falls = if flakes == NONE { 0. } else { self.sky.snow() };
        if falls <= 0. && self.ground.drift.on.is_empty() { return; }
        let _work = crate::trace::work(crate::trace::Phase, "snow", self.ground.drift.many);
        let World { table: t, ground: g, air, sky, shades, things, spray, rained, fields, .. } = self;
        let t = &*t;
        g.drift.open(g.height.len());
        let (area, dt, w) = (g.area(), dt * TURNS as f32, g.w);
        let mut slips = Vec::new();
        for z in (self.ticks as usize % TURNS..g.h).step_by(TURNS) {
            for i in z * w..(z + 1) * w {
                if !g.near.is_empty() && !g.near[g.squares().of(i)] { continue; }
                let open = g.open[i];
                if falls > 0. {
                    let kg = FALLS * RAIN * falls * area * dt;
                    *rained += kg;
                    g.drift_in(t, i, Lies { stuff: flakes, kg: kg * open, temp: sky.temp.min(0.) }, false);
                    if open < 1. {
                        let o = &mut g.drift.over[i];
                        o.0 = joined(o.0, Lies { stuff: flakes, kg: kg * (1. - open), temp: sky.temp.min(0.) });
                        g.drift.changed.push(i);
                    }
                }
                if g.drift.over[i].0.kg > 0. { cap(t, g, things, shades, sky.temp, i, dt, &mut slips); }
                if g.drift.on[i].kg <= 0. { continue; }
                if g.depth(t, i) > DROWNS && g.ice(i) <= 0. {
                    swallowed(t, g, i);
                    continue;
                }
                if fields.loaded() {
                    let weighs = 9.81 - fields.at(g.center(i), [0.; 3], t.get(g.drift.on[i].stuff).magnetic)[1];
                    g.squeezes(t, i, weighs, dt);
                    if g.drift.on[i].kg <= 0. { continue; }
                }
                let sun = SUN * sky.sun * open * area * DARK * dt;
                let wind = air.speed_at(i);
                let left = g.thaws(t, i, dt, |g, p| {
                    share_heat(t, p, g.soil.quiet(i), 0.3 * area, dt);
                    air.exchange(t, p, i, 1., dt, wind, 0.);
                    p.add_heat(t, sun);
                });
                air.take(i, &left);
            }
        }
        g.slides(t);
        // What it lay on is gone: it comes down.
        for (at, l) in slips {
            let n = (l.kg / 2.).ceil().clamp(1., 6.) as usize;
            for k in 0..n {
                let seed = crate::spray::number((at[0] * 997. + at[2] * 131.) as usize, k);
                let side = [seed & 0xff, seed >> 8 & 0xff, seed >> 16 & 0xff].map(|b| b as f32 / 255. - 0.5);
                let at = [at[0] + side[0] * g.cell, at[1] + side[1] * 0.3, at[2] + side[2] * g.cell];
                spray.push(Spray { at, vel: [side[0], 0., side[2]], kg: l.kg / n as f32, stuff: l.stuff, temp: l.temp, wet: 0., seed });
            }
        }
        let squares = g.squares();
        for i in std::mem::take(&mut g.drift.changed) {
            self.pace.changed[crate::pace::WATER][squares.of(i)] = self.steps;
        }
    }

    /// What is loose and lies in it: borne up as far as it is pressed firm under it, held back, and its print. Every step.
    pub(crate) fn tread(&mut self) {
        if self.ground.drift.many == 0 { return; }
        let ticked = self.steps % 3 == 0;
        let (t, g) = (&self.table, &mut self.ground);
        let mut borne: BTreeMap<(u32, u32), Vec<(crate::bodies::Body, f32, f32)>> = BTreeMap::new();
        let mut worked = Vec::new();
        let (mut along, mut warm) = (Vec::new(), Vec::new());
        for th in self.things.moving() {
            let (true, Some(b)) = (th.free, th.body) else { continue };
            let Some(mid) = g.at(th.pos[0], th.pos[2]) else { continue };
            let base = th.base();
            if base > g.height[mid] + 4. { continue; }
            let on = th.columns(g);
            let foot = th.foot() / on.len().max(1) as f32;
            let speed = crate::math::hypot(th.vel[0], th.vel[2]);
            let (mut bears, mut lies) = (0., 0.);
            for &i in &on {
                let deep = g.drifted(t, i);
                let gap = (base - g.height[i]).max(0.);
                if deep < THIN || gap >= deep { continue; }
                let s = t.get(g.drift.on[i].stuff);
                let tight = (deep / gap.max(1e-3)).min(s.packs);
                bears += 1000. * s.strong * tight * tight * tight * foot;
                if let Some(kj) = crate::firn::works(s, tight, foot, speed, -th.vel[1]) { worked.push((i, kj)); }
                lies += s.density * tight * (deep - gap) / on.len() as f32;
                if ticked && speed > 0.4 {
                    let c = g.center(i);
                    let ahead = g.at(c[0] + th.vel[0] / speed * g.cell, c[2] + th.vel[2] / speed * g.cell);
                    let part = GOES * (speed * TICK / g.cell).min(1.) * (deep - gap) / deep;
                    if let Some(j) = ahead.filter(|&j| j != i) { along.push((i, j, part)); }
                }
                if ticked && th.place.temp > 3. { warm.push((th.id, i, foot)); }
            }
            if bears > 0. { borne.entry(b.key()).or_default().push((b, bears, lies)); }
            if ticked && (bears > 0. || !on.is_empty()) { print(t, g, th); }
        }
        for (i, kj) in worked { g.kneads(t, i, kj); }
        for parts in borne.into_values() {
            let all: f32 = parts.iter().map(|p| p.1).sum();
            let b = parts[0].0;
            let (heft, v) = (self.bodies.heft(b), self.bodies.going(b));
            if v.y > 0.3 { continue; }
            let needs = heft * (9.81 - v.y / STEP);
            let share = (needs / all).clamp(0., 1.);
            let flat = crate::math::hypot(v.x, v.z);
            for (b, bears, lies) in parts {
                self.bodies.force(b, [0., bears * share, 0.], false);
                // It has to get out of the way, and it drags under what lies on it.
                let slows = (lies * flat * STEP / heft.max(0.1) + 0.25 * 9.81 * STEP / flat.max(0.05)).min(0.3);
                self.bodies.drag(b, slows, 0.06, [0.; 2]);
            }
        }
        for (i, j, part) in along {
            let some = self.ground.drift_out(i, part);
            self.ground.drift_in(&self.table, j, some, true);
            self.ground.drift.steep.insert(i);
        }
        for (id, i, foot) in warm {
            let Some(th) = self.things.get_mut(id) else { continue };
            if !self.ground.drift.lies(i) { continue; }
            self.ground.thaws(&self.table, i, TICK, |_, p| share_heat(&self.table, &mut th.place, p, 3. * foot, TICK));
        }
    }

    /// Where a field lifts it more than it weighs it goes up in lumps.
    pub(crate) fn lift_drift(&mut self, i: usize) -> bool {
        if !self.ground.drift.lies(i) { return false; }
        let deep = self.ground.drifted(&self.table, i);
        let mut at = self.ground.center(i);
        at[1] += deep;
        let l = self.ground.drift.on[i];
        let up = self.fields.at(at, [0.; 3], self.table.get(l.stuff).magnetic)[1] - 9.81;
        if up <= 0. { return false; }
        let some = self.ground.drift_out(i, (0.15 / deep).min(1.));
        self.scatter(Spray { at, stuff: some.stuff, temp: some.temp, ..Default::default() }, some.kg.into(), 0., (0.1 * up).min(4.));
        true
    }

    /// A push over it takes it along: newton-seconds within `radius` of a point.
    pub(crate) fn blow_drift(&mut self, at: [f32; 3], radius: f32, impulse: [f32; 3]) {
        if self.ground.drift.many == 0 { return; }
        let (at, push) = (V::from(at), V::from(impulse));
        let r = radius.max(self.ground.cell);
        let per = push.length() / (std::f32::consts::PI * r * r);
        let cell = self.ground.cell;
        let around = |v: f32, n: usize| ((v - r) / cell).floor().max(0.) as usize..(((v + r) / cell).ceil().max(0.) as usize).min(n);
        for z in around(at.z, self.ground.h) {
            for x in around(at.x, self.ground.w) {
                let i = z * self.ground.w + x;
                let deep = self.ground.drifted(&self.table, i);
                if deep < THIN { continue; }
                let mut top = self.ground.center(i);
                top[1] += deep;
                let near = 1. - V::from(top).distance(at) / (r + 0.5);
                if near <= 0. { continue; }
                let l = self.ground.drift.on[i];
                let fast = (per * near * self.ground.area() / l.kg).min(14.);
                if fast < 1.5 { continue; }
                let some = self.ground.drift_out(i, 0.8 * near.sqrt());
                let way = push.normalize_or_zero();
                let vel = way * fast + V::Y * (0.35 * fast * (1. - way.y.abs()));
                self.scatter(Spray { at: top, vel: vel.into(), stuff: some.stuff, temp: some.temp, ..Default::default() }, some.kg.into(), 0., 0.3 * fast);
            }
        }
    }
}

/// It falls into water: that takes it, and is so much colder for it.
fn swallowed(t: &Table, g: &mut Ground, i: usize) {
    let l = g.drift.on[i];
    let Some(line) = t.get(l.stuff).lines.iter().find(|m| m.over && t.get(m.into).phase == Phase::Liquid) else { return };
    let kg = l.kg.min(0.1 * g.pool[i].mass);
    let cold = l.temp.min(line.at) + line.heat / t.get(line.into).heat;
    g.drift.put(i, Lies { kg: if l.kg - kg < 0.01 { 0. } else { l.kg - kg }, ..l });
    g.pour(t, i, line.into, kg, cold);
}

/// What lies on top of what stands over a column: it melts on what is warm, and comes down where that is gone.
#[allow(clippy::too_many_arguments)]
fn cap(t: &Table, g: &mut Ground, things: &mut crate::things::Things, shades: &crate::shade::Shade, day: f32, i: usize, dt: f32, slips: &mut Vec<([f32; 3], Lies)>) {
    let mut at = g.center(i);
    let (l, was) = g.drift.over[i];
    let (high, id) = shades.top(g, at);
    if was > 0. && high < was - 0.4 {
        at[1] = was + 0.2;
        slips.push((at, l));
        g.drift.over[i] = Default::default();
        g.drift.changed.push(i);
        return;
    }
    g.drift.over[i].1 = high;
    let Some(th) = things.get(id) else { return };
    let warm = th.place.temp.max(day);
    let Some(line) = t.get(l.stuff).lines.iter().find(|m| m.over && warm > m.at) else { return };
    let kg = (0.06 * (warm - line.at) * g.area() * dt / line.heat.abs().max(1.)).min(l.kg);
    g.drift.over[i].0.kg = if l.kg - kg < 0.01 { 0. } else { l.kg - kg };
    g.drift.changed.push(i);
    if line.into == t.water {
        things.get_mut(id).unwrap().place.add_water(t, kg, 1.);
    }
}

/// Press a thing into what lies under it.
fn print(t: &Table, g: &mut Ground, th: &crate::things::Thing) {
    let (e, fine) = (th.extent(), g.cell / FINE as f32);
    let up = crate::things::rotate([-th.rot[0], -th.rot[1], -th.rot[2], th.rot[3]], [0., 1., 0.]);
    let span = |k: usize, n: usize| {
        let of = |v: f32| (v / fine).floor().clamp(0., (n * FINE - 1) as f32) as usize;
        of(th.pos[k] - e[k])..=of(th.pos[k] + e[k])
    };
    for b in span(2, g.h) {
        for a in span(0, g.w) {
            let i = b / FINE * g.w + a / FINE;
            if !g.drift.lies(i) { continue; }
            let deep = g.drifted(t, i);
            if deep < THIN { continue; }
            let at = [(a as f32 + 0.5) * fine, th.pos[1], (b as f32 + 0.5) * fine];
            let within = if let Shape::Ball { r } = th.shape {
                let far = crate::math::hypot(at[0] - th.pos[0], at[2] - th.pos[2]);
                (far < r).then(|| { let h = (r * r - far * far).sqrt(); (-h, h) })
            } else {
                th.plumb(at, up)
            };
            let Some((from, to)) = within else { continue };
            let floor = g.height_at(at[0], at[2]);
            let (low, high) = (th.pos[1] + from - floor, th.pos[1] + to - floor);
            if low >= deep || high < 0. { continue; }
            let packs = t.get(g.drift.on[i].stuff).packs;
            let want = (deep - low).min(deep * (1. - 1. / packs));
            let k = Drifts::sample(g.w, i, a % FINE, b % FINE);
            if want > g.drift.prints[k] + 0.002 {
                g.drift.prints[k] = want;
                g.drift.dented.insert(i);
                g.drift.version += 1;
            }
        }
    }
}

/// What lies on a column and over it, how high up that is, and what was pressed into it.
#[derive(Clone, serde::Serialize, serde::Deserialize)]
pub(crate) struct Blanket(Lies, (Lies, f32), Vec<f32>);

impl Ground {
    /// As it is put away. None: nothing lies there.
    pub(crate) fn blanket(&self, i: usize) -> Option<Blanket> {
        let (on, over) = (*self.drift.on.get(i)?, self.drift.over[i]);
        if on.kg <= 0. && over.0.kg <= 0. { return None; }
        let prints = if self.drift.dented.contains(&i) {
            (0..FINE * FINE).map(|k| self.drift.prints[Drifts::sample(self.w, i, k % FINE, k / FINE)]).collect()
        } else { Vec::new() };
        Some(Blanket(on, over, prints))
    }

    /// So much lies on a column from now on.
    pub(crate) fn snow(&mut self, i: usize, l: Lies) {
        if l.kg <= 0. && !self.drift.lies(i) { return; }
        self.drift.open(self.height.len());
        self.drift.put(i, l);
    }

    pub(crate) fn lay_blanket(&mut self, i: usize, b: Option<Blanket>) {
        if b.is_none() && self.drift.on.is_empty() { return; }
        self.drift.open(self.height.len());
        let Blanket(on, over, prints) = b.unwrap_or(Blanket(Lies::default(), Default::default(), Vec::new()));
        self.drift.put(i, on);
        self.drift.over[i] = over;
        if prints.is_empty() && !self.drift.dented.remove(&i) { return; }
        for k in 0..FINE * FINE {
            let at = Drifts::sample(self.w, i, k % FINE, k / FINE);
            self.drift.prints[at] = prints.get(k).copied().unwrap_or(0.);
        }
        if !prints.is_empty() { self.drift.dented.insert(i); }
        self.drift.version += 1;
    }
}

impl Ground {
    /// So much of it comes down out of the air over a column: on the ground as far as that lies open, the rest on what stands
    /// over it.
    pub(crate) fn snows_on(&mut self, t: &Table, i: usize, l: Lies) {
        let open = self.open[i];
        self.drift_in(t, i, Lies { kg: l.kg * open, ..l }, false);
        if open < 1. && l.stuff != NONE {
            self.drift.open(self.height.len());
            let over = &mut self.drift.over[i].0;
            *over = joined(*over, Lies { kg: l.kg * (1. - open), ..l });
            self.drift.changed.push(i);
        }
    }
}
