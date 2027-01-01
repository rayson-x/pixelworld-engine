//! A blow drives the ground down and out: what was in the pit comes down about it, thinner with the cube of
//! how far from the middle of it, as about any crater.
use crate::bodies::STEP;
use crate::breaks::{Knock, KNOCK};
use crate::math::cube;
use crate::ground::Ground;
use crate::heaps::{Way, CRUMBLES};
use crate::place::Place;
use crate::stuff::{StuffId, Table, NONE};
use crate::terrain::{grain, off};
use crate::World;
use std::time::Instant;

const G: f32 = 9.81;
/// Metres: a mark on the ground shallower than this is none, and no earth is thrown to lie thinner.
const MARK: f32 = 0.002;
/// How many cells past the edge of the pit of a blow the earth driven out of it can come down, and how
/// many times as far as its own edge that of a bowl a burst drives.
const APRON: usize = 6;
const THROWN: f32 = 2.1;
/// Metres per second a bowl opens at from its middle, how fast what it threw up comes down, from the rim
/// outward, and over how many steps of motion on each place.
const OPENS: f32 = 60.;
const FALLS: f32 = 32.;
const RAINS: usize = 4;

/// So much of one stuff: kilograms, its water, and how warm it is, by weight.
#[derive(Clone, Copy)]
struct Lot {
    stuff: StuffId,
    kg: f64,
    water: f32,
    temp: f32,
}

/// What has been driven out and is not down yet: the earth, and what grew and lay on it.
#[derive(Default)]
struct Cast {
    earth: Vec<Lot>,
    litter: Vec<Lot>,
}

fn add(lots: &mut Vec<Lot>, new: Lot) {
    if new.stuff == NONE || new.kg <= 0. {
        return;
    }
    match lots.iter_mut().find(|o| o.stuff == new.stuff) {
        Some(o) => {
            o.temp += (new.temp - o.temp) * (new.kg / (o.kg + new.kg)) as f32;
            (o.kg, o.water) = (o.kg + new.kg, o.water + new.water);
        }
        None => lots.push(new),
    }
}

impl Cast {
    /// Cubic metres the earth fills lying loose.
    fn volume(&self, t: &Table) -> f32 {
        self.earth.iter().map(|o| o.kg as f32 / t.get(o.stuff).density).sum()
    }

    fn all(&self) -> impl Iterator<Item = &Lot> {
        self.earth.iter().chain(&self.litter)
    }
}

/// A column of a bowl: how far from the middle, how far down it is, and the joules left to it.
struct Sunk {
    i: usize,
    far: f32,
    down: f32,
    work: f32,
}

/// A bowl that is opening, or what came out of it coming down.
pub(crate) struct Pit {
    /// Metres from the middle to the edge in the end, how deep for that, and how far it is.
    wide: f32,
    deep: f32,
    out: f32,
    bowl: Vec<Sunk>,
    /// The ground about it, nearest first: how far, and what part of all that went up lands there. How many
    /// of them it has begun to come down on, by the step.
    apron: Vec<(usize, f32, f32)>,
    begun: [usize; RAINS],
    cast: Cast,
    /// The part of it that is not down yet.
    up: f64,
}

impl Pit {
    pub(crate) fn aloft(&self, stuff: StuffId) -> f64 {
        self.cast.all().filter(|o| o.stuff == stuff).map(|o| o.kg).sum::<f64>() * self.up
    }

    pub(crate) fn water(&self) -> f32 {
        self.cast.all().map(|o| o.water).sum::<f32>() * self.up as f32
    }
}

impl Ground {
    /// Drive a column down, a layer at a time through what holds together there, as far as the work goes
    /// and `most` metres. Returns the joules that took.
    fn drive(&mut self, t: &Table, i: usize, mut work: f32, most: f32, pressure: f32, out: &mut Cast) -> f32 {
        let (area, mut deep, mut used) = (self.area(), 0., 0.);
        while let Some(resistance) = self.stands(t, i).map(|s| s.1).filter(|&r| pressure > r) {
            let into = 1. - resistance / pressure;
            let depth = (work * into / (resistance * area)).min(most - deep);
            if depth < MARK {
                break;
            }
            let Some((cut, water, temp)) = self.dig(t, i, depth) else { break };
            let gone = cut.depth(t, area);
            let spent = gone * resistance * area;
            (work, deep, used) = (work - spent / into, deep + gone, used + spent);
            add(&mut out.earth, Lot { stuff: cut.stuff, kg: cut.kg, water, temp });
        }
        used
    }

    /// So much of what was driven out comes down on a column.
    fn land_on(&mut self, t: &Table, i: usize, cast: &Cast, share: f64, way: &Way) {
        for o in &cast.earth {
            self.comes_down(t, i, o.stuff, o.kg * share, o.water * share as f32, o.temp, CRUMBLES, way);
        }
        for o in &cast.litter {
            self.heap(t, i, &Place { stuff: o.stuff, mass: (o.kg * share) as f32, water: o.water * share as f32, temp: o.temp, ..Place::default() });
        }
    }

    /// Everything that grows and lies on a column goes up with what is driven out of it, torn.
    fn sweep(&mut self, t: &Table, i: usize, out: &mut Cast) {
        for p in self.dust(t, i).copied().collect::<Vec<_>>() {
            self.aside.remove(&(i, p.stuff));
            add(&mut out.litter, Lot { stuff: p.stuff, kg: p.mass.into(), water: 0., temp: p.temp });
            add(&mut out.litter, Lot { stuff: p.ash_of, kg: p.ash.into(), water: 0., temp: p.temp });
        }
        let c = self.cover[i];
        if c.is_empty() {
            return;
        }
        self.cover[i] = Place { charge: c.charge, ..Place::default() };
        self.green[i] = 0.;
        if grain(t, c.stuff) {
            self.rise(i, -c.mass / (self.area() * t.get(c.stuff).density));
        }
        let torn = |stuff: StuffId| if t.get(stuff).torn == NONE { stuff } else { t.get(stuff).torn };
        add(&mut out.litter, Lot { stuff: torn(c.stuff), kg: c.mass as f64, water: c.water, temp: c.temp });
        add(&mut out.litter, Lot { stuff: torn(c.ash_of), kg: c.ash as f64, water: 0., temp: c.temp });
    }

    /// The columns whose middles lie within `r` of a point, and how far off.
    pub(crate) fn about(&self, [x, z]: [f32; 2], r: f32) -> Vec<(usize, f32)> {
        let col = |d: f32| (d.max(0.) / self.cell) as usize;
        let mut out = Vec::new();
        for row in col(z - r)..=col(z + r).min(self.h - 1) {
            for c in col(x - r)..=col(x + r).min(self.w - 1) {
                let far = crate::math::hypot((c as f32 + 0.5) * self.cell - x, (row as f32 + 0.5) * self.cell - z);
                if far <= r {
                    out.push((row * self.w + c, far));
                }
            }
        }
        out
    }
}

/// Nowhere thinner than a mark: what would lie thinner comes down nearer. Each then has its part of one.
fn thin(apron: &mut Vec<(usize, f32, f32)>, volume: f32, area: f32) {
    let all: f32 = apron.iter().map(|a| a.2).sum();
    let most = apron.iter().map(|a| a.2).fold(0., f32::max);
    apron.retain(|a| a.2 * volume >= (MARK * area * all).min(most * volume));
    let all: f32 = apron.iter().map(|a| a.2).sum();
    apron.iter_mut().for_each(|a| a.2 /= all);
}

/// The hollow of a bowl, from its middle to its edge.
fn sag(out: f32) -> f32 {
    (1. - out * out).max(0.)
}

impl World {
    /// Put the work lost to a ground impact into overcoming bearing strength. The pit is a bowl as
    /// wide as what made it: each column takes of the blow by how near the thing's lowest part comes
    /// to it, and goes down a layer at a time through what holds together there; what lies loose on
    /// top goes down with the pit.
    pub(crate) fn dent(&mut self, k: &Knock) -> f32 {
        if k.by.is_some() || k.dir[1] < 0.5 || k.closing < 1. {
            return 0.;
        }
        let Some(th) = self.things.get(k.id) else {
            return 0.;
        };
        // What a giant does to the ground is as large as it is (`giant`).
        if th.huge() && !th.earth() { return 0.; }
        let at = th.nearest([th.pos[0], th.base(), th.pos[2]]);
        let (g, t) = (&mut self.ground, &self.table);
        // The floor of a hollow bears it as it is.
        if g.land.caves.under(at.into()).is_some() { return 0.; }
        let Some(i) = g.at(at[0], at[2]) else {
            return 0.;
        };
        let mass = th.mass();
        let foot = th.foot().max(0.001);
        let j = k.felt.min(mass * k.closing) * k.dir[1];
        let pressure = j / (KNOCK * foot);
        if g.stands(t, i).is_none_or(|(_, pa)| pressure <= pa) {
            return 0.;
        }
        let started = Instant::now();
        // The columns it bears on at the level of its lowest part, the one it struck among them: each
        // by how near that part comes to its middle, down to nothing a cell off, so that the sides of
        // the pit slope.
        let (base, far) = (th.base(), th.shape.reach() + g.cell);
        let col = |d: f32| (d.max(0.) / g.cell) as usize;
        let mid = |x: usize, z: usize| [(x as f32 + 0.5) * g.cell, base, (z as f32 + 0.5) * g.cell];
        let mut under = vec![(i, 1.0f32)];
        for z in col(th.pos[2] - far)..=col(th.pos[2] + far).min(g.h - 1) {
            for x in col(th.pos[0] - far)..=col(th.pos[0] + far).min(g.w - 1) {
                let near = 1. - off(th, mid(x, z)) / g.cell;
                if z * g.w + x != i && near > 0. {
                    under.push((z * g.w + x, near));
                }
            }
        }
        // Where what is driven out can come down: about the pit, no farther than the blow could throw
        // it nor than `APRON` cells, each column by the cube of how near the middle of the pit it is.
        let from = |c: usize| crate::math::hypot(((c % g.w) as f32 + 0.5) * g.cell - th.pos[0], ((c / g.w) as f32 + 0.5) * g.cell - th.pos[2]);
        let pit = under.iter().map(|u| from(u.0)).fold(0., f32::max) + 0.5 * g.cell;
        let reach = pit + (k.closing * k.closing / G).clamp(g.cell, APRON as f32 * g.cell);
        let mut apron: Vec<_> = g.about([th.pos[0], th.pos[2]], reach).into_iter()
            .filter(|(c, _)| !under.iter().any(|u| u.0 == *c))
            .map(|(c, r)| (c, r, cube(pit / r.max(pit)))).collect();
        let (whole, work) = (under.iter().map(|u| u.1).sum::<f32>(), j * (k.closing - 0.5 * j / mass).max(0.));
        let mut out = Cast::default();
        let mut used = 0.;
        for &(c, near) in under.iter().filter(|_| !apron.is_empty()) {
            used += g.drive(t, c, work * near / whole, g.cell * near, pressure, &mut out);
        }
        thin(&mut apron, out.volume(t), g.area());
        for &(c, _, share) in &apron {
            let way = Way { fields: &self.fields, things: &self.things, nearby: &self.nearby, turn: c as u32 };
            g.land_on(t, c, &out, share.into(), &way);
        }
        self.spent.terrain += started.elapsed().as_secs_f64();
        used
    }

    /// Joules let loose on the ground at a point drive a bowl, `deep` times as deep as it is wide from its
    /// middle to its edge, as big as the ground there can be driven out with them.
    pub(crate) fn bowl(&mut self, at: [f32; 2], work: f32, deep: f32) {
        let (g, t) = (&self.ground, &self.table);
        let Some((_, pa)) = g.at(at[0], at[1]).and_then(|i| g.stands(t, i)) else { return };
        let wide = crate::math::cbrt(work / pa / (0.5 * std::f32::consts::PI * deep));
        if wide * deep < MARK || wide < 0.5 * g.cell {
            return;
        }
        let mut bowl: Vec<_> = g.about(at, wide).into_iter().map(|(i, far)| Sunk { i, far, down: 0., work: sag(far / wide) }).collect();
        let all: f32 = bowl.iter().map(|b| b.work).sum();
        bowl.iter_mut().for_each(|b| b.work *= work / all);
        let reach = wide * THROWN + g.cell;
        let mut apron: Vec<_> = g.about(at, reach).into_iter().filter(|a| a.1 > wide).map(|(i, far)| (i, far, cube(wide / far))).collect();
        if bowl.is_empty() || apron.is_empty() {
            return;
        }
        // The farther out the thinner, down to nothing, and the more of it in streaks.
        let mut rays = [0.; 16];
        rays.iter_mut().for_each(|r| *r = 0.2 + 1.6 * self.rand());
        let g = &self.ground;
        for (i, far, share) in &mut apron {
            let c = g.center(*i);
            let turn = (crate::math::atan2(c[2] - at[1], c[0] - at[0]) / std::f32::consts::TAU + 0.5) * rays.len() as f32;
            let (k, f) = (turn as usize, turn.fract());
            let ray = rays[k % rays.len()] * (1. - f) + rays[(k + 1) % rays.len()] * f;
            let out = (*far - wide) / (reach - wide);
            *share *= sag(out) * (1. + (ray - 1.) * (1.6 * out).min(1.));
        }
        apron.sort_by(|a, b| a.1.total_cmp(&b.1));
        self.pits.push(Pit { wide, deep, out: 0., bowl, apron, begun: [0; RAINS], cast: Cast::default(), up: 1. });
    }

    /// Each bowl opens a little further, as deep for its width as it will be in the end, and what came out
    /// of it comes down a ring at a time.
    pub(crate) fn open_pits(&mut self) {
        if self.pits.is_empty() {
            return;
        }
        let started = Instant::now();
        let World { ground: g, table: t, pits, fields, things, nearby, .. } = self;
        pits.retain_mut(|p| {
            if p.out < p.wide {
                p.out = (p.out + OPENS * STEP).min(p.wide);
                for b in p.bowl.iter_mut().filter(|b| b.far < p.out) {
                    if b.down == 0. {
                        g.sweep(t, b.i, &mut p.cast);
                        g.found(t, b.i, p.deep * p.wide);
                    }
                    let (most, high) = (p.deep * p.out * sag(b.far / p.out) - b.down, g.height[b.i]);
                    b.work -= g.drive(t, b.i, b.work, most, f32::INFINITY, &mut p.cast);
                    b.down += high - g.height[b.i];
                }
                if p.out >= p.wide {
                    p.bowl.clear();
                    thin(&mut p.apron, p.cast.volume(t), g.area());
                }
                return true;
            }
            p.out += FALLS * STEP;
            p.begun.rotate_right(1);
            p.begun[0] = p.apron.partition_point(|a| a.1 < p.out);
            let done = p.begun[RAINS - 1];
            let last = done == p.apron.len();
            for (k, &(i, _, share)) in p.apron[..p.begun[0]].iter().enumerate() {
                // The last one gets all there is, so that nothing is lost in rounding.
                let share = if last && k + 1 == done { p.up } else { (f64::from(share) / RAINS as f64).min(p.up) };
                g.land_on(t, i, &p.cast, share, &Way { fields, things, nearby, turn: (i + p.begun[0]) as u32 });
                p.up -= share;
            }
            p.apron.drain(..done);
            p.begun.iter_mut().for_each(|n| *n -= done);
            !last
        });
        self.spent.terrain += started.elapsed().as_secs_f64();
    }
}
