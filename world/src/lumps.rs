//! What sets for good (`melts`) has a skin as soon as it runs: it stands as thick as that holds it, and runs out no thinner.
//! Where it lies under a liquid that boils far colder than it sets, every place of it sets from outside into lumps as soon as
//! it lies still. Each is a thing of its own, and glows yet: what is still soft inside keeps it hot. What heat is more than it
//! can have as a solid goes off as steam.
use crate::ground::{Ground, FILM};
use crate::hull::Hull;
use crate::melts::{boils, casts, liquid, melts};
use crate::place::Place;
use crate::stuff::{StuffId, Table};
use crate::things::{Shape, Spec};
use crate::World;
use rapier3d::math::Vector as V;
use std::collections::{BTreeMap, BTreeSet};
use std::f32::consts::TAU;

/// Metres it stands at the least where it runs out.
const STANDS: f32 = 0.025;
/// Metres of the other liquid over its foot from which on it sets so, and how many columns off that may stand: what
/// boils is driven off it, and comes back.
const UNDER: f32 = 0.12;
const NEAR: isize = 3;
/// Cubic metres of a lump at the most, of one that there is no other near to be one with, and of the least.
const LUMP: f32 = 0.008;
const OWN: f32 = 0.0015;
const BEAD: f32 = 0.0001;
/// Degrees under where it melts that a lump is at the most.
const SETS: f32 = 60.;
/// How high it lies for how wide it is.
const FLAT: f32 = 0.5;

/// Metres of a liquid that stay where they are.
pub(crate) fn stands(t: &Table, stuff: StuffId) -> f32 {
    if stuff != t.water && casts(t, stuff) { STANDS } else { 0. }
}

/// What there is of it on a column: what it is when it is hard and when it is soft, kilograms of both, and how warm.
#[derive(Clone, Copy)]
struct Melt {
    hard: StuffId,
    soft: StuffId,
    at: f32,
    set: f32,
    runs: f32,
    temp: f32,
}

impl Melt {
    fn kg(&self) -> f32 { self.set + self.runs }
}

impl Ground {
    fn places(&self, i: usize) -> impl Iterator<Item = &Place> {
        self.aside.range((i, 0)..=(i, StuffId::MAX)).map(|a| a.1).chain([&self.pool[i]])
    }

    fn melt_on(&self, t: &Table, i: usize) -> Option<Melt> {
        let (hard, (at, soft)) = self.places(i).flat_map(|p| [(p.stuff, p.mass), (p.ash_of, p.ash)])
            .filter(|h| h.1 > 0.).find_map(|h| Some((h.0, melts(t, h.0)?)))?;
        let mut m = Melt { hard, soft, at, set: 0., runs: 0., temp: 0. };
        for p in self.places(i) {
            for (stuff, kg) in [(p.stuff, p.mass), (p.ash_of, p.ash)] {
                let to = if stuff == hard { &mut m.set } else if stuff == soft { &mut m.runs } else { continue };
                *to += kg;
                m.temp += kg * p.temp;
            }
        }
        m.temp /= m.kg().max(1e-6);
        Some(m)
    }

    /// All of it comes off its column.
    fn melt_off(&mut self, t: &Table, i: usize, m: &Melt) {
        let own = |stuff: StuffId| stuff == m.hard || stuff == m.soft;
        let (mut gone, mut charge) = (Vec::new(), 0.);
        for (&key, p) in self.aside.range_mut((i, 0)..=(i, StuffId::MAX)) {
            if own(p.stuff) { p.mass = 0.; }
            if own(p.ash_of) { p.ash = 0.; }
            if p.mass + p.ash <= 1e-5 {
                charge += p.charge;
                gone.push(key);
            }
        }
        for key in gone { self.aside.remove(&key); }
        let p = &mut self.pool[i];
        if own(p.stuff) { p.mass = 0.; }
        if own(p.ash_of) { p.ash = 0.; }
        if p.mass + p.ash <= 1e-5 {
            charge += p.charge;
            *p = Place::default();
        }
        self.soil[i].charge += charge;
        self.solid_surface(t, i, false);
        self.stir(i);
    }

    /// The columns no more than so many off it, and it.
    fn within(&self, i: usize, far: isize) -> impl Iterator<Item = usize> {
        let (w, h) = (self.w as isize, self.h as isize);
        let (x, z) = (i as isize % w, i as isize / w);
        (-far..=far).flat_map(move |b| (-far..=far).map(move |a| (x + a, z + b)))
            .filter(move |p| p.0 >= 0 && p.1 >= 0 && p.0 < w && p.1 < h).map(move |p| (p.1 * w + p.0) as usize)
    }

    /// What is liquid and far colder there and stands over its foot, or would if nothing drove it off.
    fn bathes(&self, t: &Table, i: usize, m: &Melt) -> Option<StuffId> {
        let over = |j: usize| self.places(j).filter(|p| p.stuff != m.soft && liquid(t, p.stuff)).filter_map(|p| {
            let deep = p.mass / (t.get(p.stuff).density * self.area());
            let boils = boils(t, p.stuff, p.temp).is_some_and(|b| m.at > b.0 + 2. * SETS);
            (deep > FILM && boils).then(|| (p.stuff, self.height[j] + deep - self.height[i]))
        }).max_by(|a, b| a.1.total_cmp(&b.1));
        self.within(i, NEAR).filter_map(over).max_by(|a, b| a.1.total_cmp(&b.1)).filter(|o| o.1 > UNDER).map(|o| o.0)
    }
}

/// As round as a drop that lay down, longer one way, and nowhere even.
fn lump(volume: f32, mut rand: impl FnMut() -> f32) -> Option<(Hull, V)> {
    let (long, high, turn) = (1. + 0.5 * rand(), FLAT * (0.8 + 0.5 * rand()), rand() * TAU);
    let mut points = Vec::new();
    for (level, wide, n) in [(-1., 0.66, 6), (-0.35, 1., 8), (0.45, 0.82, 7), (1., 0.36, 4)] {
        let from = rand();
        for k in 0..n {
            let (sin, cos) = crate::math::sin_cos((k as f32 + from + 0.5 * (rand() - 0.5)) / n as f32 * TAU);
            let r = wide * (0.84 + 0.32 * rand());
            let y = high * if level > -1. { level + 0.24 * (rand() - 0.5) } else { level };
            points.push(V::new(long * r * cos, y, r * sin));
        }
    }
    let (sin, cos) = crate::math::sin_cos(turn);
    let by = crate::math::cbrt(volume / Hull::around(&points)?.0.volume);
    Hull::around(&points.iter().map(|p| V::new(p.x * cos - p.z * sin, p.y, p.x * sin + p.z * cos) * by).collect::<Vec<_>>())
}

impl World {
    /// Every place where a melt lies still under something cold is lumps now.
    pub(crate) fn lumps(&mut self) {
        let (g, t) = (&mut self.ground, &self.table);
        let mut all: BTreeSet<usize> = g.melts.set_on().collect();
        all.extend(g.aside.iter().filter(|a| casts(t, a.0 .1)).map(|a| a.0 .0));
        let was = std::mem::take(&mut g.melts.lay);
        if all.is_empty() { return; }
        let mut ready: BTreeMap<usize, (Melt, StuffId)> = BTreeMap::new();
        for i in all {
            let Some(m) = g.melt_on(t, i) else { continue };
            let Some(cold) = g.bathes(t, i, &m) else { continue };
            g.melts.lay.insert(i, m.kg());
            // While more of it comes there it waits, until it is as much as a lump is.
            let comes = was.get(&i).is_none_or(|&kg| m.kg() > 1.02 * kg);
            if !comes || m.kg() > LUMP * t.get(m.hard).density { ready.insert(i, (m, cold)); }
        }
        // What is little goes to the most there is beside it.
        let volume = |m: &Melt| m.kg() / t.get(m.hard).density;
        let few: Vec<usize> = ready.iter().filter(|r| volume(&r.1 .0) < OWN).map(|r| *r.0).collect();
        for i in few {
            let (m, _) = ready[&i];
            let to = self.ground.within(i, 1).filter(|&j| j != i && ready.get(&j).is_some_and(|r| r.0.hard == m.hard && r.0.kg() >= m.kg()))
                .max_by(|a, b| ready[a].0.kg().total_cmp(&ready[b].0.kg()));
            let g = &mut self.ground;
            let Some(j) = to else { continue };
            g.melt_off(&self.table, i, &m);
            g.melts.lay.remove(&i);
            ready.remove(&i);
            let n = &mut ready.get_mut(&j).unwrap().0;
            n.temp = (n.temp * n.kg() + m.temp * m.kg()) / (n.kg() + m.kg());
            (n.set, n.runs) = (n.set + m.set, n.runs + m.runs);
        }
        let mut lain: Vec<(V, f32)> = Vec::new();
        for (i, (m, cold)) in ready {
            let (g, t) = (&mut self.ground, &self.table);
            let (kg, per) = (m.kg(), t.get(m.hard).density);
            if kg / per < BEAD { continue; }
            g.melt_off(t, i, &m);
            g.melts.lay.remove(&i);
            // What sets inside warms it. What is too much for it goes off with the liquid on it.
            let sets = t.get(m.soft).lines.iter().find(|l| !l.over && l.into == m.hard).map_or(0., |l| l.heat.max(0.));
            let cap = kg * t.get(m.hard).heat;
            let warm = m.temp + m.runs * sets / cap;
            let temp = warm.min(m.at - SETS);
            let kj = cap * (warm - temp);
            let steam = boils(t, cold, g.pool[i].temp).map_or(0., |b| kj / b.1).min(0.5 * g.there(i, cold));
            if steam > 0. {
                g.loses(t, i, cold, steam);
                self.air.steam(i, steam);
                g.melts.steams.push((i, steam));
            }
            let n = (kg / per / LUMP).ceil().max(1.);
            let parts: Vec<f32> = (0..n as usize).map(|_| 0.6 + 0.8 * self.rand()).collect();
            let whole: f32 = parts.iter().sum();
            for part in parts { self.sets_lump(m.hard, i, kg * part / whole, temp, &mut lain); }
        }
    }

    /// One of them, on whatever lies there already. `lain`: what came to lie in this step, where its top is and how far it reaches.
    fn sets_lump(&mut self, stuff: StuffId, i: usize, kg: f32, temp: f32, lain: &mut Vec<(V, f32)>) {
        let [dx, dz] = [0; 2].map(|_| 0.5 * self.ground.cell * (self.rand() - 0.5));
        let made = lump(kg / self.table.get(stuff).density, || self.rand());
        let Some((hull, _)) = made else { return };
        let c = V::from(self.ground.center(i)) + V::new(dx, 0., dz);
        let top = c.y + self.ground.depth(&self.table, i) + 0.3;
        let wide = hull.half[0].max(hull.half[2]);
        let mut foot = self.ray([c.x, top, c.z], [0., -1., 0.]).map_or(c.y, |hit| hit.0[1]);
        for (at, r) in lain.iter() {
            if crate::math::hypot(at.x - c.x, at.z - c.z) < 0.8 * (r + wide) { foot = foot.max(at.y); }
        }
        let pos = V::new(c.x, foot - hull.low.y + 0.01, c.z);
        lain.push((V::new(c.x, pos.y + hull.high.y, c.z), wide));
        let spec = Spec {
            cast: Default::default(), stuff, shape: Shape::Hull(hull.into()), pos: pos.into(), rot: [0., 0., 0., 1.],
            held: false, vessel: 0., water: 0., assembly: 0,
        };
        let id = self.things.add(&self.table, &spec, temp);
        let Some(th) = self.things.get_mut(id) else { return };
        (th.place.mass, th.place.full, th.piece) = (kg, kg, true);
        self.things.born.push((id, id));
        self.embody(id);
        self.shaded = false;
    }
}
