//! The stones that lie about in the open. What kind of lumps a ground is full of, and how full, is in the table
//! (`lumps`, `lumpy`); where they have come to the top the lie of the land says: the bed and the banks of water, which
//! has washed them clean, the foot of what is steep, the ground round bare rock, the side of a way, here and there a meadow. The large
//! ones are things, loose, bedded in a little; what fits into a hand lies as litter until somebody picks it up (`gather`).
//! All of it once, before the world begins: from then on they are like everything else, and nothing grows any more.

use crate::ground::Ground;
use crate::place::Place;
use crate::stuff::{Phase, StuffId, NONE};
use crate::terrain::grain;
use crate::things::{Cast, Shape, Spec, ThingId};
use crate::World;
use rapier3d::math::Vector as V;

/// So many shapes there are, and so many sizes from the least on, each so many times the one before. What is alike in
/// both is drawn as one.
const SORTS: u32 = 14;
const LEAST: f32 = 0.19;
const STEP: f32 = 1.16;
/// Metres it keeps from whatever was put there, and how high over the ground that may be.
const CLEAR: f32 = 0.6;
const UNDER: f32 = 2.5;
/// Metres it rises or falls over a metre: more is a wall to its foot; more to a neighbour is too steep to lie on.
const WALL: f32 = 0.7;
const STEEP: f32 = 0.3;
/// Columns to the bank on either side of what is a stream and no pond.
const NARROW: i32 = 5;
/// Grass thinner than this, 0..1, is trodden down: a way goes there.
const TRODDEN: f32 = 0.12;
/// Water deeper than this has buried what lies under it.
const DEEP: f32 = 2.8;
/// Kilograms of a stone that just fits into a hand.
const HANDFUL: f32 = 2.5;

/// Dice of their own for every place, so that nothing else in the world rolls differently for them.
struct Dice(u32);

impl Dice {
    fn of(seed: u32, place: u32, what: u32) -> Dice {
        let mut h = seed ^ place.wrapping_mul(0x9E37_79B1) ^ what.wrapping_mul(0x85EB_CA77);
        for _ in 0..2 {
            h = (h ^ (h >> 15)).wrapping_mul(0x2C1B_3C6D);
            h = (h ^ (h >> 12)).wrapping_mul(0x297A_2D39);
        }
        Dice(h | 1)
    }

    fn roll(&mut self) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        (self.0 >> 8) as f32 / (1 << 24) as f32
    }

    fn from(&mut self, a: f32, b: f32) -> f32 {
        a + (b - a) * self.roll()
    }
}

fn eased(a: f32, b: f32, x: f32) -> f32 {
    let t = ((x - a) / (b - a)).clamp(0., 1.);
    t * t * (3. - 2. * t)
}

/// Things lie in drifts: 0..1, the same over a couple of metres.
fn drift(seed: u32, x: f32, z: f32) -> f32 {
    let at = |x: i32, z: i32| Dice::of(seed, (x as u32).wrapping_mul(7919) ^ (z as u32).wrapping_mul(104_729), 5).roll();
    let smooth = |x: f32, z: f32| {
        let (i, k) = (x.floor(), z.floor());
        let (u, v) = (eased(0., 1., x - i), eased(0., 1., z - k));
        let (i, k) = (i as i32, k as i32);
        (at(i, k) * (1. - u) + at(i + 1, k) * u) * (1. - v) + (at(i, k + 1) * (1. - u) + at(i + 1, k + 1) * u) * v
    };
    0.65 * smooth(x / 2.6, z / 2.6) + 0.35 * smooth(x / 0.9 + 31., z / 0.9 + 17.)
}

/// One of the shapes, about a metre long: a lump that weather and water have rounded, with some corners off it.
fn lump(sort: u32) -> Vec<V> {
    const POINTS: usize = 30;
    let mut d = Dice::of(sort, 977, 3);
    let sides = V::new(0.5, d.from(0.27, 0.40), d.from(0.32, 0.46));
    let off: Vec<(V, f32)> = (0..7).map(|_| {
        let way = V::new(d.from(-1., 1.), d.from(-0.4, 1.), d.from(-1., 1.)).normalize_or(V::Y);
        (way, d.from(0.62, 0.90))
    }).collect();
    (0..POINTS).map(|k| {
        let y = 1. - 2. * (k as f32 + 0.5) / POINTS as f32;
        let (r, a) = ((1. - y * y).sqrt(), k as f32 * 2.399_963);
        let mut p = V::new(r * crate::math::cos(a), y, r * crate::math::sin(a)) * d.from(0.88, 1.);
        for &(way, far) in &off {
            p -= way * (p.dot(way) - far).max(0.);
        }
        p * sides
    }).collect()
}

/// What is to lie on a column: metres long, each; and how many handfuls of small ones.
struct Lot {
    big: Vec<f32>,
    small: f32,
}

impl World {
    /// `much`: 1 as the land has it, 0 none. Returns the things.
    pub fn strew(&mut self, much: f32) -> Vec<ThingId> {
        if self.begun || much <= 0. || self.is_vast() {
            return Vec::new();
        }
        let taken = self.taken();
        let g = &self.ground;
        let all = [0..g.w as i32, 0..g.h as i32];
        let specs = self.strewn(all, 0..g.height.len(), &|i| !taken[i], much);
        let out: Vec<ThingId> = specs.into_iter().map(|spec| self.add(spec)).collect();
        self.lying.extend(&out);
        out
    }

    /// The same on a piece of it, so many columns a side: what is to lie there; the small ones do. `free`: where.
    pub(crate) fn strewn_on(&mut self, [x, z]: [usize; 2], side: usize, free: &dyn Fn([f32; 2]) -> bool) -> Vec<Spec> {
        let (w, cell) = (self.ground.w, self.ground.cell);
        let all = [x as i32..(x + side) as i32, z as i32..(z + side) as i32];
        let columns = (0..side * side).map(move |k| (z + k / side) * w + x + k % side);
        self.strewn(all, columns, &|i| free([((i % w) as f32 + 0.5) * cell, ((i / w) as f32 + 0.5) * cell]), 1.)
    }

    /// Nothing is known past the columns from there to there along x and z.
    fn strewn(&mut self, all: [std::ops::Range<i32>; 2], columns: impl Iterator<Item = usize>, free: &dyn Fn(usize) -> bool, much: f32) -> Vec<Spec> {
        let seed = self.vast.seed(self.rng);
        let forms: Vec<Vec<V>> = (0..SORTS).map(lump).collect();
        let mut out = Vec::new();
        let area = self.ground.area();
        for i in columns {
            let stuff = self.table.get(self.ground.soil[i].stuff).lumps;
            if stuff == NONE || !free(i) {
                continue;
            }
            let mut dice = Dice::of(seed, i as u32, 1);
            let Some(lot) = lies(&self.ground, &self.table, i, seed, &mut dice, much * self.table.get(self.ground.soil[i].stuff).lumpy, &all) else { continue };
            let per = self.table.get(stuff).density;
            if lot.small > 0. {
                let temp = self.ground.soil[i].temp;
                self.ground.heap(&self.table, i, &Place::of(stuff, lot.small * HANDFUL, area, temp));
            }
            let [x, _, z] = self.ground.center(i);
            for long in lot.big {
                if long < LEAST {
                    self.ground.heap(&self.table, i, &Place::of(stuff, long * long * long * 0.24 * per, area, self.ground.soil[i].temp));
                    continue;
                }
                let step = ((long / LEAST).ln() / STEP.ln()).round();
                let half = 0.5 * self.ground.cell;
                let at = [x + dice.from(-half, half), z + dice.from(-half, half)];
                out.push(self.lumped(&forms, stuff, LEAST * STEP.powf(step), at, &mut dice));
            }
        }
        out
    }

    /// A lump of so many metres comes to lie at a place, bedded in a little.
    fn lay_lump(&mut self, forms: &[Vec<V>], stuff: StuffId, long: f32, at: [f32; 2], dice: &mut Dice) -> ThingId {
        let spec = self.lumped(forms, stuff, long, at, dice);
        self.add(spec)
    }

    fn lumped(&self, forms: &[Vec<V>], stuff: StuffId, long: f32, [x, z]: [f32; 2], dice: &mut Dice) -> Spec {
        let form = &forms[(dice.roll() * forms.len() as f32) as usize % forms.len()];
        let hull: Vec<V> = form.iter().map(|p| *p * long).collect();
        let (low, high) = hull.iter().fold((f32::MAX, f32::MIN), |(a, b), p| (a.min(p.y), b.max(p.y)));
        let turn = dice.from(0., std::f32::consts::PI);
        let sunk = (high - low) * dice.from(0.16, 0.34);
        // On a slope it goes by the lower side.
        let r = 0.3 * long;
        let y = [(r, 0.), (-r, 0.), (0., r), (0., -r)].iter().map(|o| self.ground.height_at(x + o.0, z + o.1)).fold(f32::MAX, f32::min);
        Spec {
            stuff,
            shape: Shape::Box { half: [0.5 * long; 3] },
            cast: Cast { hull, ..Default::default() },
            pos: [x, y - low - sunk, z],
            rot: [0., crate::math::sin(turn), 0., crate::math::cos(turn)],
            held: false,
            vessel: 0.,
            water: 0.,
            assembly: 0,
        }
    }

    /// They have lain there for ages: nobody waits for them to come to rest.
    pub(crate) fn bed_strewn(&mut self) {
        for id in std::mem::take(&mut self.lying) {
            if let Some(b) = self.things.get(id).filter(|th| th.free).and_then(|th| th.body) {
                self.bodies.lain(b);
            }
        }
    }

    /// The columns something was put on, or close by.
    fn taken(&self) -> Vec<bool> {
        let g = &self.ground;
        let mut out = vec![false; g.height.len()];
        for th in self.things.iter() {
            let e = th.extent();
            let col = |v: f32, n: usize| ((v / g.cell).floor().max(0.) as usize).min(n - 1);
            for cz in col(th.pos[2] - e[2] - CLEAR, g.h)..=col(th.pos[2] + e[2] + CLEAR, g.h) {
                for cx in col(th.pos[0] - e[0] - CLEAR, g.w)..=col(th.pos[0] + e[0] + CLEAR, g.w) {
                    let i = cz * g.w + cx;
                    if out[i] {
                        continue;
                    }
                    let [x, y, z] = g.center(i);
                    let [a, b, c] = th.nearest([x, y, z]);
                    out[i] = crate::math::hypot(a - x, c - z) < CLEAR && b - y < UNDER;
                }
            }
        }
        out
    }

    /// The hand reaches into what lies loose on the ground about a point: as much of the nearest hard lumps there as
    /// `kg`, as one of them. It is a thing from then on. None: there are none.
    pub fn gather(&mut self, at: [f32; 3], r: f32, kg: f32) -> Option<ThingId> {
        self.begin();
        let hard = |s: StuffId| s != NONE && grain(&self.table, s) && self.table.get(s).strong >= FIRM;
        let mut cells = self.ground.about([at[0], at[2]], r.max(self.ground.cell));
        cells.sort_by(|a, b| a.1.total_cmp(&b.1).then(a.0.cmp(&b.0)));
        let stuff = cells.iter().find_map(|&(i, _)| {
            let own = self.ground.cover[i].stuff;
            let dust = self.ground.dust(&self.table, i).map(|p| p.stuff);
            [own].into_iter().chain(dust).find(|&s| hard(s))
        })?;
        let area = self.ground.area();
        let per = self.table.get(stuff).density;
        let (mut has, mut warm) = (0., 0.);
        for (i, _) in cells {
            for beside in [false, true] {
                let left = kg - has;
                if left <= 1e-4 {
                    break;
                }
                let p = if beside { self.ground.aside.get(&(i, stuff)).copied() } else { Some(self.ground.cover[i]) };
                let Some(p) = p.filter(|p| p.stuff == stuff && p.mass > 0.) else { continue };
                let part = left.min(p.mass);
                let rest = p.mass - part;
                if beside {
                    self.ground.aside.remove(&(i, stuff));
                    if rest > 1e-4 {
                        self.ground.aside.insert((i, stuff), Place { mass: rest, ..p });
                    }
                } else {
                    self.ground.rise(i, -part / (area * per));
                    let c = &mut self.ground.cover[i];
                    c.mass = rest;
                    if rest <= 1e-4 {
                        *c = Place { charge: p.charge, ..if p.ash > 0. { Place::of(p.ash_of, p.ash, area, p.temp) } else { Place::default() } };
                    }
                }
                warm += p.temp * part;
                has += part;
            }
        }
        if has < 0.05 {
            return None;
        }
        let mut dice = Dice::of(self.rng, (at[0] * 64.) as i32 as u32 ^ ((at[2] * 64.) as i32 as u32) << 12, self.steps as u32);
        let sort = (dice.roll() * SORTS as f32) as u32 % SORTS;
        let form = lump(sort);
        let whole = crate::hull::Hull::around(&form).map_or(0.24, |(h, _)| h.volume);
        let id = self.lay_lump(&[form], stuff, (has / per / whole).cbrt(), [at[0], at[2]], &mut dice);
        if let Some(th) = self.things.get_mut(id) {
            th.place.temp = warm / has;
        }
        self.things.born.push((id, id));
        Some(id)
    }
}

/// Kilonewtons a square metre: what is no firmer is no lump but earth.
const FIRM: f32 = 100.;

/// What the land has come to have lying on a column. `rich`: how full of lumps its ground is.
fn lies(g: &Ground, t: &crate::stuff::Table, i: usize, seed: u32, dice: &mut Dice, rich: f32, all: &[std::ops::Range<i32>; 2]) -> Option<Lot> {
    let (x, z) = ((i % g.w) as i32, (i / g.w) as i32);
    let near = |dx: i32, dz: i32| {
        let (a, b) = (x + dx, z + dz);
        (all[0].contains(&a) && all[1].contains(&b)).then(|| b as usize * g.w + a as usize)
    };
    let y = g.height[i];
    if [(1, 0), (-1, 0), (0, 1), (0, -1)].iter().filter_map(|o| near(o.0, o.1)).any(|j| (g.height[j] - y).abs() > STEEP) {
        return None;
    }
    let wet = |j: usize| if t.get(g.pool[j].stuff).phase == Phase::Liquid { g.depth(t, j) } else { 0. };
    let deep = wet(i);
    if deep > DEEP {
        return None;
    }
    // A metre off to each side: how high it goes, how low, and what water there is and how much lower it stands there.
    let (mut foot, mut lip, mut by, mut runs, mut bare, mut level) = (false, false, deep, 0_f32, false, true);
    for (dx, dz) in [(2, 0), (-2, 0), (0, 2), (0, -2)] {
        let Some(j) = near(dx, dz) else { continue };
        let up = g.height[j] - y;
        foot |= up > WALL && near(-dx, -dz).is_some_and(|k| (y - g.height[k]).abs() < STEEP);
        lip |= -up > 0.45;
        level &= up.abs() < 0.06;
        let there = wet(j);
        if deep > 0.02 && there > 0.02 {
            runs = runs.max(((g.height[j] + there) - (y + deep)).abs());
        }
        by = by.max(there);
        bare |= t.get(g.soil[j].stuff).lumps == g.soil[j].stuff;
    }
    // Over the edge of a fall nothing stays.
    if lip {
        return None;
    }
    // Laid by somebody, and kept clear.
    if deep < 0.02 && !foot && bare && level && g.soil[i].stuff == t.get(g.soil[i].stuff).lumps {
        return None;
    }
    let at = g.center(i);
    let thick = drift(seed, at[0], at[2]);
    let mut lot = Lot { big: Vec::new(), small: 0. };
    if by > 0.02 {
        let bank = deep < 0.02;
        let crowd = ((thick - 0.5) * 3. + 0.45 + 4. * runs.min(0.12)).clamp(0., 1.);
        // Where it runs all the sand is gone from between them: the bed is pebbles. Shallow between two banks it runs.
        let shore = |dx: i32, dz: i32| (1..=NARROW).any(|k| near(dx * k, dz * k).is_some_and(|j| wet(j) < 0.02));
        let narrow = !bank && [(1, 0), (0, 1), (1, 1), (1, -1)].iter().any(|&(a, b)| shore(a, b) && shore(-a, -b));
        let swept = if bank { 0. } else { eased(0.01, 0.05, runs).max(if narrow { 1. - eased(0.25, 0.6, deep) } else { 0. }) };
        // Where it is deep and still mud has settled on them.
        let clean = (1. - eased(0.45, 1.0, deep)).max(eased(0.03, 0.10, runs));
        if dice.roll() < (crowd * clean * if bank { 0.5 } else { 0.8 }).max(0.95 * swept) {
            lot.small = dice.from(0.4, 2.2) + dice.from(2., 6.) * swept;
        }
        if dice.roll() < rich * crowd * crowd * clean * if bank { 0.42 } else { 0.55 } {
            lot.big.push(dice.from(0.17, 0.36));
        }
        if dice.roll() < rich * crowd * crowd * if bank { 0.16 } else { 0.09 + 0.15 * clean } {
            lot.big.push(dice.from(0.42, 0.80) + eased(0.7, 1.6, deep) * dice.from(0.1, 0.5));
        }
    } else if foot {
        // They lie in heaps, the large ones with small ones about them.
        let heap = eased(0.35, 0.72, thick);
        if dice.roll() < rich * (0.08 + 0.30 * heap) {
            let r = dice.roll();
            lot.big.push(0.36 + 0.75 * r * r);
        }
        for _ in 0..2 {
            if dice.roll() < rich * (0.10 + 0.36 * heap) {
                lot.big.push(dice.from(0.15, 0.32));
            }
        }
        if dice.roll() < 0.3 + 0.5 * heap {
            lot.small = dice.from(0.4, 1.6);
        }
    } else {
        // The open. Where feet and wheels go by it is kept clear, and what lay there lies beside it.
        let grows = |j: usize| g.thick(t, j) > TRODDEN;
        let verge = !bare && [(1, 0), (-1, 0), (0, 1), (0, -1)].iter().filter_map(|o| near(o.0, o.1)).any(|j| grows(j) != grows(i));
        if !grows(i) && !bare && !verge {
            return None;
        }
        let along = eased(0.2, 0.6, thick);
        if verge && dice.roll() < 0.3 * along {
            lot.small = dice.from(0.3, 1.4);
        }
        let odds = rich * if bare { 0.05 } else if verge { 0.08 * along } else { 0.010 * eased(0.55, 0.80, thick) + 0.0012 };
        if dice.roll() < odds {
            let r = dice.roll();
            lot.big.push(0.2 + 0.55 * r * r);
            for _ in 0..(dice.roll() * 3.) as usize {
                lot.big.push(dice.from(0.17, 0.26));
            }
        }
    }
    (lot.small > 0. || !lot.big.is_empty()).then_some(lot)
}
