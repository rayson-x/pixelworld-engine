//! What running water meets and what it takes along. Whatever stands or lies solid in a column takes room there: the
//! stream has to go round it or over it, and heaps up before it. And water that goes faster over a bed than the stuff of
//! that stands (`wears`) carries some of it off, and lays it down where it goes slowly again: so a notch in a bank grows.
use crate::ground::{Ground, FILM};
use crate::heaps::{Way, CRUMBLES};
use crate::stuff::{Phase, StuffId, NONE};
use crate::things::Thing;
use crate::{World, TICK};

/// Metres one thing may stand over another, or over the ground, and shut the water off all the same.
const SEAL: f32 = 0.2;
/// Metres a second the bed goes down for each time over what it stands the water goes faster.
const WEARS: f32 = 0.12;
/// No faster than this, whatever comes down on it.
const MOST: f32 = 0.6;
/// What lies loose goes at this part of the speed.
const EASY: f32 = 0.6;
/// What was under running water as the world began has long given what it would: it stands so many times as much.
const WASHED: f32 = 2.5;
/// Metres that are taken off a column, or laid on it, at once.
const COAT: f32 = 0.02;
/// Metres of water on top of what stands in a column that only wet it.
const WET_TOP: f32 = 0.05;
/// The part of what floats in it that slow water lets fall in a second.
const SETTLES: f32 = 0.7;

impl Ground {
    /// Metres of a column that solid things take up from the ground on.
    pub(crate) fn blocked(&self, i: usize) -> f32 {
        self.full.get(i).copied().unwrap_or(0.)
    }

    /// Metres that the water of a column is to be drawn higher than it is deep, for what stands in it. What is wet on top is
    /// not under water: there, and where there is none, it is the water beside it that laps round it.
    pub(crate) fn lifts(&self, t: &crate::stuff::Table, i: usize) -> f32 {
        if self.floods(t, i) { self.blocked(i) } else { self.laps(t, i) }
    }

    /// Whether the water of a column is more than the wet top of what stands there.
    fn floods(&self, t: &crate::stuff::Table, i: usize) -> bool {
        self.depth(t, i) > if self.blocked(i) > 0. { WET_TOP } else { FILM }
    }

    /// Metres of water to draw on a column that is filled up higher than the water beside it stands.
    fn laps(&self, t: &crate::stuff::Table, i: usize) -> f32 {
        if self.blocked(i) == 0. { return 0.; }
        let beside = self.beside(i).into_iter().flatten().filter(|&j| self.floods(t, j));
        beside.map(|j| self.height[j] + self.blocked(j) + self.depth(t, j) - self.height[i]).fold(0., f32::max).min(self.blocked(i))
    }

    /// Whether water stands or runs anywhere in a square. What sleeps without any has none.
    fn water_in(&self, t: &crate::stuff::Table, at: usize) -> bool {
        self.squares().rows(at).flatten().any(|i| self.depth(t, i) > FILM)
    }

    /// Kilograms of earth that float in the water, for the balance.
    pub(crate) fn afloat(&self, stuff: StuffId) -> f64 {
        self.silt.iter().chain(&self.lain).filter(|s| s.0 .1 == stuff).map(|s| *s.1).sum()
    }
}

impl World {
    /// How much of every column where water runs is taken up by what stands there.
    pub(crate) fn fill_up(&mut self) {
        self.nearby.refresh(&self.ground, &self.things);
        if self.ground.full.is_empty() { self.ground.full = crate::squares::blank(self.ground.height.len()); }
        let squares = self.ground.squares();
        // Only where there is some, or beside: a city that falls down stirs all its squares, and is dry.
        let mut wet: Vec<Option<bool>> = vec![None; squares.all()];
        let mut near = |at: usize| {
            let [n, m] = squares.many();
            let (x, z) = (at % n, at / n);
            (z.saturating_sub(1)..(z + 2).min(m)).any(|z| (x.saturating_sub(1)..(x + 2).min(n)).any(|x| *wet[z * n + x].get_or_insert_with(|| self.ground.water_in(&self.table, z * n + x))))
        };
        let on: Vec<usize> = self.ground.awake().filter(|&at| near(at)).flat_map(|at| squares.rows(at).flatten()).collect();
        for i in on {
            let (full, was) = (self.taken_up(i), self.ground.full[i]);
            if (full - was).abs() > 0.02 || (full == 0.) != (was == 0.) {
                self.ground.full[i] = full;
                self.ground.stir(i);
                self.ground.pool.mark(i);
            }
        }
    }

    /// As the world begins: where something stood in the water from the start there never was any.
    pub(crate) fn fill_first(&mut self) {
        self.fill_about(self.ground.in_use());
    }

    pub(crate) fn fill_about(&mut self, columns: impl Iterator<Item = usize>) {
        self.nearby.refresh(&self.ground, &self.things);
        if self.ground.full.is_empty() { self.ground.full = crate::squares::blank(self.ground.height.len()); }
        for i in columns {
            let deep = self.ground.depth(&self.table, i);
            let full = if deep > FILM { self.taken_up(i) } else { 0. };
            if full > 0. {
                self.ground.full[i] = full;
                self.ground.pool[i].mass *= ((deep - full) / deep).max(0.);
            }
        }
    }

    pub(crate) fn taken_up(&self, i: usize) -> f32 {
        let over = self.nearby.over(i);
        if over.is_empty() {
            return 0.;
        }
        let water = self.table.get(self.table.water).density;
        let stops = |th: &Thing| {
            let s = self.table.get(th.place.stuff);
            let v = th.vel.iter().map(|v| v * v).sum::<f32>();
            !th.spent && s.phase == Phase::Solid && (!th.free || v < 1. && th.place.mass > 1.1 * water * th.shape.volume())
        };
        let [x, y, z] = self.ground.center(i);
        // At five places of it, and as high as at the middle one of them.
        let mut high = [0f32; 5];
        for (n, (dx, dz)) in [(0., 0.), (-0.17, -0.17), (0.17, -0.17), (-0.17, 0.17), (0.17, 0.17)].into_iter().enumerate() {
            let p = [x + dx, y, z + dz];
            let mut parts: Vec<(f32, f32)> = over.iter().filter_map(|&id| self.things.get(id)).filter(|th| stops(th)).filter_map(|th| th.plumb(p, th.turned_back([0., 1., 0.]))).collect();
            parts.sort_by(|a, b| a.0.total_cmp(&b.0));
            for (lo, hi) in parts { if lo <= high[n] + SEAL { high[n] = high[n].max(hi); } }
        }
        high.sort_by(f32::total_cmp);
        high[2]
    }

    /// Fast water takes the bed along, and slow water lets it fall.
    pub(crate) fn wash(&mut self) {
        let (g, t) = (&mut self.ground, &self.table);
        if g.washed.is_empty() {
            g.washed = (0..g.height.len()).map(|i| g.depth(t, i) > FILM).collect();
        }
        let squares = g.squares();
        let awake: Vec<usize> = g.awake().collect();
        for at in awake {
            for i in squares.rows(at).flatten().collect::<Vec<_>>() {
                if g.depth(t, i) < 0.02 || g.blocked(i) > 0. || g.land.hung.contains_key(&i) { continue; }
                let (x, z) = g.flow(t, i);
                let v = (x * x + z * z).sqrt();
                if v < 0.4 { continue; }
                let Some(top) = g.top(t, i) else { continue };
                let stands = t.get(top.stuff).wears * if top.loose && !top.mud() { EASY } else if g.washed[i] { WASHED } else { 1. };
                if stands <= 0. || v <= stands || g.hard(t, i) { continue; }
                let worn = g.worn.entry(i).or_insert(0.);
                *worn += (WEARS * (v / stands - 1.)).min(MOST) * TICK;
                if *worn < COAT { continue; }
                let deep = std::mem::take(worn);
                g.worn.remove(&i);
                // What was firm of its banks is firm no more.
                for j in g.beside(i).into_iter().flatten().chain([i]) { if g.land.lined.remove(&j) { g.look(j); } }
                if let Some((bed, water, _)) = g.take(t, i, deep) {
                    *g.silt.entry((i, bed.stuff)).or_insert(0.) += bed.kg;
                    let temp = g.pool[i].temp;
                    g.pour(t, i, t.water, water, temp);
                }
            }
        }
        if g.silt.is_empty() { return; }
        let area = g.area();
        let mut next: std::collections::BTreeMap<(usize, StuffId), f64> = Default::default();
        for ((i, stuff), kg) in std::mem::take(&mut g.silt) {
            let s = t.get(stuff);
            let (x, z) = g.flow(t, i);
            let v = (x * x + z * z).sqrt();
            let slow = (1. - v / (0.9 * s.wears).max(0.1)).clamp(0., 1.);
            let dry = g.depth(t, i) <= FILM;
            let falls = if dry { 1. } else { f64::from(1. - crate::math::exp(-SETTLES * 3. * slow * TICK)) };
            // On to the column the water goes to.
            let part = |v: f32| (v.abs() * TICK / g.cell).min(0.45);
            let (px, pz) = (part(x), part(z));
            let on = |k: usize| g.beside(i)[k].filter(|&j| g.pool[j].stuff != NONE || g.height[j] < g.height[i]);
            let mut rest = kg;
            for (p, k) in [(px, usize::from(x > 0.)), (pz, 2 + usize::from(z > 0.))] {
                if let (true, Some(j)) = (p > 0., on(k)) {
                    let goes = kg * f64::from(p);
                    rest -= goes;
                    *next.entry((j, stuff)).or_insert(0.) += goes;
                }
            }
            let down = rest * falls;
            let lain = g.lain.entry((i, stuff)).or_insert(0.);
            *lain += down;
            if *lain > f64::from(COAT * area * s.density) || dry && *lain > 0. {
                let kg = std::mem::take(lain);
                g.lain.remove(&(i, stuff));
                let (water, temp) = ((s.soak * kg as f32).min(0.9 * g.pool[i].mass), g.pool[i].temp);
                if g.pool[i].stuff == t.water { g.pool[i].mass -= water; }
                // Where the water that bore it is gone all of it comes down at once.
                let way = Way { fields: &self.fields, things: &self.things, nearby: &self.nearby, turn: i as u32 };
                let (water, temp) = (if g.pool[i].stuff == t.water { water } else { 0. }, if g.pool[i].is_empty() { g.mild } else { temp });
                g.comes_down(t, i, stuff, kg, water, temp, CRUMBLES, &way);
            }
            if rest - down > 1e-3 { *next.entry((i, stuff)).or_insert(0.) += rest - down; } else { *g.lain.entry((i, stuff)).or_insert(0.) += rest - down; }
        }
        g.silt = next;
    }
}
