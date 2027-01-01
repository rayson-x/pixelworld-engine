//! Loose earth that comes down on a place too steep for it rolls on, down the steepest way, until it can lie. So however
//! much of it comes down at once, it makes a heap with a slope, as sand does that is poured, and never a pillar. What lies
//! there already runs as `slump` has it.
use crate::charge::Nearby;
use crate::fields::Fields;
use crate::ground::Ground;
use crate::stuff::{StuffId, Table};
use crate::terrain::off;
use crate::things::Things;

/// Metres of it that come to lie as one.
const SPOON: f32 = 0.1;
/// Metres more than it can lie at that a column may stand over what is beside it before any of it rolls: what crumbles to
/// the ground there, and a clod that gives way where it lies, which keeps its shape till it runs.
pub(crate) const CRUMBLES: f32 = 0.2;
pub(crate) const GIVES: f32 = 0.9;
/// The part of the slope it could lie at on which it comes to rest: it has come a long way.
const RESTS: f32 = 0.7;
/// Columns it rolls over at the most.
const FAR: usize = 240;
/// The eight beside a column.
const WAYS: [[isize; 2]; 8] = [[1, 0], [1, 1], [0, 1], [-1, 1], [-1, 0], [-1, -1], [0, -1], [1, -1]];
const G: f32 = 9.81;

/// What there is about a place that says which way loose earth goes there.
pub(crate) struct Way<'a> {
    pub fields: &'a Fields,
    pub things: &'a Things,
    pub nearby: &'a Nearby,
    /// Which side it looks to first, so that not all of it goes the same way where several are as steep.
    pub turn: u32,
}

impl Way<'_> {
    /// Something stands on a column that is as high there as the earth that comes: it goes round.
    fn shut(&self, g: &Ground, j: usize, y: f32) -> bool {
        let mut p = g.center(j);
        p[1] = y;
        self.nearby.over(j).iter().filter_map(|&id| self.things.get(id)).any(|th| !th.free && off(th, p) < 0.5 * g.cell)
    }
}

impl Ground {
    /// Metres the top of a column would stand over what is beside it with so much more on it, past a part of what the stuff
    /// can lie at, where it is steepest; and that column.
    fn steepest(&self, t: &Table, i: usize, stuff: StuffId, more: f32, part: f32, lean: [f32; 2], way: &Way) -> Option<(usize, f32)> {
        let (x, z, top) = ((i % self.w) as isize, (i / self.w) as isize, self.height[i] + more);
        let friction = t.get(stuff).friction;
        let mut best: Option<(usize, f32)> = None;
        for k in 0..8 {
            let [dx, dz] = WAYS[(k + way.turn as usize) % 8];
            let (a, b) = (x + dx, z + dz);
            if a < 0 || b < 0 || a >= self.w as isize || b >= self.h as isize { continue; }
            let j = b as usize * self.w + a as usize;
            // Down, and no further than somebody is about.
            if self.height[j] > self.height[i] - 0.01 || !self.near.is_empty() && self.far(self.squares().of(j)) { continue; }
            let far = if dx != 0 && dz != 0 { std::f32::consts::SQRT_2 } else { 1. };
            // As `slump` has it: where a field leans on it, it lies that much less steeply.
            let lean = (lean[0] * dx as f32 + lean[1] * dz as f32) / far;
            let pinned = 1. + friction * lean;
            if pinned <= 0. { continue; }
            let over = top - self.height[j] - part * (friction - lean) / pinned * self.cell * far;
            if best.is_none_or(|b| over > b.1) && !way.shut(self, j, self.height[i]) { best = Some((j, over)); }
        }
        best
    }

    /// So much of a stuff comes down loose on a column (`deposit`). Where it would stand more than `starts` too steep there,
    /// it rolls on, spoon by spoon.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn comes_down(&mut self, t: &Table, i: usize, stuff: StuffId, kg: f64, water: f32, temp: f32, starts: f32, way: &Way) {
        let per = f64::from(self.area() * t.get(stuff).density);
        let [ax, ay, az] = if way.fields.active() { way.fields.at(self.center(i), [0.; 3], t.get(stuff).magnetic) } else { [0.; 3] };
        // What is being lifted does not roll.
        let lean = [ax / (G - ay).max(0.1), az / (G - ay).max(0.1)];
        let stays = |g: &Ground, deep: f32| ay >= G || g.steepest(t, i, stuff, deep, 1., lean, way).is_none_or(|s| s.1 <= starts);
        if stays(self, (kg / per) as f32) { return self.deposit(t, i, stuff, kg, water, temp); }
        let n = (kg / per / f64::from(SPOON)).ceil().max(1.);
        let (each, wet, deep) = (kg / n, water / n as f32, (kg / per / n) as f32);
        for _ in 0..n as usize {
            let mut at = i;
            if !stays(self, deep) {
                for _ in 0..FAR {
                    let Some((j, _)) = self.steepest(t, at, stuff, deep, RESTS, lean, way).filter(|s| s.1 > 0.) else { break };
                    at = j;
                }
            }
            self.deposit(t, at, stuff, each, wet, temp);
        }
    }
}
