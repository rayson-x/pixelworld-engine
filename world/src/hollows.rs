//! What is hollow in the ground. A column is told apart in layers from the bottom up (`terrain`), and a hollow is a
//! layer like any other, only of nothing: a cave is the hollows of columns side by side. What bears the ground over it,
//! what of it falls and what is seen of it is worked out on voxels of half a metre cut out of those layers. Ground
//! stands on what is under it, and reaches out sideways as many voxels as its row in the table says (`span`); what has
//! neither falls, in lumps of what it is. Water stands in a hollow as it does in the open, and runs from the one into
//! the other.
use crate::ground::Ground;
use crate::hull::Hull;
use crate::shear::Sod;
use crate::stuff::{StuffId, Table, NONE, PRESS};
use crate::terrain::{grain, Bed, Parcel};
use crate::things::{Shape, Spec, ThingId};
use crate::turf::{Tuft, Turf};
use crate::{Event, Spray, What, World, BUCKET, TICK};
use rapier3d::math::Vector as V;
use std::collections::{BTreeMap, HashMap, VecDeque};
use std::sync::Arc;

/// Metres along one side of a voxel of ground.
pub(crate) const VOXEL: f32 = 0.5;
/// A floor thinner than this between two hollows goes with them.
const SLIVER: f32 = 0.25;
/// What has gone so far under the floor of a hollow is still in that hollow.
const SINKS: f32 = 0.6;
/// Voxels round what has changed in which what stands is worked out again. No stuff reaches further.
const ROUND: usize = 16;
/// How well what stands on whole ground is borne. Each voxel further aside from that is borne by one less.
const WHOLE: u8 = 15;
/// What reaches so many voxels bears aslant as well as straight up: a vault of it holds itself.
const VAULTS: u8 = 5;
/// Steps of motion between two looks at what has nothing under it: it comes down bit by bit.
const LOOKS: u64 = 6;
/// Kilograms: what is lighter comes down as crumbs.
const CRUMB: f64 = 40.;
/// How much of the daylight is left one voxel further in.
const DIMS: f32 = 0.055;
/// What of a whole number tells of daylight in `Shell::look`.
pub const DAY: f32 = 0.98;
/// What a burst under ground drives out: the part that flies, and the part of its volume the rest loses.
const FLIES: f32 = 0.25;
const TAMPED: f32 = 0.5;
/// How often water runs from hollow to hollow in one tick.
const GOES: usize = 3;
/// How earth is torn is the same in every world.
const TORN: u32 = 0x7ea4;

/// A layer that is nothing: how high it is, the kilograms of water in it, and how warm that is.
#[derive(Clone, Copy, Default, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Gap {
    pub(crate) high: f32,
    pub(crate) water: f32,
    pub(crate) temp: f32,
}

impl Gap {
    fn with(self, o: Gap) -> Gap {
        let water = self.water + o.water;
        let temp = if water > 0. { (self.temp * self.water + o.temp * o.water) / water } else { self.temp };
        Gap { high: self.high + o.high, water, temp }
    }
}

/// A hollow in a column: which layer it is, from where to where it goes, how deep water stands in it and how much of the
/// daylight gets there.
#[derive(Clone, Copy, Debug)]
pub struct Room {
    pub(crate) k: usize,
    pub lo: f32,
    pub hi: f32,
    pub deep: f32,
    temp: f32,
    pub day: f32,
}

/// The hollows of every column that has any, from the top down.
#[derive(Clone, Default)]
pub(crate) struct Caves {
    size: (usize, usize, f32),
    pub(crate) rooms: BTreeMap<usize, Vec<Room>>,
}

impl Caves {
    /// The hollow a height in a column is in.
    pub(crate) fn room(&self, i: usize, y: f32) -> Option<&Room> {
        self.rooms.get(&i)?.iter().find(|r| y < r.hi && y > r.lo - SINKS)
    }

    /// How far a point is under the floor of the hollow it is in, less than 0 over it. 0 in the wall of one. None: there
    /// is no hollow, and the top of the ground is what counts.
    pub(crate) fn under(&self, p: V) -> Option<f32> {
        let (w, h, cell) = self.size;
        if self.rooms.is_empty() || p.x < 0. || p.z < 0. { return None; }
        let (x, z) = ((p.x / cell) as usize, (p.z / cell) as usize);
        if x >= w || z >= h { return None; }
        if let Some(r) = self.room(z * w + x, p.y) { return Some(r.lo - p.y); }
        let near = (z.saturating_sub(1)..=(z + 1).min(h - 1)).flat_map(|z| (x.saturating_sub(1)..=(x + 1).min(w - 1)).map(move |x| z * w + x));
        near.into_iter().any(|i| self.room(i, p.y).is_some()).then_some(0.)
    }
}

/// What is seen and felt of the hollows in one patch of the ground: a skin over every side of a voxel that has air
/// before it. Where a hollow comes out into the open (`mouths`: four columns, by the first of them) it takes the place
/// of the plain surface.
#[derive(Clone, Default)]
pub struct Shell {
    pub at: Vec<V>,
    pub normal: Vec<V>,
    /// What each point is of, and whether it is inside (1) or under the sky (0); 2 more on what a hand holds up. After
    /// the point how much daylight there is, up to `DAY`.
    pub look: Vec<[f32; 2]>,
    /// Metres of ground there are over each point.
    pub deep: Vec<f32>,
    /// Against the clock, seen from the air. The first so many are of what stays where it is.
    pub tris: Vec<[u32; 3]>,
    pub(crate) fixed: usize,
    pub mouths: Vec<usize>,
}

/// A part of a column with nothing to bear it: which, and from where to where.
type Loose = (usize, f32, f32);

/// What a hand has dug and still holds, of one stuff.
#[derive(Clone, Copy, Default, Debug, serde::Serialize, serde::Deserialize)]
pub(crate) struct Handful {
    pub(crate) kg: f64,
    pub(crate) water: f32,
    /// Kilograms times degrees.
    heat: f64,
}

/// Metres that run from one hollow into the next in one go, less than 0 the other way: over the edge between them, as
/// fast as the height it falls from drives it.
fn runs(a: &Room, b: &Room) -> f32 {
    let (brink, lintel) = (a.lo.max(b.lo), a.hi.min(b.hi));
    if lintel - brink < 0.02 { return 0.; }
    let (one, two) = (a.lo + a.deep, b.lo + b.deep);
    if one < two { return -runs(b, a); }
    let head = one - two.max(brink);
    if head < 0.002 { return 0.; }
    let fast = (2. * 9.81 * head).sqrt();
    (head.min(lintel - brink) * fast * TICK / GOES as f32 / VOXEL).min(0.2 * head).min(a.deep)
}

/// Metres a height in a column is in the ground, to the nearest air over or under it; less than 0 in the air. No more than
/// a voxel counts.
fn sunken(top: f32, rooms: &[Room], y: f32) -> f32 {
    let mut deep = top - y;
    if deep <= 0. { return deep.max(-VOXEL); }
    for r in rooms {
        if y >= r.hi { deep = deep.min(y - r.hi); break; }
        if y > r.lo { return -(y - r.lo).min(r.hi - y).min(VOXEL); }
        deep = r.lo - y;
    }
    deep.min(VOXEL)
}

/// A number from 0 up to 1 that belongs to a place.
fn lot(salt: u32, [x, y, z]: [i32; 3], k: u32) -> f32 {
    let mut n = salt ^ (x as u32).wrapping_mul(0x8da6_b343) ^ (y as u32).wrapping_mul(0xd816_3841) ^ (z as u32).wrapping_mul(0xcb1a_b31f) ^ k.wrapping_mul(0x9e37_79b9);
    n = (n ^ n >> 15).wrapping_mul(0x2c1b_3c6d);
    n = (n ^ n >> 12).wrapping_mul(0x297a_2d39);
    ((n ^ n >> 15) >> 8) as f32 / (1u32 << 24) as f32
}

impl Ground {
    /// Metres of loose earth that lie on a column as its cover.
    pub(crate) fn crust(&self, t: &Table, i: usize) -> f32 {
        let c = &self.cover[i];
        if c.mass > 0. && grain(t, c.stuff) { c.mass / (self.area() * t.get(c.stuff).density) } else { 0. }
    }

    /// How high the uppermost layer of a column reaches: what lies on it as cover, and ice, is on that.
    pub(crate) fn firm_top(&self, t: &Table, i: usize) -> f32 {
        self.height[i] - self.ice(i) - self.crust(t, i)
    }

    /// Where the hollows of a column are now.
    pub(crate) fn note(&mut self, t: &Table, i: usize) {
        let (area, mut y) = (self.area(), self.firm_top(t, i));
        let dense = t.get(t.water).density * area;
        let mut rooms = Vec::new();
        if let Some(beds) = self.land.beds.get(&i) {
            for (k, b) in beds.iter().enumerate().rev() {
                let lo = y - b.depth(t, area);
                if b.gap.high > 0. { rooms.push(Room { k, lo, hi: y, deep: b.gap.water / dense, temp: b.gap.temp, day: 0. }); }
                y = lo;
            }
        }
        self.land.caves.size = (self.w, self.h, self.cell);
        if rooms.is_empty() { self.land.caves.rooms.remove(&i); } else { self.land.caves.rooms.insert(i, rooms); }
    }

    /// What a place at this height in a column stands over: the ground there, or the floor of the hollow it is in; and
    /// how deep liquid stands on that.
    pub(crate) fn stand(&self, t: &Table, i: usize, y: f32) -> (f32, f32) {
        match self.land.caves.room(i, y) {
            Some(r) => (r.lo, r.deep),
            None => { let deep = self.depth(t, i); (self.height[i], if deep > 0. { deep + self.blocked(i) } else { 0. }) }
        }
    }

    /// How high the floor is that a height in a column stands over.
    pub fn floor_at(&self, t: &Table, i: usize, y: f32) -> f32 { self.stand(t, i, y).0 }

    /// Whether a point is in the ground.
    pub(crate) fn inside(&self, p: [f32; 3]) -> bool {
        if !self.hollow_near(p[0], p[2]) { return p[1] <= self.height_at(p[0], p[2]); }
        let (fx, fz) = ((p[0] / self.cell - 0.5).clamp(0., (self.w - 1) as f32), (p[2] / self.cell - 0.5).clamp(0., (self.h - 1) as f32));
        let (x, z) = (fx as usize, fz as usize);
        let (tx, tz) = (fx - x as f32, fz - z as f32);
        let at = |x: usize, z: usize| self.sunken(z.min(self.h - 1) * self.w + x.min(self.w - 1), p[1]);
        (at(x, z) * (1. - tx) + at(x + 1, z) * tx) * (1. - tz) + (at(x, z + 1) * (1. - tx) + at(x + 1, z + 1) * tx) * tz >= 0.
    }

    /// Whether one of the four columns about a place has a hollow.
    pub(crate) fn hollow_near(&self, x: f32, z: f32) -> bool {
        let rooms = &self.land.caves.rooms;
        if rooms.is_empty() { return false; }
        let (x, z) = ((x / self.cell - 0.5).max(0.) as usize, (z / self.cell - 0.5).max(0.) as usize);
        [(0, 0), (1, 0), (0, 1), (1, 1)].into_iter().any(|(a, b)| rooms.contains_key(&((z + b).min(self.h - 1) * self.w + (x + a).min(self.w - 1))))
    }

    /// Metres a height in a column is in the ground.
    fn sunken(&self, i: usize, y: f32) -> f32 {
        sunken(self.height[i], self.land.caves.rooms.get(&i).map_or(&[], |r| r), y)
    }

    /// Everything solid of a column between two heights is taken out, and leaves a hollow; where less than a voxel would
    /// be left over that, it is open from above.
    pub(crate) fn carve(&mut self, t: &Table, i: usize, lo: f32, hi: f32) -> Vec<Parcel> {
        let (mut lo, mut hi) = (lo, hi.min(self.height[i]));
        for r in self.land.caves.rooms.get(&i).into_iter().flatten() {
            if r.lo >= hi && r.lo - hi < SLIVER { hi = r.lo; }
            if r.hi <= lo && lo - r.hi < SLIVER { lo = r.hi; }
        }
        if hi - lo < 0.02 { return Vec::new(); }
        self.land.loosened.push(i);
        if self.height[i] - hi < VOXEL { return self.shave(t, i, lo); }
        self.found(t, i, self.height[i] - lo);
        let (area, wet, mild) = (self.area(), self.soil[i].wet(t).min(1.), self.mild);
        let mut y = self.firm_top(t, i);
        let beds = std::mem::take(self.column(t, i));
        let (mut kept, mut out) = (Vec::<Bed>::with_capacity(beds.len() + 2), Vec::new());
        let hollow = |kept: &mut Vec<Bed>, gap: Gap| match kept.last_mut() {
            Some(b) if b.gap.high > 0. => b.gap = b.gap.with(gap),
            _ => kept.push(Bed { stuff: NONE, kg: 0., packed: 0., loose: false, gap }),
        };
        for b in beds.into_iter().rev() {
            let deep = b.depth(t, area);
            let (top, low) = (y, y - deep);
            y = low;
            if b.gap.high > 0. { hollow(&mut kept, b.gap); continue; }
            let (a, z) = (top.min(hi), low.max(lo));
            if deep <= 0. || a - z < 1e-4 { kept.push(b); continue; }
            let part = |high: f32| f64::from((high / deep).clamp(0., 1.));
            let (above, under) = (b.kg * part(top - a), b.kg * part(z - low));
            if above > 1e-6 { kept.push(Bed { kg: above, ..b }); }
            hollow(&mut kept, Gap { high: a - z, water: 0., temp: mild });
            if under > 1e-6 { kept.push(Bed { kg: under, ..b }); }
            let bed = Bed { kg: b.kg - above - under, ..b };
            let water = wet * t.get(b.stuff).soak * bed.kg as f32;
            self.below -= f64::from(water);
            out.push((bed, water, mild, a));
        }
        kept.reverse();
        *self.column(t, i) = kept;
        self.note(t, i);
        self.land.changed.push(i);
        self.look(i);
        self.stir(i);
        out
    }

    /// With nothing firm over it any more a hollow is open to the sky, and what lay loose there lies in it.
    pub(crate) fn unroof(&mut self, t: &Table, i: usize) {
        if !self.land.caves.rooms.contains_key(&i) { return; }
        let area = self.area();
        while let Some(beds) = self.land.beds.get_mut(&i) {
            let Some(k) = beds.iter().rposition(|b| b.gap.high > 0.) else { break };
            // A sliver that rounding left of a roof is none: what fell on it would fall through for ever.
            if beds[k + 1..].iter().any(|b| !b.loose && b.depth(t, area) > SLIVER) { break; }
            let gap = beds.remove(k).gap;
            self.rise(i, -gap.high);
            self.skin(t, i);
            self.pour(t, i, t.water, gap.water, gap.temp);
        }
        self.note(t, i);
    }

    /// Where what comes down at a height in a column comes to lie: on the floor of a hollow it runs on, as a heap does, to
    /// where that lies lower than it can stand, and out of the mouth.
    fn runs_on(&self, t: &Table, mut i: usize, mut y: f32, stuff: StuffId) -> (usize, f32) {
        let steep = t.get(stuff).friction.max(0.3) * self.cell;
        for _ in 0..64 {
            let Some(r) = self.land.caves.room(i, y) else { break };
            let beside = self.beside(i).into_iter().flatten().map(|j| (j, self.stand(t, j, r.lo + 0.05).0));
            let Some((j, floor)) = beside.min_by(|a, b| a.1.total_cmp(&b.1)).filter(|n| n.1 < r.lo - steep) else { break };
            (i, y) = (j, floor + 0.05);
        }
        (i, y)
    }

    /// The nearest hollow about a place with room left in it.
    fn room_near(&self, i: usize, y: f32) -> Option<(usize, f32)> {
        let [x, _, z] = self.center(i);
        let mut near = self.about([x, z], 10.);
        near.sort_by(|a, b| a.1.total_cmp(&b.1));
        near.into_iter().find_map(|(j, _)| self.land.caves.rooms.get(&j)?.iter().find(|r| r.hi - r.lo > 0.15 && r.lo < y + 3. && r.hi > y - 3.).map(|r| (j, r.lo + 0.05)))
    }

    /// So much comes to lie in a column where it was at a height: on the ground, or on the floor of the hollow there.
    pub(crate) fn lay_in(&mut self, t: &Table, i: usize, y: f32, stuff: StuffId, kg: f64, water: f32, temp: f32) {
        let (i, y) = self.runs_on(t, i, y, stuff);
        let Some(&r) = self.land.caves.room(i, y) else { return self.deposit(t, i, stuff, kg, water, temp) };
        let dense = self.area() * t.get(stuff).density;
        let put = kg.min(f64::from((r.hi - r.lo) * dense));
        let held = water.min(t.get(stuff).soak * kg as f32);
        self.below += f64::from(held);
        self.fill(t, i, r.k, Bed { stuff, kg: put, packed: 0., loose: true, gap: Gap::default() }, Gap { high: 0., water: water - held, temp });
        if kg - put < 1e-3 { return; }
        // What there is no room for there goes where there is some.
        match self.room_near(i, y) {
            Some((j, y)) => self.lay_in(t, j, y, stuff, kg - put, 0., temp),
            None => self.deposit(t, i, stuff, kg - put, 0., temp),
        }
    }

    /// A hollow, which of the layers of a column it is, gets so much more on its floor, and water.
    fn fill(&mut self, t: &Table, i: usize, mut k: usize, bed: Bed, more: Gap) {
        let high = bed.depth(t, self.area());
        let beds = self.land.beds.get_mut(&i).unwrap();
        match k.checked_sub(1).map(|u| &mut beds[u]).filter(|b| b.stuff == bed.stuff && b.loose == bed.loose && b.packed == bed.packed && b.gap.high <= 0.) {
            Some(b) => b.kg += bed.kg,
            None => { beds.insert(k, bed); k += 1; }
        }
        let gap = &mut beds[k].gap;
        gap.high -= high;
        *gap = gap.with(more);
        if gap.high < 0.02 {
            // It is full.
            let gap = beds.remove(k).gap;
            self.below += f64::from(gap.water);
            self.rise(i, -gap.high);
        }
        self.note(t, i);
        self.land.changed.push(i);
    }

    /// Water comes down in a column where it was at a height.
    pub(crate) fn pour_in(&mut self, t: &Table, i: usize, y: f32, kg: f32, temp: f32) {
        let Some(k) = self.land.caves.room(i, y).map(|r| r.k) else { return self.pour(t, i, t.water, kg, temp) };
        let gap = &mut self.land.beds.get_mut(&i).unwrap()[k].gap;
        *gap = gap.with(Gap { high: 0., water: kg, temp });
        self.note(t, i);
    }

    /// Kilograms of water in all the hollows.
    pub(crate) fn caved(&self) -> f64 {
        self.land.caves.rooms.keys().flat_map(|i| &self.land.beds[i]).map(|b| f64::from(b.gap.water)).sum()
    }

    /// Water runs from hollow to hollow, and between them and what stands in the open.
    pub(crate) fn seep(&mut self, t: &Table) {
        if self.land.caves.rooms.is_empty() { return; }
        let dense = t.get(t.water).density * self.area();
        let mut rooms = std::mem::take(&mut self.land.caves.rooms);
        let list: Vec<usize> = rooms.keys().copied().collect();
        let mut ran = false;
        let mix = |r: &mut Room, more: f32, temp: f32| {
            r.temp = (r.temp * r.deep + temp * more) / (r.deep + more).max(1e-6);
            r.deep += more;
        };
        for _ in 0..GOES {
            for &i in &list {
                let mut own = rooms.remove(&i).unwrap();
                for j in self.beside(i).into_iter().flatten() {
                    if let Some(theirs) = rooms.get_mut(&j).filter(|_| i < j) {
                        for a in &mut own {
                            for b in theirs.iter_mut() {
                                let f = runs(a, b);
                                if f > 0. { a.deep -= f; mix(b, f, a.temp); } else if f < 0. { b.deep += f; mix(a, -f, b.temp); }
                                ran |= f.abs() > 1e-4;
                            }
                        }
                    }
                    let p = &self.pool[j];
                    if p.stuff != NONE && p.stuff != t.water || p.ash > 0. { continue; }
                    let open = Room { k: 0, lo: self.height[j], hi: f32::INFINITY, deep: self.depth(t, j), temp: p.temp, day: 1. };
                    for a in &mut own {
                        let f = runs(a, &open);
                        if f > 1e-5 {
                            a.deep -= f;
                            self.pour(t, j, t.water, f * dense, a.temp);
                            self.stir(j);
                        } else if f < -1e-5 {
                            let kg = (-f * dense).min(self.pool[j].mass);
                            self.pool[j].mass -= kg;
                            mix(a, kg / dense, open.temp);
                            self.stir(j);
                        }
                        ran |= f.abs() > 1e-4;
                    }
                }
                rooms.insert(i, own);
            }
        }
        for (i, own) in &rooms {
            let beds = self.land.beds.get_mut(i).unwrap();
            for r in own { (beds[r.k].gap.water, beds[r.k].gap.temp) = (r.deep * dense, r.temp); }
        }
        self.land.caves.rooms = rooms;
        if ran { self.land.flows = self.land.flows.wrapping_add(1); }
    }

    /// How much daylight gets into every hollow: all of it where it is open to a side, and less the further in.
    fn daylight(&mut self) {
        let rooms = &self.land.caves.rooms;
        // Under what a hand holds up it is as light as it will be well clear of its bed.
        let clear = self.land.lift.map_or(0., |(far, up)| far - up);
        let under: HashMap<usize, usize> = self.land.hung.keys().filter_map(|&i| Some((i, self.under_isle(i)?))).collect();
        let top = |i: usize| self.height[i] + if under.contains_key(&i) { clear } else { 0. };
        let span = |i: usize, n: usize, r: &Room| match under.get(&i) {
            Some(&u) if n < u => (r.lo + clear, r.hi + clear),
            Some(&u) if n == u => (r.lo, r.hi + clear),
            _ => (r.lo, r.hi),
        };
        let mut lit: BTreeMap<(usize, usize), f32> = BTreeMap::new();
        let mut next = VecDeque::new();
        for (&i, own) in rooms {
            for (n, r) in own.iter().enumerate() {
                if self.beside(i).into_iter().flatten().any(|j| top(j) < span(i, n, r).1 - 0.1) {
                    lit.insert((i, n), 1.);
                    next.push_back((i, n, 1.));
                }
            }
        }
        while let Some((i, n, day)) = next.pop_front() {
            let (lo, hi) = span(i, n, &rooms[&i][n]);
            let day = day - if under.get(&i) == Some(&n) { 0.4 * DIMS } else { DIMS };
            if day <= 0. { continue; }
            for j in self.beside(i).into_iter().flatten() {
                for (m, o) in rooms.get(&j).into_iter().flatten().enumerate() {
                    let (low, high) = span(j, m, o);
                    if hi.min(high) - lo.max(low) > 0.1 && !lit.contains_key(&(j, m)) {
                        lit.insert((j, m), day);
                        next.push_back((j, m, day));
                    }
                }
            }
        }
        for (&i, own) in &mut self.land.caves.rooms {
            for (n, r) in own.iter_mut().enumerate() { r.day = lit.get(&(i, n)).copied().unwrap_or(0.); }
        }
    }

    /// What of the ground about these columns has nothing to bear it: from the top down in each column.
    fn unborne(&self, t: &Table, asked: &[usize]) -> Vec<Loose> {
        let (area, caves) = (self.area(), &self.land.caves.rooms);
        let span = |of: fn(usize, usize) -> usize, n: usize| {
            let (lo, hi) = asked.iter().fold((usize::MAX, 0), |(lo, hi), &i| (lo.min(of(i, self.w)), hi.max(of(i, self.w))));
            (lo.saturating_sub(ROUND), (hi + ROUND).min(n - 1))
        };
        let ((x0, x1), (z0, z1)) = (span(|i, w| i % w, self.w), span(|i, w| i / w, self.h));
        let (nx, nz) = (x1 - x0 + 1, z1 - z0 + 1);
        let here = |x: usize, z: usize| (z0 + z) * self.w + x0 + x;
        let hollow: Vec<(usize, usize, usize)> = (0..nz).flat_map(|z| (0..nx).map(move |x| (x, z))).map(|(x, z)| (x, z, here(x, z))).filter(|c| caves.contains_key(&c.2)).collect();
        if hollow.is_empty() { return Vec::new(); }
        let low = hollow.iter().map(|c| caves[&c.2].last().unwrap().lo).fold(f32::INFINITY, f32::min);
        let top = hollow.iter().map(|c| self.height[c.2]).fold(f32::NEG_INFINITY, f32::max);
        let k0 = (low / VOXEL).floor() as i32 - 2;
        let nk = ((top / VOXEL).ceil() as i32 + 1 - k0) as usize;
        let mid = |k: usize| ((k0 + k as i32) as f32 + 0.5) * VOXEL;
        let at = |x: usize, z: usize, k: usize| (z * nx + x) * nk + k;
        // How far each voxel reaches (0: nothing there, or loose), whether there is any, and how well it is borne.
        let (mut reach, mut solid, mut borne) = (vec![0u8; nx * nz * nk], vec![false; nx * nz * nk], vec![0u8; nx * nz * nk]);
        let mut next: Vec<Vec<(usize, usize, usize)>> = vec![Vec::new(); WHOLE as usize + 1];
        for z in 0..nz {
            for x in 0..nx {
                let i = here(x, z);
                let Some(rooms) = caves.get(&i) else {
                    let own = t.get(self.soil[i].stuff).span;
                    for k in (0..nk).take_while(|&k| mid(k) < self.height[i]) {
                        let c = at(x, z, k);
                        (reach[c], solid[c], borne[c]) = (own, true, WHOLE);
                    }
                    let edge = [(x > 0).then(|| i - 1), (x + 1 < nx).then(|| i + 1), (z > 0).then(|| i - self.w), (z + 1 < nz).then(|| i + self.w)];
                    if edge.into_iter().flatten().any(|j| caves.contains_key(&j)) {
                        next[WHOLE as usize].extend((0..nk).filter(|&k| solid[at(x, z, k)]).map(|k| (x, z, k)));
                    }
                    continue;
                };
                // What is at the rim of what is looked at stands as it stood, and so does what a hand holds up.
                let rim = x == 0 && x0 > 0 || x + 1 == nx && x1 + 1 < self.w || z == 0 && z0 > 0 || z + 1 == nz && z1 + 1 < self.h;
                let stands = rim || self.land.hung.contains_key(&i);
                let floor = rooms.last().unwrap().lo;
                let mut y = self.firm_top(t, i);
                for b in self.land.beds[&i].iter().rev() {
                    let lo = y - b.depth(t, area);
                    if b.gap.high <= 0. {
                        let own = if b.loose { 0 } else { t.get(b.stuff).span };
                        for k in (0..nk).filter(|&k| mid(k) >= lo && mid(k) < y) {
                            let c = at(x, z, k);
                            (reach[c], solid[c]) = (own, true);
                            if stands || mid(k) < floor {
                                borne[c] = WHOLE;
                                next[WHOLE as usize].push((x, z, k));
                            }
                        }
                    }
                    y = lo;
                }
                // The lowest layer goes on down.
                for k in (0..nk).take_while(|&k| mid(k) < y) {
                    let c = at(x, z, k);
                    (reach[c], solid[c], borne[c]) = (1, true, WHOLE);
                }
            }
        }
        for much in (1..=WHOLE).rev() {
            let mut n = 0;
            while n < next[much as usize].len() {
                let (x, z, k) = next[much as usize][n];
                n += 1;
                if borne[at(x, z, k)] != much { continue; }
                let mut give = |x: usize, z: usize, k: usize, much: u8| {
                    let c = at(x, z, k);
                    if solid[c] && much > borne[c] {
                        borne[c] = much;
                        next[much as usize].push((x, z, k));
                    }
                };
                if k + 1 < nk { give(x, z, k + 1, much); }
                if k > 0 { give(x, z, k - 1, (much - 1).min(reach[at(x, z, k - 1)])); }
                for (x, z) in [(x.wrapping_sub(1), z), (x + 1, z), (x, z.wrapping_sub(1)), (x, z + 1)] {
                    if x >= nx || z >= nz { continue; }
                    give(x, z, k, (much - 1).min(reach[at(x, z, k)]));
                    if k + 1 < nk {
                        let own = reach[at(x, z, k + 1)];
                        if own >= VAULTS { give(x, z, k + 1, much.min(own)); }
                    }
                }
            }
        }
        let mut out = Vec::new();
        for (x, z, i) in hollow {
            // What is left between the hollows, from the top down. The lowest of it is the ground itself.
            let mut hi = self.height[i];
            for r in &caves[&i] {
                let lo = r.hi;
                let within: Vec<usize> = (0..nk).filter(|&k| mid(k) > lo && mid(k) < hi).collect();
                if within.is_empty() && !self.land.hung.contains_key(&i) { out.push((i, lo, hi)); }
                let falls = |k: usize| borne[at(x, z, k)] == 0;
                let mut upper = None;
                for (n, &k) in within.iter().enumerate().rev() {
                    let edge = |k: usize| (k0 + k as i32) as f32 * VOXEL;
                    if falls(k) && upper.is_none() { upper = Some(if n + 1 == within.len() { hi } else { edge(k + 1) }); }
                    if !falls(k) {
                        if let Some(top) = upper.take() { out.push((i, edge(k + 1), top)); }
                    } else if n == 0 {
                        out.push((i, lo, upper.take().unwrap()));
                    }
                }
                hi = r.lo;
            }
        }
        out
    }

    /// The patches of the surface that a change of these columns is seen in.
    pub(crate) fn reshell(&mut self, t: &Table) {
        if self.land.caves.rooms.is_empty() && self.land.shells.is_empty() { return; }
        const SIDE: usize = crate::bodies::PATCH;
        let cols = (self.w - 1).div_ceil(SIDE);
        let mut tiles = std::collections::BTreeSet::new();
        for &i in &self.land.changed {
            let (x, z) = (i % self.w, i / self.w);
            for row in z.saturating_sub(2) / SIDE..=(z + 1).min(self.h - 2) / SIDE {
                for col in x.saturating_sub(2) / SIDE..=(x + 1).min(self.w - 2) / SIDE { tiles.insert(row * cols + col); }
            }
        }
        self.daylight();
        for tile in tiles {
            let shell = self.shell(t, tile % cols * SIDE, tile / cols * SIDE);
            let now = self.land.shells.contains_key(&tile);
            match shell {
                Some(s) => { self.land.shells.insert(tile, s); }
                None if now => { self.land.shells.remove(&tile); }
                None => continue,
            }
            self.land.shelled += 1;
            let stamp = self.land.shelled;
            self.land.stamps.insert(tile, stamp);
        }
        let caved: Vec<usize> = self.land.caves.rooms.keys().copied().collect();
        for i in caved.into_iter().chain(self.land.changed.clone()) { self.height.mark(i); }
    }

    /// The skin of the hollows between the middles of the columns from here on, one patch of them. None: there are none.
    fn shell(&self, t: &Table, x0: usize, z0: usize) -> Option<Shell> {
        const SIDE: usize = crate::bodies::PATCH;
        const N: usize = SIDE + 2;
        let caves = &self.land.caves.rooms;
        // A column more to each side; past the edge of the world it goes on as it ends.
        let here = |x: usize, z: usize| {
            let on = |v: usize, from: usize, n: usize| (from + v).saturating_sub(1).min(n - 1);
            on(z, z0, self.h) * self.w + on(x, x0, self.w)
        };
        let columns: Vec<usize> = (0..N * N).map(|c| here(c % N, c / N)).collect();
        // What a hand moves is worked out as if it were well clear of its bed already: it keeps that shape on its way.
        let clear = self.land.lift.map_or(0., |(far, up)| far - up);
        let over = |i: usize| self.land.hung.get(&i).copied();
        let tops: Vec<f32> = columns.iter().map(|&i| self.height[i] + if over(i).is_some() { clear } else { 0. }).collect();
        let hollows: Vec<Vec<Room>> = columns.iter().map(|&i| {
            let mut rooms = caves.get(&i).cloned().unwrap_or_default();
            if let Some(n) = over(i).filter(|_| clear != 0.).and_then(|pit| rooms.iter().rposition(|r| r.hi > pit - 0.05)) {
                for r in &mut rooms[..n] { (r.lo, r.hi) = (r.lo + clear, r.hi + clear); }
                rooms[n].hi += clear;
            }
            rooms
        }).collect();
        // Voxels each column has gone up with what a hand holds.
        let risen: Vec<Option<i32>> = columns.iter().zip(&hollows).map(|(&i, rooms)| {
            let r = rooms.iter().rfind(|r| over(i).is_some_and(|pit| r.hi > pit - 0.05))?;
            Some(((r.hi - r.lo) / VOXEL).round() as i32)
        }).collect();
        let low = hollows.iter().filter_map(|r| r.last()).map(|r| r.lo).reduce(f32::min)?;
        let top = tops.iter().copied().fold(f32::NEG_INFINITY, f32::max);
        let low = tops.iter().copied().fold(low, f32::min);
        let k0 = (low / VOXEL).floor() as i32 - 2;
        let nk = ((top / VOXEL).ceil() as i32 + 2 - k0) as usize;
        let mid = |k: usize| ((k0 + k as i32) as f32 + 0.5) * VOXEL;
        let at = |x: usize, z: usize, k: usize| (z * N + x) * nk + k;
        const SOLID: u8 = 0;
        const SKY: u8 = 1;
        const HOLLOW: u8 = 2;
        let (mut kind, mut deep, mut of) = (vec![SOLID; N * N * nk], vec![0f32; N * N * nk], vec![NONE; N * N * nk]);
        // Whether it is part of what a hand holds up.
        let mut lifted = vec![false; N * N * nk];
        for (c, &i) in columns.iter().enumerate() {
            for k in 0..nk {
                let (y, n) = (mid(k), c * nk + k);
                deep[n] = sunken(tops[c], &hollows[c], y) / VOXEL;
                lifted[n] = over(i).is_some_and(|pit| y > pit + 0.02);
                if deep[n].abs() < 0.02 { deep[n] = if deep[n] < 0. { -0.02 } else { 0.02 }; }
                if deep[n] < 0. { kind[n] = if y >= tops[c] { SKY } else { HOLLOW }; }
            }
            // What it is of there.
            let up = if over(i).is_some() { clear } else { 0. };
            let mut y = self.firm_top(t, i) + up;
            let pit = hollows[c].iter().rposition(|r| over(i).is_some_and(|pit| r.hi > pit - 0.05)).map(|n| hollows[c][n].k);
            let fill = |of: &mut Vec<StuffId>, lo: f32, hi: f32, stuff: StuffId| for k in (0..nk).filter(|&k| mid(k) >= lo && mid(k) < hi) { of[c * nk + k] = stuff; };
            fill(&mut of, y, f32::INFINITY, self.soil[i].stuff);
            let mut last = self.soil[i].stuff;
            let first = if self.land.beds.contains_key(&i) { Vec::new() } else { self.first(t, i) };
            for (k, b) in self.land.beds.get(&i).unwrap_or(&first).iter().enumerate().rev() {
                let lo = y - b.depth(t, self.area()) - if Some(k) == pit { up } else { 0. };
                if b.gap.high <= 0. { fill(&mut of, lo, y, b.stuff); last = b.stuff; }
                y = lo;
            }
            fill(&mut of, f32::NEG_INFINITY, y, last);
        }
        // Between four columns the open sky over the one sees into the hollow of another.
        let about = |x: usize, z: usize| [z * N + x, z * N + x + 1, (z + 1) * N + x, (z + 1) * N + x + 1];
        let mouth = |x: usize, z: usize| {
            let four = about(x, z);
            // So it is all round what a hand holds up, however near that still is.
            if four.iter().any(|&j| risen[j].is_some()) && four.iter().any(|&j| risen[j].is_none()) { return true; }
            four.iter().any(|&j| hollows[j].iter().any(|r| four.iter().any(|&i| i != j && tops[i] < r.hi - 0.05)))
        };
        let mouths: Vec<bool> = (0..(N - 1) * (N - 1)).map(|q| mouth(q % (N - 1), q / (N - 1))).collect();
        let opens = |x: usize, z: usize| mouths[z * (N - 1) + x];
        let corner = |x: usize, y: usize, z: usize| V::new((x0 + x) as f32 * self.cell - 0.5 * self.cell, mid(y), (z0 + z) as f32 * self.cell - 0.5 * self.cell);
        let mut out = Shell::default();
        for z in 0..SIDE { for x in 0..SIDE {
            if opens(x + 1, z + 1) && x0 + x + 1 < self.w && z0 + z + 1 < self.h { out.mouths.push((z0 + z) * self.w + x0 + x); }
        } }
        // One point in every cube between eight voxels that a side goes through: in a mouth one for both skins.
        let mut points: HashMap<(usize, u8), usize> = HashMap::new();
        let mut skin: Vec<(V, V)> = Vec::new();
        let mut named: HashMap<(usize, StuffId, u8), u32> = HashMap::new();
        let mut faces: Vec<([usize; 4], StuffId, u8, f32, f32)> = Vec::new();
        let mut point = |x: usize, z: usize, k: usize, side: u8, up: bool, skin: &mut Vec<(V, V)>| -> usize {
            let side = if !opens(x, z) { side } else if up { 4 } else { 3 };
            *points.entry((at(x, z, k), side)).or_insert_with(|| {
                let mut sum = (V::ZERO, 0.);
                let four = about(x, z).map(|c| tops[c]);
                let (lo, hi) = four.iter().fold((f32::INFINITY, f32::NEG_INFINITY), |(lo, hi), &h| (lo.min(h), hi.max(h)));
                if side == SKY && hi - lo < 1.2 * VOXEL {
                    // On the plain surface, a hair under it.
                    let c = 0.5 * (corner(x, k, z) + corner(x + 1, k, z + 1));
                    sum = (V::new(c.x, four.iter().sum::<f32>() * 0.25 - 0.015, c.z), 1.);
                } else {
                    let mut edge = |a: [usize; 3], b: [usize; 3]| {
                        let (m, n) = (at(a[0], a[2], a[1]), at(b[0], b[2], b[1]));
                        if (kind[m] == SOLID) == (kind[n] == SOLID) { return; }
                        let air = if kind[m] == SOLID { kind[n] } else { kind[m] };
                        if side < 3 && air != side { return; }
                        if side >= 3 && lifted[if kind[m] == SOLID { m } else { n }] != (side == 4) { return; }
                        let part = deep[m] / (deep[m] - deep[n]);
                        sum.0 += corner(a[0], a[1], a[2]).lerp(corner(b[0], b[1], b[2]), part.clamp(0., 1.));
                        sum.1 += 1.;
                    };
                    for (a, b) in [(0, 0), (1, 0), (0, 1), (1, 1)] {
                        edge([x, k + a, z + b], [x + 1, k + a, z + b]);
                        edge([x + a, k, z + b], [x + a, k + 1, z + b]);
                        edge([x + a, k + b, z], [x + a, k + b, z + 1]);
                    }
                }
                let mut p = if sum.1 > 0. { sum.0 / sum.1 } else { corner(x, k, z) };
                // Earth torn apart is nowhere plane. Its two sides are off by as much in the same places, however far apart.
                if let (Some(rise), false) = (about(x, z).into_iter().find_map(|c| risen[c]), side == SKY && hi - lo < 1.2 * VOXEL) {
                    let own = [(x0 + x) as i32, k0 + k as i32 - if up { rise } else { 0 }, (z0 + z) as i32];
                    let brim = four.iter().any(|&h| h > mid(k) - 0.02 && h < mid(k + 1) + 0.02);
                    p += V::new(lot(TORN, own, 1) - 0.5, if brim { 0. } else { 0.8 * (lot(TORN, own, 2) - 0.5) }, lot(TORN, own, 3) - 0.5) * (0.7 * VOXEL);
                }
                skin.push((p, V::ZERO));
                skin.len() - 1
            })
        };
        // Where two stuffs meet in torn earth the one goes on a bit into the other, now here, now there.
        let stuff = |n: usize| {
            let (c, k) = (n / nk, n % nk);
            let (x, z) = (c % N, c / N);
            let beside = [(x + 1, z), (x.wrapping_sub(1), z), (x, z + 1), (x, z.wrapping_sub(1))];
            let at = |(x, z): (usize, usize)| (x < N && z < N).then_some(z * N + x);
            let Some(rise) = risen[c].or_else(|| beside.iter().filter_map(|&b| at(b)).find_map(|b| risen[b]).map(|_| 0)) else { return of[n] };
            let pick = lot(TORN, [(x0 + x) as i32, k0 + k as i32 - rise, (z0 + z) as i32], 4) * 8.;
            beside.get(pick as usize).and_then(|&b| at(b)).map(|b| b * nk + k).filter(|&m| kind[m] == SOLID && lifted[m] == lifted[n]).map_or(of[n], |m| of[m])
        };
        for z in 1..=SIDE { for x in 1..=SIDE { for k in 1..nk - 1 {
            let a = at(x, z, k);
            // The cubes about each of the three edges that go on from here; against the clock seen from +y, +x and -z they
            // go the other way round, and are turned if this end is the solid one.
            for (axis, b) in [(0, at(x + 1, z, k)), (1, at(x, z, k + 1)), (2, at(x, z + 1, k))] {
                let (one, two) = (kind[a], kind[b]);
                if (one == SOLID) == (two == SOLID) { continue; }
                let (air, solid, void) = if one == SOLID { (two, a, b) } else { (one, b, a) };
                let quads: [(usize, usize, usize); 4] = match axis {
                    0 => [(x, z - 1, k - 1), (x, z, k - 1), (x, z, k), (x, z - 1, k)],
                    1 => [(x - 1, z - 1, k), (x, z - 1, k), (x, z, k), (x - 1, z, k)],
                    _ => [(x - 1, z, k - 1), (x, z, k - 1), (x, z, k), (x - 1, z, k)],
                };
                if air == SKY && !quads.iter().any(|q| opens(q.0, q.1)) { continue; }
                let up = lifted[solid];
                let mut four = quads.map(|(x, z, k)| point(x, z, k, air, up, &mut skin));
                if (one == SOLID) != (axis == 2) { four.reverse(); }
                let y = mid(void % nk);
                let day = if air == SKY { 1. } else { hollows[void / nk].iter().find(|r| y > r.lo - 0.1 && y < r.hi + 0.1).map_or(0., |r| r.day) };
                faces.push((four, stuff(solid), if air == HOLLOW { 1 } else { 0 } + if up { 2 } else { 0 }, day, tops[solid / nk]));
            }
        } } }
        let mut days = vec![(0f32, 0f32); skin.len()];
        let mut over = vec![0f32; skin.len()];
        for (four, _, _, day, top) in &faces {
            let [a, b, c, d] = four.map(|p| skin[p].0);
            let n = (c - a).cross(d - b);
            for &p in four {
                skin[p].1 += n;
                days[p] = (days[p].0 + day, days[p].1 + 1.);
                over[p] += top - skin[p].0.y;
            }
        }
        faces.sort_by_key(|f| f.2 >= 2);
        out.fixed = 2 * faces.iter().take_while(|f| f.2 < 2).count();
        for (four, stuff, part, ..) in faces {
            let four = four.map(|p| *named.entry((p, stuff, part)).or_insert_with(|| {
                out.at.push(skin[p].0);
                out.normal.push(skin[p].1.normalize_or_zero());
                out.look.push([f32::from(stuff), f32::from(part) + DAY * days[p].0 / days[p].1.max(1.)]);
                out.deep.push(over[p] / days[p].1.max(1.));
                out.at.len() as u32 - 1
            }));
            out.tris.push([four[0], four[1], four[2]]);
            out.tris.push([four[0], four[2], four[3]]);
        }
        Some(out)
    }

    /// The surfaces of the water in the hollows of a patch: four points and a level each.
    pub fn caved_water(&self, tile: usize) -> Vec<[V; 4]> {
        const SIDE: usize = crate::bodies::PATCH;
        let cols = (self.w - 1).div_ceil(SIDE);
        let (x0, z0) = (tile % cols * SIDE, tile / cols * SIDE);
        let mut out = Vec::new();
        let caves = &self.land.caves;
        for z in z0..(z0 + SIDE).min(self.h) { for x in x0..(x0 + SIDE).min(self.w) {
            for r in caves.rooms.get(&(z * self.w + x)).into_iter().flatten().filter(|r| r.deep > 0.02) {
                let level = (r.lo + r.deep).min(r.hi - 0.01);
                // Each corner as high as the water stands about it.
                let corner = |cx: usize, cz: usize| {
                    let (mut sum, mut n) = (0., 0.);
                    for (x, z) in [(cx.wrapping_sub(1), cz.wrapping_sub(1)), (cx, cz.wrapping_sub(1)), (cx.wrapping_sub(1), cz), (cx, cz)] {
                        if x >= self.w || z >= self.h { continue; }
                        for o in caves.rooms.get(&(z * self.w + x)).into_iter().flatten().filter(|o| o.deep > 0.02) {
                            let there = (o.lo + o.deep).min(o.hi - 0.01);
                            if (there - level).abs() < 0.6 { sum += there; n += 1.; }
                        }
                    }
                    V::new(cx as f32 * self.cell, if n > 0. { sum / n } else { level }, cz as f32 * self.cell)
                };
                out.push([corner(x, z), corner(x + 1, z), corner(x + 1, z + 1), corner(x, z + 1)]);
            }
        } }
        out
    }

    /// Whether a hollow comes out into the open between this column and the next three.
    pub(crate) fn mouth(&self, i: usize) -> bool {
        const SIDE: usize = crate::bodies::PATCH;
        let tile = i / self.w / SIDE * (self.w - 1).div_ceil(SIDE) + i % self.w / SIDE;
        self.land.shells.get(&tile).is_some_and(|s| s.mouths.contains(&i))
    }

    /// How much daylight there is in the hollows of a column, or beside it.
    pub(crate) fn lit(&self, i: usize) -> f32 {
        self.land.caves.rooms.get(&i).map_or(1., |rooms| rooms.iter().map(|r| r.day).fold(0., f32::max))
    }

    /// From where to where a column is hollow where that is open to a side; twice 0: nowhere.
    pub(crate) fn opening(&self, i: usize) -> (f32, f32) {
        if let Some(n) = self.under_isle(i) { let r = self.land.caves.rooms[&i][n]; return (r.lo, r.hi); }
        self.land.caves.rooms.get(&i).into_iter().flatten().find(|r| r.day > 1. - 1.5 * DIMS).map_or((0., 0.), |r| (r.lo, r.hi))
    }

    /// Which patches have been worked out again since, each with its stamp, and the newest of them all.
    pub fn shells_since(&self, stamp: u64) -> (Vec<usize>, u64) {
        (self.land.stamps.iter().filter(|s| *s.1 > stamp).map(|s| *s.0).collect(), self.land.shelled)
    }

    pub fn shell_of(&self, tile: usize) -> Option<&Shell> { self.land.shells.get(&tile) }
    pub fn cave_flows(&self) -> u32 { self.land.flows }
}

impl World {
    /// What of the ground has lost what bore it comes down.
    pub(crate) fn roofs(&mut self) {
        if self.steps % LOOKS != 0 || self.ground.land.loosened.is_empty() { return; }
        let mut asked = std::mem::take(&mut self.ground.land.loosened);
        if self.ground.land.caves.rooms.is_empty() { return; }
        asked.sort_unstable();
        asked.dedup();
        let loose = self.ground.unborne(&self.table, &asked);
        if !loose.is_empty() { self.fall_in(loose); }
    }

    /// It parts into lumps, each of one stuff, as big as there is much of it, and they fall.
    fn fall_in(&mut self, loose: Vec<Loose>) {
        let g = &self.ground;
        let area = g.area();
        let volume = loose.iter().map(|l| (l.2 - l.1) * area).sum::<f32>();
        let side = (crate::math::cbrt(volume / 48.) / VOXEL).ceil().clamp(2., 6.) * VOXEL;
        let salt = (self.rand() * 16777216.) as u32;
        let seed = |c: [i32; 3]| V::new(c[0] as f32 + 0.2 + 0.6 * lot(salt, c, 1), c[1] as f32 + 0.2 + 0.6 * lot(salt, c, 2), c[2] as f32 + 0.2 + 0.6 * lot(salt, c, 3)) * side;
        let about = |c: [i32; 3]| (0..27).map(move |n| [c[0] + n % 3 - 1, c[1] + n / 3 % 3 - 1, c[2] + n / 9 - 1]);
        let nearest = |p: V| {
            let c = (p / side).floor();
            about([c.x as i32, c.y as i32, c.z as i32]).min_by(|&a, &b| seed(a).distance_squared(p).total_cmp(&seed(b).distance_squared(p))).unwrap()
        };
        let mut columns: Vec<usize> = loose.iter().map(|l| l.0).collect();
        columns.dedup();
        columns.sort_unstable();
        columns.dedup();
        let patch = Arc::new(self.patch(&columns, V::ZERO, V::Y, &HashMap::new()));
        // What each lump is made of, and what grew on it; and what lay loose, on its way by itself.
        let mut lots: BTreeMap<([i32; 3], StuffId), Vec<(usize, Parcel)>> = BTreeMap::new();
        let mut tufts: HashMap<usize, Tuft> = HashMap::new();
        let mut crumbs = Vec::new();
        for (i, lo, hi) in loose {
            let (g, t) = (&mut self.ground, &self.table);
            let [x, _, z] = g.center(i);
            if g.height[i] - hi < 0.01 { tufts.extend(g.uproot(t, i).map(|tuft| (i, tuft))); }
            // Voxel by voxel from the top down, as many at once as go with one lump.
            let mut top = hi;
            while top - lo > 1e-3 {
                let to = |y: f32| nearest(V::new(x, y, z));
                let first = ((top - 1e-3) / VOXEL).floor() * VOXEL;
                let own = to(0.5 * (top + first.max(lo)));
                let mut low = first.max(lo);
                while low - lo > 1e-3 && to(low - 0.5 * VOXEL) == own { low = (low - VOXEL).max(lo); }
                for p in g.carve(t, i, low, top) {
                    if p.0.loose { crumbs.push((i, p)) } else { lots.entry((own, p.0.stuff)).or_default().push((i, p)); }
                }
                top = low;
            }
        }
        for (i, (bed, water, temp, top)) in crumbs {
            let [x, _, z] = self.ground.center(i);
            self.scatter(Spray { at: [x, top, z], stuff: bed.stuff, temp, ..Default::default() }, bed.kg, water, 0.);
        }
        let mut born = Vec::new();
        for ((own, stuff), parcels) in lots {
            let (g, t) = (&self.ground, &self.table);
            let (mut lo, mut hi) = (V::splat(f32::INFINITY), V::splat(f32::NEG_INFINITY));
            let (mut kg, mut water, mut heat) = (0f64, 0f32, 0f64);
            for &(i, (bed, wet, temp, top)) in &parcels {
                let ([x, _, z], half) = (g.center(i), 0.5 * g.cell);
                lo = lo.min(V::new(x - half, top - bed.depth(t, area), z - half));
                hi = hi.max(V::new(x + half, top, z + half));
                (kg, water, heat) = (kg + bed.kg, water + wet, heat + f64::from(temp) * bed.kg);
            }
            let (temp, mid) = ((heat / kg.max(1e-9)) as f32, 0.5 * (lo + hi));
            // It ends half way to each of the others about it, and at the surface.
            let s = seed(own);
            let mut planes: Vec<(V, f32)> = about(own).filter(|&c| c != own).map(|c| {
                let n = (seed(c) - s).normalize();
                (n, n.dot(0.5 * (seed(c) + s) - mid) - 0.02)
            }).collect();
            let crown: Vec<V> = parcels.iter().filter(|p| tufts.contains_key(&p.0) || (patch_top(&patch, g, p.0) - p.1 .3).abs() < 0.02).map(|p| { let c = g.center(p.0); V::new(c[0], p.1 .3, c[2]) }).collect();
            let top = brow(&crown);
            if let Some((n, d)) = top { planes.push((n, d - n.dot(mid))); }
            let shape = if kg < CRUMB { None } else { Hull::of(&Shape::Box { half: ((hi - lo) * 0.5 - V::splat(0.01)).into() }).behind(&planes).filter(|h| h.0.volume > 0.02) };
            let Some((hull, off)) = shape else {
                self.scatter(Spray { at: mid.into(), stuff, temp, ..Default::default() }, kg, water, 0.);
                for (i, _) in &parcels { if let Some(tuft) = tufts.remove(i) { self.ground.tear(&self.table, *i, tuft); } }
                continue;
            };
            let mut grows = Vec::new();
            for (i, _) in &parcels { grows.extend(tufts.remove(i)); }
            let sod = Sod { patch: patch.clone(), own: Vec::new(), home: (mid + off).into(), top: Some(top.map_or(([0., 1., 0.], 1e6), |(n, d)| (n.into(), d))) };
            born.push(self.earth_lump(stuff, hull, mid + off, (kg, water, temp), sod, grows));
        }
        for (i, tuft) in tufts { self.ground.tear(&self.table, i, tuft); }
        self.sync_ground();
        for (n, id) in born.into_iter().enumerate() {
            self.embody(id);
            let spin = V::new(self.rand() - 0.5, 0.3 * (self.rand() - 0.5), self.rand() - 0.5) * 0.8;
            let th = self.thing(id).unwrap();
            let (body, at, kg, stuff) = (th.body.unwrap(), th.pos, th.mass(), th.place.stuff);
            self.bodies.set_spin(body, spin.into());
            self.bodies.hew(body, V::Y, self.bodies.after(24));
            if n < 12 { self.events.push(Event { what: What::Shatter, at, size: kg / BUCKET * 0.2, stuff }); }
        }
    }

    /// A lump of ground on its own.
    pub(crate) fn earth_lump(&mut self, stuff: StuffId, hull: Hull, at: V, (kg, water, temp): (f64, f32, f32), sod: Sod, grows: Vec<Tuft>) -> ThingId {
        let grid = crate::cells::Cells::clod(&hull, kg);
        let pos = at.into();
        let spec = Spec { cast: Default::default(), stuff, shape: Shape::Hull(hull.into()), pos, rot: [0., 0., 0., 1.], held: false, vessel: 0., water: 0., assembly: 0 };
        let id = self.things.add(&self.table, &spec, temp);
        let th = self.things.get_mut(id).unwrap();
        (th.place.mass, th.place.full, th.place.water) = (kg as f32, kg as f32, water);
        th.piece = true;
        th.cells = Some(Box::new(grid));
        th.sod = Some(Arc::new(sod));
        if !grows.is_empty() {
            th.turf = Some(Box::new(Turf { tufts: grows, home: pos }));
            self.turfs += 1;
        }
        self.things.born.push((id, id));
        id
    }

    /// A hand takes a ball of ground out, with a floor to walk on. What comes out it holds. Returns the cubic metres.
    pub fn bore(&mut self, at: [f32; 3], radius: f32) -> f32 {
        let (g, t) = (&mut self.ground, &self.table);
        let bite = g.at(at[0], at[2]).map_or(1., |i| crate::math::cbrt(g.yielding(t, i)));
        let (r, mut much) = ((radius * bite).clamp(0.4, 6.), 0.);
        g.land.lined.extend(g.about([at[0], at[2]], r + 1.).into_iter().filter(|c| g.height[c.0] > at[1] - r).map(|c| c.0));
        for (i, far) in g.about([at[0], at[2]], r) {
            let high = (r * r - far * far).max(0.).sqrt();
            let (lo, hi) = (at[1] - high.min(0.7 * r), at[1] + high);
            if high < 0.3 * g.cell || lo > g.height[i] { continue; }
            if g.height[i] - hi < VOXEL { if let Some(tuft) = g.uproot(t, i) { g.tear(t, i, tuft); } }
            for (bed, water, temp, _) in g.carve(t, i, lo, hi) {
                much += bed.depth(t, g.area()) * g.area();
                let h = self.hand.entry(bed.stuff).or_default();
                (h.kg, h.water, h.heat) = (h.kg + bed.kg, h.water + water, h.heat + f64::from(temp) * bed.kg);
            }
        }
        much
    }

    /// What bursts under ground drives a ball of it out, as large as its work is enough for. The most of that is pressed
    /// into the floor, so that a hollow is left and what is over it comes down; the rest flies about in there.
    pub(crate) fn burst_open(&mut self, at: V, work: f32) {
        let (g, t) = (&mut self.ground, &self.table);
        let Some(i) = g.at(at.x, at.z) else { return };
        let under = g.floor_at(t, i, at.y).min(at.y) - 0.1;
        let s = t.get(g.read_voxel(t, [at.x, under, at.z]));
        let holds = (crate::terrain::own(s, g.soil[i].wet(t)).max(g.iced(t, i)) * PRESS).max(1e4);
        let r = crate::math::cbrt(work / holds / (4. / 3. * std::f32::consts::PI)).min(6.);
        if r < 0.5 * VOXEL { return; }
        let mut out = Vec::new();
        for (i, far) in g.about([at.x, at.z], r) {
            let high = (r * r - far * far).max(0.).sqrt();
            if at.y - high > g.height[i] { continue; }
            if g.height[i] - at.y - high < VOXEL { if let Some(tuft) = g.uproot(t, i) { g.tear(t, i, tuft); } }
            for (mut bed, water, temp, top) in g.carve(t, i, at.y - high, at.y + high) {
                if let Some(&r) = g.land.caves.room(i, at.y) {
                    let held = (1. - FLIES) * water;
                    g.below += f64::from(held);
                    g.fill(t, i, r.k, Bed { kg: bed.kg * f64::from(1. - FLIES), packed: TAMPED, loose: false, ..bed }, Gap { temp, ..Gap::default() });
                    bed.kg *= f64::from(FLIES);
                    out.push((i, (bed, water - held, temp, top)));
                } else {
                    out.push((i, (bed, water, temp, top)));
                }
            }
        }
        for (i, (bed, water, temp, top)) in out {
            let [x, _, z] = self.ground.center(i);
            let p = V::new(x, top - 0.5 * VOXEL, z);
            self.scatter(Spray { at: p.lerp(at, 0.2).into(), vel: [0., 2., 0.], stuff: bed.stuff, temp, ..Default::default() }, bed.kg, water, 2.);
        }
    }

    /// What a hand holds that it has dug: what there is most of, and the cubic metres of all of it.
    pub fn in_hand(&self) -> (StuffId, f32) {
        let much = |(&stuff, h): (&StuffId, &Handful)| (h.kg as f32 / self.table.get(stuff).density, stuff);
        let most = self.hand.iter().map(much).max_by(|a, b| a.0.total_cmp(&b.0)).map_or(NONE, |m| m.1);
        (most, self.hand.iter().map(|h| much(h).0).sum())
    }

    /// It lets go of so many cubic metres over a place, of what it has most of: as a lump, or as crumbs if the stuff does
    /// not hold together. Returns the cubic metres.
    pub fn unload(&mut self, at: [f32; 3], much: f32) -> f32 {
        let (stuff, _) = self.in_hand();
        let Some(h) = self.hand.get_mut(&stuff) else { return 0. };
        let (dense, span) = (self.table.get(stuff).density, self.table.get(stuff).span);
        let share = (f64::from(much * dense) / h.kg).min(1.);
        let share = if h.kg * (1. - share) < CRUMB { 1. } else { share };
        let (kg, water, temp) = (h.kg * share, h.water * share as f32, (h.heat / h.kg) as f32);
        (h.kg, h.water, h.heat) = (h.kg - kg, h.water - water, h.heat * (1. - share));
        if share >= 1. { self.hand.remove(&stuff); }
        let volume = kg as f32 / dense;
        let hull = if span < 2 || kg < CRUMB { None } else { self.chunk(volume) };
        match hull {
            Some(hull) => {
                let patch = Arc::new(self.patch(&[self.ground.at(at[0], at[2]).unwrap_or(0)], V::ZERO, V::Y, &HashMap::new()));
                let sod = Sod { patch, own: Vec::new(), home: at, top: Some(([0., 1., 0.], 1e6)) };
                let id = self.earth_lump(stuff, hull, at.into(), (kg, water, temp), sod, Vec::new());
                self.embody(id);
            }
            None => self.scatter(Spray { at, stuff, temp, ..Default::default() }, kg, water, 0.),
        }
        volume
    }

    /// A rough block of so many cubic metres.
    fn chunk(&mut self, volume: f32) -> Option<Hull> {
        let side = crate::math::cbrt(volume) * 0.5;
        let half = V::new(1.05 + 0.2 * self.rand(), 0.9 + 0.2 * self.rand(), 1.05 + 0.2 * self.rand()) * side;
        let mut planes = Vec::new();
        for n in 0..14 {
            let c = V::new(if n & 1 > 0 { 1. } else { -1. }, if n & 2 > 0 { 1. } else { -1. }, if n & 4 > 0 { 1. } else { -1. });
            let n = (c + V::new(self.rand() - 0.5, self.rand() - 0.5, self.rand() - 0.5) * 1.3).normalize();
            planes.push((n, n.abs().dot(half) * (0.66 + 0.16 * self.rand())));
        }
        Hull::of(&Shape::Box { half: half.into() }).behind(&planes).map(|h| h.0)
    }
}

/// How high the ground stood at a column when a patch was made.
fn patch_top(patch: &crate::shear::Patch, g: &Ground, i: usize) -> f32 {
    let (x, z) = ((i % g.w) as i32 - patch.corner[0], (i / g.w) as i32 - patch.corner[1]);
    patch.high[z as usize * patch.n[0] + x as usize]
}

/// The plane that lies best on some places of a surface, as the way it looks and how far along that it lies.
fn brow(at: &[V]) -> Option<(V, f32)> {
    if at.is_empty() { return None; }
    let c = at.iter().copied().sum::<V>() / at.len() as f32;
    let ease = 0.03 * at.len() as f32;
    let (mut xx, mut xz, mut zz, mut xy, mut zy) = (ease, 0., ease, 0., 0.);
    for &p in at {
        let d = p - c;
        (xx, xz, zz, xy, zy) = (xx + d.x * d.x, xz + d.x * d.z, zz + d.z * d.z, xy + d.x * d.y, zy + d.z * d.y);
    }
    let lean = (V::new(zz * xy - xz * zy, 0., xx * zy - xz * xy) / (xx * zz - xz * xz)).clamp_length_max(1.);
    let n = (V::Y - lean).normalize();
    Some((n, n.dot(c)))
}
