//! A piece of land a hand holds up. It stays what it is, columns of ground: under them a hollow opens, and as that grows
//! they go up with all that stands and lies on them. Let go, it falls back into its bed as one.
use crate::bodies::STEP;
use crate::ground::Ground;
use crate::hollows::{Gap, VOXEL};
use crate::stuff::{Table, NONE};
use crate::terrain::Bed;
use crate::things::ThingId;
use crate::vast::noise;
use crate::{Event, What, World};
use rapier3d::math::Vector as V;
use std::collections::{BTreeMap, BTreeSet, HashSet};

/// Metres two parts of a column stand apart at first.
const CRACK: f32 = 0.01;
/// Metres per second it goes up or down at the most as long as a hand has it, and how quickly it gets there.
const RISES: f32 = 4.5;
const EASES: f32 = 5.;
const G: f32 = 9.81;
/// Metres over it: what is loose and no higher rides along.
const OVER: f32 = 6.;
/// The part of its speed what stands on it feels when it comes down: the ground under it gives.
const FELT: f32 = 0.55;
/// And no more than so many metres a second of it: a house goes down storey by storey, not at one go. What lies there loose
/// hops, no faster than that.
const FALLS: f32 = 14.;
const CRUSHES: f32 = 3.;
/// The most of its joins that part as it does.
const PARTS: f32 = 0.7;
const HOPS: f32 = 3.;
/// Metres past the rim what stands there may reach and still come whole, or within it and still stay whole.
const REACH: f32 = 4.;
/// Steps between two crumbs that come off it as it goes.
const CRUMBS: u64 = 5;

#[derive(Clone, serde::Serialize, serde::Deserialize)]
pub(crate) struct Isle {
    at: V,
    radius: f32,
    columns: Vec<usize>,
    /// Metres it is over its bed, how fast that grows, and where it is meant to hang.
    up: f32,
    speed: f32,
    goal: f32,
    held: bool,
    /// What stands on it, joined to the ground or to what is.
    riders: Vec<ThingId>,
    /// The patches of the surface it is in.
    tiles: BTreeSet<usize>,
}

/// It hangs so that the earth along its sides is where it was worked out to be: whole voxels up.
fn hangs(high: f32) -> f32 { (high.clamp(0., 40.) / VOXEL).round() * VOXEL }

impl Isle {
    /// It was put away, and is back: what stands on it goes by other numbers now, and no hand holds it any more.
    pub(crate) fn again(self, to: impl Fn(ThingId) -> Option<ThingId>) -> Isle {
        let mut riders: Vec<ThingId> = self.riders.iter().filter_map(|&id| to(id)).collect();
        riders.sort_unstable();
        Isle { riders, held: false, ..self }
    }
}

impl Ground {
    /// A column parts at a height, with hardly anything between the two. Returns how high the lower part stands.
    fn part(&mut self, t: &Table, i: usize, y: f32) -> Option<f32> {
        self.found(t, i, self.height[i] - y);
        if let Some(r) = self.land.caves.rooms.get(&i).into_iter().flatten().find(|r| r.lo <= y + 0.3 && r.hi > y) { return Some(r.lo); }
        let (area, mild, mut top) = (self.area(), self.mild, self.firm_top(t, i));
        let beds = self.column(t, i);
        for k in (0..beds.len()).rev() {
            let low = top - beds[k].depth(t, area);
            if low < y {
                let (b, share) = (beds[k], f64::from(((y - low) / (top - low)).clamp(0., 1.)));
                beds[k].kg = b.kg * share;
                beds.insert(k + 1, Bed { stuff: NONE, kg: 0., packed: 0., loose: false, gap: Gap { high: CRACK, water: 0., temp: mild } });
                beds.insert(k + 2, Bed { kg: b.kg * (1. - share), ..b });
                self.height[i] += CRACK;
                self.note(t, i);
                return Some(y);
            }
            top = low;
        }
        None
    }

    /// Which hollow of a column a held up piece hangs over.
    pub(crate) fn under_isle(&self, i: usize) -> Option<usize> {
        let pit = *self.land.hung.get(&i)?;
        self.land.caves.rooms.get(&i)?.iter().rposition(|r| r.hi > pit - 0.05)
    }

    /// All of a column over that goes up by so much.
    fn hoist(&mut self, i: usize, dy: f32) {
        let Some(n) = self.under_isle(i) else { return };
        let rooms = self.land.caves.rooms.get_mut(&i).unwrap();
        for r in &mut rooms[..n] { (r.lo, r.hi) = (r.lo + dy, r.hi + dy); }
        rooms[n].hi += dy;
        let k = rooms[n].k;
        self.land.beds.get_mut(&i).unwrap()[k].gap.high += dy;
        self.height[i] += dy;
        if let Some(was) = self.land.was.get_mut(&i) { *was += dy; }
        self.stir(i);
    }

    /// It is back on what is under it.
    fn rejoin(&mut self, t: &Table, i: usize) {
        if let Some(n) = self.under_isle(i) {
            let r = self.land.caves.rooms[&i][n];
            let beds = self.land.beds.get_mut(&i).unwrap();
            if r.hi - r.lo < 0.05 {
                let gap = beds.remove(r.k).gap;
                if r.k > 0 && r.k < beds.len() && beds[r.k].stuff == beds[r.k - 1].stuff && beds[r.k].packed == beds[r.k - 1].packed && beds[r.k].loose == beds[r.k - 1].loose && beds[r.k - 1].gap.high <= 0. {
                    let b = beds.remove(r.k);
                    beds[r.k - 1].kg += b.kg;
                }
                self.below += f64::from(gap.water);
                self.height[i] -= gap.high;
            }
        }
        self.land.hung.remove(&i);
        self.note(t, i);
    }
}

impl World {
    /// The land about a place, in a circle of that radius, comes up as one, to hang so many metres over its bed. False if
    /// a hand holds some already, or there is none.
    pub fn raise(&mut self, at: [f32; 3], radius: f32, high: f32) -> bool {
        if self.isle.is_some() { return false; }
        let r = radius.clamp(2., 20.);
        let salt = (self.rand() * 16777216.) as u32;
        let (cells, goes, torn) = self.rim(at, r, salt);
        let (g, t) = (&mut self.ground, &self.table);
        let edge: Vec<f32> = cells.iter().filter(|c| *c.1 > 0.85).map(|c| g.height[*c.0]).collect();
        if edge.is_empty() { return false; }
        let level = edge.iter().sum::<f32>() / edge.len() as f32;
        // How thick it is where it was torn off, and how much thicker in the middle.
        let (lip, more) = ((0.2 * r).clamp(1., 2.5), (0.2 * r).clamp(1., 4.));
        let mut columns = Vec::new();
        for (i, q) in cells {
            // Torn ground hangs down in clods, large and small.
            let [x, _, z] = g.center(i);
            let (big, small) = (noise(salt, x / 2.3, z / 2.3), noise(salt ^ 77, x / 0.9, z / 0.9));
            let bottom = level - lip - more * (1. - q * q * q) * (1. + 0.4 * big) - 0.4 * small;
            if let Some(pit) = g.part(t, i, bottom.min(g.height[i] - 0.8 * lip - 0.3 * small)) {
                g.land.hung.insert(i, pit);
                columns.push(i);
            }
        }
        let on = |w: &World, id: ThingId| w.thing(id).is_some_and(|th| w.ground.at(th.pos[0], th.pos[2]).is_some_and(|i| w.ground.land.hung.contains_key(&i)));
        let mut riders = goes;
        // What was too large to go or stay whole parts where the ground does.
        for id in torn {
            let here = on(self, id);
            for k in self.holds.of(id).to_vec() {
                let h = self.holds.list[k];
                if h.broken || h.a != id || h.b.is_none_or(|b| on(self, b) == here) { continue; }
                self.holds.sever(k, 1.);
                self.events.push(Event { what: What::Snap, at: h.at, size: 1., stuff: self.thing(id).map_or(NONE, |th| th.place.stuff) });
            }
            if here { riders.push(id); }
        }
        // A foot that stands beside it all the same lets go of the ground there.
        for &id in &riders { if let (false, Some(k)) = (on(self, id), self.holds.foot(id)) { self.holds.undo(k); } }
        riders.sort_unstable();
        const SIDE: usize = crate::bodies::PATCH;
        let g = &self.ground;
        let cols = (g.w - 1).div_ceil(SIDE);
        let tiles = columns.iter().flat_map(|&i| {
            let (x, z) = (i % g.w, i / g.w);
            [(x.saturating_sub(1), z.saturating_sub(1)), (x, z.saturating_sub(1)), (x.saturating_sub(1), z), (x, z)].map(|(x, z)| z.min(g.h - 2) / SIDE * cols + x.min(g.w - 2) / SIDE)
        }).collect();
        let isle = Isle { at: V::new(at[0], level, at[2]), radius: r, columns, up: CRACK, speed: 0., goal: hangs(high), held: true, riders, tiles };
        self.rim_dust(&isle, 1.);
        self.isle = Some(isle);
        true
    }

    /// The columns of a circle, each with how far out it is, 1 on the rim; what stands there and comes along whole; and
    /// what parts at the rim. That is ragged, as torn ground is, and goes round what stands: most of whose feet are in the
    /// circle brings the ground under all of them, and what has fewer there keeps it. What reaches too far parts.
    fn rim(&self, at: [f32; 3], r: f32, salt: u32) -> (BTreeMap<usize, f32>, Vec<ThingId>, Vec<ThingId>) {
        let g = &self.ground;
        let off = |i: usize| { let c = g.center(i); V::new(c[0] - at[0], 0., c[2] - at[2]).length() };
        let mut cells: BTreeMap<usize, f32> = g.about([at[0], at[2]], r + 1.).into_iter().filter_map(|(i, far)| {
            let [x, _, z] = g.center(i);
            let q = far / (r + 0.06 * r * noise(salt ^ 5, x / 3.1, z / 3.1) + 0.35 * noise(salt ^ 9, x / 1.2, z / 1.2));
            (q < 1.).then_some((i, q))
        }).collect();
        // All that is joined, with the ground its feet stand on.
        let mut seen: HashSet<ThingId> = HashSet::new();
        let mut lots = Vec::new();
        for first in self.holds.feet() {
            if seen.contains(&first) || self.thing(first).is_none_or(|th| { let e = th.extent(); (th.pos[0] - at[0]).hypot(th.pos[2] - at[2]) > r + 1.5 + e[0].max(e[2]) }) { continue; }
            seen.insert(first);
            let (mut lot, mut next) = (vec![first], 0);
            while let Some(&id) = lot.get(next) {
                next += 1;
                for o in self.holds.joined(id) { if seen.insert(o) { lot.push(o); } }
            }
            let under: BTreeSet<usize> = lot.iter().filter(|&&id| self.holds.foot(id).is_some()).flat_map(|&id| self.stands_over(id)).collect();
            lots.push((lot, under));
        }
        let (mut goes, mut torn, mut adds) = (Vec::new(), Vec::new(), Vec::new());
        for (lot, under) in lots {
            let (within, beside): (Vec<usize>, Vec<usize>) = under.iter().partition(|i| cells.contains_key(i));
            if within.is_empty() { continue; }
            let most = within.len() >= beside.len();
            // Everything between its feet, and a step round them.
            let mine = if most { &within } else { &beside };
            let mid = mine.iter().map(|&i| V::from(g.center(i))).sum::<V>() / mine.len() as f32;
            let spans = || under.iter().flat_map(|&i| {
                let c = V::from(g.center(i));
                let n = (V::new(mid.x - c.x, 0., mid.z - c.z).length() / g.cell).ceil().max(1.);
                (0..=n as usize).map(move |k| c.lerp(mid, k as f32 / n))
            }).flat_map(|p| (0..9).filter_map(move |k| g.at(p.x + (k % 3 - 1) as f32 * g.cell, p.z + (k / 3 - 1) as f32 * g.cell)));
            if most && beside.iter().all(|&i| off(i) < r + REACH) {
                adds.extend(spans());
                goes.extend(lot);
            } else if !most && within.iter().all(|&i| off(i) > (r - REACH).max(0.45 * r)) {
                for i in spans() { cells.remove(&i); }
            } else {
                torn.extend(lot);
            }
        }
        for i in adds { cells.entry(i).or_insert(1.); }
        // What is left of it that hangs together.
        let Some(heart) = cells.keys().copied().min_by(|&a, &b| off(a).total_cmp(&off(b))) else { return Default::default() };
        let (mut whole, mut next) = (BTreeSet::from([heart]), vec![heart]);
        while let Some(i) = next.pop() {
            for j in [i.wrapping_sub(1), i + 1, i.wrapping_sub(g.w), i + g.w] {
                if cells.contains_key(&j) && (i % g.w).abs_diff(j % g.w) < 2 && whole.insert(j) { next.push(j); }
            }
        }
        cells.retain(|i, _| whole.contains(i));
        (cells, goes, torn)
    }

    /// The columns a thing covers.
    fn stands_over(&self, id: ThingId) -> Vec<usize> {
        let (Some(th), g) = (self.thing(id), &self.ground) else { return Vec::new() };
        let (half, n) = (th.shape.half(), th.extent().map(|e| (e / g.cell).ceil() as i32));
        (-n[2]..=n[2]).flat_map(|z| (-n[0]..=n[0]).map(move |x| (x, z))).filter_map(|(x, z)| {
            let i = g.at(th.pos[0] + x as f32 * g.cell, th.pos[2] + z as f32 * g.cell)?;
            let c = g.center(i);
            let p = th.to_local([c[0], th.pos[1], c[2]]);
            (0..3).all(|k| p[k].abs() <= half[k] + 0.5 * g.cell).then_some(i)
        }).collect()
    }

    /// It is to hang so high from now on.
    pub fn raise_to(&mut self, high: f32) {
        if let Some(isle) = &mut self.isle { isle.goal = hangs(high); }
    }

    /// The hand lets go of it, and sends it down so many metres a second.
    pub fn drop_isle(&mut self, hard: f32) {
        if let Some(isle) = self.isle.as_mut().filter(|isle| isle.held) { (isle.held, isle.speed) = (false, isle.speed - hard.clamp(0., 60.)); }
    }

    /// The piece of land a hand holds: the middle of its bed, its radius, how far it is over that, where it is meant to
    /// hang, and how far from where it is its underside was worked out.
    pub fn isle(&self) -> Option<([f32; 3], f32, f32, f32, f32)> {
        let isle = self.isle.as_ref()?;
        Some((isle.at.into(), isle.radius, isle.up, isle.goal, self.ground.land.lift.map_or(0., |(far, up)| up - far)))
    }

    /// Metres from a place to the ground a hand holds up, seen from above: 0 over it, without end if it holds none.
    pub fn isle_rim(&self, x: f32, z: f32) -> f32 {
        let (Some(isle), g) = (&self.isle, &self.ground) else { return f32::INFINITY };
        isle.columns.iter().map(|&i| {
            let [a, _, b] = g.center(i);
            ((a - x).abs() - 0.5 * g.cell).max(0.).hypot(((b - z).abs() - 0.5 * g.cell).max(0.))
        }).fold(f32::INFINITY, f32::min)
    }

    /// What to add to the height of what is held up for a picture that knows no less than the 64th part of a metre: it is
    /// off by the same everywhere, or the ground would quiver as it goes up.
    pub(crate) fn isle_shown(&self) -> f32 { self.isle.as_ref().map_or(0., |isle| (isle.up * 64.).round() / 64. - isle.up) }

    /// Whether that is on its way up or down: where it is changes at every step.
    pub fn isle_goes_on(&self) -> bool { self.ground.land.lift.is_some() }

    /// What of a patch hangs in the air as it moves is worked out once, well clear of its bed.
    fn isle_goes(&mut self, isle: &Isle, moves: bool) {
        if self.ground.land.lift.is_some() == moves { return; }
        let g = &self.ground;
        let over = isle.columns.iter().flat_map(|&i| g.beside(i).into_iter().flatten().chain([i]).filter_map(move |j| {
            let pit = *g.land.hung.get(&i)?;
            Some(if g.land.hung.contains_key(&j) { 0. } else { g.height[j] - pit })
        })).fold(0., f32::max);
        self.ground.land.lift = moves.then(|| (((over + 2.) / VOXEL).ceil() * VOXEL, isle.up));
        self.ground.land.changed.extend(&isle.columns);
        self.sync_ground();
    }

    pub(crate) fn run_isle(&mut self) {
        let Some(mut isle) = self.isle.take() else { return };
        // The least there is under it.
        let room = isle.columns.iter().filter_map(|&i| { let n = self.ground.under_isle(i)?; let r = &self.ground.land.caves.rooms[&i][n]; Some(r.hi - r.lo) }).fold(f32::INFINITY, f32::min);
        if !room.is_finite() {
            for &i in &isle.columns { self.ground.rejoin(&self.table, i); }
            self.ground.land.lift = None;
            return;
        }
        let mut near = None;
        if isle.held {
            let to = isle.goal - isle.up;
            let want = (2. * 0.5 * EASES * to.abs()).sqrt().min(RISES) * to.signum();
            isle.speed += (want - isle.speed).clamp(-EASES * STEP, EASES * STEP);
            if to.abs() < 0.02 && isle.speed.abs() < 0.3 { (isle.speed, near) = (0., Some(to)); }
        } else {
            isle.speed -= G * STEP;
        }
        let mut dy = near.unwrap_or(isle.speed * STEP);
        let lands = dy < 0. && -dy >= room;
        if lands { dy = -room; }
        if dy == 0. {
            self.isle_goes(&isle, false);
            self.isle = Some(isle);
            return;
        }
        self.isle_goes(&isle, true);
        self.bring(&isle, dy);
        self.crumbles(&isle);
        isle.up += dy;
        if let Some(lift) = &mut self.ground.land.lift { lift.1 = isle.up; }
        if !lands || isle.held {
            if lands { isle.speed = 0.; }
            self.isle = Some(isle);
            return;
        }
        self.comes_down(isle);
    }

    /// Earth keeps coming off it underneath as long as it goes.
    fn crumbles(&mut self, isle: &Isle) {
        if self.steps % CRUMBS != 0 || isle.up < 0.3 { return; }
        let i = isle.columns[((self.rand() * isle.columns.len() as f32) as usize).min(isle.columns.len() - 1)];
        let Some(n) = self.ground.under_isle(i) else { return };
        let ([x, _, z], r) = (self.ground.center(i), self.ground.land.caves.rooms[&i][n]);
        self.events.push(Event { what: What::Shatter, at: [x, r.hi, z], size: 0.15, stuff: self.ground.soil[i].stuff });
    }

    fn aboard(&self, isle: &Isle) -> Vec<ThingId> {
        let g = &self.ground;
        let along = |th: &crate::things::Thing| {
            let v = V::from(th.vel);
            th.free && v.length_squared() < 2.25 && g.at(th.pos[0], th.pos[2]).is_some_and(|i| {
                g.under_isle(i).is_some_and(|n| th.pos[1] > g.land.caves.rooms[&i][n].hi - 0.2) && th.base() < g.height[i] + OVER
            })
        };
        let stands = isle.riders.iter().copied().filter(|&id| self.things.get(id).is_some_and(|th| !th.free));
        stands.chain(self.things.moving().filter(|th| along(th)).map(|th| th.id)).collect()
    }

    /// Everything on it goes the same way with it.
    fn bring(&mut self, isle: &Isle, dy: f32) {
        let riders = self.aboard(isle);
        for &i in &isle.columns { self.ground.hoist(i, dy); }
        for id in riders {
            let Some(th) = self.things.get_mut(id) else { continue };
            th.pos[1] += dy;
            th.moved = true;
            if let Some(b) = th.body { self.bodies.lower(b, -dy); }
            self.nearby.moved(id);
            self.holds.lower(id, -dy);
        }
        self.bodies.lift_floor(&self.ground, &isle.tiles);
        self.shaded = false;
    }

    /// It strikes its bed: all that stands on it is jolted from below, and dust comes out all round it.
    fn comes_down(&mut self, isle: Isle) {
        let v = -isle.speed;
        let riders = self.aboard(&isle);
        for &i in &isle.columns { self.ground.rejoin(&self.table, i); }
        let land = &mut self.ground.land;
        land.lift = None;
        land.changed.extend(&isle.columns);
        land.loosened.extend(&isle.columns);
        self.sync_ground();
        if v < 1.5 { return; }
        self.rim_dust(&isle, v);
        // All that stands on it goes on down as it was going. A frame stops that only as long as it is not too fast: else it
        // comes down on its own feet.
        let down = (FELT * v).min(FALLS);
        let (loose, stands): (Vec<ThingId>, Vec<ThingId>) = riders.into_iter().partition(|&id| self.things.get(id).is_some_and(|th| th.free));
        if down > CRUSHES {
            // The faster it is the fewer of its joins are left, and what still hangs together goes on by itself.
            let parts = ((down - CRUSHES) / (FALLS - CRUSHES)).sqrt() * PARTS;
            let mut joins: Vec<usize> = stands.iter().flat_map(|&id| self.holds.of(id).to_vec()).collect();
            joins.sort_unstable();
            joins.dedup();
            for k in joins {
                if self.rand() < parts || self.holds.list[k].b.is_none() { self.holds.undo(k); }
            }
            self.release(&stands);
            for &id in &stands {
                let own = 0.7 + 0.3 * self.rand();
                let Some(b) = self.things.get(id).and_then(|th| th.body) else { continue };
                self.bodies.launch(b, V::NEG_Y * (own * down));
            }
        } else {
            for &id in &stands {
                let Some((at, kg)) = self.things.get(id).map(|th| (V::from(th.pos), th.mass())) else { continue };
                self.passes(id, at, V::NEG_Y * (kg * down));
            }
        }
        for id in loose {
            let own = 0.15 + 0.2 * self.rand();
            if let Some(b) = self.things.get(id).and_then(|th| th.body) { self.bodies.launch(b, V::Y * (own * v).min(HOPS)); }
        }
    }

    fn rim_dust(&mut self, isle: &Isle, v: f32) {
        let n = (isle.radius * 1.6) as usize + 6;
        for k in 0..n {
            let (sin, cos) = crate::math::sin_cos((k as f32 + self.rand()) / n as f32 * std::f32::consts::TAU);
            let (x, z) = (isle.at.x + cos * isle.radius, isle.at.z + sin * isle.radius);
            let Some(i) = self.ground.at(x, z) else { continue };
            let at = [x, self.ground.height[i] + 0.2, z];
            self.events.push(Event { what: What::Shatter, at, size: 0.6 + 0.5 * v, stuff: self.ground.soil[i].stuff });
        }
        self.events.push(Event { what: What::Thud, at: isle.at.into(), size: 40. * v, stuff: self.ground.at(isle.at.x, isle.at.z).map_or(NONE, |i| self.ground.soil[i].stuff) });
    }
}
