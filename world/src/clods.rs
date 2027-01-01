//! What earth comes up as when a field tears it out of the ground. What stands by itself holds a shape: it breaks into
//! clods, no two alike, as wide as it holds together with against the pull, wider where roots go through it, each
//! narrower below than above and deepest under its middle. What does not, sand and mud, has no shape to keep: it comes
//! up as crumbs, and so does what is left between the clods.
use crate::cells::Cells;
use crate::hull::Hull;
use crate::shear::{Look, Patch, Sod};
use crate::stuff::{Stuff, StuffId};
use crate::terrain::{own, Bed};
use crate::things::{Shape, Spec, ThingId};
use crate::turf::Turf;
use crate::{Event, What, World, BUCKET};
use rapier3d::math::Vector as V;
use std::collections::HashMap;
use std::f32::consts::{FRAC_PI_4, PI, TAU};
use std::sync::Arc;

const G: f32 = 9.81;
/// Metres a stuff has to stand by itself to hold any shape.
const SHAPELY: f32 = 0.2;
/// Metres across the clods are of what stands one metre high, pulled as hard as it weighs; and the least they ever are:
/// pulled harder still it is no dust.
const WIDE: f32 = 2.;
const NARROW: f32 = 0.9;
/// How deep the ground comes up for as wide as its clods are.
pub(crate) const DEEP: f32 = 0.6;
/// Cubic metres. What is smaller is crumbs.
const LEAST: f32 = 0.1;
/// Cubic metres of the lumps a clod parts into as it comes down, at the least.
const LUMP: f32 = 0.03;
/// Clods that come up side by side in one step, and clods on their way. With more columns to share out than there is
/// room for they are wider. So many more lie about as they fell.
const LOT: usize = 64;
const ALOFT: usize = 240;
pub(crate) const LAIN: usize = 240;
/// Metres between two of them as they part, and the shortest side of one.
const GAP: f32 = 0.03;
const SHORT: f32 = 0.15;
/// Columns with more than so many of them in one lot are shared out less finely.
const MANY: usize = 600;
/// Steps of motion in which a clod gets clear of its hole.
const CLEAR: u64 = 30;

/// Whether what is turned up of it, dry, lies in clods. Sand does not.
pub fn cloddy(s: &Stuff) -> bool {
    own(s, 0.) >= SHAPELY * s.density * G
}

/// How wide the clods are that a stuff comes up in that holds to itself with so many pascals, with roots through it that
/// hold so many more, pulled so hard. None: it holds no shape.
pub(crate) fn across(s: &Stuff, holds: f32, roots: f32, pull: f32) -> Option<f32> {
    let stands = |more: f32| (holds + more) / (s.density * G);
    (stands(0.) >= SHAPELY).then(|| (WIDE * stands(roots).sqrt() * crate::math::cbrt(G / pull.max(0.1))).max(NARROW))
}

/// A column that came up: how much of what, how high its top lies, and how wide its clods are.
#[derive(Clone, Copy)]
pub(crate) struct Torn {
    pub i: usize,
    pub bed: Bed,
    pub top: f32,
    pub wide: f32,
}

/// Where a clod begins, on the level, and how wide it would be, from its middle.
type Seed = (V, f32);

/// How much nearer to one seed than to another a place is, counting how wide they are.
fn off(p: V, (at, r): Seed) -> f32 {
    p.distance_squared(at) - r * r
}

/// A convex outline on the level: each corner, and the way out over the side from there to the next.
type Rim = Vec<(V, V)>;

fn square(far: f32) -> Rim {
    [(-far, -far, -V::Z), (far, -far, V::X), (far, far, V::Z), (-far, far, -V::X)].map(|(x, z, out)| (V::new(x, 0., z), out)).to_vec()
}

/// Take off it what lies farther than `d` that way.
fn trim(rim: &mut Rim, n: V, d: f32) {
    let old = std::mem::take(rim);
    for (k, &(a, out)) in old.iter().enumerate() {
        let b = old[(k + 1) % old.len()].0;
        let (da, db) = (n.dot(a) - d, n.dot(b) - d);
        if da <= 0. {
            rim.push((a, out));
        }
        if (da <= 0.) != (db <= 0.) {
            // Where it goes out the new side starts, and where it comes back in the old one goes on.
            rim.push((a + (b - a) * (da / (da - db)), if da <= 0. { n } else { out }));
        }
    }
}

/// A side too short to see is none: the two beside it go on to where they meet.
fn blunt(rim: &mut Rim) {
    while rim.len() > 4 {
        let n = rim.len();
        let (before, after) = (|k: usize| (k + n - 1) % n, |k: usize| (k + 1) % n);
        let short = |&k: &usize| rim[k].0.distance(rim[after(k)].0) < SHORT && rim[before(k)].1.dot(rim[after(k)].1) > 0.1;
        let Some(k) = (0..n).find(short) else { return };
        let (p, q, next) = (rim[before(k)].1, rim[after(k)].1, after(k));
        let (d, e) = (p.dot(rim[k].0), q.dot(rim[next].0));
        let turn = p.x * q.z - p.z * q.x;
        if turn.abs() > 0.02 {
            rim[next].0 = V::new(d * q.z - e * p.z, 0., p.x * e - q.x * d) / turn;
        }
        rim.remove(k);
    }
}

/// Square metres within an outline, and its middle.
fn middle(rim: &Rim) -> (f32, V) {
    let Some(&(a, _)) = rim.first() else { return (0., V::ZERO) };
    let (mut area, mut mid) = (0., V::ZERO);
    for two in rim[1..].windows(2) {
        let (b, c) = (two[0].0 - a, two[1].0 - a);
        let part = 0.5 * (b.x * c.z - b.z * c.x);
        area += part;
        mid += (b + c) * (part / 3.);
    }
    (area, if area > 0. { a + mid / area } else { a })
}

/// Where a clod ends, about its seed: half way to the next, no farther than what goes with it, and not over what stays
/// where it is. `own`: the squares that go with it, each so wide.
fn outline(patch: &Patch, seeds: &[Seed], k: usize, own: &[(usize, V)], side: f32, turn: f32) -> Rim {
    let (at, r) = seeds[k];
    let mut rim = square(own.iter().map(|s| s.1.length()).fold(0., f32::max) + side);
    for &(p, t) in seeds.iter().enumerate().filter(|s| s.0 != k).map(|s| s.1) {
        let far = p.distance(at);
        trim(&mut rim, (p - at) / far, 0.5 * (far + (r * r - t * t) / far - GAP));
    }
    for eighth in 0..8 {
        let (sin, cos) = crate::math::sin_cos(turn + eighth as f32 * FRAC_PI_4);
        let n = V::new(cos, 0., sin);
        let most = own.iter().map(|s| n.dot(s.1)).fold(f32::NEG_INFINITY, f32::max);
        trim(&mut rim, n, most + 0.5 * side * (cos.abs() + sin.abs()));
    }
    let (cell, [nx, nz]) = (patch.cell, patch.n);
    let corner = V::new(patch.corner[0] as f32, 0., patch.corner[1] as f32) * cell - at;
    for _ in 0..4 {
        let (low, high) = rim.iter().fold((V::splat(f32::INFINITY), V::splat(f32::NEG_INFINITY)), |(a, b), c| (a.min(c.0), b.max(c.0)));
        let span = |from: f32, to: f32, n: usize| (from / cell).max(0.) as usize..((to / cell).max(0.) as usize + 1).min(n);
        let mut nearest: Option<(f32, V)> = None;
        for z in span(low.z - corner.z, high.z - corner.z, nz) {
            for x in span(low.x - corner.x, high.x - corner.x, nx) {
                if patch.of[x + nx * z] {
                    continue;
                }
                let from = corner + V::new(x as f32, 0., z as f32) * cell;
                let q = V::ZERO.clamp(from, from + V::new(cell, 0., cell));
                let far = q.length();
                if far > 1e-3 && nearest.is_none_or(|n| far < n.0) && rim.iter().all(|&(p, out)| out.dot(q - p) < -0.04) {
                    nearest = Some((far, q / far));
                }
            }
        }
        let Some((far, n)) = nearest else { break };
        trim(&mut rim, n, far);
    }
    blunt(&mut rim);
    rim
}

/// A clod where it lay, about its seed and the height the ground had there on the whole.
struct Clod {
    half: V,
    centre: V,
    /// The one side of it that was the surface, and all the others.
    top: (V, f32),
    under: Vec<(V, f32)>,
}

impl Clod {
    /// `own`: the squares that go with it, each with how high the ground stood there and how much of it came up.
    fn new(rim: &Rim, own: &[(V, f32)], mut rand: impl FnMut() -> f32) -> Option<Clod> {
        let (area, mid) = middle(rim);
        if area < 0.1 {
            return None;
        }
        // The surface as one plane.
        let c = own.iter().map(|s| s.0).sum::<V>() / own.len() as f32;
        let ease = 0.02 * own.len() as f32;
        let (mut xx, mut xz, mut zz, mut xy, mut zy) = (ease, 0., ease, 0., 0.);
        for &(p, _) in own {
            let d = p - c;
            (xx, xz, zz, xy, zy) = (xx + d.x * d.x, xz + d.x * d.z, zz + d.z * d.z, xy + d.x * d.y, zy + d.z * d.y);
        }
        let lean = (V::new(zz * xy - xz * zy, 0., xx * zy - xz * xy) / (xx * zz - xz * xz)).clamp_length_max(1.);
        let up = (V::Y - lean).normalize();
        let brow = |p: V| V::new(p.x, c.y + lean.dot(p - c), p.z);

        let came = own.iter().map(|s| s.1).sum::<f32>() / own.len() as f32;
        let deep = came.min(2. * (area / PI).sqrt() * (0.55 + 0.35 * rand()));
        let tilt = V::new(rand() - 0.5, 0., rand() - 0.5) * 0.3;
        let floor = (lean + tilt - V::Y).normalize();
        let mut under = vec![(floor, floor.dot(brow(mid) - V::Y * deep))];
        for &(p, n) in rim {
            // Each side leans in below, and its lower edge is broken off, the higher up the nearer the middle it is.
            let (far, slant) = (n.dot(p - mid), 0.05 + 0.24 * rand());
            let edge = brow(mid + n * far);
            let out = (n - V::Y * slant).normalize();
            under.push((out, out.dot(edge)));
            let taper = (0.6 * deep).min(far * (0.6 + 0.4 * rand()));
            let out = (n * taper - V::Y * (0.65 * far)).normalize();
            under.push((out, out.dot(edge - (V::Y + n * slant) * (deep - taper))));
        }
        let wide = rim.iter().map(|s| s.0.distance(mid)).fold(0., f32::max) + 0.1;
        let centre = brow(mid) - V::Y * (0.5 * deep);
        let top = (up, up.dot(c));
        Some(Clod { half: V::new(wide, deep + 1.3 * wide, wide), centre, top, under })
    }

    /// Clipping the planes and building a collider are deferred together.
    fn finish(&self) -> Option<(Hull, V)> {
        let block = Hull::of(&Shape::Box { half: self.half.into() });
        let sides: Vec<_> = self.under.iter().chain([&self.top]).map(|&(n, d)| (n, d - n.dot(self.centre))).collect();
        let (hull, off) = block.behind(&sides)?;
        (hull.volume >= LEAST).then_some((hull, self.centre + off))
    }

    /// How much of the ground at a place it has, from the surface down, of so much that came up there.
    fn takes(&self, p: V, came: f32) -> f32 {
        let low = self.under.iter().map(|&(n, d)| (d - n.x * p.x - n.z * p.z) / n.y).fold(p.y - came, f32::max);
        ((p.y - low) / came).clamp(0., 1.)
    }
}

/// One entry per source column. Nothing belongs to a pending piece until
/// the instant it leaves the ground. The last claimant loosens the remainder.
struct Share {
    column: usize,
    kg: f64,
    root: bool,
    last: bool,
    loose: f64,
}

struct Birth {
    clod: Clod,
    patch: Arc<Patch>,
    home: V,
    stuff: StuffId,
    shares: Vec<Share>,
    pull: f32,
    distance: f32,
    spin: [f32; 2],
}

/// One work queue for all simultaneous fields. A batch is older than the
/// next possible pull (12 steps) by the time another batch can be requested.
#[derive(Default)]
pub(crate) struct Births {
    plans: Vec<Birth>,
    started: u64,
    left: usize,
    added: usize,
    /// Rigid bodies already made by blows, waves and fields on this step.
    built: usize,
    /// Shares of shavings too thin to become a hull. Leave them on the
    /// column until the remaining claimants have taken their portions.
    shavings: HashMap<usize, f64>,
    /// A reservation does not own material. This is the depth over which
    /// the heat in the skin will be shared, expressed as dry kg.
    pub(crate) remaining: HashMap<usize, f64>,
}

impl Births {
    pub(crate) fn is_empty(&self) -> bool { self.plans.is_empty() }
    pub(crate) fn begin_step(&mut self) { self.built = 0; }
    pub(crate) fn record(&mut self, shape: &Shape) {
        let faces = match shape { Shape::Hull(h) => h.faces.len(), Shape::Box { .. } => 6, _ => 1 };
        self.built += BODY + faces;
    }
}

/// Work is in units of one clipping face, plus the fixed cost per rigid body.
/// The first slice also pays for choosing seeds and reserving columns.
const BODY: usize = 8;
const NORMAL: usize = 160;
const OPENING: usize = 96;
const STEPS: usize = 9;
const SMALL: usize = 1600;
const FEW: usize = 240;

impl Birth {
    fn work(&self) -> usize {
        // A fixed cost per rigid body plus the number of clipping planes.
        BODY + self.clod.under.len() + 1
    }
}

impl World {
    /// The clods that are on their way.
    fn aloft(&self) -> usize {
        self.things.iter().filter(|th| th.is_clod() && th.body.and_then(|b| self.bodies.pose(b)).is_some_and(|p| !p.3)).count()
    }

    /// A second fracture and the next slice of a pull draw from the
    /// same pool. Pending pieces already have a place in that pool.
    fn clod_room(&self) -> usize {
        ALOFT.saturating_sub(self.aloft() + self.ground.land.births.plans.len())
    }

    /// Where the clods of a lot begin: the wide ones first, and small ones where there is room between them.
    fn seeds(&mut self, lot: &[Torn], room: usize) -> Vec<Seed> {
        let (cell, w) = (self.ground.cell, self.ground.w);
        let mut order: Vec<usize> = (0..lot.len()).collect();
        for k in (1..order.len()).rev() {
            order.swap(k, ((self.rand() * (k + 1) as f32) as usize).min(k));
        }
        let usual = lot.iter().map(|l| l.wide).sum::<f32>() / lot.len() as f32;
        let mut wider = (1.1 * cell * (lot.len() as f32 / room as f32).sqrt() / usual).max(1.);
        for _ in 0..6 {
            let mut out: Vec<Seed> = Vec::new();
            for small in [false, true] {
                for &k in &order {
                    let Torn { i, wide, .. } = lot[k];
                    let [x, z, much]: [f32; 3] = std::array::from_fn(|_| self.rand());
                    let r = 0.25 * wide * wider * if small { 1. } else { crate::math::powf(2.4, much) };
                    let p = V::new((i % w) as f32 + 0.2 + 0.6 * x, 0., (i / w) as f32 + 0.2 + 0.6 * z) * cell;
                    if out.iter().all(|&(q, s)| p.distance_squared(q) >= crate::math::square(0.85 * (r + s))) {
                        out.push((p, r));
                    }
                }
            }
            if out.len() <= room {
                return out;
            }
            wider *= 1.05 * (out.len() as f32 / room as f32).sqrt();
        }
        Vec::new()
    }

    /// Columns side by side that came up in one step, of one stuff all of them. `seen`: how they looked before. What no
    /// clod has of them lies loose where it was.
    pub(crate) fn plan_clods(&mut self, lot: &[Torn], seen: &HashMap<usize, Look>) {
        let (cell, w) = (self.ground.cell, self.ground.w);
        let stuff = lot[0].bed.stuff;
        let columns: Vec<usize> = lot.iter().map(|l| l.i).collect();
        let patch = Arc::new(self.patch(&columns, V::ZERO, V::Y, seen));
        let room = LOT.min(self.clod_room());
        let seeds = if room > 0 { self.seeds(lot, room) } else { Vec::new() };
        // Every column in squares, and each of them with the seed it is nearest to.
        let fine = if lot.len() > MANY { 2 } else { 4 };
        let side = cell / fine as f32;
        let mut shares: Vec<Vec<(usize, V)>> = vec![Vec::new(); seeds.len()];
        let centre = |i: usize| V::new((i % w) as f32 + 0.5, 0., (i / w) as f32 + 0.5) * cell;
        for (k, &i) in columns.iter().enumerate() {
            let c = centre(i);
            let Some(best) = seeds.iter().copied().min_by(|&a, &b| off(c, a).total_cmp(&off(c, b))) else { break };
            let near: Vec<usize> = (0..seeds.len()).filter(|&s| off(c, seeds[s]) - off(c, best) <= 1.5 * cell * best.0.distance(seeds[s].0)).collect();
            for (x, z) in (0..fine).flat_map(|z| (0..fine).map(move |x| (x, z))) {
                let p = c + V::new(x as f32 + 0.5, 0., z as f32 + 0.5) * side - V::new(0.5, 0., 0.5) * cell;
                let s = near.iter().copied().min_by(|&a, &b| off(p, seeds[a]).total_cmp(&off(p, seeds[b]))).unwrap();
                shares[s].push((k, p - seeds[s].0));
            }
        }
        let area = self.ground.area();
        let mut gone = vec![0f64; lot.len()];
        let mut plans = Vec::new();
        for (s, own) in shares.iter().enumerate().filter(|s| !s.1.is_empty()) {
            let level = own.iter().map(|&(k, _)| lot[k].top).sum::<f32>() / own.len() as f32;
            let turn = FRAC_PI_4 * self.rand();
            let rim = outline(&patch, &seeds, s, own, side, turn);
            let squares: Vec<(V, f32)> = own.iter().map(|&(k, p)| {
                (V::new(p.x, lot[k].top - level, p.z), lot[k].bed.depth(&self.table, area))
            }).collect();
            let Some(clod) = Clod::new(&rim, &squares, || self.rand()) else { continue };
            let home = seeds[s].0 + V::Y * level;
            let mut claims: Vec<Share> = Vec::new();
            for (&(k, _), &(p, came)) in own.iter().zip(&squares) {
                let part = f64::from(clod.takes(p, came)) / (fine * fine) as f64;
                if part <= 0. { continue; }
                let Torn { i, bed, .. } = lot[k];
                let root = (p + home).distance(centre(i) + V::Y * (p.y + home.y)) < 0.75 * side;
                gone[k] += part;
                if let Some(q) = claims.last_mut().filter(|q| q.column == i) {
                    q.kg += bed.kg * part;
                    q.root |= root;
                } else {
                    claims.push(Share { column: i, kg: bed.kg * part, root, last: false, loose: 0. });
                }
            }
            if claims.is_empty() { continue; }
            let pull = (V::from(self.fields.at(home.into(), [0.; 3], self.table.get(stuff).magnetic)) - V::Y * G).length_squared();
            let distance = self.fields.all().map(|f| home.distance_squared(f.at.into())).fold(f32::INFINITY, f32::min);
            plans.push(Birth { clod, patch: patch.clone(), home, stuff, shares: claims, pull, distance, spin: [0.; 2] });
        }
        let mut left = HashMap::new();
        for (&Torn { i, bed, .. }, gone) in lot.iter().zip(gone) {
            if gone == 0. {
                if let Some(tuft) = self.ground.uproot(&self.table, i) { self.ground.tear(&self.table, i, tuft); }
                self.loosen_share(i, bed.stuff, bed.kg);
            } else {
                self.ground.land.births.remaining.insert(i, bed.kg);
                left.insert(i, (bed.kg * (1. - gone).max(0.), false));
            }
        }
        // A column can straddle several convex pieces. Assign its grass to
        // at most one, and leave the column firm until its last withdrawal.
        for plan in &mut plans {
            for q in &mut plan.shares {
                let claimed = &mut left.get_mut(&q.column).unwrap().1;
                if q.root { q.root = !std::mem::replace(claimed, true); }
            }
        }
        plans.sort_by(|a, b| b.pull.total_cmp(&a.pull).then(a.distance.total_cmp(&b.distance)));
        for plan in plans.iter_mut().rev() {
            for q in &mut plan.shares {
                if let Some((kg, _)) = left.remove(&q.column) {
                    q.last = true;
                    q.loose = kg;
                }
            }
        }
        self.ground.land.births.added += plans.len();
        self.ground.land.births.plans.extend(plans);
    }

    fn loosen_share(&mut self, i: usize, stuff: StuffId, kg: f64) {
        let (g, t) = (&mut self.ground, &self.table);
        if let Some((bed, water, temp)) = g.take_share(t, i, stuff, kg, kg) {
            g.deposit(t, i, stuff, bed.kg, water, temp);
        }
    }

    fn birth(&mut self, plan: Birth, queue: &mut Births) -> Option<(ThingId, [f32; 2])> {
        let Birth { clod, home, stuff, shares, patch, spin, .. } = plan;
        let shape = clod.finish();
        let (mut kg, mut wet, mut heat, mut cap, mut grows) = (0f64, 0., 0., 0., Vec::new());
        for q in shares {
            let i = q.column;
            let remaining = queue.remaining.get_mut(&i).unwrap();
            if shape.is_none() {
                *queue.shavings.entry(i).or_default() += q.kg;
            } else if let Some((bed, water, temp)) = self.ground.take_share(&self.table, i, stuff, q.kg, *remaining) {
                *remaining -= bed.kg;
                let c = self.table.get(stuff).heat * bed.kg as f32 + self.table.get(self.table.water).heat * water;
                (kg, wet, heat, cap) = (kg + bed.kg, wet + water, heat + temp * c, cap + c);
                if q.root {
                    grows.extend(self.ground.uproot(&self.table, i).map(|mut tuft| {
                        let x = ((i % self.ground.w) as i32 - patch.corner[0]) as usize;
                        let z = ((i / self.ground.w) as i32 - patch.corner[1]) as usize;
                        tuft.high = patch.high[z * patch.n[0] + x];
                        tuft
                    }));
                }
            }
            if q.last {
                if let Some(tuft) = self.ground.uproot(&self.table, i) { self.ground.tear(&self.table, i, tuft); }
                self.loosen_share(i, stuff, q.loose + queue.shavings.remove(&i).unwrap_or(0.));
                queue.remaining.remove(&i);
                self.missed_crumb(i, queue.started);
            }
        }
        if kg <= 0. { return None; }
        let (hull, at) = shape?;
        let pos = (home + at).into();
        let grid = Cells::clod(&hull, kg);
        let spec = Spec {
            cast: Default::default(),
            stuff, shape: Shape::Hull(hull.into()), pos, rot: [0., 0., 0., 1.], held: false, vessel: 0., water: 0., assembly: 0,
        };
        let id = self.things.add(&self.table, &spec, heat / cap);
        let th = self.things.get_mut(id).unwrap();
        (th.place.mass, th.place.full, th.place.water) = (kg as f32, kg as f32, wet);
        th.piece = true;
        th.cells = Some(Box::new(grid));
        th.sod = Some(std::sync::Arc::new(Sod { patch, own: Vec::new(), home: pos, top: Some((clod.top.0.into(), clod.top.1 + clod.top.0.dot(home))) }));
        if !grows.is_empty() {
            th.turf = Some(Box::new(Turf { tufts: grows, home: pos }));
            self.turfs += 1;
        }
        self.things.born.push((id, id));
        Some((id, spin))
    }

    /// Nine motion steps = 0.15 s. A large pull already paid for the
    /// partition on the first step, so charge it less assembly work then.
    pub(crate) fn finish_ground(&mut self) {
        if self.ground.land.births.is_empty() { self.sync_ground(); return; }
        let mut queue = std::mem::take(&mut self.ground.land.births);
        if queue.added > 0 {
            if queue.left == 0 { queue.started = self.steps; }
            let old = queue.plans.len() - queue.added;
            queue.plans[..old].reverse();
            for p in &mut queue.plans[old..] { p.spin = [self.rand(), self.rand()]; }
            queue.added = 0;
            queue.plans.sort_by(|a, b| b.pull.total_cmp(&a.pull).then(a.distance.total_cmp(&b.distance)));
            queue.plans.reverse();
            queue.left = queue.plans.iter().map(Birth::work).sum();
        }
        let age = self.steps - queue.started;
        let turns = STEPS.saturating_sub(age as usize).max(1);
        let budget = if age == 0 {
            if queue.left <= SMALL && queue.remaining.len() <= FEW && self.aloft() == 0 && queue.built == 0 {
                queue.left
            } else {
                OPENING.saturating_sub(queue.built)
            }
        } else {
            // Reserve enough for the deadline even when other systems are
            // busy. The front piece is always admitted, so there is no stall.
            let slice = queue.left.div_ceil(turns);
            // The later a piece leaves, the more neighbours are already
            // moving. Spend a little more while the field is still clear.
            (slice + slice * (turns - 1) / 48).min(queue.left).max(NORMAL.saturating_sub(queue.built))
        };
        let mut spent = 0;
        let mut raised = Vec::new();
        while let Some(plan) = queue.plans.last() {
            let cost = plan.work();
            if !raised.is_empty() && spent + cost > budget { break; }
            spent += cost;
            queue.left -= cost;
            if let Some(b) = self.birth(queue.plans.pop().unwrap(), &mut queue) { raised.push(b); }
        }
        self.ground.land.births = queue;
        self.sync_ground();
        for (id, spin) in raised {
            self.embody(id);
            self.come_out(id, spin);
        }
    }

    /// It is out of the ground: it goes past the sides of its hole, and turns, for one side of it let go first.
    fn come_out(&mut self, id: ThingId, [way, much]: [f32; 2]) {
        let th = self.thing(id).unwrap();
        let pull = V::from(self.fields.at(th.pos, [0.; 3], self.table.get(th.place.stuff).magnetic)) - V::Y * G;
        let (sin, cos) = crate::math::sin_cos(TAU * way);
        let fast = (0.2 + 0.4 * much) * (pull.length() / G).sqrt() / V::from(th.shape.half()).max_element();
        let body = th.body.unwrap();
        self.bodies.set_spin(body, (V::new(cos, 0., sin) * fast).into());
        self.bodies.hew(body, V::Y, self.bodies.after(CLEAR));
    }

    /// A clod parts into so many, the largest each time across its longest side and not quite in the middle. `first`: the
    /// plane it gave way on, in its own frame. What is too small to part is crumbs, and so is what there is no room for.
    pub(crate) fn part_clod(&mut self, id: ThingId, parts: usize, first: Option<(V, f32)>) {
        let th = self.thing(id).unwrap();
        let (at, kg, stuff) = (th.pos, th.mass(), th.place.stuff);
        let mut lot = vec![(Hull::of(&th.shape), V::ZERO)];
        let parts = parts.min((lot[0].0.volume / LUMP) as usize);
        if parts > 1 {
            // One half replaces its parent. Each further half needs
            // another slot, even if all of them are made in one blow.
            for k in 1..parts.min(1 + self.clod_room()) {
                let most = (0..lot.len()).max_by(|&a, &b| lot[a].0.volume.total_cmp(&lot[b].0.volume)).unwrap();
                let size = lot[most].0.high - lot[most].0.low;
                let long = if size.x >= size.y.max(size.z) { V::X } else if size.y >= size.z { V::Y } else { V::Z };
                let [x, y, z, much]: [f32; 4] = std::array::from_fn(|_| self.rand() - 0.5);
                let aslant = (long + V::new(x, y, z) * 0.9).normalize();
                let (n, d) = first.filter(|_| k == 1).unwrap_or((aslant, 0.3 * much * size.dot(long)));
                let Some(cut) = lot[most].0.split(n, d) else { break };
                let (_, mid) = lot.swap_remove(most);
                lot.extend(cut.halves.map(|(h, off)| (h, mid + off)));
            }
        }
        if lot.len() < 2 {
            if self.airy() {
                self.unmake(id);
            }
            return;
        }
        self.events.push(Event { what: What::Shatter, at, size: kg / BUCKET, stuff });
        self.pieces(id, lot.into_iter().map(|(h, at)| (h, at, None)).collect(), false, crate::cuts::SMALL, None);
    }
}
