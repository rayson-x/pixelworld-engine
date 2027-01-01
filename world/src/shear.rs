//! What a blade does to ground that is higher than what lies beside it: a cliff, a bank, the shoulder of a
//! raised road. Above the plane, from where the blade comes out on the open side, all that stands steeper
//! over that edge than it could lie comes off in one block, if the cut leads it out into the open. Then it is
//! a thing like any other: it slides, falls, breaks where it lands, and is ground again where it comes to
//! rest. What has nowhere to go stays ground, with a line through it (`score`).
use crate::bodies::SLICK;
use crate::cuts::Cut;
use crate::ground::Ground;
use crate::holds::Hold;
use crate::terrain::{Parcel, OWN};
use crate::stuff::Table;
use crate::things::ThingId;
use crate::{Event, What, World, BUCKET};
use rapier3d::math::Vector as V;
use std::collections::{BTreeSet, HashMap, HashSet, VecDeque};

/// Metres: a sliver thinner than this stays, with a line through it.
const THIN: f32 = 0.1;
/// Cubic metres: so is a block smaller than this.
const LEAST: f32 = 0.4;
/// Over the edge a block goes that stands this much less steep than it lies by itself: a cut is that smooth.
const HELPED: f32 = 0.6;
/// What stands in its way is no hindrance if it stands less than this part as high over the cut as the block does.
const LOW: f32 = 0.35;
/// It comes off if so much of it finds the way out open.
const OUT: f32 = 0.35;
/// Steps of motion in which it gets clear of its hole.
pub(crate) const CLEAR: u64 = 180;

/// Neighbouring columns a blade went through under their tops, to come off together.
pub(crate) type Crag = Vec<usize>;

/// The ground about a block as it lay when the block was cut out of it.
#[derive(Debug, serde::Serialize, serde::Deserialize)]
pub struct Patch {
    /// Its first column, and how many there are each way: `RING` more all round than the block has.
    pub corner: [i32; 2],
    pub n: [usize; 2],
    pub cell: f32,
    /// Metres each column stood high; then how much of it was grown over, how green, how wet the soil, how charred.
    pub high: Vec<f32>,
    pub grown: Vec<[f32; 4]>,
    /// Whether it ended on an older cut there.
    pub bare: Vec<bool>,
    /// Which columns the block is of.
    pub of: Vec<bool>,
    /// The cut under it: a place on it, and which way is up from it.
    pub at: [f32; 3],
    pub up: [f32; 3],
}
pub const RING: usize = 2;

/// What one thing is of such a block. Its outside is that ground, and stays so however it breaks: the picture
/// makes its skin of this.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Sod {
    #[serde(with = "crate::stow::shared")]
    pub patch: std::sync::Arc<Patch>,
    /// From where to where the stuff of the thing went in each column. Nowhere, where the one is above the other.
    pub own: Vec<[f32; 2]>,
    /// Where the middle of the thing was.
    pub home: [f32; 3],
    /// Of a clod, which is as its shape says and nothing in `own`: the side of that which stands for the surface, as
    /// the way it looks and how far along that it lies, in the world it lay in.
    pub top: Option<([f32; 3], f32)>,
}

/// How a column looked: as in `Patch::high` and `Patch::grown`.
pub(crate) type Look = (f32, [f32; 4]);

/// How high the plane stands at a column.
fn level(g: &Ground, at: V, n: V, i: usize) -> f32 {
    let c = g.center(i);
    at.y - (n.x * (c[0] - at.x) + n.z * (c[2] - at.z)) / n.y
}

impl Ground {
    pub(crate) fn looks(&self, t: &Table, i: usize) -> Look {
        (self.height[i], [self.thick(t, i), self.green[i], self.soil[i].wet(t).min(1.), self.charred(t, i)])
    }
}

impl World {
    /// What a plane cuts off the ground, and pays for. Above the plane is above, whichever way the blade was
    /// held. One that stands on end undercuts nothing.
    pub(crate) fn overhang(&self, at: V, n: V, radius: f32, out: &mut Cut) -> Vec<Crag> {
        let n = if n.y < 0. { -n } else { n };
        if out.left <= 0. || n.y < 0.05 || at.x + radius < 0. || at.z + radius < 0. {
            return Vec::new();
        }
        let (g, t) = (&self.ground, &self.table);
        let level = |i: usize| level(g, at, n, i);
        let col = |x: f32, most: usize| ((x / g.cell).max(0.) as usize).min(most - 1);
        let inside = |i: usize| {
            let c = g.center(i);
            g.height[i] - level(i) > THIN && (V::new(c[0], level(i), c[2]) - at).length_squared() < radius * radius
        };
        let (x0, x1) = (col(at.x - radius, g.w), col(at.x + radius, g.w));
        let (z0, z1) = (col(at.z - radius, g.h), col(at.z + radius, g.h));
        // From the open side inwards: each column with how far in it is, and how high the blade came out there.
        let mut reached: BTreeSet<usize> = BTreeSet::new();
        let mut queue = VecDeque::new();
        for z in z0..=z1 {
            for x in x0..=x1 {
                let i = z * g.w + x;
                if !inside(i) {
                    continue;
                }
                let foot = g.beside(i).into_iter().flatten().filter(|&j| g.height[j] - level(j) <= THIN).map(level).reduce(f32::min);
                if let Some(foot) = foot {
                    queue.push_back((i, 0.5 * g.cell, foot));
                }
            }
        }
        let area = g.area();
        let mut cut = BTreeSet::new();
        while let Some((i, back, foot)) = queue.pop_front() {
            let s = t.get(g.soil[i].stuff);
            if reached.contains(&i) || !inside(i) || g.height[i] - foot < HELPED * s.friction * back + THIN {
                continue;
            }
            reached.insert(i);
            // Ground is split through already: it parts along itself at the same part of its strength it holds
            // together with.
            let kj = OWN * s.rigidity * area / n.y;
            if kj > out.left {
                break;
            }
            (out.left, out.spent) = (out.left - kj, out.spent + kj);
            cut.insert(i);
            queue.extend(g.beside(i).into_iter().flatten().map(|j| (j, back + g.cell, foot)));
        }
        // Too level to slide on.
        let down = V::new(n.x, 0., n.z);
        if down.length() < 1.2 * SLICK * n.y {
            return Vec::new();
        }
        let way = down.normalize();
        // What hangs together, each lot by itself.
        let mut lots = Vec::new();
        while let Some(start) = cut.pop_first() {
            let mut lot = vec![start];
            let mut k = 0;
            while k < lot.len() {
                for j in g.beside(lot[k]).into_iter().flatten() {
                    if cut.remove(&j) {
                        lot.push(j);
                    }
                }
                k += 1;
            }
            let tall = |i: usize| g.height[i] - level(i);
            let whole: f32 = lot.iter().map(|&i| tall(i)).sum();
            // Straight down the cut from every column to the first that is not of the block: is it open there?
            let own: BTreeSet<usize> = lot.iter().copied().collect();
            let open: f32 = lot.iter().filter(|&&i| {
                let mid = V::from(g.center(i));
                (1..).map(|k| mid + way * (k as f32 * g.cell)).find_map(|p| match g.at(p.x, p.z) {
                    Some(j) if own.contains(&j) => None,
                    j => Some(j.is_some_and(|j| tall(j) <= THIN.max(LOW * tall(i)))),
                }).unwrap()
            }).map(|&i| tall(i)).sum();
            if whole * area >= LEAST && open > OUT * whole {
                out.crag += lot.iter().map(|&i| (g.height[i] - level(i)) * area * t.get(g.soil[i].stuff).density).sum::<f32>();
                lots.push(lot);
            }
        }
        lots
    }

    /// `seen`: how those columns looked that have changed since.
    pub(crate) fn patch(&self, lot: &[usize], at: V, up: V, seen: &HashMap<usize, Look>) -> Patch {
        let (g, t) = (&self.ground, &self.table);
        let own: HashSet<usize> = lot.iter().copied().collect();
        let span = |k: fn(usize, usize) -> usize| {
            let (lo, hi) = lot.iter().fold((usize::MAX, 0), |(lo, hi), &i| (lo.min(k(i, g.w)), hi.max(k(i, g.w))));
            (lo as i32 - RING as i32, hi - lo + 1 + 2 * RING)
        };
        let ((x0, nx), (z0, nz)) = (span(|i, w| i % w), span(|i, w| i / w));
        let mut p = Patch { corner: [x0, z0], n: [nx, nz], cell: g.cell, high: vec![], grown: vec![], bare: vec![], of: vec![], at: at.into(), up: up.into() };
        for k in 0..nx * nz {
            // Past the rim of the world it goes on as it ends.
            let (x, z) = (x0 + (k % nx) as i32, z0 + (k / nx) as i32);
            let i = x.clamp(0, g.w as i32 - 1) as usize + g.w * z.clamp(0, g.h as i32 - 1) as usize;
            let (high, grown) = seen.get(&i).copied().unwrap_or_else(|| g.looks(t, i));
            p.high.push(high);
            p.grown.push(grown);
            p.bare.push(g.bare().contains(&i));
            p.of.push(own.contains(&i));
        }
        p
    }

    /// The blocks come out of the ground and lie on the cut. Nothing pushes them. Which they are, and which way is up from it.
    pub(crate) fn loosen(&mut self, lots: Vec<Crag>, at: V, n: V) -> Vec<(ThingId, V)> {
        if lots.is_empty() {
            return Vec::new();
        }
        let n = if n.y < 0. { -n } else { n };
        let mut blocks = Vec::new();
        for lot in lots {
            let patch = std::sync::Arc::new(self.patch(&lot, at, n, &HashMap::new()));
            let (mut layers, mut tufts): (Vec<(usize, Parcel)>, _) = (Vec::new(), HashMap::new());
            let (g, t) = (&mut self.ground, &self.table);
            for &i in &lot {
                let to = level(g, at, n, i);
                if g.top(t, i).is_some_and(|b| !b.loose) {
                    tufts.extend(g.uproot(t, i).map(|tuft| (i, tuft)));
                }
                let mut loose = Vec::new();
                for p in g.shave(t, i, to) {
                    if p.0.loose { loose.push(p) } else { layers.push((i, p)) }
                }
                // Loose grains go with nothing: they come down where they were.
                for (bed, water, temp, _) in loose.into_iter().rev() {
                    g.deposit(t, i, bed.stuff, bed.kg, water, temp);
                }
            }
            let flat: Vec<usize> = lot.iter().copied().filter(|&i| (g.height[i] - level(g, at, n, i)).abs() < 0.02).collect();
            g.land.seams.strip(at, flat.into_iter());
            // One block of each stuff, and all of them one body.
            let mut kinds: Vec<_> = layers.iter().map(|l| l.1 .0.stuff).collect();
            kinds.sort_unstable();
            kinds.dedup();
            let ids: Vec<ThingId> = kinds.into_iter().map(|stuff| {
                let some: Vec<_> = layers.iter().copied().filter(|l| l.1 .0.stuff == stuff).collect();
                let id = self.block(&some, Some((at, n)), &mut tufts);
                let (g, t) = (&self.ground, &self.table);
                let mut own = vec![[f32::MAX, f32::MIN]; patch.of.len()];
                for &(i, (bed, _, _, top)) in &some {
                    let (x, z) = ((i % g.w) as i32 - patch.corner[0], (i / g.w) as i32 - patch.corner[1]);
                    let o = &mut own[x as usize + patch.n[0] * z as usize];
                    *o = [o[0].min(top - bed.depth(t, g.area())), o[1].max(top)];
                }
                let th = self.things.get_mut(id).unwrap();
                th.sod = Some(std::sync::Arc::new(Sod { patch: patch.clone(), own, home: th.pos, top: None }));
                id
            }).collect();
            blocks.push(ids);
        }
        self.sync_ground();
        let mut out = Vec::new();
        for ids in blocks {
            for &id in &ids {
                self.embody(id);
            }
            for pair in ids.windows(2) {
                let (a, b) = (self.thing(pair[0]).unwrap(), self.thing(pair[1]).unwrap());
                let mid = (V::from(a.pos) + V::from(b.pos)) * 0.5;
                let half = V::from(a.shape.half());
                let area = 4. * half.x * half.z;
                let up = (b.pos[1] - a.pos[1]).signum();
                let hold = Hold { a: a.id, b: Some(b.id), area, at: mid.into(), on_a: a.to_local(mid.into()), face: [0., up, 0.],
                    a_on_b: area * (-up).max(0.), b_on_a: area * up.max(0.),
                    spread: [[half.x * half.x / 3., 0., 0.], [0.; 3], [0., 0., half.z * half.z / 3.]], broken: false, gave: false, one: false, until: 0, met: 0 };
                self.holds.link(hold);
            }
            self.regroup(&ids);
            for &id in &ids {
                let th = self.things.get(id).unwrap();
                let (body, pos, kg, stuff) = (th.body.unwrap(), th.pos, th.mass(), th.place.stuff);
                self.bodies.hew(body, n, self.bodies.after(CLEAR));
                self.events.push(Event { what: What::Snap, at: pos, size: kg / BUCKET, stuff });
                out.push((id, n));
            }
        }
        out
    }
}
