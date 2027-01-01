//! Who the sky sees. Looking straight down on every bit of ground, the highest thing there takes the sun and the rain;
//! the ground under a roof, a crown or a rock gets none. Where nothing has moved nothing is looked at again.
use crate::ground::Ground;
use crate::things::{rotate, Shape, Thing, ThingId};
use crate::World;
use std::sync::Arc;

/// No thing: nothing stands over this bit of ground.
const NOTHING: ThingId = ThingId::MAX;
/// Samples along one side of a tile, two to a column of the ground. When anything in a tile has changed, all of it is
/// looked at again.
const TILE: usize = 16;

#[derive(Clone, Default)]
pub(crate) struct Shade {
    /// For every sample the highest thing over it, and how high that goes there.
    top: Vec<(f32, ThingId)>,
    /// How each thing lay when it was last looked at.
    lay: Vec<Option<Lay>>,
    /// The tiles to look at again.
    stale: Vec<bool>,
}

#[derive(Clone)]
struct Lay {
    shape: Shape,
    pos: [f32; 3],
    rot: [f32; 4],
    /// The samples it can be over: the first of them and the one past the last, along x and along z.
    over: [(usize, usize); 2],
}

impl Lay {
    fn of(th: &Thing, size: [usize; 2], sub: f32) -> Lay {
        let e = th.extent();
        let over = [(0, 0), (2, 1)].map(|(a, k)| {
            let first = ((th.pos[a] - e[a]) / sub - 0.5).ceil().max(0.) as usize;
            (first, ((th.pos[a] + e[a]) / sub + 0.5).floor().clamp(0., size[k] as f32) as usize)
        });
        Lay { shape: th.shape.clone(), pos: th.pos, rot: th.rot, over }
    }

    fn still(&self, th: &Thing) -> bool {
        let same = match (&self.shape, &th.shape) {
            (Shape::Hull(a), Shape::Hull(b)) => Arc::ptr_eq(a, b),
            (a, b) => std::mem::discriminant(a) == std::mem::discriminant(b) && a.half() == b.half(),
        };
        same && self.pos == th.pos && self.rot == th.rot
    }

    fn tiles(&self, wide: usize) -> impl Iterator<Item = usize> {
        let [x, z] = self.over.map(|(a, b)| if a < b { a / TILE..b.div_ceil(TILE) } else { 0..0 });
        z.flat_map(move |j| x.clone().map(move |i| j * wide + i))
    }
}

impl Shade {
    /// How high the highest thing goes over a point of the ground.
    pub(crate) fn over(&self, g: &Ground, at: [f32; 3]) -> f32 {
        let [x, z] = [at[0], at[2]].map(|v| (2. * v / g.cell) as usize);
        self.top.get(z * g.w * 2 + x).map_or(f32::NEG_INFINITY, |t| t.0)
    }

    /// The highest thing over a point of the ground, and how high it goes there.
    pub(crate) fn top(&self, g: &Ground, at: [f32; 3]) -> (f32, ThingId) {
        let [x, z] = [at[0], at[2]].map(|v| (2. * v / g.cell) as usize);
        self.top.get(z * g.w * 2 + x).copied().unwrap_or((f32::NEG_INFINITY, NOTHING))
    }

    /// All of a piece, so many columns along a side from that one on, is to be looked at again.
    pub(crate) fn anew(&mut self, g: &Ground, [x, z]: [usize; 2], side: usize) {
        for (z, x) in (z..z + side).step_by(TILE / 2).flat_map(|z| (x..x + side).step_by(TILE / 2).map(move |x| (z, x))) { self.dug(x, z, g.w); }
    }

    /// A column of the ground is higher or lower than it was.
    pub(crate) fn dug(&mut self, x: usize, z: usize, columns: usize) {
        if let Some(s) = self.stale.get_mut(2 * z / TILE * (2 * columns).div_ceil(TILE) + 2 * x / TILE) {
            *s = true;
        }
    }
}

/// Four vertical lines across the same piece. The direction, planes and
/// denominators are common to all four. Keep the operations on each line
/// in exactly the order of Thing::plumb, also used at the end of a row.
fn heights(th: &Thing, x: [f32; 4], z: f32, up: [f32; 3]) -> [f32; 4] {
    let o = x.map(|x| th.to_local([x, th.pos[1], z]));
    let mut from = [f32::NEG_INFINITY; 4];
    let mut to = [f32::INFINITY; 4];
    if let Shape::Hull(hull) = &th.shape {
        for &(n, far) in &hull.planes {
            let speed = n.dot(up.into());
            let gap = o.map(|p| far - n.dot(p.into()));
            if speed.abs() < 1e-6 {
                for i in 0..4 {
                    if gap[i] < 0. { to[i] = f32::NEG_INFINITY; }
                }
            } else if speed > 0. {
                for i in 0..4 { to[i] = to[i].min(gap[i] / speed); }
            } else {
                for i in 0..4 { from[i] = from[i].max(gap[i] / speed); }
            }
        }
    } else {
        for (k, h) in th.shape.half().into_iter().enumerate() {
            if up[k].abs() < 1e-6 {
                for i in 0..4 {
                    if o[i][k].abs() > h { to[i] = f32::NEG_INFINITY; }
                }
            } else {
                for i in 0..4 {
                    let (a, b) = ((-h - o[i][k]) / up[k], (h - o[i][k]) / up[k]);
                    from[i] = from[i].max(a.min(b));
                    to[i] = to[i].min(a.max(b));
                }
            }
        }
    }
    std::array::from_fn(|i| if from[i] <= to[i] { to[i] } else { f32::NEG_INFINITY })
}

impl World {
    pub(crate) fn shade(&mut self) {
        let _work = crate::trace::work(crate::trace::Things, "shade", 0);
        self.shaded = true;
        let World { ground, things, shades: Shade { top, lay, stale }, .. } = self;
        let (size, sub) = ([ground.w * 2, ground.h * 2], ground.cell * 0.5);
        let ([w, h], wide) = (size, size[0].div_ceil(TILE));
        if top.len() != w * h {
            // Of a wide land a piece is filled in when it is laid.
            *top = crate::squares::blank(w * h);
            *stale = vec![ground.near.is_empty(); wide * h.div_ceil(TILE)];
            lay.clear();
        }
        lay.resize_with(things.span().max(lay.len()), || None);
        for (id, was) in lay.iter_mut().enumerate() {
            let th = things.get(id as ThingId);
            if match (&*was, th) {
                (Some(l), Some(th)) => l.still(th),
                (l, th) => l.is_none() && th.is_none(),
            } {
                continue;
            }
            let now = th.map(|th| Lay::of(th, size, sub));
            for t in [&*was, &now].into_iter().flatten().flat_map(|l| l.tiles(wide)) {
                stale[t] = true;
            }
            *was = now;
        }
        let again: Vec<usize> = (0..stale.len()).filter(|&t| stale[t]).collect();
        let samples = |t: usize| [(t % wide, w), (t / wide, h)].map(|(i, n)| (i * TILE, ((i + 1) * TILE).min(n)));
        for &t in &again {
            let [(x0, x1), (z0, z1)] = samples(t);
            for z in z0..z1 {
                top[z * w + x0..z * w + x1].fill((f32::NEG_INFINITY, NOTHING));
            }
        }
        let mut seen = Vec::new();
        for th in things.iter() {
            let Some(l) = &lay[th.id as usize] else { continue };
            // The line straight up, in the thing's own frame.
            let up = rotate([-th.rot[0], -th.rot[1], -th.rot[2], th.rot[3]], [0.0, 1.0, 0.0]);
            let before = seen.len();
            for t in l.tiles(wide).filter(|&t| stale[t]) {
                let [x, z] = samples(t);
                for sz in z.0.max(l.over[1].0)..z.1.min(l.over[1].1) {
                    let (left, right) = (x.0.max(l.over[0].0), x.1.min(l.over[0].1));
                    let z = (sz as f32 + 0.5) * sub;
                    let mut sx = left;
                    while sx + 4 <= right {
                        let xs = std::array::from_fn(|i| ((sx + i) as f32 + 0.5) * sub);
                        let row = heights(th, xs, z, up);
                        for (high, y) in top[sz * w + sx..][..4].iter_mut().zip(row) {
                            if th.pos[1] + y > high.0 { *high = (th.pos[1] + y, th.id); }
                        }
                        sx += 4;
                    }
                    for sx in sx..right {
                        let Some((_, over)) = th.plumb([(sx as f32 + 0.5) * sub, th.pos[1], z], up) else { continue };
                        let high = &mut top[sz * w + sx];
                        if th.pos[1] + over > high.0 { *high = (th.pos[1] + over, th.id); }
                    }
                }
                if seen.len() == before { seen.push(th.id); }
            }
        }
        let clear = |x: usize, z: usize| top[z * w + x].0 > ground.height[z / 2 * ground.w + x / 2];
        for id in seen {
            let [x, z] = lay[id as usize].as_ref().unwrap().over;
            let n = (z.0..z.1).flat_map(|sz| (x.0..x.1).map(move |sx| (sx, sz))).filter(|&(sx, sz)| top[sz * w + sx].1 == id && clear(sx, sz)).count();
            things.get_mut(id).unwrap().sky = n as f32 * sub * sub;
        }
        for t in again {
            stale[t] = false;
            let [x, z] = samples(t);
            for cz in z.0 / 2..z.1 / 2 {
                for cx in x.0 / 2..x.1 / 2 {
                    let covered = [(0, 0), (1, 0), (0, 1), (1, 1)].into_iter().filter(|&(i, j)| clear(2 * cx + i, 2 * cz + j)).count();
                    ground.open[cz * ground.w + cx] = 1. - 0.25 * covered as f32;
                }
            }
        }
    }
}

/// The new roof as vertical samples over just the cells it covers. Stored
/// in cell order, and within a cell in row order, like the full sky map.
pub(crate) struct Roof {
    lay: Vec<Option<Lay>>,
    cells: Vec<(usize, [(f32, ThingId); 4])>,
}

impl Roof {
    pub(crate) fn of(g: &Ground, parts: &crate::things::Things) -> Self {
        let sub = g.cell * 0.5;
        let mut lay = Vec::with_capacity(parts.span());
        let mut cells = std::collections::BTreeMap::new();
        for th in parts.iter() {
            let l = Lay::of(th, [2 * g.w, 2 * g.h], sub);
            let [x, z] = l.over;
            let up = th.turned_back([0., 1., 0.]);
            for y in z.0..z.1 {
                for col in x.0..x.1 {
                    let at = [(col as f32 + 0.5) * sub, th.pos[1], (y as f32 + 0.5) * sub];
                    let Some((_, top)) = th.plumb(at, up) else { continue };
                    let row = cells.entry(y / 2 * g.w + col / 2).or_insert([(f32::NEG_INFINITY, NOTHING); 4]);
                    let sample = &mut row[y % 2 * 2 + col % 2];
                    let height = th.pos[1] + top;
                    if height > sample.0 { *sample = (height, th.id); }
                }
            }
            lay.push(Some(l));
        }
        Self { lay, cells: cells.into_iter().collect() }
    }
}

impl Shade {
    pub(crate) fn add_roof(&mut self, g: &mut Ground, parts: &mut crate::things::Things, first: usize, mut roof: Roof) {
        let (w, sub) = (2 * g.w, g.cell * 0.5);
        let mut replaced = Vec::new();
        let mut visible = vec![0usize; roof.lay.len()];
        self.lay.resize_with(first, || None);
        self.lay.append(&mut roof.lay);
        for (i, cells) in roof.cells {
            let (x, y) = (2 * (i % g.w), 2 * (i / g.w));
            let mut count = 0;
            for (k, (h, owner)) in cells.into_iter().enumerate() {
                let top = &mut self.top[(y + k / 2) * w + x + k % 2];
                if h > top.0 {
                    if top.1 != NOTHING && top.0 > g.height[i] { replaced.push(top.1); }
                    *top = (h, first as ThingId + owner);
                    if h > g.height[i] { visible[owner as usize] += 1; }
                }
                count += usize::from(top.0 > g.height[i]);
            }
            let open = 1. - 0.25 * count as f32;
            if g.open[i] != open { g.open[i] = open; }
        }
        for (j, n) in visible.into_iter().enumerate() {
            parts.get_mut((first + j) as ThingId).unwrap().sky = n as f32 * sub * sub;
        }
        // A low existing roof or loose object under an overhang can lose sky.
        replaced.sort_unstable();
        replaced.dedup();
        for id in replaced {
            let Some(old) = &self.lay[id as usize] else { continue };
            let Some(th) = parts.get_mut(id) else { continue };
            let [x, z] = old.over;
            let n = (z.0..z.1).flat_map(|y| (x.0..x.1).map(move |col| (y, col))).filter(|&(y, col)| {
                let t = self.top[y * w + col];
                t.1 == id && t.0 > g.height[y / 2 * g.w + col / 2]
            }).count();
            th.sky = n as f32 * sub * sub;
        }
    }
}
