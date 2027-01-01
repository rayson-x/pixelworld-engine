//! A part keeps its frame, material and joins. Only a damaged part pays
//! for a lattice. A round scar records the boundary *inside* partial cells.
mod bend;
mod skin;
mod strike;
mod torn;
pub(crate) use strike::{path, Passage, CLOD};

use crate::hull::{area_vector, Hull};
use crate::things::{Shape, Whole};
use rapier3d::math::Vector as V;
use std::f32::consts::PI;

pub(crate) const PITCH: f32 = 0.125;
const EPS: f32 = 1e-6;
const AXES: [V; 3] = [V::X, V::Y, V::Z];

/// Material remaining, and one bit for each bond towards +x, +y, +z.
/// The two sides of a bond never store separate answers.
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Cell {
    pub left: u8,
    pub bonds: u8,
}

/// A swept circle in the local frame. Positive slope means a wider exit.
/// End faces belong to the outside of the solid, not to the channel.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Channel {
    pub start: V,
    pub axis: V,
    pub depth: f32,
    pub radius: f32,
    pub slope: f32,
}

impl Channel {
    pub fn exit_radius(self) -> f32 {
        self.radius + self.depth * self.slope
    }
    pub fn area(self) -> f32 {
        let r = self.exit_radius();
        PI * (self.radius + r) * crate::math::hypot(self.depth, r - self.radius)
    }
    pub fn volume(self) -> f32 {
        let (a, b) = (self.radius, self.exit_radius());
        PI / 3. * self.depth * (a * a + a * b + b * b)
    }
    fn distance_squared(self, p: V) -> (f32, f32) {
        let d = p - self.start;
        let along = d.dot(self.axis);
        ((d - self.axis * along).length_squared(), self.radius + self.slope * along)
    }
    fn contains(self, p: V) -> bool {
        let (d, r) = self.distance_squared(p);
        r > 0. && d <= r * r
    }
    fn near(self, p: V, reach: f32) -> bool {
        let (d, r) = self.distance_squared(p);
        let far = r + (1. + self.slope) * reach;
        far > 0. && d <= far * far
    }
}

/// The same grid supplies both the contact compound and the finer visible skin.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Cells {
    pub n: [usize; 3],
    pub step: V,
    pub origin: V,
    pub cells: Vec<Cell>,
    pub channels: Vec<Channel>,
    pub blocks: Vec<(Shape, V)>,
    #[serde(skip)]
    pub(crate) collider: Option<rapier3d::prelude::SharedShape>,
    pub vertices: Vec<[f32; 3]>,
    pub exposed: Vec<u8>,
    pub revision: u64,
    /// It came out of the ground in one piece, and is ground again where it comes to rest.
    pub earth: bool,
    /// The kilograms each cell took out of its column, kept as the ground keeps them.
    /// Empty for a part, and once anything but a split has changed the cells.
    pub kg: Vec<f64>,
    /// What holds it back from where a field pulls it, in metres per second per second, over the last few steps.
    pub(crate) squeeze: V,
    /// Something broke it, and what broke is rough (`torn`).
    pub(crate) torn: bool,
    /// Which lattice it is a part of: that of the whole, by its number, so many cells each way, and from where on.
    seed: u32,
    all: Index,
    from: [i32; 3],
    /// How far each corner of the lattice lies askew, if any does.
    jog: Vec<V>,
    /// The same of what set where it had run to: it has the shape of that.
    pub(crate) cast: Vec<V>,
}

/// Measured separately from the work and the mass ledger.
#[derive(Default)]
pub struct Cost {
    pub builds: u32,
    pub seconds: f64,
    pub worst: f64,
    pub skin_seconds: f64,
}

/// Entry and exit diameters and path length in metres, area in m².
/// 'work' is tearing alone. Impact::work includes the inelastic push.
#[derive(Clone, Copy, Debug, Default)]
pub struct Hole {
    pub entry: f32,
    pub exit: f32,
    pub depth: f32,
    pub area: f32,
    pub work: f32,
    pub emptied: usize,
    pub units: u64,
    pub split: usize,
    pub kg: f32,
    pub eject: f32,
    pub recoil: f32,
    pub impulse: f32,
}

type Index = [usize; 3];

fn index([x, y, z]: Index, n: Index) -> usize {
    x + n[0] * (y + n[1] * z)
}
fn xyz(i: usize, n: Index) -> Index {
    [i % n[0], i / n[0] % n[1], i / (n[0] * n[1])]
}
fn point(a: Index) -> V {
    V::from(a.map(|x| x as f32))
}

/// A convex piece may contain only part of a cell. Keep the exact cut
/// planes even when contact blocks are merged at a coarser pitch.
fn crop(h: &Hull, lo: V, hi: V) -> Option<(Hull, V)> {
    let (mut shape, mut shift) = (h.clone(), V::ZERO);
    for a in 0..3 {
        for (n, bound) in [(AXES[a], hi[a]), (-AXES[a], -lo[a])] {
            let d = bound - n.dot(shift);
            if let Some(c) = shape.split(n, d) {
                let [(part, off), _] = c.halves;
                shape = part;
                shift += off;
            } else if d < 0. {
                return None;
            }
        }
    }
    (shape.volume > 1e-11).then_some((shape, shift))
}

/// Cubic metres of a box round this point that lie behind all these planes.
fn behind(mid: V, size: V, sides: &[(V, f32)]) -> f32 {
    let (mut part, mut at) = (Hull::of(&Shape::Box { half: (0.5 * size).into() }), mid);
    for &(n, d) in sides {
        let d = d - n.dot(at);
        match part.split(n, d) {
            Some(c) => {
                let [(inner, off), _] = c.halves;
                part = inner;
                at += off;
            }
            None if d < 0. => return 0.,
            None => {}
        }
    }
    part.volume
}

fn planes(h: &Hull) -> Vec<(V, f32)> {
    h.faces
        .iter()
        .filter_map(|f| {
            let n = area_vector(f).try_normalize()?;
            Some((n, n.dot(f[0])))
        })
        .collect()
}

/// Those of a hull's planes that go through a cell about this point: only they can have cut anything off it.
fn across(sides: &[(V, f32)], p: V, step: V) -> impl Iterator<Item = (V, f32)> + '_ {
    sides.iter().copied().filter(move |&(n, d)| n.dot(p) + 0.5 * n.abs().dot(step) > d + EPS)
}

/// One sample in each subcube. Stagger all three axes so a straight
/// channel does not see the same 2D points in every layer. No RNG state.
fn samples() -> &'static [V] {
    const N: usize = 12;
    static OFFSETS: std::sync::OnceLock<Vec<V>> = std::sync::OnceLock::new();
    OFFSETS.get_or_init(|| {
        let offset = |a, b, c| (a as f32 + (((b + 5 * c) % N) as f32 + 0.5) / N as f32) / N as f32;
        (0..N * N * N)
            .map(|i| {
                let [x, y, z] = xyz(i, [N; 3]);
                V::new(offset(x, y, z), offset(y, z, x), offset(z, x, y))
            })
            .collect()
    })
}

impl Cells {
    pub fn units(&self) -> u64 {
        self.cells.iter().map(|c| u64::from(c.left)).sum()
    }

    /// Once cut, a part still has the pitch and offset of the uncut parent, as far as it reaches itself.
    pub(crate) fn new(whole: &Whole, shape: &Shape) -> Cells {
        Self::at_pitch(whole, shape, PITCH)
    }

    fn at_pitch(whole: &Whole, shape: &Shape, pitch: f32) -> Cells {
        // An old-style shattered primitive has its own bounds. Its Whole
        // still names the original timber for texturing.
        let (half, at) = match shape {
            Shape::Hull(_) => (whole.half, V::from(whole.at)),
            _ => (shape.half(), V::ZERO),
        };
        let all = half.map(|x| (2. * x / pitch).round().max(1.) as usize);
        let half = V::from(half);
        let step = 2. * half / point(all);
        let (low, high) = shape.span();
        let (low, high) = ((low + at + half) / step, (high + at + half) / step);
        let from: Index = std::array::from_fn(|a| ((low[a] + 1e-3).floor().max(0.) as usize).min(all[a] - 1));
        let n = std::array::from_fn(|a| ((high[a] - 1e-3).ceil() as usize).clamp(from[a] + 1, all[a]) - from[a]);
        Self { seed: whole.id, all, from: from.map(|x| x as i32), ..Self::fill(n, step, point(from) * step - half - at, shape) }
    }

    fn fill(n: Index, step: V, origin: V, shape: &Shape) -> Cells {
        let mut cells = vec![Cell { left: 255, bonds: 7 }; n.iter().product()];
        let volume = step.x * step.y * step.z;
        let sides = match shape {
            Shape::Hull(h) => planes(h),
            _ => Vec::new(),
        };
        let mut cut = Vec::new();
        for (i, cell) in cells.iter_mut().enumerate() {
            let p = origin + (point(xyz(i, n)) + V::splat(0.5)) * step;
            let inside = match shape {
                Shape::Box { .. } => true,
                Shape::Rod { r, .. } => p.x * p.x + p.z * p.z <= r * r,
                Shape::Ball { r } => p.length_squared() <= r * r,
                Shape::Hull(_) => {
                    let mut inside = sides.iter().all(|&(n, d)| d - n.dot(p) > EPS - 0.5 * n.abs().dot(step));
                    if inside {
                        cut.clear();
                        cut.extend(across(&sides, p, step));
                        let part = if cut.is_empty() { volume } else { behind(p, step, &cut) };
                        inside = part > 1e-11;
                        cell.left = (255. * part / volume).round().clamp(1., 255.) as u8;
                    }
                    inside
                }
            };
            if !inside {
                *cell = Cell::default();
            }
        }
        Self { n, step, origin, cells, collider: None, channels: vec![], blocks: vec![], vertices: vec![], exposed: vec![], revision: 0, earth: false, kg: vec![], squeeze: V::ZERO,
            torn: false, seed: 0, all: n, from: [0; 3], jog: vec![], cast: vec![] }
    }

    /// A lattice of any pitch that is given what each cell holds: ground that parts in one piece.
    pub(crate) fn lattice(n: Index, step: V, origin: V, left: Vec<u8>, kg: Vec<f64>) -> Cells {
        let cells = left.into_iter().map(|left| if left > 0 { Cell { left, bonds: 7 } } else { Cell::default() }).collect();
        let mut out =
            Self { n, step, origin, cells, collider: None, channels: vec![], blocks: vec![], vertices: vec![], exposed: vec![], revision: 0, earth: true, kg, squeeze: V::ZERO,
                torn: false, seed: 0, all: n, from: [0; 3], jog: vec![], cast: vec![] };
        out.trim_bonds();
        out
    }

    /// The few cells of a clod of ground, sharing out its kilograms to the last. Nothing is missing of it: it is
    /// touched as the one convex block it is.
    pub(crate) fn clod(hull: &Hull, kg: f64) -> Cells {
        let size = hull.high - hull.low;
        let n: Index = size.to_array().map(|x| ((x / 0.3).round() as usize).clamp(1, CLOD));
        let step = size / point(n);
        let left = (0..n.iter().product()).map(|i| {
            let mid = hull.low + (point(xyz(i, n)) + V::splat(0.5)) * step;
            if hull.planes.iter().any(|&(m, d)| m.dot(mid) - 0.5 * m.abs().dot(step) > d - EPS) {
                return 0;
            }
            let inside = samples_in(hull, mid, step);
            (255 * inside / 27).max(1) as u8
        }).collect::<Vec<u8>>();
        let units: f64 = left.iter().map(|&l| f64::from(l)).sum();
        let mut shares: Vec<f64> = left.iter().map(|&l| kg * f64::from(l) / units).collect();
        if let Some(last) = left.iter().rposition(|&l| l > 0) {
            shares[last] = 0.;
            shares[last] = kg - shares.iter().sum::<f64>();
        }
        let shape = Shape::Hull(hull.clone().into());
        let mut out = Self::lattice(n, step, hull.low, left, shares);
        out.collider = Some(hull.solid().unwrap_or_else(|| crate::bodies::compound(&[(shape.clone(), V::ZERO)])));
        out.blocks = vec![(shape, V::ZERO)];
        out.revision = 1;
        out
    }

    /// Kilograms of the whole, where they are kept exactly.
    pub fn exact(&self) -> Option<f64> {
        (!self.kg.is_empty()).then(|| self.kg.iter().sum())
    }

    /// Kilograms of some of its cells, where they are kept exactly.
    pub(crate) fn kilograms(&self, group: &[usize]) -> Option<f64> {
        (!self.kg.is_empty()).then(|| group.iter().map(|&i| self.kg[i]).sum())
    }

    pub fn at(&self, local: V) -> usize {
        let p = (local - self.origin) / self.step;
        index(std::array::from_fn(|i| (p[i].floor() as usize).min(self.n[i] - 1)), self.n)
    }

    /// Is there something at this place?
    pub(crate) fn solid(&self, local: V) -> bool {
        let p = ((local - self.origin) / self.step).to_array();
        (0..3).all(|a| p[a] >= 0. && p[a] < self.n[a] as f32) && self.cells[self.at(local)].left > 0
    }

    pub(crate) fn centre(&self, i: usize) -> V {
        self.origin + (point(xyz(i, self.n)) + V::splat(0.5)) * self.step
    }

    /// Integrate only the cells touched by the channel. A second pass down
    /// the same path cannot take the same fraction twice. Whole cells inside
    /// the swept circle require no sampling.
    fn excavate(&mut self, shape: &Shape, path: Channel) -> (usize, u64) {
        let sides = match shape {
            Shape::Hull(h) => planes(h),
            _ => Vec::new(),
        };
        let reach = self.step.length() * 0.5;
        let (mut cut, mut bored) = (Vec::new(), Vec::<Channel>::new());
        let (mut emptied, mut units) = (0, 0);
        let offsets = samples();
        for i in 0..self.cells.len() {
            let left = self.cells[i].left;
            if left == 0 {
                continue;
            }
            let p = self.centre(i);
            if !path.near(p, reach) {
                continue;
            }
            let lo = p - self.step * 0.5;
            let full = (0..8).all(|k| path.contains(lo + point(xyz(k, [2; 3])) * self.step));
            cut.clear();
            cut.extend(across(&sides, p, self.step));
            bored.clear();
            bored.extend(self.channels.iter().copied().filter(|c| c.near(p, reach)));
            let take = if full {
                left
            } else if cut.is_empty() && bored.is_empty() {
                // An intact cell has no old holes or cut planes to reject.
                // Keep the identical sample positions and dot product order,
                // but let the compiler count several samples in parallel.
                let hit: u32 = offsets.iter().map(|&offset| {
                    let (d, r) = path.distance_squared(lo + self.step * offset);
                    u32::from((r > 0.) & (d <= r * r))
                }).sum();
                let count = offsets.len() as u32;
                ((u32::from(left) * hit + count / 2) / count) as u8
            } else {
                let (mut inside, mut hit) = (0, 0);
                for &offset in offsets {
                    let q = lo + self.step * offset;
                    if cut.iter().any(|&(n, d)| n.dot(q) > d + EPS) || bored.iter().any(|c| c.contains(q)) {
                        continue;
                    }
                    inside += 1;
                    if path.contains(q) {
                        hit += 1;
                    }
                }
                if hit == 0 {
                    continue;
                }
                ((u32::from(left) * hit + inside / 2) / inside) as u8
            };
            if take > 0 {
                self.cells[i].left -= take;
                units += u64::from(take);
                emptied += usize::from(take == left);
            }
        }
        if units > 0 {
            self.channels.push(path);
            // What is left is no longer what each cell took out of the ground.
            self.kg.clear();
        }
        (emptied, units)
    }

    /// Material on either side of an empty common face is disconnected,
    /// even if each of the two cells has a thin lip left.
    fn trim_bonds(&mut self) {
        let stride = [1, self.n[0], self.n[0] * self.n[1]];
        for i in 0..self.cells.len() {
            if self.cells[i].left == 0 {
                self.cells[i].bonds = 0;
                continue;
            }
            let p = xyz(i, self.n);
            for a in 0..3 {
                if p[a] + 1 == self.n[a] || self.cells[i + stride[a]].left == 0 {
                    self.cells[i].bonds &= !(1 << a);
                    continue;
                }
                if self.cells[i].left == 255 || self.cells[i + stride[a]].left == 255 {
                    continue;
                }
                let mid = self.centre(i) + 0.5 * self.step * AXES[a];
                let u = AXES[(a + 1) % 3] * self.step * 0.5;
                let v = AXES[(a + 2) % 3] * self.step * 0.5;
                if self.channels.iter().any(|c| [mid - u - v, mid + u - v, mid + u + v, mid - u + v].iter().all(|&p| c.contains(p))) {
                    self.cells[i].bonds &= !(1 << a);
                }
            }
        }
    }

    /// Flood in lattice order. Ties in mass keep the first cell's component.
    fn groups(&mut self) -> Vec<(u64, Vec<usize>)> {
        self.trim_bonds();
        let mut seen = vec![false; self.cells.len()];
        let mut groups = vec![];
        let steps = [1, self.n[0], self.n[0] * self.n[1]];
        for start in 0..self.cells.len() {
            if self.cells[start].left == 0 || std::mem::replace(&mut seen[start], true) {
                continue;
            }
            let mut lot = vec![start];
            let mut kg = 0u64;
            let mut cursor = 0;
            while cursor < lot.len() {
                let i = lot[cursor];
                cursor += 1;
                kg += u64::from(self.cells[i].left);
                for (a, step) in steps.iter().copied().enumerate() {
                    let flag = 1 << a;
                    for j in
                        [i.checked_sub(step).filter(|&j| self.cells[j].bonds & flag != 0), (self.cells[i].bonds & flag != 0).then_some(i + step)]
                            .into_iter()
                            .flatten()
                    {
                        if !std::mem::replace(&mut seen[j], true) {
                            lot.push(j);
                        }
                    }
                }
            }
            groups.push((kg, lot));
        }
        groups.sort_by_key(|g| std::cmp::Reverse(g.0));
        groups
    }

    fn member(&self, indices: &[usize]) -> Self {
        let mut cells = vec![Cell::default(); self.cells.len()];
        for &i in indices {
            cells[i] = self.cells[i];
        }
        self.with_cells(cells)
    }

    /// Let go of the empty layers about what is left. What it is from here on, and where the middle of that
    /// lies in the frame it had. None if it still reaches as far as it did.
    pub(crate) fn fit(&mut self, shape: &Shape) -> Option<(Shape, V)> {
        let mid = self.snug()?;
        let half = 0.5 * self.step * point(self.n);
        let whole = match *shape {
            Shape::Box { .. } => return Some((Shape::Box { half: half.into() }, mid)),
            Shape::Rod { r, .. } if half.x.min(half.z) > r - EPS => return Some((Shape::Rod { r, half: half.y }, mid)),
            ref round => Hull::of(round),
        };
        // What was cut along a plane keeps its part of that face.
        let Some((part, at)) = crop(&whole, mid - half, mid + half) else {
            return Some((Shape::Box { half: half.into() }, mid));
        };
        self.origin += mid - at;
        for c in &mut self.channels {
            c.start += mid - at;
        }
        Some((Shape::Hull(part.into()), at))
    }

    /// The lattice without its empty outer layers, about its own middle: how far that is from where it was.
    fn snug(&mut self) -> Option<V> {
        let (mut lo, mut hi) = ([usize::MAX; 3], [0; 3]);
        for i in (0..self.cells.len()).filter(|&i| self.cells[i].left > 0) {
            for (a, x) in xyz(i, self.n).into_iter().enumerate() {
                (lo[a], hi[a]) = (lo[a].min(x), hi[a].max(x + 1));
            }
        }
        if lo[0] == usize::MAX || lo == [0; 3] && hi == self.n {
            return None;
        }
        let n: Index = std::array::from_fn(|a| hi[a] - lo[a]);
        let from = |i: usize| {
            let p = xyz(i, n);
            index(std::array::from_fn(|a| p[a] + lo[a]), self.n)
        };
        let count = n.iter().product();
        let cells = (0..count).map(|i| self.cells[from(i)]).collect();
        let kg = if self.kg.is_empty() { vec![] } else { (0..count).map(|i| self.kg[from(i)]).collect() };
        if !self.cast.is_empty() {
            let (corners, all) = (n.map(|x| x + 1), self.n.map(|x| x + 1));
            self.cast = (0..corners.iter().product()).map(|i| {
                let p = xyz(i, corners);
                self.cast[index(std::array::from_fn(|a| p[a] + lo[a]), all)]
            }).collect();
        }
        let origin = -0.5 * point(n) * self.step;
        let shift = self.origin + point(lo) * self.step - origin;
        for c in &mut self.channels {
            c.start -= shift;
        }
        self.from = std::array::from_fn(|a| self.from[a] + lo[a] as i32);
        (self.n, self.cells, self.kg, self.origin) = (n, cells, kg, origin);
        Some(shift)
    }

    // Work on the material only. Never copy yesterday's collision or drawing mesh.
    fn with_cells(&self, cells: Vec<Cell>) -> Self {
        let kg = self.kg.iter().zip(&cells).map(|(&kg, c)| if c.left > 0 { kg } else { 0. }).collect();
        Self {
            earth: self.earth,
            kg,
            squeeze: V::ZERO,
            n: self.n,
            step: self.step,
            origin: self.origin,
            cells,
            collider: None,
            channels: self.channels.clone(),
            revision: self.revision,
            vertices: vec![],
            exposed: vec![],
            blocks: vec![],
            torn: self.torn,
            seed: self.seed,
            all: self.all,
            from: self.from,
            jog: vec![],
            cast: self.cast.clone(),
        }
    }

    /// Split the remaining units once. Independently rasterizing each new
    /// hull would round both halves up and refill old holes at every cut.
    pub(crate) fn divide(&self, shape: &Shape, normal: V, at: V, shifts: [V; 2]) -> [Self; 2] {
        let mut halves = shifts.map(|shift| {
            let mut g = self.with_cells(vec![Cell::default(); self.cells.len()]);
            // A cut shares cells out by sampling. Each half goes by its own weight from here.
            g.kg.clear();
            g.origin -= shift;
            for c in &mut g.channels {
                c.start -= shift;
            }
            g
        });
        let sides = match shape {
            Shape::Hull(h) => planes(h),
            _ => Vec::new(),
        };
        let (reach, wide) = (0.5 * normal.abs().dot(self.step), 0.5 * self.step.length());
        let (mut cut, mut bored) = (Vec::new(), Vec::<Channel>::new());
        for (i, &old) in self.cells.iter().enumerate() {
            if old.left == 0 {
                continue;
            }
            let p = self.centre(i);
            let distance = normal.dot(p - at);
            if distance.abs() >= reach - EPS {
                halves[usize::from(distance > 0.)].cells[i] = old;
                continue;
            }
            cut.clear();
            cut.extend(across(&sides, p, self.step));
            bored.clear();
            bored.extend(self.channels.iter().copied().filter(|c| c.near(p, wide)));
            let lo = p - 0.5 * self.step;
            let (mut inside, mut negative) = (0u32, 0u32);
            for &offset in samples() {
                let q = lo + self.step * offset;
                if cut.iter().any(|&(n, d)| n.dot(q) > d + EPS) || bored.iter().any(|c| c.contains(q)) {
                    continue;
                }
                inside += 1;
                negative += u32::from(normal.dot(q - at) <= 0.);
            }
            let left = if inside == 0 {
                if distance <= 0. { old.left } else { 0 }
            } else {
                ((u32::from(old.left) * negative + inside / 2) / inside) as u8
            };
            halves[0].cells[i] = Cell { left, ..old };
            halves[1].cells[i] = Cell { left: old.left - left, ..old };
        }
        for g in &mut halves {
            g.trim_bonds();
        }
        halves
    }

    /// The shape it hits with is not written down when it is put away.
    pub(crate) fn embody(&mut self) {
        self.collider = match &self.blocks[..] {
            [] => None,
            [(Shape::Hull(h), V::ZERO)] if h.solid().is_some() => h.solid(),
            all => Some(crate::bodies::compound(all)),
        };
    }

    pub(crate) fn rebuild(&mut self, shape: &Shape, whole: &Whole, cost: &mut Cost) {
        let now = std::time::Instant::now();
        self.roughen(shape);
        self.blocks = self.contacts(shape);
        self.collider = Some(crate::bodies::compound(&self.blocks));
        let seconds = now.elapsed().as_secs_f64();
        cost.seconds += seconds;
        cost.worst = cost.worst.max(seconds);
        cost.builds += 1;
        let skin = std::time::Instant::now();
        self.surface(shape, whole);
        cost.skin_seconds += skin.elapsed().as_secs_f64();
        self.revision += 1;
    }
}

/// Count the original 3×3×3 material samples. A plane has its extrema at
/// opposite corners. Only planes straddling the sample box need individual
/// tests. Each bit denotes one still-possible sample, in x/y/z order.
fn samples_in(hull: &Hull, mid: V, step: V) -> u32 {
    let delta = step / 3.;
    let (low, high) = (mid - delta, mid + delta);
    let mut mask = (1u32 << 27) - 1;
    for &(n, d) in &hull.planes {
        let positive = n.cmpge(V::ZERO);
        let limit = d + EPS;
        if n.dot(V::select(positive, high, low)) <= limit { continue; }
        if n.dot(V::select(positive, low, high)) > limit { return 0; }
        // Reuse the three possible coordinates per axis. Keep the same
        // multiplication and addition order as the single-point test.
        let xs = [low.x * n.x, mid.x * n.x, high.x * n.x];
        let ys = [low.y * n.y, mid.y * n.y, high.y * n.y];
        let zs = [low.z * n.z, mid.z * n.z, high.z * n.z];
        let mut remaining = mask;
        while remaining != 0 {
            let bit = remaining.trailing_zeros();
            remaining &= remaining - 1;
            let [x, y, z] = xyz(bit as usize, [3; 3]);
            if (xs[x] + ys[y]) + zs[z] > limit { mask &= !(1 << bit); }
        }
        if mask == 0 { break; }
    }
    mask.count_ones()
}
