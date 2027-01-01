//! What breaks, breaks in voxels. Each is a hand's length to a side, and where something broke off beside it its corners
//! lie askew: a hole has a ragged rim, and what came out of it are stones, not blocks. A corner lies the same way for all
//! that ever shared it.
use super::*;

/// Metres to a side of a voxel, and of the least there is. What is small has about so many along its longest side, and
/// nothing more than so many in all.
const VOXEL: f32 = 0.25;
const LEAST: f32 = 0.05;
const FEW: f32 = 4.;
const MOST: f32 = 4000.;
/// How far a corner lies askew at the most, for the length of a voxel.
const ASKEW: f32 = 0.3;
/// How far a crack strays from the shortest way between two lumps, in voxels, and what share of those beside it comes
/// loose altogether.
const STRAYS: f32 = 1.2;
const CRUMBS: f32 = 0.12;

/// A number from 0 up to 1 that belongs to a place in a lattice.
fn hash(seed: u32, at: [i32; 3], k: u32) -> f32 {
    let mut h = seed.wrapping_mul(0x9E37_79B1)
        ^ (at[0] as u32).wrapping_mul(0x85EB_CA77)
        ^ (at[1] as u32).wrapping_mul(0xC2B2_AE3D)
        ^ (at[2] as u32).wrapping_mul(0x27D4_EB2F)
        ^ k.wrapping_mul(0x1656_67B1);
    h ^= h >> 15;
    h = h.wrapping_mul(0x2C1B_3C6D);
    h ^= h >> 12;
    h = h.wrapping_mul(0x297A_2D39);
    h ^= h >> 15;
    (h >> 8) as f32 / (1u32 << 24) as f32
}

impl Cells {
    /// The voxels of a thing that breaks for the first time.
    pub(crate) fn voxels(whole: &Whole, shape: &Shape) -> Cells {
        let (low, high) = shape.span();
        let size = high - low;
        let mut pitch = (size.max_element() / FEW).clamp(LEAST, VOXEL);
        while (size / pitch).ceil().max(V::ONE).element_product() > MOST { pitch *= 1.25; }
        Cells { torn: true, ..Self::at_pitch(whole, shape, pitch) }
    }

    /// A copy to work on.
    pub(crate) fn again(&self) -> Cells {
        Cells { torn: true, ..self.with_cells(self.cells.clone()) }
    }

    pub(crate) fn is_torn(&self) -> bool {
        self.torn
    }

    /// Where a voxel lies in the lattice of the whole.
    fn place(&self, i: usize) -> [i32; 3] {
        let p = xyz(i, self.n);
        std::array::from_fn(|a| p[a] as i32 + self.from[a])
    }

    /// The same number from 0 up to 1 for a voxel whoever asks.
    pub(crate) fn own(&self, i: usize, k: u32) -> f32 {
        hash(self.seed, self.place(i), k)
    }

    /// How far a corner lies askew that is one of a broken face: never out of a face of the whole.
    fn stray(&self, corner: [i32; 3]) -> V {
        V::from(std::array::from_fn::<f32, 3, _>(|a| {
            if corner[a] <= 0 || corner[a] >= self.all[a] as i32 { return 0.; }
            (2. * hash(self.seed, corner, 7 + a as u32) - 1.) * ASKEW * self.step[a]
        }))
    }

    /// Which corners lie askew: those between a voxel that is there and one that broke off. A face a blade or a tool made
    /// stays as flat as it was.
    pub(super) fn roughen(&mut self, shape: &Shape) {
        self.jog.clone_from(&self.cast);
        if !self.torn || self.earth { return; }
        let n = self.n;
        let top = self.origin + self.step * point(n);
        // The planes of its own that are no more than the end of this lattice.
        let ends = |m: V, d: f32| (0..3).any(|a| m[a] > 0.9999 && (d - top[a]).abs() < 1e-3 || m[a] < -0.9999 && (d + self.origin[a]).abs() < 1e-3);
        let sides: Vec<_> = if let Shape::Hull(h) = shape { planes(h).into_iter().filter(|&(m, d)| !ends(m, d)).collect() } else { Vec::new() };
        // 0: it is there, 1: it broke off, 2: there never was one, or a blade took it.
        let wide = n.map(|x| x + 2);
        let state: Vec<u8> = (0..wide.iter().product()).map(|i| {
            let p = xyz(i, wide);
            let within = (0..3).all(|a| p[a] > 0 && p[a] <= n[a]);
            if within && self.cells[index(p.map(|x| x - 1), n)].left > 0 { return 0; }
            if (0..3).any(|a| { let x = p[a] as i32 - 1 + self.from[a]; x < 0 || x >= self.all[a] as i32 }) { return 2; }
            let mid = self.origin + (point(p) - V::splat(0.5)) * self.step;
            if sides.iter().any(|&(m, d)| m.dot(mid) - m.abs().dot(self.step) * 0.5 > d - EPS) { 2 } else { 1 }
        }).collect();
        if !state.contains(&1) { return; }
        let corners = n.map(|x| x + 1);
        let mut any = false;
        let jog: Vec<V> = (0..corners.iter().product()).map(|i| {
            let p = xyz(i, corners);
            let (mut there, mut gone) = (false, false);
            for k in 0..8 {
                let s = state[index([p[0] + (k & 1), p[1] + (k >> 1 & 1), p[2] + (k >> 2)], wide)];
                there |= s == 0;
                gone |= s == 1;
            }
            let own = self.cast.get(i).copied().unwrap_or(V::ZERO);
            if !(there && gone) { return own; }
            any = true;
            own + self.stray(std::array::from_fn(|a| p[a] as i32 + self.from[a]))
        }).collect();
        if any { self.jog = jog; }
    }

    /// It set where it had run to.
    pub fn is_cast(&self) -> bool {
        !self.cast.is_empty()
    }

    /// No corner of it lies askew.
    pub fn even(&self) -> bool {
        self.jog.is_empty()
    }

    /// Whether any corner of this voxel lies askew.
    pub fn rough(&self, p: [usize; 3]) -> bool {
        let n = self.n.map(|x| x + 1);
        !self.jog.is_empty() && (0..8).any(|k| self.jog[index([p[0] + (k & 1), p[1] + (k >> 1 & 1), p[2] + (k >> 2)], n)] != V::ZERO)
    }

    /// Where a point of the even lattice really lies.
    pub fn askew(&self, p: V) -> V {
        if self.jog.is_empty() { return p; }
        let q = ((p - self.origin) / self.step).clamp(V::ZERO, point(self.n));
        let at: Index = std::array::from_fn(|a| (q[a] as usize).min(self.n[a] - 1));
        let (f, n) = (q - point(at), self.n.map(|x| x + 1));
        let mut by = V::ZERO;
        for k in 0..8 {
            let c = [k & 1, k >> 1 & 1, k >> 2];
            let share: f32 = (0..3).map(|a| if c[a] == 1 { f[a] } else { 1. - f[a] }).product();
            by += self.jog[index(std::array::from_fn(|a| at[a] + c[a]), n)] * share;
        }
        p + by
    }

    /// These voxels in lumps about so many metres to a side, no two alike.
    pub(crate) fn lumps(&self, which: &[usize], size: f32, mut rand: impl FnMut() -> f32) -> Vec<Vec<usize>> {
        let mut left = vec![false; self.cells.len()];
        for &i in which { left[i] = self.cells[i].left > 0; }
        let mut out = Vec::new();
        for &i in which {
            if !left[i] { continue; }
            let [x, y, z] = xyz(i, self.n);
            let most = self.step.to_array().map(|s| (size * (0.6 + 0.8 * rand()) / s).round().max(1.) as usize);
            let (mut r, mut t, mut b) = (x + 1, y + 1, z + 1);
            let free = |x: usize, y: usize, z: usize| left[index([x, y, z], self.n)];
            while r < self.n[0] && r - x < most[0] && free(r, y, z) { r += 1; }
            while t < self.n[1] && t - y < most[1] && (x..r).all(|u| free(u, t, z)) { t += 1; }
            while b < self.n[2] && b - z < most[2] && (y..t).all(|v| (x..r).all(|u| free(u, v, b))) { b += 1; }
            let lot: Vec<usize> = (z..b).flat_map(|w| (y..t).flat_map(move |v| (x..r).map(move |u| [u, v, w]))).map(|p| index(p, self.n)).collect();
            for &j in &lot { left[j] = false; }
            out.push(lot);
        }
        out
    }

    /// The convex block round some voxels of a part, each broken face of it askew, about its own middle, and where that is.
    pub(crate) fn block(&self, which: &[usize], shape: &Shape) -> Option<(Hull, V)> {
        let (mut lo, mut hi) = ([usize::MAX; 3], [0; 3]);
        for &i in which {
            for (a, x) in xyz(i, self.n).into_iter().enumerate() { (lo[a], hi[a]) = (lo[a].min(x), hi[a].max(x + 1)); }
        }
        let even = |p: Index| self.origin + self.step * point(p);
        let points: Vec<V> = (0..8).map(|k| {
            let p: Index = std::array::from_fn(|a| if k >> a & 1 == 1 { hi[a] } else { lo[a] });
            let own = self.cast.get(index(p, self.n.map(|x| x + 1))).copied().unwrap_or(V::ZERO);
            even(p) + own + self.stray(std::array::from_fn(|a| p[a] as i32 + self.from[a]))
        }).collect();
        let within = |(h, at): (Hull, V)| {
            let Shape::Hull(whole) = shape else { return Some((h, at)) };
            let sides: Vec<_> = planes(whole).into_iter().map(|(m, d)| (m, d - m.dot(at))).filter(|&(m, d)| h.faces.iter().flatten().any(|p| m.dot(*p) > d + EPS)).collect();
            if sides.is_empty() { return Some((h, at)); }
            h.behind(&sides).map(|(h, by)| (h, at + by))
        };
        Hull::around(&points).and_then(within).or_else(|| {
            let (low, high) = (even(lo), even(hi));
            within((Hull::of(&Shape::Box { half: (0.5 * (high - low)).into() }), 0.5 * (low + high)))
        })
    }

    /// Two voxels side by side hold together no more.
    fn cleave(&mut self, i: usize, a: usize) {
        self.cells[i].bonds &= !(1 << a);
    }

    /// Cracks run through it, into about so many lumps, and some of the voxels beside them come loose.
    pub(crate) fn crack(&mut self, n: usize, mut rand: impl FnMut() -> f32) {
        let live: Vec<usize> = (0..self.cells.len()).filter(|&i| self.cells[i].left > 0).collect();
        if live.len() < 2 { return; }
        let mut any = || self.centre(live[((rand() * live.len() as f32) as usize).min(live.len() - 1)]);
        let mut seeds = vec![any()];
        while seeds.len() < n.min(live.len()) {
            // Of a few places the one farthest from all the others.
            let far = |p: V| seeds.iter().map(|s| s.distance_squared(p)).fold(f32::INFINITY, f32::min);
            let next = (0..5).map(|_| any()).max_by(|&a, &b| far(a).total_cmp(&far(b))).unwrap();
            seeds.push(next);
        }
        let grain = STRAYS * self.step.max_element();
        let of: Vec<usize> = (0..self.cells.len()).map(|i| {
            let p = self.centre(i);
            let far = |k: usize| seeds[k].distance(p) + grain * hash(self.seed ^ k as u32, self.place(i), 3);
            (0..seeds.len()).min_by(|&a, &b| far(a).total_cmp(&far(b))).unwrap()
        }).collect();
        self.apart(&live, |i, j| of[i] != of[j], rand);
    }

    /// It breaks across, about where this plane goes.
    pub(crate) fn snap(&mut self, normal: V, distance: f32, rand: impl FnMut() -> f32) {
        let live: Vec<usize> = (0..self.cells.len()).filter(|&i| self.cells[i].left > 0).collect();
        let grain = STRAYS * normal.abs().dot(self.step);
        let over: Vec<bool> = (0..self.cells.len()).map(|i| normal.dot(self.centre(i)) + grain * (self.own(i, 4) - 0.5) > distance).collect();
        self.apart(&live, |i, j| over[i] != over[j], rand);
    }

    /// No two that belong to different lumps hold together, and some of them to nothing at all.
    fn apart(&mut self, live: &[usize], differ: impl Fn(usize, usize) -> bool, mut rand: impl FnMut() -> f32) {
        let stride = [1, self.n[0], self.n[0] * self.n[1]];
        let mut edge = vec![false; self.cells.len()];
        for &i in live {
            let p = xyz(i, self.n);
            for a in 0..3 {
                if p[a] + 1 == self.n[a] { continue; }
                let j = i + stride[a];
                if self.cells[j].left > 0 && differ(i, j) {
                    self.cleave(i, a);
                    (edge[i], edge[j]) = (true, true);
                }
            }
        }
        for &i in live {
            if !edge[i] || rand() >= CRUMBS { continue; }
            let p = xyz(i, self.n);
            for a in 0..3 {
                self.cleave(i, a);
                if p[a] > 0 { self.cleave(i - stride[a], a); }
            }
        }
    }

    pub(crate) fn clear(&mut self, which: &[usize]) {
        for &i in which { self.cells[i] = Cell::default(); }
        self.kg.clear();
    }

    pub(crate) fn metres(&self) -> f32 {
        self.step.element_product()
    }
}
