//! Merge occupied runs for contacts. For the skin keep the actual channel
//! through partial cells, including the two circular rims.
use super::*;
use crate::hull::clip;

const LIMIT: usize = 24;
/// A block of ground lies in the very hole it came out of: a coarser one would stick in the sides.
const BLOCK: usize = 64;
const SIDES: usize = 24;
type Plane = (V, f32);
type Polygon = Vec<V>;

/// Runs, then rectangles, then boxes. Half-open ranges in the original lattice. `beyond`: cells that lie
/// wholly outside the shape. A box may run over them, there is nothing of it there.
fn merge(mut live: Vec<bool>, beyond: &[bool], n: Index) -> Vec<(Index, Index)> {
    let mut out = Vec::new();
    for i in 0..live.len() {
        if !live[i] {
            continue;
        }
        let lo = xyz(i, n);
        let [x, y, z] = lo;
        let [mut r, mut t, mut b] = lo.map(|a| a + 1);
        let may = |a: Index| live[index(a, n)] || beyond.get(index(a, n)) == Some(&true);
        while r < n[0] && may([r, y, z]) {
            r += 1;
        }
        while t < n[1] && (x..r).all(|u| may([u, t, z])) {
            t += 1;
        }
        while b < n[2] && (y..t).all(|v| (x..r).all(|u| may([u, v, b]))) {
            b += 1;
        }
        for w in z..b {
            for v in y..t {
                let start = index([x, v, w], n);
                live[start..start + r - x].fill(false);
            }
        }
        out.push((lo, [r, t, b]));
    }
    out
}

fn bounds(lo: V, hi: V) -> [Plane; 6] {
    std::array::from_fn(|k| if k < 3 { (AXES[k], hi[k]) } else { (-AXES[k - 3], -lo[k - 3]) })
}

fn inside(mut f: Polygon, sides: &[Plane]) -> Polygon {
    for &(n, d) in sides {
        if f.iter().any(|p| n.dot(*p) > d + EPS) {
            f = clip(&f, n, d);
        }
        if f.len() < 3 {
            return vec![];
        }
    }
    f
}

/// The outside of a convex channel is a union of disjoint strips.
/// Stop at the first separating plane to avoid fragmenting unrelated faces.
fn subtract(mut f: Polygon, sides: &[Plane], out: &mut Vec<Polygon>) {
    if sides.iter().any(|&(n, d)| f.iter().all(|p| n.dot(*p) >= d - EPS)) {
        out.push(f);
        return;
    }
    for &(n, d) in sides {
        if f.iter().any(|p| n.dot(*p) > d + EPS) {
            let piece = clip(&f, -n, -d);
            if piece.len() >= 3 {
                out.push(piece);
            }
            f = clip(&f, n, d);
            if f.len() < 3 {
                return;
            }
        }
    }
}

struct Tube {
    sides: Vec<Plane>,
    walls: Vec<Polygon>,
}

impl Tube {
    fn new(c: Channel, shape: &Hull) -> Self {
        let u = c.axis.any_orthonormal_vector();
        let v = c.axis.cross(u);
        let radial = |k: f32| {
            let (s, b) = crate::math::sin_cos(2. * PI * k / SIDES as f32);
            u * b + v * s
        };
        let mut low = f32::INFINITY;
        let mut high = f32::NEG_INFINITY;
        for p in shape.faces.iter().flatten() {
            let t = (*p - c.start).dot(c.axis);
            low = low.min(t);
            high = high.max(t);
        }
        if c.slope > 0. {
            low = low.max(-c.radius / c.slope);
        }
        let rim = |k: usize, t| c.start + c.axis * t + radial((k % SIDES) as f32) * (c.radius + c.slope * t);
        let cos = crate::math::cos(PI / SIDES as f32);
        let mut sides = vec![];
        let mut walls = vec![];
        for k in 0..SIDES {
            let n = radial(k as f32 + 0.5) - c.axis * (c.slope * cos);
            sides.push((n, n.dot(c.start) + c.radius * cos));
            // Out of the material, into the hole.
            walls.push(vec![rim(k, low), rim(k, high), rim(k + 1, high), rim(k + 1, low)]);
        }
        Tube { sides, walls }
    }
}

fn remainder(f: Polygon, tubes: &[Tube], except: Option<usize>) -> Vec<Polygon> {
    if f.len() < 3 {
        return vec![];
    }
    let mut parts = vec![f];
    for (j, t) in tubes.iter().enumerate() {
        if except == Some(j) {
            continue;
        }
        let mut next = Vec::new();
        for p in parts {
            subtract(p, &t.sides, &mut next);
        }
        parts = next;
    }
    parts
}

impl Cells {
    pub(super) fn contacts(&self, shape: &Shape) -> Vec<(Shape, V)> {
        // Refine only the contact mask, to keep a sub-cell bore open. The
        // material stays on its mother lattice at every collision resolution.
        let mut scale = if self.channels.is_empty() { 1 } else if self.channels.iter().any(|c| c.radius * 2. < self.step.max_element()) { 4 } else { 2 };
        if self.cells.len() * scale * scale * scale > 500_000 {
            scale = 1;
        }
        let mut pitch = self.step / scale as f32;
        let mut n = self.n.map(|k| k * scale);
        let mut live = vec![false; n.iter().product()];
        let mut beyond = live.clone();
        let sides = if let Shape::Hull(h) = shape { planes(h) } else { Vec::new() };
        for i in 0..live.len() {
            let p = xyz(i, n);
            let c = self.cells[index(p.map(|a| a / scale), self.n)];
            let q = self.origin + (point(p) + V::splat(0.5)) * pitch;
            if c.left == 0 {
                beyond[i] = sides.iter().any(|(m, d)| m.dot(q) - m.abs().dot(pitch) * 0.5 > d - EPS);
                continue;
            }
            live[i] = c.left == 255 || !self.channels.iter().any(|c| c.contains(q));
        }
        if !live.contains(&true) {
            live = self.cells.iter().map(|c| c.left > 0).collect();
            beyond = vec![false; live.len()];
            n = self.n;
            pitch = self.step;
        }
        loop {
            let boxes = merge(live.clone(), &beyond, n);
            if boxes.len() <= if self.earth { BLOCK } else { LIMIT } {
                let top = self.origin + self.step * point(self.n);
                let mut out = vec![];
                for (a, b) in boxes {
                    let lo = self.origin + pitch * point(a);
                    let hi = (self.origin + pitch * point(b)).min(top);
                    if let Shape::Hull(h) = shape {
                        if let Some((part, p)) = crop(h, lo, hi) {
                            out.push((Shape::Hull(part.into()), p));
                        }
                    } else {
                        out.push((Shape::Box { half: ((hi - lo) * 0.5).into() }, (lo + hi) * 0.5));
                    }
                }
                if !out.is_empty() {
                    return out;
                }
                // A surviving shaving may be thinner than the refined mask.
                let i = self.cells.iter().position(|c| c.left > 0).unwrap();
                let lo = self.centre(i) - 0.5 * self.step;
                if let Shape::Hull(h) = shape {
                    if let Some((part, p)) = crop(h, lo, lo + self.step) {
                        return vec![(Shape::Hull(part.into()), p)];
                    }
                }
                return vec![(shape.clone(), V::ZERO)];
            }
            let next = n.map(|x| x.div_ceil(2));
            let mut coarse = vec![false; next.iter().product()];
            let mut outside = vec![true; coarse.len()];
            for i in 0..live.len() {
                let k = index(xyz(i, n).map(|x| x / 2), next);
                coarse[k] |= live[i];
                outside[k] &= beyond[i];
            }
            n = next;
            live = coarse;
            beyond = outside;
            pitch *= 2.;
        }
    }

    fn chunks(&self) -> Vec<(V, V)> {
        self.boxes().into_iter().map(|(a, b)| (self.origin + self.step * point(a), self.origin + self.step * point(b))).collect()
    }

    /// What is there of it in as few boxes as it takes, but every voxel with a corner askew by itself.
    pub fn boxes(&self) -> Vec<(Index, Index)> {
        let mut live: Vec<bool> = self.cells.iter().map(|c| c.left > 0).collect();
        let mut out = Vec::new();
        if !self.jog.is_empty() {
            for i in 0..live.len() {
                let p = xyz(i, self.n);
                if live[i] && self.rough(p) {
                    live[i] = false;
                    out.push((p, p.map(|x| x + 1)));
                }
            }
        }
        out.extend(merge(live, &[], self.n));
        out
    }

    /// A second bore can cross an old opening. Use the same clipped walls
    /// as the skin to find the fraction still in material, then apply that
    /// fraction to the analytic area (no polygon bias on an intact wall).
    pub(super) fn shear_area(&self, shape: &Shape, path: Channel) -> f32 {
        let hull = Hull::of(shape);
        let sides = planes(&hull);
        let tubes: Vec<_> = self.channels.iter().map(|&c| Tube::new(c, &hull)).collect();
        let chunks = self.chunks();
        let (mut full, mut live) = (0., 0.);
        for face in Tube::new(path, &hull).walls {
            let wall = inside(face, &sides);
            if wall.is_empty() {
                continue;
            }
            full += area_vector(&wall).length();
            for &(a, b) in &chunks {
                let patch = inside(wall.clone(), &bounds(a, b));
                live += remainder(patch, &tubes, None).iter().map(|f| area_vector(f).length()).sum::<f32>();
            }
        }
        if full > 0. { path.area() * (live / full).clamp(0., 1.) } else { 0. }
    }

    pub(crate) fn section(&self, shape: &Shape, face: &[V]) -> f32 {
        let h = Hull::of(shape);
        let tubes: Vec<_> = self.channels.iter().map(|&c| Tube::new(c, &h)).collect();
        let n = area_vector(face).normalize_or_zero();
        self.chunks()
            .into_iter()
            .map(|(a, b)| {
                // A section exactly between two boxes belongs to just one.
                if (0..3).any(|i| n[i].abs() > 0.999999 && (a[i] - face[0][i]).abs() < EPS) {
                    return 0.;
                }
                remainder(inside(face.to_vec(), &bounds(a, b)), &tubes, None).iter().map(|f| area_vector(f).length()).sum::<f32>()
            })
            .sum()
    }

    fn emit(&mut self, face: Polygon, tubes: &[Tube], wall: Option<usize>, fresh: bool) {
        for f in remainder(face, tubes, wall) {
            for edge in f[1..].windows(2) {
                if (edge[0] - f[0]).cross(edge[1] - f[0]).length_squared() < 1e-18 {
                    continue;
                }
                // Godot sees a clockwise triangle from the outside.
                let far = [f[0], edge[1], edge[0]].map(|p| self.askew(p).to_array());
                self.vertices.extend(far);
                self.exposed.extend([fresh as u8; 3]);
            }
        }
    }

    pub(super) fn surface(&mut self, shape: &Shape, whole: &Whole) {
        self.vertices.clear();
        self.exposed.clear();
        let hull = Hull::of(shape);
        let sides = planes(&hull);
        let tubes: Vec<_> = self.channels.iter().map(|&c| Tube::new(c, &hull)).collect();
        // If the channels already cover every missing cell of a box,
        // clipping by the merged boxes again would only subdivide the
        // very same faces. A split or a missing corner takes the full path.
        if !self.torn && self.jog.is_empty() && matches!(shape, Shape::Box { .. }) && self.cells.iter().enumerate().all(|(i, cell)| {
            if cell.left != 0 { return true; }
            let p = self.centre(i);
            tubes.iter().any(|t| t.sides.iter().all(|&(n, d)| n.dot(p) + 0.5 * n.abs().dot(self.step) <= d))
        }) {
            for face in hull.faces {
                let fresh = !whole.skin(&face);
                self.emit(face, &tubes, None, fresh);
            }
            for (i, t) in tubes.iter().enumerate() {
                for face in &t.walls {
                    self.emit(inside(face.clone(), &sides), &tubes, Some(i), true);
                }
            }
            return;
        }
        let chunks = self.chunks();
        // The original faces, including any earlier plane cuts.
        for f in &hull.faces {
            let fresh = !whole.skin(f);
            for &(a, b) in &chunks {
                self.emit(inside(f.clone(), &bounds(a, b)), &tubes, None, fresh);
            }
        }
        // Faces revealed by an empty neighbour. Merge the coplanar patches
        // before clipping by oblique cuts or the curved side of a channel.
        for k in 0..3 {
            let (u, v) = ((k + 1) % 3, (k + 2) % 3);
            let dim = [self.n[u], self.n[v], 1];
            for sign in [-1, 1] {
                let normal = AXES[k] * sign as f32;
                for slice in 0..self.n[k] {
                    let next = slice as isize + sign;
                    if next < 0 || next >= self.n[k] as isize {
                        continue;
                    }
                    let at = self.origin[k] + self.step[k] * (slice + usize::from(sign > 0)) as f32;
                    if sides.iter().any(|&(n, d)| n.dot(normal) > 0.999999 && (at * sign as f32 - d).abs() < 1e-5) {
                        continue;
                    }
                    let mut mask = vec![false; dim[0] * dim[1]];
                    let mut outer = Vec::new();
                    for (i, flag) in mask.iter_mut().enumerate() {
                        let mut pos = [0; 3];
                        pos[u] = i % dim[0];
                        pos[v] = i / dim[0];
                        pos[k] = slice;
                        if self.cells[index(pos, self.n)].left == 0 {
                            continue;
                        }
                        pos[k] = next as usize;
                        let neighbour = index(pos, self.n);
                        if self.cells[neighbour].left != 0 {
                            continue;
                        }
                        // Some centres were already outside a round parent.
                        let p = self.centre(neighbour);
                        let outside = match *shape {
                            Shape::Ball { r } => p.length_squared() > r * r,
                            Shape::Rod { r, .. } => p.x * p.x + p.z * p.z > r * r,
                            _ => false,
                        };
                        if outside {
                            if outer.is_empty() {
                                outer.resize(dim[0] * dim[1], false);
                            }
                            outer[i] = true;
                        } else {
                            *flag = true;
                        }
                    }
                    let mut single = Vec::new();
                    if !self.jog.is_empty() {
                        for (i, flag) in mask.iter_mut().enumerate().filter(|(_, f)| **f) {
                            let mut pos = [0; 3];
                            (pos[u], pos[v], pos[k]) = (i % dim[0], i / dim[0], slice);
                            if !self.rough(pos) { continue; }
                            *flag = false;
                            single.push(([i % dim[0], i / dim[0], 0], [i % dim[0] + 1, i / dim[0] + 1, 1]));
                        }
                    }
                    let exposed = single.into_iter().chain(merge(mask, &[], dim)).map(|pair| (pair, true));
                    let skin = merge(outer, &[], dim).into_iter().map(|pair| (pair, false));
                    for ((a, b), fresh) in exposed.chain(skin) {
                        let mut p = self.origin;
                        p[k] = at;
                        p[u] += self.step[u] * a[0] as f32;
                        p[v] += self.step[v] * a[1] as f32;
                        let x = AXES[u] * self.step[u] * (b[0] - a[0]) as f32;
                        let y = AXES[v] * self.step[v] * (b[1] - a[1]) as f32;
                        let mut face = vec![p, p + x, p + x + y, p + y];
                        if sign < 0 {
                            face.reverse();
                        }
                        self.emit(inside(face, &sides), &tubes, None, fresh);
                    }
                }
            }
        }
        for (i, t) in tubes.iter().enumerate() {
            for face in &t.walls {
                let wall = inside(face.clone(), &sides);
                if wall.is_empty() {
                    continue;
                }
                for &(a, b) in &chunks {
                    self.emit(inside(wall.clone(), &bounds(a, b)), &tubes, Some(i), true);
                }
            }
        }
    }
}
