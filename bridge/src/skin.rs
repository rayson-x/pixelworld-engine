//! What a thing looks like, as triangles. A whole thing's skin is made by the view (`Shapes.body`) once. A piece
//! is cut out of the skin of what it broke off, so its boards, tiles and grain go on where they were; the
//! new faces are closed and marked. What never had a skin (a lump of earth) gets one here.
use std::collections::HashMap;
use std::ops::Range;
use std::sync::Arc;

use world::cells::Cells;

pub mod land;

pub type V3 = [f32; 3];
/// Exactly two texels of the shape store: place and u; v, normal, UV2 (texture layer and lamp) and tint, the last
/// three packed in whole numbers a float holds exactly.
pub type Vert = [f32; 8];
/// Keep the side where normal · point <= distance.
pub type Plane = (V3, f32);
type Poly = Vec<Vert>;

const EPS: f32 = 1e-5;
const FRESH: f32 = 1.32;
/// Metres along a face a blade left that mark it: a dark edge above the cut and a bright one under it, which
/// read as one thin line on dark wood and on white plaster.
const LINE: f32 = 0.04;
const DARK: V3 = [0.10; 3];
const LIT: V3 = [1.95, 1.75, 1.45];

pub fn dot(a: V3, b: V3) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
pub fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn mul(a: V3, k: f32) -> V3 {
    a.map(|x| x * k)
}
fn unit(a: V3) -> V3 {
    let l = dot(a, a).sqrt();
    if l > 1e-12 { mul(a, 1. / l) } else { [0., 1., 0.] }
}
fn at(v: &Vert) -> V3 {
    [v[0], v[1], v[2]]
}

/// Paint._h: the view's own hash, so a lump made here has the grain it would have had there.
pub fn hash(x: i64, y: i64, s: i64) -> f32 {
    let n = (x.rem_euclid(8192) * 374761393 + y.rem_euclid(8192) * 668265263 + s * 2147483647) & 0xffff_ffff;
    let n = ((n ^ (n >> 13)) * 1274126177) & 0xffff_ffff;
    ((n ^ (n >> 16)) & 0xffff) as f32 / 65535.
}

/// Three tints of 0..2 in one number a float holds exactly, and half a one more as well: the shader rounds.
pub fn tint(c: [f32; 3]) -> f32 {
    let b = c.map(|x| (x.clamp(0., 1.99) * 127.5).round());
    b[0] + b[1] * 256. + b[2] * 65536.
}

fn tints(t: f32) -> V3 {
    [0, 1, 2].map(|k| (t as u32 >> (8 * k) & 255) as f32 / 127.5)
}

/// Two numbers of 12 bits in one.
fn pair(a: f32, b: f32) -> f32 {
    a.round().clamp(0., 4095.) + b.round().clamp(0., 4095.) * 4096.
}

/// A direction folded onto a square.
pub fn facing(n: V3) -> f32 {
    let l = (n[0].abs() + n[1].abs() + n[2].abs()).max(1e-12);
    let (mut x, mut y) = (n[0] / l, n[2] / l);
    if n[1] < 0. {
        (x, y) = ((1. - y.abs()).copysign(x), (1. - x.abs()).copysign(y));
    }
    pair((x + 1.) * 2047., (y + 1.) * 2047.)
}

/// The direction that `facing` folded.
fn faced(f: f32) -> V3 {
    let f = f as u32;
    let (x, y) = ((f & 4095) as f32 / 2047. - 1., (f >> 12) as f32 / 2047. - 1.);
    let up = 1. - x.abs() - y.abs();
    let under = (-up).max(0.);
    unit([x - under.copysign(x), up, y - under.copysign(y)])
}

/// Layer and lamp, or for a leaf its lot and its size: 0..32 and 0..4.
pub fn spare(x: f32, y: f32) -> f32 {
    pair(x * 128., y * 1024.)
}

#[derive(Default)]
pub struct Skin {
    pub verts: Vec<Vert>,
    /// Triangles that hang together: vertices, and the box that holds them.
    parts: Vec<(Range<usize>, V3, V3)>,
    /// It is a block of the ground: no triangles, but the land they are made of.
    pub bed: Option<land::Bed>,
}

impl Skin {
    pub fn new(verts: Vec<Vert>) -> Skin {
        // Weld by place, to know which triangles bound one solid.
        fn root(up: &mut [usize], mut i: usize) -> usize {
            while up[i] != i {
                up[i] = up[up[i]];
                i = up[i];
            }
            i
        }
        let n = verts.len() / 3;
        let mut up: Vec<usize> = (0..n).collect();
        let mut seen: HashMap<[i32; 3], usize> = HashMap::with_capacity(verts.len());
        for (i, v) in verts.iter().enumerate() {
            let key = at(v).map(|x| (x * 5000.).round() as i32);
            let t = i / 3;
            let other = *seen.entry(key).or_insert(t);
            let (a, b) = (root(&mut up, t), root(&mut up, other));
            up[a.max(b)] = a.min(b);
        }
        let mut order: Vec<(usize, usize)> = (0..n).map(|t| (root(&mut up, t), t)).collect();
        order.sort_unstable();
        let mut skin = Skin { verts: Vec::with_capacity(verts.len()), parts: vec![], bed: None };
        let mut last = usize::MAX;
        for (lot, t) in order {
            if lot != last {
                last = lot;
                let k = skin.verts.len();
                skin.parts.push((k..k, [f32::MAX; 3], [f32::MIN; 3]));
            }
            let part = skin.parts.last_mut().unwrap();
            for v in &verts[t * 3..t * 3 + 3] {
                skin.verts.push(*v);
                for a in 0..3 {
                    part.1[a] = part.1[a].min(v[a]);
                    part.2[a] = part.2[a].max(v[a]);
                }
            }
            part.0.end = skin.verts.len();
        }
        skin
    }

    /// What is left inside the planes, about `shift`. `cap`: the texture layer of the new faces; None leaves
    /// them open (a cask is hollow).
    pub fn cut(&self, planes: &[Plane], cap: Option<f32>, shift: V3) -> Vec<Vert> {
        let mut out = Vec::new();
        for (range, lo, hi) in &self.parts {
            let mid = mul(add(*lo, *hi), 0.5);
            let arm = mul(sub(*hi, *lo), 0.5);
            let mut near = Vec::new();
            let mut lost = false;
            for &(n, d) in planes {
                let (m, r) = (dot(n, mid), dot(n.map(f32::abs), arm));
                lost |= m - r >= d - EPS;
                if m + r > d + EPS {
                    near.push((n, d));
                }
            }
            if lost {
                continue;
            }
            let soup = &self.verts[range.clone()];
            if near.is_empty() {
                out.extend_from_slice(soup);
                continue;
            }
            // Each triangle goes through all the cuts; what it leaves on a cut is the rim of that cut's lid,
            // and a lid goes through the cuts after its own.
            let mut rims: Vec<Vec<V3>> = near.iter().map(|_| Vec::with_capacity(32)).collect();
            let mut poly = Vec::with_capacity(16);
            let mut spare = Vec::with_capacity(16);
            'each: for t in soup.chunks_exact(3) {
                // Up to the first cut that goes through it, it is wholly in another piece or wholly in this one.
                let mut first = near.len();
                for (k, &(n, d)) in near.iter().enumerate() {
                    let f = [dot(n, at(&t[0])) - d, dot(n, at(&t[1])) - d, dot(n, at(&t[2])) - d];
                    if f[0].min(f[1]).min(f[2]) >= -EPS {
                        continue 'each;
                    }
                    if f[0].max(f[1]).max(f[2]) > EPS {
                        first = k;
                        break;
                    }
                }
                if first == near.len() {
                    out.extend_from_slice(t);
                    continue;
                }
                poly.clear();
                poly.extend_from_slice(t);
                if near.iter().zip(&mut rims).skip(first).all(|(&(n, d), rim)| slice(&mut poly, &mut spare, n, d, rim)) {
                    fan(&poly, &mut out);
                }
            }
            let Some(layer) = cap else { continue };
            for k in 0..near.len() {
                poly.clear();
                lid(&rims[k], near[k].0, layer, FRESH, &mut poly);
                if poly.len() > 2 && (k + 1..near.len()).all(|j| slice(&mut poly, &mut spare, near[j].0, near[j].1, &mut rims[j])) {
                    fan(&poly, &mut out);
                }
            }
        }
        move_by(&mut out, shift);
        out
    }

    /// The outside of a part that lost some of its cells: the triangles of its skin wherever a cell still stands
    /// behind them and no channel runs. `sides` are the cuts it had before. The world's own `vertices` close it.
    pub fn worn(&self, sides: &[Plane], cells: &Cells, whole: V3, cap: f32) -> Vec<Vert> {
        if let Some(bed) = &self.bed {
            return bed.worn(sides, cells, whole, cap);
        }
        let (boxes, open) = blocks(cells);
        let mut polys: Vec<Poly> = Vec::new();
        for t in self.verts.chunks_exact(3) {
            let mut p = t.to_vec();
            for v in &mut p {
                for a in 0..3 {
                    v[a] -= whole[a];
                }
            }
            if !sides.iter().all(|&(n, d)| clip(&mut p, n, d)) {
                continue;
            }
            if open {
                polys.push(p);
                continue;
            }
            let (mut lo, mut hi) = ([f32::MAX; 3], [f32::MIN; 3]);
            for v in &p {
                for a in 0..3 {
                    lo[a] = lo[a].min(v[a]);
                    hi[a] = hi[a].max(v[a]);
                }
            }
            for (from, to) in &boxes {
                if (0..3).any(|a| lo[a] >= to[a] - EPS && hi[a] > to[a] + EPS || hi[a] <= from[a] + EPS && lo[a] < from[a] - EPS) {
                    continue;
                }
                let mut q = p.clone();
                let kept = (0..3).all(|a| {
                    let mut n = [0.; 3];
                    n[a] = 1.;
                    let inside = hi[a] <= to[a] || clip(&mut q, n, to[a]);
                    n[a] = -1.;
                    inside && (lo[a] >= from[a] || clip(&mut q, n, -from[a]))
                });
                if kept {
                    polys.push(q);
                }
            }
        }
        let mut out = bored(polys, cells);
        for v in &mut out {
            [v[0], v[1], v[2]] = cells.askew(at(v).into()).to_array();
        }
        bare(cells, whole, None, cap, &mut out);
        out
    }
}

/// What the channels leave of these, as triangles.
fn bored(polys: Vec<Poly>, cells: &Cells) -> Vec<Vert> {
    let tubes: Vec<Vec<Plane>> = cells.channels.iter().map(tube).collect();
    let mut out = Vec::new();
    for mut parts in polys.into_iter().map(|p| vec![p]) {
        for t in &tubes {
            let mut next = Vec::new();
            for p in parts {
                outside(p, t, &mut next);
            }
            parts = next;
        }
        for p in &parts {
            fan(p, &mut out);
        }
    }
    out
}

/// The world's own mesh of a worn part. With a layer for the old outside, all of it; without, the fresh faces.
pub fn bare(cells: &Cells, whole: V3, outer: Option<f32>, cap: f32, out: &mut Vec<Vert>) {
    for (t, fresh) in cells.vertices.chunks_exact(3).zip(cells.exposed.chunks_exact(3)) {
        let fresh = fresh[0] == 1;
        let layer = if fresh { cap } else if let Some(l) = outer { l } else { continue };
        let n = unit(cross(sub(t[2], t[0]), sub(t[1], t[0])));
        let look = tint([if fresh { FRESH } else { 1. }; 3]);
        for p in t {
            out.push(vert(*p, flat(add(*p, whole), n), n, layer, look));
        }
    }
}

/// What set where it had run to has one skin all round, and no edge where one face of it all but goes on in the next.
pub fn cast(cells: &Cells, whole: V3, layer: f32) -> Vec<Vert> {
    let key = |p: &V3| p.map(|x| (x * 512.).round() as i32);
    let side = |t: &[V3]| cross(sub(t[2], t[0]), sub(t[1], t[0]));
    let mut faces: HashMap<[i32; 3], Vec<V3>> = HashMap::new();
    for t in cells.vertices.chunks_exact(3) {
        for p in t { faces.entry(key(p)).or_default().push(side(t)); }
    }
    let mut out = Vec::with_capacity(cells.vertices.len());
    for t in cells.vertices.chunks_exact(3) {
        let n = unit(side(t));
        for p in t {
            let all = faces[&key(p)].iter().filter(|m| dot(n, unit(**m)) > 0.6).fold([0.; 3], |a, m| add(a, *m));
            out.push(vert(*p, flat(add(*p, whole), n), unit(all), layer, tint([1.; 3])));
        }
    }
    out
}

/// Where a blade went through there is a line: the rim of each of its faces, on everything but the face itself.
pub fn line(verts: &mut Vec<Vert>, faces: &[Plane]) {
    for &(n, d) in faces {
        let by = if n[1] + 0.3 * n[0] > 0. { LIT } else { DARK };
        let mut out = Vec::with_capacity(verts.len() + 96);
        let (mut poly, mut spare, mut rim) = (Vec::new(), Vec::new(), Vec::new());
        for t in verts.chunks_exact(3) {
            let f = [0, 1, 2].map(|k| dot(n, at(&t[k])) - d);
            if f[0].max(f[1]).max(f[2]) <= EPS - LINE || f[0].min(f[1]).min(f[2]) >= -0.002 {
                out.extend_from_slice(t);
                continue;
            }
            for (n, d, rimmed) in [(n, d - LINE, false), (n.map(|x| -x), LINE - d, true)] {
                poly.clear();
                poly.extend_from_slice(t);
                rim.clear();
                if slice(&mut poly, &mut spare, n, d, &mut rim) {
                    if rimmed {
                        poly.iter_mut().for_each(|v| v[7] = dim(v[7], by));
                    }
                    fan(&poly, &mut out);
                }
            }
        }
        *verts = out;
    }
}

fn dim(t: f32, by: V3) -> f32 {
    let t = tints(t);
    tint([0, 1, 2].map(|k| t[k] * by[k]))
}

pub fn vert(p: V3, uv: [f32; 2], n: V3, layer: f32, tint: f32) -> Vert {
    [p[0], p[1], p[2], uv[0], uv[1], facing(n), spare(layer, 0.), tint]
}

/// Metres along the two axes the face is not turned to.
pub fn flat(p: V3, n: V3) -> [f32; 2] {
    let m = n.map(f32::abs);
    if m[0] >= m[1] && m[0] >= m[2] {
        [p[2], p[1]]
    } else if m[1] >= m[2] {
        [p[0], p[2]]
    } else {
        [p[0], p[1]]
    }
}

pub fn move_by(verts: &mut [Vert], shift: V3) {
    for v in verts {
        for a in 0..3 {
            v[a] -= shift[a];
        }
    }
}

fn fan(p: &[Vert], out: &mut Vec<Vert>) {
    for k in 1..p.len().saturating_sub(1) {
        out.extend([p[0], p[k], p[k + 1]]);
    }
}

/// A point on the edge from one to the other, with the light and the tint the surface has there.
fn between(a: &Vert, b: &Vert, t: f32) -> Vert {
    let mut v = *a;
    for k in 0..5 {
        v[k] += (b[k] - a[k]) * t;
    }
    let mix = |a: V3, b: V3| add(a, mul(sub(b, a), t));
    if a[5] != b[5] {
        v[5] = facing(mix(faced(a[5]), faced(b[5])));
    }
    if a[7] != b[7] {
        v[7] = tint(mix(tints(a[7]), tints(b[7])));
    }
    v
}

fn clip(p: &mut Poly, n: V3, d: f32) -> bool {
    slice(p, &mut Vec::new(), n, d, &mut Vec::new())
}

/// Keep what is behind the plane. False when nothing is left. `rim` gathers the points that landed on it.
fn slice(p: &mut Poly, out: &mut Poly, n: V3, d: f32, rim: &mut Vec<V3>) -> bool {
    let far = |v: &Vert| dot(n, at(v)) - d;
    let (mut lo, mut hi) = (f32::MAX, f32::MIN);
    for v in p.iter() {
        let f = far(v);
        lo = lo.min(f);
        hi = hi.max(f);
    }
    if hi <= EPS {
        return true;
    }
    if lo >= -EPS {
        return false;
    }
    out.clear();
    let mut a = p[p.len() - 1];
    let mut fa = far(&a);
    for &b in p.iter() {
        let fb = far(&b);
        if (fa < 0.) != (fb < 0.) && fa != 0. && fb != 0. {
            let v = between(&a, &b, fa / (fa - fb));
            rim.push(at(&v));
            out.push(v);
        }
        if fb <= 0. {
            out.push(b);
            if fb == 0. {
                rim.push(at(&b));
            }
        }
        (a, fa) = (b, fb);
    }
    std::mem::swap(p, out);
    p.len() > 2
}

/// The part of a polygon outside a convex tube, in strips.
fn outside(mut p: Poly, tube: &[Plane], out: &mut Vec<Poly>) {
    if tube.iter().any(|&(n, d)| p.iter().all(|v| dot(n, at(v)) >= d - EPS)) {
        out.push(p);
        return;
    }
    for &(n, d) in tube {
        if p.iter().any(|v| dot(n, at(v)) > d + EPS) {
            let mut rest = p.clone();
            if clip(&mut rest, n.map(|x| -x), -d) {
                out.push(rest);
            }
            if !clip(&mut p, n, d) {
                return;
            }
        }
    }
}

/// The same 24 sides the world gives the wall of a channel.
fn tube(c: &world::cells::Channel) -> Vec<Plane> {
    let axis: V3 = c.axis.to_array();
    let u: V3 = c.axis.any_orthonormal_vector().to_array();
    let v = cross(axis, u);
    let step = std::f32::consts::TAU / 24.;
    let cos = (step * 0.5).cos();
    (0..24)
        .map(|k| {
            let (s, b) = ((k as f32 + 0.5) * step).sin_cos();
            let n = sub(add(mul(u, b), mul(v, s)), mul(axis, c.slope * cos));
            (n, dot(n, c.start.to_array()) + c.radius * cos)
        })
        .collect()
}

/// The cells still there, merged into boxes. A box that reaches the rim of the grid goes on for ever that way:
/// straw and tiles stick out of the box a part is weighed as. True: nothing but the channels is missing.
fn blocks(c: &Cells) -> (Vec<(V3, V3)>, bool) {
    if c.even() && c.cells.iter().all(|c| c.left > 0) {
        return (vec![], true);
    }
    let (origin, step): (V3, V3) = (c.origin.to_array(), c.step.to_array());
    let side = |a: usize, k: usize| origin[a] + step[a] * k as f32;
    let out = c.boxes().into_iter().map(|(lo, hi)| (
        std::array::from_fn(|a| if lo[a] == 0 { -1e9 } else { side(a, lo[a]) }),
        std::array::from_fn(|a| if hi[a] == c.n[a] { 1e9 } else { side(a, hi[a]) }),
    ));
    (out.collect(), false)
}

/// The convex face the points on a cut span, seen clockwise from outside.
fn lid(rim: &[V3], n: V3, layer: f32, bright: f32, out: &mut Poly) {
    if rim.len() < 3 {
        return;
    }
    let u = unit(if n[0].abs() < 0.7 { cross([1., 0., 0.], n) } else { cross([0., 1., 0.], n) });
    let v = cross(n, u);
    let mut all: Vec<(f32, f32, V3)> = rim.iter().map(|&p| (dot(p, u), dot(p, v), p)).collect();
    all.sort_unstable_by(|a, b| a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)));
    // Two that are all but one would make a corner between them look like none.
    let mut pts: Vec<(f32, f32, V3)> = Vec::with_capacity(all.len());
    for p in all {
        if pts.iter().rev().take_while(|q| p.0 - q.0 < EPS).all(|q| (p.1 - q.1).abs() >= EPS) {
            pts.push(p);
        }
    }
    let turn = |a: &(f32, f32, V3), b: &(f32, f32, V3), c: &(f32, f32, V3)| (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0);
    let mut hull: Vec<(f32, f32, V3)> = Vec::new();
    for round in 0..2 {
        let floor = hull.len() + 1;
        for k in 0..pts.len() {
            let p = if round == 0 { pts[k] } else { pts[pts.len() - 1 - k] };
            while hull.len() > floor && turn(&hull[hull.len() - 2], &hull[hull.len() - 1], &p) <= 1e-7 {
                hull.pop();
            }
            hull.push(p);
        }
        hull.pop();
    }
    if hull.len() < 3 {
        return;
    }
    let look = tint([bright; 3]);
    out.extend(hull.iter().rev().map(|&(_, _, p)| vert(p, flat(p, n).map(|x| x * 1.6 + 1.), n, layer, look)));
}

/// Break one flat cut into a few that lean a little, so the end of a plank is a splinter, not a saw cut.
/// `deep` is the most it eats into the piece, `wide` the half size of the face.
pub fn splinter(plane: Plane, mid: V3, wide: f32, deep: f32, times: i64, seed: i64, out: &mut Vec<Plane>) {
    let (n, _) = plane;
    let u = unit(if n[0].abs() < 0.7 { cross([1., 0., 0.], n) } else { cross([0., 1., 0.], n) });
    let v = cross(n, u);
    for k in 0..times {
        let a = (k as f32 + hash(seed, k, 211)) * std::f32::consts::TAU / times as f32;
        let lean = deep / wide.max(0.02) * (0.25 + 0.75 * hash(seed, k, 212));
        let m = unit(add(n, mul(add(mul(u, a.cos()), mul(v, a.sin())), lean.min(1.6))));
        let p = sub(mid, mul(n, deep * 0.35 * hash(seed, k, 213)));
        out.push((m, dot(m, p)));
    }
    out.push(plane);
}

// ── lumps: what breaks off the ground or off something without a look of its own ──

pub struct Maker {
    pub out: Vec<Vert>,
}

impl Maker {
    /// A flat four-sided face, turned away from `from`.
    fn face(&mut self, p: [V3; 4], uv: [[f32; 2]; 4], layer: f32, from: V3, bright: f32) {
        let mut n = cross(sub(p[2], p[0]), sub(p[1], p[0]));
        let mid = mul(add(add(p[0], p[1]), p[2]), 1. / 3.);
        let flip = dot(n, sub(mid, from)) < 0.;
        if flip {
            n = n.map(|x| -x);
        }
        let (n, look) = (unit(n), tint([bright; 3]));
        for k in if flip { [0, 2, 1, 0, 3, 2] } else { [0, 1, 2, 0, 2, 3] } {
            if k == 3 && p[2] == p[3] {
                // A triangle: the second half is nothing.
                self.out.truncate(self.out.len() - self.out.len() % 3);
                break;
            }
            self.out.push(vert(p[k], uv[k], n, layer, look));
        }
        let whole = self.out.len() - self.out.len() % 3;
        self.out.truncate(whole);
    }

    /// Shapes._member: a beam with its edges off, its ends torn.
    pub fn member(&mut self, size: V3, layer: f32, cap: f32, bevel: f32, warp: f32, torn: f32, v: i64) {
        let ax = (0..3).fold(0, |m, a| if size[a] > size[m] { a } else { m });
        let (u, w) = ((ax + 1) % 3, (ax + 2) % 3);
        let h = size.map(|x| x * 0.5);
        let thin = h[u].min(h[w]);
        let b = bevel.min(thin * 0.45);
        let ring = [[h[u], h[w] - b], [h[u] - b, h[w]], [-h[u] + b, h[w]], [-h[u], h[w] - b], [-h[u], -h[w] + b], [-h[u] + b, -h[w]], [h[u] - b, -h[w]], [h[u], -h[w] + b]];
        let cuts = ((size[ax] / 0.7) as i64).clamp(1, 4);
        let slide = [hash(v, ax as i64, 81) * 2., hash(v, ax as i64, 82) * 2.];
        let rows: Vec<[V3; 8]> = (0..=cuts)
            .map(|i| {
                let t = i as f32 / cuts as f32;
                let sway = 2. * warp.min(thin * 0.2);
                let off = [(hash(i, v, 83) - 0.5) * sway, (hash(i, v, 84) - 0.5) * sway];
                std::array::from_fn(|k| {
                    let mut p = [0.; 3];
                    p[u] = ring[k][0] + off[0];
                    p[w] = ring[k][1] + off[1];
                    p[ax] = -h[ax] + size[ax] * t;
                    if torn > 0. && (i == 0 || i == cuts) {
                        p[ax] *= 1. - torn * 2. * hash(k as i64 * 3 + i, v, 85);
                    }
                    p
                })
            })
            .collect();
        let mut walk = 0.;
        for k in 0..8 {
            let n = (k + 1) % 8;
            let wide = f32::hypot(ring[n][0] - ring[k][0], ring[n][1] - ring[k][1]);
            for i in 0..cuts as usize {
                let (y0, y1) = (rows[i][k][ax] + slide[0], rows[i + 1][k][ax] + slide[0]);
                let (a, b) = (walk + slide[1], walk + wide + slide[1]);
                self.face([rows[i][k], rows[i + 1][k], rows[i + 1][n], rows[i][n]], [[y0, a], [y1, a], [y1, b], [y0, b]], layer, [0.; 3], if k % 2 == 0 { 1.32 } else { 1. });
            }
            walk += wide;
        }
        for row in [&rows[0], &rows[cuts as usize]] {
            let mut mid = [0.; 3];
            mid[ax] = row.iter().map(|p| p[ax]).sum::<f32>() / 8.;
            let uv = |p: V3| [p[u] * 1.6 + 1., p[w] * 1.6 + 1.];
            for k in 0..8 {
                let (p, q) = (row[k], row[(k + 1) % 8]);
                self.face([mid, p, q, q], [uv(mid), uv(p), uv(q), uv(q)], cap, [0.; 3], 1.);
            }
        }
    }

    /// Shapes._block: a stone, each side in nine, its edges knocked off.
    pub fn block(&mut self, size: V3, layer: f32, rough: f32, soft: f32, v: i64) {
        let h = size.map(|x| x * 0.5);
        let small = h[0].min(h[1]).min(h[2]);
        let put = |p: V3| -> V3 {
            let k = p.map(|x| (x * 3.).round() as i64);
            let long = dot(p, p).sqrt();
            let t = soft * (long - 1.) / 0.732;
            let key = k[0] + k[1] * 9 + k[2] * 81;
            std::array::from_fn(|a| (p[a] + (p[a] / long * 1.18 - p[a]) * t) * h[a] + (hash(key, v, 101 + a as i64) - 0.5) * 2. * rough * small)
        };
        for ax in 0..3 {
            let (u, w) = ((ax + 1) % 3, (ax + 2) % 3);
            for s in [-1., 1.] {
                for i in 0..3 {
                    for j in 0..3 {
                        let pts: [V3; 4] = [[0, 0], [1, 0], [1, 1], [0, 1]].map(|c| {
                            let mut p = [0.; 3];
                            p[ax] = s;
                            p[u] = (i + c[0]) as f32 / 1.5 - 1.;
                            p[w] = (j + c[1]) as f32 / 1.5 - 1.;
                            put(p)
                        });
                        let uv = pts.map(|q| [q[u] + ax as f32 * 0.37, q[w] + s * 0.3 + v as f32 * 0.21]);
                        let rim = if i == 1 && j == 1 { 1. } else { 1.1 };
                        self.face(pts, uv, layer, [0.; 3], rim * (0.9 + 0.18 * hash(i + j * 3 + ax as i64 * 9, v + s as i64, 104)));
                    }
                }
            }
        }
    }

    /// Shapes._log, without the roots.
    pub fn log(&mut self, r: f32, tall: f32, side: f32, cap: f32, bump: f32, v: i64) {
        let n = if r > 0.12 { 10 } else { 7 };
        let cuts = ((tall / 0.45) as i64).clamp(1, 6);
        let turn = std::f32::consts::TAU / n as f32;
        let put = |i: i64, k: i64| -> V3 {
            let k = k % n;
            let (s, c) = (turn * k as f32).sin_cos();
            let rr = r * (1. + (hash(k, v, 121) - 0.5) * bump * 1.4 + (hash(i * 13 + k, v, 122) - 0.5) * bump);
            [c * rr, (i as f32 / cuts as f32 - 0.5) * tall, s * rr]
        };
        for k in 0..n {
            let (u0, u1) = (turn * r * k as f32, turn * r * (k + 1) as f32);
            for i in 0..cuts {
                let p = [put(i, k), put(i + 1, k), put(i + 1, k + 1), put(i, k + 1)];
                let (y0, y1) = (p[0][1], p[1][1]);
                self.face(p, [[u0, -y0], [u0, -y1], [u1, -y1], [u1, -y0]], side, [0., (y0 + y1) * 0.5, 0.], 1.);
            }
            for i in [0, cuts] {
                let (a, b) = (put(i, k), put(i, k + 1));
                let uv = |p: V3| [p[0] / (r * 2.1) + 1., p[2] / (r * 2.1) + 1.];
                self.face([[0., a[1], 0.], a, b, b], [[1., 1.], uv(a), uv(b), uv(b)], cap, [0.; 3], 1.1);
            }
        }
    }

    /// What floats in a vessel, and the one cell every voxel is drawn with (side 1, about its middle).
    pub fn plate(&mut self, half: [f32; 2], round: bool) {
        let up = [0., 1., 0.];
        let mut put = |p: V3| self.out.push(vert(p, [p[0], p[2]], up, 0., tint([1.; 3])));
        if round {
            for k in 0..12 {
                let (a, b) = ((k as f32 * 0.5236).sin_cos(), ((k + 1) as f32 * 0.5236).sin_cos());
                for q in [(0., 0.), a, b] {
                    put([q.1 * half[0], 0., q.0 * half[0]]);
                }
            }
        } else {
            for c in [[-1., -1.], [1., -1.], [1., 1.], [-1., -1.], [1., 1.], [-1., 1.]] {
                put([c[0] * half[0], 0., c[1] * half[1]]);
            }
        }
    }

    pub fn cube(&mut self) {
        for ax in 0..3 {
            for s in [-0.5, 0.5] {
                let p = [[-0.5, -0.5], [0.5, -0.5], [0.5, 0.5], [-0.5, 0.5]].map(|c| {
                    let mut p = [0.; 3];
                    p[ax] = s;
                    p[(ax + 1) % 3] = c[0];
                    p[(ax + 2) % 3] = c[1];
                    p
                });
                self.face(p, [[0.; 2]; 4], 0., [0.; 3], 1.);
            }
        }
    }
}
