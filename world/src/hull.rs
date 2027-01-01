//! A convex piece, in its own axes about its centre of mass. A plane leaves one more
//! face on each side. All other faces keep their winding when clipped.
use crate::things::Shape;
use rapier3d::math::Vector as V;
use std::f32::consts::{PI, TAU};
use std::sync::OnceLock;

/// Metres. Treat a cut through a corner as going through that same corner on every face.
pub(crate) const EPS: f32 = 1e-6;
const SIDES: usize = 24;
/// A block is given by so many points at the most.
pub const POINTS: usize = 64;
/// Metres. Points no farther than this from a face lie in it.
const FLAT: f32 = 5e-4;

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Hull {
    /// Counter-clockwise seen from outside.
    pub faces: Vec<Vec<V>>,
    /// Of each face the normal, and normal · point for all of it.
    pub planes: Vec<(V, f32)>,
    /// The box that just holds it.
    pub low: V,
    pub high: V,
    /// Half of the least box about its centre that does.
    pub half: [f32; 3],
    pub volume: f32,
    pub surface: f32,
    #[serde(skip)]
    seen: Seen,
}

/// Only work out the properties of a cut that somebody actually uses.
#[derive(Clone, Default)]
struct Seen {
    projection: OnceLock<Option<V>>,
    solid: OnceLock<Option<rapier3d::prelude::SharedShape>>,
    tips: OnceLock<Vec<(V, f32)>>,
    vertices: OnceLock<Vec<V>>,
    areas: OnceLock<Vec<V>>,
    fronts: OnceLock<[f32; 3]>,
}

impl std::fmt::Debug for Seen {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str("..")
    }
}

impl PartialEq for Seen {
    fn eq(&self, _: &Seen) -> bool {
        true
    }
}

pub struct Split {
    /// Negative side first. Each piece and its middle in the old frame.
    pub halves: [(Hull, V); 2],
    pub area: f32,
    /// The new face of the negative side, still in the old frame.
    pub section: Vec<V>,
}

/// Keep the part at normal · point <= distance.
pub fn clip(poly: &[V], normal: V, distance: f32) -> Vec<V> {
    clipped(poly, normal, distance, |_| {})
}

fn clipped(poly: &[V], normal: V, distance: f32, on_plane: impl FnMut(V)) -> Vec<V> {
    let mut out = Vec::with_capacity(poly.len() + 1);
    clip_into(poly, normal, distance, &mut out, on_plane);
    out
}

pub(crate) fn clip_into(poly: &[V], normal: V, distance: f32, out: &mut Vec<V>, mut on_plane: impl FnMut(V)) {
    out.clear();
    let Some(&last) = poly.last() else { return };
    let side = |p: V| {
        let d = normal.dot(p) - distance;
        if d.abs() <= EPS {
            0.
        } else {
            d
        }
    };
    let (mut a, mut da) = (last, side(last));
    for &b in poly {
        let db = side(b);
        if da * db < 0.0 {
            // Work from the nearer end whichever way we walked the edge.
            let p = if da.abs() < db.abs() {
                a + (b - a) * (da / (da - db))
            } else if db.abs() < da.abs() {
                b + (a - b) * (db / (db - da))
            } else {
                (a + b) * 0.5
            };
            out.push(p);
            on_plane(p);
        }
        if db <= 0.0 {
            out.push(b);
            if db == 0.0 {
                on_plane(b);
            }
        }
        (a, da) = (b, db);
    }
}

/// A point on a cut, unless it is one of them already.
fn meet(section: &mut Vec<V>, p: V) {
    if !section.iter().any(|&q| p.distance_squared(q) <= EPS * EPS) {
        section.push(p);
    }
}

/// Every point of a convex section is on the rim. Wind them about a point inside it. None: they span no face.
fn wind(section: &mut [V], normal: V) -> Option<()> {
    if section.len() < 3 {
        return None;
    }
    let mid = section.iter().copied().sum::<V>() / section.len() as f32;
    let u = normal.try_normalize()?.any_orthonormal_vector();
    let v = normal.cross(u);
    let angle = |p: V| crate::math::atan2((p - mid).dot(v), (p - mid).dot(u));
    // atan2 is much dearer than comparing the keys. Equal angles still
    // keep their original order, including on very thin cuts.
    let mut keyed: Vec<_> = section.iter().map(|&p| (angle(p), p)).collect();
    keyed.sort_by(|a, b| a.0.total_cmp(&b.0));
    for (p, (_, q)) in section.iter_mut().zip(keyed) { *p = q; }
    Some(())
}

/// Area times outward normal. Use the whole loop, even if the first three points line up.
pub fn area_vector(face: &[V]) -> V {
    let Some((&a, rest)) = face.split_first() else { return V::ZERO };
    rest.windows(2).map(|edge| (edge[0] - a).cross(edge[1] - a)).sum::<V>() * 0.5
}

impl Hull {
    pub fn of(shape: &Shape) -> Self {
        let mut faces = Vec::new();
        match shape {
            Shape::Hull(h) => return (**h).clone(),
            Shape::Box { half } => {
                let [x, y, z] = [V::X * half[0], V::Y * half[1], V::Z * half[2]];
                for (n, u, v) in [(x, y, z), (y, z, x), (z, x, y)] {
                    faces.push(vec![n - u - v, n + u - v, n + u + v, n - u + v]);
                    faces.push(vec![-n - u - v, -n - u + v, -n + u + v, -n + u - v]);
                }
            }
            Shape::Rod { r, half } => {
                let mut bottom = ring(*r, -*half);
                let top = ring(*r, *half);
                band(&mut faces, &bottom, &top);
                bottom.reverse();
                faces.extend([bottom, top]);
            }
            Shape::Ball { r } => {
                let pole = V::Y * *r;
                let mut lower = Vec::new();
                for j in 1..SIDES / 2 {
                    let (height, radius) = crate::math::sin_cos(TAU * j as f32 / SIDES as f32 - PI * 0.5);
                    let upper = ring(radius * *r, height * *r);
                    if j == 1 {
                        for i in 0..SIDES {
                            faces.push(vec![-pole, upper[(i + 1) % SIDES], upper[i]]);
                        }
                    } else {
                        band(&mut faces, &lower, &upper);
                    }
                    lower = upper;
                }
                for i in 0..SIDES {
                    faces.push(vec![pole, lower[i], lower[(i + 1) % SIDES]]);
                }
            }
        }
        Self::measure(faces).0
    }

    /// Each triangle makes a tetrahedron with the old origin. Its middle is the average
    /// of the four corners. Use signed volumes as the origin may be outside a new piece.
    fn measure(mut faces: Vec<Vec<V>>) -> (Self, V) {
        let wide = |p: V| rapier3d::na::Vector3::new(p.x as f64, p.y as f64, p.z as f64);
        let mut six = 0.0;
        let mut weighted = wide(V::ZERO);
        let mut surface = 0.0;
        for face in &faces {
            let Some((&a, rest)) = face.split_first() else { continue };
            surface += area_vector(face).length();
            let a = wide(a);
            for edge in rest.windows(2) {
                let (b, c) = (wide(edge[0]), wide(edge[1]));
                let v = a.dot(&b.cross(&c));
                six += v;
                weighted += (a + b + c) * v;
            }
        }
        let centre = if six > 0.0 {
            let c = weighted / (4.0 * six);
            V::new(c.x as f32, c.y as f32, c.z as f32)
        } else {
            V::ZERO
        };
        let (mut low, mut high) = (V::INFINITY, V::NEG_INFINITY);
        for p in faces.iter_mut().flatten() {
            *p -= centre;
            (low, high) = (low.min(*p), high.max(*p));
        }
        let mut planes = Vec::with_capacity(faces.len());
        faces.retain(|f| {
            let n = area_vector(f).normalize_or_zero();
            // A cut grazing a corner can round two of its vertices to
            // the same point. A zero normal would reject every cell
            // when the plane is inset, leaving no cells to carry mass.
            if n == V::ZERO { return false; }
            planes.push((n, f.iter().map(|p| n.dot(*p)).fold(f32::NEG_INFINITY, f32::max)));
            true
        });
        let half = high.max(-low).to_array();
        (Hull { faces, planes, low, high, half, volume: (six / 6.0) as f32, surface, seen: Seen::default() }, centre)
    }

    /// The least convex block round some points, about its own centre of mass, and where that is. None when they
    /// span no room, or are more than `POINTS`.
    pub fn around(points: &[V]) -> Option<(Self, V)> {
        let faces = wrap(points)?;
        Some(Self::measure(faces)).filter(|(h, c)| h.volume > 0. && c.is_finite())
    }

    /// A box or a rod that narrows towards its top. `top`: what is left there of its width along x and along z, 0..1;
    /// for a rod the first of them. Nothing along one is a ridge, along both a point.
    pub fn tapered(shape: &Shape, top: [f32; 2]) -> (Self, V) {
        let [x, y, z] = shape.half();
        let [tx, tz] = top.map(|t| t.clamp(0., 1.));
        let (rim, left) = match shape {
            Shape::Rod { r, .. } => (ring(*r, 0.), V::new(tx, 0., tx)),
            _ => ([(-x, z), (x, z), (x, -z), (-x, -z)].map(|(x, z)| V::new(x, 0., z)).to_vec(), V::new(tx, 0., tz)),
        };
        let mut low: Vec<V> = rim.iter().map(|p| *p - V::Y * y).collect();
        let high: Vec<V> = rim.iter().map(|p| *p * left + V::Y * y).collect();
        let mut faces = Vec::new();
        band(&mut faces, &low, &high);
        low.reverse();
        faces.extend([low, high]);
        // Where it narrows to nothing corners fall together, and a face with too few of them is none.
        for face in &mut faces {
            face.dedup();
            while face.len() > 1 && face.first() == face.last() {
                face.pop();
            }
        }
        faces.retain(|f| f.len() > 2);
        Self::measure(faces)
    }

    /// Its sides, the widest first: which way each looks, how far out it lies, and its faces. Faces that turn away from
    /// the widest of them by no more than `give` metres are one side, as those of a round thing are; it lies as far out
    /// as they do on the whole.
    fn sides(&self, give: f32) -> Vec<(V, f32, Vec<usize>)> {
        let wide: Vec<f32> = self.faces.iter().map(|f| area_vector(f).length()).collect();
        let mut left: Vec<usize> = (0..wide.len()).filter(|&i| self.planes[i].0 != V::ZERO).collect();
        left.sort_by(|&a, &b| wide[b].total_cmp(&wide[a]));
        let mut out = Vec::new();
        while let Some(&first) = left.first() {
            let (n, d) = self.planes[first];
            let (mut area, mut back, mut own) = (0., 0., Vec::new());
            left.retain(|&i| {
                let depths = || self.faces[i].iter().map(|p| d - n.dot(*p));
                if self.planes[i].0.dot(n) < 0.5 || depths().any(|x| x > give) { return true; }
                area += wide[i];
                back += wide[i] * depths().sum::<f32>() / self.faces[i].len() as f32;
                own.push(i);
                false
            });
            out.push((n, d - back / area, own));
        }
        out
    }

    /// Walls so thick, one behind each side, each with its place; and what they leave: the room in the middle, if
    /// there is one. A side none of whose skin is left when its turn comes lies within the walls beside it.
    pub fn walls(&self, thick: f32) -> (Vec<(Self, V)>, Option<(Self, V)>) {
        let (mut room, mut at) = (self.clone(), V::ZERO);
        let mut walls = Vec::new();
        for (n, d, own) in self.sides(thick) {
            let bare = own.iter().map(|&i| self.planes[i]).any(|(m, far)| {
                room.faces.iter().zip(&room.planes).any(|(f, p)| {
                    p.0.dot(m) > 0.9999 && (p.1 + m.dot(at) - far).abs() < 1e-3 && area_vector(f).length() > 1e-3
                })
            });
            if !bare { continue; }
            let d = d - thick - n.dot(at);
            if let Some(cut) = room.split(n, d) {
                let [(inner, x), (wall, y)] = cut.halves;
                walls.push((wall, at + y));
                room = inner;
                at += x;
            } else if room.faces.iter().flatten().all(|p| n.dot(*p) >= d - EPS) {
                // All that was left lies in this wall.
                walls.push((room, at));
                return (walls, None);
            }
        }
        (walls, Some((room, at)))
    }

    /// The point of it nearest to one outside; one inside is itself.
    pub fn nearest(&self, p: V) -> V {
        let (mut best, mut least) = (p, f32::INFINITY);
        let mut try_at = |q: V| {
            let far = p.distance_squared(q);
            if far < least {
                (best, least) = (q, far);
            }
        };
        for (face, &(n, d)) in self.faces.iter().zip(&self.planes) {
            let over = n.dot(p) - d;
            if over <= 0. {
                continue;
            }
            // On the face right under it, or on its rim.
            let foot = p - n * over;
            let mut on = true;
            let mut a = face[face.len() - 1];
            for &b in face {
                let side = b - a;
                if side.cross(foot - a).dot(n) < 0. {
                    on = false;
                    try_at(a + side * ((foot - a).dot(side) / side.length_squared()).clamp(0., 1.));
                }
                a = b;
            }
            if on {
                try_at(foot);
            }
        }
        best
    }

    /// The same point belongs to several faces. Only rotate it once when
    /// updating broad-phase bounds. Keep the original coordinates, not
    /// the slightly inset ones used for collision detection.
    pub(crate) fn vertices(&self) -> &[V] {
        self.seen.vertices.get_or_init(|| {
            let mut points = Vec::with_capacity(self.faces.len() * 2);
            for &p in self.faces.iter().flatten() {
                if !points.contains(&p) { points.push(p); }
            }
            points
        })
    }

    /// As the motion library is to see it. None: too thin a shaving for it.
    pub(crate) fn solid(&self) -> Option<rapier3d::prelude::SharedShape> {
        self.seen.solid.get_or_init(|| crate::facet::shape(self)).clone()
    }

    /// Across every edge and point so sharp that its faces, moved out, would meet far from it: a plane that touches
    /// it there.
    pub(crate) fn tips(&self) -> &[(V, f32)] {
        self.seen.tips.get_or_init(|| {
            let mut out: Vec<(V, f32)> = Vec::new();
            for (i, &(n, _)) in self.planes.iter().enumerate() {
                for &(m, d) in self.planes[..i].iter().filter(|p| p.0.dot(n) < -0.5) {
                    let across = (n + m).normalize_or_zero();
                    let meet = self.faces[i].iter().any(|p| m.dot(*p) > d - FLAT);
                    if meet && across != V::ZERO && out.iter().all(|q| q.0.dot(across) < 0.999) {
                        out.push((across, self.faces.iter().flatten().map(|p| across.dot(*p)).fold(f32::NEG_INFINITY, f32::max)));
                    }
                }
            }
            out
        })
    }

    pub fn contains(&self, p: V, margin: f32) -> bool {
        self.planes.iter().all(|&(n, d)| n.dot(p) <= d + margin + EPS)
    }

    /// The stretch of a line from `p` along `d` that runs inside it.
    pub(crate) fn along(&self, p: V, d: V) -> Option<(f32, f32)> {
        let (mut from, mut to) = (f32::NEG_INFINITY, f32::INFINITY);
        for &(n, far) in &self.planes {
            let (gap, fast) = (far - n.dot(p), n.dot(d));
            if fast.abs() < 1e-6 {
                if gap < 0. {
                    return None;
                }
            } else if fast > 0. {
                to = to.min(gap / fast);
            } else {
                from = from.max(gap / fast);
            }
        }
        (from <= to).then_some((from, to))
    }

    /// Square metres of it seen along a direction, and along each of its axes.
    pub(crate) fn shown(&self, d: V) -> f32 {
        0.5 * self.areas().iter().map(|a| a.dot(d).abs()).sum::<f32>()
    }

    /// Square metres seen along each local axis. The water and
    /// wind tests use the same projections throughout a piece's life.
    pub(crate) fn fronts(&self) -> [f32; 3] {
        *self.seen.fronts.get_or_init(|| [self.shown(V::X), self.shown(V::Y), self.shown(V::Z)])
    }

    /// Outward normals times face areas in the block's own frame.
    /// Reused as it turns in air or in a stream.
    pub(crate) fn areas(&self) -> &[V] {
        self.seen.areas.get_or_init(|| self.faces.iter().map(|f| area_vector(f)).collect())
    }

    /// What of it lies behind all these planes, about its own middle, and where that is. None: nothing.
    pub(crate) fn behind(&self, planes: &[(V, f32)]) -> Option<(Self, V)> {
        let mut faces = self.faces.clone();
        for &(n, d) in planes {
            // Most faces survive a cut untouched. Preserve both winding and
            // the order in which on-plane points enter the new section.
            let (mut inner, mut outer) = (false, false);
            let mut section = Vec::new();
            faces.retain_mut(|face| {
                let (mut lo, mut hi) = (f32::INFINITY, f32::NEG_INFINITY);
                for &p in face.iter() {
                    let distance = n.dot(p) - d;
                    lo = lo.min(distance);
                    hi = hi.max(distance);
                }
                inner |= lo < -EPS;
                outer |= hi > EPS;
                if hi < -EPS { return true; }
                if lo > EPS { return false; }
                *face = clipped(face, n, d, |p| meet(&mut section, p));
                face.len() >= 3
            });
            if !outer { continue; }
            if !inner { return None; }
            wind(&mut section, n)?;
            faces.push(section);
        }
        Some(Self::measure(faces)).filter(|(h, c)| h.volume > 0. && c.is_finite())
    }

    /// Plane normal · point = distance in this piece's frame. A touch leaves it whole.
    pub fn split(&self, normal: V, distance: f32) -> Option<Split> {
        let points = || self.faces.iter().flatten().map(|&p| normal.dot(p) - distance);
        if !points().any(|d| d < -EPS) || !points().any(|d| d > EPS) {
            return None;
        }
        let (mut left, mut right, mut section) = (Vec::new(), Vec::new(), Vec::new());
        for face in &self.faces {
            let a = clipped(face, normal, distance, |p| meet(&mut section, p));
            let b = clip(face, -normal, -distance);
            if a.len() >= 3 {
                left.push(a);
            }
            if b.len() >= 3 {
                right.push(b);
            }
        }
        wind(&mut section, normal)?;
        let area = area_vector(&section).length();
        left.push(section.clone());
        right.push(section.iter().rev().copied().collect());
        let halves = [Self::measure(left), Self::measure(right)];
        if area > 0.0 && halves.iter().all(|(h, c)| h.volume > 0.0 && c.is_finite()) {
            Some(Split { halves, area, section })
        } else {
            None
        }
    }
}

fn ring(r: f32, y: f32) -> Vec<V> {
    (0..SIDES)
        .map(|i| {
            let (x, z) = crate::math::sin_cos(TAU * i as f32 / SIDES as f32);
            V::new(x * r, y, z * r)
        })
        .collect()
}

fn band(faces: &mut Vec<Vec<V>>, bottom: &[V], top: &[V]) {
    for i in 0..bottom.len() {
        let j = (i + 1) % bottom.len();
        faces.push(vec![bottom[i], bottom[j], top[j], top[i]]);
    }
}

mod nearby;
mod wrap;
use wrap::wrap;

/// Faces that lie in one plane but for a hair are one. Together they stay closed: they part only along edges both
/// sides already share.
fn flatten(faces: Vec<Vec<usize>>, at: &[V]) -> Vec<Vec<V>> {
    let round = |f: &[usize]| f.iter().map(|&i| at[i]).collect::<Vec<V>>();
    fn sides(f: &[usize]) -> impl Iterator<Item = (usize, usize)> + '_ {
        f.iter().copied().zip(f.iter().copied().cycle().skip(1))
    }
    // Two triangles per vertex at most. Each directed edge has exactly one owner.
    let mut over = [[u8::MAX; POINTS]; POINTS];
    for (i, f) in faces.iter().enumerate() {
        for (a, b) in sides(f) { over[a][b] = i as u8; }
    }
    let ups: Vec<V> = faces.iter().map(|f| area_vector(&round(f))).collect();
    let mut order: Vec<usize> = (0..faces.len()).collect();
    order.sort_by(|&a, &b| ups[b].length_squared().total_cmp(&ups[a].length_squared()));
    let mut lot = vec![usize::MAX; faces.len()];
    let mut out = Vec::new();
    for seed in order {
        if lot[seed] != usize::MAX {
            continue;
        }
        let n = ups[seed].normalize_or_zero();
        let d = n.dot(at[faces[seed][0]]);
        let mut own = vec![seed];
        lot[seed] = seed;
        let mut k = 0;
        while k < own.len() {
            for (a, b) in sides(&faces[own[k]]) {
                let next = over[b][a] as usize;
                if next == u8::MAX as usize { continue; }
                if lot[next] == usize::MAX && ups[next].dot(n) > 0. && faces[next].iter().all(|&i| (n.dot(at[i]) - d).abs() <= FLAT) {
                    lot[next] = seed;
                    own.push(next);
                }
            }
            k += 1;
        }
        // What of their edges has another lot on the other side goes round them all.
        let edge: Vec<(usize, usize)> = own.iter().flat_map(|&f| sides(&faces[f]))
            .filter(|&(a, b)| over[b][a] == u8::MAX || lot[over[b][a] as usize] != seed).collect();
        let mut rim = Vec::with_capacity(edge.len());
        let mut next = edge[0].0;
        for _ in 0..edge.len() {
            rim.push(next);
            let Some(e) = edge.iter().find(|e| e.0 == next) else { break };
            next = e.1;
        }
        let whole = next == edge[0].0 && rim.len() == edge.len() && (1..rim.len()).all(|i| !rim[..i].contains(&rim[i]));
        if whole {
            out.push(round(&rim));
        } else {
            out.extend(own.iter().map(|&f| round(&faces[f])));
        }
    }
    out
}
