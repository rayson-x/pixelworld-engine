//! The skin of a block a blade cut out of the ground, or of a clod a field tore out of it: the land as it was drawn
//! while it lay there, on the same grid by the same heights, so that a hillside that slides off is the same hillside.
//! What breaks off it shows what was inside.
use super::*;
use world::shear::{Patch, Sod, RING};
use world::stuff::Table;
use world::things::{Shape, Thing};

/// The texture layer that says: this is the old surface. The shader draws it as it draws the ground. Its tint
/// says how much grew there, how green it was, and how wet. On every face of the block u is how far it lies
/// under the edge above it, and v how charred the land was.
const LAND: f32 = 31.;
/// Metres the land beside the block may stand over the cut and still be open: `world::shear` leaves that much.
const THIN: f32 = 0.1;
const FAR: f32 = 1e6;
/// Metres: broken earth is in facets no longer than this, whose corners stand so far out of the face at the most.
const GRAIN: f32 = 0.28;
const ROUGH: f32 = 0.1;
/// Metres. The land on a clod does not end in an edge: it bends down from so far inside and so much lower, reaches out
/// over the broken sides by up to so much, in points no further apart than this, and hangs from there as broken earth
/// or, at the most, as what grows on it: of that the shader draws the blades. The sides end lower by `UNDER`.
const BENDS: f32 = 0.05;
const OVER: f32 = 0.13;
const TOOTH: f32 = 0.13;
const LIP: f32 = 0.06;
const HANGS: f32 = 0.18;
const UNDER: f32 = 0.11;
/// How uneven it is where something grows: metres, and how far its light turns.
const TUSSOCK: f32 = 0.035;
const LEANS: f32 = 0.12;
/// The land on a clod follows the one plane its shape ends in there, and lies off that by so many metres at the most: what
/// is drawn is where it can be touched. Where the ground fell away beside it, that was the side of a hole, not land.
const OFF: f32 = 0.08;
/// How light broken stuff is that drinks: it was darker in there than its dried face is.
const DARK: f32 = 1.;
/// Metres. Where the land is an older cut and a blade goes along that again, no further off than this, it is one and the
/// same face: the top of what lies under it, and over it there is nothing.
const SAME: f32 = 0.01;
const UP: V3 = [0., 1., 0.];
const DOWN: V3 = [0., -1., 0.];

/// From where to where there is something in a column, in the heights of the world. `FAR` up or down: as far as
/// the surface, or the cut, lets it.
type Runs = Vec<[f32; 2]>;

pub struct Bed {
    patch: Arc<Patch>,
    /// What the thing had of each column when it was whole.
    whole: Vec<Runs>,
    /// The bottom and the top of the cells it had there. Past them there was only air.
    ends: Vec<[f32; 2]>,
    /// Where its middle was.
    home: V3,
    under: Plane,
    /// How light it is inside.
    tone: f32,
    /// It is a clod, and has nothing of the above but the land and the place.
    clod: Option<Clod>,
}

/// A clod as its shape has it, in the frame of the whole.
struct Clod {
    /// Of each side the plane, and the corners in it.
    sides: Vec<(Plane, Vec<V3>)>,
    /// Which of them stood for the surface: none, where it broke off below that.
    top: Option<usize>,
    /// That surface in the world it lay in.
    lid: Plane,
}

fn smooth(a: f32, b: f32, x: f32) -> f32 {
    let t = ((x - a) / (b - a)).clamp(0., 1.);
    t * t * (3. - 2. * t)
}

/// Whether a plane goes along a triangle of the land.
fn along(t: &[V3; 3], (n, d): Plane) -> bool {
    t.iter().all(|&p| (dot(n, p) - d).abs() < SAME)
}

/// The way a triangle looks: from there it goes round clockwise.
fn front(t: &[V3; 3]) -> V3 {
    unit(cross(sub(t[2], t[0]), sub(t[1], t[0])))
}

/// Which column of its lattice a place of the thing's own frame is over.
fn over(c: &Cells, x: f32, z: f32) -> Option<[usize; 2]> {
    let (i, k) = ((x - c.origin.x) / c.step.x, (z - c.origin.z) / c.step.z);
    (i >= 0. && k >= 0. && i < c.n[0] as f32 && k < c.n[2] as f32).then_some([i as usize, k as usize])
}

/// The live cells over each other in a column, bottom and top of each lot, in the thing's own frame.
fn lots(c: &Cells, [x, z]: [usize; 2]) -> Runs {
    let mut out: Runs = Vec::new();
    for y in (0..c.n[1]).filter(|y| c.cells[x + c.n[0] * (y + c.n[1] * z)].left > 0) {
        let [lo, hi] = [y, y + 1].map(|y| c.origin.y + c.step.y * y as f32);
        match out.last_mut().filter(|r| r[1] > lo - 1e-3) {
            Some(r) => r[1] = hi,
            None => out.push([lo, hi]),
        }
    }
    out
}

/// Of a thing a blade or a field took out of the ground just now, or of a clod that parted just now.
pub fn of(th: &Thing, t: &Table) -> Option<Skin> {
    let sod = th.sod.as_ref()?;
    let tone = FRESH + (DARK - FRESH) * smooth(0.02, 0.12, t.get(th.place.stuff).soak);
    let bed = match (sod.top, &th.shape) {
        (Some((n, d)), Shape::Hull(hull)) => {
            let at = th.whole.at;
            let sides: Vec<(Plane, Vec<V3>)> = hull.faces.iter().zip(&hull.planes).map(|(f, &(n, d))| {
                let n = n.to_array();
                ((n, d + dot(n, at)), f.iter().map(|p| add(p.to_array(), at)).collect())
            }).collect();
            let (lid, d) = ((n, d), d - dot(n, sod.home));
            let top = sides.iter().position(|s| dot(s.0 .0, n) > 0.9999 && (s.0 .1 - d).abs() < 2e-3);
            Bed { patch: sod.patch.clone(), whole: vec![], ends: vec![], home: sod.home, under: (DOWN, FAR), tone, clod: Some(Clod { sides, top, lid }) }
        }
        _ => Bed { tone, ..Bed::new(sod, th.cells.as_ref()?, add(sod.home, th.whole.at)) },
    };
    Some(Skin { bed: Some(bed), ..Skin::default() })
}

impl Bed {
    /// `at`: where the middle of what has these cells was.
    fn new(s: &Sod, c: &Cells, at: V3) -> Bed {
        let p = &s.patch;
        let mut bed = Bed {
            patch: p.clone(), whole: vec![], ends: vec![], home: s.home,
            under: (p.up.map(|x| -x), -dot(p.up, p.at)),
            tone: FRESH,
            clod: None,
        };
        for (i, &[lo, hi]) in s.own.iter().enumerate() {
            let [x, z] = bed.middle(i);
            // Where another stuff of the block lay on it or under it, it ends level. Else at the surface, and at the cut.
            bed.whole.push(if lo > hi { vec![] } else {
                vec![[if lo > bed.level(x, z) + 0.02 { lo } else { -FAR }, if hi < p.high[i] - 0.02 { hi } else { FAR }]]
            });
            let own = over(c, x - at[0], z - at[2]).map(|at| lots(c, at)).unwrap_or_default();
            bed.ends.push([own.first().map_or(FAR, |r| r[0] + at[1]), own.last().map_or(-FAR, |r| r[1] + at[1])]);
        }
        bed
    }

    fn middle(&self, i: usize) -> [f32; 2] {
        let p = &self.patch;
        [(i % p.n[0]) as i32 + p.corner[0], (i / p.n[0]) as i32 + p.corner[1]].map(|k| (k as f32 + 0.5) * p.cell)
    }

    /// How high the cut stands.
    fn level(&self, x: f32, z: f32) -> f32 {
        let (n, d) = self.under;
        (d - n[0] * x - n[2] * z) / n[1]
    }

    /// Four columns about a place, and how far between them it is.
    fn about(&self, x: f32, z: f32) -> ([usize; 4], [f32; 2]) {
        let p = &self.patch;
        let g = [x / p.cell - 0.5 - p.corner[0] as f32, z / p.cell - 0.5 - p.corner[1] as f32];
        let i: [usize; 2] = std::array::from_fn(|a| (g[a].max(0.) as usize).min(p.n[a] - 2));
        let at = i[0] + p.n[0] * i[1];
        ([at, at + 1, at + p.n[0], at + p.n[0] + 1], std::array::from_fn(|a| (g[a] - i[a] as f32).clamp(0., 1.)))
    }

    /// `ground_y` of world.gdshaderinc: how high the land was. On a clod, how high it lies on that.
    fn lie(&self, x: f32, z: f32) -> f32 {
        let (i, f) = self.about(x, z);
        let h = i.map(|i| self.patch.high[i]);
        let span = h.iter().fold(f32::MIN, |m, x| m.max(*x)) - h.iter().fold(f32::MAX, |m, x| m.min(*x));
        let step = if i.iter().all(|&i| self.patch.bare[i]) { 0. } else { smooth(0.25, 0.6, span) };
        let [u, v] = f.map(|f| f + (smooth(0.3, 0.7, f) - f) * step);
        let y = (h[0] + (h[1] - h[0]) * u) * (1. - v) + (h[2] + (h[3] - h[2]) * u) * v;
        self.clod.as_ref().map_or(y, |c| {
            let (n, d) = c.lid;
            let flat = (d - n[0] * x - n[2] * z) / n[1];
            y.clamp(flat - OFF, flat + OFF)
        })
    }

    /// A corner of the picture's grid.
    fn corner(&self, x: f32, z: f32) -> Vert {
        let y = self.lie(x, z);
        let around = |e: f32| [self.lie(x - e, z), self.lie(x + e, z), self.lie(x, z - e), self.lie(x, z + e)];
        let near = around(0.12);
        let edge = around(0.3).into_iter().fold(y, f32::max);
        let (i, [u, v]) = self.about(x, z);
        let g = i.map(|i| self.patch.grown[i]);
        let grown: [f32; 4] = std::array::from_fn(|k| (g[0][k] + (g[1][k] - g[0][k]) * u) * (1. - v) + (g[2][k] + (g[3][k] - g[2][k]) * u) * v);
        vert([x, y, z], [edge - y, grown[3]], unit([near[0] - near[1], 0.24, near[2] - near[3]]), LAND, tint([grown[0], grown[1], grown[2]]))
    }

    /// What there is of each column in what is left of the block: `whole` is where that has its middle in it.
    fn runs(&self, cells: &Cells, whole: V3) -> Vec<Runs> {
        let at = add(self.home, whole);
        (0..self.whole.len()).map(|i| {
            let Some(&[lo, hi]) = self.whole[i].first() else { return vec![] };
            let ([x, z], [low, high]) = (self.middle(i), self.ends[i]);
            let own = over(cells, x - at[0], z - at[2]).map(|at| lots(cells, at)).unwrap_or_default();
            own.into_iter().map(|r| r.map(|y| y + at[1])).map(|[a, b]| {
                [if a < low + 0.01 { lo } else { a.max(lo) }, if b > high - 0.01 { hi } else { b.min(hi) }]
            }).collect()
        }).collect()
    }

    /// The land on a clod, and its broken sides from the rim of that down.
    fn torn(&self, clod: &Clod, cap: f32) -> Vec<Vert> {
        let mut out = Vec::new();
        let rims = clod.top.map_or_else(|| vec![vec![]; clod.sides.len()], |top| self.lawn(clod, top, cap, &mut out));
        for (k, &((n, _), ref own)) in clod.sides.iter().enumerate().filter(|s| Some(s.0) != clod.top) {
            let mut face = own.clone();
            // Where it ends at the surface it ends as the land does, and not in a line.
            if let Some(((up, d), rim)) = clod.top.map(|top| clod.sides[top].0).zip(Some(&rims[k])).filter(|r| r.1.len() > 1) {
                let high = |p: &V3| (dot(up, *p) - d).abs() < 1e-4;
                let m = face.len();
                if let (Some(k), 2) = ((0..m).find(|&k| high(&face[k]) && high(&face[(k + 1) % m])), face.iter().filter(|p| high(p)).count()) {
                    face.rotate_left(k);
                    let way = sub(face[1], face[0]);
                    let mut edge = rim.clone();
                    edge.sort_unstable_by(|a, b| dot(*a, way).total_cmp(&dot(*b, way)));
                    straight(&mut edge);
                    edge.extend_from_slice(&face[2..]);
                    face = edge;
                }
            }
            ears(face, n, |t| self.rough(t, cap, &mut out));
        }
        out
    }

    /// The land on top of a clod, as far as its sides, and where it meets each of them. It ends in no line: its rim is
    /// ragged and hangs over, with what grows on it, or as the broken earth it is.
    fn lawn(&self, clod: &Clod, top: usize, cap: f32, out: &mut Vec<Vert>) -> Vec<Vec<V3>> {
        let side = self.patch.cell * 0.5;
        let own = &clod.sides[top].1;
        let mid = mul(own.iter().fold([0.; 3], |m, &p| add(m, p)), 1. / own.len() as f32);
        // By the place alone, so that it is the same for both sides that meet there.
        let way = |p: V3| unit([p[0] - mid[0], 0., p[2] - mid[2]]);
        let rim_at = |p: V3| sub(p, add(mul(way(p), BENDS), mul(UP, 0.6 * BENDS)));
        let hem = |p: V3| {
            let [x, y, _] = grit(mul(add(p, self.home), 2.));
            add(p, sub(mul(way(p), OVER * (0.45 + 0.9 * x).clamp(0., 1.)), mul(UP, OVER * (0.55 + 0.45 * y))))
        };
        let mut rims = vec![vec![]; clod.sides.len()];
        let span = |a: usize| {
            let own = clod.sides[top].1.iter().map(|p| p[a] + self.home[a]);
            let (lo, hi) = own.fold((f32::MAX, f32::MIN), |(lo, hi), x| (lo.min(x), hi.max(x)));
            (((lo - 0.15) / side).floor() as i32, ((hi + 0.15) / side).ceil() as i32)
        };
        let ((x0, x1), (z0, z1)) = (span(0), span(2));
        let wide = (x1 - x0 + 1) as usize;
        let mut grid: Vec<Vert> = (z0..=z1).flat_map(|z| (x0..=x1).map(move |x| (x, z))).map(|(x, z)| {
            let mut v = self.corner(x as f32 * side, z as f32 * side);
            let (g, much) = (grit(at(&v)), smooth(0.1, 0.5, tints(v[7])[0]));
            v[1] += TUSSOCK * much * (g[1] - 0.5);
            v[5] = facing(unit(add(faced(v[5]), mul([g[0], 0., g[2]], LEANS * much))));
            v
        }).collect();
        move_by(&mut grid, self.home);
        let others = || clod.sides.iter().map(|s| s.0).enumerate().filter(move |s| s.0 != top);
        let (mut f, mut spare, mut rim, mut on) = (Vec::new(), Vec::new(), Vec::new(), Vec::new());
        for i in (0..grid.len() - wide).filter(|i| i % wide + 1 < wide) {
            for t in [[i, i + 1, i + wide], [i + 1, i + wide + 1, i + wide]] {
                f.clear();
                f.extend(t.map(|k| grid[k]));
                rim.clear();
                if others().all(|(_, (n, d))| slice(&mut f, &mut spare, n, d, &mut rim)) {
                    on.clear();
                    on.resize(f.len(), 0u64);
                    for (k, (n, d)) in others() {
                        for (v, on) in f.iter().zip(&mut on).filter(|(v, _)| (dot(n, at(v)) - d).abs() < 1e-4) {
                            rims[k].push(at(v));
                            *on |= 1 << k;
                        }
                    }
                    // Where it was, before it bends.
                    let was: Vec<V3> = f.iter().map(at).collect();
                    for (v, _) in f.iter_mut().zip(&on).filter(|(_, &on)| on > 0) {
                        let p = at(v);
                        v[..3].copy_from_slice(&rim_at(p));
                        v[5] = facing(unit(add(faced(v[5]), mul(way(p), 0.35))));
                    }
                    fan(&f, out);
                    for (a, b) in (0..f.len()).map(|a| (a, (a + 1) % f.len())).filter(|&(a, b)| on[a] & on[b] > 0) {
                        let grows = [a, b].iter().all(|&k| tints(f[k][7])[0] > 0.3);
                        let long = sub(was[b], was[a]);
                        let teeth = (dot(long, long).sqrt() / TOOTH).ceil().max(1.);
                        // Of each place on the line: where the land ends flat, how far it reaches, how far it hangs.
                        let mut last: Option<[Vert; 4]> = None;
                        for k in 0..=teeth as usize {
                            let t = k as f32 / teeth;
                            let mut inner = between(&f[a], &f[b], t);
                            let p = add(was[a], mul(long, t));
                            let (way, tip) = (way(p), hem(p));
                            let low = sub(tip, add(mul(way, 0.02), mul(UP, if grows { HANGS } else { LIP })));
                            let next = if grows {
                                let of = |p: V3, deep: f32, char: f32, up: f32| {
                                    let mut v = inner;
                                    v[..3].copy_from_slice(&p);
                                    (v[3], v[4], v[5]) = (deep, char, facing(unit(add(way, mul(UP, up)))));
                                    v
                                };
                                // Under nought: only what grows there is to be seen.
                                let hangs = -1. - inner[4];
                                [inner, of(tip, 0.05, inner[4], 0.8), of(tip, 0., hangs, 0.3), of(low, HANGS, hangs, 0.)]
                            } else {
                                let of = |p: V3, up: f32| self.fresh(add(p, self.home), unit(add(way, mul(UP, up))), cap);
                                inner = of(at(&inner), 1.5);
                                [inner, of(tip, 0.6), of(tip, 0.6), of(low, 0.)]
                            };
                            if let Some(last) = last {
                                fan(&vec![next[0], last[0], last[1], next[1]], out);
                                fan(&vec![next[2], last[2], last[3], next[3]], out);
                            }
                            last = Some(next);
                        }
                    }
                }
            }
        }
        rims
    }

    /// Broken earth is not smooth: it is in small facets, whose corners stand out of the face by what the place of each
    /// has, none of them at the surface, and there they end under what hangs over them. So the edges two faces share stay
    /// shut.
    /// `t`: anticlockwise from outside.
    fn rough(&self, t: [V3; 3], cap: f32, out: &mut Vec<Vert>) {
        let long = [0, 1, 2].map(|k| { let e = sub(t[(k + 1) % 3], t[k]); dot(e, e) });
        let k = (0..3).fold(0, |m, k| if long[k] > long[m] { k } else { m });
        if long[k] > GRAIN * GRAIN {
            let (a, b, c) = (t[k], t[(k + 1) % 3], t[(k + 2) % 3]);
            let mid = mul(add(a, b), 0.5);
            self.rough([a, mid, c], cap, out);
            self.rough([mid, b, c], cap, out);
            return;
        }
        let q = t.map(|p| {
            let g = add(p, self.home);
            let deep = self.lie(g[0], g[2]) - g[1];
            add(add(g, mul(grit(g), ROUGH * smooth(0.02, 0.2, deep))), mul(UP, UNDER * (smooth(0., 0.35, deep) - 1.)))
        });
        let n = unit(cross(sub(q[1], q[0]), sub(q[2], q[0])));
        out.extend([q[0], q[2], q[1]].map(|q| self.fresh(q, n, cap)));
    }

    /// What there is of a flat face inside: nothing over the land, and nothing where that goes along it.
    fn under(&self, f: Poly, plane: Plane, mut put: impl FnMut(&Poly)) {
        let side = self.patch.cell * 0.5;
        let span = |a: usize| {
            let (lo, hi) = f.iter().fold((f32::MAX, f32::MIN), |(lo, hi), v| (lo.min(v[a]), hi.max(v[a])));
            (lo / side).floor() as i32..(hi / side).ceil() as i32
        };
        let mut parts = Vec::new();
        let mut whole = true;
        for (x, z) in span(2).flat_map(|z| span(0).map(move |x| (x, z))) {
            let [a, b, c, d] = [(x, z), (x + 1, z), (x, z + 1), (x + 1, z + 1)].map(|(x, z)| {
                let (x, z) = (x as f32 * side, z as f32 * side);
                [x, self.lie(x, z), z]
            });
            for t in [[a, b, c], [b, d, c]] {
                let mut p = f.clone();
                if !(0..3).all(|k| { let m = unit(cross(UP, sub(t[(k + 1) % 3], t[k]))); clip(&mut p, [m[0], 0., m[2]], m[0] * t[k][0] + m[2] * t[k][2]) }) {
                    continue;
                }
                let up = front(&t);
                let high = p.iter().any(|v| dot(up, sub(at(v), t[0])) > EPS);
                if along(&t, plane) || high && !clip(&mut p, up, dot(up, t[0])) {
                    whole = false;
                    continue;
                }
                whole &= !high;
                parts.push(p);
            }
        }
        if whole { put(&f) } else { parts.iter().for_each(put) }
    }

    /// All of its faces, in the frame of the whole. `later`: the cuts it got since, in the world it lay in.
    pub fn faces(&self, cells: Option<(&Cells, V3)>, later: &[Plane], cap: f32) -> Vec<Vert> {
        if let Some(clod) = &self.clod {
            return self.torn(clod, cap);
        }
        let p = &*self.patch;
        let now = cells.map(|(c, whole)| self.runs(c, whole));
        let runs = now.as_ref().unwrap_or(&self.whole);
        let (nx, nz, side) = (p.n[0], p.n[1], p.cell * 0.5);
        // The column each square of the grid goes with: its own, or beyond the edge of the block, where the land
        // falls away, the next one. The wall of a cliff stands out over the column at its foot.
        let goes = |x: usize, z: usize| -> Option<usize> {
            let (i, k) = (x / 2, z / 2);
            let own = i + nx * k;
            if p.of[own] {
                return Some(own);
            }
            let [a, b] = self.middle(own);
            if p.high[own] - self.level(a, b) > THIN {
                return None;
            }
            let (u, v) = (i + x % 2 * 2 - 1, k + z % 2 * 2 - 1);
            [(u, k), (i, v), (u, v)].map(|(i, k)| i + nx * k).into_iter().find(|&j| p.of[j])
        };
        let (first, last) = (2 * RING - 2, [2 * (nx - RING) + 2, 2 * (nz - RING) + 2]);
        let place = |x: usize, z: usize| [(p.corner[0] as f32 * 2. + x as f32) * side, (p.corner[1] as f32 * 2. + z as f32) * side];
        let wide = last[0] - first + 1;
        let grid: Vec<Vert> = (first..=last[1]).flat_map(|z| (first..=last[0]).map(move |x| (x, z))).map(|(x, z)| {
            let [x, z] = place(x, z);
            self.corner(x, z)
        }).collect();
        let spot = |x: usize, z: usize| &grid[x - first + wide * (z - first)];
        let mut out = Vec::new();
        let left = |f: &mut Poly| later.iter().all(|&(n, d)| clip(f, n, d));
        let mut face = |f: &mut Poly, n: V3, back: bool| {
            if !left(f) {
                return;
            }
            for k in 1..f.len().saturating_sub(1) {
                let (a, b) = if back { (k + 1, k) } else { (k, k + 1) };
                out.extend([0, a, b].map(|k| self.fresh(at(&f[k]), n, cap)));
            }
        };
        let mut old = Vec::new();
        for z in first..last[1] {
            for x in first..last[0] {
                let Some(col) = goes(x, z) else { continue };
                if runs[col].is_empty() {
                    continue;
                }
                let (a, b, c, d) = (spot(x, z), spot(x + 1, z), spot(x, z + 1), spot(x + 1, z + 1));
                for &[lo, hi] in &runs[col] {
                    for t in [[*a, *b, *c], [*b, *d, *c]] {
                        let mut f = t.to_vec();
                        let tri = t.map(|v| at(&v));
                        if clip(&mut f, self.under.0, self.under.1) && (hi == FAR || clip(&mut f, UP, hi)) && (lo == -FAR || clip(&mut f, DOWN, -lo))
                            && later.iter().all(|&(n, d)| if along(&tri, (n, d)) { dot(n, front(&tri)) > 0. } else { clip(&mut f, n, d) }) {
                            fan(&f, &mut old);
                        }
                        // Level faces lie under what of the surface is higher.
                        for (y, back) in [(hi, false), (lo, true)] {
                            let mut f = t.to_vec();
                            if y.abs() < FAR && clip(&mut f, DOWN, -y) {
                                f.iter_mut().for_each(|v| v[1] = y);
                                if clip(&mut f, self.under.0, self.under.1) {
                                    face(&mut f, if back { DOWN } else { UP }, back);
                                }
                            }
                        }
                        // So does the cut.
                        let mut f = t.to_vec();
                        if clip(&mut f, self.under.0, self.under.1) {
                            f.iter_mut().for_each(|v| v[1] = self.level(v[0], v[2]));
                            if (hi == FAR || clip(&mut f, UP, hi)) && (lo == -FAR || clip(&mut f, DOWN, -lo)) {
                                face(&mut f, self.under.0, true);
                            }
                        }
                    }
                }
                // Walls where the next square has nothing at that height.
                for (dx, dz) in [(1i32, 0i32), (-1, 0), (0, 1), (0, -1)] {
                    let next = goes((x as i32 + dx) as usize, (z as i32 + dz) as usize);
                    if next == Some(col) {
                        continue;
                    }
                    let beside = next.map_or(&[][..], |j| &runs[j][..]);
                    let mid = [x as f32 + 0.5 + 0.5 * dx as f32, z as f32 + 0.5 + 0.5 * dz as f32];
                    let ends = [-0.5, 0.5].map(|s| at(spot((mid[0] + s * dz as f32) as usize, (mid[1] - s * dx as f32) as usize)));
                    let foot = ends.map(|q| q[1].min(self.level(q[0], q[2]))).into_iter().fold(f32::MAX, f32::min) - 1.;
                    for [lo, hi] in without(&runs[col], beside) {
                        let low = |q: V3| vert([q[0], foot, q[2]], [0.; 2], UP, 0., 0.);
                        let mut f = vec![vert(ends[0], [0.; 2], UP, 0., 0.), vert(ends[1], [0.; 2], UP, 0., 0.), low(ends[1]), low(ends[0])];
                        if clip(&mut f, self.under.0, self.under.1) && (hi == FAR || clip(&mut f, UP, hi)) && (lo == -FAR || clip(&mut f, DOWN, -lo)) {
                            face(&mut f, [dx as f32, 0., dz as f32], false);
                        }
                    }
                }
            }
        }
        move_by(&mut old, self.home);
        old.append(&mut out);
        old
    }

    /// What is left of it, in its own frame: `sides` are the cuts it had, of which some came after it was made.
    pub fn worn(&self, sides: &[Plane], cells: &Cells, whole: V3, cap: f32) -> Vec<Vert> {
        if let Some(clod) = &self.clod {
            let mut all = self.torn(clod, cap);
            if cells.vertices.is_empty() {
                move_by(&mut all, whole);
                return all;
            }
            // Something was shot out of it: from here on it is worn like anything else.
            let own = |&(n, d): &Plane| clod.sides.iter().any(|s| dot(s.0 .0, n) > 0.9999 && (s.0 .1 - d - dot(n, whole)).abs() < 2e-3);
            let later: Vec<Plane> = sides.iter().copied().filter(|s| !own(s)).collect();
            return Skin::new(all).worn(&later, cells, whole, cap);
        }
        let home = add(self.home, whole);
        let lay = |(n, d): Plane| (n, d + dot(n, home));
        let later: Vec<Plane> = sides.iter().copied().filter(|&s| !self.knows(s, cells, whole)).map(lay).collect();
        let mut left = self.faces(Some((cells, whole)), &later, cap);
        move_by(&mut left, whole);
        let mut out = bored(left.chunks_exact(3).map(|t| t.to_vec()).collect(), cells);
        // The faces of those cuts, and the walls of what was shot through it, are the world's own, as far as they lie
        // under the land.
        let inner = out.len();
        for (t, _) in cells.vertices.chunks_exact(3).zip(cells.exposed.chunks_exact(3)).filter(|(_, e)| e[0] == 1) {
            let n = front(&[t[0], t[1], t[2]]);
            if !self.knows((n, dot(n, t[0])), cells, whole) {
                let (n, d) = lay((n, dot(n, t[0])));
                let cut = later.iter().copied().find(|s| dot(s.0, n) > 0.9999 && (s.1 - d).abs() < SAME).unwrap_or((n, d));
                let f = t.iter().map(|&p| vert(add(p, home), [0.; 2], n, cap, 0.)).collect();
                self.under(f, cut, |f| fan(&f.iter().map(|v| self.fresh(at(v), n, cap)).collect::<Vec<_>>(), &mut out));
            }
        }
        move_by(&mut out[inner..], whole);
        out
    }

    /// A place on a face inside: how far under the surface it is is written on it.
    fn fresh(&self, q: V3, n: V3, cap: f32) -> Vert {
        vert(sub(q, self.home), [(self.lie(q[0], q[2]) - q[1]).max(0.), 0.], n, cap, tint([self.tone; 3]))
    }

    /// Is this one of the sides its cells end at, or the cut that made the block? Then `faces` knows of it.
    fn knows(&self, (n, d): Plane, cells: &Cells, whole: V3) -> bool {
        if dot(n, self.under.0) > 0.9999 {
            return (d + dot(n, add(whole, self.home)) - self.under.1).abs() < 0.01;
        }
        let Some(a) = (0..3).find(|&a| n[a].abs() > 0.9999) else { return false };
        let k = (d * n[a].signum() - cells.origin[a]) / cells.step[a];
        (k - k.round()).abs() * cells.step[a] < 0.01
    }
}

/// Leave out of a line what lies in it all but a few millimetres, and what is there twice.
fn straight(line: &mut Vec<V3>) {
    let mut k = 1;
    while k + 1 < line.len() {
        let (a, b) = (line[k - 1], line[k + 1]);
        let (way, to) = (sub(b, a), sub(line[k], a));
        let off = sub(to, mul(way, dot(to, way) / dot(way, way).max(1e-9)));
        if dot(off, off) < 1.6e-5 { line.remove(k); } else { k += 1; }
    }
}

/// A flat outline as triangles, the best shaped of them first, with no corners but its own. `n`: the side it is seen
/// from, where it goes round anticlockwise.
fn ears(mut p: Vec<V3>, n: V3, mut put: impl FnMut([V3; 3])) {
    let turn = |a: V3, b: V3, c: V3| dot(cross(sub(b, a), sub(c, a)), n);
    while p.len() > 2 {
        let m = p.len();
        let at = |k: usize| [p[(k + m - 1) % m], p[k % m], p[(k + 1) % m]];
        let worth = |k: usize| {
            let [a, b, c] = at(k);
            let area = turn(a, b, c);
            let shut = (2..m - 1).map(|j| p[(k + j) % m]).any(|q| turn(a, b, q) > -1e-7 && turn(b, c, q) > -1e-7 && turn(c, a, q) > -1e-7);
            if area < 1e-7 || shut { 0. } else { area / [(a, b), (b, c), (c, a)].map(|(a, b)| dot(sub(a, b), sub(a, b))).into_iter().fold(0., f32::max) }
        };
        let (k, good) = (0..m).map(|k| (k, worth(k))).fold((m, 0.), |best, k| if k.1 > best.1 { k } else { best });
        if good > 0. {
            put(at(k));
            p.remove(k);
        } else {
            // Nothing but corners in one line: the flattest of them is none.
            let k = (0..m).min_by(|&a, &b| { let flat = |k| { let [a, b, c] = at(k); turn(a, b, c).abs() }; flat(a).total_cmp(&flat(b)) }).unwrap();
            p.remove(k);
        }
    }
}

/// Which way a place on broken earth stands out, and how far, 1 at the most: from one place to the next without a jump.
fn grit(p: V3) -> V3 {
    const WAVE: f32 = 0.27;
    let q = p.map(|x| x / WAVE);
    let (i, f) = (q.map(|x| x.floor() as i64), q.map(|x| smooth(0., 1., x - x.floor())));
    [0, 1, 2].map(|a| {
        (0..8).map(|c: i64| {
            let bit = [c & 1, c >> 1 & 1, c >> 2];
            let part: f32 = (0..3).map(|k| if bit[k] == 1 { f[k] } else { 1. - f[k] }).product();
            part * (2. * hash(i[0] + bit[0] + 131 * (i[1] + bit[1]), i[2] + bit[2], 301 + a) - 1.)
        }).sum()
    })
}

/// What of these there is no counterpart of in those.
fn without(these: &[[f32; 2]], those: &[[f32; 2]]) -> Runs {
    let mut out = these.to_vec();
    for &[lo, hi] in those {
        out = out.into_iter().flat_map(|[a, b]| [[a, b.min(lo)], [a.max(hi), b]]).filter(|r| r[1] - r[0] > 0.01).collect();
    }
    out
}
