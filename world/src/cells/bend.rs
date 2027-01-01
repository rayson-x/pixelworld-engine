//! A block in a field that pulls its parts apart must carry the difference
//! inside itself. Where a section cannot pass it on, the block parts there:
//! rule 6 inside one thing, weighed on the planes of its lattice.
use super::{xyz, AXES};
use crate::holds::MUD;
use crate::things::ThingId;
use crate::World;
use rapier3d::math::Vector as V;

/// Cells of the blocks in the air that are tried in one step of the world.
const ROUND: usize = 1500;

/// What one plane of the lattice has to pass on, and the section it has to do it with.
#[derive(Clone, Copy, Default)]
struct Section {
    area: f32,
    middle: V,
    /// Second moments of the section about its middle, along the two axes that lie in it.
    spread: [f32; 2],
    reach: [f32; 2],
}

fn solve(m: [[f32; 3]; 3], v: V) -> V {
    let det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
        + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    if det.abs() < 1e-9 {
        return V::ZERO;
    }
    let col = |k: usize| {
        let mut a = m;
        for (row, x) in a.iter_mut().zip([v.x, v.y, v.z]) {
            row[k] = x;
        }
        a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0])
            + a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0])
    };
    V::new(col(0), col(1), col(2)) / det
}

impl World {
    /// Every loose block of cells that a field reaches, once in a round: a round begins with a look at the
    /// ground (`again`) when the last one is through. `ROUND` cells in one step, and on from there in the
    /// next, so that the more there is in the air the longer it takes to part, and no step is the heavy one.
    pub(crate) fn bend(&mut self, again: bool) {
        let mut queue = std::mem::take(&mut self.ground.land.bending);
        if again && queue.is_empty() {
            queue.extend(self.things.iter().filter(|th| th.free && !th.spent && th.cells.is_some() && th.body.is_some()).map(|th| th.id));
            queue.reverse();
        }
        let mut left = ROUND;
        while left > 0 {
            let Some(id) = queue.pop() else { break };
            left = left.saturating_sub(self.bend_one(id).max(1));
        }
        self.ground.land.bending = queue;
    }

    /// The cells it had to look at.
    fn bend_one(&mut self, id: ThingId) -> usize {
        let Some(th) = self.things.get(id).filter(|th| th.free && !th.spent && th.body.is_some()) else { return 0 };
        let Some(grid) = th.cells.as_ref() else { return 0 };
        let live: Vec<usize> = (0..grid.cells.len()).filter(|&i| grid.cells[i].left > 0).collect();
        if live.len() < 2 {
            return grid.cells.len();
        }
        let looked = grid.cells.len();
        let body = th.body.unwrap();
        let s = self.table.get(th.place.stuff);
        let per_unit = th.mass() / grid.units() as f32;
        let spin = V::from(self.bodies.spin(body));
        let (mut at, mut pull, mut kg) = (Vec::with_capacity(live.len()), Vec::with_capacity(live.len()), Vec::with_capacity(live.len()));
        let mut any = false;
        for &i in &live {
            let r = grid.centre(i);
            let p = V::from(th.to_world(r.into()));
            let v = V::from(th.vel) + spin.cross(p - V::from(th.pos));
            let a = self.fields.at(p.into(), v.into(), s.magnetic);
            any |= a != [0.; 3];
            at.push(r);
            pull.push(V::from(th.turned_back(a)));
            kg.push(per_unit * f32::from(grid.cells[i].left));
        }
        if !any {
            return looked;
        }
        // What a rigid body does with these pulls takes none of its strength.
        let mass: f32 = kg.iter().sum();
        let middle = at.iter().zip(&kg).map(|(&r, &m)| r * m).sum::<V>() / mass;
        let mean = pull.iter().zip(&kg).map(|(&a, &m)| a * m).sum::<V>() / mass;
        let own = V::new(
            grid.step.y * grid.step.y + grid.step.z * grid.step.z,
            grid.step.x * grid.step.x + grid.step.z * grid.step.z,
            grid.step.x * grid.step.x + grid.step.y * grid.step.y,
        ) / 12.;
        let (mut turn, mut inertia) = (V::ZERO, [[0f32; 3]; 3]);
        for k in 0..live.len() {
            let d = at[k] - middle;
            turn += d.cross(pull[k]) * kg[k];
            for (x, row) in inertia.iter_mut().enumerate() {
                for (y, cell) in row.iter_mut().enumerate() {
                    *cell += kg[k] * (if x == y { d.length_squared() + own[x] } else { 0. } - d[x] * d[y]);
                }
            }
        }
        let spun = solve(inertia, turn);
        let strain: Vec<V> = (0..live.len()).map(|k| (pull[k] - mean - spun.cross(at[k] - middle)) * kg[k]).collect();

        let strength = s.strong * 1000. * (1. - MUD * th.place.wet(&self.table).min(1.));
        let mut worst: Option<(f32, usize, usize, f32)> = None;
        for axis in 0..3 {
            let n = grid.n[axis];
            if n < 2 {
                continue;
            }
            let (b, c) = ((axis + 1) % 3, (axis + 2) % 3);
            let face = grid.step[b] * grid.step[c];
            // Force and moment about the origin of everything from each layer up.
            let mut above = vec![(V::ZERO, V::ZERO); n + 1];
            let mut sections = vec![Section::default(); n];
            let mut span = vec![[f32::MAX, f32::MIN, f32::MAX, f32::MIN]; n];
            let mut second = vec![[0f32; 2]; n];
            for (k, &i) in live.iter().enumerate() {
                let layer = xyz(i, grid.n)[axis];
                above[layer].0 += strain[k];
                above[layer].1 += at[k].cross(strain[k]);
                let cell = grid.cells[i];
                if layer + 1 < n && cell.bonds & (1 << axis) != 0 {
                    let stride = [1, grid.n[0], grid.n[0] * grid.n[1]][axis];
                    let w = face * f32::from(cell.left.min(grid.cells[i + stride].left)) / 255.;
                    let q = at[k] + AXES[axis] * (0.5 * grid.step[axis]);
                    let sec = &mut sections[layer + 1];
                    sec.area += w;
                    sec.middle += q * w;
                    second[layer + 1][0] += w * q[b] * q[b];
                    second[layer + 1][1] += w * q[c] * q[c];
                    let e = &mut span[layer + 1];
                    *e = [e[0].min(q[b]), e[1].max(q[b]), e[2].min(q[c]), e[3].max(q[c])];
                }
            }
            for layer in (0..n).rev() {
                let up = above[layer + 1];
                above[layer].0 += up.0;
                above[layer].1 += up.1;
            }
            for plane in 1..n {
                let mut sec = sections[plane];
                if sec.area <= 0. {
                    continue;
                }
                sec.middle /= sec.area;
                let e = span[plane];
                sec.spread = [
                    second[plane][0] - sec.area * sec.middle[b] * sec.middle[b] + sec.area * grid.step[b] * grid.step[b] / 12.,
                    second[plane][1] - sec.area * sec.middle[c] * sec.middle[c] + sec.area * grid.step[c] * grid.step[c] / 12.,
                ];
                sec.reach = [
                    (e[1] - sec.middle[b]).max(sec.middle[b] - e[0]) + 0.5 * grid.step[b],
                    (e[3] - sec.middle[c]).max(sec.middle[c] - e[2]) + 0.5 * grid.step[c],
                ];
                let (force, about) = above[plane];
                let moment = about - sec.middle.cross(force);
                let along = force.dot(AXES[axis]);
                let across = (force - AXES[axis] * along).length();
                // Pulled apart, and bent about each of the two axes lying in the section.
                let tension = along / sec.area + moment[c].abs() * sec.reach[0] / sec.spread[0].max(1e-9) + moment[b].abs() * sec.reach[1] / sec.spread[1].max(1e-9);
                let shear = across / sec.area
                    + moment[axis].abs() * crate::math::hypot(sec.reach[0], sec.reach[1]) / (sec.spread[0] + sec.spread[1]).max(1e-9);
                let load = tension.max(shear) / strength.max(1.);
                if load > 1. && worst.is_none_or(|w| load > w.0) {
                    worst = Some((load, axis, plane, sec.area));
                }
            }
        }
        let Some((_, axis, plane, area)) = worst else { return looked };
        // Parting a section costs its area times the rigidity (rule 4), out of the motion the
        // field has given the block. Until it has that much, it holds.
        let work = area * self.rigidity(id);
        let moving = self.bodies.kinetic(body);
        if moving < work {
            return looked;
        }
        self.bodies.slow(body, (1. - work / moving).sqrt());
        let th = self.things.get_mut(id).unwrap();
        th.place.temp += work / (mass * s.heat).max(1e-6);
        if th.is_clod() {
            // Not along the lattice: it is only there to weigh it.
            let grid = th.cells.as_ref().unwrap();
            let at = AXES[axis] * (grid.origin[axis] + grid.step[axis] * plane as f32);
            let aslant = V::new(self.rand() - 0.5, self.rand() - 0.5, self.rand() - 0.5) * 0.6;
            let n = (AXES[axis] + aslant).normalize();
            self.part_clod(id, 2, Some((n, n.dot(at))));
            return looked;
        }
        let mut grid = th.cells.take().unwrap();
        for i in 0..grid.cells.len() {
            if xyz(i, grid.n)[axis] + 1 == plane {
                grid.cells[i].bonds &= !(1 << axis);
            }
        }
        let (before, pins) = (grid.units(), self.pins(id, &grid));
        self.partition(id, grid, before, pins, &mut Vec::new());
        looked
    }
}
