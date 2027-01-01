//! A freezing pool changes volume even though the kilograms stay put.
//! The frozen part supports weight. Only expansion with no room to go does work.
use crate::breaks::Knock;
use crate::ground::Ground;
use crate::stuff::{Phase, Table};
use crate::World;
use std::time::Instant;

/// Refit the collision surface every half millimetre and at either end of a transition.
const REFIT: f32 = 0.0005;
/// Effective bulk modulus in kPa, allowing a little give at the sides.
const BULK: f32 = 100_000.;

#[derive(Default)]
pub(crate) struct Frost {
    // Allocate on the first freeze. Metres now and at the last collision update.
    depths: Vec<[f32; 2]>,
    count: usize,
    restore: bool,
    growing: Vec<(usize, f32)>,
}

impl Ground {
    /// Solid thickness included in height, not in liquid depth.
    pub fn ice(&self, i: usize) -> f32 {
        self.frost.depths.get(i).map_or(0., |pair| pair[0])
    }

    pub(crate) fn solid_surface(&mut self, t: &Table, i: usize, turning: bool) {
        let p = self.pool[i];
        let (kg, stuff) = if t.get(p.stuff).phase == Phase::Solid {
            (p.mass, p.stuff)
        } else {
            (p.ash, p.ash_of)
        };
        let rho = t.get(stuff).density;
        let depth = if kg > 0. && rho > 0. {
            kg / (rho * self.area())
        } else {
            0.
        };
        let old = self.ice(i);
        if old == depth {
            return;
        }
        self.sets(t, i, stuff, depth);
        let frost = &mut self.frost;
        if frost.depths.is_empty() {
            frost.depths = crate::squares::blank(self.height.len());
        }
        frost.count += (old == 0.) as usize;
        frost.count -= (depth == 0.) as usize;
        let [now, last] = &mut frost.depths[i];
        *now = depth;
        let dy = depth - old;
        if turning && dy > 0. {
            let excess = depth * (1. - rho / t.get(t.water).density);
            if excess > 0. {
                frost.growing.push((i, excess));
            }
        }
        if (*last - depth).abs() >= REFIT || !turning || depth == 0. || p.ash == 0. {
            *last = depth;
            self.rise(i, dy);
        } else {
            // Flow still needs the current level, or a freezing pond draws
            // water from the banks in spurts.
            self.height[i] += dy;
        }
    }
}

impl World {
    pub(crate) fn footing(&mut self) {
        let g = &mut self.ground;
        if g.frost.count == 0 && !g.frost.restore {
            return;
        }
        let start = Instant::now();
        g.frost.restore = g.frost.count != 0;
        for th in self.things.moving() {
            let (true, Some(body)) = (th.free, th.body) else {
                continue;
            };
            let under = g.at(th.pos[0], th.pos[2]).and_then(|i| {
                if g.ice(i) == 0. || th.base() > g.height[i] + 0.025 {
                    return None;
                }
                let p = &g.pool[i];
                let floor = if p.ash > 0. { p.ash_of } else { p.stuff };
                Some(self.table.get(floor).friction)
            });
            self.bodies
                .friction(body, self.table.get(th.place.stuff).friction, under);
        }
        self.spent.phase += start.elapsed().as_secs_f64();
    }

    /// As in a crush, compare the available work with strength times volume.
    /// Squeezing by d against a linearly rising pressure costs ½ P A d.
    pub(crate) fn wedge(&mut self) {
        let _work = crate::trace::work(crate::trace::Phase, "wedge", 0);
        if self.ground.frost.growing.is_empty() {
            return;
        }
        self.nearby.refresh(&self.ground, &self.things);
        let g = &mut self.ground;
        let mut loads = Vec::new();
        while let Some((i, excess)) = g.frost.growing.pop() {
            let above = self.nearby.over(i);
            if above.is_empty() {
                continue;
            }
            let [x, y, z] = g.center(i);
            let depth = g.depth(&self.table, i);
            let top = y + depth;
            let bed = y - g.ice(i);
            // The sides have to confine at least the original volume.
            if i < g.w
                || i + g.w >= g.height.len()
                || i % g.w == 0
                || i % g.w == g.w - 1
                || [i - 1, i + 1, i - g.w, i + g.w]
                    .iter()
                    .any(|&j| g.height[j] + 1e-6 < top - excess)
            {
                continue;
            }
            for &id in above {
                let Some(th) = self.things.get(id).filter(|t| !t.free && !t.spent) else {
                    continue;
                };
                let [a, underside, b] = th.nearest([x, bed, z]);
                let squeeze = (top - underside).min(excess);
                if squeeze <= 0. || underside <= bed || crate::math::hypot(x - a, z - b) > 0.001 {
                    continue;
                }
                let half = th.extent();
                let overlap =
                    |d: f32, r: f32| (d + r).min(0.5 * g.cell) - (d - r).max(-0.5 * g.cell);
                let face = overlap(th.pos[0] - x, half[0]) * overlap(th.pos[2] - z, half[2]);
                if face < 0.95 * g.area() {
                    continue;
                }
                let pressure = BULK * squeeze / (top - bed);
                loads.push((id, 0.5 * pressure * face * squeeze));
                break;
            }
        }
        loads.sort_unstable_by_key(|&(id, _)| id);
        for area in loads.chunk_by(|a, b| a.0 == b.0) {
            let id = area[0].0;
            let Some(th) = self.things.get(id) else {
                continue;
            };
            let s = self.table.get(th.place.stuff);
            let takes = s.strong * th.sound() * (th.place.mass + th.place.ash) / s.density;
            let work = area.iter().map(|&(_, kj)| kj).sum::<f32>();
            if s.tough > 0. && takes > 0. && work > takes {
                let k = Knock { id, dir: [0., 1., 0.], speed: work, ..Default::default() };
                self.shatter(k, takes);
            }
        }
    }
}

impl Ground {
    /// Solid thickness a column had when it was put away. Its height has that in it already.
    pub(crate) fn set_ice(&mut self, i: usize, deep: f32) {
        if self.ice(i) == deep { return; }
        if self.frost.depths.is_empty() { self.frost.depths = crate::squares::blank(self.height.len()); }
        self.frost.count += usize::from(self.ice(i) == 0.);
        self.frost.count -= usize::from(deep == 0.);
        self.frost.depths[i] = [deep; 2];
    }
}
