//! What grows stands as long as its stems carry it. It goes over under a pull that makes it weigh many times
//! what it does, in a blast, and under what rolls across it. Green it gets up again in its time; ripe or dry
//! it stays down.
use crate::ground::Ground;
use crate::stuff::{Table, NONE};
use crate::squares::RUN;
use crate::{World, TICK};
use rapier3d::math::Vector as V;

/// How many times its own weight a stem carries before it bends, and how many more lay it flat.
const STEM: f32 = 3.;
const BENDS: f32 = 6.;
/// Pascal seconds of a blast that lay it flat.
const LAYS: f32 = 50.;
/// Seconds in which it goes over, and in which the greenest gets up again.
const FALLS: f32 = 0.15;
const RISES: f32 = 40.;
const G: f32 = 9.81;

/// A bare run can leave one picture mark, but cannot be bent. These
/// observations live only until all fronts from this step have passed.
#[derive(Clone, Copy, PartialEq)]
pub(crate) enum Stems { Unknown, Live, Bare, Marked }

impl Ground {
    /// Bend what grows on a column over towards `way` (metres, of any length), `to` of the way to flat:
    /// `now`, 0..1, of what it still lacks. Nothing stands up for being pushed less.
    pub(crate) fn lay_over(&mut self, t: &Table, i: usize, way: [f32; 2], to: f32, now: f32) {
        let c = &self.cover[i];
        let lie = &mut self.lie[i];
        // Keep the same notification for the picture even on bare soil.
        if c.mass <= 0. || t.get(c.stuff).torn == NONE {
            return;
        }
        let (long, flat) = (crate::math::hypot(way[0], way[1]), crate::math::hypot(lie[0], lie[1]));
        if to <= flat || long <= 1e-6 {
            return;
        }
        if flat == 0. {
            self.laid.push(i);
        }
        for k in 0..2 {
            lie[k] += (way[k] / long * to - lie[k]) * now;
        }
    }

    /// What is green gets up again; what is gone lies no more.
    fn get_up(&mut self, t: &Table) {
        let (lie, cover, green) = (&mut self.lie, &self.cover, &self.green);
        self.laid.retain(|&i| {
            let left = 1. - green[i] * TICK / RISES;
            let l = &mut lie[i];
            *l = l.map(|v| v * left);
            let stays = cover[i].mass > 0. && t.get(cover[i].stuff).torn != NONE && crate::math::hypot(l[0], l[1]) > 0.02;
            if !stays {
                *l = [0.; 2];
            }
            stays
        });
    }
}

impl World {
    pub(crate) fn lodge(&mut self) {
        let _work = crate::trace::work(crate::trace::Moving, "jammed", 0);
        let (g, t) = (&mut self.ground, &self.table);
        g.get_up(t);
        let now = 1. - crate::math::exp(-TICK / FALLS);
        if self.fields.active() {
            for i in self.fields.cells(g) {
                let [x, y, z] = g.center(i);
                let [ax, ay, az] = self.fields.at([x, y + 0.2, z], [0.; 3], false);
                let side = crate::math::hypot(ax, az);
                let to = ((side + (-ay).max(0.)) / G - STEM) / BENDS;
                if to > 0. {
                    // Pressed straight down it goes over the way the wind has it lean.
                    let (wx, wz) = self.air.wind_at(i);
                    let way = if side > 0.2 * ay.abs() { [ax, az] } else { [wx + 1e-3, wz] };
                    g.lay_over(t, i, way, to.min(1.), now);
                }
            }
        }
        // What rolls or slides over it, the way that goes.
        for touch in self.touches.iter().filter(|touch| touch.a.is_none() || touch.b.is_none()) {
            let Some(th) = touch.a.or(touch.b).and_then(|id| self.things.get(id)).filter(|th| th.free) else { continue };
            let way = [th.vel[0], th.vel[2]];
            if crate::math::hypot(way[0], way[1]) < 0.2 {
                continue;
            }
            for (i, _) in g.about([touch.at[0], touch.at[2]], (0.5 * th.foot().sqrt()).max(0.7 * g.cell)) {
                g.lay_over(t, i, way, 1., 1.);
            }
        }
    }

    /// A blast lays over what it runs across, away from where it was let loose. `hard`: pascal seconds a metre
    /// off; it falls with the distance.
    pub(crate) fn lay_away(&mut self, at: V, from: f32, to: f32, hard: f32, runs: &mut [Stems]) {
        let (g, t) = (&mut self.ground, &self.table);
        let cell = g.cell;
        let col = |d: f32| (d.max(0.) / cell) as usize;
        let left = col(at.x - to);
        let stop = col(at.x + to).min(g.w - 1) + 1;
        let shield = self.fields.all().any(|field| field.turn == Some([0.; 3]));
        for row in col(at.z - to)..=col(at.z + to).min(g.h - 1) {
            let z = (row as f32 + 0.5) * cell;
            let mut x = left;
            while x < stop {
                // Marks on a Sheet follow linear storage. A run can span
                // two rows if the map is not an exact number of squares wide.
                let first = row * g.w + x;
                let mut single = Stems::Live;
                let (stems, end) = if runs.is_empty() {
                    (&mut single, stop)
                } else {
                    let index = first / RUN;
                    let state = &mut runs[index];
                    if *state == Stems::Unknown {
                        let start = index * RUN;
                        let live = (start..(start + RUN).min(g.cover.len())).any(|i| {
                            let c = &g.cover[i];
                            c.mass > 0. && t.get(c.stuff).torn != NONE
                        });
                        *state = if live { Stems::Live } else { Stems::Bare };
                    }
                    (state, (x + RUN - first % RUN).min(stop))
                };
                if *stems != Stems::Marked {
                    for k in x..end {
                        let i = row * g.w + k;
                        let away = V::new((k as f32 + 0.5) * cell, g.height[i], z) - at;
                        let r = away.length();
                        if r >= from && r < to && crate::math::hypot(away.x, away.z) <= to
                            && (!shield || !self.fields.sheltered(at, at + away)) {
                            if *stems == Stems::Bare {
                                g.lie.mark(i);
                                *stems = Stems::Marked;
                                break;
                            }
                            g.lay_over(t, i, [away.x, away.z], (hard / r.max(0.1) / LAYS - 0.25).min(1.), 1.);
                        }
                    }
                }
                x = end;
            }
        }
    }
}

#[test]
fn the_wave_front_bends_the_same_stems_in_the_same_order_as_the_full_disc() {
    let land = || {
        let mut w = World::new(53, 37, 0.5, 41);
        let grass = w.table.id("grass");
        for i in 0..53 * 37 {
            w.ground.height[i] = ((i * 173 % 101) as f32 - 50.) * 0.053;
            if i % 5 != 1 { w.ground.set_cover(&w.table, i, grass, 0.8, 18.); }
        }
        w
    };
    let (mut fast, mut reference) = (land(), land());
    for centre in [[-2., 1., 16.5], [12.25, 0., 7.25], [25.1, 2., -0.5], [6., 0.1, 3.75]] {
        let at = V::from(centre);
        for step in 0..9 {
            let from = step as f32 * 3.25;
            let to = from + 3.25;
            let hard = 640.;
            fast.lay_away(at, from, to, hard, &mut []);
            let g = &mut reference.ground;
            for (i, _) in g.about([at.x, at.z], to) {
                let away = V::from(g.center(i)) - at;
                let r = away.length();
                if r >= from && r < to && !reference.fields.sheltered(at, at + away) {
                    g.lay_over(&reference.table, i, [away.x, away.z], (hard / r.max(0.1) / LAYS - 0.25).min(1.), 1.);
                }
            }
            assert_eq!(g.laid, fast.ground.laid);
            assert!(g.lie.iter().zip(fast.ground.lie.iter()).all(|(a, b)| a.map(f32::to_bits) == b.map(f32::to_bits)));
        }
    }
}

#[test]
fn shared_fronts_leave_the_same_stems_and_picture_marks_on_short_rows() {
    for w in [7, 32, 37] {
        let land = || {
            let mut world = World::new(w, 27, 0.5, 73);
            let grass = world.table.id("grass");
            for i in 0..w * 27 {
                world.ground.height[i] = (i % 11) as f32 * 0.13;
                if i % 49 == 7 { world.ground.set_cover(&world.table, i, grass, 0.8, 19.); }
            }
            world.field(0, crate::Field { at: [4., 1., 5.], radius: 1.9, turn: Some([0.; 3]), ..Default::default() });
            world
        };
        let (mut shared, mut serial) = (land(), land());
        let mut runs = vec![Stems::Unknown; (w * 27).div_ceil(RUN)];
        let marks = |g: &Ground| {
            let mut ids = Vec::new();
            g.lie.clone().marked(g.squares(), |at| ids.push(at));
            ids
        };
        for i in 0..26 {
            let p = V::new(i as f32 - 3., 1., (i % 9) as f32);
            shared.lay_away(p, 1., 9., 640., &mut runs);
            serial.lay_away(p, 1., 9., 640., &mut []);
            assert_eq!(shared.ground.laid, serial.ground.laid);
            assert_eq!(marks(&shared.ground), marks(&serial.ground));
            assert!(shared.ground.lie.iter().zip(serial.ground.lie.iter()).all(|(&a, &b)| a.map(f32::to_bits) == b.map(f32::to_bits)));
        }
        assert!(runs.contains(&Stems::Marked) && runs.contains(&Stems::Live));
    }
}
