//! A leader comes down in one part of the sky. A close, sharp, well grounded point
//! can meet it higher up. Once they meet it is an ordinary input of charge and heat.

use crate::blast::size;
use crate::breaks::Knock;
use crate::charge::{CHANNEL, Site::{self, Body, Cover, Pool, Soil}};
use crate::things::{Shape, Thing, ThingId};
use crate::{Event, What, World};
use rapier3d::math::Vector as V;
use std::cmp::Ordering;
use std::collections::BinaryHeap;

/// As `come_down` has it: of a stroke the hand calls.
const CALLED: f32 = 1.5;

impl Thing {
    /// Support point in the direction of the sky. Take the middle of a level top.
    fn highest(&self) -> [f32; 3] {
        let d = self.turned_back([0.0, 1.0, 0.0]);
        let end = |v: f32| if v.abs() < 1e-5 { 0.0 } else { v.signum() };
        self.to_world(match self.shape {
            Shape::Hull(ref h) => {
                let sky = rapier3d::math::Vector::from(d);
                let top = h.faces.iter().flatten().map(|p| p.dot(sky)).fold(f32::NEG_INFINITY, f32::max);
                let mut centre = rapier3d::math::Vector::ZERO;
                let mut n = 0.;
                for &p in h.faces.iter().flatten().filter(|p| p.dot(sky) >= top - 1e-5) {
                    centre += p;
                    n += 1.;
                }
                (centre / n).to_array()
            }
            Shape::Ball { r } => d.map(|v| v * r),
            Shape::Box { half } => [0, 1, 2].map(|k| end(d[k]) * half[k]),
            Shape::Rod { r, half } => {
                let side = crate::math::hypot(d[0], d[2]);
                let scale = if side < 1e-5 { 0.0 } else { r / side };
                [d[0] * scale, end(d[1]) * half, d[2] * scale]
            }
        })
    }

    /// Is any part of it on the line from this point up to the cloud?
    fn above(&self, at: [f32; 3]) -> bool {
        self.plumb(at, self.turned_back([0., 1., 0.])).is_some_and(|(_, high)| high >= 0.001)
    }
}

// Least resistance first, then the same order every time for the same scene.
#[derive(PartialEq)]
struct Path(f32, ThingId);
impl Eq for Path {}
impl PartialOrd for Path {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}
impl Ord for Path {
    fn cmp(&self, other: &Self) -> Ordering {
        other.0.total_cmp(&self.0).then(self.1.cmp(&other.1))
    }
}

impl World {
    /// Resistances in series add up. Walk out from all the feet at once, using the
    /// same contacts and conductances as the current. Only needed when a flash is due.
    fn resistance(&self) -> Vec<f32> {
        let mut down = vec![f32::INFINITY; self.things.span()];
        let mut joins = vec![Vec::new(); self.things.span()];
        let mut next = BinaryHeap::new();
        for th in self.things.iter() {
            let id = th.id as usize;
            let pass = th.place.spark(&self.table);
            self.contacts(Body(th.id), |other, area| {
                let conduct = pass.min(other.place(self).unwrap().spark(&self.table)) * area;
                if conduct <= 0.0 {
                    return;
                }
                let r = conduct.recip();
                match other {
                    Body(b) => joins[id].push((b, r)),
                    Soil(_) => down[id] = down[id].min(r),
                    Pool(i) | Cover(i) => {
                        let foot =
                            self.ground.soil[i].spark(&self.table).min(other.place(self).unwrap().spark(&self.table))
                                * self.ground.area();
                        down[id] = down[id].min(r + foot.recip());
                    }
                }
            });
            if down[id].is_finite() {
                next.push(Path(down[id], th.id));
            }
        }
        while let Some(Path(r, id)) = next.pop() {
            if r > down[id as usize] {
                continue;
            }
            for &(other, step) in &joins[id as usize] {
                if r + step < down[other as usize] {
                    down[other as usize] = r + step;
                    next.push(Path(r + step, other));
                }
            }
        }
        down
    }

    /// The hand calls a stroke down on a place. It is one like any other; only that it is near that place counts for more
    /// than how high a thing is.
    pub fn bolt(&mut self, at: [f32; 3], amount: f32) {
        self.begin();
        self.come_down(amount, [at[0], at[2]], CALLED);
    }

    pub(crate) fn strike(&mut self, amount: f32) {
        let (x, z) = (self.rand(), self.rand());
        let g = &self.ground;
        let to = match g.middle() {
            Some((mid, wide)) => [mid[0] + (x - 0.5) * wide, mid[1] + (z - 0.5) * wide],
            None => [x * g.cell * g.w as f32, z * g.cell * g.h as f32],
        };
        self.come_down(amount, to, 0.065);
    }

    /// `far`: metres of height that a square metre of distance from there is worth.
    pub(crate) fn come_down(&mut self, amount: f32, [x, z]: [f32; 2], far: f32) {
        self.nearby.refresh(&self.ground, &self.things);
        let g = &self.ground;
        let down = self.resistance();
        let mut best = f32::NEG_INFINITY;
        let mut hit = None;
        let mut try_point = |site: Site, at: [f32; 3], reach: f32| {
            let score = at[1] + reach - far * (crate::math::square(at[0] - x) + crate::math::square(at[2] - z));
            if score <= best {
                return;
            }
            let Some(i) = g.at(at[0], at[2]) else { return };
            if at[1] < g.height[i] + g.depth(&self.table, i)
                || self
                    .nearby
                    .over(i)
                    .iter()
                    .any(|&id| Body(id) != site && self.thing(id).is_some_and(|th| th.above(at)))
            {
                return;
            }
            best = score;
            hit = Some((site, at));
        };
        for th in self.things.iter() {
            let r = down[th.id as usize];
            if !r.is_finite() {
                continue;
            }
            let tip = 1.3 / (0.35 + th.foot().sqrt());
            let reach = tip + th.place.spark(&self.table).sqrt() + 2.5 / (1.0 + 0.02 * r).sqrt();
            let top = th.highest();
            try_point(Body(th.id), top, reach + self.draws(top));
        }
        for i in g.in_use() {
            let mut at = g.center(i);
            at[1] += g.depth(&self.table, i);
            let site = self.surface(i);
            let pass = site.place(self).unwrap().spark(&self.table);
            let foot = pass.min(g.soil[i].spark(&self.table));
            try_point(site, at, pass.sqrt() + foot.sqrt() + self.draws(at));
        }
        let Some((site, at)) = hit else { return };
        self.sky.bolt_from = [x, at[1] + 24.0, z];
        self.struck += amount as f64;
        let amount = self.spared(site, at, amount);
        self.electrify(site, amount);
        let arc = 0.5 * amount;
        let room = site.room(self);
        let p = match site {
            Body(id) => {
                let th = self.things.get_mut(id).unwrap();
                if th.place.burn == 0.0 {
                    th.hot = th.to_local(at);
                }
                &mut th.place
            }
            Soil(i) => &mut self.ground.soil[i],
            Pool(i) => &mut self.ground.pool[i],
            Cover(i) => &mut self.ground.cover[i],
        };
        let holds = crate::math::eighth(1. - p.spark(&self.table));
        if crate::place::burns(&self.table, p.stuff) { p.heat_patch(&self.table, arc, CHANNEL) } else { p.add_heat(&self.table, arc.min(room)) }
        self.events.push(Event { what: What::Strike, at, size: amount, stuff: p.stuff });
        self.gas.struck(at);
        // As much again tears open the air it came down through: over what it struck, not in it.
        self.tear(V::from(at) + V::Y * size(arc), arc);
        // What does not let it through it goes through all the same, and bursts that open on its way.
        if let Body(id) = site {
            let Some(mass) = self.thing(id).map(|th| th.mass()) else { return };
            self.knocked(Knock { id, at: Some(at), dir: [0., -1., 0.], speed: (2000. * arc * holds / mass.max(1.)).sqrt(), ..Default::default() });
        }
    }
}
