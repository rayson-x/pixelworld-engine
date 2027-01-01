//! A magnet rides on a body. Its neighbours feel it where the body is now.
//! A conductor moving through that field takes work from the relative motion.
use crate::bodies::STEP;
use crate::charge::Site;
use crate::things::{Thing, ThingId};
use crate::World;
use rapier3d::math::Vector as V;
use std::collections::BTreeSet;
use std::time::Instant;

#[derive(Default)]
pub(crate) struct Magnets {
    sources: BTreeSet<ThingId>,
    conducting: Vec<ThingId>,
    nearby: Vec<ThingId>,
    forces: Vec<V>,
}

impl Thing {
    fn magnet_range(&self) -> f32 {
        (2. * crate::math::cbrt(self.shape.volume())).clamp(0.25, 2.5)
    }

    /// Positive along the local y axis. Reversing a winding reverses its contribution.
    pub fn pole(&self) -> f32 {
        (self.magnet + self.turns * self.current / 600.).clamp(-1., 1.)
    }
}

impl World {
    /// Magnetize a cool magnetic material. The hand can also reverse it or erase the remanence.
    pub fn magnetize(&mut self, id: ThingId, strength: f32) -> bool {
        let Some(th) = self.things.get_mut(id) else {
            return false;
        };
        let s = self.table.get(th.place.stuff);
        if !s.magnetic || th.place.temp >= s.curie || !strength.is_finite() {
            return false;
        }
        th.magnet = strength.clamp(-1., 1.);
        self.track_pole(id);
        true
    }

    /// Wind an existing conductor. An open circuit by itself draws no current.
    pub fn wind_coil(&mut self, id: ThingId, turns: f32) -> bool {
        let Some(th) = self.things.get_mut(id) else {
            return false;
        };
        if self.table.get(th.place.stuff).spark < 0.5 || !turns.is_finite() {
            return false;
        }
        th.turns = turns.clamp(-200., 200.);
        self.track_pole(id);
        true
    }

    pub(crate) fn track_pole(&mut self, id: ThingId) {
        if self.things.get(id).is_some_and(|th| th.magnet != 0. || th.pole() != 0.) {
            self.magnets.sources.insert(id);
        } else {
            self.magnets.sources.remove(&id);
        }
    }

    pub(crate) fn forget_pole(&mut self, id: ThingId) {
        self.magnets.sources.remove(&id);
    }

    /// A strong pulse can leave the domains aligned after the current dies away.
    pub(crate) fn pulse(&mut self, id: ThingId, amount: f32) {
        if amount <= 60. {
            return;
        }
        if let Some(th) = self.things.get(id) {
            let strength = (amount - 60.) / 80.;
            let sign = if th.turns < 0. { -1. } else { 1. };
            if strength > th.magnet.abs() {
                self.magnetize(id, sign * strength);
            }
        }
    }

    pub(crate) fn clear_currents(&mut self) {
        while let Some(id) = self.magnets.conducting.pop() {
            if let Some(th) = self.things.get_mut(id) {
                th.current = 0.;
                self.track_pole(id);
            }
        }
    }

    pub(crate) fn carried(&mut self, id: ThingId, q: f32) {
        if q <= 1e-6 {
            return;
        }
        let Some(th) = self.things.get_mut(id) else {
            return;
        };
        th.current = q;
        self.magnets.conducting.push(id);
        if th.turns != 0. {
            self.track_pole(id);
        }
        self.pulse(id, q);
    }

    pub(crate) fn magnetic_forces(&mut self) {
        if self.magnets.sources.is_empty() && self.fields.poles.is_empty() {
            return;
        }
        let start = Instant::now();
        let mut m = std::mem::take(&mut self.magnets);
        m.sources.retain(|&id| {
            let Some(th) = self.things.get_mut(id) else {
                return false;
            };
            let s = self.table.get(th.place.stuff);
            if !s.magnetic || th.place.temp >= s.curie {
                th.magnet = 0.;
            }
            th.magnet != 0. || th.pole() != 0.
        });
        m.forces.clear();
        if !m.sources.is_empty() {
            m.forces.resize(self.things.span(), V::ZERO);
            self.nearby.refresh(&self.ground, &self.things);
        }
        for &id in &m.sources {
            let a = self.things.get(id).unwrap();
            let pole = a.pole();
            if pole == 0. {
                continue;
            }
            let axis = V::from(a.up());
            let pos = V::from(a.pos);
            let range = a.magnet_range();
            // The field falls as inverse distance cubed and fades out by four radii.
            let g = &self.ground;
            let x = |d: f32| ((pos.x + d) / g.cell) as usize;
            let z = |d: f32| ((pos.z + d) / g.cell) as usize;
            let far = 4. * range;
            m.nearby.clear();
            for row in z(-far)..=z(far).min(g.h - 1) {
                for col in x(-far)..=x(far).min(g.w - 1) {
                    m.nearby.extend_from_slice(self.nearby.over(row * g.w + col));
                }
            }
            m.nearby.sort_unstable();
            m.nearby.dedup();
            for &other in &m.nearby {
                if id == other {
                    continue;
                }
                let a = self.things.get(id).unwrap();
                let Some(b) = self.things.get(other) else {
                    continue;
                };
                let (Some(ba), Some(bb)) = (a.body, b.body) else {
                    continue;
                };
                // Visit a pair once, from the end that can see farther. Which
                // conductor gets the work must not depend on which was built first.
                if ba.with(&bb) || (b.pole() != 0. && (range, other) < (b.magnet_range(), id)) {
                    continue;
                }
                let s = self.table.get(b.place.stuff);
                let gap = V::from(b.pos) - pos;
                let r = gap.length();
                if r > far || r < 0.001 {
                    continue;
                }
                let dir = gap / r;
                let field = crate::math::square(1. - crate::math::square(r / far)) / (1. + crate::math::cube(r / range));
                // Soft material aligns with the field. Two permanent poles can oppose it.
                let pull = if b.pole() != 0. {
                    let up = V::from(b.up());
                    pole * b.pole() * (3. * axis.dot(dir) * up.dot(dir) - axis.dot(up))
                } else if s.magnetic && b.place.temp < s.curie {
                    pole.abs()
                } else {
                    0.
                };
                let force = dir * (95. * a.mass().min(b.mass()) * field * pull);
                m.forces[id as usize] += force;
                m.forces[other as usize] -= force;
                if !a.free && !b.free {
                    continue;
                }
                let pickup = |th: &Thing| crate::math::square(self.table.get(th.place.stuff).spark) * (1. + th.turns.abs() / 100.);
                let rates = [b.pole().abs() * pickup(a), pole.abs() * pickup(b)];
                self.induction(id, other, rates.map(|rate| rate * 6. * field));
            }
        }
        // A new load must reach the supports too, even when neither magnet can move.
        if m.forces != self.fields.poles {
            self.holds.forces_changed(&self.fields.poles, &m.forces);
        }
        std::mem::swap(&mut m.forces, &mut self.fields.poles);
        m.sources.append(&mut self.magnets.sources);
        self.magnets = m;
        self.spent.magnets += start.elapsed().as_secs_f64();
    }

    fn induction(&mut self, source: ThingId, target: ThingId, rates: [f32; 2]) {
        let rate = rates[0] + rates[1];
        let (Some(a), Some(b)) = (self.things.get(source), self.things.get(target)) else {
            return;
        };
        let (Some(ba), Some(bb)) = (a.body, b.body) else {
            return;
        };
        // Use the motion at the two parts, including any turn of the assemblies they belong to.
        let (Some((_, _, va, _)), Some((_, _, vb, _))) = (self.bodies.pose(ba), self.bodies.pose(bb)) else {
            return;
        };
        let rel = V::from(vb) - V::from(va);
        let speed = rel.length();
        if speed < 0.005 || rate < 0.0001 {
            return;
        }
        let dir = rel / speed;
        let mut inverse = 0.;
        for (body, at) in [(ba, a.pos), (bb, b.pos)] {
            if self.bodies.moves(body) {
                inverse += self.bodies.heft_at(body, at.into(), dir).max(0.001).recip();
            }
        }
        if inverse <= 0. {
            return;
        }
        let dv = speed * (-(-rate * STEP).exp_m1());
        let j = dv / inverse;
        if a.free {
            self.bodies.push(ba, (dir * j).into());
        }
        if b.free {
            self.bodies.push(bb, (-dir * j).into());
        }
        let lost = j * (speed - 0.5 * dv);
        self.induction_work += lost as f64;
        for (id, portion) in [source, target].into_iter().zip(rates) {
            if portion > 0. {
                let site = Site::Body(id);
                let q = site.charge_for_work(self.thing(id).unwrap().place.charge, lost * portion / rate);
                self.induced += q as f64;
                self.electrify(site, q);
            }
        }
    }
}
