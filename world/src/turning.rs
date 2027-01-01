//! Motion can be turned without being pushed. What comes into such a place goes back the way it came, or
//! everything that moves there goes one way: as fast as before, with nothing added and nothing taken. What
//! stands is not touched by it, and a wave does not reach what lies behind it.
use crate::bodies::{Body, STEP};
use crate::fields::Fields;
use crate::things::Thing;
use crate::{Event, What, World};
use rapier3d::math::Vector as V;

/// Metres per second under which nothing is turned: what lies still trembles as much.
const STIRS: f32 = 0.3;

impl Thing {
    /// Metres from its middle to its side, as of a ball with as much in it.
    pub(crate) fn girth(&self) -> f32 {
        0.62 * crate::math::cbrt(self.shape.volume())
    }
}

impl Fields {
    fn turning(&self) -> impl Iterator<Item = (V, f32, V)> + '_ {
        self.all().filter_map(|f| Some((V::from(f.at), f.radius, V::from(f.turn?))))
    }

    /// When over the next `dt` seconds something so wide, going from `p` at `v`, is turned, and how it goes on.
    pub(crate) fn turned(&self, p: V, v: V, wide: f32, dt: f32) -> Option<(f32, V)> {
        let fast = v.length_squared();
        if fast < STIRS * STIRS {
            return None;
        }
        self.turning().filter_map(|(at, radius, way)| {
            let (c, r) = (p - at, radius + wide);
            let out = c.length_squared() - r * r;
            // What is in there already is not sent back: only what comes in.
            let t = if out > 0. {
                let near = c.dot(v) / fast;
                let depth = near * near - out / fast;
                if near >= 0. || depth <= 0. { return None }
                -near - depth.sqrt()
            } else if way == V::ZERO {
                return None;
            } else {
                0.
            };
            let on = way.try_normalize().map_or(-v, |way| way * fast.sqrt());
            (t <= dt && on.dot(v) < 0.999 * fast).then_some((t, on))
        }).min_by(|a, b| a.0.total_cmp(&b.0))
    }

    /// Does what runs out from one point fail to reach another, sent back on its way?
    pub(crate) fn sheltered(&self, from: V, to: V) -> bool {
        self.turning().any(|(at, r, way)| {
            let (c, on) = (from - at, to - from);
            let near = (-c.dot(on) / on.length_squared().max(1e-9)).clamp(0., 1.);
            way == V::ZERO && c.length_squared() > r * r && (c + on * near).length_squared() < r * r
        })
    }
}

impl World {
    /// What moves as one is turned as one, as soon as any of it comes into the place. What is swift enough to
    /// be through it within a step is turned on its way (`fly_solid`).
    pub(crate) fn turn_about(&mut self) {
        if self.fields.turning().next().is_none() {
            return;
        }
        let mut turned: Vec<(Body, V, V, V)> = Vec::new();
        for th in self.things.iter().filter(|th| th.free) {
            let Some(b) = th.body.filter(|b| !turned.iter().any(|t| t.0.with(b))) else { continue };
            if self.swift(th, b) {
                continue;
            }
            let v = self.bodies.going(b);
            if let Some((_, on)) = self.fields.turned(V::from(th.pos), v, th.girth(), STEP) {
                turned.push((b, V::from(th.pos), v, on));
            }
        }
        for (b, at, v, on) in turned {
            self.tell_turn(at, self.bodies.heft(b), v, on);
            let back = on.dot(v) < -0.999 * v.length_squared();
            self.bodies.turn(b, on, back);
            for id in self.bodies.members(b) {
                if let Some(th) = self.things.get_mut(id) {
                    th.vel = if back { th.vel.map(|x| -x) } else { on.into() };
                }
            }
        }
    }

    /// Worth telling where it goes on another way, not each time a fall is bent straight again.
    pub(crate) fn tell_turn(&mut self, at: V, kg: f32, from: V, to: V) {
        if from.dot(to) < 0.9 * from.length_squared() {
            self.events.push(Event { what: What::Turn, at: at.into(), size: 0.0005 * kg * from.length_squared(), stuff: crate::stuff::NONE });
        }
    }
}
