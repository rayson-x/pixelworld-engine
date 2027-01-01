//! The extra volume made by boiling must fit in the headspace or escape through
//! the opening. The air already got the vapour. Only its push remains to be felt.

use crate::breaks::Knock;
use crate::things::{Shape, Thing, ThingId};
use crate::{World, TICK};
use rapier3d::math::Vector as V;

const ATM: f32 = 100_000.0; // pascals
const SIDE: usize = 6;

/// A point just above the lip. A ball or a broken corner leaves holes in the seal.
fn covers(th: &Thing, p: [f32; 3]) -> bool {
    let [x, y, z] = th.to_local(p);
    match &th.shape {
        Shape::Box { half: h } => x.abs() <= h[0] && y.abs() <= h[1] && z.abs() <= h[2],
        Shape::Rod { r, half } => y.abs() <= *half && x * x + z * z <= r * r,
        Shape::Ball { r } => x * x + y * y + z * z <= r * r,
        Shape::Hull(h) => h.contains(V::new(x, y, z), 0.0),
    }
}

impl World {
    /// Count each patch of the mouth once, even under a stack of plates.
    fn covered(&self, pot: &Thing, scale: f32) -> Vec<(ThingId, f32)> {
        let [x, y, z] = pot.shape.half();
        let unit = |i: usize| (2 * i + 1) as f32 / SIDE as f32 - 1.0;
        let mut parts: Vec<(ThingId, f32)> = Vec::new();
        let mut samples = 0;
        for u in (0..SIDE).map(unit) {
            for v in (0..SIDE).map(unit) {
                if matches!(pot.shape, Shape::Rod { .. } | Shape::Ball { .. }) && u * u + v * v > 1.0 {
                    continue;
                }
                samples += 1;
                let p = pot.to_world([u * x * scale, y + 0.003, v * z * scale]);
                let Some(i) = self.ground.at(p[0], p[2]) else { continue };
                for &id in self.nearby.over(i) {
                    if id == pot.id {
                        continue;
                    }
                    let Some(th) = self.things.get(id) else { continue };
                    if !covers(th, p) {
                        continue;
                    }
                    // Steam escapes through pores as well as around the rim.
                    let tight = 1.0 - crate::math::square(self.table.get(th.place.stuff).seep);
                    if let Some((_, n)) = parts.iter_mut().find(|(other, _)| *other == id) {
                        *n += tight;
                    } else {
                        parts.push((id, tight));
                    }
                    break;
                }
            }
        }
        for (_, share) in &mut parts {
            *share /= samples as f32;
        }
        parts
    }

    pub(crate) fn vent(&mut self, id: ThingId, kg: f32) {
        self.nearby.refresh(&self.ground, &self.things);
        let Some(pot) = self.things.get(id) else { return };
        let water = self.table.get(self.table.water);
        let Some(line) = water.lines.iter().find(|l| l.over && l.heat < 0.0) else { return };
        let gas = self.table.get(line.into).density;
        let soaked = self.table.get(pot.place.stuff).soak * (pot.place.mass + pot.place.ash);
        let liquid = pot.place.water - soaked;
        let volume = pot.vessel / water.density;
        let area = volume.min(pot.shape.volume()) / (2.0 * pot.shape.half()[1]).max(0.001);
        let parts = self.covered(pot, (volume / pot.shape.volume()).min(1.0).sqrt());
        let sealed: f32 = parts.iter().map(|p| p.1).sum();
        if sealed <= 0.0 {
            return;
        }

        // Expansion = compression of the trapped air + flow out at sqrt(2 pressure / density).
        // Solve for sqrt(pressure). Above one extra atmosphere we let the excess vent.
        let room = (volume - liquid.max(0.0) / water.density).max(1e-6);
        let expansion = kg * (gas.recip() - water.density.recip());
        let leak = (1.0 - sealed).max(0.0) * area * TICK * (2.0 / gas).sqrt();
        let pressure = crate::math::square(2.0 * expansion / (leak + (leak * leak + 4.0 * room * expansion / ATM).sqrt())).min(ATM);
        // Once the lid has lifted two centimetres, pressure is gone. At most two
        // percent of the heat spent boiling can do work before then.
        let work = (pressure * area * 0.02).min(-line.heat * 1000.0 * kg * 0.02);
        let up = V::from(pot.up());
        for (other, share) in parts {
            let (Some(a), Some(b)) = (self.things.get(id), self.things.get(other)) else { continue };
            let (Some(base), Some(lid)) = (a.body, b.body) else { continue };
            if base.with(&lid) {
                continue;
            }
            // Work of an impulse J is J * opening speed + J² / (2 * reduced mass).
            // Include both ends, even a held end in case its joint gives way.
            let mut inverse = 0.0;
            let mut speed = 0.0;
            for (th, body, sign) in [(a, base, -1.0), (b, lid, 1.0)] {
                let mass = if th.free { self.bodies.heft_at(body, th.pos.into(), up) } else { th.mass() };
                inverse += mass.max(0.05).recip();
                if let Some((_, _, v, _)) = self.bodies.pose(body) {
                    speed += sign * up.dot(v.into());
                }
            }
            let twice = 2.0 * work * share;
            let opening = speed.max(0.0);
            let j = (pressure * area * share * TICK).min(twice / (opening + (opening * opening + twice * inverse).sqrt()));
            if j > 0.0 {
                self.steam_push(other, up, j);
                self.steam_push(id, -up, j);
            }
        }
    }

    fn steam_push(&mut self, id: ThingId, dir: V, j: f32) {
        let Some(th) = self.things.get(id) else { return };
        if th.free {
            if let Some(body) = th.body {
                self.bodies.push(body, (dir * j).into());
            }
        } else {
            let speed = j / th.mass().max(0.05);
            self.knocked(Knock { id, dir: dir.into(), speed, impulse: j, felt: j, ..Default::default() });
        }
    }
}
