//! A clean cut under compression leaves a possible static equilibrium.
//! Retain the solution for the dead load while the two sides still fit.
//! No joint across the cut. Check the centre of pressure and Coulomb
//! friction before each step. A shove or changed support ends this solution.
use crate::bodies::Body;
use crate::things::ThingId;
use crate::World;
use rapier3d::math::Vector as V;

#[derive(Default)]
pub(crate) struct Bedding {
    stacks: Vec<Stack>,
}

struct Block {
    body: Body,
    points: Vec<V>,
    friction: f32,
    capacity: f32,
    parts: Vec<ThingId>,
    below: Vec<ThingId>,
}

struct Member {
    id: ThingId,
    body: Body,
    weight: f32,
    sound: f32,
    load: f32,
    strain: f32,
    joins: usize,
}

struct Stack {
    members: Vec<Member>,
    blocks: Vec<Block>,
}

impl Block {
    // The line of the total force must still pass through the footprint.
    // The vertices of all the faces give its convex hull.
    fn balance(&self, w: &World) -> Option<f32> {
        let mut force = V::ZERO;
        let mut moment = V::ZERO;
        let origin = self.points[0];
        for &id in &self.parts {
            let t = w.thing(id)?;
            let (mut f, torque) = w.fields.on(t, w.table.get(t.place.stuff).magnetic, V::ZERO);
            // An isolated pull can bend a part without moving the stack.
            // The point solver has to take it if it exceeds local friction.
            if f.with_y(0.).length() > 9.81 * t.mass() * self.friction {
                return None;
            }
            f += t.load_at(V::ZERO) - V::Y * (9.81 * t.mass());
            force += f;
            moment += (V::from(t.pos) - origin).cross(f) + torque;
        }
        let down = -force.y;
        if down <= 0. || down > self.capacity || force.with_y(0.).length() > down * self.friction {
            return None;
        }
        let at = origin + V::new(-moment.z, 0., moment.x) / down;
        // The hull's edges face outwards, clockwise seen from above.
        for (p, q) in self.points.iter().zip(self.points.iter().cycle().skip(1)) {
            if (*q - *p).cross(at - *p).y > 1e-5 {
                return None;
            }
        }
        Some(force.length() / down)
    }
}

// Andrew's monotone chain in the horizontal plane.
fn footprint(mut points: Vec<V>) -> Vec<V> {
    points.sort_by(|a, b| a.x.total_cmp(&b.x).then(a.z.total_cmp(&b.z)));
    let mut rim: Vec<V> = Vec::new();
    for _ in 0..2 {
        let start = rim.len();
        for &p in &points {
            while rim.len() >= start + 2 {
                let q = rim[rim.len() - 1];
                if (q - rim[rim.len() - 2]).cross(p - q).y < 0. {
                    break;
                }
                rim.pop();
            }
            rim.push(p);
        }
        rim.pop();
        points.reverse();
    }
    rim
}

impl World {
    pub(crate) fn bedding(&mut self, faces: Vec<(ThingId, ThingId, Vec<V>)>) {
        let mut blocks: Vec<Block> = Vec::new();
        for (lo, hi, points) in faces {
            let (Some(a), Some(b)) = (self.thing(lo), self.thing(hi)) else { continue };
            if a.free || !b.free {
                continue;
            }
            let Some(body) = b.body else { continue };
            let friction = self.table.get(a.place.stuff).friction.min(self.table.get(b.place.stuff).friction);
            let stuff = self.table.get(a.place.stuff);
            let area = crate::hull::area_vector(&points).length();
            let capacity = 1000. * area * stuff.strong * a.sound() * self.holds.reserve[lo as usize].section;
            if let Some(block) = blocks.iter_mut().find(|g| g.body.with(&body)) {
                block.below.push(lo);
                block.capacity += capacity;
                block.points.extend(points);
                block.friction = block.friction.min(friction);
            } else {
                blocks.push(Block { body, points, friction, capacity, parts: self.bodies.members(body), below: vec![lo] });
            }
        }
        // Only a distributed bearing surface can retain its load paths.
        // Isolated contacts and loose offcuts use the point solver.
        if blocks.iter().map(|b| b.below.len()).sum::<usize>() < 3 {
            return;
        }
        blocks.retain_mut(|b| {
            b.points = footprint(std::mem::take(&mut b.points));
            b.points.len() >= 3 && b.balance(self).is_some()
        });
        if blocks.is_empty() {
            return;
        }
        let mut seen = vec![false; self.things.span()];
        let mut members = Vec::new();
        let mut below: Vec<_> = blocks.iter().flat_map(|b| b.parts.iter().chain(&b.below).copied()).collect();
        while let Some(id) = below.pop() {
            let i = id as usize;
            if std::mem::replace(&mut seen[i], true) {
                continue;
            }
            let Some(t) = self.thing(id) else { continue };
            let Some(body) = t.body else { continue };
            let joins = self.holds.of(id).iter().filter(|&&k| !self.holds.list[k].broken).count();
            below.extend(self.holds.joined(id));
            members.push(Member {
                id,
                body,
                weight: t.mass(),
                sound: t.sound(),
                load: self.holds.load[i],
                strain: self.holds.strain[i],
                joins,
            });
        }
        self.bedding.stacks.push(Stack { members, blocks });
        self.balance();
    }

    pub(crate) fn balance(&mut self) {
        let _work = crate::trace::work(crate::trace::Weighing, "balance", 0);
        if self.bedding.stacks.is_empty() {
            return;
        }
        let mut rest = std::mem::take(&mut self.holds.rest);
        rest.clear();
        rest.resize(self.things.span(), 0);
        let mut group = 0;
        let mut stacks = std::mem::take(&mut self.bedding.stacks);
        stacks.retain(|stack| {
            group += 1;
            let mut scale = 1f32;
            let mut stays = true;
            for m in &stack.members {
                let Some(t) = self.thing(m.id) else {
                    stays = false;
                    break;
                };
                let (pull, twist) = self.fields.on(t, self.table.get(t.place.stuff).magnetic, V::ZERO);
                if !t.body.is_some_and(|b| b.with(&m.body))
                    || t.vel != [0.; 3]
                    || t.sound() < m.sound - 0.001
                    || (t.mass() - m.weight).abs() > 0.001 * m.weight
                    || self.holds.of(m.id).iter().filter(|&&k| !self.holds.list[k].broken).count() != m.joins
                    || self.pulled.is_some_and(|(id, ..)| id == m.id)
                    || self.pressed.get(m.id as usize).is_some_and(|p| p[0] > 0.001 + 0.02 * m.load)
                    || pull.y.abs() > 0.001 * m.weight
                    || (!t.free && (pull != V::ZERO || twist != V::ZERO))
                    || self.bodies.joined(m.body)
                    || t.bath.is_some()
                {
                    stays = false;
                    break;
                }
            }
            for b in &stack.blocks {
                if let Some(ratio) = b.balance(self) {
                    scale = scale.max(ratio);
                } else {
                    stays = false;
                    break;
                }
            }
            for b in &stack.blocks {
                if stays {
                    self.bodies.seat(b.body);
                } else {
                    self.bodies.unseat(b.body);
                }
            }
            if !stays {
                for m in &stack.members { self.holds.notify(m.id, crate::holds::Change::Support); }
                return false;
            }
            // The cut faces share the total pressure in proportion
            // to their bearing capacities, not to the solver's point count.
            for b in &stack.blocks {
                let stress = self.bodies.heft(b.body) * 9.81 / b.capacity;
                for &id in &b.below {
                    if let Some(p) = self.holds.pressure.get_mut(id as usize) {
                        *p = p.max(stress);
                    }
                }
            }
            for m in &stack.members {
                let i = m.id as usize;
                rest[i] = group;
                self.holds.strain[i] = m.strain * scale;
                self.holds.load[i] = m.load * scale;
            }
            true
        });
        if stacks.is_empty() {
            rest.clear();
        }
        self.bodies.seats(&rest);
        self.holds.rest = rest;
        self.bedding.stacks = stacks;
    }
}
