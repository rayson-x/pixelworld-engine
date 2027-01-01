//! A fast moving solid sweeps the whole distance of a step. Making a hole costs
//! work. Pushing the rest over costs momentum. A single impact can do both.
use crate::bodies::{Body, STEP};
use crate::breaks::{Knock, KNOCK};
use crate::cells::Passage;
use crate::stuff::NONE;
use crate::{Event, Thing, ThingId, What, World};
use rapier3d::math::Vector as V;

/// At this speed a part crosses a 30 cm beam in one step.
const FAST: f32 = 18.;
/// Kilojoules to cut a square metre of it. What is softer than this bores through nothing: earth, thatch and
/// the like burst on what they run into like all that falls, however fast.
const HARD: f32 = 10.;
/// How many things one step of its way can be charged for.
const STRIKES: usize = 6;

#[derive(Clone, Copy, Debug)]
pub struct Impact {
    pub id: ThingId,
    pub target: ThingId,
    pub at: [f32; 3],
    pub through: bool,
    pub snapped: usize,
    /// Kilograms ejected, and additional solid pieces around the channel.
    pub plug: f32,
    pub split: usize,
    pub hole: Option<crate::cells::Hole>,
    /// Square metres seen along the path.
    pub area: f32,
    /// Kinetic energy of the incoming thing, then what it keeps, then heat and tearing, kJ.
    pub before: f32,
    pub after: f32,
    pub work: f32,
    /// Newton seconds received by the target, including what its holds took.
    pub impulse: f32,
}

impl World {
    /// Give a loose part its velocity, metres per second, and all that moves as one with it. The hand supplies the work.
    pub fn launch(&mut self, id: ThingId, velocity: [f32; 3]) -> bool {
        self.begin();
        let Some(th) = self.things.get_mut(id).filter(|th| th.free && !th.spent) else { return false };
        let Some(body) = th.body else { return false };
        let v = V::from(velocity);
        if !v.length_squared().is_finite() { return false; }
        // All of it as fast, and so it does not turn.
        if !self.bodies.alone(body) {
            self.bodies.slow(body, 0.);
            for other in self.bodies.members(body) {
                if let Some(th) = self.things.get_mut(other) { (th.vel, th.moved) = (velocity, true); }
            }
        }
        self.bodies.launch(body, v);
        let th = self.things.get_mut(id).unwrap();
        th.vel = velocity;
        th.moved = true;
        true
    }

    pub fn drain_impacts(&mut self) -> Vec<Impact> {
        std::mem::take(&mut self.impacts)
    }

    pub(crate) fn swift(&self, th: &Thing, b: Body) -> bool {
        let v = V::from(th.vel);
        if th.spent || th.limb > 0 || th.bath.is_some() || th.huge() {
            return false;
        }
        let fast = |v: V| v.length_squared() >= FAST * FAST;
        (fast(v)
            || self.fields.loaded() && {
                let f = self.fields.on(th, self.table.get(th.place.stuff).magnetic, V::ZERO).0;
                fast(v + f * (STEP / th.mass().max(0.0001)))
            })
            && self.bodies.alone(b) && self.bodies.solid(b)
    }

    /// Does this fast one run into anything in this step? If not, the library carries it on like all else.
    pub(crate) fn meets(&self, id: ThingId, spin: V) -> bool {
        let Some((th, body)) = self.things.get(id).and_then(|th| Some((th, th.body?))) else { return false };
        if self.passing.iter().any(|(a, _)| *a == id) {
            return true;
        }
        let v = self.gathers(th, body, spin).1;
        if self.table.get(th.place.stuff).rigidity < HARD && !self.lands(th, v) && self.fields.turned(V::from(th.pos), v, th.girth(), STEP).is_none() {
            return false;
        }
        self.bodies.sunk(&self.ground, body).is_some_and(|(_, face)| v.dot(face) < 0.)
            || self.fields.turned(V::from(th.pos), v, th.girth(), STEP).is_some()
            || self.bodies.sweep(body, V::from(th.pos), v, STEP, &[], FAST).is_some()
    }

    /// Can it come to the ground, or to the edge of the world, in this step? The library lets what is fast
    /// enough through both.
    fn lands(&self, th: &Thing, v: V) -> bool {
        let (g, at, wide) = (&self.ground, V::from(th.pos), th.shape.reach());
        let end = at + v * STEP;
        let low = at.y.min(end.y) - wide - g.cell;
        [at, 0.5 * (at + end), end].into_iter().any(|p| {
            [(-wide, -wide), (-wide, wide), (wide, -wide), (wide, wide), (0., 0.)].into_iter()
                .any(|(x, z)| g.at(p.x + x, p.z + z).is_none_or(|i| g.height[i] > low))
        })
    }

    /// Its velocity before this step, and with what pulls and pushes it in the step; and the pull of the fields.
    fn gathers(&self, th: &Thing, body: Body, spin: V) -> (V, V, V) {
        // The conductor may already have spent part of its speed on induction this step.
        let old = V::from(self.bodies.pose(body).map_or(th.vel, |p| p.2));
        let f = self.fields.on(th, self.table.get(th.place.stuff).magnetic, spin).0;
        (old, old + ((f + th.load_at(old)) / th.mass() - 9.81 * V::Y) * STEP, f)
    }

    // This step is charged here instead of in the contact solver. The body goes
    // back after the step so it cannot move, or pay for the same impact, twice.
    pub(crate) fn fly_solid(&mut self, id: ThingId, spin: V) {
        let _work = crate::trace::work(crate::trace::Breaking, "fly_solid", 1);
        let Some(th) = self.things.get(id) else { return };
        let Some(body) = th.body else { return };
        if !self.bodies.alone(body) {
            return;
        }
        let (m, mut at) = (th.mass(), V::from(th.pos));
        let (old, mut v, f) = self.gathers(th, body, spin);
        let mut sound = crate::blast::Sonic::from_drag(th, old);
        self.field_work.record(f.dot(old), f.dot(v));
        let h = V::from(th.shape.half());
        let d = V::from(th.turned_back(v.normalize_or_zero().into())).abs();
        let radius = (V::new(h.y * h.z, h.x * h.z, h.x * h.y).dot(d)).sqrt();
        let radius = match th.shape {
            crate::things::Shape::Ball { r } => r,
            _ => radius.max(0.001),
        };
        let girth = th.girth();
        self.shaded = false;
        let mut skip = self.passing.iter().position(|(a, _)| *a == id).map_or(Vec::new(), |i| self.passing.swap_remove(i).1);
        let mut left = STEP;
        let mut landed = None;
        let mut hit = false;
        let (mut strikes, mut along) = (0, Vec::new());
        // The ground may have come up about it since it last moved. A sweep only finds what lies ahead,
        // and it would go on down through the world: it lands where it is, set on the ground.
        let mut sunk = self.bodies.sunk(&self.ground, body).filter(|&(_, face)| v.dot(face) < 0.);
        while left > 0. && v.length_squared() > 1e-6 {
            self.bodies.weighed();
            // It goes as it goes until something stops it, or until its motion is turned.
            let turn = self.fields.turned(at, v, girth, left);
            let until = turn.map_or(left, |t| t.0);
            let met = match sunk.take() {
                Some((depth, face)) => {
                    at += face * depth;
                    Some((0., None, face))
                }
                None => self.bodies.sweep(body, at, v, until, &skip, FAST),
            };
            if let Some(path) = &mut sound {
                let seconds = met.as_ref().map_or(until, |hit| hit.0);
                path.along(self, at, at + v * seconds, seconds);
            }
            let Some((t, target, normal)) = met else {
                at += v * until;
                left -= until;
                let Some((_, on)) = turn else { break };
                self.tell_turn(at, m, v, on);
                v = on;
                continue;
            };
            hit = true;
            at += v * t;
            left -= t;
            let Some(mut target) = target else {
                // Skimming the floor is not the same blow as hitting it head on.
                let speed = (-v.dot(normal)).max(0.);
                let impulse = speed * m;
                let along = v + normal * speed;
                let rest = along.normalize_or_zero() * (along.length() - 0.7 * speed).max(0.);
                landed = Some((Knock { id, dir: normal.into(), closing: speed, speed, impulse, felt: impulse, ..Default::default() }, v));
                v = rest;
                at += normal * 0.0001;
                break;
            };
            // Something else broke it up in this same step: there is nothing there any more.
            if self.thing(target).is_none() {
                skip.push(target);
                continue;
            }
            // Of what is hollow it meets the walls, one after the other, if it gets through the first.
            let huge = self.thing(target).is_some_and(|t| t.huge());
            if !huge && self.thing(target).is_some_and(|t| t.wall > 0.) && self.pierces(id, target, v, radius) {
                self.unfold(target);
                continue;
            }
            let result = if huge {
                self.strike_part(id, target, at, &mut v, radius)
            } else if let Some(broke) = self.breach(id, target, at, t, &mut v, radius, &mut skip) {
                broke
            } else {
                match self.drill(id, &mut target, at, t, &mut v, radius, &mut skip) {
                    Passage::Clear => { skip.push(target); continue; }
                    Passage::Through(hit) => hit,
                    Passage::Blocked => self.strike_part(id, target, at, &mut v, radius),
                }
            };
            let target = result.target;
            // What did not let it through goes on with it, unless it still stands.
            let stop = !result.through && self.thing(target).is_some_and(|t| !t.free);
            if !result.through {
                skip.push(target);
                along.push(target);
            }
            strikes += 1;
            if self.impacts.len() < crate::EVENTS {
                self.impacts.push(result)
            }
            if stop || strikes >= STRIKES {
                break;
            }
        }
        // The plug and loose rim still have their first solver step ahead of
        // them. Count its travel too before deciding that the two are clear.
        skip.retain(|&n| {
            !along.contains(&n) && self.thing(n).is_some_and(|t| at.distance(V::from(t.nearest(at.into()))) <= radius + 0.005 + V::from(t.vel).length() * STEP)
        });
        if !skip.is_empty() {
            self.passing.push((id, skip));
        }
        self.bodies.remove(body);
        let Some(th) = self.things.get_mut(id) else { return };
        th.body = None;
        // The next step uses the new velocity with the sampled air.
        if hit {
            th.pushed = [0., th.place.borne(&self.table), 0.];
        }
        (th.pos, th.was, th.vel, th.moved) = (at.into(), old.into(), v.into(), true);
        if let Some((k, incoming)) = landed {
            // Only what did not displace soil or break the part becomes heat.
            let th = self.thing(id).unwrap();
            let k = Knock { at: Some(th.low()), ..k };
            let (limit, most, hard) = (self.limit(th), self.cracks(th), self.cushioned(th, None, k.closing, k.dir, th.low(), k.speed));
            let before = 0.0005 * m * incoming.length_squared();
            let after = 0.0005 * m * v.length_squared();
            let ground = (self.breaks_in(&k).unwrap_or_else(|| self.dent(&k)) * 0.001).min(before - after);
            let cost = if hard > limit { 0.0005 * m * crate::math::square(hard.min(most)) } else { 0. };
            let left = (before - after - ground).max(0.);
            let rest = (left - cost).max(0.);
            let soil = self.ground.at(at.x, at.z);
            let stuff = soil.map_or(NONE, |i| self.ground.soil[i].stuff);
            let heat = self.burst(at, -V::from(k.dir), radius, k.closing, rest, stuff);
            self.swept_landing(id, -incoming.y, v.y, before, after, 0., cost.min(left), ground, rest - heat, heat);
            self.warm(heat, &[id], soil);
            self.knocked(k);
        }
    }

    /// Has it the energy to shear a hole as wide as itself through one wall of something hollow, and the weight to drive
    /// out what was in it? Or to break something out of that wall?
    fn pierces(&self, id: ThingId, target: ThingId, v: V, radius: f32) -> bool {
        let (m, th) = (self.thing(id).unwrap().mass(), self.thing(target).unwrap());
        let mass = self.heft(th);
        let shear = 2. * std::f32::consts::PI * radius * th.wall;
        let plug = 0.5 * shear * radius * self.table.get(th.place.stuff).density;
        let available = 0.0005 * m * mass / (m + mass) * (v - V::from(th.vel)).length_squared();
        plug <= crate::bites::STOPS * m && available > shear * self.rigidity(target) || available > crate::bites::CHIP * self.takes(th)
    }

    /// What comes at `v` upon a thing at a place: how fast that place goes itself, and how heavy all that moves as one with
    /// the thing is to a push there that way. What can turn gives more easily at its ends.
    pub(crate) fn meeting(&self, th: &Thing, at: V, v: V) -> (V, f32) {
        let Some(b) = th.body.filter(|_| th.free) else { return (V::ZERO, th.mass()) };
        let u = self.bodies.going_at(b, at);
        (u, self.bodies.heft_at(b, at, (v - u).normalize_or_zero()))
    }

    /// They go on together from here, unless what holds the target takes the entire blow.
    fn strike_part(&mut self, id: ThingId, target: ThingId, at: V, v: &mut V, radius: f32) -> Impact {
        let th = self.thing(target).unwrap();
        let (stuff, moving) = (th.place.stuff, th.free);
        let m = self.thing(id).unwrap().mass();
        let (u, mass) = self.meeting(th, at, *v);
        let mu = m * mass / (m + mass);
        let rel = *v - u;
        let dir = rel.normalize_or_zero();
        let closing = rel.length();
        let work = 0.0005 * mu * closing * closing;
        if let Some(target) = self.dented(target, at, dir, work) {
            // It folds, and that takes it: they go on together, or it is stopped there.
            let (down, before, impulse) = (-v.y, 0.0005 * m * v.length_squared(), if moving { mu } else { m } * closing);
            *v -= dir * (impulse / m);
            let after = 0.0005 * m * v.length_squared();
            self.swept_landing(id, down, v.y, before, after, 0., work, 0., 0., 0.);
            if moving { self.shove(&[(target, dir * impulse, at)]); }
            return Impact { id, target, at: at.into(), plug: 0., split: 0, hole: None, through: false, snapped: 0, area: 0., before, after, work, impulse };
        }
        let grip = if moving { 0. } else { self.grips(target, dir.into()) * 1000. * KNOCK };
        let impulse = (mu * (closing + grip / mass)).min(m * closing);
        let down = -v.y;
        let before = 0.0005 * m * v.length_squared();
        *v -= dir * (impulse / m);
        let after = 0.0005 * m * v.length_squared();
        let transferred = (impulse - grip).max(0.);
        if !moving { self.passes(target, at, dir * impulse.min(grip)); }
        let change = dir * (transferred / mass);
        let moved = 0.5 * transferred * transferred / mass;
        let work = (0.001 * (impulse * closing - 0.5 * impulse * impulse / m - moved)).max(0.);
        let mut result = Impact { id, target, at: at.into(), plug: 0., split: 0, hole: None, through: false, snapped: 0, area: 0., before, after, work, impulse };
        let passed = 0.001 * (moved + u.dot(dir) * transferred);
        let heat = self.burst(at, dir, radius, closing, work, stuff);
        self.swept_landing(id, down, v.y, before, after, passed, 0., 0., work - heat, heat);
        self.warm(heat, &[id, target], None);
        if moving {
            self.shove(&[(target, dir * transferred, at)]);
        } else if transferred > 0. {
            result.snapped = self.holds.of(target).iter().filter(|&&k| !self.holds.list[k].broken).count();
            self.let_go(target, change.into());
            self.events.push(Event { what: What::Snap, at: at.into(), size: grip / (3000. * KNOCK), stuff });
        }
        if transferred > 0. {
            self.knocked(Knock { id: target, dir: dir.into(), speed: change.length(), impulse, felt: impulse, ..Default::default() });
        }
        self.events.push(Event { what: What::Thud, at: at.into(), size: impulse / 100., stuff });
        result
    }
}
