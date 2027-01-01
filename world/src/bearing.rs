//! A support need not be glued in place. An assembly carries the loads on its
//! parts, less the acceleration they share. A free fall alone asks nothing of a join.
use crate::bodies::{Touch, STEP};
use crate::breaks::{Knock, SETTLED, SNAP};
use crate::holds::BUILT;
use crate::things::{rotate, Slots, Thing, ThingId, Things};
use crate::{Event, What, World};
use rapier3d::math::Vector as V;

/// A material must be over its limit for a tenth of a second. A short pulse
/// belongs to the collision rule, which already accounts for the blow.
const CRUSH: u8 = 6;

#[derive(Default, Clone, Copy, PartialEq)]
struct Load {
    force: V,
    moment: V,
    plus: V,
    minus: V,
    applied: V,
    twist: V,
    age: u8,
    compressed: f32,
    stress: f32,
    crush: u8,
    previous: V,
    earlier: V,
    seen: bool,
    area: f32,
    centre: V,
    radius2: f32,
    left: V,
}

impl Load {
    /// Only the part present through a knock (three steps) is a steady
    /// pressure. A foot landing after a kick must not pay for it twice.
    fn sustained(&self) -> (V, V) {
        if self.force == V::ZERO {
            return (V::ZERO, V::ZERO);
        }
        let n = self.force.normalize_or_zero();
        let load = self.force.length().min(self.previous.dot(n)).min(self.earlier.dot(n)).max(0.);
        let scale = load / self.force.length().max(0.001);
        (n * load, self.moment * scale)
    }
}

#[derive(Default)]
pub(crate) struct Bearing {
    // Include supports after contact ends: forces have two previous samples
    // and the reaction on a standing support continues to decay.
    affected: Slots,
    loads: Vec<Load>,
    flats: Vec<Bed>,
}

impl Bearing {
    pub fn rest(&mut self, lower: &Thing, upper: &Thing, at: [f32; 3], area: f32) {
        self.flats.push(Bed { lower: lower.id, upper: upper.id, on_lower: lower.to_local(at), on_upper: upper.to_local(at), area });
    }

    pub fn begin(&mut self, things: &Things) {
        self.flats.retain(|s| {
            let (Some(a), Some(b)) = (things.get(s.lower), things.get(s.upper)) else { return false };
            V::from(a.to_world(s.on_lower)).distance(V::from(b.to_world(s.on_upper))) < 0.01
        });
        self.loads.resize(things.span(), Load::default());
        for id in self.affected.ids() {
            let Some(p) = self.loads.get_mut(id as usize) else { continue };
            *p = Load { age: p.age, crush: p.crush, previous: p.force, earlier: p.previous, ..Default::default() };
        }
    }

    pub fn forget(&mut self, id: ThingId) {
        self.affected.remove(id);
        self.flats.retain(|s| s.lower != id && s.upper != id);
        if let Some(p) = self.loads.get_mut(id as usize) {
            *p = Load::default();
        }
    }

    pub fn apply(&mut self, id: ThingId, force: V, twist: V) {
        if let Some(p) = self.loads.get_mut(id as usize) {
            self.affected.insert(id);
            p.applied += force;
            p.twist += twist;
        }
    }

    pub fn touch(&mut self, th: &Thing, touch: &Touch, dir: [f32; 3]) {
        // A sweep can create a fresh piece before the physics step.
        if th.id as usize >= self.loads.len() {
            self.loads.resize(th.id as usize + 1, Load::default());
        }
        self.affected.insert(th.id);
        let p = &mut self.loads[th.id as usize];
        let force = V::from(dir) * (touch.impulse / STEP);
        let at = V::from(touch.at) - V::from(th.pos);
        // Downward pressure on standing supports is already in pressed[].
        let extra = if th.free { force } else { force.with_y(force.y.max(0.)) };
        p.force += extra;
        p.moment += at.cross(extra);
        let local = V::from(th.turned_back(force.into()));
        p.plus += local.max(V::ZERO);
        p.minus += (-local).max(V::ZERO);
    }
}

struct Link {
    k: usize,
    a: usize,
    b: usize,
    area: f32,
    force: V,
    at: V,
}

impl World {
    /// The most loaded join or section, including a sustained contact.
    pub fn stress(&self, id: ThingId) -> f32 {
        let i = id as usize;
        let pressure = self.bearing.loads.get(i).map_or(0., |p| p.stress);
        let section = self.holds.pressure.get(i).copied().unwrap_or_default();
        self.strain(id).max(pressure).max(section)
    }

    fn pressure(&mut self) -> Vec<ThingId> {
        let loads = &mut self.bearing.loads;
        let mut pressed = Vec::new();
        let mut kept = 0;
        self.holds.reserve.resize(self.things.span(), Default::default());
        self.holds.pressure.resize(self.things.span(), 0.);
        let fresh = self.ticks <= SETTLED && !self.fields.loaded();
        let contact = &mut self.fields.contact;
        self.bearing.affected.include(&self.things.motion);
        for &(id, ratio) in &self.holds.compressed {
            self.bearing.affected.insert(id);
            if let Some(load) = loads.get_mut(id as usize) {
                load.compressed = load.compressed.max(ratio);
            }
        }
        // Contacts which persist, as opposed to a single blow. Count the full
        // opposing pressures as well as the net push: they cancel on a trapped piece.
        for id in self.bearing.affected.ids() {
            let i = id as usize;
            let Some(th) = self.things.get(id) else { continue };
            let Some(p) = loads.get_mut(i) else { continue };
            if th.free && !self.holds.seated(th.id) { self.holds.pressure[i] = 0.; }
            let touched = p.plus != V::ZERO || p.minus != V::ZERO;
            p.age = if touched { p.age.saturating_add(1) } else { 0 };
            let joined = th.free && th.body.is_some_and(|b| !self.bodies.alone(b));
            if !th.free {
                // Ordinary downward weight is already spread over the seats.
                let (f, torque) = p.sustained();
                if f.length_squared() > 0.01 || i < contact.len() {
                    if contact.len() <= i {
                        contact.resize(i + 1, (V::ZERO, V::ZERO));
                    }
                    let (force, moment) = &mut contact[i];
                    let old = (*force, *moment);
                    *force = *force * 0.7 + f * 0.3;
                    *moment = *moment * 0.7 + torque * 0.3;
                    if (*force, *moment) != old { self.holds.notify(th.id, crate::holds::Change::Pull); }
                    if force.length_squared() > 0.01 {
                        kept = i + 1;
                    }
                }
            } else if i < contact.len() {
                contact[i] = (V::ZERO, V::ZERO);
            }
            let s = self.table.get(th.place.stuff);
            let mut over = 0.0f32;
            if p.age >= 2 && !th.spent && s.tough > 0. {
                // A standing piece has its own measured support below it in
                // Holds. Count the same load only once. A moving assembly
                // also pushes back through the joins between its members.
                let opposed = if joined { p.plus.max(p.minus) } else { p.plus.min(p.minus) };
                over = th.pinched(&self.table, opposed * 0.001);
            }
            // The same allowance as a built-in foot for the weight the assembly
            // was made to stand under. A weight brought in later gets no allowance.
            let reserve = &mut self.holds.reserve[i];
            if fresh && joined && over > 0. {
                let own = self.bodies.heft(th.body.unwrap()) * 9.81;
                let share = (own / p.force.length().max(1.)).min(1.);
                reserve.contact = reserve.contact.max(over * share / BUILT);
            }
            let stress = (over / reserve.contact).max(if th.free { 0. } else { p.compressed });
            p.stress = stress;
            let squeezed = stress > 1.;
            p.crush = if squeezed { p.crush.saturating_add(1) } else { 0 };
            if p.crush >= CRUSH {
                if crate::trace::debug(crate::trace::Weighing) {
                    crate::trace::said!(Weighing, "squeezed #{}: contact ratio {over:.2}, section overloaded {}", i, p.compressed);
                }
                pressed.push((th.id, stress));
            }
        }
        contact.truncate(kept);
        // Once the weakest sections buckle the load above changes.
        // Bound the amount of crushing from a single estimate of it.
        const FAILURES: usize = 8;
        if pressed.len() > FAILURES {
            pressed.sort_unstable_by(|a, b| b.1.total_cmp(&a.1).then(a.0.cmp(&b.0)));
            pressed.truncate(FAILURES);
        }
        pressed.into_iter().map(|(id, _)| id).collect()
    }

    /// Send the unbalanced part of each force through the body. Return whole
    /// lots, so that each has to be regrouped just once.
    fn test_joins(&mut self) -> Vec<ThingId> {
        // What bends is borne by its springs, and they say when it breaks.
        let bent = self.bent();
        let loads = &mut self.bearing.loads;
        self.holds.load.resize(self.things.span(), 0.);
        self.holds.strain.resize(self.things.span(), 0.);
        let mut split = Vec::new();
        let mut edges = Vec::new();
        let mut lot = Vec::new();
        for part in self.things.moving().filter(|th| th.free) {
            if self.holds.seated(part.id) || bent.contains(&part.id) { continue; }
            let Some(body) = part.body else { continue };
            if self.bodies.alone(body) {
                self.holds.load[part.id as usize] = 0.;
                self.holds.strain[part.id as usize] = 0.;
                continue;
            }
            if loads.get(part.id as usize).is_none_or(|p| p.seen) {
                continue;
            }
            self.bodies.members_into(body, &mut lot);
            if lot.iter().any(|&id| id as usize >= loads.len()) {
                continue;
            }
            edges.clear();
            let mut kg = 0.;
            let mut force = V::ZERO;
            let mut touch = false;
            let mut twist = V::ZERO;
            let (centre, spin) = self.bodies.rotation(body);
            for &id in &lot {
                let th = self.things.get(id).unwrap();
                let p = &mut loads[id as usize];
                p.seen = true;
                self.holds.load[id as usize] = 0.;
                self.holds.strain[id as usize] = 0.;
                let (f, moment) = p.sustained();
                p.moment = (moment + p.twist) * 0.001;
                p.left = (p.applied + f) * 0.001;
                touch |= p.left != V::ZERO || p.moment != V::ZERO;
                kg += th.mass();
                force += p.left;
                twist += p.moment + (V::from(th.pos) - centre).cross(p.left);
            }
            if !touch && spin == V::ZERO {
                continue;
            }
            let mut any = false;
            let alpha = if twist == V::ZERO { V::ZERO } else { self.bodies.angular_acceleration(body, twist) };
            let acceleration = force / kg.max(0.001);
            for &id in &lot {
                let i = id as usize;
                let th = self.things.get(id).unwrap();
                let offset = V::from(th.pos) - centre;
                // Even at constant speed a turn needs inward acceleration.
                // Convert m/s² to kN/kg to match the other two terms. This
                // is load on the joins only: Rapier already moved the part.
                let inward = spin.cross(spin.cross(offset)) * 0.001;
                loads[i].left -= th.mass() * (acceleration + alpha.cross(offset) + inward);
                if alpha != V::ZERO {
                    let half = V::from(th.shape.half());
                    let inertia = (V::splat(half.length_squared()) - half * half) * (th.mass() / 3.);
                    let local = inertia * V::from(th.turned_back(alpha.into()));
                    loads[i].moment -= V::from(rotate(th.rot, local.into()));
                }
                any |= loads[i].left.length_squared() > 1e-6 || loads[i].moment.length_squared() > 1e-6;
                for &k in self.holds.of(id) {
                    let h = &self.holds.list[k];
                    if h.a != id || h.broken {
                        continue;
                    }
                    // One that has come since is looked at next time.
                    let Some(other) = h.b.filter(|&o| (o as usize) < loads.len()) else { continue };
                    let j = other as usize;
                    self.bearing.affected.insert(other);
                    loads[i].area += h.area;
                    loads[j].area += h.area;
                    let at = V::from(th.to_world(h.on_a));
                    for side in [i, j] {
                        loads[side].centre += h.area * at;
                    }
                    edges.push(Link { k, a: i, b: j, area: h.area, force: V::ZERO, at });
                }
            }
            if !any {
                continue;
            }
            if let [e] = edges.as_mut_slice() {
                // With a single join the two residuals are equal and
                // opposite. Their half difference balances them directly.
                e.force = (loads[e.a].left - loads[e.b].left) * 0.5;
            } else {
                // Let each unbalanced force travel through the faces, wide ones first.
                // A bounded relaxation also shares a load round both sides of a loop.
                for _ in 0..10 {
                    for edge in &mut edges {
                        let (a, b) = (edge.a, edge.b);
                        let f = (loads[a].left / loads[a].area.max(1e-7) - loads[b].left / loads[b].area.max(1e-7)) * (edge.area * 0.65);
                        edge.force += f;
                        loads[a].left -= f;
                        loads[b].left += f;
                    }
                }
            }
            // What remains after the forces are balanced is the couple
            // the joins must carry between them, with their actual spread.
            for &id in &lot {
                let p = &mut loads[id as usize];
                p.centre /= p.area.max(1e-7);
            }
            for e in &edges {
                for (i, f) in [(e.a, e.force), (e.b, -e.force)] {
                    let p = &mut loads[i];
                    let position = V::from(self.things.get(i as u32).unwrap().pos);
                    p.moment += (position - e.at).cross(f);
                    p.radius2 += e.area * e.at.distance_squared(p.centre);
                }
            }
            let mut failed = false;
            for e in &edges {
                let h = self.holds.list[e.k];
                let a = self.things.get(h.a).unwrap();
                let face = V::from(rotate(a.rot, h.face)).normalize_or_zero();
                let normal = e.force.dot(face).max(0.);
                let across = (e.force.length_squared() - normal * normal).max(0.).sqrt();
                let firm = self.holds.firm(e.k, &self.things, &self.ground, &self.table);
                let stood = firm.at(0.) * h.area;
                let braced = firm.at(V::from(h.face).length()) / firm.at(0.).max(1e-6);
                let mut stress = across.max(normal / braced);
                for i in [e.a, e.b] {
                    let p = &loads[i];
                    let reach = (p.radius2 / p.area).max(e.area).max(0.0025).sqrt();
                    let bending = p.moment.length() * (e.area / p.area) / reach;
                    stress = stress.max(bending);
                }
                for i in [e.a, e.b] {
                    self.holds.load[i] = self.holds.load[i].max(e.force.length());
                    self.holds.strain[i] = self.holds.strain[i].max(stress / stood.max(1e-8)).min(9.);
                }
                if stress > stood && h.until == 0 && !self.holds.back(&[h.a]) {
                    if crate::trace::debug(crate::trace::Weighing) {
                        crate::trace::said!(Weighing, "sever {} #{} to #{} f {:?} face {:?} stood {}", e.k, e.a, e.b, e.force, face, stood);
                    }
                    self.holds.undo(e.k);
                    self.holds.overloads += 1;
                    self.events.push(Event { what: What::Snap, at: e.at.into(), size: stood / SNAP, stuff: a.place.stuff });
                    failed = true;
                }
            }
            if failed {
                split.extend_from_slice(&lot);
            }
        }
        split
    }

    pub(crate) fn bear(&mut self) {
        let pressed = self.pressure();
        let mut split = self.test_joins();
        // Detach all failures before regrouping. A hundred crushed pieces of
        // one body require only one search for the remaining connected parts.
        for &id in &pressed {
            let Some(t) = self.things.get(id) else { continue };
            if t.free && t.body.is_some_and(|b| !self.bodies.alone(b)) {
                if !split.contains(&id) {
                    split.extend(self.moves_with(id));
                }
                self.holds.drop(id);
            }
        }
        self.regroup(&split);
        for id in pressed {
            // A slow load gives no kick to the halves.
            self.shatter(Knock { id, ..Default::default() }, 1.);
        }
    }
}

/// Two matching faces can still pass compression after parting.
/// Keep them only while the centres stay within a centimetre.
struct Bed {
    lower: ThingId,
    upper: ThingId,
    on_lower: [f32; 3],
    on_upper: [f32; 3],
    area: f32,
}

struct Seat {
    capacity: f32,
    at: V,
    contact: Touch,
}

impl World {
    /// Rigid contact has many possible solutions. A flat bearing surface
    /// supports the weight across the whole section even when the solver
    /// happens to use just one corner. Fit a linear pressure, no tension.
    pub(crate) fn seated(&self, touches: &[Touch]) -> (Vec<bool>, Vec<Touch>) {
        let mut omit = Vec::new();
        let mut flat = Vec::new();
        if self.bearing.flats.len() < 3 {
            return (omit, flat);
        }
        let mut groups: Vec<(crate::bodies::Body, Vec<Seat>)> = Vec::new();
        for bed in &self.bearing.flats {
            let (Some(a), Some(b)) = (self.things.get(bed.lower), self.things.get(bed.upper)) else { continue };
            // A thin layer of rubble between the two faces can still
            // carry pressure until they part and it falls to the ground.
            let Some(body) = b.body else { continue };
            if !b.free || (a.free && !a.spent) {
                continue;
            }
            if self.bodies.alone(body) || V::from(b.was).length_squared() > 0.09 {
                continue;
            }
            let stuff = self.table.get(a.place.stuff);
            let section = |th: &Thing| (th.place.mass + th.place.ash) / (2. * th.tall() * stuff.density).max(0.01);
            let capacity = bed.area.min(section(a)).min(section(b)) * stuff.strong * a.sound().min(b.sound());
            let at = a.to_world(bed.on_lower);
            let contact = Touch { a: Some(a.id), b: Some(b.id), at, dir: [0., 1., 0.], closing: 0., share: 1., impulse: 0. };
            let seat = Seat { at: at.into(), capacity, contact };
            if let Some((_, seats)) = groups.iter_mut().find(|(h, _)| h.with(&body)) {
                seats.push(seat);
            } else {
                groups.push((body, vec![seat]));
            }
        }
        for (body, seats) in groups {
            if seats.len() < 3 {
                continue;
            }
            let area: f32 = seats.iter().map(|s| s.capacity).sum();
            if area < 1e-5 {
                continue;
            }
            let centre: V = seats.iter().map(|p| p.at * (p.capacity / area)).sum();
            let (mut xx, mut xz, mut zz) = (0., 0., 0.);
            for s in &seats {
                let d = s.at - centre;
                xx += s.capacity * d.x * d.x;
                zz += s.capacity * d.z * d.z;
                xz += s.capacity * d.x * d.z;
            }
            let det = xx * zz - xz * xz;
            if det < 1e-6 {
                continue;
            }
            let (mid, _) = self.bodies.rotation(body);
            let mut load = V::Y * (self.bodies.heft(body) * 9.81);
            let mut torque = (mid - centre).cross(load);
            for id in self.bodies.members(body) {
                let Some(p) = self.bearing.loads.get(id as usize) else { continue };
                let th = self.things.get(id).unwrap();
                load -= p.applied;
                torque -= p.twist + (V::from(th.pos) - centre).cross(p.applied);
            }
            let mut supports = vec![];
            let mut measured = 0.;
            for (i, t) in touches.iter().enumerate() {
                let [Some(a), Some(b)] = [t.a, t.b].map(|id| id.and_then(|i| self.things.get(i))) else { continue };
                let (other, dir) = if a.body.is_some_and(|b| b.with(&body)) {
                    (b, -V::from(t.dir))
                } else if b.body.is_some_and(|b| b.with(&body)) {
                    (a, V::from(t.dir))
                } else {
                    continue;
                };
                if !other.free || other.spent {
                    supports.push(i);
                    measured += dir.y * t.impulse;
                } else {
                    let f = dir * (t.impulse / STEP);
                    load -= f;
                    torque -= (V::from(t.at) - centre).cross(f);
                }
            }
            // Only while standing almost squarely on these seats.
            // If it starts to slide or tip, use the moving contacts instead.
            if measured <= 0. || load.y <= 0. || load.with_y(0.).length() > 0.05 * load.y {
                continue;
            }
            let gradient = V::new(zz * torque.z + xz * torque.x, 0., -xx * torque.x - xz * torque.z) / det;
            let pressure = |s: &Seat| (load.y / area + gradient.dot(s.at - centre)).max(0.) * s.capacity;
            let total: f32 = seats.iter().map(pressure).sum();
            if total > load.y * 1.1 {
                continue;
            }
            omit.resize(touches.len(), false);
            for i in supports {
                omit[i] = true;
            }
            for s in &seats {
                flat.push(Touch { impulse: pressure(s) * (load.y / total) * STEP, ..s.contact });
            }
        }
        (omit, flat)
    }
}
