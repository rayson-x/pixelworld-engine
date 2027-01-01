//! What is loose costs by what it does, not by how much of it there is.
//!
//! What gets nowhere lies by itself, as firm as what stands: nothing is reckoned for it until something comes at it,
//! something pushes at it, or what it lies on goes. A heap comes to rest from below, piece by piece, and what is still
//! on its way costs no more for all that lies there already.
//!
//! And only so many move at once as what they are. Over that the lightest go as rubble does (`Bodies::crumble`): through
//! each other, but not through what stands or lies; and where they come to lie they are themselves again.
use super::*;

/// Metres the furthest end of a thing gets at the most in so many steps when it lies.
const NOWHERE: f32 = 0.012;
const LOOKS: u64 = 20;
/// Of what lies this share is asked in each step whether what bears it is still there.
const ROUND: u32 = 3;
/// Metres per second. What comes on slower stirs nothing, and neither does what could not give the other so much.
const COMES: f32 = 0.4;
const STIRS: f32 = 0.3;
/// Steps of motion ahead of which it is seen coming. It has to be there in time to be borne up from below.
const AHEAD: f32 = 3.;
/// Half as long as this, metres, a thing is measured as it lies and not by the upright box round it.
const LONG: f32 = 4.;
/// Of more parts than this nothing lies by itself: a storey goes on bearing on what is under it, step for step.
const FEW: usize = 8;
/// The share of its own weight, and of what is pressed on it, that holds what lies against a push.
const HOLDS: f32 = 0.7;
/// Seconds what fell as rubble has to be still before it is itself again.
pub(super) const LANDED: f32 = 0.12;
/// So many parts move at once as what they are, and the heaviest bodies whatever they have.
pub(super) const MOST: usize = 600;
const HEAVY: usize = 60;
/// More moving parts than this are not swept from step to step any more, but for what is shot (`flights`).
const CROWD: usize = 120;
/// Kilograms. What is heavier is swept in a crowd too.
pub(super) const HEFTY: f32 = 400.;

/// What lies by itself, by the numbers of the bodies.
#[derive(Default)]
pub(super) struct Beds {
    at: Slots,
    /// Those that go as rubble does only because there are too many.
    pub light: Slots,
    /// So many move that the lighter ones are not swept.
    pub crowded: bool,
    all: Vec<Bed>,
    seen: Vec<Seen>,
}

/// What a body lies on, part by part: a body of many parts may lose just that one, or turn where it is. And how it
/// presses on those that stand.
#[derive(Default)]
struct Bed {
    on: Vec<On>,
    press: Vec<Touch>,
}

/// Where a body was when it was last looked at.
#[derive(Clone, Copy)]
struct Seen {
    step: u64,
    generation: u32,
    pose: Pose,
    /// It got nowhere since the look before.
    quiet: bool,
}

impl Beds {
    #[inline]
    pub fn has(&self, h: RigidBodyHandle) -> bool {
        self.at.has(h.into_raw_parts().0)
    }

    pub fn forget(&mut self, h: RigidBodyHandle) {
        let i = h.into_raw_parts().0;
        if self.at.has(i) {
            self.at.remove(i);
            self.all[i as usize] = Bed::default();
        }
    }

    pub fn ids(&self) -> impl Iterator<Item = u32> + '_ { self.at.ids() }

    /// By the number of its body, what each that lies has under it.
    pub fn each(&self) -> impl Iterator<Item = (u32, &[On])> + '_ { self.at.ids().map(|i| (i, &self.all[i as usize].on[..])) }

    /// What those that lie press on what stands with.
    pub fn press(&self, out: &mut Vec<Touch>) {
        for i in self.at.ids() { out.extend_from_slice(&self.all[i as usize].press); }
    }
}

impl Bodies {
    /// Loose, and lying by itself.
    pub(super) fn lies(&self, h: RigidBodyHandle) -> bool { self.beds.has(h) }

    /// It has lain there for ages.
    pub(crate) fn lain(&mut self, b: Body) { self.lie(b.body, Bed::default()); }

    /// It is loose, whether it lies or not.
    pub(super) fn loose(&self, h: RigidBodyHandle, b: &RigidBody) -> bool { b.is_dynamic() || self.beds.has(h) }

    /// It moves with whatever moves it, from now on.
    pub(super) fn up(&mut self, h: RigidBodyHandle) {
        if !self.beds.has(h) { return; }
        self.beds.forget(h);
        if let Some(b) = self.phys.bodies.get_mut(h) { b.set_body_type(RigidBodyType::Dynamic, true); }
    }

    /// What lies gets up when what bore it has gone, and before what comes at it is there.
    pub(super) fn rouse(&mut self) {
        if self.beds.at.len() == 0 { return; }
        let mut up: Vec<RigidBodyHandle> = Vec::new();
        let turn = (self.steps % ROUND as u64) as u32;
        let bodies = &self.phys.bodies;
        for i in self.beds.ids().filter(|i| i % ROUND == turn) {
            if self.beds.all[i as usize].on.iter().any(|on| !there(&self.phys.colliders, on)) {
                up.push(bodies.get_unknown_gen(i).unwrap().1);
            }
        }
        let lying = |_: ColliderHandle, c: &Collider| c.parent().is_some_and(|h| self.beds.has(h));
        for h in self.phys.islands.active_bodies() {
            let b = &bodies[h];
            // One step this half of them, the next the other.
            if !b.is_dynamic() || (h.into_raw_parts().0 as u64 ^ self.steps) & 1 == 1 { continue; }
            let v = b.linvel();
            let fast = v.length();
            let has = b.mass() * fast;
            if fast < COMES || b.colliders().first().is_some_and(|&c| self.room.strides(thing(&self.phys.colliders[c]))) { continue; }
            let mut path: Option<rapier3d::parry::bounding_volume::Aabb> = None;
            // What is as long as a street and lies askew has half the town in the upright box round it.
            let mut long: Vec<(Pose, rapier3d::parry::bounding_volume::Aabb)> = Vec::new();
            for &c in b.colliders() {
                let c = &self.phys.colliders[c];
                if !c.is_enabled() { continue; }
                let at = c.position_wrt_parent().map_or(*b.position(), |local| *b.position() * *local);
                let bounds = c.shape().compute_aabb(&at);
                path = Some(path.map_or(bounds, |p| p.merged(&bounds)));
                if bounds.half_extents().max_element() > LONG { long.push((at.inverse(), c.shape().compute_local_aabb().loosened(fast * STEP * AHEAD))); }
            }
            let Some(mut path) = path else { continue };
            let on = v * (STEP * AHEAD);
            path.mins += on.min(Vector::ZERO);
            path.maxs += on.max(Vector::ZERO);
            for (_, c) in self.phys.intersect_aabb_conservative(path, QueryFilter::default().predicate(&lying)) {
                let Some(other) = c.parent() else { continue };
                let clear = |(from, own): &(Pose, rapier3d::parry::bounding_volume::Aabb), o: &rapier3d::parry::bounding_volume::Aabb| {
                    let off = (*from * o.center() - own.center()).abs() - own.half_extents();
                    off.max_element() > o.half_extents().length()
                };
                if !long.is_empty() && long.len() == b.colliders().len() && { let o = c.compute_aabb(); long.iter().all(|l| clear(l, &o)) } { continue; }
                if has >= STIRS * bodies[other].mass() { up.push(other); }
            }
        }
        for h in up { self.up(h); }
    }

    /// Each by itself: what got nowhere for a while, and is borne by what gets nowhere either, lies. `out`: what touched
    /// in this step.
    pub(super) fn bed(&mut self, pulled: &HashSet<RigidBodyHandle>, out: &[Touch]) {
        let now = self.steps;
        let mut down = Vec::new();
        for h in self.phys.islands.active_bodies() {
            let (i, generation) = h.into_raw_parts();
            if i as u64 % LOOKS != now % LOOKS { continue; }
            let b = &self.phys.bodies[h];
            if !b.is_dynamic() { continue; }
            if self.beds.seen.len() <= i as usize { self.beds.seen.resize(i as usize + 1, Seen { step: u64::MAX, generation: 0, pose: Pose::IDENTITY, quiet: false }); }
            let was = self.beds.seen[i as usize];
            let quiet = was.step == now.wrapping_sub(LOOKS) && was.generation == generation && strays(&was.pose, b.position(), b) <= NOWHERE;
            self.beds.seen[i as usize] = Seen { step: now, generation, pose: *b.position(), quiet };
            // What a blade has just gone through may still slide off.
            let cloven = || b.colliders().iter().any(|c| self.room.cloven.contains_key(c));
            if !quiet || b.colliders().len() > FEW || b.gravity_scale() == 0. || pulled.contains(&h) || cloven() { continue; }
            if !self.went.get(i as usize).is_some_and(|w| w.step == now && w.support > 0.1 * b.mass() * 9.81 * STEP) { continue; }
            if self.pinned(h) || self.hangs(h) { continue; }
            down.push(h);
        }
        // What it presses on that stands, or can come apart: that goes on bearing it.
        let mut told: HashMap<(Option<ThingId>, Option<ThingId>), usize> = HashMap::new();
        let mut beds = Vec::new();
        'each: for h in down {
            let (mut on, mut tells) = (Vec::new(), Vec::new());
            let parts = self.phys.bodies[h].colliders();
            for &c in parts {
                let me = thing(&self.phys.colliders[c]);
                for pair in self.phys.narrow_phase.contact_pairs_with(c) {
                    if !pair.has_any_active_contact() { continue; }
                    let first = pair.collider1 == c;
                    let theirs = if first { pair.collider2 } else { pair.collider1 };
                    let Some(o) = self.phys.colliders.get(theirs) else { continue };
                    let Some(oh) = o.parent() else {
                        // The ground. What bears on its own legs goes on feeling them.
                        if parts.len() > 1 { tells.push((None, me)); }
                        continue;
                    };
                    let (other, down) = (&self.phys.bodies[oh], pair.total_impulse().y * if first { 1. } else { -1. });
                    if down < 0. && !self.calm(oh) { continue 'each; }
                    on.extend(place(&self.phys.colliders[pair.collider1], pair).map(|(_, at)| bears(&self.phys.colliders, theirs, at)));
                    if !other.is_dynamic() && (!self.beds.has(oh) || other.colliders().len() > 1) {
                        let it = thing(o);
                        tells.push((me.min(it), me.max(it)));
                    }
                }
            }
            told.extend(tells.into_iter().map(|t| (t, beds.len())));
            beds.push((h, Bed { on, press: Vec::new() }));
        }
        if !told.is_empty() {
            for t in out {
                if let Some(&k) = told.get(&(t.a.min(t.b), t.a.max(t.b))) { beds[k].1.press.push(Touch { closing: 0., share: 1., ..*t }); }
            }
        }
        for (h, bed) in beds { self.lie(h, bed); }
    }

    /// It stands, lies or sleeps, or got nowhere when it was last looked at.
    fn calm(&self, h: RigidBodyHandle) -> bool {
        let (i, generation) = h.into_raw_parts();
        let b = &self.phys.bodies[h];
        !b.is_dynamic() || b.is_sleeping()
            || self.beds.seen.get(i as usize).is_some_and(|s| s.quiet && s.generation == generation && s.step + LOOKS >= self.steps)
    }

    /// `push`: what somebody loose pushes at it with. More than its own weight holds, and it gets up.
    pub(super) fn stirs(&self, h: RigidBodyHandle, push: Vector) -> bool {
        if !self.beds.has(h) { return false; }
        let holds = HOLDS * self.phys.bodies[h].mass() * 9.81 * STEP;
        push.y > holds || push.with_y(0.).length() > holds + HOLDS * (-push.y).max(0.)
    }

    fn lie(&mut self, h: RigidBodyHandle, bed: Bed) {
        let i = h.into_raw_parts().0;
        let b = &mut self.phys.bodies[h];
        b.set_linvel(Vector::ZERO, false);
        b.set_angvel(Vector::ZERO, false);
        b.set_body_type(RigidBodyType::Fixed, false);
        if self.beds.all.len() <= i as usize { self.beds.all.resize_with(i as usize + 1, Bed::default); }
        self.beds.all[i as usize] = bed;
        self.beds.at.insert(i);
    }

    /// Where so many move nobody sees one board slip through another, and looking for that is most of the work: there only
    /// what is heavy is still swept from step to step, and what is shot (`flights`).
    fn crowd(&mut self, many: usize) {
        let now = if self.beds.crowded { many > CROWD * 2 / 3 } else { many > CROWD };
        if now == self.beds.crowded { return; }
        self.beds.crowded = now;
        for h in self.dynamic.ids().filter_map(|i| Some(self.phys.bodies.get_unknown_gen(i)?.1)).collect::<Vec<_>>() {
            let b = &mut self.phys.bodies[h];
            if b.is_dynamic() && b.mass() < HEFTY && b.colliders().iter().any(|c| self.phys.colliders[*c].is_enabled()) { b.enable_ccd(!now); }
        }
    }

    /// Of more than may move at once as what they are the lightest go on as rubble does.
    pub(super) fn thin_out(&mut self) {
        let parts = |phys: &PhysicsWorld, b: &RigidBody| b.colliders().iter().filter(|c| phys.colliders[**c].is_enabled()).count();
        let many: usize = self.phys.islands.active_bodies().map(|h| &self.phys.bodies[h]).filter(|b| b.is_dynamic() && self.kin_of(b) == 0).map(|b| parts(&self.phys, b)).sum();
        self.crowd(many);
        if many <= self.most { return; }
        let all = self.phys.islands.active_bodies().map(|h| (h, &self.phys.bodies[h])).filter(|(_, b)| b.is_dynamic());
        let mut of: Vec<(f32, RigidBodyHandle, usize)> = all.filter(|(h, b)| b.gravity_scale() != 0. && !self.pinned(*h) && !self.hangs(*h)).map(|(h, b)| (b.mass(), h, parts(&self.phys, b))).filter(|b| b.2 > 0).collect();
        of.sort_unstable_by(|a, b| a.0.total_cmp(&b.0).then(a.1.into_raw_parts().cmp(&b.1.into_raw_parts())));
        // The heaviest stay, however many parts they have.
        of.truncate(of.len().saturating_sub(HEAVY));
        let mut over = many - self.most;
        for (_, h, n) in of {
            if over == 0 { break; }
            over = over.saturating_sub(n);
            self.beds.light.insert(h.into_raw_parts().0);
            self.lighten(h);
        }
    }

    /// Rubble that got nowhere lies now, if something bears it. What was rubble only because it was too much at once is what
    /// it was. `ready`: each, and what has just stopped it.
    pub(super) fn land(&mut self, ready: Vec<(RigidBodyHandle, Option<On>)>) {
        for (h, on) in ready {
            let Some(parts) = self.phys.bodies.get(h).map(|b| b.colliders().to_vec()) else { continue };
            // What hangs in the water or in a field lies on nothing, and neither does what is at the top of its flight, or
            // has just lost what bore it.
            if on.is_none() && !parts.iter().flat_map(|&c| lowest_points(&self.phys.colliders[c])).flatten().any(|p| self.depth(p).is_some_and(|d| d.0 > -ASTIR)) { continue; }
            if !self.beds.light.has(h.into_raw_parts().0) {
                lay(&mut self.phys.bodies[h]);
                continue;
            }
            if on.and_then(|on| self.phys.colliders.get(on.0)?.parent()).is_some_and(|o| !self.calm(o)) { continue; }
            self.beds.light.remove(h.into_raw_parts().0);
            for c in parts {
                self.phys.colliders[c].set_enabled(true);
                self.room.fresh.insert(c);
            }
            *self.phys.bodies[h].activation_mut() = RigidBodyActivation::default();
            self.lie(h, Bed { on: on.into_iter().collect(), press: Vec::new() });
        }
        let light = &self.beds.light;
        let colliders = &self.phys.colliders;
        let bodies = &self.phys.bodies;
        self.rubble.retain(|r| light.has(r.body.into_raw_parts().0) || bodies.get(r.body).is_some_and(|b| b.colliders().iter().all(|c| !colliders[*c].is_enabled())));
    }
}
