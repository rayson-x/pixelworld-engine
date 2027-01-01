//! One acceleration at a point. Parts of the same thing can be pulled different ways.
use crate::{bodies::STEP, things::Thing, World};
use rapier3d::math::Vector as V;

#[derive(Default, Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Field {
    pub at: [f32; 3],
    pub radius: f32,
    /// Metres per second squared, uniform and radially outward (negative: inward).
    pub acceleration: [f32; 3],
    pub radial: f32,
    /// Inverse seconds, multiplied by the velocity there.
    pub velocity: f32,
    /// Multiply by (1 - distance/radius) to this power.
    pub falloff: f32,
    pub magnetic: bool,
    /// Zero: until removed.
    pub seconds: f32,
    /// Motion there is turned, not pushed (`turning.rs`): everything goes this way, as fast as it went. Of no
    /// length: what comes in goes back the way it came.
    pub turn: Option<[f32; 3]>,
}

/// Work in joules. Stopping something and sending it back spends what was taken out of it.
#[derive(Default, Clone, Copy, Debug)]
pub struct Work {
    pub given: f64,
    pub taken: f64,
}

impl Work {
    /// Integrate power between the two ends of the step. Split where it changes sign.
    pub(crate) fn record(&mut self, from: f32, to: f32) {
        let area = |a: f32, b: f32| {
            let positive = a.max(0.) + b.max(0.);
            let share = if a * b < 0. { positive / (b - a).abs() } else { 1. };
            (0.5 * STEP * positive * share) as f64
        };
        self.given += area(from, to);
        self.taken += area(-from, -to);
    }
}

#[derive(Default)]
pub(crate) struct Fields {
    next: u32,
    live: Vec<(u32, Field, u64)>,
    changed: bool,
    pressure: Vec<f32>,
    pub(crate) poles: Vec<V>,
    pub(crate) contact: Vec<(V, V)>,
    pub(crate) reactions: Vec<(V, V)>,
}

impl World {
    /// Zero adds a field. Its returned number replaces it, restarting its clock.
    pub fn field(&mut self, id: u32, field: Field) -> u32 {
        let fields = &mut self.fields;
        let until = if field.seconds > 0. { self.steps.saturating_add(((field.seconds / STEP).ceil() as u64).max(1)) } else { u64::MAX };
        if id == 0 {
            self.ground.land.next_pull = self.steps;
            fields.next += 1;
            fields.live.push((fields.next, field, until));
            fields.changed = true;
            fields.next
        } else if let Some((_, old, end)) = fields.live.iter_mut().find(|f| f.0 == id) {
            fields.changed |= *old != field;
            (*old, *end) = (field, until);
            id
        } else {
            0
        }
    }

    /// Every field at work now, by its number.
    pub fn fields_now(&self) -> impl Iterator<Item = (u32, &Field)> {
        self.fields.live.iter().map(|f| (f.0, &f.1))
    }

    pub fn clear_field(&mut self, id: u32) -> bool {
        let n = self.fields.live.len();
        self.fields.live.retain(|f| f.0 != id);
        let removed = n != self.fields.live.len();
        self.fields.changed |= removed;
        removed
    }

    pub(crate) fn update_fields(&mut self) {
        let f = &mut self.fields;
        let count = f.live.len();
        f.live.retain(|(_, _, until)| self.steps <= *until);
        let changed = std::mem::take(&mut f.changed) || count != f.live.len();
        if !changed && f.loaded() { self.holds.sift(&self.things, &self.table, &self.pressed, f); }
        if changed || (f.loaded() && self.holds.pending()) {
            let start = std::time::Instant::now();
            if changed { self.holds.fields_changed(&self.things, f); }
            self.settle();
            self.spent.weighing += start.elapsed().as_secs_f64();
        }
    }
}

impl Fields {
    /// Those that end by themselves, with the steps they have left.
    pub(crate) fn lasting(&self, step: u64) -> Vec<(Field, u64)> {
        self.live.iter().filter(|f| f.2 != u64::MAX).map(|f| (f.1, f.2.saturating_sub(step))).collect()
    }

    pub(crate) fn put_back(&mut self, all: Vec<(Field, u64)>, step: u64) {
        self.live.clear();
        for (field, left) in all {
            self.next += 1;
            self.live.push((self.next, field, step + left));
        }
        self.changed = true;
    }

    pub(crate) fn all(&self) -> impl Iterator<Item = &Field> {
        self.live.iter().map(|f| &f.1)
    }

    pub fn active(&self) -> bool {
        !self.live.is_empty()
    }

    pub(crate) fn loaded(&self) -> bool {
        self.active() || !self.poles.is_empty() || !self.reactions.is_empty()
    }

    /// Compare the whole load, not each foot of a load standing on several feet.
    pub fn pressure_changed(&mut self, pressed: &[[f32; 3]]) -> bool {
        self.pressure.resize(pressed.len(), 0.);
        let mut changed = false;
        for (last, on) in self.pressure.iter_mut().zip(pressed) {
            if (*last - on[0]).abs() > on[0] * 0.02 + 0.001 {
                *last = on[0];
                changed = true;
            }
        }
        changed
    }

    /// Force and moment about the thing's middle, N and N m. The same samples move a loose
    /// thing and try the holds of one that still stands.
    pub fn on(&self, th: &Thing, magnetic: bool, spin: V) -> (V, V) {
        let magnetic_force = self.poles.get(th.id as usize).copied().unwrap_or_default();
        let (mut reaction, mut torque) = if th.free { (V::ZERO, V::ZERO) } else { self.reactions.get(th.id as usize).copied().unwrap_or_default() };
        if !th.free {
            if let Some(&(f, m)) = self.contact.get(th.id as usize) {
                reaction += f;
                torque += m;
            }
        }
        if !self.active() {
            return (magnetic_force + reaction, torque);
        }
        let mid = V::from(th.pos);
        let far = th.shape.reach();
        let (mut force, mut moment) = (V::ZERO, V::ZERO);
        for (_, f, _) in &self.live {
            if f.magnetic && !magnetic || mid.distance_squared(f.at.into()) > (f.radius + far) * (f.radius + far) {
                continue;
            }
            let (mut push, mut turn) = (V::ZERO, V::ZERO);
            let n = th.spread(|p| {
                let offset = p - mid;
                let a = f.sample(p, V::from(th.vel) + spin.cross(offset));
                push += a;
                turn += offset.cross(a);
            });
            force += push / n as f32;
            moment += turn / n as f32;
        }
        (force * th.mass() + magnetic_force + reaction, moment * th.mass() + torque)
    }
}

impl Field {
    /// It pushes at things, and does not only turn their motion.
    pub(crate) fn pushes(&self) -> bool {
        self.radius > 0. && (self.acceleration != [0.; 3] || self.radial != 0. || self.velocity != 0.)
    }

    fn sample(&self, p: V, v: V) -> V {
        let d = p - V::from(self.at);
        if self.radius <= 0. || d.length_squared() > self.radius * self.radius {
            return V::ZERO;
        }
        (V::from(self.acceleration) + d * (self.radial / d.length().max(0.001)) + v * self.velocity) * self.part(p.into())
    }

    /// The share of it that is felt at a place within its reach.
    pub(crate) fn part(&self, p: [f32; 3]) -> f32 {
        if self.falloff > 0. { crate::math::powf((1. - V::from(p).distance(self.at.into()) / self.radius).max(0.), self.falloff) } else { 1. }
    }

    /// What it costs to get there from its middle against `radial`, joules a kilogram.
    pub(crate) fn uphill(&self, p: [f32; 3]) -> f32 {
        let (near, n) = ((1. - V::from(p).distance(self.at.into()) / self.radius).max(0.), self.falloff + 1.);
        -self.radial * self.radius / n * (1. - if n > 1. { crate::math::powf(near, n) } else { near })
    }

    /// From how low to how high it reaches over a place.
    pub(crate) fn over(&self, [x, z]: [f32; 2]) -> Option<[f32; 2]> {
        let half = self.radius * self.radius - crate::math::square(x - self.at[0]) - crate::math::square(z - self.at[2]);
        (half > 0.).then(|| [self.at[1] - half.sqrt(), self.at[1] + half.sqrt()])
    }
}

impl Fields {
    pub(crate) fn at(&self, p: [f32; 3], v: [f32; 3], magnetic: bool) -> [f32; 3] {
        self.live
            .iter()
            .filter(|(_, f, _)| !f.magnetic || magnetic)
            .fold(V::ZERO, |sum, (_, f, _)| sum + f.sample(p.into(), v.into()))
            .into()
    }

    /// How far down any of them reaches over a place.
    pub(crate) fn low(&self, [x, z]: [f32; 2]) -> Option<f32> {
        self.live.iter().filter(|(_, f, _)| !f.magnetic).filter_map(|(_, f, _)| Some(f.over([x, z])?[0])).reduce(f32::min)
    }

    /// Ground cells under fields, counted once even where the fields overlap.
    pub(crate) fn cells(&self, g: &crate::ground::Ground) -> Vec<usize> {
        let mut cells = Vec::new();
        for (_, f, _) in &self.live {
            let [x, _, z] = f.at;
            let r = f.radius;
            let col = |d: f32| (d / g.cell) as usize;
            let end = col(x + r).min(g.w - 1);
            for row in col(z - r)..=col(z + r).min(g.h - 1) {
                cells.extend((col(x - r)..=end).map(|c| row * g.w + c));
            }
        }
        if self.live.len() > 1 {
            cells.sort_unstable();
            cells.dedup();
        }
        cells
    }
}
