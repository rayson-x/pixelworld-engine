//! Pressure on the faces the air meets. Resolve the relative velocity along
//! each normal: a sloping board can glide, while a ball has no preferred axis.
use crate::air::Air;
use crate::bodies::STEP;
use crate::breaks::SAG;
use crate::stuff::Table;
use crate::things::{rotate, Shape, Thing};
use rapier3d::math::Vector as V;
use std::f32::consts::PI;

/// Half the density of air, kg/m³.
const AIR: f32 = 0.6;
/// The least load that can stir a resting thing, as a share of its weight.
const SLIGHT: f32 = 0.05;

/// The weather is sampled at 20 Hz. Only bodies for which it matters
/// need to project it on their current faces at every motion step.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct Wind {
    x: f32,
    z: f32,
    folds: f32,
}

/// Loose sheets settled on the ground present folds. At twice the
/// rate needed to settle in a second, use the mean projected area.
fn folds(strength: f32) -> f32 {
    (SAG / strength.max(1e-3) - 1.).clamp(0., 1.)
}

impl Thing {
    /// A broad sail should catch a gust even when its mean projected
    /// area would have missed the threshold. No rotation in this test.
    fn wind_matters(&self, speed2: f32, dry: f32, weight: f32) -> bool {
        let q = speed2 * AIR * dry;
        let threshold = SLIGHT * weight;
        let mean = 0.25 * self.shape.surface();
        if q * mean > threshold { return true; }
        // A convex body cannot expose more than half its surface.
        if 2. * q * mean <= threshold { return false; }
        let area = match &self.shape {
            Shape::Ball { .. } => return false,
            Shape::Rod { r, half } => (PI * r * r).max(4. * r * half),
            shape => {
                let [x, y, z] = shape.fronts();
                x.max(y).max(z)
            }
        };
        q * area > threshold
    }

    /// There is no need to look at a stationary thing every tick just
    /// because it would catch the wind if it turned broadside. Use the
    /// actual force to wake it. A former load must also be cleared.
    #[inline]
    pub(crate) fn gust(&self, air: &Air, i: usize, max_speed2: f32, table: &Table) -> Option<Wind> {
        if max_speed2 == 0. { return None; }
        if self.sunk == 0. && max_speed2 * (0.5 * AIR * self.place.area) <= SLIGHT * (9.81 * self.place.mass)
            && table.get(self.place.stuff).lift == 0. {
            return None;
        }
        let buoyancy = self.bath.map_or(0., |b| b.lift * self.sunk);
        let weight = (9.81 * self.mass() - self.place.borne(table) - buoyancy).max(0.);
        let dry = 1. - self.sunk;
        // The surface is already known even for a complex hull. Do
        // not fetch its faces or the local gust unless either can matter.
        let bound = 0.5 * AIR * dry * self.place.area;
        if dry <= 0. || max_speed2 * bound <= SLIGHT * weight { return None; }
        let (x, z) = air.wind_at(i);
        let past = V::new(x, 0., z);
        if past.length_squared() * bound <= SLIGHT * weight { return None; }
        let folds = if self.free { folds(table.get(self.place.stuff).strong) } else { 0. };
        let force = self.air_load(past, dry, folds);
        (force.length_squared() > crate::math::square(SLIGHT * weight)).then_some(Wind { x, z, folds })
    }

    pub(crate) fn sample_wind(&mut self, wind: (f32, f32), weight: f32, strength: f32, lies: bool) {
        let (x, z) = wind;
        let past = V::new(x, 0., z) - V::from(self.vel);
        self.wind = self.wind_matters(past.length_squared(), 1. - self.sunk, weight)
            .then(|| Wind { x, z, folds: if lies { folds(strength) } else { 0. } });
    }

    pub(crate) fn wind_force(&self, velocity: V) -> V {
        let Some(w) = self.wind else { return V::ZERO };
        self.air_load(V::new(w.x, 0., w.z) - velocity, 1. - self.sunk, w.folds)
    }

    pub(crate) fn load_at(&self, velocity: V) -> V {
        V::from(self.pushed) + self.wind_force(velocity)
    }

    /// Newtons at the part's centre. `past` is the air velocity relative
    /// to that point, including the motion of a blade about its axle.
    /// Limit the impulse to half the speed gap in one motion step.
    pub(crate) fn air_load(&self, past: V, dry: f32, folds: f32) -> V {
        if dry <= 0. || past == V::ZERO { return V::ZERO; }
        let limit = 0.5 * self.mass() * dry / STEP;
        let k = AIR * dry;
        let along = |area: f32, speed: f32| (k * area * speed).min(limit);
        let average = || past * along(0.25 * self.shape.surface(), past.length());
        if folds == 1. { return average(); }
        let force = match &self.shape {
            Shape::Ball { .. } => return average(),
            Shape::Rod { r, half } => {
                // A circular section should never feel which way it was
                // turned about the rod's own axis.
                let axis = V::from(self.up());
                let v = axis.dot(past);
                let across = past - axis * v;
                axis * (v * along(PI * r * r, v.abs())) + across * along(4. * r * half, across.length())
            }
            Shape::Box { .. } => {
                let v = V::from(self.turned_back(past.into()));
                let scale = (V::from(self.shape.fronts()) * k * v.abs()).min(V::splat(limit));
                V::from(rotate(self.rot, (v * scale).into()))
            }
            Shape::Hull(h) => {
                // Only faces pointing into the flow. Adjacent faces need
                // not be perpendicular: cap their combined impulse, so
                // even a very thin shaving can only lose relative energy.
                let v = V::from(self.turned_back(past.into()));
                let mut f = V::ZERO;
                for (&area, &(normal, _)) in h.areas().iter().zip(&h.planes) {
                    let speed = normal.dot(v).min(0.);
                    f -= area * (k * speed * speed);
                }
                let squared = f.length_squared();
                let allowed = limit * f.dot(v).max(0.);
                if squared > allowed { f *= allowed / squared; }
                V::from(rotate(self.rot, f.into()))
            }
        };
        // Loose fabric lying flat still presents folds to a gust. As it
        // sags, an increasing share faces the wind at random angles.
        if folds > 0. { force + (average() - force) * folds } else { force }
    }
}
