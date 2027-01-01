//! What the ground is of goes by the same lines as all else does (`place::turn`): it burns, it melts, it bakes, it freezes.
//! What has turned of it is gone from the layer it was of, and what it has become lies there in its place: firm where it
//! holds together, loose where it does not, run off where it is a liquid, and on top as litter where it goes on burning.

use crate::air::Air;
use crate::clods::cloddy;
use crate::ground::{surface_turn, Ground, DROWN, FILM};
use crate::hollows::Gap;
use crate::melts::liquid;
use crate::place::{breath, Flame, Place};
use crate::stuff::{Table, NONE};
use crate::terrain::{grain, Bed};
use crate::{Event, What};

/// So much of the skin has to have turned before the ground is another: what goes up or down by less than a millimetre is
/// not worth a new surface.
const TURNED: f32 = 1. / 12.;

impl Ground {
    /// The lines of a column's skin, for so many seconds. Returns how hard it burns, and none where nothing came of it.
    pub(crate) fn skin_turns(&mut self, t: &Table, i: usize, air: &mut Air, dt: f32, events: &mut Vec<Event>, flames: &mut Vec<Flame>) -> Option<f32> {
        let (depth, over) = (self.depth(t, i), self.pool[i].stuff);
        let s = &self.soil[i];
        let past = || t.get(s.stuff).lines.iter().filter(|l| l.drinks <= 0. && if l.over { s.temp > l.at } else { s.temp < l.at });
        // What drinks goes another way (`slakes_down`), and nothing melts into what stands on it that is no melt of it.
        if self.thirsts(t, i) || depth > FILM && past().any(|l| l.into != over && liquid(t, l.into)) {
            self.soil.quiet(i).evens(t, dt);
            return None;
        }
        // Never all of the skin at once, however long it was not looked at.
        let dt = past().map(|l| 0.5 * s.mass / (l.rate * s.area).max(1e-6)).fold(dt, f32::min);
        let (was, hot) = (s.stuff, s.temp);
        let has_air = depth < DROWN && self.ice(i) <= 0. && !self.drift.lies(i);
        let soil = self.soil.quiet(i);
        let left = surface_turn(t, soil, if has_air { breath(air.speed_at(i)) } else { 0. }, dt);
        if soil.mass >= soil.full && soil.burn <= 0. && left.vapor <= 0. && !left.out { return None; }
        let (burn, gone) = (soil.burn, soil.full - soil.mass);
        self.soil.mark(i);
        air.take(i, &left);
        if left.vapor > 0. { self.melts.steams.push((i, left.vapor)); }
        let at = self.center(i);
        flames.extend(Flame::over(&self.soil[i], at, left.flame));
        if left.lit { events.push(Event { what: What::Ignite, at, size: gone.max(0.1), stuff: was }); }
        if left.out { events.push(Event { what: if left.doused { What::Quench } else { What::Burnout }, at, size: gone.max(0.1), stuff: was }); }
        self.pour(t, i, left.liquid_of, left.liquid, hot);
        let (area, temp) = (self.area(), self.soil[i].temp);
        for p in left.fallen(area, temp) { self.heap(t, i, &p); }
        if gone >= TURNED * self.soil[i].full { self.turned(t, i); }
        Some(burn)
    }

    /// What has turned of the skin is gone from the layer it was of, and what it has become is there instead.
    fn turned(&mut self, t: &Table, i: usize) {
        let (area, p) = (self.area(), self.soil[i]);
        let (gone, wet) = (p.full - p.mass, p.wet(t).min(1.));
        self.found(t, i, gone / (area * t.get(p.stuff).density));
        let s = &mut self.soil[i];
        (s.mass, s.ash, s.ash_of) = (s.full, 0., NONE);
        let beds = self.column(t, i);
        let Some(k) = beds.iter().rposition(|b| b.stuff == p.stuff && b.gap.high <= 0.) else { return };
        let (high, kg) = (beds[k].depth(t, area), beds[k].kg.min(gone.into()));
        beds[k].kg -= kg;
        let mut dy = beds[k].depth(t, area) - high;
        let mut at = k + 1;
        if beds[k].kg < 1e-3 {
            beds.remove(k);
            at = k;
        }
        let stays = p.ash > 0. && grain(t, p.ash_of);
        if stays {
            let (stuff, loose, more) = (p.ash_of, !cloddy(t.get(p.ash_of)), f64::from(p.ash));
            dy += p.ash / (area * t.get(stuff).density);
            match beds.get_mut(at).filter(|b| b.stuff == stuff && b.loose == loose && b.packed == 0. && b.gap.high <= 0.) {
                Some(b) => b.kg += more,
                None => beds.insert(at, Bed { stuff, kg: more, packed: 0., loose, gap: Gap::default() }),
            }
        }
        self.below -= f64::from(wet * t.get(p.stuff).soak * kg as f32);
        self.rise(i, dy);
        self.skin(t, i);
        self.unroof(t, i);
        if !stays && p.ash > 0. { self.heap(t, i, &Place::of(p.ash_of, p.ash, area, p.temp)); }
    }
}
