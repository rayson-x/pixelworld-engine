//! What lies in a soft blanket and is pressed on once it is firm becomes one hard piece, and so does what its own melt
//! freezes in again. It is then where the ice of a pool is, and like that: smooth, and it melts. And a sheet of ice that
//! something comes down on harder than it bears breaks out where it was hit, on a pool as on the ground. Nothing here knows
//! one stuff from another: what it sets to is what its melt sets to.
use crate::bodies::STEP;
use crate::breaks::Knock;
use crate::ground::Ground;
use crate::place::Place;
use crate::stuff::{Phase, Stuff, StuffId, Table};
use crate::World;

/// Pressed to this part of how close it packs it is firm, and what is done to it from there on makes it hard.
const FIRM: f32 = 0.5;
/// Of what something presses with as it goes along, the part that works on what is under it.
const WORKS: f32 = 0.05;
/// The part of all that lies there, soft and hard, that gets hard in a second under a load that makes it as firm as it gets.
const SETTLES: f32 = 0.2;
/// Kilograms of it that each kilogram of water freezes in that stood in it.
const BINDS: f32 = 4.;
/// A sheet breaks out about where it was hit, in no more columns than this, and is none if it is thinner than so many metres.
const MOST: usize = 24;
const SHEET: f32 = 0.004;

/// What it melts to, and what that sets to.
fn sets_to(t: &Table, stuff: StuffId) -> Option<(StuffId, StuffId)> {
    let melt = t.get(stuff).lines.iter().find(|l| l.over && t.get(l.into).phase == Phase::Liquid)?.into;
    let hard = t.get(melt).lines.iter().find(|l| !l.over && l.drinks <= 0. && t.get(l.into).phase == Phase::Solid)?.into;
    Some((melt, hard))
}

/// Kilojoules that something puts into what it has pressed firm in a step of motion: with so many square metres of its
/// foot, going along over it so fast and down into it so fast. None as long as it is not firm.
pub(crate) fn works(s: &Stuff, tight: f32, foot: f32, along: f32, down: f32) -> Option<f32> {
    if s.packs <= 1. || tight < FIRM * s.packs { return None; }
    let way = WORKS * along + down.max(0.);
    (way > 0.03).then(|| s.strong * tight * tight * tight * foot * way * STEP)
}

impl Ground {
    /// Work done on what lies firm on a column: so much of it is hard as that is enough for.
    pub(crate) fn kneads(&mut self, t: &Table, i: usize, kj: f32) {
        let s = t.get(self.drift.at(i).stuff);
        self.hardens(t, i, kj * s.density / (s.strong * s.packs * s.packs).max(1e-3));
    }

    /// It weighs so many newtons a kilogram: its own weight presses it down, and in the end makes it hard from below, and
    /// what is hard of it already weighs as much as before.
    pub(crate) fn squeezes(&mut self, t: &Table, i: usize, weighs: f32, dt: f32) {
        let l = self.drift.at(i);
        let s = t.get(l.stuff);
        if weighs < 20. || l.kg <= 0. { return; }
        let all = l.kg + self.glaze(t, i).map_or(0., |(hard, deep, ..)| deep * self.area() * t.get(hard).density);
        let tight = crate::math::cbrt(0.001 * weighs * all / self.area() / s.strong.max(1e-3)).clamp(1., s.packs);
        self.drift_pressed(t, i, tight);
        if tight >= FIRM * s.packs { self.hardens(t, i, SETTLES * dt * tight / s.packs * all); }
    }

    /// So many metres more of a pool froze under what lies there. Where that stood in it, it is frozen in.
    pub(crate) fn freezes_in(&mut self, t: &Table, i: usize, metres: f32) {
        if self.depth(t, i) + self.ice(i) > self.drifted(t, i) { return; }
        let p = &self.pool[i];
        let hard = if t.get(p.stuff).phase == Phase::Solid { p.stuff } else { p.ash_of };
        self.hardens(t, i, BINDS * metres * self.area() * t.get(hard).density);
    }

    /// So many kilograms of what lies on a column are hard from now on, if there is room for that under it.
    fn hardens(&mut self, t: &Table, i: usize, kg: f32) {
        let l = self.drift.at(i);
        let Some((melt, hard)) = sets_to(t, l.stuff).filter(|_| kg > 0. && l.kg > 0.) else { return };
        let p = &self.pool[i];
        if !(p.is_empty() || p.stuff == hard || p.stuff == melt && (p.ash <= 0. || p.ash_of == hard)) { return; }
        let some = self.drift_sinks(i, kg / l.kg);
        let area = self.area();
        let p = &mut self.pool[i];
        if p.stuff == melt && p.mass > 0. {
            (p.ash, p.ash_of) = (p.ash + some.kg, hard);
        } else {
            let mut ice = Place { charge: p.charge, ..Place::of(hard, some.kg, area, some.temp) };
            if p.stuff == hard { ice.joins(t, &Place { charge: 0., ..*p }); }
            *p = ice;
        }
        self.solid_surface(t, i, false);
    }

    /// Ice on a column: of which stuff, metres thick, and how warm.
    pub(crate) fn glaze(&self, t: &Table, i: usize) -> Option<(StuffId, f32, f32, bool)> {
        let (p, deep) = (&self.pool[i], self.ice(i));
        if deep < SHEET || self.hardened(i) { return None; }
        Some((if t.get(p.stuff).phase == Phase::Solid { p.stuff } else { p.ash_of }, deep, p.temp, false))
    }
}

impl World {
    /// Something came down on a sheet of ice: what that took, joules. What is hit harder than it bears is a thing of its own
    /// from then on, and breaks as any does; what lies under it is not struck by this. None: there is no ice there.
    pub(crate) fn breaks_in(&mut self, k: &Knock) -> Option<f32> {
        if k.by.is_some() || k.dir[1] < 0.5 { return None; }
        let th = self.things.get(k.id)?;
        let at = th.nearest([th.pos[0], th.base(), th.pos[2]]);
        let (g, t) = (&self.ground, &self.table);
        let i = g.at(at[0], at[2])?;
        let (stuff, ..) = g.glaze(t, i).filter(|_| at[1] < g.height[i] + 0.1)?;
        let (s, all) = (t.get(stuff), 0.5 * self.heft(th) * k.closing * k.closing);
        // As much of it as that is enough for, the nearest first.
        let (mut left, mut lot) = (all, Vec::new());
        let reach = crate::math::hypot(th.extent()[0], th.extent()[2]) + 2. * g.cell;
        let mut near = g.about([at[0], at[2]], reach);
        near.sort_by(|a, b| a.1.total_cmp(&b.1));
        for (j, _) in near {
            let Some((_, deep, ..)) = g.glaze(t, j).filter(|p| p.0 == stuff && (g.height[j] - g.height[i]).abs() < 0.2) else { continue };
            // Where it stands in it already there is no plate to come off.
            let mut mid = g.center(j);
            mid[1] = g.height[j] + 0.5 * deep;
            if crate::V::from(th.nearest(mid)).distance_squared(mid.into()) < 1e-4 { continue; }
            left -= 1000. * s.strong * deep * g.area();
            if left < 0. || lot.len() >= MOST { break; }
            lot.push(j);
        }
        if lot.is_empty() { return Some(0.); }
        for &j in &lot { self.ground.stir(j); }
        if let Some(id) = self.piece_of(stuff, &lot) {
            let limit = self.things.get(id).map_or(1., |th| self.limit(th)).max(0.5);
            self.shatter(Knock { id, at: Some(at), dir: [0., -1., 0.], closing: k.closing, speed: k.closing.max(1.5 * limit), ..Default::default() }, limit);
        }
        Some(all - left.max(0.))
    }
}
