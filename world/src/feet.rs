//! What the foot of something stands on: the layer that bears it, and not the little that is strewn over that. In mud it has
//! hardly any hold; and a building that stands on mud on one side goes down there and leans.
use crate::ground::Ground;
use crate::holds::{Change, MUD};
use crate::slick::MUDDY;
use crate::stuff::{StuffId, Table};
use crate::things::ThingId;
use crate::World;
use rapier3d::math::{Rotation, Vector as V};
use std::collections::BTreeSet;

/// Metres a layer has to be thick to bear a foot. What lies thinner is strewn on what is under it.
const BEARS: f32 = 0.05;
/// Metres from the middle of what a building stands on to that of what is soft of it, for it to lean that way.
const ASIDE: f32 = 0.25;
/// The part of its hold on a foot that earth keeps as mud.
const LOOSENED: f32 = 0.1;

/// What a foot stands on.
#[derive(Clone, Copy, PartialEq)]
pub(crate) struct Under {
    pub stuff: StuffId,
    pub mud: bool,
}

impl Under {
    /// How much of its hold on what is pulled out of it or pushed along it it keeps, as wet as it is.
    pub(crate) fn grip(&self, t: &Table, g: &Ground, i: usize) -> f32 {
        let wet = if self.mud { LOOSENED } else { 1. - MUD * g.soil[i].wet(t).min(1.) };
        wet.max(g.frozen(t, i))
    }

    /// Its friction under what stands on it.
    pub(crate) fn rubs(&self, t: &Table) -> f32 { t.get(self.stuff).friction * if self.mud { MUDDY } else { 1. } }
}

impl Ground {
    /// What bears a foot in a column that is at this height.
    pub(crate) fn under_foot(&self, t: &Table, i: usize, y: f32) -> Under {
        let mut on = Under { stuff: self.soil[i].stuff, mud: false };
        let mut top = self.height[i];
        for b in self.land.beds.get(&i).into_iter().flatten().rev() {
            if b.gap.high > 0. { break; }
            let low = top - b.depth(t, self.area());
            on = Under { stuff: b.stuff, mud: b.mud() };
            if top.min(y) - low >= BEARS { break; }
            top = low;
        }
        on
    }
}

impl World {
    /// A building goes down so many metres at the edge of the side on which what is under it is soft. It turns about the
    /// far edge, and presses down what it stands on in between.
    pub(crate) fn leans(&mut self, lot: &[ThingId], under: &BTreeSet<usize>, soft: &BTreeSet<usize>, by: f32) {
        let g = &self.ground;
        let mid = |of: &BTreeSet<usize>| of.iter().map(|&i| V::from(g.center(i))).sum::<V>() / of.len().max(1) as f32;
        let way = (mid(soft) - mid(under)).with_y(0.);
        if way.length() < ASIDE { return; }
        let way = way.normalize();
        let along = |i: &usize| way.dot(V::from(g.center(*i)));
        let (far, near) = under.iter().map(along).fold((f32::INFINITY, f32::NEG_INFINITY), |(a, b), x| (a.min(x), b.max(x)));
        let turn = by / (near - far).max(1.);
        let low = lot.iter().filter(|&&id| self.holds.foot(id).is_some()).filter_map(|&id| self.things.get(id)).map(|th| th.base()).fold(f32::INFINITY, f32::min);
        if !low.is_finite() { return; }
        let pressed = under.iter().map(|i| (*i, turn * (along(i) - far))).filter(|x| x.1 > 1e-5).collect();
        let (at, q) = (way * far + V::Y * low, Rotation::from_axis_angle(V::Y.cross(way), turn));
        let to = |p: [f32; 3]| -> [f32; 3] { (at + q * (V::from(p) - at)).into() };
        for &id in lot {
            let Some(th) = self.things.get_mut(id).filter(|th| !th.free) else { continue };
            (th.pos, th.rot) = (to(th.pos), (q * Rotation::from_array(th.rot)).normalize().to_array());
            th.moved = true;
            if let Some(b) = th.body { self.bodies.put(b, th.pos, th.rot); }
            self.nearby.moved(id);
            self.holds.shift(id, &to);
        }
        self.ground.presses(&self.table, &pressed);
        // Every second: whether all of it still bears what it carries, now that it stands aslant.
        if self.steps % 60 == 0 { if let Some(&id) = lot.first() { self.holds.notify(id, Change::Support); } }
    }
}
