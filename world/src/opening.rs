//! An immutable, prepared opening for a world whose geometry is known in
//! advance. The expensive part can happen when building the scene or before
//! a restart. This is an in-memory plan, never a copy of a running physics
//! pipeline. Every instance gets its own bodies, clock and mutable state.
use crate::holds::Holds;
use crate::shade::Shade;
use crate::sky::Sky;
use crate::squares::Sheet;
use crate::stuff::{StuffId, Table};
use crate::things::{Shape, Spec, ThingId, Things};
use crate::World;
use std::sync::Arc;

/// A different site can still use the shapes, but not the supports or shade.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reused {
    Shapes,
    Whole,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CannotOpen {
    NotEmpty,
    DifferentMaterials,
    Unstable,
}

/// Fixed bodies can be put together before opening the scene. Transfer
/// them with their handles. Keep the first collision pass on the same
/// step as usual so that the solver sees contacts in the same order.
struct FixedScene {
    bodies: crate::bodies::Bodies,
    handles: Vec<crate::bodies::Body>,
    nearby: crate::charge::Nearby,
}

/// Move a plan into the world being opened. Cloning the plan for another
/// visit is optional and copies the factorized supports and sky samples.
#[derive(Clone)]
pub struct Opening {
    sky: Sky,
    table: Table,
    parts: Things,
    vessels: Vec<ThingId>,
    supports: Holds,
    loose: Vec<ThingId>,
    columns: [usize; 2],
    cell: f32,
    heights: Vec<f32>,
    feet: Vec<Foot>,
    loads: Vec<Load>,
    shade: Shade,
    open: Sheet<f32>,
    index: Option<Arc<FixedScene>>,
}

#[derive(Clone, PartialEq)]
struct Foot {
    cell: usize,
    stuff: StuffId,
    water: f32,
    room: f32,
    wet: f32,
}

impl Foot {
    fn at(w: &World, cell: usize) -> Self {
        let p = &w.ground.soil[cell];
        Self { cell, stuff: p.stuff, water: p.water, room: p.water_room(&w.table), wet: p.wet(&w.table) }
    }
}

#[derive(Clone)]
struct Load {
    wet: f32,
    sunk: f32,
    sky: f32,
}

impl Opening {
    /// Consume a fresh terrain and its specifications in scene order. A
    /// building that breaks at the outset still uses ordinary World::begin.
    pub fn prepare(mut w: World, specs: impl IntoIterator<Item = Spec>) -> Result<Self, CannotOpen> {
        if w.begun || w.things.span() != 0 { return Err(CannotOpen::NotEmpty); }
        if w.fields.active() { return Err(CannotOpen::Unstable); }
        for spec in specs { w.add(spec); }
        w.things.built();
        let parts = w.things.clone();
        w.ground.settled();
        w.steep();
        for t in w.things.iter() {
            if let Shape::Hull(h) = &t.shape { let _ = h.solid(); }
        }
        let mut supports = Holds::find(&w.things, &w.ground);
        // Stop before releasing tables and other unattached assemblies.
        // The live world's physics library will provide their real handles.
        let mut loose = Vec::new();
        if !supports.list.is_empty() {
            let result = supports.weigh(&w.things, &w.ground, &w.table, &[], true);
            if !result.snapped.is_empty() || !result.cracked.is_empty() || !result.tipped.is_empty() {
                return Err(CannotOpen::Unstable);
            }
            loose = result.loose;
        }
        let feet = supports.list.iter().filter(|h| h.b.is_none())
            .filter_map(|h| w.ground.at(h.at[0], h.at[2])).map(|i| Foot::at(&w, i)).collect();
        w.shade();
        let loads = w.things.iter().map(|t| Load { wet: t.place.water, sunk: t.sunk, sky: t.sky }).collect();
        let index = if !parts.is_empty() && loose.is_empty() && parts.iter().all(|th| !th.free) {
            w.make_bodies();
            let handles = w.things.iter().map(|th| th.body.unwrap()).collect();
            Some(Arc::new(FixedScene { bodies: w.bodies, handles, nearby: w.nearby }))
        } else { None };
        Ok(Self { parts, table: w.table, sky: w.sky, vessels: w.vessels, supports, loose, index,
            columns: [w.ground.w, w.ground.h], cell: w.ground.cell, heights: w.ground.height.to_vec(),
            feet, loads, shade: w.shades, open: w.ground.open })
    }

    /// Use on a fresh world with its own terrain, not a world already
    /// containing a copy of the same parts. If the inputs changed, rerun
    /// the ordinary contact search, weighing and roof calculations.
    pub fn open(mut self, w: &mut World) -> Result<Reused, CannotOpen> {
        if w.begun || w.things.span() != 0 { return Err(CannotOpen::NotEmpty); }
        if self.table != w.table { return Err(CannotOpen::DifferentMaterials); }
        w.things = std::mem::take(&mut self.parts);
        w.vessels = std::mem::take(&mut self.vessels);
        for t in w.things.iter_mut() { t.place.temp = w.sky.temp; }
        Ok(if w.begin_using(Some(&mut self)) { Reused::Whole } else { Reused::Shapes })
    }

    pub(crate) fn restore(&mut self, w: &mut World) -> bool {
        let g = &w.ground;
        if w.fields.active() || self.sky != w.sky || self.cell != g.cell || self.columns != [g.w, g.h]
            || self.heights.iter().zip(g.height.iter()).any(|(a, b)| a.to_bits() != b.to_bits())
            || self.feet.iter().any(|p| *p != Foot::at(w, p.cell))
            || w.things.iter().zip(&self.loads).any(|(t, before)| t.place.water != before.wet || t.sunk != before.sunk) {
            return false;
        }
        // A second simultaneous copy needs its own fresh physics handles.
        let ready = self.index.take().and_then(Arc::into_inner);
        if let Some(index) = ready {
            w.bodies = index.bodies;
            w.nearby = index.nearby;
            for (t, handle) in w.things.iter_mut().zip(index.handles) {
                t.body = Some(handle);
                t.weighed = t.mass();
            }
        } else {
            w.make_bodies();
        }
        w.holds = std::mem::take(&mut self.supports);
        if !self.loose.is_empty() {
            w.release(&self.loose);
            w.settle();
        }
        w.shades = std::mem::take(&mut self.shade);
        w.ground.open = std::mem::take(&mut self.open);
        for (t, saved) in w.things.iter_mut().zip(&self.loads) { t.sky = saved.sky; }
        w.shaded = true;
        true
    }
}
