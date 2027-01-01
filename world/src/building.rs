//! A building can be prepared independently if it stands on its own plot.
//! The live world admits the collision shapes gradually. Until the last
//! step there are no things to draw, touch, weigh or hit. Only then do all
//! the parts become visible together, with the original order of the joins.
use crate::ground::Ground;
use crate::holds::{Holds, MARGIN};
use crate::stuff::Table;
use crate::things::{Shape, Spec, ThingId, Things};
use crate::World;
use rapier3d::math::Vector as V;
use std::ops::Range;

/// Preparing a plan is work for the scene builder, outside the running
/// world's step. Keep it until the player approaches the plot.
pub struct Building {
    parts: Things,
    holds: Holds,
    plot: Plot,
    table: Table,
    roof: crate::shade::Roof,
    index: Option<Box<crate::bodies::FixedIndex>>,
}

/// This interface is for an independent, standing structure. Use the
/// ordinary add path when joining on to something already in the world.
#[derive(Debug, PartialEq, Eq, Clone, Copy)]
pub enum CannotPlace {
    NotStanding,
    DifferentGround,
    DifferentMaterials,
    DifferentIndex,
    Occupied,
    Busy,
    NotRunning,
}

struct Plot {
    low: V,
    high: V,
    columns: [usize; 2],
    cell: f32,
    rows: Vec<(usize, Vec<f32>)>,
}

impl Plot {
    fn under(g: &Ground, parts: &Things) -> Self {
        let (mut low, mut high) = (V::INFINITY, V::NEG_INFINITY);
        for th in parts.iter() {
            let at = V::from(th.pos);
            let r = V::splat(th.shape.reach() + MARGIN);
            low = low.min(at - r);
            high = high.max(at + r);
        }
        // The extra cell is for the interpolation at a sample on the rim.
        let span = |k: usize, n: usize| {
            let start = ((low[k] / g.cell) as usize).saturating_sub(1).min(n);
            let end = ((high[k] / g.cell) as usize).saturating_add(2).min(n);
            start..end
        };
        let x = span(0, g.w);
        let rows = span(2, g.h).map(|z| {
            let i = z * g.w + x.start;
            (i, (*g.height)[i..i + x.len()].to_vec())
        }).collect();
        Self { low, high, columns: [g.w, g.h], cell: g.cell, rows }
    }

    fn reaches(&self, at: [f32; 3], radius: f32) -> bool {
        let p = V::from(at);
        (p - p.clamp(self.low, self.high)).length_squared() <= radius * radius
    }
}

impl Building {
    /// Work out the joins and the load on each. The place and orientation
    /// are part of the plan: even a translation can change a rounded join.
    /// For a host still waiting for its first collision pass, prepare from
    /// that host so its old walls can be indexed off the live clock too.
    pub fn prepare(w: &World, specs: impl IntoIterator<Item = Spec>) -> Result<Self, CannotPlace> {
        let mut parts = Things::building();
        for spec in specs {
            if !spec.held || spec.assembly != 0 { return Err(CannotPlace::NotStanding); }
            parts.add(&w.table, &spec, w.sky.temp);
        }
        if parts.is_empty() { return Err(CannotPlace::NotStanding); }
        parts.built();
        for th in parts.iter() {
            if let Shape::Hull(h) = &th.shape { let _ = h.solid(); }
        }
        let mut holds = Holds::find(&parts, &w.ground);
        let gave = holds.weigh(&parts, &w.ground, &w.table, &[], true);
        if !gave.nothing() || !gave.tipped.is_empty() || holds.pending() {
            return Err(CannotPlace::NotStanding);
        }
        let plot = Plot::under(&w.ground, &parts);
        let roof = crate::shade::Roof::of(&w.ground, &parts);
        let index = w.bodies.prepare_index();
        Ok(Self { parts, holds, plot, table: w.table.clone(), roof, index })
    }

    fn check(&self, w: &World) -> Result<(), CannotPlace> {
        let (p, g) = (&self.plot, &w.ground);
        if self.table != w.table { return Err(CannotPlace::DifferentMaterials); }
        if p.columns != [g.w, g.h] || p.cell != g.cell
            || p.rows.iter().any(|(i, row)| (*g.height)[*i..*i + row.len()] != **row)
            || self.holds.blocks.ground_changed(g) {
            return Err(CannotPlace::DifferentGround);
        }
        if w.things.iter().any(|t| p.reaches(t.pos, t.shape.reach() + MARGIN))
            || w.fields.all().any(|f| p.reaches(f.at, f.radius)) {
            return Err(CannotPlace::Occupied);
        }
        Ok(())
    }
}

#[derive(Default)]
pub(crate) struct Arrival {
    waiting: Option<Box<Building>>,
    cursor: usize,
    failed: Option<CannotPlace>,
    result: Option<Result<Range<ThingId>, CannotPlace>>,
}

impl Arrival {
    pub(crate) fn busy(&self) -> bool { self.waiting.is_some() }
}

/// One body's fixed cost plus the number of faces to put in the spatial index.
fn cost(shape: &Shape) -> usize {
    8 + match shape { Shape::Hull(h) => h.faces.len(), Shape::Box { .. } => 6, _ => 1 }
}

const WORK: usize = 600;

impl World {
    /// Submit one already prepared building. Work advances on the physics
    /// clock. A newly occupied plot is checked again before publication.
    /// DifferentIndex indicates the unindexed host changed during preparation.
    pub fn place_building(&mut self, mut house: Building) -> Result<(), CannotPlace> {
        if !self.begun { return Err(CannotPlace::NotRunning); }
        if self.building.busy() || self.building.result.is_some() { return Err(CannotPlace::Busy); }
        house.check(self)?;
        if !self.bodies.take_index(house.index.take()) { return Err(CannotPlace::DifferentIndex); }
        self.building = Arrival { waiting: Some(Box::new(house)), ..Default::default() };
        Ok(())
    }

    /// The contiguous new part numbers, or why the plot became unsuitable.
    pub fn take_building(&mut self) -> Option<Result<Range<ThingId>, CannotPlace>> {
        self.building.result.take()
    }

    pub(crate) fn admit(&mut self) {
        let mut house = self.building.waiting.take().unwrap();
        let n = house.parts.span();
        let mut i = self.building.cursor;
        if i < n && self.building.failed.is_none() {
            let mut work = 0;
            while i < n && work < WORK {
                let th = house.parts.get_mut(i as ThingId).unwrap();
                work += cost(&th.shape);
                let body = self.bodies.stage(th);
                self.bodies.friction(body, house.table.get(th.place.stuff).friction, None);
                th.body = Some(body);
                th.weighed = th.mass();
                i += 1;
            }
            self.bodies.index_still();
            self.building.cursor = i;
            self.building.waiting = Some(house);
            return;
        }
        if self.building.failed.is_none() {
            // Publish between the heat and water passes, away from the
            // frame that also looks at each newly arrived thing.
            if self.steps % 3 != 0 {
                self.building.waiting = Some(house);
                return;
            }
            self.building.failed = house.check(self).err();
        }
        if let Some(why) = self.building.failed {
            let mut work = 0;
            while i > 0 && work < WORK {
                i -= 1;
                let th = house.parts.get(i as ThingId).unwrap();
                work += cost(&th.shape);
                self.bodies.remove(th.body.unwrap());
            }
            self.building.cursor = i;
            if i > 0 { self.building.waiting = Some(house); }
            else { self.building.result = Some(Err(why)); }
            return;
        }
        let first = self.things.span();
        self.things.append_opening(house.parts);
        self.holds.append_opening(house.holds, first, self.ticks);
        let added = first as ThingId..self.things.span() as ThingId;
        for id in added.clone() {
            let th = self.things.get_mut(id).unwrap();
            th.place.temp = self.sky.temp;
            if th.vessel > 0. { self.vessels.push(id); }
            self.nearby.put(&self.ground, th);
            self.bodies.reveal(th);
        }
        // Sun and rain must see the whole roof on the very first tick.
        self.shades.add_roof(&mut self.ground, &mut self.things, first, house.roof);
        self.building.result = Some(Ok(added));
    }
}
