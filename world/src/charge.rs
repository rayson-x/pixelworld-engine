//! Rules 2 and 5. A contact closes the gap in potential. The charge that leaves one end
//! arrives at the other. What the field loses in energy on the way can heat both ends.

use crate::ground::Ground;
use crate::holds::{thing_hold, MARGIN};
use crate::place::Place;
use crate::things::{Thing, ThingId};
use crate::{World, TICK};

/// Conductance per square metre at full spark. Four short passes let a good conductor
/// empty through its neighbours within a beat. Reverse every other pass to avoid a bias.
const SPEED: f32 = 240.0;
const PASSES: usize = 4;
/// Depth of the conducting surface of the earth, metres. Below it the ground stays damp.
const SURFACE: f32 = 0.05;
const DEEP: f32 = 0.05;
/// Liquid that hangs together has at once all through it what comes into it anywhere, half as much at so many metres from
/// there. Into its bed it loses that far slower than one thing gives it to another: such a part of the bed counts.
const HALF: f32 = 10.;
const BED: f32 = 0.02;
/// Columns that one stroke runs through at most.
const LAKE: usize = 30_000;
/// Below this much charge a patch has none after this step.
const TRACE: f32 = 0.00001;
/// Seconds in which what nothing leads it away from has a third of its charge left, in air that is fairly dry; in rain it is a
/// seventh of that. And the air round a place holds off so much charge at the most: what is above that goes in so many seconds.
const KEEPS: f32 = 2.;
const HOLDS: f32 = 0.5;
const SPITS: f32 = 0.7;
/// Square metres of a thing that get as hot as a stroke, where that ran.
pub(crate) const CHANNEL: f32 = 0.1;
/// °C: past that the surface radiates whatever comes.
const RUNS: f32 = 1100.;
/// Kilojoules per unit of charge per unit of potential.
const WORK: f32 = 0.9;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum Site {
    Soil(usize),
    Pool(usize),
    Cover(usize),
    Body(ThingId),
}
use Site::*;

impl Site {
    pub(crate) fn place(self, w: &World) -> Option<&Place> {
        match self {
            Soil(i) => Some(&w.ground.soil[i]),
            Pool(i) => Some(&w.ground.pool[i]),
            Cover(i) => Some(&w.ground.cover[i]),
            Body(id) => Some(&w.thing(id)?.place),
        }
    }

    pub(crate) fn place_mut(self, w: &mut World) -> Option<&mut Place> {
        match self {
            Soil(i) => Some(&mut w.ground.soil[i]),
            Pool(i) => Some(&mut w.ground.pool[i]),
            Cover(i) => Some(&mut w.ground.cover[i]),
            Body(id) => Some(&mut w.things.get_mut(id)?.place),
        }
    }

    /// Kilojoules a stroke can leave in it. A thing gets that hot only where it ran; what takes fire there, all over.
    pub(crate) fn room(self, w: &World) -> f32 {
        let Some(p) = self.place(w) else { return 0. };
        let part = if matches!(self, Body(_)) && !crate::place::burns(&w.table, p.stuff) { CHANNEL / p.area.max(CHANNEL) } else { 1. };
        (RUNS * part - p.temp).max(0.) * p.cap(&w.table)
    }

    /// A place has one potential throughout. The earth can take more than a thing
    /// before it reaches the same potential.
    fn capacity(self) -> f32 {
        match self {
            Soil(_) => 1.0,
            Pool(_) => 0.5,
            Cover(_) | Body(_) => 0.20,
        }
    }

    /// Joules into the same electric field that pays for resistance heat.
    pub(crate) fn charge_for_work(self, charge: f32, joules: f32) -> f32 {
        let more = 2.0 * self.capacity() * joules / (1000.0 * WORK);
        more / ((charge * charge + more).sqrt() + charge).max(1e-9)
    }

    fn slot(self, cells: usize) -> usize {
        match self {
            Soil(i) => i,
            Pool(i) => i + cells,
            Cover(i) => i + cells * 2,
            Body(_) => unreachable!("a thing has no column"),
        }
    }
}

/// Which things lie over each cell, to find contacts from either end, even at rest.
#[derive(Default)]
pub(crate) struct Nearby {
    cells: Vec<Option<Box<Vec<ThingId>>>>,
    bounds: Vec<Option<[usize; 4]>>,
    dirty: Vec<bool>,
    moved: Vec<ThingId>,
}

fn cells([x0, z0, x1, z1]: [usize; 4], w: usize) -> impl Iterator<Item = usize> {
    (z0..=z1).flat_map(move |z| (x0..=x1).map(move |x| z * w + x))
}

impl Nearby {
    pub(crate) fn put(&mut self, g: &Ground, th: &Thing) {
        let e = th.extent();
        let bound =
            |k: usize, side: f32, n: usize| (((th.pos[k] + side * (e[k] + MARGIN)) / g.cell) as usize).min(n - 1);
        let rect = [bound(0, -1.0, g.w), bound(2, -1.0, g.h), bound(0, 1.0, g.w), bound(2, 1.0, g.h)];
        if self.cells.is_empty() {
            self.cells = vec![None; g.w * g.h];
        }
        let id = th.id as usize;
        if self.bounds.len() <= id {
            self.bounds.resize(id + 1, None);
            self.dirty.resize(id + 1, false);
        }
        if self.bounds[id] == Some(rect) {
            return;
        }
        self.remove(g, th.id);
        self.bounds[id] = Some(rect);
        for i in cells(rect, g.w) {
            self.cells[i].get_or_insert_default().push(th.id);
        }
    }

    pub(crate) fn remove(&mut self, g: &Ground, id: ThingId) {
        if let Some(rect) = self.bounds.get_mut(id as usize).and_then(Option::take) {
            for i in cells(rect, g.w) {
                if let Some(there) = &mut self.cells[i] { there.retain(|&other| other != id); }
            }
        }
    }

    // Movement only marks the old entry. Wait until there is current to measure it again.
    pub(crate) fn moved(&mut self, id: ThingId) {
        if !std::mem::replace(&mut self.dirty[id as usize], true) {
            self.moved.push(id);
        }
    }

    pub(crate) fn refresh(&mut self, g: &Ground, things: &crate::things::Things) {
        while let Some(id) = self.moved.pop() {
            self.dirty[id as usize] = false;
            if let Some(th) = things.get(id) {
                self.put(g, th);
            }
        }
    }

    pub(crate) fn over(&self, i: usize) -> &[ThingId] {
        self.cells.get(i).and_then(Option::as_ref).map_or(&[], |v| v.as_slice())
    }
}

impl World {
    fn beside(&self, i: usize) -> impl Iterator<Item = usize> {
        let (w, h) = (self.ground.w, self.ground.h);
        let (x, z) = (i % w, i / w);
        [(x > 0).then(|| i - 1), (x + 1 < w).then_some(i + 1), (z > 0).then(|| i - w), (z + 1 < h).then_some(i + w)].into_iter().flatten()
    }

    /// Metres of liquid that stand side by side on two columns.
    fn shared_depth(&self, i: usize, j: usize) -> f32 {
        let g = &self.ground;
        if g.pool[i].is_empty() || g.pool[j].is_empty() { return 0.; }
        let top = |k: usize| g.height[k] + g.depth(&self.table, k);
        top(i).min(top(j)) - g.height[i].max(g.height[j])
    }

    /// What came into liquid is all through it before anything else happens: less the farther from there, and as much in all.
    fn run_through(&mut self) {
        let mut came = std::mem::take(&mut self.current.came);
        came.sort_by_key(|c| c.0);
        while let Some(&(first, _)) = came.first() {
            let (mut lake, mut in_it) = (vec![first], std::collections::HashSet::from([first]));
            let mut k = 0;
            while k < lake.len() && lake.len() < LAKE {
                let i = lake[k];
                lake.extend(self.beside(i).filter(|&j| self.shared_depth(i, j) > 0. && in_it.insert(j)));
                k += 1;
            }
            let (mut amount, mut x, mut z) = (0., 0., 0.);
            came.retain(|&(i, q)| {
                let c = self.ground.center(i);
                let here = in_it.contains(&i);
                if here { (amount, x, z) = (amount + q, x + q * c[0], z + q * c[2]); }
                !here
            });
            if amount <= 0. { continue; }
            let far = |i: usize| {
                let c = self.ground.center(i);
                HALF / (HALF + crate::math::hypot(c[0] - x / amount, c[2] - z / amount))
            };
            let share: Vec<f32> = lake.iter().map(|&i| far(i)).collect();
            let all: f32 = share.iter().sum();
            for (i, share) in lake.into_iter().zip(share) {
                let p = &mut self.ground.pool[i];
                if p.charge == 0. { self.current.wake(Pool(i)); }
                p.charge += amount * share / all;
            }
        }
    }

    /// Where a hand or the sky meets the ground.
    pub(crate) fn surface(&self, i: usize) -> Site {
        if !self.ground.pool[i].is_empty() {
            Pool(i)
        } else if !self.ground.cover[i].is_empty() {
            Cover(i)
        } else {
            Soil(i)
        }
    }

    /// The foot and the immersed part of a thing. Measure each cell under it, so a long
    /// thing can bridge two separate patches. A buried foot has the area of its hold.
    fn foot_contacts(&self, th: &Thing, i: usize, mut touch: impl FnMut(Site, f32)) {
        let g = &self.ground;
        let mut at = g.center(i);
        let depth = g.depth(&self.table, i);
        at[1] += depth;
        let p = th.nearest(at);
        let side = g.cell * 0.5;
        if (p[0] - at[0]).abs() > side || (p[2] - at[2]).abs() > side || p[1] > at[1] + MARGIN {
            return;
        }
        let bottom = th.base();
        let foot = th.foot().min(g.area());
        if depth > 0.0 && bottom < at[1] {
            let under = ((at[1] - bottom.max(g.height[i])) / (2.0 * th.tall()).max(0.01)).clamp(0.0, 1.0);
            touch(Pool(i), (th.place.area * under).min(g.area()));
        }
        if bottom <= g.height[i] + MARGIN {
            if !g.cover[i].is_empty() {
                touch(Cover(i), foot);
            }
            let hold = self.holds.of(th.id).iter().map(|&k| &self.holds.list[k]).find(|h| !h.broken && h.b.is_none());
            match hold {
                Some(h) if g.at(h.at[0], h.at[2]) == Some(i) => touch(Soil(i), h.area),
                None => touch(Soil(i), foot),
                _ => {}
            }
        }
    }

    /// All contacts of a place, with their square metres. The same paths lead from
    /// a patch into what stands on it and from what stands there into the patch.
    pub(crate) fn contacts(&self, site: Site, mut touch: impl FnMut(Site, f32)) {
        let g = &self.ground;
        let i = match site {
            Body(id) => {
                let Some(th) = self.thing(id) else { return };
                for h in self.holds.of(id).iter().map(|&k| &self.holds.list[k]).filter(|h| !h.broken) {
                    if let Some(b) = h.b {
                        touch(Body(if h.a == id { b } else { h.a }), h.area);
                    }
                }
                let rect = self.nearby.bounds[id as usize].unwrap();
                for i in cells(rect, g.w) {
                    self.foot_contacts(th, i, &mut touch);
                    for &other in self.nearby.over(i) {
                        let Some(b) = self.thing(other) else { continue };
                        if id == other || !(th.free || b.free) {
                            continue;
                        }
                        // Only the first cell both boxes lie over tries the pair.
                        let r = self.nearby.bounds[other as usize].unwrap();
                        if i != r[0].max(rect[0]) + r[1].max(rect[1]) * g.w || self.holds.joined(id).any(|o| o == other)
                        {
                            continue;
                        }
                        if let Some(h) = thing_hold(th, b) {
                            touch(Body(other), h.area);
                        }
                    }
                }
                return;
            }
            Soil(i) | Cover(i) | Pool(i) => i,
        };
        for &id in self.nearby.over(i) {
            if let Some(th) = self.thing(id) {
                self.foot_contacts(th, i, |at, area| {
                    if at == site {
                        touch(Body(id), area);
                    }
                });
            }
        }
        for layer in [Soil(i), Cover(i), Pool(i)] {
            if layer != site && !layer.place(self).unwrap().is_empty() {
                let bed = [layer, site].iter().any(|at| matches!(at, Pool(_)));
                touch(layer, if bed { BED * g.area() } else { g.area() });
            }
        }
        for j in self.beside(i) {
            match site {
                Soil(_) => touch(Soil(j), SURFACE * g.cell),
                Pool(_) => {
                    let overlap = self.shared_depth(i, j);
                    if overlap > 0.0 {
                        touch(Pool(j), overlap * g.cell);
                    }
                }
                Cover(_) if !g.cover[j].is_empty() => {
                    let fill = g.thick(&self.table, i).min(g.thick(&self.table, j));
                    if fill > 0.0 {
                        touch(Cover(j), SURFACE * g.cell * fill);
                    }
                }
                _ => {}
            }
        }
    }
}

struct Node {
    site: Site,
    charge: f32,
    pass: f32,
    heat: f32,
    carried: f32,
}

struct Edge {
    a: usize,
    b: usize,
    share: f32,
}

impl Edge {
    fn flow(&self, nodes: &mut [Node]) {
        let (a, b) = (&nodes[self.a], &nodes[self.b]);
        let gap = a.charge / a.site.capacity() - b.charge / b.site.capacity();
        let q = gap * self.share;
        // Integral of potential difference over the charge moved. The field's energy
        // is WORK × charge² / (2 × capacity). Only its decrease can warm the contact.
        let after = gap - q * (a.site.capacity().recip() + b.site.capacity().recip());
        let lost = 0.5 * WORK * q * (gap + after);
        nodes[self.a].charge -= q;
        nodes[self.b].charge += q;
        nodes[self.a].carried += q.abs();
        nodes[self.b].carried += q.abs();
        nodes[self.a].heat += lost * 0.5;
        nodes[self.b].heat += lost * 0.5;
    }
}

/// Scratch space reused each step. Only charged places and their immediate neighbours have nodes.
#[derive(Default)]
pub(crate) struct Current {
    live: Vec<Site>,
    /// What came into liquid since the last step, by column.
    came: Vec<(usize, f32)>,
    nodes: Vec<Node>,
    edges: Vec<Edge>,
    /// Which node a place is, counted from 1: of the ground by its slot, and of the things.
    index: Vec<u32>,
    things: Vec<u32>,
}

impl Current {
    pub(crate) fn wake(&mut self, site: Site) {
        self.live.push(site);
    }

    fn node(&mut self, w: &World, site: Site) -> Option<usize> {
        let index = self.at(site, w.ground.soil.len());
        if *index == 0 {
            let p = site.place(w)?;
            if p.is_empty() {
                return None;
            }
            self.nodes.push(Node {
                site,
                charge: p.charge,
                pass: p.spark(&w.table),
                heat: 0.0,
                carried: 0.,
            });
            *self.at(site, w.ground.soil.len()) = self.nodes.len() as u32;
            return Some(self.nodes.len() - 1);
        }
        Some(*index as usize - 1)
    }

    fn at(&mut self, site: Site, cells: usize) -> &mut u32 {
        match site {
            Body(id) => &mut self.things[id as usize],
            _ => &mut self.index[site.slot(cells)],
        }
    }

    fn step(&mut self, w: &mut World) {
        let cells = w.ground.soil.len();
        if self.index.len() != 3 * cells { self.index = crate::squares::blank(3 * cells); }
        self.things.resize(w.things.span().max(self.things.len()), 0);
        for k in 0..self.live.len() {
            let site = self.live[k];
            if let Pool(i) | Cover(i) = site {
                // What dried up or washed away leaves any charge on the soil beneath.
                if w.ground.soil[i].charge > 0.0 {
                    self.node(w, Soil(i));
                }
            }
            self.node(w, site);
        }
        self.live.clear();
        let dt = TICK / PASSES as f32;
        for a in 0..self.nodes.len() {
            w.contacts(self.nodes[a].site, |other, area| {
                let Some(b) = self.node(w, other) else { return };
                if b <= a {
                    return;
                }
                let (x, y) = (&self.nodes[a], &self.nodes[b]);
                let g = SPEED * area * x.pass.min(y.pass);
                if g <= 0.0 {
                    return;
                }
                // Close the gap exponentially, never past equal potential.
                let rate = x.site.capacity().recip() + y.site.capacity().recip();
                let share = -(-g * dt * rate).exp_m1() / rate;
                self.edges.push(Edge { a, b, share });
            });
        }
        for _ in 0..PASSES / 2 {
            for edge in self.edges.iter().chain(self.edges.iter().rev()) {
                edge.flow(&mut self.nodes);
            }
        }
        for node in self.nodes.drain(..) {
            let site = node.site;
            match site {
                Body(id) => self.things[id as usize] = 0,
                _ => self.index[site.slot(cells)] = 0,
            }
            let mut q = node.charge;
            if matches!(site, Soil(_)) {
                // The deep earth stays at zero potential.
                let lost = q * -(-SPEED * w.ground.area() * node.pass.min(DEEP) * TICK).exp_m1();
                q -= lost;
                w.grounded += lost as f64;
            }
            // What is charged gives it off to the air as well, the damper that is the sooner.
            let over = match site {
                Soil(i) | Cover(i) | Pool(i) => Some(i),
                Body(id) => w.things.get(id).and_then(|th| w.ground.at(th.pos[0], th.pos[2])),
            };
            let damp = over.map_or(0.5, |i| w.air.damp(i).min(1.));
            let goes = |secs: f32| -(-TICK / secs).exp_m1();
            let above = (q - HOLDS).max(0.);
            let gone = if q < TRACE { q } else { above * goes(SPITS) + (q - above) * goes(KEEPS * (1.15 - damp)) };
            w.grounded += gone as f64;
            q -= gone;
            // The better it conducts, the less of its share stays as heat in the skin.
            // The rest escapes in the discharge. A very hot surface radiates the excess.
            let p = site.place(w).unwrap();
            let kj = (node.heat * crate::math::eighth(1.0 - node.pass)).min(site.room(w));
            let rise = kj / p.cap(&w.table);
            w.joule_heat += kj as f64;
            let p = site.place_mut(w).unwrap();
            p.charge = q;
            p.temp += rise;
            if let Body(id) = site {
                w.carried(id, node.carried);
            }
            if q > 0.0 {
                self.live.push(site);
            }
        }
        self.edges.clear();
    }
}

impl World {
    pub(crate) fn electrify(&mut self, site: Site, amount: f32) {
        if let Body(id) = site {
            self.pulse(id, amount);
        }
        if let Pool(i) = site {
            self.current.came.push((i, amount));
            return;
        }
        if let Some(p) = site.place_mut(self) {
            let was = p.charge;
            p.charge += amount;
            if was == 0.0 {
                self.current.wake(site);
            }
        }
    }

    pub(crate) fn conduct(&mut self) {
        let _work = crate::trace::work(crate::trace::Charge, "conduct", 0);
        self.clear_currents();
        self.run_through();
        if self.current.live.is_empty() {
            return;
        }
        self.nearby.refresh(&self.ground, &self.things);
        let mut current = std::mem::take(&mut self.current);
        current.step(self);
        self.current = current;
    }

    /// Measured independently of the running totals, when someone asks for the ledger.
    pub fn charge(&self) -> f64 {
        let g = &self.ground;
        g.soil
            .iter()
            .chain(&g.pool)
            .chain(&g.cover)
            .chain(self.things.iter().map(|th| &th.place))
            .map(|p| p.charge as f64)
            .chain(self.current.came.iter().map(|c| c.1 as f64))
            .sum()
    }
}
