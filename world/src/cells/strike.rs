//! The projectile pays for the curved shear surface, then for carrying
//! material out. A missing cell cannot take a second impulse.
use super::*;
use crate::bites::STOPS;
use crate::breaks::{KNOCK, SNAP};
use crate::cuts::SMALL;
use crate::place::Place;
use crate::things::{rotate, Spec, Thing, ThingId};
use crate::{Event, Impact, What, World};

/// Cells along a side: a lump of ground no longer than this falls whole.
pub(crate) const CLOD: usize = 4;

/// Holes a loose piece can have, and holes made in loose pieces in one step. Hit once more it is carried along
/// instead: each hole makes the next dearer, and nobody counts them in what flies about.
const HOLES: usize = 3;
const BORES: u32 = 2;

pub(crate) enum Passage {
    Clear,
    Blocked,
    Through(Impact),
}

/// Clip the centre line first. For a grazing hit only the edge of the
/// swept disk may touch. Its projection on each plane gives the interval.
pub(crate) fn path(th: &Thing, at: V, dir: V, radius: f32) -> Option<Channel> {
    let p = V::from(th.to_local(at.into()));
    let axis = V::from(th.turned_back(dir.into())).try_normalize()?;
    let sides = planes(&Hull::of(&th.shape));
    for reach in [0., radius] {
        let (mut low, mut high) = (f32::NEG_INFINITY, f32::INFINITY);
        for &(n, d) in &sides {
            let v = axis.dot(n);
            let gap = d - n.dot(p) + reach * (1. - v * v).max(0.).sqrt();
            if v.abs() < EPS {
                if gap < -EPS {
                    high = f32::NEG_INFINITY;
                    break;
                }
            } else if v > 0. {
                high = high.min(gap / v);
            } else {
                low = low.max(gap / v);
            }
        }
        if high - low > EPS {
            return Some(Channel { start: p + axis * low, axis, depth: high - low, radius, slope: 0. });
        }
    }
    None
}

impl World {
    /// `target` is the part of it round the hole from then on, if it is too large for a lattice of its own.
    pub(crate) fn drill(&mut self, id: ThingId, target: &mut ThingId, at: V, time: f32, v: &mut V, radius: f32, skip: &mut Vec<ThingId>) -> Passage {
        let th = self.thing(*target).unwrap();
        if th.spent || th.free && (self.bored.1 >= BORES && self.bored.0 == self.steps || th.cells.as_ref().is_some_and(|g| g.channels.len() >= HOLES)) {
            return Passage::Blocked;
        }
        let (stuff, moving) = (th.place.stuff, th.free);
        let m = self.thing(id).unwrap().mass();
        let (u, mass) = self.meeting(th, at, *v);
        let mu = m * mass / (m + mass);
        let rel = *v - u;
        let dir = rel.normalize_or_zero();
        let closing = rel.length();
        // A hole has a rim all round it. What hangs together and is narrower than what comes at it folds before it.
        if self.table.get(stuff).hangs > 0. {
            let (way, sides) = (V::from(th.turned_back(dir.into())).abs(), th.shape.sides());
            if (0..3).any(|i| way[i] < 0.7 && sides[i] < radius) { return Passage::Blocked; }
        }
        let available = 0.0005 * mu * rel.length_squared();
        // The cast advanced both bodies to the instant of contact. The
        // target's stored pose is still the one at the start of the cast.
        let Some(mut c) = path(th, at - u * time, dir, radius) else { return Passage::Blocked };
        let stiffness = self.rigidity(*target);
        let shear = |path: Channel| th.cells.as_ref().map_or_else(|| path.area(), |g| g.shear_area(&th.shape, path));
        // It goes in until it has pushed aside so many times its own weight. What has holes is weighed below.
        let dense = self.table.get(stuff).density;
        let stops = |path: Channel| path.volume() * dense > STOPS * m;
        let mut area = shear(c);
        // The freer back face spalls in brittle material. Limit the extra
        // reach to one projectile diameter. A flare it cannot afford stays straight.
        let tough = self.table.get(stuff).tough;
        if tough > 0. && tough < 10. {
            c.slope = (1. - tough / 10.) * (2. * radius / c.depth).min(1.);
            let flared = shear(c);
            if stiffness * flared > available || stops(c) {
                c.slope = 0.;
            } else {
                area = flared;
            }
        }
        let fracture = stiffness * area;
        if th.cells.is_none() {
            if available < fracture || stops(c) {
                return Passage::Blocked;
            }
            if let Some(core) = self.core(*target, &c) {
                *target = core;
                return self.drill(id, target, at, time, v, radius, skip);
            }
        }
        let target = *target;
        let th = self.thing(target).unwrap();
        let mut grid = match &th.cells {
            Some(old) => Box::new(old.with_cells(old.cells.clone())),
            None => Box::new(Cells::new(&th.whole, &th.shape)),
        };
        let before_units = grid.units();
        let (emptied, units) = grid.excavate(&th.shape, c);
        if units == 0 {
            // The conservative collision mask can close over an earlier opening.
            return if th.cells.is_some() { Passage::Clear } else { Passage::Blocked };
        }
        // A perforated vessel can no longer hold a pool. Only the water
        // soaked into the material travels with the plug and the rim.
        let soak = self.table.get(stuff).soak * (th.place.mass + th.place.ash);
        let spill = if th.vessel > 0. { (th.place.water - soak).max(0.) } else { 0. };
        let kg = (th.mass() - spill) * (units as f32 / before_units as f32);
        if available < fracture || th.cells.is_some() && kg > STOPS * m {
            return Passage::Blocked;
        }
        let grip = if moving { 0. } else { self.grips(target, dir.into()) * 1000. * KNOCK };
        // Relative work W = J v - J² / (2 μ). Only the part of J that
        // exceeds the supports goes into translation. The plug then picks
        // up half the remaining relative speed, shared with the projectile.
        let exit = (rel.length_squared() - 2000. * fracture / mu).max(0.).sqrt();
        let tear = 2000. * fracture / (closing + exit);
        let transferred = (tear - grip).max(0.);
        let push = 0.5 * (closing - tear / m - transferred / mass).max(0.) * m * kg / (m + kg);
        let impulse = tear + push;
        let change = dir * (transferred / mass);
        let down = -v.y;
        let before = 0.0005 * m * v.length_squared();
        *v -= dir * (impulse / m);
        let after = 0.0005 * m * v.length_squared();
        let common = transferred / mass;
        let recoil = 0.001 * (mass - kg).max(0.) * common * (u.dot(dir) + 0.5 * common);
        let jet = common + push / kg;
        let eject = 0.001 * kg * jet * (u.dot(dir) + 0.5 * jet);
        let work = 0.001 * (impulse * closing - 0.5 * impulse * impulse / m - (0.5 * transferred + push) * common - 0.5 * push * push / kg);
        let rest = (work - fracture).max(0.);
        let heat = self.burst(at, dir, radius, closing, rest, stuff);
        self.swept_landing(id, down, v.y, before, after, eject + recoil, fracture, 0., rest - heat, heat);
        self.warm(fracture + heat, &[id, target], None);
        let th = self.things.get_mut(target).unwrap();
        let (mid, temp) = (th.pos, th.place.temp);
        th.place.water -= spill;
        th.place.vessel = 0.;
        th.vessel = 0.;
        if th.turns != 0. {
            self.wind_coil(target, 0.);
        }
        let mut snapped = 0;
        if moving {
            self.bored = (self.steps, if self.bored.0 == self.steps { self.bored.1 + 1 } else { 1 });
            self.shove(&[(target, dir * transferred, at)]);
        } else if transferred > 0. {
            snapped = self.holds.of(target).iter().filter(|&&k| !self.holds.list[k].broken).count();
            self.let_go(target, change.into());
            self.events.push(Event { what: What::Snap, at: at.into(), size: grip / (3000. * KNOCK), stuff });
        }
        let th = self.thing(target).unwrap();
        let p = th.place.part(units as f32 / before_units as f32);
        let outside = V::from(th.to_world((c.start + c.axis * c.depth).into()));
        let r = self.rubble_radius(&p);
        let out = outside + dir * (r + 0.002);
        let debris = self.rubble(target, p, out, u + dir * jet, c.start + c.axis * (0.5 * c.depth));
        skip.push(debris);
        let pins = self.pins(target, &grid);
        let (lost, split) = self.partition(target, grid, before_units, pins, skip);
        if spill > 0. {
            self.spill(mid, u.into(), spill, temp);
        }
        snapped += lost;
        self.events.push(Event { what: What::Thud, at: at.into(), size: impulse / 100., stuff });
        let hole = Hole {
            entry: 2. * radius,
            exit: 2. * c.exit_radius(),
            depth: c.depth,
            area,
            work: fracture,
            emptied,
            units,
            split,
            kg,
            eject,
            recoil,
            impulse: push,
        };
        Passage::Through(Impact {
            id,
            target,
            at: at.into(),
            through: true,
            snapped,
            plug: kg,
            split,
            area: PI * radius * radius,
            before,
            after,
            work,
            impulse,
            hole: Some(hole),
        })
    }

    fn rubble_radius(&self, p: &Place) -> f32 {
        crate::math::cbrt(0.75 * (p.mass + p.ash) / (PI * self.table.get(p.stuff).density)).max(0.001)
    }

    /// One parcel of spent material. The existing landing rule takes it
    /// from the air into the rubble layer along with its water and charge.
    fn rubble(&mut self, parent: ThingId, p: Place, mut pos: V, vel: V, origin: V) -> ThingId {
        let r = self.rubble_radius(&p);
        // A bore can end flush with a world boundary. Start the parcel
        // inside the side wall so the solver can actually stop it.
        for (axis, count) in [(0, self.ground.w), (2, self.ground.h)] {
            let extent = count as f32 * self.ground.cell;
            let margin = r.min(extent * 0.5);
            pos[axis] = pos[axis].clamp(margin, extent - margin);
        }
        let source = self.thing(parent).unwrap();
        let magnet = source.magnet;
        let spec = Spec {
            cast: Default::default(),
            stuff: p.stuff,
            shape: Shape::Ball { r },
            pos: pos.into(),
            rot: source.rot,
            held: false,
            vessel: 0.,
            water: 0.,
            assembly: 0,
        };
        let whole = source.whole.part(origin);
        let id = self.things.add(&self.table, &spec, p.temp);
        let th = self.things.get_mut(id).unwrap();
        th.whole = whole;
        th.place = Place { area: th.shape.surface(), vessel: 0., ..p };
        th.vel = vel.into();
        th.spent = true;
        th.piece = true;
        if p.charge > 0. {
            self.current.wake(crate::charge::Site::Body(id));
        }
        if magnet != 0. {
            self.magnetize(id, magnet);
        }
        self.embody(id);
        self.bodies.sweep_debris(self.thing(id).unwrap().body.unwrap());
        self.things.born.push((id, parent));
        id
    }

    /// A slab of ground hit harder than it can take, by how many times over, parts across its length and
    /// breadth into two or three each way, not quite evenly. A clod of a few cells falls to crumbs.
    pub(crate) fn crumble_ground(&mut self, id: ThingId, over: f32) {
        if self.thing(id).unwrap().is_clod() {
            return self.part_clod(id, ((1.5 + over) as usize).clamp(2, 4), None);
        }
        let n = self.thing(id).unwrap().cells.as_ref().unwrap().n;
        let mut cuts = [[usize::MAX; 2]; 3];
        let mut any = false;
        for (across, cuts) in n.into_iter().zip(&mut cuts).filter(|(n, _)| *n > CLOD) {
            let parts = ((1.5 + over) as usize).clamp(2, 3).min(across / 2);
            for (k, cut) in cuts.iter_mut().enumerate().take(parts - 1) {
                let even = (k + 1) as f32 * across as f32 / parts as f32;
                *cut = (even + 1.6 * self.rand() - 0.8).round().clamp(1., across as f32 - 1.) as usize;
                any = true;
            }
        }
        if !any {
            if self.airy() {
                self.unmake(id);
            }
            return;
        }
        let mut grid = self.things.get_mut(id).unwrap().cells.take().unwrap();
        for i in 0..grid.cells.len() {
            for (a, x) in xyz(i, n).into_iter().enumerate() {
                if cuts[a].contains(&(x + 1)) {
                    grid.cells[i].bonds &= !(1 << a);
                }
            }
        }
        let (before, pins) = (grid.units(), self.pins(id, &grid));
        self.partition(id, grid, before, pins, &mut Vec::new());
    }

    /// Each lot of voxels that still hangs together goes on as a thing of its own, joined to what it still touches of what
    /// all of it was joined to (`pins`); what is too little for that comes loose. `before`: what there was of it before
    /// anything broke out. All it goes on as is added to `skip`. Returns how many holds are lost, and into how many it split.
    pub(crate) fn partition(&mut self, id: ThingId, mut grid: Box<Cells>, before: u64, pins: Vec<crate::voxels::Pin>, skip: &mut Vec<ThingId>) -> (usize, usize) {
        let groups = grid.groups();
        let turf = self.things.get_mut(id).unwrap().turf.take();
        let th = self.thing(id).unwrap();
        let (p, whole, free, vel, stiffness, hot, magnet, sod, piece, coat) =
            (th.place, th.whole.clone(), th.free, th.vel, th.stiffness, th.hot, th.magnet, th.sod.clone(), th.piece, th.coat.clone());
        let spec = Spec {
            cast: Default::default(),
            stuff: p.stuff,
            shape: th.shape.clone(),
            pos: th.pos,
            rot: th.rot,
            held: !free,
            vessel: 0.,
            water: 0.,
            assembly: th.assembly,
        };
        let density = self.table.get(p.stuff).density;
        let reserve = self.holds.reserve.get(id as usize).copied().unwrap_or_default();
        let spin = th.body.map_or([0.; 3], |b| self.bodies.spin(b));
        let mut moving = if free { self.moves_with(id) } else { Vec::new() };
        let mut kept = Vec::new();
        let mut owner = vec![None; grid.cells.len()];
        let mut parts = vec![];
        for (units, group) in groups {
            let share = units as f32 / before as f32;
            let mut material = p.part(share);
            if let Some(kg) = grid.kilograms(&group) {
                material.full *= kg as f32 / material.mass.max(1e-9);
                material.mass = kg as f32;
            }
            if material.mass + material.ash < SMALL * density && grid.is_torn() {
                skip.extend(self.lump(id, &grid, &group, before));
                continue;
            }
            if material.mass + material.ash < SMALL * density {
                let centre = group.iter().map(|&i| grid.centre(i) * f32::from(grid.cells[i].left)).sum::<V>() / units as f32;
                let pos = self.thing(id).unwrap().to_world(centre.into());
                skip.push(self.rubble(id, material, pos.into(), vel.into(), centre));
                continue;
            }
            let child = if parts.is_empty() {
                id
            } else {
                let child = self.things.add(&self.table, &spec, p.temp);
                self.holds.inherit(child, reserve);
                self.things.born.push((child, id));
                if free {
                    moving.push(child);
                }
                child
            };
            for &i in &group {
                owner[i] = Some(child);
            }
            parts.push((child, group, material));
        }
        let mut lost = 0;
        for (k, spots) in pins {
            let (all, mut to): (_, Vec<(ThingId, Vec<V>)>) = (spots.len(), Vec::new());
            for (i, p) in spots {
                let Some(a) = owner[i] else { continue };
                match to.iter_mut().find(|t| t.0 == a) {
                    Some(t) => t.1.push(p),
                    None => to.push((a, vec![p])),
                }
            }
            let old = self.holds.list[k];
            if to.is_empty() {
                let at = self.thing(old.a).unwrap().to_world(old.on_a);
                let strength = self.holds.strength(k, &self.things, &self.ground, &self.table);
                self.events.push(Event { what: What::Snap, at, size: strength / SNAP, stuff: p.stuff });
                self.holds.sever(k, 1.);
                lost += 1;
                continue;
            }
            for (nth, (a, at)) in to.into_iter().enumerate() {
                let h = if at.len() == all { old } else { old.over(&at, all, self.thing(old.a).unwrap()) };
                if nth == 0 {
                    self.holds.list[k] = h;
                    if a != id { self.holds.transfer(k, id, a); }
                    kept.push((k, a));
                } else {
                    kept.push((self.holds.list.len(), a));
                    self.holds.link(if h.a == id { crate::holds::Hold { a, ..h } } else { crate::holds::Hold { b: Some(a), ..h } });
                }
            }
        }
        let split = parts.len().saturating_sub(1);
        if parts.is_empty() {
            self.things.get_mut(id).unwrap().place.charge = 0.;
            self.share_turf(turf, spec.pos, spec.rot, whole.at, &[]);
            self.end(id);
            return (lost, 0);
        }
        let body = self.things.get_mut(id).unwrap().body.take();
        if let Some(b) = body {
            self.bodies.remove(b);
        }
        self.nearby.remove(&self.ground, id);
        let heirs: Vec<ThingId> = parts.iter().map(|p| p.0).collect();
        for (child, group, material) in parts {
            let mut g = grid.member(&group);
            // It has its own middle and its own bounds from here. With those of all it came out of, a field
            // would pull, the wind push and the ground ask where none of it is.
            let (shape, shift) = g.fit(&spec.shape).unwrap_or_else(|| (spec.shape.clone(), V::ZERO));
            let off = V::from(rotate(spec.rot, shift.into()));
            let th = self.things.get_mut(child).unwrap();
            th.shape = shape;
            th.pos = (V::from(spec.pos) + off).into();
            th.vel = (V::from(vel) + V::from(spin).cross(off)).into();
            th.whole = whole.part(shift);
            g.rebuild(&th.shape, &th.whole, &mut self.cell_cost);
            th.cells = Some(Box::new(g));
            th.sod = sod.clone();
            th.place = material;
            th.coat_from(&coat);
            th.piece = piece;
            th.hot = (V::from(hot) - shift).into();
            th.stiffness = stiffness;
            if child == id && shift != V::ZERO {
                th.moved = true;
                th.origin = (V::from(th.origin) - shift).into();
                th.clefts.iter_mut().for_each(|c| c.d -= shift.dot(c.n));
                self.notches.iter_mut().filter(|q| q.id == id).for_each(|q| q.distance -= shift.dot(q.normal));
            }
            for &(k, _) in kept.iter().filter(|h| h.1 == child) {
                let h = &mut self.holds.list[k];
                if h.a == child { h.on_a = (V::from(h.on_a) - shift).into(); }
            }
            self.holds.blocks.changed.push(child);
            if child != id {
                if material.charge > 0. {
                    self.current.wake(crate::charge::Site::Body(child));
                }
                if magnet != 0. {
                    self.magnetize(child, magnet);
                }
            }
            self.embody(child);
            if free {
                self.bodies.set_spin(self.thing(child).unwrap().body.unwrap(), spin);
            }
            skip.push(child);
        }
        self.share_turf(turf, spec.pos, spec.rot, whole.at, &heirs);
        if free {
            self.regroup(&moving);
        }
        self.holds.notify(id, crate::holds::Change::Connection);
        self.shaded = false;
        (lost, split)
    }
}
