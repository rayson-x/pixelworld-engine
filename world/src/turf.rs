//! What grows on ground is rooted in it. Where that ground comes loose in one piece, by a pull or by a blade,
//! the plants go with it, whichever way it flies or breaks, and grow on where it comes to rest the right way
//! up. What loses the ground under it is torn: it falls as what its row says a plant is then (`torn`).
use crate::ground::Ground;
use crate::place::Place;
use crate::stuff::{Table, NONE};
use crate::things::{rotate, ThingId};
use crate::World;
use rapier3d::math::Vector as V;

/// Rows of the table of what carries plants (`World::rides`).
pub const RIDES: usize = 512;

/// What grew on one column.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Tuft {
    /// The column, and how high it stood.
    pub column: usize,
    pub high: f32,
    pub green: f32,
    pub place: Place,
}

/// What grows on a thing that was ground.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Turf {
    pub tufts: Vec<Tuft>,
    /// Where the middle of the block was that this is of, when it lay in the ground.
    pub home: [f32; 3],
}

impl Ground {
    /// Take up what grows on a column, roots and all. What burns is not worth it.
    pub(crate) fn uproot(&mut self, t: &Table, i: usize) -> Option<Tuft> {
        let c = self.cover[i];
        if c.mass <= 0. || c.burn > 0. || t.get(c.stuff).torn == NONE {
            return None;
        }
        // What lay under it stays, and what of it is withered goes with it.
        let dead = c.dead(t);
        self.cover[i] = if c.ash > dead { Place::of(c.ash_of, c.ash, c.area, c.temp) } else { Place::default() };
        self.cover[i].charge = c.charge;
        let green = std::mem::take(&mut self.green[i]);
        Some(Tuft { column: i, high: self.height[i], green, place: Place { ash: dead, ash_of: if dead > 0. { c.ash_of } else { NONE }, charge: 0., ..c } })
    }

    /// It is in the ground again and grows on, if nothing else grows there.
    pub(crate) fn plant(&mut self, t: &Table, i: usize, tuft: Tuft) {
        if t.get(self.cover[i].stuff).torn != NONE {
            return self.tear(t, i, tuft);
        }
        let under = std::mem::replace(&mut self.cover[i], tuft.place);
        self.cover[i].charge = under.charge;
        self.green[i] = tuft.green;
        self.heap(t, i, &under);
    }

    pub(crate) fn tear(&mut self, t: &Table, i: usize, tuft: Tuft) {
        let p = tuft.place;
        self.heap(t, i, &Place { stuff: t.get(p.stuff).torn, mass: p.mass + p.ash, ash: 0., ..p });
    }
}

impl Turf {
    /// Where the roots of a tuft are in the frame of a part of the block that has its middle at `at` in it.
    fn root(&self, g: &Ground, tuft: &Tuft, at: [f32; 3]) -> V {
        let c = g.center(tuft.column);
        V::new(c[0], tuft.high, c[2]) - V::from(self.home) - V::from(at)
    }
}

impl World {
    /// A thing is in parts now, or lost some of itself: what grew on it goes with the part it is rooted in.
    /// `pos`, `rot` and `at` are where it was, and where in its block.
    pub(crate) fn share_turf(&mut self, turf: Option<Box<Turf>>, pos: [f32; 3], rot: [f32; 4], at: [f32; 3], parts: &[ThingId]) {
        let Some(turf) = turf else { return };
        self.turfs += 1;
        let mut lots: Vec<Vec<Tuft>> = vec![Vec::new(); parts.len()];
        let mut torn = Vec::new();
        for tuft in &turf.tufts {
            let heir = parts.iter().position(|&id| self.thing(id).is_some_and(|th| {
                let root = turf.root(&self.ground, tuft, th.whole.at);
                th.cells.as_ref().is_some_and(|c| [0.05, 0.3].iter().any(|&d| c.solid(root - V::Y * d)))
            }));
            match heir {
                Some(k) => lots[k].push(*tuft),
                None => torn.push((V::from(pos) + V::from(rotate(rot, turf.root(&self.ground, tuft, at).into())), *tuft)),
            }
        }
        for (&id, tufts) in parts.iter().zip(lots) {
            if let Some(th) = self.things.get_mut(id) {
                th.turf = (!tufts.is_empty()).then(|| Box::new(Turf { tufts, home: turf.home }));
            }
        }
        for (p, tuft) in torn {
            self.fall(p, tuft);
        }
    }

    fn fall(&mut self, p: V, tuft: Tuft) {
        let g = &mut self.ground;
        let (x, z) = (g.cell * (g.w as f32 - 0.5), g.cell * (g.h as f32 - 0.5));
        let i = g.at(p.x.clamp(0., x), p.z.clamp(0., z)).unwrap();
        g.tear(&self.table, i, tuft);
    }

    /// A thing is about to be no more. `lies`: it is ground again.
    pub(crate) fn shed_turf(&mut self, id: ThingId, lies: bool) {
        let Some(th) = self.things.get_mut(id) else { return };
        let Some(turf) = th.turf.take() else { return };
        self.turfs += 1;
        let (pos, rot, at) = (V::from(th.pos), th.rot, th.whole.at);
        let upright = lies && rotate(rot, [0., 1., 0.])[1] > 0.7;
        for tuft in &turf.tufts {
            let p = pos + V::from(rotate(rot, turf.root(&self.ground, tuft, at).into()));
            match self.ground.at(p.x, p.z).filter(|_| upright) {
                Some(i) => self.ground.plant(&self.table, i, *tuft),
                None => self.fall(p, *tuft),
            }
        }
    }

    /// Goes up whenever plants went with something, or back into the ground.
    pub fn turfs(&self) -> u32 {
        self.turfs
    }

    /// Plants that are on their way with the ground they grow in. A picture of the ground that says for each
    /// column what of it is gone: by what, a row of the table from 1 (0: nothing); how high it stood; how
    /// thick it was grown, and how green. And the table, two texels a row: how that is turned, and what to
    /// add to a place on it, so turned, to have it where it is now.
    pub fn rides(&self, cells: Option<&mut [f32]>, table: &mut [f32]) {
        let all = || self.things.iter().filter(|th| th.turf.is_some()).take(RIDES);
        for (th, row) in all().zip(table.chunks_exact_mut(8)) {
            let turf = th.turf.as_ref().unwrap();
            let home = V::from(turf.home) + V::from(th.whole.at);
            let off = V::from(th.pos) - V::from(rotate(th.rot, home.into()));
            row.copy_from_slice(&[th.rot[0], th.rot[1], th.rot[2], th.rot[3], off.x, off.y, off.z, 0.]);
        }
        let Some(cells) = cells else { return };
        cells.fill(0.);
        let area = self.ground.area();
        let squares = self.ground.squares();
        for (k, th) in all().enumerate() {
            for tuft in &th.turf.as_ref().unwrap().tufts {
                if !self.shows(squares.of(tuft.column)) { continue; }
                let thick = (tuft.place.mass / (self.table.get(tuft.place.stuff).load * area)).min(1.);
                let at = self.spot(tuft.column) * 4;
                cells[at..at + 4].copy_from_slice(&[k as f32 + 1., tuft.high, thick, tuft.green]);
            }
        }
    }
}
