//! Which way down to the ground each thing has through its holds, and whether it goes by another.

use crate::holds::{other_end, Holds};
use crate::things::ThingId;

/// Who would still have a way down to the ground if one thing were not there. One walk from the ground
/// through every hold tells it for every pair of neighbours at once.
pub(crate) struct Ways {
    /// When the walk came to each thing, and the last moment it was still among what it reached from there.
    tin: Vec<u32>,
    tout: Vec<u32>,
    /// The earliest moment of the walk that anything reached from a thing touches by a hold of its own.
    low: Vec<u32>,
    /// What the walk reached straight from each thing, in the order it did.
    kids: Vec<Vec<usize>>,
}

impl Ways {
    /// `from`: the holds of one block, which has so many things (`n`); `index`: which of them each is.
    pub fn walk(holds: &Holds, from: &[usize], n: usize, held: &impl Fn(ThingId) -> bool, index: impl Fn(ThingId) -> usize) -> Ways {
        const UNSEEN: u32 = u32::MAX;
        let mut w = Ways { tin: vec![UNSEEN; n], tout: vec![0; n], low: vec![0; n], kids: vec![Vec::new(); n] };
        // The ground is moment 0.
        let mut clock = 0u32;
        // Where the walk stands: the thing, the hold it came by, and how many of its holds it has tried.
        let mut path: Vec<(ThingId, usize, usize)> = Vec::new();
        for &k in from {
            let h = &holds.list[k];
            if h.b.is_some() || w.tin[index(h.a)] != UNSEEN {
                continue;
            }
            clock += 1;
            (w.tin[index(h.a)], w.low[index(h.a)]) = (clock, 0);
            path.push((h.a, k, 0));
            while let Some(&mut (id, came, ref mut tried)) = path.last_mut() {
                let of = holds.of(id);
                if *tried < of.len() {
                    let k = of[*tried];
                    *tried += 1;
                    let h = &holds.list[k];
                    if h.broken || k == came {
                        continue;
                    }
                    let Some(other) = other_end(h, id) else {
                        w.low[index(id)] = 0;
                        continue;
                    };
                    if !held(other) {
                        continue;
                    }
                    if w.tin[index(other)] == UNSEEN {
                        clock += 1;
                        (w.tin[index(other)], w.low[index(other)]) = (clock, clock);
                        w.kids[index(id)].push(index(other));
                        path.push((other, k, 0));
                    } else {
                        w.low[index(id)] = w.low[index(id)].min(w.tin[index(other)]);
                    }
                } else {
                    w.tout[index(id)] = clock;
                    path.pop();
                    if let Some(&(up, _, _)) = path.last() {
                        w.low[index(up)] = w.low[index(up)].min(w.low[index(id)]);
                    }
                }
            }
        }
        w
    }

    /// True when `other` has a way down to the ground that does not pass through `id`.
    pub fn stands_without(&self, other: usize, id: usize) -> bool {
        let (at, from, to) = (self.tin[other], self.tin[id], self.tout[id]);
        if at <= from || at > to {
            // The walk did not reach it by way of `id`.
            return true;
        }
        // It did: then all the walk reached through that same neighbour of `id` stands or falls together.
        let kids = &self.kids[id];
        let kid = kids[kids.partition_point(|&c| self.tin[c] <= at) - 1];
        self.low[kid] < from
    }
}
