//! Spatial search shared by simultaneous deposits of heat, water or charge.
use super::{Quantity, ThingId, World, V};

struct Candidates {
    local: Vec<Vec<ThingId>>,
    // An irregular shard is checked at every point. Store its number
    // once, even if a whole street of shards is already in flight.
    common: Vec<ThingId>,
}

impl Candidates {
    fn at<'a>(&'a self, point: usize, ordered: &'a mut Vec<ThingId>) -> &'a [ThingId] {
        let local = &self.local[point];
        if self.common.is_empty() { return local; }
        if local.is_empty() { return &self.common; }
        // Both lists came from one walk in object number order. Preserve
        // that order for the rounded sum of the areas that receive a pulse.
        ordered.clear();
        let mut common = self.common.as_slice();
        for &id in local {
            while let Some((&first, rest)) = common.split_first() {
                if first > id { break; }
                ordered.push(first);
                common = rest;
            }
            ordered.push(id);
        }
        ordered.extend_from_slice(common);
        ordered
    }
}

impl World {
    /// Equivalent to giving the full amount at each point in turn. The
    /// inputs may overlap. Only the broad search is shared: the exact
    /// distances, shares and deposits still use the original order.
    pub fn give_batch(&mut self, q: Quantity, points: &[[f32; 3]], radius: f32, amount: f32) {
        let hits = if points.len() < 4 || self.things.len() < 32 {
            None
        } else {
            self.batch_candidates(points, radius.max(self.ground.cell * 0.5))
        };
        let mut ordered = Vec::new();
        for (k, &at) in points.iter().enumerate() {
            let ids = hits.as_ref().map(|all| all.at(k, &mut ordered));
            if self.spread_to(q, at, radius, amount, self.sky.temp, false, ids) && q == Quantity::Water { self.given += amount; }
        }
    }

    /// Index the requests, not the bodies: immediately after an impact
    /// there can be new shapes and objects still between spatial updates.
    fn batch_candidates(&self, points: &[[f32; 3]], r: f32) -> Option<Candidates> {
        // A dense cloud of coincident requests must not allocate a matrix
        // of the whole world times the whole cloud.
        let mut remaining = 1_048_576usize;
        if points.len() > remaining / 8 { return None; }
        // Coarsen sparse batches before allocating a grid. A few points
        // on a continent should not need millions of empty buckets.
        let limit = ((points.len() * 16) as f32).sqrt().ceil().clamp(1., 256.);
        let width = self.ground.w.max(self.ground.h) as f32 * self.ground.cell;
        let side = (self.ground.cell * 12.).max(2. * r).max(width / limit);
        let span = |n: usize| ((n as f32 * self.ground.cell / side).ceil() as usize).clamp(1, n);
        let (w, h) = (span(self.ground.w), span(self.ground.h));
        let cell = |x: f32, z: f32| (((x / side) as usize).min(w - 1), ((z / side) as usize).min(h - 1));
        let mut areas = vec![Vec::new(); w.checked_mul(h)?];
        // Keep the scalar projection's exact behaviour even at magnitudes
        // where its squared distances can overflow.
        let safe = f32::MAX.sqrt() / 32.;
        for (j, &[x, y, z]) in points.iter().enumerate() {
            if ![x, y, z].iter().all(|v| v.abs() < safe) { return None; }
            let (x, z) = cell(x, z);
            areas[z * w + x].push(j);
        }
        let mut hits = vec![Vec::new(); points.len()];
        let mut common = Vec::new();
        for th in self.things.iter() {
            let [x, _, z] = th.pos;
            let pos = V::from(th.pos);
            let span = th.shape.reach();
            if !pos.is_finite() || pos.abs().max_element() >= safe || !span.is_finite() || span >= safe { return None; }
            // A very thin cut or an imported hull can lose a supporting
            // plane when nearly coplanar faces are merged. Its projection
            // may then accept a point outside its vertex bounds. Preserve
            // the original query on those hulls. Uncut box/rod tapers
            // have faces constructed directly from their two rims.
            if let crate::things::Shape::Hull(h) = &th.shape {
                if !th.entire() || th.whole.name == "hull" || h.faces.len() < 4 {
                    remaining = remaining.checked_sub(1)?;
                    common.push(th.id);
                    continue;
                }
            }
            let norm = th.rot.iter().map(|v| v * v).sum::<f32>();
            let reach = if (norm - 1.).abs() < 1e-5 {
                let error = (pos.abs().max_element() + span + r + 1.) * (32. * f32::EPSILON);
                span * 1.01 + r + error
            } else { f32::INFINITY };
            let (left, top) = cell(x - reach, z - reach);
            let (right, bottom) = cell(x + reach, z + reach);
            for row in top..=bottom {
                for group in &areas[row * w + left..=row * w + right] {
                    for &j in group {
                        if V::from(points[j]).distance_squared(pos) > reach * reach { continue; }
                        if remaining == 0 { return None; }
                        remaining -= 1;
                        hits[j].push(th.id);
                    }
                }
            }
        }
        Some(Candidates { local: hits, common })
    }
}
