//! Nearby parts for simultaneous pressure fronts. A street keeps only
//! the nonempty words of a bit set. OR the streets touched by one front
//! into a worker's scratch space, then read the part numbers in order.
//! No per-front sort and no array of all (front, part) pairs.
use super::{size, ThingId, Wave, World, FAR, FRONT, PUSH, STEP, V};
use rayon::prelude::*;

const SIDE: f32 = 6.;
const PAD: f32 = 8.;

#[derive(Default)]
struct Street(Vec<(usize, u64)>);

impl Street {
    fn put(&mut self, id: ThingId) {
        let word = id as usize / 64;
        let bit = 1 << (id % 64);
        if let Some((_, bits)) = self.0.last_mut().filter(|(i, _)| *i == word) {
            *bits |= bit;
        } else {
            self.0.push((word, bit));
        }
    }

    fn mark(&self, to: &mut [u64]) {
        for &(i, bits) in &self.0 { to[i] |= bits; }
    }
}

struct Streets {
    cols: usize,
    rows: usize,
    cells: Vec<Street>,
    large: Street,
}

impl Streets {
    fn make(world: &World) -> Self {
        let g = &world.ground;
        let span = |n| ((n as f32 * g.cell / SIDE).ceil() as usize).clamp(1, n);
        let (cols, rows) = (span(g.w), span(g.h));
        let mut cells = Vec::new();
        cells.resize_with(cols * rows, Street::default);
        let mut map = Self { cols, rows, cells, large: Street::default() };
        for th in world.things.iter().filter(|th| !th.spent) {
            if th.shape.reach() <= PAD {
                let (x, z) = map.cell(th.pos[0], th.pos[2]);
                map.cells[z * cols + x].put(th.id);
            } else {
                // Long beams may reach in from streets beyond the search.
                map.large.put(th.id);
            }
        }
        map
    }

    fn cell(&self, x: f32, z: f32) -> (usize, usize) {
        (((x / SIDE) as usize).min(self.cols - 1), ((z / SIDE) as usize).min(self.rows - 1))
    }

    fn near<'a>(&self, at: V, to: f32, bits: &'a mut [u64]) -> impl Iterator<Item = ThingId> + 'a {
        let radius = to + PAD + 0.01;
        let (west, north) = self.cell(at.x - radius, at.z - radius);
        let (east, south) = self.cell(at.x + radius, at.z + radius);
        bits.fill(0);
        self.large.mark(bits);
        for z in north..=south {
            for cell in &self.cells[z * self.cols + west..=z * self.cols + east] { cell.mark(bits); }
        }
        bits.iter().enumerate().flat_map(|(word, &value)| {
            let mut left = value;
            std::iter::from_fn(move || {
                if left == 0 { return None; }
                let id = word as u32 * 64 + left.trailing_zeros();
                left &= left - 1;
                Some(id)
            })
        })
    }
}

impl World {
    pub(super) fn fronts(&mut self, waves: &mut [Wave]) {
        let mut active: Vec<_> = waves.iter_mut().filter_map(|w| {
            let (from, to) = (w.out, (w.out + FRONT * STEP).min(FAR * size(w.kj)));
            if from >= to { return None; }
            w.out = to;
            let hard = PUSH * crate::math::powf(w.kj, 2. / 3.);
            Some((w, from, hard))
        }).collect();
        if active.is_empty() { return; }
        if let [(w, from, hard)] = active.as_mut_slice() {
            self.lay_away(w.at, *from, w.out, *hard, &mut []);
            Self::front_hits(&self.things, &self.fields, &self.table, w, *from, *hard, self.things.iter());
            return;
        }

        // Stems must bend in the original order. All fronts then see the
        // same parts until the first impulse is delivered by run_waves.
        let mut runs = vec![crate::lodging::Stems::Unknown; self.ground.cover.len().div_ceil(crate::squares::RUN)];
        for (w, from, hard) in &active { self.lay_away(w.at, *from, w.out, *hard, &mut runs); }
        let map = Streets::make(self);
        let (things, fields, table) = (&self.things, &self.fields, &self.table);
        let blank = || vec![0u64; things.span().div_ceil(64)];
        let gather = |bits: &mut Vec<u64>, (w, from, hard): &mut (&mut Wave, f32, f32)| {
            let parts = map.near(w.at, w.out, bits).filter_map(|id| things.get(id));
            Self::front_hits(things, fields, table, w, *from, *hard, parts);
        };
        if active.len() >= 8 {
            crate::sharing::together(|| active.par_iter_mut().with_min_len(2).for_each_init(blank, gather));
        } else {
            let mut bits = blank();
            for front in &mut active { gather(&mut bits, front); }
        }
    }
}
