use super::{dot, Row, Sight};

// Indices refer to frame slots, not reusable world identifiers. Draining in
// increasing order preserves list order, skin allocation and slot reuse.
#[derive(Default)]
pub(super) struct Marks(pub(super) Vec<u64>);

impl Marks {
    #[inline]
    pub(super) fn set(&mut self, slot: usize, yes: bool) {
        let i = slot / 64;
        if i >= self.0.len() {
            if !yes {
                return;
            }
            self.0.resize(i + 1, 0);
        }
        let bit = 1u64 << (slot % 64);
        if yes {
            self.0[i] |= bit;
        } else {
            self.0[i] &= !bit;
        }
    }
    pub(super) fn has(&self, slot: usize) -> bool {
        self.0.get(slot / 64).is_some_and(|v| *v & (1 << (slot % 64)) != 0)
    }
    pub(super) fn all(&mut self, count: usize) {
        self.0.resize(count.div_ceil(64), 0);
        self.0.fill(!0);
        if count % 64 != 0 {
            *self.0.last_mut().unwrap() = (1u64 << (count % 64)) - 1;
        }
    }
    pub(super) fn plus(&mut self, other: &Self) {
        if self.0.len() < other.0.len() {
            self.0.resize(other.0.len(), 0);
        }
        for (to, from) in self.0.iter_mut().zip(&other.0) {
            *to |= *from;
        }
    }
    pub(super) fn ids(&self) -> impl Iterator<Item = usize> + '_ {
        self.0.iter().enumerate().flat_map(|(j, &word)| {
            let mut mask = word;
            std::iter::from_fn(move || {
                if mask == 0 {
                    return None;
                }
                let i = j * 64 + mask.trailing_zeros() as usize;
                mask &= mask - 1;
                Some(i)
            })
        })
    }
}

// Exact same bounding sphere and Sight::of as Row::seen. A compact scan
// on a new camera; with unchanged planes only edited bounds are tested.
#[derive(Default)]
pub(super) struct Screen {
    balls: Vec<[f32; 4]>,
    pub(super) listed: Marks,
    pub(super) direct: Marks,
}

impl Screen {
    #[inline]
    fn classify(&mut self, slot: usize, sight: &Sight) {
        let [x, y, z, r] = self.balls[slot];
        let seen = if r < 0. { None } else { sight.of([x, y, z], r) };
        self.listed.set(slot, seen.is_some());
        self.direct.set(slot, seen == Some(true));
    }
    pub(super) fn set(&mut self, slot: usize, row: &Row, sight: &Sight) {
        if self.balls.len() <= slot {
            self.balls.resize(slot + 1, [0., 0., 0., -1.]);
        }
        self.balls[slot] = [row.pose[3], row.pose[7], row.pose[11], 0.5 * dot(row.size, row.size).sqrt() + 0.3];
        self.classify(slot, sight);
    }
    pub(super) fn remove(&mut self, slot: usize) {
        self.balls[slot][3] = -1.;
        self.listed.set(slot, false);
        self.direct.set(slot, false);
    }
    pub(super) fn reset(&mut self, sight: &Sight) {
        for slot in 0..self.balls.len() {
            self.classify(slot, sight);
        }
    }
}

#[test]
fn slot_words_keep_order_at_both_sides_of_a_page_boundary() {
    let mut a = Marks::default();
    let mut b = Marks::default();
    for slot in [257, 63, 0, 127, 255] {
        a.set(slot, true);
    }
    for slot in [64, 256, 127] {
        b.set(slot, true);
    }
    a.plus(&b);
    a.set(127, false);
    assert_eq!(a.ids().collect::<Vec<_>>(), [0, 63, 64, 255, 256, 257]);
    for n in [256, 257, 64, 63, 0] {
        a.all(n);
        assert!(a.ids().eq(0..n));
    }
}
