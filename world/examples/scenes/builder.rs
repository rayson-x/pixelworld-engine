use super::*;
impl Yard<'_> {
    pub(super) fn put(&mut self, stuff: &str, shape: Shape, pos: V3, held: bool) -> ThingId {
        let stuff = self.w.table.id(stuff);
        self.w.add(Spec {
            stuff,
            shape,
            cast: Cast::default(),
            pos,
            rot: [0., 0., 0., 1.],
            held,
            vessel: 0.,
            water: 0.,
            assembly: 0,
        })
    }
    pub(super) fn block(&mut self, stuff: &str, s: V3, pos: V3, held: bool) -> ThingId {
        self.put(stuff, Shape::Box { half: s.map(|x| x / 2.) }, pos, held)
    }
    pub(super) fn house(&mut self, mid: [f32; 2], side: f32, storeys: usize) {
        let (thick, course, rows, slab) = (0.3, 0.5, 6, 0.2);
        for st in 0..storeys {
            let low = st as f32 * (rows as f32 * course + slab);
            for row in 0..rows {
                let y = low + (row as f32 + 0.5) * course;
                for (ax, sign) in [(true, 1.), (true, -1.), (false, 1.), (false, -1.)] {
                    let long = if ax == (row % 2 == 0) { side } else { side - 2. * thick };
                    let n = long.round().max(1.) as usize + row % 2;
                    let each = long / n as f32;
                    for k in 0..n {
                        let (s, off) = (-0.5 * long + (k as f32 + 0.5) * each, sign * 0.5 * (side - thick));
                        let (size, at) = if ax {
                            ([each, course, thick], [mid[0] + s, y, mid[1] + off])
                        } else {
                            ([thick, course, each], [mid[0] + off, y, mid[1] + s])
                        };
                        self.block("brick", size, at, true);
                    }
                }
            }
            let n = (side / 0.5) as usize;
            for k in 0..n {
                let z = mid[1] - 0.5 * side + (k as f32 + 0.5) * side / n as f32;
                self.block("wood", [side, slab, side / n as f32], [mid[0], low + rows as f32 * course + 0.5 * slab, z], true);
            }
        }
    }
    pub(super) fn kg(&self, stuff: &str) -> f32 {
        let s = self.w.table.id(stuff);
        self.w
            .things
            .iter()
            .map(|t| if t.place.stuff == s { t.place.mass } else { 0. } + if t.place.ash_of == s { t.place.ash } else { 0. })
            .sum()
    }
    pub(super) fn hottest(&self) -> f32 {
        self.w.things.iter().map(|t| t.place.temp).fold(-300., f32::max)
    }
}
