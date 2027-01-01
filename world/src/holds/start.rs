//! Only for a fresh scene: try each pair once, and visit the survivors in
//! the same order as calling `join` for each thing in turn.
use super::*;
use crate::{hull::Hull, things::Shape};
use std::{borrow::Cow, cell::OnceCell};

/// A primitive only needs a polyhedron when it touches a hull. Reuse it and
/// its world planes for every neighbour of this part.
struct Shell<'a> {
    block: Cow<'a, Hull>,
    planes: Vec<(V, f32)>,
}

impl<'a> Shell<'a> {
    fn of(t: &'a Thing) -> Self {
        let block = match &t.shape {
            Shape::Hull(h) => Cow::Borrowed(h.as_ref()),
            s => Cow::Owned(Hull::of(s)),
        };
        Self { planes: planes(t, &block), block }
    }
}

struct Ball {
    id: ThingId,
    group: u32,
    at: V,
    r: f32,
    left: f32,
    right: f32,
    extent: V,
    block: bool,
}

impl Holds {
    /// Find every hold of a freshly built scene.
    pub fn find(things: &Things, ground: &Ground) -> Holds {
        let mut balls: Vec<_> = things.iter().filter(|t| !t.free).map(|t| {
            let r = t.shape.reach();
            // Let rounding widen this first pass. The two sphere tests
            // below use precisely the additions in join, in both orders.
            let reach = r + MARGIN + guard(t);
            let block = matches!(t.shape, Shape::Hull(_));
            let extent = if block { V::ZERO } else { V::from(t.extent()) + V::splat(guard(t)) };
            Ball { id: t.id, group: t.assembly, at: t.pos.into(), r, left: t.pos[0] - reach,
                right: t.pos[0] + reach, extent, block }
        }).collect();
        balls.sort_unstable_by(|a, b| a.left.total_cmp(&b.left));
        let mut pairs = Vec::new();
        for (i, a) in balls.iter().enumerate() {
            for b in &balls[i + 1..] {
                if b.left > a.right { break; }
                if a.group != b.group { continue; }
                let (a, b) = if a.id < b.id { (a, b) } else { (b, a) };
                let v = a.at - b.at;
                // Two boxes sample inside the box expanded along its own axes
                // (at most sqrt(3) margins in any world direction). A hull
                // with a sharp corner need not have that bound.
                if !a.block && !b.block && (v.abs() - a.extent - b.extent).max_element() > 2. * MARGIN { continue; }
                let d = v.x * v.x + v.y * v.y + v.z * v.z;
                // Rounding can let one order through but not the other.
                let ab = a.r + MARGIN + b.r;
                if d <= ab * ab {
                    pairs.push((a.id, b.id));
                } else {
                    let ba = b.r + MARGIN + a.r;
                    if d <= ba * ba { pairs.push((b.id, a.id)); }
                }
            }
        }
        pairs.sort_unstable();
        let mut pairs = pairs.into_iter().peekable();
        let shells: Vec<OnceCell<Shell>> = std::iter::repeat_with(OnceCell::new).take(things.span()).collect();
        let shell = |t: &'_ Thing| shells[t.id as usize].get_or_init(|| Shell::of(things.get(t.id).unwrap()));
        let mut grids = Grids::default();
        let mut holds = Holds::default();
        for a in things.iter().filter(|t| !t.free) {
            holds.notify(a.id, Change::Connection);
            if a.assembly == 0 {
                if let Some(h) = ground_hold(a, ground) { holds.link(h); }
            }
            while let Some((_, id)) = pairs.next_if(|p| p.0 == a.id) {
                let b = things.get(id).unwrap();
                let h = if matches!(a.shape, Shape::Hull(_)) || matches!(b.shape, Shape::Hull(_)) {
                    let (sa, sb) = (shell(a), shell(b));
                    let ta = clipped(a, &sa.block, &sb.planes);
                    let tb = clipped(b, &sb.block, &sa.planes);
                    together(a, b, ta, tb, 1.)
                } else {
                    boxes(a, b, Some(&mut grids))
                };
                if let Some(h) = h { holds.link(h); }
            }
        }
        holds
    }
}
