//! Bounds for the *answer* to Hull::nearest. A very thin shaving can
//! lose a plane in the cut. The point tests can then accept a point
//! outside the vertex box. In that case enlarge the box or decline it.
use super::{Hull, V};

impl Hull {
    /// For local queries within 128 metres of the centre in each axis.
    pub(crate) fn projection_half(&self) -> Option<V> {
        *self.seen.projection.get_or_init(|| self.enclose_projections())
    }

    fn enclose_projections(&self) -> Option<V> {
        if self.faces.len() != self.planes.len()
            || !(4..=32).contains(&self.faces.len())
            || !self.half.iter().all(|x| x.abs() <= 32.)
            || !self.planes.iter().all(|&(n, d)| (n.length_squared() - 1.).abs() <= 2e-6 && d.abs() <= 64.)
        {
            return None;
        }
        // A nearest point is the original point if inside, a point on
        // an edge (already within half), or a projection onto a face.
        let mut half = V::from(self.half);
        enclose(&mut half, &self.planes)?;
        let mut sides = Vec::new();
        for (face, &(n, d)) in self.faces.iter().zip(&self.planes) {
            // A foot accepted by nearest lies on n.q = d and passes
            // every edge test: ((b-a) cross n).(q-a) <= 0.
            sides.clear();
            sides.extend([(n, d), (-n, -d)]);
            let mut a = *face.last()?;
            for &b in face {
                let edge = b - a;
                let side = edge.cross(n);
                if edge != V::ZERO && edge.length_squared() < 1e-12 {
                    return None;
                }
                if side.length_squared() >= 1e-12 && side.length_squared() >= 0.25 * edge.length_squared() {
                    let m = side.normalize();
                    sides.push((m, m.dot(a)));
                }
                a = b;
            }
            enclose(&mut half, &sides)?;
        }
        Some(half + V::splat(0.004))
    }
}

/// Bound each of the six coordinate directions using nonnegative sums
/// of the supplied inequalities. No intersection or division by a nearly
/// parallel pair of planes. For example, if X = 2 n1 + 3 n2 + r, then
/// x <= 2 d1 + 3 d2 + |r|_1 max(|x|,|y|,|z|). The largest coordinate
/// itself is therefore bounded by the largest of sum/(1-|r|_1).
fn enclose(half: &mut V, planes: &[(V, f32)]) -> Option<()> {
    let mut bounds = [(0., 0.); 6];
    let mut largest = 0f32;
    for (i, mut r) in [V::X, -V::X, V::Y, -V::Y, V::Z, -V::Z].into_iter().enumerate() {
        let mut sum = 0.;
        for _ in 0..12 {
            let (mut scale, mut next) = (0., (V::ZERO, 0.));
            for &(n, d) in planes {
                let gain = r.dot(n);
                if gain > scale {
                    scale = gain;
                    next = (n, d);
                }
            }
            if scale == 0. {
                return None;
            }
            // Four millimetres cover rounding a dot, a projection and
            // the normalised edge test on the bounded local coordinates.
            sum += scale * (next.1 + 0.004);
            r -= scale * next.0;
            if r.abs().element_sum() < 0.01 {
                break;
            }
        }
        // Widen again for the rounded sum and residual (at most 12
        // unit-vector subtractions). A poor fit uses the ordinary query.
        let bound = sum + 0.001;
        let rest = r.abs().element_sum() + 0.0001;
        if !(rest < 0.65 && bound.is_finite()) {
            return None;
        }
        bounds[i] = (bound, rest);
        largest = largest.max(bound / (1. - rest));
    }
    for (i, (b, r)) in bounds.into_iter().enumerate() {
        half[i / 2] = half[i / 2].max(b + r * largest);
    }
    Some(())
}
