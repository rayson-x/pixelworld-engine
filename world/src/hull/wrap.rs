//! Build the outside of at most 64 points on the same integer grid on every machine.
//! Coplanar corners, even ones in the middle of a face, matter to the order in which
//! the original search found faces. Reproduce that order before merging flat faces.
use super::{flatten, V, POINTS};

type P = [i64; 3];
fn less(a: P, b: P) -> P { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
fn cross(a: P, b: P) -> P {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn dot(a: P, b: P) -> i64 { a[0] * b[0] + a[1] * b[1] + a[2] * b[2] }

/// A triangle with everything so far on its inner side.
struct Triangle {
    corners: [usize; 3],
    normal: P,
    offset: i64,
}

fn indices(mut set: u64) -> impl Iterator<Item = usize> {
    std::iter::from_fn(move || {
        if set == 0 { return None; }
        let i = set.trailing_zeros() as usize;
        set &= set - 1;
        Some(i)
    })
}

fn planes(g: &[P]) -> Option<Vec<(u64, P)>> {
    if g.len() < 4 { return None; }
    let normal = |a, b, c| cross(less(g[b], g[a]), less(g[c], g[a]));
    let triangle = |a, b, c| {
        let n = normal(a, b, c);
        Triangle { corners: [a, b, c], normal: n, offset: dot(n, g[a]) }
    };
    // Start with four non-coplanar points. Every triangle faces away from the fourth.
    let c = (2..g.len()).find(|&k| normal(0, 1, k) != [0; 3])?;
    let n = normal(0, 1, c);
    let d = (c + 1..g.len()).find(|&k| dot(n, less(g[k], g[0])) != 0)?;
    let (a, b) = if dot(n, less(g[d], g[0])) < 0 { (0, 1) } else { (1, 0) };
    let mut faces = Vec::with_capacity(2 * g.len());
    faces.extend([triangle(a, b, c), triangle(b, a, d), triangle(c, b, d), triangle(a, c, d)]);

    let mut rim = [0u64; POINTS];
    for p in (2..g.len()).filter(|&i| i != c && i != d) {
        // Discard the triangles seen from the new point. Their shared edges cancel.
        let mut from = 0u64;
        faces.retain(|t| {
            if dot(t.normal, g[p]) <= t.offset { return true; }
            let [a, b, c] = t.corners;
            for (x, y) in [(a, b), (b, c), (c, a)] {
                if rim[y] & (1 << x) != 0 {
                    rim[y] &= !(1 << x);
                } else {
                    rim[x] |= 1 << y;
                    from |= 1 << x;
                }
            }
            false
        });
        for x in indices(from) {
            for y in indices(std::mem::take(&mut rim[x])) {
                faces.push(triangle(x, y, p));
            }
        }
    }
    // The old search tried i < j < k. Sort each distinct plane by its first
    // non-collinear triple, independent of how the triangles above tiled it.
    let mut found = Vec::<([usize; 3], u64, P)>::with_capacity(faces.len());
    for t in faces {
        let [a, b, c] = t.corners;
        let mask = 1u64 << a | 1 << b | 1 << c;
        if found.iter().any(|&(_, on, _)| on & mask == mask) { continue; }
        let mut on = 0;
        for (m, &p) in g.iter().enumerate() {
            if dot(t.normal, p) == t.offset { on |= 1u64 << m; }
        }
        let mut corners = indices(on);
        let (i, j) = (corners.next()?, corners.next()?);
        let k = corners.find(|&k| normal(i, j, k) != [0; 3])?;
        found.push(([i, j, k], on, t.normal));
    }
    found.sort_unstable_by_key(|t| t.0);
    Some(found.into_iter().map(|(_, on, n)| (on, n)).collect())
}

pub(super) fn wrap(points: &[V]) -> Option<Vec<Vec<V>>> {
    // 18 bits on either side of nought: a volume of them just fits.
    let far = points.iter().map(|p| p.abs().max_element()).fold(0., f32::max);
    if points.len() > POINTS || !far.is_finite() || far < 1e-3 || points.iter().any(|p| !p.is_finite()) {
        return None;
    }
    let mut fine = 1.;
    while far * fine > 262144. { fine *= 0.5; }
    while far * fine <= 131072. { fine *= 2.; }
    let mut g = Vec::with_capacity(points.len());
    let mut original = Vec::with_capacity(points.len());
    for &p in points {
        let q = (p * fine).to_array().map(|x| x.round() as i64);
        if !g.contains(&q) {
            g.push(q);
            original.push(p);
        }
    }
    let mut faces = Vec::new();
    for (on, up) in planes(&g)? {
        let axis = (0..3).max_by_key(|&a| up[a].abs()).unwrap();
        let first = indices(on).min_by_key(|&i| g[i])?;
        let mut rim = Vec::with_capacity(on.count_ones() as usize);
        let mut from = first;
        loop {
            rim.push(from);
            let next = indices(on & !(1 << from)).reduce(|to, m| {
                let (x, y) = (less(g[to], g[from]), less(g[m], g[from]));
                let turn = cross(x, y)[axis].signum() * up[axis].signum();
                if turn < 0 || turn == 0 && dot(y, y) > dot(x, x) { m } else { to }
            })?;
            if next == first { break; }
            from = next;
        }
        faces.push(rim);
    }
    Some(flatten(faces, &original))
}
