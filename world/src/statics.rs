//! How a standing frame carries its load, worked out as one whole.
//!
//! Every part is stiff and every tie between two parts, or between a part and the ground, gives a little.
//! Where the parts come to rest under their loads says what each tie carries, which way, and how hard it is
//! pried open. Solved outright and not in rounds: a frame of five hundred parts takes a quarter of a millisecond
//! when its ties change, a tenth of that when only its loads do.

pub type V3 = [f64; 3];
/// A push and a turn, or how far something moved and turned.
pub type V6 = [f64; 6];
/// By columns.
pub type M3 = [V3; 3];
type M6 = [V6; 6];

/// The part that never moves.
pub const GROUND: u32 = u32::MAX;

/// Where two parts, or a part and the ground, are joined.
#[derive(Clone, Copy)]
pub struct Tie {
    pub a: u32,
    pub b: u32,
    /// From the middle of each end to the tie.
    pub from_a: V3,
    pub from_b: V3,
    /// The way `a` presses on `b`.
    pub face: V3,
    /// What it takes to press it a metre together, to slide it a metre, and to turn it.
    pub press: f64,
    pub slide: f64,
    pub turn: M3,
}

pub fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

pub fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn times(m: &M3, v: V3) -> V3 {
    std::array::from_fn(|i| m[0][i] * v[0] + m[1][i] * v[1] + m[2][i] * v[2])
}

impl Tie {
    /// `spread`: how far out its surface lies from its middle, the mean of each two of the three ways
    /// multiplied. Tilted it opens on one side, twisted it slides round.
    pub fn new(a: u32, b: u32, from_a: V3, from_b: V3, face: V3, press: f64, slide: f64, spread: &M3) -> Tie {
        let all = spread[0][0] + spread[1][1] + spread[2][2];
        let turn = std::array::from_fn(|j| {
            let unit: V3 = std::array::from_fn(|i| f64::from(u8::from(i == j)));
            let tilt = cross(face, times(spread, cross(unit, face)));
            std::array::from_fn(|i| slide * (all * unit[i] - spread[j][i]) + (press - slide) * tilt[i])
        });
        Tie { a, b, from_a, from_b, face, press, slide, turn }
    }

    /// The push for a shift: `press` along the face, `slide` across it.
    fn push(&self, d: V3) -> V3 {
        let along = (self.press - self.slide) * dot(self.face, d);
        std::array::from_fn(|i| self.slide * d[i] + along * self.face[i])
    }

    /// The push and the couple `a` puts on `b` through it, when the parts have moved so far.
    pub fn carries(&self, moved: &[V6]) -> (V3, V3) {
        let end = |i: u32, from: V3| {
            let [x, y, z, a, b, c] = moved[i as usize];
            let t = cross([a, b, c], from);
            ([x + t[0], y + t[1], z + t[2]], [a, b, c])
        };
        let (mut d, mut t) = end(self.a, self.from_a);
        if self.b != GROUND {
            let (e, s) = end(self.b, self.from_b);
            for i in 0..3 {
                d[i] -= e[i];
                t[i] -= s[i];
            }
        }
        (self.push(d), times(&self.turn, t))
    }

    /// What one end feels when the other moves by one along each of its six ways.
    fn block(&self, feels: V3, moves: V3) -> M6 {
        std::array::from_fn(|j| {
            let unit = |k: usize| -> V3 { std::array::from_fn(|i| f64::from(u8::from(j == k + i))) };
            let (shift, turn) = (unit(0), unit(3));
            let lever = cross(turn, moves);
            let f = self.push(std::array::from_fn(|i| shift[i] + lever[i]));
            let (m, c) = (cross(feels, f), times(&self.turn, turn));
            [f[0], f[1], f[2], m[0] + c[0], m[1] + c[1], m[2] + c[2]]
        })
    }
}

/// A frame, and once its ties are worked through the factor L of its stiffness.
///
/// Neighbouring columns with the same rows under them are worked through as one, a node. Of each node the rows lie one
/// after the other, all its columns in each: so what one node does to a later one comes down to products of two such
/// rows, and those are quick.
#[derive(Clone, Default)]
pub struct Frame {
    /// Which part each column is.
    order: Vec<u32>,
    nodes: Vec<Node>,
    /// The rows of each node: its own columns, then what is under them.
    rows: Vec<u32>,
    blocks: Vec<M6>,
    /// What earlier nodes reach into each one, and from which of their rows on.
    reach: Vec<(u32, u32)>,
}

#[derive(Clone, Copy, Default)]
struct Node {
    first: u32,
    wide: u32,
    /// Where its rows, its blocks and what reaches into it start.
    rows: u32,
    blocks: u32,
    reach: u32,
}

/// Columns in one node at the most: so much is worked through at once.
const WIDE: u32 = 8;

impl Frame {
    /// Every part has to have a way through the ties to the ground. Work it through before use.
    pub fn new(parts: usize, ties: &[Tie]) -> Frame {
        let mut f = Frame::sort(parts, ties);
        let mut rank = vec![0u32; parts];
        for (r, &i) in f.order.iter().enumerate() {
            rank[i as usize] = r as u32;
        }
        let mut home = vec![0u32; parts];
        for (k, n) in f.nodes.iter().enumerate() {
            for c in n.first..(n.first + n.wide).min(parts as u32) { home[c as usize] = k as u32; }
        }
        let mut plus = |row: u32, col: u32, m: &M6, by: f64| {
            let k = home[col as usize] as usize;
            let n = f.nodes[k];
            let rows = &f.rows[n.rows as usize..f.nodes[k + 1].rows as usize];
            let at = if row < n.first + n.wide { (row - n.first) as usize } else { rows.binary_search(&row).unwrap() };
            let to = &mut f.blocks[n.blocks as usize + at * n.wide as usize + (col - n.first) as usize];
            for (c, d) in to.iter_mut().zip(m) {
                for (x, y) in c.iter_mut().zip(d) {
                    *x += by * y;
                }
            }
        };
        for t in ties {
            let a = rank[t.a as usize];
            plus(a, a, &t.block(t.from_a, t.from_a), 1.);
            if t.b == GROUND {
                continue;
            }
            let b = rank[t.b as usize];
            plus(b, b, &t.block(t.from_b, t.from_b), 1.);
            if a < b { plus(b, a, &t.block(t.from_b, t.from_a), -1.) } else { plus(a, b, &t.block(t.from_a, t.from_b), -1.) }
        }
        f
    }

    /// The least joined part goes first; what it was joined to is from then on joined to each other.
    fn sort(parts: usize, ties: &[Tie]) -> Frame {
        let words = parts.div_ceil(64);
        let mut near = vec![0u64; parts * words];
        let mut set = |a: u32, b: u32| near[a as usize * words + b as usize / 64] |= 1 << (b % 64);
        for t in ties.iter().filter(|t| t.b != GROUND) {
            set(t.a, t.b);
            set(t.b, t.a);
        }
        let mut count: Vec<u32> = near.chunks(words.max(1)).map(|w| w.iter().map(|x| x.count_ones()).sum()).collect();
        let (mut order, mut start, mut rows) = (Vec::with_capacity(parts), vec![0usize], Vec::new());
        let mut rank = vec![0u32; parts];
        let mut mine = vec![0u64; words];
        // Each degree owns a bitset of vertices. The first set bit of the
        // lowest nonempty bucket is the same pivot as a stable linear scan.
        let mut buckets = vec![0u64; words * parts];
        for (i, &d) in count.iter().enumerate() {
            buckets[d as usize * words + i / 64] |= 1 << (i % 64);
        }
        let mut first = 0;
        for r in 0..parts {
            while buckets[first] == 0 { first += 1; }
            let i = first % words * 64 + buckets[first].trailing_zeros() as usize;
            buckets[first] &= buckets[first] - 1;
            count[i] = u32::MAX;
            rank[i] = r as u32;
            order.push(i as u32);
            mine.copy_from_slice(&near[i * words..][..words]);
            for w in 0..words {
                let mut left = mine[w];
                while left != 0 {
                    let j = w * 64 + left.trailing_zeros() as usize;
                    left &= left - 1;
                    rows.push(j as u32);
                    let theirs = &mut near[j * words..][..words];
                    let mut n = 0;
                    for (x, y) in theirs.iter_mut().zip(&mine) {
                        *x |= y;
                        n += x.count_ones();
                    }
                    theirs[i / 64] &= !(1 << (i % 64));
                    theirs[j / 64] &= !(1 << (j % 64));
                    let new = n - 2;
                    if count[j] != new {
                        let old = count[j] as usize * words + j / 64;
                        let next = new as usize * words + j / 64;
                        let bit = 1 << (j % 64);
                        buckets[old] &= !bit;
                        buckets[next] |= bit;
                        first = first.min(next);
                        count[j] = new;
                    }
                }
            }
            start.push(rows.len());
        }
        // The next to need a column is the first of its rows. Each right after all that it needs, and with the same rows
        // under it as before: so those that are alike come to lie next to each other.
        let under = |r: usize| &rows[start[r]..start[r + 1]];
        let next: Vec<u32> = (0..parts).map(|r| under(r).iter().map(|&j| rank[j as usize]).min().unwrap_or(u32::MAX)).collect();
        let (mut child, mut brother) = (vec![u32::MAX; parts + 1], vec![u32::MAX; parts]);
        for r in (0..parts).rev() {
            let up = (next[r] as usize).min(parts);
            brother[r] = std::mem::replace(&mut child[up], r as u32);
        }
        let mut place = vec![0u32; parts];
        let mut old = Vec::with_capacity(parts);
        let mut path = vec![parts];
        while let Some(&at) = path.last() {
            let down = child[at];
            if down != u32::MAX {
                child[at] = brother[down as usize];
                path.push(down as usize);
            } else {
                path.pop();
                if at < parts {
                    place[at] = old.len() as u32;
                    old.push(at);
                }
            }
        }
        let mut f = Frame { order: old.iter().map(|&r| order[r]).collect(), ..Frame::default() };
        let mut blocks = 0;
        for (c, &r) in old.iter().enumerate() {
            let many = under(r).len();
            let on = f.nodes.last().is_some_and(|n: &Node| (c as u32) < n.first + WIDE)
                && c > 0 && next[old[c - 1]] as usize == r && under(old[c - 1]).len() == many + 1;
            if on {
                f.nodes.last_mut().unwrap().wide += 1;
            } else {
                f.nodes.push(Node { first: c as u32, wide: 1, ..Node::default() });
            }
        }
        for n in &mut f.nodes {
            (n.rows, n.blocks) = (f.rows.len() as u32, blocks);
            let last = n.first + n.wide - 1;
            f.rows.extend(n.first..=last);
            let from = f.rows.len();
            f.rows.extend(under(old[last as usize]).iter().map(|&j| place[rank[j as usize] as usize]));
            f.rows[from..].sort_unstable();
            blocks += (f.rows.len() as u32 - n.rows) * n.wide;
        }
        let end = Node { first: parts as u32, wide: 0, rows: f.rows.len() as u32, blocks, reach: 0 };
        f.nodes.push(end);
        // Into which nodes each reaches: from the first of its rows there on.
        let mut home = vec![0u32; parts];
        for (k, n) in f.nodes.iter().enumerate() {
            for c in n.first..n.first + n.wide { home[c as usize] = k as u32; }
        }
        let mut into: Vec<(u32, u32, u32)> = Vec::new();
        for (k, w) in f.nodes.windows(2).enumerate() {
            let mut last = k as u32;
            for (i, &row) in f.rows[w[0].rows as usize..w[1].rows as usize].iter().enumerate().skip(w[0].wide as usize) {
                if home[row as usize] != last {
                    last = home[row as usize];
                    into.push((last, k as u32, i as u32));
                }
            }
        }
        into.sort_unstable();
        let mut at = 0;
        for (k, n) in f.nodes.iter_mut().enumerate() {
            n.reach = at as u32;
            while into.get(at).is_some_and(|i| i.0 == k as u32) { at += 1; }
        }
        f.reach = into.iter().map(|i| (i.1, i.2)).collect();
        f.blocks = vec![[[0.; 6]; 6]; blocks as usize];
        f
    }

    /// How many products of two blocks it takes to work it through.
    pub fn cost(&self) -> i64 {
        self.nodes.windows(2).map(|w| {
            let (wide, rows) = (i64::from(w[0].wide), i64::from(w[1].rows - w[0].rows));
            (0..wide).map(|c| (rows - c) * (rows - c + 1) / 2).sum::<i64>()
        }).sum()
    }

    /// Work it through: once, before use.
    pub fn work(&mut self) {
        for at in 0..self.nodes.len() - 1 {
            let (node, next) = (self.nodes[at], self.nodes[at + 1]);
            let wide = node.wide as usize;
            let (before, own) = self.blocks.split_at_mut(node.blocks as usize);
            let own = &mut own[..(next.blocks - node.blocks) as usize];
            let rows = &self.rows[node.rows as usize..next.rows as usize];
            for &(k, from) in &self.reach[node.reach as usize..next.reach as usize] {
                let (by, end) = (self.nodes[k as usize], self.nodes[k as usize + 1]);
                let theirs = &self.rows[(by.rows + from) as usize..end.rows as usize];
                let w = by.wide as usize;
                let lie = &before[by.blocks as usize + from as usize * w..end.blocks as usize];
                let cols = theirs.iter().take_while(|&&r| r < next.first).count();
                let mut at = 0;
                for (y, &row) in theirs.iter().enumerate() {
                    while rows[at] != row { at += 1; }
                    let to = &mut own[at * wide..][..wide];
                    let a = &lie[y * w..][..w];
                    for (x, &col) in theirs[..cols.min(y + 1)].iter().enumerate() {
                        minus(&mut to[(col - node.first) as usize], a, &lie[x * w..][..w]);
                    }
                }
            }
            for c in 0..wide {
                let (top, under) = own.split_at_mut((c + 1) * wide);
                let (l, end) = top[c * wide..].split_at_mut(c);
                minus(&mut end[0], l, l);
                root(&mut end[0]);
                for row in under.chunks_exact_mut(wide) {
                    let (a, b) = row.split_at_mut(c);
                    minus(&mut b[0], a, l);
                    over(&mut b[0], &end[0]);
                }
            }
        }
    }

    /// From what pushes and turns each part to how far each has moved and turned.
    pub fn settle(&self, load: &mut [V6]) {
        let mut x: Vec<V6> = self.order.iter().map(|&i| load[i as usize]).collect();
        for w in self.nodes.windows(2) {
            let (n, wide) = (w[0], w[0].wide as usize);
            let rows = &self.rows[n.rows as usize..w[1].rows as usize];
            let (own, later) = x[n.first as usize..].split_at_mut(wide);
            for (r, row) in self.blocks[n.blocks as usize..w[1].blocks as usize].chunks_exact(wide).enumerate() {
                let mut y = if r < wide { own[r] } else { later[(rows[r] - n.first) as usize - wide] };
                for (m, z) in row[..r.min(wide)].iter().zip(&*own) {
                    for (col, by) in m.iter().zip(z) {
                        for (t, l) in y.iter_mut().zip(col) { *t -= l * by; }
                    }
                }
                if r < wide {
                    let l = &row[r];
                    for j in 0..6 {
                        y[j] /= l[j][j];
                        for k in j + 1..6 { y[k] -= l[j][k] * y[j]; }
                    }
                    own[r] = y;
                } else {
                    later[(rows[r] - n.first) as usize - wide] = y;
                }
            }
        }
        for w in self.nodes.windows(2).rev() {
            let (n, wide) = (w[0], w[0].wide as usize);
            let rows = &self.rows[n.rows as usize..w[1].rows as usize];
            let (own, later) = x[n.first as usize..].split_at_mut(wide);
            for (r, row) in self.blocks[n.blocks as usize..w[1].blocks as usize].chunks_exact(wide).enumerate().rev() {
                let z = if r < wide {
                    let (l, mut y) = (&row[r], own[r]);
                    for j in (0..6).rev() {
                        for k in j + 1..6 { y[j] -= l[j][k] * y[k]; }
                        y[j] /= l[j][j];
                    }
                    own[r] = y;
                    y
                } else {
                    later[(rows[r] - n.first) as usize - wide]
                };
                for (m, y) in row[..r.min(wide)].iter().zip(&mut *own) {
                    for (t, col) in y.iter_mut().zip(m) {
                        *t -= col.iter().zip(&z).map(|(a, b)| a * b).sum::<f64>();
                    }
                }
            }
        }
        for (&i, x) in self.order.iter().zip(x) { load[i as usize] = x; }
    }
}

/// to = l, where l lᵀ was `to`.
fn root(to: &mut M6) {
    for j in 0..6 {
        for k in 0..j {
            let x = to[k][j];
            for i in j..6 { to[j][i] -= to[k][i] * x; }
        }
        let d = 1. / to[j][j].max(1e-12).sqrt();
        for x in &mut to[j][j..] { *x *= d; }
    }
}

/// to = m, where m lᵀ was `to`.
fn over(to: &mut M6, l: &M6) {
    for j in 0..6 {
        for k in 0..j {
            let (x, col) = (l[k][j], to[k]);
            for (y, z) in to[j].iter_mut().zip(col) { *y -= x * z; }
        }
        let d = 1. / l[j][j];
        for y in &mut to[j] { *y *= d; }
    }
}

/// to -= a bᵀ, for all the blocks of two rows.
#[inline]
fn minus(to: &mut M6, a: &[M6], b: &[M6]) {
    let mut out = *to;
    for (a, b) in a.as_flattened().iter().zip(b.as_flattened()) {
        for (col, by) in out.iter_mut().zip(b) {
            for (x, y) in col.iter_mut().zip(a) { *x = (-*y).mul_add(*by, *x); }
        }
    }
    *to = out;
}
