//! Four full interior liquid faces in the same order as Water::drive.
//! At a shore, on an edge or under a field the caller uses the scalar path.
use super::*;
use std::arch::aarch64::*;

impl Square {
    // Same order and ownership as edges(), including the optional
    // last face in each direction when the next square sleeps.
    #[inline(always)]
    pub(super) fn groups(&self, wide: usize, mut f: impl FnMut(usize, usize, [bool; 2], usize)) {
        let [w, h] = self.all;
        for z in self.z[0]..self.z[1] + self.far[1] as usize {
            let start = (z + 1) * wide + 1;
            if z < self.z[1] {
                let end = self.x[1] + self.far[0] as usize;
                for x in (self.x[0]..end).step_by(4) {
                    let n = (end - x).min(4);
                    f(0, start + x, [x == 0, x + n - 1 == w], n);
                }
            }
            for x in (self.x[0]..self.x[1]).step_by(4) {
                f(1, start + x, [z == 0, z == h], (self.x[1] - x).min(4));
            }
        }
    }
}

// SAFETY: the entire module is built only for an AArch64 target
// with NEON enabled. The arithmetic intrinsics need no other feature.
#[derive(Clone, Copy)]
struct V(float32x4_t);
macro_rules! op {
    ($trait:ident, $name:ident, $intrinsic:ident) => {
        impl std::ops::$trait for V {
            type Output = V;
            #[inline(always)]
            fn $name(self, b: V) -> V {
                V(unsafe { $intrinsic(self.0, b.0) })
            }
        }
    };
}
op!(Add, add, vaddq_f32);
op!(Sub, sub, vsubq_f32);
op!(Mul, mul, vmulq_f32);
op!(Div, div, vdivq_f32);

#[inline(always)]
fn q(x: f32) -> V {
    V(unsafe { vdupq_n_f32(x) })
}

impl V {
    #[inline(always)]
    fn sqrt(self) -> Self {
        V(unsafe { vsqrtq_f32(self.0) })
    }
    #[inline(always)]
    fn abs(self) -> Self {
        V(unsafe { vabsq_f32(self.0) })
    }
    #[inline(always)]
    fn neg(self) -> Self {
        V(unsafe { vnegq_f32(self.0) })
    }
    #[inline(always)]
    fn min(self, b: V) -> Self {
        V(unsafe { vminq_f32(self.0, b.0) })
    }
    #[inline(always)]
    fn max(self, b: V) -> Self {
        V(unsafe { vmaxq_f32(self.0, b.0) })
    }
    #[inline(always)]
    fn high(self) -> f32 {
        unsafe { vmaxvq_f32(self.0) }
    }
    #[inline(always)]
    fn low(self) -> f32 {
        unsafe { vminvq_f32(self.0) }
    }
    #[inline(always)]
    fn gt(self, b: V, yes: V, no: V) -> V {
        V(unsafe { vbslq_f32(vcgtq_f32(self.0, b.0), yes.0, no.0) })
    }
    #[inline(always)]
    fn eddy(self) -> V {
        V(unsafe { vbslq_f32(vceqq_f32(self.0, q(0.).0), q(0.).0, q(EDDY).0) })
    }
    #[inline(always)]
    fn array(self) -> [f32; 4] {
        let mut a = [0.; 4];
        // SAFETY: the destination holds exactly four contiguous f32.
        unsafe {
            vst1q_f32(a.as_mut_ptr(), self.0);
        }
        a
    }
}

#[inline(always)]
fn gather(w: &[Wet], get: impl Fn(&Wet) -> f32) -> V {
    let a = [get(&w[0]), get(&w[1]), get(&w[2]), get(&w[3])];
    // SAFETY: all four elements are initialized, no alignment beyond f32.
    V(unsafe { vld1q_f32(a.as_ptr()) })
}

// In the staggered grid the two components are interleaved. One load
// returns four consecutive speeds along this direction and four across.
#[inline(always)]
fn pair<const K: usize>(bank: &[[f32; 2]], c: usize) -> [V; 2] {
    let span = &bank[c..c + 4];
    // SAFETY: each array contains two consecutive f32 with no padding.
    // The checked span holds exactly the eight f32 that ld2 reads.
    let b = unsafe { vld2q_f32(span.as_ptr().cast::<f32>()) };
    if K == 0 {
        [V(b.0), V(b.1)]
    } else {
        [V(b.1), V(b.0)]
    }
}

// Keep every operation and each intermediate rounding in scalar order.
// There is no reciprocal estimate, fused multiply-add or reduction of
// contributions from different edges. Only non-negative maxima commute.
#[inline(always)]
pub(super) fn solve<const K: usize>(
    c: usize,
    wide: usize,
    wet: &[Wet],
    speed: &[[f32; 2]],
    went: &[[f32; 2]],
    per: f32,
    one: f32,
    went_so: f32,
    dt: f32,
    wave: f32,
) -> Option<([f32; 4], f32, f32)> {
    let (on, side) = if K == 0 { (1, wide) } else { (wide, 1) };
    let (a, b) = (&wet[c - on..c - on + 4], &wet[c..c + 4]);
    if a[0].kind == NONE || b[0].kind == NONE {
        return None;
    }
    let diff = (a[0].kind ^ b[0].kind) | (a[1].kind ^ b[1].kind) | (a[2].kind ^ b[2].kind) | (a[3].kind ^ b[3].kind);
    if diff != 0 {
        return None;
    }

    let (zero, unit) = (q(0.), q(1.));
    let (ba, bb) = (gather(a, |p| p.bed), gather(b, |p| p.bed));
    let (da, db) = (gather(a, |p| p.deep), gather(b, |p| p.deep));
    let (la, lb, brink) = (ba + da, bb + db, ba.max(bb));
    let [was, cross] = pair::<K>(speed, c);
    let level = was.gt(zero, la, zero.gt(was, lb, la.max(lb)));
    let deep = level - brink - q(FILM);
    if !(deep.low() > 0.) {
        return None;
    }

    let (over, under) = ((la - brink).max(zero), (lb - brink).max(zero));
    let (step, slope) = ((over - under) * q(per), (la - lb) * q(per));
    let slope = slope / (unit + slope * slope);
    let gravity = q(9.81);
    let crest = gravity * over.max(under);
    let falls = slope.abs().gt(step.abs(), gravity * slope, gravity * step);

    let [u0, t0] = pair::<K>(speed, c - on);
    let [u1, _] = pair::<K>(speed, c + on);
    let [u2, _] = pair::<K>(speed, c - side);
    let [u3, t3] = pair::<K>(speed, c + side);
    let [_, t4] = pair::<K>(speed, c - on + side);
    let across = cross.abs().max(t0.abs()).max(t3.abs()).max(t4.abs());
    let left = (q(COURANT * one) - was.abs() - across).max(q(LEFT * one));
    let drive = (q(0.5) * left * left / crest).min(unit) * (falls + zero) + zero;

    let [along, trans] = pair::<K>(went, c);
    let [before, before_t] = pair::<K>(went, c - on);
    let [after, _] = pair::<K>(went, c + on);
    let [_, prev_t] = pair::<K>(went, c - on + side);
    let [_, next_t] = pair::<K>(went, c + side);
    let carried = |a: V, b: V, scale: f32| (q(scale) * (a + b)).max(zero) * q(went_so);
    let h0 = carried(before, along, 0.5);
    let h1 = carried(along, after, -0.5);
    let h2 = carried(before_t, trans, 0.5);
    let h3 = carried(prev_t, next_t, -0.5);
    let part = unit / (q(0.5) * (da + db)).max(h0 + h1 + h2 + h3);
    let flow = |v: V, h: V, u: V| v + (h * part + u.eddy()) * (u - was);
    let v = flow(was, h0, u0);
    let v = flow(v, h1, u1);
    let v = flow(v, h2, u2);
    let v = flow(v, h3, u3);
    let v = (v + drive * q(dt)) / (unit + q(CALM * dt) / (unit + was * was / q(IDLE * IDLE)));
    let hold = gather(a, |p| p.hold).max(gather(b, |p| p.hold)) * (unit + q(ROUGH) / deep.sqrt()) / deep;
    let v = q(2.) * v / (unit + (unit + q(4. * dt) * hold * v.abs()).sqrt());
    let swift = (q(SWIFT * one) - across).max(q(0.5 * SWIFT * one));
    let v = v.max(swift.neg()).min(swift);
    let peak = (v.abs() + across + (q(2.) * crest).sqrt().min(q(wave))).high();
    if !peak.is_finite() {
        return None;
    }
    Some((v.array(), v.abs().high(), peak))
}
