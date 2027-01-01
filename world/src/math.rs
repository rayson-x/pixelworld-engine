//! Use the same operations on ARM and x86, including for scene inputs.
//! Rapier uses libm too (enhanced-determinism).
pub use libm::{acosf as acos, atan2f as atan2, cbrtf as cbrt, cosf as cos, expf as exp, exp2f as exp2, hypotf as hypot, log10f as log10, powf, sincosf as sin_cos, sinf as sin};

#[inline]
pub fn square<T: Copy + std::ops::Mul<Output = T>>(x: T) -> T {
    x * x
}

#[inline]
pub fn cube(x: f32) -> f32 {
    x * x * x
}

#[inline]
pub fn eighth(x: f32) -> f32 {
    square(square(square(x)))
}
