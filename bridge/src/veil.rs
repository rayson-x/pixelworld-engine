//! How much of what hangs in the air the eye is shown. Each cube of it is drawn as a puff far wider than itself, so a few
//! metres of it behind one another would be a wall. Here that is added up along the eye, and where it is too much only some
//! of them are left, larger, so that the lumps of it are seen and what is behind it too.

use godot::prelude::*;
use world::gas::{Seen, SIDE};

/// The part of what is behind it that it hides at the most: what goes up, and what lies on the ground.
const HIDES: [f32; 2] = [0.66, 0.85];
/// How often a full cube hides what is behind it, drawn as gas.gdshader does it; a cube so full already does.
const LAYERS: f32 = 1.45;
const THIN: f32 = 0.3;
/// The widest it is drawn, and how much less of each is seen for more of them.
const GROWS: f32 = 0.7;
const MORE: f32 = 2.2;

/// For each of them how many times as wide it is to be drawn, and how much of it is to be seen, 0..1.
pub fn through(all: &[Seen], toward: Vector3) -> Vec<(f32, f32)> {
    let side = toward.cross(Vector3::UP).try_normalized().unwrap_or(Vector3::RIGHT);
    let up = side.cross(toward).normalized();
    let spot = |s: &Seen| {
        let at = Vector3::from_array(s.at);
        [(side.dot(at) / SIDE).floor() as i32, (up.dot(at) / SIDE).floor() as i32]
    };
    let spots: Vec<[i32; 2]> = all.iter().map(spot).collect();
    let low = [0, 1].map(|k| spots.iter().map(|s| s[k]).min().unwrap_or(0) - 1);
    let wide = [0, 1].map(|k| (spots.iter().map(|s| s[k]).max().unwrap_or(0) - low[k] + 2) as usize);
    let of = |s: &[i32; 2]| (s[1] - low[1]) as usize * wide[0] + (s[0] - low[0]) as usize;
    let mut deep = vec![0f32; wide[0] * wide[1]];
    for (s, spot) in all.iter().zip(&spots) {
        if s.burn > 0.05 { continue; }
        let full = s.full.min(1.);
        let size = 1.05 + 0.7 * full.sqrt();
        let t = (full / THIN).min(1.);
        deep[of(spot)] += LAYERS * size * size * t * t * (3. - 2. * t) * (1. - 0.65 * s.lies);
    }
    all.iter().zip(&spots).map(|(s, spot)| {
        if s.burn > 0.05 { return (1., 1.); }
        let i = of(spot);
        let about: f32 = [i - wide[0], i, i + wide[0]].iter().map(|&m| deep[m - 1] + deep[m] + deep[m + 1]).sum::<f32>() / 9.;
        let most = -(1. - (HIDES[0] + (HIDES[1] - HIDES[0]) * s.lies)).ln();
        let part = if about < 0.01 { 1. } else { most * (1. - (-about / most).exp()) / about };
        let grown = 1. + GROWS * (1. - part);
        let keeps = (MORE * part / (grown * grown)).min(1.);
        // Always the same ones of them, each coming and going by and by.
        let dice = s.at.iter().fold(0x9e37_79b9u32, |h, v| (h ^ (v / SIDE).floor() as i32 as u32).wrapping_mul(0x85eb_ca6b).rotate_left(13));
        let dice = (dice ^ dice >> 15) as f32 / u32::MAX as f32;
        let on = if keeps >= 1. { 1. } else { ((1.15 * keeps - dice) / (0.3 * keeps)).clamp(0., 1.) };
        (grown, on * part / (grown * grown * keeps))
    }).collect()
}
