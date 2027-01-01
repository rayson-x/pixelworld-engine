//! What a wind takes along out of a fire: glowing bits of what the burning stuff leaves. They fly as all that is light and
//! loose does, come down further on, and where that is dry and thin it is on fire. So a fire gets over a road, or a wall.

use crate::place::{breath, lights, Place};
use crate::spray::{number, Spray};
use crate::stuff::{Phase, StuffId, Table, NONE};
use crate::World;

/// Of each square metre that burns so many bits go in a second, for as much air again as a fire gets on a mild day; what is
/// larger than so many square metres counts as that. No more than so many are in the air at once.
const OFTEN: f32 = 0.6;
const LARGE: f32 = 3.;
const MOST: usize = 48;
/// Kilograms of the smallest and the largest, and how fast they go up with the hot air, metres a second.
const SIZES: [f32; 2] = [0.002, 0.008];
const RISES: f32 = 3.5;
/// A bit lies so many metres thick where it comes down, and gives that so much of its heat before it is out. Wetter than
/// that nothing catches from it.
const FLAT: f32 = 0.004;
const GIVES: f32 = 0.25;
const DRY: f32 = 0.3;

/// What is left of a stuff where it burns, if that is anything solid.
fn leaves(t: &Table, stuff: StuffId) -> StuffId {
    if stuff == NONE { return NONE; }
    t.get(stuff).lines.iter().find(|l| l.over && l.heat > 0. && t.get(l.into).phase == Phase::Solid).map_or(NONE, |l| l.into)
}

/// Something glowing comes down on a place that can burn: enough of its heat in one spot, and that is alight.
pub(crate) fn kindles(t: &Table, p: &mut Spray, on: &mut Place) {
    let s = t.get(p.stuff);
    if on.is_empty() || on.burn > 0. || p.temp < on.temp + 100. || on.wet(t) > DRY { return; }
    let Some((needs, _)) = lights(t, on.stuff, on.temp) else { return };
    let (over, kj) = (p.kg / (s.density * FLAT), GIVES * p.kg * s.heat * (p.temp - on.temp));
    if kj < needs * over { return; }
    p.temp -= GIVES * (p.temp - on.temp);
    on.heat_patch(t, kj, over);
}

impl World {
    /// The bits that leave the fires in this tick.
    pub(crate) fn sparks(&mut self, dt: f32) {
        let World { table: t, ground: g, air, flames, spray, .. } = self;
        let mut up = spray.iter().filter(|p| p.temp > 400. && p.kg <= SIZES[1]).count();
        for (k, f) in flames.iter().enumerate() {
            if up >= MOST { return; }
            if f.still || f.burn < 0.1 { continue; }
            let Some(i) = g.at(f.at[0], f.at[2]) else { continue };
            let more = breath(air.speed_at(i)) - 1.;
            if more <= 0. { continue; }
            let dice = number(i ^ (self.ticks as usize) << 9, k);
            let own = |by: u32| (dice.rotate_left(by) >> 16) as f32 / 65536.;
            if own(0) > OFTEN * more * f.burn * f.area.min(LARGE) * dt { continue; }
            let stuff = leaves(t, f.of);
            if stuff == NONE { continue; }
            let (x, z) = air.wind_at(i);
            let at = [f.at[0] + (own(5) - 0.5) * f.reach, f.at[1] + 0.2 + own(9) * f.reach, f.at[2] + (own(13) - 0.5) * f.reach];
            let vel = [0.5 * x + own(17) - 0.5, RISES * (0.5 + own(21)), 0.5 * z + own(25) - 0.5];
            spray.push(Spray { at, vel, kg: SIZES[0] + own(3) * (SIZES[1] - SIZES[0]), stuff, temp: 0.95 * f.temp, wet: 0., seed: dice });
            up += 1;
        }
    }
}
