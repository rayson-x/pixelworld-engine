//! What the world looks like from outside: pictures of the ground, one number per cell and channel. Nothing else packs
//! them. Cells lie row by row, and each has four channels:
//!
//!   height  R metres, without the ice on it
//!           G stuff of the soil; 0.125 more: loose earth on top; 0.25 more: it ends on the face of a cut
//!           B stuff of the cover     A stuff of the pool
//!   cover   R how thick, 0..1        G how hard it burns     B wet     A charred
//!   pool    R metres deep, ice and all     G °C     B the share of it that is ice; below 0: it has set and is no ice
//!           A metres of snow; below 0: on what stands over the ground
//!   soil    R wet     G °C     B straw in it; below 0: mud, 1 is 0.15 m deep     A charge
//!   air     R °C      G smoke  B damp, of all it can hold    A glow of flames
//!   wind    R, G metres a second along x, z     B how gusty     A how far plants lie over along z
//!   flow    R, G how the water goes along x, z  B how much of the sky it sees
//!           A what swims on it: its stuff, and after the point how thick, 1 is 3 cm
//!   plant   R how green     G stuff of the litter    B kilograms of it a square metre    A how far plants lie over along x
//!   caves   R 1: a hollow comes out here; 2 more: a hand holds it up     G daylight in it     B, A hollow from, to, metres
//!
//! Besides these there are `seam` and `seams`, the cuts in the ground (`World::seams`), `ride` and `rides`, the plants that
//! went off with their ground (`World::rides`), and `print`, what is pressed into the snow, finer than a cell (`drift`).

use crate::air::holds;
use crate::pace::{AIR, LAND, WATER};
use crate::stuff::Phase;
use crate::World;

/// The pictures `paint` can fill.
pub const PICTURES: [&str; 9] = ["height", "cover", "pool", "soil", "air", "wind", "flow", "plant", "caves"];
/// Kilograms of it a square metre of thick grass leaves.
const SWARD: f32 = 0.5;
/// Rows of the table of cuts in the ground.
pub const SEAMS: usize = 256;

impl World {
    /// The cuts blades left in the ground. A byte a cell and channel: the numbers of up to four that run
    /// through it, from 1, the newest first. Two texels of four a cut, by number less one: its plane (which way
    /// it faces, how far along that from nought), and its middle and how far from there it reaches: less than nought
    /// as long as the blade still stands in the water there and holds it apart.
    pub fn seams(&self, cells: &mut Vec<u8>, table: &mut Vec<f32>) {
        let (list, on, _) = self.ground.seams();
        let ([w, h], squares) = (self.chart(), self.ground.squares());
        cells.clear();
        cells.resize(w * h * 4, 0);
        for (&i, ids) in on {
            if !self.shows(squares.of(i)) { continue; }
            let i = self.spot(i);
            cells[i * 4..i * 4 + 4].copy_from_slice(ids);
        }
        table.clear();
        table.resize(SEAMS * 8, 0.);
        for (s, row) in list.iter().zip(table.chunks_exact_mut(8)) {
            let (n, p) = (s.normal, s.at);
            let stands = self.strokes.iter().any(|b| !b.wet.is_empty() && b.at.to_array() == p && b.n.to_array() == n);
            row.copy_from_slice(&[n[0], n[1], n[2], n[0] * p[0] + n[1] * p[1] + n[2] * p[2], p[0], p[1], p[2], if stands { -s.radius } else { s.radius }]);
        }
    }

    /// Fill `out` (cells × 4 numbers, row by row, r g b a) with one picture of the ground.
    /// Returns false for a name that is not in `PICTURES`.
    pub fn paint(&self, name: &str, out: &mut [f32]) -> bool {
        self.paint_in(name, 0..self.ground.w * self.ground.h, |i, pixel| out[i * 4..i * 4 + 4].copy_from_slice(&pixel))
    }

    /// The last step of motion in which each square (`squares::SQUARE` columns wide, row by row) may have come to look
    /// another way in that picture. Whoever painted a square in that step or later has it as it is. Wind blows and changes
    /// over all of the ground at once: when `wind_key` does, every square is another in "wind".
    pub fn changes(&self, name: &str) -> impl Iterator<Item = u64> + '_ {
        let parts: &[usize] = match name {
            "height" | "flow" => &[LAND, WATER],
            "pool" => &[WATER],
            "air" => &[AIR],
            "wind" => &[LAND, AIR],
            _ => &[LAND],
        };
        (0..self.pace.changed[LAND].len()).map(move |s| parts.iter().map(|&part| self.pace.changed[part][s]).max().unwrap())
    }

    /// The middle of a square that lies from so low to so high, and how far from there it reaches.
    pub fn square(&self, square: usize, [low, high]: [f32; 2]) -> ([f32; 3], f32) {
        let ([x, z], cell) = (self.ground.squares().span(square), self.ground.cell);
        let half = [x.len() as f32 * 0.5 * cell, (high - low) * 0.5, z.len() as f32 * 0.5 * cell];
        let at = [x.start as f32 * cell + half[0], low + half[1], z.start as f32 * cell + half[2]];
        (at, half.iter().map(|a| a * a).sum::<f32>().sqrt())
    }

    /// The columns of one square.
    pub fn columns(&self, square: usize) -> impl Iterator<Item = usize> {
        self.ground.squares().rows(square).flatten()
    }

    /// The same for some of the columns, each handed to `put` with its number.
    pub fn paint_in(&self, name: &str, over: impl Iterator<Item = usize>, put: impl FnMut(usize, [f32; 4])) -> bool {
        /// Each picture has a loop of its own: a call for every cell would cost more than the cell.
        fn each(over: impl Iterator<Item = usize>, mut put: impl FnMut(usize, [f32; 4]), cell: impl Fn(usize) -> [f32; 4]) {
            over.for_each(|i| put(i, cell(i)));
        }
        let (g, a, t) = (&self.ground, &self.air, &self.table);
        let area = g.area();
        match name {
            // The water surface is drawn as height + pool. The frozen
            // part already supports weight but must be drawn only once.
            "height" => { let held = self.isle_shown(); each(over, put, |i| {
                // An eighth more: loose lies on top there, put down by what came up or broke. A quarter more: the
                // column ends on the face of a cut, and is as flat as that.
                let loose = g.cover[i].mass > 0. && crate::terrain::grain(t, g.cover[i].stuff) || g.stirred(t, i);
                let mark = if loose { 0.125 } else { 0. } + if g.bare().contains(&i) { 0.25 } else { 0. };
                let more = if held != 0. && g.land.hung.contains_key(&i) { held } else { 0. };
                // Earth that runs down over a wall is there for a blink: the wall is seen as it is.
                [g.height[i] - g.passing(t, i) - g.ice(i) + more, g.seen_as(t, i) as f32 + mark, g.cover[i].stuff as f32, g.pool[i].stuff as f32]
            }) }
            "cover" => each(over, put, |i| {
                let c = &g.cover[i];
                // Where the ground itself still burns it has not burnt out, whatever lies on it.
                [g.thick(t, i), c.burn.max(g.blazes(i)), c.wet(t).min(1.0), g.charred(t, i) * (1. - g.soil[i].burn)]
            }),
            "pool" => each(over, put, |i| {
                let p = &g.pool[i];
                let ice = g.ice(i);
                let deep = g.depth(t, i);
                let depth = deep + ice;
                // Less than nought: it has set, but it is no ice.
                let frozen = if depth > 0. { ice / depth * if g.hardened(i) { -1. } else { 1. } } else { 0. };
                // What lies on the ground in a blanket, or less than nought: on what stands over it. Where there is both, the more.
                let (lies, over) = (g.drifted(t, i), g.capped(t, i));
                // What stands in the water lifts it, or is higher than it and has it lapping all round.
                [depth + g.lifts(t, i), p.temp, frozen, if lies >= over { lies } else { -over }]
            }),
            "soil" => each(over, put, |i| {
                let (s, c) = (&g.soil[i], &g.cover[i]);
                // What grew there and was torn or buried lies in it as straw: how much of a full sward.
                let straw = if c.mass <= 0. || t.get(c.stuff).phase == Phase::Plant || crate::terrain::grain(t, c.stuff) { 0. } else { c.mass / (SWARD * area) };
                // Less than nought: it is mud, and how deep.
                let mud = (g.mud(t, i) / 0.15).min(1.);
                [s.wet(t).min(1.0), s.temp, if mud > 0. { -mud } else { straw.min(1.) }, g.charge(i).min(1.0)]
            }),
            "air" => each(over, put, |i| [a.temp[i], a.smoke[i], a.vapor[i] / holds(a.temp[i]), a.glow[i]]),
            "wind" => each(over, put, |i| {
                let (x, z) = a.wind_at(i);
                [x, z, a.gust, g.lie[i][1]]
            }),
            "flow" => each(over, put, |i| {
                let (x, z) = g.flow(t, i);
                // What swims on it: which stuff, and how thick.
                [x, z, g.open[i], g.film(i)]
            }),
            "plant" => each(over, put, |i| {
                let (lying, kg, _) = g.litter(t, i);
                [g.green[i], lying as f32, kg / area, g.lie[i][0]]
            }),
            // Where a hollow comes out between this column and the next three the plain surface is not drawn, and 2 more
            // where a hand holds the column up; how much daylight gets into the hollows of it; and from where to where it
            // is hollow by an opening.
            "caves" => each(over, put, |i| {
                let (lo, hi) = g.opening(i);
                [if g.mouth(i) { 1. } else { 0. } + if g.land.hung.contains_key(&i) { 2. } else { 0. }, g.lit(i), lo, hi]
            }),
            _ => return false,
        }
        true
    }
}
