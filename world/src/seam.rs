//! What a blade leaves in the ground it runs through: one straight cut, no thicker than the blade. The ground
//! keeps its height. The cut is a record of its own, which the picture draws as a line, and it closes as its
//! stuff does: sand runs into it, wet soil swells shut, stone and ice keep it. What flows stands apart as long as
//! the cut has not let go, and comes back by itself: water, and fire. Where the plane only skims the ground, it
//! mows. All of it is paid from what the blade has left.
use crate::cuts::Cut;
use crate::ground::{Ground, FILM};
use crate::stuff::{Phase, NONE};
use crate::terrain::OWN;
use crate::{Event, What, World, BUCKET};
use rapier3d::math::Vector as V;
use std::collections::{BTreeMap, BTreeSet};

/// Metres a blade goes into the ground in the middle of its stroke, at the most.
const DEEP: f32 = 0.4;
/// Metres a plant stands when it is full grown.
pub(crate) const STALK: f32 = 0.4;
/// Under this slope against the ground the blade skims it: a line there would only follow every bump.
const SKIM: f32 = 0.35;
/// The share of the water on the line that stands aside, and what flies up from it as a sheet of drops.
const ASIDE: f32 = 0.92;
const FLIES: f32 = 0.02;
/// Seconds a dry stuff of a kilonewton a square metre keeps a cut; it goes up with the square of its strength.
/// Five seconds for sand, three minutes for soil, and stone keeps it for good.
const KEEPS: f32 = 0.2;
/// Metres the ground has to rise or sink for a cut in it to be gone.
const GONE: f32 = 0.03;
/// Cuts there are at once: each has a number of its own that fits in a byte. The oldest makes room.
const MOST: usize = 255;

/// One cut in the ground: where its plane met it, as far as the blade got.
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Seam {
    pub at: [f32; 3],
    pub normal: [f32; 3],
    pub radius: f32,
    /// Metres it goes down in the middle.
    pub deep: f32,
    /// The step of motion it was made in.
    pub born: u64,
}

#[derive(Default, Clone, serde::Serialize, serde::Deserialize)]
pub(crate) struct Seams {
    pub list: Vec<Seam>,
    next: usize,
    /// For every column a cut runs through, the numbers of up to four of them, from 1.
    pub cells: BTreeMap<usize, [u8; 4]>,
    /// The columns that end on a cut since what lay on it is gone: flat as the blade left them.
    pub bare: BTreeSet<usize>,
    /// Goes up whenever there is something else to draw.
    pub turn: u32,
}

impl Seams {
    fn add(&mut self, seam: Seam, cells: impl Iterator<Item = usize>) {
        let k = self.next;
        self.next = (k + 1) % MOST;
        if k < self.list.len() {
            let old = k as u8 + 1;
            for ids in self.cells.values_mut() {
                ids.iter_mut().filter(|i| **i == old).for_each(|i| *i = 0);
                ids.sort_unstable_by(|a, b| b.cmp(a));
            }
            self.cells.retain(|_, ids| ids[0] != 0);
            self.list[k] = seam;
        } else {
            self.list.push(seam);
        }
        for i in cells {
            let ids = self.cells.entry(i).or_default();
            // The newest in front; a fifth pushes the oldest out.
            ids.rotate_right(1);
            ids[0] = k as u8 + 1;
        }
        self.turn += 1;
    }

    /// The ground is another there.
    pub fn stir(&mut self, i: usize, dy: f32) {
        if dy.abs() > GONE {
            self.turn += self.cells.remove(&i).is_some() as u32;
            self.bare.remove(&i);
        }
    }

    /// What lay on the cut at `at` over these columns is off it.
    pub fn strip(&mut self, at: V, cells: impl Iterator<Item = usize>) {
        let Some(k) = self.list.iter().position(|s| V::from(s.at) == at) else { return };
        for i in cells {
            let ids = self.cells.entry(i).or_default();
            ids.rotate_right(1);
            ids[0] = k as u8 + 1;
            self.bare.insert(i);
        }
        self.turn += 1;
    }
}

impl Ground {
    /// The cuts in the ground, by number less one, and which of them run through a column.
    pub fn seams(&self) -> (&[Seam], &BTreeMap<usize, [u8; 4]>, u32) {
        (&self.land.seams.list, &self.land.seams.cells, self.land.seams.turn)
    }

    /// The columns whose top is the face of a cut.
    pub fn bare(&self) -> &BTreeSet<usize> {
        &self.land.seams.bare
    }
}

impl World {
    /// Mark the ground, mow what is skimmed, put out what burns on the line. Returns the columns whose water
    /// is to be held apart, each with the way off the line it goes.
    pub(crate) fn score(&mut self, at: V, n: V, radius: f32, out: &mut Cut) -> Vec<(usize, V)> {
        let mut wet = Vec::new();
        if at.x + radius < 0. || at.z + radius < 0. {
            return wet;
        }
        let (g, t) = (&self.ground, &self.table);
        let (w, h, cell, area) = (g.w, g.h, g.cell, g.area());
        let col = |x: f32, most: usize| ((x / cell).max(0.) as usize).min(most - 1);
        let (x0, x1) = (col(at.x - radius, w), col(at.x + radius, w));
        let (z0, z1) = (col(at.z - radius, h), col(at.z + radius, h));
        // How far off the plane the top of a column is, with the water on it.
        let over = |i: usize| g.depth(t, i);
        let top = |i: usize| V::from(g.center(i)) + V::Y * over(i) - at;
        let (mut line, mut marked, mut mown) = (Vec::new(), Vec::new(), Vec::new());
        for z in z0..=z1 {
            for x in x0..=x1 {
                let i = z * w + x;
                let p = top(i);
                let d = p.dot(n);
                let far = ((p.length_squared() - d * d).max(0.)).sqrt();
                if far > radius + cell {
                    continue;
                }
                let run = |a: usize, b: usize, cells: usize| (g.height[a] + over(a) - g.height[b] - over(b)) / (cell * cells.max(1) as f32);
                let (a, b, c, e) = (x.saturating_sub(1), (x + 1).min(w - 1), z.saturating_sub(1), (z + 1).min(h - 1));
                let slope = [run(z * w + b, z * w + a, b - a), run(e * w + x, c * w + x, e - c)];
                let off = V::new(n.x + n.y * slope[0], 0., n.z + n.y * slope[1]);
                let steep = off.length();
                // The line runs between two columns that lie on different sides of the plane, in the nearer.
                let through = (c..=e).any(|v| (a..=b).any(|u| top(v * w + u).dot(n) * d <= 0.));
                if through && steep > SKIM {
                    marked.push((far, i));
                    let nearer = g.beside(i).into_iter().flatten().any(|j| {
                        let e = top(j).dot(n);
                        e * d <= 0. && (d.abs(), i) < (e.abs(), j)
                    });
                    if far < radius && nearer {
                        line.push((far, i, off / steep * if d < 0. { -1. } else { 1. }));
                    }
                }
                let stalk = -d / n.y;
                if far < radius && t.get(g.cover[i].stuff).torn != NONE && stalk >= -0.05 && stalk < STALK * g.thick(t, i) && steep <= SKIM {
                    mown.push(i);
                }
            }
        }
        let g = &mut self.ground;
        for i in mown {
            let kj = t.get(g.cover[i].stuff).rigidity * area * g.thick(t, i);
            if kj > out.left {
                break;
            }
            (out.left, out.spent, out.mown) = (out.left - kj, out.spent + kj, out.mown + area);
            g.wither(i, t);
        }
        if line.is_empty() {
            return wet;
        }
        // From the middle outwards, as deep as the work lets it go.
        line.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let taper = |far: f32| (1. - (far / radius).min(1.).powi(2)).sqrt();
        let need = |g: &Ground, i: usize, far: f32| {
            let p = &g.pool[i];
            let sheet = t.get(if t.get(p.stuff).phase == Phase::Solid { p.stuff } else { p.ash_of }).rigidity;
            (OWN * t.get(g.soil[i].stuff).rigidity * DEEP * taper(far) + sheet * g.ice(i)) * cell
        };
        let whole: f32 = line.iter().map(|l| need(g, l.1, l.0)).sum();
        let share = (out.left / whole.max(1e-6)).min(1.);
        // Not enough for all of it: a shorter cut and a shallower one.
        let reach = radius * share.sqrt();
        let mut splash = Vec::new();
        for &(far, i, off) in line.iter().filter(|l| l.0 <= reach) {
            let kj = (need(g, i, far) * share.sqrt()).min(out.left);
            (out.left, out.spent, out.seam) = (out.left - kj, out.spent + kj, out.seam + cell);
            g.soil[i].add_heat(t, kj);
            // The flame on it is cut off from what it burns; what is hot beside it lights it again.
            g.cover[i].burn = 0.;
            if g.depth(t, i) > FILM && t.get(g.pool[i].stuff).phase == Phase::Liquid {
                wet.push((i, off));
                let p = &mut g.pool[i];
                let kg = p.mass * FLIES;
                p.mass -= kg;
                out.water += kg + p.mass * ASIDE;
                let from = V::from(g.center(i)) + V::Y * (g.depth(t, i) + 0.03) - off * (0.25 * cell);
                for k in 0..3 {
                    let up = V::Y * (1.6 + 1.1 * k as f32);
                    self.spray.push(crate::Spray { at: from.into(), vel: up.into(), kg: kg / 3., stuff: g.pool[i].stuff, temp: g.pool[i].temp, wet: 0., seed: crate::spray::number(i, k) });
                }
                splash.push(Event { what: What::Splash, at: from.into(), size: kg / BUCKET, stuff: g.pool[i].stuff });
            }
        }
        let every = splash.len().div_ceil(4).max(1);
        self.events.extend(splash.into_iter().step_by(every));
        let seam = Seam { at: at.into(), normal: n.into(), radius: reach, deep: DEEP * share.sqrt(), born: self.steps };
        self.ground.land.seams.add(seam, marked.iter().filter(|m| m.0 <= reach + cell).map(|m| m.1));
        self.hold_apart(&wet);
        wet
    }

    /// The blade stands in the water: what is on the line, and what runs back to it, goes to its sides.
    pub(crate) fn hold_apart(&mut self, wet: &[(usize, V)]) {
        let (g, t) = (&mut self.ground, &self.table);
        let cell = g.cell;
        for &(i, off) in wet {
            let depth = g.depth(t, i);
            let p = g.pool[i];
            if depth <= FILM || t.get(p.stuff).phase != Phase::Liquid {
                continue;
            }
            let kg = p.mass * ASIDE;
            let mid = V::from(g.center(i));
            for k in [1.5, 2.5] {
                let q = mid + off * (k * cell);
                // Nowhere to go to on that side: it stays.
                let Some(j) = g.at(q.x, q.z).filter(|&j| g.height[j] < g.height[i] + depth + 0.3) else { continue };
                g.pool[i].mass -= kg * 0.5;
                g.pour(t, j, p.stuff, kg * 0.5, p.temp);
            }
        }
    }

    /// Time closes what it can: sand runs back, soil swells and washes in, the sooner the wetter it is.
    pub(crate) fn mend(&mut self) {
        let _work = crate::trace::work(crate::trace::Ground, "mend", 0);
        let (g, t) = (&mut self.ground, &self.table);
        if g.land.seams.cells.is_empty() {
            return;
        }
        let now = self.steps;
        let list = &g.land.seams.list;
        let old = |id: u8| (now - list[id as usize - 1].born) as f32 * crate::bodies::STEP;
        let shut: Vec<usize> = g.land.seams.cells.iter().filter(|(&i, ids)| {
            let lasts = KEEPS * t.get(g.soil[i].stuff).strong.powi(2) * (1. - 0.8 * g.soil[i].wet(t).min(1.));
            // Not all at once along the whole of it.
            g.ice(i) <= 0. && old(ids[0]) > lasts * (0.7 + 0.6 * ((i * 7919 % 97) as f32 / 97.))
        }).map(|(&i, _)| i).collect();
        for i in shut {
            g.land.seams.cells.remove(&i);
            g.land.seams.turn += 1;
        }
    }
}
