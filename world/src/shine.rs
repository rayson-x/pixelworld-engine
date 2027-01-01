//! What is hot shines. Across a gap it warms whatever faces it, as far as nothing stands between the two: a bed of embers
//! dries the straw beside it and lights it in the end, an iron ball still red scorches the grass it lies in, and a wall
//! keeps all of that off. What touches it gets far more of that, where it does. Nothing here asks what something is: only
//! how hot it is, and how much of it there is to see.

use crate::charge::Site;
use crate::ground::Layer;
use crate::melts::TOUCHES;
use crate::place::shone;
use crate::squares::SQUARE;
use crate::things::{rotate, Thing, ThingId};
use crate::{World, TICK};
use rapier3d::math::Vector as V;
use std::f32::consts::PI;

/// °C. From here on something gives off several times what the sun does.
pub(crate) const GLOWS: f32 = 300.;
/// kJ a square metre gives off in a second, over the fourth power of how hot it is in kelvin.
const GIVES: f32 = 5.67e-11;
/// Metres along a side of the blocks in which all that glows is added up.
const BLOCK: f32 = 2.;
/// kJ on a square metre in a second that make a difference: no less than the sun brings.
const LEAST: f32 = 1.;
/// All that glows is added up anew after so many ticks, and what it shines on takes turns in them. When that is more than
/// so many in a tick, it takes longer.
const ROUND: usize = 10;
const TURNS: usize = 48;
/// Seconds that something has to glow for to bring anything as far as it can: what is shone on takes its time to get hot.
/// What only flares up, as grass does, lights nothing across a gap.
const SETTLES: f32 = 15.;
/// How many of the lights on something are looked at one by one, for what stands between: the brightest from there.
const LOOKS: usize = 4;
/// Of its area, what flat ground and what lies on it show from the side.
const EDGE: f32 = 0.2;
/// Metres that what grows or lies on the ground stands up.
const STANDS: f32 = 0.3;

fn gives(temp: f32) -> f32 {
    let kelvin = temp + 273.;
    GIVES * (kelvin * kelvin) * (kelvin * kelvin)
}

/// All that glows in one block of the world, as one.
struct Lamp {
    block: [i32; 3],
    at: V,
    /// Square metres it shows along x, y and z.
    shows: V,
    /// How hot it is, °C, and the kJ a square metre of it gives off in a second.
    temp: f32,
    gives: f32,
    /// How long it has been there, 0..1 (`SETTLES`).
    steady: f32,
    /// What it is made of: from where to where in `Shine::sites`.
    of: std::ops::Range<usize>,
    /// kJ that have gone out from it in this round.
    spent: f32,
}

impl Lamp {
    /// What part of all that there is to see from a point it takes up, 0..1.
    fn fills(&self, from: V) -> f32 {
        let way = self.at - from;
        let far = way.length().max(1e-3);
        let shows = self.shows.dot(way.abs()) / far;
        shows / (PI * far * far + shows)
    }

    /// kJ a second that it brings to a square metre there of something that gives off so much itself.
    fn brings(&self, from: V, own: f32) -> f32 {
        (self.gives - own).max(0.) * self.fills(from) * self.steady
    }

    /// Metres from which it makes a difference.
    fn reach(&self) -> f32 {
        (self.gives * self.steady * self.shows.length() / (PI * LEAST)).sqrt()
    }
}

/// What shines on something: kJ on a square metre in a second, from something so hot; the point that has the most of it;
/// and the lights it comes from, with how much of each gets there.
struct Light {
    gets: f32,
    temp: f32,
    at: V,
    from: [(usize, f32); LOOKS],
    /// So many times as much as the brightest give comes from all.
    more: f32,
}

#[derive(Clone, Copy)]
enum Takes {
    Thing(ThingId),
    /// Something that glows, for what touches it.
    By(ThingId),
    /// Columns in a square patch, by its first one.
    Patch(usize),
}

#[derive(Default)]
pub(crate) struct Shine {
    /// The squares of the ground where something glows.
    pub squares: Vec<bool>,
    lamps: Vec<Lamp>,
    /// What the lamps are made of, and what part of its lamp each is.
    sites: Vec<(Site, f32)>,
    /// What is near enough to one of them, and how far this round has come in that: so many in a tick, each for so many
    /// seconds.
    near: Vec<Takes>,
    next: usize,
    each: usize,
    time: f32,
    until: u64,
}

/// Square metres a thing shows along x, y and z.
fn shown(th: &Thing) -> V {
    [V::X, V::Y, V::Z].into_iter().zip(th.shape.fronts()).map(|(a, area)| V::from(rotate(th.rot, a.into())).abs() * area).sum()
}

impl World {
    /// Some of what is near something that glows has its turn.
    pub(crate) fn shine(&mut self) {
        let _work = crate::trace::work(crate::trace::Things, "shine", 0);
        if self.ticks >= self.shine.until {
            let were = self.dim();
            self.look_for_lights(&were);
        }
        if self.bodies.unsorted() { return; }
        for _ in 0..self.shine.each {
            let Some(&who) = self.shine.near.get(self.shine.next) else { break };
            self.shine.next += 1;
            match who {
                Takes::Thing(id) => self.shine_on(id),
                Takes::By(id) => self.touched_by(id),
                Takes::Patch(first) => self.shine_on_ground(first),
            }
        }
    }

    /// kJ that shine on a square metre in a second at a point, from all that glows about it and can be seen from there.
    /// The sun brings 1.2. Of 5 skin hurts at once, and of 8 what is dry catches fire. `who` stands there itself.
    pub fn glare(&self, at: [f32; 3], who: Option<ThingId>) -> f32 {
        self.light_on(who, self.sky.temp, |_| Some(at.into())).map_or(0., |light| light.gets)
    }

    /// What has gone out from what glowed comes off its own heat. Returns what glowed.
    fn dim(&mut self) -> Vec<Lamp> {
        let (lamps, sites) = (std::mem::take(&mut self.shine.lamps), std::mem::take(&mut self.shine.sites));
        for l in lamps.iter().filter(|l| l.spent > 0.) {
            let kj = l.spent.min(l.gives * 2. * l.shows.element_sum() * self.shine.time);
            for &(site, part) in &sites[l.of.clone()] {
                let Some(cap) = site.place(self).filter(|p| !p.is_empty()).map(|p| p.cap(&self.table)) else { continue };
                let mild = self.sky.temp;
                let p = site.place_mut(self).unwrap();
                p.temp -= (kj * part / cap).min(0.5 * (p.temp - mild).max(0.));
            }
        }
        lamps
    }

    /// Add up all that glows, block by block, and find what is near enough to it.
    fn look_for_lights(&mut self, were: &[Lamp]) {
        let World { table: t, ground: g, things, shine, ticks, .. } = self;
        let mut parts: Vec<([i32; 3], Site, V, V, f32)> = Vec::new();
        let mut glows = |site, at: V, shows: V, temp| {
            let block = (at / BLOCK).floor();
            parts.push(([block.x as i32, block.y as i32, block.z as i32], site, at, shows, gives(temp)));
        };
        for th in things.iter().filter(|th| th.place.temp > GLOWS) {
            let (spots, n) = th.spots(0.5 * BLOCK);
            let shows = shown(th) / n as f32;
            spots[..n].iter().for_each(|&at| glows(Site::Body(th.id), at.into(), shows, th.place.temp));
        }
        let squares = g.squares();
        shine.squares.resize(squares.all(), false);
        for i in (0..squares.all()).filter(|&at| shine.squares[at]).flat_map(|at| squares.rows(at)).flatten() {
            let layer = g.outer(t, i);
            let p = &g.layer(layer)[i];
            if p.temp > GLOWS {
                let (site, up) = match layer {
                    Layer::Pool => (Site::Pool(i), g.depth(t, i)),
                    Layer::Cover => (Site::Cover(i), 0.5 * STANDS),
                    Layer::Soil => (Site::Soil(i), 0.1),
                };
                glows(site, V::from(g.center(i)) + V::Y * up, V::new(EDGE, 1., EDGE) * g.area(), p.temp);
            }
        }
        parts.sort_by_key(|p| p.0);
        for block in parts.chunk_by(|a, b| a.0 == b.0) {
            let much = |p: &([i32; 3], Site, V, V, f32)| p.3.element_sum() * p.4;
            let (all, shows) = (block.iter().map(much).sum::<f32>(), block.iter().map(|p| p.3).sum::<V>());
            let (first, gives) = (shine.sites.len(), all / shows.element_sum());
            let was = were.binary_search_by_key(&block[0].0, |l| l.block).map_or(0., |k| were[k].steady);
            shine.sites.extend(block.iter().map(|p| (p.1, much(p) / all)));
            shine.lamps.push(Lamp {
                block: block[0].0,
                at: block.iter().map(|p| p.2 * (much(p) / all)).sum(),
                // What is in one block stands in its own light: from no side is there more of it than the block has.
                shows: shows.min(V::splat(BLOCK * BLOCK)),
                temp: (gives / GIVES).sqrt().sqrt() - 273.,
                gives,
                steady: was + (1. - was) * (1. - crate::math::exp(-shine.time / SETTLES)),
                of: first..shine.sites.len(),
                spent: 0.,
            });
        }

        // The ground they reach, patch by patch, and the things over it.
        shine.near.clear();
        shine.next = 0;
        if !shine.lamps.is_empty() {
            let n = patch(g.cell);
            let (w, h, side) = (g.w.div_ceil(n), g.h.div_ceil(n), n as f32 * g.cell);
            let on = |v: f32, most: usize| ((v / side).floor().max(0.) as usize).min(most - 1);
            let mut lit = vec![false; w * h];
            for l in &shine.lamps {
                let r = l.reach();
                for z in on(l.at.z - r, h)..=on(l.at.z + r, h) {
                    for x in on(l.at.x - r, w)..=on(l.at.x + r, w) {
                        let (dx, dz) = ((x as f32 + 0.5) * side - l.at.x, (z as f32 + 0.5) * side - l.at.z);
                        lit[z * w + x] |= dx * dx + dz * dz < r * r;
                    }
                }
            }
            // What lies on one square has its turn together, so that the square need not wake for each.
            let mut patches: Vec<usize> = (0..w * h).filter(|&k| lit[k]).map(|k| k / w * n * g.w + k % w * n).collect();
            patches.sort_by_key(|&i| (squares.of(i), i));
            shine.near.extend(patches.into_iter().map(Takes::Patch));
            for th in things.iter().filter(|th| th.place.burn <= 0. && g.at(th.pos[0], th.pos[2]).is_some()) {
                let e = th.extent();
                let near = (on(th.pos[2] - e[2], h)..=on(th.pos[2] + e[2], h)).any(|z| lit[z * w + on(th.pos[0] - e[0], w)..=z * w + on(th.pos[0] + e[0], w)].iter().any(|&lit| lit));
                if near { shine.near.push(Takes::Thing(th.id)); }
            }
            shine.near.extend(things.iter().filter(|th| th.place.temp > GLOWS).map(|th| Takes::By(th.id)));
        }
        let turns = shine.near.len().div_ceil(TURNS).max(ROUND);
        shine.each = shine.near.len().div_ceil(turns);
        shine.time = turns as f32 * TICK;
        shine.until = *ticks + turns as u64;
    }

    fn shine_on(&mut self, id: ThingId) {
        let Some(th) = self.things.get(id).filter(|th| th.place.burn <= 0.) else { return };
        let (mid, size) = (V::from(th.pos), th.shape.reach());
        // Its hottest part is what counts. Of something flat on the ground there is more to see from higher up.
        let point = |l: &Lamp| (l.at.distance(mid) < size + 3. * l.reach()).then(|| {
            let low = V::from(th.nearest(l.at.into()));
            let away = V::new(low.x - l.at.x, 0., low.z - l.at.z).length();
            let high = V::from(th.nearest((l.at + V::Y * (0.7 * away)).into()));
            if l.fills(high) > l.fills(low) { high } else { low }
        });
        let Some(light) = self.light_on(Some(id), th.place.temp, point) else { return };
        let World { table: t, things, shine, .. } = self;
        let th = things.get_mut(id).unwrap();
        // Where it will catch.
        th.hot = th.to_local(light.at.into());
        let lit = 0.25 * th.shape.surface();
        let kj = shone(t, &mut th.place, light.temp, light.gets, lit, shine.time);
        shine.pay(&light, kj);
    }

    /// What lies on something that glows, leans on it or bears it gets hot where the two touch, and it pays for that.
    fn touched_by(&mut self, id: ThingId) {
        let Some(hot) = self.things.get(id).map(|th| th.place.temp).filter(|&temp| temp > GLOWS) else { return };
        let mut on = Vec::new();
        self.nearby.refresh(&self.ground, &self.things);
        self.contacts(Site::Body(id), |other, area| if let Site::Body(b) = other { on.push((b, area)) });
        let World { table: t, things, shine, .. } = self;
        for (b, area) in on {
            let Some(p) = things.get_mut(b).map(|th| &mut th.place).filter(|p| p.burn <= 0. && p.temp < hot) else { continue };
            let cold = p.temp;
            let kj = shone(t, p, hot, TOUCHES * (hot - p.temp), area, shine.time);
            let p = &mut things.get_mut(id).unwrap().place;
            p.temp -= (kj / p.cap(t)).min(0.5 * (p.temp - cold).max(0.));
        }
    }

    fn shine_on_ground(&mut self, first: usize) {
        let (g, n) = (&self.ground, patch(self.ground.cell));
        let (w, across, down) = (g.w, n.min(g.w - first % g.w), n.min(g.h - first / g.w));
        let from = |g: &crate::ground::Ground, i: usize| V::from(g.center(i)) + V::Y * STANDS;
        // What stands between is looked for once for all its columns, from the middle.
        let mid = from(g, first + down / 2 * w + across / 2);
        let Some(light) = self.light_on(None, self.sky.temp, |_| Some(mid)) else { return };
        let World { table: t, ground: g, shine, .. } = self;
        let mut all = 0.;
        for i in (0..down).flat_map(|z| (0..across).map(move |x| first + z * w + x)) {
            let (layer, from) = (g.outer(t, i), from(g, i));
            let p = g.layer(layer)[i];
            if p.burn > 0. { continue; }
            let own = gives(p.temp);
            let gets: f32 = light.from.iter().filter(|l| l.1 > 0.).map(|&(k, clear)| {
                let l = &shine.lamps[k];
                // What stands on the ground turns some of itself every way. Bare ground and water lie flat.
                let faces = if layer == Layer::Cover { 1. } else { ((l.at.y - from.y) / l.at.distance(from).max(1e-3)).max(EDGE) };
                l.brings(from, own) * clear * faces
            }).sum::<f32>() * light.more;
            if gets < 0.5 * LEAST { continue; }
            let area = g.area();
            let place = g.layer_mut(layer).quiet(i);
            all += shone(t, place, light.temp, gets, area, shine.time);
            if place.temp - p.temp > 0.2 {
                g.layer_mut(layer).mark(i);
            }
        }
        shine.pay(&light, all);
    }

    /// What shines on something as warm as `temp`: of every lamp on the point of it that has the most of that.
    fn light_on(&self, who: Option<ThingId>, temp: f32, point: impl Fn(&Lamp) -> Option<V>) -> Option<Light> {
        let own = gives(temp);
        let mut best = [(0f32, 0usize, V::ZERO); LOOKS];
        let mut all = 0.;
        for (k, l) in self.shine.lamps.iter().enumerate().filter(|l| l.1.gives > own) {
            let Some(from) = point(l) else { continue };
            let gets = l.brings(from, own);
            all += gets;
            if gets > best[LOOKS - 1].0 {
                best[LOOKS - 1] = (gets, k, from);
                best.sort_by(|a, b| b.0.total_cmp(&a.0));
            }
        }
        if all < LEAST { return None; }
        let (mut tried, mut came, mut heat) = (0., 0., 0.);
        let from = best.map(|(gets, k, from)| {
            if gets <= 0. { return (k, 0.); }
            let l = &self.shine.lamps[k];
            let clear = self.sees(who, from, l);
            tried += gets;
            came += gets * clear;
            heat += gets * clear * l.temp;
            (k, clear)
        });
        // The dimmer ones are hidden from there as much as those are.
        let more = all / tried;
        if came * more < LEAST { return None; }
        let most = best.iter().map(|b| self.shine.lamps[b.1].gives).fold(0., f32::max);
        Some(Light { gets: (came * more).min(most), temp: heat / came, at: best[0].2, from, more })
    }

    /// How much of a lamp gets to a point, 0..1: nothing where the ground or something stands between. Where that glows itself,
    /// it is what is seen.
    fn sees(&self, who: Option<ThingId>, from: V, l: &Lamp) -> f32 {
        let (g, far) = (&self.ground, l.at.distance(from).max(1e-3));
        let along = (l.at - from) / far;
        let hidden = |k: usize| {
            let p = from + along * (k as f32 * g.cell);
            g.at(p.x, p.z).is_some_and(|i| g.height[i] > p.y)
        };
        if (1..((far - 0.5 * BLOCK).max(0.) / g.cell) as usize + 1).any(hidden) { return 0.; }
        const SKIN: f32 = 0.02;
        match self.bodies.between(from + along * SKIN, along, far - SKIN, who).and_then(|id| self.things.get(id)) {
            Some(th) if th.place.temp > GLOWS => (gives(th.place.temp) / l.gives).min(1.),
            Some(_) => 0.,
            None => 1.,
        }
    }
}

impl Shine {
    pub fn lit(&self) -> bool {
        !self.lamps.is_empty()
    }

    /// So many kJ came out of a light: from each lamp by what it gave of it.
    fn pay(&mut self, light: &Light, kj: f32) {
        let all: f32 = light.from.iter().map(|l| l.1 * self.lamps[l.0].gives).sum();
        for &(k, clear) in &light.from {
            let gave = clear * self.lamps[k].gives / all.max(1e-6);
            self.lamps[k].spent += kj * gave;
        }
    }
}

/// Columns along a side of a patch of ground.
fn patch(cell: f32) -> usize {
    ((BLOCK / cell).round() as usize).clamp(1, SQUARE)
}
