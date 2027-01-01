//! Liquids of every kind on the ground, not water alone. What is hot enough melts, runs as what it has become and sets
//! where it lies, in one piece. One liquid pushes its way in beside another and goes under it or over it. Where something
//! far hotter than a liquid boils at gets into that, it goes off as steam all at once and throws both of them about. And
//! what only water makes hot. Nothing here knows one stuff from another: only how hot each is, how heavy, and what its
//! lines say.

use crate::ground::{surface_turn, Ground, DROWN, FILM};
use crate::place::{burns, lights, shone, Flame, Left, Place};
use crate::shine::GLOWS;
use crate::spray::{number, Spray};
use crate::stuff::{Phase, StuffId, Table, NONE};
use crate::cells::Cells;
use crate::terrain::Bed;
use crate::things::{Shape, Spec, Thing, ThingId};
use crate::{Event, What, World};
use rapier3d::math::{Rotation, Vector as V};
use std::collections::{BTreeMap, BTreeSet};

/// Less than this, kilograms at once, comes to a column without a stir: a drop of rain.
const DROPS: f32 = 0.01;
/// Degrees over where a liquid boils from which on it does so all at once; the part of the heat that goes into that in one
/// go, where what comes sinks in and where it stays on top, and how many times its own weight it has to do with.
const SEARS: f32 = 120.;
const INTO: f32 = 0.45;
const ONTO: f32 = 0.2;
const MORE: f32 = 10.;
/// Columns along a side of the blocks that go off as one.
const SIDE: usize = 4;
/// Kilojoules from which on that is a blow; the part of them that pushes, and the most of it.
const BURSTS: f32 = 250.;
const PUSHES: f32 = 0.03;
const MOST: f32 = 450.;
/// Part of what goes off that hangs there as a cloud. The rest is gone in the air.
const HANGS: f32 = 0.5;
/// Part of what is there that is thrown up, and the most of it, kilograms: of the cold, and of the hot.
const THROWS: f32 = 0.16;
const LOAD: f32 = 14.;
const SPARKS: f32 = 3.;
/// °C. What melts only when it is hotter than that is no ice: it sets for good.
const TEPID: f32 = 100.;
/// Degrees under its melting point at which it is a piece, and °C over which it is none yet: it glows, and its crust shows
/// that. And the metres it has to be thick for that: what is thinner is no more than litter.
const SETS: f32 = 60.;
const DULL: f32 = 620.;
const PIECE: f32 = 0.008;
/// No more columns than this, no more than so many across, and no steeper from one to the next, are one piece.
const LOT: usize = 120;
const ACROSS: usize = 14;
const STEEP: f32 = 0.35;
/// Of such a piece: how far up it goes in a metre before it is a slope at all, how much less than the hole it is all round, and
/// how thick it still is at a free rim.
const LEVEL: f32 = 0.04;
const FITS: f32 = 0.98;
const ROUND: f32 = 0.35;
/// Metres round a point of its rim that say where the rim runs: as that of a puddle, and along no row of columns.
const RIM: f32 = 0.7;
const BRIM: f32 = 0.36;
/// Of a level that stands higher than another liquid beside it the part that goes over there in a tick.
const RUNS: f32 = 0.2;
/// Kilograms of steam out of a column in a tick that can be seen, and the part of all of it that can.
const SEEN: f32 = 0.004;
const WHITE: f32 = 0.3;
/// °C from which on something lights what is round it.
const BRIGHT: f32 = 560.;
/// Part of the heat of what is slaked under water that goes into that water.
const SIZZLES: f32 = 0.45;
/// Kilowatts for each square metre and degree that what has melted loses: a hand's breadth of iron sets in half a minute.
const COOLS: f32 = 7.;
/// Kilowatts for each square metre and degree from what glows into what grows against it.
pub(crate) const TOUCHES: f32 = 0.2;
/// Of two centimetres of skin what glows first (`outside`).
const OUTSIDE: f32 = 0.15;
/// The part of the heat that passes down out of a liquid which swims on another: only its underside is cold.
pub(crate) const APART: f32 = 0.05;
/// Of the degrees between the flame over a liquid and the same liquid beside it, the part that that takes on in a tick: fire
/// runs over it at a brisk walk.
const CATCHES: f32 = 0.02;
/// Degrees over where it catches that it has then.
const FLARES: f32 = 40.;

/// Two that came together in a column: what came, how much of it and how warm, and what it came to.
struct Met {
    i: usize,
    came: StuffId,
    kg: f32,
    temp: f32,
    on: StuffId,
    on_temp: f32,
}

/// What swims on a pool, for the picture.
#[derive(Clone, Copy, Default)]
struct Film {
    stuff: StuffId,
    deep: f32,
    burn: f32,
}

/// All that goes off in one block in a tick.
#[derive(Default)]
struct Burst {
    /// Where, times the kilograms of steam.
    at: V,
    kg: f32,
    kj: f32,
    gas: StuffId,
    on: BTreeMap<usize, f32>,
    hot: StuffId,
    temp: f32,
    cold: StuffId,
    boils: f32,
    /// The hot of them came into the cold: then that is thrown up as well.
    into: bool,
}

#[derive(Default)]
pub(crate) struct Melts {
    met: Vec<Met>,
    /// What comes now only goes on as it swam: it meets nothing new.
    pub calm: bool,
    /// Columns looked at in this tick with something hot in them, and what boiled off others, kilograms.
    pub hot: Vec<usize>,
    /// Columns that light what is round them (`glowing`), and those whose pool burns.
    bright: BTreeSet<usize>,
    pub alight: BTreeSet<usize>,
    /// How far something strewn over a liquid that burns keeps the air from it on a column just now (`covers`).
    covered: BTreeMap<usize, f32>,
    pub steams: Vec<(usize, f32)>,
    /// Columns where something has set that is no ice.
    set: BTreeSet<usize>,
    /// Blocks where steam still keeps what met apart, for so many ticks.
    apart: BTreeMap<[usize; 2], u8>,
    films: BTreeMap<usize, Film>,
    /// Kilograms of what sets in the cold on a column, as they were last looked at (`lumps`).
    pub lay: BTreeMap<usize, f32>,
    /// Kilograms that sank in under what burns in a block and have not gone off yet (`boils_over`).
    under: BTreeMap<[usize; 2], f32>,
}

impl Melts {
    pub(crate) fn set_on(&self) -> impl Iterator<Item = usize> + '_ { self.set.iter().copied() }
    /// No air comes to the liquid there.
    pub(crate) fn airless(&self, i: usize) -> bool { !self.covered.is_empty() && self.covered.get(&i).is_some_and(|c| *c > COVERED) }
}

/// What a stuff melts to and where, if that is no ice.
pub(crate) fn melts(t: &Table, stuff: StuffId) -> Option<(f32, StuffId)> {
    if stuff == NONE || t.get(stuff).phase != Phase::Solid { return None; }
    t.get(stuff).lines.iter().find(|l| l.over && l.at > TEPID && t.get(l.into).phase == Phase::Liquid).map(|l| (l.at, l.into))
}

/// The part of its skin that takes a fierce heat first: what heat alone turns into something else glows outside, and runs
/// off or is fired there, long before it is warm all through.
pub(crate) fn outside(t: &Table, stuff: StuffId) -> f32 {
    if stuff != NONE && t.get(stuff).lines.iter().any(|l| l.over && l.at > TEPID && l.heat < 0.) { OUTSIDE } else { 1. }
}

/// It has set and is still hot: no litter yet, but a piece of something (`cast`).
pub(crate) fn fresh(t: &Table, p: &Place) -> bool {
    p.temp > 60. && melts(t, p.stuff).is_some()
}

/// What it takes for a kilogram so warm to go off as a gas: at how many degrees, how many kilojoules, and as what.
pub(crate) fn boils(t: &Table, mut stuff: StuffId, mut temp: f32) -> Option<(f32, f32, StuffId)> {
    let mut cost = 0.;
    for _ in 0..3 {
        let s = t.get(stuff);
        let line = s.lines.iter().find(|l| l.over && l.heat < 0. && t.get(l.into).phase != Phase::Solid)?;
        cost += s.heat * (line.at - temp).max(0.) - line.heat;
        temp = temp.max(line.at);
        if t.get(line.into).phase == Phase::Gas { return Some((line.at, cost, line.into)); }
        stuff = line.into;
    }
    None
}

/// How hot a liquid is all through. What burns is that hot on top only: under it it is as warm as it takes to give off
/// what burns there.
fn within(t: &Table, stuff: StuffId, temp: f32) -> f32 {
    let burns = t.get(stuff).lines.iter().find(|l| l.over && l.air && l.heat > 0.).filter(|_| liquid(t, stuff));
    burns.map_or(temp, |l| temp.min(l.at + SEARS))
}

/// It sets at some degrees at which no ice does.
pub(crate) fn casts(t: &Table, stuff: StuffId) -> bool {
    stuff != NONE && (melts(t, stuff).is_some() || t.get(stuff).lines.iter().any(|l| !l.over && l.at > TEPID && t.get(l.into).phase == Phase::Solid))
}

pub(crate) fn liquid(t: &Table, stuff: StuffId) -> bool {
    stuff != NONE && t.get(stuff).phase == Phase::Liquid
}

/// What turns as soon as it is wet takes the water on it and in it, and falls off as what it has become. Its heat stays in
/// the place, up to as hot as it can make itself.
pub(crate) fn slakes(t: &Table, p: &mut Place, dt: f32, left: &mut Left) {
    for own in [true, false] {
        let (stuff, has) = if own { (p.stuff, p.mass) } else { (p.ash_of, p.ash) };
        if stuff == NONE || has <= 0. { continue; }
        for line in t.get(stuff).lines.iter().filter(|l| l.drinks > 0.) {
            let kg = (line.rate * p.area.max(0.05) * dt).min(has).min(p.water / line.drinks);
            if kg <= 0. { continue; }
            let cap = p.cap(t);
            p.water -= kg * line.drinks;
            if own { p.mass -= kg; } else { p.ash -= kg; }
            left.falls(line.into, kg * (line.keep + line.drinks));
            p.temp += (kg * line.heat / cap).min((line.flame - p.temp).max(0.));
        }
    }
}

/// A drop that runs off something gives it of its heat for as long as it touches it.
pub(crate) fn sears(t: &Table, p: &mut Spray, th: &mut Thing, dt: f32) {
    let s = t.get(p.stuff);
    if p.temp < th.place.temp + TEPID || s.phase != Phase::Liquid { return; }
    let area = crate::math::square(crate::math::cbrt(p.kg / s.density)) * 4.;
    let cap = (p.kg * s.heat).max(1e-3);
    let kj = (HEATS * area * s.conduct.min(t.get(th.place.stuff).conduct) * (p.temp - th.place.temp) * dt).min(0.5 * cap * (p.temp - th.place.temp));
    p.temp -= kj / cap;
    th.place.heat_patch(t, kj, area);
}
/// kJ a second through a square metre that hot liquid runs over, for each degree, between perfect conductors: it is always
/// fresh there.
const HEATS: f32 = 20.;

/// And the other way round: what is strewn on something hot takes of its heat, melts there as far as that goes, and lies for a
/// moment between it and the air. The kilograms of steam that gives.
pub(crate) fn douses(t: &Table, p: &mut Spray, th: &mut Thing) -> f32 {
    let s = t.get(p.stuff);
    if th.place.temp < p.temp + TEPID || s.phase == Phase::Gas || catches(t, p, th.place.temp) { return 0.; }
    let over = (p.kg / (s.density * COAT)).min(th.place.area);
    let (warm, kg, runs, at) = th.place.strewn(t, p.stuff, p.kg, p.temp, over);
    th.covered = (th.covered + over / th.place.area.max(1e-4)).min(1.);
    p.temp = warm;
    p.kg -= kg;
    if runs == t.water { th.place.drops(t, kg, at, over) } else { 0. }
}
/// What burns itself puts nothing out: it catches where it comes on something so hot.
fn catches(t: &Table, p: &mut Spray, temp: f32) -> bool {
    let Some(at) = t.get(p.stuff).lines.iter().find(|l| l.over && l.heat > 0.).map(|l| l.at) else { return false };
    if temp > at + FLARES { p.temp = p.temp.max(at + FLARES); }
    true
}
/// The same where it comes down on the ground, and on a liquid there. The kilograms that melted, what they are, and how warm.
pub(crate) fn strews(t: &Table, p: &mut Spray, g: &mut Ground, i: usize) -> Option<(f32, StuffId, f32)> {
    if g.drift.lies(i) { return None; }
    let over = (p.kg / (t.get(p.stuff).density * COAT)).min(g.area());
    let top = if g.top_film(t, i).is_some() { g.top_film(t, i)? } else { g.outside_of(t, i) };
    if top.temp < p.temp + TEPID || catches(t, p, top.temp) { return None; }
    let (warm, kg, runs, at) = top.strewn(t, p.stuff, p.kg, p.temp, over);
    p.temp = warm;
    p.kg -= kg;
    // A grain is counted where it comes to lie (`deposit`).
    if !crate::terrain::grain(t, p.stuff) { g.covers(t, i, p.stuff, p.kg / (t.get(p.stuff).density * g.area())); }
    (kg > 0.).then_some((kg, runs, at))
}
/// Metres of it that keep the air off, and the seconds until it has slid off again.
const COAT: f32 = 0.004;
pub(crate) const SLIDES: f32 = 1.5;
/// So much of it covered: nothing burns there.
pub(crate) const COVERED: f32 = 0.5;
/// Seconds until it has sunk into a liquid it lies on, and the most of it that counts.
const SINKS: f32 = 20.;
const THICK: f32 = 2.;

impl Ground {
    /// Liquid comes to a column. What else there is has met it.
    pub(crate) fn comes(&mut self, t: &Table, i: usize, stuff: StuffId, kg: f32, temp: f32) {
        if kg < DROPS || self.melts.calm { return; }
        let p = &self.pool[i];
        let mut on = [(p.stuff, p.temp), (if p.ash > 0. { p.ash_of } else { NONE }, p.temp)].to_vec();
        if !self.aside.is_empty() {
            on.extend(self.aside.range((i, 0)..=(i, StuffId::MAX)).filter(|a| liquid(t, a.0 .1)).map(|a| (a.0 .1, a.1.temp)));
        }
        for (on, on_temp) in on.into_iter().filter(|o| o.0 != NONE && o.0 != stuff && (o.1 - temp).abs() > SEARS) {
            self.melts.met.push(Met { i, came: stuff, kg, temp, on, on_temp });
        }
    }

    /// So much of a pool is solid now (`solid_surface`).
    pub(crate) fn sets(&mut self, t: &Table, i: usize, stuff: StuffId, depth: f32) {
        if depth > 0. && melts(t, stuff).is_some() { self.melts.set.insert(i); } else if !self.melts.set.is_empty() { self.melts.set.remove(&i); }
    }

    /// What swims on a pool as one number for the picture: which stuff it is, and after the point how thick, in parts of
    /// three centimetres.
    pub(crate) fn film(&self, i: usize) -> f32 {
        if self.melts.films.is_empty() { return 0.; }
        self.melts.films.get(&i).map_or(0., |f| f.stuff as f32 + (f.deep / 0.03).clamp(0.02, 0.95))
    }

    /// How hard whatever lies there as a liquid burns, or the ground itself, 0..1.
    pub fn blazes(&self, i: usize) -> f32 {
        let film = if self.melts.films.is_empty() { 0. } else { self.melts.films.get(&i).map_or(0., |f| f.burn) };
        self.pool[i].burn.max(film).max(self.soil[i].burn)
    }

    /// Kilograms of a stuff that stand on a column.
    pub(crate) fn there(&self, i: usize, stuff: StuffId) -> f32 {
        let p = &self.pool[i];
        (if p.stuff == stuff { p.mass } else { 0. }) + (if p.ash_of == stuff { p.ash } else { 0. }) + self.aside.get(&(i, stuff)).map_or(0., |a| a.mass)
    }

    /// What swims on top of a pool: a flame gets to that first.
    pub(crate) fn top_film(&mut self, t: &Table, i: usize) -> Option<&mut Place> {
        if self.aside.is_empty() { return None; }
        let under = self.pool[i].stuff;
        if !liquid(t, under) { return None; }
        let on = self.aside.range_mut((i, 0)..=(i, StuffId::MAX)).map(|a| a.1).filter(|p| liquid(t, p.stuff) && t.get(p.stuff).density < t.get(under).density);
        on.min_by(|a, b| t.get(a.stuff).density.total_cmp(&t.get(b.stuff).density))
    }

    /// So many metres of something loose come over a liquid that burns. Till that has sunk in no air comes to it.
    pub(crate) fn covers(&mut self, t: &Table, i: usize, stuff: StuffId, deep: f32) {
        if burns(t, stuff) || !(burns(t, self.pool[i].stuff) || self.top_film(t, i).is_some_and(|p| burns(t, p.stuff))) { return; }
        let c = self.melts.covered.entry(i).or_insert(0.);
        *c = (*c + deep / COAT).min(THICK);
    }

    /// A liquid that burns lights the rest of it beside it, whether that swims or lies there.
    fn fire_runs(&mut self, t: &Table) {
        let Melts { alight, films, covered, .. } = &mut self.melts;
        covered.retain(|_, c| { *c *= 1. - crate::TICK / SINKS; *c > 0.1 });
        alight.retain(|&i| self.pool[i].burn > 0.);
        let from: Vec<_> = alight.iter().map(|&i| (i, self.pool[i].stuff)).chain(films.iter().filter(|f| f.1.burn > 0.).map(|(&i, f)| (i, f.stuff))).collect();
        for (i, stuff) in from {
            let Some((_, flame)) = lights(t, stuff, 0.) else { continue };
            for j in self.beside(i).into_iter().flatten() {
                if self.melts.airless(j) { continue; }
                let q = match self.aside.get_mut(&(j, stuff)) {
                    Some(q) => q,
                    None if self.pool[j].stuff == stuff => &mut self.pool[j],
                    None => continue,
                };
                if q.burn <= 0. { q.temp += CATCHES * (flame - q.temp).max(0.); }
            }
        }
    }

    /// What burns is ablaze at once where something that hot gets into it.
    fn flares(&mut self, t: &Table, i: usize, stuff: StuffId, temp: f32) {
        let Some(at) = t.get(stuff).lines.iter().find(|l| l.over && l.heat > 0.).map(|l| l.at + FLARES).filter(|at| temp > at + SEARS) else { return };
        if let Some(p) = self.aside.get_mut(&(i, stuff)) { p.temp = p.temp.max(at); } else if self.pool[i].stuff == stuff { self.pool[i].temp = self.pool[i].temp.max(at); }
    }

    /// So much of it is gone from there.
    pub(crate) fn loses(&mut self, t: &Table, i: usize, stuff: StuffId, mut kg: f32) {
        if let Some(a) = self.aside.get_mut(&(i, stuff)) {
            let part = a.mass.min(kg);
            (a.mass, kg) = (a.mass - part, kg - part);
            if a.mass + a.ash <= 1e-5 { self.aside.remove(&(i, stuff)); }
        }
        if kg <= 0. { return; }
        let p = &mut self.pool[i];
        if p.stuff == stuff {
            let part = p.mass.min(kg);
            (p.mass, kg) = (p.mass - part, kg - part);
        }
        if kg > 0. && p.ash_of == stuff { p.ash = (p.ash - kg).max(0.); }
        if p.mass + p.ash <= 1e-5 {
            let charge = p.charge;
            *p = Place::default();
            self.soil[i].charge += charge;
        }
        self.solid_surface(t, i, false);
        self.stir(i);
    }

    /// So many kilojoules are gone from it. It gets no colder than `least` by that.
    fn cools(&mut self, t: &Table, i: usize, stuff: StuffId, kj: f32, least: f32) {
        let p = match self.aside.get_mut(&(i, stuff)) {
            Some(p) => p,
            None => &mut self.pool[i],
        };
        if p.is_empty() { return; }
        let to = p.temp - kj / p.cap(t);
        p.temp = to.max(p.temp.min(least));
    }

    /// Where two liquids stand side by side the one that stands higher goes over to the other: over an edge between two
    /// kinds nothing runs as `water` has it.
    fn push_in(&mut self, t: &Table) {
        let (squares, area) = (self.squares(), self.area());
        let mut goes = Vec::new();
        for at in self.awake() {
            for i in squares.rows(at).flatten() {
                let p = self.pool[i];
                // One of the two is not water.
                if p.stuff == NONE || p.stuff == t.water || !liquid(t, p.stuff) { continue; }
                let deep = self.depth(t, i);
                for j in self.beside(i).into_iter().flatten() {
                    let q = self.pool[j];
                    if q.stuff == p.stuff || !liquid(t, q.stuff) || q.stuff != t.water && j < i { continue; }
                    let (a, b) = (self.height[i] + deep, self.height[j] + self.depth(t, j));
                    let (from, to, over) = if a > b { (i, j, a - b) } else { (j, i, b - a) };
                    let f = self.pool[from];
                    let per = t.get(f.stuff).density * area;
                    let kg = (RUNS * over.min(f.mass / per) * per).min(0.2 * (f.mass - FILM.max(crate::lumps::stands(t, f.stuff)) * per));
                    if kg > 1e-3 { goes.push((from, to, f.stuff, kg, f.temp)); }
                }
            }
        }
        for (from, to, stuff, kg, temp) in goes {
            let p = &mut self.pool[from];
            if p.stuff != stuff || p.mass <= kg { continue; }
            p.mass -= kg;
            // What swims is hot on top only: what runs in under it, or it over that, does not meet the heat.
            self.melts.calm = !casts(t, stuff) && !casts(t, self.pool[to].stuff);
            self.pour(t, to, stuff, kg, temp);
            self.melts.calm = false;
            self.stir(to);
        }
    }

    /// The ground here turns as soon as it is wet, and there is water in it or on it.
    pub(crate) fn thirsts(&self, t: &Table, i: usize) -> bool {
        let (s, p) = (&self.soil[i], &self.pool[i]);
        (s.water > 1e-3 || p.stuff == t.water && p.mass > 1e-3) && t.get(s.stuff).lines.iter().any(|l| l.drinks > 0.)
    }

    /// The same as `slakes` where it is the ground itself: its top turns, as far down as there is water for. Returns the
    /// kilograms of what stands on it that go off as steam by that.
    fn slakes_down(&mut self, t: &Table, i: usize, dt: f32) -> f32 {
        if !self.thirsts(t, i) { return 0.; }
        let (s, area) = (self.soil[i], self.area());
        let Some(line) = t.get(s.stuff).lines.iter().find(|l| l.drinks > 0.) else { return 0. };
        let (cap, per) = (s.cap(t), area * t.get(s.stuff).density);
        let (on, warm) = if self.pool[i].stuff == t.water { (self.pool[i].mass, self.pool[i].temp) } else { (0., 99.) };
        let kg = (line.rate * area * dt).min((s.water + on) / line.drinks);
        let Some((bed, water, _)) = self.take(t, i, kg / per) else { return 0. };
        let (kg, into) = (bed.kg as f32, line.into);
        let more = f64::from(kg * (line.keep + line.drinks));
        // It falls in under what is left of it.
        let beds = self.column(t, i);
        let at = beds.len() - usize::from(beds.last().is_some_and(|b| b.stuff == s.stuff));
        match at.checked_sub(1).filter(|&k| beds[k].stuff == into && beds[k].loose && beds[k].packed == 0.) {
            Some(k) => beds[k].kg += more,
            None => beds.insert(at, Bed { stuff: into, kg: more, loose: true, ..bed }),
        }
        self.rise(i, more as f32 / (area * t.get(into).density));
        self.skin(t, i);
        let (drinks, heat) = (kg * line.drinks, kg * line.heat);
        let from = drinks.min(on);
        let steam = boils(t, t.water, warm).map_or(0., |b| (SIZZLES * heat / b.1).min(on - from));
        if from + steam > 0. { self.loses(t, i, t.water, from + steam); }
        let soil = self.soil.quiet(i);
        soil.water = (soil.water + water - (drinks - from)).max(0.);
        soil.temp = s.temp + ((1. - SIZZLES) * heat / cap).min((line.flame - s.temp).max(0.));
        steam
    }

    /// Something that is no ice has set in the pool of a column: that is drawn by how hot it is.
    pub(crate) fn hardened(&self, i: usize) -> bool {
        !self.melts.set.is_empty() && self.melts.set.contains(&i)
    }

    /// What has set on a column and is no ice: of which stuff, metres thick, °C, and whether it lies aside.
    fn piece(&self, t: &Table, i: usize) -> Option<(StuffId, f32, f32, bool)> {
        let p = &self.pool[i];
        if melts(t, p.stuff).is_some() { return Some((p.stuff, self.ice(i), p.temp, false)); }
        // Under some other liquid that came over it.
        if p.ash > 0. && melts(t, p.ash_of).is_some_and(|m| m.1 != p.stuff) { return Some((p.ash_of, self.ice(i), p.temp, false)); }
        let a = self.aside.range((i, 0)..=(i, StuffId::MAX)).map(|a| a.1).find(|p| fresh(t, p))?;
        Some((a.stuff, a.mass / (t.get(a.stuff).density * self.area()), a.temp, true))
    }
}

impl World {
    /// Liquids, what they met, and what came of it. Once in a tick.
    pub(crate) fn melt(&mut self, dt: f32) {
        let _work = crate::trace::work(crate::trace::Ground, "melts", 0);
        self.ground.push_in(&self.table);
        self.boils_over();
        self.hiss();
        self.in_the_heat(dt);
        self.clouds();
        if self.ticks % 8 == 0 {
            self.lumps();
            self.cast();
            let Ground { melts, pool, .. } = &mut self.ground;
            melts.bright.retain(|&i| pool[i].temp > BRIGHT);
        }
        self.swims();
        self.ground.fire_runs(&self.table);
    }

    /// Hot and cold that came together: as much of the cold as the heat is enough for goes off at once.
    fn hiss(&mut self) {
        self.ground.melts.apart.retain(|_, n| { *n -= 1; *n > 0 });
        let mut blocks: BTreeMap<[usize; 2], Burst> = BTreeMap::new();
        for m in std::mem::take(&mut self.ground.melts.met) {
            let (g, t) = (&mut self.ground, &self.table);
            let block = [m.i / g.w / SIDE, m.i % g.w / SIDE];
            if g.melts.apart.contains_key(&block) { continue; }
            let sinks = t.get(m.came).density > t.get(m.on).density;
            let (hot, temp, of, cold, was) = if m.temp > m.on_temp {
                (m.came, within(t, m.came, m.temp), m.kg, m.on, m.on_temp)
            } else {
                (m.on, within(t, m.on, m.on_temp), g.there(m.i, m.on).min(MORE * m.kg), m.came, m.temp)
            };
            g.flares(t, m.i, cold, temp);
            let Some((at, cost, gas)) = boils(t, cold, was).filter(|b| temp > b.0 + SEARS) else { continue };
            let all = if sinks { INTO } else { ONTO } * of * t.get(hot).heat * (temp - at);
            let mut kg = (all / cost).min(0.8 * g.there(m.i, cold));
            if cold == m.came { kg = kg.min(m.kg); }
            if kg <= 1e-4 { continue; }
            g.loses(t, m.i, cold, kg);
            g.cools(t, m.i, hot, kg * cost, at);
            let b = blocks.entry(block).or_default();
            let [x, y, z] = g.center(m.i);
            b.at += V::new(x, y + g.depth(t, m.i), z) * kg;
            (b.kg, b.kj, b.gas, b.cold, b.boils) = (b.kg + kg, b.kj + kg * cost, gas, cold, at);
            b.into |= hot == m.came;
            *b.on.entry(m.i).or_default() += kg;
            if temp > b.temp { (b.hot, b.temp) = (hot, m.temp.max(m.on_temp)); }
        }
        for (block, b) in blocks { self.goes_off(block, b); }
    }

    fn goes_off(&mut self, block: [usize; 2], b: Burst) {
        let at = b.at / b.kg;
        for (&i, &kg) in &b.on {
            let [x, y, z] = self.ground.center(i);
            let y = y + self.ground.depth(&self.table, i);
            self.air.steam(i, (1. - HANGS) * kg);
            let (n, kg) = (((kg / 0.2).ceil() as usize).clamp(1, 5), HANGS * kg);
            for k in 0..n { self.gas.let_out([x, y + 0.2 + 0.45 * k as f32, z], b.gas, kg / n as f32, b.boils + 40.); }
        }
        self.events.push(Event { what: What::Quench, at: at.into(), size: (12. * b.kg).min(60.), stuff: b.hot });
        if b.kj < BURSTS {
            self.ground.melts.apart.insert(block, 2);
            return;
        }
        let wait = 7. + 9. * self.rand();
        self.ground.melts.apart.insert(block, wait as u8);
        let push = (PUSHES * b.kj).min(MOST);
        self.let_loose(at + V::Y * 0.35, push, b.cold);
        // Both are thrown up, the hot of them as it is: it lights what it comes down on.
        let fast = (2.2 + 0.9 * crate::blast::size(push) * 2.).min(7.);
        let columns: Vec<usize> = b.on.keys().copied().collect();
        for (stuff, temp, part, most) in [(b.hot, b.temp, 0.5 * THROWS, SPARKS), (b.cold, b.boils, 0.5 * THROWS, LOAD)] {
            if !liquid(&self.table, stuff) || stuff == b.cold && !b.into { continue; }
            let has: Vec<f32> = columns.iter().map(|&i| self.ground.there(i, stuff)).collect();
            let all: f32 = has.iter().sum();
            let goes = (part * all).min(most);
            if goes < 0.05 { continue; }
            for (&i, has) in columns.iter().zip(&has) { self.ground.loses(&self.table, i, stuff, goes * has / all); }
            let n = ((goes / 0.3).ceil() as usize).clamp(4, 10);
            for k in 0..n {
                let [a, r, u, w]: [f32; 4] = std::array::from_fn(|_| self.rand());
                let (sin, cos) = crate::math::sin_cos(a * std::f32::consts::TAU);
                let from = self.ground.center(columns[(w * columns.len() as f32) as usize % columns.len()]);
                let out = fast * (0.2 + 0.45 * r);
                self.spray.push(Spray {
                    at: [from[0], at.y + 0.12, from[2]], vel: [cos * out, fast * (0.55 + 0.45 * u), sin * out],
                    kg: goes / n as f32, stuff, temp, wet: 0., seed: number((w * 65536.) as usize, k),
                });
            }
        }
    }

    /// What is under something hot, and on the hot ground: what grew there burns with what it gives off. What the ground is
    /// of turns as all else does (`skin_turns`).
    fn in_the_heat(&mut self, dt: f32) {
        let hot = std::mem::take(&mut self.ground.melts.hot);
        self.ground.melts.bright.extend(&hot);
        let World { ground: g, table: t, air, flames, .. } = self;
        let area = g.area();
        for i in hot {
            let c = g.cover[i];
            if g.depth(t, i) >= DROWN && burns(t, c.stuff) {
                let mut p = c;
                let left = surface_turn(t, &mut p, 1., dt);
                air.take(i, &left);
                let mut at = g.center(i);
                at[1] += g.depth(t, i);
                flames.extend(Flame::over(&p, at, left.flame));
                g.cover[i] = p;
                for f in left.fallen(area, p.temp) { g.heap(t, i, &f); }
            }
            let gone = g.slakes_down(t, i, dt);
            if gone > 0. {
                air.steam(i, gone);
                g.melts.steams.push((i, gone));
            }
            // What has melted gives off its heat to the ground under it and to the sky, sooner than it does in truth.
            let p = g.pool[i];
            if casts(t, p.stuff) { g.pool.quiet(i).temp -= (p.temp - 20.).max(0.) * (1. - crate::math::exp(-COOLS * area * dt / p.cap(t))); }
            // It lights what grows on it and beside it.
            let top = if g.depth(t, i) + g.ice(i) > FILM { g.pool[i].temp } else { g.soil[i].temp };
            if top > GLOWS {
                for j in g.beside(i).into_iter().flatten().chain([i]) {
                    let c = match g.top_film(t, j).is_some() {
                        true => g.top_film(t, j).unwrap(),
                        false if burns(t, g.pool[j].stuff) => &mut g.pool[j],
                        false => g.cover.quiet(j),
                    };
                    if burns(t, c.stuff) && c.burn <= 0. { shone(t, c, top, TOUCHES * (top - c.temp), 0.4 * area, dt); }
                }
            }
        }
    }

    /// Water that boils off in earnest is a cloud over the place.
    fn clouds(&mut self) {
        let mut all: BTreeMap<usize, f32> = BTreeMap::new();
        for (i, kg) in std::mem::take(&mut self.ground.melts.steams) { *all.entry(i).or_default() += kg; }
        let Some((at, _, gas)) = boils(&self.table, self.table.water, 100.) else { return };
        for (i, kg) in all.into_iter().filter(|a| a.1 > SEEN) {
            let kg = (WHITE * kg).min(self.air.vapor[i]);
            *self.air.vapor.quiet(i) -= kg;
            let mut from = self.ground.center(i);
            from[1] += self.ground.depth(&self.table, i) + 0.2;
            self.gas.let_out(from, gas, kg, at + 10.);
        }
    }

    /// What has set all through is one piece, as it lay: a thing of its own. What is no more than a film of it is litter.
    fn cast(&mut self) {
        let (g, t) = (&mut self.ground, &self.table);
        let mut all = g.melts.set.clone();
        all.extend(g.aside.iter().filter(|a| fresh(t, a.1)).map(|a| a.0 .0));
        if all.is_empty() { return; }
        // A film of it that is not the rim of more.
        let thick = |i: usize| g.piece(t, i).is_some_and(|p| p.1 >= PIECE);
        let films: Vec<usize> = all.iter().copied().filter(|&i| !thick(i) && !g.beside(i).into_iter().flatten().any(thick)).collect();
        for i in films {
            all.remove(&i);
            let Some((stuff, _, temp, _)) = g.piece(t, i) else { continue };
            let Some((at, runs)) = melts(t, stuff) else { continue };
            if temp >= (at - SETS).min(DULL) || g.there(i, runs) >= 2. * FILM * t.get(runs).density * g.area() { continue; }
            if let Some(p) = Self::lifts(g, t, i) { g.heap(t, i, &p); }
        }
        let (mut seen, mut lots) = (BTreeSet::new(), Vec::new());
        for &first in &all {
            let Some((stuff, ..)) = g.piece(t, first) else { continue };
            let Some((at, runs)) = melts(t, stuff).filter(|_| seen.insert(first)) else { continue };
            let (mut lot, mut k, mut set) = (vec![first], 0, true);
            while k < lot.len() {
                let i = lot[k];
                k += 1;
                set &= g.piece(t, i).is_some_and(|p| p.2 < (at - SETS).min(DULL)) && g.there(i, runs) < 2. * FILM * t.get(runs).density * g.area();
                for j in g.beside(i).into_iter().flatten() {
                    let near = |a: usize, b: usize| a.abs_diff(b) < ACROSS;
                    if all.contains(&j) && g.piece(t, j).is_some_and(|p| p.0 == stuff) && (g.height[i] - g.height[j]).abs() < STEEP {
                        if lot.len() < LOT && near(i % g.w, first % g.w) && near(i / g.w, first / g.w) && seen.insert(j) { lot.push(j); }
                    } else if g.there(j, runs) > 10. * DROPS {
                        // That sets yet, and as one with it.
                        set = false;
                    }
                }
            }
            if set { lots.push((stuff, lot)); }
        }
        for (stuff, lot) in lots { self.piece_of(stuff, &lot); }
    }

    /// Take what has set off a column.
    fn lifts(g: &mut Ground, t: &Table, i: usize) -> Option<Place> {
        let (stuff, _, _, aside) = g.piece(t, i).or_else(|| g.glaze(t, i))?;
        let p = if aside {
            g.aside.remove(&(i, stuff))?
        } else if g.pool[i].stuff == stuff {
            std::mem::take(&mut g.pool[i])
        } else {
            let p = &mut g.pool[i];
            Place::of(stuff, std::mem::take(&mut p.ash), p.area, p.temp)
        };
        g.soil[i].charge += p.charge;
        if !aside {
            g.solid_surface(t, i, false);
            g.stir(i);
        }
        Some(Place { charge: 0., ..p })
    }

    /// The columns of one piece become a thing: its top is flat as it stood, its underside as the ground it lay in, and
    /// round where nothing kept it in.
    pub(crate) fn piece_of(&mut self, stuff: StuffId, lot: &[usize]) -> Option<ThingId> {
        let (g, t) = (&mut self.ground, &self.table);
        let (mut kg, mut heat, mut tops) = (0., 0., BTreeMap::new());
        let (mut x0, mut x1, mut z0, mut z1) = (usize::MAX, 0, usize::MAX, 0);
        for &i in lot {
            let Some((_, deep, temp, aside)) = g.piece(t, i).or_else(|| g.glaze(t, i)) else { continue };
            let top = g.height[i] + if aside { deep } else { 0. };
            let Some(p) = Self::lifts(g, t, i) else { continue };
            tops.insert(i, top);
            kg += p.mass + p.ash;
            heat += (p.mass + p.ash) * temp;
            if p.water > 0. { g.pour(t, i, t.water, p.water, temp.min(99.)); }
            let (x, z) = (i % g.w, i / g.w);
            (x0, x1, z0, z1) = (x0.min(x), x1.max(x), z0.min(z), z1.max(z));
        }
        if kg <= 0. { return None; }
        let (w, half) = (g.w, 0.5 * g.cell);
        // It lies in some plane, and strays a little from that: what ran down a slope is a sheet as steep as the slope.
        let over = |i: usize, y: f32| V::new(((i % w) as f32 + 0.5) * g.cell, y, ((i / w) as f32 + 0.5) * g.cell);
        let mid = tops.iter().map(|(&i, &y)| over(i, y)).sum::<V>() / tops.len() as f32;
        let mut s = [1e-3, 0., 1e-3, 0., 0.];
        for d in tops.iter().map(|(&i, &y)| over(i, y) - mid) {
            for (s, x) in s.iter_mut().zip([d.x * d.x, d.x * d.z, d.z * d.z, d.x * d.y, d.z * d.y]) { *s += x; }
        }
        let lean = |up: f32| Some(up / (s[0] * s[2] - s[1] * s[1])).filter(|x| x.abs() > LEVEL).unwrap_or(0.);
        let (a, b) = (lean(s[3] * s[2] - s[4] * s[1]), lean(s[4] * s[0] - s[3] * s[1]));
        let up = V::new(-a, 1., -b).normalize();
        let high = |p: V| up.dot(p - mid);
        let corner = |i: usize, k: usize| [(2 * x0 + i) as f32 * half, (2 * z0 + k) as f32 * half];
        let column = |i: isize, k: isize| {
            let [x, z] = [(i + 2 * x0 as isize).div_euclid(2), (k + 2 * z0 as isize).div_euclid(2)];
            (x >= 0 && z >= 0 && (x as usize) < w && (z as usize) < g.h).then(|| z as usize * w + x as usize)
        };
        let many = [2 * (x1 - x0 + 1), 2 * (z1 - z0 + 1)];
        // Of each quarter of a column where it ends, below and above, as far off that plane.
        let mut spans = vec![None; many[0] * many[1]];
        let (mut lo, mut hi, mut sum) = (f32::MAX, f32::MIN, 0.);
        for (k, span) in spans.iter_mut().enumerate() {
            let (x, z) = (k % many[0], k / many[0]);
            let Some((i, top)) = column(x as isize, z as isize).and_then(|i| Some((i, *tops.get(&i)?))) else { continue };
            // At a free corner it ran out round. A wall it stood against it has the shape of.
            let free = |dx: isize, dz: isize| column(x as isize + dx, z as isize + dz).is_none_or(|j| !tops.contains_key(&j) && g.height[j] < top - 0.01);
            let (dx, dz) = (2 * (x % 2) as isize - 1, 2 * (z % 2) as isize - 1);
            if tops.len() > 2 && free(dx, 0) && free(0, dz) && free(dx, dz) { continue; }
            let (bed, top) = (high(over(i, g.height[i])), high(over(i, top)));
            let under = (0..4).map(|c| corner(x + c % 2, z + c / 2)).map(|[x, z]| high(V::new(x, g.height_at(x, z), z))).fold(bed, f32::max);
            let under = under.min(top - 0.3 * (top - bed));
            *span = Some((under, top));
            (lo, hi, sum) = (lo.min(under), hi.max(top), sum + top - under);
        }
        // No holes where it ran round a corner of a column: only what stands higher than it comes through it.
        for k in 0..spans.len() {
            let (x, z) = (k % many[0], k / many[0]);
            if spans[k].is_some() { continue; }
            let beside = [(x > 0).then(|| k - 1), (x + 1 < many[0]).then_some(k + 1), (z > 0).then(|| k - many[0]), (z + 1 < many[1]).then_some(k + many[0])];
            let of: Vec<_> = beside.into_iter().flatten().filter_map(|j| spans[j]).collect();
            let (Some(i), 3..) = (column(x as isize, z as isize), of.len()) else { continue };
            let [under, top] = [0, 1].map(|a| of.iter().map(|s| [s.0, s.1][a]).sum::<f32>() / of.len() as f32);
            if high(over(i, g.height[i])) >= top { continue; }
            spans[k] = Some((under, top));
            tops.entry(i).or_insert(g.height[i] + top - high(over(i, g.height[i])));
            sum += top - under;
        }
        let filled = spans.iter().flatten().count().max(1);
        let thick = (sum / filled as f32).max(0.03);
        hi = hi.max(lo + 0.03);
        let layers = (((hi - lo) / (0.6 * thick).max(0.05)).ceil() as usize).clamp(1, 16);
        let n = [many[0], layers, many[1]];
        let long = |x: f32| half * (1. + x * x).sqrt() * FITS;
        let step = V::new(long(a), (hi - lo) / layers as f32, long(b));
        let size = step * V::new(n[0] as f32, n[1] as f32, n[2] as f32);
        let (x, z) = ((x0 + x1 + 1) as f32 * half, (z0 + z1 + 1) as f32 * half);
        let pos = V::new(x, mid.y + a * (x - mid.x) + b * (z - mid.z), z) + up * (0.5 * (lo + hi));
        let rot = Rotation::from_rotation_arc(V::Y, up);
        let layer = |y: f32| (((y - lo) / step.y).max(0.) as usize).min(layers - 1);
        let mut rows: Vec<Option<[usize; 2]>> =
            spans.iter().map(|s| s.map(|(under, top)| [layer(under + 0.4 * step.y), layer((top - 0.4 * step.y).max(under + 0.4 * step.y))])).collect();
        // Two beside each other hold together.
        for k in 0..rows.len() {
            for j in [(k % n[0] > 0).then(|| k - 1), k.checked_sub(n[0])].into_iter().flatten() {
                let (Some(one), Some(two)) = (rows[j], rows[k]) else { continue };
                rows[k] = Some([two[0].min(one[1]), two[1].max(one[0])]);
            }
        }
        let mut left = vec![0u8; n[0] * n[1] * n[2]];
        for (k, row) in rows.iter().enumerate() {
            for y in row.iter().flat_map(|r| r[0]..=r[1]) { left[k % n[0] + n[0] * (y + n[1] * (k / n[0]))] = 255; }
        }
        // Of what lies round a point the part that is of it, and how much that is where its rim runs.
        let round = |x: f32, z: f32| {
            let (mut of, mut all) = (0., 0.);
            let [i, k] = [(x / half).floor() as isize, (z / half).floor() as isize];
            for (i, k) in (-3..=3).flat_map(|dz| (-3..=3).map(move |dx| (i + dx, k + dz))) {
                let (dx, dz) = ((i as f32 + 0.5) * half - x, (k as f32 + 0.5) * half - z);
                let w = (1. - (dx * dx + dz * dz) / (RIM * RIM)).max(0.).powi(2);
                let (i, k) = (i - 2 * x0 as isize, k - 2 * z0 as isize);
                all += w;
                if i >= 0 && k >= 0 && (i as usize) < n[0] && (k as usize) < n[2] && rows[i as usize + n[0] * k as usize].is_some() { of += w; }
            }
            of / all
        };
        let edge = BRIM * (0..rows.len()).filter(|&k| rows[k].is_some()).map(|k| {
            let [x, z] = corner(k % n[0], k / n[0]);
            round(x + 0.5 * half, z + 0.5 * half)
        }).fold(0., f32::max);
        // And where each corner of it really lies: on what it ran over, and as high as it stood there.
        let mut cast = vec![V::ZERO; (n[0] + 1) * (n[1] + 1) * (n[2] + 1)];
        for k in 0..=n[2] {
            for i in 0..=n[0] {
                let (mut top, mut from, mut to, mut many, mut gone) = (0., 0, usize::MAX, 0., Vec::new());
                for c in 0..4 {
                    let (x, z) = (i as isize - (c % 2), k as isize - (c / 2));
                    let Some(j) = column(x, z) else { continue };
                    let inside = x >= 0 && z >= 0 && (x as usize) < n[0] && (z as usize) < n[2];
                    match if inside { rows[x as usize + n[0] * z as usize] } else { None } {
                        Some(row) => (top, from, to, many) = (top + tops[&j], from.max(row[0]), to.min(row[1] + 1), many + 1.),
                        None => gone.push((g.height[j], V::new(1. - 2. * (c % 2) as f32, 0., 1. - 2. * (c / 2) as f32))),
                    }
                }
                if many == 0. { continue; }
                let [mut x, mut z] = corner(i, k);
                let mut top = top / many;
                let free = gone.iter().any(|g| g.0 < top - 0.01);
                if !free && !gone.is_empty() {
                    // As far as the wall it stood against.
                    let way = gone.iter().map(|g| g.1).sum::<V>().clamp(V::splat(-1.), V::ONE) * (0.1 * half);
                    for _ in 0..10 {
                        if g.height_at(x, z) >= top { break; }
                        (x, z) = (x + way.x, z + way.z);
                    }
                }
                let under = g.height_at(x, z).min(top - 0.01);
                if free { top = under + (ROUND * (top - under)).max(0.01); }
                if free {
                    let (from, e) = (V::new(x, 0., z), 0.2 * half);
                    let mut to = from;
                    for _ in 0..4 {
                        let way = V::new(round(to.x + e, to.z) - round(to.x - e, to.z), 0., round(to.x, to.z + e) - round(to.x, to.z - e)) / (2. * e);
                        if way.length_squared() < 0.01 { break; }
                        to -= way * ((round(to.x, to.z) - edge) / way.length_squared());
                    }
                    let stray = |by: f32| crate::math::sin(2.9 * x + 2.3 * z + by) * 0.2 * half;
                    let off = (to - from).clamp_length_max(0.7 * half);
                    (x, z) = (x + off.x + stray(0.), z + off.z + stray(2.));
                }
                for j in 0..=n[1] {
                    let part = if to > from { (j.saturating_sub(from) as f32 / (to - from) as f32).min(1.) } else { f32::from(u8::from(j >= from)) };
                    let even = step * V::new(i as f32, j as f32, k as f32) - size * 0.5;
                    cast[i + (n[0] + 1) * (j + (n[1] + 1) * k)] = rot.inverse() * (V::new(x, under + part * (top - under), z) - pos) - even;
                }
            }
        }
        let spec = Spec {
            cast: Default::default(), stuff, shape: Shape::Box { half: (size * 0.5).into() }, pos: pos.into(), rot: rot.to_array(),
            held: false, vessel: 0., water: 0., assembly: 0,
        };
        let id = self.things.add(t, &spec, heat / kg);
        let mut grid = Cells::lattice(n, step, size * -0.5, left, Vec::new());
        (grid.earth, grid.cast) = (false, cast);
        let th = self.things.get_mut(id)?;
        grid.rebuild(&spec.shape, &th.whole, &mut self.cell_cost);
        (th.place.mass, th.place.full, th.piece) = (kg, kg, true);
        th.cells = Some(Box::new(grid));
        self.things.born.push((id, id));
        self.embody(id);
        self.shaded = false;
        Some(id)
    }

    /// What swims on the pools, and burns there, for whoever draws it.
    fn swims(&mut self) {
        let World { ground: g, table: t, air, .. } = self;
        if g.aside.is_empty() && g.melts.films.is_empty() { return; }
        let (area, mut now) = (g.area(), BTreeMap::<usize, Film>::new());
        for (&(i, stuff), p) in &g.aside {
            let on = g.pool[i].stuff;
            if !liquid(t, stuff) || !liquid(t, on) || t.get(stuff).density >= t.get(on).density { continue; }
            let deep = p.mass / (t.get(stuff).density * area);
            let f = now.entry(i).or_default();
            if deep > f.deep { *f = Film { stuff, deep, burn: p.burn }; }
        }
        let were = std::mem::take(&mut g.melts.films);
        for (&i, f) in &mut now {
            let was = were.get(&i);
            if let Some(w) = was.filter(|w| w.stuff == f.stuff && (w.deep - f.deep).abs() < 0.15 * w.deep.max(f.deep) && (w.burn - f.burn).abs() < 0.1) {
                *f = *w;
            } else {
                g.pool.mark(i);
            }
            let glow = g.cover[i].burn + g.pool[i].burn + f.burn;
            if (f.burn > 0. || was.is_some_and(|w| w.burn > 0.)) && (air.glow[i] - glow).abs() > 0.05 { air.glow[i] = glow; }
        }
        for (&i, w) in were.iter().filter(|w| !now.contains_key(w.0)) {
            g.pool.mark(i);
            if w.burn > 0. { air.glow[i] = g.cover[i].burn + g.pool[i].burn; }
        }
        g.melts.films = now;
    }

    /// Every column where something lies that is so hot that it lights what is round it: where, and how strongly, 1 being
    /// a fire.
    pub fn glowing(&self, mut each: impl FnMut([f32; 3], f32)) {
        let (g, t) = (&self.ground, &self.table);
        for &i in &g.melts.bright {
            let p = &g.pool[i];
            if p.temp < BRIGHT || p.stuff == NONE || g.depth(t, i) + g.ice(i) < 0.3 * PIECE { continue; }
            each(g.center(i), ((p.temp - BRIGHT) / 640.).min(1.2));
        }
    }
}

// ── what sinks into a liquid that burns ──
//
// A liquid that burns and is lighter than what comes to it lets that through. Hotter than that boils at it turns to steam
// under it all at once, and the steam throws up what burns over it: it comes down burning and lights what it comes down on.
// The more came in the more is thrown, and the farther. What falls drop by drop is gone before it gets under (`DROPS`).

/// Of what came in under it the part that goes off at once, and the part of the heat there that goes into that.
const FLASHES: f32 = 0.35;
const SCALDS: f32 = 0.6;
/// Kilograms thrown up by each kilogram of steam, no more than such a part of what is there, and how heavy one splash is.
const TOSSES: f32 = 9.;
const SPILLS: f32 = 0.55;
const SPLASH: f32 = 0.16;
/// Metres per second that a kilogram of steam throws it at.
const TOSSED: f32 = 5.2;
/// Of what is thrown up the part that burns in the air as a ball of fire, where the table says what that gives off. And of
/// the steam the part that hangs there as a cloud: the rest is driven off.
const FIREBALL: f32 = 0.12;
const VEILS: f32 = 0.15;

impl World {
    fn boils_over(&mut self) {
        let (g, t) = (&mut self.ground, &self.table);
        if g.melts.met.is_empty() { return; }
        // Where, how much came, what it came to, how hot that is, and what boils.
        let mut blocks: BTreeMap<[usize; 2], (Vec<usize>, f32, StuffId, f32, StuffId, f32)> = BTreeMap::new();
        let w = g.w;
        g.melts.met.retain(|m| {
            let on = t.get(m.on);
            let burning = on.lines.iter().find(|l| l.over && l.air && l.heat > 0.).filter(|l| liquid(t, m.on) && m.on_temp > l.at);
            let goes = burning.is_some() && on.density < t.get(m.came).density
                && boils(t, m.came, m.temp).is_some_and(|b| b.0 + SEARS < m.on_temp);
            if goes {
                let b = blocks.entry([m.i / w / SIDE, m.i % w / SIDE]).or_insert((Vec::new(), 0., m.on, 0., m.came, m.temp));
                if b.2 == m.on && b.4 == m.came {
                    (b.1, b.3) = (b.1 + m.kg, b.3.max(m.on_temp));
                    if !b.0.contains(&m.i) { b.0.push(m.i); }
                }
            }
            !goes
        });
        for (block, (columns, came, on, hot, cold, was)) in blocks { self.spits(block, &columns, came, [on, cold], [hot, was]); }
        if self.ticks % 20 == 0 { self.ground.melts.under.retain(|_, kg| { *kg *= 0.5; *kg > 0.05 }); }
    }

    fn spits(&mut self, block: [usize; 2], columns: &[usize], came: f32, [on, cold]: [StuffId; 2], [hot, was]: [f32; 2]) {
        let (g, t) = (&mut self.ground, &self.table);
        let waits = g.melts.under.entry(block).or_default();
        *waits += came;
        // Steam keeps the two apart for a moment: what comes meanwhile gathers under it.
        if g.melts.apart.contains_key(&block) { return; }
        let came = std::mem::take(waits);
        g.melts.under.remove(&block);
        let Some((at, cost, gas)) = boils(t, cold, was) else { return };
        // All of it in that block takes part.
        let (rows, side) = (block[0] * SIDE..((block[0] + 1) * SIDE).min(g.h), block[1] * SIDE..((block[1] + 1) * SIDE).min(g.w));
        let lot: Vec<usize> = rows.flat_map(|z| side.clone().map(move |x| (z, x))).map(|(z, x)| z * g.w + x).filter(|&i| g.there(i, on) > 0.).collect();
        let burns: f32 = lot.iter().map(|&i| g.there(i, on)).sum();
        let wet: f32 = lot.iter().map(|&i| g.there(i, cold)).sum();
        let heat = SCALDS * burns * t.get(on).heat * (within(t, on, hot) - at).max(0.);
        let steam = (FLASHES * came).min(heat / cost).min(0.8 * wet);
        if steam < 0.02 || burns <= 0. { return; }
        for &i in &lot {
            let part = g.there(i, cold) / wet.max(1e-6);
            if part > 0. { g.loses(t, i, cold, steam * part); }
        }
        let mid = columns.iter().map(|&i| V::from(g.center(i)) + V::Y * g.depth(t, i)).sum::<V>() / columns.len() as f32;
        let goes = (TOSSES * steam).min(SPILLS * burns);
        for &i in &lot { let part = g.there(i, on) / burns; g.loses(t, i, on, goes * part); }
        let raw = t.get(on).lines.iter().find(|l| l.over && l.heat > 0.).map_or(NONE, |l| t.get(l.into).raw);
        let wait = (6. + 8. * self.rand()) as u8;
        self.ground.melts.apart.insert(block, wait);
        self.events.push(Event { what: What::Quench, at: mid.into(), size: (12. * steam).min(60.), stuff: on });
        for k in 0..3 { self.gas.let_out([mid.x, mid.y + 0.3 + 0.5 * k as f32, mid.z], gas, VEILS * steam / 3., at + 40.); }
        for &i in &lot { self.air.steam(i, (1. - VEILS) * steam / lot.len() as f32); }
        let flares = if raw == NONE { 0. } else { FIREBALL * goes };
        if flares > 0. { for k in 0..3 { self.gas.let_out([mid.x, mid.y + 0.5 + 0.6 * k as f32, mid.z], raw, flares / 3., hot); } }
        self.let_loose(mid + V::Y * 0.3, (0.3 * PUSHES * steam * cost).min(0.3 * MOST), cold);
        let fast = (TOSSED * crate::math::cbrt(steam)).clamp(2.2, 9.);
        let n = ((goes / SPLASH).ceil() as usize).clamp(4, 40);
        for k in 0..n {
            let [a, r, u, j]: [f32; 4] = std::array::from_fn(|_| self.rand());
            let (sin, cos) = crate::math::sin_cos(a * std::f32::consts::TAU);
            let from = self.ground.center(lot[(j * lot.len() as f32) as usize % lot.len()]);
            let out = fast * (0.15 + 0.6 * r);
            self.spray.push(Spray {
                at: [from[0], mid.y + 0.1, from[2]], vel: [cos * out, fast * (0.5 + 0.5 * u), sin * out],
                kg: (goes - flares) / n as f32, stuff: on, temp: hot, wet: 0., seed: number((j * 65536.) as usize, k),
            });
        }
    }
}
