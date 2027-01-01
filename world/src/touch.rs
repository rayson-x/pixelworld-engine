//! Things among everything else. Each thing meets the air around it, the ground or the water it lies in, the sky over it,
//! the flames that reach it and the things it is joined to: every tick while something goes on there, and else now and
//! then for all the time in between (`pace`). Nothing here is about a particular thing: it only brings places together so
//! that the rules of `place` can act on them.

mod batch;

use crate::breaks::LIES;
use crate::ground::{Ground, RAIN, SUN};
use crate::holds::MARGIN;
use crate::place::{bathe, breath, fanned, share_heat, share_water, Flame, Place, BATHED};
use crate::spray::{number, Spray};
use crate::stuff::Table;
use crate::things::{rotate, Bath, Thing, ThingId};
use crate::vessel::DRIP;
use crate::{Event, Quantity, What, World, TICK};
use rapier3d::math::Vector as V;

/// Most nearby flames miss a shower of debris. Only discard a pair if
/// even a point accepted by the cut's plane tests is outside the flame.
/// With sparse fires it costs less to run the original query directly.
fn fire_box(th: &Thing) -> Option<[f32; 3]> {
    let crate::things::Shape::Hull(h) = &th.shape else { return None };
    let norm = th.rot.into_iter().map(|x| x * x).sum::<f32>();
    if !(V::from(th.pos).is_finite() && V::from(th.pos).abs().max_element() <= 4096. && (norm - 1.).abs() <= 1e-4) {
        return None;
    }
    let half = h.projection_half()?;
    let mut span = V::splat(0.01);
    for (k, axis) in [V::X, V::Y, V::Z].into_iter().enumerate() {
        span += V::from(rotate(th.rot, axis.into())).abs() * half[k];
    }
    Some(span.to_array())
}

fn misses_cut(f: &Flame, th: &Thing, half: [f32; 3], wind: (f32, f32)) -> bool {
    // A 64 m cube remains within 128 m in each axis after rotation.
    // Bent jets can ask about a second point, high above the source.
    !f.bent() && f.reach <= 32. && f.misses(th.pos, half, wind) && (V::from(f.at) - V::from(th.pos)).abs().max_element() <= 64.
}

/// A join seen from either end counts once. Visit the set in increasing
/// index order, just as sorting and deduplicating did: a hot piece may
/// pass heat on to several neighbours in this very tick.
fn mark_joins(n: usize, mut joins: impl Iterator<Item = usize>) -> Vec<u64> {
    let mut words = Vec::new();
    if let Some(first) = joins.next() {
        words.resize(n.div_ceil(64), 0u64);
        for k in std::iter::once(first).chain(joins) { words[k / 64] |= 1 << (k % 64); }
    }
    words
}

fn marked(words: Vec<u64>) -> impl Iterator<Item = usize> {
    words.into_iter().enumerate().flat_map(|(word, mut bits)| {
        std::iter::from_fn(move || {
            if bits == 0 { return None; }
            let k = word * 64 + bits.trailing_zeros() as usize;
            bits &= bits - 1;
            Some(k)
        })
    })
}

#[test]
fn visiting_both_ends_in_any_order_keeps_the_same_sequence() {
    for n in [0, 1, 63, 64, 65, 1751, 16384] {
        let mut raw: Vec<_> = (0..n * 2).map(|i| (i * 83 + i % 7) % n).collect();
        let seen = marked(mark_joins(n, raw.iter().copied())).collect::<Vec<_>>();
        raw.sort_unstable();
        raw.dedup();
        assert_eq!(seen, raw);
        assert_eq!(marked(mark_joins(n, std::iter::empty())).next(), None);
    }
}

/// Seconds within which what its outside loses counts as lost at once; and by how much its strength has to be another for
/// heat's sake before what it holds is weighed again.
const AT_ONCE: f32 = 1.5;
const SOFTER: f32 = 0.04;
/// Metres along one side of the squares flames are sorted into, to find the ones near a thing.
const BIN: f32 = 4.0;
/// Kilograms of water a square metre soaks up in a second while it is dry. What comes faster runs down it.
const SOAKS: f32 = 0.06;
/// Kilograms of water a square metre takes up in a second under water, while it can.
const DRINKS: f32 = 1.;
/// How hard a stream pushes on what stands broadside in it, over its density, the area and the square of its speed: it
/// comes on in a front, with all that swims in it.
const RAMS: f32 = 1.5;
/// Metres. What is no further than this under an edge takes what runs off there, without a fall.
const NEXT: f32 = 0.15;

/// Whether a tick beside a thing changes a column so much that the rules have to look at it at once: by degrees, and by
/// kilograms of water.
fn stirred(was: &Place, now: &Place) -> bool {
    (now.temp - was.temp).abs() > 0.2 || (now.water - was.water).abs() + (now.mass - was.mass).abs() > 0.02
}

impl Thing {
    /// So much water landed on it, on so many square metres for so many seconds. A vessel takes all of it.
    fn shed(&mut self, t: &Table, kg: f32, area_time: f32) {
        if self.vessel <= 0. {
            self.film += (kg - SOAKS * area_time * (1. - self.place.wet(t)).max(0.)).max(0.);
        }
    }
}

impl Thing {
    /// How much of its height is under what stands on the ground where it is, 0..1.
    fn dips(&self, t: &Table, g: &Ground) -> f32 {
        let deep = g.at(self.pos[0], self.pos[2]).map(|i| g.stand(t, i, self.pos[1]));
        deep.filter(|d| d.1 > 0.).map_or(0., |(floor, deep)| ((floor + deep - self.base()) / (2. * self.tall()).max(0.01)).clamp(0., 1.))
    }

    /// Kilograms of water that what is under of it soaks up.
    fn soaks(&self, t: &Table) -> f32 {
        t.get(self.place.stuff).soak * (self.place.mass + self.place.ash) * self.sunk
    }

    /// The columns of the ground it stands or lies over.
    pub(crate) fn columns(&self, g: &Ground) -> Vec<usize> {
        let half = self.shape.half();
        let mut sides = [V::X * half[0], V::Y * half[1], V::Z * half[2]].map(|v| V::from(rotate(self.rot, v.into())) * V::new(1., 0., 1.));
        sides.sort_by(|a, b| b.length_squared().total_cmp(&a.length_squared()));
        let [n, m] = [sides[0], sides[1]].map(|v| ((2. * v.length() / g.cell).ceil() as usize).clamp(1, 32));
        let along = |v: V, k: usize, n: usize| v * ((2 * k + 1) as f32 / n as f32 - 1.);
        let mut on: Vec<usize> = (0..n * m).filter_map(|k| {
            let p = V::from(self.pos) + along(sides[0], k % n, n) + along(sides[1], k / n, m);
            g.at(p.x, p.z)
        }).collect();
        on.sort_unstable();
        on.dedup();
        on
    }

    /// Square metres it turns to a stream that goes past it, times the speed of that: its front, and some of what the
    /// stream runs along.
    pub(crate) fn faces(&self, past: V) -> f32 {
        let axes = [V::X, V::Y, V::Z].map(|a| V::from(rotate(self.rot, a.into())));
        axes.into_iter().zip(self.shape.fronts()).map(|(n, area)| area * n.dot(past).abs()).sum::<f32>() + 0.1 * self.shape.surface() * past.length()
    }

    /// Newtons the stream it stands in pushes it with, and so what holds that stream back: over all its faces that are
    /// under, but no more than the water there has to give within `dt`.
    fn stems(&self, t: &Table, g: &Ground, on: &[usize], dt: f32) -> V {
        let (mut mass, mut run) = (0., V::ZERO);
        for &i in on {
            let (x, z) = g.flow(t, i);
            mass += g.pool[i].mass;
            run += V::new(x, 0., z) * g.pool[i].mass;
        }
        if run == V::ZERO {
            return run;
        }
        let v = run / mass;
        let density = on.iter().map(|&i| t.get(g.pool[i].stuff).density).fold(0., f32::max);
        let axes = [V::X, V::Y, V::Z].map(|a| V::from(rotate(self.rot, a.into())));
        let push = axes.into_iter().zip(self.shape.fronts()).fold(V::ZERO, |push, (n, area)| {
            let along = n.dot(v);
            push + n * (RAMS * density * area * self.sunk * along * along.abs())
        });
        push / (1. + push.length() * dt / run.length())
    }
}

impl World {
    /// What stands on the ground as the world begins has stood there: the ground under it and what stands in it have
    /// drunk their fill.
    pub(crate) fn steep(&mut self) {
        let (g, t) = (&mut self.ground, &self.table);
        g.steep_beds(t, g.in_use());
        let breeze = self.sky.opening_wind();
        for th in self.things.iter_mut() {
            th.sunk = th.dips(t, g);
            if th.sunk > 0. && g.at(th.pos[0], th.pos[2]).is_some_and(|i| g.pool[i].stuff == t.water) {
                th.place.water = th.place.water.max(th.soaks(t));
            }
            if !th.free && th.assembly == 0 && breeze != (0., 0.) {
                // Include the prevailing wind in the initial support
                // allowance, before the first gust or joint reaction.
                let weight = (9.81 * th.mass() - th.place.borne(t)).max(0.);
                th.sample_wind(breeze, weight, t.get(th.place.stuff).strong, false);
            }
        }
    }

    /// The rules for every thing whose turn it is.
    pub(crate) fn things_meet(&mut self) {
        let _work = crate::trace::work(crate::trace::Things, "things_meet", 0);
        let mut down = self.swept().into_iter().peekable();
        let World { table, ground, air, sky, clouds, things, events, flames, holds, spray, pace, gas, shades, .. } = self;
        let t = &*table;
        let rains = clouds.rains();
        // The ticks each was looked at for. 0: not in this one.
        let mut looked = std::mem::take(&mut self.looked);
        looked.clear();
        looked.resize(things.span(), 0);
        let mut runs_there = vec![false; ground.squares().all()];
        ground.awake().for_each(|at| runs_there[at] = true);
        let mut spills = Vec::new();
        let mut ended: Vec<ThingId> = Vec::new();
        let mut dropped: Vec<ThingId> = Vec::new();
        let mut reweighed: Vec<ThingId> = Vec::new();
        let mut cracked: Vec<(ThingId, f32)> = Vec::new();
        let mut fell = 0.0;
        let mut vents = Vec::new();
        let mut runs: Vec<(ThingId, f32, u32)> = Vec::new();

        let mut visited = Vec::new();
        let wind2 = air.max_wind2();
        let (weather, notices) = things.survey();
        for mut th in weather {
            let Some(i) = ground.at(th.pos[0], th.pos[2]) else {
                let th = th.edit(notices);
                (th.pushed, th.bath, th.wind) = ([0.0; 3], None, None);
                // Over the edge of the ground and falling: gone from here.
                if th.pos[1] < -40.0 {
                    ended.push(th.id);
                }
                continue;
            };
            let at = ground.squares().of(i);
            let moving = th.free && th.moved;
            // Under a roof there is no wind for what lies loose, and what burns there keeps its smoke.
            let roofed = World::roofed(ground, shades, &th, i);
            let gust = if moving || roofed && th.free { None } else { th.gust(air, i, if air.drawn(at) { f32::INFINITY } else { wind2 }, t) };
            let blown = gust.is_some() || th.wind.is_some();
            let (shower, seen, airs) = if rains { clouds.falls_on(&th) } else { (0., th.sky, 1.) };
            let stirs = moving || blown || th.spent || shower > 0.
                || runs_there[at] && (th.sunk > 0. || !ground.pool[i].is_empty())
                || th.vessel > 0. && th.sky > 0. && sky.wets() > 0.;
            let (schedule, place) = th.schedule();
            let Some([ticks, owed]) = pace.thing(schedule, t, place, at, self.ticks, stirs) else { continue };
            let th = th.edit(notices);
            looked[th.id as usize] = ticks;
            visited.push(th.id);
            let dt = TICK * ticks as f32;
            let weather = pace.weather(owed, ticks);
            let (sun, rain) = (SUN * weather.sun * dt, RAIN * weather.rain * dt);
            let (bottom, (floor, depth)) = (th.base(), ground.stand(t, i, th.pos[1]));
            let sunk = th.dips(t, ground);
            let waterline_changed = th.sunk != sunk;
            th.sunk = sunk;
            let lies = bottom <= floor + depth + LIES;
            while down.next_if(|d| d.0 < th.id).is_some() {}
            if let Some((_, heard)) = down.next_if(|d| d.0 == th.id) {
                // It is rubble here, over as much ground as it covered.
                let soaked = th.place.water.min(t.get(th.place.stuff).soak * (th.place.mass + th.place.ash));
                if th.place.water > soaked {
                    spills.push((th.pos, th.was, th.place.water - soaked, th.place.mixed(t).temp));
                }
                ground.strew(t, th.pos, th.foot(), &Place { water: soaked, ..th.place });
                // Fine offcuts broke at the blade. Falling to the soil
                // does not break them a second time.
                if heard && !crate::cuts::offcut(th, t) {
                    events.push(Event { what: What::Shatter, at: th.pos, size: th.mass() / crate::BUCKET, stuff: th.place.stuff });
                }
                ended.push(th.id);
                continue;
            }

            // What came on it since it was looked at, from a hand or a neighbour, counts with what comes on it now.
            th.chill *= crate::math::exp(-dt / AT_ONCE);
            let mut outside = th.skin.max(th.place.temp);

            // The sky: sun and rain land on what it sees of the thing.
            let mut steam = 0.0;
            if seen > 0.0 {
                th.place.add_heat(t, sun * th.sky);
                let (rain, out) = (rain * th.sky, RAIN * shower * dt * seen);
                steam = th.place.drops(t, rain + out, if shower > 0. { clouds.cool(sky) } else { weather.temp }, seen);
                air.steam(i, steam);
                fell += rain;
                clouds.owed += out;
                th.shed(t, rain + out - steam, seen * dt);
                th.sway.pelt = th.sway.pelt.max((sky.wets() + shower).min(1.) * (th.sky / th.foot().max(1e-3)).min(1.));
            }
            // The air around it.
            let foot = th.foot();
            air.meet(t, &mut th.place, i, 1.0 - sunk, dt);
            let fresh = gas.meet(t, th, dt) * airs;
            // Even a small transfer splits a shared weather sample. It need not
            // wake a whole square every tick merely because a house stands there.
            pace.grouped[at] = false;
            pace.changes(at, self.steps);
            // What it lies in, or on.
            if sunk > 0.0 {
                let pool = ground.pool.quiet(i);
                let was = *pool;
                let wet = th.place.area * sunk;
                share_heat(t, &mut th.place, pool, wet, dt);
                if pool.stuff == t.water {
                    // It soaks up what its stuff can take, through its skin; a vessel that goes under fills at once.
                    let kg = if sunk > 0.95 && th.vessel > 0. { th.place.water_room(t) - th.place.water } else { (th.soaks(t) - th.place.water).min(DRINKS * wet * dt) };
                    let kg = kg.clamp(0., pool.mass * 0.5);
                    pool.mass -= kg;
                    th.place.add_water(t, kg, pool.temp);
                } else if crate::coats::clings(t, pool.stuff) {
                    pool.mass -= th.coats(t, pool.stuff, 0.5 * pool.mass, pool.temp);
                }
                if stirred(&was, pool) {
                    ground.pool.mark(i);
                }
            } else if bottom <= floor + MARGIN {
                let foot = foot.min(ground.area());
                let layer = if ground.ice(i) > 0. {
                    &mut ground.pool
                } else if ground.cover[i].is_empty() {
                    &mut ground.soil
                } else {
                    &mut ground.cover
                };
                let top = layer.quiet(i);
                let was = *top;
                share_heat(t, &mut th.place, top, foot, dt);
                if th.vessel <= 0.0 {
                    share_water(t, &mut th.place, top, foot, dt);
                }
                if stirred(&was, top) {
                    layer.mark(i);
                }
            }

            // Rules 3 and 4: its own lines.
            let was = th.place.stuff;
            outside -= th.place.temp;
            let wind = if roofed { 1. } else { breath(air.speed_at(i)) };
            let left = fanned(t, &mut th.place, if sunk < 0.9 && th.covered < crate::melts::COVERED { wind } else { 0. }, dt * fresh);
            th.covered *= crate::math::exp(-dt / crate::melts::SLIDES);
            // Cold that comes on its hot outside at once, water most of all, draws that together while the rest stays as
            // wide as it was: what cannot bend cracks. How many degrees it stands is the one thing its row says.
            th.chill += (outside.max(0.) + left.chill) * (AT_ONCE / dt).min(1.);
            th.skin = th.place.temp;
            let stands = t.get(th.place.stuff).shock;
            // A piece that is small already has its cracks: it cools all through.
            let whole = !th.piece || th.place.mass > crate::breaks::GRIT * t.get(th.place.stuff).density;
            if stands > 0. && th.chill > stands && whole && !th.spent {
                cracked.push((th.id, th.chill / stands));
                th.chill = 0.;
            }
            // And as hot as it is all through it bears so much less.
            let firm = th.place.firm(t);
            if (firm - th.firm).abs() > SOFTER || firm == 1. { th.firm = firm; }
            th.place.burn *= fresh;
            if roofed { gas.take(t, th.pos, &left, fresh); } else { air.take(i, &left); }
            if th.vessel > 0. {
                let soak = t.get(was).soak * (th.place.mass + th.place.ash);
                let boiled = left.vapor.min(th.place.water + left.vapor - soak);
                if boiled > 0. {
                    if !th.place.boiling {
                        events.push(Event { what: What::Boil, at: th.to_world([0., th.shape.half()[1], 0.]), size: boiled, stuff: t.water });
                    }
                    vents.push((th.id, boiled));
                }
                th.place.boiling = boiled > 0.;
                if let Some(what) = th.sets(t) {
                    events.push(Event { what, at: th.to_world([0., th.shape.half()[1], 0.]), size: th.place.stands(t), stuff: t.water });
                }
            }
            if left.liquid > 0.0 {
                // What melts off it high up falls.
                let low = th.low();
                let over = ground.at(low[0], low[2]).filter(|&j| { let (floor, deep) = ground.stand(t, j, low[1]); low[1] > floor + deep + 0.15 });
                match over {
                    Some(j) => spray.push(Spray { at: [low[0], low[1] - 0.05, low[2]], vel: th.vel, kg: left.liquid, stuff: left.liquid_of, temp: th.place.temp, wet: 0., seed: number(j, self.ticks as usize) }),
                    None if left.liquid_of == t.water => ground.pour_in(t, i, th.pos[1], left.liquid, th.place.temp),
                    None => ground.pour(t, i, left.liquid_of, left.liquid, th.place.temp),
                }
            }
            for fell in left.fallen(0., th.place.temp) {
                ground.heap_at(t, i, th.pos[1], &fell);
            }
            if left.sap > 0. { ground.sap(t, i, left.sap, th.place.temp); }
            if left.lit {
                events.push(Event { what: What::Ignite, at: th.pos, size: th.place.mass, stuff: was });
            }
            if left.out {
                let what = if left.doused || steam > 0.0 { What::Quench } else { What::Burnout };
                events.push(Event { what, at: th.pos, size: th.place.mass, stuff: was });
            }
            if th.place.burn > 0.0 {
                // A long thing burns all along its length.
                let (spots, n) = th.spots(0.8);
                let mut part = th.place;
                part.area /= n as f32;
                for at in &spots[..n] {
                    flames.extend(Flame::over(&part, *at, left.flame));
                }
            }
            if let Some(of) = th.coat.as_ref().map(|c| c.stuff) {
                let airy = sunk < 0.9 && th.covered < crate::melts::COVERED;
                if let Some(left) = th.coat_turns(t, airy, dt * fresh) {
                    if roofed { gas.take(t, th.pos, &left, fresh); } else { air.take(i, &left); }
                    if left.lit { events.push(Event { what: What::Ignite, at: th.pos, size: th.place.mass, stuff: of }); }
                }
                if let Some(mut part) = th.coat.as_deref().copied().filter(|c| c.burn > 0.) {
                    let (spots, n) = th.spots(0.8);
                    part.area /= n as f32;
                    let hot = t.get(of).lines.iter().map(|l| l.flame).fold(0., f32::max);
                    for at in &spots[..n] { flames.extend(Flame::over(&part, *at, hot)); }
                }
            }
            if left.became {
                if th.place.is_empty() {
                    ended.push(th.id);
                    continue;
                }
                if t.get(th.place.stuff).strong < 1.0 {
                    // What cannot hold itself together is a heap on the ground, if it has the ground
                    // under it; in the air it falls first.
                    if lies {
                        ground.strew(t, th.pos, th.foot(), &th.place);
                        ended.push(th.id);
                        continue;
                    }
                    th.spent = true;
                    if !th.free {
                        dropped.push(th.id);
                    }
                }
                holds.notify(th.id, crate::holds::Change::Support);
            }

            // Rule 1: water it cannot hold, or not so fast, runs off it. Out of a vessel it goes over the rim.
            let open = th.vessel > 0.;
            th.place.vessel = if open { th.holds() } else { 0. };
            let over = th.place.water - th.place.water_room(t);
            if open {
                if over > DRIP {
                    let kg = over.min(th.pours(t, dt));
                    th.place.water -= kg;
                    th.run_over(t.water, kg, spray);
                }
            } else {
                th.film = th.film.max(over).min(th.place.water);
                if th.film > 1e-4 {
                    let low = th.low();
                    let j = ground.at(low[0], low[2]).unwrap_or(i);
                    // Down on the ground it is gone at once. Higher up it gathers till a drop falls.
                    let (floor, deep) = ground.stand(t, j, low[1]);
                    let near = low[1] <= floor + deep + LIES;
                    if near || th.film > DRIP.max(7. * RAIN * (sky.rain + shower) * TICK * th.sky) {
                        th.place.water -= th.film;
                        if near {
                            ground.pour_in(t, j, low[1], th.film, th.place.temp);
                        } else {
                            runs.push((th.id, th.film, owed));
                        }
                        th.film = 0.;
                    }
                }
            }

            // The wind on it and the water under it.
            th.bath = None;
            let mass = th.mass();
            let borne = V::Y * th.place.borne(t);
            if !th.free {
                let gust = if waterline_changed { th.gust(air, i, wind2, t) } else { gust };
                if th.wind != gust || waterline_changed && gust.is_some() {
                    th.wind = gust;
                    holds.notify(th.id, crate::holds::Change::Pull);
                }
                // What stands in a stream is pushed by it. Weighed again when that has changed by a good part.
                let mut now = V::ZERO;
                if sunk > 0. {
                    let on = th.columns(ground);
                    now = th.stems(t, ground, &on, dt);
                    if now != V::ZERO {
                        ground.shove(t, &on, [-now.x * dt, -now.z * dt], [0.; 2]);
                    }
                }
                let was = V::from(th.pushed) - borne;
                if (now - was).length() > 0.25 * now.length().max(was.length()) + 0.1 * mass {
                    th.pushed = (now + borne).into();
                    holds.notify(th.id, crate::holds::Change::Pull);
                }
            } else {
                th.pushed = borne.into();
                let dense = t.get(ground.pool[i].stuff).density;
                let lift = if sunk > 0.0 { 9.81 * dense * th.shape.volume() } else { 0.0 };
                if moving || sunk > 0. {
                    let weight = (9.81 * mass - borne.y - lift * sunk).max(0.);
                    th.sample_wind(if roofed { (0., 0.) } else { air.wind_at(i) }, weight, t.get(th.place.stuff).strong, lies);
                } else {
                    th.wind = gust;
                }
                if sunk > 0.0 {
                    let (fx, fz) = ground.flow(t, i);
                    th.bath = Some(Bath { top: floor + depth, lift, dense, run: [fx, fz] });
                }
            }
            if !th.free {
                holds.notify(th.id, crate::holds::Change::Weight(th, ground, &self.pressed));
            }
            if (mass - th.weighed).abs() > 0.02 * th.weighed {
                th.weighed = mass;
                reweighed.push(th.id);
            }
        }

        // Things joined to each other pass heat and water through the join, whenever one of the two is looked at.
        let ids = || visited.iter().copied();
        let joins = mark_joins(holds.list.len(), ids().flat_map(|id| holds.of(id)).copied());
        for k in marked(joins) {
            let h = &mut holds.list[k];
            let since = (self.ticks + 1 - std::mem::replace(&mut h.met, self.ticks + 1)).min(u32::MAX as u64) as u32;
            if h.broken { continue; }
            let Some((a, b)) = h.b.and_then(|b| things.pair_mut(h.a, b)) else { continue };
            let ticks = [h.a, b.id].iter().map(|&id| looked[id as usize]).filter(|&n| n > 0).fold(since, u32::min);
            let dt = TICK * ticks as f32;
            share_heat(t, &mut a.place, &mut b.place, h.area, dt);
            if a.vessel <= 0.0 && b.vessel <= 0.0 {
                share_water(t, &mut a.place, &mut b.place, h.area, dt);
            }
        }
        for id in ids() {
            if let Some(th) = things.get_mut(id) { th.turn.end(t, &th.place, looked[id as usize]); }
        }
        self.looked = looked;

        self.rained += fell;
        for id in reweighed {
            if let Some((b, mass)) = self.things.get(id).and_then(|th| Some((th.body?, th.mass()))) {
                self.bodies.set_mass(b, mass);
            }
        }
        for (at, vel, kg, temp) in spills {
            self.spill(at, vel, kg, temp);
        }
        if !runs.is_empty() {
            self.nearby.refresh(&self.ground, &self.things);
            for (id, kg, ticks) in runs {
                self.run_off(id, kg, ticks);
            }
        }
        for id in ended {
            self.end(id);
        }
        for id in dropped {
            self.let_go(id, [0.0; 3]);
        }
        for (id, over) in cracked {
            let Some(limit) = self.thing(id).map(|th| self.limit(th)) else { continue };
            self.shatter(crate::breaks::Knock { id, speed: limit * over, ..Default::default() }, limit);
        }
        if !vents.is_empty() {
            let start = std::time::Instant::now();
            for (id, kg) in vents {
                self.vent(id, kg);
            }
            self.spent.phase += start.elapsed().as_secs_f64();
        }
    }

    /// Water that ran down a thing for so many ticks leaves it at its lowest edge: onto what is right under that, or it
    /// falls from there, and what left first is further down already.
    fn run_off(&mut self, id: ThingId, kg: f32, ticks: u32) {
        let n = ((kg / DRIP) as usize).clamp(1, 3);
        for k in 0..n {
            let World { table: t, ground, air, things, nearby, spray, steps, .. } = self;
            let seed = number(id as usize ^ (*steps as usize) << 7, k);
            let Some(th) = things.get(id) else { return };
            let (at, vel, temp) = (th.eave((seed & 0xffff) as f32 / 65536., (seed >> 16) as f32 / 65536.), th.vel, th.place.temp);
            let (at, kg) = ([at[0], at[1] - 0.03, at[2]], kg / n as f32);
            let Some(i) = ground.at(at[0], at[2]) else {
                ground.ran_off += kg;
                continue;
            };
            let under = V::new(at[0], at[1] - NEXT, at[2]);
            let next = nearby.over(i).iter().filter(|&&o| o != id).filter_map(|&o| Some((V::from(things.get(o)?.nearest(under.into())).distance(under), o)));
            if let Some((_, next)) = next.filter(|n| n.0 < NEXT).min_by(|a, b| a.0.total_cmp(&b.0)) {
                let next = things.get_mut(next).unwrap();
                let area = next.foot().min(ground.area());
                let steam = next.place.drops(t, kg, temp, area);
                air.steam(i, steam);
                next.shed(t, kg - steam, area * TICK);
                next.ruffle(kg);
            } else {
                let falls = (seed >> 8 & 0xff) as f32 / 256. * (ticks - 1) as f32 * TICK;
                let mut far = (0.5 * 9.81 * falls * falls).min(at[1] - ground.height[i] - ground.depth(t, i) - NEXT);
                if far > 0. {
                    // Not through what is on its way.
                    for o in nearby.over(i).iter().filter(|&&o| o != id).filter_map(|&o| things.get(o)) {
                        let (e, top) = (o.extent(), o.pos[1] + o.extent()[1]);
                        if top < at[1] && (at[0] - o.pos[0]).abs() < e[0] && (at[2] - o.pos[2]).abs() < e[2] {
                            far = far.min(at[1] - top - NEXT);
                        }
                    }
                }
                let far = far.max(0.);
                let (at, vel) = ([at[0], at[1] - far, at[2]], [vel[0], vel[1] - (2. * 9.81 * far).sqrt(), vel[2]]);
                spray.push(Spray { at, vel, kg, stuff: t.water, temp, wet: 0., seed });
            }
        }
    }

    /// Each burning patch and the furthest point reached along its plume, in world metres.
    pub fn flame_tips(&self) -> impl Iterator<Item = ([f32; 3], [f32; 3])> + '_ {
        self.visible_flames.iter().map(|f| (f.at, f.tip(self.air.wind)))
    }

    /// Every flame heats the ground and the things it reaches.
    pub(crate) fn flames_reach(&mut self, dt: f32) {
        let _work = crate::trace::work(crate::trace::Things, "flames_reach", self.flames.len());
        let World { table, ground, air, things, flames, bins, fields, shades, .. } = self;
        let t = &*table;
        let mut long = Vec::new();
        for flame in flames.iter_mut() {
            flame.still = shades.over(ground, flame.at) > flame.at[1] + 0.3;
            let wind = match ground.at(flame.at[0], flame.at[2]) {
                Some(i) => air.breeze(i),
                None => air.wind,
            };
            if fields.active() {
                flame.bend(crate::air::Air::draft_at(fields, flame.at, wind), wind);
            }
            ground.lick(t, flame, wind, dt);
        }
        if flames.is_empty() || things.is_empty() {
            return;
        }
        // Sort the flames into squares, so that a thing only looks at the ones near it.
        let bw = ((ground.w as f32 * ground.cell / BIN).ceil() as usize).max(1);
        let bh = ((ground.h as f32 * ground.cell / BIN).ceil() as usize).max(1);
        bins.resize(bw * bh, Vec::new());
        for b in bins.iter_mut() {
            b.clear();
        }
        let square = |v: f32, n: usize| ((v / BIN).floor().max(0.0) as usize).min(n - 1);
        let mut far = 0.0f32;
        for (k, f) in flames.iter().enumerate() {
            bins[square(f.at[2], bh) * bw + square(f.at[0], bw)].push(k as u32);
            far = far.max(f.width());
        }
        // A flame leans downwind by at most this much more.
        far += 0.4 * (air.wind.0.abs() + air.wind.1.abs()).min(10.0);
        let (surfaces, notices) = things.survey();
        for th in surfaces {
            let e = th.extent();
            let (x0, x1) = (square(th.pos[0] - e[0] - far, bw), square(th.pos[0] + e[0] + far, bw));
            let (z0, z1) = (square(th.pos[2] - e[2] - far, bh), square(th.pos[2] + e[2] + far, bh));
            let hull = matches!(th.shape, crate::things::Shape::Hull(_));
            // A dense bin can amortise a tighter box over many queries.
            // Cache the attempt, including failure, for this whole visit.
            let mut bound = None;
            // A thing follows its hottest part: flames are added up stretch by stretch along it, and the
            // stretch with the most flame on it counts.
            let mut on = [0.0f32; 6];
            let mut at = [[0.0f32; 3]; 6];
            let mut all = 0.0f32;
            let mut temp = 0.0f32;
            for bz in z0..=z1 {
                for bx in x0..=x1 {
                    let group = &bins[bz * bw + bx];
                    if hull && bound.is_none() && group.len() >= 8 {
                        bound = Some(fire_box(&th));
                    }
                    for &k in group {
                        let f = &flames[k as usize];
                        // Most flames in a nearby square still miss the whole box.
                        // Reject them before rotating into the part's frame.
                        if !hull && f.misses(th.pos, e, air.wind) {
                            continue;
                        }
                        if bound.flatten().is_some_and(|half| misses_cut(f, &th, half, air.wind)) {
                            continue;
                        }
                        let mut near = th.nearest(f.at);
                        let mut share = f.reaches(near, air.wind);
                        if f.bent() {
                            // The part beside a tilted flame can be hotter than the part by its foot.
                            let side = th.nearest(f.along(th.pos));
                            let there = f.reaches(side, air.wind);
                            if there > share {
                                (near, share) = (side, there);
                            }
                        }
                        if share > 0.0 {
                            let j = th.stretch(near, 0.8);
                            on[j] += f.burn * share;
                            for (sum, n) in at[j].iter_mut().zip(near) {
                                *sum += f.burn * share * n;
                            }
                            all += f.burn * share * f.area;
                            temp = temp.max(f.temp);
                        }
                    }
                }
            }
            let (j, most) = on.iter().enumerate().fold((0, 0.0f32), |a, (j, &b)| if b > a.1 { (j, b) } else { a });
            // The heat transfer is zero outside the flame.
            if most <= 0. { continue; }
            if th.shape.sides().into_iter().fold(0., f32::max) > 0.6 { long.push(th.id); }
            let th = th.edit(notices);
            // Until it burns itself, where the flames are on it is where it will catch.
            if th.place.burn <= 0.0 {
                th.hot = th.to_local([at[j][0] / most, at[j][1] / most, at[j][2] / most]);
            }
            bathe(t, &mut th.place, temp, most.min(BATHED), all, dt);
            if let Some(c) = &mut th.coat { bathe(t, c, temp, most.min(BATHED), all, dt); }
        }
        for id in long { self.in_lengths(id); }
    }

    /// Share an amount of a quantity among everything within `radius` of a point, by size.
    /// `falls`: it comes down from the point and lands on what is under it, however far below. False: there is nothing.
    pub(crate) fn spread(&mut self, q: Quantity, at: [f32; 3], radius: f32, amount: f32, temp: f32, falls: bool) -> bool {
        if q == Quantity::Heat && amount > 0. { self.lengths_at(at, radius); }
        self.spread_to(q, at, radius, amount, temp, falls, None)
    }

    #[allow(clippy::too_many_arguments)]
    fn spread_to(&mut self, q: Quantity, at: [f32; 3], radius: f32, amount: f32, temp: f32, falls: bool, candidates: Option<&[ThingId]>) -> bool {
        if q == Quantity::Motion { return false; }
        let cell = self.ground.cell;
        let r = radius.max(cell * 0.5);
        // Keep long, continuous stretches compact without changing the
        // column order, or the single rounding of the total area.
        let mut cells = Vec::<std::ops::Range<usize>>::new();
        let mut count = 0usize;
        let (x0, x1) = (((at[0] - r) / cell).floor() as i32, ((at[0] + r) / cell).ceil() as i32);
        let (z0, z1) = (((at[2] - r) / cell).floor() as i32, ((at[2] + r) / cell).ceil() as i32);
        // A large pulse may cover a whole map. Outside columns cannot
        // contribute, but outside objects can still be hit below.
        for z in z0.max(0)..=z1.min(self.ground.h as i32 - 1) {
            for x in x0.max(0)..=x1.min(self.ground.w as i32 - 1) {
                let (cx, cz) = ((x as f32 + 0.5) * cell, (z as f32 + 0.5) * cell);
                if crate::math::hypot(cx - at[0], cz - at[2]) > r {
                    continue;
                }
                if let Some(i) = self.ground.at(cx, cz) {
                    // What is liquid there reaches from its bed to its top.
                    let over = at[1] - self.ground.height[i];
                    if falls || (over - over.clamp(0., self.ground.depth(&self.table, i))).abs() <= r + 0.75 {
                        count += 1;
                        if let Some(run) = cells.last_mut().filter(|run| run.end == i) {
                            run.end += 1;
                        } else {
                            cells.push(i..i + 1);
                        }
                    }
                }
            }
        }
        // A small spark right on a corner may miss all four cell centres.
        if q == Quantity::Charge && cells.is_empty() {
            if let Some(i) = self.ground.at(at[0], at[2]) {
                if (self.ground.height[i] - at[1]).abs() <= r + 0.75 + self.ground.depth(&self.table, i) {
                    count = 1;
                    cells.push(i..i + 1);
                }
            }
        }
        let disc = std::f32::consts::PI * r * r;
        let mut hit: Vec<(ThingId, f32)> = Vec::new();
        let mut check = |th: &Thing| {
            let near = th.nearest(at);
            let (dx, dy, dz) = (near[0] - at[0], near[1] - at[1], near[2] - at[2]);
            let away = if falls { crate::math::hypot(dx, dz) } else { (dx * dx + dy * dy + dz * dz).sqrt() };
            if away <= r && !(falls && dy > 0.3) {
                hit.push((th.id, (0.25 * th.shape.surface()).min(disc)));
            }
        };
        if let Some(ids) = candidates {
            for th in ids.iter().filter_map(|&id| self.things.get(id)) { check(th); }
        } else {
            for th in self.things.iter() { check(th); }
        }
        let area = self.ground.area();
        let total = count as f32 * area + hit.iter().map(|h| h.1).sum::<f32>();
        let cells = cells.into_iter().flatten();
        if total <= 0.0 {
            return false;
        }
        let per = amount / total;
        if q == Quantity::Charge {
            if amount > 0.0 && amount.is_finite() {
                self.charge_given += amount as f64;
                for (id, size) in hit {
                    self.electrify(crate::charge::Site::Body(id), per * size);
                }
                for i in cells {
                    self.electrify(self.surface(i), per * area);
                }
            }
            return true;
        }
        let t = &self.table;
        for (id, size) in hit {
            let Some(th) = self.things.get_mut(id) else { continue };
            match q {
                Quantity::Heat => {
                    th.place.heat_patch(t, per * size, 4. * size);
                    if let Some(c) = &mut th.coat { c.heat_patch(t, per * size, 4. * size); }
                }
                Quantity::Water => {
                    if let Some(i) = self.ground.at(th.pos[0], th.pos[2]) {
                        self.air.steam(i, th.place.drops(t, per * size, temp, size));
                    } else {
                        th.place.add_water(t, per * size, temp);
                    }
                }
                Quantity::Charge | Quantity::Motion => unreachable!(),
            }
        }
        for i in cells {
            let each = per * area;
            match q {
                Quantity::Heat => self.ground.warm(t, i, each),
                Quantity::Water => {
                    let c = &mut self.ground.cover[i];
                    let mut kg = each;
                    if !c.is_empty() {
                        let caught = (c.water_room(t) - c.water).max(0.0).min(kg);
                        c.add_water(t, caught, temp);
                        kg -= caught;
                    }
                    self.ground.pour(t, i, t.water, kg, temp);
                }
                Quantity::Charge | Quantity::Motion => unreachable!(),
            }
        }
        true
    }
}
