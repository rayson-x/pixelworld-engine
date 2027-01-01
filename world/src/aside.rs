//! What lies on a column besides the one stuff its pool is of and the two its cover has room for: liquids that do not mix
//! with the pool, and litter too thin to be a layer of the ground. Each has the heat it has, burns, freezes and dries as
//! everything does, and goes back to the pool or the cover as soon as there is room. Liquid runs on over the pool or
//! under it: down the slope, along with the stream, and into ground that drinks it.

use crate::air::Air;
use crate::ground::{sinks, surface_turn, washes_in, Ground, DROWN, SOIL_DEPTH};
use crate::place::{breath, share_heat, Flame, Place};
use crate::stuff::{Phase, StuffId, Table, NONE};
use crate::terrain::grain;
use crate::{Event, What};

/// Metres of litter that are a layer of the ground, and no dust on it.
pub(crate) const THIN: f32 = 0.5 * SOIL_DEPTH;
/// Metres of a liquid that cling to what it lies on, and the part of what stands higher than that beside a column that
/// goes there in one turn.
const CLINGS: f32 = 0.0005;
const RUNS: f32 = 0.2;
/// How many times as deep as itself what is heavier bears what swims on it.
const BEARS: f32 = 4.;

impl Ground {
    /// Whether the cover of a column has room for it: with more of the same, on bare ground, or mixed in as the one
    /// other stuff there. What raises the ground does not mix, and ash that comes to a plant is not what that burnt to.
    pub(crate) fn room(&self, t: &Table, i: usize, stuff: StuffId) -> bool {
        let c = &self.cover[i];
        c.is_empty() || c.stuff == stuff
            || !grain(t, stuff) && (c.ash <= 0. || c.ash_of == stuff) && !(t.get(stuff).burnt && t.get(c.stuff).phase == Phase::Plant)
    }

    /// It lies on a column besides what has its place there. So much litter that it is a layer is one.
    pub(crate) fn lay_aside(&mut self, t: &Table, i: usize, mut p: Place) {
        if let Some(there) = self.aside.remove(&(i, p.stuff)) { p.joins(t, &there); }
        if t.get(p.stuff).phase != Phase::Liquid && p.mass > THIN * self.area() * t.get(p.stuff).density && !crate::melts::fresh(t, &p) {
            self.deposit(t, i, p.stuff, p.mass.into(), 0., p.temp);
            self.soil[i].charge += p.charge;
            return;
        }
        self.aside.insert((i, p.stuff), p);
    }

    /// The solids that lie so on a column.
    pub(crate) fn dust<'a>(&'a self, t: &'a Table, i: usize) -> impl Iterator<Item = &'a Place> {
        self.aside.range((i, 0)..=(i, StuffId::MAX)).map(|e| e.1).filter(|p| t.get(p.stuff).phase != Phase::Liquid)
    }

    /// One turn of all of it.
    pub(crate) fn turn_aside(&mut self, t: &Table, air: &mut Air, dt: f32, events: &mut Vec<Event>, flames: &mut Vec<Flame>) {
        let all: Vec<_> = self.aside.keys().copied().collect();
        for key in all {
            let Some(mut p) = self.aside.remove(&key) else { continue };
            let i = key.0;
            if t.get(p.stuff).phase == Phase::Liquid {
                let pool = self.pool[i];
                if pool.is_empty() || pool.stuff == p.stuff || t.get(pool.stuff).phase != Phase::Liquid {
                    self.pour(t, i, p.stuff, p.mass, p.temp);
                    self.soil[i].charge += p.charge;
                    let pool = &mut self.pool[i];
                    if p.ash > 0. && pool.stuff == p.stuff && (pool.ash <= 0. || pool.ash_of == p.ash_of) {
                        pool.ash_of = p.ash_of;
                        pool.ash += p.ash;
                        self.solid_surface(t, i, false);
                    }
                    continue;
                }
                // The heavier of the two bears the other as long as there is enough of it.
                let deep = |p: &Place| p.mass / t.get(p.stuff).density;
                let bears = if t.get(p.stuff).density > t.get(pool.stuff).density { BEARS } else { 1. / BEARS };
                if deep(&p) * bears > deep(&pool) && pool.ash <= 0. {
                    self.pool[i] = p;
                    self.stir(i);
                    p = pool;
                }
            } else if crate::melts::fresh(t, &p) {
                // It has just set: it goes on cooling as the piece it is.
            } else if self.room(t, i, p.stuff) {
                self.heap(t, i, &p);
                self.soil[i].charge += p.charge;
                continue;
            } else if grain(t, p.stuff) {
                self.aside.insert(key, p);
                continue;
            }
            self.turn_one(t, i, p, air, dt, events, flames);
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn turn_one(&mut self, t: &Table, i: usize, mut p: Place, air: &mut Air, dt: f32, events: &mut Vec<Event>, flames: &mut Vec<Flame>) {
        let (area, was, deep) = (self.area(), p.stuff, self.depth(t, i));
        let liquid = t.get(p.stuff).phase == Phase::Liquid;
        // What is lighter than the pool swims on it.
        let open = if liquid { t.get(p.stuff).density < t.get(self.pool[i].stuff).density } else { deep < DROWN };
        let airy = open && !(liquid && self.melts.airless(i));
        let on = if liquid { self.pool.quiet(i) } else { self.cover.quiet(i) };
        share_heat(t, &mut p, on, if open && liquid { crate::melts::APART * area } else { area }, dt);
        if p.stuff == t.water { sinks(t, area, &mut p, self.soil.quiet(i), dt); }
        if open { air.exchange(t, &mut p, i, 1., dt, air.speed_at(i), 0.); }
        let left = surface_turn(t, &mut p, if airy { breath(air.speed_at(i)) } else { 0. }, dt);
        air.take(i, &left);
        if left.vapor > 0. { self.melts.steams.push((i, left.vapor)); }
        let mut at = self.center(i);
        at[1] += deep;
        flames.extend(Flame::over(&p, at, left.flame));
        if left.lit { events.push(Event { what: What::Ignite, at, size: p.mass, stuff: was }); }
        if left.out { events.push(Event { what: if left.doused { What::Quench } else { What::Burnout }, at, size: p.mass, stuff: was }); }
        if left.liquid > 0. { self.pour(t, i, left.liquid_of, left.liquid, p.temp); }
        for f in left.fallen(area, p.temp) { self.heap(t, i, &f); }
        let damp = self.soil[i].wet(t);
        if p.stuff != NONE && t.get(p.stuff).burnt && damp > 0.3 {
            let kg = (washes_in(damp) * area * dt).min(p.mass);
            p.mass -= kg;
            self.soil.quiet(i).takes_in(t, p.stuff, kg);
        }
        if liquid && p.stuff == was { self.runs(t, i, &mut p, dt); }
        if p.stuff == NONE || p.mass + p.ash <= 1e-5 {
            self.soil.quiet(i).charge += p.charge;
        } else {
            self.lay_aside(t, i, p);
        }
    }

    /// To every side it stands higher than, and along with the stream it swims in.
    fn runs(&mut self, t: &Table, i: usize, p: &mut Place, dt: f32) {
        let (stuff, all, per) = (p.stuff, p.mass, t.get(p.stuff).density * self.area());
        // It sets as it runs, and runs out no thinner than that.
        let free = (all - crate::lumps::stands(t, stuff) * per).max(0.);
        let top = self.height[i] + self.depth(t, i) + all / per;
        let (x, z) = self.flow(t, i);
        for (j, along) in self.beside(i).into_iter().zip([-x, x, -z, z]) {
            let Some(j) = j else { continue };
            let there = self.height[j] + self.depth(t, j) + self.aside.get(&(j, stuff)).map_or(0., |a| a.mass / per);
            let over = (top - there - CLINGS).max(0.) * per * RUNS;
            let kg = over.max(along.max(0.) * dt / self.cell * all).min(0.25 * free).min(p.mass);
            if kg > 1e-6 {
                p.mass -= kg;
                self.melts.calm = true;
                self.pour(t, j, stuff, kg, p.temp);
                self.melts.calm = false;
            }
        }
    }
}
