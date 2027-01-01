//! When the ground gives, what was in a column is still here, in another column or in a moving body.
use crate::breaks::LIES;
use crate::cells::CLOD;
use crate::clods::Torn;
use crate::cells::Cells;
use crate::fields::Fields;
use crate::ground::{Ground, SOIL_DEPTH};
use crate::heaps::{Way, GIVES};
use crate::seam::STALK;
use crate::holds::MUD;
use crate::mud::{softens, SOGGY};
use crate::stuff::PRESS;
use crate::place::Place;
use crate::stuff::{Phase, Stuff, StuffId, Table, NONE};
use crate::hollows::{Caves, Gap, Shell};
use crate::hull::Hull;
use crate::things::{Shape, Spec, Thing, ThingId};
use crate::turf::{Tuft, Turf};
use crate::{Spray, World};
use rapier3d::math::Vector as V;
use std::collections::{HashMap, HashSet, VecDeque};
use std::time::Instant;

/// Metres a field can tear off in one piece. The skin that exchanges heat and water is part of this.
pub(crate) const SLICE: f32 = 0.5;
const G: f32 = 9.81;
/// Metres of ground under the lowest place there is.
const DEEP: f32 = 9.;
/// How many times as high what a bore has pressed aside stands.
const LINED: f32 = 3.5;
/// Metres the loose top of a column may stand over what it can hold before any of it runs off.
const LUMP: f32 = 0.02;
/// Metres of something loose that hide what it lies on, and what lies so thin that it is dust.
const HAND: f32 = 0.1;
const DUST: f32 = 0.002;
/// What runs from one column to the next in one step of the world, as a part of what it stands too steep over it:
/// a column that runs to all four sides comes down by half of that, and never lower than they stand.
const RUNS: f32 = 0.125;
/// Metres a second at which it goes: of what lies loose on a column no more gets to the next in one step than is under
/// way so fast. So a thin sheet of it goes down a steep place as one, and not in lots that are here in one step and gone
/// in the next.
const RACES: f32 = 4.5;
/// What has begun to run comes to rest at this part of the slope it could have stood at.
const RESTS: f32 = 0.5;
/// How many times earth runs from one column to the next in one step of the world, and how many
/// columns are looked at for it: a great heap takes some steps to come to lie.
const SLIDES: usize = 640;
const LOOKS: usize = 768;
/// The part of its strength earth holds to itself with. `strong` is how hard the ground grips what is
/// set in it, along the whole of a footing; a slice of the ground itself parts, runs, packs and gives
/// under a blow at a fifth of that.
pub(crate) const OWN: f32 = 0.2;
/// How wet it is once the water between its grains draws them together with all it can, and from where on there is ever
/// less air left between them for that.
const MOIST: f32 = 0.1;
const SOUSED: f32 = 0.6;
/// How high a cliff of earth stands, in what it holds to itself with over what a metre of it weighs (Taylor's number for
/// a sheer cut). A wall of it no thicker than a column, open on both sides, stands half as high, and a pillar a quarter.
const SHEER: f32 = 4.;
/// What stood higher than that when the world was new goes on standing until it stands so many times as high.
const SETTLED: f32 = 1.1;
/// Steps of the world after which what stands sheer is looked at again: it may have got wet since.
const SOAKS: u64 = 60;
/// Pieces of ground that crack or fall to crumbs under a pull in one step, the hardest pressed first.
const CRACKS: usize = 24;
/// Metres over the ground from which a piece of it hangs there and does not lie.
const HANGS: f32 = 0.15;
/// The part of its volume a layer loses for every ten times as much on it as it ever bore, and the seconds in
/// which most of it goes.
const CLOSE: f32 = 0.2;
const CLOSES: f32 = 0.8;

#[derive(Clone, Copy, serde::Serialize, serde::Deserialize)]
pub(crate) struct Bed {
    pub(crate) stuff: StuffId,
    pub(crate) kg: f64,
    /// Fraction of the loose volume pressed out.
    pub(crate) packed: f32,
    pub(crate) loose: bool,
    /// A layer that is nothing (`hollows`).
    pub(crate) gap: Gap,
}

impl Bed {
    pub(crate) fn depth(&self, t: &Table, area: f32) -> f32 {
        if self.gap.high > 0. { return self.gap.high; }
        self.kg as f32 * (1.0 - self.packed) / (area * t.get(self.stuff).density)
    }
}

/// A layer out of a column, its water, how warm it was and how high its top stood.
pub(crate) type Parcel = (Bed, f32, f32, f32);

/// All there is to a column under what is seen of it, to be put away.
#[derive(Clone, Default, serde::Serialize, serde::Deserialize)]
pub(crate) struct Layers {
    was: Option<f32>,
    beds: Option<Vec<Bed>>,
    lined: bool,
    hung: Option<f32>,
    worn: Option<f32>,
    silt: Vec<(StuffId, f64)>,
    lain: Vec<(StuffId, f64)>,
}

/// Untouched ground is of its own material down to one level under all of the land: a metre below the lowest of it, so
/// that a hill is a heap and can be taken away. Under that it gives way to more force. Store layers only where disturbed.
#[derive(Default)]
pub(crate) struct Terrain {
    /// That level, since the world began.
    floor: Option<f32>,
    /// What the ground is of under a column's own soil, and how many metres of that lie on it: none, where it is all of one.
    deep: Vec<(StuffId, f32)>,
    /// The columns a bore has gone by: what it pressed aside stands firmer.
    pub(crate) lined: std::collections::BTreeSet<usize>,
    pub(crate) beds: HashMap<usize, Vec<Bed>, Quick>,
    pub(crate) changed: Vec<usize>,
    /// Where it is hollow; the columns about which something has changed since `roofs` looked; those a hand holds up.
    pub(crate) caves: Caves,
    pub(crate) loosened: Vec<usize>,
    /// With how high the bed is under each; and while they move how far up they are worked out to be seen, and are.
    pub(crate) hung: std::collections::BTreeMap<usize, f32>,
    pub(crate) lift: Option<(f32, f32)>,
    /// What is seen of the hollows by patches, when each was worked out last, and how often water ran in them.
    pub(crate) shells: std::collections::BTreeMap<usize, Shell>,
    pub(crate) stamps: std::collections::BTreeMap<usize, u64>,
    pub(crate) shelled: u64,
    pub(crate) flows: u32,
    /// Kilograms of the firm base a cut has laid bare: nobody counted them before.
    bared: Vec<(StuffId, f64)>,
    /// The columns `slump` has yet to look at, each of them once.
    steep: VecDeque<usize>,
    asked: HashSet<usize, Quick>,
    /// The columns whose loose top is running.
    running: HashSet<usize, Quick>,
    /// The columns the fields lay over when the ground was last tried.
    leaned: Vec<usize>,
    /// The columns whose loose top would run on if something were not in its way.
    stopped: Vec<usize>,
    /// The columns that stand sheer, and would not if they were soaked.
    sheer: HashSet<usize, Quick>,
    /// How high each column stood that has changed since the world began.
    pub(crate) was: HashMap<usize, f32, Quick>,
    pub(crate) next_pull: u64,
    pub(crate) births: crate::clods::Births,
    /// In which round of `sync_ground` a column was asked about last.
    about: Vec<u32>,
    round: u32,
    checked: Vec<u32>,
    revision: u32,
    pub(crate) seams: crate::seam::Seams,
    /// How many looks in a row a piece of ground that came up has lain still.
    still: HashMap<u32, u32>,
    /// Blocks of ground and of anything else in the air that `bend` has yet to try in this round.
    pub(crate) bending: Vec<u32>,
    pub(crate) mires: crate::mud::Mires,
}

/// Column numbers are asked for thousands of times in a step, and come from nowhere but here.
type Quick = std::hash::BuildHasherDefault<Spread>;

#[derive(Default)]
pub(crate) struct Spread(u64);

impl std::hash::Hasher for Spread {
    fn finish(&self) -> u64 { self.0 }
    fn write(&mut self, bytes: &[u8]) { for &b in bytes { self.write_usize(usize::from(b)); } }
    fn write_usize(&mut self, i: usize) { self.0 = (self.0 ^ i as u64).wrapping_mul(0x9e37_79b9_7f4a_7c15).rotate_left(26); }
}

/// Metres from a point to the nearest part of a thing.
pub(crate) fn off(th: &Thing, p: [f32; 3]) -> f32 {
    let q = th.nearest(p);
    crate::math::hypot(crate::math::hypot(q[0] - p[0], q[1] - p[1]), q[2] - p[2])
}

/// Pascals earth holds to itself with, so wet: the less the wetter. A little water draws some of it together (`damp`),
/// from `MOIST` on with all it can and past `SOUSED` ever less; with no air left between its grains that is over.
pub(crate) fn own(s: &Stuff, wet: f32) -> f32 {
    let wet = wet.clamp(0., 1.);
    let drawn = 1. + s.damp * (wet / MOIST).min(1.) * ((1. - wet) / (1. - SOUSED)).min(1.);
    OWN * s.strong * 1000. * (1. - MUD * wet) * drawn
}

/// Whether what falls to rubble of it lies as close as earth: it raises the ground, runs and can be dug.
pub fn grain(t: &Table, stuff: StuffId) -> bool {
    let s = t.get(stuff);
    // What burns or melts on a warm day does not stay as it is.
    s.phase == Phase::Solid && !s.burnt && !s.lines.iter().any(|l| l.heat > 0. && l.drinks <= 0. || l.over && l.at < 100.)
}

impl Ground {
    /// The layers of a column as it was when the world began, from the lowest up.
    pub(crate) fn first(&self, t: &Table, i: usize) -> Vec<Bed> {
        let stood = self.land.was.get(&i).copied().unwrap_or(self.height[i]);
        let all = self.land.floor.map_or(1., |floor| (stood - floor).max(1.));
        let of = |stuff: StuffId, deep: f32| Bed { stuff, kg: f64::from(self.area() * t.get(stuff).density) * f64::from(deep), packed: 0., loose: false, gap: Gap::default() };
        let own = self.soil[i].stuff;
        match self.land.deep.get(i) {
            Some(&(under, skin)) if under != NONE && under != own && skin < all - 0.1 => vec![of(under, all - skin), of(own, skin)],
            _ => vec![of(own, all)],
        }
    }

    /// The uppermost of them.
    fn initial(&self, t: &Table, i: usize) -> Bed { self.first(t, i).pop().unwrap() }

    /// Before the world begins: under so many metres of its own soil a column is of that.
    pub fn lay_under(&mut self, stuff: StuffId, i: usize, skin: f32) {
        if self.land.deep.is_empty() { self.land.deep = crate::squares::blank(self.height.len()); }
        self.land.deep[i] = (stuff, skin.max(0.05));
    }

    pub(crate) fn column(&mut self, t: &Table, i: usize) -> &mut Vec<Bed> {
        if !self.land.beds.contains_key(&i) {
            let first = self.first(t, i);
            self.land.beds.insert(i, first);
        }
        self.land.beds.get_mut(&i).unwrap()
    }

    pub(crate) fn top(&self, t: &Table, i: usize) -> Option<Bed> {
        let c = &self.cover[i];
        if c.mass > 0. && grain(t, c.stuff) {
            Some(Bed { stuff: c.stuff, kg: c.mass as f64, packed: 0., loose: true, gap: Gap::default() })
        } else if let Some(beds) = self.land.beds.get(&i) {
            beds.last().copied()
        } else {
            Some(self.initial(t, i))
        }
    }

    /// Metres of what lies loose on a column.
    fn sheet(&self, t: &Table, i: usize) -> f32 {
        let c = &self.cover[i];
        let on = if c.mass > 0. && grain(t, c.stuff) { c.mass / (self.area() * t.get(c.stuff).density) } else { 0. };
        on + self.land.beds.get(&i).into_iter().flatten().rev().take_while(|b| b.loose).map(|b| b.depth(t, self.area())).sum::<f32>()
    }

    /// Metres of loose on a column that only run down over it, and are not seen on it: on a wall nothing loose can stay. Less
    /// of it from half a hand on, and nothing of what is thicker than one and a half; none where it can lie, however steep
    /// the heap is by itself.
    pub(crate) fn passing(&self, t: &Table, i: usize) -> f32 {
        let Some(top) = self.top(t, i).filter(|b| b.loose) else { return 0. };
        let on = self.sheet(t, i);
        let low = self.beside(i).into_iter().flatten().map(|j| self.height[j]).fold(f32::INFINITY, f32::min);
        if self.height[i] - on - low > t.get(top.stuff).friction * self.cell + LUMP { on * (1.5 - on / HAND).clamp(0., 1.) } else { 0. }
    }

    /// What a column is seen as. What lies loose on it covers it from a hand deep on; less is litter there.
    pub(crate) fn seen_as(&self, t: &Table, i: usize) -> StuffId {
        let own = self.soil[i].stuff;
        let beds = self.land.beds.get(&i).map_or(&[][..], |b| b);
        let Some(firm) = beds.iter().rposition(|b| !b.loose) else { return own };
        let (loose, under) = (&beds[firm + 1..], beds[firm].stuff);
        // What has burnt or melted up there is what it has become.
        if loose.iter().all(|b| b.stuff != own) { return own; }
        let deep = |b: &Bed| b.depth(t, self.area());
        let on = loose.iter().map(deep).sum::<f32>().max(1e-6);
        let lies = (on - self.passing(t, i)).max(0.);
        let bare = (HAND - lies).max(0.);
        let of = |stuff: StuffId| loose.iter().filter(|b| b.stuff == stuff).map(deep).sum::<f32>() * lies / on + if stuff == under { bare } else { 0. };
        loose.iter().map(|b| b.stuff).fold(under, |most, stuff| if of(stuff) > of(most) { stuff } else { most })
    }

    /// Whether a column shows bare earth however steep it stands: with something loose on top that came from
    /// elsewhere, or pressed down, or beside one that is.
    pub(crate) fn stirred(&self, t: &Table, i: usize) -> bool {
        let beds = |i: usize| self.land.beds.get(&i).map_or(&[][..], |b| b);
        let pressed = |i: usize| beds(i).iter().any(|b| b.packed > 0.01);
        !self.land.beds.is_empty()
            && (beds(i).last().is_some_and(|b| b.loose) && self.sheet(t, i) - self.passing(t, i) > LUMP || pressed(i) || self.beside(i).into_iter().flatten().any(pressed))
    }

    pub fn dig_depth(&self, t: &Table, i: usize) -> f32 {
        let area = self.area();
        let c = &self.cover[i];
        let base = self.land.beds.get(&i).map_or_else(|| self.first(t, i).iter().map(|s| s.depth(t, area)).sum(), |v| v.iter().map(|s| s.depth(t, area)).sum::<f32>());
        base + if c.mass > 0. && grain(t, c.stuff) { c.mass / (area * t.get(c.stuff).density) } else { 0. }
    }

    pub(crate) fn rise(&mut self, i: usize, dy: f32) {
        self.land.was.entry(i).or_insert(self.height[i]);
        self.height[i] += dy;
        self.land.changed.push(i);
        if !self.land.caves.rooms.is_empty() { self.land.loosened.push(i); }
        self.land.seams.stir(i, dy);
        self.look(i);
        self.stir(i);
    }

    /// Metres of a column that stand free on every side: a pillar of its ground.
    fn pillar(&self, i: usize) -> f32 {
        self.beside(i).into_iter().flatten().map(|j| self.height[i] - self.height[j]).fold(f32::INFINITY, f32::min).max(0.)
    }

    /// The world begins with the ground as it stands now.
    pub(crate) fn settled(&mut self) {
        self.land.was.clear();
        if self.near.is_empty() { self.land.floor = self.height.iter().copied().reduce(f32::min).map(|low| low - DEEP); }
    }

    /// Have `slump` look at a column: once, however often it is asked before it gets there.
    pub(crate) fn look(&mut self, i: usize) {
        if self.land.asked.insert(i) {
            self.land.steep.push_back(i);
        }
    }

    /// Pascals the top of a column holds to itself with: nothing where it lies loose, less where it is wet.
    fn bond(&self, t: &Table, i: usize, top: &Bed) -> f32 {
        if top.loose {
            return self.iced(t, i);
        }
        own(t.get(top.stuff), self.soil[i].wet(t)).max(self.iced(t, i))
    }

    /// Whether what lies loose on a column would run if it were not frozen.
    fn stays(&self, t: &Table, i: usize) -> bool {
        self.hard(t, i) && self.top(t, i).is_some_and(|b| b.loose) && self.stands_over(i, self.height[i], &|j| self.height[j]) > LUMP
    }

    /// The columns beside one: fewer than four at the edge of the world.
    pub(crate) fn beside(&self, i: usize) -> [Option<usize>; 4] {
        [
            i.checked_sub(1).filter(|_| i % self.w > 0),
            (i % self.w + 1 < self.w).then_some(i + 1),
            i.checked_sub(self.w),
            (i + self.w < self.height.len()).then_some(i + self.w),
        ]
    }

    /// Nothing loose stands steeper than it can lie. Where a column `slump` is asked to look at does, or one
    /// beside it does over that, it runs to every side it is too high over, and runs on until it lies flatter
    /// than it could have stood (`RESTS`). All of it runs at once, from the heights as they are: which column is
    /// looked at first makes no difference. `SLIDES` times and `LOOKS` columns in one step, and on from there in
    /// the steps after. `full` says whether something is in the way: over a column, from a height up to another.
    fn slump(&mut self, t: &Table, f: &Fields, full: &dyn Fn(usize, f32, f32) -> bool) {
        let mut runs: Vec<(usize, usize, f32)> = Vec::new();
        let mut done: HashSet<usize, Quick> = HashSet::default();
        // Several adjacent columns ask about the same slope. Cache only
        // within this pass, and only until a change to the surface.
        if self.land.steep.is_empty() { return; }
        if self.land.checked.is_empty() { self.land.checked = crate::squares::blank(self.height.len()); }
        self.land.revision = self.land.revision.wrapping_add(1);
        if self.land.revision == 0 { self.land.checked.fill(0); self.land.revision = 1; }
        for _ in 0..LOOKS {
            if runs.len() >= SLIDES {
                break;
            }
            let Some(i) = self.land.steep.pop_front() else { break };
            self.land.asked.remove(&i);
            for j in self.beside(i).into_iter().flatten().chain([i]) {
                if self.land.checked[j] == self.land.revision { continue; }
                let n = self.land.changed.len();
                self.give(t, f, j);
                if self.land.changed.len() == n {
                    self.land.checked[j] = self.land.revision;
                } else {
                    self.land.revision = self.land.revision.wrapping_add(1);
                    if self.land.revision == 0 { self.land.checked.fill(0); self.land.revision = 1; }
                }
            }
            let own = self.loose(t, f, i);
            // What is frozen runs when it thaws.
            if self.stays(t, i) { self.land.stopped.push(i); }
            let mut sides = [(0, 0, 0.); 8];
            let mut n = 0;
            let mut runs_now = self.land.running.remove(&i);
            for j in self.beside(i).into_iter().flatten() {
                for (from, to, top) in [(i, j, own), (j, i, self.loose(t, f, j))] {
                    let Some(top) = top else { continue };
                    runs_now |= self.over(top, 1., from, to) > LUMP;
                    sides[n] = (from, to, self.over(top, RESTS, from, to));
                    n += 1;
                }
            }
            if !runs_now {
                continue;
            }
            for &(from, to, over) in sides[..n].iter().filter(|s| s.2 > LUMP) {
                self.land.running.insert(from);
                // The other of the two may have been looked at in this step already.
                if !done.contains(&if from == i { to } else { from }) {
                    let part = self.slips(t, from, 1.).map_or(0., |s| s.1);
                    runs.push((from, to, (RUNS * over * part).min((RACES * crate::bodies::STEP / self.cell * self.sheet(t, from)).max(0.02 * LUMP))));
                }
            }
            done.insert(i);
        }
        for (from, to, deep) in runs {
            self.goes(t, from, to, deep);
            self.slide(t, full, from, to, deep);
        }
    }

    /// Metres that count of how high a column stands over the four beside it, were they as high as `of` says: all of a
    /// cliff, twice a wall that is open on both sides, four times a pillar. A corner is backed as a cliff is.
    fn stands_over(&self, i: usize, top: f32, of: &dyn Fn(usize) -> f32) -> f32 {
        let [a, b, c, d] = self.beside(i).map(|j| j.map_or(0., |j| (top - of(j)).max(0.)));
        let (x, z) = (a.min(b), c.min(d));
        a.max(b).max(c).max(d) + x.max(z) + 2. * x.min(z)
    }

    /// Firm earth stands only so high over what is beside it (`SHEER`), the less the wetter it is; water that stands
    /// against it soaks it as far up again as it is deep. What stands higher comes loose, down to `RESTS` of that, and
    /// from there on it runs (`slump`): so a pit falls in from its rim, and no needle of earth is left standing.
    fn give(&mut self, t: &Table, f: &Fields, i: usize) {
        // Over a hollow it is a roof: what bears that is for `roofs` to say.
        let shelf = self.land.caves.rooms.get(&i).map_or(f32::NEG_INFINITY, |r| r[0].hi);
        let now = |j: usize| self.height[j].max(shelf);
        if self.stands_over(i, self.height[i], &now) < LUMP {
            return;
        }
        let area = self.area();
        let c = &self.cover[i];
        let mut on = if c.mass > 0. && grain(t, c.stuff) { c.mass / (area * t.get(c.stuff).density) } else { 0. };
        let mut firm = None;
        for b in self.land.beds.get(&i).into_iter().flatten().rev() {
            if b.gap.high > 0. { return; }
            if !b.loose { firm = Some(*b); break; }
            on += b.depth(t, area);
        }
        let top = self.height[i] - on;
        let stands = self.stands_over(i, top, &now);
        // Under all that was told apart lies more of the lowest of it.
        let bed = firm.or_else(|| self.land.beds.get(&i).and_then(|b| b.first()).copied()).unwrap_or_else(|| self.initial(t, i));
        let s = t.get(bed.stuff);
        if stands < LUMP { return; }
        let weighs = s.density / (1. - bed.packed) * (s.falls(self.soil[i].wet(t)) - f.at(self.center(i), [0.; 3], s.magnetic)[1]);
        let holds = |wet: f32| SHEER * own(s, wet) / weighs * if self.land.lined.contains(&i) { LINED } else { 1. };
        // Under a pull that lifts it other rules hold.
        if weighs <= 0. || stands <= holds(1.) {
            return;
        }
        let was = |j: usize| self.land.was.get(&j).copied().unwrap_or(self.height[j]).max(shelf);
        let stood = SETTLED * self.stands_over(i, was(i), &was);
        let sides = self.beside(i);
        let bathed = sides.iter().flatten().map(|&j| self.depth(t, j) / (top - self.height[j]).max(LUMP)).fold(0., f32::max);
        let most = holds(self.soil[i].wet(t).max(2. * bathed)).max(stood).max(SHEER * self.iced(t, i) / weighs);
        if stands <= most {
            self.land.sheer.insert(i);
            return;
        }
        let (mut low, mut high) = (sides.iter().flatten().map(|&j| now(j)).fold(top, f32::min), top);
        for _ in 0..12 {
            let mid = 0.5 * (low + high);
            if self.stands_over(i, mid, &now) > RESTS * most { high = mid } else { low = mid }
        }
        let mut deep = top - low;
        self.found(t, i, on + deep);
        while deep > 1e-4 {
            let Some((b, water, temp)) = self.dig(t, i, deep) else { break };
            deep -= b.depth(t, area);
            self.deposit(t, i, b.stuff, b.kg, water, temp);
            // What lies under it may hold better.
            if self.firm(t, i).is_none_or(|b| b.stuff != bed.stuff) { break; }
        }
    }

    /// What the loose top of a column runs by: the friction of its stuff, and how hard the fields lean on it along
    /// x and z as parts of what it weighs there. None where the top is not loose, or is being lifted.
    fn loose(&self, t: &Table, f: &Fields, i: usize) -> Option<(f32, [f32; 2])> {
        let s = t.get(self.top(t, i).filter(|b| b.loose)?.stuff);
        let friction = self.slips(t, i, s.friction)?.0;
        let [ax, ay, az] = f.at(self.center(i), [0.; 3], s.magnetic);
        (ay < G).then(|| (friction, [ax / (G - ay), az / (G - ay)]))
    }

    /// Metres the loose top of one column stands higher over the next than it can lie, with so much of its
    /// friction. A stuff lies no steeper than its friction, and that is measured against the pull it feels: where
    /// a field leans on it, it lies that much less steeply the way the field leans and that much more against it.
    /// Nothing runs where the pull pins it.
    fn over(&self, (friction, lean): (f32, [f32; 2]), part: f32, from: usize, to: usize) -> f32 {
        if lean == [0.; 2] {
            return self.height[from] - self.height[to] - friction * part * self.cell;
        }
        let (x, z) = ((to % self.w) as f32 - (from % self.w) as f32, (to / self.w) as f32 - (from / self.w) as f32);
        let (friction, lean) = (friction * part, lean[0] * x + lean[1] * z);
        let pinned = 1. + friction * lean;
        if pinned <= 0. {
            return f32::NEG_INFINITY;
        }
        self.height[from] - self.height[to] - (friction - lean) / pinned * self.cell
    }

    /// So much of what lies loose on one column runs to the next, and its water with it, unless something is in
    /// the way: then it waits (`stopped`). What it lies on stays.
    fn slide(&mut self, t: &Table, full: &dyn Fn(usize, f32, f32) -> bool, from: usize, to: usize, mut deep: f32) {
        if full(to, self.height[to] + deep, self.height[from]) {
            self.land.stopped.push(from);
            return;
        }
        let soft = self.mud(t, from) > 0.;
        while deep > 1e-4 && self.top(t, from).is_some_and(|b| b.loose) {
            let Some((bed, water, temp)) = self.take(t, from, deep) else { return };
            deep -= bed.depth(t, self.area());
            let packed = if soft && softens(t.get(bed.stuff)) { SOGGY } else { 0. };
            self.lay_on(t, to, bed.stuff, bed.kg, water, temp, packed);
        }
    }

    /// What lies loose there in layers of its own: the stuff there is most of, and the kilograms of it all. What runs
    /// down over a wall does not lie there, and dust is none.
    pub(crate) fn buried_litter(&self, t: &Table, i: usize) -> (StuffId, f32) {
        let (on, off) = (self.sheet(t, i), self.passing(t, i) + DUST);
        // Mud is no heap of crumbs.
        if on <= off || self.mud(t, i) > 0. { return (NONE, 0.); }
        let loose = || self.land.beds.get(&i).into_iter().flatten().rev().take_while(|b| b.loose);
        let of = |stuff: StuffId| loose().filter(|b| b.stuff == stuff).map(|b| b.kg as f32).sum::<f32>();
        let most = loose().map(|b| (b.stuff, of(b.stuff))).fold((NONE, 0.), |most, b| if b.1 > most.1 { b } else { most }).0;
        (most, loose().map(|b| b.kg as f32).sum::<f32>() * (1. - off / on))
    }

    /// The skin of a column is of what there is most of in it. A little of anything else on top of that is dust.
    pub(crate) fn skin(&mut self, t: &Table, i: usize) {
        let area = self.area();
        let (mut deep, mut seen) = (0., Vec::<(StuffId, f32)>::new());
        for b in self.land.beds.get(&i).into_iter().flatten().rev().take_while(|b| b.gap.high <= 0.) {
            let d = b.depth(t, area).min(SOIL_DEPTH - deep);
            deep += d;
            match seen.iter_mut().find(|s| s.0 == b.stuff) {
                Some(s) => s.1 += d,
                None => seen.push((b.stuff, d)),
            }
            if deep >= SOIL_DEPTH { break; }
        }
        // Of two alike the upper one.
        let Some(stuff) = seen.into_iter().rev().max_by(|a, b| a.1.total_cmp(&b.1)).map(|s| s.0) else { return };
        let p = &mut self.soil[i];
        if p.stuff != stuff {
            p.stuff = stuff;
            p.mass = area * SOIL_DEPTH * t.get(stuff).density;
            p.full = p.mass;
        }
    }

    /// So much of a stuff comes to lie loose on a column, with so much water in it and so warm. A little of it sifts in
    /// among what lies loose there, down to more of its own stuff; as much as lies on that covers it, and then the skin
    /// is as wet and as warm as it. Water it cannot hold stands on it.
    pub(crate) fn deposit(&mut self, t: &Table, i: usize, stuff: StuffId, kg: f64, water: f32, temp: f32) {
        self.lay_on(t, i, stuff, kg, water, temp, 0.);
    }

    /// The same of what has so much pressed out of it: none, or it is mud (`mud`).
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn lay_on(&mut self, t: &Table, i: usize, stuff: StuffId, kg: f64, water: f32, temp: f32, packed: f32) {
        if packed > 0. { self.soggy(i); }
        let (area, was) = (self.area(), self.soil[i]);
        let dy = kg as f32 * (1. - packed) / (area * t.get(stuff).density);
        let beds = self.column(t, i);
        let (mut own, mut on) = (None, 0.);
        for (k, b) in beds.iter().enumerate().rev() {
            if b.stuff == stuff && b.packed == packed && b.loose {
                own = (on == 0. || dy < on).then_some(k);
                break;
            }
            if !b.loose {
                break;
            }
            on += b.depth(t, area);
        }
        match own {
            Some(k) => beds[k].kg += kg,
            None => beds.push(Bed { stuff, kg, packed, loose: true, gap: Gap::default() }),
        }
        // What grows here stands out of it until it is half as deep as that is high.
        let over: f32 = self.land.beds[&i].iter().rev().take_while(|b| b.loose).map(|b| b.depth(t, area)).sum();
        if over > SOIL_DEPTH.max(0.5 * STALK * self.thick(t, i)) { self.wither(i, t); }
        if over > SOIL_DEPTH {
            // What burnt there is under earth now, and as cold as it.
            let (c, soil) = (&mut self.cover[i], &mut self.soil[i]);
            let (old, new) = (c.cap(t), t.get(stuff).heat * kg as f32);
            if c.temp > soil.temp && old > 0. {
                let lost = (c.temp - soil.temp) * new / (old + new);
                c.temp -= lost;
                soil.add_heat(t, lost * old);
            }
        }
        self.covers(t, i, stuff, dy);
        self.rise(i, dy);
        let top = self.land.beds[&i].last().map_or(stuff, |b| b.stuff);
        self.skin(t, i);
        let part = if top == stuff { (dy / SOIL_DEPTH).min(1.) } else { 0. };
        let room = t.get(stuff).soak * kg as f32;
        // By a hair more than it holds is a share that was rounded.
        let held = if water > 1.001 * room { room } else { water };
        let now = self.soil[i].temp;
        self.below += f64::from(held);
        let wet = was.wet(t).min(1.);
        self.steep_skin(t, i, wet + (if room > 0. { held / room } else { 0. } - wet) * part, now + (temp - now) * part);
        self.pour(t, i, t.water, water - held, temp);
    }

    /// What grows on a column is rooted in its skin. Where more than the skin's depth of its ground is
    /// taken from under it, or comes to lie on it, it grows no more: it lies there as what its row says
    /// a plant is once torn (`torn`), with the water and the heat it had.
    pub(crate) fn wither(&mut self, i: usize, t: &Table) {
        let c = &mut self.cover[i];
        let torn = t.get(c.stuff).torn;
        if c.mass > 0. && torn != NONE {
            c.stuff = torn;
        }
    }

    /// A dusting is no layer of its own. Loose earth lying thinner than a lump on more of the same is
    /// part of what it lies on as soon as something pulls at the column: it comes up, parts and packs
    /// with it, and packs as close as it.
    fn bed_in(&mut self, t: &Table, i: usize) {
        let area = self.area();
        let Some(beds) = self.land.beds.get_mut(&i) else { return };
        let [.., under, top] = beds[..] else { return };
        if !top.loose || top.stuff != under.stuff || top.depth(t, area) >= LUMP {
            return;
        }
        beds.pop();
        beds.last_mut().unwrap().kg += top.kg;
        let dy = top.kg as f32 * (top.packed - under.packed) / (area * t.get(top.stuff).density);
        if dy != 0. {
            self.rise(i, dy);
        }
    }

    /// The uppermost layer of a column that holds together: what a blow has to drive out. What lies
    /// loose on it does not count, unless nothing under it holds together.
    fn firm(&self, t: &Table, i: usize) -> Option<Bed> {
        match self.land.beds.get(&i) {
            Some(beds) => beds.iter().rev().take_while(|b| b.gap.high <= 0.).find(|b| !b.loose).copied().or_else(|| self.top(t, i)),
            None => Some(self.initial(t, i)),
        }
    }

    /// What that layer (`firm`) is of, and the pascals it gives way at: twenty times what it holds to
    /// itself with, and no less than the weight of a column of it one cell deep.
    pub(crate) fn stands(&self, t: &Table, i: usize) -> Option<(StuffId, f32)> {
        let b = self.firm(t, i)?;
        Some((b.stuff, (self.bond(t, i, &b) * PRESS).max(G * t.get(b.stuff).density * self.cell)))
    }

    /// Take from that layer (`firm`), with its water. What lies loose on it stays on the column and goes down with it;
    /// what grew there grows no more (`wither`).
    pub(crate) fn dig(&mut self, t: &Table, i: usize, depth: f32) -> Option<(Bed, f32, f32)> {
        let area = self.area();
        let littered = self.cover[i].mass > 0. && grain(t, self.cover[i].stuff);
        let wet = self.soil[i].wet(t).min(1.);
        let beds = self.column(t, i);
        let under = beds.iter().rposition(|b| !b.loose).filter(|&k| beds[k].gap.high <= 0. && (littered || k + 1 < beds.len()));
        let Some(k) = under else { return self.take(t, i, depth) };
        let mut bed = beds[k];
        let full = bed.depth(t, area);
        if depth <= 0. || full <= 0. {
            return None;
        }
        if depth >= full {
            beds.remove(k);
        } else {
            bed.kg *= depth as f64 / full as f64;
            beds[k].kg -= bed.kg;
        }
        self.rise(i, -depth.min(full));
        if depth.min(full) > SOIL_DEPTH {
            self.wither(i, t);
        }
        let water = wet * t.get(bed.stuff).soak * bed.kg as f32;
        self.below -= f64::from(water);
        self.unroof(t, i);
        Some((bed, water, self.mild))
    }

    /// Tell the ground apart so far down that a metre is left of it below this depth: the firm base under
    /// a column is more of its lowest layer.
    pub(crate) fn found(&mut self, t: &Table, i: usize, depth: f32) {
        let short = depth + 1. - self.dig_depth(t, i);
        if short <= 0. {
            return;
        }
        let (area, skin) = (self.area(), self.soil[i].stuff);
        let beds = self.column(t, i);
        // All that was told apart here may have been taken, or only what fell here since may be left.
        if beds.first().is_none_or(|b| b.loose) {
            let stuff = beds.first().map_or(skin, |b| b.stuff);
            beds.insert(0, Bed { stuff, kg: 0., packed: 0., loose: false, gap: Gap::default() });
        }
        let low = &mut beds[0];
        let kg = f64::from(short * area * t.get(low.stuff).density / (1. - low.packed));
        low.kg += kg;
        let stuff = low.stuff;
        match self.land.bared.iter_mut().find(|b| b.0 == stuff) {
            Some(b) => b.1 += kg,
            None => self.land.bared.push((stuff, kg)),
        }
    }

    /// Under a pull that makes it weigh more than it can stand, or ever bore, the voids between the grains of
    /// a column close, as deep as the pull reaches: by so much for every ten times that, up to a fifth of its
    /// volume. They do not open again when the pull ends. What lies loose runs instead (`slump`). Returns the
    /// metres its top went down.
    fn press(&mut self, t: &Table, i: usize, f: &Fields, dt: f32) -> f32 {
        let [x, top, z] = self.center(i);
        let reach = top - f.low([x, z]).unwrap_or(top);
        if reach <= 0. || f.at([x, top - 0.05, z], [0.; 3], false)[1] > -0.1 * G {
            return 0.;
        }
        let Some((_, stands)) = self.stands(t, i) else { return 0. };
        self.found(t, i, reach);
        let (area, now) = (self.area(), 1. - crate::math::exp(-dt / CLOSES));
        // Pascals on the layer now, and all it ever bore.
        let (mut on, mut was, mut y, mut sunk) = (0., 0., top, 0.);
        for b in self.land.beds.get_mut(&i).into_iter().flatten().rev() {
            let deep = b.depth(t, area);
            if deep <= 0. {
                continue;
            }
            if b.gap.high > 0. { break; }
            let n = (deep / SLICE).ceil().clamp(1., 16.);
            let heavy = G * b.kg as f32 / area / n;
            let mut closed = 0.;
            for k in 0..n as usize {
                let down = 1. - f.at([x, y - deep * (k as f32 + 0.5) / n, z], [0.; 3], false)[1] / G;
                (on, was) = (on + 0.5 * heavy * down, was + 0.5 * heavy);
                closed += (CLOSE * crate::math::log10((on / was.max(stands)).max(1.))).min(0.2) / n;
                (on, was) = (on + 0.5 * heavy * down, was + 0.5 * heavy);
            }
            y -= deep;
            let more = (closed - b.packed) * now;
            if !b.loose && more > 1e-5 {
                sunk += deep * more / (1. - b.packed);
                b.packed += more;
            }
        }
        if sunk > 0. {
            self.rise(i, -sunk);
        }
        sunk
    }

    /// Everything of a column above a height, from the top: layer by layer.
    pub(crate) fn shave(&mut self, t: &Table, i: usize, to: f32) -> Vec<Parcel> {
        self.found(t, i, self.height[i] - to);
        let mut out = Vec::new();
        while self.height[i] - to > 1e-3 {
            let top = self.height[i];
            let Some((bed, water, temp)) = self.take(t, i, top - to) else { break };
            out.push((bed, water, temp, top));
        }
        out
    }

    /// The skin of a column is so wet from now on, and so warm. What water it had more came down out of it, and what it
    /// had less came up.
    pub(crate) fn steep_skin(&mut self, t: &Table, i: usize, wet: f32, temp: f32) {
        let s = &mut self.soil[i];
        let kg = wet * s.water_room(t);
        self.below += f64::from(s.water - kg);
        (s.water, s.temp) = (kg, temp);
    }

    /// Off the top of a column, so deep and no deeper than one layer. Ground is as wet all through as its skin is, so
    /// what is taken has its water, and what lies bare after it is as wet. It is warm only as deep as the skin.
    pub(crate) fn take(&mut self, t: &Table, i: usize, depth: f32) -> Option<(Bed, f32, f32)> {
        self.take_part(t, i, depth, None)
    }

    /// Pay a clod for exactly its share of a column at the instant it is born.
    /// A cut, a slide or a second hand may have taken the material in the meantime.
    pub(crate) fn take_share(&mut self, t: &Table, i: usize, stuff: StuffId, kg: f64, remaining: f64) -> Option<(Bed, f32, f32)> {
        let mut bed = self.top(t, i)?;
        if bed.stuff != stuff || bed.loose || kg <= 0. { return None; }
        bed.kg = bed.kg.min(kg);
        self.take_part(t, i, bed.depth(t, self.area()), Some((bed.kg, remaining)))
    }

    fn take_part(&mut self, t: &Table, i: usize, depth: f32, share: Option<(f64, f64)>) -> Option<(Bed, f32, f32)> {
        let mut bed = self.top(t, i)?;
        let full = bed.depth(t, self.area());
        if depth <= 0. || full <= 0. {
            return None;
        }
        let all = share.map_or(depth >= full, |(kg, _)| kg >= bed.kg);
        if let Some((kg, _)) = share {
            bed.kg = kg.min(bed.kg);
        } else if !all {
            bed.kg *= depth as f64 / full as f64;
        }
        let c = &mut self.cover[i];
        let (water, temp) = if c.mass > 0. && grain(t, c.stuff) {
            let temp = c.temp;
            let water = c.water * (bed.kg as f32 / c.mass).min(1.);
            c.water -= water;
            c.mass -= bed.kg as f32;
            if all {
                self.soil[i].charge += c.charge;
                *c = Place::of(c.ash_of, c.ash, c.area, c.temp);
            }
            (water, temp)
        } else {
            let beds = self.column(t, i);
            if all {
                beds.pop();
            } else {
                beds.last_mut()?.kg -= bed.kg;
            }
            let (skin, part) = (self.soil[i], depth.min(full) / SOIL_DEPTH);
            let (wet, over) = (skin.wet(t).min(1.), skin.temp - self.mild);
            let water = wet * t.get(bed.stuff).soak * bed.kg as f32;
            self.below -= f64::from(water);
            self.skin(t, i);
            // A column may be divided across several clods. Divide the
            // original skin heat in the same proportions as the dry mass.
            let depth_share = share.map_or(1., |(_, remaining)| (bed.kg / remaining.max(bed.kg)) as f32);
            self.steep_skin(t, i, wet, self.mild + over * (1. - part.min(depth_share)));
            if share.is_none() && !bed.loose && part > 1. {
                self.wither(i, t);
            }
            (water, self.mild + over / (part / depth_share).max(1.))
        };
        self.rise(i, -depth.min(full));
        self.unroof(t, i);
        Some((bed, water, temp))
    }
}

impl World {
    /// Dry kilograms, counting the heat-exchanging skin only as part of the column.
    pub fn earth_mass(&self, stuff: StuffId) -> f64 {
        let g = &self.ground;
        let mass = |p: &Place| {
            f64::from(if p.stuff == stuff { p.mass } else { 0. })
                + f64::from(if p.ash_of == stuff { p.ash } else { 0. })
        };
        // Ground in the air is counted as the ground counted it.
        let aloft = |th: &crate::things::Thing| th.cells.as_ref().and_then(|g| g.exact()).filter(|_| th.place.stuff == stuff);
        let mut kg = self.things.iter().map(|th| aloft(th).map_or_else(|| mass(&th.place), |kg| kg + mass(&Place { mass: 0., ..th.place }))).sum::<f64>();
        kg += g.aside.values().map(mass).sum::<f64>();
        for i in g.in_use() {
            kg += mass(&g.cover[i]);
            if let Some(beds) = g.land.beds.get(&i) {
                kg += beds.iter().filter(|b| b.stuff == stuff).map(|b| b.kg).sum::<f64>();
            } else {
                kg += g.first(&self.table, i).iter().filter(|b| b.stuff == stuff).map(|b| b.kg).sum::<f64>();
            }
        }
        kg += self.pits.iter().map(|p| p.aloft(stuff)).sum::<f64>();
        kg += self.hand.get(&stuff).map_or(0., |h| h.kg) + g.afloat(stuff);
        kg += self.spray.iter().filter(|p| p.stuff == stuff).map(|p| f64::from(p.kg)).sum::<f64>();
        kg - g.land.bared.iter().filter(|b| b.0 == stuff).map(|b| b.1).sum::<f64>()
    }

    /// Move earth from one cell to another, where it lies loose. The height field is shared by motion from the next step.
    pub fn shift_soil(&mut self, from: [f32; 3], to: [f32; 3], mut depth: f32) -> f32 {
        let (g, t) = (&mut self.ground, &self.table);
        let (Some(i), Some(j)) = (g.at(from[0], from[2]), g.at(to[0], to[2])) else { return 0. };
        if i == j || !depth.is_finite() {
            return 0.;
        }
        let mut mass = 0.;
        while depth > 1e-6 {
            let Some((b, water, temp)) = g.take(t, i, depth) else {
                break;
            };
            depth -= b.depth(t, g.area());
            g.deposit(t, j, b.stuff, b.kg, water, temp);
            mass += b.kg;
        }
        mass as f32
    }

    /// What came out of neighbouring columns at once, as one block of cells: of each column the layer, its
    /// water, how warm it was and how high its top stood. `face` is the plane it was cut along, if it was.
    /// `tufts`: what grew on the columns, of which it takes its own.
    pub(crate) fn block(&mut self, lot: &[(usize, Parcel)], face: Option<(V, V)>, tufts: &mut HashMap<usize, Tuft>) -> ThingId {
        let (g, t) = (&self.ground, &self.table);
        let area = g.area();
        let bed = lot[0].1 .0;
        let s = t.get(bed.stuff);
        let (mut x0, mut x1, mut z0, mut z1) = (usize::MAX, 0, usize::MAX, 0);
        let (mut lo, mut hi) = (f32::MAX, f32::MIN);
        for &(i, (b, _, _, top)) in lot {
            let (x, z) = (i % g.w, i / g.w);
            (x0, x1, z0, z1) = (x0.min(x), x1.max(x), z0.min(z), z1.max(z));
            (lo, hi) = (lo.min(top - b.depth(t, area)), hi.max(top));
        }
        let n = [x1 - x0 + 1, (((hi - lo) / SLICE).round() as usize).max(1), z1 - z0 + 1];
        // Clear of the hole it leaves, as a clod is.
        let wide = |k: usize| g.cell * (k as f32 - 0.05);
        let size = V::new(wide(n[0]), hi - lo, wide(n[2]));
        let step = size / V::new(n[0] as f32, n[1] as f32, n[2] as f32);
        let mut pos = [g.cell * (x0 as f32 + 0.5 * n[0] as f32), 0.5 * (lo + hi), g.cell * (z0 as f32 + 0.5 * n[2] as f32)];
        let (corner, dims) = ((V::from(pos) - size * 0.5).to_array(), n);
        let mut left = vec![0u8; n[0] * n[1] * n[2]];
        let mut kg = vec![0f64; left.len()];
        let (mut total, mut wet, mut heat, mut cap) = (0f64, 0., 0., 0.);
        for &(i, (b, water, temp, top)) in lot {
            let (x, z) = (i % g.w - x0, i / g.w - z0);
            let depth = b.depth(t, area);
            let mut layers: Vec<(usize, f32)> = (0..n[1])
                .filter_map(|y| {
                    let from = lo + step.y * y as f32;
                    let share = (top.min(from + step.y) - (top - depth).max(from)) / depth;
                    (share > 0.01).then_some((y, share))
                })
                .collect();
            if layers.is_empty() {
                layers.push(((((top - 0.5 * depth - lo) / step.y) as usize).min(n[1] - 1), 1.));
            }
            // The plane runs aslant through the cells under the lowest: they hold the wedge that is drawn.
            if let Some((at, n)) = face {
                for y in 0..layers[0].0 {
                    let high = V::from(corner) + step * V::new(x as f32 + f32::from(n.x > 0.), y as f32 + 1., z as f32 + f32::from(n.z > 0.));
                    if n.dot(high - at) > 1e-3 {
                        left[x + dims[0] * (y + dims[1] * z)] = 1;
                    }
                }
            }
            let mut rest = b.kg;
            for (k, &(y, share)) in layers.iter().enumerate() {
                let c = x + n[0] * (y + n[1] * z);
                let part = if k + 1 == layers.len() { rest } else { b.kg * share as f64 };
                rest -= part;
                kg[c] += part;
                left[c] = (255. * share * depth / step.y).round().clamp(1., 255.) as u8;
            }
            let c = s.heat * b.kg as f32 + t.get(t.water).heat * water;
            total += b.kg;
            wet += water;
            heat += temp * c;
            cap += c;
        }
        let mut shape = Shape::Box { half: (size * 0.5).into() };
        if let Some((at, n)) = face {
            if let Some(cut) = Hull::of(&shape).split(n, n.dot(at - V::from(pos))) {
                let [_, (above, shift)] = cut.halves;
                shape = Shape::Hull(above.into());
                pos = (V::from(pos) + shift).into();
            }
        }
        let spec = Spec {
            cast: Default::default(),
            stuff: bed.stuff,
            shape,
            pos, rot: [0., 0., 0., 1.], held: false, vessel: 0., water: 0., assembly: 0,
        };
        let id = self.things.add(t, &spec, heat / cap);
        let mut grid = Cells::lattice(n, step, V::from(corner) - V::from(pos), left, kg);
        let th = self.things.get_mut(id).unwrap();
        grid.rebuild(&spec.shape, &th.whole, &mut self.cell_cost);
        th.place.mass = total as f32;
        th.place.full = total as f32;
        th.place.water = wet;
        th.piece = true;
        th.cells = Some(Box::new(grid));
        let mut own = Vec::new();
        for (i, (_, _, _, top)) in lot {
            if tufts.get(i).is_some_and(|t| t.high - top < 0.01) {
                own.extend(tufts.remove(i));
            }
        }
        if !own.is_empty() {
            th.turf = Some(Box::new(Turf { tufts: own, home: pos }));
            self.turfs += 1;
        }
        self.things.born.push((id, id));
        id
    }

    fn pull_ground(&mut self) {
        let cells = self.fields.cells(&self.ground);
        let borne = self.stood_on(&cells);
        let (mut g, mut t) = (&mut self.ground, &self.table);
        let area = g.area();
        let (mut lifted, mut seen) = (HashMap::new(), HashMap::new());
        // What lies loose under a pull, or lay under the last one, may not lie as it did.
        let leaned = std::mem::take(&mut g.land.leaned);
        for &i in leaned.iter().chain(&cells) {
            g.look(i);
        }
        for &i in cells.iter().filter(|i| !borne.contains(i)) {
            if g.land.births.remaining.contains_key(&i) { continue; }
            g.bed_in(t, i);
            let s = t.get(g.soil[i].stuff);
            let pos = g.center(i);
            let [ax, ay, az] = self.fields.at(pos, [0.; 3], s.magnetic);
            let up = ay - s.falls(g.soil[i].wet(t));
            // A pillar of it is pulled at all its length, and holds by its foot alone.
            let part = SLICE.max(g.pillar(i));
            // The firm base under a column gives way only to a pull that would tear out what is set in it.
            let holds = own(s, g.soil[i].wet(t)).max(g.iced(t, i));
            if part > SLICE || up * SLICE * s.density > holds / OWN {
                g.found(t, i, part);
            }
            // What lies loose comes up as `crumbs`, or runs as `slump` has it, and packs no closer.
            let Some(b) = g.top(t, i).filter(|b| !b.loose) else {
                continue;
            };
            let s = t.get(b.stuff);
            let depth = b.depth(t, area);
            let bond = g.bond(t, i, &b) * area;
            let kg = b.kg as f32 * (part / depth).min(1.);
            let aside = (ax * ax + az * az).sqrt();
            // Pulled aside, a pillar is pried off its foot: that is as wide as the column, and pressed by its weight.
            let pry = if part > SLICE { 3. * part / g.cell * aside } else { 0. };
            if (up + pry) * kg > bond && kg > 0.01 {
                let pull = (up * up + aside * aside).sqrt();
                let wide = crate::clods::across(s, holds, 1000. * t.get(g.cover[i].stuff).roots * g.thick(t, i), pull);
                if let Some(wide) = wide {
                    // As one with what grows on it, and as deep as it is wide. The plan carries no mass: the bed and
                    // the plant stay where they are until the piece that owns them is built.
                    let (deep, mut bed) = (part.max(crate::clods::DEEP * wide), b);
                    if deep < depth { bed.kg *= deep as f64 / depth as f64; }
                    seen.insert(i, g.looks(t, i));
                    lifted.insert(i, Torn { i, bed, top: pos[1], wide });
                } else if let Some((cut, water, temp)) = g.take(t, i, part) {
                    g.deposit(t, i, cut.stuff, cut.kg, water, temp);
                }
            } else if kg * aside > bond + s.friction * kg * (-up).max(0.) {
                // Pushed along the ground harder than its bond and its weight on what is under it
                // hold: the slice stays where it is, and lies loose from here on.
                if let Some((cut, water, temp)) = g.take(t, i, SLICE) {
                    g.deposit(t, i, cut.stuff, cut.kg, water, temp);
                }
            }
        }
        // What parted in this step and shares a side face comes up as clods of one lot.
        let mut starts: Vec<usize> = lifted.keys().copied().collect();
        starts.sort_unstable();
        for start in starts {
            let Some(first) = lifted.remove(&start) else { continue };
            let mut lot = vec![first];
            let mut next = 0;
            while next < lot.len() {
                let Torn { i, bed, top, .. } = lot[next];
                next += 1;
                let floor = top - bed.depth(t, area);
                let (x, z) = (i % g.w, i / g.w);
                let around = [(x > 0).then(|| i - 1), (x + 1 < g.w).then(|| i + 1), (z > 0).then(|| i - g.w), (z + 1 < g.h).then(|| i + g.w)];
                for j in around.into_iter().flatten() {
                    if lifted.get(&j).is_some_and(|o| o.bed.stuff == bed.stuff && o.top - o.bed.depth(t, area) < top && floor < o.top) {
                        lot.push(lifted.remove(&j).unwrap());
                    }
                }
            }
            self.plan_clods(&lot, &seen);
            (g, t) = (&mut self.ground, &self.table);
        }
        g.land.leaned = cells;
        self.finish_ground();
    }

    /// The columns that what stands on them keeps where they are: earth comes up from under a house only
    /// with the house, and all of it under there together does not pull as hard as the house weighs.
    fn stood_on(&self, cells: &[usize]) -> HashSet<usize, Quick> {
        let (g, t) = (&self.ground, &self.table);
        let pulled: HashSet<usize, Quick> = cells.iter().copied().collect();
        let mut out = HashSet::default();
        for id in self.holds.feet() {
            let Some(th) = self.things.get(id).filter(|th| !th.free) else { continue };
            let [wide, _, deep] = th.extent();
            if 4. * wide * deep < g.area() { continue }
            let span = |v: f32, half: f32, n: usize| ((v - half - g.cell).max(0.) / g.cell) as usize..(((v + half).max(0.) / g.cell) as usize + 2).min(n);
            let under: Vec<usize> = span(th.pos[2], deep, g.h).flat_map(|row| span(th.pos[0], wide, g.w).map(move |col| row * g.w + col))
                .filter(|i| pulled.contains(i))
                .filter(|&i| { let [x, _, z] = g.center(i); off(th, [x, th.pos[1], z]) < 0.5 * g.cell - 0.02 })
                .collect();
            let newtons: f32 = under.iter().filter_map(|&i| {
                let b = g.top(t, i)?;
                let up = self.fields.at(g.center(i), [0.; 3], t.get(g.soil[i].stuff).magnetic)[1] - G;
                let kg = b.kg as f32 * (SLICE / b.depth(t, g.area())).min(1.);
                Some((up * kg - g.bond(t, i, &b) * g.area()).max(0.))
            }).sum();
            if newtons < self.holds.load.get(id as usize).copied().unwrap_or(0.) * 1000. {
                out.extend(under);
            }
        }
        out
    }

    /// The fields press the ground together under them, and what stands on it goes down with it: all that hangs
    /// together, by as much as its ground gave where that gave least.
    fn bear_down(&mut self) {
        let mut gave: HashMap<usize, f32, Quick> = HashMap::default();
        for i in self.fields.cells(&self.ground) {
            let by = self.ground.press(&self.table, i, &self.fields, crate::TICK);
            if by > 0. {
                gave.insert(i, by);
            }
        }
        if gave.is_empty() {
            return;
        }
        let g = &self.ground;
        let under = |th: &Thing| {
            let ([x, _, z], [wide, _, deep]) = (th.pos, th.extent());
            let cells = |v: f32, half: f32| ((v - half).max(0.) / g.cell) as usize..=((v + half).max(0.) / g.cell) as usize;
            cells(z, deep).flat_map(|row| cells(x, wide).map(move |col| row * g.w + col)).map(|i| gave.get(&i).copied().unwrap_or(0.)).fold(f32::INFINITY, f32::min)
        };
        let mut seen = vec![false; self.things.span()];
        let mut down = Vec::new();
        for first in self.holds.feet() {
            if std::mem::replace(&mut seen[first as usize], true) {
                continue;
            }
            let (mut lot, mut next, mut by) = (vec![first], 0, f32::INFINITY);
            while let Some(&id) = lot.get(next) {
                next += 1;
                if let Some(th) = self.things.get(id).filter(|_| by > 0. && self.holds.foot(id).is_some()) {
                    by = by.min(under(th));
                }
                lot.extend(self.holds.joined(id).filter(|&other| !std::mem::replace(&mut seen[other as usize], true)));
            }
            if by > 0. {
                down.extend(lot.into_iter().map(|id| (id, by)));
            }
        }
        for (id, by) in down {
            let Some(th) = self.things.get_mut(id).filter(|th| !th.free) else { continue };
            th.pos[1] -= by;
            th.moved = true;
            if let Some(b) = th.body {
                self.bodies.lower(b, by);
            }
            self.nearby.moved(id);
            self.holds.lower(id, by);
        }
    }

    /// Refit each changed patch once per batch, then check only feet within one cell
    /// (height between samples depends on the neighbouring cells).
    pub(crate) fn sync_ground(&mut self) {
        if self.ground.land.changed.is_empty() {
            return;
        }
        self.ground.reshell(&self.table);
        self.bodies.refit(&self.ground, &self.ground.land.changed);
        self.shaded = false;
        self.nearby.refresh(&self.ground, &self.things);
        let g = &mut self.ground;
        // A column may have changed many times over, and has eight others about it: ask each once.
        g.land.round = g.land.round.wrapping_add(1);
        let (round, mut about) = (g.land.round, std::mem::take(&mut g.land.about));
        if about.is_empty() { about = crate::squares::blank(g.height.len()); }
        let mut affected = crate::things::Slots::default();
        for i in g.land.changed.drain(..) {
            let (x, z) = (i % g.w, i / g.w);
            self.shades.dug(x, z, g.w);
            for row in z.saturating_sub(1)..=(z + 1).min(g.h - 1) {
                for col in x.saturating_sub(1)..=(x + 1).min(g.w - 1) {
                    if std::mem::replace(&mut about[row * g.w + col], round) != round {
                        for &id in self.nearby.over(row * g.w + col) {
                            affected.insert(id);
                        }
                    }
                }
            }
        }
        g.land.about = about;
        for id in affected.ids() {
            let Some(th) = self.things.get(id) else {
                continue;
            };
            if th.free {
                if let Some(b) = th.body {
                    self.bodies.wake(b);
                }
                continue;
            }
            self.holds.refit_foot(th, g);
        }
        if !self.crowded() { self.settle(); }
    }

    /// Ground that came up is ground again where it comes to rest: every cell of it goes into the column under
    /// it, with its water, and what hangs over a hollow falls in as crumbs. Nothing is added. A clod lies as it fell for
    /// as long as it holds its shape; when more lie about than there is room for, what has lain longest is ground first.
    fn lie_down(&mut self) {
        let (mut down, mut lumps) = (Vec::new(), Vec::new());
        let mut buried = Vec::new();
        let mut cracks = Vec::new();
        let mut seen = Vec::new();
        self.nearby.refresh(&self.ground, &self.things);
        for th in self.things.iter() {
            let Some(grid) = th.cells.as_ref().filter(|g| g.earth && th.free) else { continue };
            let Some((_, _, vel, asleep)) = th.body.and_then(|b| self.bodies.pose(b)) else { continue };
            let spin = th.body.map_or([0.; 3], |b| self.bodies.spin(b));
            let slow = |v: [f32; 3], most: f32| v.iter().map(|x| x * x).sum::<f32>() < most * most;
            // Earth that ran over it lies higher than all of it: it is in the ground, and nothing holds it up there.
            if self.ground.at(th.pos[0], th.pos[2]).is_some_and(|j| th.crest() < self.ground.stand(&self.table, j, th.pos[1]).0) {
                buried.push(th.id);
                continue;
            }
            if !(asleep || slow(vel, 0.1) && slow(spin, 0.2)) {
                continue;
            }
            let binds = |s| crate::frozen::binds(&self.table, s, &th.place);
            if th.is_clod() && crate::clods::across(self.table.get(th.place.stuff), binds(self.table.get(th.place.stuff)), 0., G).is_some() {
                seen.push(th.id);
                lumps.push((std::cmp::Reverse(self.ground.land.still.get(&th.id).copied().unwrap_or(0)), th.id));
                continue;
            }
            // It lies on the ground, not against something or across a gap.
            let tall = 0.5 * (0..3).map(|a| {
                let mut axis = [0.; 3];
                axis[a] = grid.step[a];
                crate::things::rotate(th.rot, axis)[1].abs()
            }).sum::<f32>();
            let mut hangs = Vec::new();
            let (mut on, mut most, mut hollow) = (Vec::new(), 0f32, 0f32);
            // Of what stands over one column only the lowest can lie on it.
            let mut foot: HashMap<usize, [f32; 3], Quick> = HashMap::default();
            for (i, _) in grid.cells.iter().enumerate().filter(|(_, c)| c.left > 0) {
                let p = th.to_world(grid.centre(i).into());
                let Some(j) = self.ground.at(p[0], p[2]) else { continue };
                let low = foot.entry(j).or_insert(p);
                if p[1] < low[1] { *low = p; }
            }
            for (j, p) in foot {
                let gap = p[1] - tall - self.ground.stand(&self.table, j, p[1]).0;
                if gap < HANGS { on.push(p) } else { hangs.push((p, j)) }
                most = most.max(gap);
                hollow += gap.max(0.);
            }
            let all = on.len() + hangs.len();
            if all == 0 {
                continue;
            }
            seen.push(th.id);
            let rests = self.ground.land.still.get(&th.id).copied().unwrap_or(0);
            // A clod gives way into what little is hollow under it; a slab reaches over a hollow as far as its own
            // strength holds up its weight, unless something else bears it there. A block lies as it fell.
            let clod = grid.n.iter().all(|&n| n <= 2 * CLOD) && hollow < 1.5 * LIES * all as f32;
            if clod || most <= 2. * LIES && 2 * on.len() >= all {
                if rests >= 2 {
                    down.push(th.id);
                }
                continue;
            }
            if rests != 2 || !grid.n.contains(&1) {
                continue;
            }
            hangs.retain(|&(p, j)| {
                let foot = [p[0], p[1] - tall, p[2]];
                let borne = self.nearby.over(j).iter().any(|&o| o != th.id && self.things.get(o).is_some_and(|o| off(o, foot) < HANGS));
                if borne { on.push(p) }
                !borne
            });
            let s = self.table.get(th.place.stuff);
            let reach = (binds(s) * 2. * tall / (3. * s.density * G)).sqrt();
            let far = hangs.iter().map(|&(p, _)| on.iter().map(|&q| V::from(p).distance(V::from(q))).fold(f32::INFINITY, f32::min)).fold(0., f32::max);
            if far > reach {
                cracks.push((th.id, far / reach));
            }
        }
        lumps.sort_unstable();
        down.extend(lumps.iter().take(lumps.len().saturating_sub(crate::clods::LAIN)).map(|l| l.1));
        let still = &mut self.ground.land.still;
        still.retain(|id, _| seen.contains(id));
        for &id in &seen {
            let n = still.entry(id).or_insert(0);
            *n = n.saturating_add(1);
        }
        for id in down.into_iter().chain(buried) {
            self.ground.land.still.remove(&id);
            self.unmake(id);
        }
        for (id, over) in cracks {
            self.ground.land.still.remove(&id);
            self.crumble_ground(id, over);
        }
    }

    /// A piece of ground is loose earth from now on. What of it is on the ground lies there; the rest is on its way
    /// as crumbs, as fast as it was going.
    pub(crate) fn unmake(&mut self, id: ThingId) {
        let th = self.things.get(id).unwrap();
        let grid = th.cells.as_ref().unwrap();
        let (p, units) = (th.place, grid.units() as f64);
        let (mid, vel, spin) = (V::from(th.pos), V::from(th.vel), th.body.map_or(V::ZERO, |b| self.bodies.spin(b).into()));
        let live: Vec<usize> = (0..grid.cells.len()).filter(|&i| grid.cells[i].left > 0).collect();
        let mut rest = f64::from(p.mass);
        let mut parcels = Vec::with_capacity(live.len());
        for (k, &i) in live.iter().enumerate() {
            let share = f64::from(grid.cells[i].left) / units;
            let kg = match grid.kg.get(i) {
                Some(&kg) => kg,
                None if k + 1 == live.len() => rest,
                None => f64::from(p.mass) * share,
            };
            rest -= kg;
            let at = th.to_world(grid.centre(i).into());
            parcels.push((at, kg, p.water * share as f32));
        }
        // The lowest first, so that what lies on it finds it there.
        parcels.sort_by(|a, b| a.0[1].total_cmp(&b.0[1]));
        let (x, z) = (self.ground.cell * (self.ground.w as f32 - 0.5), self.ground.cell * (self.ground.h as f32 - 0.5));
        let dense = self.ground.area() * self.table.get(p.stuff).density;
        let mut lies = true;
        for (at, kg, water) in parcels {
            let at = [at[0].clamp(0., x), at[1], at[2].clamp(0., z)];
            let j = self.ground.at(at[0], at[2]).unwrap();
            let half = 0.5 * kg as f32 / dense;
            if at[1] - half - self.ground.stand(&self.table, j, at[1]).0 > HANGS && self.airy() {
                lies = false;
                let vel = (vel + spin.cross(V::from(at) - mid)).into();
                self.scatter(Spray { at: [at[0], at[1] + half, at[2]], vel, stuff: p.stuff, temp: p.temp, ..Default::default() }, kg, water, 0.);
            } else if self.ground.land.caves.room(j, at[1]).is_some() {
                self.ground.lay_in(&self.table, j, at[1], p.stuff, kg, water, p.temp);
            } else {
                let way = Way { fields: &self.fields, things: &self.things, nearby: &self.nearby, turn: j as u32 };
                self.ground.comes_down(&self.table, j, p.stuff, kg, water, p.temp, GIVES, &way);
            }
        }
        self.shed_turf(id, lies);
        if let Some(th) = self.things.get_mut(id) {
            th.place.water = 0.;
        }
        self.end(id);
    }

    /// What a field pulls against something else is squeezed there by its own weight in that pull. Under more than
    /// it stands (`strong`) a slab of ground cracks across, and a clod falls to crumbs.
    fn squeezed(&mut self) {
        let mut over = Vec::new();
        for th in self.things.iter().filter(|th| th.free) {
            let Some(grid) = th.cells.as_ref().filter(|g| g.earth && g.squeeze.length_squared() > 1.) else { continue };
            let (a, h) = (th.turned_back(grid.squeeze.into()), th.shape.half());
            let deep = (0..3).map(|k| a[k].abs() * 2. * h[k]).fold(0., f32::max);
            let s = self.table.get(th.place.stuff);
            let load = deep * s.density / (crate::frozen::binds(&self.table, s, &th.place) / OWN);
            if load > 1. {
                over.push((load, th.id));
            }
        }
        over.sort_unstable_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        for (load, id) in over.into_iter().take(CRACKS) {
            self.crumble_ground(id, load);
        }
    }

    pub(crate) fn terrain(&mut self) {
        let pulling = self.fields.active() && self.steps >= self.ground.land.next_pull;
        if self.steps % 12 == 0 {
            self.lie_down();
            // What stood in the way of loose earth may have gone.
            for i in std::mem::take(&mut self.ground.land.stopped) {
                self.ground.look(i);
            }
        }
        if self.steps % SOAKS == 0 {
            let mut sheer: Vec<usize> = self.ground.land.sheer.drain().collect();
            sheer.sort_unstable();
            for i in sheer {
                self.ground.look(i);
            }
        }
        if !self.fields.active() {
            for i in std::mem::take(&mut self.ground.land.leaned) {
                self.ground.look(i);
            }
        }
        if self.fields.active() {
            let now = Instant::now();
            self.squeezed();
            self.bend(pulling);
            self.spent.terrain += now.elapsed().as_secs_f64();
        }
        let now = Instant::now();
        self.roofs();
        if self.fields.active() {
            if self.steps % 3 == 0 {
                self.bear_down();
            }
            self.crumbs();
        }
        if !pulling && self.ground.land.births.is_empty() && self.ground.land.changed.is_empty() && self.ground.land.steep.is_empty() {
            return;
        }
        // Earth does not run through what stands across its way, nor in under what lies as broad as a column on
        // the ground: a block in its pit. It runs in about anything narrower.
        self.nearby.refresh(&self.ground, &self.things);
        let (things, nearby, cell, w) = (&self.things, &self.nearby, self.ground.cell, self.ground.w);
        let full = |to: usize, low: f32, high: f32| {
            let p = |y| [((to % w) as f32 + 0.5) * cell, y, ((to / w) as f32 + 0.5) * cell];
            nearby.over(to).iter().filter_map(|&id| things.get(id)).any(|th| {
                if th.free && th.broad() <= 0.8 * cell { return false; }
                let (point, gap) = if th.free { (p(low), LUMP) } else { (p(high), cell) };
                // Most things above the destination are not in the path of
                // the slide. Only project when inside the expanded local box.
                if let Shape::Hull(h) = &th.shape {
                    let q = V::from(th.to_local(point));
                    if (q - h.high).max(h.low - q).max_element() > gap + 0.0001 { return false; }
                }
                off(th, point) < gap
            })
        };
        self.ground.slump(&self.table, &self.fields, &full);
        if pulling {
            self.ground.land.next_pull = self.steps + 12;
            self.pull_ground();
        } else {
            self.finish_ground();
        }
        self.spent.terrain += now.elapsed().as_secs_f64();
    }
}

impl Ground {
    /// How high a column stood before anything changed it, and its layers: none as long as nothing did.
    pub(crate) fn layers(&self, i: usize) -> Layers {
        let of = |all: &std::collections::BTreeMap<(usize, StuffId), f64>| all.range((i, 0)..=(i, StuffId::MAX)).map(|e| (e.0 .1, *e.1)).collect();
        Layers {
            was: self.land.was.get(&i).copied(),
            beds: self.land.beds.get(&i).cloned(),
            lined: self.land.lined.contains(&i),
            hung: self.land.hung.get(&i).copied(),
            worn: self.worn.get(&i).copied(),
            silt: of(&self.silt),
            lain: of(&self.lain),
        }
    }

    /// Its height is set already, and the ice and the cover on it.
    pub(crate) fn set_layers(&mut self, t: &Table, i: usize, l: Layers) {
        match l.was { Some(h) => { self.land.was.insert(i, h); } None => { self.land.was.remove(&i); } }
        match l.beds { Some(b) => { self.land.beds.insert(i, b); } None => { self.land.beds.remove(&i); } }
        match l.hung { Some(h) => { self.land.hung.insert(i, h); } None => { self.land.hung.remove(&i); } }
        match l.worn { Some(w) => { self.worn.insert(i, w); } None => { self.worn.remove(&i); } }
        if l.lined { self.land.lined.insert(i); } else { self.land.lined.remove(&i); }
        for (all, new) in [(&mut self.silt, l.silt), (&mut self.lain, l.lain)] {
            let old: Vec<_> = all.range((i, 0)..=(i, StuffId::MAX)).map(|e| *e.0).collect();
            for key in old { all.remove(&key); }
            all.extend(new.into_iter().map(|(stuff, kg)| ((i, stuff), kg)));
        }
        self.land.running.remove(&i);
        self.land.sheer.remove(&i);
        if self.land.beds.get(&i).is_some_and(|b| b.iter().any(Bed::mud)) { self.soggy(i); }
        self.note(t, i);
        if self.land.beds.contains_key(&i) { self.look(i); }
        if self.land.caves.rooms.contains_key(&i) { self.land.loosened.push(i); }
    }

    /// Somebody has been at what is under the surface.
    pub(crate) fn delved(&self, i: usize) -> bool {
        self.land.beds.contains_key(&i) || self.land.lined.contains(&i) || self.land.hung.contains_key(&i)
    }

    pub(crate) fn floor(&self) -> Option<f32> { self.land.floor }

    pub(crate) fn set_floor(&mut self, floor: Option<f32>) {
        self.land.floor = floor;
        self.land.still.clear();
        self.land.bending.clear();
        self.land.leaned.clear();
        self.land.stopped.clear();
    }
}
