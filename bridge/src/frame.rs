//! The frame packet: everything the picture needs to know about things, in a handful of buffers it takes once a
//! frame. A row for each thing (how it is), a store of shapes (what they look like, in runs of 32
//! triangles), and for each way of drawing one list of runs to draw, each with the pose of its thing.
//!
//! What `World.frame` hands over. A key whose content has not changed is not there.
//!
//!   lists   18 lists of instances, each the buffer of a `MultiMesh` with colours and custom data. One for each `Way` of what
//!           the camera sees, in the order they stand there, and the same again for what is out of sight and may still throw
//!           a shadow into it. Null: as it was.
//!   ranges  only after `frame_ranges(true)`: [list, byte offset, bytes, …] for lists that kept their length
//!   shapes, rows    [layer, bytes, …] for the layers of the two stores that have changed
//!   gone    x, z and how far about it, where something has just gone: what is left of it lies on the ground there
//!   burn    how much light what burns throws on the ground, by squares of two metres
//!   blobs   liquid in the air that is a body of it, twelve numbers each (`blobs` in `lib.rs`)
//!
//! An instance: 12 numbers of its pose (3 x 4), then 8:
//!   a run of triangles    0 0 0 1, row, run, 0, 0
//!   a voxel               its middle x y z, how much of it is left, row, run, one bit for each face that is bare, 0
//!   a crumb (`Chip`)      how it goes x y z, how wet, stuff, °C, a number of its own 0..1, 0 a crumb or 1 a drop of liquid;
//!                         2: water that drips, and where the °C stand 1 in the thick of it, 0 at its side
//!
//! A run: 96 vertices of 8 numbers, place x y z, u v, which way it faces, second u v, tint; 16 runs a layer. The last three are
//! packed (`skin.rs`: `facing`, `spare`, `tint`).
//!
//! A row: 8 texels for each thing, 256 rows a layer.
//!   0  how wet it looks, °C, how hard it burns, charred        1  how much is left, charge, its own number, 0 box 1 rod 2 ball
//!   2  size of the whole it belongs to, its stuff              3  where it sits in that, how hard it flames
//!   4  the spot flames reach hardest, how sound it still is    5  where the whole stood; 1 cut from the ground, -1 set from a melt
//!   6  size of a voxel of it, layer of its skin + 64 x layer of its breaks
//!   7  the water in a vessel (`brim`); of leaves the last: how withered
use std::collections::HashMap;
use std::hash::{Hash, Hasher};
use std::rc::Rc;
use std::sync::Arc;

use godot::prelude::*;
use world::hull::Hull;
use world::things::{Shape, Thing, ThingId};
use world::World;

use crate::carve::{Carvers, Job};
use crate::skin::{dot, facing, flat, hash, land, move_by, spare, splinter, tint, vert, Maker, Plane, Skin, Vert, V3};

/// Vertices of one run, runs in one layer of the shape store, texels of a vertex.
const RUN: usize = 96;
const RUNS: usize = 16;
const RUN_FLOATS: usize = RUN * 8;
/// Texels of a row, rows in one layer.
const ROW: usize = 8;
const ROWS: usize = 256;
const INSTANCE: usize = 20;
/// What broke stays this long after it is gone: its rubble shows with the next picture of the ground.
const LINGER: f32 = 0.05;
/// Crumbs in the air are drawn as lumps: how wide each of one parcel is, as a part of the side of all of it, and
/// how many lumps there are of all of them together at the most, the smallest left out first.
const LUMPS: [f32; 6] = [0.62, 0.5, 0.4, 0.32, 0.25, 0.2];
const LUMPS_ALL: usize = 9000;

/// Ways of drawing, one list each.
#[derive(Clone, Copy, PartialEq)]
enum Way {
    Solid,
    Eaten,
    Glass,
    Leaf,
    Flame,
    Pool,
    Chip,
    Cell,
    /// Earth that came up out of the ground: blades hang off its edges, and none of those is worn bright.
    Clod,
}
pub const WAYS: usize = 9;

/// What the camera sees: planes that face out of it, which way the sun's light runs, and the lowest ground it falls on
/// there. No planes: everything.
#[derive(Default)]
pub struct Sight {
    pub planes: Vec<Plane>,
    pub light: V3,
    pub low: f32,
}

impl Sight {
    /// Seen; or only its shadow might be; or neither.
    pub fn of(&self, p: V3, r: f32) -> Option<bool> {
        // A shadow falls from its top down to the lowest ground in the picture, but no farther than so many metres. A lamp
        // still throws one into the picture from so far off.
        const FALL: f32 = 50.;
        const LAMP: f32 = 6.;
        let fall = ((p[1] + r - self.low) / (-self.light[1]).max(0.05)).clamp(0., FALL);
        let mut seen = true;
        for (n, d) in &self.planes {
            let far = dot(*n, p) - d - r;
            seen &= far <= 0.;
            if far - LAMP + (dot(*n, self.light) * fall).min(0.) > 0. {
                return None;
            }
        }
        Some(seen)
    }

    /// The sun creeps on all day: up to a degree, the tip of a shadow stays well within what `LAMP` leaves over.
    fn same(&self, now: &Sight) -> bool {
        self.planes == now.planes && self.low == now.low && (0..3).map(|a| (self.light[a] - now.light[a]).powi(2)).sum::<f32>() < 0.0175 * 0.0175
    }
}

/// What the shape and the way of drawing want to know of a stuff.
#[derive(Clone, Copy, PartialEq, Default)]
enum Kind {
    #[default]
    Plain,
    Wood,
    Char,
    Thatch,
    Cloth,
    /// Breaks into lumps.
    Stone,
    Glass,
    Leaf,
}

impl Kind {
    /// The word its row in the table has under `draw`.
    fn of(draw: &str) -> Kind {
        match draw {
            "wood" => Kind::Wood,
            "char" => Kind::Char,
            "thatch" => Kind::Thatch,
            "cloth" => Kind::Cloth,
            "stone" => Kind::Stone,
            "glass" => Kind::Glass,
            "leaf" => Kind::Leaf,
            _ => Kind::Plain,
        }
    }
    fn way(self) -> Way {
        match self {
            Kind::Leaf => Way::Leaf,
            Kind::Glass => Way::Glass,
            _ => Way::Solid,
        }
    }
    /// Its broken ends are splinters.
    fn torn(self) -> bool {
        matches!(self, Kind::Wood | Kind::Char | Kind::Thatch | Kind::Cloth)
    }
}

/// Everything `Shapes.body` asks for.
#[derive(Clone, PartialEq, Eq, Hash)]
struct Want {
    stuff: StringName,
    shape: &'static str,
    size: [i32; 3],
    /// `Thing::top` in thousandths, and which convex block it is.
    top: [i32; 2],
    form: u64,
    look: StringName,
    hollow: bool,
    variant: i32,
    lean: i32,
    /// A piece: both ends broken off.
    torn: bool,
}

#[derive(Default)]
struct Run {
    runs: Vec<u32>,
}

#[derive(Default)]
struct Store {
    floats: Vec<f32>,
    dirty: Vec<bool>,
    spare: Vec<u32>,
    next: u32,
}

impl Store {
    fn put(&mut self, verts: &[Vert]) -> Rc<Run> {
        let mut runs = Vec::with_capacity(verts.len().div_ceil(RUN));
        for part in verts.chunks(RUN) {
            let run = self.spare.pop().unwrap_or_else(|| {
                self.next += 1;
                self.next - 1
            });
            let (layer, at) = (run as usize / RUNS, run as usize * RUN_FLOATS);
            if self.dirty.len() <= layer {
                self.dirty.resize(layer + 1, false);
                // Take the memory a scene needs once and touch all of it: the system hands pages out slowly, and
                // would do it in the very frame something breaks.
                let most = self.floats.len().max(256 * RUNS * RUN_FLOATS);
                self.floats.resize(most.max((layer + 1) * RUNS * RUN_FLOATS), 0.);
            }
            self.dirty[layer] = true;
            let to = &mut self.floats[at..at + RUN_FLOATS];
            let from = part.as_flattened();
            to[..from.len()].copy_from_slice(from);
            to[from.len()..].fill(0.);
            runs.push(run);
        }
        Rc::new(Run { runs })
    }

    fn drop(&mut self, run: Rc<Run>) {
        if let Ok(run) = Rc::try_unwrap(run) {
            self.spare.extend(run.runs);
        }
    }
}

struct Row {
    id: ThingId,
    want: Want,
    /// The skin of the unbroken thing: what a piece is cut from.
    mother: Option<Arc<Skin>>,
    run: Option<Rc<Run>>,
    way: Way,
    piece: bool,
    revision: u64,
    /// The last cut asked for, 0 once it is there.
    ask: u64,
    /// Middle of a cell, its share of a full one, the sides that show.
    cubes: Vec<[f32; 5]>,
    pose: [f32; 12],
    texels: [f32; ROW * 4],
    size: V3,
    fire: Option<Rc<Run>>,
    pool: Option<Rc<Run>>,
    fill: f32,
    gone: Option<f32>,
}

impl Row {
    fn seen(&self, sight: &Sight) -> Option<bool> {
        sight.of([self.pose[3], self.pose[7], self.pose[11]], 0.5 * dot(self.size, self.size).sqrt() + 0.3)
    }
}

mod kept;
mod visible;
use visible::{Marks, Screen};

#[derive(Default)]
pub struct Frame {
    pending: Marks,
    spare_marks: Marks,
    burning: Marks,
    containers: Marks,
    inspection: Marks,
    // Temperature may change on the second substep before the third
    // publishes it. Never discard unconsumed changes at a motion step.
    next_read: Marks,
    screen: Screen,
    dressed: bool,
    rows: Vec<Option<Row>>,
    spare: Vec<usize>,
    /// By the number of the thing.
    slots: Vec<Option<usize>>,
    row_floats: Vec<f32>,
    row_dirty: Vec<bool>,
    store: Store,
    carvers: Carvers,
    asked: u64,
    skins: HashMap<Want, (Arc<Skin>, Rc<Run>)>,
    fires: HashMap<(&'static str, [i32; 3]), Rc<Run>>,
    /// Lumps by stuff, shape, size and variant: the ground comes up in pieces of a size.
    lumps: HashMap<(u16, &'static str, [i32; 3], u32), Rc<Run>>,
    cube: Option<Rc<Run>>,
    /// Seen, then those only their shadows are.
    lists: [Vec<[f32; INSTANCE]>; WAYS * 2],
    sight: Sight,
    /// Something in the picture moved, or something came, went or changed its way of being drawn: the lists are to be made anew.
    stirred: bool,
    /// What is drawn off its place, since it swings with a blow (`World::swaying`).
    swaying: Vec<ThingId>,
    chips: usize,
    crumbs: Vec<Vector3>,
    shine: f32,
    lit: bool,
    /// Makes the skin of a whole thing. Until the view gives one, no shapes are kept at all.
    pub dresser: Option<Callable>,
    pub layers: Vec<i32>,
    kinds: Vec<Kind>,
    sent: [PackedByteArray; WAYS * 2],
    /// Only a reader that explicitly opts in accepts partial buffer updates.
    pub ranges: bool,
    refresh: bool,
    pub rings: f32,
    pub bark: f32,
    /// Voxel parts as cubes, not as a mesh.
    pub cubes: bool,
}

fn snap(size: V3, by: f32) -> [i32; 3] {
    size.map(|x| (x / by).round() as i32)
}

/// Every row is about the point where the outside has its thing: that stays, whatever is shot out of it.
fn pose(th: &Thing) -> [f32; 12] {
    let [x, y, z, w] = th.rot;
    let p = th.stood();
    [
        1. - 2. * (y * y + z * z), 2. * (x * y - z * w), 2. * (x * z + y * w), p[0],
        2. * (x * y + z * w), 1. - 2. * (x * x + z * z), 2. * (y * z - x * w), p[1],
        2. * (x * z - y * w), 2. * (y * z + x * w), 1. - 2. * (x * x + y * y), p[2],
    ]
}

/// Which way a roof falls, or whether a trunk stands in the ground: `Bodies._lean`.
fn lean(sim: &World, th: &Thing, look: &str) -> i32 {
    let m = pose(th);
    if look == "trunk" {
        let foot = th.to_world([th.origin[0], th.origin[1] - th.whole.half[1], th.origin[2]]);
        return sim.ground.at(foot[0], foot[2]).is_some_and(|i| foot[1] < sim.ground.height[i]) as i32;
    }
    let (along, across) = (-m[6], -m[4]);
    let sign = |x: f32| (x * 99.).round().signum() as i32 * i32::from((x * 99.).round() != 0.);
    if along.abs().max(across.abs()) < 0.1 || m[5].abs() < 0.4 {
        0
    } else if along.abs() >= across.abs() {
        sign(along)
    } else {
        2 * sign(across)
    }
}

/// The world made it thinner than what it broke off (hollow, burnt, or a ball): not a slice of the whole.
fn thinner(th: &Thing) -> bool {
    let (half, full) = (th.shape.half(), th.whole.half);
    let long = match th.shape {
        Shape::Ball { .. } => return true,
        Shape::Hull(_) => return false,
        Shape::Rod { .. } => 1,
        Shape::Box { .. } => (0..3).fold(0, |m, a| if full[a] > full[m] { a } else { m }),
    };
    (0..3).any(|a| a != long && half[a] < full[a] - 0.002)
}

/// Which way the shell of a vessel lies open, and whether it has an end wall: `Bodies._lean`.
fn shell(th: &Thing) -> i32 {
    let (half, full, at) = (th.shape.half(), th.whole.half, th.whole.at);
    let ax = if half[0] / full[0] <= half[2] / full[2] { 0 } else { 2 };
    let end = if full[ax] - half[ax] - at[ax].abs() < 0.06 { (at[ax] * 99.).round() as i32 } else { 0 };
    11 + ax as i32 * 5 + end.signum()
}

/// Where the water in a vessel stands and how it lies, for the row: `Thing::brim`, and on the last 2 more where the sky
/// sees it, and 4 for each fifteenth of the thickest rain that falls into it; less than nought where it has set, -1 or, where
/// the sky sees it, -3. In steps too small to see: what lies still is not sent again.
fn brim(th: &Thing) -> [f32; 4] {
    let [level, x, z, stir] = th.brim();
    let by = |x: f32, n: f32| (x * n).round() / n;
    if stir < 0. { return [by(level - th.origin[1], 2000.), by(x, 1000.), by(z, 1000.), if th.sky > 0. { -3. } else { -1. }]; }
    let falls = 2. * f32::from(u8::from(th.sky > 0.)) + 4. * (th.sway.pelt * 15.).round();
    [by(level - th.origin[1], 2000.), by(x, 1000.), by(z, 1000.), by(stir.min(0.98), 50.) + falls]
}

/// The cuts that made a piece of its whole, in the whole's frame. An outer face is no cut.
fn cuts(th: &Thing, torn: bool) -> Vec<Plane> {
    let (at, full) = (th.whole.at, th.whole.half);
    let mut out = Vec::new();
    if let Shape::Hull(h) = &th.shape {
        let mut lost = false;
        for (face, (n, d)) in h.faces.iter().zip(&h.planes) {
            let n = n.to_array();
            if dot(n, n) <= 0.5 {
                lost = true;
            } else if !th.whole.skin(face) {
                out.push((n, d + dot(n, at)));
            }
        }
        // Both sides of a flake can pass for the outside, and a face too small has no direction. It ends where it
        // ends all the same: nothing is drawn larger than it is.
        for a in 0..3 {
            if !lost && h.high[a] - h.low[a] > 0.02 {
                continue;
            }
            for (s, edge) in [(-1., -h.low[a] - at[a]), (1., h.high[a] + at[a])] {
                if edge < full[a] - 0.0002 {
                    let mut n = [0.; 3];
                    n[a] = s;
                    out.push((n, edge));
                }
            }
        }
        return out;
    }
    let half = th.shape.half();
    let long = (0..3).fold(0, |m, a| if half[a] > half[m] { a } else { m });
    let small = half[0].min(half[1]).min(half[2]);
    for a in 0..3 {
        for s in [-1., 1.] {
            let edge = s * at[a] + half[a];
            if edge > full[a] - 0.002 {
                continue;
            }
            let mut n = [0.; 3];
            n[a] = s;
            let mut mid = at;
            mid[a] = s * edge;
            let wide = f32::hypot(half[(a + 1) % 3], half[(a + 2) % 3]);
            let end = torn && a == long;
            let deep = if end { (half[a] * 0.4).min(0.14) } else { (small * 0.3).min(0.05) };
            let seed = th.whole.id as i64 * 7 + (mid[0] * 91. + mid[1] * 57. + mid[2] * 33.) as i64 + a as i64 * 2 + (s > 0.) as i64;
            splinter((n, edge), mid, wide, deep, if end { 3 } else { 1 }, seed, &mut out);
        }
    }
    out
}

/// How a thing is now. True when the eye could tell.
fn read(sim: &World, kinds: &[Kind], th: &Thing, row: &mut Row) -> bool {
    read_values(sim, kinds, th, &mut row.texels, &mut row.fill)
}

fn read_values(sim: &World, kinds: &[Kind], th: &Thing, texels: &mut [f32; ROW * 4], fill: &mut f32) -> bool {
    let p = &th.place;
    let left = p.left();
    let blaze = th.blazes();
    let fierce = if kinds[p.stuff as usize] == Kind::Char && blaze == p.burn { 0. } else { blaze };
    let mut changed = false;
    // No vessel has leaves: where the others have their brim these have how much of them is withered.
    if kinds[p.stuff as usize] == Kind::Leaf { changed |= super::differs(&mut texels[31], p.withered(&sim.table), 0.02); }
    for (k, now, by) in [
        (0, th.shines(&sim.table), 0.02), (1, p.temp, 2.), (2, blaze, 0.02), (3, if p.ash > 0. { 1. - left } else { 0. }, 0.01),
        (4, left, 0.01), (5, p.charge.min(1.), 0.02), (15, fierce, 0.02),
        (16, th.hot[0] - th.origin[0], 0.02), (17, th.hot[1] - th.origin[1], 0.02), (18, th.hot[2] - th.origin[2], 0.02), (19, p.sound(), 0.01),
    ] {
        changed |= super::differs(&mut texels[k], now, by);
    }
    super::differs(fill, th.fill(), 0.01) || changed
}

fn bytes(from: &[f32]) -> PackedByteArray {
    let mut out = PackedByteArray::new();
    fill(&mut out, from);
    out
}

/// The reader has let go of what it was given last frame, so this writes over the same memory.
fn fill(to: &mut PackedByteArray, from: &[f32]) {
    let raw = raw(from);
    to.resize(raw.len());
    to.as_mut_slice().copy_from_slice(raw);
}

fn raw(from: &[f32]) -> &[u8] {
    // SAFETY: all f32 bytes are initialized. The view borrows the same
    // memory for no longer than the floats and never writes through it.
    unsafe { std::slice::from_raw_parts(from.as_ptr().cast(), std::mem::size_of_val(from)) }
}

/// None means send the full list. Keep the ordinary path for any count
/// change: a new MultiMesh allocation invalidates all previous contents.
/// For a fixed count, combine close writes and prefer a single upload
/// when the copy would already touch half the buffer.
fn changed_ranges(old: &[u8], new: &[u8]) -> Option<Vec<std::ops::Range<usize>>> {
    const PAGE: usize = 96 * INSTANCE * std::mem::size_of::<f32>();
    if old.len() != new.len() { return None; }
    let mut spans: Vec<std::ops::Range<usize>> = Vec::new();
    let mut total = 0;
    for (i, (a, b)) in old.chunks(PAGE).zip(new.chunks(PAGE)).enumerate() {
        if a == b { continue; }
        let start = i * PAGE;
        let end = start + b.len();
        if let Some(last) = spans.last_mut().filter(|last| start <= last.end + PAGE) {
            total += end - last.end;
            last.end = end;
        } else {
            if spans.len() >= 12 { return None; }
            spans.push(start..end);
            total += b.len();
        }
        if total * 2 >= new.len() { return None; }
    }
    Some(spans)
}

/// Its own faces, about this point of its frame: the skin of a shape the view has none for, or fresh all over. One of
/// many faces is a rough lump: no two of them catch the light alike.
fn faces(hull: &Hull, from: V3, layer: f32, bright: f32) -> Vec<Vert> {
    let mut out = Vec::new();
    for (k, (face, (n, _))) in hull.faces.iter().zip(&hull.planes).enumerate() {
        let rough = if hull.faces.len() > 14 { 0.66 + 0.24 * hash(k as i64, hull.faces.len() as i64, 71) + 0.12 * n.y.max(0.) } else { 1. };
        let look = tint([bright * rough; 3]);
        let p: Vec<V3> = face.iter().map(|p| std::array::from_fn(|a| p[a] - from[a])).collect();
        for k in 1..p.len() - 1 {
            out.extend([p[0], p[k + 1], p[k]].map(|p| vert(p, flat(p, n.to_array()), n.to_array(), layer, look)));
        }
    }
    out
}

impl Frame {
    /// A piece by the look of what it broke off.
    pub fn look(&self, id: ThingId) -> StringName {
        let row = self.slots.get(id as usize).copied().flatten().and_then(|s| self.rows[s].as_ref());
        row.map(|r| r.want.look.clone()).unwrap_or_default()
    }

    fn layer(&self, stuff: u16) -> f32 {
        self.layers.get(stuff as usize).copied().unwrap_or(0) as f32
    }

    fn kind(&self, stuff: f32) -> Kind {
        self.kinds.get(stuff as usize).copied().unwrap_or_default()
    }

    fn cap(&self, th: &Thing) -> f32 {
        if self.kind(th.place.stuff as f32) == Kind::Wood { self.rings } else { self.layer(th.place.stuff) }
    }

    fn enter(&mut self, row: Row) -> usize {
        let id = row.id as usize;
        let slot = self.spare.pop().unwrap_or_else(|| {
            self.rows.push(None);
            self.rows.len() - 1
        });
        self.pending.set(slot, true);
        self.screen.set(slot, &row, &self.sight);
        self.rows[slot] = Some(row);
        if self.slots.len() <= id {
            self.slots.resize(id + 1, None);
        }
        self.slots[id] = Some(slot);
        self.stirred = true;
        slot
    }

    fn retire(&mut self, slot: usize, row: Row) {
        for run in [row.run, row.fire, row.pool].into_iter().flatten() {
            self.store.drop(run);
        }
        self.pending.set(slot, false);
        self.burning.set(slot, false);
        self.containers.set(slot, false);
        self.next_read.set(slot, false);
        self.screen.remove(slot);
        self.spare.push(slot);
        self.stirred = true;
    }

    /// `home`: where the middle of what it broke off was when that was whole.
    fn row(&self, sim: &World, th: &Thing, want: Want, mother: Option<Arc<Skin>>, home: Option<V3>, piece: bool) -> Row {
        let mut row = Row {
            id: th.id, want, mother, run: None, way: Way::Solid, piece, revision: u64::MAX, ask: 0, cubes: vec![], pose: pose(th),
            texels: [0.; ROW * 4], size: th.outer().map(|x| x * 2.), fire: None, pool: None, fill: 0., gone: None,
        };
        let (own, at, full) = (th.whole.id as i64, th.sat(), th.whole.half);
        let t = &mut row.texels;
        t[4] = 1.;
        t[6] = hash(own, own >> 13, 71);
        t[7] = match th.shape { Shape::Rod { .. } => 1., Shape::Ball { .. } => 2., _ => 0. };
        for a in 0..3 {
            t[8 + a] = full[a] * 2.;
            t[12 + a] = at[a];
            t[20 + a] = home.map_or_else(|| row.pose[a * 4 + 3] - (0..3).map(|k| row.pose[a * 4 + k] * at[k]).sum::<f32>(), |h| h[a]);
        }
        // What it is cut from: 1 the ground, -1 what had melted and set where it had run to.
        t[23] = if th.cells.as_ref().is_some_and(|c| c.is_cast()) { -1. } else { row.mother.as_ref().is_some_and(|m| m.bed.is_some()) as u8 as f32 };
        t[11] = th.place.stuff as f32;
        if th.vessel > 0. {
            t[28..32].copy_from_slice(&brim(th));
        }
        read(sim, &self.kinds, th, &mut row);
        row
    }

    /// What there is in the world to draw, by the numbers of its table.
    pub fn learn(&mut self, table: &world::stuff::Table) {
        self.kinds = std::iter::once(Kind::Plain).chain(table.all().iter().map(|s| Kind::of(&s.draw))).collect();
    }

    /// It is not drawn any more, whatever becomes of it.
    pub fn leave(&mut self, id: ThingId) {
        let Some(slot) = self.slots.get_mut(id as usize).and_then(Option::take) else { return };
        if let Some(row) = self.rows[slot].take() { self.retire(slot, row); }
    }

    /// A thing a scene placed.
    pub fn take_in(&mut self, sim: &World, id: ThingId, stuff: StringName, look: StringName) {
        let Some(th) = sim.things.get(id) else { return };
        let name = look.to_string();
        // One block of a building ("tower#07") looks one way only.
        let (variant, lean) = if name.contains('#') || th.whole.name == "hull" { (0, 0) } else { ((id % 4) as i32, lean(sim, th, &name)) };
        let mut form = std::hash::DefaultHasher::new();
        if let Some(f) = th.whole.form.as_ref().filter(|_| th.whole.name == "hull") {
            f.hull.faces.iter().flatten().for_each(|p| p.to_array().map(f32::to_bits).hash(&mut form));
        }
        let want = Want {
            stuff, shape: th.whole.name, size: snap(th.whole.half.map(|x| x * 2.), 0.02), top: [1000; 2], form: form.finish(),
            hollow: th.vessel > 0., variant, lean, look, torn: false,
        };
        let want = Want { top: th.whole.form.as_ref().map_or(want.top, |f| f.top.map(|t| (t * 1000.).round() as i32)), ..want };
        self.enter(self.row(sim, th, want, None, None, false));
    }

    /// One step of the world: who came, who went, who moved. Every piece gets its shape in the step it is born.
    pub fn step(&mut self, sim: &mut World, names: &[StringName], ticked: bool, gone: &[ThingId], born: &[(ThingId, ThingId)], replay: bool) {
        let of = |r: &Row| (r.want.clone(), r.mother.clone(), Some([r.texels[20], r.texels[21], r.texels[22]]));
        let mut broken: HashMap<ThingId, (Want, Option<Arc<Skin>>, Option<V3>)> = HashMap::new();
        // A collapse can retire and create thousands of rows together.
        // Only a parent with no children leaves a brief fading image.
        let many = !replay && gone.len() >= 8 && born.len() >= 8;
        let mut parents = Marks::default();
        if many {
            for &(_, from) in born {
                if (from as usize) < self.slots.len() { parents.set(from as usize, true); }
            }
        }
        for id in gone {
            let Some(slot) = self.slots.get_mut(*id as usize).and_then(Option::take) else { continue };
            let row = self.rows[slot].as_mut().unwrap();
            broken.insert(*id, of(row));
            // Hidden replay preserves the parent's skin for its children,
            // but does not accumulate old debris flashes for the first draw.
            if replay {
                let retired = self.rows[slot].take().unwrap();
                self.retire(slot, retired);
                continue;
            }
            self.pending.set(slot, true);
            let far = 0.5 + 0.5 * dot(row.size, row.size).sqrt();
            self.crumbs.push(Vector3::new(row.pose[3], row.pose[11], far));
            let split = if many { parents.has(*id as usize) } else { born.iter().any(|b| b.1 == *id) };
            if many && super::checking_frames() { assert_eq!(split, born.iter().any(|b| b.1 == *id)); }
            row.gone = Some(if split { 0. } else { LINGER });
            self.stirred = true;
        }
        let mut fresh: Vec<usize> = Vec::with_capacity(born.len());
        for (id, from) in born {
            let known = broken.get(from).cloned().or_else(|| {
                self.slots.get(*from as usize).copied().flatten().and_then(|s| self.rows[s].as_ref()).map(of)
            });
            let Some(th) = sim.things.get(*id) else {
                if let Some(k) = known { broken.insert(*id, k); }
                continue;
            };
            // A part of a clod is a clod, with the land that was on it and broken earth all round it.
            let known = known.filter(|_| !th.is_clod());
            let stuff = names[th.place.stuff as usize].clone();
            let (want, mother, home) = known.unwrap_or_else(|| (Want {
                stuff, shape: th.shape.name(), size: snap(th.whole.half.map(|x| x * 2.), 0.02), top: [1000; 2], form: 0, look: StringName::default(),
                hollow: false, variant: (th.whole.id % 4) as i32, lean: 0, torn: false,
            }, land::of(th, &sim.table).map(Arc::new), th.sod.as_ref().map(|s| s.home)));
            let row = self.row(sim, th, want, mother, home, true);
            fresh.push(self.enter(row));
        }
        self.cut(sim, &fresh);
        let mut worn: Vec<usize> = Vec::new();
        let mut rows = std::mem::take(&mut self.rows);
        let mut inspect = std::mem::take(&mut self.inspection);
        inspect.0.fill(0);
        let full = {
            let slots = &self.slots;
            sim.things.begin_packet(|id| {
                if let Some(slot) = slots.get(id as usize).copied().flatten() {
                    inspect.set(slot, true);
                }
            })
        };
        if full {
            inspect.all(rows.len());
        } else {
            inspect.plus(&self.containers);
            for &slot in &fresh { inspect.set(slot, true); }
        }
        if ticked {
            inspect.plus(&self.next_read);
            self.next_read.0.fill(0);
        } else {
            self.next_read.plus(&inspect);
        }
        if super::checking_frames() && !full {
            for (slot, row) in rows.iter().enumerate() {
                let Some(row) = row.as_ref().filter(|r| r.gone.is_none() && !inspect.has(slot)) else { continue };
                if let Some(th) = sim.things.get(row.id) {
                    if ticked {
                        let (mut texels, mut fill) = (row.texels, row.fill);
                        assert!(!read_values(sim, &self.kinds, th, &mut texels, &mut fill),
                            "missed visual change in slot {slot} id {}", row.id);
                    }
                    let revision = th.cells.as_ref().map_or(u64::MAX, |c| c.revision);
                    assert!(!th.moved && row.pool.is_none() && (revision == row.revision || row.run.is_none() && row.ask == 0),
                        "missed a physical change in slot {slot} id {}", row.id);
                }
            }
        }
        for slot in inspect.ids() {
            let Some(row) = rows[slot].as_mut().filter(|r| r.gone.is_none()) else { continue };
            if let Some(th) = sim.things.get_mut(row.id) {
                if th.moved {
                    th.moved = false;
                    // What lies awake trembles by less than a hair: its pose stays until it has gone further than that.
                    let now = pose(th);
                    let far = (0..12).map(|k| (now[k] - row.pose[k]).abs() * if k % 4 == 3 { 1. } else { row.size[k % 4] }).fold(0., f32::max);
                    if far > 2e-4 {
                        let before = row.seen(&self.sight);
                        row.pose = now;
                        self.screen.set(slot, row, &self.sight);
                        self.stirred |= before.is_some() || self.screen.listed.has(slot);
                    }
                }
            }
            if let Some(th) = sim.things.get(row.id) {
                if row.pool.is_some() {
                    self.pending.set(slot, true);
                    row.texels[28..32].copy_from_slice(&brim(th));
                }
                let drawn = (row.texels[15] > 0.02, row.fill > 0.02);
                if ticked && read(sim, &self.kinds, th, row) {
                    self.pending.set(slot, true);
                    // Burnt right through, wood is char: another skin.
                    let stuff = &names[th.place.stuff as usize];
                    if row.want.stuff != *stuff {
                        row.want.stuff = stuff.clone();
                        row.texels[11] = th.place.stuff as f32;
                        let old = row.run.take();
                        old.into_iter().for_each(|r| self.store.drop(r));
                    }
                    self.stirred |= drawn != (row.texels[15] > 0.02, row.fill > 0.02);
                }
                if th.cells.as_ref().map_or(u64::MAX, |c| c.revision) != row.revision && (row.run.is_some() || row.ask > 0) {
                    worn.push(slot);
                    self.stirred = true;
                }
            }
        }
        self.rows = rows;
        self.inspection = inspect;
        sim.things.end_packet();
        self.cut(sim, &worn);
        self.sway(sim);
    }

    /// What stands and was struck is drawn where it swings to; what swung and is still again, where it stands.
    fn sway(&mut self, sim: &World) {
        let still = std::mem::take(&mut self.swaying);
        let now: Vec<_> = sim.swaying().collect();
        let back = still.into_iter().filter(|id| now.binary_search_by_key(id, |s| s.0).is_err()).map(|id| (id, [0.; 3], [0.; 3]));
        for (id, off, turn) in back.chain(now.iter().copied()) {
            let (Some(slot), Some(th)) = (self.slots.get(id as usize).copied().flatten(), sim.things.get(id)) else { continue };
            let Some(row) = self.rows[slot].as_mut().filter(|r| r.gone.is_none()) else { continue };
            let cross = |a: V3, b: V3| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
            let mut m = pose(th);
            for k in 0..3 {
                let by = cross(turn, [m[k], m[4 + k], m[8 + k]]);
                for a in 0..3 { m[a * 4 + k] += by[a]; }
            }
            let by = cross(turn, std::array::from_fn(|a| m[a * 4 + 3] - th.pos[a]));
            for a in 0..3 { m[a * 4 + 3] += off[a] + by[a]; }
            let before = row.seen(&self.sight).is_some();
            row.pose = m;
            self.screen.set(slot, row, &self.sight);
            self.stirred |= before || self.screen.listed.has(slot);
        }
        self.swaying = now.into_iter().map(|s| s.0).collect();
    }

    /// The shapes of pieces and of parts with cells missing, cut on other threads while the frame goes on. `fetch`
    /// has them all: they must be there in the frame that shows the break.
    fn cut(&mut self, sim: &World, slots: &[usize]) {
        let mut jobs = Vec::new();
        for slot in slots {
            let Some(mut row) = self.rows[*slot].take() else { continue };
            if let Some(th) = sim.things.get(row.id) {
                let kind = self.kind(th.place.stuff as f32);
                row.revision = th.cells.as_ref().map_or(u64::MAX, |c| c.revision);
                row.size = th.outer().map(|x| x * 2.);
                row.way = if th.is_clod() && kind == Kind::Plain { Way::Clod } else { kind.way() };
                row.ask = 0;
                if self.dresser.is_some() {
                    let old = row.run.take();
                    old.into_iter().for_each(|r| self.store.drop(r));
                    row.cubes.clear();
                    if !self.plain(&sim.table, th, &mut row) {
                        self.asked += 1;
                        row.ask = self.asked;
                        jobs.push(Job {
                            slot: *slot, ask: row.ask, mother: row.mother.clone(), cells: th.cells.clone(),
                            planes: cuts(th, kind.torn() && th.cells.is_none()), at: th.whole.at, from: th.origin,
                            lines: th.clefts.iter().map(|c| (c.n.to_array(), c.d)).collect(),
                            open: row.want.hollow || row.way == Way::Leaf, layer: self.layer(th.place.stuff), cap: self.cap(th),
                        });
                    }
                }
            }
            self.screen.set(*slot, &row, &self.sight);
            self.pending.set(*slot, true);
            self.rows[*slot] = Some(row);
        }
        self.carvers.ask(jobs);
    }

    fn fetch(&mut self, sim: &World) {
        for mut made in self.carvers.fetch() {
            let Some(mut row) = self.rows[made.slot].take() else { continue };
            if row.ask == made.ask {
                row.ask = 0;
                if let Some(th) = sim.things.get(row.id).filter(|_| made.verts.is_empty() && row.way != Way::Leaf) {
                    made.verts = self.lump(th, self.kind(th.place.stuff as f32), self.layer(th.place.stuff), self.cap(th));
                    move_by(&mut made.verts, th.origin);
                }
                row.run = Some(self.store.put(&made.verts));
            }
            self.pending.set(made.slot, true);
            self.rows[made.slot] = Some(row);
        }
    }

    /// What needs no cutting: a part drawn as its cells, a lump like others there have been.
    fn plain(&mut self, table: &world::stuff::Table, th: &Thing, row: &mut Row) -> bool {
        let (layer, cap) = (self.layer(th.place.stuff), self.cap(th));
        if let (Some(c), true) = (&th.cells, self.cubes) {
            let index = |p: [usize; 3]| p[0] + c.n[0] * (p[1] + c.n[1] * p[2]);
            for (i, cell) in c.cells.iter().enumerate().filter(|(_, c)| c.left > 0) {
                let p = [i % c.n[0], i / c.n[0] % c.n[1], i / (c.n[0] * c.n[1])];
                let mut open = 0;
                for a in 0..3 {
                    for (bit, edge, step) in [(0, 0, -1isize), (1, c.n[a] - 1, 1)] {
                        let mut q = p;
                        q[a] = q[a].wrapping_add_signed(if p[a] == edge { 0 } else { step });
                        // A thinner neighbour leaves a gap to look through.
                        if p[a] == edge || c.cells[index(q)].left < 255 || cell.left < 255 {
                            open |= 1 << (a * 2 + bit);
                        }
                    }
                }
                if open > 0 {
                    let mid: V3 = std::array::from_fn(|a| c.origin[a] - th.origin[a]);
                    let step = c.step.to_array();
                    row.cubes.push([
                        mid[0] + step[0] * (p[0] as f32 + 0.5), mid[1] + step[1] * (p[1] as f32 + 0.5), mid[2] + step[2] * (p[2] as f32 + 0.5),
                        (cell.left as f32 / 255.).cbrt(), open as f32,
                    ]);
                }
            }
            let step = c.step.to_array();
            row.texels[24..28].copy_from_slice(&[step[0], step[1], step[2], layer + cap * 64.]);
            let store = &mut self.store;
            row.run = Some(self.cube.get_or_insert_with(|| {
                let mut m = Maker { out: vec![] };
                m.cube();
                store.put(&m.out)
            }).clone());
            return true;
        }
        if let Shape::Hull(hull) = &th.shape {
            if th.folded() && th.cells.is_none() {
                let mut verts = faces(hull, [0.; 3], layer, 1.);
                move_by(&mut verts, th.origin);
                row.run = Some(self.store.put(&verts));
                return true;
            }
            // What breaks off a vessel is solid through: of the skin round the hollow it would show an open slice.
            if row.piece && row.want.hollow && th.cells.is_none() && 2. * th.place.full > hull.volume * table.get(th.place.stuff).density {
                let mut verts = self.lump(th, self.kind(th.place.stuff as f32), layer, cap);
                move_by(&mut verts, th.origin);
                row.run = Some(self.store.put(&verts));
                return true;
            }
        }
        let own = row.piece && thinner(th);
        if row.mother.is_some() && !own || th.cells.is_some() || row.way == Way::Leaf || matches!(th.shape, Shape::Hull(_)) {
            return false;
        }
        if own && row.want.hollow && !matches!(th.shape, Shape::Ball { .. }) {
            let want = Want { shape: th.shape.name(), size: snap(row.size, 0.02), hollow: false, lean: shell(th), torn: true, ..row.want.clone() };
            row.run = Some(self.skin(&want, Some(th)).1);
            return true;
        }
        let key = (th.place.stuff, th.shape.name(), snap(row.size, 0.01), th.whole.id % 4);
        if !self.lumps.contains_key(&key) {
            if self.lumps.len() >= 1024 {
                for (_, run) in self.lumps.drain() {
                    self.store.drop(run);
                }
            }
            let verts = self.lump(th, self.kind(th.place.stuff as f32), layer, cap);
            let run = self.store.put(&verts);
            self.lumps.insert(key, run);
        }
        row.run = self.lumps.get(&key).cloned();
        true
    }

    /// `Shapes._build` for what has no look of its own.
    fn lump(&self, th: &Thing, kind: Kind, layer: f32, cap: f32) -> Vec<Vert> {
        let mut m = Maker { out: vec![] };
        let v = (th.whole.id % 4) as i64;
        let size = th.shape.half().map(|x| x * 2.);
        let wood = kind == Kind::Wood;
        match &th.shape {
            Shape::Rod { r, half } => m.log(*r, half * 2., if wood { self.bark } else { layer }, cap, if wood { 0.05 } else { 0. }, v),
            Shape::Ball { .. } => m.block(size, layer, 0.14, 0.9, v),
            Shape::Hull(h) => m.out = faces(h, [0.; 3], cap, 1.32),
            _ if kind == Kind::Stone => m.block(size, layer, 0.2, 0.1, v),
            _ if kind == Kind::Thatch => m.block(size, layer, 0.05, 0.22, v),
            _ => m.member(size, layer, cap, 0.02, 0.03, if matches!(kind, Kind::Wood | Kind::Char) { 0.22 } else { 0.05 }, v),
        }
        m.out
    }

    /// Ask the view for the skin of a whole thing. What it has none for shows its own faces: a convex block it has no
    /// model of, a shape drawn in towards its top if it does not ask how far.
    /// What the view makes for something like this. Nothing, if it has no picture of it.
    fn dress(&self, want: &Want) -> Vec<Vert> {
        let size = Vector3::new(want.size[0] as f32, want.size[1] as f32, want.size[2] as f32) * 0.02;
        let mut args = vec![
            want.stuff.to_variant(), StringName::from(want.shape).to_variant(), size.to_variant(), want.look.to_variant(),
            want.hollow.to_variant(), want.variant.to_variant(), want.lean.to_variant(), want.torn.to_variant(),
        ];
        let dresser = self.dresser.as_ref().unwrap();
        let asks = dresser.get_argument_count() > 8;
        if asks {
            args.push((Vector2::new(want.top[0] as f32, want.top[1] as f32) * 0.001).to_variant());
        }
        let known = (asks || want.top == [1000; 2]) && (want.shape != "hull" || !want.look.is_empty());
        if known { soup(&dresser.call(&args)) } else { vec![] }
    }

    /// Skins of what is there, as many as can be made in `seconds`: then the first frame has not all of them to make.
    /// True: nothing is left to do.
    pub fn ahead(&mut self, sim: &World, seconds: f64) -> bool {
        let start = std::time::Instant::now();
        for slot in 0..self.rows.len() {
            let Some(row) = self.rows[slot].as_ref().filter(|r| !self.skins.contains_key(&r.want)) else { continue };
            if start.elapsed().as_secs_f64() > seconds {
                return false;
            }
            let (want, id) = (row.want.clone(), row.id);
            self.skin(&want, sim.things.get(id));
        }
        true
    }

    fn skin(&mut self, want: &Want, th: Option<&Thing>) -> (Arc<Skin>, Rc<Run>) {
        if let Some(found) = self.skins.get(want) {
            return found.clone();
        }
        let mut verts = self.dress(want);
        if let (true, Some(th)) = (verts.is_empty(), th) {
            if let Some(form) = &th.whole.form {
                verts = faces(&form.hull, form.at.to_array().map(|x| -x), self.layer(th.place.stuff), 1.);
            }
        }
        let skin = Arc::new(Skin::new(verts));
        let run = self.store.put(&skin.verts);
        // What was gone before it was first drawn leaves nothing to go by.
        if !skin.verts.is_empty() || th.is_some() {
            self.skins.insert(want.clone(), (skin.clone(), run.clone()));
        }
        (skin, run)
    }

    fn fire(&mut self, shape: &'static str, size: V3) -> Rc<Run> {
        let shape = if shape == "hull" { "box" } else { shape };
        let key = (shape, snap(size, 0.1));
        if let Some(run) = self.fires.get(&key) {
            return run.clone();
        }
        let verts = self.dress(&Want {
            stuff: StringName::default(), shape, size: snap(size, 0.02), top: [1000; 2], form: 0, look: StringName::from("flames"),
            hollow: false, variant: 0, lean: 0, torn: false,
        });
        let run = self.store.put(&verts);
        self.fires.insert(key, run.clone());
        run
    }

    /// What is new for the picture since the last frame.
    pub fn take(&mut self, sim: &World, seconds: f32, sight: Sight) -> VarDictionary {
        let audit = super::checking_frames();
        let changed = !self.sight.same(&sight);
        if changed {
            self.sight = sight;
            self.screen.reset(&self.sight);
            self.stirred = true;
        }
        let mut out = VarDictionary::new();
        // Shapes first: every row must have one before it is listed.
        self.fetch(sim);
        let mut late = Vec::new();
        let mut rows = std::mem::take(&mut self.rows);
        let mut scan = std::mem::take(&mut self.pending);
        self.pending = std::mem::take(&mut self.spare_marks);
        self.pending.0.fill(0);
        if !self.dressed && self.dresser.is_some() { scan.all(rows.len()); }
        self.dressed = self.dresser.is_some();
        if audit {
            for (slot, place) in rows.iter().enumerate() {
                let Some(row) = place.as_ref().filter(|_| !scan.has(slot)) else { continue };
                assert!(row.gone.is_none() && !(row.run.is_none() && self.dressed)
                    && !(row.way == Way::Solid && row.texels[4] < 0.98)
                    && !(row.texels[15] > 0.02 && row.fire.is_none() && self.dressed), "missed row {slot}");
                let at = slot * ROW * 4;
                assert_eq!(self.row_floats[at..at + ROW * 4], row.texels, "unsent texels in row {slot}");
                assert_eq!(self.burning.has(slot), row.texels[2] > 0.02, "glow row {slot}");
                assert_eq!(self.containers.has(slot), row.pool.is_some(), "container row {slot}");
            }
        }
        for slot in scan.ids() {
            let place = &mut rows[slot];
            let Some(row) = place else { continue };
            if let Some(left) = &mut row.gone {
                // Shown in the frames before its time ran out, never once more.
                if *left <= 0. {
                    self.retire(slot, place.take().unwrap());
                    continue;
                }
                *left -= seconds;
                self.pending.set(slot, true);
            }
            if row.run.is_none() && self.dresser.is_some() {
                let (skin, run) = self.skin(&row.want.clone(), sim.things.get(row.id));
                // A clod can still be in flight when its district is
                // reopened. Its own surface already existed before dress().
                if !row.mother.as_ref().is_some_and(|m| m.bed.is_some()) { row.mother = Some(skin); }
                row.way = self.kind(row.texels[11]).way();
                row.run = Some(run);
                self.stirred = true;
                if row.piece || sim.things.get(row.id).is_some_and(|th| th.cells.is_some()) {
                    late.push(slot);
                }
                if row.want.hollow && !row.piece && row.pool.is_none() {
                    if let Some(th) = sim.things.get(row.id) {
                        let mut m = Maker { out: vec![] };
                        m.plate(th.mouth(), row.want.shape == "rod");
                        row.pool = Some(self.store.put(&m.out));
                    }
                }
            }
            if row.way == Way::Solid && row.texels[4] < 0.98 {
                row.way = Way::Eaten;
                self.stirred = true;
            }
            if row.texels[15] > 0.02 && row.fire.is_none() && self.dresser.is_some() {
                // What is worn burns all round what wears it, not in the middle of it.
                let loose = if row.want.look.to_string().starts_with("limb_") { 1.8 } else { 1. };
                row.fire = Some(self.fire(row.want.shape, row.size.map(|x| x * loose)));
            }
            self.burning.set(slot, row.gone.is_none() && row.texels[2] > 0.02);
            self.containers.set(slot, row.pool.is_some());
            // Its state, where it differs from what was sent.
            let (layer, at) = (slot / ROWS, slot * ROW * 4);
            if self.row_dirty.len() <= layer {
                self.row_dirty.resize(layer + 1, false);
                self.row_floats.resize((layer + 1) * ROWS * ROW * 4, 0.);
            }
            let sent = &mut self.row_floats[at..at + ROW * 4];
            if *sent != row.texels {
                sent.copy_from_slice(&row.texels);
                self.row_dirty[layer] = true;
                if row.texels.iter().any(|v| v.is_nan()) { self.pending.set(slot, true); }
            }
        }
        self.spare_marks = scan;
        self.rows = rows;
        if !late.is_empty() {
            self.cut(sim, &late);
            self.fetch(sim);
        }

        // While nothing but what is in the air has moved, only that is listed again. A list that stays as it was is null.
        let all = std::mem::take(&mut self.stirred);
        if all || self.chips > 0 || !sim.spray.is_empty() {
            self.list(sim, all, true);
            if audit && all {
                let cached = self.lists.clone();
                self.list(sim, true, false);
                for (k, (a, b)) in cached.iter().zip(&self.lists).enumerate() {
                    assert!(raw(a.as_flattened()) == raw(b.as_flattened()), "visible list {k} differs");
                }
            }
            let mut lists = VarArray::new();
            let mut edits = VarArray::new();
            let full = std::mem::take(&mut self.refresh);
            for (k, (l, to)) in self.lists.iter().zip(&mut self.sent).enumerate() {
                if all || k % WAYS == Way::Chip as usize {
                    let floats = l.as_flattened();
                    if self.ranges && !full {
                        let data = raw(floats);
                        if let Some(spans) = changed_ranges(to.as_slice(), data) {
                            for span in spans {
                                edits.push(&(k as i64).to_variant());
                                edits.push(&(span.start as i64).to_variant());
                                edits.push(&bytes(&floats[span.start / 4..span.end / 4]).to_variant());
                                to.as_mut_slice()[span.clone()].copy_from_slice(&data[span]);
                            }
                            lists.push(&Variant::nil());
                            continue;
                        }
                    }
                    fill(to, floats);
                    lists.push(&to.to_variant());
                } else {
                    lists.push(&Variant::nil());
                }
            }
            out.set("lists", &lists);
            if !edits.is_empty() { out.set("ranges", &edits); }
        }
        let mut send = |key: &str, floats: &[f32], dirty: &mut Vec<bool>, each: usize| {
            let mut parts = VarArray::new();
            for (k, d) in dirty.iter_mut().enumerate().filter(|(_, d)| **d) {
                *d = false;
                parts.push(&(k as i64).to_variant());
                parts.push(&bytes(&floats[k * each..(k + 1) * each]).to_variant());
            }
            if !parts.is_empty() {
                out.set(key, &parts);
            }
        };
        send("shapes", &self.store.floats, &mut self.store.dirty, RUNS * RUN_FLOATS);
        send("rows", &self.row_floats, &mut self.row_dirty, ROWS * ROW * 4);
        if !self.crumbs.is_empty() {
            out.set("gone", &PackedVector3Array::from(self.crumbs.as_slice()));
            self.crumbs.clear();
        }
        self.shine -= seconds;
        if self.shine <= 0. {
            self.shine = 0.07;
            let spots = self.glow(sim);
            let lit = spots.iter().any(|&s| s > 0.);
            if lit || self.lit {
                out.set("burn", &PackedFloat32Array::from(spots.as_slice()));
            }
            self.lit = lit;
        }
        out
    }

    /// When two old layers now share a new one, a later write to one
    /// needs the unchanged bytes of its neighbour. Never advance the
    /// picture or consume another dirty mark to retrieve those bytes.
    pub fn page(&self, store: &str, page: usize) -> PackedByteArray {
        let (data, count, width) = match store {
            "shapes" => (&self.store.floats, self.store.dirty.len(), RUNS * RUN_FLOATS),
            "rows" => (&self.row_floats, self.row_dirty.len(), ROWS * ROW * 4),
            _ => return PackedByteArray::new(),
        };
        if page >= count { return PackedByteArray::new(); }
        bytes(&data[page * width..(page + 1) * width])
    }

    /// Give every layer again: the reader has made itself bigger stores.
    pub fn again(&mut self) {
        self.refresh = true;
        self.store.dirty.fill(true);
        self.row_dirty.fill(true);
        self.stirred = true;
    }

    fn list(&mut self, sim: &World, all: bool, cache: bool) {
        for (_, l) in self.lists.iter_mut().enumerate().filter(|(k, _)| all || k % WAYS == Way::Chip as usize) {
            l.clear();
        }
        let mut put = |way: Way, seen: bool, pose: &[f32; 12], extra: [f32; 8]| {
            let mut one = [0.; INSTANCE];
            one[..12].copy_from_slice(pose);
            one[12..].copy_from_slice(&extra);
            self.lists[way as usize + if seen { 0 } else { WAYS }].push(one);
        };
        if all {
            let mut draw = |slot:usize, row:&Row, run:&Run, seen:bool| {
                let row_no = slot as f32;
            for r in &run.runs {
                if row.cubes.is_empty() {
                    put(row.way, seen, &row.pose, [0., 0., 0., 1., row_no, *r as f32, 0., 0.]);
                } else {
                    let way = if row.way == Way::Glass { row.way } else { Way::Cell };
                    for c in &row.cubes {
                        put(way, seen, &row.pose, [c[0], c[1], c[2], c[3], row_no, *r as f32, c[4], 0.]);
                    }
                }
            }
            if let Some(fire) = row.fire.as_ref().filter(|_| row.texels[15] > 0.02) {
                for r in &fire.runs {
                    put(Way::Flame, true, &row.pose, [0., 0., 0., 1., row_no, *r as f32, 0., 0.]);
                }
            }
            if let Some(pool) = row.pool.as_ref().filter(|_| row.fill > 0.02) {
                for r in &pool.runs {
                    put(Way::Pool, true, &row.pose, [0., 0., 0., 1., row_no, *r as f32, 0., 0.]);
                }
            }
            };
            if cache {
                for slot in self.screen.listed.ids() {
                    let Some(row) = &self.rows[slot] else { continue };
                    let Some(run) = &row.run else { continue };
                    draw(slot, row, run, self.screen.direct.has(slot));
                }
            } else {
                for (slot, row) in self.rows.iter().enumerate() {
                    let Some(row) = row else { continue };
                    let Some(run) = &row.run else { continue };
                    let Some(seen) = row.seen(&self.sight) else { continue };
                    draw(slot, row, run, seen);
                }
            }
        }
        self.chips = sim.spray.len();
        // A body of water in the air is the water's to draw. Of any other liquid each parcel is a drop;
        // water that drips or runs over an edge is a string of them, the more of it the thicker.
        let ours: Vec<&world::Spray> = sim.spray.iter().filter(|s| s.stuff != sim.table.water || s.drips(&sim.table)).collect();
        let each = (LUMPS_ALL / ours.len().max(1)).clamp(1, LUMPS.len());
        for s in ours {
            // Crumbs throw no shadow, so those outside the picture are of no use to it.
            if self.sight.of(s.at, 0.6) != Some(true) { continue; }
            let stuff = sim.table.get(s.stuff);
            let side = (s.kg / stuff.density.max(1.)).cbrt();
            let drop = stuff.phase == world::stuff::Phase::Liquid;
            // One that is past the line it burns at flies in its flame: as hot as that, and as wide.
            let flame = if drop { stuff.lines.iter().find(|l| l.over && l.air && l.heat > 0. && s.temp > l.at).map(|l| l.flame) } else { None };
            if s.drips(&sim.table) {
                let body = (s.kg - 0.4).max(0.).sqrt();
                for k in 0..(4 + (body * 10.) as i64).min(3 * each as i64) {
                    let own = |n: i64| hash(i64::from(s.seed >> 9), k, n) - 0.5;
                    let thick = if body > 0. && k % 3 != 0 { 1. } else { 0. };
                    let size = 0.014 + 0.012 * (own(3) + 0.5) + thick * side * (0.18 + 0.14 * own(5));
                    let wide = 0.3 - 0.1 * thick;
                    let at = [s.at[0] + wide * own(0), s.at[1] + 0.4 * own(1), s.at[2] + (0.1 + 0.2 * body.min(1.)) * own(2)];
                    let p = [size, 0., 0., at[0], 0., size, 0., at[1], 0., 0., size, at[2]];
                    put(Way::Chip, true, &p, [s.vel[0], s.vel[1], s.vel[2], 1., s.stuff as f32, thick, own(4) + 0.5, 2.]);
                }
                continue;
            }
            for (k, part) in LUMPS.iter().enumerate().take(if drop { 1 } else { each }) {
                let own = |n: i64| hash(i64::from(s.seed >> 9), k as i64, n);
                let size = if flame.is_some() { (2. * side).clamp(0.06, 0.3) } else if drop { side.clamp(0.02, 0.3) } else { (side * part).max(0.02) };
                let at: V3 = std::array::from_fn(|a| s.at[a] + if drop { 0. } else { (own(a as i64) - 0.5) * 1.4 * side });
                let p = [size, 0., 0., at[0], 0., size, 0., at[1], 0., 0., size, at[2]];
                put(Way::Chip, true, &p, [s.vel[0], s.vel[1], s.vel[2], s.wet, s.stuff as f32, flame.unwrap_or(s.temp).max(s.temp), own(3), f32::from(u8::from(drop))]);
            }
        }
    }

    /// How much light burning things give, on squares of two metres: `Bodies._shine`.
    fn glow(&self, sim: &World) -> Vec<f32> {
        let side = |n: usize| (n as f32 * 0.25).ceil() as usize;
        let (w, h) = (side(sim.chart()[0]), side(sim.chart()[1]));
        let mut spots = vec![0.; w * h];
        // Of a wide land the picture goes round and round.
        let round = |x: i64, n: usize| if sim.is_vast() { x.rem_euclid(n as i64) } else { x };
        for slot in self.burning.ids() {
            let Some(row) = &self.rows[slot] else { continue };
            let d = row.size;
            let face = (d[0] * d[1]).max(d[1] * d[2]).max(d[0] * d[2]);
            let much = if self.kind(row.texels[11]) == Kind::Char { 0.5 * row.texels[2] } else { row.texels[15] } * (face * 4.).min(8.);
            let (px, pz) = (row.pose[3] * 0.5 - 0.5, row.pose[11] * 0.5 - 0.5);
            let (fx, fz) = (px - px.floor(), pz - pz.floor());
            for k in 0..4 {
                let (x, z) = (round(px.floor() as i64 + (k & 1), w), round(pz.floor() as i64 + (k >> 1), h));
                if x >= 0 && z >= 0 && (x as usize) < w && (z as usize) < h {
                    spots[z as usize * w + x as usize] += much * if k & 1 == 1 { fx } else { 1. - fx } * if k > 1 { fz } else { 1. - fz };
                }
            }
        }
        // Liquid that glows, sixteen columns of it a square.
        sim.glowing(|at, much| {
            let (x, z) = (round((at[0] * 0.5) as i64, w) as usize, round((at[2] * 0.5) as i64, h) as usize);
            if x < w && z < h { spots[z * w + x] += 0.11 * much; }
        });
        spots
    }
}

/// A surface of a Godot mesh, as loose triangles.
fn soup(made: &Variant) -> Vec<Vert> {
    let Some(a) = made.try_to::<VarArray>().ok().filter(|a| !a.is_empty()) else { return vec![] };
    let p: PackedVector3Array = a.at(0).to();
    let n: PackedVector3Array = a.at(1).to();
    let c: PackedColorArray = a.at(3).to();
    let uv: PackedVector2Array = a.at(4).to();
    let uv2: PackedVector2Array = a.at(5).to();
    let index: Option<PackedInt32Array> = a.at(12).try_to().ok();
    let one = |i: usize| -> Vert {
        let (p, n, c, u, w) = (p[i], n[i], c[i], uv[i], uv2[i]);
        [p.x, p.y, p.z, u.x, u.y, facing(n.to_array()), spare(w.x, w.y), tint([c.r, c.g, c.b])]
    };
    match index.filter(|i| !i.is_empty()) {
        Some(index) => index.as_slice().iter().map(|&i| one(i as usize)).collect(),
        None => (0..p.len()).map(one).collect(),
    }
}
