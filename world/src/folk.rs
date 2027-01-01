//! What is alive. A body is several lengths of some stuff hung together by joints, things like any other: they burn, get
//! wet, are swept along and are lain on. All there is to it besides is what keeps it on its feet: legs that push no
//! harder than their grip and their strength, and muscles that bring each length to where it belongs and push at nothing
//! outside the body. Pushed too far, struck, tripped or out of its depth it lets go of itself and falls as limp as it is;
//! after a while it gets up again. What it suffers is what met it: how hard, how hot, how long without air.
//!
//! What kinds there are is a table, `content/folk.toml`.
use crate::bodies::{Body, Joint, Touch, STEP};
use crate::math::{acos, atan2, cos, hypot, sin, sin_cos};
use crate::stuff::{StuffId, Table, NONE};
use crate::things::{Shape, Spec, ThingId};
use crate::{What, World};
use rapier3d::math::{Rotation, Vector as V};
use serde::{Deserialize, Serialize};
use std::f32::consts::{PI, TAU};

const TABLE: &str = include_str!("../../content/folk.toml");
const G: f32 = 9.81;
/// How stiffly a length is brought to its place and its turn (a second), and how fast at the most (metres and radians per
/// second squared).
const FOLLOWS: f32 = 14.;
const REACHES: f32 = 85.;
const TURNS: f32 = 420.;
/// The legs bear up to so many times the weight; how stiff they are, and what they take out of its rise and fall.
const BEARS: f32 = 2.7;
const SPRING: f32 = 130.;
const EASES: f32 = 20.;
/// What its soles hold on anything not slicker than that.
const GRIP: f32 = 0.85;
/// Metres it steps up or down without a thought, and how far under its reach it still trusts to come down on its feet.
const STEPS: f32 = 0.55;
const DROPS: f32 = 1.1;
/// Metres per second off the way it wants to go: it staggers, it falls. And seconds it staggers at the most.
const REELS: f32 = 0.55;
const FALLS: f32 = 2.3;
const LASTS: f32 = 1.5;
/// Metres per second it is stopped with unhurt, joules a kilogram that kill it, and newtons a kilogram it bears lying on
/// it; what is over that by as much again as this kills in a second.
const TAKES: f32 = 4.;
const KILLS: f32 = 62.;
const LAIN: f32 = 32.;
const CRUSHES: f32 = 260.;
/// The share of that which counts when every part of it is taken along at once.
const ALLOVER: f32 = 0.3;
/// Newton seconds on a square metre of it that it takes from a blast unhurt, and what kills it over that.
const GUST: f32 = 150.;
const BURSTS: f32 = 950.;
/// Seconds of air it has.
const AIR: f32 = 14.;
/// Newton metres with which a limp joint resists.
const TONE: f32 = 5.;

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default, Serialize, Deserialize)]
pub enum State {
    #[default]
    Stand,
    Walk,
    Stagger,
    Swim,
    Down,
    Rise,
    Dead,
}

impl State {
    pub fn name(self) -> &'static str {
        match self {
            State::Stand => "stand",
            State::Walk => "walk",
            State::Stagger => "stagger",
            State::Swim => "swim",
            State::Down => "down",
            State::Rise => "rise",
            State::Dead => "dead",
        }
    }
    /// It holds itself up.
    fn up(self) -> bool {
        !matches!(self, State::Down | State::Dead)
    }
}

#[derive(Deserialize)]
#[serde(default, deny_unknown_fields)]
struct PartRow {
    name: String,
    of: String,
    stuff: String,
    #[serde(rename = "box")]
    block: Option<[f32; 3]>,
    rod: Option<[f32; 2]>,
    ball: Option<f32>,
    at: [f32; 3],
    joint: [f32; 3],
    turns: Vec<[f32; 2]>,
    rest: [f32; 3],
    pair: bool,
    swing: f32,
    bend: f32,
    beat: f32,
    fold: f32,
    flail: f32,
    foot: bool,
    vital: f32,
    look: String,
}

impl Default for PartRow {
    fn default() -> Self {
        PartRow {
            name: String::new(), of: String::new(), stuff: String::new(), block: None, rod: None, ball: None, at: [0.; 3], joint: [0.; 3],
            turns: Vec::new(), rest: [0.; 3], pair: false, swing: 0., bend: 0., beat: 0., fold: 0., flail: 0., foot: false, vital: 1., look: String::new(),
        }
    }
}

#[derive(Deserialize)]
#[serde(deny_unknown_fields)]
struct KindRow {
    stuff: String,
    wears: String,
    walk: f32,
    run: f32,
    spin: f32,
    stride: f32,
    level: f32,
    part: Vec<PartRow>,
}

/// One length of a kind of body, angles in radians.
#[derive(Clone, Debug)]
pub struct Part {
    pub name: String,
    pub look: String,
    of: usize,
    stuff: StuffId,
    shape: Shape,
    at: V,
    /// Where it is joined, in the frame of what it hangs on and in its own.
    on: [V; 2],
    turns: Vec<[f32; 2]>,
    rest: V,
    swing: f32,
    bend: f32,
    beat: f32,
    fold: f32,
    flail: f32,
    foot: bool,
    vital: f32,
}

#[derive(Clone, Debug)]
pub struct Kind {
    pub name: String,
    pub parts: Vec<Part>,
    pub walk: f32,
    pub run: f32,
    spin: f32,
    stride: f32,
    level: f32,
    /// Metres from the sole to the top of it, to where the legs begin, and from its first part up to the top.
    pub tall: f32,
    /// What is on its skin: that is what catches fire.
    wears: StuffId,
    leg: f32,
    crown: f32,
}

fn read(t: &Table) -> Vec<Kind> {
    let doc: toml::Table = TABLE.parse().expect("content/folk.toml");
    doc.into_iter()
        .map(|(name, row)| {
            let row: KindRow = row.try_into().unwrap_or_else(|e| panic!("content/folk.toml, {name}: {e}"));
            let mut parts: Vec<Part> = Vec::new();
            for p in &row.part {
                let sides: &[(&str, f32)] = if p.pair { &[("_r", 1.), ("_l", -1.)] } else { &[("", 1.)] };
                for &(side, s) in sides {
                    let (at, joint) = (V::from(p.at) * V::new(s, 1., 1.), V::from(p.joint) * V::new(s, 1., 1.));
                    let of = parts.iter().position(|q| q.name == p.of || q.name == format!("{}{side}", p.of)).unwrap_or(0);
                    let stuff = t.id(if p.stuff.is_empty() { &row.stuff } else { &p.stuff });
                    assert!(stuff != NONE, "content/folk.toml, {name}: {} is of no stuff there is", p.name);
                    let shape = match (p.block, p.rod, p.ball) {
                        (Some(b), ..) => Shape::Box { half: b.map(|x| 0.5 * x) },
                        (_, Some([d, long]), _) => Shape::Rod { r: 0.5 * d, half: 0.5 * long },
                        (.., Some(d)) => Shape::Ball { r: 0.5 * d },
                        _ => panic!("content/folk.toml, {name}: {} has no shape", p.name),
                    };
                    // What bends sideways or twists does it the other way round on the left.
                    let turn = |k: usize, [a, b]: [f32; 2]| if k > 0 && s < 0. { [-b, -a] } else { [a, b] };
                    let from = parts.get(of).map_or(at, |q| q.at);
                    parts.push(Part {
                        name: format!("{}{side}", p.name),
                        look: p.look.clone(),
                        of,
                        stuff,
                        shape,
                        at,
                        on: [joint - from, joint - at],
                        turns: p.turns.iter().enumerate().map(|(k, &r)| turn(k, r.map(f32::to_radians))).collect(),
                        rest: V::new(p.rest[0], s * p.rest[1], s * p.rest[2]) * (PI / 180.),
                        swing: p.swing.to_radians(),
                        bend: p.bend.to_radians(),
                        beat: p.beat + if s < 0. { 0.5 } else { 0. },
                        fold: p.fold,
                        flail: p.flail.to_radians(),
                        foot: p.foot,
                        vital: p.vital,
                    });
                }
            }
            let half = |p: &Part| p.shape.half()[1];
            let tall = parts.iter().map(|p| p.at.y + half(p)).fold(0., f32::max);
            let leg = parts.iter().filter(|p| p.fold != 0. && !p.foot).map(|p| p.at.y + p.on[1].y).fold(0., f32::max);
            let crown = tall - parts[0].at.y;
            Kind { name, parts, wears: t.id(&row.wears), walk: row.walk, run: row.run, spin: row.spin.to_radians(), stride: row.stride, level: row.level, tall, leg, crown }
        })
        .collect()
}

/// Somebody.
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Somebody {
    pub id: u32,
    pub kind: usize,
    /// One for each part of its kind, in the same order, as long as nothing took any.
    pub parts: Vec<ThingId>,
    #[serde(skip)]
    joints: Vec<Joint>,
    pub state: State,
    /// Seconds it has been that.
    pub secs: f32,
    /// 0: nothing. 1: dead.
    pub hurt: f32,
    /// Seconds of air left.
    pub breath: f32,
    /// The share of it that burns.
    pub burning: f32,
    /// How wet its skin is, 0..1.
    pub wet: f32,
    /// Seconds a shock goes on shaking it.
    pub shock: f32,
    /// Which way it faces, radians about y; 0 is -z.
    pub yaw: f32,
    /// How the whole of it goes.
    pub vel: [f32; 3],
    /// Steps taken, for whoever moves the legs of a model along.
    pub beat: f32,
    /// How much of itself it has under control, 0..1.
    pub tone: f32,
    /// Somebody else says where it goes; and which way it faces.
    led: bool,
    faces: Option<f32>,
    wants: V,
    home: V,
    goal: Option<V>,
    idle: f32,
    stuck: f32,
    /// Something it runs from, and for how long yet.
    alarm: Option<(V, f32)>,
    /// Kilojoules a square metre that came on each part in the last second or so, and what each held when that was last seen.
    came: Vec<[f32; 2]>,
    /// Previous water mass and heat still owed to the inside. A restored
    /// part first establishes its baseline. The saved units of came stay put.
    #[serde(skip)]
    surface: Vec<[f32; 2]>,
    /// Seconds it has been burning.
    ablaze: f32,
    lies: f32,
    low: f32,
    from: f32,
    last: Vec<V>,
    jolt: f32,
    /// How it would go by now if nothing had pushed it, and how much of the way it goes is not its own doing.
    meant: V,
    astray: V,
}

#[derive(Default)]
pub(crate) struct Folk {
    next: u32,
    kinds: Vec<Kind>,
    list: Vec<Somebody>,
    /// How those on their feet press on what they stand on in the coming step.
    soles: Vec<Touch>,
    /// What a blast gave which part, newton seconds.
    pub(crate) gusts: Vec<(ThingId, f32)>,
}

/// A part as it is now.
struct Seg {
    id: ThingId,
    body: Body,
    at: V,
    v: V,
    q: Rotation,
    w: V,
    m: f32,
}

/// What is under somebody.
#[derive(Clone, Copy)]
struct Floor {
    y: f32,
    on: Option<ThingId>,
}

fn about(axis: V, angle: f32) -> Rotation {
    let (s, c) = sin_cos(0.5 * angle);
    Rotation::from_xyzw(axis.x * s, axis.y * s, axis.z * s, c)
}

/// The turn as an axis times radians, the short way round.
fn arc(q: Rotation) -> V {
    let [x, y, z, w] = q.to_array();
    let (v, w) = if w < 0. { (V::new(-x, -y, -z), -w) } else { (V::new(x, y, z), w) };
    let l = v.length();
    if l < 1e-6 { v * 2. } else { v * (2. * atan2(l, w) / l) }
}

fn heading(yaw: f32) -> V {
    let (s, c) = sin_cos(yaw);
    V::new(-s, 0., -c)
}

fn smooth(x: f32) -> f32 {
    let x = x.clamp(0., 1.);
    x * x * (3. - 2. * x)
}

impl Kind {
    /// Where each part is when it stands at the origin with nothing the matter.
    pub fn standing(&self) -> Vec<([f32; 3], [f32; 4])> {
        let up = V::Y * self.parts[0].at.y;
        self.pose(up, Rotation::IDENTITY, |_, p| p.rest).into_iter().map(|(at, q)| (at.into(), q.to_array())).collect()
    }

    /// Where each part is, and how it lies, with the first at `at` turned as `root` and all the others bent as told.
    fn pose(&self, at: V, root: Rotation, bent: impl Fn(usize, &Part) -> V) -> Vec<(V, Rotation)> {
        let mut out: Vec<(V, Rotation)> = Vec::with_capacity(self.parts.len());
        for (i, p) in self.parts.iter().enumerate() {
            if i == 0 {
                out.push((at, root));
                continue;
            }
            let (on, q) = out[p.of];
            let a = bent(i, p);
            let turn = q * about(V::Z, a.z) * about(V::Y, a.y) * about(V::X, a.x);
            out.push((on + q * p.on[0] - turn * p.on[1], turn));
        }
        out
    }
}

impl World {
    pub fn folk_kinds(&self) -> Vec<Kind> { read(&self.table) }

    /// Somebody of that kind stands there, its feet on what is under the point. 0: there is no such kind, or no room.
    pub fn folk(&mut self, kind: &str, at: [f32; 3], yaw: f32) -> u32 {
        self.begin();
        if self.folk.kinds.is_empty() { self.folk.kinds = read(&self.table); }
        let Some(k) = self.folk.kinds.iter().position(|k| k.name == kind) else { return 0 };
        let kind = self.folk.kinds[k].clone();
        if self.ground.at(at[0], at[2]).is_none() || !at.iter().all(|x| x.is_finite()) { return 0; }
        let foot = V::new(at[0], at[1].max(self.ground.height_at(at[0], at[2])), at[2]);
        self.folk.next += 1;
        let id = self.folk.next;
        let up = foot + V::Y * kind.parts[0].at.y;
        let mut parts = Vec::with_capacity(kind.parts.len());
        for (p, (pos, rot)) in kind.parts.iter().zip(kind.pose(up, about(V::Y, yaw), |_, p| p.rest)) {
            let thing = self.add(Spec {
                cast: Default::default(), stuff: p.stuff, shape: p.shape.clone(), pos: pos.into(), rot: rot.to_array(), held: false, vessel: 0., water: 0., assembly: 0,
            });
            let th = self.things.get_mut(thing).unwrap();
            th.limb = id;
            if p.look == "head" || parts.is_empty() { th.place.temp = th.place.temp.max(30.); }
            if let Some(b) = th.body { self.bodies.belongs(b, thing, id, p.foot); }
            parts.push(thing);
        }
        let body = |w: &World, k: usize| w.things.get(parts[k]).and_then(|t| t.body);
        let mut joints = Vec::new();
        for (i, p) in kind.parts.iter().enumerate().skip(1) {
            if let (Some(a), Some(b)) = (body(self, p.of), body(self, i)) { joints.extend(self.bodies.limb(a, b, p.on, &p.turns, TONE)); }
        }
        self.bodies.stand(id, true);
        let idle = 1. + 3. * self.rand();
        let last = vec![V::ZERO; parts.len()];
        self.folk.list.push(Somebody { id, kind: k, parts, joints, yaw, breath: AIR, tone: 1., home: foot, idle, last, beat: self.steps as f32 * 0.37 % 1., ..Default::default() });
        id
    }

    pub fn folks(&self) -> &[Somebody] { &self.folk.list }

    pub fn folk_kind(&self, k: usize) -> &Kind { &self.folk.kinds[k] }

    pub fn somebody(&self, id: u32) -> Option<&Somebody> {
        self.folk.list.binary_search_by_key(&id, |s| s.id).ok().map(|k| &self.folk.list[k])
    }

    fn body_of(&mut self, id: u32) -> Option<&mut Somebody> {
        self.folk.list.binary_search_by_key(&id, |s| s.id).ok().map(|k| &mut self.folk.list[k])
    }

    /// From now on it goes that way, as fast as that, until it is told another; upward it jumps, once.
    pub fn folk_go(&mut self, id: u32, vel: [f32; 3]) -> bool {
        self.body_of(id).is_some_and(|s| {
            (s.led, s.wants, s.goal) = (true, vel.into(), None);
            s.state != State::Dead
        })
    }

    /// Whichever way it goes, it faces that way.
    pub fn folk_face(&mut self, id: u32, yaw: f32) -> bool {
        self.body_of(id).map(|s| s.faces = Some(yaw)).is_some()
    }

    /// It goes where it likes again.
    pub fn folk_let(&mut self, id: u32) -> bool {
        self.body_of(id).map(|s| (s.led, s.faces, s.wants) = (false, None, V::ZERO)).is_some()
    }

    /// So much more is the matter with it: 1 kills. Less than nothing heals.
    pub fn folk_hurt(&mut self, id: u32, much: f32) -> bool {
        self.body_of(id).filter(|s| s.state != State::Dead).map(|s| s.hurt = (s.hurt + much).max(0.)).is_some()
    }

    /// It was never there.
    pub fn folk_away(&mut self, id: u32) -> bool {
        let Ok(k) = self.folk.list.binary_search_by_key(&id, |s| s.id) else { return false };
        let s = self.folk.list.remove(k);
        self.bodies.stand(id, false);
        for part in s.parts { if self.things.get(part).is_some_and(|t| t.limb == id) { self.end(part); } }
        true
    }

    /// A blade went through these parts: they stay on, but it is a wound.
    pub(crate) fn wound(&mut self, parts: &[ThingId]) {
        for &part in parts {
            let Some(id) = self.thing(part).map(|t| t.limb) else { continue };
            let Some(s) = self.body_of(id) else { continue };
            s.hurt += 0.22;
            s.jolt += 1.6;
            s.tone = 0.;
        }
    }

    /// Before each step of motion: everybody does what keeps him up and going.
    pub(crate) fn run_folk(&mut self) {
        if self.folk.list.is_empty() { return; }
        let _work = crate::trace::work(crate::trace::Moving, "folk", self.folk.list.len());
        let mut list = std::mem::take(&mut self.folk.list);
        let kinds = std::mem::take(&mut self.folk.kinds);
        self.folk.soles.clear();
        let gusts = std::mem::take(&mut self.folk.gusts);
        let near: Vec<(u32, V)> = list.iter().filter(|s| s.state.up()).filter_map(|s| Some((s.id, V::from(self.thing(*s.parts.first()?)?.pos)))).collect();
        for s in &mut list {
            let blown: f32 = gusts.iter().filter(|g| s.parts.contains(&g.0)).map(|g| g.1).sum();
            if blown > 0. {
                let front = s.parts.iter().filter_map(|&id| self.things.get(id)).map(|t| 0.25 * t.shape.surface()).sum::<f32>();
                s.hurt += (blown / front.max(0.01) - GUST).max(0.) / BURSTS;
            }
            self.live(&kinds[s.kind], s, &near);
        }
        list.retain(|s| !s.parts.is_empty());
        (self.folk.list, self.folk.kinds) = (list, kinds);
    }

    /// The soles of those who stand, among what touched in this step.
    pub(crate) fn soles(&mut self, touches: &mut Vec<Touch>) { touches.append(&mut self.folk.soles); }

    /// What is under a point, no further than that.
    fn floor(&self, p: V, far: f32) -> Option<Floor> {
        let soil = self.ground.height_at(p.x, p.z);
        let such = |id: ThingId| self.things.get(id).is_some_and(|t| t.limb == 0 && !t.spent);
        let hit = self.bodies.meets(p, -V::Y, far, &such).filter(|h| h.0 > 0.02 && p.y - h.0 > soil);
        match hit {
            Some((t, id)) => Some(Floor { y: p.y - t, on: Some(id) }),
            None => (p.y - soil < far).then_some(Floor { y: soil, on: None }),
        }
    }

    /// How high the water stands there, and how deep it is.
    fn water_at(&self, p: V) -> (f32, f32) {
        self.ground.at(p.x, p.z).filter(|&i| !self.ground.pool[i].is_empty() && self.ground.ice(i) <= 0.).map_or((f32::NEG_INFINITY, 0.), |i| {
            let deep = self.ground.depth(&self.table, i);
            (self.ground.height[i] + deep, deep)
        })
    }

    /// Metres it could walk that way: no wall, no edge, no deep water.
    fn clear(&self, kind: &Kind, foot: V, dir: V, far: f32) -> f32 {
        let such = |id: ThingId| self.things.get(id).is_some_and(|t| t.limb == 0);
        let wall = self.bodies.meets(foot + V::Y * 0.42 * kind.tall, dir, far, &such).map_or(far, |h| h.0 - 0.4);
        let (mut gone, mut y) = (0., foot.y);
        while gone < wall {
            let p = foot + dir * (gone + 0.5);
            if self.ground.at(p.x, p.z).is_none() { break; }
            let next = self.floor(V::new(p.x, y + 0.42 * kind.tall, p.z), 0.42 * kind.tall + 2.).map(|f| f.y);
            if next.is_none_or(|n| (n - y).abs() > STEPS) || self.water_at(p).1 > 0.4 * kind.tall { break; }
            (gone, y) = (gone + 0.5, next.unwrap());
        }
        gone.min(wall)
    }

    /// Where it would like to go, if nobody else says.
    fn think(&mut self, kind: &Kind, s: &mut Somebody, foot: V, going: V) {
        let way = |k: usize| { let (sin, cos) = sin_cos(TAU * k as f32 / 12.); V::new(cos, 0., sin) };
        let looks = (self.steps + 7 * s.id as u64) % 12 == 0;
        let mut fast = kind.walk;
        if s.burning > 0. {
            fast = kind.run;
            if looks && s.goal.is_none() {
                // To the water, if there is any about; or just away.
                let mut best: Option<(f32, V)> = None;
                for r in [2., 4., 6., 9., 12., 15.] {
                    if best.is_some() { break; }
                    for k in 0..12 {
                        let p = foot + way(k) * r;
                        let deep = self.water_at(p).1;
                        if deep > 0.25 && best.is_none_or(|b| deep > b.0) { best = Some((deep, p)); }
                    }
                }
                let wild = way((self.rand() * 12.) as usize) * (2. + 3. * self.rand());
                s.goal = Some(best.map_or(foot + wild, |b| b.1));
            }
            // No water anywhere: it throws itself down and rolls.
            if looks && s.ablaze > 2.2 && s.goal.is_none_or(|g| self.water_at(g).1 < 0.2) { s.jolt += 3.; }
        } else {
            if looks {
                let fire = self.visible_flames.iter().map(|f| V::from(f.at)).filter(|p| p.distance_squared(foot + V::Y) < 14.);
                let fire = fire.min_by(|a, b| a.distance_squared(foot).total_cmp(&b.distance_squared(foot)));
                if let Some(at) = fire { s.alarm = Some((at, 1.6)); }
            }
            if let Some((from, left)) = s.alarm {
                fast = kind.run;
                s.alarm = Some((from, left - STEP)).filter(|a| a.1 > 0.);
                if looks || s.goal.is_none() {
                    let away = (foot - from).with_y(0.).try_normalize().unwrap_or(heading(s.yaw));
                    let best = (0..12).map(way).map(|d| (d.dot(away) + 0.25 * self.clear(kind, foot, d, 4.) + if d.dot(away) < 0. { -1. } else { 0. }, d));
                    let best = best.max_by(|a, b| a.0.total_cmp(&b.0)).map_or(away, |b| b.1);
                    s.goal = Some(foot + best * 4.);
                }
                if s.alarm.is_none() { (s.goal, s.idle) = (None, 0.8 + self.rand()); }
            } else if s.goal.is_none() {
                s.idle -= STEP;
                if s.idle <= 0. {
                    s.idle = 0.5;
                    let back = (s.home - foot).with_y(0.);
                    for _ in 0..4 {
                        let turn = TAU * self.rand();
                        let (sin, cos) = sin_cos(turn);
                        let mut d = V::new(cos, 0., sin);
                        if back.length() > 9. { d = (back.normalize() + 0.6 * d).normalize_or_zero(); }
                        let far = 2. + 6. * self.rand();
                        let far = self.clear(kind, foot, d, far);
                        if far > 1.2 {
                            s.goal = Some(foot + d * far);
                            break;
                        }
                    }
                }
            }
        }
        s.wants = V::ZERO;
        if let Some(goal) = s.goal {
            let to = (goal - foot).with_y(0.);
            let far = to.length();
            if far < 0.35 {
                (s.goal, s.idle, s.stuck) = (None, 1. + 5. * self.rand(), 0.);
            } else {
                s.wants = to * (fast * (1. - 0.45 * s.hurt.min(1.)) / far);
                s.stuck = if going.dot(to) < 0.2 * fast * far { s.stuck + STEP } else { (s.stuck - STEP).max(0.) };
                if s.stuck > 1.2 { (s.goal, s.idle, s.stuck) = (None, 0.3, 0.); }
            }
        }
    }

    fn live(&mut self, kind: &Kind, s: &mut Somebody, others: &[(u32, V)]) {
        let mut segs: Vec<Seg> = Vec::with_capacity(s.parts.len());
        for &id in &s.parts {
            let Some(body) = self.things.get(id).filter(|t| t.limb == s.id).and_then(|t| t.body) else { continue };
            if let Some((at, v, q, w, m)) = self.bodies.state(body) { segs.push(Seg { id, body, at, v, q, w, m }); }
        }
        if segs.len() < s.parts.len() {
            // Some of it is gone. The rest lies there and is what it is.
            s.parts.retain(|&id| segs.iter().any(|g| g.id == id));
            if segs.is_empty() { return; }
        }
        let mass: f32 = segs.iter().map(|g| g.m).sum();
        let mid = segs.iter().map(|g| g.at * g.m).sum::<V>() / mass;
        let vel = segs.iter().map(|g| g.v * g.m).sum::<V>() / mass;
        s.secs += STEP;
        s.vel = vel.into();
        if segs.len() < kind.parts.len() || s.hurt >= 1. {
            if s.state != State::Dead {
                (s.state, s.secs, s.hurt) = (State::Dead, 0., 1.);
                self.bodies.stand(s.id, false);
            }
            self.shaken(s, &segs);
            return;
        }
        // Whatever took hold of it between the last step and this one.
        let kicked = segs.iter().zip(&s.last).map(|(g, was)| (g.v - *was).length() * g.m).sum::<f32>() / mass;
        if kicked > 0.35 { s.jolt += kicked; }
        // All of it at once, as from a blast, does less harm than the same on one spot.
        let dealt = segs.iter().zip(&s.last).map(|(g, was)| crate::math::square(((g.v - *was).length() - 2.).max(0.)) * 0.5 * g.m).sum::<f32>();
        s.hurt += ALLOVER * dealt / (KILLS * mass);
        s.tone = (s.tone + STEP / 0.7).min(1.).min(1. - (0.45 * (std::mem::take(&mut s.jolt) - 0.4)).clamp(0., 0.9));

        let root = &segs[0];
        let stands = kind.parts[0].at.y;
        let face = heading(s.yaw);
        let floor = self.floor(root.at, stands + DROPS);
        let (surface, _) = self.water_at(root.at);
        let ground = floor.map_or(f32::NEG_INFINITY, |f| f.y);
        let afloat = surface > ground + 0.7 * kind.tall && surface > root.at.y - 0.25 * kind.crown;
        let carried = floor.and_then(|f| self.thing(f.on?)?.body.filter(|_| self.thing(f.on.unwrap()).is_some_and(|t| t.free))).map(|b| self.bodies.going_at(b, root.at));
        let base = carried.unwrap_or(V::ZERO);
        let foot = V::new(root.at.x, if floor.is_some() { ground } else { root.at.y - stands }, root.at.z);
        let high = root.at.y - ground;
        let going = (vel - base).with_y(0.);

        // How it stands with it.
        let was = s.state;
        if s.state.up() && !s.led { self.think(kind, s, foot, going); }
        let mut want = if s.shock > 0. { V::ZERO } else { s.wants.with_y(0.) };
        for (id, at) in others {
            let off = (root.at - *at).with_y(0.);
            let gap = off.length();
            if *id != s.id && gap < 0.75 && gap > 1e-3 && !s.led { want += off * (0.9 * (0.75 - gap) / gap); }
        }
        // What was done to the way it goes since it last had a say in it. Merely held up by what is before it, or turned
        // aside along it, does not count.
        let held = going.dot(want) > -0.1 * want.length() && going.length() < s.meant.length() + 0.15;
        if !held { s.astray += going - s.meant; }
        s.astray = (s.astray * (1. - 3. * STEP)).clamp_length_max((going - want).length());
        s.meant = going;
        let off = s.astray.length();
        let upright = (root.q * V::Y).y;
        s.low = if high < 0.5 * stands { s.low + STEP } else { 0. };
        match s.state {
            State::Dead => {}
            State::Down => {
                let slow = vel.length() < 0.9 || s.secs > s.lies + 3. && vel.length() < 2.;
                if afloat && s.shock <= 0. && s.secs > 0.8 {
                    s.state = State::Swim;
                } else if s.secs > s.lies && s.shock <= 0. && slow && high < stands * 1.1 && (s.burning == 0. || s.secs > 8.) {
                    (s.state, s.from) = (State::Rise, high.clamp(0.05, stands));
                }
            }
            State::Rise => {
                if s.shock > 0. || off > FALLS {
                    s.state = State::Down;
                } else if s.secs > 1.15 {
                    // Something lies on it, or there is no room.
                    s.state = if high > 0.72 * stands && upright > 0.7 { State::Stand } else { State::Down };
                }
            }
            State::Swim => {
                if s.shock > 0. || s.breath <= 0. { s.state = State::Down; } else if !afloat { s.state = if high < stands * 1.2 { State::Rise } else { State::Down }; }
            }
            _ => {
                let reels = off > REELS || s.tone < 0.5;
                let gone = floor.is_none();
                if afloat {
                    s.state = State::Swim;
                } else if s.shock > 0. || off > FALLS || upright < 0.55 || gone || s.low > 0.2 || s.tone < 0.15 || s.state == State::Stagger && s.secs > LASTS && off > REELS {
                    s.state = State::Down;
                } else if reels {
                    s.state = State::Stagger;
                } else if s.state != State::Stagger || off < 0.5 * REELS && s.tone > 0.7 {
                    s.state = if going.length() > 0.25 { State::Walk } else { State::Stand };
                }
            }
        }
        if s.state != was {
            if s.state.up() != was.up() { self.bodies.stand(s.id, s.state.up()); }
            if s.state == State::Down {
                (s.lies, s.goal) = (0.7 + 2.5 * s.hurt + self.rand() + if was == State::Rise { 1.2 } else { 0. }, None);
            }
            if s.state == State::Rise && was == State::Swim { s.from = high.clamp(0.05, stands); }
            let on = |a: State| matches!(a, State::Stand | State::Walk);
            if !(on(s.state) && on(was)) { s.secs = 0.; }
        }
        if !s.state.up() {
            self.shaken(s, &segs);
            return;
        }

        // Which way it turns.
        let to = s.faces.or_else(|| (want.length() > 0.2).then(|| atan2(-want.x, -want.z)));
        if let Some(to) = to {
            let d = (to - s.yaw + PI).rem_euclid(TAU) - PI;
            s.yaw += d.clamp(-kind.spin * STEP, kind.spin * STEP);
            s.yaw = (s.yaw + PI).rem_euclid(TAU) - PI;
        }

        // How it holds itself.
        let swims = s.state == State::Swim;
        let power = if s.state == State::Rise { 0.35 + 0.65 * smooth(s.secs / 0.9) } else { 1. };
        let control = power * (0.25 + 0.75 * s.tone);
        let speed = going.dot(face);
        let pace = (going.length() / kind.walk).min(3.);
        let amp = if swims { 0.8 } else { pace.min(1.) * (1. + 0.28 * (pace - 1.).max(0.)) };
        s.beat += if swims { 0.9 * STEP } else { STEP * speed / (kind.stride * (0.75 + 0.35 * pace)) };
        let t = self.steps as f32 * STEP + s.id as f32 * 1.7;
        let wild = if s.burning > 0. { 1. } else if swims { 0.35 } else if s.state == State::Stagger { (0.35 + 0.25 * off + 0.5 * (1. - s.tone)).min(1.) } else { 0. };
        // It looks for the next step a little ahead, and takes it before it is there.
        let mut rests = stands - 0.03 * amp.min(1.3);
        if let Some(f) = floor {
            let ahead = root.at + (vel - base).with_y(0.) * 0.16 + face * (0.12 * pace.min(1.));
            if let Some(next) = self.floor(ahead, stands + 0.3).filter(|n| n.y > f.y + 0.03 && n.y < f.y + STEPS) { rests += next.y - f.y; }
        }
        if s.state == State::Rise { rests = s.from + (rests - s.from) * smooth(s.secs / 0.85); }
        // As high as it is over its feet, so far its legs are bent.
        let reach = ((high - (stands - kind.leg)) / kind.leg).clamp(0.3, 1.);
        let fold = if swims || floor.is_none() { 0.35 } else { acos(reach.min(1. - 0.004)) };
        let bent = |i: usize, p: &Part| {
            let (sin_, cos_) = sin_cos(TAU * (s.beat + p.beat));
            let mut a = p.rest;
            a.x += amp * (p.swing * sin_ + p.bend * cos_.max(0.)) + p.fold * fold;
            if i == 1 { a.x += 0.02 * sin(1.7 * t); }
            if wild > 0. {
                let k = i as f32 * 2.3;
                let (f, c) = (sin(8.3 * t + k), cos(6.7 * t + 1.9 * k));
                a += V::new(0.55 * p.flail * (f + 0.5 * p.flail.signum()), 0.2 * p.flail * c, 0.5 * p.flail * c.abs() * p.at.x.signum() * f32::from(p.at.x != 0.)) * wild;
            }
            for (k, r) in p.turns.iter().enumerate() { a[k] = a[k].clamp(r[0], r[1]); }
            if p.turns.len() == 1 { (a.y, a.z) = (0., 0.); }
            a
        };
        // It leans into the way it is taken, and into its own hurry.
        let mut lean = s.astray * 0.11 + want * 0.03;
        if swims { lean = face * 0.5; }
        let lean = lean.clamp_length_max(0.45);
        let mut turn = about(V::Y, s.yaw);
        if kind.level > 0. {
            let (a, b) = (self.ground.height_at(root.at.x + 0.45 * face.x, root.at.z + 0.45 * face.z), self.ground.height_at(root.at.x - 0.45 * face.x, root.at.z - 0.45 * face.z));
            let slope = if floor.is_some_and(|f| f.on.is_none()) { atan2(a - b, 0.9).clamp(-0.6, 0.6) } else { 0. };
            turn = turn * about(V::X, slope * kind.level);
        }
        let l = lean.length();
        if l > 1e-3 { turn = about(V::Y.cross(lean / l), l) * turn; }
        let pose = kind.pose(V::ZERO, turn, bent);
        let centre = pose.iter().zip(&segs).map(|(p, g)| p.0 * g.m).sum::<V>() / mass;

        // What the muscles do goes from one part to the other: all together it is nothing.
        let mut more: Vec<(V, V)> = Vec::with_capacity(segs.len());
        for (g, (at, q)) in segs.iter().zip(&pose) {
            let v = (mid + (*at - centre) - g.at) * FOLLOWS + vel - g.v;
            let w = arc(*q * g.q.inverse()) * FOLLOWS - g.w;
            more.push((v.clamp_length_max(REACHES * control * STEP), w.clamp_length_max(TURNS * control * STEP)));
        }
        let own = more.iter().zip(&segs).map(|(d, g)| d.0 * g.m).sum::<V>() / mass;

        // What the legs do to the whole: no more than they are strong, and no more along the ground than they grip.
        let mut push = V::ZERO;
        if swims {
            let height = surface - (kind.crown - 0.25);
            let lift = (6. * (height - root.at.y) - 3. * vel.y).clamp(-1., 4.) * power;
            let run = self.thing(root.id).and_then(|t| t.bath).map_or([0.; 2], |b| b.run);
            let stroke = (want.clamp_length_max(1.) + V::new(run[0], 0., run[1]) - vel.with_y(0.)).clamp_length_max(1.6 * STEP);
            push = V::Y * (lift * STEP) + stroke;
        } else if let Some(f) = floor.filter(|_| high < rests + 0.1) {
            let rise = vel.y - base.y;
            let mut bears = ((SPRING * (rests - high) - EASES * rise + G) * (0.4 + 0.6 * power)).clamp(0., BEARS * G * power);
            // Under water less of it is left to stand with.
            let borne = segs.iter().filter_map(|g| self.thing(g.id)).map(|t| t.bath.map_or(0., |b| b.lift * t.sunk)).sum::<f32>() / mass;
            if s.wants.y > 0. && rise < 0.5 && s.state != State::Rise {
                bears = (s.wants.y - rise) / STEP;
                s.wants.y = 0.;
            } else if borne > 0. {
                bears = (bears - borne).max(0.);
            }
            let slick = match f.on.and_then(|id| self.thing(id)) {
                Some(t) => t.slides(&self.table),
                None => self.ground.at(root.at.x, root.at.z).and_then(|i| self.ground.slick(&self.table, i)).unwrap_or(1.),
            };
            let grip = if slick < 0.3 { slick } else { GRIP };
            let steer = (want - going).clamp_length_max(grip * bears.min(1.6 * G) * STEP * (0.35 + 0.65 * s.tone));
            push = steer + V::Y * (bears * STEP);
            s.meant = going + steer;
            // It stands on something: that feels it.
            let landed = rise < -1.2 && high > 0.8 * stands;
            let soles: Vec<usize> = (0..segs.len()).filter(|&i| kind.parts[i].foot).collect();
            let down: Vec<usize> = soles.iter().copied().filter(|&i| amp < 0.2 || cos(TAU * (s.beat + kind.parts[i].beat)) * speed.signum() <= 0.).collect();
            let down = if down.is_empty() { soles } else { down };
            let share = mass * bears * STEP / down.len().max(1) as f32;
            for i in down {
                let at = V::new(segs[i].at.x, f.y, segs[i].at.z);
                self.folk.soles.push(Touch { a: Some(segs[i].id), b: f.on, closing: if landed { -rise } else { 0. }, share: 1., at: at.into(), impulse: share, dir: [0., -1., 0.] });
            }
            if let Some(b) = f.on.and_then(|id| self.thing(id)).filter(|t| t.free).and_then(|t| t.body) {
                self.bodies.strike(b, -push * mass, V::new(root.at.x, f.y, root.at.z));
            }
        }
        for (g, (v, w)) in segs.iter().zip(more) { self.bodies.drive(g.body, v - own + push, w); }
    }

    /// It does nothing of itself any more; but a current goes through it, or it rolls about because it burns.
    fn shaken(&mut self, s: &mut Somebody, segs: &[Seg]) {
        let rolls = s.burning > 0. && s.hurt < 1. && s.secs > 0.25;
        if s.shock <= 0. && !rolls { return; }
        for g in segs {
            let [a, b, c, d] = [0; 4].map(|_| self.rand() - 0.5);
            if d.abs() > if rolls { 0.42 } else { 0.32 } {
                let hard = if s.shock > 0. { 15. } else { 9. };
                self.bodies.drive(g.body, V::Y * (0.5 * (d.abs() - 0.3)), V::new(a, b, c) * hard);
            }
        }
    }

    /// What it wears is thin: it takes fire from a flame that is on it for a second, long before the flesh would, unless it
    /// is soaked. Who lies on the ground and rolls puts it out again.
    fn catches(&mut self, kind: &Kind, s: &mut Somebody) {
        let dt = 3. * STEP;
        let rolls = s.state == State::Down && s.secs > 0.5;
        s.came.resize(s.parts.len(), [0., f32::INFINITY]);
        s.surface.resize(s.parts.len(), [0.; 2]);
        for ((&id, came), sample) in s.parts.iter().zip(&mut s.came).zip(&mut s.surface) {
            let Some(th) = self.things.get(id).filter(|t| t.limb == s.id) else { continue };
            let t = &self.table;
            let holds = th.place.warmth(t);
            let [water, owed] = *sample;
            let cooler = th.sunk > 0. && self.ground.at(th.pos[0], th.pos[2]).is_some_and(|i| {
                let pool = self.ground.pool[i];
                t.get(pool.stuff).phase == crate::stuff::Phase::Liquid
                    && crate::place::lights(t, kind.wears, pool.temp).is_some_and(|(need, _)| need > 0.)
            });
            if th.place.water > water || cooler {
                // A rinse brings its own heat. Only the part that could
                // also have come through the surface can light the clothing.
                let heat = th.place.surface_heat(t, owed) / th.place.area.max(1e-3);
                *came = [came[0] * (1. - dt) + (holds - came[1]).max(0.).min(heat), holds];
            } else {
                *came = [came[0] * (1. - dt) + (holds - came[1]).max(0.), holds];
            }
            *sample = [th.place.water, th.place.owed];
            if rolls {
                came[0] = 0.;
                if th.place.temp > 90. { self.things.get_mut(id).unwrap().place.temp -= 170. * dt; }
            }
            let th = self.things.get(id).unwrap();
            if rolls || th.place.burn > 0. { continue; }
            let Some((needs, flame)) = crate::place::lights(t, kind.wears, th.place.temp) else { continue };
            if came[0] > needs + 2500. * th.place.water / th.place.area.max(1e-3) && th.sunk < 0.3 {
                let p = &mut self.things.get_mut(id).unwrap().place;
                p.kindle(&self.table, 0.55 * flame);
                *came = [0., p.warmth(&self.table)];
                *sample = [p.water, p.owed];
            }
        }
    }

    /// After the step: what met it, lay on it, burnt it, ran through it, and what it had to breathe.
    pub(crate) fn feel(&mut self) {
        if self.folk.list.is_empty() { return; }
        let _work = crate::trace::work(crate::trace::Moving, "feel", self.folk.list.len());
        let mut list = std::mem::take(&mut self.folk.list);
        let kinds = std::mem::take(&mut self.folk.kinds);
        let mut press: Vec<Vec<f32>> = list.iter().map(|s| vec![0.; s.parts.len()]).collect();
        let mut hits = vec![0f32; list.len()];
        for t in &self.touches {
            for me in [t.a, t.b].into_iter().flatten() {
                let Some(who) = self.things.get(me).map(|t| t.limb).filter(|&l| l > 0) else { continue };
                let Ok(k) = list.binary_search_by_key(&who, |s| s.id) else { continue };
                let Some(i) = list[k].parts.iter().position(|&p| p == me) else { continue };
                let part = kinds[list[k].kind].parts.get(i).filter(|_| list[k].parts.len() == kinds[list[k].kind].parts.len());
                if t.closing > TAKES {
                    // Joules it had to take there, less what a body takes without harm.
                    hits[k] += 0.5 * t.impulse * (t.closing - TAKES * TAKES / t.closing) * part.map_or(1., |p| p.vital);
                } else if !(part.is_some_and(|p| p.foot) && list[k].state.up()) {
                    press[k][i] += t.impulse / STEP;
                }
                // Walking into what stands there only stops it.
                let firm = t.a.and(t.b).is_none_or(|_| [t.a, t.b].into_iter().flatten().any(|o| o != me && self.things.get(o).is_some_and(|o| !o.free)));
                if t.closing > 0.8 && !(firm && list[k].state.up() && t.closing < 6.) { list[k].jolt += t.impulse / 80.; }
            }
        }
        let ticked = self.steps % 3 == 2;
        for (k, s) in list.iter_mut().enumerate() {
            let kind = &kinds[s.kind];
            if ticked { self.catches(kind, s); }
            let things: Vec<_> = s.parts.iter().filter_map(|&id| self.things.get(id)).filter(|t| t.limb == s.id).collect();
            let mass = things.iter().map(|t| t.mass()).sum::<f32>().max(1.);
            if s.state != State::Dead {
                s.hurt += hits[k] / (KILLS * mass);
                let over: f32 = press[k].iter().map(|f| (f - LAIN * mass).max(0.)).sum();
                s.hurt += over / (CRUSHES * mass) * STEP;
            }
            s.shock = (s.shock - STEP).max(0.);
            s.last.clear();
            s.last.extend(s.parts.iter().map(|&id| self.things.get(id).and_then(|t| t.body).map_or(V::ZERO, |b| self.bodies.going(b))));
            if !ticked { continue; }
            let dt = 3. * STEP;
            let all = things.len().max(1) as f32;
            s.burning = things.iter().filter(|t| t.place.burn > 0.).count() as f32 / all;
            s.ablaze = if s.burning > 0. { s.ablaze + dt } else { 0. };
            s.wet = things.iter().map(|t| t.place.wet(&self.table).min(1.).max(t.sunk)).sum::<f32>() / all;
            if s.state == State::Dead { continue; }
            let hot: f32 = things.iter().map(|t| ((t.place.temp - 60.) / 350.).clamp(0., 1.)).sum::<f32>() / all;
            let cold: f32 = things.iter().map(|t| ((-8. - t.place.temp) / 60.).clamp(0., 1.)).sum::<f32>() / all;
            s.hurt += (0.05 * hot + 0.05 * s.burning.sqrt() + 0.12 * cold) * dt;
            if cold > 0. { s.tone = s.tone.min(1. - 0.6 * cold); }
            let current = things.iter().map(|t| t.current).fold(0., f32::max);
            if current > 0.5 {
                s.shock = s.shock.max((0.5 + 0.03 * current).min(2.2));
                s.hurt += 0.0065 * current * 80. / mass;
            }
            if let Some(head) = kind.parts.iter().position(|p| p.vital >= 2.).and_then(|i| s.parts.get(i)).and_then(|&id| self.things.get(id)) {
                let earth = self.ground.height_at(head.pos[0], head.pos[2]) > head.pos[1] + 0.05;
                let foul = self.gas.fresh(head.pos) < 0.4;
                s.breath = if head.sunk > 0.6 || earth || foul { s.breath - dt } else { (s.breath + 5. * dt).min(AIR) }.max(0.);
                if s.breath <= 0. { s.hurt += 0.16 * dt; }
            }
            if s.hurt < 1. && s.burning == 0. && s.breath > 1. { s.hurt = (s.hurt - 0.006 * dt).max(0.); }
            // It hears what goes on.
            let at = things.first().map_or(V::ZERO, |t| V::from(t.pos));
            for e in &self.events {
                let far = match e.what {
                    What::Blast => 30.,
                    What::Strike => 22.,
                    What::Shatter if e.size > 0.4 => 7.,
                    What::Snap if e.size > 0.4 => 8.,
                    What::Thud if e.size > 3. => 7.,
                    _ => continue,
                };
                let off = V::from(e.at) - at;
                if hypot(off.x, off.z) < far { s.alarm = Some((e.at.into(), 2.4)); }
            }
        }
        (self.folk.list, self.folk.kinds) = (list, kinds);
    }
}

// ── put away and back ──

impl World {
    /// Those whose first part is one of these.
    pub(crate) fn folk_among(&self, has: &dyn Fn(ThingId) -> bool) -> Vec<Somebody> {
        self.folk.list.iter().filter(|s| s.parts.first().is_some_and(|&p| has(p))).cloned().collect()
    }

    /// They are gone; their parts are for the caller to take.
    pub(crate) fn folk_lifted(&mut self, has: &dyn Fn(ThingId) -> bool) {
        let gone: Vec<u32> = self.folk_among(has).iter().map(|s| s.id).collect();
        self.folk.list.retain(|s| !gone.contains(&s.id));
        for id in gone { self.bodies.stand(id, false); }
    }

    /// Somebody is back. His parts are there already, under the numbers that `to` knows.
    pub(crate) fn folk_back(&mut self, mut s: Somebody, to: &dyn Fn(ThingId) -> Option<ThingId>) {
        if self.folk.kinds.is_empty() { self.folk.kinds = read(&self.table); }
        let Some(kind) = self.folk.kinds.get(s.kind).cloned() else { return };
        self.folk.next += 1;
        s.id = self.folk.next;
        s.parts = s.parts.iter().map(|&p| to(p).unwrap_or(ThingId::MAX)).collect();
        s.surface.clear();
        for came in &mut s.came { came[1] = f32::INFINITY; }
        for (k, &part) in s.parts.iter().enumerate() {
            let Some(th) = self.things.get_mut(part).filter(|th| th.limb != 0) else { continue };
            th.limb = s.id;
            if let Some(b) = th.body { self.bodies.belongs(b, part, s.id, kind.parts.get(k).is_some_and(|p| p.foot)); }
        }
        let body = |w: &World, k: usize| s.parts.get(k).and_then(|&p| w.things.get(p)).filter(|th| th.limb == s.id).and_then(|th| th.body);
        for (i, p) in kind.parts.iter().enumerate().skip(1) {
            if let (Some(a), Some(b)) = (body(self, p.of), body(self, i)) { s.joints.extend(self.bodies.limb(a, b, p.on, &p.turns, TONE)); }
        }
        self.bodies.stand(s.id, s.state.up());
        self.folk.list.push(s);
    }
}
