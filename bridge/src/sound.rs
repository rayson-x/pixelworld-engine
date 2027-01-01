//! What is to be heard, for whoever plays it (game/sound/sound.gd). What happens in the world is gathered here, much at
//! once into one large sound with the small ones after it; each is made by what it is made of (`voice.rs`), and arrives
//! after as long as sound takes to come from there.
use std::collections::HashMap;
use std::sync::mpsc::{channel, Receiver, Sender};

use godot::classes::audio_stream_wav::{Format, LoopMode};
use godot::classes::AudioStreamWav;
use godot::prelude::*;
use world::heard::{Heard, Kind, KINDS};
use world::stuff::{Phase, Stuff, StuffId, NONE};
use world::{Event, Quantity, What};

use crate::voice::{self, Call, Timbre, RATE};
use crate::World;

/// Noises that go on, with those that come of what happens: steam, what rumbles and what clatters as much comes down.
const HUMS: usize = KINDS + 3;
const STEAM: usize = KINDS;
const RUMBLE: usize = KINDS + 1;
const CLATTER: usize = KINDS + 2;
/// Metres a second.
const SOUND: f32 = 340.;
/// Metres to a side of what is taken as one place, how many sounds at the most begin in one frame, and how long one
/// waits to be made, seconds.
const PLACE: f32 = 9.;
const AT_ONCE: usize = 7;
const WAITS: f64 = 0.3;
/// Steps of motion from one look at what goes on to the next.
const EVERY: u64 = 6;
/// Bytes of sounds that are kept ready.
const KEEPS: usize = 9_000_000;
/// How loud each of the noises that go on is under what happens: they are the bed, and a blow has to stand out of it.
const BED: [f32; HUMS] = [0.45, 0.35, 0.45, 0.38, 0.4, 0.24, 0.5, 0.6, 0.6, 0.5, 0.6, 0.6, 0.5, 0.5, 0.4, 0.9, 0.5];
/// What is fainter than this does not arrive, nor what is this much fainter than what has just been heard.
const FAINT: f32 = 0.014;
const DROWNS: f32 = 0.08;

/// Much of one kind and one stuff in one place.
struct Lot {
    size: f32,
    at: Vector3,
    dull: bool,
    soft: f32,
}

/// A sound on its way to the ear, and how it is made.
struct Shot {
    due: f64,
    make: Make,
    gain: f32,
    pitch: f32,
    at: Vector3,
    dull: bool,
}

#[derive(Clone, Copy, PartialEq, Eq, Hash)]
struct Make {
    call: Call,
    stuff: StuffId,
    class: i8,
    soft: u8,
    take: u8,
}

#[derive(Default, Clone, Copy)]
struct Hum {
    gain: f32,
    pitch: f32,
    at: Vector3,
    dull: bool,
}

struct Kept {
    /// None: it is being made.
    wav: Option<Gd<AudioStreamWav>>,
    bytes: usize,
    used: f64,
}

type Made = (Result<Make, usize>, Vec<i16>);

struct Stock {
    ask: Sender<(Result<Make, usize>, Timbre, f32, f32, u32)>,
    got: Receiver<Made>,
    all: HashMap<Make, Kept>,
    hums: Vec<Option<Gd<AudioStreamWav>>>,
    /// Which of them were asked for: each is made when it is first to be heard.
    asked: [bool; HUMS],
}

#[derive(Default)]
pub(crate) struct Ears {
    /// Nobody listens as long as nobody asked.
    stock: Option<Stock>,
    at: Vector3,
    now: f64,
    timbres: Vec<Timbre>,
    lots: HashMap<(Call, StuffId, i32, i32), Lot>,
    /// When the last of a kind and a stuff began, and how large it was.
    last: HashMap<(Call, StuffId), (f64, f32)>,
    /// How loud it has just been, and how much began in the last half second.
    over: f32,
    busy: f32,
    shots: Vec<Shot>,
    heard: Heard,
    dulled: [bool; KINDS],
    /// Steps of motion at which it was last looked at what goes on, and last told what happened.
    seen: u64,
    told: u64,
    /// Metres the land a hand holds was up then.
    land: f32,
    hums: [Hum; HUMS],
    /// What a hand, or what happened a moment ago, adds to each of them, and whence. It dies down by itself.
    after: [(f32, Vector3); HUMS],
    dice: u32,
}

fn clip(x: f32, a: f32, b: f32) -> f32 { x.clamp(a, b) }

/// Seconds between two sounds of one kind and one stuff: what comes sooner waits and counts with the next.
fn gap(c: Call) -> f64 {
    match c {
        Call::Hit | Call::Snap | Call::Splash => 0.07,
        Call::Shatter => 0.1,
        Call::Whoof | Call::Freeze | Call::Zap => 0.24,
        Call::Hiss => 0.4,
        Call::Blade | Call::Blast => 0.03,
        Call::Shove => 0.1,
        Call::Field => 0.3,
        Call::Thunder => 0.5,
    }
}

/// How large the steps are in which sounds are made, as a ratio of size, and how the pitch goes by what lies between.
fn steps(c: Call) -> (f32, f32) {
    match c {
        Call::Hit | Call::Shatter => (2.6, 0.31),
        Call::Snap => (1.7, 0.6),
        Call::Splash => (3.2, 0.17),
        Call::Blast => (3., 0.12),
        Call::Whoof | Call::Hiss => (5., 0.06),
        Call::Blade => (2., 0.1),
        _ => (1., 0.),
    }
}

/// How loud it is close by, 1 as loud as anything gets.
fn loud(c: Call, size: f32, soft: f32, t: &Timbre) -> f32 {
    let firm = clip((t.strong / 150.).powf(0.4), 0.08, 1.15);
    match c {
        Call::Hit => clip(0.10 * size.powf(0.3) * firm * (1. - 0.4 * soft), 0., 1.3),
        Call::Snap => clip(0.34 * (size / 0.1).powf(0.55) * firm, 0., 1.1),
        Call::Shatter => clip(0.2 * size.powf(0.33) * firm, 0., 1.3),
        Call::Splash => clip(0.11 * size.powf(0.4), 0., 1.),
        Call::Whoof => clip(0.10 * size.powf(0.32), 0., 0.6),
        Call::Hiss => clip(0.14 * size.powf(0.3), 0., 0.5),
        Call::Freeze => clip(0.10 * size.powf(0.25), 0., 0.4),
        Call::Thunder => 1.35,
        Call::Blast => clip(0.85 * size.powf(0.28), 0.1, 1.5),
        Call::Zap => 0.55,
        Call::Blade => clip(0.3 * size.powf(0.3), 0.15, 0.9),
        Call::Shove => 0.35 + 0.5 * size,
        Call::Field => 0.22 + 0.3 * size,
    }
}

impl Stock {
    fn open() -> Stock {
        let (ask, asked) = channel::<(Result<Make, usize>, Timbre, f32, f32, u32)>();
        let (tell, got) = channel();
        // It ends when nobody can ask any more.
        std::thread::spawn(move || {
            for (what, t, size, soft, seed) in asked {
                let made = match what {
                    Ok(m) => voice::sound(m.call, &t, size, soft, seed),
                    Err(k) => voice::hum(k),
                };
                if tell.send((what, made)).is_err() { return; }
            }
        });
        Stock { ask, got, all: HashMap::new(), hums: vec![None; HUMS], asked: [false; HUMS] }
    }

    fn want(&mut self, hum: usize, t: &Timbre) {
        if !std::mem::replace(&mut self.asked[hum], true) { let _ = self.ask.send((Err(hum), *t, 0., 0., 0)); }
    }

    fn take_in(&mut self, now: f64) {
        while let Ok((what, x)) = self.got.try_recv() {
            let wav = wav(&x, what.is_err());
            match what {
                Ok(m) => { self.all.insert(m, Kept { wav: Some(wav), bytes: 2 * x.len(), used: now }); }
                Err(k) => self.hums[k] = Some(wav),
            }
        }
        let mut all: usize = self.all.values().map(|k| k.bytes).sum();
        while all > KEEPS {
            let Some((&m, _)) = self.all.iter().filter(|k| k.1.wav.is_some()).min_by(|a, b| a.1.used.total_cmp(&b.1.used)) else { break };
            all -= self.all.remove(&m).map_or(0, |k| k.bytes);
        }
    }

    /// The sound, or any other take of it while this one is being made.
    fn ready(&mut self, m: Make, t: &Timbre, now: f64) -> Option<Gd<AudioStreamWav>> {
        if !self.all.contains_key(&m) {
            self.all.insert(m, Kept { wav: None, bytes: 0, used: now });
            let (ratio, _) = steps(m.call);
            let size = if ratio > 1. { ratio.powi(m.class.into()) } else { f32::from(m.class) / 3. };
            let seed = u32::from(m.take) * 977 + u32::from(m.stuff) * 131 + (m.class as i32 + 40) as u32 * 17 + m.call as u32;
            let _ = self.ask.send((Ok(m), *t, size, f32::from(m.soft) * 0.42, seed));
        }
        let take = (0..3).map(|k| (m.take + k) % 3).find(|&k| self.all.get(&Make { take: k, ..m }).is_some_and(|k| k.wav.is_some()))?;
        let kept = self.all.get_mut(&Make { take, ..m })?;
        kept.used = now;
        kept.wav.clone()
    }
}

fn wav(x: &[i16], round: bool) -> Gd<AudioStreamWav> {
    // Where a sound goes round, Godot reads the sample at its end as well before it is back at the start: one past the last,
    // and on a phone that is the end of the program. So the first stands there once more.
    let again = x.first().filter(|_| round);
    let mut data = PackedByteArray::new();
    data.resize(2 * (x.len() + again.is_some() as usize));
    for (to, v) in data.as_mut_slice().chunks_exact_mut(2).zip(x.iter().chain(again)) { to.copy_from_slice(&v.to_le_bytes()); }
    let mut wav = AudioStreamWav::new_gd();
    wav.set_format(Format::FORMAT_16_BITS);
    wav.set_mix_rate(RATE as i32);
    wav.set_data(&data);
    if round {
        wav.set_loop_mode(LoopMode::FORWARD);
        wav.set_loop_end(x.len() as i32);
    }
    wav
}

impl Ears {
    fn rand(&mut self) -> f32 {
        let d = &mut self.dice;
        *d = d.wrapping_mul(1664525).wrapping_add(1013904223);
        (*d >> 8) as f32 / (1u32 << 24) as f32
    }

    fn open(&mut self, sim: &world::World) {
        if self.stock.is_some() { return; }
        self.timbres = vec![Timbre::of(sim.table.get(NONE))];
        self.timbres.extend(sim.table.all().iter().map(Timbre::of));
        self.stock = Some(Stock::open());
    }

    /// What happened since it was last told.
    pub fn take(&mut self, events: &[Event], sim: &world::World) {
        if self.stock.is_none() { return; }
        let (from, now) = (std::mem::replace(&mut self.told, sim.motion_steps()), sim.motion_steps());
        let new = |step: u64| step > from && step <= now;
        for r in sim.rifts() {
            for s in r.slices.iter().filter(|s| new(s.when)) { self.call(Call::Blade, s.radius, Vector3::new(s.at.x, s.at.y, s.at.z)); }
            if new(r.due) {
                let at = Vector3::new(r.at.x, r.at.y, r.at.z);
                self.call(Call::Blade, 3. * r.radius, at);
                self.call(Call::Shove, 1., at);
            }
        }
        for e in events {
            let row = sim.table.get(e.stuff);
            let solid = matches!(row.phase, Phase::Solid) && e.stuff != NONE;
            let at = Vector3::new(e.at[0], e.at[1], e.at[2]);
            let (call, stuff, size) = match e.what {
                // As if it had come at four metres a second.
                What::Thud if solid => (Call::Hit, e.stuff, 25. * e.size),
                What::Snap if solid => (Call::Snap, e.stuff, clip((3. * e.size / row.strong.max(1.)).sqrt(), 0.012, 1.8)),
                What::Shatter if solid => (Call::Shatter, e.stuff, 10. * e.size),
                What::Splash => (Call::Splash, 0, e.size),
                What::Ignite => (Call::Whoof, 0, e.size),
                What::Quench | What::Boil => (Call::Hiss, 0, e.size),
                What::Freeze => (Call::Freeze, e.stuff, e.size),
                What::Strike => (Call::Thunder, 0, clip((self.at.distance_to(at) - 12.) / 110., 0., 1.)),
                What::Blast => (Call::Blast, 0, e.size),
                What::Turn => (Call::Shove, 0, 0.2),
                _ => continue,
            };
            self.gather(call, stuff, size, at, Some(sim));
        }
    }

    /// Something a hand did that the world makes no event of.
    pub fn call(&mut self, call: Call, size: f32, at: Vector3) {
        if self.stock.is_some() && at.is_finite() { self.gather(call, 0, size, at, None); }
    }

    /// A hand, or whatever it lets out, makes one of the noises that go on, for as long as it tells so. `much`: 0..1.
    fn feed(&mut self, hum: usize, much: f32, at: Vector3) {
        if self.stock.is_none() || !at.is_finite() || !(much > 0.) { return; }
        let carries = 5. + 11. * much;
        let much = much.min(1.) * carries / (carries + self.at.distance_to(at));
        let a = &mut self.after[hum];
        if much > a.0 { *a = (much, at); }
    }

    /// Heat, water, charge or motion out of a hand, or into it (`amount` below nothing).
    pub fn gives(&mut self, q: Quantity, amount: f32, at: Vector3) {
        match q {
            _ if amount < 0. => self.feed(Kind::Draw as usize, 0.5, at),
            Quantity::Heat => self.feed(Kind::Fire as usize, 0.3 * (amount / 200.).powf(0.25), at),
            Quantity::Water => self.feed(Kind::Fall as usize, 0.25 * (amount / 3.).powf(0.25), at),
            Quantity::Charge => self.call(Call::Zap, 1., at),
            Quantity::Motion => self.call(Call::Shove, clip(0.2 * amount.powf(0.2), 0.1, 1.), at),
        }
    }

    /// So many kilograms of a stuff run out of a hand.
    pub fn pours(&mut self, s: &Stuff, kg: f32, at: Vector3) {
        let hum = match s.phase { Phase::Gas => STEAM, Phase::Liquid => Kind::Fall as usize, _ => CLATTER };
        self.feed(hum, 0.3 * kg.powf(0.2), at);
    }

    /// Something is sent off: the faster and the heavier the harder the bang, and faster than sound it cracks.
    pub fn sent(&mut self, kg: f32, fast: f32, at: Vector3) {
        let mj = 0.5e-6 * kg * fast * fast;
        if fast > SOUND { self.call(Call::Blast, 0.1 * mj, at); } else { self.call(Call::Shove, clip(1.3 * mj.powf(0.25), 0.1, 1.), at); }
    }

    /// So many cubic metres of ground are moved by a hand.
    pub fn digs(&mut self, much: f32, at: Vector3) {
        self.feed(CLATTER, 0.45 * much.powf(0.3), at);
        self.feed(Kind::Roll as usize, 0.5 * much.powf(0.3), at);
    }

    /// Something hangs in a hand.
    pub fn holds(&mut self, at: Vector3) { self.feed(Kind::Light as usize, 0.22, at); }

    /// A field opens, or for a moment only: a push.
    pub fn opens(&mut self, radius: f32, seconds: f32, at: Vector3) {
        let big = (radius / 20.).min(1.);
        self.call(if seconds > 0. && seconds < 0.4 { Call::Shove } else { Call::Field }, big.max(0.1), at);
    }

    fn gather(&mut self, call: Call, stuff: StuffId, size: f32, at: Vector3, sim: Option<&world::World>) {
        if !size.is_finite() || size <= 0. && call != Call::Thunder { return; }
        let key = (call, stuff, (at.x / PLACE).floor() as i32, (at.z / PLACE).floor() as i32);
        let ear = self.at.to_array();
        if let Some(lot) = self.lots.get_mut(&key) {
            // The largest of them says how it sounds, and the others make it larger still.
            let p = match call { Call::Hit | Call::Snap => 1.7, Call::Shatter => 1.3, Call::Thunder | Call::Field | Call::Shove => 9., _ => 1.1 };
            let share = size / (size + lot.size).max(1e-6);
            lot.at = lot.at.lerp(at, share);
            lot.size = (lot.size.powf(p) + size.powf(p)).powf(1. / p);
            return;
        }
        if self.lots.len() > 200 { return; }
        let soft = sim.filter(|_| call == Call::Hit).and_then(|w| w.landed_on(at.to_array())).map_or(0., |on| {
            let t = &self.timbres;
            clip(1. - t[on as usize].quick / t[stuff as usize].quick.max(1.), 0., 1.)
        });
        let dull = sim.is_some_and(|w| w.muffled(ear, at.to_array()));
        self.lots.insert(key, Lot { size, at, dull, soft });
    }

    /// How long ago it was looked at what goes on.
    pub fn listen(&mut self, sim: &world::World) {
        let step = sim.motion_steps();
        if self.stock.is_none() || step < self.seen + EVERY && step >= self.seen { return; }
        self.seen = step;
        let ear = self.at.to_array();
        self.heard = sim.heard(ear);
        for (k, n) in self.heard.noises.iter().enumerate() {
            let near = [Kind::Rain, Kind::Wind, Kind::Leaves].iter().any(|&o| o as usize == k);
            self.dulled[k] = !near && n.loud > 0.02 && sim.muffled(ear, n.at);
        }
        // Land a hand holds grinds as it goes up or down.
        let Some((at, radius, up, ..)) = sim.isle() else { self.land = 0.; return };
        let speed = (up - std::mem::replace(&mut self.land, up)).abs() / (EVERY as f32 * world::bodies::STEP);
        let much = clip(radius / 9., 0.3, 1.) * clip(speed / 2.5, 0., 1.);
        self.feed(RUMBLE, much, Vector3::from_array(at));
        self.feed(CLATTER, 0.4 * much, Vector3::from_array(at));
    }

    /// So many seconds of the world go by for the ear. Returns what begins now.
    fn go_on(&mut self, dt: f32) -> Vec<Shot> {
        self.now += f64::from(dt);
        let now = self.now;
        self.over *= (-dt / 0.35).exp();
        self.busy *= (-dt / 0.5).exp();
        // The more there is going on, the more is put together into one; only what is far larger than the last does not wait.
        let waits = f64::from(1. + self.busy / 3.);
        let ripe: Vec<_> = self.lots.iter().filter(|(k, lot)| self.last.get(&(k.0, k.1)).is_none_or(|l| {
            now - l.0 >= gap(k.0) * waits || lot.size > 3. * l.1 && now - l.0 >= 0.03
        })).map(|l| *l.0).collect();
        for key in ripe {
            let lot = self.lots.remove(&key).unwrap();
            let (call, stuff) = (key.0, key.1);
            self.last.insert((call, stuff), (now, lot.size));
            let t = self.timbres[stuff as usize];
            let near = loud(call, lot.size, lot.soft, &t);
            let far = self.at.distance_to(lot.at);
            // What is loud carries further than it is loud.
            let carries = match call { Call::Thunder => 300., Call::Blast => 60., _ => 5. + 8. * near + 14. * near * near };
            let gain = near * (carries / (carries + far)).powf(1.3);
            if gain < FAINT { continue; }
            let part = carries / (carries + far);
            let mut more = |k: usize, much: f32| {
                let a = &mut self.after[k];
                a.1 = a.1.lerp(lot.at, much / (a.0 + much).max(1e-6));
                a.0 += much;
            };
            match call {
                Call::Hit | Call::Shatter => {
                    more(RUMBLE, 0.03 * (lot.size / 60.).powf(0.7).min(30.) * part);
                    if t.loss > 0.004 { more(CLATTER, 0.025 * (lot.size / 8.).powf(0.35).min(5.) * part); }
                }
                Call::Blast => more(RUMBLE, 0.8 * lot.size.powf(0.3).min(2.) * part),
                Call::Hiss => more(STEAM, 0.10 * lot.size.powf(0.4).min(4.) * part),
                _ => {}
            }
            let (ratio, bends) = steps(call);
            let (class, pitch) = if ratio > 1. {
                let c = clip((lot.size.ln() / ratio.ln()).round(), -9., 12.);
                (c as i8, (lot.size / ratio.powf(c)).powf(-bends))
            } else { ((clip(lot.size, 0., 1.) * 3.).round() as i8, 1.) };
            let takes = if matches!(call, Call::Hit | Call::Snap | Call::Shatter | Call::Splash) { 2.999 } else { 1.999 };
            let make = Make { call, stuff, class, soft: if call == Call::Hit { (lot.soft * 2.4) as u8 } else { 0 }, take: (self.rand() * takes) as u8 };
            // No two strokes of a blade sound alike.
            let pitch = pitch * if call == Call::Blade { 0.8 + 0.5 * self.rand() } else { 0.96 + 0.08 * self.rand() };
            // Thunder takes its time, so that one sees the flash first.
            let speed = if call == Call::Thunder { 0.4 * SOUND } else { SOUND };
            self.shots.push(Shot { due: now + f64::from(far / speed), make, gain, pitch, at: lot.at, dull: lot.dull });
        }
        let mut stock = self.stock.take().unwrap();
        stock.take_in(now);
        let (mut begins, mut left) = (Vec::new(), Vec::new());
        self.shots.sort_by(|a, b| b.gain.total_cmp(&a.gain));
        for s in std::mem::take(&mut self.shots) {
            // It is made while it is still on its way.
            let made = stock.ready(s.make, &self.timbres[s.make.stuff as usize], now).is_some();
            if s.due > now { left.push(s); }
            else if s.gain < DROWNS * self.over { continue; }
            else if made && begins.len() < AT_ONCE {
                self.over = self.over.max(s.gain);
                self.busy += 1.;
                begins.push(s);
            }
            else if now - s.due < WAITS && left.len() < 60 { left.push(s); }
        }
        self.shots = left;
        self.hum_on(dt);
        for (k, _) in self.hums.iter().enumerate().filter(|h| h.1.gain > 0.002) { stock.want(k, &self.timbres[0]); }
        self.stock = Some(stock);
        begins
    }

    fn hum_on(&mut self, dt: f32) {
        let inside = self.heard.inside;
        // While something loud goes on they give way.
        let under = 1. / (1. + 1.2 * self.over);
        for (k, h) in self.hums.iter_mut().enumerate() {
            let (mut gain, mut at, mut pitch, mut dull) = (0., h.at, 1., false);
            if k < KINDS {
                let n = self.heard.noises[k];
                let l = n.large.max(0.01);
                pitch = match k {
                    _ if k == Kind::Fire as usize => clip((0.5 / l).powf(0.15), 0.72, 1.2),
                    _ if k == Kind::Brook as usize => clip((0.12 / l).powf(0.12), 0.75, 1.2),
                    _ if k == Kind::Fall as usize => clip((1. / l).powf(0.16), 0.6, 1.2),
                    _ if k == Kind::Wind as usize => 0.72 + l / 24.,
                    _ if k == Kind::Rush as usize => clip((0.8 / l).powf(0.3), 0.45, 1.8),
                    _ if k == Kind::Roll as usize => clip((0.7 / l).powf(0.35), 0.5, 1.6),
                    _ if k >= Kind::Heavy as usize => clip((8. / l).powf(0.25), 0.5, 1.7),
                    _ => 1.,
                };
                let open = [Kind::Rain, Kind::Wind, Kind::Leaves].iter().any(|&o| o as usize == k);
                gain = n.loud * if open { 1. - 0.45 * inside } else { 1. };
                at = Vector3::new(n.at[0], n.at[1], n.at[2]);
                dull = if open { inside > 0.5 } else { self.dulled[k] };
            }
            let a = &mut self.after[k];
            let more = a.0 / (1. + 0.9 * a.0);
            a.0 *= (-dt / match k { STEAM => 0.7, RUMBLE => 0.75, CLATTER => 0.55, _ => 0.25 }).exp();
            if more > gain { (gain, at, pitch, dull) = (more, a.1, 1., false); }
            gain *= BED[k] * if k == RUMBLE { 1. } else { under };
            // It comes up at once and dies down slowly.
            let quick = if gain > h.gain { 9. } else { 3.2 };
            h.gain += (gain - h.gain) * (1. - (-dt * quick).exp());
            h.pitch += (pitch - h.pitch) * if h.pitch == 0. { 1. } else { 1. - (-dt * 3.).exp() };
            h.at = if h.gain < 0.02 { at } else { h.at.lerp(at, 1. - (-dt * 5.).exp()) };
            h.dull = dull;
        }
    }
}

const CALLS: [(&str, Call); 13] = [
    ("hit", Call::Hit), ("snap", Call::Snap), ("shatter", Call::Shatter), ("splash", Call::Splash), ("whoof", Call::Whoof), ("hiss", Call::Hiss),
    ("freeze", Call::Freeze), ("thunder", Call::Thunder), ("blast", Call::Blast), ("zap", Call::Zap), ("blade", Call::Blade), ("shove", Call::Shove), ("field", Call::Field),
];

#[godot_api(secondary)]
impl World {
    /// The ear is there, and so many seconds of the world went by since it was last asked. What begins to sound now, the
    /// loudest first: `stream`, `gain` (1 as loud as anything gets), `pitch`, `at`, `dull` (behind a wall), `what`, `stuff`.
    #[func]
    fn hear(&mut self, ear: Vector3, seconds: f32) -> Array<VarDictionary> {
        let mut out = Array::new();
        if self.ears.stock.is_none() {
            self.sim();
            let sim = self.sim.take().unwrap();
            self.ears.open(&sim);
            self.sim = Some(sim);
        }
        self.ears.at = ear;
        for s in self.ears.go_on(clip(seconds, 0., 0.5)) {
            let now = self.ears.now;
            let t = self.ears.timbres[s.make.stuff as usize];
            let Some(wav) = self.ears.stock.as_mut().and_then(|k| k.ready(s.make, &t, now)) else { continue };
            let mut d = VarDictionary::new();
            d.set("stream", &wav);
            d.set("gain", s.gain);
            d.set("pitch", s.pitch);
            d.set("at", s.at);
            d.set("dull", s.dull);
            d.set("what", CALLS.iter().find(|c| c.1 == s.make.call).map_or("", |c| c.0));
            d.set("stuff", i64::from(s.make.stuff));
            out.push(&d);
        }
        out
    }

    /// The noises that go on, six numbers each: how loud, what pitch, where, and 1 if a wall lies between.
    #[func]
    fn hums(&self) -> PackedFloat32Array {
        self.ears.hums.iter().flat_map(|h| [h.gain, h.pitch, h.at.x, h.at.y, h.at.z, f32::from(u8::from(h.dull))]).collect::<Vec<_>>().as_slice().into()
    }

    /// The stream of one of them, once it is made.
    #[func]
    fn hum_stream(&self, number: i64) -> Option<Gd<AudioStreamWav>> {
        self.ears.stock.as_ref()?.hums.get(number as usize)?.clone()
    }

    /// How far the ear is shut in between walls, 0..1; and 1 if it is under water.
    #[func]
    fn ear_room(&self) -> Vector2 {
        Vector2::new(self.ears.heard.inside, f32::from(u8::from(self.ears.heard.under)))
    }

    /// Something is to be heard there that the world makes no event of. `size`: metres of a blade, 0..1 of a push, a field.
    #[func]
    fn sound_out(&mut self, call: StringName, at: Vector3, size: f32) {
        match CALLS.iter().find(|c| c.0 == call.to_string()) {
            Some(c) => self.ears.call(c.1, size, at),
            None => godot_error!("World.sound_out: no sound named {call}"),
        }
    }

    /// The samples of a sound, to look at: 16 bits, `RATE` a second. `call`: one of them, or a number of those that go on.
    #[func]
    fn sound_of(&mut self, call: StringName, stuff: StringName, size: f32, soft: f32, take: u32) -> PackedByteArray {
        let name = call.to_string();
        let x = if let Ok(k) = name.parse::<usize>() { voice::hum(k.min(HUMS - 1)) } else {
            let rows = &self.sim().table;
            let t = Timbre::of(rows.all().iter().find(|s| s.name == stuff.to_string()).unwrap_or(rows.get(NONE)));
            let Some(c) = CALLS.iter().find(|c| c.0 == name) else { return PackedByteArray::new() };
            voice::sound(c.1, &t, size, soft, take)
        };
        x.iter().flat_map(|v| v.to_le_bytes()).collect::<Vec<u8>>().as_slice().into()
    }
}

impl World {
    /// Look at what goes on making a noise, now that the world is at rest between two steps.
    pub(crate) fn listen(&mut self) {
        let Some(sim) = &self.sim else { return };
        self.ears.listen(sim);
    }
}
