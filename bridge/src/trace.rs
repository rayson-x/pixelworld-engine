//! What a session of play leaves behind, so that nobody has to describe it afterwards: every call that changed the
//! world and after which step of motion, what each step cost and where that went, what the rules say of what they did,
//! what each picture cost and where the eye was. The same calls after the same steps make the same world again:
//! `hand/again.gd` does that, `hand/trace.py` tells what was slow and what was being done.
//!
//! A line each: its kind, milliseconds since the beginning, steps of motion done, and then
//!   t  words: the machine, a mark, an error, the end
//!   c  a call: its name, its arguments as Godot packs them, the same to read
//!   s  a frame of physics, in the order of `World::trace_step`
//!   f  a picture, in the order of `trace.gd`
//!   d  what a rule says: its part of the work, its words
//!   x  what each piece of work in the frame took: part.name times microseconds how-many, and the next
use godot::classes::Marshalls;
use godot::prelude::*;
use std::collections::VecDeque;
use std::fmt::Arguments;
use std::fs::File;
use std::io::{BufWriter, Write};
use std::time::{Duration, Instant};
use world::trace::Level;

/// A picture that took this many milliseconds was seen to stop: three that should have come did not.
pub const SLOW: f32 = 50.;
/// At the level `slow`, the seconds before and after such a picture that are kept whole.
const BEFORE: f64 = 4.;
const AFTER: f64 = 1.;

pub struct Trace {
    out: BufWriter<File>,
    began: Instant,
    flushed: Instant,
    pub level: Level,
    /// The last few seconds, while they are not worth keeping.
    held: VecDeque<(f64, String)>,
    keep_until: f64,
    /// The numbers of the last step, for the screen.
    pub now: Vec<f32>,
}

impl Trace {
    pub fn open(path: &str, level: Level) -> std::io::Result<Self> {
        if let Some(dir) = std::path::Path::new(path).parent() { std::fs::create_dir_all(dir)?; }
        let now = Instant::now();
        let out = BufWriter::with_capacity(1 << 16, File::create(path)?);
        Ok(Self { out, began: now, flushed: now, level, held: VecDeque::new(), keep_until: 0., now: Vec::new() })
    }

    pub fn line(&mut self, kind: char, step: u64, rest: Arguments) {
        let at = self.began.elapsed().as_secs_f64();
        // A disk that is full must not stop the game.
        if self.level == Level::Slow && at > self.keep_until && kind != 't' && kind != 'c' {
            while self.held.front().is_some_and(|(t, _)| at - t > BEFORE) { self.held.pop_front(); }
            self.held.push_back((at, format!("{kind} {:.1} {step} {rest}", at * 1000.)));
            return;
        }
        let _ = writeln!(self.out, "{kind} {:.1} {step} {rest}", at * 1000.);
        if kind == 't' || self.flushed.elapsed() > Duration::from_secs(1) {
            let _ = self.out.flush();
            self.flushed = Instant::now();
        }
    }

    /// Something was slow: what led there is worth keeping after all.
    pub fn slow(&mut self) {
        for (_, line) in self.held.drain(..) { let _ = writeln!(self.out, "{line}"); }
        self.keep_until = self.began.elapsed().as_secs_f64() + AFTER;
    }

    pub fn call(&mut self, step: u64, name: &str, args: &VarArray) {
        let packed = Marshalls::singleton().variant_to_base64(&args.to_variant());
        let plain: String = args.to_string().replace('\n', " ").chars().take(400).collect();
        self.line('c', step, format_args!("{name} {} {plain}", packed.to_string().replace('\n', "")));
    }

    /// What the rules said and what their work took, since the last frame.
    pub fn rules(&mut self, step: u64) {
        let (said, done) = world::trace::heard();
        for (part, words) in said { self.line('d', step, format_args!("{} {}", world::trace::Part::NAMES[part as usize], words.replace('\n', " "))); }
        if done.is_empty() { return; }
        let mut line = String::new();
        for d in done {
            use std::fmt::Write;
            let _ = write!(line, "{}.{} {} {:.0} {} ", world::trace::Part::NAMES[d.part as usize], d.name, d.times, d.seconds * 1e6, d.many);
        }
        self.line('x', step, format_args!("{line}"));
    }
}

/// How many programs want this computer, on average over the last minute. What else runs here slows the game too.
pub fn load() -> f64 {
    #[cfg(target_os = "macos")]
    {
        extern "C" { fn getloadavg(out: *mut f64, n: i32) -> i32; }
        let mut one = 0f64;
        // SAFETY: room for the one number asked for.
        if unsafe { getloadavg(&mut one, 1) } == 1 { return one; }
    }
    0.
}
