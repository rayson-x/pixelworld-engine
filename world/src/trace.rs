//! What the rules say of their own work, for whoever asks how something came about or what it cost. Nothing in the world
//! depends on it. Each part says as much as it was asked for; unasked, a line is one look at a number and its words are
//! never put together.
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicU8, Ordering::Relaxed};
use std::sync::{Mutex, MutexGuard};
use std::time::Instant;

/// How much is told, each level with all of those before it.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
#[repr(u8)]
pub enum Level {
    Off,
    /// On which computer, what went wrong, how it ended.
    Error,
    /// What was done, and all numbers of the seconds round a slow picture.
    Slow,
    /// The numbers of every step and every picture: enough to play it again and to say what was slow.
    Play,
    /// Why: what gave, by how much it was over, what struck it, what caught fire.
    Debug,
    /// The cost of each piece of work within a step, and how much there was of it.
    All,
}

impl Level {
    pub const NAMES: [&str; 6] = ["off", "error", "slow", "play", "debug", "all"];

    pub fn named(name: &str) -> Option<Self> {
        use Level::*;
        Self::NAMES.iter().position(|n| *n == name).map(|i| [Off, Error, Slow, Play, Debug, All][i])
    }
}

macro_rules! parts {
    ($($part:ident $name:literal),*) => {
        /// Whose work it is.
        #[derive(Clone, Copy, PartialEq, Eq, Debug)]
        #[repr(u8)]
        pub enum Part { $($part),* }

        impl Part {
            pub const NAMES: &[&str] = &[$($name),*];
        }
    };
}
parts!(Moving "moving", Breaking "breaking", Weighing "weighing", Ground "ground", Air "air", Things "things", Charge "charge",
    Terrain "terrain", Spray "spray", Phase "phase", Pictures "pictures");
pub use Part::*;

/// One kind of work, summed up since it was last asked for.
pub struct Sum {
    pub part: Part,
    pub name: &'static str,
    pub times: u32,
    pub seconds: f64,
    pub many: usize,
}

static ASKED: [AtomicU8; Part::NAMES.len()] = [const { AtomicU8::new(0) }; Part::NAMES.len()];
static ALOUD: AtomicBool = AtomicBool::new(false);
static SAID: Mutex<Vec<(Part, String)>> = Mutex::new(Vec::new());
static DONE: Mutex<Vec<Sum>> = Mutex::new(Vec::new());
/// Lines kept for whoever fetches them. Past this many, something says the same over and over.
const LINES: usize = 2000;

fn open<T>(it: &'static Mutex<T>) -> MutexGuard<'static, T> { it.lock().unwrap_or_else(|e| e.into_inner()) }

/// As `play` or `play,breaking:all,ground:off`: one level for all, then others for single parts. Says the first.
pub fn ask(words: &str) -> Result<Level, String> {
    let mut all = Level::Play;
    let mut single = Vec::new();
    for word in words.split(',').map(str::trim).filter(|w| !w.is_empty()) {
        let (part, level) = word.split_once(':').map_or((None, word), |(p, l)| (Some(p), l));
        let level = Level::named(level).ok_or_else(|| format!("no level {level}: there are {}", Level::NAMES.join(" ")))?;
        match part {
            None => all = level,
            Some(p) => single.push((Part::NAMES.iter().position(|n| *n == p).ok_or_else(|| format!("no part {p}: there are {}", Part::NAMES.join(" ")))?, level)),
        }
    }
    ASKED.iter().for_each(|a| a.store(all as u8, Relaxed));
    for (part, level) in single { ASKED[part].store(level as u8, Relaxed); }
    Ok(all)
}

/// For a test without a game round it: `PW_TRACE=debug` says it all on the console as it comes.
pub fn aloud() {
    static ONCE: std::sync::Once = std::sync::Once::new();
    ONCE.call_once(|| {
        let Ok(words) = std::env::var("PW_TRACE") else { return };
        ALOUD.store(true, Relaxed);
        if let Err(why) = ask(&words) { eprintln!("PW_TRACE: {why}"); }
    });
}

pub fn wants(part: Part, level: Level) -> bool { ASKED[part as usize].load(Relaxed) >= level as u8 }

pub fn debug(part: Part) -> bool { wants(part, Level::Debug) }

pub fn say(part: Part, words: String) {
    if ALOUD.load(Relaxed) { eprintln!("{}: {words}", Part::NAMES[part as usize]); return; }
    let mut said = open(&SAID);
    if said.len() < LINES { said.push((part, words)); }
}

/// What was said and done since this was last asked.
pub fn heard() -> (Vec<(Part, String)>, Vec<Sum>) { (std::mem::take(&mut *open(&SAID)), std::mem::take(&mut *open(&DONE))) }

/// Watches a piece of work until it goes out of scope.
pub struct Watch { part: Part, name: &'static str, began: Instant, many: usize }

/// `let _work = trace::work(Weighing, "blocks", blocks.len());`
pub fn work(part: Part, name: &'static str, many: usize) -> Option<Watch> {
    wants(part, Level::All).then(|| Watch { part, name, began: Instant::now(), many })
}

impl Drop for Watch {
    fn drop(&mut self) {
        let seconds = self.began.elapsed().as_secs_f64();
        let mut done = open(&DONE);
        match done.iter_mut().find(|d| std::ptr::eq(d.name, self.name)) {
            Some(d) => { d.times += 1; d.seconds += seconds; d.many += self.many; }
            None => done.push(Sum { part: self.part, name: self.name, times: 1, seconds, many: self.many }),
        }
    }
}

macro_rules! said {
    ($part:ident, $($words:tt)*) => { $crate::trace::say($crate::trace::$part, format!($($words)*)) };
}
pub(crate) use said;

/// Milliseconds this thread has truly worked so far, with what others did meanwhile in its place. What took much longer
/// than that was kept waiting, by helpers or by a computer that had other things to do.
pub fn worked() -> f64 { own() + ELSEWHERE.load(Relaxed) as f64 / 1e3 }

static ELSEWHERE: AtomicU64 = AtomicU64::new(0);

/// The thread that says this has done all it was made for, in the place of another.
pub(crate) fn elsewhere() { ELSEWHERE.fetch_add((own() * 1e3) as u64, Relaxed); }

fn own() -> f64 {
    #[cfg(unix)]
    {
        extern "C" { fn clock_gettime(clock: i32, out: *mut [i64; 2]) -> i32; }
        const THREAD: i32 = if cfg!(target_os = "macos") { 16 } else { 3 };
        let mut now = [0i64; 2];
        // SAFETY: seconds and nanoseconds, as asked for.
        if unsafe { clock_gettime(THREAD, &mut now) } == 0 { return now[0] as f64 * 1e3 + now[1] as f64 / 1e6; }
    }
    0.
}
