//! Sounds, made up from what a stuff is: how stiff and how heavy, how quickly it rings out, whether it splinters or
//! crumbles, and how large the piece is. Nothing is recorded and nothing goes by the name of a stuff.
use std::f32::consts::TAU;
use world::stuff::Stuff;

pub(crate) const RATE: usize = 32000;
const R: f32 = RATE as f32;

/// One thing that is heard at one moment.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub(crate) enum Call {
    /// It strikes something, it cracks, it goes to pieces.
    Hit,
    Snap,
    Shatter,
    Splash,
    /// It catches fire, is put out or boils, freezes.
    Whoof,
    Hiss,
    Freeze,
    Thunder,
    Blast,
    Zap,
    /// A hand's own: a blade goes through the air, a push, a field opens.
    Blade,
    Shove,
    Field,
}

/// What a stuff sounds like, read off its row.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Timbre {
    /// Metres a second sound runs in it, on the whole.
    pub quick: f32,
    /// The share of a swing it loses for each radian of it: next to nothing in metal and glass, nearly all in soil.
    pub loss: f32,
    /// 1: tough, so what is built of it is long and thin, and has a low voice for its weight. 0: it comes in blocks.
    pub long: f32,
    /// How much of it is a rustle and a crunch and not a note.
    pub grain: f32,
    /// It comes apart fibre by fibre.
    pub fibres: f32,
    pub dense: f32,
    pub strong: f32,
}

fn smooth(a: f32, b: f32, x: f32) -> f32 {
    let t = ((x - a) / (b - a)).clamp(0., 1.);
    t * t * (3. - 2. * t)
}

impl Timbre {
    pub fn of(s: &Stuff) -> Timbre {
        let strong = s.strong.max(0.3);
        let limp = 100. * s.hangs / strong;
        let quick = 5000. / (1. + 60. / strong + 3. * limp).sqrt() / (1. + 12. * s.seep * s.seep);
        let loss = 0.0015 + 0.2 / strong + 0.35 * s.seep + 0.2 * s.soak.min(1.) + 0.1 * limp * limp;
        let long = smooth(0.35, 0.9, s.hangs) / (1. + limp);
        Timbre { quick, loss: loss.min(1.5), long, grain: smooth(0.01, 0.35, loss), fibres: long * smooth(0.02, 0.08, loss), dense: s.density.max(1.), strong }
    }

    /// Metres of a cube that weighs so much.
    fn side(&self, kg: f32) -> f32 { (kg / self.dense).max(1e-6).cbrt() }

    /// Hertz up to which a blow between two such things excites them: the harder and the smaller the higher.
    fn bright(&self, side: f32, soft: f32) -> f32 {
        (9000. * (self.quick / 4500.).powf(1.2) * (0.1 / side.max(0.005)).powf(0.75) * (1. - 0.82 * soft)).clamp(90., 12000.)
    }
}

pub(crate) struct Dice(pub u32);

impl Dice {
    fn next(&mut self) -> f32 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 17;
        self.0 ^= self.0 << 5;
        (self.0 >> 8) as f32 / (1u32 << 24) as f32
    }
    fn within(&mut self, a: f32, b: f32) -> f32 { a + (b - a) * self.next() }
    fn noise(&mut self) -> f32 { 2. * self.next() - 1. }
}

/// So many seconds of sound, begun with silence. What runs over the end of one that goes round comes in again in front.
struct Tape {
    x: Vec<f32>,
    round: bool,
}

/// Lets through what lies about a pitch, below it and above it (a state variable filter).
#[derive(Default)]
struct Sieve { low: f32, band: f32 }

impl Sieve {
    fn run(&mut self, x: f32, hz: f32, sharp: f32) -> [f32; 3] {
        let g = (std::f32::consts::PI * (hz / R).min(0.45)).tan();
        let k = 1. / sharp;
        let high = (x - (k + g) * self.band - self.low) / (1. + g * (g + k));
        let band = g * high + self.band;
        let low = g * band + self.low;
        self.band = g * high + band;
        self.low = g * band + low;
        [low, band, high]
    }
}

impl Tape {
    fn new(seconds: f32, round: bool) -> Tape { Tape { x: vec![0.; (seconds * R) as usize], round } }

    fn put(&mut self, i: usize, v: f32) {
        let n = self.x.len();
        if i < n { self.x[i] += v; } else if self.round { self.x[i % n] += v; }
    }

    /// A note that dies away. `t60`: seconds to a thousandth of it.
    fn ring(&mut self, at: f32, hz: f32, loud: f32, t60: f32, phase: f32) {
        if hz >= 0.45 * R || loud.abs() < 1e-5 { return; }
        let start = (at * R) as usize;
        let n = ((1.15 * t60 * R) as usize).min(if self.round { self.x.len() } else { self.x.len().saturating_sub(start) });
        let (w, r) = (TAU * hz / R, (-6.91 / (t60 * R)).exp());
        let (c, s) = (w.cos() * r, w.sin() * r);
        let (mut a, mut b) = (phase.cos() * loud, phase.sin() * loud);
        for i in 0..n {
            self.put(start + i, b * ((i as f32 + 1.) / 12.).min(1.));
            (a, b) = (a * c - b * s, a * s + b * c);
        }
    }

    /// A note that slides from one pitch to another as it dies away.
    fn slide(&mut self, at: f32, from: f32, to: f32, loud: f32, t60: f32) {
        let (start, n) = ((at * R) as usize, (1.1 * t60 * R) as usize);
        let mut phase = 0.;
        for i in 0..n {
            let t = i as f32 / n as f32;
            phase += TAU * (from * (to / from).powf(t)) / R;
            self.put(start + i, phase.sin() * loud * (-6.91 * t * 1.1).exp() * ((i as f32 + 1.) / 24.).min(1.));
        }
    }

    /// Noise through a sieve whose pitch, and whose loudness, go by how far it has come, 0..1. `part`: 0 what lies below the
    /// pitch, 1 about it, 2 above it.
    fn blow(&mut self, at: f32, seconds: f32, part: usize, sharp: f32, dice: &mut Dice, hz: impl Fn(f32) -> f32, loud: impl Fn(f32) -> f32) {
        let (start, n) = ((at * R) as usize, (seconds * R) as usize);
        let (mut one, mut two) = (Sieve::default(), Sieve::default());
        for i in 0..n {
            let t = i as f32 / n as f32;
            let f = hz(t);
            let x = one.run(dice.noise(), f, sharp)[part];
            let x = if part == 1 { x } else { two.run(x, f, 0.7)[part] };
            self.put(start + i, x * loud(t));
        }
    }

    /// Noise all the way round. Over a stretch at the seam the end of it goes over into its beginning.
    fn steady(&mut self, d: &mut Dice, part: usize, sharp: f32, hz: &dyn Fn(f32) -> f32, loud: &dyn Fn(f32) -> f32) {
        let long = self.x.len() as f32;
        let over = RATE / 2;
        let n = self.x.len() + over;
        let (mut one, mut two) = (Sieve::default(), Sieve::default());
        for i in 0..n {
            let s = (i as f32 / long) % 1.;
            let f = hz(s);
            let x = one.run(d.noise(), f, sharp)[part];
            let x = if part == 1 { x } else { two.run(x, f, 0.7)[part] };
            let side = if i < over { (i as f32 / over as f32).sqrt() } else if i >= n - over { ((n - i) as f32 / over as f32).sqrt() } else { 1. };
            self.put(i, x * loud(s) * side);
        }
    }

    /// As loud as told in its loudest hundredth of a second, never past the end of the scale; what comes after it is silent
    /// is left off.
    fn done(mut self, level: f32) -> Vec<i16> {
        let step = RATE / 100;
        let mean = self.x.iter().sum::<f32>() / self.x.len().max(1) as f32;
        self.x.iter_mut().for_each(|x| *x -= mean);
        let power = |s: &[f32]| (s.iter().map(|x| x * x).sum::<f32>() / s.len() as f32).sqrt();
        let most = if self.round { power(&self.x) } else { self.x.chunks(step).map(power).fold(0f32, f32::max) }.max(1e-6);
        let by = level / most;
        if !self.round {
            let last = self.x.iter().rposition(|x| (x * by).abs() > 0.0012).unwrap_or(0);
            self.x.truncate(last + 1);
            let n = self.x.len();
            let fade = (n / 4).min(RATE / 50);
            for i in 0..fade { self.x[n - 1 - i] *= i as f32 / fade as f32; }
        }
        // Peaks are rounded off, not cut.
        self.x.iter().map(|x| { let y = x * by; (y / (1. + (y.abs() * 1.02).powi(4)).powf(0.25) * 32000.) as i16 }).collect()
    }
}

/// One blow on a piece of so many kilograms: its own notes as far as the blow is hard enough to wake them, a crunch, and the
/// thump of what it lands on.
#[allow(clippy::too_many_arguments)]
fn strike(tape: &mut Tape, t: &Timbre, at: f32, kg: f32, loud: f32, soft: f32, few: bool, dice: &mut Dice) {
    let side = t.side(kg);
    let bright = t.bright(side, soft);
    // Along a beam the first note is far lower than in a block, and the next ones lie further apart. What is small is
    // flat, and its voice is not as high as its weight would have it.
    let (block, beam) = (t.quick * (0.1 / side).powf(if side > 0.1 { 1. } else { 0.45 }), 0.0165 * t.quick / side.max(0.02));
    let first = block * (beam / block).powf(t.long);
    let many = if few { 4 } else { 9 };
    for k in 0..many {
        let n = k as f32;
        let apart = (1. + 0.43 * n) * (1. - t.long) + (0.36 * (n + 1.5) * (n + 1.5) + 0.19) * t.long;
        let hz = first * apart * dice.within(0.96, 1.05);
        if hz > 14000. { break; }
        let loss = t.loss * (1. + hz / 7000.) + 0.0006;
        let t60 = (2.2 / (hz * loss)).clamp(0.006, 5.);
        let woken = 1. / (1. + (hz / bright).powi(2));
        tape.ring(at, hz, loud * woken * dice.within(0.55, 1.) / (1. + 0.35 * n), t60, dice.within(0., TAU));
        // Two notes close together beat: that is what makes metal hum.
        if !few && t.loss < 0.01 { tape.ring(at, hz * dice.within(1.002, 1.008), loud * woken * 0.5 / (1. + 0.35 * n), t60 * 0.9, 0.); }
    }
    let crunch = 0.012 + 0.05 * side.min(1.);
    tape.blow(at, crunch * 2.5, 0, 0.7, dice, |s| bright * (1.6 - 1.2 * s), |s| loud * (0.25 + 1.6 * t.grain) * (-5. * s).exp());
    if !few {
        let thump = smooth(0.4, 2.8, kg.max(0.1).log10());
        if thump > 0. {
            let hz = 125. * (kg / 20.).powf(-0.16);
            tape.slide(at, 1.5 * hz, 0.8 * hz, loud * thump * 2.1, 0.12 + 0.13 * thump);
            tape.blow(at, 0.1 + 0.16 * thump, 0, 0.7, dice, |s| 420. - 280. * s, |s| loud * thump * 1.3 * (1. - s) * (1. - s));
        }
    }
}

fn hit(t: &Timbre, kg: f32, soft: f32, dice: &mut Dice) -> Tape {
    let side = t.side(kg);
    let mut tape = Tape::new((0.35 + 2.4 * smooth(0.012, 0.002, t.loss) + 0.5 * side).min(3.6), false);
    strike(&mut tape, t, 0.002, kg, 1., soft, false, dice);
    // What is hard does not lie still at once.
    let mut at = 0.;
    for k in 0..(3. * (1. - soft) * dice.next()) as usize + usize::from(soft < 0.5) {
        at += dice.within(0.05, 0.13) * (1. + side);
        strike(&mut tape, t, at, kg * 0.6, 0.34 / (1. + k as f32), soft, true, dice);
    }
    tape
}

/// A crack through a section so many metres wide.
fn snap(t: &Timbre, wide: f32, dice: &mut Dice) -> Tape {
    let kg = t.dense * wide * wide * wide * (1. + 7. * t.long);
    let long = 0.05 + 0.32 * wide.sqrt() * (0.35 + 0.65 * t.fibres);
    let mut tape = Tape::new(long + 0.35 + 1.4 * smooth(0.012, 0.002, t.loss), false);
    let many = 1 + (t.fibres * (9. + 16. * wide.min(1.))) as usize;
    let main = if many > 1 { 0.55 * long } else { 0.002 };
    let edge = (7000. * (t.quick / 4500.)).clamp(500., 11000.);
    for k in 0..many {
        let (at, loud) = if k == 0 { (main, 1.) } else { (long * dice.next().powf(0.8), dice.within(0.08, 0.5)) };
        tape.blow(at, 0.004 + 0.012 * wide.min(1.), 0, 0.8, dice, |_| edge, |s| 2.6 * loud * (1. - s) * (1. - s));
        strike(&mut tape, t, at, kg * dice.within(0.25, 1.), 0.8 * loud, 0., k > 0, dice);
    }
    // Crumbs come after it.
    if t.fibres < 0.5 && t.loss > 0.004 {
        for _ in 0..(6. + 14. * wide.min(1.)) as usize {
            strike(&mut tape, t, main + 0.02 + 0.28 * dice.next(), kg * dice.within(0.0004, 0.006), dice.within(0.03, 0.12), 0.2, true, dice);
        }
    }
    tape
}

/// It goes to pieces, which knock against each other as they come to lie.
fn shatter(t: &Timbre, kg: f32, dice: &mut Dice) -> Tape {
    let long = (0.18 + 0.30 * kg.max(0.05).powf(0.27)).min(2.4);
    let mut tape = Tape::new(long * 1.5 + 0.3, false);
    strike(&mut tape, t, 0.002, kg * 0.7, 0.8, 0.25 * t.grain, false, dice);
    let edge = (8000. * (t.quick / 4500.)).clamp(400., 11000.);
    tape.blow(0.002, 0.03 + 0.05 * long, 0, 0.8, dice, |s| edge * (1. - 0.6 * s), |s| 1.6 * (1. - s) * (1. - s));
    // What is loose pours.
    if t.grain > 0.3 {
        tape.blow(0.01, long * 1.3, 1, 0.8, dice, |s| edge * (0.55 - 0.3 * s), |s| 1.1 * t.grain * smooth(0., 0.05, s) * (-4.2 * s).exp());
    }
    let many = (11. * kg.max(0.05).powf(0.33) * (1.3 - t.grain)).clamp(7., 80.) as usize;
    for _ in 0..many {
        let at = 0.015 - long * 0.42 * (1. - 0.985 * dice.next()).ln();
        let piece = kg * 0.25 * dice.next().powf(3.2) / (many as f32).powf(0.4) + 0.002;
        let loud = 2.3 * (piece / (kg * 0.05 + 0.02)).powf(0.3).min(1.2) * (-1.3 * at / long).exp();
        strike(&mut tape, t, at, piece, loud * dice.within(0.25, 0.9), 0.1, true, dice);
    }
    tape
}

/// Buckets of water that come down: the sheet that tears, the air it takes under, which comes up again.
fn splash(buckets: f32, dice: &mut Dice) -> Tape {
    let long = (0.16 + 0.24 * buckets.max(0.01).powf(0.3)).min(1.9);
    let mut tape = Tape::new(long * 1.4 + 0.25, false);
    let deep = buckets.max(0.004).powf(-0.17);
    tape.blow(0., long, 1, 0.6, dice, |s| 2600. * deep.min(1.7) * (1. - 0.55 * s), |s| smooth(0., 0.04, s) * (-4.5 * s).exp());
    tape.blow(0., long * 0.8, 2, 0.6, dice, |_| 4800., |s| 0.35 * smooth(0., 0.06, s) * (-5. * s).exp());
    if buckets > 0.6 {
        let much = smooth(0., 1.8, buckets.log10());
        tape.slide(0.01, 190. * deep, 75. * deep, 1.2 * much, 0.16 + 0.12 * long);
        tape.blow(0.01, 0.3 * long, 0, 0.7, dice, |_| 260., |s| 1.6 * much * (1. - s));
    }
    for _ in 0..(5. + 16. * buckets.powf(0.3)).min(46.) as usize {
        let hz = 1500. * deep * dice.within(0.45, 1.6);
        tape.slide(0.02 + long * dice.next().powf(1.4), hz, hz * dice.within(1.15, 1.8), dice.within(0.08, 0.32), dice.within(0.02, 0.07));
    }
    tape
}

fn whoof(kg: f32, dice: &mut Dice) -> Tape {
    let much = smooth(-1., 2., kg.max(0.01).log10());
    let long = 0.28 + 0.6 * much;
    let mut tape = Tape::new(long + 0.3, false);
    tape.blow(0., long, 0, 0.7, dice, |s| (700. + 500. * much) * (1. - 0.75 * s), |s| (s / 0.25).min(1.) * (1. - s).powi(2) * 2.);
    crackle(&mut tape, long, (10. + 24. * much) as usize, 0.5, dice);
    tape
}

/// Sap and air burst out of what burns.
fn crackle(tape: &mut Tape, long: f32, many: usize, loud: f32, dice: &mut Dice) {
    for _ in 0..many {
        let (at, hz) = (long * dice.next(), dice.within(1100., 5200.));
        let loud = loud * dice.next().powi(3);
        tape.ring(at, hz, loud, dice.within(0.004, 0.014), 1.5);
        tape.blow(at, dice.within(0.0015, 0.005), 0, 0.7, dice, |_| 7000., |s| 2.2 * loud * (1. - s));
    }
}

fn hiss(kg: f32, dice: &mut Dice) -> Tape {
    let long = 0.5 + 0.9 * smooth(-1.5, 1.5, kg.max(0.001).log10());
    let mut tape = Tape::new(long + 0.05, false);
    tape.blow(0., long, 1, 0.5, dice, |s| 5200. - 2400. * s, |s| (s / 0.05).min(1.) * (1. - s).powf(1.6));
    tape.blow(0., long, 2, 0.7, dice, |_| 6200., |s| 0.4 * (s / 0.03).min(1.) * (1. - s).powi(2));
    for _ in 0..(8. + 20. * long) as usize {
        let at = long * dice.next();
        tape.slide(at, dice.within(700., 1700.), dice.within(900., 2600.), 0.12 * dice.next(), 0.02);
    }
    tape
}

fn freeze(t: &Timbre, dice: &mut Dice) -> Tape {
    let mut tape = Tape::new(1.1, false);
    for _ in 0..16 {
        strike(&mut tape, t, 0.75 * dice.next(), 10f32.powf(dice.within(-3.4, -1.4)), dice.within(0.1, 0.9), 0., true, dice);
    }
    tape
}

/// The channel is kilometres long, so its ends arrive one after another. `far`, 0..1: of a flash far off only the roll is
/// left.
fn thunder(far: f32, dice: &mut Dice) -> Tape {
    let long = 4.2 + 1.6 * far;
    let mut tape = Tape::new(long, false);
    let near = 1. - far;
    if near > 0.05 {
        for k in 0..7 {
            let at = 0.004 + 0.02 * k as f32 * dice.within(0.5, 1.5);
            tape.blow(at, 0.012 + 0.05 * dice.next(), 0, 0.7, dice, |s| 9000. * (1. - 0.8 * s), |s| 3.2 * near * (1. - s).powi(3) / (1. + 0.4 * k as f32));
        }
        tape.slide(0.01, 120., 38., 3. * near, 0.7);
    }
    // The roll swells and sinks as each stretch of it comes in.
    let swells: Vec<(f32, f32, f32)> = (0..13).map(|k| (0.05 + long * 0.8 * (k as f32 / 13.).powf(1.25) * dice.within(0.8, 1.2), dice.within(0.12, 0.5), dice.within(0.35, 1.) * (-0.24 * k as f32).exp())).collect();
    let much = |s: f32| { let at = s * long; swells.iter().map(|w| w.2 * (-((at - w.0) / w.1).powi(2)).exp()).sum::<f32>() * (1. - s) };
    tape.blow(0., long, 0, 0.8, dice, |s| (900. - 650. * far) * (-2.6 * s).exp() + 75., |s| 5. * much(s));
    tape.blow(0., long, 0, 1.1, dice, |_| 62., |s| 9. * much(s));
    tape
}

/// Megajoules let loose at once.
fn blast(mj: f32, dice: &mut Dice) -> Tape {
    let big = smooth(-1.6, 1.8, mj.max(0.001).log10());
    let long = 0.7 + 2.1 * big;
    let mut tape = Tape::new(long, false);
    let hz = 96. - 58. * big;
    tape.blow(0., 0.014, 0, 0.7, dice, |_| 9000., |s| 3. * (1. - s));
    tape.slide(0.003, 2.2 * hz, 0.7 * hz, 3.2, 0.45 + 0.75 * big);
    tape.blow(0.002, long * 0.9, 0, 0.8, dice, |s| 5200. * (-6. * s).exp() + 130., |s| 3.4 * (s / 0.008).min(1.) * (-5.2 * s).exp());
    tape.blow(0.04, long * 0.95, 0, 0.9, dice, |_| 110., |s| 5. * big * smooth(0., 0.08, s) * (1. - s).powi(2));
    tape
}

fn zap(dice: &mut Dice) -> Tape {
    let mut tape = Tape::new(0.42, false);
    let mut at = 0.;
    while at < 0.3 {
        let loud = dice.within(0.3, 1.) * (1. - at / 0.34);
        tape.blow(at, 0.004 + 0.007 * dice.next(), 2, 0.9, dice, |_| 1500., |s| 2.6 * loud * (1. - s).powi(2));
        tape.ring(at, dice.within(2200., 6200.), 0.35 * loud, 0.012, 0.);
        at += dice.within(0.003, 0.024);
    }
    tape.slide(0., 140., 70., 0.8, 0.14);
    tape
}

/// `reach`: metres of the stroke.
fn blade(reach: f32, dice: &mut Dice) -> Tape {
    let big = smooth(0.2, 1.4, reach.max(0.1).log10());
    let long = 0.24 + 0.2 * big;
    let mut tape = Tape::new(long + 0.75, false);
    let top = 6200. - 2600. * big;
    tape.blow(0., long, 1, 1.6, dice, |s| top * (0.22 + 0.78 * (std::f32::consts::PI * s.powf(0.7)).sin()), |s| 2.4 * (std::f32::consts::PI * s).sin().powi(2));
    for k in [1f32, 1.51, 2.24, 2.98] {
        tape.ring(long * 0.42, (2300. - 700. * big) * k * dice.within(0.99, 1.01), 0.13 / k, 0.7, 0.);
    }
    if big > 0.2 { tape.slide(long * 0.4, 130., 48., 0.9 * big, 0.3); }
    tape
}

fn shove(big: f32, dice: &mut Dice) -> Tape {
    let mut tape = Tape::new(0.65, false);
    tape.slide(0.004, 120. - 50. * big, 42. - 10. * big, 2., 0.3 + 0.2 * big);
    tape.blow(0., 0.5, 0, 0.8, dice, |s| 1500. * (-3.5 * s).exp() + 160., |s| 1.7 * (s / 0.06).min(1.) * (1. - s).powi(3));
    tape
}

/// A field opens: it swells up into the hum that goes on (`hum`).
fn field(big: f32, dice: &mut Dice) -> Tape {
    let mut tape = Tape::new(0.95, false);
    let hz = 92. - 40. * big;
    for k in [1f32, 1.5, 2.01] {
        let n = (0.8 * R) as usize;
        let mut phase = 0.;
        for i in 0..n {
            let s = i as f32 / n as f32;
            phase += TAU * hz * k * (0.5 + 0.7 * s) / R;
            tape.put(i, phase.sin() / k * s * s * (1. - s).powf(0.5) * 2.2);
        }
    }
    tape.blow(0., 0.85, 1, 1.1, dice, |s| 250. + 1500. * s * s, |s| 0.8 * s * s * (1. - s).powf(0.6) * 2.);
    tape
}

/// `size`: kilograms, metres or whatever the call goes by. `soft`: how far what it lands on gives way, 0..1.
pub(crate) fn sound(call: Call, t: &Timbre, size: f32, soft: f32, seed: u32) -> Vec<i16> {
    let mut dice = Dice(seed.wrapping_mul(2654435761) | 1);
    for _ in 0..4 { dice.next(); }
    let d = &mut dice;
    match call {
        Call::Hit => hit(t, size, soft, d).done(0.42),
        Call::Snap => snap(t, size, d).done(0.42),
        Call::Shatter => shatter(t, size, d).done(0.40),
        Call::Splash => splash(size, d).done(0.34),
        Call::Whoof => whoof(size, d).done(0.30),
        Call::Hiss => hiss(size, d).done(0.24),
        Call::Freeze => freeze(t, d).done(0.30),
        Call::Thunder => thunder(size, d).done(0.5),
        Call::Blast => blast(size, d).done(0.52),
        Call::Zap => zap(d).done(0.36),
        Call::Blade => blade(size, d).done(0.34),
        Call::Shove => shove(size, d).done(0.45),
        Call::Field => field(size, d).done(0.36),
    }
}

/// A noise that goes on, by its number in `world::heard::Kind`, or past those: steam that hisses, and what rumbles and
/// clatters while much comes down. It goes round without a seam.
pub(crate) fn hum(kind: usize) -> Vec<i16> {
    let mut dice = Dice(7919 * (kind as u32 + 3) | 1);
    let d = &mut dice;
    let long = [5.2, 4.6, 4.2, 4.4, 6.4, 5.4, 3.2, 4.2, 3.6, 4.0, 3.2, 3.2, 3.6, 3.2, 3.4, 5.2, 4.6][kind];
    let mut tape = Tape::new(long, true);
    // Slow swells that come back to where they were when it goes round.
    let (a, b, c) = (d.within(0., TAU), d.within(0., TAU), d.within(0., TAU));
    let sway = move |s: f32, n: f32| 0.5 + 0.25 * (TAU * s * n + a).sin() + 0.16 * (TAU * s * (n + 2.) + b).sin() + 0.09 * (TAU * s * (2. * n + 3.) + c).sin();
    let level = match kind {
        // Fire: it roars low, breathes, and spits.
        0 => {
            tape.steady(d, 0, 0.8, &|s| 210. + 260. * sway(s, 5.), &|s| 1.5 * sway(s, 7.));
            tape.steady(d, 1, 0.6, &|_| 900., &|s| 0.32 * sway(s, 11.));
            crackle(&mut tape, long, 170, 1.5, d);
            0.20
        }
        // Water that runs: bubbles, each a note that rises, over a soft rush.
        1 | 2 => {
            let fall = kind == 2;
            tape.steady(d, 1, 0.5, &|_| if fall { 950. } else { 1700. }, &|s| (if fall { 1.5 } else { 0.35 }) * (0.8 + 0.4 * sway(s, 3.)));
            if fall { tape.steady(d, 0, 0.7, &|_| 260., &|s| 2.2 * (0.7 + 0.6 * sway(s, 4.))); tape.steady(d, 2, 0.7, &|_| 4200., &|_| 0.4); }
            for _ in 0..if fall { 260 } else { 330 } {
                let hz = 10f32.powf(if fall { d.within(2.35, 3.2) } else { d.within(2.6, 3.45) });
                tape.slide(long * d.next(), hz, hz * d.within(1.05, 1.7), d.within(0.05, 0.6) * (600. / hz).powf(0.35), 0.02 + 9. / hz);
            }
            0.20
        }
        // Rain: a sheet of drops, and some of them near.
        3 => {
            tape.steady(d, 1, 0.45, &|_| 4300., &|s| 0.8 * (0.85 + 0.3 * sway(s, 2.)));
            tape.steady(d, 1, 0.5, &|_| 1300., &|_| 0.45);
            for _ in 0..900 {
                let (at, hz) = (long * d.next(), d.within(1800., 7500.));
                tape.ring(at, hz, 0.5 * d.next().powi(3), d.within(0.003, 0.012), 1.5);
            }
            0.17
        }
        4 => {
            tape.steady(d, 1, 1.5, &|s| 190. + 330. * sway(s, 2.), &|s| 1.1 * (0.35 + 0.9 * sway(s, 2.)));
            tape.steady(d, 1, 3.2, &|s| 420. + 520. * sway(s, 3.), &|s| 0.34 * sway(s, 3.).powi(2));
            tape.steady(d, 0, 0.7, &|_| 130., &|s| 1.5 * sway(s, 1.));
            0.19
        }
        5 => {
            tape.steady(d, 1, 0.6, &|s| 3000. + 1500. * sway(s, 4.), &|s| (0.15 + sway(s, 5.)).powi(2));
            tape.steady(d, 2, 0.7, &|_| 6500., &|s| 0.35 * sway(s, 9.).powi(2));
            0.16
        }
        // Something fast goes by.
        6 => {
            tape.steady(d, 1, 0.9, &|s| 330. + 240. * sway(s, 3.), &|s| 0.7 + 0.5 * sway(s, 8.));
            tape.steady(d, 0, 0.7, &|_| 120., &|_| 1.4);
            0.21
        }
        // Something heavy rolls: it comes down on one corner after another.
        7 => {
            tape.steady(d, 0, 0.9, &|_| 105., &|s| 2.4 * (0.3 + sway(s, 6.)));
            let stone = Timbre { quick: 2600., loss: 0.05, long: 0., grain: 0.6, fibres: 0., dense: 2300., strong: 300. };
            let mut at = 0.;
            while at < long {
                strike(&mut tape, &stone, at, 10f32.powf(d.within(-0.5, 1.8)), d.within(0.15, 0.8), 0.5, true, d);
                at += d.within(0.03, 0.17);
            }
            0.22
        }
        // Fields.
        8..=13 => {
            let hz = [41., 220., 58., 66., 330., 50.][kind - 8];
            // A whole number of turns, so that it meets itself.
            let whole = |f: f32| (f * long).round() / long;
            let notes: &[(f32, f32)] = match kind {
                8 => &[(1., 1.), (1.5, 0.5), (2., 0.45), (3., 0.12)],
                9 => &[(1., 0.5), (1.5, 0.42), (2.25, 0.3), (3., 0.22), (4.5, 0.1)],
                10 | 11 => &[(1., 1.), (2., 0.5), (3., 0.3), (4., 0.12)],
                12 => &[(1., 0.4), (2.76, 0.4), (4.07, 0.26), (5.4, 0.2)],
                _ => &[(1., 0.7), (2., 0.7), (4., 0.42), (6., 0.3), (8., 0.18), (12., 0.1)],
            };
            // How often a second it throbs, and how deep: pulled in it quickens towards the end of each, pushed out it starts hard.
            let beat = whole([1.6, 0.6, 2.2, 2.2, 5.0, 6.25][kind - 8]);
            let n = tape.x.len();
            for i in 0..n {
                let at = i as f32 / R;
                let p = (at * beat).fract();
                let much = match kind {
                    10 => 0.25 + 0.75 * p * p * smooth(1., 0.93, p),
                    11 => 0.25 + 0.75 * (1. - p) * (1. - p) * smooth(0., 0.05, p),
                    _ => 0.72 + 0.28 * (TAU * p).sin(),
                };
                let y: f32 = notes.iter().enumerate().map(|(k, (m, l))| {
                    let f = whole(hz * m);
                    l * ((TAU * f * at).sin() + 0.6 * (TAU * whole(f + 0.7 + 0.3 * k as f32) * at).sin())
                }).sum();
                tape.x[i] += y * much;
            }
            tape.steady(d, 1, 1.2, &|s| hz * 5. + 300. * sway(s, 3.), &|s| 0.35 * sway(s, 4.));
            0.19
        }
        // Steam.
        14 => {
            tape.steady(d, 1, 0.5, &|s| 4300. + 900. * sway(s, 4.), &|s| 0.8 + 0.3 * sway(s, 6.));
            tape.steady(d, 2, 0.7, &|_| 6800., &|_| 0.3);
            0.15
        }
        // Much comes down: under it the ground shakes, over it the pieces knock.
        15 => {
            tape.steady(d, 0, 1.0, &|s| 62. + 30. * sway(s, 3.), &|s| 3.2 * (0.25 + sway(s, 5.)));
            tape.steady(d, 0, 0.8, &|_| 230., &|s| 0.9 * sway(s, 8.));
            0.26
        }
        _ => {
            let stone = Timbre { quick: 3900., loss: 0.03, long: 0., grain: 0.35, fibres: 0., dense: 2300., strong: 500. };
            tape.steady(d, 1, 0.6, &|_| 1500., &|s| 0.16 * sway(s, 6.));
            for _ in 0..150 {
                let kg = 10f32.powf(d.within(-2.6, 1.1));
                strike(&mut tape, &stone, long * d.next(), kg, d.within(0.1, 0.6) * (kg + 0.05).powf(0.22), 0.25, true, d);
            }
            0.18
        }
    };
    tape.done(level)
}
