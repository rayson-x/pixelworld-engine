//! A ball of space cut through, stroke after stroke, each in a plane of its own. Every one of them is a stroke of
//! `cuts.rs`, so what they part hangs together until the last has had its beat, and then lets go all at once.
use crate::bodies::STEP;
use crate::cuts::{Cut, BEAT};
use crate::World;
use rapier3d::math::Vector as V;

/// Steps of motion one that has let go is still told of.
const TOLD: u64 = 90;

/// One of its strokes: the disc of its plane that lies in the ball.
#[derive(Clone, Copy, Debug)]
pub struct Slice {
    pub at: V,
    pub n: V,
    pub radius: f32,
    /// The step of motion it is made in.
    pub when: u64,
    pub made: bool,
}

#[derive(Clone, Debug)]
pub struct Rift {
    pub id: u32,
    pub at: V,
    pub radius: f32,
    pub slices: Vec<Slice>,
    /// The step in which all of it lets go.
    pub due: u64,
    /// Kilojoules for each stroke, how many steps what it parts hangs together after that, how fast it then goes apart,
    /// and what they have done.
    each: f32,
    beat: u64,
    apart: f32,
    pub done: Cut,
}

impl World {
    /// Cut a ball of space along these planes, one after the other within so many seconds, each with so many kilojoules.
    /// A plane is the way it faces, as long as it lies far from the middle of the ball.
    pub fn rift(&mut self, at: [f32; 3], radius: f32, planes: &[([f32; 3], f32)], seconds: f32, kj: f32) -> u32 {
        self.rive(at, radius, planes, seconds, kj, BEAT as f32 * STEP, 0.)
    }

    /// The same, and so many seconds after the last of them it lets go: then all of it goes apart at so many metres a second.
    #[allow(clippy::too_many_arguments)]
    pub fn rive(&mut self, at: [f32; 3], radius: f32, planes: &[([f32; 3], f32)], seconds: f32, kj: f32, beat: f32, apart: f32) -> u32 {
        let (at, now, many) = (V::from(at), self.steps + 1, planes.len());
        let slices: Vec<_> = planes.iter().enumerate().filter_map(|(k, &(n, off))| {
            let n = V::from(n).try_normalize()?;
            let half = radius * radius - off * off;
            let when = now + (seconds.max(0.) / STEP * k as f32 / many as f32) as u64;
            (half > 0.01).then(|| Slice { at: at + n * off, n, radius: half.sqrt(), when, made: false })
        }).collect();
        if slices.is_empty() || !(kj > 0.) { return 0; }
        self.riven += 1;
        self.rifts.push(Rift { id: self.riven, at, radius, slices, due: u64::MAX, each: kj, beat: ((beat / STEP).round() as u64).clamp(1, 300), apart: apart.max(0.), done: Cut::default() });
        self.riven
    }

    /// Those being cut, those that wait to let go, and those that did a moment ago.
    pub fn rifts(&self) -> &[Rift] { &self.rifts }

    pub(crate) fn run_rifts(&mut self) {
        if self.rifts.is_empty() { return; }
        let _work = crate::trace::work(crate::trace::Breaking, "rifts", self.rifts.len());
        let now = self.steps;
        self.rifts.retain(|r| now < r.due.saturating_add(TOLD));
        for k in 0..self.rifts.len() {
            for i in 0..self.rifts[k].slices.len() {
                let (s, kj, beat, apart) = (self.rifts[k].slices[i], self.rifts[k].each, self.rifts[k].beat, self.rifts[k].apart);
                if s.made || s.when > now { continue; }
                let did = self.stroke(s.at.into(), s.n.into(), s.radius, kj, beat, apart);
                let r = &mut self.rifts[k];
                r.slices[i].made = true;
                r.done.add(did);
            }
            let r = &mut self.rifts[k];
            // Whatever else cuts near it meanwhile holds it up as well.
            let held = self.strokes.iter().filter(|s| s.due > now && s.at.distance(r.at) < r.radius).map(|s| s.due).max();
            if r.slices.iter().all(|s| s.made) { r.due = held.unwrap_or(r.due.min(now)); }
        }
    }
}
