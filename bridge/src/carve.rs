//! Shapes cut by a few threads of their own while the frame goes on: asked for in the step that breaks something,
//! fetched just before the picture is drawn.
use std::collections::VecDeque;
use std::sync::mpsc::{channel, Receiver, Sender};
use std::sync::{Arc, Condvar, Mutex};

use world::cells::Cells;

use crate::skin::{bare, cast, dot, line, move_by, Plane, Skin, Vert, V3};

const THREADS: usize = 3;

/// A picture waits for what this thread does, as for the one that draws: it goes before whatever else keeps the machine
/// busy. By itself a thread counts for no more than any program's in the background, and one that has to stand aside for
/// ten milliseconds holds up all the others.
pub fn keen() {
    #[cfg(target_vendor = "apple")]
    {
        extern "C" {
            fn pthread_set_qos_class_self_np(class: u32, within: i32) -> i32;
        }
        const INTERACTIVE: u32 = 0x21;
        // SAFETY: it only says something about the thread that calls it.
        unsafe { pthread_set_qos_class_self_np(INTERACTIVE, 0) };
    }
}

/// One shape to cut, with everything it needs and nothing of Godot in it.
pub struct Job {
    pub slot: usize,
    /// Which asking this was: a later one for the same row makes it stale.
    pub ask: u64,
    pub mother: Option<Arc<Skin>>,
    pub cells: Option<Box<Cells>>,
    /// Of the piece, within the whole thing.
    pub planes: Vec<Plane>,
    /// The faces a blade left on it, in its own frame.
    pub lines: Vec<Plane>,
    pub at: V3,
    /// Where in its own frame the picture has it.
    pub from: V3,
    /// Hollow: the cuts stay open.
    pub open: bool,
    pub layer: f32,
    pub cap: f32,
}

pub struct Made {
    pub slot: usize,
    pub ask: u64,
    pub verts: Vec<Vert>,
}

impl Job {
    pub fn carve(self) -> Made {
        let at = self.at;
        let mut verts = match (&self.mother, &self.cells) {
            (_, Some(c)) if c.is_cast() => cast(c, at, self.layer),
            (Some(m), Some(c)) => {
                let sides: Vec<Plane> = self.planes.iter().map(|(n, d)| (*n, d - dot(*n, at))).collect();
                m.worn(&sides, c, at, self.cap)
            }
            (Some(m), None) => {
                let land = m.bed.as_ref().map(|b| Skin::new(b.faces(None, &[], self.cap)));
                land.as_ref().unwrap_or(m).cut(&self.planes, (!self.open).then_some(self.cap), at)
            }
            (None, Some(c)) => {
                let mut out = Vec::new();
                bare(c, at, Some(self.layer), self.cap, &mut out);
                out
            }
            (None, None) => vec![],
        };
        line(&mut verts, &self.lines);
        move_by(&mut verts, self.from);
        Made { slot: self.slot, ask: self.ask, verts }
    }
}

#[derive(Default)]
struct Queue {
    jobs: VecDeque<Job>,
    closed: bool,
}

pub struct Carvers {
    queue: Arc<(Mutex<Queue>, Condvar)>,
    made: Receiver<Made>,
    send: Sender<Made>,
    /// Asked for and not fetched yet.
    out: usize,
    started: bool,
}

impl Default for Carvers {
    fn default() -> Self {
        let (send, made) = channel();
        Carvers { queue: Default::default(), made, send, out: 0, started: false }
    }
}

impl Carvers {
    pub fn ask(&mut self, jobs: Vec<Job>) {
        if jobs.is_empty() {
            return;
        }
        if !self.started {
            self.started = true;
            for _ in 0..THREADS {
                let (queue, send) = (self.queue.clone(), self.send.clone());
                std::thread::spawn(move || {
                    keen();
                    loop {
                        let mut q = queue.0.lock().unwrap();
                        while q.jobs.is_empty() && !q.closed {
                            q = queue.1.wait(q).unwrap();
                        }
                        let Some(job) = q.jobs.pop_front() else { return };
                        drop(q);
                        if send.send(job.carve()).is_err() {
                            return;
                        }
                    }
                });
            }
        }
        self.out += jobs.len();
        self.queue.0.lock().unwrap().jobs.extend(jobs);
        self.queue.1.notify_all();
    }

    /// Everything asked for. Whoever waits cuts along until none is left to start.
    pub fn fetch(&mut self) -> Vec<Made> {
        let mut all = Vec::with_capacity(self.out);
        while self.out > 0 {
            all.extend(self.made.try_iter());
            if all.len() >= self.out {
                break;
            }
            let job = self.queue.0.lock().unwrap().jobs.pop_back();
            match job {
                Some(job) => all.push(job.carve()),
                None => all.push(self.made.recv().expect("a carver")),
            }
            if all.len() >= self.out {
                break;
            }
        }
        self.out = 0;
        all
    }
}

impl Drop for Carvers {
    fn drop(&mut self) {
        let mut q = self.queue.0.lock().unwrap();
        q.jobs.clear();
        q.closed = true;
        drop(q);
        self.queue.1.notify_all();
    }
}
