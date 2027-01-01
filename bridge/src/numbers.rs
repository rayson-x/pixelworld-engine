//! The numbers the outside knows things by. The world hands the number of a thing that is gone to the next one;
//! what goes out through the bridge also says the how-manieth thing of that number it is.
use world::things::ThingId;

#[derive(Default)]
pub struct Numbers {
    /// How often each number has been handed back.
    births: Vec<u32>,
    /// The number of the unbroken thing each thing is or was part of.
    wholes: Vec<i64>,
}

impl Numbers {
    /// A number good for as long as its thing is.
    pub fn of(&self, id: ThingId) -> i64 {
        (self.births.get(id as usize).copied().unwrap_or(0) as i64) << 32 | id as i64
    }

    /// The thing it still means, if any.
    pub fn holds(&self, number: i64) -> Option<ThingId> {
        let id = u32::try_from(number & 0xffff_ffff).ok()?;
        (number >= 0 && self.of(id) == number).then_some(id)
    }

    pub fn whole(&self, id: ThingId) -> i64 {
        self.wholes.get(id as usize).copied().unwrap_or(-1)
    }

    /// `from`: what it broke off, itself if nothing.
    pub fn came(&mut self, id: ThingId, from: ThingId) {
        let whole = if from == id { self.of(id) } else { self.whole(from) };
        if self.wholes.len() <= id as usize {
            self.wholes.resize(id as usize + 1, -1);
        }
        self.wholes[id as usize] = whole;
    }

    pub fn back(&mut self, gone: &[ThingId]) {
        for &id in gone {
            if self.births.len() <= id as usize {
                self.births.resize(id as usize + 1, 0);
            }
            self.births[id as usize] += 1;
        }
    }
}
