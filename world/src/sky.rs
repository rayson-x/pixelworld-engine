//! The sky: the hour, the sun, cloud, rain and wind. It is what keeps the world moving when nobody touches
//! it. It decides nothing about the ground: it only gives light, water, wind and charge, and the rules do the rest.

/// What a hand may pin in the sky. Unpinned, the sky runs itself.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Pin {
    Hour,
    Cloud,
    Rain,
    WindX,
    WindZ,
    Temp,
    Storm,
}

/// Local climate. Unlike a pin, each of these leaves the weather free to change.
#[derive(Clone, Copy, Debug)]
pub enum Climate {
    Temp,
    Rain,
    Storm,
    Gust,
    Interval,
}
const MILD: [f32; 5] = [15.0, 0.25, 0.05, 5.3, 23.0];

#[derive(Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Sky {
    /// 0..24.
    pub hour: f32,
    /// Seconds one day takes.
    pub day: f32,
    /// How strongly the sun reaches the ground, 0..1.
    pub sun: f32,
    pub cloud: f32,
    pub rain: f32,
    /// How fast the cloud builds charge, and how close to a discharge it is.
    pub storm: f32,
    pub built: f32,
    /// The end in the cloud of the latest flash.
    pub bolt_from: [f32; 3],
    /// Metres per second along x and z.
    pub wind: (f32, f32),
    pub gust: f32,
    /// Envelope of this gust over time, distinct from spatial variation in the wind.
    pub pulse: f32,
    climate: [f32; 5],
    /// °C of the open air.
    pub temp: f32,
    /// How damp the open air is, 0..1.
    pub humid: f32,
    time: f32,
    seed: f32,
    pins: [Option<f32>; 7],
}

impl Sky {
    pub fn new(seed: u32) -> Sky {
        let mut s = Sky {
            hour: 10.0,
            day: 1440.0,
            sun: 1.0,
            cloud: 0.0,
            rain: 0.0,
            storm: 0.0,
            built: 0.0,
            bolt_from: [0.0; 3],
            wind: (1.0, 0.0),
            gust: 0.4,
            pulse: 0.0,
            climate: MILD,
            temp: 20.0,
            humid: 0.4,
            time: 0.0,
            seed: (seed % 1000) as f32 * 7.31,
            pins: [None; 7],
        };
        s.step(0.0);
        s
    }

    /// Pin one part of the sky to a value, or hand it back with `None`.
    pub fn pin(&mut self, what: Pin, value: Option<f32>) {
        self.pins[what as usize] = value;
        if let (Pin::Hour, Some(h)) = (what, value) {
            self.hour = h.rem_euclid(24.0);
        }
    }

    pub fn climate(&self, key: Climate) -> f32 {
        self.climate[key as usize]
    }

    fn set(&mut self, key: Climate, value: Option<f32>) {
        let i = key as usize;
        let v = value.filter(|v| v.is_finite()).unwrap_or(MILD[i]);
        self.climate[i] = match key {
            Climate::Temp => v.clamp(-60.0, 60.0),
            Climate::Rain | Climate::Storm => v.clamp(0.0, 1.0),
            Climate::Gust => v.clamp(0.0, 40.0),
            Climate::Interval => v.max(1.0),
        };
        self.step(0.0);
    }

    /// What was built here has to stand up to the local prevailing
    /// wind, including a normal gust from that direction. A wind set by
    /// the hand is a load on the scene, not a reason to reinforce it.
    pub(crate) fn opening_wind(&self) -> (f32, f32) {
        if self.pinned(Pin::WindX).is_some() || self.pinned(Pin::WindZ).is_some() { return (0., 0.); }
        let (x, z) = self.wind;
        let speed = crate::math::hypot(x, z);
        let scale = (self.climate(Climate::Gust) / speed.max(0.01)).max(1.) * (1. + 0.6 * self.gust);
        (x * scale, z * scale)
    }

    /// The way to the sun from the ground (a unit vector; below the horizon at night). It comes up in the
    /// east, x+, stands to the south, z+, at noon, and goes down in the west.
    pub fn sun_dir(&self) -> [f32; 3] {
        let a = (self.hour - 6.0) / 12.0 * std::f32::consts::PI;
        let (x, y, z) = (crate::math::cos(a), crate::math::sin(a), 0.35);
        let len = (x * x + y * y + z * z).sqrt();
        [x / len, y / len, z / len]
    }

    /// °C of the rain.
    pub fn rain_temp(&self) -> f32 {
        self.temp - 3.0
    }

    /// How much of what falls is snow, 0..1: rain from air cold enough to freeze it.
    pub fn snow(&self) -> f32 {
        if self.temp < 3.0 {
            self.rain
        } else {
            0.0
        }
    }

    /// How much of it is rain.
    pub fn wets(&self) -> f32 {
        self.rain - self.snow()
    }

    fn pinned(&self, what: Pin) -> Option<f32> {
        self.pins[what as usize]
    }

    /// In a full storm the cloud can break down the air in six seconds.
    /// The field relaxes when the storm passes. No overdue flash in clear weather.
    pub(crate) fn discharge(&mut self, dt: f32) -> Option<f32> {
        if self.storm <= 0.0 {
            self.built = (self.built - 0.5 * dt).max(0.0);
            return None;
        }
        self.built += self.storm * dt / 6.0;
        if self.built < 1.0 {
            return None;
        }
        self.built -= 1.0;
        Some(100.0 + 40.0 * self.storm)
    }

    pub fn step(&mut self, dt: f32) {
        self.time += dt;
        if self.pinned(Pin::Hour).is_none() {
            self.hour = (self.hour + dt * 24.0 / self.day).rem_euclid(24.0);
        }
        let t = self.time + self.seed;

        // Cloud comes and goes over a couple of minutes; rain falls from the thickest of it.
        let wet = self.climate(Climate::Rain);
        let damp = ((wet - 0.25) / 0.55).clamp(0.0, 1.0);
        let u = t * (1.0 + 1.5 * damp);
        let drift = 0.5 + 0.35 * wave(u / 140.0) + 0.15 * wave(u / 53.0 + 2.0) + 0.4 * (wet - 0.25);
        self.cloud = self.pinned(Pin::Cloud).unwrap_or(smooth(0.35, 0.8, drift)).clamp(0.0, 1.0);
        self.rain = self.pinned(Pin::Rain).unwrap_or(smooth(0.72, 0.95, self.cloud) * (4.0 * wet).min(1.0));

        let storm = self.climate(Climate::Storm) * smooth(0.45, 0.95, self.rain) * smooth(0.75, 0.95, self.cloud);
        self.storm = self.pinned(Pin::Storm).unwrap_or(storm).clamp(0.0, 1.0);

        let high = crate::math::sin((self.hour - 6.0) / 12.0 * std::f32::consts::PI).max(0.0);
        self.sun = high * (1.0 - 0.8 * self.cloud.max(self.rain));

        // The wind swings round slowly and comes in gusts; it picks up under rain.
        let turn = wave(t / 190.0) * std::f32::consts::PI;
        let speed = 1.2 + 1.8 * (0.5 + 0.5 * wave(t / 37.0 + 5.0)) + 3.0 * self.rain;
        // A sheltered interval between squalls. Vary their timing and height without
        // resetting a clock when someone takes hold of the wind.
        let p = t / self.climate(Climate::Interval);
        let phase = p + 0.17 * crate::math::sin(1.13 * p) + 0.08 * crate::math::sin(0.51 * p);
        let peak = self.climate(Climate::Gust) * (1.0 + 0.12 * wave(2.8 * p));
        self.pulse = if peak > 0.0 { crate::math::square(smooth(0.32, 0.0, (phase.fract() - 0.5).abs())) } else { 0.0 };
        let speed = speed + (peak - speed).max(0.0) * self.pulse;
        self.wind = (
            self.pinned(Pin::WindX).unwrap_or(crate::math::cos(turn) * speed),
            self.pinned(Pin::WindZ).unwrap_or(crate::math::sin(turn) * speed),
        );
        self.gust = 0.3 + 0.5 * self.cloud;

        let day_warmth = crate::math::sin((self.hour - 9.0) / 12.0 * std::f32::consts::PI);
        // Less difference between day and night under a persistent blanket of cloud.
        let temp = self.climate(Climate::Temp) + (8.0 - 5.0 * damp) * day_warmth - 4.0 * self.rain + 2.0 * damp;
        self.temp = self.pinned(Pin::Temp).unwrap_or(temp);
        self.humid = (0.35 + 0.3 * self.cloud + 0.3 * self.rain - 0.15 * self.sun).clamp(0.05, 0.98);
    }
}

/// A smooth wave between -1 and 1 that never quite repeats.
fn wave(x: f32) -> f32 {
    (crate::math::sin(x) + crate::math::sin(x * 2.17 + 1.3) * 0.5 + crate::math::sin(x * 0.37 + 4.1) * 0.8) / 2.3
}

fn smooth(a: f32, b: f32, x: f32) -> f32 {
    let t = ((x - a) / (b - a)).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

impl crate::World {
    /// In a new scene the ground and the air start in this climate too. Later a change
    /// in the weather reaches what is already in the world through the air as usual.
    pub fn climate_set(&mut self, key: Climate, value: Option<f32>) {
        let before = self.sky.temp;
        self.sky.set(key, value);
        if self.begun {
            return;
        }
        let g = &mut self.ground;
        g.mild += self.sky.temp - before;
        for p in g
            .soil
            .iter_mut()
            .chain(&mut g.cover)
            .chain(&mut g.pool)
            .chain(self.things.iter_mut().map(|th| &mut th.place))
        {
            if !p.is_empty() {
                p.temp += self.sky.temp - before;
            }
        }
        self.air.temp.fill(self.sky.temp);
        self.air.vapor.fill(self.sky.humid * crate::air::holds(self.sky.temp));
    }
}
