//! The stuff table: what things are made of. One row per stuff, read from `content/stuff.toml`.
//! Rules read columns of this table and never a stuff's name.

use serde::Deserialize;

pub type StuffId = u16;
/// Pressed together, stuff stands this many times what it stands pulled apart or sheared, where its row says nothing else.
pub(crate) const PRESS: f32 = 20.0;
/// No stuff at all: an empty layer, a gap.
pub const NONE: StuffId = 0;

#[derive(Deserialize, Clone, Copy, Debug, PartialEq, Eq)]
#[serde(rename_all = "lowercase")]
pub enum Phase {
    Solid,
    Liquid,
    Gas,
    Plant,
}

/// A line: past this temperature the stuff turns into another.
#[derive(Deserialize, Clone, Debug)]
pub struct LineRow {
    over: Option<f32>,
    under: Option<f32>,
    wet: Option<f32>,
    into: String,
    #[serde(default)]
    keep: f32,
    rate: f32,
    #[serde(default)]
    heat: f32,
    flame: Option<f32>,
    #[serde(default)]
    air: bool,
    #[serde(default)]
    smoke: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Line {
    /// The temperature of the line, °C.
    pub at: f32,
    /// True: turns when hotter than `at`. False: when colder.
    pub over: bool,
    pub into: StuffId,
    /// Share of the turned mass that stays where it was, as `into`. The rest leaves as gas.
    pub keep: f32,
    /// Kilograms turned per square metre of surface per second, at the line.
    pub rate: f32,
    /// Kilojoules given off per kilogram turned. Negative: taken in.
    pub heat: f32,
    /// The hottest a heat-giving change can make itself and the air over it.
    pub flame: f32,
    /// Needs air: does not happen under water.
    pub air: bool,
    pub smoke: f32,
    /// Kilograms of water one kilogram takes in as it turns: it does so as soon as there is some, however warm it is
    /// (`melts::slakes`). 0: a line of temperature.
    pub drinks: f32,
}

#[derive(Deserialize, Clone, Debug)]
struct Row {
    phase: Phase,
    density: f32,
    heat: f32,
    conduct: f32,
    #[serde(default)]
    soak: f32,
    #[serde(default)]
    seep: f32,
    #[serde(default)]
    spark: f32,
    #[serde(default)]
    rigidity: f32,
    friction: Option<f32>,
    greased: Option<f32>,
    span: Option<u8>,
    wears: Option<f32>,
    #[serde(default)]
    magnetic: bool,
    #[serde(default)]
    curie: f32,
    #[serde(default)]
    strong: f32,
    press: Option<f32>,
    bend: Option<f32>,
    #[serde(default)]
    tough: f32,
    #[serde(default)]
    shock: f32,
    #[serde(default)]
    hangs: f32,
    #[serde(default)]
    load: f32,
    #[serde(default)]
    roots: f32,
    #[serde(default)]
    damp: f32,
    #[serde(default)]
    lift: f32,
    grows: Option<String>,
    torn: Option<String>,
    lumps: Option<String>,
    #[serde(default)]
    lumpy: f32,
    raw: Option<String>,
    flakes: Option<String>,
    packs: Option<f32>,
    #[serde(default)]
    feeds: f32,
    color: [f32; 3],
    #[serde(default)]
    draw: String,
    #[serde(default)]
    line: Vec<LineRow>,
}

#[derive(Clone, Debug, PartialEq)]
pub struct Stuff {
    pub id: StuffId,
    pub name: String,
    pub phase: Phase,
    pub density: f32,
    pub heat: f32,
    pub conduct: f32,
    pub soak: f32,
    pub seep: f32,
    pub spark: f32,
    pub rigidity: f32,
    pub friction: f32,
    /// So much of its friction is left when it is wet through; of a liquid, so much of any with a film of it between.
    pub greased: f32,
    /// How many voxels of half a metre a roof of it reaches out from what bears it.
    pub span: u8,
    /// Metres per second: water that goes faster over it takes some of it along. 0: it does not wear.
    pub wears: f32,
    pub magnetic: bool,
    pub curie: f32,
    pub strong: f32,
    /// Kilonewtons per square metre it stands pressed together.
    pub press: f32,
    /// The same of a section right through a large block, pulled.
    pub bend: f32,
    pub tough: f32,
    /// Degrees its outside stands losing at once before it cracks. 0: it never does.
    pub shock: f32,
    /// How far a join of it that gave way still turns before it comes apart, radians. 0: it is off at once.
    pub hangs: f32,
    pub load: f32,
    /// Kilopascals a plant grown full holds the ground it grows in together with.
    pub roots: f32,
    /// How many times as much as dry it holds to itself with besides, as long as it is damp.
    pub damp: f32,
    /// How much of its own weight it bears itself as long as it is dry (1: all of it). Soaked, nothing.
    pub lift: f32,
    pub grows: StuffId,
    /// What a plant lies as once it grows no more: torn up with its ground, or buried.
    pub torn: StuffId,
    /// What the lumps in ground of it are of, and how full of them it is, 0..1 (`strewn`). Of itself: it is rock.
    pub lumps: StuffId,
    pub lumpy: f32,
    /// What rises as this rises as that where the fire had too little air.
    pub raw: StuffId,
    /// What of it comes down from the sky when that is cold.
    pub flakes: StuffId,
    /// How many times closer it can be pressed together. Over 1 it lies in a soft blanket (`drift`).
    pub packs: f32,
    /// Kilograms of a plant that come up in no time for one of it washed into the soil.
    pub feeds: f32,
    pub color: [f32; 3],
    /// What it looks like where it is broken, for the picture. No rule asks for it.
    pub draw: String,
    pub lines: Vec<Line>,
    /// Fire leaves it: something turns into it by burning (char, ash). Read off the lines, not written
    /// in the table.
    pub burnt: bool,
    /// The plant this plant turns into once it is past a line: what it withers to. Read off the lines as well, and so is
    /// that this is what some plant withers to.
    pub withers: StuffId,
    pub withered: bool,
}

#[derive(Clone, PartialEq)]
pub struct Table {
    rows: Vec<Stuff>,
    /// Water is the one stuff every place can also carry inside it, so the table knows its row.
    pub water: StuffId,
}

const BUILT_IN: &str = include_str!("../../content/stuff.toml");

impl Stuff {
    /// Metres per second squared it falls with, so wet.
    pub(crate) fn falls(&self, wet: f32) -> f32 {
        9.81 * (1. - self.lift * (1. - wet).max(0.))
    }
}

impl Table {
    /// The table shipped with the game.
    pub fn built_in() -> Table {
        Table::parse(BUILT_IN).expect("content/stuff.toml")
    }

    pub fn parse(text: &str) -> Result<Table, String> {
        let doc: toml::Table = text.parse().map_err(|e| format!("{e}"))?;
        let names: Vec<String> = doc.keys().cloned().collect();
        let id_of = |name: &str| -> Result<StuffId, String> {
            names
                .iter()
                .position(|n| n == name)
                .map(|i| (i + 1) as StuffId)
                .ok_or_else(|| format!("no stuff named {name}"))
        };
        let nothing = Stuff {
            id: NONE,
            name: String::new(),
            phase: Phase::Gas,
            density: 1.0,
            heat: 1.0,
            conduct: 0.0,
            soak: 0.0,
            seep: 0.0,
            spark: 0.0,
            rigidity: 0.,
            friction: 0.7,
            greased: 1.,
            span: 0,
            wears: 0.,
            magnetic: false,
            curie: 0.,
            strong: 0.0,
            press: 0.0,
            bend: 0.0,
            tough: 0.0,
            shock: 0.0,
            hangs: 0.0,
            load: 0.0,
            roots: 0.0,
            damp: 0.0,
            lift: 0.0,
            grows: NONE,
            torn: NONE,
            lumps: NONE,
            lumpy: 0.,
            raw: NONE,
            flakes: NONE,
            packs: 1.,
            feeds: 0.,
            color: [0.0; 3],
            draw: String::new(),
            lines: Vec::new(),
            burnt: false,
            withers: NONE,
            withered: false,
        };
        let mut rows = vec![nothing];
        for (name, value) in &doc {
            let row: Row = value
                .clone()
                .try_into()
                .map_err(|e| format!("{name}: {e}"))?;
            let mut lines = Vec::new();
            for l in &row.line {
                let (at, over) = match (l.over, l.under, l.wet) {
                    (Some(t), None, None) => (t, true),
                    (None, Some(t), None) => (t, false),
                    // Nothing is as cold as that: no temperature turns it.
                    (None, None, Some(_)) => (f32::NEG_INFINITY, false),
                    _ => return Err(format!("{name}: a line needs exactly one of over / under / wet")),
                };
                lines.push(Line {
                    at,
                    over,
                    into: id_of(&l.into)?,
                    keep: l.keep,
                    rate: l.rate,
                    heat: l.heat,
                    flame: l.flame.unwrap_or(at),
                    air: l.air,
                    smoke: l.smoke,
                    drinks: l.wet.unwrap_or(0.),
                });
            }
            rows.push(Stuff {
                id: id_of(name)?,
                name: name.clone(),
                phase: row.phase,
                density: row.density,
                heat: row.heat,
                conduct: row.conduct,
                soak: row.soak,
                seep: row.seep,
                spark: row.spark,
                rigidity: row.rigidity,
                friction: row.friction.unwrap_or(0.7).max(0.),
                greased: row.greased.unwrap_or(1.).clamp(0., 1.),
                span: row.span.unwrap_or(2).min(14),
                wears: row.wears.unwrap_or(0.),
                magnetic: row.magnetic,
                curie: row.curie,
                strong: row.strong,
                press: row.strong * row.press.unwrap_or(PRESS),
                bend: row.strong * row.bend.unwrap_or(1.),
                tough: row.tough,
                shock: row.shock,
                hangs: row.hangs.to_radians(),
                load: row.load,
                roots: row.roots,
                damp: row.damp,
                lift: row.lift,
                grows: match &row.grows {
                    Some(g) => id_of(g)?,
                    None => NONE,
                },
                torn: match &row.torn {
                    Some(g) => id_of(g)?,
                    None => NONE,
                },
                lumps: row.lumps.as_deref().map_or(Ok(NONE), id_of)?,
                lumpy: row.lumpy,
                raw: row.raw.as_deref().map_or(Ok(NONE), id_of)?,
                flakes: row.flakes.as_deref().map_or(Ok(NONE), id_of)?,
                packs: row.packs.unwrap_or(1.).max(1.),
                feeds: row.feeds.max(0.),
                color: row.color,
                draw: row.draw,
                lines,
                burnt: false,
                withers: NONE,
                withered: false,
            });
        }
        let left: Vec<StuffId> = rows.iter().flat_map(|s| s.lines.iter().filter(|l| l.over && l.heat > 0.0).map(|l| l.into)).collect();
        for id in left {
            rows[id as usize].burnt = true;
        }
        for k in 1..rows.len() {
            let dead = rows[k].lines.iter().map(|l| l.into).find(|&d| rows[k].phase == Phase::Plant && rows[d as usize].phase == Phase::Plant);
            let Some(dead) = dead else { continue };
            rows[k].withers = dead;
            rows[dead as usize].withered = true;
        }
        let water = id_of("water")?;
        Ok(Table { rows, water })
    }

    #[inline]
    pub fn get(&self, id: StuffId) -> &Stuff {
        &self.rows[id as usize]
    }

    /// The id of a stuff by name. `NONE` when there is no such row.
    pub fn id(&self, name: &str) -> StuffId {
        self.rows
            .iter()
            .find(|s| s.name == name)
            .map_or(NONE, |s| s.id)
    }

    /// Every row, the empty one left out.
    pub fn all(&self) -> &[Stuff] {
        &self.rows[1..]
    }
}
