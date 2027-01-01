//! Scenes that ask more of the world than one hand does (`loads`), and small cases where it is not plain what should become
//! of it (`cases`). Each says what did become of it (how many, kilograms, kilojoules), checks what has to hold, and the
//! loads say what every step cost.
//!
//!   cargo run -p world --example trials -- list
//!   cargo run -p world --example trials -- steer many=500 by=field seconds=4
//!
//! Two runs with the same words end with the same `state`. Times are of this machine and this build.
mod cases;
mod loads;
mod yard;
use yard::Words;

const ALL: [(&str, fn(&Words), &str); 16] = [
    ("steer", loads::steer, "many=200 by=field|launch|pull seconds=4 most=80 long=1 apart=1.2 rubble=0   each bar to its own place"),
    ("fields", loads::fields, "many=16 houses=4 reach=6 hard=2 seconds=4 twice=1                          fields that move over houses"),
    ("rubble", loads::rubble, "houses=4 kj=20000 times=2 fast=15 rest=6                                   a pile lifted and thrown again"),
    ("hands", loads::hands, "many=8 houses=4 rays=8 seconds=4 kj=20000 trace=0                          many take, give and look at once"),
    ("fall", cases::fall, "seconds=5   one house brought down in eleven ways"),
    ("surge", cases::surge, "trace=0   one wave in one house: does more come out than goes in"),
    ("calm", cases::calm, "times=1   waves that keep nobody waiting: one number to hold against another build"),
    ("contest", cases::contest, "two hands on one thing, and on two"),
    ("gone", cases::gone, "what is given to a thing that is no more"),
    ("heirs", cases::heirs, "what the halves of a thing keep"),
    ("stacked", cases::stacked, "two changes to one property, and the first taken back"),
    ("midway", cases::midway, "what is under way, written down and read back"),
    ("crowd", cases::crowd, "most=1200: does debris far away change what falls on somebody here"),
    ("land", cases::land, "lifted land: two at once, too wide, pushed aside"),
    ("order", cases::order, "the same two calls in either order"),
    ("told", cases::told, "what the world says of who did what"),
];

fn main() {
    let mut args = std::env::args().skip(1);
    let name = args.next().unwrap_or_default();
    let words = Words(args.filter_map(|a| a.split_once('=').map(|(k, v)| (k.to_string(), v.to_string()))).collect());
    match ALL.iter().find(|s| s.0 == name) {
        Some(s) => s.1(&words),
        None => ALL.iter().for_each(|s| println!("{:8} {}", s.0, s.2)),
    }
}
