//! How a thing was drawn, written down when it is put away, so that it looks the same when it is back.
use super::*;

#[derive(serde::Serialize, serde::Deserialize)]
struct Kept {
    stuff: String,
    shape: String,
    size: [i32; 3],
    top: [i32; 2],
    form: u64,
    look: String,
    hollow: bool,
    variant: i32,
    lean: i32,
    torn: bool,
    piece: bool,
    home: V3,
}

impl Frame {
    /// What has to be known of a thing for that. Nothing: it is not drawn.
    pub fn kept(&self, id: ThingId) -> Vec<u8> {
        let Some(row) = self.slots.get(id as usize).copied().flatten().and_then(|s| self.rows[s].as_ref()) else { return Vec::new() };
        let w = &row.want;
        world::stow::write(&Kept {
            stuff: w.stuff.to_string(), shape: w.shape.to_string(), size: w.size, top: w.top, form: w.form, look: w.look.to_string(), hollow: w.hollow,
            variant: w.variant, lean: w.lean, torn: w.torn, piece: row.piece, home: [row.texels[20], row.texels[21], row.texels[22]],
        })
    }

    /// These are back, in the frame that is made next.
    pub fn put_back(&mut self, sim: &World, names: &[StringName], back: &[world::stow::Back]) {
        let mut cut = Vec::new();
        for (id, kept, off) in back {
            let Some(th) = sim.things.get(*id) else { continue };
            let Some(k) = world::stow::read::<Kept>(kept) else {
                self.take_in(sim, *id, names[th.place.stuff as usize].clone(), StringName::default());
                continue;
            };
            let shape = ["rod", "ball", "hull"].into_iter().find(|n| *n == k.shape).unwrap_or("box");
            let want = Want {
                stuff: StringName::from(k.stuff.as_str()), shape, size: k.size, top: k.top, form: k.form, look: StringName::from(k.look.as_str()), hollow: k.hollow,
                variant: k.variant, lean: k.lean, torn: k.torn,
            };
            // What is no longer whole is cut out of the whole again.
            let worn = k.piece || th.cells.is_some();
            let whole = worn && self.dresser.is_some();
            let mother = land::of(th, &sim.table).map(Arc::new).or_else(|| whole.then(|| self.skin(&want, Some(th)).0));
            let home = std::array::from_fn(|i| k.home[i] + off[i]);
            let row = self.row(sim, th, want, mother, Some(home), k.piece);
            let slot = self.enter(row);
            if worn { cut.push(slot); }
        }
        self.cut(sim, &cut);
    }
}
