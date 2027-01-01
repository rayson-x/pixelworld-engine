//! A large slab often overlaps dozens of terrain triangles only in its
//! bounding box. Keep Parry's exact enumeration and contact cache, but
//! fetch neighbouring normals only when a triangle could touch the box.
use super::*;
use rapier3d::parry::query::{TypedWorkspaceData, WorkspaceData};
use rapier3d::parry::shape::{Cuboid, HeightField};

// A shape change invalidates the workspace. The old manifolds can still
// be present then, but their triangle numbers no longer identify contacts.
#[derive(Clone)]
struct Ordered;
impl WorkspaceData for Ordered {
    fn as_typed_workspace_data(&self) -> TypedWorkspaceData<'_> { TypedWorkspaceData::Custom }
    fn clone_dyn(&self) -> Box<dyn WorkspaceData> { Box::new(Ordered) }
}

pub(super) fn contact<D: Default + Clone + Send + Sync + 'static, C: Default + Copy + Send + Sync + 'static>(
    land: &HeightField, block: &Cuboid, flipped: bool, pose: &Pose, prediction: f32,
    contacts: &mut Vec<ContactManifold<D, C>>, workspace: &mut Option<ContactManifoldsWorkspace>,
) {
    if !workspace.as_ref().is_some_and(|w| w.0.is::<Ordered>()) {
        contacts.clear();
        *workspace = Some(Ordered.into());
    }
    // Follow the reference dispatcher's inversions, even when a double
    // inversion looks redundant. The rounding affects later contacts.
    let to_land = if flipped { pose.inverse() } else { *pose };
    let to_box = to_land.inverse();
    let relative = if flipped { &to_box } else { &to_land };
    let bounds = block.compute_aabb(&to_land).loosened(prediction);
    let cells = (land.nrows() * land.ncols()) as u32;
    let order = |id: u32| if id < cells { (id, false) } else { (id - cells, true) };

    // Reuse the unchanged prefix in place. On movement, merge the two
    // ordered tails by cell and triangle side. Even empty entries affect
    // the solver's later contact grouping and have to keep their slots.
    let mut used = 0;
    let mut tail: Option<std::iter::Peekable<std::vec::IntoIter<ContactManifold<D, C>>>> = None;
    land.map_elements_in_local_aabb(&bounds, &mut |id, triangle| {
        let pair = if flipped { (0, id) } else { (id, 0) };
        let matches = |m: &ContactManifold<D, C>| (m.subshape1, m.subshape2) == pair;
        if tail.is_none() && contacts.get(used).is_some_and(|m| !matches(m)) {
            tail = Some(contacts.split_off(used).into_iter().peekable());
        }
        let fresh = || ContactManifold::with_data(pair.0, pair.1, D::default());
        if let Some(old) = &mut tail {
            while old.peek().is_some_and(|m| order(if flipped { m.subshape2 } else { m.subshape1 }) < order(id)) {
                old.next();
            }
            contacts.push(old.next_if(matches).unwrap_or_else(fresh));
        } else if used == contacts.len() {
            contacts.push(fresh());
        }
        let contact = &mut contacts[used];
        used += 1;
        if contact.try_update_contacts(relative) { return; }

        // A separating box plane discards the triangle only when all
        // three possible support points are past the same plane.
        let [a, b, c] = [triangle.a, triangle.b, triangle.c].map(|x| to_box * x);
        let low = a.min(b).min(c) - block.half_extents;
        let high = -a.max(b).max(c) - block.half_extents;
        if low.max(high).max_element() > prediction {
            contact.clear();
            return;
        }
        let normals = land.triangle_normal_constraints(id);
        let n = normals.as_ref().map(|n| n as &dyn NormalConstraints);
        if flipped {
            let _ = DefaultQueries.contact_manifold_convex_convex(&to_box, block, triangle, None, n, prediction, contact);
        } else {
            let _ = DefaultQueries.contact_manifold_convex_convex(&to_land, triangle, block, n, None, prediction, contact);
        }
    });
    contacts.truncate(used);
}

#[test]
fn a_sliding_rotating_box_keeps_the_same_contacts_in_both_orders() {
    use rapier3d::parry::shape::{HeightFieldFlags, SharedShape};
    use rapier3d::prelude::{Array2, Rotation};
    let floor = |offset: usize| {
        let h = Array2::from_fn(13, 19, |z, x| 0.04 * ((3 * z + x + offset) % 7) as f32);
        SharedShape::heightfield_with_flags(h, Vector::new(9., 1., 6.), HeightFieldFlags::FIX_INTERNAL_EDGES)
    };
    let slab = SharedShape::cuboid(1.95, 0.29, 0.68);
    let bits = |p: Vector| p.to_array().map(f32::to_bits);
    for flip in [false, true] {
        let (mut fast, mut reference) = (Vec::<ContactManifold<u32, u32>>::new(), Vec::<ContactManifold<u32, u32>>::new());
        let (mut cache, mut full) = (None, None);
        let mut ground = floor(0);
        let mut touching = 0;
        for step in 0..240 {
            if step == 95 {
                // Geometry replacement discards the workspace but the solver
                // may still supply both old vectors, including cached impulses.
                ground = floor(4);
                cache = None;
                full = None;
            }
            let t = (step / 2) as f32;
            let (sin, cos) = crate::math::sin_cos(t * 0.021);
            let p = Pose::from_parts(Vector::new(0.092 * t - 5.5, 0.42, 0.025 * t - 1.75), Rotation::from_array([sin, 0., 0., cos]));
            let (pose, a, b) = if flip { (p.inverse(), &*slab, &*ground) } else { (p, &*ground, &*slab) };
            DefaultQueries.contact_manifolds(&pose, a, b, 0.012, &mut reference, &mut full).unwrap();
            Contacts.contact_manifolds(&pose, a, b, 0.012, &mut fast, &mut cache).unwrap();
            assert_eq!(reference.len(), fast.len());
            for (i, (x, y)) in reference.iter_mut().zip(&mut fast).enumerate() {
                assert_eq!((x.subshape1, x.subshape2, x.data), (y.subshape1, y.subshape2, y.data));
                assert_eq!((bits(x.local_n1), bits(x.local_n2)), (bits(y.local_n1), bits(y.local_n2)));
                assert_eq!(x.points.len(), y.points.len());
                x.data = i as u32 + 1;
                y.data = x.data;
                for (j, (u, v)) in x.points.iter_mut().zip(&mut y.points).enumerate() {
                    assert_eq!((u.fid1, u.fid2, u.data), (v.fid1, v.fid2, v.data));
                    assert_eq!((bits(u.local_p1), bits(u.local_p2), u.dist.to_bits()), (bits(v.local_p1), bits(v.local_p2), v.dist.to_bits()));
                    u.data = 1 + 8 * i as u32 + j as u32;
                    v.data = u.data;
                    touching += 1;
                }
            }
        }
        assert!(touching > 100);
    }
}
