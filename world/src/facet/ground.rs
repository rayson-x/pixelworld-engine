//! A heightfield feeds every terrain triangle in the bounding box to the
//! convex solver. Test the triangle against the block's own half spaces
//! first. Reject only if a single plane separates all three vertices.
use super::Faceted;
use rapier3d::math::{Pose, Vector};
use rapier3d::parry::bounding_volume::BoundingVolume;
use rapier3d::parry::query::details::NormalConstraints;
use rapier3d::parry::query::{
    ClosestPoints, Contact, ContactManifold, ContactManifoldsWorkspace, DefaultQueryDispatcher as DefaultQueries, NonlinearRigidMotion,
    PersistentQueryDispatcher, QueryDispatcher, ShapeCastHit, ShapeCastOptions, ShapeDistance, ShapeIntersection, Unsupported,
};
use rapier3d::parry::shape::{Shape, SupportMap, Triangle};

mod boxes;

pub(crate) struct Contacts;

impl Faceted {
    fn apart(&self, pose: &Pose, tri: &Triangle, prediction: f32) -> bool {
        let [a, b, c] = [tri.a, tri.b, tri.c].map(|p| *pose * p);
        let slack = prediction + 0.0001;
        let low = a.min(b).min(c);
        let high = a.max(b).max(c);
        if (low - self.bounds.maxs).max_element().max((self.bounds.mins - high).max_element()) > slack {
            return true;
        }
        self.planes.iter().any(|&(n, d)| {
            let limit = d + slack;
            n.dot(a) > limit && n.dot(b) > limit && n.dot(c) > limit
        })
    }
}

impl<D: Default + Clone + Send + Sync + 'static, C: Default + Copy + Send + Sync + 'static> PersistentQueryDispatcher<D, C> for Contacts {
    fn contact_manifolds(
        &self,
        pose: &Pose,
        a: &dyn Shape,
        b: &dyn Shape,
        prediction: f32,
        contacts: &mut Vec<ContactManifold<D, C>>,
        workspace: &mut Option<ContactManifoldsWorkspace>,
    ) -> Result<(), Unsupported> {
        if let (Some(land), Some(block)) = (a.as_heightfield(), b.as_cuboid()) {
            boxes::contact(land, block, false, pose, prediction, contacts, workspace);
            return Ok(());
        }
        if let (Some(block), Some(land)) = (a.as_cuboid(), b.as_heightfield()) {
            boxes::contact(land, block, true, pose, prediction, contacts, workspace);
            return Ok(());
        }
        // Even when their boxes overlap, convex fragments are often
        // still separated by the previous step's axis. Verify it against
        // the current extremes. Keep the full solver for all close pairs.
        if let [m] = contacts.as_slice() {
            if m.points.is_empty() && m.local_n1.length_squared() > 0.5 {
                if let (Some(x), Some(y)) = (a.as_shape::<Faceted>(), b.as_shape::<Faceted>()) {
                    let n = m.local_n1.normalize();
                    let gap = y.support_point(pose, -n) - x.local_support_point(n);
                    if n.dot(gap) > prediction + 0.0001 { return Ok(()); }
                }
            }
        }
        let (land, block, flipped) = if let (Some(h), Some(f)) = (a.as_heightfield(), b.as_shape::<Faceted>()) {
            (h, f, false)
        } else if let (Some(h), Some(f)) = (b.as_heightfield(), a.as_shape::<Faceted>()) {
            (h, f, true)
        } else {
            return DefaultQueries.contact_manifolds(pose, a, b, prediction, contacts, workspace);
        };
        *workspace = None;
        let field_from_block = if flipped { pose.inverse() } else { *pose };
        let block_from_field = field_from_block.inverse();
        let bounds = block.compute_aabb(&field_from_block).loosened(prediction);
        // The heightfield visits columns in order, left then right. Merge
        // last step's contacts by triangle id. No hash or empty manifold
        // for a triangle that the half spaces rejected. Only an exact id
        // match can supply the impulses for a warm start.
        let cells = (land.nrows() * land.ncols()) as u32;
        let key = |id: u32| if id < cells { (id, false) } else { (id - cells, true) };
        let mut old = std::mem::take(contacts).into_iter().peekable();
        land.map_elements_in_local_aabb(&bounds, &mut |id, tri| {
            if block.apart(&block_from_field, tri, prediction) {
                return;
            }
            let (one, two) = if flipped { (0, id) } else { (id, 0) };
            while old.peek().is_some_and(|m| key(if flipped { m.subshape2 } else { m.subshape1 }) < key(id)) {
                old.next();
            }
            let mut m = old
                .next_if(|m| (m.subshape1, m.subshape2) == (one, two))
                .unwrap_or_else(|| ContactManifold::with_data(one, two, D::default()));
            let normals = land.triangle_normal_constraints(id);
            let n = normals.as_ref().map(|n| n as &dyn NormalConstraints);
            if flipped {
                let _ = DefaultQueries.contact_manifold_convex_convex(&block_from_field, block, tri, None, n, prediction, &mut m);
            } else {
                let _ = DefaultQueries.contact_manifold_convex_convex(&field_from_block, tri, block, n, None, prediction, &mut m);
            }
            contacts.push(m);
        });
        Ok(())
    }

    fn contact_manifold_convex_convex(
        &self,
        pose: &Pose,
        a: &dyn Shape,
        b: &dyn Shape,
        na: Option<&dyn NormalConstraints>,
        nb: Option<&dyn NormalConstraints>,
        prediction: f32,
        contact: &mut ContactManifold<D, C>,
    ) -> Result<(), Unsupported> {
        DefaultQueries.contact_manifold_convex_convex(pose, a, b, na, nb, prediction, contact)
    }
}

// All queries other than persistent terrain contacts use the library.
impl QueryDispatcher for Contacts {
    fn intersection_test(&self, p: &Pose, a: &dyn Shape, b: &dyn Shape) -> Result<ShapeIntersection, Unsupported> {
        DefaultQueries.intersection_test(p, a, b)
    }
    fn distance(&self, p: &Pose, a: &dyn Shape, b: &dyn Shape) -> Result<ShapeDistance, Unsupported> {
        DefaultQueries.distance(p, a, b)
    }
    fn contact(&self, p: &Pose, a: &dyn Shape, b: &dyn Shape, d: f32) -> Result<Option<Contact>, Unsupported> {
        DefaultQueries.contact(p, a, b, d)
    }
    fn closest_points(&self, p: &Pose, a: &dyn Shape, b: &dyn Shape, d: f32) -> Result<ClosestPoints, Unsupported> {
        DefaultQueries.closest_points(p, a, b, d)
    }
    fn cast_shapes(&self, p: &Pose, v: Vector, a: &dyn Shape, b: &dyn Shape, o: ShapeCastOptions) -> Result<Option<ShapeCastHit>, Unsupported> {
        DefaultQueries.cast_shapes(p, v, a, b, o)
    }
    fn cast_shapes_nonlinear(
        &self,
        p: &NonlinearRigidMotion,
        a: &dyn Shape,
        q: &NonlinearRigidMotion,
        b: &dyn Shape,
        start: f32,
        end: f32,
        stop: bool,
    ) -> Result<Option<ShapeCastHit>, Unsupported> {
        DefaultQueries.cast_shapes_nonlinear(p, a, q, b, start, end, stop)
    }
}

#[test]
fn terrain_pruning_keeps_the_reference_contacts_in_order() {
    use rapier3d::parry::shape::{HeightFieldFlags, SharedShape};
    use rapier3d::prelude::{Array2, Rotation};
    let heights = Array2::from_fn(9, 13, |z, x| 0.03 * ((3 * z + x) % 5) as f32);
    let floor = SharedShape::heightfield_with_flags(heights, Vector::new(6., 1., 4.), HeightFieldFlags::FIX_INTERNAL_EDGES);
    let h = crate::hull::Hull::of(&crate::things::Shape::Rod { r: 0.36, half: 0.57 });
    let body = super::shape(&h).unwrap();
    type Patch = ContactManifold<(), ()>;
    let actual = |list: &[Patch]| {
        list.iter().filter(|m| !m.points.is_empty()).map(|m| {
            let points: Vec<_> = m.points.iter().map(|p| (p.local_p1, p.local_p2, p.dist)).collect();
            (m.subshape1, m.subshape2, m.local_n1, points)
        }).collect::<Vec<_>>()
    };
    let mut count = 0;
    for flip in [false, true] {
        for j in -8..9 {
            let (s,c) = crate::math::sin_cos(j as f32 * 0.11);
            let pose = Pose::from_parts(Vector::new(0.31 * j as f32, 0.49, -0.18), Rotation::from_array([s, 0., 0., c]));
            let (pose, a, b) = if flip { (pose.inverse(), &*body, &*floor) } else { (pose, &*floor, &*body) };
            let (mut got, mut reference) = (Vec::<Patch>::new(), Vec::<Patch>::new());
            let (mut cache, mut full) = (None, None);
            for _ in 0..2 {
                DefaultQueries.contact_manifolds(&pose, a, b, 0.015, &mut reference, &mut full).unwrap();
                Contacts.contact_manifolds(&pose, a, b, 0.015, &mut got, &mut cache).unwrap();
                assert_eq!(actual(&got), actual(&reference));
                count += actual(&got).len();
            }
        }
    }
    assert!(count > 0);
}

#[test]
fn a_separating_axis_is_checked_again_after_motion() {
    use rapier3d::math::Rotation;
    let h = crate::hull::Hull::of(&crate::things::Shape::Box { half: [1., 0.5, 0.3] });
    let shape = super::shape(&h).unwrap();
    let mut found = Vec::<ContactManifold<(), ()>>::new();
    let mut cache = None;
    for x in [3., 2.5, 2.01, 1.9, 1.85, 2.5, 1.9] {
        let pose = Pose::from_parts(Vector::X * x, Rotation::IDENTITY);
        let mut reference = Vec::<ContactManifold<(), ()>>::new();
        DefaultQueries.contact_manifolds(&pose, &*shape, &*shape, 0.02, &mut reference, &mut None).unwrap();
        Contacts.contact_manifolds(&pose, &*shape, &*shape, 0.02, &mut found, &mut cache).unwrap();
        let touches = |m: &[ContactManifold<(), ()>]| m.iter().any(|p| !p.points.is_empty());
        assert_eq!(touches(&found), touches(&reference), "distance {x}");
        assert_eq!(touches(&found), x < 2.02);
    }
}
