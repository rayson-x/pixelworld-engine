//! A convex block as the motion library is to see it. Its own touches with the first four corners of a face, however
//! many there are: a cone stands on a sliver of its foot and rocks for ever. This one touches with the four that hold
//! the most of the face between them; where it is touched beyond those, with the edge there and the two corners that
//! hold the most together with it.
pub(crate) mod ground;
use crate::hull::Hull;
use rapier3d::math::{Pose, Vector};
use rapier3d::parry::bounding_volume::{Aabb, BoundingSphere};
use rapier3d::parry::mass_properties::MassProperties;
use rapier3d::parry::query::{PointProjection, PointQuery, Ray, RayCast, RayIntersection};
use rapier3d::parry::shape::{ConvexPolyhedron, FeatureId, PackedFeatureId, PolygonalFeature, PolygonalFeatureMap, Shape, ShapeType, SharedShape, SubShapeId, SupportMap, TypedShape};

/// Metres it is short of the block on every side. The library cannot tell which way two that share a face exactly, as
/// two halves do, lie from each other, and takes them to be deep in each other.
const HAIR: f32 = 0.001;

#[derive(Clone)]
pub(crate) struct Faceted {
    own: ConvexPolyhedron,
    bounds: Aabb,
    planes: Vec<(Vector, f32)>,
    sphere: BoundingSphere,
    unit: std::sync::OnceLock<MassProperties>,
    points4: Vec<[[f32; 4]; 3]>,
    /// The four corners of each face, by their places round it. Of one with fewer they do not count.
    broad: Vec<[usize; 4]>,
}

/// None: too thin a shaving for the library.
pub(crate) fn shape(hull: &Hull) -> Option<SharedShape> {
    let mut points = Vec::new();
    let mut triangles = Vec::new();
    let (mid, half) = (0.5 * (hull.low + hull.high), 0.5 * (hull.high - hull.low));
    let within = Vector::ONE - (Vector::splat(HAIR) / half.max(Vector::splat(1e-6))).min(Vector::splat(0.05));
    for face in &hull.faces {
        let mut rim = face.iter().map(|&p| mid + (p - mid) * within).map(|p| {
            points.iter().position(|q| *q == p).unwrap_or_else(|| {
                points.push(p);
                points.len() - 1
            }) as u32
        });
        if let (Some(a), Some(mut b)) = (rim.next(), rim.next()) {
            for c in rim {
                triangles.push([a, b, c]);
                b = c;
            }
        }
    }
    // A cut already supplied the convex faces, including the shared rim.
    let own = ConvexPolyhedron::from_convex_mesh(points.clone(), &triangles).or_else(|| ConvexPolyhedron::from_convex_hull(&points))?;
    Some(SharedShape::new(Faceted::new(own)))
}

impl Faceted {
    fn new(own: ConvexPolyhedron) -> Faceted {
        let broad = (0..own.faces().len()).map(|face| {
            let at = ring(&own, face);
            if at.len() <= 4 { [0, 1, 2, 3] } else { widest(&at) }
        });
        let points4 = own.points().chunks(4).map(|p| {
            std::array::from_fn(|axis| std::array::from_fn(|i| p[i.min(p.len() - 1)][axis]))
        }).collect();
        let planes = own.faces().iter().map(|f| {
            let d = own.points().iter().map(|&p| f.normal.dot(p)).fold(f32::NEG_INFINITY, f32::max);
            (f.normal, d)
        }).collect();
        Faceted { broad: broad.collect(), planes, bounds: own.compute_local_aabb(), sphere: own.compute_local_bounding_sphere(),
            unit: Default::default(), points4, own }
    }

    pub fn points(&self) -> &[Vector] {
        self.own.points()
    }

    /// The face that looks most that way, by four of its corners. `hint`: a point it is touched at.
    fn touching(&self, dir: Vector, hint: Option<Vector>, out: &mut PolygonalFeature) {
        let faces = self.own.faces();
        let id = (1..faces.len()).fold(0, |best, i| if faces[i].normal.dot(dir) > faces[best].normal.dot(dir) { i } else { best });
        let (face, points) = (&faces[id], self.own.points());
        let (from, n) = (face.first_vertex_or_edge as usize, face.num_vertices_or_edges as usize);
        let corners = &self.own.vertices_adj_to_face()[from..from + n];
        let edges = &self.own.edges_adj_to_face()[from..from + n];
        let mut four = self.broad[id];
        if let (true, Some(hint)) = (n > 4, hint) {
            let at = |i: usize| points[corners[i % n] as usize];
            // How far beyond the line from one corner to another, whichever way round they are given.
            let middle = 0.5 * (at(four[0]) + at(four[2]));
            let beyond = |i: usize, j: usize| {
                let out = (at(j) - at(i)).cross(face.normal).normalize_or_zero();
                let out = if out.dot(middle - at(i)) > 0. { -out } else { out };
                out.dot(hint - at(i))
            };
            let slack = 0.05 * at(four[0]).distance(at(four[2]));
            if (0..4).any(|k| beyond(four[k], four[(k + 1) % 4]) > slack) {
                let near = (1..n).fold(0, |best, i| if beyond(i, i + 1) > beyond(best, best + 1) { i } else { best });
                four = beside(n, near, at);
            }
        }
        out.num_vertices = n.min(4);
        out.fid = PackedFeatureId::face(id as u32);
        for (k, &i) in four[..out.num_vertices].iter().enumerate() {
            out.vertices[k] = points[corners[i] as usize];
            out.vids[k] = PackedFeatureId::vertex(corners[i]);
            out.eids[k] = PackedFeatureId::edge(edges[i]);
        }
    }
}

fn ring(own: &ConvexPolyhedron, face: usize) -> Vec<Vector> {
    let face = &own.faces()[face];
    let from = face.first_vertex_or_edge as usize;
    own.vertices_adj_to_face()[from..from + face.num_vertices_or_edges as usize].iter().map(|&v| own.points()[v as usize]).collect()
}

/// Across every two corners that are not neighbours, the farthest on either side.
fn widest(at: &[Vector]) -> [usize; 4] {
    let n = at.len();
    let (mut most, mut four) = (0., [0, 1, 2, 3]);
    for i in 0..n {
        for k in i + 2..n.min(i + n - 1) {
            let across = at[k] - at[i];
            let far = |from: usize, to: usize| (from..to).map(|j| (across.cross(at[j % n] - at[i]).length_squared(), j % n)).fold((0., from % n), |a, b| if b.0 > a.0 { b } else { a });
            let ((x, j), (y, l)) = (far(i + 1, k), far(k + 1, i + n));
            let area = x.sqrt() + y.sqrt();
            if area > most {
                (most, four) = (area, [i, j, k, l]);
            }
        }
    }
    // Round the face, as the library goes.
    four.sort_unstable();
    four
}

/// The edge from corner `i` to the next, and the two that hold the most of the face together with it.
fn beside(n: usize, i: usize, at: impl Fn(usize) -> Vector) -> [usize; 4] {
    let (mut most, mut four) = (0., [i, i + 1, i + 2, i + 3]);
    for k in i + 2..i + n - 1 {
        for l in k + 1..i + n {
            let area = (at(k) - at(i)).cross(at(l) - at(i + 1)).length_squared();
            if area > most {
                (most, four) = (area, [i, i + 1, k, l]);
            }
        }
    }
    let mut four = four.map(|k| k % n);
    four.sort_unstable();
    four
}

impl SupportMap for Faceted {
    fn local_support_point(&self, dir: Vector) -> Vector {
        // Four independent dots, with the same order of additions as the
        // scalar query. Resolve ties by the original vertex number.
        let mut best = [f32::NEG_INFINITY; 4];
        let mut indices = [0u32, 1, 2, 3];
        for (j, [x,y,z]) in self.points4.iter().enumerate() {
            for i in 0..4 {
                let d = x[i] * dir.x + y[i] * dir.y + z[i] * dir.z;
                if d > best[i] {
                    best[i] = d;
                    indices[i] = (4 * j + i) as u32;
                }
            }
        }
        let k = (1..4).fold(0, |a, b| if best[b] > best[a] || (best[b] == best[a] && indices[b] < indices[a]) { b } else { a });
        self.own.points()[indices[k] as usize]
    }
}

impl PolygonalFeatureMap for Faceted {
    fn local_support_feature(&self, dir: Vector, out: &mut PolygonalFeature) {
        self.touching(dir, None, out);
    }

    fn local_support_feature_toward(&self, dir: Vector, hint: Vector, out: &mut PolygonalFeature) {
        self.touching(dir, Some(hint), out);
    }

    fn is_convex_polyhedron(&self) -> bool {
        true
    }
}

impl RayCast for Faceted {
    fn cast_local_ray_and_get_normal(&self, ray: &Ray, far: f32, solid: bool) -> Option<RayIntersection> {
        self.own.cast_local_ray_and_get_normal(ray, far, solid)
    }
}

impl PointQuery for Faceted {
    fn project_local_point(&self, p: Vector, solid: bool) -> PointProjection {
        self.own.project_local_point(p, solid)
    }

    fn project_local_point_and_get_feature(&self, p: Vector) -> (PointProjection, FeatureId) {
        self.own.project_local_point_and_get_feature(p)
    }
}

impl Shape for Faceted {
    fn clone_dyn(&self) -> Box<dyn Shape> {
        Box::new(self.clone())
    }

    fn scale_dyn(&self, scale: Vector, _: u32) -> Option<Box<dyn Shape>> {
        Some(Box::new(Faceted::new(self.own.clone().scaled(scale)?)))
    }

    fn compute_local_aabb(&self) -> Aabb {
        self.bounds
    }

    fn compute_local_bounding_sphere(&self) -> BoundingSphere {
        self.sphere
    }

    fn compute_aabb(&self, at: &Pose) -> Aabb {
        self.own.compute_aabb(at)
    }

    fn mass_properties(&self, density: f32) -> MassProperties {
        if density == 1. {
            *self.unit.get_or_init(|| self.own.mass_properties(1.))
        } else {
            self.own.mass_properties(density)
        }
    }

    fn is_convex(&self) -> bool {
        true
    }

    fn shape_type(&self) -> ShapeType {
        ShapeType::Custom
    }

    fn as_typed_shape(&self) -> TypedShape<'_> {
        TypedShape::Custom(self)
    }

    fn ccd_thickness(&self) -> f32 {
        self.bounds.half_extents().min_element()
    }

    fn ccd_angular_thickness(&self) -> f32 {
        self.own.ccd_angular_thickness()
    }

    fn as_support_map(&self) -> Option<&dyn SupportMap> {
        Some(self)
    }

    fn as_polygonal_feature_map(&self) -> Option<(&dyn PolygonalFeatureMap, f32)> {
        Some((self, 0.))
    }

    fn feature_normal_at_point(&self, part: SubShapeId, feature: FeatureId, p: Vector) -> Option<Vector> {
        self.own.feature_normal_at_point(part, feature, p)
    }
}

#[test]
fn a_face_of_many_corners_is_touched_with_four_far_apart() {
    use crate::things::Shape as Form;
    for n in [5usize, 6, 9, 24] {
        let points: Vec<Vector> = (0..2 * n).map(|i| {
            let (s, c) = crate::math::sin_cos(std::f32::consts::TAU * (i % n) as f32 / n as f32);
            Vector::new(c, if i < n { -0.5 } else { 0.5 }, s)
        }).collect();
        let hull = Hull::around(&points).unwrap().0;
        let whole = Form::Hull(hull.clone().into()).volume();
        let shape = shape(&hull).unwrap();
        let block = shape.0.as_shape::<Faceted>().unwrap();
        let area = |f: &PolygonalFeature| 0.5 * (f.vertices[2] - f.vertices[0]).cross(f.vertices[3] - f.vertices[1]).length();
        let mut out = PolygonalFeature::default();
        block.local_support_feature(-Vector::Y, &mut out);
        let broad = area(&out);
        // Touched at any point of the rim, the four have an edge there.
        let mut least = f32::MAX;
        for i in 0..4 * n {
            let (s, c) = crate::math::sin_cos(std::f32::consts::TAU * i as f32 / (4 * n) as f32);
            let at = Vector::new(c, -0.5, s) * crate::math::cos(std::f32::consts::PI / n as f32);
            block.local_support_feature_toward(-Vector::Y, at.with_y(-0.5), &mut out);
            least = least.min(area(&out));
            let inside = (0..4).map(|k| {
                let (a, b) = (out.vertices[k], out.vertices[(k + 1) % 4]);
                let mid = 0.25 * out.vertices.iter().sum::<Vector>();
                let side = (b - a).cross(Vector::Y).normalize_or_zero();
                (at.with_y(-0.5) - a).dot(side) * (mid - a).dot(side).signum()
            }).fold(f32::MAX, f32::min);
            assert!(inside > -0.12, "{n} corners, touched at {at:.2?}: {inside:.3} within");
        }
        println!("{n} corners: {broad:.2} m2 of {whole:.2} between the four, {least:.2} where it is touched on the rim");
        assert!(broad > 0.6 * whole && least > 0.35 * whole);
    }
}

#[test]
fn support_matches_vertex_scan() {
    for shape in [crate::things::Shape::Ball { r: 0.7 }, crate::things::Shape::Rod { r: 0.2, half: 2. }, crate::things::Shape::Box { half: [1., 2., 3.] }] {
        let h = Hull::of(&shape);
        let sh = self::shape(&h).unwrap();
        let f = sh.0.as_shape::<Faceted>().unwrap();
        for x in -8..=8 {
            for y in -8..=8 {
                for z in -8..=8 {
                    let d = Vector::new(x as f32, y as f32, z as f32);
                    assert_eq!(f.local_support_point(d), f.own.local_support_point(d));
                }
            }
        }
        for density in [1., 3., 1.] { assert_eq!(f.mass_properties(density), f.own.mass_properties(density)); }
    }
}
