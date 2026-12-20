package b3

// Sphere is a solid sphere.
type Sphere struct {
	// Center is the local center.
	Center Vec3
	Radius float32
}

// Capsule is a solid capsule: two hemispheres connected by a cylinder.
type Capsule struct {
	// Center1 is the local center of the first hemisphere.
	Center1 Vec3

	// Center2 is the local center of the second hemisphere.
	Center2 Vec3

	// Radius is the radius of the hemispheres.
	Radius float32
}

// MassData is the mass of a shape.
type MassData struct {
	Mass float32

	// Center is the local center of mass.
	Center Vec3

	// Inertia is the inertia tensor about the center of mass.
	Inertia Mat3
}

// RayCastInput is the input of a ray cast against one shape. The ray ends at
// Origin + Translation.
type RayCastInput struct {
	Origin      Vec3
	Translation Vec3

	// MaxFraction is the largest fraction of the translation to consider,
	// typically 1. The zero value only tests the origin.
	MaxFraction float32
}

// CastOutput is the result of a ray cast or a shape cast.
type CastOutput struct {
	// Normal is the surface normal at the hit point. It is zero when the
	// cast starts inside the shape.
	Normal Vec3

	// Point is the surface hit point.
	Point Vec3

	// Fraction is the fraction of the translation at the hit point.
	Fraction float32

	// Iterations is the number of iterations used.
	Iterations int

	// TriangleIndex is the triangle hit, for a mesh or a height field.
	TriangleIndex int

	// ChildIndex is the child shape hit, for a compound.
	ChildIndex int

	// MaterialIndex can be -1 for none.
	MaterialIndex int

	Hit bool
}

// PlaneResult is the plane between a character mover and a shape.
type PlaneResult struct {
	// Plane points out of the shape.
	Plane Plane

	// Point is the closest point on the shape. It may not be unique.
	Point Vec3

	// TriangleIndex is the triangle hit, for a mesh or a height field.
	TriangleIndex int

	// ChildIndex is the child shape hit, for a compound.
	ChildIndex int

	MaterialIndex int
}

// IsValidRay reports whether a ray cast can use input.
func IsValidRay(input *RayCastInput) bool {
	return IsValidVec3(input.Origin) && IsValidVec3(input.Translation) &&
		IsValidFloat(input.MaxFraction) && 0 <= input.MaxFraction && input.MaxFraction < Huge
}

// ShapeProxy is a convex shape for the distance functions: the hull of a point
// cloud, grown by a radius. A sphere is one point with a radius, a capsule is
// two points with a radius, and a box is eight points.
type ShapeProxy struct {
	// Points has 1 to [MaxHullVertices] points.
	Points []Vec3

	// Radius is zero for a shape with sharp edges.
	Radius float32
}

// ShapeCastInput is the input of a shape cast against one shape.
type ShapeCastInput struct {
	// Proxy is the shape that moves.
	Proxy       ShapeProxy
	Translation Vec3

	// MaxFraction is the largest fraction of the translation to consider,
	// typically 1.
	MaxFraction float32

	// CanEncroach lets shapes that already touch move a little closer. It
	// needs a radius.
	CanEncroach bool
}

// SimplexCache starts a distance query from the result of an earlier one,
// which saves time when the shapes moved little. Start with the zero value.
type SimplexCache struct {
	// Metric is the length, the area or the volume of the simplex.
	Metric float32

	// Count is the number of valid indices.
	Count uint16

	IndexA [4]uint8
	IndexB [4]uint8
}

// DistanceInput is the input of [ShapeDistance].
type DistanceInput struct {
	ProxyA ShapeProxy
	ProxyB ShapeProxy

	// Transform is the pose of shape B in the frame of shape A, which is
	// InvMulTransforms(worldA, worldB).
	Transform Transform

	// UseRadii applies the radii to the distance and to the points.
	UseRadii bool
}

// DistanceOutput is the result of [ShapeDistance], in the frame of shape A.
type DistanceOutput struct {
	// PointA is the closest point on shape A.
	PointA Vec3

	// PointB is the closest point on shape B.
	PointB Vec3

	// Normal points from A to B. It is zero when the shapes overlap.
	Normal Vec3

	// Distance is zero when the shapes overlap.
	Distance float32

	Iterations int

	// SimplexCount is the number of simplexes written for debugging.
	SimplexCount int
}

// SimplexVertex is one vertex of a [Simplex].
type SimplexVertex struct {
	// WA is the support point of proxy A.
	WA Vec3

	// WB is the support point of proxy B.
	WB Vec3

	// W is WB - WA.
	W Vec3

	// A is the barycentric coordinate.
	A float32

	// IndexA is the index of WA.
	IndexA int

	// IndexB is the index of WB.
	IndexB int
}

// Simplex is a step of the distance algorithm, for debugging.
type Simplex struct {
	Vertices [4]SimplexVertex
	Count    int
}

// ShapeCastPairInput is the input of [ShapeCast].
type ShapeCastPairInput struct {
	ProxyA ShapeProxy
	ProxyB ShapeProxy

	// Transform is the pose of shape B in the frame of shape A.
	Transform Transform

	// TranslationB is the motion of shape B, in the frame of shape A.
	TranslationB Vec3

	// MaxFraction is the largest fraction of the translation to consider,
	// typically 1.
	MaxFraction float32

	// CanEncroach lets shapes that already touch move a little closer. It
	// needs a radius.
	CanEncroach bool
}

// Sweep is the motion of a body during a step. It moves the center of mass and
// not the body origin, because a free body turns about its center of mass.
type Sweep struct {
	// LocalCenter is the center of mass in the frame of the body.
	LocalCenter Vec3

	// C1 and C2 are the first and the last center of mass, in the world.
	C1, C2 Vec3

	// Q1 and Q2 are the first and the last rotation.
	Q1, Q2 Quat
}

// TOIInput is the input of [TimeOfImpact].
type TOIInput struct {
	ProxyA ShapeProxy
	ProxyB ShapeProxy
	SweepA Sweep
	SweepB Sweep

	// MaxFraction is the end of the interval of the sweep, typically 1.
	MaxFraction float32
}

// TOIState is the kind of result of [TimeOfImpact].
type TOIState int

const (
	// TOIStateUnknown is the zero value. TimeOfImpact does not return it.
	TOIStateUnknown TOIState = iota

	// TOIStateFailed means that the search stopped before an answer. The
	// shapes are apart at the fraction.
	TOIStateFailed

	// TOIStateOverlapped means that the shapes overlap at the start.
	TOIStateOverlapped

	// TOIStateHit means that the shapes touch at the fraction.
	TOIStateHit

	// TOIStateSeparated means that the shapes stay apart.
	TOIStateSeparated
)

// TOIOutput is the result of [TimeOfImpact].
type TOIOutput struct {
	State TOIState

	// Point is the hit point, in the world.
	Point Vec3

	// Normal points from A to B. It is zero when the shapes overlap.
	Normal Vec3

	// Fraction is the time of the hit in the sweep.
	Fraction float32

	// Distance is the last distance between the shapes, without the radii.
	Distance float32

	DistanceIterations int
	PushBackIterations int
	RootIterations     int
}

// FeaturePair names the two edges that make a contact point. The edges belong
// to one shape when the point is a vertex, and to both when two edges cross.
// The solver finds the same point again in the next step by its pair.
type FeaturePair struct {
	// Owner1 is the shape of the incoming edge: 0 for shape A, 1 for shape B.
	Owner1 uint8

	// Index1 is the incoming edge.
	Index1 uint8

	// Owner2 is the shape of the outgoing edge.
	Owner2 uint8

	// Index2 is the outgoing edge.
	Index2 uint8
}

// MaxManifoldPoints is the largest number of points in a contact between two
// convex shapes.
const MaxManifoldPoints = 4

// LocalManifoldPoint is a contact point in the frame of shape A.
type LocalManifoldPoint struct {
	// Point is halfway between the two surfaces.
	Point Vec3

	// Separation is the distance between the surfaces. It is negative when the
	// shapes overlap.
	Separation float32

	// Pair identifies the point from one step to the next.
	Pair FeaturePair
}

// LocalManifold holds the contact points of two shapes, in the frame of shape
// A. Shapes a little apart can have points too: see [SpeculativeDistance].
type LocalManifold struct {
	// Normal is a unit vector that points from shape A to shape B. It is zero
	// when there are no points.
	Normal Vec3

	// Points holds PointCount valid points.
	Points [MaxManifoldPoints]LocalManifoldPoint

	// PointCount is 0 when the shapes do not touch.
	PointCount int
}

// ManifoldPoint is a contact point between two bodies. The anchors have the
// directions of the world.
type ManifoldPoint struct {
	// AnchorA is the point relative to the center of mass of body A.
	AnchorA Vec3

	// AnchorB is the point relative to the center of mass of body B.
	AnchorB Vec3

	// Separation is the distance between the surfaces. It is negative when the
	// shapes overlap.
	Separation float32

	// NormalImpulse is the impulse along the normal in the last sub-step.
	NormalImpulse float32

	// TotalNormalImpulse is the sum over the whole step. It is zero when the
	// shapes were close but did not push each other.
	TotalNormalImpulse float32

	// NormalVelocity is the speed along the normal before the step, negative
	// when the shapes approach. Only a shape with hit events computes it.
	NormalVelocity float32

	// baseSeparation is the separation when the manifold was computed.
	baseSeparation float32

	// FeatureId identifies the point from one step to the next.
	FeatureId uint32

	// TriangleIndex is the triangle of shape A, for a mesh or a height field. It
	// is -1 for the other shapes.
	TriangleIndex int

	// Persisted tells whether the point was there in the last step.
	Persisted bool

	// TriangleFeature is the part of the triangle that the normal belongs to.
	// It is FeatureNone without a triangle.
	TriangleFeature TriangleFeature

	// MeshFlags tells how a mesh made the point. It helps to debug.
	MeshFlags MeshContactFlags
}

// MeshContactFlags tells how a contact point with a triangle was made.
type MeshContactFlags uint8

const (
	// MeshContactHullFace means that the normal came from a face of the hull.
	MeshContactHullFace MeshContactFlags = 1 << iota

	// MeshContactSnapped means that the normal of the triangle replaced
	// another one, which belongs to a neighbor.
	MeshContactSnapped

	// MeshContactDeep means that the overlap was too deep to leave the point to
	// a neighbor.
	MeshContactDeep
)

// Manifold holds the contact points of two bodies that share one normal.
// Shapes a little apart can have points too. See
// [ManifoldPoint].TotalNormalImpulse.
type Manifold struct {
	// Points holds PointCount valid points.
	Points [MaxManifoldPoints]ManifoldPoint

	// Normal is a unit vector in world space that points from shape A to
	// shape B.
	Normal Vec3

	// TwistImpulse is the angular friction impulse about the normal. This
	// impulse and the next two are from the last sub-step.
	TwistImpulse float32

	FrictionImpulse Vec3

	// RollingImpulse is the angular impulse of the rolling resistance.
	RollingImpulse Vec3

	PointCount int
}

// TriangleManifold holds the contact points of a triangle and another shape, in
// the frame of the other shape.
type TriangleManifold struct {
	// Normal is a unit vector that points from the triangle to the shape. It is
	// zero when there are no points.
	Normal Vec3

	// Points is empty when the shapes do not touch.
	Points []LocalManifoldPoint

	// Feature is the part of the triangle or of the hull that gives the normal.
	Feature TriangleFeature
}

// SeparatingFeature is the kind of an axis that separates two shapes.
type SeparatingFeature uint8

const (
	// InvalidAxis means that there is no axis.
	InvalidAxis SeparatingFeature = iota

	// BacksideAxis means that a shape is behind a triangle.
	BacksideAxis

	// FaceAxisA is the normal of a face of shape A.
	FaceAxisA

	// FaceAxisB is the normal of a face of shape B.
	FaceAxisB

	// EdgePairAxis is perpendicular to one edge of each shape.
	EdgePairAxis

	// ClosestPointsAxis goes through the two closest points.
	ClosestPointsAxis

	// The manual values make [CollideHulls] use the best axis of one kind,
	// even when another kind is better. They are for tests and debugging.
	ManualFaceAxisA
	ManualFaceAxisB
	ManualEdgePairAxis
)

// SATCache keeps the axis that [CollideHulls] found. The zero value is ready
// to use. Use one cache for each pair of shapes.
type SATCache struct {
	// Separation is the distance along the axis.
	Separation float32

	// Type is the kind of the axis.
	Type SeparatingFeature

	// IndexA is the feature of shape A that makes the axis.
	IndexA uint8

	// IndexB is the feature of shape B that makes the axis.
	IndexB uint8

	// Hit tells whether the last call could use the axis again.
	Hit bool
}
