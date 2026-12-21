package b3

// A length is a meter. The reference lets an application rescale its
// tolerances; this package does not, because a world that rescales them
// stops matching a world that does not. See D-002 in DIVERGENCES.md.
const (
	// Huge is the largest coordinate the world accepts, in meters. It exists
	// to detect bad values.
	Huge float32 = 1.0e5

	// LinearSlop is the collision and constraint tolerance, in meters. It is
	// numerically significant and visually insignificant.
	LinearSlop float32 = 0.005

	// MinCapsuleLength is the shortest usable capsule, in meters. Use a
	// sphere for anything shorter.
	MinCapsuleLength = LinearSlop

	// OverlapSlop is the distance below which two shapes count as
	// overlapped, in meters. The distance query can return a small positive
	// value for shapes that do overlap.
	OverlapSlop = 0.1 * LinearSlop

	// MaxRotation is the largest rotation of a body in one time step, in
	// radians. The limit prevents numerical problems.
	MaxRotation = 0.25 * Pi

	// SpeculativeDistance is how far apart two shapes can be and still get a
	// contact point, in meters.
	SpeculativeDistance = 4 * LinearSlop

	// MeshRestOffset is how far a mesh contact pushes the shapes apart, in
	// meters. It reduces collisions with the inner edges of the mesh.
	MeshRestOffset = LinearSlop

	// ContactRecycleDistance is how far a body can move and still reuse the
	// contact points of the last step, in meters.
	ContactRecycleDistance = 10 * LinearSlop

	// contactRecycleAngularDistance is the same limit for the rotation, as the
	// squared cosine of half the angle.
	contactRecycleAngularDistance float32 = 0.99240388

	// MaxAABBMargin is the largest padding of a bounding box in the dynamic
	// tree, in meters. A shape that moves less than its padding does not
	// change the tree.
	MaxAABBMargin float32 = 0.05

	// TimeToSleep is how long a body must stay still before it sleeps, in
	// seconds.
	TimeToSleep float32 = 0.5

	// MinScale is the smallest scale of a collision mesh along an axis.
	MinScale float32 = 0.01
)

// MaxWorkers is the largest worker count of a world.
const MaxWorkers = 32
