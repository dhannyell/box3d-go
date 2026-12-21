package b3

import "math"

// The default filter puts a shape in every category and accepts every
// category.
const (
	DefaultCategoryBits uint64 = math.MaxUint64
	DefaultMaskBits     uint64 = math.MaxUint64
)

// secretCookie marks a definition that comes from its Default function.
const secretCookie = 1152023

func checkDef(internalValue int) {
	if internalValue != secretCookie {
		panic("box3d: start a definition from its Default function")
	}
}

// FrictionCallback mixes the friction of two shapes. It can run on several
// goroutines at once, so it must not change the world or the application.
type FrictionCallback func(frictionA float32, userMaterialIdA uint64, frictionB float32, userMaterialIdB uint64) float32

// RestitutionCallback mixes the restitution of two shapes. It can run on
// several goroutines at once, so it must not change the world or the
// application.
type RestitutionCallback func(restitutionA float32, userMaterialIdA uint64, restitutionB float32, userMaterialIdB uint64) float32

// PreSolveCallback can turn off a contact for one step, for example to let a
// body pass through a platform from below. It returns false to turn it off. The
// normal points from shape A to shape B.
//
// It runs during a step, so it must not change the world. It must also be safe
// to call from several goroutines.
type PreSolveCallback func(shapeIdA, shapeIdB ShapeId, point Pos, normal Vec3) bool

// Capacity is the expected size of a world. It is optional. A large world
// that sets it does not copy memory while it grows.
type Capacity struct {
	StaticShapeCount int

	// DynamicShapeCount includes the shapes of kinematic bodies.
	DynamicShapeCount int

	StaticBodyCount int

	// DynamicBodyCount includes the kinematic bodies.
	DynamicBodyCount int

	ContactCount int
}

// Counters holds the size of a world, after its last step.
type Counters struct {
	BodyCount    int
	ShapeCount   int
	ContactCount int
	JointCount   int

	// IslandCount is the number of groups of bodies that touch or that joints
	// connect.
	IslandCount int

	// AwakeContactCount is the number of contacts that the next step updates.
	AwakeContactCount int

	// RecycledContactCount is how many contacts the last step did not compute
	// again, because their bodies almost did not move.
	RecycledContactCount int

	// The trees find the shapes that are close. TreeHeight is for the shapes
	// that move. A search in a higher tree is slower.
	StaticTreeHeight int
	TreeHeight       int

	// ColorCounts holds the contacts and the joints of each color. The solver
	// handles the ones of a color together. The last count is the rest, which
	// it handles one by one.
	ColorCounts [graphColorCount]int

	// SATCallCount is the number of hull pairs that the last step tested.
	// SATCacheHitCount is how many of them kept the axis of the step before.
	SATCallCount     int
	SATCacheHitCount int

	// ManifoldCounts holds the contacts with 1, 2 and more manifolds.
	ManifoldCounts [maxManifolds]int

	// The largest iteration counts of a time of impact since the world began.
	// High counts mean that fast bodies are hard to stop.
	DistanceIterations int
	PushBackIterations int
	RootIterations     int
}

// Profile holds the times of the last step, in milliseconds. The stages of
// the solver add up over the sub-steps.
type Profile struct {
	Step    float32
	Pairs   float32
	Collide float32

	// Solve holds every time from SolverSetup to SleepIslands.
	Solve       float32
	SolverSetup float32

	// Constraints is the loop of the solver, from PrepareConstraints to
	// StoreImpulses. SplitIslands runs beside it.
	Constraints         float32
	PrepareConstraints  float32
	IntegrateVelocities float32
	WarmStart           float32
	SolveImpulses       float32
	IntegratePositions  float32
	RelaxImpulses       float32
	Restitution         float32
	StoreImpulses       float32
	SplitIslands        float32

	Transforms   float32
	JointEvents  float32
	HitEvents    float32
	Refit        float32
	Bullets      float32
	SensorHits   float32
	SleepIslands float32
	Sensors      float32
}

// WorldDef holds the settings of a new world. Start from [DefaultWorldDef].
type WorldDef struct {
	// Gravity is an acceleration. The package has no up direction.
	Gravity Vec3

	// RestitutionThreshold is the collision speed above which shapes bounce,
	// in meters per second.
	RestitutionThreshold float32

	// RestitutionIterations is the number of iterations of the restitution
	// solver. More iterations can make a box spin less.
	RestitutionIterations int

	// EnableRestitutionPropagation carries a bounce through a whole group of
	// contacts. It is expensive.
	EnableRestitutionPropagation bool

	// HitEventThreshold is the collision speed above which a shape can report
	// a hit event, in meters per second. The shape must enable hit events.
	HitEventThreshold float32

	// ContactHertz is the contact stiffness, in cycles per second. A larger
	// value separates overlapped shapes faster, but can cause jitter.
	ContactHertz float32

	// ContactDampingRatio is the contact damping. A smaller value separates
	// overlapped shapes faster, but with more energy.
	ContactDampingRatio float32

	// ContactSpeed caps the speed that separates overlapped shapes, in meters
	// per second. ContactHertz and ContactDampingRatio set the speed itself.
	ContactSpeed float32

	// MaximumLinearSpeed caps the speed of a body, in meters per second.
	MaximumLinearSpeed float32

	// IsotropicInertiaTolerance turns off the gyroscopic torque on a body that
	// is nearly as round as a sphere. The range is [0, 1]. A sphere is 0, and
	// a 1x1x2 box is 0.5.
	IsotropicInertiaTolerance float32

	// FrictionCallback replaces the default mix, sqrt(frictionA * frictionB).
	FrictionCallback FrictionCallback

	// RestitutionCallback replaces the default mix, the larger restitution.
	RestitutionCallback RestitutionCallback

	// EnableSleep lets bodies at rest sleep, which saves time.
	EnableSleep bool

	// EnableContinuous stops fast bodies from passing through static shapes.
	EnableContinuous bool

	// WorkerCount is the number of goroutines that step the world. 1 steps on
	// the caller, and 0 uses every core, up to MaxWorkers. Every count gives
	// the same bits. With more than one, the callbacks of the world can run on
	// many goroutines at the same time. WebAssembly always uses one.
	WorkerCount int

	// UserData is free for the application.
	UserData any

	// CreateDebugShape makes what a renderer needs for a shape, for example a
	// vertex buffer. [WorldId.Draw] calls it before it draws a shape for the
	// first time, and gives the result to [DebugDraw].DrawShape. It is optional.
	CreateDebugShape func(shapeId ShapeId) any

	// DestroyDebugShape receives what CreateDebugShape returned, when the shape
	// changes or is destroyed. It must not use the world. It is optional.
	DestroyDebugShape func(userShape any)

	// Capacity reserves memory. It is optional.
	Capacity Capacity

	internalValue int
}

// DefaultWorldDef returns the settings that fit most worlds. Gravity points
// down the y-axis.
func DefaultWorldDef() WorldDef {
	return WorldDef{
		Gravity:               Vec3{Y: -10},
		HitEventThreshold:     1,
		RestitutionThreshold:  1,
		RestitutionIterations: 2,
		ContactSpeed:          3,
		ContactHertz:          30,
		ContactDampingRatio:   10,

		// 400 meters per second, faster than the speed of sound
		MaximumLinearSpeed: 400,

		IsotropicInertiaTolerance: 0.2,
		EnableSleep:               true,
		EnableContinuous:          true,
		WorkerCount:               1,
		internalValue:             secretCookie,
	}
}

// BodyType selects how a body moves.
type BodyType int

const (
	// StaticBody does not move by itself and has no mass. An application can
	// place it.
	StaticBody BodyType = iota

	// KinematicBody moves at the velocity that the application sets. It has no
	// mass, and no contact changes its velocity.
	KinematicBody

	// DynamicBody has a mass and moves under forces and contacts.
	DynamicBody

	// BodyTypeCount is the number of body types.
	BodyTypeCount = 3
)

// BodyDef holds the settings of a new body. One definition can create many
// bodies. Start from [DefaultBodyDef], and add shapes to the body after its
// creation.
type BodyDef struct {
	Type BodyType

	// Position is the world position of the body origin. Create a body where
	// it belongs: to create it at the origin and then move it costs nearly
	// twice as much.
	Position Pos

	// Rotation is a unit quaternion.
	Rotation Quat

	// LinearVelocity is the velocity of the body origin, in meters per second.
	LinearVelocity Vec3

	// AngularVelocity is in radians per second.
	AngularVelocity Vec3

	// LinearDamping slows the body down. It makes a body move as if it floats,
	// so zero is usually best. Above 1 the effect depends on the time step.
	LinearDamping float32

	// AngularDamping slows the rotation down. Above 1 the effect depends on
	// the time step.
	AngularDamping float32

	// GravityScale multiplies the gravity on this body.
	GravityScale float32

	// SleepThreshold is the speed below which the body can sleep, in meters
	// per second.
	SleepThreshold float32

	// SafetyFactor sets when the body is fast enough to need continuous
	// collision: when it moves more than this fraction of the distance that
	// risks tunneling in one time step. The recommended range is [0.01, 0.5].
	// The default of 0.5 is the fastest.
	SafetyFactor float32

	// Name is optional and helps to debug.
	Name string

	// UserData is free for the application.
	UserData any

	// FixedRotation stops all rotation of the body.
	FixedRotation bool

	// EnableSleep lets the body sleep.
	EnableSleep bool

	// IsAwake is false for a body that starts asleep.
	IsAwake bool

	// IsBullet adds continuous collision against dynamic and kinematic bodies,
	// except other bullets. Use it sparingly: two fast bodies can still miss
	// each other. For a projectile, a ray cast or a shape cast is better.
	IsBullet bool

	// IsEnabled is false for a body that does not move and does not collide.
	IsEnabled bool

	// AllowFastRotation lifts the limit on the rotation speed. Use it only for
	// round bodies, such as wheels.
	AllowFastRotation bool

	// EnableContactRecycling reuses the contact points of a body that barely
	// moved, which saves time. It can cause ghost collisions, so turn it off
	// for a character.
	EnableContactRecycling bool

	internalValue int
}

// DefaultBodyDef returns a static body at the origin.
func DefaultBodyDef() BodyDef {
	return BodyDef{
		Type:                   StaticBody,
		Rotation:               QuatIdentity(),
		SleepThreshold:         0.05,
		SafetyFactor:           0.5,
		GravityScale:           1,
		EnableSleep:            true,
		IsAwake:                true,
		IsEnabled:              true,
		EnableContactRecycling: true,
		internalValue:          secretCookie,
	}
}

// BodyMoveEvent reports that a step moved a body.
type BodyMoveEvent struct {
	// UserData is the user data of the body.
	UserData any

	Transform WorldTransform
	BodyId    BodyId

	// FellAsleep tells that the body stopped, and that no more events come
	// until it wakes.
	FellAsleep bool
}

// BodyEvents holds the body events of the last step. The slice is valid until
// the next step.
type BodyEvents struct {
	MoveEvents []BodyMoveEvent
}

// SensorBeginTouchEvent reports that a shape entered a sensor.
type SensorBeginTouchEvent struct {
	SensorShapeId  ShapeId
	VisitorShapeId ShapeId
}

// SensorEndTouchEvent reports that a shape left a sensor. Either shape can be
// gone, so check the ids with IsValid.
type SensorEndTouchEvent struct {
	SensorShapeId  ShapeId
	VisitorShapeId ShapeId
}

// SensorEvents holds the sensor events of the last step. The slices are valid
// until the next step.
type SensorEvents struct {
	BeginEvents []SensorBeginTouchEvent

	// EndEvents also has the overlaps that ended before the step, because a
	// sensor was destroyed.
	EndEvents []SensorEndTouchEvent
}

// ContactBeginTouchEvent reports that two shapes started touching.
type ContactBeginTouchEvent struct {
	ShapeIdA ShapeId
	ShapeIdB ShapeId

	// ContactId gives the points, with [ContactId.GetData]. The contact can end
	// when the world changes, so check it with IsValid.
	ContactId ContactId
}

// ContactEndTouchEvent reports that two shapes stopped touching. A shape or
// the contact can be gone, so check the ids with IsValid.
type ContactEndTouchEvent struct {
	ShapeIdA  ShapeId
	ShapeIdB  ShapeId
	ContactId ContactId
}

// ContactHitEvent reports that two shapes hit each other faster than
// [WorldDef].HitEventThreshold.
type ContactHitEvent struct {
	ShapeIdA  ShapeId
	ShapeIdB  ShapeId
	ContactId ContactId

	// Point is halfway between the two surfaces, which can still be a little
	// apart.
	Point Pos

	// Normal points from shape A to shape B.
	Normal Vec3

	// ApproachSpeed is how fast the shapes came together, in meters per second.
	ApproachSpeed float32

	// The velocities of the bodies before the hit, at the center of mass. They
	// are zero for a static body.
	LinearVelocityA  Vec3
	AngularVelocityA Vec3
	LinearVelocityB  Vec3
	AngularVelocityB Vec3

	UserMaterialIdA uint64
	UserMaterialIdB uint64
}

// ContactEvents holds the contact events of the last step. The slices are valid
// until the next step.
type ContactEvents struct {
	BeginEvents []ContactBeginTouchEvent

	// HitEvents has the fast collisions, for example to play a sound. A shape
	// asks for them with [ShapeDef].EnableHitEvents.
	HitEvents []ContactHitEvent

	// EndEvents also has the contacts that ended before the step, because a
	// shape was destroyed.
	EndEvents []ContactEndTouchEvent
}

// ContactData describes the contact between two shapes.
type ContactData struct {
	// ContactId can follow the contact from one step to the next. Check it
	// with IsValid first, because the contact can end.
	ContactId ContactId

	ShapeIdA ShapeId
	ShapeIdB ShapeId

	// Manifolds is empty when the shapes do not touch. Do not change it. It is
	// valid until the next call that changes the world.
	Manifolds []Manifold
}

// CustomFilterCallback decides whether two shapes can collide. The shape with
// the lower id is first. The world calls it when the shapes come close, and not
// again while they stay close. It must not change the world.
type CustomFilterCallback func(shapeIdA, shapeIdB ShapeId) bool

// Filter selects which shapes collide. Two shapes collide when the mask of
// each one has a category of the other.
type Filter struct {
	// CategoryBits says what the shape is. Normally it has one bit.
	CategoryBits uint64

	// MaskBits says which categories the shape collides with.
	MaskBits uint64

	// GroupIndex wins over the mask when it is not zero and both shapes have
	// the same one. Shapes of a positive group always collide, and shapes of a
	// negative group never do. Give the parts of a ragdoll one negative group
	// so that they do not collide with each other.
	GroupIndex int
}

// DefaultFilter returns a filter that collides with everything.
func DefaultFilter() Filter {
	return Filter{CategoryBits: DefaultCategoryBits, MaskBits: DefaultMaskBits}
}

// QueryFilter selects which shapes a query finds. For example, the ray of a
// projectile can hit players and walls but not debris. The mask of the shape
// must also accept the category of the query.
type QueryFilter struct {
	// CategoryBits says what the query is. Normally it has one bit.
	CategoryBits uint64

	// MaskBits says which categories the query finds.
	MaskBits uint64

	// Id and Name label the query in a recording. Both are optional.
	Id   uint64
	Name string
}

// DefaultQueryFilter returns a filter that finds everything.
func DefaultQueryFilter() QueryFilter {
	return QueryFilter{CategoryBits: DefaultCategoryBits, MaskBits: DefaultMaskBits}
}

// SurfaceMaterial holds the surface properties of a shape, or of one triangle
// of a mesh or a height field.
type SurfaceMaterial struct {
	// Friction is the Coulomb friction coefficient, usually in [0, 1].
	Friction float32

	// Restitution is how much of the speed a bounce keeps, usually in [0, 1].
	Restitution float32

	// RollingResistance slows a rolling sphere or capsule, usually in [0, 1].
	// Other shapes ignore it.
	RollingResistance float32

	// TangentVelocity moves the surface, as on a conveyor belt. It is local to
	// the shape.
	TangentVelocity Vec3

	// UserMaterialId is free for the application. Query results and the
	// friction and restitution callbacks receive it.
	UserMaterialId uint64

	// CustomColor is the color for debug draw. Zero lets the package choose one
	// from the state of the body.
	CustomColor HexColor
}

// DefaultSurfaceMaterial returns a material with some friction and no bounce.
func DefaultSurfaceMaterial() SurfaceMaterial {
	return SurfaceMaterial{Friction: 0.6}
}

// ShapeType is the kind of geometry of a shape.
type ShapeType int

const (
	// CapsuleShape is an extruded sphere.
	CapsuleShape ShapeType = iota

	// CompoundShape is a baked group of spheres, capsules, hulls and meshes.
	CompoundShape

	// HeightShape is a height field, useful for terrain.
	HeightShape

	// HullShape is a convex hull.
	HullShape

	// MeshShape is a triangle mesh.
	MeshShape

	// SphereShape is a sphere with an offset.
	SphereShape

	// ShapeTypeCount is the number of shape types.
	ShapeTypeCount = 6
)

// ShapeDef holds the settings of a new shape. One definition can create many
// shapes. Start from [DefaultShapeDef].
type ShapeDef struct {
	// Name is optional and helps to debug.
	Name string

	// UserData is free for the application.
	UserData any

	// Materials holds the materials that the triangles of a mesh or a height
	// field select. A single entry replaces BaseMaterial.
	Materials []SurfaceMaterial

	// BaseMaterial is the material of the whole shape. A compound ignores it.
	BaseMaterial SurfaceMaterial

	// Density is in kilograms per cubic meter.
	Density float32

	// ExplosionScale multiplies the impulse of an explosion.
	ExplosionScale float32

	Filter Filter

	// EnableCustomFiltering calls the custom filter of the world for this
	// shape. One of the two shapes is enough.
	EnableCustomFiltering bool

	// IsSensor makes a shape that reports overlaps and never collides. It has
	// no continuous collision, and it still adds to the mass of the body. It
	// reports nothing until EnableSensorEvents is set. A query of the world
	// also finds a sensor, unless its filter skips it.
	IsSensor bool

	// EnableSensorEvents reports overlaps between this shape and a sensor.
	// Both shapes need it. Only a convex shape can visit a sensor.
	EnableSensorEvents bool

	// EnableContactEvents reports when this shape starts and stops touching
	// another one. It needs a kinematic or dynamic body.
	EnableContactEvents bool

	// EnableHitEvents reports fast collisions. It needs a kinematic or dynamic
	// body. See WorldDef.HitEventThreshold.
	EnableHitEvents bool

	// EnablePreSolveEvents calls the pre-solve callback of the world for this
	// shape. It is expensive, and it needs a dynamic body.
	EnablePreSolveEvents bool

	// InvokeContactCreation looks for contacts of a new static shape in the
	// next time step. Turn it off to create many static shapes faster. Other
	// bodies always look for contacts.
	InvokeContactCreation bool

	// UpdateBodyMass adds the shape to the mass of the body. When it is off,
	// compute the mass of the body before the next time step.
	UpdateBodyMass bool

	// EnableSpeculativeContact creates contacts before the shapes touch. Turn
	// it off to get fewer ghost collisions between a hull and a triangle, at
	// the cost of continuous collision under rotation. Experimental.
	EnableSpeculativeContact bool

	internalValue int
}

// DefaultShapeDef returns a solid shape with the density of water.
func DefaultShapeDef() ShapeDef {
	return ShapeDef{
		BaseMaterial:             DefaultSurfaceMaterial(),
		Density:                  1000,
		ExplosionScale:           1,
		Filter:                   DefaultFilter(),
		UpdateBodyMass:           true,
		InvokeContactCreation:    true,
		EnableSpeculativeContact: true,
		internalValue:            secretCookie,
	}
}

// JointType is the type of a joint.
type JointType int

// The numbers are those of the reference.
const (
	ParallelJoint   JointType = 0
	DistanceJoint   JointType = 1
	FilterJoint     JointType = 2
	MotorJoint      JointType = 3
	PrismaticJoint  JointType = 4
	RevoluteJoint   JointType = 5
	SphericalJoint  JointType = 6
	WeldJoint       JointType = 7
	WheelJoint      JointType = 8
	MoverJoint      JointType = 9
	PogoJoint       JointType = 10
	MotionLockJoint JointType = 11
	TireJoint       JointType = 12
)

// JointDef holds what the definitions of all the joints share.
//
// A joint connects a frame on body A with a frame on body B. A frame has a
// position, which is the anchor, and a rotation, which gives the axes of the
// joint. With frames, the bodies can start a little apart from what the joint
// wants.
type JointDef struct {
	// UserData is for the application. The package does not read it.
	UserData any

	// The two bodies. At least one of them must be dynamic for the joint to do
	// anything.
	BodyIdA BodyId
	BodyIdB BodyId

	// The frames of the joint, each in the local space of its body.
	LocalFrameA Transform
	LocalFrameB Transform

	// The force, in newtons, and the torque, in newton-meters, that make a
	// joint event. An application can destroy the joint then, so that it
	// breaks.
	ForceThreshold  float32
	TorqueThreshold float32

	// ConstraintHertz and ConstraintDampingRatio say how stiff the solver keeps
	// the joint. Change them only when a joint needs it.
	ConstraintHertz        float32
	ConstraintDampingRatio float32

	// DrawScale is the size of the joint in debug draw.
	DrawScale float32

	// CollideConnected lets the two bodies collide with each other.
	CollideConnected bool

	internalValue int
}

func defaultJointDef() JointDef {
	return JointDef{
		LocalFrameA:            Transform{Q: QuatIdentity()},
		LocalFrameB:            Transform{Q: QuatIdentity()},
		ForceThreshold:         math.MaxFloat32,
		TorqueThreshold:        math.MaxFloat32,
		ConstraintHertz:        60,
		ConstraintDampingRatio: 2,
		DrawScale:              1,
		internalValue:          secretCookie,
	}
}

// FilterJointDef defines a joint that only keeps two bodies from colliding.
type FilterJointDef struct {
	JointDef
}

// DefaultFilterJointDef returns a filter joint without bodies.
func DefaultFilterJointDef() FilterJointDef { return FilterJointDef{JointDef: defaultJointDef()} }

// DistanceJointDef defines a joint that keeps two anchors at a distance. It is
// good for rods, ropes and springs.
type DistanceJointDef struct {
	JointDef

	// Length is the rest length, in meters.
	Length float32

	// EnableSpring makes the joint soft. Without it the joint is rigid, and the
	// limit and the motor do nothing.
	EnableSpring bool

	// LowerSpringForce is how hard the spring can pull, as a negative number,
	// and UpperSpringForce is how hard it can push. Both are in newtons.
	LowerSpringForce float32
	UpperSpringForce float32

	// Hertz is the stiffness of the spring, in cycles per second.
	Hertz float32

	// DampingRatio is the damping of the spring. At 1 it does not swing.
	DampingRatio float32

	// EnableLimit keeps the length from MinLength to MaxLength.
	EnableLimit bool
	MinLength   float32
	MaxLength   float32

	// EnableMotor drives the length at MotorSpeed, in meters per second, with
	// at most MaxMotorForce, in newtons.
	EnableMotor   bool
	MaxMotorForce float32
	MotorSpeed    float32
}

// DefaultDistanceJointDef returns a rigid rod of one meter.
func DefaultDistanceJointDef() DistanceJointDef {
	return DistanceJointDef{
		JointDef:         defaultJointDef(),
		Length:           1,
		LowerSpringForce: -math.MaxFloat32,
		UpperSpringForce: math.MaxFloat32,
		MaxLength:        Huge,
	}
}

// PrismaticJointDef defines a slider. Body B moves along the x axis of frame
// A, and does not turn. The translation is zero where the anchors meet.
type PrismaticJointDef struct {
	JointDef

	// EnableSpring pulls body B to TargetTranslation, in meters.
	EnableSpring bool

	// Hertz is the stiffness of the spring, in cycles per second.
	Hertz float32

	// DampingRatio is the damping of the spring. At 1 it does not swing.
	DampingRatio      float32
	TargetTranslation float32

	// EnableLimit keeps the translation from LowerTranslation to
	// UpperTranslation, in meters.
	EnableLimit      bool
	LowerTranslation float32
	UpperTranslation float32

	// EnableMotor drives body B at MotorSpeed, in meters per second, with at
	// most MaxMotorForce, in newtons.
	EnableMotor   bool
	MaxMotorForce float32
	MotorSpeed    float32
}

// DefaultPrismaticJointDef returns a slider without a spring, a limit or a
// motor.
func DefaultPrismaticJointDef() PrismaticJointDef {
	return PrismaticJointDef{JointDef: defaultJointDef()}
}

// RevoluteJointDef defines a hinge. Body B turns about the z axis of frame A,
// and the angle is zero where the frames meet.
type RevoluteJointDef struct {
	JointDef

	// TargetAngle is the angle that the spring wants, in radians.
	TargetAngle float32

	// EnableSpring turns body B to TargetAngle.
	EnableSpring bool

	// Hertz is the stiffness of the spring, in cycles per second.
	Hertz float32

	// DampingRatio is the damping of the spring. At 1 it does not swing.
	DampingRatio float32

	// MaxSpringTorque is the largest torque of the spring, in newton-meters.
	MaxSpringTorque float32

	// EnableLimit keeps the angle from LowerAngle to UpperAngle, in radians.
	// They stay a little inside a half turn on each side.
	EnableLimit bool
	LowerAngle  float32
	UpperAngle  float32

	// EnableMotor drives the angle at MotorSpeed, in radians per second, with
	// at most MaxMotorTorque, in newton-meters.
	EnableMotor    bool
	MaxMotorTorque float32
	MotorSpeed     float32
}

// DefaultRevoluteJointDef returns a hinge without a spring, a limit or a
// motor.
func DefaultRevoluteJointDef() RevoluteJointDef {
	return RevoluteJointDef{JointDef: defaultJointDef(), MaxSpringTorque: math.MaxFloat32}
}

// SphericalJointDef defines a ball in a socket. The anchors stay together, and
// body B can turn in every direction.
type SphericalJointDef struct {
	JointDef

	// EnableSpring turns body B to TargetRotation.
	EnableSpring bool

	// Hertz is the stiffness of the spring, in cycles per second.
	Hertz float32

	// DampingRatio is the damping of the spring. At 1 it does not swing.
	DampingRatio float32

	// TargetRotation is the rotation of frame B relative to frame A that the
	// spring wants.
	TargetRotation Quat

	// EnableConeLimit keeps the angle between the two z axes below ConeAngle,
	// in radians, from 0 to pi/2.
	EnableConeLimit bool
	ConeAngle       float32

	// EnableTwistLimit keeps the rotation about the z axis of frame B from
	// LowerTwistAngle to UpperTwistAngle, in radians.
	EnableTwistLimit bool
	LowerTwistAngle  float32
	UpperTwistAngle  float32

	// EnableMotor turns body B at MotorVelocity, in radians per second, with at
	// most MaxMotorTorque, in newton-meters. The velocity is in frame A.
	EnableMotor    bool
	MaxMotorTorque float32
	MotorVelocity  Vec3
}

// DefaultSphericalJointDef returns a ball in a socket without a spring, a
// limit or a motor.
func DefaultSphericalJointDef() SphericalJointDef {
	return SphericalJointDef{JointDef: defaultJointDef(), TargetRotation: QuatIdentity()}
}

// WeldJointDef defines a joint that holds two bodies together.
type WeldJointDef struct {
	JointDef

	// LinearHertz and AngularHertz are the stiffness of the two parts, in
	// cycles per second. Zero is the stiffest.
	LinearHertz  float32
	AngularHertz float32

	// The damping of the two parts. At 1 they do not swing.
	LinearDampingRatio  float32
	AngularDampingRatio float32
}

// DefaultWeldJointDef returns the stiffest weld.
func DefaultWeldJointDef() WeldJointDef { return WeldJointDef{JointDef: defaultJointDef()} }

// MotorJointDef defines a joint that drives body B relative to body A. Each of
// its four parts is off while its largest force or torque is zero, so set at
// least one of them.
type MotorJointDef struct {
	JointDef

	// LinearVelocity is the velocity of anchor B relative to anchor A, in
	// meters per second and in world space. MaxVelocityForce is in newtons.
	LinearVelocity   Vec3
	MaxVelocityForce float32

	// AngularVelocity is in radians per second and in world space.
	// MaxVelocityTorque is in newton-meters.
	AngularVelocity   Vec3
	MaxVelocityTorque float32

	// A spring pulls anchor B to anchor A. LinearHertz is its stiffness, in
	// cycles per second, and at a LinearDampingRatio of 1 it does not swing.
	LinearHertz        float32
	LinearDampingRatio float32
	MaxSpringForce     float32

	// Another spring turns frame B to frame A.
	AngularHertz        float32
	AngularDampingRatio float32
	MaxSpringTorque     float32
}

// DefaultMotorJointDef returns a motor that does nothing yet.
func DefaultMotorJointDef() MotorJointDef { return MotorJointDef{JointDef: defaultJointDef()} }

// ParallelJointDef defines a spring that keeps the z axes of the two frames
// parallel. Use it to keep a body upright.
type ParallelJointDef struct {
	JointDef

	// Hertz is the stiffness of the spring, in cycles per second.
	Hertz float32

	// DampingRatio is the damping of the spring. At 1 it does not swing.
	DampingRatio float32

	// MaxTorque is the largest torque of the spring, in newton-meters.
	MaxTorque float32
}

// DefaultParallelJointDef returns a spring of one cycle per second that does
// not swing.
func DefaultParallelJointDef() ParallelJointDef {
	return ParallelJointDef{JointDef: defaultJointDef(), Hertz: 1, DampingRatio: 1, MaxTorque: math.MaxFloat32}
}

// MotionLockJointDef defines a joint that keeps body B on a plane, on a line or
// at a point. With LockLinearZ and LockAngularXY, body B moves as in a 2D game.
// The axes are those of frame A.
type MotionLockJointDef struct {
	JointDef

	// Each of these keeps anchor B at zero on one axis.
	LockLinearX bool
	LockLinearY bool
	LockLinearZ bool

	// LockAngularXY lets body B turn about the z axis only.
	LockAngularXY bool
}

// DefaultMotionLockJointDef returns a joint that locks nothing yet.
func DefaultMotionLockJointDef() MotionLockJointDef {
	return MotionLockJointDef{JointDef: defaultJointDef()}
}

// WheelJointDef defines a wheel. Body A is the chassis and body B is the wheel.
//
// The wheel moves on the x axis of frame A, which is the suspension. It spins
// about the z axis of frame B. It can also steer, about the x axis of frame A.
type WheelJointDef struct {
	JointDef

	// EnableSuspensionSpring pulls the wheel to where the anchors meet.
	// SuspensionHertz is the stiffness, in cycles per second, and at a
	// SuspensionDampingRatio of 1 the spring does not swing.
	EnableSuspensionSpring bool
	SuspensionHertz        float32
	SuspensionDampingRatio float32

	// EnableSuspensionLimit keeps the wheel from LowerSuspensionLimit to
	// UpperSuspensionLimit on the x axis, in meters.
	EnableSuspensionLimit bool
	LowerSuspensionLimit  float32
	UpperSuspensionLimit  float32

	// EnableSpinMotor spins the wheel at SpinSpeed, in radians per second, with
	// at most MaxSpinTorque, in newton-meters.
	EnableSpinMotor bool
	MaxSpinTorque   float32
	SpinSpeed       float32

	// EnableSteering lets the wheel steer. A spring turns it to
	// TargetSteeringAngle, in radians, with at most MaxSteeringTorque, in
	// newton-meters. Without it the wheel points forward.
	EnableSteering       bool
	SteeringHertz        float32
	SteeringDampingRatio float32
	TargetSteeringAngle  float32
	MaxSteeringTorque    float32

	// EnableSteeringLimit keeps the steering angle from LowerSteeringLimit to
	// UpperSteeringLimit, in radians.
	EnableSteeringLimit bool
	LowerSteeringLimit  float32
	UpperSteeringLimit  float32
}

// DefaultWheelJointDef returns a wheel with a soft suspension, and without a
// motor or steering.
func DefaultWheelJointDef() WheelJointDef {
	return WheelJointDef{
		JointDef:               defaultJointDef(),
		EnableSuspensionSpring: true,
		SuspensionHertz:        1,
		SuspensionDampingRatio: 0.7,
		SteeringHertz:          1,
		SteeringDampingRatio:   0.7,
	}
}

// MoverJointDef defines a joint that walks a character. It drives body B
// relative to body A, in the xz plane of frame B. Use a pogo joint for the y
// axis, and a fixed rotation to keep the character upright.
type MoverJointDef struct {
	JointDef

	// LinearVelocity is the velocity of body B relative to body A, in meters per
	// second and in world space.
	LinearVelocity Vec3

	// MaxForce is the largest force, in newtons. The joint is off while it is
	// zero.
	MaxForce float32
}

// DefaultMoverJointDef returns a mover that does nothing yet.
func DefaultMoverJointDef() MoverJointDef { return MoverJointDef{JointDef: defaultJointDef()} }

// PogoJointDef defines a spring that holds a character above the ground. Body A
// is the ground, and anchor A is the point where the character stands. The y
// axis of frame B is the axis of the pogo.
//
// A game finds the ground again in each frame. It can keep one joint, or make a
// new one with the Impulse and the Velocity of the old one.
type PogoJointDef struct {
	JointDef

	// Normal is the normal of the ground, with a length of one. It is in world
	// space.
	Normal Vec3

	// Hertz is the stiffness of the spring, in cycles per second. The joint is
	// off while it is zero.
	Hertz float32

	// DampingRatio is the damping of the spring. At 1 it does not swing.
	DampingRatio float32

	// RestLength is the length that the spring wants, in meters.
	RestLength float32

	// MaxTensionForce is how hard the spring pulls the character down to the
	// ground, and MaxCompressionForce is how hard it pushes up. Both are in
	// newtons.
	MaxTensionForce     float32
	MaxCompressionForce float32

	// Impulse and Velocity go on from an old joint. See
	// [PogoJointId.GetImpulse] and [PogoJointId.GetCurrentSpeed].
	Impulse  float32
	Velocity float32
}

// DefaultPogoJointDef returns a pogo on a flat ground. It does nothing until it
// has a Hertz and a largest force.
func DefaultPogoJointDef() PogoJointDef {
	return PogoJointDef{JointDef: defaultJointDef(), Normal: Vec3AxisY()}
}

// TireJointDef defines a wheel of a vehicle that has no body of its own. Body A
// is the ground, and body B is the vehicle. Anchor A is the contact point.
// Anchor B is where the suspension starts on the vehicle. The x axis of frame B
// points up along the suspension, and its z axis is the axle.
//
// A [WheelJointDef] gives a wheel with a body. A tire needs no body, but the
// game must find the contact point. The functions of a tire can still change in
// a later version.
type TireJointDef struct {
	JointDef

	// Normal is the normal of the contact, with a length of one. It is in world
	// space.
	Normal Vec3

	// Radius is the radius of the wheel, and HalfWidth is half of its width. Both
	// are in meters.
	Radius    float32
	HalfWidth float32

	// MaxSuspensionLength is the length of the suspension in the air, in meters.
	// The spring wants RestLength. A longer RestLength makes a spring that pushes
	// from the start.
	MaxSuspensionLength float32
	RestLength          float32

	// SuspensionHertz is the stiffness of the suspension, in cycles per second.
	// SuspensionDampingRatio is the damping while it gets longer, and
	// BumpDampingRatio while it gets shorter. MaxSuspensionForce is in newtons.
	SuspensionHertz        float32
	SuspensionDampingRatio float32
	BumpDampingRatio       float32
	MaxSuspensionForce     float32

	// BumpStopHertz is the stiffness of the stop at the end of the suspension.
	// With zero, the stop is as stiff as a contact.
	BumpStopHertz        float32
	BumpStopDampingRatio float32

	// LateralFriction is the grip to the side, and RollingFriction is the grip
	// for the brakes.
	LateralFriction float32
	RollingFriction float32

	// RollingResistance slows the tire. It is a part of the suspension force.
	RollingResistance float32

	// BrakeForce is the force of the brakes, in newtons.
	BrakeForce float32

	// TireForceHeight moves the friction up from the ground, in meters. A vehicle
	// turns over less easily then.
	TireForceHeight float32

	// These go on from an old joint that this one replaces, in newton-seconds.
	SuspensionImpulse float32
	StopImpulse       float32
	LateralImpulse    float32
	RollingImpulse    float32
}

// DefaultTireJointDef returns a tire with a radius of half a meter, on a flat
// ground and without brakes.
func DefaultTireJointDef() TireJointDef {
	return TireJointDef{
		JointDef:               defaultJointDef(),
		Normal:                 Vec3AxisY(),
		Radius:                 0.5,
		MaxSuspensionLength:    0.1,
		RestLength:             0.1,
		SuspensionHertz:        2,
		SuspensionDampingRatio: 0.5,
		BumpDampingRatio:       0.5,
		MaxSuspensionForce:     math.MaxFloat32,
		BumpStopDampingRatio:   1,
		LateralFriction:        0.8,
		RollingFriction:        0.8,
		RollingResistance:      0.02,
	}
}

// JointEvent reports that the force or the torque of a joint passed a
// threshold.
type JointEvent struct {
	JointId JointId

	// UserData is the user data of the joint.
	UserData any
}

// JointEvents holds the joint events of the last step. The slice is valid
// until the next step.
type JointEvents struct {
	JointEvents []JointEvent
}
