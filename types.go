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

	// UserData is free for the application.
	UserData any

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

	// CustomColor is a 0xRRGGBB color for debug draw. Zero means no color.
	CustomColor uint32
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
	// reports nothing until EnableSensorEvents is set.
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
