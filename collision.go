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
