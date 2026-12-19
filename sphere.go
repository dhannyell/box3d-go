package b3

// fourThirds is upstream 4.0f / 3.0f, the factor of the volume of a sphere.
const fourThirds float32 = 4.0 / 3.0

// ComputeSphereMass returns the mass, the center of mass and the inertia of
// a sphere.
func ComputeSphereMass(shape *Sphere, density float32) MassData {
	volume := float32(fourThirds * Pi * shape.Radius * shape.Radius * shape.Radius)
	mass := float32(volume * density)
	return MassData{Mass: mass, Center: shape.Center, Inertia: sphereInertia(mass, shape.Radius)}
}

// ComputeSphereAABB returns the bounding box of a moved sphere.
func ComputeSphereAABB(shape *Sphere, transform Transform) AABB {
	center := TransformPoint(transform, shape.Center)
	return AABBInflate(AABB{LowerBound: center, UpperBound: center}, shape.Radius)
}

// computeSweptSphereAABB returns a box around a sphere at two transforms.
func computeSweptSphereAABB(shape *Sphere, xf1, xf2 Transform) AABB {
	center1 := TransformPoint(xf1, shape.Center)
	center2 := TransformPoint(xf2, shape.Center)
	return AABBInflate(AABB{LowerBound: Min(center1, center2), UpperBound: Max(center1, center2)}, shape.Radius)
}

// RayCastSphere casts a ray against a solid sphere. A ray that starts inside
// hits at its origin, with a zero normal. It panics when the ray is not
// valid.
//
// Precision Improvements for Ray / Sphere Intersection - Ray Tracing Gems 2019
// http://www.codercorner.com/blog/?p=321
func RayCastSphere(shape *Sphere, input *RayCastInput) CastOutput {
	if !IsValidRay(input) {
		panic("box3d: RayCastSphere needs a valid ray")
	}

	p := shape.Center

	// Shift ray so sphere center is the origin
	s := input.Origin.Sub(p)

	r := shape.Radius
	rr := float32(r * r)

	// The result of a ray that does not reach the surface.
	inside := func() CastOutput {
		if s.LenSq() < rr {
			// initial overlap
			return CastOutput{Point: input.Origin, Hit: true}
		}
		return CastOutput{}
	}

	length, d := GetLengthAndNormalize(input.Translation)
	if length == 0 {
		// zero length ray
		return inside()
	}

	// Find closest point on ray to origin

	// solve: dot(s + t * d, d) = 0
	t := -s.Dot(d)

	// c is the closest point on the line to the origin
	c := MulAdd(s, t, d)

	cc := c.Dot(c)
	if cc > rr {
		// closest point is outside the sphere
		return CastOutput{}
	}

	// Pythagoras
	h := sqrt(rr - cc)

	fraction := t - h
	if fraction < 0 || input.MaxFraction*length < fraction {
		// intersection is point outside the range of the ray segment
		return inside()
	}

	hitPoint := MulAdd(s, fraction, d)

	var output CastOutput
	output.Fraction = fraction / length
	if output.Fraction > input.MaxFraction {
		output.Fraction = input.MaxFraction
	}
	output.Normal = hitPoint.Normalize()
	output.Point = MulAdd(p, shape.Radius, output.Normal)
	output.Hit = true
	return output
}

// RayCastHollowSphere casts a ray against the surface of a sphere. A ray that
// starts inside hits the far side. The fraction of the result is a distance,
// and MaxFraction limits that distance.
func RayCastHollowSphere(shape *Sphere, input *RayCastInput) CastOutput {
	p := shape.Center

	// Shift ray so sphere center is the origin
	s := input.Origin.Sub(p)
	d := input.Translation.Normalize()

	// Find closest point on ray to origin

	// solve: dot(s + t * d, d) = 0
	t := -s.Dot(d)

	// c is the closest point on the line to the origin
	c := MulAdd(s, t, d)

	cc := c.Dot(c)
	r := shape.Radius
	rr := float32(r * r)
	if cc > rr {
		// closest point is outside the sphere
		return CastOutput{}
	}

	// Pythagoras
	h := sqrt(rr - cc)

	fraction := t - h
	if fraction < 0 {
		fraction = t + h
	}
	if fraction < 0 {
		// behind the ray
		return CastOutput{}
	}
	if fraction > input.MaxFraction {
		return CastOutput{}
	}

	hitPoint := MulAdd(s, fraction, d)

	var output CastOutput
	output.Fraction = fraction
	output.Normal = hitPoint.Normalize()
	output.Point = MulAdd(p, shape.Radius, output.Normal)
	output.Hit = true
	return output
}

// collideMoverAndSphere returns the plane that keeps a mover out of a sphere,
// or false when the two are apart.
func collideMoverAndSphere(shape *Sphere, mover *Capsule) (PlaneResult, bool) {
	closest := PointToSegmentDistance(mover.Center1, mover.Center2, shape.Center)
	return moverPlane(shape.Center, closest, mover.Radius+shape.Radius, mover)
}

// moverPlane returns the plane between the closest points of a shape and of
// the axis of a mover.
func moverPlane(shapePoint, moverPoint Vec3, totalRadius float32, mover *Capsule) (PlaneResult, bool) {
	// The normal points from the shape toward the mover.
	distance, normal := GetLengthAndNormalize(moverPoint.Sub(shapePoint))
	if distance > totalRadius {
		return PlaneResult{}, false
	}

	if distance < LinearSlop {
		// Deep overlap: no direction is preferred. Push perpendicular to the
		// mover axis.
		length, axis := GetLengthAndNormalize(mover.Center2.Sub(mover.Center1))
		normal = Vec3AxisY()
		if length > LinearSlop {
			normal = Perp(axis)
		}
		distance = 0
	}

	plane := Plane{Normal: normal, Offset: totalRadius - distance}
	return PlaneResult{Plane: plane, Point: shapePoint}, true
}

func (s *Sphere) proxy() ShapeProxy {
	return ShapeProxy{Points: []Vec3{s.Center}, Radius: s.Radius}
}

// OverlapSphere reports whether a moved sphere overlaps a proxy.
func OverlapSphere(shape *Sphere, shapeTransform Transform, proxy *ShapeProxy) bool {
	return shape.proxy().overlaps(shapeTransform, proxy)
}

// ShapeCastSphere casts a shape against a sphere. A cast that starts inside hits
// at a fraction of zero, with a zero normal.
func ShapeCastSphere(shape *Sphere, input *ShapeCastInput) CastOutput {
	return shape.proxy().cast(input)
}
