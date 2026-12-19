package b3

// ComputeCapsuleMass returns the mass, the center of mass and the inertia of
// a capsule.
func ComputeCapsuleMass(shape *Capsule, density float32) MassData {
	c1, c2, r := shape.Center1, shape.Center2, shape.Radius

	// Cylinder
	cylinderHeight := c1.Distance(c2)
	cylinderVolume := float32(Pi * r * r * cylinderHeight)
	cylinderMass := float32(cylinderVolume * density)

	// Sphere
	sphereVolume := float32(fourThirds * Pi * r * r * r)
	sphereMass := float32(sphereVolume * density)

	// Local accumulated inertia
	inertia := AddMM(cylinderInertia(cylinderMass, r, cylinderHeight), sphereInertia(sphereMass, r))

	steiner := float32(0.125 * sphereMass * (float32(3*r) + float32(2*cylinderHeight)) * cylinderHeight)
	inertia.Cx.X += steiner
	inertia.Cz.Z += steiner

	// Align capsule axis with chosen up-axis
	rotation := Mat3Identity()
	if cylinderHeight*cylinderHeight > scalarTiny {
		direction := c2.Sub(c1).Normalize()
		rotation = MakeMatrixFromQuat(ComputeQuatBetweenUnitVectors(Vec3AxisY(), direction))
	}

	return MassData{
		Mass:   sphereMass + cylinderMass,
		Center: c1.Add(c2).Mul(0.5),
		// Rotate the central inertia into the shape frame
		Inertia: MulMM(rotation, MulMM(inertia, Transpose(rotation))),
	}
}

// ComputeCapsuleAABB returns the bounding box of a moved capsule.
func ComputeCapsuleAABB(shape *Capsule, transform Transform) AABB {
	center1 := TransformPoint(transform, shape.Center1)
	center2 := TransformPoint(transform, shape.Center2)
	return AABBInflate(AABB{LowerBound: Min(center1, center2), UpperBound: Max(center1, center2)}, shape.Radius)
}

// computeSweptCapsuleAABB returns a box around a capsule at two transforms.
func computeSweptCapsuleAABB(shape *Capsule, xf1, xf2 Transform) AABB {
	a := TransformPoint(xf1, shape.Center1)
	b := TransformPoint(xf1, shape.Center2)
	c := TransformPoint(xf2, shape.Center1)
	d := TransformPoint(xf2, shape.Center2)
	return AABBInflate(AABB{LowerBound: Min(Min(a, b), Min(c, d)), UpperBound: Max(Max(a, b), Max(c, d))}, shape.Radius)
}

// RayCastCapsule casts a ray against a solid capsule. A ray that starts
// inside hits at its origin, with a zero normal. It panics when the ray is
// not valid.
//
// Precision Improvements for Ray / Sphere Intersection - Ray Tracing Gems 2019
// http://www.codercorner.com/blog/?p=321
func RayCastCapsule(shape *Capsule, input *RayCastInput) CastOutput {
	if !IsValidRay(input) {
		panic("box3d: RayCastCapsule needs a valid ray")
	}

	c1, c2, r := shape.Center1, shape.Center2, shape.Radius
	rr := float32(r * r)
	d := c2.Sub(c1)

	// Fall back to sphere if the capsule is short
	const tol = 0.01 * LinearSlop
	lengthSquared := d.LenSq()
	if lengthSquared < tol*tol {
		return RayCastSphere(&Sphere{Center: c1.Add(c2).Mul(0.5), Radius: r}, input)
	}

	// Vector from first center to ray origin.
	s := input.Origin.Sub(c1)

	// Capsule axis
	length := sqrt(lengthSquared)
	axis := d.Mul(1 / length)

	// Project ray origin onto capsule axis.
	u := s.Dot(axis)

	// Closest point on infinite capsule axis, relative to c1.
	c := axis.Mul(u)

	// Vector from closest point to ray origin
	sc := s.Sub(c)

	// Squared distance from ray origin to capsule axis
	sc2 := sc.LenSq()

	// Is the ray origin within the infinite cylinder along the capsule axis?
	if sc2 < rr {
		// The closest point on the bounded capsule segment, relative to c1.
		cp := axis.Mul(ClampFloat(u, 0, length))

		// Is the ray origin within the capsule?
		if s.Sub(cp).LenSq() < rr {
			return CastOutput{Point: input.Origin, Hit: true}
		}

		// The ray can hit an endcap.
		return RayCastSphere(&Sphere{Center: c1.Add(cp), Radius: r}, input)
	}

	// Ray axis. A zero length ray reaching here starts outside the capsule, so it misses.
	// Same zero length convention as RayCastSphere.
	dr := input.Translation
	rayLength, rayAxis := GetLengthAndNormalize(dr)
	if rayLength == 0 {
		return CastOutput{}
	}

	// Barycentric coordinate of ray end point.
	v := u + float32(input.MaxFraction*dr.Dot(axis))

	// Early out: does the projected ray fall outside the capsule?
	if (u < -r && v < -r) || (length+r < u && length+r < v) {
		return CastOutput{}
	}

	// Compute the closest point between the ray segment and the capsule segment.
	// See Real-Time Collision Detection, section 5.1.9

	// Closest point on capsule : a1 = segment unit axis, t1 = unknown fraction
	// p1 = t1 * a1

	// Closest point on ray : a2 = ray unit axis, t2 = unknown fraction
	// p2 = s + t2 * a2

	// Closest point perpendicularity conditions.
	// dot(p2 - p1, a1) = 0
	// dot(p2 - p1, a2) = 0

	// Group : a12 = dot(a1, a2), sa1 = dot(s, a1), sa2 = dot(s, a2)
	// t1       - a12 * t2 = sa1
	// a12 * t1 -       t2 = sa2

	// Solve with Cramer's rule. The signs of the numerator and denominator are
	// flipped to give a positive determinant.
	// det = 1 - a12 * a12
	// t1 = (sa1 - a12 * sa2) / det
	// t2 = (a12 * sa1 - sa2) / det

	a1, a2 := axis, rayAxis
	a12 := a1.Dot(a2)

	// Ray distance to the near intersection with the infinite cylinder. Length units.
	var tr float32

	det := 1 - float32(a12*a12)
	if det < scalarEpsilon {
		// Solve the 2D problem of ray versus circle starting at the ray origin, where the circle is
		// the axial view of the infinite capsule cylinder. This works well when the ray origin is
		// not too far from the capsule axis.

		// Instead of a cross product, subtract the parallel part to get a perpendicular vector. Non-dimensional.
		perp := MulSub(a2, a12, a1)
		perp2 := perp.LenSq()

		// Project the vector from the axis to the origin onto the perpendicular vector. beta has length units.
		beta := sc.Dot(perp)

		// Setup quadratic root finder.
		gamma := sc2 - rr

		// Discriminant
		disc := float32(beta*beta) - float32(perp2*gamma)

		// Casting away from the axis, or the perpendicular gap never closes to the radius.
		if beta >= 0 || disc < 0 {
			return CastOutput{}
		}

		// Quadratic near root. Expressed in an alternate form to avoid the (-beta - sqrt) cancellation as
		// the ray nears parallel.
		tr = gamma / (-beta + sqrt(disc))
	} else {
		// Ray and capsules axes are not parallel.

		// Closest points between the infinite ray and the infinite capsule axis.
		invDet := 1 / det
		sa1 := u
		sa2 := s.Dot(a2)

		t1 := float32((sa1 - float32(a12*sa2)) * invDet)
		t2 := float32((float32(a12*sa1) - sa2) * invDet)

		// Closest points
		p1 := a1.Mul(t1)
		p2 := MulAdd(s, t2, a2)

		// Vector from closest point on infinite capsule to infinite ray.
		g := p2.Sub(p1)

		g2 := g.LenSq()
		if g2 > rr {
			// Early out: closest point on infinite ray is outside infinite cylinder.
			return CastOutput{}
		}

		// Intersect the infinite ray with the infinite cylinder. Like ray versus sphere this is done
		// relative to the closest point to avoid round-off errors. Length units, not a fraction.
		// https://en.wikipedia.org/wiki/Line-cylinder_intersection
		h := sqrt(float32((rr - g2) * invDet))

		tr = t2 - h
	}

	// Outside ray?
	if tr < 0 || input.MaxFraction*rayLength < tr {
		return CastOutput{}
	}

	// The corresponding distance on the capsule axis. Length units.
	tc := u + float32(tr*a12)

	// Outside c1 end?
	if tc < 0 {
		return RayCastSphere(&Sphere{Center: c1, Radius: r}, input)
	}

	// Outside c2 end?
	if length < tc {
		return RayCastSphere(&Sphere{Center: c2, Radius: r}, input)
	}

	// Hit point on capsule side, relative to c1.
	p := MulAdd(s, tr, rayAxis)

	return CastOutput{
		Point:    c1.Add(p),
		Normal:   MulSub(p, tc, axis).Normalize(),
		Fraction: ClampFloat(tr/rayLength, 0, input.MaxFraction),
		Hit:      true,
	}
}

// collideMoverAndCapsule returns the plane that keeps a mover out of a
// capsule, or false when the two are apart.
func collideMoverAndCapsule(shape, mover *Capsule) (PlaneResult, bool) {
	approach := SegmentDistance(shape.Center1, shape.Center2, mover.Center1, mover.Center2)
	return moverPlane(approach.Point1, approach.Point2, mover.Radius+shape.Radius, mover)
}

func (c *Capsule) proxy() ShapeProxy {
	return ShapeProxy{Points: []Vec3{c.Center1, c.Center2}, Radius: c.Radius}
}

// OverlapCapsule reports whether a moved capsule overlaps a proxy.
func OverlapCapsule(shape *Capsule, shapeTransform Transform, proxy *ShapeProxy) bool {
	return shape.proxy().overlaps(shapeTransform, proxy)
}

// ShapeCastCapsule casts a shape against a capsule. A cast that starts inside hits
// at a fraction of zero, with a zero normal.
func ShapeCastCapsule(shape *Capsule, input *ShapeCastInput) CastOutput {
	return shape.proxy().cast(input)
}
