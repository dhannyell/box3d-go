package b3

// This file corresponds to src/math_internal.h: the helpers of the solver
// that are not part of the public surface.

// mat2 is a 2-by-2 matrix, stored as its columns.
type mat2 struct {
	cx, cy Vec2
}

const (
	// The mix of arbitraryPerp.
	perpA float32 = 0.67
	perpB float32 = -0.42

	// Below it the exponential map uses its series.
	exponentialMapThreshold float32 = 0.018581361
)

func dot2(a, b Vec2) float32 { return float32(a.X*b.X) + float32(a.Y*b.Y) }

func length2(v Vec2) float32 { return sqrt(dot2(v, v)) }

func cross2(a, b Vec2) float32 { return float32(a.X*b.Y) - float32(a.Y*b.X) }

func add2(a, b Vec2) Vec2 { return Vec2{X: a.X + b.X, Y: a.Y + b.Y} }

func sub2(a, b Vec2) Vec2 { return Vec2{X: a.X - b.X, Y: a.Y - b.Y} }

func mulSV2(s float32, v Vec2) Vec2 { return Vec2{X: float32(s * v.X), Y: float32(s * v.Y)} }

// mulAdd2 returns a + s * b.
func mulAdd2(a Vec2, s float32, b Vec2) Vec2 { return add2(a, mulSV2(s, b)) }

// mulSub2 returns a - s * b.
func mulSub2(a Vec2, s float32, b Vec2) Vec2 { return sub2(a, mulSV2(s, b)) }

func distanceSquared2(a, b Vec2) float32 {
	d := sub2(b, a)
	return dot2(d, d)
}

func mulMV2(m mat2, a Vec2) Vec2 {
	return Vec2{
		X: float32(m.cx.X*a.X) + float32(m.cy.X*a.Y),
		Y: float32(m.cx.Y*a.X) + float32(m.cy.Y*a.Y),
	}
}

func det2(m mat2) float32 { return float32(m.cx.X*m.cy.Y) - float32(m.cx.Y*m.cy.X) }

// invert2 returns the inverse of m, or the zero matrix when m is singular.
func invert2(m mat2) mat2 {
	det := det2(m)
	if !(AbsFloat(det) > scalarTiny) {
		return mat2{}
	}

	inv := 1 / det
	return mat2{
		cx: Vec2{X: float32(inv * m.cy.Y), Y: float32(inv * -m.cx.Y)},
		cy: Vec2{X: float32(inv * -m.cy.X), Y: float32(inv * m.cx.X)},
	}
}

// solve2 solves m * x = b. It assumes that m is positive semi-definite.
func solve2(m mat2, b Vec2) Vec2 {
	det := det2(m)
	if !(det > scalarTiny) {
		return Vec2{}
	}

	inv := 1 / det
	return Vec2{
		X: float32(inv*m.cy.Y*b.X) - float32(inv*m.cy.X*b.Y),
		Y: float32(inv*-m.cx.Y*b.X) + float32(inv*m.cx.X*b.Y),
	}
}

// clampLength returns v shortened to maxLength.
func clampLength(v Vec3, maxLength float32) Vec3 {
	lengthSquared := v.LenSq()
	if lengthSquared <= maxLength*maxLength {
		return v
	}
	return v.Mul(maxLength / sqrt(lengthSquared))
}

// arbitraryPerp returns a unit vector perpendicular to the unit vector v. It
// is aligned with no axis, unlike Perp.
func arbitraryPerp(v Vec3) Vec3 {
	// At least one component of a unit vector is greater than 0.57735. That
	// component must not go into its own axis of the result.
	a, b := perpA, perpB
	var p Vec3
	if exceedsHalf(v.X) {
		p = Vec3{X: float32(a*v.Y) + float32(b*v.Z), Y: float32(-a * v.X), Z: float32(-b * v.X)}
	} else if exceedsHalf(v.Y) {
		p = Vec3{X: float32(a * v.Y), Y: float32(-a*v.X) + float32(b*v.Z), Z: float32(-b * v.Y)}
	} else {
		p = Vec3{X: float32(a * v.Z), Y: float32(b * v.Z), Z: float32(-a*v.X) - float32(b*v.Y)}
	}
	return p.Normalize()
}

// quatFromExponentialMap returns the rotation of a rotation vector: the axis
// times the angle in radians.
func quatFromExponentialMap(v Vec3) Quat {
	angle := v.Len()
	if angle < exponentialMapThreshold {
		// Taylor expansion
		scale := 0.5 + angle*angle/48
		return Quat{V: v.Mul(scale), S: ComputeCosSin(float32(0.5 * angle)).Cosine}
	}
	return MakeQuatFromAxisAngle(v.Mul(1/angle), angle)
}

// integrateRotation advances q1 by deltaRotation, the angular velocity times
// the time step, in radians.
//
//	q2 = q1 + 0.5 * omega * q1
//
// https://fgiesen.wordpress.com/2012/08/24/quaternion-differentiation/
func integrateRotation(q1 Quat, deltaRotation Vec3) Quat {
	qd := MulQuat(Quat{V: deltaRotation.Mul(0.5)}, q1)
	return NormalizeQuat(Quat{V: q1.V.Add(qd.V), S: qd.S + q1.S})
}

// deltaQuatToRotation returns the small rotation vector that carries q to
// target.
//
//	w = 2 * (target - q) * conj(q)
func deltaQuatToRotation(q, target Quat) Vec3 {
	s := q
	if DotQuat(q, target) < 0 {
		// Correct polarity
		s = NegateQuat(q)
	}
	diff := Quat{V: target.V.Sub(s.V), S: target.S - s.S}
	return MulQuat(diff, Conjugate(s)).V.Mul(2)
}

// scalarTripleProduct returns dot(a, cross(b, c)).
func scalarTripleProduct(a, b, c Vec3) float32 { return a.Dot(Cross(b, c)) }

// component returns X, Y or Z for an axis of 0, 1 or 2.
func component(v Vec3, axis int) float32 {
	switch axis {
	case 0:
		return v.X
	case 1:
		return v.Y
	}
	return v.Z
}

// majorAxis returns the index of the largest component of v.
func majorAxis(v Vec3) int {
	if v.X < v.Y {
		if v.Y < v.Z {
			return 2
		}
		return 1
	}
	if v.X < v.Z {
		return 2
	}
	return 0
}

func minElement(v Vec3) float32 { return MinFloat(v.X, MinFloat(v.Y, v.Z)) }

func maxElement(v Vec3) float32 { return MaxFloat(v.X, MaxFloat(v.Y, v.Z)) }

// blend3 returns s * a + t * b + u * c.
func blend3(s float32, a Vec3, t float32, b Vec3, u float32, c Vec3) Vec3 {
	return MulAdd(Blend2(s, a, t, b), u, c)
}

// modifiedCross is the cross product with every subtraction made an
// addition. It bounds the cross product of two extents.
func modifiedCross(a, b Vec3) Vec3 {
	return Vec3{
		X: float32(a.Y*b.Z) + float32(a.Z*b.Y),
		Y: float32(a.Z*b.X) + float32(a.X*b.Z),
		Z: float32(a.X*b.Y) + float32(a.Y*b.X),
	}
}

func makeDiagonalMatrix(a, b, c float32) Mat3 {
	return Mat3{Cx: Vec3{X: a}, Cy: Vec3{Y: b}, Cz: Vec3{Z: c}}
}

func normalizePlane(plane Plane) Plane {
	inv := 1 / plane.Normal.Len()
	return Plane{Normal: plane.Normal.Mul(inv), Offset: float32(inv * plane.Offset)}
}

func makePlaneFromNormalAndPoint(normal, point Vec3) Plane {
	return Plane{Normal: normal, Offset: normal.Dot(point)}
}

func makePlaneFromPoints(point1, point2, point3 Vec3) Plane {
	return makePlaneFromNormalAndPoint(makeNormalFromPoints(point1, point2, point3), point1)
}

func makeNormalFromPoints(point1, point2, point3 Vec3) Vec3 {
	return Cross(point2.Sub(point1), point3.Sub(point1)).Normalize()
}

// transformPlane carries a plane from the frame of t into the parent frame.
func transformPlane(t Transform, plane Plane) Plane {
	normal := RotateVector(t.Q, plane.Normal)
	return Plane{Normal: normal, Offset: plane.Offset + normal.Dot(t.P)}
}

// planeSeparation returns the signed distance of a point from a plane.
func planeSeparation(plane Plane, point Vec3) float32 {
	return plane.Normal.Dot(point) - plane.Offset
}

// signedVolume is negative if p is below the triangle v1-v2-v3.
func signedVolume(v1, v2, v3, p Vec3) float32 {
	return Cross(v2.Sub(v1), v3.Sub(v1)).Dot(p.Sub(v1))
}

func sphereInertia(mass, radius float32) Mat3 {
	i := float32(0.4 * mass * radius * radius)
	return makeDiagonalMatrix(i, i, i)
}

// cylinderInertia is the inertia of a cylinder along the y-axis.
func cylinderInertia(mass, radius, height float32) Mat3 {
	rr := float32(3 * radius * radius)
	ixx := mass * (rr + float32(height*height)) / 12
	iyy := float32(0.5 * mass * radius * radius)
	return makeDiagonalMatrix(ixx, iyy, ixx)
}

func boxInertia(mass float32, lower, upper Vec3) Mat3 {
	delta := upper.Sub(lower)
	xx, yy, zz := float32(delta.X*delta.X), float32(delta.Y*delta.Y), float32(delta.Z*delta.Z)
	return makeDiagonalMatrix(
		mass*(yy+zz)/12,
		mass*(xx+zz)/12,
		mass*(xx+yy)/12,
	)
}

// rotateInertia returns R * I * transpose(R).
func rotateInertia(q Quat, centralInertia Mat3) Mat3 {
	r := MakeMatrixFromQuat(q)
	return MulMM(r, MulMM(centralInertia, Transpose(r)))
}

func transformInertia(t Transform, centralInertia Mat3, mass float32) Mat3 {
	return AddMM(rotateInertia(t.Q, centralInertia), Steiner(mass, t.P))
}

// maxAbsRowSum bounds the eigenvalues of an inertia tensor.
//
// https://en.wikipedia.org/wiki/Gershgorin_circle_theorem
func maxAbsRowSum(m Mat3) float32 {
	a := AbsMat3(m)
	return maxElement(a.Cx.Add(a.Cy).Add(a.Cz))
}

// isWithinSegments tells whether both closest points are on their segments,
// and not only on the lines through them.
func (r *SegmentDistanceResult) isWithinSegments() bool {
	return 0 <= r.Fraction1 && r.Fraction1 <= 1 && 0 <= r.Fraction2 && r.Fraction2 <= 1
}
