package b3

import "math"

// AABB is an axis-aligned bounding box.
type AABB struct {
	LowerBound Vec3
	UpperBound Vec3
}

// MakeAABB returns the box around a set of points, padded by radius on every
// side. It panics when there is no point.
func MakeAABB(points []Vec3, radius float32) AABB {
	if len(points) == 0 {
		panic("box3d: MakeAABB needs a point")
	}
	a := AABB{LowerBound: points[0], UpperBound: points[0]}
	for _, p := range points[1:] {
		a = aabbAddPoint(a, p)
	}
	return AABBInflate(a, radius)
}

// IsValidAABB reports whether a is finite and not inverted. A flat box is
// valid.
func IsValidAABB(a AABB) bool {
	return IsValidVec3(a.LowerBound) && IsValidVec3(a.UpperBound) &&
		a.LowerBound.X <= a.UpperBound.X &&
		a.LowerBound.Y <= a.UpperBound.Y &&
		a.LowerBound.Z <= a.UpperBound.Z
}

// IsBoundedAABB reports whether a is within Huge of the origin.
func IsBoundedAABB(a AABB) bool {
	least := minElement(a.LowerBound)
	most := maxElement(a.UpperBound)
	return !(least < -Huge) && !(most > Huge)
}

// IsSaneAABB reports whether a is valid and within Huge of the origin.
func IsSaneAABB(a AABB) bool { return IsValidAABB(a) && IsBoundedAABB(a) }

// AABBContains reports whether a fully contains b. A box contains itself.
func AABBContains(a, b AABB) bool {
	if a.LowerBound.X > b.LowerBound.X || b.UpperBound.X > a.UpperBound.X {
		return false
	}
	if a.LowerBound.Y > b.LowerBound.Y || b.UpperBound.Y > a.UpperBound.Y {
		return false
	}
	if a.LowerBound.Z > b.LowerBound.Z || b.UpperBound.Z > a.UpperBound.Z {
		return false
	}
	return true
}

// AABBOverlaps reports whether a and b overlap. Boxes that only touch
// overlap.
func AABBOverlaps(a, b AABB) bool {
	// No intersection if separated along one axis
	if a.UpperBound.X < b.LowerBound.X || a.LowerBound.X > b.UpperBound.X {
		return false
	}
	if a.UpperBound.Y < b.LowerBound.Y || a.LowerBound.Y > b.UpperBound.Y {
		return false
	}
	if a.UpperBound.Z < b.LowerBound.Z || a.LowerBound.Z > b.UpperBound.Z {
		return false
	}
	return true
}

// boxesOverlap is AABBOverlaps for the trees, which keep their boxes in place.
func boxesOverlap(a, b *AABB) bool {
	return a.LowerBound.X <= b.UpperBound.X && a.LowerBound.Y <= b.UpperBound.Y && a.LowerBound.Z <= b.UpperBound.Z &&
		b.LowerBound.X <= a.UpperBound.X && b.LowerBound.Y <= a.UpperBound.Y && b.LowerBound.Z <= a.UpperBound.Z
}

// AABBArea returns the surface area of a.
func AABBArea(a AABB) float32 {
	d := a.UpperBound.Sub(a.LowerBound)
	return float32(2 * (float32(d.X*d.Y) + float32(d.Y*d.Z) + float32(d.Z*d.X)))
}

// perimeter is the surface area as the dynamic tree computes it. It adds the
// faces in another order than AABBArea, so the last bit can differ.
func perimeter(a AABB) float32 {
	d := a.UpperBound.Sub(a.LowerBound)
	return float32(2 * (float32(d.X*d.Z) + float32(d.Y*d.X) + float32(d.Z*d.Y)))
}

// AABBCenter returns the center of a.
func AABBCenter(a AABB) Vec3 { return a.UpperBound.Add(a.LowerBound).Mul(0.5) }

// AABBExtents returns the half-widths of a.
func AABBExtents(a AABB) Vec3 { return a.UpperBound.Sub(a.LowerBound).Mul(0.5) }

// AABBUnion returns the smallest box that contains a and b.
func AABBUnion(a, b AABB) AABB {
	return AABB{LowerBound: Min(a.LowerBound, b.LowerBound), UpperBound: Max(a.UpperBound, b.UpperBound)}
}

// AABBInflate returns a padded by extension on every side.
func AABBInflate(a AABB, extension float32) AABB {
	r := Vec3{X: extension, Y: extension, Z: extension}
	return AABB{LowerBound: a.LowerBound.Sub(r), UpperBound: a.UpperBound.Add(r)}
}

// clearSign is AbsFloat without a branch. It also changes negative zero, which
// makes no difference in a sum with a positive number.
func clearSign(a float32) float32 { return math.Float32frombits(math.Float32bits(a) &^ (1 << 31)) }

// AABBTransform returns a box around the box a moved by t. It can be larger
// than the box of the moved shape.
func AABBTransform(t Transform, a AABB) AABB {
	center := TransformPoint(t, AABBCenter(a))
	e, r := AABBExtents(a), MakeMatrixFromQuat(t.Q)
	extent := Vec3{
		X: float32(clearSign(r.Cx.X)*e.X) + float32(clearSign(r.Cy.X)*e.Y) + float32(clearSign(r.Cz.X)*e.Z),
		Y: float32(clearSign(r.Cx.Y)*e.X) + float32(clearSign(r.Cy.Y)*e.Y) + float32(clearSign(r.Cz.Y)*e.Z),
		Z: float32(clearSign(r.Cx.Z)*e.X) + float32(clearSign(r.Cy.Z)*e.Y) + float32(clearSign(r.Cz.Z)*e.Z),
	}
	return AABB{LowerBound: center.Sub(extent), UpperBound: center.Add(extent)}
}

// OffsetAABB returns the box a moved by origin, from local space into the
// world.
func OffsetAABB(a AABB, origin Pos) AABB {
	return AABB{LowerBound: origin.Add(a.LowerBound), UpperBound: origin.Add(a.UpperBound)}
}

// ClosestPointToAABB returns the point of a that is closest to point. A
// point inside the box returns itself.
func ClosestPointToAABB(point Vec3, a AABB) Vec3 {
	return Clamp(point, a.LowerBound, a.UpperBound)
}

func aabbAddPoint(a AABB, point Vec3) AABB {
	return AABB{LowerBound: Min(a.LowerBound, point), UpperBound: Max(a.UpperBound, point)}
}

// enlargeAABB grows a until it contains b. It reports whether a grew.
func enlargeAABB(a *AABB, b AABB) bool {
	if AABBContains(*a, b) {
		return false
	}
	// The old bound is the second operand, so that an equal bound stays as
	// it is, down to the sign of a zero.
	a.LowerBound = Min(b.LowerBound, a.LowerBound)
	a.UpperBound = Max(b.UpperBound, a.UpperBound)
	return true
}

// farthestPointOnAABB returns the corner of a that is farthest from p.
func farthestPointOnAABB(a AABB, p Vec3) Vec3 {
	farthest := func(p, lower, upper float32) float32 {
		if p-lower > upper-p {
			return lower
		}
		return upper
	}
	return Vec3{
		X: farthest(p.X, a.LowerBound.X, a.UpperBound.X),
		Y: farthest(p.Y, a.LowerBound.Y, a.UpperBound.Y),
		Z: farthest(p.Z, a.LowerBound.Z, a.UpperBound.Z),
	}
}

// rayCastAABB clips the segment p1-p2 to the box a. It returns the fractions
// of the segment where it enters and leaves the box, or false for a miss.
//
// Similar to Real-time Collision Detection, p179.
func rayCastAABB(a AABB, p1, p2 Vec3) (minFraction, maxFraction float32, hit bool) {
	// Ray direction and length
	d := p2.Sub(p1)
	rayLength := d.Len()

	// Handle degenerate ray
	if rayLength < scalarEpsilon {
		return 0, 0, AABBContains(a, AABB{LowerBound: p1, UpperBound: p1})
	}

	rayDir := d.Mul(1 / rayLength)

	// Slab method for ray-AABB intersection
	tMin, tMax := float32(0), rayLength
	if !clipToSlab(rayDir.X, p1.X, a.LowerBound.X, a.UpperBound.X, &tMin, &tMax) ||
		!clipToSlab(rayDir.Y, p1.Y, a.LowerBound.Y, a.UpperBound.Y, &tMin, &tMax) ||
		!clipToSlab(rayDir.Z, p1.Z, a.LowerBound.Z, a.UpperBound.Z, &tMin, &tMax) {
		return 0, 0, false
	}

	// Convert distances to fractions
	return ClampFloat(tMin/rayLength, 0, 1), ClampFloat(tMax/rayLength, 0, 1), true
}

// clipToSlab clips the interval [tMin, tMax] of a ray to one axis of a box.
// It reports whether anything is left.
func clipToSlab(dir, start, boxMin, boxMax float32, tMin, tMax *float32) bool {
	if AbsFloat(dir) < scalarEpsilon {
		// Ray is parallel to slab, check if ray origin is within slab
		return !(start < boxMin) && !(start > boxMax)
	}

	// Compute intersection distances
	t1 := (boxMin - start) / dir
	t2 := (boxMax - start) / dir
	if t1 > t2 {
		t1, t2 = t2, t1
	}

	*tMin = MaxFloat(*tMin, t1)
	*tMax = MinFloat(*tMax, t2)
	return !(*tMin > *tMax)
}
