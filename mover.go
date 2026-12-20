package b3

// CollisionPlane is a plane that a character mover must not cross. Make it from
// the [PlaneResult] of [WorldId.CollideMover].
type CollisionPlane struct {
	Plane Plane

	// PushLimit is how far the plane can push the mover, in meters. Use
	// math.MaxFloat32 for a wall. A small limit makes a soft plane.
	PushLimit float32

	// Push is how far the plane pushed the mover. [SolvePlanes] sets it.
	Push float32

	// ClipVelocity lets [ClipVector] use the plane. Turn it off for a soft
	// plane.
	ClipVelocity bool
}

// PlaneSolverResult is the result of [SolvePlanes].
type PlaneSolverResult struct {
	// Delta is the translation that respects the planes.
	Delta Vec3

	// IterationCount is the number of iterations used.
	IterationCount int
}

// SolvePlanes returns the translation closest to targetDelta that keeps a
// character mover out of the planes. It sets the push of each plane.
func SolvePlanes(targetDelta Vec3, planes []CollisionPlane) PlaneSolverResult {
	for i := range planes {
		planes[i].Push = 0
	}

	delta := targetDelta
	iteration := 0
	for ; iteration < 20; iteration++ {
		var totalPush float32
		for i := range planes {
			plane := &planes[i]

			// The slop prevents jitter.
			separation := planeSeparation(plane.Plane, delta) + LinearSlop

			oldPush := plane.Push
			plane.Push = ClampFloat(oldPush-separation, 0, plane.PushLimit)
			push := plane.Push - oldPush
			delta = MulAdd(delta, push, plane.Plane.Normal)
			totalPush += AbsFloat(push)
		}
		if totalPush < LinearSlop {
			break
		}
	}
	return PlaneSolverResult{Delta: delta, IterationCount: iteration}
}

// ClipVector removes from a vector the part that goes into the planes that
// pushed the mover. Use it on the velocity of a character after [SolvePlanes],
// so that the character does not gain speed against a wall.
func ClipVector(vector Vec3, planes []CollisionPlane) Vec3 {
	v := vector
	for i := range planes {
		plane := &planes[i]
		if plane.Push == 0 || !plane.ClipVelocity {
			continue
		}
		v = MulSub(v, MinFloat(0, v.Dot(plane.Plane.Normal)), plane.Plane.Normal)
	}
	return v
}
