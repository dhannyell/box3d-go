package b3

// ExplosionDef defines an explosion. It pushes a shape by the area that faces
// the center.
type ExplosionDef struct {
	// MaskBits says which categories the explosion pushes.
	MaskBits uint64

	// Position is the center of the explosion, in the world.
	Position Pos

	// Radius is the distance with the full impulse.
	Radius float32

	// Falloff is the distance after the radius where the impulse goes down to
	// zero.
	Falloff float32

	// ImpulsePerArea is the strength, in newton-seconds per square meter. A
	// negative value pulls the shapes to the center.
	ImpulsePerArea float32
}

// DefaultExplosionDef returns an explosion that pushes everything, but has no
// size and no strength yet.
func DefaultExplosionDef() ExplosionDef { return ExplosionDef{MaskBits: DefaultMaskBits} }

// Explode pushes the dynamic bodies around a point one time, and wakes them.
// [ShapeDef].ExplosionScale changes the push of one shape.
func (id WorldId) Explode(def *ExplosionDef) {
	if !IsValidVec3(def.Position) {
		panic("box3d: ExplosionDef.Position is not valid")
	}
	if !isValidNonNegative(def.Radius) {
		panic("box3d: ExplosionDef.Radius is negative or not valid")
	}
	if !isValidNonNegative(def.Falloff) {
		panic("box3d: ExplosionDef.Falloff is negative or not valid")
	}
	if !IsValidFloat(def.ImpulsePerArea) {
		panic("box3d: ExplosionDef.ImpulsePerArea is not valid")
	}

	w := getWorldFromId(id).mustBeUnlocked()
	w.record(opWorldExplode, &id, def)
	extent := def.Radius + def.Falloff
	corner := Vec3{X: extent, Y: extent, Z: extent}
	aabb := OffsetAABB(AABB{LowerBound: Neg(corner), UpperBound: corner}, def.Position)
	w.broadPhase.trees[DynamicBody].Query(aabb, def.MaskBits, false, func(_ int, shapeId uint64) bool {
		w.explodeShape(&w.shapes[shapeId], def)
		return true
	})
}

func (w *world) explodeShape(s *shape, def *ExplosionDef) {
	if s.explosionScale == 0 || !s.isConvex() {
		return
	}
	b := &w.bodies[s.bodyId]
	transform := w.bodySim(b).transform

	// The math is in the frame of the body.
	position := InvTransformPoint(transform, def.Position)
	points := [1]Vec3{position}
	var buffer [2]Vec3
	output := ShapeDistance(&DistanceInput{
		ProxyA:    s.proxy(&buffer),
		ProxyB:    ShapeProxy{Points: points[:]},
		Transform: TransformIdentity(),
		UseRadii:  true,
	}, nil, nil)
	if output.Distance > def.Radius+def.Falloff {
		return
	}

	w.wakeBody(b)

	closestPoint := output.PointA
	if output.Distance == 0 {
		closestPoint = s.centroid()
	}
	direction := closestPoint.Sub(position)
	if direction.LenSq() > 100*scalarEpsilon*scalarEpsilon {
		direction = direction.Normalize()
	} else {
		direction = Vec3AxisX()
	}

	scale := float32(1)
	if output.Distance > def.Radius && def.Falloff > 0 {
		scale = ClampFloat((def.Radius+def.Falloff-output.Distance)/def.Falloff, 0, 1)
	}
	magnitude := float32(def.ImpulsePerArea * s.projectedArea(direction) * scale * s.explosionScale)
	impulse := RotateVector(transform.Q, direction).Mul(magnitude)

	sim, state := w.bodySim(b), w.bodyState(b)
	state.linearVelocity = MulAdd(state.linearVelocity, sim.invMass, impulse)
	r := RotateVector(transform.Q, closestPoint.Sub(sim.localCenter))
	state.angularVelocity = state.angularVelocity.Add(MulMV(sim.invInertiaWorld, Cross(r, impulse)))
}
