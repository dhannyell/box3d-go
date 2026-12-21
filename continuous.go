package b3

// maxContinuousSensorHits is how many sensors a fast body can hit in one step.
const maxContinuousSensorHits = 8

// sensorHit is a sensor in the way of a fast shape.
type sensorHit struct {
	sensorShapeId int
	visitor       visitor
	fraction      float32
}

// continuousSweep is the search for the first shape that a fast body hits.
type continuousSweep struct {
	world *world
	sim   *bodySim
	shape *shape

	// base is the center before the step. The sweeps start near it, to keep the
	// precision of a far position.
	base  Pos
	sweep Sweep

	// fraction is the time of the first hit, or 1.
	fraction float32

	sensorHits     [maxContinuousSensorHits]sensorHit
	sensorHitCount int

	iterations toiIterations
}

// relativeSweep returns the motion of a body in the step, from a base.
func (sim *bodySim) relativeSweep(base Pos) Sweep {
	return Sweep{
		LocalCenter: sim.localCenter,
		C1:          sim.center0.Sub(base),
		C2:          sim.center.Sub(base),
		Q1:          sim.rotation0,
		Q2:          sim.transform.Q,
	}
}

// canHit applies the filters of a pair. A bullet does not hit other bullets,
// and so not its own shapes either.
func (c *continuousSweep) canHit(s *shape) bool {
	w := c.world
	if s.sensorIndex != nullIndex && s.flags&c.shape.flags&enableSensorEvents == 0 {
		return false
	}
	if !shouldShapesCollide(&c.shape.filter, &s.filter) || w.bodies[s.bodyId].flags&isBullet != 0 {
		return false
	}
	if !w.jointAllowsContact(&w.bodies[c.shape.bodyId], &w.bodies[s.bodyId]) {
		return false
	}
	if w.customFilterCallback != nil && (s.flags|c.shape.flags)&enableCustomFiltering != 0 {
		return w.customFilterCallback(w.makeShapeId(s), w.makeShapeId(c.shape))
	}
	return true
}

// testShape keeps the hit with a shape, if it is the first one so far.
func (c *continuousSweep) testShape(s *shape) {
	if !c.canHit(s) {
		return
	}
	w := c.world
	var pointsA, pointsB [2]Vec3
	input := TOIInput{
		ProxyB:      c.shape.proxy(&pointsB),
		SweepA:      w.bodySim(&w.bodies[s.bodyId]).relativeSweep(c.base),
		SweepB:      c.sweep,
		MaxFraction: c.fraction,
	}
	var output TOIOutput
	switch {
	case s.isConvex():
		input.ProxyA = s.proxy(&pointsA)
		output = TimeOfImpact(&input)
	case s.shapeType == CompoundShape:
		output = s.compound.timeOfImpact(&input, c.shape, c.sweptBox())
	default:
		output = s.meshTimeOfImpact(&input, c.shape, c.sweptBox())
	}

	if s.sensorIndex != nullIndex {
		if output.Fraction <= c.fraction && c.sensorHitCount < maxContinuousSensorHits {
			c.sensorHits[c.sensorHitCount] = sensorHit{
				sensorShapeId: s.id,
				visitor:       visitor{shapeId: c.shape.id, generation: c.shape.generation},
				fraction:      output.Fraction,
			}
			c.sensorHitCount++
		}
		return
	}

	// The contact solver separates the shapes that overlap at the start.
	if !(0 < output.Fraction && output.Fraction < c.fraction) {
		return
	}
	if w.preSolveCallback != nil && (s.flags|c.shape.flags)&enablePreSolveEvents != 0 {
		point := c.base.Add(output.Point)
		if !w.preSolveCallback(w.makeShapeId(s), w.makeShapeId(c.shape), point, output.Normal) {
			return
		}
	}
	c.fraction = output.Fraction
	c.iterations.join(toiIterations{output.DistanceIterations, output.PushBackIterations, output.RootIterations})
}

// sweptBox returns a box around the motion of the fast shape, up to the first
// hit so far.
func (c *continuousSweep) sweptBox() AABB {
	// GetSweepTransform would round the start.
	start := Transform{P: c.sweep.C1.Sub(RotateVector(c.sweep.Q1, c.sweep.LocalCenter)), Q: c.sweep.Q1}
	return c.shape.computeSweptAABB(start, GetSweepTransform(&c.sweep, c.fraction))
}

// meshTimeOfImpact finds when a fast convex shape hits a mesh or a height
// field that does not move. Without a hit, the fraction is zero.
func (s *shape) meshTimeOfImpact(input *TOIInput, fast *shape, swept AABB) TOIOutput {
	sweep := &input.SweepA
	pose := Transform{P: sweep.C1.Sub(RotateVector(sweep.Q1, sweep.LocalCenter)), Q: sweep.Q1}
	bounds := AABBTransform(InvertTransform(pose), swept)
	coreRadius := MaxFloat(float32(0.5*fast.minExtent()), LinearSlop)
	return s.trianglesTimeOfImpact(*input, fast, pose, bounds, coreRadius, s.sensorIndex != nullIndex)
}

// trianglesTimeOfImpact tests the triangles in the bounds, which are in the
// frame of the geometry. The core is a small sphere in the fast shape that must
// not pass through.
func (g *geometry) trianglesTimeOfImpact(input TOIInput, fast *shape, pose Transform, bounds AABB, coreRadius float32, isSensor bool) TOIOutput {
	sweepB := &input.SweepB
	// GetSweepTransform would round these two poses.
	start := Transform{P: sweepB.C1.Sub(RotateVector(sweepB.Q1, sweepB.LocalCenter)), Q: sweepB.Q1}
	end := Transform{P: sweepB.C2.Sub(RotateVector(sweepB.Q2, sweepB.LocalCenter)), Q: sweepB.Q2}
	center1 := InvTransformPoint(pose, TransformPoint(start, fast.localCentroid))
	center2 := InvTransformPoint(pose, TransformPoint(end, fast.localCentroid))

	var best TOIOutput
	var corners [3]Vec3
	core := [1]Vec3{fast.localCentroid}
	g.queryTriangles(bounds, func(_ int, triangle [3]Vec3) bool {
		// Skip a triangle that the center starts behind, or that it only
		// approaches.
		normal := Cross(triangle[1].Sub(triangle[0]), triangle[2].Sub(triangle[0])).Normalize()
		offset1, offset2 := normal.Dot(center1.Sub(triangle[0])), normal.Dot(center2.Sub(triangle[0]))
		if offset1 < 0 || (!isSensor && offset1-offset2 < coreRadius && offset2 > coreRadius) {
			return true
		}

		corners = triangle
		input.ProxyA = ShapeProxy{Points: corners[:]}
		output := TimeOfImpact(&input)
		if output.Fraction == 0 {
			// The shape touches the triangle at the start. A small sphere at its
			// center still must not pass through.
			coreInput := input
			coreInput.ProxyB = ShapeProxy{Points: core[:], Radius: coreRadius + LinearSlop}
			output = TimeOfImpact(&coreInput)
		}
		if 0 < output.Fraction && output.Fraction < input.MaxFraction {
			best = output
			input.MaxFraction = output.Fraction
		}
		return true
	})
	return best
}

// minExtent returns how thick a convex shape is around its center.
func (g *geometry) minExtent() float32 {
	if g.shapeType == HullShape {
		return g.hull.innerRadius
	}
	return g.radius()
}

// isFast reports whether a shape moves so far that it can pass through a thin
// shape. The chord is the rotation, as the length of an arc of radius 1.
func (s *shape) isFast(center1, center2 Vec3, rotationChord, safetyFactor float32) bool {
	var radius float32
	switch s.shapeType {
	case SphereShape:
		radius = s.sphere.Radius
	case CapsuleShape:
		radius = float32(0.5*s.capsule.Center1.Distance(s.capsule.Center2)) + s.capsule.Radius
	default:
		radius = farthestPointOnAABB(s.hull.aabb, s.localCentroid).Distance(s.localCentroid)
	}
	return center1.Distance(center2)+float32(rotationChord*radius) > safetyFactor*s.minExtent()
}

// solveContinuous stops a fast body where it first hits another body. A bullet
// stops at every body, and the others stop only at a static one.
func (context *stepContext) solveContinuous(simIndex int, worker *workerContext) {
	w := context.world
	sim := &context.sims[simIndex]
	b := &w.bodies[sim.bodyId]
	bullet := sim.flags&isBullet != 0

	base := sim.center0
	sweep := sim.relativeSweep(base)
	// GetSweepTransform would round these two poses.
	start := Transform{P: sweep.C1.Sub(RotateVector(sweep.Q1, sweep.LocalCenter)), Q: sweep.Q1}
	end := Transform{P: sweep.C2.Sub(RotateVector(sweep.Q2, sweep.LocalCenter)), Q: sweep.Q2}
	rotationChord := float32(2 * InvMulQuat(sweep.Q1, sweep.Q2).V.Len())

	c := continuousSweep{world: w, sim: sim, base: base, sweep: sweep, fraction: 1}
	visit := func(_ int, userData uint64) bool {
		c.testShape(&w.shapes[userData])
		return true
	}
	for shapeId := b.headShapeId; shapeId != nullIndex; shapeId = w.shapes[shapeId].nextShapeId {
		s := &w.shapes[shapeId]
		c.shape = s
		box := s.aabb
		s.aabb = OffsetAABB(s.computeAABB(end), base)
		if s.sensorIndex != nullIndex || !s.isConvex() {
			continue
		}

		center1, center2 := TransformPoint(start, s.localCentroid), TransformPoint(end, s.localCentroid)
		if !bullet && !s.isFast(center1, center2, rotationChord, b.safetyFactor) {
			continue
		}
		box = AABBUnion(box, s.aabb)
		w.broadPhase.trees[StaticBody].Query(box, DefaultMaskBits, false, visit)
		if bullet {
			w.broadPhase.trees[KinematicBody].Query(box, DefaultMaskBits, false, visit)
			w.broadPhase.trees[DynamicBody].Query(box, DefaultMaskBits, false, visit)
		}
	}

	if c.fraction < 1 {
		context.stopAtImpact(simIndex, &c)
	}
	sim.rotation0 = sim.transform.Q
	sim.center0 = sim.center

	// The box of a shape that did not hit has no speculative margin.
	for shapeId := b.headShapeId; shapeId != nullIndex; shapeId = w.shapes[shapeId].nextShapeId {
		s := &w.shapes[shapeId]
		if c.fraction < 1 {
			s.aabb = s.computeFatAABB(sim.transform, SpeculativeDistance)
		}
		if w.enlargeFatAABB(s) && !bullet {
			tree, proxyId := w.broadPhase.shapeProxy(s)
			tree.markProxyMoved(proxyId, w.fatAABBs[shapeId])
		}
	}

	worker.toiIterations.join(c.iterations)

	// The body did not reach the sensors behind the hit.
	for _, hit := range c.sensorHits[:c.sensorHitCount] {
		if hit.fraction < c.fraction {
			sensorIndex := w.shapes[hit.sensorShapeId].sensorIndex
			worker.sensorHits = append(worker.sensorHits, continuousSensorHit{sensorIndex, hit.visitor})
		}
	}
}

// stopAtImpact moves a body back to the time of the hit.
func (context *stepContext) stopAtImpact(simIndex int, c *continuousSweep) {
	sim := c.sim
	pose := GetSweepTransform(&c.sweep, c.fraction)
	sim.transform = WorldTransform{P: c.base.Add(pose.P), Q: pose.Q}
	sim.center = c.base.Add(Lerp(c.sweep.C1, c.sweep.C2, c.fraction))
	sim.flags |= hadTimeOfImpact
	context.world.bodyMoveEvents[simIndex].Transform = sim.transform

	// The body loses the rest of the step, so gravity must not act in it.
	lostTime := float32((1 - c.fraction) * context.dt)
	state := &context.states[simIndex]
	state.linearVelocity = state.linearVelocity.Add(context.world.gravity.Mul(float32(-lostTime * sim.gravityScale)))
}
