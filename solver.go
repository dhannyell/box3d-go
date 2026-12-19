package b3

// gyroscopicIterations is the number of Newton steps of the gyroscopic torque.
const gyroscopicIterations = 1

// integrateVelocities applies the forces, the damping and the gyroscopic
// torque to a range of awake bodies.
func integrateVelocities(startIndex, endIndex int, context *stepContext) {
	gravity := context.world.gravity
	h := context.h

	for i := startIndex; i < endIndex; i++ {
		sim := &context.sims[i]
		state := &context.states[i]

		v := state.linearVelocity
		w := state.angularVelocity

		// The damping solves dv/dt + c * v = 0, which gives
		// v2 = exp(-c * h) * v1. The Pade approximation of the exponential is
		// 1 / (1 + c * h).
		linearDamping := 1 / (1 + float32(h*sim.linearDamping))
		angularDamping := 1 / (1 + float32(h*sim.angularDamping))

		// Gravity does not move a kinematic body.
		var gravityScale float32
		if sim.invMass > 0 {
			gravityScale = sim.gravityScale
		}

		linearVelocityDelta := Blend2(float32(h*sim.invMass), sim.force, float32(h*gravityScale), gravity)
		v = MulAdd(linearVelocityDelta, linearDamping, v)

		angularVelocityDelta := MulMV(sim.invInertiaWorld, sim.torque).Mul(h)
		w = MulAdd(angularVelocityDelta, angularDamping, w)

		if sim.flags&enableGyroscopicTorque != 0 {
			q := MulQuat(state.deltaRotation, sim.transform.Q)
			w = RotateVector(q, solveGyroscopicTorque(&sim.inertia, InvRotateVector(q, w), h))
		}

		state.linearVelocity = v
		state.angularVelocity = w
	}
}

// solveGyroscopicTorque returns the local angular velocity after a time h,
// which makes a long body tumble as it should. It solves
//
//	I * (w2 - w1) + h * cross(w2, I * w2) = 0
//
// with Newton-Raphson. In local space the inertia is constant, and the
// Jacobian is
//
//	J = I + h * (skew(w2) * I - skew(I * w2))
func solveGyroscopicTorque(inertia *Mat3, omega1 Vec3, h float32) Vec3 {
	i00 := inertia.Cx.X
	i01 := inertia.Cy.X
	i02 := inertia.Cz.X
	i11 := inertia.Cy.Y
	i12 := inertia.Cz.Y
	i22 := inertia.Cz.Z

	omega2 := omega1
	for range gyroscopicIterations {
		w1, w2, w3 := omega2.X, omega2.Y, omega2.Z

		iw1 := float32(i00*w1) + float32(i01*w2) + float32(i02*w3)
		iw2 := float32(i01*w1) + float32(i11*w2) + float32(i12*w3)
		iw3 := float32(i02*w1) + float32(i12*w2) + float32(i22*w3)

		dw := omega2.Sub(omega1)
		b := Vec3{
			X: float32(i00*dw.X) + float32(i01*dw.Y) + float32(i02*dw.Z) + float32(h*(float32(w2*iw3)-float32(w3*iw2))),
			Y: float32(i01*dw.X) + float32(i11*dw.Y) + float32(i12*dw.Z) + float32(h*(float32(w3*iw1)-float32(w1*iw3))),
			Z: float32(i02*dw.X) + float32(i12*dw.Y) + float32(i22*dw.Z) + float32(h*(float32(w1*iw2)-float32(w2*iw1))),
		}

		jacobian := Mat3{
			Cx: Vec3{
				X: i00 + float32(h*(float32(w2*i02)-float32(w3*i01))),
				Y: i01 + float32(h*(float32(w3*i00)-float32(w1*i02)-iw3)),
				Z: i02 + float32(h*(float32(w1*i01)-float32(w2*i00)+iw2)),
			},
			Cy: Vec3{
				X: i01 + float32(h*(float32(w2*i12)-float32(w3*i11)+iw3)),
				Y: i11 + float32(h*(float32(w3*i01)-float32(w1*i12))),
				Z: i12 + float32(h*(float32(w1*i11)-float32(w2*i01)-iw1)),
			},
			Cz: Vec3{
				X: i02 + float32(h*(float32(w2*i22)-float32(w3*i12)-iw2)),
				Y: i12 + float32(h*(float32(w3*i02)-float32(w1*i22)+iw1)),
				Z: i22 + float32(h*(float32(w1*i12)-float32(w2*i02))),
			},
		}
		omega2 = omega2.Sub(Solve3(jacobian, b))
	}
	return omega2
}

// integratePositions caps the velocities of a range of awake bodies and moves
// their deltas by one sub-step.
func integratePositions(startIndex, endIndex int, context *stepContext) {
	h := context.h
	maxLinearSpeed := context.world.maxLinearSpeed
	maxAngularSpeed := float32(MaxRotation * context.invDt)
	maxLinearSpeedSquared := float32(maxLinearSpeed * maxLinearSpeed)
	maxAngularSpeedSquared := float32(maxAngularSpeed * maxAngularSpeed)

	for i := startIndex; i < endIndex; i++ {
		state := &context.states[i]
		v := state.linearVelocity
		w := state.angularVelocity

		if v.Dot(v) > maxLinearSpeedSquared {
			v = v.Mul(maxLinearSpeed / v.Len())
			state.flags |= isSpeedCapped
		}
		if w.Dot(w) > maxAngularSpeedSquared && state.flags&allowFastRotation == 0 {
			w = w.Mul(maxAngularSpeed / w.Len())
			state.flags |= isSpeedCapped
		}

		state.linearVelocity = v
		state.angularVelocity = w
		state.deltaPosition = MulAdd(state.deltaPosition, h, v)
		state.deltaRotation = integrateRotation(state.deltaRotation, w.Mul(h))
	}
}

// finalizeBodies moves a range of awake bodies by their deltas. It also
// measures how long each body rests, and updates its inertia and its boxes.
func finalizeBodies(startIndex, endIndex int, context *stepContext) {
	world := context.world

	for simIndex := startIndex; simIndex < endIndex; simIndex++ {
		state := &context.states[simIndex]
		sim := &context.sims[simIndex]
		b := &world.bodies[sim.bodyId]

		v := state.linearVelocity
		w := state.angularVelocity
		if !IsValidVec3(v) || !IsValidVec3(w) {
			panic("box3d: the velocity of a body is not finite, name: " + b.name)
		}
		if b.flags&dirtyMass != 0 {
			panic("box3d: call ApplyMassFromShapes before Step, body name: " + b.name)
		}

		localOmega := InvRotateVector(sim.transform.Q, w)
		localDeltaRotation := InvRotateVector(sim.transform.Q, state.deltaRotation.V)

		sim.center = sim.center.Add(state.deltaPosition)
		sim.transform.Q = NormalizeQuat(MulQuat(state.deltaRotation, sim.transform.Q))

		// The farthest point of the body moves the most when it rotates.
		velocityArc := modifiedCross(Abs(localOmega), sim.maxExtent)
		maxVelocity := v.Len() + velocityArc.Len()

		// The solver can also move a body without a velocity. The vector part
		// of a small rotation is half of its angle.
		rotationArc := modifiedCross(Abs(localDeltaRotation), sim.maxExtent)
		maxDeltaPosition := state.deltaPosition.Len() + float32(2*rotationArc.Len())

		// That motion counts less for sleep than a velocity.
		const positionSleepFactor float32 = 0.5
		sleepVelocity := MaxFloat(maxVelocity, float32(positionSleepFactor*context.invDt*maxDeltaPosition))

		state.deltaPosition = Vec3{}
		state.deltaRotation = QuatIdentity()
		sim.transform.P = sim.center.Add(Neg(RotateVector(sim.transform.Q, sim.localCenter)))

		b.bodyMoveIndex = simIndex
		world.bodyMoveEvents[simIndex] = BodyMoveEvent{
			UserData:  b.userData,
			Transform: sim.transform,
			BodyId:    world.makeBodyId(b),
		}

		sim.force = Vec3{}
		sim.torque = Vec3{}

		b.flags &^= bodyTransientFlags
		sim.flags &^= isFast | bodyTransientFlags
		b.flags |= state.flags & isSpeedCapped
		state.flags &^= bodyTransientFlags

		if !world.enableSleep || b.flags&enableSleep == 0 || sleepVelocity > b.sleepThreshold {
			b.sleepTime = 0
			maxMotion := MaxFloat(maxDeltaPosition, float32(maxVelocity*context.dt))
			if b.bodyType == DynamicBody && world.enableContinuous && maxMotion > b.safetyFactor*sim.minExtent {
				sim.flags |= isFast
			}
		} else {
			b.sleepTime += context.dt
		}

		sim.invInertiaWorld = worldInverseInertia(sim.transform.Q, sim.invInertiaLocal)
		context.checkIslandSleep(b)

		if sim.flags&isFast != 0 {
			// A bullet can also hit the bodies that move, so it waits until
			// they are in place.
			if sim.flags&isBullet != 0 {
				context.bullets = append(context.bullets, simIndex)
			} else {
				world.solveContinuous(sim)
			}
			continue
		}
		sim.center0 = sim.center
		sim.rotation0 = sim.transform.Q
		world.moveShapes(b, sim.transform)
	}
}

// checkIslandSleep keeps the island of a body awake, until the body rested long
// enough. Then it can choose the island for a split.
func (context *stepContext) checkIslandSleep(b *body) {
	w := context.world
	island := &w.islands[b.islandId]
	if b.sleepTime < TimeToSleep {
		w.awakeIslands.set(island.localIndex)
		return
	}
	if island.constraintRemoveCount == 0 {
		return
	}
	// The id breaks a tie, so that the order of the bodies does not matter.
	if b.sleepTime > context.splitTime || b.sleepTime == context.splitTime && b.islandId > context.splitIslandId {
		context.splitIslandId = b.islandId
		context.splitTime = b.sleepTime
	}
}

// moveShapes updates the boxes of the shapes of a body. The trees need a refit
// after it.
func (w *world) moveShapes(b *body, transform WorldTransform) {
	for shapeId := b.headShapeId; shapeId != nullIndex; shapeId = w.shapes[shapeId].nextShapeId {
		s := &w.shapes[shapeId]
		s.aabb = s.computeFatAABB(transform, SpeculativeDistance)
		if w.enlargeFatAABB(s) {
			tree, proxyId := w.broadPhase.shapeProxy(s)
			tree.markProxyMoved(proxyId, w.fatAABBs[shapeId])
		}
	}
}

// enlargeFatAABB keeps the fat box of a shape while it still holds the shape.
// It reports whether the box changed.
func (w *world) enlargeFatAABB(s *shape) bool {
	if AABBContains(w.fatAABBs[s.id], s.aabb) {
		return false
	}
	w.fatAABBs[s.id] = AABBInflate(s.aabb, s.aabbMargin)
	return true
}

// solveContinuous advances a fast body. It does not look for an impact yet, so
// the body always reaches the end of its path.
func (w *world) solveContinuous(sim *bodySim) {
	// The path starts at the origin, to keep the precision of a far position.
	base := sim.center0
	end := Transform{
		P: sim.center.Sub(base).Sub(RotateVector(sim.transform.Q, sim.localCenter)),
		Q: sim.transform.Q,
	}

	sim.rotation0 = sim.transform.Q
	sim.center0 = sim.center

	// The box of a fast shape has no speculative margin.
	for shapeId := w.bodies[sim.bodyId].headShapeId; shapeId != nullIndex; shapeId = w.shapes[shapeId].nextShapeId {
		s := &w.shapes[shapeId]
		s.aabb = OffsetAABB(s.computeAABB(end), base)
		if w.enlargeFatAABB(s) && sim.flags&isBullet == 0 {
			tree, proxyId := w.broadPhase.shapeProxy(s)
			tree.markProxyMoved(proxyId, w.fatAABBs[shapeId])
		}
	}
}

// enlargeBulletProxies gives the new boxes of a bullet to the tree. It runs
// after the refit, and after every bullet searched the tree.
func (w *world) enlargeBulletProxies(sim *bodySim) {
	for shapeId := w.bodies[sim.bodyId].headShapeId; shapeId != nullIndex; shapeId = w.shapes[shapeId].nextShapeId {
		tree, proxyId := w.broadPhase.shapeProxy(&w.shapes[shapeId])
		if box := w.fatAABBs[shapeId]; !AABBContains(tree.GetAABB(proxyId), box) {
			tree.EnlargeProxy(proxyId, box)
		}
	}
}

// solve runs the sub-steps of the awake bodies.
func (w *world) solve(context *stepContext) {
	awake := &w.fixedSets[awakeSet]
	count := len(awake.bodySims)
	if count == 0 {
		return
	}
	context.sims = awake.bodySims
	context.states = awake.bodyStates

	if cap(w.bodyMoveEvents) < count {
		w.bodyMoveEvents = make([]BodyMoveEvent, count, cap(awake.bodySims))
	}
	w.bodyMoveEvents = w.bodyMoveEvents[:count]

	// The contact solver will do this when it loads the manifolds.
	for i := range w.constraintGraph {
		for _, contactId := range w.constraintGraph[i].contacts {
			w.contacts[contactId].prepareRecycledContact(awake.bodySims, w.fixedSets[staticSet].bodySims)
		}
	}

	for range context.subStepCount {
		integrateVelocities(0, count, context)
		integratePositions(0, count, context)
	}
	if w.splitIslandId != nullIndex {
		w.splitIsland(w.splitIslandId)
		w.splitIslandId = nullIndex
	}
	w.awakeIslands.reset(len(awake.islandIds))
	finalizeBodies(0, count, context)

	w.broadPhase.trees[KinematicBody].refit()
	w.broadPhase.trees[DynamicBody].refit()
	for _, simIndex := range context.bullets {
		w.solveContinuous(&context.sims[simIndex])
	}
	for _, simIndex := range context.bullets {
		w.enlargeBulletProxies(&context.sims[simIndex])
	}
	w.bullets = context.bullets

	if w.enableSleep {
		w.splitIslandId = context.splitIslandId
		// From the end, because an island that sleeps leaves the list.
		for i := len(awake.islandIds) - 1; i >= 0; i-- {
			if !w.awakeIslands.get(i) {
				w.trySleepIsland(awake.islandIds[i])
			}
		}
	}
}
