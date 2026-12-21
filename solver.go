package b3

import (
	"math/bits"
	"slices"
)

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
func finalizeBodies(startIndex, endIndex, workerIndex int, context *stepContext) {
	world := context.world
	worker := &world.workerContexts[workerIndex]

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
		b.sleepVelocity = sleepVelocity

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

		switch {
		case sim.flags&isFast == 0:
			sim.center0 = sim.center
			sim.rotation0 = sim.transform.Q
			world.moveShapes(b, sim.transform)
		case sim.flags&isBullet != 0:
			// A bullet can also hit the bodies that move, so it waits until
			// they are in place.
			worker.bullets = append(worker.bullets, simIndex)
		default:
			context.solveContinuous(simIndex, worker)
		}

		sim.invInertiaWorld = worldInverseInertia(sim.transform.Q, sim.invInertiaLocal)
		checkIslandSleep(world, b, worker)
	}
}

// checkIslandSleep keeps the island of a body awake, until the body rested long
// enough. Then it can choose the island for a split.
func checkIslandSleep(w *world, b *body, worker *workerContext) {
	island := &w.islands[b.islandId]
	if b.sleepTime < TimeToSleep {
		worker.awakeIslands.set(island.localIndex)
		return
	}
	if island.constraintRemoveCount == 0 {
		return
	}
	worker.chooseSplit(b.islandId, b.sleepTime)
}

// chooseSplit keeps the island that rested the longest. The id breaks a tie,
// so that the order of the bodies and of the workers does not matter.
func (worker *workerContext) chooseSplit(islandId int, sleepTime float32) {
	if sleepTime > worker.splitTime || sleepTime == worker.splitTime && islandId > worker.splitIslandId {
		worker.splitIslandId = islandId
		worker.splitTime = sleepTime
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

// resizeScratch sets the length of a slice and keeps its memory. The elements
// keep old values.
func resizeScratch[T any](s []T, count int) []T {
	if cap(s) < count {
		return make([]T, count, count+count/2)
	}
	return s[:count]
}

// allocateConstraints gives each contact of the graph its place in the memory
// of the solver.
func (w *world) allocateConstraints() {
	groupCount, manifoldCount := 0, 0
	for i := range w.constraintGraph[:overflowIndex] {
		color := &w.constraintGraph[i]
		color.meshOrder = append(color.meshOrder[:0], color.meshContacts...)
		slices.SortStableFunc(color.meshOrder, func(a, b int) int {
			return len(w.contacts[b].manifolds) - len(w.contacts[a].manifolds)
		})
		for j := range color.groupCount() {
			groupCount++
			manifoldCount += w.maxManifoldCount(color.group(j))
		}
	}
	w.wideConstraints = resizeScratch(w.wideConstraints, groupCount)
	w.wideManifolds = resizeScratch(w.wideManifolds, manifoldCount)

	constraints, manifolds := w.wideConstraints, w.wideManifolds
	for i := range w.constraintGraph[:overflowIndex] {
		color := &w.constraintGraph[i]
		groupCount = color.groupCount()
		color.constraints, constraints = constraints[:groupCount], constraints[groupCount:]
		for j := range color.constraints {
			count := w.maxManifoldCount(color.group(j))
			color.constraints[j].manifolds, manifolds = manifolds[:count], manifolds[count:]
		}
	}

	overflow := w.constraintGraph[overflowIndex].contacts
	manifoldCount = 0
	for _, contactId := range overflow {
		manifoldCount += len(w.contacts[contactId].manifolds)
	}
	w.overflowConstraints = resizeScratch(w.overflowConstraints, len(overflow))
	w.overflowManifolds = resizeScratch(w.overflowManifolds, manifoldCount)
	overflowManifolds := w.overflowManifolds
	for i, contactId := range overflow {
		count := len(w.contacts[contactId].manifolds)
		w.overflowConstraints[i].manifolds, overflowManifolds = overflowManifolds[:count], overflowManifolds[count:]
	}
}

// groupCount returns how many groups of contacts the wide solver has.
func (color *graphColor) groupCount() int {
	return (len(color.contacts)+laneCount-1)/laneCount + (len(color.meshOrder)+laneCount-1)/laneCount
}

// group returns the contacts of one group. The contacts of a mesh come last.
func (color *graphColor) group(index int) []int {
	contactIds := color.contacts
	if convexCount := (len(contactIds) + laneCount - 1) / laneCount; index >= convexCount {
		contactIds = color.meshOrder
		index -= convexCount
	}
	contactIds = contactIds[laneCount*index:]
	return contactIds[:min(len(contactIds), laneCount)]
}

// maxManifoldCount returns the longest list of manifolds of some contacts.
func (w *world) maxManifoldCount(contactIds []int) int {
	count := 0
	for _, contactId := range contactIds {
		count = max(count, len(w.contacts[contactId].manifolds))
	}
	return count
}

// solveConstraints runs the stages of the solver. The overflow color comes
// before the others, because the last color to change a body wins. For the same
// reason, the joints of the overflow color come before its contacts.
func solveConstraints(context *stepContext) {
	w := context.world
	count := len(context.states)
	colors := w.constraintGraph[:overflowIndex]

	overflowJoints := w.constraintGraph[overflowIndex].joints
	w.loadedJoints.reset(len(w.joints))
	for i := range colors {
		context.prepareJoints(colors[i].joints)
		prepareColor(&colors[i], context)
	}
	context.prepareJoints(overflowJoints)
	prepareOverflow(context)
	if context.anyHitEvents {
		w.saveHitVelocities(context.states)
	}

	for range context.subStepCount {
		integrateVelocities(0, count, context)

		context.warmStartJoints(overflowJoints)
		warmStartOverflow(context)
		for i := range colors {
			context.warmStartJoints(colors[i].joints)
			warmStartColor(&colors[i], context)
		}
		context.solveJoints(overflowJoints, true)
		pushOverflow(context)
		for i := range colors {
			context.solveJoints(colors[i].joints, true)
			context.checkJointThresholds(colors[i].joints)
			pushColor(&colors[i], context)
		}

		integratePositions(0, count, context)

		context.solveJoints(overflowJoints, false)
		solveOverflow(context)
		for i := range colors {
			context.solveJoints(colors[i].joints, false)
			solveColor(&colors[i], context)
		}
	}

	if context.anyRestitution {
		for range w.restitutionIterations {
			restituteOverflow(context)
			for i := range colors {
				restituteColor(&colors[i], context)
			}
		}
	}

	storeOverflow(context)
	for i := range colors {
		storeColor(&colors[i], context)
	}
}

// bodyVelocity is the velocity of a body before the step, for the hit events.
type bodyVelocity struct {
	linear, angular Vec3
}

func (w *world) saveHitVelocities(states []bodyState) {
	w.hitContacts.reset(len(w.contacts))
	w.hitVelocities = resizeScratch(w.hitVelocities, len(states))
	for i := range states {
		w.hitVelocities[i] = bodyVelocity{linear: states[i].linearVelocity, angular: states[i].angularVelocity}
	}
}

// isHit reports whether a point hit faster than a speed. A point that was only
// close has no impulse.
func (p *ManifoldPoint) isHit(speed float32) bool {
	return -p.NormalVelocity > speed && p.TotalNormalImpulse > 0
}

// checkHit keeps a contact for reportHits.
func (w *world) checkHit(c *contact) {
	if c.flags&simEnableHitEvent == 0 {
		return
	}
	for i := range c.manifolds {
		manifold := &c.manifolds[i]
		for j := range manifold.PointCount {
			if manifold.Points[j].isHit(w.hitEventThreshold) {
				w.hitContacts.set(c.contactId)
				return
			}
		}
	}
}

// reportHits adds one event for each contact that hit, with its fastest point.
func (w *world) reportHits() {
	for i, word := range w.hitContacts.words {
		for ; word != 0; word &= word - 1 {
			c := &w.contacts[64*i+bits.TrailingZeros64(word)]
			shapeA, shapeB := &w.shapes[c.shapeIdA], &w.shapes[c.shapeIdB]
			bodyA, bodyB := &w.bodies[shapeA.bodyId], &w.bodies[shapeB.bodyId]
			center := Lerp(w.bodySim(bodyA).center, w.bodySim(bodyB).center, 0.5)

			event := ContactHitEvent{
				ShapeIdA:        w.makeShapeId(shapeA),
				ShapeIdB:        w.makeShapeId(shapeB),
				ContactId:       w.makeContactId(c),
				ApproachSpeed:   w.hitEventThreshold,
				UserMaterialIdB: shapeB.firstMaterial().UserMaterialId,
			}
			triangleIndex := nullIndex
			for j := range c.manifolds {
				manifold := &c.manifolds[j]
				for k := range manifold.PointCount {
					if p := &manifold.Points[k]; p.isHit(event.ApproachSpeed) {
						event.ApproachSpeed = -p.NormalVelocity
						event.Point = center.Add(Lerp(p.AnchorA, p.AnchorB, 0.5))
						event.Normal = manifold.Normal
						triangleIndex = p.TriangleIndex
					}
				}
			}
			event.UserMaterialIdA = shapeA.triangleMaterial(c.childIndex, triangleIndex).UserMaterialId
			if bodyA.setIndex == awakeSet {
				velocity := &w.hitVelocities[bodyA.localIndex]
				event.LinearVelocityA, event.AngularVelocityA = velocity.linear, velocity.angular
			}
			if bodyB.setIndex == awakeSet {
				velocity := &w.hitVelocities[bodyB.localIndex]
				event.LinearVelocityB, event.AngularVelocityB = velocity.linear, velocity.angular
			}
			w.contactHitEvents = append(w.contactHitEvents, event)
		}
	}
}

// reportJoints adds one event for each joint that passed a threshold.
func (w *world) reportJoints() {
	for i, word := range w.loadedJoints.words {
		for ; word != 0; word &= word - 1 {
			j := &w.joints[64*i+bits.TrailingZeros64(word)]
			w.jointEvents = append(w.jointEvents, JointEvent{JointId: w.makeJointId(j), UserData: j.userData})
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

	context.staticSims = w.fixedSets[staticSet].bodySims
	w.bodyMoveEvents = resizeScratch(w.bodyMoveEvents, count)

	w.allocateConstraints()
	solveConstraints(context)
	if w.splitIslandId != nullIndex {
		w.splitIsland(w.splitIslandId)
		w.splitIslandId = nullIndex
	}
	workers := w.workerContexts[:w.executor.activeWorkerCount()]
	for i := range workers {
		worker := &workers[i]
		worker.awakeIslands.reset(len(awake.islandIds))
		worker.bullets = worker.bullets[:0]
		worker.sensorHits = worker.sensorHits[:0]
		worker.splitIslandId = nullIndex
		worker.splitTime = 0
	}
	w.executor.parallelFor(count, finalizeMinRange, finalizeBodies, context)
	awakeIslands := w.joinFinalize(context, workers)
	w.reportJoints()
	if context.anyHitEvents {
		w.reportHits()
	}

	w.broadPhase.trees[KinematicBody].refit()
	w.broadPhase.trees[DynamicBody].refit()
	for _, simIndex := range context.bullets {
		context.solveContinuous(simIndex, &workers[0])
	}
	for i := range workers {
		for _, hit := range workers[i].sensorHits {
			sensor := &w.sensors[hit.sensorIndex]
			sensor.hits = append(sensor.hits, hit.visitor)
		}
	}
	for _, simIndex := range context.bullets {
		w.enlargeBulletProxies(&context.sims[simIndex])
	}
	w.bullets = context.bullets

	if w.enableSleep {
		w.splitIslandId = workers[0].splitIslandId
		// From the end, because an island that sleeps leaves the list.
		for i := len(awake.islandIds) - 1; i >= 0; i-- {
			if !awakeIslands.get(i) {
				w.trySleepIsland(awake.islandIds[i])
			}
		}
	}
}

// finalizeMinRange is the smallest block of bodies for one worker.
const finalizeMinRange = 8

// joinFinalize joins the results of the workers into the first one, and
// returns the islands that stay awake. The order of the bullets does not
// matter, because a bullet does not hit another bullet.
func (w *world) joinFinalize(context *stepContext, workers []workerContext) *bitSet {
	first := &workers[0]
	context.bullets = append(context.bullets[:0], first.bullets...)
	for i := 1; i < len(workers); i++ {
		worker := &workers[i]
		first.awakeIslands.union(&worker.awakeIslands)
		context.bullets = append(context.bullets, worker.bullets...)
		if worker.splitIslandId != nullIndex {
			first.chooseSplit(worker.splitIslandId, worker.splitTime)
		}
	}
	return &first.awakeIslands
}
