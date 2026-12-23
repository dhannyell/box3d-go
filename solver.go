package b3

import (
	"errors"
	"math"
	"math/bits"
	"runtime"
	"sync/atomic"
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
		b1 := float32(i00*dw.X) + float32(i01*dw.Y) + float32(i02*dw.Z) + float32(h*(float32(w2*iw3)-float32(w3*iw2)))
		b2 := float32(i01*dw.X) + float32(i11*dw.Y) + float32(i12*dw.Z) + float32(h*(float32(w3*iw1)-float32(w1*iw3)))
		b3 := float32(i02*dw.X) + float32(i12*dw.Y) + float32(i22*dw.Z) + float32(h*(float32(w1*iw2)-float32(w2*iw1)))

		// The columns x, y and z of the Jacobian. A Mat3 would go through the
		// stack.
		x1 := i00 + float32(h*(float32(w2*i02)-float32(w3*i01)))
		x2 := i01 + float32(h*(float32(w3*i00)-float32(w1*i02)-iw3))
		x3 := i02 + float32(h*(float32(w1*i01)-float32(w2*i00)+iw2))
		y1 := i01 + float32(h*(float32(w2*i12)-float32(w3*i11)+iw3))
		y2 := i11 + float32(h*(float32(w3*i01)-float32(w1*i12)))
		y3 := i12 + float32(h*(float32(w1*i11)-float32(w2*i01)-iw1))
		z1 := i02 + float32(h*(float32(w2*i22)-float32(w3*i12)-iw2))
		z2 := i12 + float32(h*(float32(w3*i02)-float32(w1*i22)+iw1))
		z3 := i22 + float32(h*(float32(w1*i12)-float32(w2*i02)))

		// The same steps as Solve3.
		yz1, yz2, yz3 := float32(y2*z3)-float32(y3*z2), float32(y3*z1)-float32(y1*z3), float32(y1*z2)-float32(y2*z1)
		det := float32(x1*yz1) + float32(x2*yz2) + float32(x3*yz3)
		if !(AbsFloat(det) > scalarTiny) {
			continue
		}
		inv := 1 / det
		zx1, zx2, zx3 := float32(z2*x3)-float32(z3*x2), float32(z3*x1)-float32(z1*x3), float32(z1*x2)-float32(z2*x1)
		xy1, xy2, xy3 := float32(x2*y3)-float32(x3*y2), float32(x3*y1)-float32(x1*y3), float32(x1*y2)-float32(x2*y1)
		omega2 = Vec3{
			X: w1 - float32(inv*(float32(yz1*b1)+float32(yz2*b2)+float32(yz3*b3))),
			Y: w2 - float32(inv*(float32(zx1*b1)+float32(zx2*b2)+float32(zx3*b3))),
			Z: w3 - float32(inv*(float32(xy1*b1)+float32(xy2*b2)+float32(xy3*b3))),
		}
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

		turnInertia(&sim.invInertiaWorld, sim.transform.Q, &sim.invInertiaLocal)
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

// orderMeshContacts puts the mesh contacts with more manifolds first. The
// contacts with the same number keep their order.
func (w *world) orderMeshContacts(color *graphColor) {
	color.meshOrder = resizeScratch(color.meshOrder, len(color.meshContacts))
	var starts [maxManifolds + 1]int
	for _, contactId := range color.meshContacts {
		starts[len(w.contacts[contactId].manifolds)]++
	}
	start := 0
	for i := maxManifolds; i >= 0; i-- {
		start, starts[i] = start+starts[i], start
	}
	for _, contactId := range color.meshContacts {
		place := &starts[len(w.contacts[contactId].manifolds)]
		color.meshOrder[*place] = contactId
		*place++
	}
}

// allocateConstraints gives each contact of the graph its place in the memory
// of the solver.
func (w *world) allocateConstraints() {
	groupCount, manifoldCount := 0, 0
	for i := range w.constraintGraph[:overflowIndex] {
		color := &w.constraintGraph[i]
		w.orderMeshContacts(color)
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

// stageKind is the work of a solver stage.
type stageKind uint8

const (
	stagePrepare stageKind = iota
	stageIntegrateVelocities
	stageWarmStart
	stageSolve
	stageIntegratePositions
	stageRelax
	stageRestitution
	stageStore
)

// blockKind is what the items of a solver block are.
type blockKind uint8

const (
	bodyBlock blockKind = iota
	jointBlock
	contactBlock
)

// The smallest blocks of the solver, and the target count of blocks for each
// worker. A worker that finishes early takes the blocks of the others.
const (
	minBodiesPerBlock     = 32
	minJointsPerBlock     = 4
	minContactsPerBlock   = 4
	solverBlocksPerWorker = 4
)

// solverBlock is a range of bodies, joints or contact groups. The worker that
// moves syncIndex from the last stage to the current one runs the block.
type solverBlock struct {
	syncIndex  atomic.Int32
	startIndex int32
	count      int32
	kind       blockKind
	color      uint8
}

// solverStage is one pass over some blocks. The blocks of a stage do not share
// a dynamic body, so their order does not change the bits.
type solverStage struct {
	kind       stageKind
	blocks     []solverBlock
	completion atomic.Int32
}

// solverState is the memory of the solver stages. The stages of a color in
// all the iterations share its blocks, so the sync indices only grow.
type solverState struct {
	stages      []solverStage
	bodyBlocks  []solverBlock
	graphBlocks []solverBlock

	// colorBlockEnds holds the end of the blocks of each active color in
	// graphBlocks.
	colorBlockEnds   [overflowIndex]int
	activeColorCount int
	workerCount      int

	// syncBits is the sync index (high 16 bits) and the stage index (low 16
	// bits) that the main worker publishes. syncDone ends the followers.
	syncBits     atomic.Uint32
	orchestrator atomic.Bool

	// sideTasks run beside the stages, on the first items of the loop.
	sideTasks []sideTask
}

// sideTask is a serial job that runs beside the solver stages. It must not
// touch what the stages read or write.
type sideTask uint8

const (
	sideSplitIsland sideTask = iota
	sideRebuildTrees
)

const syncDone = math.MaxUint32

// blockDim returns the size and the count of the blocks for some items.
func blockDim(itemCount, minSize, maxBlockCount int) (size, count int) {
	if itemCount == 0 {
		return 0, 0
	}
	size = minSize
	if itemCount > minSize*maxBlockCount {
		size = (itemCount + maxBlockCount - 1) / maxBlockCount
	}
	return size, (itemCount + size - 1) / size
}

// initBlocks fills the blocks of some items, and returns the blocks that are
// left.
func initBlocks(blocks []solverBlock, itemCount, minSize, maxBlockCount int, kind blockKind, color int) []solverBlock {
	size, count := blockDim(itemCount, minSize, maxBlockCount)
	for i := range count {
		block := &blocks[i]
		block.syncIndex.Store(0)
		block.startIndex = int32(i * size)
		block.count = int32(min(size, itemCount-i*size))
		block.kind = kind
		block.color = uint8(color)
	}
	return blocks[count:]
}

// buildStages makes the blocks and the stages of a step.
func (s *solverState) buildStages(w *world, bodyCount, workerCount int) {
	s.workerCount = workerCount
	maxBlockCount := solverBlocksPerWorker * workerCount
	colors := w.constraintGraph[:overflowIndex]

	_, bodyBlockCount := blockDim(bodyCount, minBodiesPerBlock, maxBlockCount)
	s.bodyBlocks = resizeScratch(s.bodyBlocks, bodyBlockCount)
	initBlocks(s.bodyBlocks, bodyCount, minBodiesPerBlock, maxBlockCount, bodyBlock, 0)

	graphBlockCount := 0
	s.activeColorCount = 0
	for i := range colors {
		color := &colors[i]
		if len(color.joints)+len(color.constraints) == 0 {
			continue
		}
		_, jointCount := blockDim(len(color.joints), minJointsPerBlock, maxBlockCount)
		_, contactCount := blockDim(len(color.constraints), minContactsPerBlock, maxBlockCount)
		graphBlockCount += jointCount + contactCount
		s.colorBlockEnds[s.activeColorCount] = graphBlockCount
		s.activeColorCount++
	}
	s.graphBlocks = resizeScratch(s.graphBlocks, graphBlockCount)
	blocks := s.graphBlocks
	for i := range colors {
		color := &colors[i]
		if len(color.joints)+len(color.constraints) == 0 {
			continue
		}
		blocks = initBlocks(blocks, len(color.joints), minJointsPerBlock, maxBlockCount, jointBlock, i)
		blocks = initBlocks(blocks, len(color.constraints), minContactsPerBlock, maxBlockCount, contactBlock, i)
	}

	// prepare, integrate velocities, warm start, solve, integrate positions,
	// relax, restitution, store
	colorCount := s.activeColorCount
	s.stages = resizeScratch(s.stages, 4+4*colorCount)
	stage := 0
	s.initStage(&stage, stagePrepare, s.graphBlocks)
	s.initStage(&stage, stageIntegrateVelocities, s.bodyBlocks)
	s.initColorStages(&stage, stageWarmStart)
	s.initColorStages(&stage, stageSolve)
	s.initStage(&stage, stageIntegratePositions, s.bodyBlocks)
	s.initColorStages(&stage, stageRelax)
	s.initColorStages(&stage, stageRestitution)
	s.initStage(&stage, stageStore, s.graphBlocks)
}

func (s *solverState) initStage(stageIndex *int, kind stageKind, blocks []solverBlock) {
	stage := &s.stages[*stageIndex]
	stage.kind = kind
	stage.blocks = blocks
	stage.completion.Store(0)
	*stageIndex++
}

func (s *solverState) initColorStages(stageIndex *int, kind stageKind) {
	start := 0
	for _, end := range s.colorBlockEnds[:s.activeColorCount] {
		s.initStage(stageIndex, kind, s.graphBlocks[start:end])
		start = end
	}
}

// executeBlock runs one block of a stage.
func executeBlock(kind stageKind, block *solverBlock, context *stepContext, worker *workerContext) {
	startIndex, endIndex := int(block.startIndex), int(block.startIndex+block.count)
	if block.kind == bodyBlock {
		if kind == stageIntegrateVelocities {
			integrateVelocities(startIndex, endIndex, context)
		} else {
			integratePositions(startIndex, endIndex, context)
		}
		return
	}

	color := &context.world.constraintGraph[block.color]
	if block.kind == jointBlock {
		jointIds := color.joints[startIndex:endIndex]
		switch kind {
		case stagePrepare:
			context.prepareJoints(jointIds)
		case stageWarmStart:
			context.warmStartJoints(jointIds)
		case stageSolve:
			context.solveJoints(jointIds, true)
			context.checkJointThresholds(jointIds, &worker.loadedJoints)
		case stageRelax:
			context.solveJoints(jointIds, false)
		}
		return
	}

	constraints := color.constraints[startIndex:endIndex]
	switch kind {
	case stagePrepare:
		prepareGroups(color, startIndex, endIndex, context, worker)
	case stageWarmStart:
		warmStartContactsW(constraints, context)
	case stageSolve:
		pushContactsW(constraints, context)
	case stageRelax:
		solveContactsW(constraints, context)
	case stageRestitution:
		restituteContactsW(constraints, context)
	case stageStore:
		storeContactsW(constraints, context, &worker.hitContacts)
	}
}

// workerStartIndex spreads the first blocks of the workers, so that they do
// not compete for the same blocks. It returns nullIndex for a worker with no
// block.
func workerStartIndex(workerIndex, blockCount, workerCount int) int {
	if blockCount <= workerCount {
		if workerIndex < blockCount {
			return workerIndex
		}
		return nullIndex
	}
	blocksPerWorker := blockCount / workerCount
	remainder := blockCount - blocksPerWorker*workerCount
	return blocksPerWorker*workerIndex + min(remainder, workerIndex)
}

// executeStage runs the blocks of a stage that no other worker took.
func (s *solverState) executeStage(stage *solverStage, syncIndex int32, workerIndex int, main bool, context *stepContext) {
	blocks := stage.blocks
	blockIndex := workerStartIndex(workerIndex, len(blocks), s.workerCount)
	if blockIndex == nullIndex {
		if !main {
			return
		}
		blockIndex = 0
	}

	worker := &context.world.workerContexts[workerIndex]
	completed := int32(0)
	for range blocks {
		block := &blocks[blockIndex]
		if block.syncIndex.CompareAndSwap(syncIndex-1, syncIndex) {
			executeBlock(stage.kind, block, context, worker)
			completed++
		}
		if blockIndex++; blockIndex == len(blocks) {
			blockIndex = 0
		}
	}
	stage.completion.Add(completed)
}

// runStage runs a stage on the main worker and on the followers, and returns
// when every block is done.
func (s *solverState) runStage(stageIndex int, syncIndex int32, workerIndex int, context *stepContext) {
	stage := &s.stages[stageIndex]
	if s.workerCount == 1 {
		worker := &context.world.workerContexts[workerIndex]
		for i := range stage.blocks {
			executeBlock(stage.kind, &stage.blocks[i], context, worker)
		}
		return
	}

	blockCount := int32(len(stage.blocks))
	switch blockCount {
	case 0:
		return
	case 1:
		// The followers do not see this stage, so the sync index moves here.
		block := &stage.blocks[0]
		executeBlock(stage.kind, block, context, &context.world.workerContexts[workerIndex])
		block.syncIndex.Store(syncIndex)
		return
	}

	s.syncBits.Store(uint32(syncIndex)<<16 | uint32(stageIndex))
	s.executeStage(stage, syncIndex, workerIndex, true, context)
	for spins := 0; stage.completion.Load() != blockCount; spins++ {
		if context.world.executor.failure.Load() != nil {
			panic(errStageAborted)
		}
		spinWait(spins)
	}
	stage.completion.Store(0)
}

// errStageAborted stops the main worker after a follower panicked. The
// executor reports the first panic, not this one.
var errStageAborted = errors.New("box3d: solver stage aborted")

// spinWait pauses a waiting worker, and lets other goroutines run now and
// then.
func spinWait(spins int) {
	if spins%64 == 63 {
		runtime.Gosched()
		return
	}
	cpuPause()
}

// solverTask runs the side tasks, and then the solver. A worker that ran a
// side task joins the stages late, and takes the blocks that are left.
func solverTask(startIndex, endIndex, _ int, context *stepContext) {
	s := &context.world.solver
	for item := startIndex; item < endIndex; item++ {
		if item < len(s.sideTasks) {
			s.runSideTask(s.sideTasks[item], context.world)
		} else {
			s.runSolver(item-len(s.sideTasks), context)
		}
	}
}

// runSolver runs the solver on one worker. The first worker to start is the
// main worker: it runs the order of the stages and the overflow color. The
// others follow the stages that it publishes.
func (s *solverState) runSolver(solverIndex int, context *stepContext) {
	if !s.orchestrator.CompareAndSwap(false, true) {
		s.follow(solverIndex, context)
		return
	}
	defer s.syncBits.Store(syncDone)
	s.orchestrate(solverIndex, context)
}

func (s *solverState) runSideTask(task sideTask, w *world) {
	switch task {
	case sideSplitIsland:
		start := now()
		w.splitIsland(w.splitIslandId)
		w.profile.SplitIslands = lap(&start)
	case sideRebuildTrees:
		w.rebuildTrees()
	}
}

// follow runs the blocks of each stage that the main worker publishes.
func (s *solverState) follow(workerIndex int, context *stepContext) {
	failure := &context.world.executor.failure
	last := uint32(0)
	for {
		syncBits := s.syncBits.Load()
		for spins := 0; syncBits == last; spins++ {
			if failure.Load() != nil {
				return
			}
			spinWait(spins)
			syncBits = s.syncBits.Load()
		}
		if syncBits == syncDone {
			return
		}
		stage := &s.stages[syncBits&0xFFFF]
		s.executeStage(stage, int32(syncBits>>16), workerIndex, false, context)
		last = syncBits
	}
}

// orchestrate runs the stages in order. The overflow color runs on this
// worker, before the other colors, because the last color to change a body
// wins. For the same reason, the joints of the overflow color come before its
// contacts.
func (s *solverState) orchestrate(workerIndex int, context *stepContext) {
	w := context.world
	colorCount := s.activeColorCount
	overflowJoints := w.constraintGraph[overflowIndex].joints
	graphSync, bodySync := int32(1), int32(1)
	profile := &w.profile
	mark := now()

	s.runStage(0, graphSync, workerIndex, context)
	graphSync++
	context.prepareJoints(overflowJoints)
	prepareOverflow(context)
	for i := range s.workerCount {
		worker := &w.workerContexts[i]
		context.anyHitEvents = context.anyHitEvents || worker.anyHitEvents
		context.anyRestitution = context.anyRestitution || worker.anyRestitution
	}
	if context.anyHitEvents {
		w.saveHitVelocities(context.states)
	}
	profile.PrepareConstraints = lap(&mark)

	for range context.subStepCount {
		stage := 1
		s.runStage(stage, bodySync, workerIndex, context)
		stage++
		bodySync++
		profile.IntegrateVelocities += lap(&mark)

		context.warmStartJoints(overflowJoints)
		warmStartOverflow(context)
		stage = s.runColorStages(stage, graphSync, workerIndex, context)
		graphSync++
		profile.WarmStart += lap(&mark)

		context.solveJoints(overflowJoints, true)
		pushOverflow(context)
		stage = s.runColorStages(stage, graphSync, workerIndex, context)
		graphSync++
		profile.SolveImpulses += lap(&mark)

		s.runStage(stage, bodySync, workerIndex, context)
		stage++
		bodySync++
		profile.IntegratePositions += lap(&mark)

		context.solveJoints(overflowJoints, false)
		solveOverflow(context)
		s.runColorStages(stage, graphSync, workerIndex, context)
		graphSync++
		profile.RelaxImpulses += lap(&mark)
	}

	stage := 3 + 3*colorCount
	if context.anyRestitution {
		for range w.restitutionIterations {
			restituteOverflow(context)
			s.runColorStages(stage, graphSync, workerIndex, context)
			graphSync++
		}
	}
	stage += colorCount
	profile.Restitution = lap(&mark)

	storeOverflow(context)
	s.runStage(stage, graphSync, workerIndex, context)
	profile.StoreImpulses = lap(&mark)
}

// runColorStages runs one stage for each active color, and returns the next
// stage index.
func (s *solverState) runColorStages(stage int, syncIndex int32, workerIndex int, context *stepContext) int {
	for range s.activeColorCount {
		s.runStage(stage, syncIndex, workerIndex, context)
		stage++
	}
	return stage
}

// solveConstraints runs the stages of the solver on the workers.
func (w *world) solveConstraints(context *stepContext, mark *stamp) {
	workers := w.workerContexts[:w.executor.activeWorkerCount()]
	for i := range workers {
		worker := &workers[i]
		worker.loadedJoints.reset(len(w.joints))
		worker.hitContacts.reset(len(w.contacts))
		worker.anyHitEvents, worker.anyRestitution = false, false
	}
	s := &w.solver
	s.buildStages(w, len(context.states), len(workers))
	s.syncBits.Store(0)
	s.orchestrator.Store(false)
	s.sideTasks = s.sideTasks[:0]
	if w.splitIslandId != nullIndex {
		s.sideTasks = append(s.sideTasks, sideSplitIsland)
	}
	if w.broadPhase.rebuildPending {
		s.sideTasks = append(s.sideTasks, sideRebuildTrees)
	}
	w.profile.SolverSetup = lap(mark)
	w.executor.parallelFor(len(s.sideTasks)+len(workers), 1, solverTask, context)
	w.profile.Constraints = lap(mark)
	w.splitIslandId = nullIndex

	w.loadedJoints.reset(len(w.joints))
	for i := range workers {
		w.loadedJoints.union(&workers[i].loadedJoints)
		if context.anyHitEvents {
			w.hitContacts.union(&workers[i].hitContacts)
		}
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

// checkHit adds a contact that hit to hits, for reportHits.
func (w *world) checkHit(c *contact, hits *bitSet) {
	if c.flags&simEnableHitEvent == 0 {
		return
	}
	for i := range c.manifolds {
		manifold := &c.manifolds[i]
		for j := range manifold.PointCount {
			if manifold.Points[j].isHit(w.hitEventThreshold) {
				hits.set(c.contactId)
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

	profile := &w.profile
	mark := now()
	context.staticSims = w.fixedSets[staticSet].bodySims
	w.bodyMoveEvents = resizeScratch(w.bodyMoveEvents, count)

	w.allocateConstraints()
	w.solveConstraints(context, &mark)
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
	profile.Transforms = lap(&mark)
	w.reportJoints()
	profile.JointEvents = lap(&mark)
	if context.anyHitEvents {
		w.reportHits()
	}
	profile.HitEvents = lap(&mark)

	w.broadPhase.trees[KinematicBody].refit()
	w.broadPhase.trees[DynamicBody].refit()
	profile.Refit = lap(&mark)
	w.executor.parallelFor(len(context.bullets), bulletMinRange, bulletTask, context)
	profile.Bullets = lap(&mark)
	for i := range workers {
		w.toiIterations.join(workers[i].toiIterations)
		for _, hit := range workers[i].sensorHits {
			sensor := &w.sensors[hit.sensorIndex]
			sensor.hits = append(sensor.hits, hit.visitor)
		}
	}
	profile.SensorHits = lap(&mark)
	for _, simIndex := range context.bullets {
		w.enlargeBulletProxies(&context.sims[simIndex])
	}
	w.bullets = context.bullets
	profile.Bullets += lap(&mark)

	if w.enableSleep {
		w.splitIslandId = workers[0].splitIslandId
		// From the end, because an island that sleeps leaves the list.
		for i := len(awake.islandIds) - 1; i >= 0; i-- {
			if !awakeIslands.get(i) {
				w.trySleepIsland(awake.islandIds[i])
			}
		}
	}
	profile.SleepIslands = lap(&mark)
}

// lap returns the milliseconds since mark, and moves mark to now. A time never
// changes a result.
func lap(mark *stamp) float32 {
	end := now()
	ms := float32(float64(end-*mark) * msPerTick)
	*mark = end
	return ms
}

// finalizeMinRange is the smallest block of bodies for one worker.
const finalizeMinRange = 8

// bulletMinRange is the smallest block of bullets for one worker.
const bulletMinRange = 8

// bulletTask sweeps the bullets. A bullet writes only its own body, and the
// hits go to the worker.
func bulletTask(startIndex, endIndex, workerIndex int, context *stepContext) {
	worker := &context.world.workerContexts[workerIndex]
	for _, simIndex := range context.bullets[startIndex:endIndex] {
		context.solveContinuous(simIndex, worker)
	}
}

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
