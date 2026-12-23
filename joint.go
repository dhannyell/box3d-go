package b3

import "math"

// jointEdge links a joint into the list of one body. A key is the joint id
// times two, plus the index of the edge.
type jointEdge struct {
	bodyId  int
	prevKey int
	nextKey int
}

// joint holds what every type of joint needs. The slot stays in place, so the
// sets and the colors hold ids.
type joint struct {
	userData any

	// setIndex is the solver set. An awake joint has a color in the constraint
	// graph, and any other one has nullIndex. localIndex is the place in the
	// joints of the color or of the set. All of them are nullIndex in a free
	// slot, and jointId too.
	setIndex   int
	colorIndex int
	localIndex int
	jointId    int

	// The island of the joint, and the place in its joints. A joint without a
	// dynamic body, or with a disabled one, has none.
	islandId    int
	islandIndex int

	edges [2]jointEdge

	localFrameA Transform
	localFrameB Transform

	forceThreshold  float32
	torqueThreshold float32

	constraintHertz        float32
	constraintDampingRatio float32

	drawScale float32

	// solver is the part of one type of joint. flat or copied is the same
	// solver, by how it solves.
	solver jointSolver
	flat   flatSolver
	copied copySolver

	// The rest is for the solver, from prepareJoint on.

	// These index the awake bodies. They are nullIndex for a static body.
	indexA, indexB int

	// A copy solver works on the bodies here, because an interface call would
	// move local copies to the heap.
	bodyA, bodyB solverBody
	motion       pairMotion
	inertiaSum   Mat3

	// The frames have world rotations, and points relative to the centers of
	// mass.
	frameA, frameB Transform
	deltaCenter    Vec3

	// rotationA is the rotation of body A at the start of the step.
	rotationA Quat

	// separation goes from anchor A to anchor B at the start of the step, and
	// the deltas are how far each center moved since then.
	separation     Vec3
	deltaA, deltaB Vec3

	constraintSoftness softness

	// fixedRotation is true when neither body can rotate.
	fixedRotation bool

	collideConnected bool

	// generation grows when the slot is used again, so that an old id stops
	// working.
	generation uint16
}

// jointSolver is what makes one type of joint different from the others.
type jointSolver interface {
	jointType() JointType

	// code writes or reads every field for a snapshot.
	code(c *codec)

	// prepare computes the values that hold for a whole step of sub-steps with
	// the time h. Without warmStarting it clears the impulses.
	prepare(j *joint, h float32, warmStarting bool)

	// force returns the force on body B, in world space.
	force(j *joint, rotationA Quat, offset Vec3, invH float32) Vec3

	// draw shows the joint. The frames are in world space.
	draw(d *drawer, j *joint, frameA, frameB Transform, scale float32)

	// angularImpulse is on body B, in world space. It takes the world rotations
	// of the two frames.
	angularImpulse(quatA, quatB Quat) Vec3

	// linearImpulse is the size of the impulse that the joint events compare.
	linearImpulse() float32

	// The separations tell how far the bodies are from what the joint allows.
	// The offset goes from anchor A to anchor B.
	linearSeparation(j *joint, rotationA Quat, offset Vec3) float32
	angularSeparation(j *joint, rotationA, rotationB Quat) float32
}

// jointStep is what a sub-step gives to a joint.
type jointStep struct {
	h, invH float32

	// A joint that stands for a contact is as stiff as a contact.
	contactSoftness, staticSoftness softness
	contactSpeed                    float32

	// useBias is false in the second pass, which removes the velocity that the
	// position error added.
	useBias bool
}

// noAngular is for a joint that does not act on the rotation.
type noAngular struct{}

func (noAngular) angularImpulse(Quat, Quat) Vec3               { return Vec3{} }
func (noAngular) angularSeparation(*joint, Quat, Quat) float32 { return 0 }

func checkNonNegative(value float32, name string) {
	if !isValidNonNegative(value) {
		panic("box3d: " + name + " must not be negative")
	}
}

func checkFloat(value float32, name string) {
	if !IsValidFloat(value) {
		panic("box3d: " + name + " must be a valid number")
	}
}

func (def *JointDef) check() {
	checkDef(def.internalValue)
	if !IsValidTransform(def.LocalFrameA) || !IsValidTransform(def.LocalFrameB) {
		panic("box3d: a joint needs valid local frames")
	}
	checkNonNegative(def.ForceThreshold, "ForceThreshold")
	checkNonNegative(def.TorqueThreshold, "TorqueThreshold")
	checkNonNegative(def.ConstraintHertz, "ConstraintHertz")
	checkNonNegative(def.ConstraintDampingRatio, "ConstraintDampingRatio")
	checkFloat(def.DrawScale, "DrawScale")
}

// destroyContactsBetween removes the contacts of two bodies. It wakes none of
// them.
func (w *world) destroyContactsBetween(bodyA, bodyB *body) {
	b, otherId := bodyB, bodyA.id
	if bodyA.contactCount < bodyB.contactCount {
		b, otherId = bodyA, bodyB.id
	}
	for key := b.headContactKey; key != nullIndex; {
		c, edgeIndex := &w.contacts[key>>1], key&1
		key = c.edges[edgeIndex].nextKey
		if c.edges[edgeIndex^1].bodyId == otherId {
			w.destroyContact(c, false)
		}
	}
}

// jointAllowsContact reports whether no joint keeps the shapes of two bodies
// from a contact.
func (w *world) jointAllowsContact(bodyA, bodyB *body) bool {
	b, otherId := bodyB, bodyA.id
	if bodyA.jointCount < bodyB.jointCount {
		b, otherId = bodyA, bodyB.id
	}
	for key := b.headJointKey; key != nullIndex; {
		j, edgeIndex := &w.joints[key>>1], key&1
		if !j.collideConnected && j.edges[edgeIndex^1].bodyId == otherId {
			return false
		}
		key = j.edges[edgeIndex].nextKey
	}
	return true
}

// createJoint adds a joint between two bodies. The caller checks the
// definition.
func (w *world) createJoint(def *JointDef, solver jointSolver) JointId {
	if def.BodyIdA.world0 != w.worldId || def.BodyIdB.world0 != w.worldId {
		panic("box3d: the bodies of a joint must be in its world")
	}
	if def.BodyIdA == def.BodyIdB {
		panic("box3d: a joint needs two different bodies")
	}
	bodyA, bodyB := w.bodyFromId(def.BodyIdA), w.bodyFromId(def.BodyIdB)
	if !def.CollideConnected {
		w.destroyContactsBetween(bodyA, bodyB)
	}

	jointId := w.jointIdPool.alloc()
	if jointId == len(w.joints) {
		w.joints = append(w.joints, joint{})
	}
	j := &w.joints[jointId]
	*j = joint{
		userData:               def.UserData,
		colorIndex:             nullIndex,
		jointId:                jointId,
		islandId:               nullIndex,
		islandIndex:            nullIndex,
		localFrameA:            def.LocalFrameA,
		localFrameB:            def.LocalFrameB,
		forceThreshold:         def.ForceThreshold,
		torqueThreshold:        def.TorqueThreshold,
		constraintHertz:        def.ConstraintHertz,
		constraintDampingRatio: def.ConstraintDampingRatio,
		drawScale:              def.DrawScale,
		solver:                 solver,
		flat:                   flatOf(solver),
		copied:                 copiedOf(solver),
		collideConnected:       def.CollideConnected,
		generation:             j.generation + 1,
	}
	w.linkJointEdge(j, 0, bodyA)
	w.linkJointEdge(j, 1, bodyB)

	switch {
	case bodyA.setIndex == disabledSet || bodyB.setIndex == disabledSet:
		w.addJointIndex(disabledSet, j)
	case bodyA.bodyType != DynamicBody && bodyB.bodyType != DynamicBody:
		w.addJointIndex(staticSet, j)
	case bodyA.setIndex == awakeSet || bodyB.setIndex == awakeSet:
		w.wakeBody(bodyA)
		w.wakeBody(bodyB)
		w.addJointToGraph(j)
	default:
		// Two sleeping bodies stay asleep, in one set.
		w.addJointIndex(max(bodyA.setIndex, bodyB.setIndex), j)
		if bodyA.setIndex != bodyB.setIndex && min(bodyA.setIndex, bodyB.setIndex) >= firstSleepingSet {
			w.mergeSolverSets(bodyA.setIndex, bodyB.setIndex)
		}
	}
	if j.setIndex > disabledSet {
		w.linkJointIsland(j)
	}
	return w.makeJointId(j)
}

// linkJointEdge puts an edge at the head of the list of a body.
func (w *world) linkJointEdge(j *joint, edgeIndex int, b *body) {
	key := j.jointId<<1 | edgeIndex
	j.edges[edgeIndex] = jointEdge{bodyId: b.id, prevKey: nullIndex, nextKey: b.headJointKey}
	if head := b.headJointKey; head != nullIndex {
		w.joints[head>>1].edges[head&1].prevKey = key
	}
	b.headJointKey = key
	b.jointCount++
}

func (w *world) unlinkJointEdge(j *joint, edgeIndex int) {
	edge := &j.edges[edgeIndex]
	b := &w.bodies[edge.bodyId]
	if prev := edge.prevKey; prev != nullIndex {
		w.joints[prev>>1].edges[prev&1].nextKey = edge.nextKey
	}
	if next := edge.nextKey; next != nullIndex {
		w.joints[next>>1].edges[next&1].prevKey = edge.prevKey
	}
	if b.headJointKey == j.jointId<<1|edgeIndex {
		b.headJointKey = edge.nextKey
	}
	b.jointCount--
}

// destroyJoint removes a joint. The slot keeps its generation.
func (w *world) destroyJoint(j *joint, wakeBodies bool) {
	bodyA, bodyB := &w.bodies[j.edges[0].bodyId], &w.bodies[j.edges[1].bodyId]
	w.unlinkJointEdge(j, 0)
	w.unlinkJointEdge(j, 1)
	if j.islandId != nullIndex {
		w.unlinkJointIsland(j)
	}
	if j.setIndex == awakeSet {
		w.removeJointFromGraph(j)
	} else {
		w.removeJointIndex(j)
	}

	w.jointIdPool.free(j.jointId)
	*j = joint{setIndex: nullIndex, colorIndex: nullIndex, localIndex: nullIndex, jointId: nullIndex, generation: j.generation}

	if wakeBodies {
		w.wakeBody(bodyA)
		w.wakeBody(bodyB)
	}
}

// DestroyJoint removes a joint. With wakeAttached, it wakes the two bodies.
// The bodies can collide again from the next step in which their shapes move.
func DestroyJoint(id JointId, wakeAttached bool) {
	w, j := readJoint(id)
	w.mustBeUnlocked().record(opDestroyJoint, &id, &wakeAttached)
	w.destroyJoint(j, wakeAttached)
}

func (w *world) makeJointId(j *joint) JointId {
	return JointId{index1: int32(j.jointId) + 1, world0: w.worldId, generation: j.generation}
}

// IsValid reports whether the joint exists.
func (id JointId) IsValid() bool {
	if maxWorlds <= id.world0 || id.index1 < 1 {
		return false
	}
	w := &worlds[id.world0]
	if len(w.joints) < int(id.index1) {
		return false
	}
	j := &w.joints[id.index1-1]
	return j.jointId != nullIndex && j.generation == id.generation
}

func readJoint(id JointId) (*world, *joint) {
	w := getWorld(id.world0)
	if !id.IsValid() {
		panic("box3d: the JointId is null or its joint was destroyed")
	}
	return w, &w.joints[id.index1-1]
}

func changeJoint(id JointId) (*world, *joint) {
	w, j := readJoint(id)
	return w.mustBeUnlocked(), j
}

// readPart returns the part of one type of joint.
func readPart[T any](id JointId) *T {
	_, j := readJoint(id)
	part, ok := j.solver.(any).(*T)
	if !ok {
		panic("box3d: the joint has another type than its id")
	}
	return part
}

func changePart[T any](id JointId) *T {
	part := readPart[T](id)
	getWorld(id.world0).mustBeUnlocked()
	return part
}

// GetType returns the type of the joint.
func (id JointId) GetType() JointType {
	_, j := readJoint(id)
	return j.solver.jointType()
}

// GetBodyA returns the first body of the joint.
func (id JointId) GetBodyA() BodyId {
	w, j := readJoint(id)
	return w.makeBodyId(&w.bodies[j.edges[0].bodyId])
}

// GetBodyB returns the second body of the joint.
func (id JointId) GetBodyB() BodyId {
	w, j := readJoint(id)
	return w.makeBodyId(&w.bodies[j.edges[1].bodyId])
}

// GetWorld returns the world of the joint.
func (id JointId) GetWorld() WorldId {
	w, _ := readJoint(id)
	return w.makeWorldId()
}

// SetLocalFrameA moves the frame of the joint on body A.
func (id JointId) SetLocalFrameA(localFrame Transform) {
	if !IsValidTransform(localFrame) {
		panic("box3d: SetLocalFrameA needs a valid transform")
	}
	_, j := changeJoint(id)
	recordJoint(id, opJointSetLocalFrameA, &localFrame)
	j.localFrameA = localFrame
}

// GetLocalFrameA returns the frame of the joint on body A.
func (id JointId) GetLocalFrameA() Transform {
	_, j := readJoint(id)
	return j.localFrameA
}

// SetLocalFrameB moves the frame of the joint on body B.
func (id JointId) SetLocalFrameB(localFrame Transform) {
	if !IsValidTransform(localFrame) {
		panic("box3d: SetLocalFrameB needs a valid transform")
	}
	_, j := changeJoint(id)
	recordJoint(id, opJointSetLocalFrameB, &localFrame)
	j.localFrameB = localFrame
}

// GetLocalFrameB returns the frame of the joint on body B.
func (id JointId) GetLocalFrameB() Transform {
	_, j := readJoint(id)
	return j.localFrameB
}

// SetCollideConnected lets the two bodies collide with each other, or stops
// it.
func (id JointId) SetCollideConnected(shouldCollide bool) {
	w, j := changeJoint(id)
	recordJoint(id, opJointSetCollideConnected, &shouldCollide)
	if j.collideConnected == shouldCollide {
		return
	}
	j.collideConnected = shouldCollide

	bodyA, bodyB := &w.bodies[j.edges[0].bodyId], &w.bodies[j.edges[1].bodyId]
	if !shouldCollide {
		w.destroyContactsBetween(bodyA, bodyB)
		return
	}

	// The next step looks for the pairs of a shape that moved. The shapes of
	// one body are enough.
	b := bodyB
	if bodyA.shapeCount < bodyB.shapeCount {
		b = bodyA
	}
	for shapeId := b.headShapeId; shapeId != nullIndex; shapeId = w.shapes[shapeId].nextShapeId {
		if s := &w.shapes[shapeId]; s.proxyKey != nullIndex {
			tree, proxyId := w.broadPhase.shapeProxy(s)
			tree.markMoved(tree.proxies[proxyId].node)
		}
	}
}

// GetCollideConnected reports whether the two bodies can collide with each
// other.
func (id JointId) GetCollideConnected() bool {
	_, j := readJoint(id)
	return j.collideConnected
}

// SetUserData replaces the user data of the joint.
func (id JointId) SetUserData(userData any) {
	_, j := readJoint(id)
	j.userData = userData
}

// GetUserData returns the user data of the joint.
func (id JointId) GetUserData() any {
	_, j := readJoint(id)
	return j.userData
}

// WakeBodies wakes the two bodies. Call it after a change that must move them,
// because the functions of a joint wake no body.
func (id JointId) WakeBodies() {
	w, j := changeJoint(id)
	recordJoint(id, opJointWakeBodies)
	w.wakeBody(&w.bodies[j.edges[0].bodyId])
	w.wakeBody(&w.bodies[j.edges[1].bodyId])
}

// IsAwake reports whether the next step solves the joint.
func (id JointId) IsAwake() bool {
	_, j := readJoint(id)
	return j.setIndex == awakeSet
}

// SetConstraintTuning changes how stiff the joint is. See
// [JointDef].ConstraintHertz.
func (id JointId) SetConstraintTuning(hertz, dampingRatio float32) {
	checkNonNegative(hertz, "hertz")
	checkNonNegative(dampingRatio, "dampingRatio")
	_, j := changeJoint(id)
	recordJoint(id, opJointSetConstraintTuning, &hertz, &dampingRatio)
	j.constraintHertz = hertz
	j.constraintDampingRatio = dampingRatio
}

// GetConstraintTuning returns how stiff the joint is.
func (id JointId) GetConstraintTuning() (hertz, dampingRatio float32) {
	_, j := readJoint(id)
	return j.constraintHertz, j.constraintDampingRatio
}

// SetForceThreshold sets the force that makes a joint event, in newtons.
func (id JointId) SetForceThreshold(threshold float32) {
	checkNonNegative(threshold, "threshold")
	_, j := changeJoint(id)
	recordJoint(id, opJointSetForceThreshold, &threshold)
	j.forceThreshold = threshold
}

// GetForceThreshold returns the force that makes a joint event, in newtons.
func (id JointId) GetForceThreshold() float32 {
	_, j := readJoint(id)
	return j.forceThreshold
}

// SetTorqueThreshold sets the torque that makes a joint event, in
// newton-meters.
func (id JointId) SetTorqueThreshold(threshold float32) {
	checkNonNegative(threshold, "threshold")
	_, j := changeJoint(id)
	recordJoint(id, opJointSetTorqueThreshold, &threshold)
	j.torqueThreshold = threshold
}

// GetTorqueThreshold returns the torque that makes a joint event, in
// newton-meters.
func (id JointId) GetTorqueThreshold() float32 {
	_, j := readJoint(id)
	return j.torqueThreshold
}

// jointPose returns the world rotations of the bodies, and the offset from anchor A
// to anchor B.
func (w *world) jointPose(j *joint) (rotationA, rotationB Quat, offset Vec3) {
	transformA := w.bodySim(&w.bodies[j.edges[0].bodyId]).transform
	transformB := w.bodySim(&w.bodies[j.edges[1].bodyId]).transform
	offset = TransformPoint(transformB, j.localFrameB.P).Sub(TransformPoint(transformA, j.localFrameA.P))
	return transformA.Q, transformB.Q, offset
}

// GetConstraintForce returns the force of the joint on body B in the last
// step, in newtons. It is in world space.
func (id JointId) GetConstraintForce() Vec3 {
	w, j := readJoint(id)
	return w.constraintForce(j)
}

func (w *world) constraintForce(j *joint) Vec3 {
	rotationA, _, offset := w.jointPose(j)
	return j.solver.force(j, rotationA, offset, w.invH)
}

// GetConstraintTorque returns the torque of the joint on body B in the last
// step, in newton-meters. It is in world space.
func (id JointId) GetConstraintTorque() Vec3 {
	w, j := readJoint(id)
	return w.constraintTorque(j)
}

func (w *world) constraintTorque(j *joint) Vec3 {
	rotationA, rotationB, _ := w.jointPose(j)
	quatA, quatB := MulQuat(rotationA, j.localFrameA.Q), MulQuat(rotationB, j.localFrameB.Q)
	return j.solver.angularImpulse(quatA, quatB).Mul(w.invH)
}

// GetLinearSeparation returns how far the anchors are from where the joint
// wants them, in meters.
func (id JointId) GetLinearSeparation() float32 {
	w, j := readJoint(id)
	rotationA, _, offset := w.jointPose(j)
	return j.solver.linearSeparation(j, rotationA, offset)
}

// GetAngularSeparation returns how far the rotation is from what the joint
// allows, in radians. Except for a motion lock joint, it compares the rotations
// of the bodies, and not the ones of the local frames. It is always zero for a
// wheel joint.
func (id JointId) GetAngularSeparation() float32 {
	w, j := readJoint(id)
	rotationA, rotationB, _ := w.jointPose(j)
	return j.solver.angularSeparation(j, rotationA, rotationB)
}

// GetJointEvents returns the joints that passed a threshold in the last step.
// The slice is valid until the next step or [WorldId.RestoreFromSnapshot].
func (id WorldId) GetJointEvents() JointEvents {
	return JointEvents{Events: getWorldFromId(id).mustBeUnlocked().jointEvents}
}

// CreateFilterJoint keeps the shapes of two bodies from a contact, and does
// not touch their motion. Start the definition from [DefaultFilterJointDef].
func CreateFilterJoint(worldId WorldId, def *FilterJointDef) JointId {
	def.check()
	w := getWorldFromId(worldId).mustBeUnlocked()
	id := w.createJoint(&def.JointDef, filterJoint{})
	w.record(opCreateFilterJoint, &worldId, def, &id)
	return id
}

// filterJoint solves nothing.
type filterJoint struct{ noAngular }

func (filterJoint) jointType() JointType                        { return FilterJoint }
func (filterJoint) prepare(*joint, float32, bool)               {}
func (filterJoint) force(*joint, Quat, Vec3, float32) Vec3      { return Vec3{} }
func (filterJoint) linearImpulse() float32                      { return 0 }
func (filterJoint) linearSeparation(*joint, Quat, Vec3) float32 { return 0 }

// prepareJoint gathers the bodies of a joint for a step.
func (context *stepContext) prepareJoint(j *joint) {
	w := context.world
	bodyA, bodyB := &w.bodies[j.edges[0].bodyId], &w.bodies[j.edges[1].bodyId]
	simA, simB := w.bodySim(bodyA), w.bodySim(bodyB)

	// A stiff joint jitters when the sub-steps are too slow for it.
	hertz := MinFloat(j.constraintHertz, float32(0.25*context.invH))
	j.constraintSoftness = makeSoft(hertz, j.constraintDampingRatio, context.h)

	j.indexA, j.indexB = decodeAwakeIndex(bodyA.encodeBodySimIndex()), decodeAwakeIndex(bodyB.encodeBodySimIndex())
	j.bodyA.invMass, j.bodyA.invI = simA.invMass, simA.invInertiaWorld
	j.bodyB.invMass, j.bodyB.invI = simB.invMass, simB.invInertiaWorld
	// One column at a time, for the reason in invertTo.
	sum, invIA, invIB := &j.inertiaSum, &simA.invInertiaWorld, &simB.invInertiaWorld
	sum.Cx, sum.Cy, sum.Cz = invIA.Cx.Add(invIB.Cx), invIA.Cy.Add(invIB.Cy), invIA.Cz.Add(invIB.Cz)
	j.fixedRotation = sum.Cx.Dot(Cross(sum.Cy, sum.Cz)) < scalarTiny

	// The center cancels out of the point, which keeps its precision:
	//
	//	(p - c) + rotate(q, f) = rotate(q, f - localCenter)
	j.frameA = simA.jointFrame(&j.localFrameA)
	j.frameB = simB.jointFrame(&j.localFrameB)
	j.rotationA = simA.transform.Q
	j.deltaCenter = simB.center.Sub(simA.center)
	j.separation = simB.center.Add(j.frameB.P).Sub(simA.center.Add(j.frameA.P))

	j.solver.prepare(j, context.h, w.enableWarmStarting)
}

func (sim *bodySim) jointFrame(local *Transform) Transform {
	q := sim.transform.Q
	return Transform{P: RotateVector(q, local.P.Sub(sim.localCenter)), Q: MulQuat(q, local.Q)}
}

// invInertiaSum is the sum of the inverse inertias, from prepareJoint on.
func (j *joint) invInertiaSum() Mat3 { return j.inertiaSum }

func (j *joint) loadBodies(states []bodyState) {
	stateA, stateB := &identityState, &identityState
	if j.indexA != nullIndex {
		stateA = &states[j.indexA]
	}
	if j.indexB != nullIndex {
		stateB = &states[j.indexB]
	}
	j.bodyA.v, j.bodyA.w = stateA.linearVelocity, stateA.angularVelocity
	j.bodyB.v, j.bodyB.w = stateB.linearVelocity, stateB.angularVelocity
	j.deltaA, j.deltaB = stateA.deltaPosition, stateB.deltaPosition
	// One field at a time: a literal goes through the stack, and the wide load
	// of it waits for the narrow stores.
	j.motion.offset = stateB.deltaPosition.Sub(stateA.deltaPosition)
	j.motion.rotationA, j.motion.rotationB = stateA.deltaRotation, stateB.deltaRotation
}

func (j *joint) storeBodies(states []bodyState) {
	storeBody(states, j.indexA, &j.bodyA)
	storeBody(states, j.indexB, &j.bodyB)
}

func (context *stepContext) prepareJoints(jointIds []int) {
	for _, jointId := range jointIds {
		context.prepareJoint(&context.world.joints[jointId])
	}
}

// flatSolver keeps the velocities of the bodies in locals for a whole solve.
// The gc compiler does not inline the shared helpers, so a solve that calls them
// moves the velocities through memory.
type flatSolver interface {
	warmStartFlat(j *joint, states []bodyState)
	solveFlat(j *joint, step jointStep, states []bodyState)
}

// copySolver works on copies of the velocities in the joint.
type copySolver interface {
	// warmStart applies the impulses of the last sub-step.
	warmStart(j *joint)
	solve(j *joint, step jointStep)
}

func flatOf(solver jointSolver) flatSolver {
	flat, _ := solver.(flatSolver)
	return flat
}

func copiedOf(solver jointSolver) copySolver {
	copied, _ := solver.(copySolver)
	return copied
}

// bodyStates returns the states of the bodies. A static body has the identity.
func (j *joint) bodyStates(states []bodyState) (stateA, stateB *bodyState) {
	stateA, stateB = &identityState, &identityState
	if j.indexA != nullIndex {
		stateA = &states[j.indexA]
	}
	if j.indexB != nullIndex {
		stateB = &states[j.indexB]
	}
	return stateA, stateB
}

// warmStartPoint applies an impulse at the anchors and an angular one.
func (j *joint) warmStartPoint(states []bodyState, linear, angular Vec3) {
	stateA, stateB := j.bodyStates(states)
	rA := RotateVector(stateA.deltaRotation, j.frameA.P)
	rB := RotateVector(stateB.deltaRotation, j.frameB.P)
	a, b := &j.bodyA, &j.bodyB
	vA := MulSub(stateA.linearVelocity, a.invMass, linear)
	wA := stateA.angularVelocity.Sub(MulMV(a.invI, Cross(rA, linear).Add(angular)))
	vB := MulAdd(stateB.linearVelocity, b.invMass, linear)
	wB := stateB.angularVelocity.Add(MulMV(b.invI, Cross(rB, linear).Add(angular)))
	j.storeVelocities(stateA, stateB, vA, wA, vB, wB)
}

// warmStartMoments is applyMoments for a flat solver.
func (j *joint) warmStartMoments(states []bodyState, impulse, momentA, momentB Vec3) {
	stateA, stateB := j.bodyStates(states)
	a, b := &j.bodyA, &j.bodyB
	vA := MulSub(stateA.linearVelocity, a.invMass, impulse)
	wA := stateA.angularVelocity.Sub(MulMV(a.invI, momentA))
	vB := MulAdd(stateB.linearVelocity, b.invMass, impulse)
	wB := stateB.angularVelocity.Add(MulMV(b.invI, momentB))
	j.storeVelocities(stateA, stateB, vA, wA, vB, wB)
}

// storeVelocities writes the velocities of the dynamic bodies.
func (j *joint) storeVelocities(stateA, stateB *bodyState, vA, wA, vB, wB Vec3) {
	if j.indexA != nullIndex && stateA.flags&dynamicFlag != 0 {
		stateA.linearVelocity, stateA.angularVelocity = vA, wA
	}
	if j.indexB != nullIndex && stateB.flags&dynamicFlag != 0 {
		stateB.linearVelocity, stateB.angularVelocity = vB, wB
	}
}

func (context *stepContext) warmStartJoints(jointIds []int) {
	for _, jointId := range jointIds {
		j := &context.world.joints[jointId]
		if j.flat != nil {
			j.flat.warmStartFlat(j, context.states)
			continue
		}
		if j.copied == nil {
			continue
		}
		j.loadBodies(context.states)
		j.copied.warmStart(j)
		j.storeBodies(context.states)
	}
}

func (context *stepContext) solveJoints(jointIds []int, useBias bool) {
	step := jointStep{
		h: context.h, invH: context.invH,
		contactSoftness: context.contactSoftness, staticSoftness: context.staticSoftness,
		contactSpeed: context.world.contactSpeed,
		useBias:      useBias,
	}
	for _, jointId := range jointIds {
		j := &context.world.joints[jointId]
		if j.flat != nil {
			j.flat.solveFlat(j, step, context.states)
			continue
		}
		if j.copied == nil {
			continue
		}
		j.loadBodies(context.states)
		j.copied.solve(j, step)
		j.storeBodies(context.states)
	}
}

// checkJointThresholds adds the joints that pass a threshold to loaded.
func (context *stepContext) checkJointThresholds(jointIds []int, loaded *bitSet) {
	w := context.world
	for _, jointId := range jointIds {
		j := &w.joints[jointId]
		if j.forceThreshold == math.MaxFloat32 && j.torqueThreshold == math.MaxFloat32 {
			continue
		}
		force := float32(j.solver.linearImpulse() * context.invH)
		torque := j.solver.angularImpulse(j.frameA.Q, j.frameB.Q).Mul(context.invH).Len()
		if force >= j.forceThreshold || torque >= j.torqueThreshold {
			loaded.set(jointId)
		}
	}
}

// anchors returns the anchors after the rotation of the sub-steps, relative to
// the centers of mass.
func (j *joint) anchors() (rA, rB Vec3) {
	return RotateVector(j.motion.rotationA, j.frameA.P), RotateVector(j.motion.rotationB, j.frameB.P)
}

// rotations returns the world rotations of the frames after the sub-steps.
func (j *joint) rotations() (quatA, quatB Quat) {
	return MulQuat(j.motion.rotationA, j.frameA.Q), MulQuat(j.motion.rotationB, j.frameB.Q)
}

// relativeRotation returns B relative to A, with an angle of at most pi.
func relativeRotation(quatA, quatB Quat) Quat {
	if DotQuat(quatA, quatB) < 0 {
		quatB = NegateQuat(quatB)
	}
	return InvMulQuat(quatA, quatB)
}

// frameRotation is relativeRotation for the frames of a joint outside a step.
func (id JointId) frameRotation() Quat {
	w, j := readJoint(id)
	rotationA, rotationB, _ := w.jointPose(j)
	return relativeRotation(MulQuat(rotationA, j.localFrameA.Q), MulQuat(rotationB, j.localFrameB.Q))
}

// relativeVelocity returns the velocity of anchor B as seen from anchor A.
func (j *joint) relativeVelocity(rA, rB Vec3) Vec3 {
	return j.bodyB.velocityAt(rB).Sub(j.bodyA.v).Sub(Cross(j.bodyA.w, rA))
}

// applyLinear gives an impulse at the anchors.
func (j *joint) applyLinear(rA, rB, impulse Vec3) {
	j.bodyA.pull(rA, impulse)
	j.bodyB.push(rB, impulse)
}

func (j *joint) applyAngular(impulse Vec3) {
	j.bodyA.w = j.bodyA.w.Sub(MulMV(j.bodyA.invI, impulse))
	j.bodyB.w = j.bodyB.w.Add(MulMV(j.bodyB.invI, impulse))
}

// applyCentral gives an impulse at the centers of mass, which turns no body.
func (j *joint) applyCentral(impulse Vec3) {
	j.bodyA.v = MulSub(j.bodyA.v, j.bodyA.invMass, impulse)
	j.bodyB.v = MulAdd(j.bodyB.v, j.bodyB.invMass, impulse)
}

// axialMass returns the mass that an impulse on an axis at the anchors moves.
func (j *joint) axialMass(rA, rB, axis Vec3) float32 {
	a, b := &j.bodyA, &j.bodyB
	crA, crB := Cross(rA, axis), Cross(rB, axis)
	return inverseMass(a.invMass + b.invMass + crA.Dot(MulMV(a.invI, crA)) + crB.Dot(MulMV(b.invI, crB)))
}

// inverseMass returns 1 / k, or zero when nothing can move.
func inverseMass(k float32) float32 {
	if k > 0 {
		return 1 / k
	}
	return 0
}

// rigid is the softness without a position error to remove.
var rigid = softness{massScale: 1}

// limit returns the bias and the softness of a limit. The position error c is
// negative when the bodies are past the limit. Before it, the bias lets them
// reach the limit in one sub-step, and no more.
func (j *joint) limit(c float32, step jointStep) (float32, softness) {
	if c > 0 {
		return float32(c * step.invH), rigid
	}
	return j.soften(c, step.useBias)
}

// soften returns the bias and the softness for a position error.
func (j *joint) soften(c float32, useBias bool) (float32, softness) {
	if !useBias {
		return 0, rigid
	}
	return float32(j.constraintSoftness.biasRate * c), j.constraintSoftness
}

// impulse returns the change of an impulse that stops the velocity cdot plus
// the bias.
func (s softness) impulse(mass, cdot, bias, impulse float32) float32 {
	return float32(-s.massScale*mass*(cdot+bias)) - float32(s.impulseScale*impulse)
}

// impulse3 is impulse for a velocity that the mass already multiplied.
func (s softness) impulse3(solution, impulse Vec3) Vec3 {
	return MulSub(solution.Mul(-s.massScale), s.impulseScale, impulse)
}

// impulse2 is impulse3 in a plane.
func (s softness) impulse2(solution, impulse Vec2) Vec2 {
	return sub2(mulSV2(-s.massScale, solution), mulSV2(s.impulseScale, impulse))
}

// addPushOnly adds to an impulse that cannot become negative, and returns the
// part that it added.
func addPushOnly(total *float32, delta float32) float32 {
	old := *total
	*total = MaxFloat(0, old+delta)
	return *total - old
}

// pushOnly cuts a change so that the impulse does not become negative.
func pushOnly(total *float32, delta float32) float32 {
	delta = MaxFloat(delta, -*total)
	*total += delta
	return delta
}

// addWithin adds to an impulse that has a largest size, and returns the part
// that it added.
func addWithin(total *Vec3, delta Vec3, maxImpulse float32) Vec3 {
	old := *total
	*total = old.Add(delta)
	if total.LenSq() > maxImpulse*maxImpulse {
		*total = total.Normalize().Mul(maxImpulse)
	}
	return total.Sub(old)
}

// addWithin2 is addWithin in a plane.
func addWithin2(total *Vec2, delta Vec2, maxImpulse float32) Vec2 {
	old := *total
	*total = add2(old, delta)
	if dot2(*total, *total) > maxImpulse*maxImpulse {
		*total = mulSV2(maxImpulse/length2(*total), *total)
	}
	return sub2(*total, old)
}

// tuning returns the softness of the constraint. It is rigid in the second
// pass, which has no position error to remove.
func (j *joint) tuning(useBias bool) softness {
	if useBias {
		return j.constraintSoftness
	}
	return rigid
}

// hingeAxes are the two axes of a constraint that keeps the z axes of the
// frames parallel. Its position error is the x and the y of the relative
// rotation.
type hingeAxes struct{ x, y Vec3 }

func makeHingeAxes(quatA, relQ Quat) hingeAxes {
	jacobian := func(axis Vec3) Vec3 {
		return RotateVector(quatA, axis.Mul(relQ.S).Add(Cross(relQ.V, axis))).Mul(0.5)
	}
	return hingeAxes{x: jacobian(Vec3AxisX()), y: jacobian(Vec3AxisY())}
}

func (a *hingeAxes) blend(impulse Vec2) Vec3 { return Blend2(impulse.X, a.x, impulse.Y, a.y) }

func (a *hingeAxes) invMass(invInertiaSum Mat3) mat2 {
	kxx := a.x.Dot(MulMV(invInertiaSum, a.x))
	kyy := a.y.Dot(MulMV(invInertiaSum, a.y))
	kxy := a.x.Dot(MulMV(invInertiaSum, a.y))
	return mat2{cx: Vec2{X: kxx, Y: kxy}, cy: Vec2{X: kxy, Y: kyy}}
}

// hingeImpulse returns the change of an impulse that keeps the z axes parallel.
func (j *joint) hingeImpulse(axes *hingeAxes, invMass mat2, soft softness, relQ Quat, impulse Vec2) Vec2 {
	return hingeImpulseOf(j.bodyB.w.Sub(j.bodyA.w), axes, invMass, soft, relQ, impulse)
}

// hingeImpulseOf is hingeImpulse for the relative angular velocity wRel.
func hingeImpulseOf(wRel Vec3, axes *hingeAxes, invMass mat2, soft softness, relQ Quat, impulse Vec2) Vec2 {
	cdot := Vec2{X: wRel.Dot(axes.x), Y: wRel.Dot(axes.y)}
	bias := mulSV2(soft.biasRate, Vec2{X: relQ.V.X, Y: relQ.V.Y})
	return soft.impulse2(solve2(invMass, add2(cdot, bias)), impulse)
}

func (j *joint) solveHinge(axes *hingeAxes, invMass mat2, soft softness, relQ Quat, total *Vec2) {
	impulse := j.hingeImpulse(axes, invMass, soft, relQ, *total)
	*total = add2(*total, impulse)
	j.applyAngular(axes.blend(impulse))
}

// pointImpulse returns the impulse that keeps the anchors together, and adds it
// to total. The velocity cdot is the one of anchor B as seen from anchor A.
func (j *joint) pointImpulse(stateA, stateB *bodyState, spring softness, useBias bool, rA, rB, cdot Vec3, total *Vec3) Vec3 {
	soft := rigid
	if useBias {
		separation := stateB.deltaPosition.Sub(stateA.deltaPosition).Add(rB.Sub(rA)).Add(j.deltaCenter)
		cdot = cdot.Add(separation.Mul(spring.biasRate))
		soft = spring
	}
	impulse := soft.impulse3(j.solvePointMass(rA, rB, cdot), *total)
	*total = total.Add(impulse)
	return impulse
}

// rotationError returns the world rotation from a target to the relative
// rotation of the frames.
func rotationError(quatA, relQ, target Quat) Vec3 {
	return Neg(RotateVector(quatA, deltaQuatToRotation(relQ, target)))
}

// solvePointMass solves K * x = rhs for the point constraint, with
//
//	K = (1/mA + 1/mB) * E - skew(rA) * invIA * skew(rA) - skew(rB) * invIB * skew(rB)
func (j *joint) solvePointMass(rA, rB, rhs Vec3) Vec3 {
	iA, iB := &j.bodyA.invI, &j.bodyB.invI

	axy := float32(rA.Z*iA.Cy.Y) - float32(rA.Y*iA.Cz.Y)
	axz := float32(rA.Z*iA.Cy.Z) - float32(rA.Y*iA.Cz.Z)
	ay := iA.Cz.Mul(rA.X).Sub(iA.Cx.Mul(rA.Z))
	az := iA.Cx.Mul(rA.Y).Sub(iA.Cy.Mul(rA.X))

	bxy := float32(rB.Z*iB.Cy.Y) - float32(rB.Y*iB.Cz.Y)
	bxz := float32(rB.Z*iB.Cy.Z) - float32(rB.Y*iB.Cz.Z)
	by := iB.Cz.Mul(rB.X).Sub(iB.Cx.Mul(rB.Z))
	bz := iB.Cx.Mul(rB.Y).Sub(iB.Cy.Mul(rB.X))

	m := j.bodyA.invMass + j.bodyB.invMass
	kxx := (float32(axy*rA.Z) - float32(axz*rA.Y)) + (float32(bxy*rB.Z) - float32(bxz*rB.Y)) + m
	kyy := (float32(ay.Z*rA.X) - float32(ay.X*rA.Z)) + (float32(by.Z*rB.X) - float32(by.X*rB.Z)) + m
	kzz := (float32(az.X*rA.Y) - float32(az.Y*rA.X)) + (float32(bz.X*rB.Y) - float32(bz.Y*rB.X)) + m
	kxy := (float32(ay.Y*rA.Z) - float32(ay.Z*rA.Y)) + (float32(by.Y*rB.Z) - float32(by.Z*rB.Y))
	kxz := (float32(az.Y*rA.Z) - float32(az.Z*rA.Y)) + (float32(bz.Y*rB.Z) - float32(bz.Z*rB.Y))
	kyz := (float32(az.Z*rA.X) - float32(az.X*rA.Z)) + (float32(bz.Z*rB.X) - float32(bz.X*rB.Z))

	cxx := float32(kyy*kzz) - float32(kyz*kyz)
	cyy := float32(kxx*kzz) - float32(kxz*kxz)
	czz := float32(kxx*kyy) - float32(kxy*kxy)
	cxy := float32(kxz*kyz) - float32(kxy*kzz)
	cxz := float32(kxy*kyz) - float32(kyy*kxz)
	cyz := float32(kxy*kxz) - float32(kxx*kyz)

	det := float32(kxx*cxx) + float32(kxy*cxy) + float32(kxz*cxz)
	if AbsFloat(det) <= scalarTiny {
		return Vec3{}
	}
	invDet := 1 / det
	return Vec3{
		X: float32(invDet * (float32(cxx*rhs.X) + float32(cxy*rhs.Y) + float32(cxz*rhs.Z))),
		Y: float32(invDet * (float32(cxy*rhs.X) + float32(cyy*rhs.Y) + float32(cyz*rhs.Z))),
		Z: float32(invDet * (float32(cxz*rhs.X) + float32(cyz*rhs.Y) + float32(czz*rhs.Z))),
	}
}
