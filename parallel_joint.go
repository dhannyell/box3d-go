package b3

// ParallelJointId identifies a parallel joint. It also has the functions of
// [JointId].
type ParallelJointId struct{ JointId }

// parallelJoint is a spring that keeps the z axes of the frames parallel.
type parallelJoint struct {
	hertz        float32
	dampingRatio float32
	maxTorque    float32

	perpImpulse Vec2
	perpAxes    hingeAxes
	spring      softness
}

// CreateParallelJoint keeps a body upright with a spring. The bodies move
// freely, and turn freely about the z axis. Start the definition from
// [DefaultParallelJointDef].
func CreateParallelJoint(worldId WorldId, def *ParallelJointDef) ParallelJointId {
	def.check()
	checkNonNegative(def.Hertz, "Hertz")
	checkNonNegative(def.DampingRatio, "DampingRatio")
	checkNonNegative(def.MaxTorque, "MaxTorque")

	w := getWorldFromId(worldId).mustBeUnlocked()
	id := w.createJoint(&def.JointDef, &parallelJoint{
		hertz:        def.Hertz,
		dampingRatio: def.DampingRatio,
		maxTorque:    def.MaxTorque,
	})
	w.record(opCreateParallelJoint, &worldId, def, &id)
	return ParallelJointId{id}
}

// SetSpringHertz sets the stiffness of the spring, in cycles per second.
func (id ParallelJointId) SetSpringHertz(hertz float32) {
	checkNonNegative(hertz, "hertz")
	changePart[parallelJoint](id.JointId).hertz = hertz
	recordJoint(id.JointId, opParallelJointSetSpringHertz, &hertz)
}

// GetSpringHertz returns the stiffness of the spring, in cycles per second.
func (id ParallelJointId) GetSpringHertz() float32 {
	return readPart[parallelJoint](id.JointId).hertz
}

// SetSpringDampingRatio sets the damping of the spring. At 1 it does not swing.
func (id ParallelJointId) SetSpringDampingRatio(dampingRatio float32) {
	checkNonNegative(dampingRatio, "dampingRatio")
	changePart[parallelJoint](id.JointId).dampingRatio = dampingRatio
	recordJoint(id.JointId, opParallelJointSetSpringDampingRatio, &dampingRatio)
}

// GetSpringDampingRatio returns the damping of the spring.
func (id ParallelJointId) GetSpringDampingRatio() float32 {
	return readPart[parallelJoint](id.JointId).dampingRatio
}

// SetMaxTorque sets the largest torque of the spring, in newton-meters. Zero
// turns it off.
func (id ParallelJointId) SetMaxTorque(torque float32) {
	checkNonNegative(torque, "torque")
	changePart[parallelJoint](id.JointId).maxTorque = torque
	recordJoint(id.JointId, opParallelJointSetMaxTorque, &torque)
}

// GetMaxTorque returns the largest torque of the spring, in newton-meters.
func (id ParallelJointId) GetMaxTorque() float32 {
	return readPart[parallelJoint](id.JointId).maxTorque
}

func (*parallelJoint) jointType() JointType { return ParallelJoint }

func (d *parallelJoint) prepare(j *joint, h float32, warmStarting bool) {
	d.perpAxes = makeHingeAxes(j.frameA.Q, relativeRotation(j.frameA.Q, j.frameB.Q))
	d.spring = makeSoft(d.hertz, d.dampingRatio, h)
	if !warmStarting || j.fixedRotation || d.maxTorque == 0 {
		d.perpImpulse = Vec2{}
	}
}

func (d *parallelJoint) warmStartFlat(j *joint, states []bodyState) {
	stateA, stateB := j.bodyStates(states)
	moment := d.perpAxes.blend(d.perpImpulse)
	wA := stateA.angularVelocity.Sub(MulMV(j.bodyA.invI, moment))
	wB := stateB.angularVelocity.Add(MulMV(j.bodyB.invI, moment))
	j.storeVelocities(stateA, stateB, stateA.linearVelocity, wA, stateB.linearVelocity, wB)
}

func (d *parallelJoint) solveFlat(j *joint, step jointStep, states []bodyState) {
	if j.fixedRotation || d.maxTorque == 0 {
		return
	}
	stateA, stateB := j.bodyStates(states)
	wA, wB := stateA.angularVelocity, stateB.angularVelocity
	quatA := MulQuat(stateA.deltaRotation, j.frameA.Q)
	quatB := MulQuat(stateB.deltaRotation, j.frameB.Q)
	relQ := relativeRotation(quatA, quatB)
	d.perpAxes = makeHingeAxes(quatA, relQ)

	invMass := d.perpAxes.invMass(j.invInertiaSum())
	impulse := hingeImpulseOf(wB.Sub(wA), &d.perpAxes, invMass, d.spring, relQ, d.perpImpulse)
	angular := d.perpAxes.blend(addWithin2(&d.perpImpulse, impulse, float32(step.h*d.maxTorque)))
	wA = wA.Sub(MulMV(j.bodyA.invI, angular))
	wB = wB.Add(MulMV(j.bodyB.invI, angular))
	j.storeVelocities(stateA, stateB, stateA.linearVelocity, wA, stateB.linearVelocity, wB)
}

func (d *parallelJoint) angularImpulse(Quat, Quat) Vec3 { return d.perpAxes.blend(d.perpImpulse) }

func (*parallelJoint) force(*joint, Quat, Vec3, float32) Vec3      { return Vec3{} }
func (*parallelJoint) linearImpulse() float32                      { return 0 }
func (*parallelJoint) linearSeparation(*joint, Quat, Vec3) float32 { return 0 }

func (*parallelJoint) angularSeparation(_ *joint, rotationA, rotationB Quat) float32 {
	// The bodies can turn about the z axis, so only the rest counts.
	relQ := InvMulQuat(rotationA, rotationB)
	relQ.V.Z = 0
	return GetQuatAngle(relQ)
}
