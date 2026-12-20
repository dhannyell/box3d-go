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
	return ParallelJointId{w.createJoint(&def.JointDef, &parallelJoint{
		hertz:        def.Hertz,
		dampingRatio: def.DampingRatio,
		maxTorque:    def.MaxTorque,
	})}
}

// SetSpringHertz sets the stiffness of the spring, in cycles per second.
func (id ParallelJointId) SetSpringHertz(hertz float32) {
	checkNonNegative(hertz, "hertz")
	changePart[parallelJoint](id.JointId).hertz = hertz
}

// GetSpringHertz returns the stiffness of the spring, in cycles per second.
func (id ParallelJointId) GetSpringHertz() float32 {
	return readPart[parallelJoint](id.JointId).hertz
}

// SetSpringDampingRatio sets the damping of the spring. At 1 it does not swing.
func (id ParallelJointId) SetSpringDampingRatio(dampingRatio float32) {
	checkNonNegative(dampingRatio, "dampingRatio")
	changePart[parallelJoint](id.JointId).dampingRatio = dampingRatio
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

func (d *parallelJoint) warmStart(j *joint) { j.applyAngular(d.perpAxes.blend(d.perpImpulse)) }

func (d *parallelJoint) solve(j *joint, step jointStep) {
	if j.fixedRotation || d.maxTorque == 0 {
		return
	}
	quatA, quatB := j.rotations()
	relQ := relativeRotation(quatA, quatB)
	d.perpAxes = makeHingeAxes(quatA, relQ)

	old := d.perpImpulse
	invMass := d.perpAxes.invMass(j.invInertiaSum())
	d.perpImpulse = add2(old, j.hingeImpulse(&d.perpAxes, invMass, d.spring, relQ, old))
	maxImpulse := float32(step.h * d.maxTorque)
	if dot2(d.perpImpulse, d.perpImpulse) > maxImpulse*maxImpulse {
		d.perpImpulse = mulSV2(maxImpulse/length2(d.perpImpulse), d.perpImpulse)
	}
	j.applyAngular(d.perpAxes.blend(sub2(d.perpImpulse, old)))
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
