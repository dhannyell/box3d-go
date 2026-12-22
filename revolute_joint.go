package b3

// RevoluteJointId identifies a revolute joint. It also has the functions of
// [JointId].
type RevoluteJointId struct{ JointId }

// revoluteJoint is a hinge about the z axis of the frames.
//
// The point constraint is
//
//	C = pB - pA
//	Cdot = vB + cross(wB, rB) - vA - cross(wA, rA)
//
// Two values of the relative rotation keep the axes parallel:
//
//	q = conj(qA) * qB
//	C = [q.x; q.y]
//	Jx = 0.5 * rotate(qA, q.s * ex + cross(q.v, ex))
//	Jy = 0.5 * rotate(qA, q.s * ey + cross(q.v, ey))
type revoluteJoint struct {
	hertz           float32
	dampingRatio    float32
	maxSpringTorque float32
	targetAngle     float32
	lowerAngle      float32
	upperAngle      float32
	maxMotorTorque  float32
	motorSpeed      float32

	pointImpulse  Vec3
	perpImpulse   Vec2
	springImpulse float32
	motorImpulse  float32
	lowerImpulse  float32
	upperImpulse  float32

	axis      Vec3
	perpAxes  hingeAxes
	axialMass float32
	spring    softness

	enableSpring bool
	enableLimit  bool
	enableMotor  bool
}

// maxLimitAngle keeps a limit away from a half turn, where the angle jumps.
const maxLimitAngle = float32(0.99) * Pi

// limitAngles puts two limit angles in order.
func limitAngles(angle1, angle2 float32) (lower, upper float32) {
	lower = ClampFloat(MinFloat(angle1, angle2), -maxLimitAngle, maxLimitAngle)
	upper = ClampFloat(MaxFloat(angle1, angle2), -maxLimitAngle, maxLimitAngle)
	return lower, upper
}

// CreateRevoluteJoint makes a hinge, as for a door. Body B turns about the z
// axis of the local frames. Start the definition from
// [DefaultRevoluteJointDef].
func CreateRevoluteJoint(worldId WorldId, def *RevoluteJointDef) RevoluteJointId {
	def.check()
	checkFloat(def.TargetAngle, "TargetAngle")
	checkNonNegative(def.Hertz, "Hertz")
	checkNonNegative(def.DampingRatio, "DampingRatio")
	checkNonNegative(def.MaxSpringTorque, "MaxSpringTorque")
	checkFloat(def.LowerAngle, "LowerAngle")
	checkFloat(def.UpperAngle, "UpperAngle")
	checkNonNegative(def.MaxMotorTorque, "MaxMotorTorque")
	checkFloat(def.MotorSpeed, "MotorSpeed")

	lowerAngle, upperAngle := limitAngles(def.LowerAngle, def.UpperAngle)
	w := getWorldFromId(worldId).mustBeUnlocked()
	id := w.createJoint(&def.JointDef, &revoluteJoint{
		hertz:           def.Hertz,
		dampingRatio:    def.DampingRatio,
		maxSpringTorque: def.MaxSpringTorque,
		targetAngle:     ClampFloat(def.TargetAngle, -Pi, Pi),
		lowerAngle:      lowerAngle,
		upperAngle:      upperAngle,
		maxMotorTorque:  def.MaxMotorTorque,
		motorSpeed:      def.MotorSpeed,
		enableSpring:    def.EnableSpring,
		enableLimit:     def.EnableLimit,
		enableMotor:     def.EnableMotor,
	})
	w.record(opCreateRevoluteJoint, &worldId, def, &id)
	return RevoluteJointId{id}
}

// GetAngle returns the angle of the hinge, in radians, from -pi to pi.
func (id RevoluteJointId) GetAngle() float32 {
	readPart[revoluteJoint](id.JointId)
	return GetTwistAngle(id.frameRotation())
}

// EnableLimit turns the angle limits on or off.
func (id RevoluteJointId) EnableLimit(enable bool) {
	d := changePart[revoluteJoint](id.JointId)
	recordJoint(id.JointId, opRevoluteJointEnableLimit, &enable)
	if enable != d.enableLimit {
		d.lowerImpulse, d.upperImpulse = 0, 0
	}
	d.enableLimit = enable
}

// IsLimitEnabled reports whether the angle limits are on.
func (id RevoluteJointId) IsLimitEnabled() bool {
	return readPart[revoluteJoint](id.JointId).enableLimit
}

// SetLimits sets the angle limits, in radians. They stay a little inside a
// half turn on each side.
func (id RevoluteJointId) SetLimits(lower, upper float32) {
	checkFloat(lower, "lower")
	checkFloat(upper, "upper")
	d := changePart[revoluteJoint](id.JointId)
	recordJoint(id.JointId, opRevoluteJointSetLimits, &lower, &upper)
	d.lowerAngle, d.upperAngle = limitAngles(lower, upper)
}

// GetLowerLimit returns the lower angle limit, in radians.
func (id RevoluteJointId) GetLowerLimit() float32 {
	return readPart[revoluteJoint](id.JointId).lowerAngle
}

// GetUpperLimit returns the upper angle limit, in radians.
func (id RevoluteJointId) GetUpperLimit() float32 {
	return readPart[revoluteJoint](id.JointId).upperAngle
}

// EnableSpring turns the spring on or off. It turns the hinge to the target
// angle.
func (id RevoluteJointId) EnableSpring(enable bool) {
	d := changePart[revoluteJoint](id.JointId)
	recordJoint(id.JointId, opRevoluteJointEnableSpring, &enable)
	if enable != d.enableSpring {
		d.springImpulse = 0
	}
	d.enableSpring = enable
}

// IsSpringEnabled reports whether the spring is on.
func (id RevoluteJointId) IsSpringEnabled() bool {
	return readPart[revoluteJoint](id.JointId).enableSpring
}

// SetTargetAngle sets the angle that the spring wants, in radians, from -pi to
// pi.
func (id RevoluteJointId) SetTargetAngle(angle float32) {
	if !IsValidFloat(angle) || angle < -Pi || Pi < angle {
		panic("box3d: SetTargetAngle needs an angle from -pi to pi")
	}
	changePart[revoluteJoint](id.JointId).targetAngle = angle
	recordJoint(id.JointId, opRevoluteJointSetTargetAngle, &angle)
}

// GetTargetAngle returns the angle that the spring wants, in radians.
func (id RevoluteJointId) GetTargetAngle() float32 {
	return readPart[revoluteJoint](id.JointId).targetAngle
}

// SetSpringHertz sets the stiffness of the spring, in cycles per second.
func (id RevoluteJointId) SetSpringHertz(hertz float32) {
	checkNonNegative(hertz, "hertz")
	changePart[revoluteJoint](id.JointId).hertz = hertz
	recordJoint(id.JointId, opRevoluteJointSetSpringHertz, &hertz)
}

// GetSpringHertz returns the stiffness of the spring, in cycles per second.
func (id RevoluteJointId) GetSpringHertz() float32 { return readPart[revoluteJoint](id.JointId).hertz }

// SetSpringDampingRatio sets the damping of the spring. At 1 it does not
// swing.
func (id RevoluteJointId) SetSpringDampingRatio(dampingRatio float32) {
	checkNonNegative(dampingRatio, "dampingRatio")
	changePart[revoluteJoint](id.JointId).dampingRatio = dampingRatio
	recordJoint(id.JointId, opRevoluteJointSetSpringDampingRatio, &dampingRatio)
}

// GetSpringDampingRatio returns the damping of the spring.
func (id RevoluteJointId) GetSpringDampingRatio() float32 {
	return readPart[revoluteJoint](id.JointId).dampingRatio
}

// SetMaxSpringTorque sets the largest torque of the spring, in newton-meters.
func (id RevoluteJointId) SetMaxSpringTorque(torque float32) {
	checkNonNegative(torque, "torque")
	changePart[revoluteJoint](id.JointId).maxSpringTorque = torque
	recordJoint(id.JointId, opRevoluteJointSetMaxSpringTorque, &torque)
}

// GetMaxSpringTorque returns the largest torque of the spring, in
// newton-meters.
func (id RevoluteJointId) GetMaxSpringTorque() float32 {
	return readPart[revoluteJoint](id.JointId).maxSpringTorque
}

// EnableMotor turns the motor on or off.
func (id RevoluteJointId) EnableMotor(enable bool) {
	d := changePart[revoluteJoint](id.JointId)
	recordJoint(id.JointId, opRevoluteJointEnableMotor, &enable)
	if enable != d.enableMotor {
		d.motorImpulse = 0
	}
	d.enableMotor = enable
}

// IsMotorEnabled reports whether the motor is on.
func (id RevoluteJointId) IsMotorEnabled() bool {
	return readPart[revoluteJoint](id.JointId).enableMotor
}

// SetMotorSpeed sets the speed of the motor, in radians per second.
func (id RevoluteJointId) SetMotorSpeed(motorSpeed float32) {
	checkFloat(motorSpeed, "motorSpeed")
	changePart[revoluteJoint](id.JointId).motorSpeed = motorSpeed
	recordJoint(id.JointId, opRevoluteJointSetMotorSpeed, &motorSpeed)
}

// GetMotorSpeed returns the speed of the motor, in radians per second.
func (id RevoluteJointId) GetMotorSpeed() float32 {
	return readPart[revoluteJoint](id.JointId).motorSpeed
}

// SetMaxMotorTorque sets the largest torque of the motor, in newton-meters.
func (id RevoluteJointId) SetMaxMotorTorque(torque float32) {
	checkNonNegative(torque, "torque")
	changePart[revoluteJoint](id.JointId).maxMotorTorque = torque
	recordJoint(id.JointId, opRevoluteJointSetMaxMotorTorque, &torque)
}

// GetMaxMotorTorque returns the largest torque of the motor, in newton-meters.
func (id RevoluteJointId) GetMaxMotorTorque() float32 {
	return readPart[revoluteJoint](id.JointId).maxMotorTorque
}

// GetMotorTorque returns the torque of the motor in the last step, in
// newton-meters.
func (id RevoluteJointId) GetMotorTorque() float32 {
	return float32(getWorld(id.world0).invH * readPart[revoluteJoint](id.JointId).motorImpulse)
}

func (*revoluteJoint) jointType() JointType { return RevoluteJoint }

func (d *revoluteJoint) prepare(j *joint, h float32, warmStarting bool) {
	d.axis = RotateVector(j.frameA.Q, Vec3AxisZ())
	d.axialMass = inverseMass(d.axis.Dot(MulMV(j.invInertiaSum(), d.axis)))
	d.perpAxes = makeHingeAxes(j.frameA.Q, relativeRotation(j.frameA.Q, j.frameB.Q))
	d.spring = makeSoft(d.hertz, d.dampingRatio, h)

	if !warmStarting {
		d.pointImpulse = Vec3{}
	}
	if !warmStarting || j.fixedRotation {
		d.perpImpulse = Vec2{}
		d.springImpulse, d.motorImpulse = 0, 0
		d.lowerImpulse, d.upperImpulse = 0, 0
	}
}

func (d *revoluteJoint) angularImpulse(Quat, Quat) Vec3 { return d.moment() }

func (d *revoluteJoint) moment() Vec3 {
	axialImpulse := d.springImpulse + d.motorImpulse + d.lowerImpulse - d.upperImpulse
	return MulAdd(d.perpAxes.blend(d.perpImpulse), axialImpulse, d.axis)
}

func (d *revoluteJoint) warmStartFlat(j *joint, states []bodyState) {
	j.warmStartPoint(states, d.pointImpulse, d.moment())
}

func (d *revoluteJoint) solveFlat(j *joint, step jointStep, states []bodyState) {
	stateA, stateB := j.bodyStates(states)
	vA, wA := stateA.linearVelocity, stateA.angularVelocity
	vB, wB := stateB.linearVelocity, stateB.angularVelocity
	if !j.fixedRotation {
		quatA := MulQuat(stateA.deltaRotation, j.frameA.Q)
		quatB := MulQuat(stateB.deltaRotation, j.frameB.Q)
		relQ := relativeRotation(quatA, quatB)
		if d.enableSpring || d.enableMotor || d.enableLimit {
			total, gA, gB := d.axisImpulse(j, step, GetTwistAngle(relQ), wB.Sub(wA).Dot(d.axis))
			wA = MulSub(wA, total, gA)
			wB = MulAdd(wB, total, gB)
		}

		d.perpAxes = makeHingeAxes(quatA, relQ)
		invMass := d.perpAxes.invMass(j.invInertiaSum())
		impulse := hingeImpulseOf(wB.Sub(wA), &d.perpAxes, invMass, j.tuning(step.useBias), relQ, d.perpImpulse)
		d.perpImpulse = add2(d.perpImpulse, impulse)
		angular := d.perpAxes.blend(impulse)
		wA = wA.Sub(MulMV(j.bodyA.invI, angular))
		wB = wB.Add(MulMV(j.bodyB.invI, angular))
	}

	rA := RotateVector(stateA.deltaRotation, j.frameA.P)
	rB := RotateVector(stateB.deltaRotation, j.frameB.P)
	cdot := vB.Add(Cross(wB, rB)).Sub(vA).Sub(Cross(wA, rA))
	impulse := j.pointImpulse(stateA, stateB, j.constraintSoftness, step.useBias, rA, rB, cdot, &d.pointImpulse)
	vA = MulSub(vA, j.bodyA.invMass, impulse)
	wA = wA.Sub(MulMV(j.bodyA.invI, Cross(rA, impulse)))
	vB = MulAdd(vB, j.bodyB.invMass, impulse)
	wB = wB.Add(MulMV(j.bodyB.invI, Cross(rB, impulse)))
	j.storeVelocities(stateA, stateB, vA, wA, vB, wB)
}

// axisImpulse returns the impulse of the spring, the motor and the limits for
// the speed cdot on the axis, and the response of each body to it.
func (d *revoluteJoint) axisImpulse(j *joint, step jointStep, angle, cdot float32) (total float32, gA, gB Vec3) {
	gA = MulMV(j.bodyA.invI, d.axis)
	gB = MulMV(j.bodyB.invI, d.axis)
	k := d.axis.Dot(gA.Add(gB))
	add := func(impulse float32) {
		cdot += float32(k * impulse)
		total += impulse
	}

	if d.enableSpring {
		bias := float32(d.spring.biasRate * UnwindAngle(angle-d.targetAngle))
		maxImpulse := float32(step.h * d.maxSpringTorque)
		old := d.springImpulse
		impulse := d.spring.impulse(d.axialMass, cdot, bias, old)
		d.springImpulse = old + impulse
		if d.springImpulse < -maxImpulse || maxImpulse < d.springImpulse {
			d.springImpulse = ClampFloat(d.springImpulse, -maxImpulse, maxImpulse)
			impulse = d.springImpulse - old
		}
		add(impulse)
	}
	if d.enableMotor {
		maxImpulse := float32(d.maxMotorTorque * step.h)
		old := d.motorImpulse
		impulse := ClampFloat(float32(-d.axialMass*(cdot-d.motorSpeed)), -maxImpulse-old, maxImpulse-old)
		d.motorImpulse = old + impulse
		add(impulse)
	}
	if d.enableLimit {
		bias, soft := j.limit(angle-d.lowerAngle, step)
		add(pushOnly(&d.lowerImpulse, soft.impulse(d.axialMass, cdot, bias, d.lowerImpulse)))

		// The upper limit pushes back, so the signs change.
		bias, soft = j.limit(d.upperAngle-angle, step)
		add(-pushOnly(&d.upperImpulse, soft.impulse(d.axialMass, -cdot, bias, d.upperImpulse)))
	}

	return total, gA, gB
}

func (d *revoluteJoint) force(_ *joint, _ Quat, _ Vec3, invH float32) Vec3 {
	return d.pointImpulse.Mul(invH)
}

func (d *revoluteJoint) linearImpulse() float32 { return d.pointImpulse.Len() }

func (d *revoluteJoint) linearSeparation(_ *joint, _ Quat, offset Vec3) float32 { return offset.Len() }

func (d *revoluteJoint) angularSeparation(_ *joint, rotationA, rotationB Quat) float32 {
	relQ := InvMulQuat(rotationA, rotationB)
	if d.enableLimit {
		if angle := GetTwistAngle(relQ); angle < d.lowerAngle || d.upperAngle < angle {
			return GetQuatAngle(relQ)
		}
	}
	// The hinge can turn, so only the rest counts.
	relQ.V.Z = 0
	return GetQuatAngle(relQ)
}
