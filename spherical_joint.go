package b3

// SphericalJointId identifies a spherical joint. It also has the functions of
// [JointId].
type SphericalJointId struct{ JointId }

// sphericalJoint is a ball in a socket. The cone is about the z axis of frame
// A, and the twist is about the z axis of frame B.
//
//	C = pB - pA
//	Cdot = vB + cross(wB, rB) - vA - cross(wA, rA)
type sphericalJoint struct {
	hertz           float32
	dampingRatio    float32
	targetRotation  Quat
	coneAngle       float32
	lowerTwistAngle float32
	upperTwistAngle float32
	maxMotorTorque  float32
	motorVelocity   Vec3

	pointImpulse      Vec3
	springImpulse     Vec3
	motorImpulse      Vec3
	swingImpulse      float32
	lowerTwistImpulse float32
	upperTwistImpulse float32

	swingAxis     Vec3
	swingMass     float32
	twistJacobian Vec3
	twistMass     float32
	rotationMass  Mat3
	spring        softness

	enableSpring     bool
	enableConeLimit  bool
	enableTwistLimit bool
	enableMotor      bool
}

// CreateSphericalJoint makes a ball in a socket, as for a shoulder. Start the
// definition from [DefaultSphericalJointDef].
func CreateSphericalJoint(worldId WorldId, def *SphericalJointDef) SphericalJointId {
	def.check()
	checkNonNegative(def.Hertz, "Hertz")
	checkNonNegative(def.DampingRatio, "DampingRatio")
	if !IsValidQuat(def.TargetRotation) {
		panic("box3d: the TargetRotation must be a unit quaternion")
	}
	checkConeAngle(def.ConeAngle)
	checkFloat(def.LowerTwistAngle, "LowerTwistAngle")
	checkFloat(def.UpperTwistAngle, "UpperTwistAngle")
	checkNonNegative(def.MaxMotorTorque, "MaxMotorTorque")
	if !IsValidVec3(def.MotorVelocity) {
		panic("box3d: the MotorVelocity must be valid")
	}

	lowerAngle, upperAngle := limitAngles(def.LowerTwistAngle, def.UpperTwistAngle)
	w := getWorldFromId(worldId).mustBeUnlocked()
	id := w.createJoint(&def.JointDef, &sphericalJoint{
		hertz:            def.Hertz,
		dampingRatio:     def.DampingRatio,
		targetRotation:   def.TargetRotation,
		coneAngle:        def.ConeAngle,
		lowerTwistAngle:  lowerAngle,
		upperTwistAngle:  upperAngle,
		maxMotorTorque:   def.MaxMotorTorque,
		motorVelocity:    def.MotorVelocity,
		enableSpring:     def.EnableSpring,
		enableConeLimit:  def.EnableConeLimit,
		enableTwistLimit: def.EnableTwistLimit,
		enableMotor:      def.EnableMotor,
	})
	w.record(opCreateSphericalJoint, &worldId, def, &id)
	return SphericalJointId{id}
}

func checkConeAngle(angle float32) {
	if !isValidNonNegative(angle) || angle > 0.5*Pi {
		panic("box3d: the cone angle must be from 0 to pi/2")
	}
}

// EnableConeLimit turns the cone limit on or off.
func (id SphericalJointId) EnableConeLimit(enable bool) {
	d := changePart[sphericalJoint](id.JointId)
	recordJoint(id.JointId, opSphericalJointEnableConeLimit, &enable)
	if enable != d.enableConeLimit {
		d.swingImpulse = 0
	}
	d.enableConeLimit = enable
}

// IsConeLimitEnabled reports whether the cone limit is on.
func (id SphericalJointId) IsConeLimitEnabled() bool {
	return readPart[sphericalJoint](id.JointId).enableConeLimit
}

// SetConeLimit sets the largest angle between the two z axes, in radians, from
// 0 to pi/2.
func (id SphericalJointId) SetConeLimit(angle float32) {
	checkConeAngle(angle)
	changePart[sphericalJoint](id.JointId).coneAngle = angle
	recordJoint(id.JointId, opSphericalJointSetConeLimit, &angle)
}

// GetConeLimit returns the largest angle between the two z axes, in radians.
func (id SphericalJointId) GetConeLimit() float32 {
	return readPart[sphericalJoint](id.JointId).coneAngle
}

// GetConeAngle returns the angle between the two z axes, in radians.
func (id SphericalJointId) GetConeAngle() float32 {
	readPart[sphericalJoint](id.JointId)
	return GetSwingAngle(id.frameRotation())
}

// EnableTwistLimit turns the twist limits on or off.
func (id SphericalJointId) EnableTwistLimit(enable bool) {
	d := changePart[sphericalJoint](id.JointId)
	recordJoint(id.JointId, opSphericalJointEnableTwistLimit, &enable)
	if enable != d.enableTwistLimit {
		d.lowerTwistImpulse, d.upperTwistImpulse = 0, 0
	}
	d.enableTwistLimit = enable
}

// IsTwistLimitEnabled reports whether the twist limits are on.
func (id SphericalJointId) IsTwistLimitEnabled() bool {
	return readPart[sphericalJoint](id.JointId).enableTwistLimit
}

// SetTwistLimits sets the limits of the rotation about the z axis, in radians.
// They stay a little inside a half turn on each side.
func (id SphericalJointId) SetTwistLimits(lower, upper float32) {
	checkFloat(lower, "lower")
	checkFloat(upper, "upper")
	d := changePart[sphericalJoint](id.JointId)
	recordJoint(id.JointId, opSphericalJointSetTwistLimits, &lower, &upper)
	d.lowerTwistAngle, d.upperTwistAngle = limitAngles(lower, upper)
}

// GetLowerTwistLimit returns the lower twist limit, in radians.
func (id SphericalJointId) GetLowerTwistLimit() float32 {
	return readPart[sphericalJoint](id.JointId).lowerTwistAngle
}

// GetUpperTwistLimit returns the upper twist limit, in radians.
func (id SphericalJointId) GetUpperTwistLimit() float32 {
	return readPart[sphericalJoint](id.JointId).upperTwistAngle
}

// GetTwistAngle returns the rotation about the z axis, in radians, from -pi to
// pi.
func (id SphericalJointId) GetTwistAngle() float32 {
	readPart[sphericalJoint](id.JointId)
	return GetTwistAngle(id.frameRotation())
}

// EnableSpring turns the spring on or off. It turns body B to the target
// rotation.
func (id SphericalJointId) EnableSpring(enable bool) {
	d := changePart[sphericalJoint](id.JointId)
	recordJoint(id.JointId, opSphericalJointEnableSpring, &enable)
	if enable != d.enableSpring {
		d.springImpulse = Vec3{}
	}
	d.enableSpring = enable
}

// IsSpringEnabled reports whether the spring is on.
func (id SphericalJointId) IsSpringEnabled() bool {
	return readPart[sphericalJoint](id.JointId).enableSpring
}

// SetTargetRotation sets the rotation that the spring wants. It is the one of
// frame B relative to frame A.
func (id SphericalJointId) SetTargetRotation(targetRotation Quat) {
	if !IsValidQuat(targetRotation) {
		panic("box3d: SetTargetRotation needs a unit quaternion")
	}
	changePart[sphericalJoint](id.JointId).targetRotation = targetRotation
	recordJoint(id.JointId, opSphericalJointSetTargetRotation, &targetRotation)
}

// GetTargetRotation returns the rotation that the spring wants.
func (id SphericalJointId) GetTargetRotation() Quat {
	return readPart[sphericalJoint](id.JointId).targetRotation
}

// SetSpringHertz sets the stiffness of the spring, in cycles per second.
func (id SphericalJointId) SetSpringHertz(hertz float32) {
	checkNonNegative(hertz, "hertz")
	changePart[sphericalJoint](id.JointId).hertz = hertz
	recordJoint(id.JointId, opSphericalJointSetSpringHertz, &hertz)
}

// GetSpringHertz returns the stiffness of the spring, in cycles per second.
func (id SphericalJointId) GetSpringHertz() float32 {
	return readPart[sphericalJoint](id.JointId).hertz
}

// SetSpringDampingRatio sets the damping of the spring. At 1 it does not
// swing.
func (id SphericalJointId) SetSpringDampingRatio(dampingRatio float32) {
	checkNonNegative(dampingRatio, "dampingRatio")
	changePart[sphericalJoint](id.JointId).dampingRatio = dampingRatio
	recordJoint(id.JointId, opSphericalJointSetSpringDampingRatio, &dampingRatio)
}

// GetSpringDampingRatio returns the damping of the spring.
func (id SphericalJointId) GetSpringDampingRatio() float32 {
	return readPart[sphericalJoint](id.JointId).dampingRatio
}

// EnableMotor turns the motor on or off.
func (id SphericalJointId) EnableMotor(enable bool) {
	d := changePart[sphericalJoint](id.JointId)
	recordJoint(id.JointId, opSphericalJointEnableMotor, &enable)
	if enable != d.enableMotor {
		d.motorImpulse = Vec3{}
	}
	d.enableMotor = enable
}

// IsMotorEnabled reports whether the motor is on.
func (id SphericalJointId) IsMotorEnabled() bool {
	return readPart[sphericalJoint](id.JointId).enableMotor
}

// SetMotorVelocity sets the angular velocity of the motor, in radians per
// second. It is in frame A.
func (id SphericalJointId) SetMotorVelocity(motorVelocity Vec3) {
	if !IsValidVec3(motorVelocity) {
		panic("box3d: SetMotorVelocity needs a valid velocity")
	}
	changePart[sphericalJoint](id.JointId).motorVelocity = motorVelocity
	recordJoint(id.JointId, opSphericalJointSetMotorVelocity, &motorVelocity)
}

// GetMotorVelocity returns the angular velocity of the motor, in radians per
// second. It is in frame A.
func (id SphericalJointId) GetMotorVelocity() Vec3 {
	return readPart[sphericalJoint](id.JointId).motorVelocity
}

// SetMaxMotorTorque sets the largest torque of the motor, in newton-meters.
func (id SphericalJointId) SetMaxMotorTorque(torque float32) {
	checkNonNegative(torque, "torque")
	changePart[sphericalJoint](id.JointId).maxMotorTorque = torque
	recordJoint(id.JointId, opSphericalJointSetMaxMotorTorque, &torque)
}

// GetMaxMotorTorque returns the largest torque of the motor, in newton-meters.
func (id SphericalJointId) GetMaxMotorTorque() float32 {
	return readPart[sphericalJoint](id.JointId).maxMotorTorque
}

// GetMotorTorque returns the torque of the motor in the last step, in
// newton-meters. It is in world space.
func (id SphericalJointId) GetMotorTorque() Vec3 {
	return readPart[sphericalJoint](id.JointId).motorImpulse.Mul(getWorld(id.world0).invH)
}

func (*sphericalJoint) jointType() JointType { return SphericalJoint }

func (d *sphericalJoint) prepare(j *joint, h float32, warmStarting bool) {
	coneAxis := RotateVector(j.frameA.Q, Vec3AxisZ())
	twistAxis := RotateVector(j.frameB.Q, Vec3AxisZ())

	// The swing axis is zero when the two axes are parallel.
	var swingAxis Vec3
	if d.enableConeLimit || d.enableTwistLimit {
		swingAxis = Cross(coneAxis, twistAxis).Normalize()
	}
	if d.enableConeLimit {
		d.swingMass = inverseMass(swingAxis.Dot(MulMV(j.inertiaSum, swingAxis)))
		d.swingAxis = swingAxis
	}
	if d.enableTwistLimit {
		relQ := InvMulQuat(j.frameA.Q, j.frameB.Q)
		tanHalfSwing := sqrt((float32(relQ.V.X*relQ.V.X) + float32(relQ.V.Y*relQ.V.Y)) /
			(float32(relQ.V.Z*relQ.V.Z) + float32(relQ.S*relQ.S)))
		d.twistJacobian = MulAdd(coneAxis, tanHalfSwing, Cross(swingAxis, coneAxis))
		d.twistMass = inverseMass(d.twistJacobian.Dot(MulMV(j.inertiaSum, d.twistJacobian)))
	}
	if j.fixedRotation {
		d.rotationMass = Mat3{}
	} else {
		invertTo(&d.rotationMass, &j.inertiaSum)
	}
	d.spring = makeSoft(d.hertz, d.dampingRatio, h)

	if !warmStarting {
		d.pointImpulse = Vec3{}
	}
	if !warmStarting || j.fixedRotation {
		d.springImpulse, d.motorImpulse = Vec3{}, Vec3{}
		d.swingImpulse, d.lowerTwistImpulse, d.upperTwistImpulse = 0, 0, 0
	}
}

func (d *sphericalJoint) angularImpulse(Quat, Quat) Vec3 { return d.moment() }

func (d *sphericalJoint) moment() Vec3 {
	impulse := MulSub(d.springImpulse.Add(d.motorImpulse), d.swingImpulse, d.swingAxis)
	return MulAdd(impulse, d.lowerTwistImpulse-d.upperTwistImpulse, d.twistJacobian)
}

func (d *sphericalJoint) warmStartFlat(j *joint, states []bodyState) {
	j.warmStartPoint(states, d.pointImpulse, d.moment())
}

func (d *sphericalJoint) solveFlat(j *joint, step jointStep, states []bodyState) {
	stateA, stateB := j.bodyStates(states)
	vA, wA := stateA.linearVelocity, stateA.angularVelocity
	vB, wB := stateB.linearVelocity, stateB.angularVelocity
	if !j.fixedRotation && (d.enableSpring || d.enableMotor || d.enableTwistLimit || d.enableConeLimit) {
		quatA := MulQuat(stateA.deltaRotation, j.frameA.Q)
		quatB := MulQuat(stateB.deltaRotation, j.frameB.Q)
		total := d.angularImpulse3(j, step, quatA, quatB, wB.Sub(wA))
		wA = wA.Sub(MulMV(j.bodyA.invI, total))
		wB = wB.Add(MulMV(j.bodyB.invI, total))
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

// angularImpulse3 returns the impulse of the spring, the motor and the limits
// for the relative angular velocity cdot.
func (d *sphericalJoint) angularImpulse3(j *joint, step jointStep, quatA, quatB Quat, cdot Vec3) Vec3 {
	relQ := InvMulQuat(quatA, quatB)
	invInertiaSum := j.invInertiaSum()
	var total Vec3
	add := func(impulse Vec3) {
		cdot = cdot.Add(MulMV(invInertiaSum, impulse))
		total = total.Add(impulse)
	}

	if d.enableSpring {
		bias := rotationError(quatA, relQ, d.targetRotation).Mul(d.spring.biasRate)
		impulse := d.spring.impulse3(MulMV(d.rotationMass, cdot.Add(bias)), d.springImpulse)
		d.springImpulse = d.springImpulse.Add(impulse)
		add(impulse)
	}
	if d.enableMotor {
		motorVelocity := RotateVector(quatA, d.motorVelocity)
		newImpulse := d.motorImpulse.Add(Neg(MulMV(d.rotationMass, cdot.Sub(motorVelocity))))
		maxImpulse := float32(d.maxMotorTorque * step.h)
		if length := newImpulse.Len(); length > maxImpulse {
			newImpulse = newImpulse.Mul(maxImpulse / length)
		}
		impulse := newImpulse.Sub(d.motorImpulse)
		d.motorImpulse = newImpulse
		add(impulse)
	}
	if d.enableTwistLimit {
		angle := GetTwistAngle(relQ)
		response := MulMV(invInertiaSum, d.twistJacobian)

		bias, soft := j.limit(angle-d.lowerTwistAngle, step)
		impulse := soft.impulse(d.twistMass, cdot.Dot(d.twistJacobian), bias, d.lowerTwistImpulse)
		impulse = pushOnly(&d.lowerTwistImpulse, impulse)
		cdot = MulAdd(cdot, impulse, response)
		total = MulAdd(total, impulse, d.twistJacobian)

		// The upper limit pushes back, so the signs change.
		bias, soft = j.limit(d.upperTwistAngle-angle, step)
		impulse = soft.impulse(d.twistMass, -cdot.Dot(d.twistJacobian), bias, d.upperTwistImpulse)
		impulse = pushOnly(&d.upperTwistImpulse, impulse)
		cdot = MulSub(cdot, impulse, response)
		total = MulSub(total, impulse, d.twistJacobian)
	}
	if d.enableConeLimit {
		bias, soft := j.limit(d.coneAngle-GetSwingAngle(relQ), step)
		impulse := soft.impulse(d.swingMass, -cdot.Dot(d.swingAxis), bias, d.swingImpulse)
		total = MulSub(total, pushOnly(&d.swingImpulse, impulse), d.swingAxis)
	}
	return total
}

func (d *sphericalJoint) force(_ *joint, _ Quat, _ Vec3, invH float32) Vec3 {
	return d.pointImpulse.Mul(invH)
}

func (d *sphericalJoint) linearImpulse() float32 { return d.pointImpulse.Len() }

func (d *sphericalJoint) linearSeparation(_ *joint, _ Quat, offset Vec3) float32 { return offset.Len() }

func (d *sphericalJoint) angularSeparation(_ *joint, rotationA, rotationB Quat) float32 {
	relQ := InvMulQuat(rotationA, rotationB)
	var sum float32
	if d.enableConeLimit {
		sum += MaxFloat(0, GetSwingAngle(relQ)-d.coneAngle)
	}
	if d.enableTwistLimit {
		angle := GetTwistAngle(relQ)
		sum += MaxFloat(0, d.lowerTwistAngle-angle)
		sum += MaxFloat(0, angle-d.upperTwistAngle)
	}
	return sum
}
