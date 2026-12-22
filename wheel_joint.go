package b3

// WheelJointId identifies a wheel joint. It also has the functions of
// [JointId].
type WheelJointId struct{ JointId }

// wheelJoint holds a wheel, body B, on a chassis, body A. The wheel slides on
// the x axis of frame A, as in a prismatic joint, and spins about the z axis of
// frame B. The steering turns that axis about the x axis of frame A.
type wheelJoint struct {
	suspensionHertz        float32
	suspensionDampingRatio float32
	lowerSuspensionLimit   float32
	upperSuspensionLimit   float32
	maxSpinTorque          float32
	spinSpeed              float32
	steeringHertz          float32
	steeringDampingRatio   float32
	targetSteeringAngle    float32
	maxSteeringTorque      float32
	lowerSteeringLimit     float32
	upperSteeringLimit     float32

	// acrossImpulse keeps the wheel on the suspension axis, and perpImpulse
	// holds the spin axis. With steering, perpImpulse uses its x only.
	acrossImpulse           Vec2
	perpImpulse             Vec2
	spinImpulse             float32
	suspensionSpringImpulse float32
	lowerSuspensionImpulse  float32
	upperSuspensionImpulse  float32
	steeringSpringImpulse   float32
	lowerSteeringImpulse    float32
	upperSteeringImpulse    float32

	spinMass         float32
	suspensionMass   float32
	steeringMass     float32
	suspensionSpring softness
	steeringSpring   softness

	enableSuspensionSpring bool
	enableSuspensionLimit  bool
	enableSpinMotor        bool
	enableSteering         bool
	enableSteeringLimit    bool
}

// CreateWheelJoint makes the wheel of a vehicle, with a suspension. Body A is
// the chassis and body B is the wheel. Start the definition from
// [DefaultWheelJointDef].
func CreateWheelJoint(worldId WorldId, def *WheelJointDef) WheelJointId {
	def.check()
	checkNonNegative(def.SuspensionHertz, "SuspensionHertz")
	checkNonNegative(def.SuspensionDampingRatio, "SuspensionDampingRatio")
	checkRange(def.LowerSuspensionLimit, def.UpperSuspensionLimit)
	checkNonNegative(def.MaxSpinTorque, "MaxSpinTorque")
	checkFloat(def.SpinSpeed, "SpinSpeed")
	checkNonNegative(def.SteeringHertz, "SteeringHertz")
	checkNonNegative(def.SteeringDampingRatio, "SteeringDampingRatio")
	checkFloat(def.TargetSteeringAngle, "TargetSteeringAngle")
	checkNonNegative(def.MaxSteeringTorque, "MaxSteeringTorque")
	checkRange(def.LowerSteeringLimit, def.UpperSteeringLimit)

	w := getWorldFromId(worldId).mustBeUnlocked()
	id := w.createJoint(&def.JointDef, &wheelJoint{
		suspensionHertz:        def.SuspensionHertz,
		suspensionDampingRatio: def.SuspensionDampingRatio,
		lowerSuspensionLimit:   def.LowerSuspensionLimit,
		upperSuspensionLimit:   def.UpperSuspensionLimit,
		maxSpinTorque:          def.MaxSpinTorque,
		spinSpeed:              def.SpinSpeed,
		steeringHertz:          def.SteeringHertz,
		steeringDampingRatio:   def.SteeringDampingRatio,
		targetSteeringAngle:    def.TargetSteeringAngle,
		maxSteeringTorque:      def.MaxSteeringTorque,
		lowerSteeringLimit:     def.LowerSteeringLimit,
		upperSteeringLimit:     def.UpperSteeringLimit,
		enableSuspensionSpring: def.EnableSuspensionSpring,
		enableSuspensionLimit:  def.EnableSuspensionLimit,
		enableSpinMotor:        def.EnableSpinMotor,
		enableSteering:         def.EnableSteering,
		enableSteeringLimit:    def.EnableSteeringLimit,
	})
	w.record(opCreateWheelJoint, &worldId, def, &id)
	return WheelJointId{id}
}

func checkRange(lower, upper float32) {
	checkFloat(lower, "the lower limit")
	checkFloat(upper, "the upper limit")
	if lower > upper {
		panic("box3d: the lower limit must not be above the upper limit")
	}
}

// EnableSuspension turns the spring of the suspension on or off.
func (id WheelJointId) EnableSuspension(enable bool) {
	d := changePart[wheelJoint](id.JointId)
	recordJoint(id.JointId, opWheelJointEnableSuspension, &enable)
	if enable != d.enableSuspensionSpring {
		d.suspensionSpringImpulse = 0
	}
	d.enableSuspensionSpring = enable
}

// IsSuspensionEnabled reports whether the spring of the suspension is on.
func (id WheelJointId) IsSuspensionEnabled() bool {
	return readPart[wheelJoint](id.JointId).enableSuspensionSpring
}

// SetSuspensionHertz sets the stiffness of the suspension, in cycles per
// second.
func (id WheelJointId) SetSuspensionHertz(hertz float32) {
	checkNonNegative(hertz, "hertz")
	changePart[wheelJoint](id.JointId).suspensionHertz = hertz
	recordJoint(id.JointId, opWheelJointSetSuspensionHertz, &hertz)
}

// GetSuspensionHertz returns the stiffness of the suspension, in cycles per
// second.
func (id WheelJointId) GetSuspensionHertz() float32 {
	return readPart[wheelJoint](id.JointId).suspensionHertz
}

// SetSuspensionDampingRatio sets the damping of the suspension. At 1 it does
// not swing.
func (id WheelJointId) SetSuspensionDampingRatio(dampingRatio float32) {
	checkNonNegative(dampingRatio, "dampingRatio")
	changePart[wheelJoint](id.JointId).suspensionDampingRatio = dampingRatio
	recordJoint(id.JointId, opWheelJointSetSuspensionDampingRatio, &dampingRatio)
}

// GetSuspensionDampingRatio returns the damping of the suspension.
func (id WheelJointId) GetSuspensionDampingRatio() float32 {
	return readPart[wheelJoint](id.JointId).suspensionDampingRatio
}

// EnableSuspensionLimit turns the limits of the suspension on or off.
func (id WheelJointId) EnableSuspensionLimit(enable bool) {
	d := changePart[wheelJoint](id.JointId)
	recordJoint(id.JointId, opWheelJointEnableSuspensionLimit, &enable)
	if enable != d.enableSuspensionLimit {
		d.lowerSuspensionImpulse, d.upperSuspensionImpulse = 0, 0
	}
	d.enableSuspensionLimit = enable
}

// IsSuspensionLimitEnabled reports whether the limits of the suspension are on.
func (id WheelJointId) IsSuspensionLimitEnabled() bool {
	return readPart[wheelJoint](id.JointId).enableSuspensionLimit
}

// SetSuspensionLimits sets how far the wheel can move on the x axis of frame A,
// in meters.
func (id WheelJointId) SetSuspensionLimits(lower, upper float32) {
	checkRange(lower, upper)
	d := changePart[wheelJoint](id.JointId)
	recordJoint(id.JointId, opWheelJointSetSuspensionLimits, &lower, &upper)
	if lower != d.lowerSuspensionLimit || upper != d.upperSuspensionLimit {
		d.lowerSuspensionImpulse, d.upperSuspensionImpulse = 0, 0
	}
	d.lowerSuspensionLimit, d.upperSuspensionLimit = lower, upper
}

// GetLowerSuspensionLimit returns the lower limit of the suspension, in meters.
func (id WheelJointId) GetLowerSuspensionLimit() float32 {
	return readPart[wheelJoint](id.JointId).lowerSuspensionLimit
}

// GetUpperSuspensionLimit returns the upper limit of the suspension, in meters.
func (id WheelJointId) GetUpperSuspensionLimit() float32 {
	return readPart[wheelJoint](id.JointId).upperSuspensionLimit
}

// EnableSpinMotor turns the motor of the wheel on or off.
func (id WheelJointId) EnableSpinMotor(enable bool) {
	d := changePart[wheelJoint](id.JointId)
	recordJoint(id.JointId, opWheelJointEnableSpinMotor, &enable)
	if enable != d.enableSpinMotor {
		d.spinImpulse = 0
	}
	d.enableSpinMotor = enable
}

// IsSpinMotorEnabled reports whether the motor of the wheel is on.
func (id WheelJointId) IsSpinMotorEnabled() bool {
	return readPart[wheelJoint](id.JointId).enableSpinMotor
}

// SetSpinMotorSpeed sets the speed that the motor wants, in radians per second.
func (id WheelJointId) SetSpinMotorSpeed(speed float32) {
	checkFloat(speed, "speed")
	changePart[wheelJoint](id.JointId).spinSpeed = speed
	recordJoint(id.JointId, opWheelJointSetSpinMotorSpeed, &speed)
}

// GetSpinMotorSpeed returns the speed that the motor wants, in radians per
// second.
func (id WheelJointId) GetSpinMotorSpeed() float32 {
	return readPart[wheelJoint](id.JointId).spinSpeed
}

// SetMaxSpinTorque sets the largest torque of the motor, in newton-meters.
func (id WheelJointId) SetMaxSpinTorque(torque float32) {
	checkNonNegative(torque, "torque")
	changePart[wheelJoint](id.JointId).maxSpinTorque = torque
	recordJoint(id.JointId, opWheelJointSetMaxSpinTorque, &torque)
}

// GetMaxSpinTorque returns the largest torque of the motor, in newton-meters.
func (id WheelJointId) GetMaxSpinTorque() float32 {
	return readPart[wheelJoint](id.JointId).maxSpinTorque
}

// GetSpinSpeed returns how fast the wheel spins relative to the chassis, in
// radians per second.
func (id WheelJointId) GetSpinSpeed() float32 {
	readPart[wheelJoint](id.JointId)
	w, j := readJoint(id.JointId)
	_, rotationB, _ := w.jointPose(j)
	var velocity [2]Vec3
	for i := range velocity {
		if state := w.bodyState(&w.bodies[j.edges[i].bodyId]); state != nil {
			velocity[i] = state.angularVelocity
		}
	}
	spinAxis := RotateVector(MulQuat(rotationB, j.localFrameB.Q), Vec3AxisZ())
	return velocity[1].Sub(velocity[0]).Dot(spinAxis)
}

// GetSpinTorque returns the torque of the motor in the last step, in
// newton-meters.
func (id WheelJointId) GetSpinTorque() float32 {
	return float32(getWorld(id.world0).invH * readPart[wheelJoint](id.JointId).spinImpulse)
}

// EnableSteering lets the wheel steer, or makes it point forward.
func (id WheelJointId) EnableSteering(enable bool) {
	d := changePart[wheelJoint](id.JointId)
	recordJoint(id.JointId, opWheelJointEnableSteering, &enable)
	if enable != d.enableSteering {
		d.perpImpulse = Vec2{}
		d.steeringSpringImpulse = 0
		d.lowerSteeringImpulse, d.upperSteeringImpulse = 0, 0
	}
	d.enableSteering = enable
}

// IsSteeringEnabled reports whether the wheel can steer.
func (id WheelJointId) IsSteeringEnabled() bool {
	return readPart[wheelJoint](id.JointId).enableSteering
}

// SetSteeringHertz sets the stiffness of the steering, in cycles per second.
func (id WheelJointId) SetSteeringHertz(hertz float32) {
	checkNonNegative(hertz, "hertz")
	changePart[wheelJoint](id.JointId).steeringHertz = hertz
	recordJoint(id.JointId, opWheelJointSetSteeringHertz, &hertz)
}

// GetSteeringHertz returns the stiffness of the steering, in cycles per second.
func (id WheelJointId) GetSteeringHertz() float32 {
	return readPart[wheelJoint](id.JointId).steeringHertz
}

// SetSteeringDampingRatio sets the damping of the steering. At 1 it does not
// swing.
func (id WheelJointId) SetSteeringDampingRatio(dampingRatio float32) {
	checkNonNegative(dampingRatio, "dampingRatio")
	changePart[wheelJoint](id.JointId).steeringDampingRatio = dampingRatio
	recordJoint(id.JointId, opWheelJointSetSteeringDampingRatio, &dampingRatio)
}

// GetSteeringDampingRatio returns the damping of the steering.
func (id WheelJointId) GetSteeringDampingRatio() float32 {
	return readPart[wheelJoint](id.JointId).steeringDampingRatio
}

// SetMaxSteeringTorque sets the largest torque of the steering, in
// newton-meters.
func (id WheelJointId) SetMaxSteeringTorque(torque float32) {
	checkNonNegative(torque, "torque")
	changePart[wheelJoint](id.JointId).maxSteeringTorque = torque
	recordJoint(id.JointId, opWheelJointSetMaxSteeringTorque, &torque)
}

// GetMaxSteeringTorque returns the largest torque of the steering, in
// newton-meters.
func (id WheelJointId) GetMaxSteeringTorque() float32 {
	return readPart[wheelJoint](id.JointId).maxSteeringTorque
}

// SetTargetSteeringAngle sets where the wheel must point, in radians.
func (id WheelJointId) SetTargetSteeringAngle(angle float32) {
	checkFloat(angle, "angle")
	changePart[wheelJoint](id.JointId).targetSteeringAngle = angle
	recordJoint(id.JointId, opWheelJointSetTargetSteeringAngle, &angle)
}

// GetTargetSteeringAngle returns where the wheel must point, in radians.
func (id WheelJointId) GetTargetSteeringAngle() float32 {
	return readPart[wheelJoint](id.JointId).targetSteeringAngle
}

// EnableSteeringLimit turns the limits of the steering on or off.
func (id WheelJointId) EnableSteeringLimit(enable bool) {
	d := changePart[wheelJoint](id.JointId)
	recordJoint(id.JointId, opWheelJointEnableSteeringLimit, &enable)
	if enable != d.enableSteeringLimit {
		d.lowerSteeringImpulse, d.upperSteeringImpulse = 0, 0
	}
	d.enableSteeringLimit = enable
}

// IsSteeringLimitEnabled reports whether the limits of the steering are on.
func (id WheelJointId) IsSteeringLimitEnabled() bool {
	return readPart[wheelJoint](id.JointId).enableSteeringLimit
}

// SetSteeringLimits sets how far the wheel can steer, in radians.
func (id WheelJointId) SetSteeringLimits(lower, upper float32) {
	checkRange(lower, upper)
	d := changePart[wheelJoint](id.JointId)
	recordJoint(id.JointId, opWheelJointSetSteeringLimits, &lower, &upper)
	d.lowerSteeringLimit, d.upperSteeringLimit = lower, upper
}

// GetLowerSteeringLimit returns the lower limit of the steering, in radians.
func (id WheelJointId) GetLowerSteeringLimit() float32 {
	return readPart[wheelJoint](id.JointId).lowerSteeringLimit
}

// GetUpperSteeringLimit returns the upper limit of the steering, in radians.
func (id WheelJointId) GetUpperSteeringLimit() float32 {
	return readPart[wheelJoint](id.JointId).upperSteeringLimit
}

// GetSteeringAngle returns where the wheel points, in radians.
func (id WheelJointId) GetSteeringAngle() float32 {
	readPart[wheelJoint](id.JointId)
	w, j := readJoint(id.JointId)
	rotationA, rotationB, _ := w.jointPose(j)
	axesA := MakeMatrixFromQuat(MulQuat(rotationA, j.localFrameA.Q))
	axesB := MakeMatrixFromQuat(MulQuat(rotationB, j.localFrameB.Q))
	return makeSteering(&axesA, axesB.Cz).angle()
}

// GetSteeringTorque returns the torque of the steering in the last step, in
// newton-meters. It does not count the limits.
func (id WheelJointId) GetSteeringTorque() float32 {
	return float32(getWorld(id.world0).invH * readPart[wheelJoint](id.JointId).steeringSpringImpulse)
}

func (*wheelJoint) jointType() JointType { return WheelJoint }

// steering is the rotation of the spin axis about the x axis of frame A. With
// the y and the z axis of that frame:
//
//	angle = atan2(-dot(spin, y), dot(spin, z))
type steering struct {
	axis         Vec3
	sine, cosine float32
}

func makeSteering(axesA *Mat3, spinAxis Vec3) steering {
	cosine := spinAxis.Dot(axesA.Cz)
	sine := -spinAxis.Dot(axesA.Cy)
	scale := inverseMass(float32(cosine*cosine) + float32(sine*sine))
	gradient := axesA.Cy.Mul(-cosine).Sub(axesA.Cz.Mul(sine))
	return steering{axis: Cross(spinAxis, gradient).Mul(scale), sine: sine, cosine: cosine}
}

func (s steering) angle() float32 { return Atan2(s.sine, s.cosine) }

func (d *wheelJoint) prepare(j *joint, h float32, warmStarting bool) {
	axesA, axesB := MakeMatrixFromQuat(j.frameA.Q), MakeMatrixFromQuat(j.frameB.Q)
	invInertiaSum := j.invInertiaSum()
	angularMass := func(axis Vec3) float32 { return inverseMass(axis.Dot(MulMV(invInertiaSum, axis))) }
	d.spinMass = angularMass(axesB.Cz)
	d.steeringMass = angularMass(makeSteering(&axesA, axesB.Cz).axis)

	sA, sB := Cross(j.frameA.P, axesA.Cx), Cross(j.frameB.P, axesA.Cx)
	d.suspensionMass = inverseMass(j.bodyA.invMass + j.bodyB.invMass +
		sA.Dot(MulMV(j.bodyA.invI, sA)) + sB.Dot(MulMV(j.bodyB.invI, sB)))

	d.suspensionSpring = makeSoft(d.suspensionHertz, d.suspensionDampingRatio, h)
	d.steeringSpring = makeSoft(d.steeringHertz, d.steeringDampingRatio, h)

	if !warmStarting {
		d.acrossImpulse = Vec2{}
		d.suspensionSpringImpulse = 0
		d.lowerSuspensionImpulse, d.upperSuspensionImpulse = 0, 0
	}
	if !warmStarting || j.fixedRotation {
		d.perpImpulse = Vec2{}
		d.spinImpulse, d.steeringSpringImpulse = 0, 0
		d.lowerSteeringImpulse, d.upperSteeringImpulse = 0, 0
	}
}

func (d *wheelJoint) suspensionImpulse() float32 {
	return d.suspensionSpringImpulse + d.lowerSuspensionImpulse - d.upperSuspensionImpulse
}

func (d *wheelJoint) angularImpulse(quatA, quatB Quat) Vec3 {
	axesA, axesB := MakeMatrixFromQuat(quatA), MakeMatrixFromQuat(quatB)
	spinAxis := axesB.Cz
	if d.enableSteering {
		impulse := d.steeringSpringImpulse + d.lowerSteeringImpulse - d.upperSteeringImpulse
		return blend3(d.perpImpulse.X, Cross(spinAxis, axesA.Cx), d.spinImpulse, spinAxis,
			impulse, makeSteering(&axesA, spinAxis).axis)
	}
	perpAxes := makeHingeAxes(quatA, relativeRotation(quatA, quatB))
	return blend3(d.perpImpulse.X, perpAxes.x, d.perpImpulse.Y, perpAxes.y, d.spinImpulse, spinAxis)
}

func (d *wheelJoint) warmStart(j *joint) {
	s := j.slider()
	quatA, quatB := j.rotations()
	axesA := MakeMatrixFromQuat(quatA)
	x, y, z := s.along(axesA.Cx), s.along(axesA.Cy), s.along(axesA.Cz)

	axial, across, moment := d.suspensionImpulse(), d.acrossImpulse, d.angularImpulse(quatA, quatB)
	j.applyMoments(
		blend3(axial, x.axis, across.X, y.axis, across.Y, z.axis),
		blend3(axial, x.sA, across.X, y.sA, across.Y, z.sA).Add(moment),
		blend3(axial, x.sB, across.X, y.sB, across.Y, z.sB).Add(moment))
}

func (d *wheelJoint) solve(j *joint, step jointStep) {
	s := j.slider()
	quatA, quatB := j.rotations()
	axesA, axesB := MakeMatrixFromQuat(quatA), MakeMatrixFromQuat(quatB)
	spinAxis := axesB.Cz

	if d.enableSpinMotor && !j.fixedRotation {
		old := d.spinImpulse
		cdot := j.bodyB.w.Sub(j.bodyA.w).Dot(spinAxis) - d.spinSpeed
		maxImpulse := float32(step.h * d.maxSpinTorque)
		d.spinImpulse = ClampFloat(old+float32(-d.spinMass*cdot), -maxImpulse, maxImpulse)
		j.applyAngular(spinAxis.Mul(d.spinImpulse - old))
	}

	x := s.along(axesA.Cx)
	translation := x.axis.Dot(s.offset)
	if d.enableSuspensionSpring {
		bias := float32(d.suspensionSpring.biasRate * translation)
		impulse := d.suspensionSpring.impulse(d.suspensionMass, j.speedAlong(&x), bias, d.suspensionSpringImpulse)
		d.suspensionSpringImpulse += impulse
		j.applyAlong(&x, impulse)
	}
	if d.enableSteering && !j.fixedRotation {
		d.solveSteering(j, step, makeSteering(&axesA, spinAxis))
	}
	if d.enableSuspensionLimit {
		bias, soft := j.limit(translation-d.lowerSuspensionLimit, step)
		impulse := soft.impulse(d.suspensionMass, j.speedAlong(&x), bias, d.lowerSuspensionImpulse)
		j.applyAlong(&x, addPushOnly(&d.lowerSuspensionImpulse, impulse))

		// The upper limit pushes back, so the signs change.
		bias, soft = j.limit(d.upperSuspensionLimit-translation, step)
		impulse = soft.impulse(d.suspensionMass, j.speedBack(&x), bias, d.upperSuspensionImpulse)
		j.applyBack(&x, addPushOnly(&d.upperSuspensionImpulse, impulse))
	}

	soft := j.tuning(step.useBias)
	switch {
	case j.fixedRotation:
	case d.enableSteering:
		d.solveSteeredAxis(j, soft, axesA.Cx, spinAxis)
	default:
		relQ := relativeRotation(quatA, quatB)
		perpAxes := makeHingeAxes(quatA, relQ)
		j.solveHinge(&perpAxes, perpAxes.invMass(j.invInertiaSum()), soft, relQ, &d.perpImpulse)
	}
	y, z := s.along(axesA.Cy), s.along(axesA.Cz)
	j.solveAcross(step, &s, &y, &z, &d.acrossImpulse)
}

// speedAlong returns how fast body B moves on an axis that is fixed in A.
func (j *joint) speedAlong(x *sliderAxis) float32 {
	return x.axis.Dot(j.bodyB.v.Sub(j.bodyA.v)) + x.sB.Dot(j.bodyB.w) - x.sA.Dot(j.bodyA.w)
}

// speedBack is -speedAlong. The reference adds in another order here, which
// rounds differently.
func (j *joint) speedBack(x *sliderAxis) float32 {
	return x.axis.Dot(j.bodyA.v.Sub(j.bodyB.v)) + x.sA.Dot(j.bodyA.w) - x.sB.Dot(j.bodyB.w)
}

// applyBack is applyAlong with the opposite impulse. To negate the impulse is
// not the same, because it can change the sign of a velocity of zero.
func (j *joint) applyBack(x *sliderAxis, impulse float32) {
	a, b := &j.bodyA, &j.bodyB
	linear := x.axis.Mul(impulse)
	a.v = MulAdd(a.v, a.invMass, linear)
	b.v = MulSub(b.v, b.invMass, linear)
	a.w = a.w.Add(MulMV(a.invI, x.sA.Mul(impulse)))
	b.w = b.w.Sub(MulMV(b.invI, x.sB.Mul(impulse)))
}

// applyAngularBack is applyAngular with the opposite impulse: see applyBack.
func (j *joint) applyAngularBack(impulse Vec3) {
	j.bodyA.w = j.bodyA.w.Add(MulMV(j.bodyA.invI, impulse))
	j.bodyB.w = j.bodyB.w.Sub(MulMV(j.bodyB.invI, impulse))
}

// solveSteering solves the spring and the limits of the steering.
func (d *wheelJoint) solveSteering(j *joint, step jointStep, s steering) {
	angle := s.angle()
	speed := func() float32 { return s.axis.Dot(j.bodyB.w.Sub(j.bodyA.w)) }

	old := d.steeringSpringImpulse
	bias := float32(d.steeringSpring.biasRate * UnwindAngle(angle-d.targetSteeringAngle))
	impulse := d.steeringSpring.impulse(d.steeringMass, speed(), bias, old)
	maxImpulse := float32(step.h * d.maxSteeringTorque)
	d.steeringSpringImpulse = ClampFloat(old+impulse, -maxImpulse, maxImpulse)
	j.applyAngular(s.axis.Mul(d.steeringSpringImpulse - old))

	if d.enableSteeringLimit {
		bias, soft := j.limit(angle-d.lowerSteeringLimit, step)
		impulse := soft.impulse(d.steeringMass, speed(), bias, d.lowerSteeringImpulse)
		j.applyAngular(s.axis.Mul(addPushOnly(&d.lowerSteeringImpulse, impulse)))

		// The upper limit pushes back, so the signs change.
		bias, soft = j.limit(d.upperSteeringLimit-angle, step)
		impulse = soft.impulse(d.steeringMass, -speed(), bias, d.upperSteeringImpulse)
		j.applyAngularBack(s.axis.Mul(addPushOnly(&d.upperSteeringImpulse, impulse)))
	}
}

// solveSteeredAxis keeps the spin axis perpendicular to the suspension.
func (d *wheelJoint) solveSteeredAxis(j *joint, soft softness, suspensionAxis, spinAxis Vec3) {
	axis := Cross(spinAxis, suspensionAxis)
	mass := inverseMass(axis.Dot(MulMV(j.invInertiaSum(), axis)))
	bias := float32(soft.biasRate * suspensionAxis.Dot(spinAxis))
	impulse := soft.impulse(mass, j.bodyB.w.Sub(j.bodyA.w).Dot(axis), bias, d.perpImpulse.X)
	d.perpImpulse.X += impulse
	j.bodyA.w = MulSub(j.bodyA.w, impulse, MulMV(j.bodyA.invI, axis))
	j.bodyB.w = MulAdd(j.bodyB.w, impulse, MulMV(j.bodyB.invI, axis))
}

func (d *wheelJoint) force(j *joint, rotationA Quat, _ Vec3, invH float32) Vec3 {
	impulse := Vec3{X: d.suspensionImpulse(), Y: d.acrossImpulse.X, Z: d.acrossImpulse.Y}
	return RotateVector(rotationA, RotateVector(j.localFrameA.Q, impulse.Mul(invH)))
}

func (d *wheelJoint) linearImpulse() float32 {
	return Vec3{X: d.acrossImpulse.X, Y: d.acrossImpulse.Y, Z: d.suspensionImpulse()}.Len()
}

func (d *wheelJoint) linearSeparation(_ *joint, rotationA Quat, offset Vec3) float32 {
	return axisSeparation(rotationA, offset, d.enableSuspensionLimit, d.lowerSuspensionLimit, d.upperSuspensionLimit)
}

// angularSeparation is zero, because the reference does not have it yet.
func (*wheelJoint) angularSeparation(*joint, Quat, Quat) float32 { return 0 }
