package b3

// DistanceJointId identifies a distance joint. It also has the functions of
// [JointId].
type DistanceJointId struct{ JointId }

// distanceJoint keeps two anchors at a distance. Along the unit vector u from
// anchor A to anchor B:
//
//	C = norm(pB - pA) - L
//	Cdot = dot(u, vB + cross(wB, rB) - vA - cross(wA, rA))
//	K = invMassA + invIA * cross(rA, u)^2 + invMassB + invIB * cross(rB, u)^2
type distanceJoint struct {
	noAngular

	length           float32
	hertz            float32
	dampingRatio     float32
	lowerSpringForce float32
	upperSpringForce float32
	minLength        float32
	maxLength        float32
	maxMotorForce    float32
	motorSpeed       float32

	impulse      float32
	lowerImpulse float32
	upperImpulse float32
	motorImpulse float32

	spring    softness
	axialMass float32

	enableSpring bool
	enableLimit  bool
	enableMotor  bool
}

// CreateDistanceJoint keeps two points at a distance, as a rod does. With a
// spring it also has a limit and a motor. Start the definition from
// [DefaultDistanceJointDef].
func CreateDistanceJoint(worldId WorldId, def *DistanceJointDef) DistanceJointId {
	def.check()
	checkFloat(def.Length, "Length")
	if def.Length <= 0 {
		panic("box3d: the Length of a distance joint must be positive")
	}
	checkNonNegative(def.Hertz, "Hertz")
	checkNonNegative(def.DampingRatio, "DampingRatio")
	checkFloat(def.MinLength, "MinLength")
	checkFloat(def.MaxLength, "MaxLength")
	checkNonNegative(def.MaxMotorForce, "MaxMotorForce")
	checkFloat(def.MotorSpeed, "MotorSpeed")
	checkForceRange(def.LowerSpringForce, def.UpperSpringForce)

	w := getWorldFromId(worldId).mustBeUnlocked()
	id := w.createJoint(&def.JointDef, &distanceJoint{
		length:           MaxFloat(def.Length, LinearSlop),
		hertz:            def.Hertz,
		dampingRatio:     def.DampingRatio,
		lowerSpringForce: def.LowerSpringForce,
		upperSpringForce: def.UpperSpringForce,
		minLength:        MaxFloat(def.MinLength, LinearSlop),
		maxLength:        MaxFloat(def.MinLength, def.MaxLength),
		maxMotorForce:    def.MaxMotorForce,
		motorSpeed:       def.MotorSpeed,
		enableSpring:     def.EnableSpring,
		enableLimit:      def.EnableLimit,
		enableMotor:      def.EnableMotor,
	})
	w.record(opCreateDistanceJoint, &worldId, def, &id)
	return DistanceJointId{id}
}

func checkForceRange(lower, upper float32) {
	if !IsValidFloat(lower) || !IsValidFloat(upper) || lower > upper {
		panic("box3d: the lower spring force must not be above the upper one")
	}
}

func (d *distanceJoint) clearImpulses() {
	d.impulse, d.lowerImpulse, d.upperImpulse = 0, 0, 0
}

// SetLength sets the rest length, in meters.
func (id DistanceJointId) SetLength(length float32) {
	checkFloat(length, "length")
	d := changePart[distanceJoint](id.JointId)
	recordJoint(id.JointId, opDistanceJointSetLength, &length)
	d.length = ClampFloat(length, LinearSlop, Huge)
	d.clearImpulses()
}

// GetLength returns the rest length, in meters.
func (id DistanceJointId) GetLength() float32 { return readPart[distanceJoint](id.JointId).length }

// GetCurrentLength returns the distance between the two anchors, in meters.
func (id DistanceJointId) GetCurrentLength() float32 {
	w, j := readJoint(id.JointId)
	_, _, offset := w.jointPose(j)
	return offset.Len()
}

// EnableSpring makes the joint soft, or rigid. A rigid joint has no limit and
// no motor.
func (id DistanceJointId) EnableSpring(enable bool) {
	changePart[distanceJoint](id.JointId).enableSpring = enable
	recordJoint(id.JointId, opDistanceJointEnableSpring, &enable)
}

// IsSpringEnabled reports whether the joint is soft.
func (id DistanceJointId) IsSpringEnabled() bool {
	return readPart[distanceJoint](id.JointId).enableSpring
}

// SetSpringForceRange limits the force of the spring, in newtons. A negative
// force pulls the bodies together.
func (id DistanceJointId) SetSpringForceRange(lowerForce, upperForce float32) {
	checkForceRange(lowerForce, upperForce)
	d := changePart[distanceJoint](id.JointId)
	recordJoint(id.JointId, opDistanceJointSetSpringForceRange, &lowerForce, &upperForce)
	d.lowerSpringForce, d.upperSpringForce = lowerForce, upperForce
}

// GetSpringForceRange returns the limits of the force of the spring, in
// newtons.
func (id DistanceJointId) GetSpringForceRange() (lowerForce, upperForce float32) {
	d := readPart[distanceJoint](id.JointId)
	return d.lowerSpringForce, d.upperSpringForce
}

// SetSpringHertz sets the stiffness of the spring, in cycles per second.
func (id DistanceJointId) SetSpringHertz(hertz float32) {
	checkNonNegative(hertz, "hertz")
	changePart[distanceJoint](id.JointId).hertz = hertz
	recordJoint(id.JointId, opDistanceJointSetSpringHertz, &hertz)
}

// GetSpringHertz returns the stiffness of the spring, in cycles per second.
func (id DistanceJointId) GetSpringHertz() float32 { return readPart[distanceJoint](id.JointId).hertz }

// SetSpringDampingRatio sets the damping of the spring. At 1 it does not
// swing.
func (id DistanceJointId) SetSpringDampingRatio(dampingRatio float32) {
	checkNonNegative(dampingRatio, "dampingRatio")
	changePart[distanceJoint](id.JointId).dampingRatio = dampingRatio
	recordJoint(id.JointId, opDistanceJointSetSpringDampingRatio, &dampingRatio)
}

// GetSpringDampingRatio returns the damping of the spring.
func (id DistanceJointId) GetSpringDampingRatio() float32 {
	return readPart[distanceJoint](id.JointId).dampingRatio
}

// EnableLimit turns the length range on or off. It needs the spring.
func (id DistanceJointId) EnableLimit(enable bool) {
	changePart[distanceJoint](id.JointId).enableLimit = enable
	recordJoint(id.JointId, opDistanceJointEnableLimit, &enable)
}

// IsLimitEnabled reports whether the length range is on.
func (id DistanceJointId) IsLimitEnabled() bool {
	return readPart[distanceJoint](id.JointId).enableLimit
}

// SetLengthRange sets the shortest and the longest length, in meters.
func (id DistanceJointId) SetLengthRange(minLength, maxLength float32) {
	checkFloat(minLength, "minLength")
	checkFloat(maxLength, "maxLength")
	d := changePart[distanceJoint](id.JointId)
	recordJoint(id.JointId, opDistanceJointSetLengthRange, &minLength, &maxLength)
	minLength = ClampFloat(minLength, LinearSlop, Huge)
	maxLength = ClampFloat(maxLength, LinearSlop, Huge)
	d.minLength = MinFloat(minLength, maxLength)
	d.maxLength = MaxFloat(minLength, maxLength)
	d.clearImpulses()
}

// GetMinLength returns the shortest length, in meters.
func (id DistanceJointId) GetMinLength() float32 {
	return readPart[distanceJoint](id.JointId).minLength
}

// GetMaxLength returns the longest length, in meters.
func (id DistanceJointId) GetMaxLength() float32 {
	return readPart[distanceJoint](id.JointId).maxLength
}

// EnableMotor turns the motor on or off. It needs the spring.
func (id DistanceJointId) EnableMotor(enable bool) {
	d := changePart[distanceJoint](id.JointId)
	recordJoint(id.JointId, opDistanceJointEnableMotor, &enable)
	if enable != d.enableMotor {
		d.motorImpulse = 0
	}
	d.enableMotor = enable
}

// IsMotorEnabled reports whether the motor is on.
func (id DistanceJointId) IsMotorEnabled() bool {
	return readPart[distanceJoint](id.JointId).enableMotor
}

// SetMotorSpeed sets the speed of the motor, in meters per second.
func (id DistanceJointId) SetMotorSpeed(motorSpeed float32) {
	checkFloat(motorSpeed, "motorSpeed")
	changePart[distanceJoint](id.JointId).motorSpeed = motorSpeed
	recordJoint(id.JointId, opDistanceJointSetMotorSpeed, &motorSpeed)
}

// GetMotorSpeed returns the speed of the motor, in meters per second.
func (id DistanceJointId) GetMotorSpeed() float32 {
	return readPart[distanceJoint](id.JointId).motorSpeed
}

// SetMaxMotorForce sets the largest force of the motor, in newtons.
func (id DistanceJointId) SetMaxMotorForce(force float32) {
	checkNonNegative(force, "force")
	changePart[distanceJoint](id.JointId).maxMotorForce = force
	recordJoint(id.JointId, opDistanceJointSetMaxMotorForce, &force)
}

// GetMaxMotorForce returns the largest force of the motor, in newtons.
func (id DistanceJointId) GetMaxMotorForce() float32 {
	return readPart[distanceJoint](id.JointId).maxMotorForce
}

// GetMotorForce returns the force of the motor in the last step, in newtons.
func (id DistanceJointId) GetMotorForce() float32 {
	return float32(getWorld(id.world0).invH * readPart[distanceJoint](id.JointId).motorImpulse)
}

func (*distanceJoint) jointType() JointType { return DistanceJoint }

// isSoft reports whether the spring, the limit and the motor work. A range
// without a length makes the joint rigid.
func (d *distanceJoint) isSoft() bool {
	return d.enableSpring && (d.minLength < d.maxLength || !d.enableLimit)
}

func (d *distanceJoint) prepare(j *joint, h float32, warmStarting bool) {
	rA, rB := j.frameA.P, j.frameB.P
	d.axialMass = j.axialMass(rA, rB, rB.Sub(rA).Add(j.deltaCenter).Normalize())
	d.spring = makeSoft(d.hertz, d.dampingRatio, h)

	if !warmStarting {
		d.clearImpulses()
		d.motorImpulse = 0
		return
	}
	// A feature that is off must not keep an impulse.
	soft := d.isSoft()
	if soft && d.hertz <= 0 {
		d.impulse = 0
	}
	if !soft || !d.enableLimit {
		d.lowerImpulse, d.upperImpulse = 0, 0
	}
	if !soft || !d.enableMotor {
		d.motorImpulse = 0
	}
}

func (d *distanceJoint) totalImpulse() float32 {
	return d.impulse + d.lowerImpulse - d.upperImpulse + d.motorImpulse
}

func (d *distanceJoint) warmStartFlat(j *joint, states []bodyState) {
	stateA, stateB := j.bodyStates(states)
	rA := RotateVector(stateA.deltaRotation, j.frameA.P)
	rB := RotateVector(stateB.deltaRotation, j.frameB.P)
	offset := stateB.deltaPosition.Sub(stateA.deltaPosition)
	axis := j.deltaCenter.Add(offset.Add(rB.Sub(rA))).Normalize()
	impulse := axis.Mul(d.totalImpulse())
	j.warmStartMoments(states, impulse, Cross(rA, impulse), Cross(rB, impulse))
}

func (d *distanceJoint) solveFlat(j *joint, step jointStep, states []bodyState) {
	stateA, stateB := j.bodyStates(states)
	vA, wA := stateA.linearVelocity, stateA.angularVelocity
	vB, wB := stateB.linearVelocity, stateB.angularVelocity
	a, b := &j.bodyA, &j.bodyB
	rA := RotateVector(stateA.deltaRotation, j.frameA.P)
	rB := RotateVector(stateB.deltaRotation, j.frameB.P)
	offset := stateB.deltaPosition.Sub(stateA.deltaPosition)
	separation := j.deltaCenter.Add(offset.Add(rB.Sub(rA)))
	axis := separation.Normalize()
	speed := func() float32 {
		return axis.Dot(vB.Sub(vA).Add(Cross(wB, rB).Sub(Cross(wA, rA))))
	}
	apply := func(impulse float32) {
		linear := axis.Mul(impulse)
		vA = MulSub(vA, a.invMass, linear)
		wA = wA.Sub(MulMV(a.invI, Cross(rA, linear)))
		vB = MulAdd(vB, b.invMass, linear)
		wB = wB.Add(MulMV(b.invI, Cross(rB, linear)))
	}
	d.solveWith(j, step, separation.Len(), speed, apply)
	j.storeVelocities(stateA, stateB, vA, wA, vB, wB)
}

// solveWith solves the joint at a length, with the speed and the impulse of a
// solver.
func (d *distanceJoint) solveWith(j *joint, step jointStep, length float32, speed func() float32, apply func(float32)) {

	if !d.isSoft() {
		bias, soft := j.soften(length-d.length, step.useBias)
		impulse := soft.impulse(d.axialMass, speed(), bias, d.impulse)
		d.impulse += impulse
		apply(impulse)
		return
	}

	if d.hertz > 0 {
		bias := float32(d.spring.biasRate * (length - d.length))
		old := d.impulse
		impulse := old + d.spring.impulse(d.axialMass, speed(), bias, old)
		d.impulse = ClampFloat(impulse, float32(d.lowerSpringForce*step.h), float32(d.upperSpringForce*step.h))
		apply(d.impulse - old)
	}
	if d.enableLimit {
		bias, soft := j.limit(length-d.minLength, step)
		apply(addPushOnly(&d.lowerImpulse, soft.impulse(d.axialMass, speed(), bias, d.lowerImpulse)))

		// The upper limit pulls, so the signs change.
		bias, soft = j.limit(d.maxLength-length, step)
		apply(-addPushOnly(&d.upperImpulse, soft.impulse(d.axialMass, -speed(), bias, d.upperImpulse)))
	}
	if d.enableMotor {
		old := d.motorImpulse
		maxImpulse := float32(step.h * d.maxMotorForce)
		impulse := float32(d.axialMass * (d.motorSpeed - speed()))
		d.motorImpulse = ClampFloat(old+impulse, -maxImpulse, maxImpulse)
		apply(d.motorImpulse - old)
	}
}

func (d *distanceJoint) force(_ *joint, _ Quat, offset Vec3, invH float32) Vec3 {
	return offset.Normalize().Mul(float32(d.totalImpulse() * invH))
}

func (d *distanceJoint) linearImpulse() float32 { return AbsFloat(d.totalImpulse()) }

func (d *distanceJoint) linearSeparation(_ *joint, _ Quat, offset Vec3) float32 {
	length := offset.Len()
	switch {
	case !d.enableSpring:
		return AbsFloat(length - d.length)
	case d.enableLimit && length < d.minLength:
		return d.minLength - length
	case d.enableLimit && length > d.maxLength:
		return length - d.maxLength
	}
	return 0
}
