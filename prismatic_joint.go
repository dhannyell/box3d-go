package b3

// PrismaticJointId identifies a prismatic joint. It also has the functions of
// [JointId].
type PrismaticJointId struct{ JointId }

// prismaticJoint lets body B slide along the x axis of frame A, and keeps its
// rotation. With d = pB - pA and an axis that is fixed in A:
//
//	C = dot(axis, d)
//	Cdot = dot(axis, vB + cross(wB, rB) - vA - cross(wA, rA + d))
//	J = [-axis, -cross(rA + d, axis), axis, cross(rB, axis)]
//
// The y and the z axis of frame A hold C at zero in the same way.
type prismaticJoint struct {
	hertz             float32
	dampingRatio      float32
	targetTranslation float32
	lowerTranslation  float32
	upperTranslation  float32
	maxMotorForce     float32
	motorSpeed        float32

	perpImpulse     Vec2
	rotationImpulse Vec3
	springImpulse   float32
	motorImpulse    float32
	lowerImpulse    float32
	upperImpulse    float32

	// axes holds the axes of frame A at the start of the step.
	axes         Mat3
	rotationMass Mat3
	spring       softness

	enableSpring bool
	enableLimit  bool
	enableMotor  bool
}

// CreatePrismaticJoint makes a slider, as for an elevator. Body B moves along
// the x axis of the local frames and does not turn. Start the definition from
// [DefaultPrismaticJointDef].
func CreatePrismaticJoint(worldId WorldId, def *PrismaticJointDef) PrismaticJointId {
	def.check()
	checkNonNegative(def.Hertz, "Hertz")
	checkNonNegative(def.DampingRatio, "DampingRatio")
	checkFloat(def.TargetTranslation, "TargetTranslation")
	checkFloat(def.LowerTranslation, "LowerTranslation")
	checkFloat(def.UpperTranslation, "UpperTranslation")
	if def.LowerTranslation > def.UpperTranslation {
		panic("box3d: the LowerTranslation must not be above the UpperTranslation")
	}
	checkNonNegative(def.MaxMotorForce, "MaxMotorForce")
	checkFloat(def.MotorSpeed, "MotorSpeed")

	w := getWorldFromId(worldId).mustBeUnlocked()
	id := w.createJoint(&def.JointDef, &prismaticJoint{
		hertz:             def.Hertz,
		dampingRatio:      def.DampingRatio,
		targetTranslation: def.TargetTranslation,
		lowerTranslation:  def.LowerTranslation,
		upperTranslation:  def.UpperTranslation,
		maxMotorForce:     def.MaxMotorForce,
		motorSpeed:        def.MotorSpeed,
		enableSpring:      def.EnableSpring,
		enableLimit:       def.EnableLimit,
		enableMotor:       def.EnableMotor,
	})
	w.record(opCreatePrismaticJoint, &worldId, def, &id)
	return PrismaticJointId{id}
}

// EnableLimit turns the translation limits on or off.
func (id PrismaticJointId) EnableLimit(enable bool) {
	d := changePart[prismaticJoint](id.JointId)
	recordJoint(id.JointId, opPrismaticJointEnableLimit, &enable)
	if enable != d.enableLimit {
		d.lowerImpulse, d.upperImpulse = 0, 0
	}
	d.enableLimit = enable
}

// IsLimitEnabled reports whether the translation limits are on.
func (id PrismaticJointId) IsLimitEnabled() bool {
	return readPart[prismaticJoint](id.JointId).enableLimit
}

// SetLimits sets the translation limits, in meters.
func (id PrismaticJointId) SetLimits(lower, upper float32) {
	checkFloat(lower, "lower")
	checkFloat(upper, "upper")
	d := changePart[prismaticJoint](id.JointId)
	recordJoint(id.JointId, opPrismaticJointSetLimits, &lower, &upper)
	d.lowerTranslation = MinFloat(lower, upper)
	d.upperTranslation = MaxFloat(lower, upper)
}

// GetLowerLimit returns the lower translation limit, in meters.
func (id PrismaticJointId) GetLowerLimit() float32 {
	return readPart[prismaticJoint](id.JointId).lowerTranslation
}

// GetUpperLimit returns the upper translation limit, in meters.
func (id PrismaticJointId) GetUpperLimit() float32 {
	return readPart[prismaticJoint](id.JointId).upperTranslation
}

// GetTranslation returns how far body B is along the axis, in meters.
func (id PrismaticJointId) GetTranslation() float32 {
	readPart[prismaticJoint](id.JointId)
	w, j := readJoint(id.JointId)
	transformA := w.bodySim(&w.bodies[j.edges[0].bodyId]).transform
	transformB := w.bodySim(&w.bodies[j.edges[1].bodyId]).transform
	axis := RotateVector(transformA.Q, RotateVector(j.localFrameA.Q, Vec3AxisX()))
	anchorA := RotateVector(transformA.Q, j.localFrameA.P)
	anchorB := RotateVector(transformB.Q, j.localFrameB.P)
	return transformB.P.Sub(transformA.P).Add(anchorB.Sub(anchorA)).Dot(axis)
}

// GetSpeed returns how fast the translation grows, in meters per second.
func (id PrismaticJointId) GetSpeed() float32 {
	readPart[prismaticJoint](id.JointId)
	w, j := readJoint(id.JointId)
	bodyA, bodyB := &w.bodies[j.edges[0].bodyId], &w.bodies[j.edges[1].bodyId]
	simA, simB := w.bodySim(bodyA), w.bodySim(bodyB)
	var a, b solverBody
	if state := w.bodyState(bodyA); state != nil {
		a.v, a.w = state.linearVelocity, state.angularVelocity
	}
	if state := w.bodyState(bodyB); state != nil {
		b.v, b.w = state.linearVelocity, state.angularVelocity
	}

	axis := RotateVector(simA.transform.Q, RotateVector(j.localFrameA.Q, Vec3AxisX()))
	rA := RotateVector(simA.transform.Q, j.localFrameA.P.Sub(simA.localCenter))
	rB := RotateVector(simB.transform.Q, j.localFrameB.P.Sub(simB.localCenter))
	d := simB.center.Sub(simA.center).Add(rB.Sub(rA))

	// The axis turns with body A.
	return d.Dot(Cross(a.w, axis)) + axis.Dot(b.velocityAt(rB).Sub(a.velocityAt(rA)))
}

// EnableSpring turns the spring on or off. It moves body B to the target
// translation.
func (id PrismaticJointId) EnableSpring(enable bool) {
	d := changePart[prismaticJoint](id.JointId)
	recordJoint(id.JointId, opPrismaticJointEnableSpring, &enable)
	if enable != d.enableSpring {
		d.springImpulse = 0
	}
	d.enableSpring = enable
}

// IsSpringEnabled reports whether the spring is on.
func (id PrismaticJointId) IsSpringEnabled() bool {
	return readPart[prismaticJoint](id.JointId).enableSpring
}

// SetTargetTranslation sets the translation that the spring wants, in meters.
func (id PrismaticJointId) SetTargetTranslation(translation float32) {
	checkFloat(translation, "translation")
	changePart[prismaticJoint](id.JointId).targetTranslation = translation
	recordJoint(id.JointId, opPrismaticJointSetTargetTranslation, &translation)
}

// GetTargetTranslation returns the translation that the spring wants, in
// meters.
func (id PrismaticJointId) GetTargetTranslation() float32 {
	return readPart[prismaticJoint](id.JointId).targetTranslation
}

// SetSpringHertz sets the stiffness of the spring, in cycles per second.
func (id PrismaticJointId) SetSpringHertz(hertz float32) {
	checkNonNegative(hertz, "hertz")
	changePart[prismaticJoint](id.JointId).hertz = hertz
	recordJoint(id.JointId, opPrismaticJointSetSpringHertz, &hertz)
}

// GetSpringHertz returns the stiffness of the spring, in cycles per second.
func (id PrismaticJointId) GetSpringHertz() float32 {
	return readPart[prismaticJoint](id.JointId).hertz
}

// SetSpringDampingRatio sets the damping of the spring. At 1 it does not
// swing.
func (id PrismaticJointId) SetSpringDampingRatio(dampingRatio float32) {
	checkNonNegative(dampingRatio, "dampingRatio")
	changePart[prismaticJoint](id.JointId).dampingRatio = dampingRatio
	recordJoint(id.JointId, opPrismaticJointSetSpringDampingRatio, &dampingRatio)
}

// GetSpringDampingRatio returns the damping of the spring.
func (id PrismaticJointId) GetSpringDampingRatio() float32 {
	return readPart[prismaticJoint](id.JointId).dampingRatio
}

// EnableMotor turns the motor on or off.
func (id PrismaticJointId) EnableMotor(enable bool) {
	d := changePart[prismaticJoint](id.JointId)
	recordJoint(id.JointId, opPrismaticJointEnableMotor, &enable)
	if enable != d.enableMotor {
		d.motorImpulse = 0
	}
	d.enableMotor = enable
}

// IsMotorEnabled reports whether the motor is on.
func (id PrismaticJointId) IsMotorEnabled() bool {
	return readPart[prismaticJoint](id.JointId).enableMotor
}

// SetMotorSpeed sets the speed of the motor, in meters per second.
func (id PrismaticJointId) SetMotorSpeed(motorSpeed float32) {
	checkFloat(motorSpeed, "motorSpeed")
	changePart[prismaticJoint](id.JointId).motorSpeed = motorSpeed
	recordJoint(id.JointId, opPrismaticJointSetMotorSpeed, &motorSpeed)
}

// GetMotorSpeed returns the speed of the motor, in meters per second.
func (id PrismaticJointId) GetMotorSpeed() float32 {
	return readPart[prismaticJoint](id.JointId).motorSpeed
}

// SetMaxMotorForce sets the largest force of the motor, in newtons.
func (id PrismaticJointId) SetMaxMotorForce(force float32) {
	checkNonNegative(force, "force")
	changePart[prismaticJoint](id.JointId).maxMotorForce = force
	recordJoint(id.JointId, opPrismaticJointSetMaxMotorForce, &force)
}

// GetMaxMotorForce returns the largest force of the motor, in newtons.
func (id PrismaticJointId) GetMaxMotorForce() float32 {
	return readPart[prismaticJoint](id.JointId).maxMotorForce
}

// GetMotorForce returns the force of the motor in the last step, in newtons.
func (id PrismaticJointId) GetMotorForce() float32 {
	return float32(getWorld(id.world0).invH * readPart[prismaticJoint](id.JointId).motorImpulse)
}

func (*prismaticJoint) jointType() JointType { return PrismaticJoint }

func (d *prismaticJoint) prepare(j *joint, h float32, warmStarting bool) {
	d.axes = MakeMatrixFromQuat(j.frameA.Q)
	invertTo(&d.rotationMass, &j.inertiaSum)
	d.spring = makeSoft(d.hertz, d.dampingRatio, h)

	if !warmStarting {
		d.perpImpulse = Vec2{}
		d.springImpulse, d.motorImpulse = 0, 0
		d.lowerImpulse, d.upperImpulse = 0, 0
	}
	if !warmStarting || j.fixedRotation {
		d.rotationImpulse = Vec3{}
	}
}

// slider is the geometry of a prismatic joint in one sub-step.
type slider struct {
	rB Vec3

	// offset goes from anchor A to anchor B, and armA from the center of A to
	// anchor B.
	offset, armA Vec3
}

// sliderAxis is the Jacobian along one axis.
type sliderAxis struct{ axis, sA, sB Vec3 }

func (j *joint) slider() slider {
	rA, rB := j.anchors()
	offset := j.motion.offset.Add(j.deltaCenter).Add(rB.Sub(rA))
	return slider{rB: rB, offset: offset, armA: rA.Add(offset)}
}

// sliderOf is slider for a flat solver.
func (j *joint) sliderOf(stateA, stateB *bodyState) slider {
	rA := RotateVector(stateA.deltaRotation, j.frameA.P)
	rB := RotateVector(stateB.deltaRotation, j.frameB.P)
	offset := stateB.deltaPosition.Sub(stateA.deltaPosition).Add(j.deltaCenter).Add(rB.Sub(rA))
	return slider{rB: rB, offset: offset, armA: rA.Add(offset)}
}

func (s *slider) along(axis Vec3) sliderAxis {
	return sliderAxis{axis: axis, sA: Cross(s.armA, axis), sB: Cross(s.rB, axis)}
}

func (d *prismaticJoint) warmImpulses(x, y, z *sliderAxis) (impulse, momentA, momentB Vec3) {
	axial, perp := d.springImpulse+d.motorImpulse+d.lowerImpulse-d.upperImpulse, d.perpImpulse
	return blend3(axial, x.axis, perp.X, y.axis, perp.Y, z.axis),
		blend3(axial, x.sA, perp.X, y.sA, perp.Y, z.sA).Add(d.rotationImpulse),
		blend3(axial, x.sB, perp.X, y.sB, perp.Y, z.sB).Add(d.rotationImpulse)
}

func (d *prismaticJoint) warmStartFlat(j *joint, states []bodyState) {
	stateA, stateB := j.bodyStates(states)
	s := j.sliderOf(stateA, stateB)
	x := s.along(RotateVector(stateA.deltaRotation, d.axes.Cx))
	y := s.along(RotateVector(stateA.deltaRotation, d.axes.Cy))
	z := s.along(RotateVector(stateA.deltaRotation, d.axes.Cz))
	impulse, momentA, momentB := d.warmImpulses(&x, &y, &z)
	j.warmStartMoments(states, impulse, momentA, momentB)
}

func (d *prismaticJoint) solveFlat(j *joint, step jointStep, states []bodyState) {
	stateA, stateB := j.bodyStates(states)
	vA, wA := stateA.linearVelocity, stateA.angularVelocity
	vB, wB := stateB.linearVelocity, stateB.angularVelocity
	a, b := &j.bodyA, &j.bodyB
	s := j.sliderOf(stateA, stateB)
	if d.enableSpring || d.enableMotor || d.enableLimit {
		x := s.along(RotateVector(stateA.deltaRotation, d.axes.Cx))
		translation := s.offset.Dot(x.axis)
		mass := inverseMass(a.invMass + b.invMass + x.sA.Dot(MulMV(a.invI, x.sA)) + x.sB.Dot(MulMV(b.invI, x.sB)))
		speed := func() float32 {
			return vB.Add(Cross(wB, s.rB)).Sub(vA).Sub(Cross(wA, s.armA)).Dot(x.axis)
		}
		apply := func(impulse float32) {
			linear, momentA, momentB := x.axis.Mul(impulse), x.sA.Mul(impulse), x.sB.Mul(impulse)
			vA = MulSub(vA, a.invMass, linear)
			wA = wA.Sub(MulMV(a.invI, momentA))
			vB = MulAdd(vB, b.invMass, linear)
			wB = wB.Add(MulMV(b.invI, momentB))
		}
		d.solveAxisWith(step, translation, mass, speed, apply, j)
	}
	if !j.fixedRotation {
		soft, c := rigid, Vec3{}
		if step.useBias {
			quatA := MulQuat(stateA.deltaRotation, j.frameA.Q)
			quatB := MulQuat(stateB.deltaRotation, j.frameB.Q)
			soft, c = j.constraintSoftness, rotationError(quatA, InvMulQuat(quatA, quatB), QuatIdentity())
		}
		impulse := soft.impulse3(MulMV(d.rotationMass, wB.Sub(wA).Add(c.Mul(soft.biasRate))), d.rotationImpulse)
		d.rotationImpulse = d.rotationImpulse.Add(impulse)
		wA = wA.Sub(MulMV(a.invI, impulse))
		wB = wB.Add(MulMV(b.invI, impulse))
	}
	y := s.along(RotateVector(stateA.deltaRotation, d.axes.Cy))
	z := s.along(RotateVector(stateA.deltaRotation, d.axes.Cz))
	velocity := vB.Add(Cross(wB, s.rB)).Sub(vA).Sub(Cross(wA, s.armA))
	impulse := j.acrossImpulse(step, &s, &y, &z, velocity, &d.perpImpulse)
	linear := Blend2(impulse.X, y.axis, impulse.Y, z.axis)
	vA = MulSub(vA, a.invMass, linear)
	wA = wA.Sub(MulMV(a.invI, Blend2(impulse.X, y.sA, impulse.Y, z.sA)))
	vB = MulAdd(vB, b.invMass, linear)
	wB = wB.Add(MulMV(b.invI, Blend2(impulse.X, y.sB, impulse.Y, z.sB)))
	j.storeVelocities(stateA, stateB, vA, wA, vB, wB)
}

// applyMoments gives an impulse, with its moment about each center of mass.
func (j *joint) applyMoments(impulse, momentA, momentB Vec3) {
	a, b := &j.bodyA, &j.bodyB
	a.v = MulSub(a.v, a.invMass, impulse)
	a.w = a.w.Sub(MulMV(a.invI, momentA))
	b.v = MulAdd(b.v, b.invMass, impulse)
	b.w = b.w.Add(MulMV(b.invI, momentB))
}

// applyAlong gives an impulse on one axis.
func (j *joint) applyAlong(x *sliderAxis, impulse float32) {
	j.applyMoments(x.axis.Mul(impulse), x.sA.Mul(impulse), x.sB.Mul(impulse))
}

// solveAxisWith solves the axis with the speed and the impulse of a solver.
func (d *prismaticJoint) solveAxisWith(step jointStep, translation, mass float32, speed func() float32, apply func(float32), j *joint) {
	if d.enableSpring {
		bias := float32(d.spring.biasRate * (translation - d.targetTranslation))
		impulse := d.spring.impulse(mass, speed(), bias, d.springImpulse)
		d.springImpulse += impulse
		apply(impulse)
	}
	if d.enableMotor {
		old := d.motorImpulse
		maxImpulse := float32(d.maxMotorForce * step.h)
		impulse := float32(-mass * (speed() - d.motorSpeed))
		d.motorImpulse = ClampFloat(old+impulse, -maxImpulse, maxImpulse)
		apply(d.motorImpulse - old)
	}
	if d.enableLimit {
		// A limit that is far away costs nothing.
		nearby := float32(0.25 * (d.upperTranslation - d.lowerTranslation))
		if c := translation - d.lowerTranslation; c < nearby {
			bias, soft := j.limit(c, step)
			apply(addPushOnly(&d.lowerImpulse, soft.impulse(mass, speed(), bias, d.lowerImpulse)))
		} else {
			d.lowerImpulse = 0
		}

		// The upper limit pushes back, so the signs change.
		if c := d.upperTranslation - translation; c < nearby {
			bias, soft := j.limit(c, step)
			old := d.upperImpulse
			addPushOnly(&d.upperImpulse, soft.impulse(mass, -speed(), bias, old))
			apply(old - d.upperImpulse)
		} else {
			d.upperImpulse = 0
		}
	}
}

// solveAcross keeps body B on the x axis, with the two axes across it.
func (j *joint) solveAcross(step jointStep, s *slider, y, z *sliderAxis, total *Vec2) {
	impulse := j.acrossImpulse(step, s, y, z, j.relativeVelocity(s.armA, s.rB), total)
	j.applyMoments(
		Blend2(impulse.X, y.axis, impulse.Y, z.axis),
		Blend2(impulse.X, y.sA, impulse.Y, z.sA),
		Blend2(impulse.X, y.sB, impulse.Y, z.sB))
}

// acrossImpulse returns the impulse of solveAcross for the relative velocity
// of anchor B, and adds it to total.
func (j *joint) acrossImpulse(step jointStep, s *slider, y, z *sliderAxis, velocity Vec3, total *Vec2) Vec2 {
	a, b := &j.bodyA, &j.bodyB
	m := a.invMass + b.invMass
	kyy := m + y.sA.Dot(MulMV(a.invI, y.sA)) + y.sB.Dot(MulMV(b.invI, y.sB))
	kyz := y.sA.Dot(MulMV(a.invI, z.sA)) + y.sB.Dot(MulMV(b.invI, z.sB))
	kzz := m + z.sA.Dot(MulMV(a.invI, z.sA)) + z.sB.Dot(MulMV(b.invI, z.sB))
	k := mat2{cx: Vec2{X: kyy, Y: kyz}, cy: Vec2{X: kyz, Y: kzz}}

	cdot := Vec2{X: y.axis.Dot(velocity), Y: z.axis.Dot(velocity)}
	c := Vec2{X: y.axis.Dot(s.offset), Y: z.axis.Dot(s.offset)}
	soft := j.tuning(step.useBias)
	impulse := soft.impulse2(solve2(k, add2(cdot, mulSV2(soft.biasRate, c))), *total)
	*total = add2(*total, impulse)
	return impulse
}

func (d *prismaticJoint) force(j *joint, rotationA Quat, _ Vec3, invH float32) Vec3 {
	impulse := Vec3{
		X: d.motorImpulse + d.lowerImpulse - d.upperImpulse + d.springImpulse,
		Y: d.perpImpulse.X,
		Z: d.perpImpulse.Y,
	}
	return RotateVector(rotationA, RotateVector(j.localFrameA.Q, impulse.Mul(invH)))
}

func (d *prismaticJoint) angularImpulse(Quat, Quat) Vec3 { return d.rotationImpulse }

// linearImpulse leaves the spring out, as the reference does.
func (d *prismaticJoint) linearImpulse() float32 {
	return Vec3{
		X: d.motorImpulse + d.lowerImpulse - d.upperImpulse,
		Y: d.perpImpulse.X,
		Z: d.perpImpulse.Y,
	}.Len()
}

func (d *prismaticJoint) linearSeparation(_ *joint, rotationA Quat, offset Vec3) float32 {
	return axisSeparation(rotationA, offset, d.enableLimit, d.lowerTranslation, d.upperTranslation)
}

// axisSeparation uses the x axis of body A, and one of the two directions
// across it, as the reference does.
func axisSeparation(rotationA Quat, offset Vec3, enableLimit bool, lower, upper float32) float32 {
	axis := RotateVector(rotationA, Vec3AxisX())
	perp := Perp(axis).Dot(offset)
	var past float32
	if enableLimit {
		translation := axis.Dot(offset)
		if translation < lower {
			past = lower - translation
		}
		if upper < translation {
			past = translation - upper
		}
	}
	return sqrt(float32(perp*perp) + float32(past*past))
}

func (d *prismaticJoint) angularSeparation(_ *joint, rotationA, rotationB Quat) float32 {
	return GetQuatAngle(InvMulQuat(rotationA, rotationB))
}
