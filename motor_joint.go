package b3

// MotorJointId identifies a motor joint. It also has the functions of
// [JointId].
type MotorJointId struct{ JointId }

// motorJoint drives body B relative to body A, with two velocities and two
// springs. Each of them has a largest force or torque.
type motorJoint struct {
	linearVelocity      Vec3
	angularVelocity     Vec3
	maxVelocityForce    float32
	maxVelocityTorque   float32
	linearHertz         float32
	linearDampingRatio  float32
	maxSpringForce      float32
	angularHertz        float32
	angularDampingRatio float32
	maxSpringTorque     float32

	linearVelocityImpulse  Vec3
	angularVelocityImpulse Vec3
	linearSpringImpulse    Vec3
	angularSpringImpulse   Vec3

	linearSpring  softness
	angularSpring softness
	angularMass   Mat3
}

// CreateMotorJoint drives a body with a limited force, so that other bodies can
// still block it. Start the definition from [DefaultMotorJointDef].
func CreateMotorJoint(worldId WorldId, def *MotorJointDef) MotorJointId {
	def.check()
	if !IsValidVec3(def.LinearVelocity) || !IsValidVec3(def.AngularVelocity) {
		panic("box3d: a motor joint needs valid velocities")
	}
	checkNonNegative(def.MaxVelocityForce, "MaxVelocityForce")
	checkNonNegative(def.MaxVelocityTorque, "MaxVelocityTorque")
	checkNonNegative(def.LinearHertz, "LinearHertz")
	checkNonNegative(def.LinearDampingRatio, "LinearDampingRatio")
	checkNonNegative(def.MaxSpringForce, "MaxSpringForce")
	checkNonNegative(def.AngularHertz, "AngularHertz")
	checkNonNegative(def.AngularDampingRatio, "AngularDampingRatio")
	checkNonNegative(def.MaxSpringTorque, "MaxSpringTorque")

	w := getWorldFromId(worldId).mustBeUnlocked()
	id := w.createJoint(&def.JointDef, &motorJoint{
		linearVelocity:      def.LinearVelocity,
		angularVelocity:     def.AngularVelocity,
		maxVelocityForce:    def.MaxVelocityForce,
		maxVelocityTorque:   def.MaxVelocityTorque,
		linearHertz:         def.LinearHertz,
		linearDampingRatio:  def.LinearDampingRatio,
		maxSpringForce:      def.MaxSpringForce,
		angularHertz:        def.AngularHertz,
		angularDampingRatio: def.AngularDampingRatio,
		maxSpringTorque:     def.MaxSpringTorque,
	})
	w.record(opCreateMotorJoint, &worldId, def, &id)
	return MotorJointId{id}
}

// SetLinearVelocity sets the velocity of anchor B relative to anchor A, in
// meters per second. It is in world space.
func (id MotorJointId) SetLinearVelocity(velocity Vec3) {
	if !IsValidVec3(velocity) {
		panic("box3d: SetLinearVelocity needs a valid velocity")
	}
	changePart[motorJoint](id.JointId).linearVelocity = velocity
	recordJoint(id.JointId, opMotorJointSetLinearVelocity, &velocity)
}

// GetLinearVelocity returns the velocity that the joint wants, in meters per
// second.
func (id MotorJointId) GetLinearVelocity() Vec3 {
	return readPart[motorJoint](id.JointId).linearVelocity
}

// SetAngularVelocity sets the angular velocity of body B relative to body A, in
// radians per second. It is in world space.
func (id MotorJointId) SetAngularVelocity(velocity Vec3) {
	if !IsValidVec3(velocity) {
		panic("box3d: SetAngularVelocity needs a valid velocity")
	}
	changePart[motorJoint](id.JointId).angularVelocity = velocity
	recordJoint(id.JointId, opMotorJointSetAngularVelocity, &velocity)
}

// GetAngularVelocity returns the angular velocity that the joint wants, in
// radians per second.
func (id MotorJointId) GetAngularVelocity() Vec3 {
	return readPart[motorJoint](id.JointId).angularVelocity
}

// SetMaxVelocityForce sets the largest force for the linear velocity, in
// newtons. Zero turns it off.
func (id MotorJointId) SetMaxVelocityForce(maxForce float32) {
	checkNonNegative(maxForce, "maxForce")
	changePart[motorJoint](id.JointId).maxVelocityForce = maxForce
	recordJoint(id.JointId, opMotorJointSetMaxVelocityForce, &maxForce)
}

// GetMaxVelocityForce returns the largest force for the linear velocity, in
// newtons.
func (id MotorJointId) GetMaxVelocityForce() float32 {
	return readPart[motorJoint](id.JointId).maxVelocityForce
}

// SetMaxVelocityTorque sets the largest torque for the angular velocity, in
// newton-meters. Zero turns it off.
func (id MotorJointId) SetMaxVelocityTorque(maxTorque float32) {
	checkNonNegative(maxTorque, "maxTorque")
	changePart[motorJoint](id.JointId).maxVelocityTorque = maxTorque
	recordJoint(id.JointId, opMotorJointSetMaxVelocityTorque, &maxTorque)
}

// GetMaxVelocityTorque returns the largest torque for the angular velocity, in
// newton-meters.
func (id MotorJointId) GetMaxVelocityTorque() float32 {
	return readPart[motorJoint](id.JointId).maxVelocityTorque
}

// SetLinearHertz sets the stiffness of the spring that pulls the anchors
// together, in cycles per second. Zero turns it off.
func (id MotorJointId) SetLinearHertz(hertz float32) {
	checkNonNegative(hertz, "hertz")
	changePart[motorJoint](id.JointId).linearHertz = hertz
	recordJoint(id.JointId, opMotorJointSetLinearHertz, &hertz)
}

// GetLinearHertz returns the stiffness of the linear spring, in cycles per
// second.
func (id MotorJointId) GetLinearHertz() float32 {
	return readPart[motorJoint](id.JointId).linearHertz
}

// SetLinearDampingRatio sets the damping of the linear spring. At 1 it does not
// swing.
func (id MotorJointId) SetLinearDampingRatio(dampingRatio float32) {
	checkNonNegative(dampingRatio, "dampingRatio")
	changePart[motorJoint](id.JointId).linearDampingRatio = dampingRatio
	recordJoint(id.JointId, opMotorJointSetLinearDampingRatio, &dampingRatio)
}

// GetLinearDampingRatio returns the damping of the linear spring.
func (id MotorJointId) GetLinearDampingRatio() float32 {
	return readPart[motorJoint](id.JointId).linearDampingRatio
}

// SetMaxSpringForce sets the largest force of the linear spring, in newtons.
// Zero turns it off.
func (id MotorJointId) SetMaxSpringForce(maxForce float32) {
	checkNonNegative(maxForce, "maxForce")
	changePart[motorJoint](id.JointId).maxSpringForce = maxForce
	recordJoint(id.JointId, opMotorJointSetMaxSpringForce, &maxForce)
}

// GetMaxSpringForce returns the largest force of the linear spring, in newtons.
func (id MotorJointId) GetMaxSpringForce() float32 {
	return readPart[motorJoint](id.JointId).maxSpringForce
}

// SetAngularHertz sets the stiffness of the spring that turns frame B to frame
// A, in cycles per second. Zero turns it off.
func (id MotorJointId) SetAngularHertz(hertz float32) {
	checkNonNegative(hertz, "hertz")
	changePart[motorJoint](id.JointId).angularHertz = hertz
	recordJoint(id.JointId, opMotorJointSetAngularHertz, &hertz)
}

// GetAngularHertz returns the stiffness of the angular spring, in cycles per
// second.
func (id MotorJointId) GetAngularHertz() float32 {
	return readPart[motorJoint](id.JointId).angularHertz
}

// SetAngularDampingRatio sets the damping of the angular spring. At 1 it does
// not swing.
func (id MotorJointId) SetAngularDampingRatio(dampingRatio float32) {
	checkNonNegative(dampingRatio, "dampingRatio")
	changePart[motorJoint](id.JointId).angularDampingRatio = dampingRatio
	recordJoint(id.JointId, opMotorJointSetAngularDampingRatio, &dampingRatio)
}

// GetAngularDampingRatio returns the damping of the angular spring.
func (id MotorJointId) GetAngularDampingRatio() float32 {
	return readPart[motorJoint](id.JointId).angularDampingRatio
}

// SetMaxSpringTorque sets the largest torque of the angular spring, in
// newton-meters. Zero turns it off.
func (id MotorJointId) SetMaxSpringTorque(maxTorque float32) {
	checkNonNegative(maxTorque, "maxTorque")
	changePart[motorJoint](id.JointId).maxSpringTorque = maxTorque
	recordJoint(id.JointId, opMotorJointSetMaxSpringTorque, &maxTorque)
}

// GetMaxSpringTorque returns the largest torque of the angular spring, in
// newton-meters.
func (id MotorJointId) GetMaxSpringTorque() float32 {
	return readPart[motorJoint](id.JointId).maxSpringTorque
}

func (*motorJoint) jointType() JointType { return MotorJoint }

func (d *motorJoint) hasLinearSpring() bool  { return d.maxSpringForce > 0 && d.linearHertz > 0 }
func (d *motorJoint) hasAngularSpring() bool { return d.maxSpringTorque > 0 && d.angularHertz > 0 }

func (d *motorJoint) prepare(j *joint, h float32, warmStarting bool) {
	d.linearSpring = makeSoft(d.linearHertz, d.linearDampingRatio, h)
	d.angularSpring = makeSoft(d.angularHertz, d.angularDampingRatio, h)
	invertTo(&d.angularMass, &j.inertiaSum)

	if !warmStarting || !d.hasLinearSpring() {
		d.linearSpringImpulse = Vec3{}
	}
	if !warmStarting || d.maxVelocityForce == 0 {
		d.linearVelocityImpulse = Vec3{}
	}
	if !warmStarting || j.fixedRotation || !d.hasAngularSpring() {
		d.angularSpringImpulse = Vec3{}
	}
	if !warmStarting || j.fixedRotation || d.maxVelocityTorque == 0 {
		d.angularVelocityImpulse = Vec3{}
	}
}

func (d *motorJoint) impulse() Vec3 { return d.linearVelocityImpulse.Add(d.linearSpringImpulse) }
func (d *motorJoint) moment() Vec3  { return d.angularVelocityImpulse.Add(d.angularSpringImpulse) }

func (d *motorJoint) warmStartFlat(j *joint, states []bodyState) {
	j.warmStartPoint(states, d.impulse(), d.moment())
}

func (d *motorJoint) solveFlat(j *joint, step jointStep, states []bodyState) {
	stateA, stateB := j.bodyStates(states)
	vA, wA := stateA.linearVelocity, stateA.angularVelocity
	vB, wB := stateB.linearVelocity, stateB.angularVelocity
	a, b := &j.bodyA, &j.bodyB
	if d.hasAngularSpring() {
		quatA := MulQuat(stateA.deltaRotation, j.frameA.Q)
		quatB := MulQuat(stateB.deltaRotation, j.frameB.Q)
		c := rotationError(quatA, relativeRotation(quatA, quatB), QuatIdentity())
		cdot := wB.Sub(wA).Add(c.Mul(d.angularSpring.biasRate))
		impulse := d.angularSpring.impulse3(MulMV(d.angularMass, cdot), d.angularSpringImpulse)
		impulse = addWithin(&d.angularSpringImpulse, impulse, float32(step.h*d.maxSpringTorque))
		wA = wA.Sub(MulMV(a.invI, impulse))
		wB = wB.Add(MulMV(b.invI, impulse))
	}
	if d.maxVelocityTorque > 0 {
		impulse := Neg(MulMV(d.angularMass, wB.Sub(wA).Sub(d.angularVelocity)))
		impulse = addWithin(&d.angularVelocityImpulse, impulse, float32(step.h*d.maxVelocityTorque))
		wA = wA.Sub(MulMV(a.invI, impulse))
		wB = wB.Add(MulMV(b.invI, impulse))
	}

	rA := RotateVector(stateA.deltaRotation, j.frameA.P)
	rB := RotateVector(stateB.deltaRotation, j.frameB.P)
	if d.hasLinearSpring() {
		c := stateB.deltaPosition.Sub(stateA.deltaPosition).Add(rB.Sub(rA)).Add(j.deltaCenter)
		cdot := vB.Add(Cross(wB, rB)).Sub(vA.Add(Cross(wA, rA))).Add(c.Mul(d.linearSpring.biasRate))
		impulse := d.linearSpring.impulse3(j.solvePointMass(rA, rB, cdot), d.linearSpringImpulse)
		impulse = addWithin(&d.linearSpringImpulse, impulse, float32(step.h*d.maxSpringForce))
		vA = MulSub(vA, a.invMass, impulse)
		wA = wA.Sub(MulMV(a.invI, Cross(rA, impulse)))
		vB = MulAdd(vB, b.invMass, impulse)
		wB = wB.Add(MulMV(b.invI, Cross(rB, impulse)))
	}
	if d.maxVelocityForce > 0 {
		cdot := vB.Add(Cross(wB, rB)).Sub(vA.Add(Cross(wA, rA))).Sub(d.linearVelocity)
		impulse := Neg(j.solvePointMass(rA, rB, cdot))
		impulse = addWithin(&d.linearVelocityImpulse, impulse, float32(step.h*d.maxVelocityForce))
		vA = MulSub(vA, a.invMass, impulse)
		wA = wA.Sub(MulMV(a.invI, Cross(rA, impulse)))
		vB = MulAdd(vB, b.invMass, impulse)
		wB = wB.Add(MulMV(b.invI, Cross(rB, impulse)))
	}
	j.storeVelocities(stateA, stateB, vA, wA, vB, wB)
}

func (d *motorJoint) force(_ *joint, _ Quat, _ Vec3, invH float32) Vec3 {
	return d.impulse().Mul(invH)
}

func (d *motorJoint) angularImpulse(Quat, Quat) Vec3 { return d.moment() }
func (d *motorJoint) linearImpulse() float32         { return d.impulse().Len() }

// A motor allows every position and every rotation.

func (*motorJoint) linearSeparation(*joint, Quat, Vec3) float32  { return 0 }
func (*motorJoint) angularSeparation(*joint, Quat, Quat) float32 { return 0 }
