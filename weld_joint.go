package b3

// WeldJointId identifies a weld joint. It also has the functions of [JointId].
type WeldJointId struct{ JointId }

// weldJoint holds two bodies together. Each of its two parts can be a spring.
type weldJoint struct {
	linearHertz         float32
	linearDampingRatio  float32
	angularHertz        float32
	angularDampingRatio float32

	pointImpulse    Vec3
	rotationImpulse Vec3

	linearSpring  softness
	angularSpring softness
	angularMass   Mat3
}

// CreateWeldJoint holds two bodies together. A long chain of welds bends,
// because the solver is not exact. Start the definition from
// [DefaultWeldJointDef].
func CreateWeldJoint(worldId WorldId, def *WeldJointDef) WeldJointId {
	def.check()
	checkNonNegative(def.LinearHertz, "LinearHertz")
	checkNonNegative(def.LinearDampingRatio, "LinearDampingRatio")
	checkNonNegative(def.AngularHertz, "AngularHertz")
	checkNonNegative(def.AngularDampingRatio, "AngularDampingRatio")

	w := getWorldFromId(worldId).mustBeUnlocked()
	id := w.createJoint(&def.JointDef, &weldJoint{
		linearHertz:         def.LinearHertz,
		linearDampingRatio:  def.LinearDampingRatio,
		angularHertz:        def.AngularHertz,
		angularDampingRatio: def.AngularDampingRatio,
	})
	w.record(opCreateWeldJoint, &worldId, def, &id)
	return WeldJointId{id}
}

// SetLinearHertz sets the stiffness that keeps the anchors together, in cycles
// per second. Zero is the stiffest.
func (id WeldJointId) SetLinearHertz(hertz float32) {
	checkNonNegative(hertz, "hertz")
	changePart[weldJoint](id.JointId).linearHertz = hertz
	recordJoint(id.JointId, opWeldJointSetLinearHertz, &hertz)
}

// GetLinearHertz returns the stiffness that keeps the anchors together.
func (id WeldJointId) GetLinearHertz() float32 { return readPart[weldJoint](id.JointId).linearHertz }

// SetLinearDampingRatio sets the damping that keeps the anchors together.
func (id WeldJointId) SetLinearDampingRatio(dampingRatio float32) {
	checkNonNegative(dampingRatio, "dampingRatio")
	changePart[weldJoint](id.JointId).linearDampingRatio = dampingRatio
	recordJoint(id.JointId, opWeldJointSetLinearDampingRatio, &dampingRatio)
}

// GetLinearDampingRatio returns the damping that keeps the anchors together.
func (id WeldJointId) GetLinearDampingRatio() float32 {
	return readPart[weldJoint](id.JointId).linearDampingRatio
}

// SetAngularHertz sets the stiffness that keeps the rotation, in cycles per
// second. Zero is the stiffest.
func (id WeldJointId) SetAngularHertz(hertz float32) {
	checkNonNegative(hertz, "hertz")
	changePart[weldJoint](id.JointId).angularHertz = hertz
	recordJoint(id.JointId, opWeldJointSetAngularHertz, &hertz)
}

// GetAngularHertz returns the stiffness that keeps the rotation.
func (id WeldJointId) GetAngularHertz() float32 { return readPart[weldJoint](id.JointId).angularHertz }

// SetAngularDampingRatio sets the damping that keeps the rotation.
func (id WeldJointId) SetAngularDampingRatio(dampingRatio float32) {
	checkNonNegative(dampingRatio, "dampingRatio")
	changePart[weldJoint](id.JointId).angularDampingRatio = dampingRatio
	recordJoint(id.JointId, opWeldJointSetAngularDampingRatio, &dampingRatio)
}

// GetAngularDampingRatio returns the damping that keeps the rotation.
func (id WeldJointId) GetAngularDampingRatio() float32 {
	return readPart[weldJoint](id.JointId).angularDampingRatio
}

func (*weldJoint) jointType() JointType { return WeldJoint }

func (d *weldJoint) prepare(j *joint, h float32, warmStarting bool) {
	invertTo(&d.angularMass, &j.inertiaSum)
	d.linearSpring, d.angularSpring = j.constraintSoftness, j.constraintSoftness
	if d.linearHertz != 0 {
		d.linearSpring = makeSoft(d.linearHertz, d.linearDampingRatio, h)
	}
	if d.angularHertz != 0 {
		d.angularSpring = makeSoft(d.angularHertz, d.angularDampingRatio, h)
	}

	if !warmStarting {
		d.pointImpulse = Vec3{}
	}
	if !warmStarting || j.fixedRotation {
		d.rotationImpulse = Vec3{}
	}
}

func (d *weldJoint) warmStartFlat(j *joint, states []bodyState) {
	j.warmStartPoint(states, d.pointImpulse, d.rotationImpulse)
}

func (d *weldJoint) solveFlat(j *joint, step jointStep, states []bodyState) {
	stateA, stateB := j.bodyStates(states)
	vA, wA := stateA.linearVelocity, stateA.angularVelocity
	vB, wB := stateB.linearVelocity, stateB.angularVelocity
	if !j.fixedRotation {
		soft, c := rigid, Vec3{}
		if step.useBias || d.angularHertz > 0 {
			quatA := MulQuat(stateA.deltaRotation, j.frameA.Q)
			quatB := MulQuat(stateB.deltaRotation, j.frameB.Q)
			soft, c = d.angularSpring, rotationError(quatA, relativeRotation(quatA, quatB), QuatIdentity())
		}
		impulse := soft.impulse3(MulMV(d.angularMass, wB.Sub(wA).Add(c.Mul(soft.biasRate))), d.rotationImpulse)
		d.rotationImpulse = d.rotationImpulse.Add(impulse)
		wA = wA.Sub(MulMV(j.bodyA.invI, impulse))
		wB = wB.Add(MulMV(j.bodyB.invI, impulse))
	}

	rA := RotateVector(stateA.deltaRotation, j.frameA.P)
	rB := RotateVector(stateB.deltaRotation, j.frameB.P)
	cdot := vB.Add(Cross(wB, rB)).Sub(vA.Add(Cross(wA, rA)))
	impulse := j.pointImpulse(stateA, stateB, d.linearSpring, step.useBias || d.linearHertz > 0, rA, rB, cdot, &d.pointImpulse)
	vA = MulSub(vA, j.bodyA.invMass, impulse)
	wA = wA.Sub(MulMV(j.bodyA.invI, Cross(rA, impulse)))
	vB = MulAdd(vB, j.bodyB.invMass, impulse)
	wB = wB.Add(MulMV(j.bodyB.invI, Cross(rB, impulse)))
	j.storeVelocities(stateA, stateB, vA, wA, vB, wB)
}

func (d *weldJoint) force(_ *joint, _ Quat, _ Vec3, invH float32) Vec3 {
	return d.pointImpulse.Mul(invH)
}

func (d *weldJoint) angularImpulse(Quat, Quat) Vec3 { return d.rotationImpulse }
func (d *weldJoint) linearImpulse() float32         { return d.pointImpulse.Len() }

func (d *weldJoint) linearSeparation(_ *joint, _ Quat, offset Vec3) float32 {
	if d.linearHertz != 0 {
		return 0
	}
	return offset.Len()
}

func (d *weldJoint) angularSeparation(_ *joint, rotationA, rotationB Quat) float32 {
	if d.angularHertz != 0 {
		return 0
	}
	return GetQuatAngle(InvMulQuat(rotationA, rotationB))
}
