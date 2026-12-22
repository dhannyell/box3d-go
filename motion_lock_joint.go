package b3

// MotionLockJointId identifies a motion lock joint. It also has the functions
// of [JointId].
type MotionLockJointId struct{ JointId }

// motionLockJoint holds anchor B at zero on some axes of frame A. The
// constraint of each axis is the one of a prismatic joint. It can also keep the
// z axes of the frames parallel.
type motionLockJoint struct {
	lockLinear    [3]bool
	lockAngularXY bool

	// axisImpulse has one impulse for each axis of frame A.
	axisImpulse [3]float32
	perpImpulse Vec2
	perpAxes    hingeAxes

	// diagonal is true when the impulses cannot turn a body, so that each axis
	// is on its own.
	diagonal bool
}

// CreateMotionLockJoint keeps a body on a plane, on a line or at a point. Start
// the definition from [DefaultMotionLockJointDef].
func CreateMotionLockJoint(worldId WorldId, def *MotionLockJointDef) MotionLockJointId {
	def.check()
	w := getWorldFromId(worldId).mustBeUnlocked()
	id := w.createJoint(&def.JointDef, &motionLockJoint{
		lockLinear:    [3]bool{def.LockLinearX, def.LockLinearY, def.LockLinearZ},
		lockAngularXY: def.LockAngularXY,
	})
	w.record(opCreateMotionLockJoint, &worldId, def, &id)
	return MotionLockJointId{id}
}

func checkAxis(axis int) {
	if axis < 0 || axis > 2 {
		panic("box3d: the axis must be 0 for x, 1 for y or 2 for z")
	}
}

// EnableLinearLock turns the lock of one axis of frame A on or off. The axis is
// 0 for x, 1 for y and 2 for z.
func (id MotionLockJointId) EnableLinearLock(axis int, enable bool) {
	checkAxis(axis)
	d := changePart[motionLockJoint](id.JointId)
	recordJoint(id.JointId, opMotionLockJointEnableLinearLock, &axis, &enable)
	if enable != d.lockLinear[axis] {
		d.axisImpulse[axis] = 0
	}
	d.lockLinear[axis] = enable
}

// IsLinearLockEnabled reports whether the lock of an axis is on. The axis is 0
// for x, 1 for y and 2 for z.
func (id MotionLockJointId) IsLinearLockEnabled(axis int) bool {
	checkAxis(axis)
	return readPart[motionLockJoint](id.JointId).lockLinear[axis]
}

// EnableAngularLock turns the angular lock on or off. With it, body B can turn
// about the z axis of frame A only.
func (id MotionLockJointId) EnableAngularLock(enable bool) {
	d := changePart[motionLockJoint](id.JointId)
	recordJoint(id.JointId, opMotionLockJointEnableAngularLock, &enable)
	if enable != d.lockAngularXY {
		d.perpImpulse = Vec2{}
	}
	d.lockAngularXY = enable
}

// IsAngularLockEnabled reports whether the angular lock is on.
func (id MotionLockJointId) IsAngularLockEnabled() bool {
	return readPart[motionLockJoint](id.JointId).lockAngularXY
}

func (*motionLockJoint) jointType() JointType { return MotionLockJoint }

func (d *motionLockJoint) prepare(j *joint, _ float32, warmStarting bool) {
	cannotTurn := func(m *Mat3) bool { return m.Cx.X == 0 && m.Cy.Y == 0 && m.Cz.Z == 0 }
	d.diagonal = cannotTurn(&j.bodyA.invI) && (cannotTurn(&j.bodyB.invI) || j.frameB.P == Vec3{})
	d.perpAxes = makeHingeAxes(j.frameA.Q, relativeRotation(j.frameA.Q, j.frameB.Q))

	if !warmStarting {
		d.axisImpulse = [3]float32{}
	}
	if !warmStarting || j.fixedRotation {
		d.perpImpulse = Vec2{}
	}
}

func (d *motionLockJoint) warmImpulses(s slider, quatA Quat) (impulse, momentA, momentB Vec3) {
	axes := MakeMatrixFromQuat(quatA)
	impulse = blend3(d.axisImpulse[0], axes.Cx, d.axisImpulse[1], axes.Cy, d.axisImpulse[2], axes.Cz)
	moment := d.perpAxes.blend(d.perpImpulse)
	return impulse, Cross(s.armA, impulse).Add(moment), Cross(s.rB, impulse).Add(moment)
}

// lockSliderOf is slider, but it starts from the world positions of the
// anchors. This rounds differently.
func (j *joint) lockSliderOf(stateA, stateB *bodyState) slider {
	rA := RotateVector(stateA.deltaRotation, j.frameA.P)
	rB := RotateVector(stateB.deltaRotation, j.frameB.P)
	movedA := stateA.deltaPosition.Add(rA.Sub(j.frameA.P))
	movedB := stateB.deltaPosition.Add(rB.Sub(j.frameB.P))
	offset := j.separation.Add(movedB.Sub(movedA))
	return slider{rB: rB, offset: offset, armA: rA.Add(offset)}
}

func (d *motionLockJoint) warmStartFlat(j *joint, states []bodyState) {
	stateA, stateB := j.bodyStates(states)
	impulse, momentA, momentB := d.warmImpulses(j.lockSliderOf(stateA, stateB), MulQuat(stateA.deltaRotation, j.frameA.Q))
	j.warmStartMoments(states, impulse, momentA, momentB)
}

func (d *motionLockJoint) solveFlat(j *joint, step jointStep, states []bodyState) {
	stateA, stateB := j.bodyStates(states)
	vA, wA := stateA.linearVelocity, stateA.angularVelocity
	vB, wB := stateB.linearVelocity, stateB.angularVelocity
	a, b := &j.bodyA, &j.bodyB
	quatA := MulQuat(stateA.deltaRotation, j.frameA.Q)
	soft := j.tuning(step.useBias)
	if d.lockAngularXY && !j.fixedRotation {
		quatB := MulQuat(stateB.deltaRotation, j.frameB.Q)
		relQ := relativeRotation(quatA, quatB)
		d.perpAxes = makeHingeAxes(quatA, relQ)
		invMass := d.perpInvMass(j)
		impulse := hingeImpulseOf(wB.Sub(wA), &d.perpAxes, invMass, soft, relQ, d.perpImpulse)
		d.perpImpulse = add2(d.perpImpulse, impulse)
		angular := d.perpAxes.blend(impulse)
		wA = wA.Sub(MulMV(a.invI, angular))
		wB = wB.Add(MulMV(b.invI, angular))
	}
	if d.lockLinear != [3]bool{} {
		s := j.lockSliderOf(stateA, stateB)
		velocity := vB.Add(Cross(wB, s.rB)).Sub(vA.Add(Cross(wA, s.armA)))
		linear, momentA, momentB := d.linearImpulses(j, soft, quatA, &s, velocity)
		vA = MulSub(vA, a.invMass, linear)
		wA = wA.Sub(MulMV(a.invI, momentA))
		vB = MulAdd(vB, b.invMass, linear)
		wB = wB.Add(MulMV(b.invI, momentB))
	}
	j.storeVelocities(stateA, stateB, vA, wA, vB, wB)
}

// perpInvMass is the mass of the hinge axes.
func (d *motionLockJoint) perpInvMass(j *joint) mat2 {
	// The reference multiplies the mixed term in the other order here, which
	// rounds differently.
	invInertiaSum := j.invInertiaSum()
	invMass := d.perpAxes.invMass(invInertiaSum)
	mixed := d.perpAxes.y.Dot(MulMV(invInertiaSum, d.perpAxes.x))
	invMass.cx.Y, invMass.cy.X = mixed, mixed
	return invMass
}

// linearImpulses returns the impulse of the locked axes for the velocity of
// anchor B, with its moment about each center of mass.
func (d *motionLockJoint) linearImpulses(j *joint, soft softness, quatA Quat, s *slider, velocity Vec3) (linear, momentA, momentB Vec3) {
	frame := MakeMatrixFromQuat(quatA)

	var locked [3]sliderAxis
	var axisIndex [3]int
	var cdot [3]float32
	count := 0
	for i, axis := range [3]Vec3{frame.Cx, frame.Cy, frame.Cz} {
		if d.lockLinear[i] {
			locked[count], axisIndex[count] = s.along(axis), i
			cdot[count] = velocity.Dot(axis) + float32(soft.biasRate*s.offset.Dot(axis))
			count++
		}
	}

	scale, solution := soft.massScale, cdot
	if d.diagonal {
		scale = float32(scale * inverseMass(j.bodyA.invMass+j.bodyB.invMass))
	} else {
		solution = j.solveBlock(locked[:count], cdot)
	}

	for i := range count {
		total := &d.axisImpulse[axisIndex[i]]
		impulse := float32(-scale*solution[i]) - float32(soft.impulseScale**total)
		*total += impulse
		linear = MulAdd(linear, impulse, locked[i].axis)
		momentA = MulAdd(momentA, impulse, locked[i].sA)
		momentB = MulAdd(momentB, impulse, locked[i].sB)
	}
	return linear, momentA, momentB
}

// solveBlock solves K * x = cdot for one to three axes.
func (j *joint) solveBlock(axes []sliderAxis, cdot [3]float32) [3]float32 {
	// K is symmetric. The axes that are not locked stay zero.
	var k [3][3]float32
	for row := range axes {
		a := MulMV(j.bodyA.invI, axes[row].sA)
		b := MulMV(j.bodyB.invI, axes[row].sB)
		for column := row; column < len(axes); column++ {
			k[row][column] = axes[column].sA.Dot(a) + axes[column].sB.Dot(b)
		}
		k[row][row] += j.bodyA.invMass + j.bodyB.invMass
	}

	switch len(axes) {
	case 1:
		if k[0][0] > 0 {
			return [3]float32{cdot[0] / k[0][0]}
		}
		return [3]float32{}
	case 2:
		m := mat2{cx: Vec2{X: k[0][0], Y: k[0][1]}, cy: Vec2{X: k[0][1], Y: k[1][1]}}
		x := solve2(m, Vec2{X: cdot[0], Y: cdot[1]})
		return [3]float32{x.X, x.Y}
	}
	m := Mat3{
		Cx: Vec3{X: k[0][0], Y: k[0][1], Z: k[0][2]},
		Cy: Vec3{X: k[0][1], Y: k[1][1], Z: k[1][2]},
		Cz: Vec3{X: k[0][2], Y: k[1][2], Z: k[2][2]},
	}
	x := Solve3(m, Vec3{X: cdot[0], Y: cdot[1], Z: cdot[2]})
	return [3]float32{x.X, x.Y, x.Z}
}

func (d *motionLockJoint) impulse() Vec3 {
	return Vec3{X: d.axisImpulse[0], Y: d.axisImpulse[1], Z: d.axisImpulse[2]}
}

func (d *motionLockJoint) force(j *joint, rotationA Quat, _ Vec3, invH float32) Vec3 {
	return RotateVector(rotationA, RotateVector(j.localFrameA.Q, d.impulse().Mul(invH)))
}

func (d *motionLockJoint) angularImpulse(Quat, Quat) Vec3 { return d.perpAxes.blend(d.perpImpulse) }
func (d *motionLockJoint) linearImpulse() float32         { return d.impulse().Len() }

func (d *motionLockJoint) linearSeparation(j *joint, rotationA Quat, offset Vec3) float32 {
	local := InvRotateVector(MulQuat(rotationA, j.localFrameA.Q), offset)
	if !d.lockLinear[0] {
		local.X = 0
	}
	if !d.lockLinear[1] {
		local.Y = 0
	}
	if !d.lockLinear[2] {
		local.Z = 0
	}
	return local.Len()
}

// angularSeparation returns the angle between the two z axes.
func (d *motionLockJoint) angularSeparation(j *joint, rotationA, rotationB Quat) float32 {
	if !d.lockAngularXY {
		return 0
	}
	axisA := RotateVector(MulQuat(rotationA, j.localFrameA.Q), Vec3AxisZ())
	axisB := RotateVector(MulQuat(rotationB, j.localFrameB.Q), Vec3AxisZ())
	return Atan2(Cross(axisA, axisB).Len(), axisA.Dot(axisB))
}
