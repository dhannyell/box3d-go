package b3

// MoverJointId identifies a mover joint. It also has the functions of
// [JointId].
type MoverJointId struct{ JointId }

// moverJoint drives body B in the xz plane of its own frame.
type moverJoint struct {
	linearVelocity Vec3
	maxForce       float32

	impulse Vec2

	axisX, axisZ Vec3
	linearMass   float32
}

// CreateMoverJoint walks a character with a limited force. It does not act on
// the y axis, which is for a pogo joint, and does not turn the bodies. Start the
// definition from [DefaultMoverJointDef].
func CreateMoverJoint(worldId WorldId, def *MoverJointDef) MoverJointId {
	def.check()
	if !IsValidVec3(def.LinearVelocity) {
		panic("box3d: a mover joint needs a valid velocity")
	}
	checkNonNegative(def.MaxForce, "MaxForce")

	w := getWorldFromId(worldId).mustBeUnlocked()
	id := w.createJoint(&def.JointDef, &moverJoint{
		linearVelocity: def.LinearVelocity,
		maxForce:       def.MaxForce,
	})
	w.record(opCreateMoverJoint, &worldId, def, &id)
	return MoverJointId{id}
}

// SetLinearVelocity sets the velocity of body B relative to body A, in meters
// per second. It is in world space.
func (id MoverJointId) SetLinearVelocity(velocity Vec3) {
	if !IsValidVec3(velocity) {
		panic("box3d: SetLinearVelocity needs a valid velocity")
	}
	changePart[moverJoint](id.JointId).linearVelocity = velocity
	recordJoint(id.JointId, opMoverJointSetLinearVelocity, &velocity)
}

// GetLinearVelocity returns the velocity that the joint wants, in meters per
// second.
func (id MoverJointId) GetLinearVelocity() Vec3 {
	return readPart[moverJoint](id.JointId).linearVelocity
}

// SetMaxVelocityForce sets the largest force of the joint, in newtons.
func (id MoverJointId) SetMaxVelocityForce(maxForce float32) {
	checkNonNegative(maxForce, "maxForce")
	changePart[moverJoint](id.JointId).maxForce = maxForce
	recordJoint(id.JointId, opMoverJointSetMaxVelocityForce, &maxForce)
}

// GetMaxVelocityForce returns the largest force of the joint, in newtons.
func (id MoverJointId) GetMaxVelocityForce() float32 {
	return readPart[moverJoint](id.JointId).maxForce
}

func (*moverJoint) jointType() JointType { return MoverJoint }

func (d *moverJoint) prepare(j *joint, _ float32, warmStarting bool) {
	axes := MakeMatrixFromQuat(j.frameB.Q)
	d.axisX, d.axisZ = axes.Cx, axes.Cz
	d.linearMass = inverseMass(j.bodyA.invMass + j.bodyB.invMass)
	if !warmStarting {
		d.impulse = Vec2{}
	}
}

func (d *moverJoint) blend(impulse Vec2) Vec3 {
	return Blend2(impulse.X, d.axisX, impulse.Y, d.axisZ)
}

func (d *moverJoint) warmStart(j *joint) { j.applyCentral(d.blend(d.impulse)) }

func (d *moverJoint) solve(j *joint, step jointStep) {
	velocity := j.bodyB.v.Sub(j.bodyA.v).Sub(d.linearVelocity)
	cdot := Vec2{X: velocity.Dot(d.axisX), Y: velocity.Dot(d.axisZ)}
	impulse := mulSV2(-d.linearMass, cdot)
	j.applyCentral(d.blend(addWithin2(&d.impulse, impulse, float32(step.h*d.maxForce))))
}

func (d *moverJoint) force(_ *joint, _ Quat, _ Vec3, invH float32) Vec3 {
	return d.blend(d.impulse).Mul(invH)
}

func (d *moverJoint) linearImpulse() float32 { return length2(d.impulse) }

// A mover allows every position and every rotation.

func (*moverJoint) angularImpulse(Quat, Quat) Vec3               { return Vec3{} }
func (*moverJoint) linearSeparation(*joint, Quat, Vec3) float32  { return 0 }
func (*moverJoint) angularSeparation(*joint, Quat, Quat) float32 { return 0 }
