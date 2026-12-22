package b3

// PogoJointId identifies a pogo joint. It also has the functions of [JointId].
type PogoJointId struct{ JointId }

// pogoJoint is a spring that holds body B above the ground.
type pogoJoint struct {
	normal              Vec3
	restLength          float32
	hertz               float32
	dampingRatio        float32
	maxTensionForce     float32
	maxCompressionForce float32

	impulse    float32
	velocity   float32
	linearMass float32
}

// CreatePogoJoint holds a character above the ground, so that it can climb
// stairs. Anchor A is the contact with the ground. Start the definition from
// [DefaultPogoJointDef].
func CreatePogoJoint(worldId WorldId, def *PogoJointDef) PogoJointId {
	def.check()
	checkNormal(def.Normal)
	checkNonNegative(def.RestLength, "RestLength")
	checkNonNegative(def.Hertz, "Hertz")
	checkNonNegative(def.DampingRatio, "DampingRatio")
	checkNonNegative(def.MaxTensionForce, "MaxTensionForce")
	checkNonNegative(def.MaxCompressionForce, "MaxCompressionForce")
	checkFloat(def.Impulse, "Impulse")
	checkFloat(def.Velocity, "Velocity")

	w := getWorldFromId(worldId).mustBeUnlocked()
	id := w.createJoint(&def.JointDef, &pogoJoint{
		normal:              def.Normal,
		restLength:          def.RestLength,
		hertz:               def.Hertz,
		dampingRatio:        def.DampingRatio,
		maxTensionForce:     def.MaxTensionForce,
		maxCompressionForce: def.MaxCompressionForce,
		impulse:             def.Impulse,
		velocity:            def.Velocity,
	})
	w.record(opCreatePogoJoint, &worldId, def, &id)
	return PogoJointId{id}
}

func checkNormal(normal Vec3) {
	if !IsValidVec3(normal) || !IsNormalized(normal) {
		panic("box3d: a contact normal must have a length of one")
	}
}

// SetRestLength sets the length that the spring wants, in meters.
func (id PogoJointId) SetRestLength(length float32) {
	checkNonNegative(length, "length")
	changePart[pogoJoint](id.JointId).restLength = length
	recordJoint(id.JointId, opPogoJointSetRestLength, &length)
}

// GetRestLength returns the length that the spring wants, in meters.
func (id PogoJointId) GetRestLength() float32 {
	return readPart[pogoJoint](id.JointId).restLength
}

// SetSpringHertz sets the stiffness of the spring, in cycles per second. Zero
// turns it off.
func (id PogoJointId) SetSpringHertz(hertz float32) {
	checkNonNegative(hertz, "hertz")
	changePart[pogoJoint](id.JointId).hertz = hertz
	recordJoint(id.JointId, opPogoJointSetSpringHertz, &hertz)
}

// GetSpringHertz returns the stiffness of the spring, in cycles per second.
func (id PogoJointId) GetSpringHertz() float32 {
	return readPart[pogoJoint](id.JointId).hertz
}

// SetSpringDampingRatio sets the damping of the spring. At 1 it does not swing.
func (id PogoJointId) SetSpringDampingRatio(dampingRatio float32) {
	checkNonNegative(dampingRatio, "dampingRatio")
	changePart[pogoJoint](id.JointId).dampingRatio = dampingRatio
	recordJoint(id.JointId, opPogoJointSetSpringDampingRatio, &dampingRatio)
}

// GetSpringDampingRatio returns the damping of the spring.
func (id PogoJointId) GetSpringDampingRatio() float32 {
	return readPart[pogoJoint](id.JointId).dampingRatio
}

// SetMaxTensionForce sets the largest force that pulls body B down, in newtons.
func (id PogoJointId) SetMaxTensionForce(force float32) {
	checkNonNegative(force, "force")
	changePart[pogoJoint](id.JointId).maxTensionForce = force
	recordJoint(id.JointId, opPogoJointSetMaxTensionForce, &force)
}

// GetMaxTensionForce returns the largest force that pulls body B down, in
// newtons.
func (id PogoJointId) GetMaxTensionForce() float32 {
	return readPart[pogoJoint](id.JointId).maxTensionForce
}

// SetMaxCompressionForce sets the largest force that pushes body B up, in
// newtons.
func (id PogoJointId) SetMaxCompressionForce(force float32) {
	checkNonNegative(force, "force")
	changePart[pogoJoint](id.JointId).maxCompressionForce = force
	recordJoint(id.JointId, opPogoJointSetMaxCompressionForce, &force)
}

// GetMaxCompressionForce returns the largest force that pushes body B up, in
// newtons.
func (id PogoJointId) GetMaxCompressionForce() float32 {
	return readPart[pogoJoint](id.JointId).maxCompressionForce
}

// SetNormal sets the normal of the ground, with a length of one. It is in world
// space.
func (id PogoJointId) SetNormal(normal Vec3) {
	checkNormal(normal)
	changePart[pogoJoint](id.JointId).normal = normal
	recordJoint(id.JointId, opPogoJointSetNormal, &normal)
}

// GetNormal returns the normal of the ground.
func (id PogoJointId) GetNormal() Vec3 {
	return readPart[pogoJoint](id.JointId).normal
}

// GetCurrentLength returns the length of the pogo on the y axis of frame B, in
// meters.
func (id PogoJointId) GetCurrentLength() float32 {
	w, j := readJoint(id.JointId)
	transformA := w.bodySim(&w.bodies[j.edges[0].bodyId]).transform
	transformB := w.bodySim(&w.bodies[j.edges[1].bodyId]).transform

	// Body A is the origin, which keeps the precision far from the world origin.
	pA := RotateVector(transformA.Q, j.localFrameA.P)
	transformB.P = transformB.P.Sub(transformA.P)
	pB := TransformPoint(transformB, j.localFrameB.P)
	return pB.Sub(pA).Dot(RotateVector(MulQuat(transformB.Q, j.localFrameB.Q), Vec3AxisY()))
}

// GetImpulse returns the impulse of the spring in the last sub-step, in
// newton-seconds. Give it to the definition of the next pogo joint.
func (id PogoJointId) GetImpulse() float32 {
	return readPart[pogoJoint](id.JointId).impulse
}

// GetCurrentSpeed returns the speed of the spring, in meters per second. Give it
// to the definition of the next pogo joint.
func (id PogoJointId) GetCurrentSpeed() float32 {
	return readPart[pogoJoint](id.JointId).velocity
}

func (*pogoJoint) jointType() JointType { return PogoJoint }

func (d *pogoJoint) prepare(j *joint, _ float32, warmStarting bool) {
	d.linearMass = j.axialMass(j.frameA.P, j.frameB.P, d.normal)
	if !warmStarting {
		d.velocity, d.impulse = 0, 0
	}
}

func (d *pogoJoint) warmStart(j *joint) {
	if d.hertz == 0 {
		d.impulse = 0
		return
	}
	rA, rB := j.anchors()
	j.applyLinear(rA, rB, d.normal.Mul(d.impulse))
}

func (d *pogoJoint) solve(j *joint, step jointStep) {
	if d.hertz == 0 {
		d.impulse, d.velocity = 0, 0
		return
	}
	rA, rB := j.anchors()

	bias := float32(0)
	if step.useBias {
		// The spring has its own velocity, so that the body does not keep it. A
		// character would jump on stairs with it.
		offset := j.motion.offset.Add(rB.Sub(rA)).Add(j.deltaCenter)

		// The pogo axis is the up direction, and not the normal of the ground.
		c := RotateVector(j.frameB.Q, Vec3AxisY()).Dot(offset) - d.restLength
		d.velocity = SpringDamper(d.hertz, d.dampingRatio, c, d.velocity, step.h)
		bias = -d.velocity
	}

	cdot := d.normal.Dot(j.bodyB.velocityAt(rB).Sub(j.bodyA.velocityAt(rA)))
	old := d.impulse
	d.impulse = ClampFloat(old+float32(-d.linearMass*(cdot+bias)),
		float32(-step.h*d.maxTensionForce), float32(step.h*d.maxCompressionForce))
	j.applyLinear(rA, rB, d.normal.Mul(d.impulse-old))
}

func (d *pogoJoint) force(_ *joint, _ Quat, _ Vec3, invH float32) Vec3 {
	return d.normal.Mul(float32(invH * d.impulse))
}

func (d *pogoJoint) linearImpulse() float32 { return AbsFloat(d.impulse) }

// A pogo allows every position and every rotation.

func (*pogoJoint) angularImpulse(Quat, Quat) Vec3               { return Vec3{} }
func (*pogoJoint) linearSeparation(*joint, Quat, Vec3) float32  { return 0 }
func (*pogoJoint) angularSeparation(*joint, Quat, Quat) float32 { return 0 }
