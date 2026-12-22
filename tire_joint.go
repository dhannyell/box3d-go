package b3

// TireJointId identifies a tire joint. It also has the functions of [JointId].
type TireJointId struct{ JointId }

// minTireCosine limits how much a normal that is not parallel to the suspension
// makes it longer.
const minTireCosine = 0.25

// tireJoint is a wheel without a body: a suspension and a friction at one
// contact point.
type tireJoint struct {
	localNormal        Vec3
	radius             float32
	halfWidth          float32
	maxLength          float32
	restLength         float32
	hertz              float32
	dampingRatio       float32
	bumpDampingRatio   float32
	maxSuspensionForce float32
	stopHertz          float32
	stopDampingRatio   float32
	lateralFriction    float32
	rollingFriction    float32
	rollingResistance  float32
	brakeForce         float32
	forceHeight        float32

	suspensionImpulse float32
	stopImpulse       float32
	lateralImpulse    float32
	rollingImpulse    float32

	// The axes are in world space. The anchors are the contact point, relative to
	// the centers of mass.
	normal          Vec3
	lateralAxis     Vec3
	rollingAxis     Vec3
	anchorA         Vec3
	anchorB         Vec3
	frictionAnchorB Vec3

	normalMass    float32
	lateralMass   float32
	rollingMass   float32
	cosine        float32
	contactRadius float32

	// spring is for a suspension that gets longer, and bump for one that gets
	// shorter.
	spring softness
	bump   softness
	stop   softness

	saturated bool
}

// CreateTireJoint puts a wheel of a vehicle on the ground. Body A is the ground
// and body B is the vehicle. Cast a ray or a shape in each frame, and give the
// contact to [TireJointId.SetContact]. Start the definition from
// [DefaultTireJointDef].
func CreateTireJoint(worldId WorldId, def *TireJointDef) TireJointId {
	def.check()
	checkNormal(def.Normal)
	checkNonNegative(def.Radius, "Radius")
	checkNonNegative(def.HalfWidth, "HalfWidth")
	if def.HalfWidth > def.Radius {
		panic("box3d: HalfWidth must not be larger than Radius")
	}
	checkNonNegative(def.MaxSuspensionLength, "MaxSuspensionLength")
	checkNonNegative(def.RestLength, "RestLength")
	checkNonNegative(def.SuspensionHertz, "SuspensionHertz")
	checkNonNegative(def.SuspensionDampingRatio, "SuspensionDampingRatio")
	checkNonNegative(def.BumpDampingRatio, "BumpDampingRatio")
	checkNonNegative(def.MaxSuspensionForce, "MaxSuspensionForce")
	checkNonNegative(def.BumpStopHertz, "BumpStopHertz")
	checkNonNegative(def.BumpStopDampingRatio, "BumpStopDampingRatio")
	checkNonNegative(def.LateralFriction, "LateralFriction")
	checkNonNegative(def.RollingFriction, "RollingFriction")
	checkNonNegative(def.RollingResistance, "RollingResistance")
	checkNonNegative(def.BrakeForce, "BrakeForce")
	checkFloat(def.TireForceHeight, "TireForceHeight")
	checkFloat(def.SuspensionImpulse, "SuspensionImpulse")
	checkFloat(def.StopImpulse, "StopImpulse")
	checkFloat(def.LateralImpulse, "LateralImpulse")
	checkFloat(def.RollingImpulse, "RollingImpulse")

	w := getWorldFromId(worldId).mustBeUnlocked()
	id := w.createJoint(&def.JointDef, &tireJoint{
		localNormal:        InvRotateVector(def.BodyIdA.GetRotation(), def.Normal),
		radius:             def.Radius,
		halfWidth:          def.HalfWidth,
		maxLength:          def.MaxSuspensionLength,
		restLength:         def.RestLength,
		hertz:              def.SuspensionHertz,
		dampingRatio:       def.SuspensionDampingRatio,
		bumpDampingRatio:   def.BumpDampingRatio,
		maxSuspensionForce: def.MaxSuspensionForce,
		stopHertz:          def.BumpStopHertz,
		stopDampingRatio:   def.BumpStopDampingRatio,
		lateralFriction:    def.LateralFriction,
		rollingFriction:    def.RollingFriction,
		rollingResistance:  def.RollingResistance,
		brakeForce:         def.BrakeForce,
		forceHeight:        def.TireForceHeight,
		suspensionImpulse:  MaxFloat(def.SuspensionImpulse, 0),
		stopImpulse:        MaxFloat(def.StopImpulse, 0),
		lateralImpulse:     def.LateralImpulse,
		rollingImpulse:     def.RollingImpulse,
	})
	w.record(opCreateTireJoint, &worldId, def, &id)
	return TireJointId{id}
}

// SetContact moves the contact of the tire. The point is in the space of body A,
// and the normal has a length of one and is in world space.
func (id TireJointId) SetContact(localPointA, normal Vec3) {
	if !IsValidVec3(localPointA) {
		panic("box3d: SetContact needs a valid point")
	}
	checkNormal(normal)
	d := changePart[tireJoint](id.JointId)
	recordJoint(id.JointId, opTireJointSetContact, &localPointA, &normal)
	w, j := readJoint(id.JointId)
	rotationA, _, _ := w.jointPose(j)
	j.localFrameA.P = localPointA
	d.localNormal = InvRotateVector(rotationA, normal)
}

// GetNormal returns the normal of the contact, in world space.
func (id TireJointId) GetNormal() Vec3 {
	d := readPart[tireJoint](id.JointId)
	w, j := readJoint(id.JointId)
	rotationA, _, _ := w.jointPose(j)
	return RotateVector(rotationA, d.localNormal)
}

// SetBrakeForce sets the force of the brakes, in newtons. Zero lets the tire
// roll.
func (id TireJointId) SetBrakeForce(force float32) {
	checkNonNegative(force, "force")
	changePart[tireJoint](id.JointId).brakeForce = force
	recordJoint(id.JointId, opTireJointSetBrakeForce, &force)
}

// GetBrakeForce returns the force of the brakes, in newtons.
func (id TireJointId) GetBrakeForce() float32 {
	return readPart[tireJoint](id.JointId).brakeForce
}

// GetSuspensionLength returns the length of the suspension, in meters. It is
// negative when the tire is too deep in the ground, and longer than the largest
// length when the tire is in the air.
func (id TireJointId) GetSuspensionLength() float32 {
	d := readPart[tireJoint](id.JointId)
	w, j := readJoint(id.JointId)
	return d.suspensionLength(j, w)
}

func (d *tireJoint) suspensionLength(j *joint, w *world) float32 {
	rotationA, rotationB, offset := w.jointPose(j)
	normal := RotateVector(rotationA, d.localNormal)
	quatB := MulQuat(rotationB, j.localFrameB.Q)
	axle := RotateVector(quatB, Vec3AxisZ())
	clearance := offset.Dot(normal) - d.radiusAt(normal, axle)
	return clearance / tireCosine(RotateVector(quatB, Vec3AxisX()), normal)
}

// GetNormalForce returns the force of the suspension, in newtons.
func (id TireJointId) GetNormalForce() float32 {
	return float32(getWorld(id.world0).invH * readPart[tireJoint](id.JointId).normalImpulse())
}

// GetLateralForce returns the friction force to the side, in newtons.
func (id TireJointId) GetLateralForce() float32 {
	return float32(getWorld(id.world0).invH * readPart[tireJoint](id.JointId).lateralImpulse)
}

// GetRollingForce returns the friction force in the rolling direction, in
// newtons.
func (id TireJointId) GetRollingForce() float32 {
	return float32(getWorld(id.world0).invH * readPart[tireJoint](id.JointId).rollingImpulse)
}

// IsSaturated reports whether the tire slides.
func (id TireJointId) IsSaturated() bool {
	return readPart[tireJoint](id.JointId).saturated
}

// GetSuspensionImpulse returns the impulse of the spring, in newton-seconds.
// This impulse and the next three go to the definition of a new tire joint that
// takes the place of this one.
func (id TireJointId) GetSuspensionImpulse() float32 {
	return readPart[tireJoint](id.JointId).suspensionImpulse
}

// GetStopImpulse returns the impulse of a suspension that has no length left, in
// newton-seconds.
func (id TireJointId) GetStopImpulse() float32 {
	return readPart[tireJoint](id.JointId).stopImpulse
}

// GetLateralImpulse returns the friction impulse to the side, in newton-seconds.
func (id TireJointId) GetLateralImpulse() float32 {
	return readPart[tireJoint](id.JointId).lateralImpulse
}

// GetRollingImpulse returns the friction impulse in the rolling direction, in
// newton-seconds.
func (id TireJointId) GetRollingImpulse() float32 {
	return readPart[tireJoint](id.JointId).rollingImpulse
}

func (*tireJoint) jointType() JointType { return TireJoint }

func tireCosine(axis, normal Vec3) float32 { return MaxFloat(axis.Dot(normal), minTireCosine) }

// radiusAt returns the distance from the axle to the contact. It is the radius
// for an upright tire, and gets smaller when the tire leans.
func (d *tireJoint) radiusAt(normal, axle Vec3) float32 {
	lean := normal.Dot(axle)
	upright := sqrt(MaxFloat(0, 1-float32(lean*lean)))
	return float32((d.radius-d.halfWidth)*upright) + d.halfWidth
}

func (d *tireJoint) normalImpulse() float32 { return d.suspensionImpulse + d.stopImpulse }

func (d *tireJoint) prepare(j *joint, h float32, warmStarting bool) {
	axis := RotateVector(j.frameB.Q, Vec3AxisX())
	axle := RotateVector(j.frameB.Q, Vec3AxisZ())
	normal := RotateVector(j.rotationA, d.localNormal)
	d.normal = normal
	d.cosine = tireCosine(axis, normal)
	d.contactRadius = d.radiusAt(normal, axle)

	originA, mountB := j.frameA.P, j.frameB.P
	clearance := j.deltaCenter.Add(mountB).Sub(originA).Dot(normal) - d.contactRadius
	length := ClampFloat(clearance/d.cosine, 0, d.maxLength)

	// Both anchors are where the tire touches the ground plane.
	d.anchorB = MulSub(mountB, length, axis).Sub(normal.Mul(d.contactRadius))
	contact := j.deltaCenter.Add(d.anchorB)
	d.anchorA = MulSub(contact, contact.Sub(originA).Dot(normal), normal)
	d.frictionAnchorB = MulAdd(d.anchorB, d.forceHeight, normal)

	lateralLength, lateral := GetLengthAndNormalize(MulSub(axle, axle.Dot(normal), normal))
	if lateralLength < 0.1 {
		lateral = Perp(normal)
	}
	d.lateralAxis, d.rollingAxis = lateral, Cross(normal, lateral)

	d.normalMass = j.axialMass(d.anchorA, d.anchorB, normal)
	d.lateralMass = j.axialMass(d.anchorA, d.frictionAnchorB, lateral)
	d.rollingMass = j.axialMass(d.anchorA, d.frictionAnchorB, d.rollingAxis)

	d.spring = makeSoft(d.hertz, d.dampingRatio, h)
	d.bump = makeSoft(d.hertz, d.bumpDampingRatio, h)
	d.stop = makeSoft(d.stopHertz, d.stopDampingRatio, h)

	if !warmStarting {
		d.suspensionImpulse, d.stopImpulse = 0, 0
		d.lateralImpulse, d.rollingImpulse = 0, 0
	}
}

func (d *tireJoint) warmStart(j *joint) {
	support := d.normal.Mul(d.normalImpulse())
	friction := MulAdd(d.lateralAxis.Mul(d.lateralImpulse), d.rollingImpulse, d.rollingAxis)
	total := support.Add(friction)
	j.applyMoments(total, Cross(d.anchorA, total),
		Cross(d.anchorB, support).Add(Cross(d.frictionAnchorB, friction)))
}

// contactBias returns the bias and the softness of a contact at a distance from
// the ground. The bias already has the mass scale in it.
func (j *joint) contactBias(distance float32, step jointStep) (float32, softness) {
	if distance > 0 {
		return float32(distance * step.invH), rigid
	}
	if !step.useBias {
		return 0, rigid
	}
	soft := step.contactSoftness
	if j.indexA == nullIndex {
		soft = step.staticSoftness
	}
	return MaxFloat(float32(soft.massScale*soft.biasRate*distance), -step.contactSpeed), soft
}

// normalSpeed returns how fast the vehicle leaves the ground.
func (d *tireJoint) normalSpeed(j *joint) float32 {
	return j.bodyB.velocityAt(d.anchorB).Sub(j.bodyA.velocityAt(d.anchorA)).Dot(d.normal)
}

// normalDelta returns the change of an impulse on the normal, for a bias that
// has the mass scale in it.
func (d *tireJoint) normalDelta(j *joint, bias float32, soft softness, impulse float32) float32 {
	speed := float32(soft.massScale * d.normalSpeed(j))
	return float32(-d.normalMass*(speed+bias)) - float32(soft.impulseScale*impulse)
}

// nextSuspensionImpulse returns the new impulse of the spring.
func (d *tireJoint) nextSuspensionImpulse(j *joint, step jointStep, clearance float32) float32 {
	if d.hertz == 0 {
		return 0
	}
	old := d.suspensionImpulse

	// The spring works after a small compression.
	extension := clearance - float32(d.maxLength*d.cosine)
	if extension <= -LinearSlop {
		soft := d.spring
		if d.normalSpeed(j) < 0 {
			soft = d.bump
		}
		bias := float32(soft.biasRate * (clearance - float32(d.restLength*d.cosine)))
		impulse := soft.impulse(d.normalMass, d.normalSpeed(j), bias, old)
		return ClampFloat(old+impulse, 0, float32(step.h*d.maxSuspensionForce))
	}

	// Before that, the tire is a contact. Its force is at most the one of the
	// spring at its full length.
	omega := float32(2 * Pi * d.hertz)
	preload := float32(d.normalMass * omega * omega * (float32((d.restLength-d.maxLength)*d.cosine) + LinearSlop))
	maxImpulse := float32(step.h * MinFloat(preload, d.maxSuspensionForce))
	if maxImpulse <= 0 {
		return 0
	}
	bias, soft := j.contactBias(extension, step)
	return ClampFloat(old+d.normalDelta(j, bias, soft, old), 0, maxImpulse)
}

// nextStopImpulse returns the new impulse of a suspension that has no length
// left.
func (d *tireJoint) nextStopImpulse(j *joint, step jointStep, clearance float32) float32 {
	bias, soft := float32(0), d.stop
	if d.stopHertz > 0 {
		if clearance > 0 {
			return 0
		}
		bias = float32(soft.massScale * soft.biasRate * clearance)
	} else {
		bias, soft = j.contactBias(clearance, step)
	}
	return MaxFloat(d.stopImpulse+d.normalDelta(j, bias, soft, d.stopImpulse), 0)
}

func (d *tireJoint) solve(j *joint, step jointStep) {
	originA, mountB := j.anchors()
	separation := j.motion.offset.Add(j.deltaCenter).Add(mountB.Sub(originA))
	clearance := separation.Dot(d.normal) - d.contactRadius

	old := d.suspensionImpulse
	d.suspensionImpulse = d.nextSuspensionImpulse(j, step, clearance)
	j.applyLinear(d.anchorA, d.anchorB, d.normal.Mul(d.suspensionImpulse-old))

	old = d.stopImpulse
	d.stopImpulse = d.nextStopImpulse(j, step, clearance)
	j.applyLinear(d.anchorA, d.anchorB, d.normal.Mul(d.stopImpulse-old))

	d.solveFriction(j, step)
}

func (d *tireJoint) solveFriction(j *joint, step jointStep) {
	velocity := j.bodyB.velocityAt(d.frictionAnchorB).Sub(j.bodyA.velocityAt(d.anchorA))
	lateral := d.lateralImpulse - float32(d.lateralMass*velocity.Dot(d.lateralAxis))
	rolling := d.rollingImpulse - float32(d.rollingMass*velocity.Dot(d.rollingAxis))

	// Without brakes, only the rolling resistance slows the tire.
	normalImpulse := d.normalImpulse()
	maxBrake := float32(step.h*d.brakeForce) + float32(d.rollingResistance*normalImpulse)
	rolling = ClampFloat(rolling, -maxBrake, maxBrake)

	// The friction stays in an ellipse, so a tire that brakes hard steers less.
	maxLateral := float32(d.lateralFriction * normalImpulse)
	maxRolling := float32(d.rollingFriction * normalImpulse)
	d.saturated = false
	if maxLateral > 0 && maxRolling > 0 {
		x, y := lateral/maxLateral, rolling/maxRolling
		if lengthSq := float32(x*x) + float32(y*y); lengthSq > 1 {
			scale := 1 / sqrt(lengthSq)
			lateral = float32(lateral * scale)
			rolling = float32(rolling * scale)
			d.saturated = true
		}
	} else {
		lateral = ClampFloat(lateral, -maxLateral, maxLateral)
		rolling = ClampFloat(rolling, -maxRolling, maxRolling)
	}

	impulse := MulAdd(d.lateralAxis.Mul(lateral-d.lateralImpulse), rolling-d.rollingImpulse, d.rollingAxis)
	d.lateralImpulse, d.rollingImpulse = lateral, rolling
	j.applyLinear(d.anchorA, d.frictionAnchorB, impulse)
}

func (d *tireJoint) force(_ *joint, _ Quat, _ Vec3, invH float32) Vec3 {
	impulse := d.normal.Mul(d.normalImpulse())
	impulse = MulAdd(impulse, d.lateralImpulse, d.lateralAxis)
	return MulAdd(impulse, d.rollingImpulse, d.rollingAxis).Mul(invH)
}

func (d *tireJoint) linearImpulse() float32 {
	return Vec3{X: d.normalImpulse(), Y: d.lateralImpulse, Z: d.rollingImpulse}.Len()
}

// A tire allows every position and every rotation.

func (*tireJoint) angularImpulse(Quat, Quat) Vec3               { return Vec3{} }
func (*tireJoint) linearSeparation(*joint, Quat, Vec3) float32  { return 0 }
func (*tireJoint) angularSeparation(*joint, Quat, Quat) float32 { return 0 }
