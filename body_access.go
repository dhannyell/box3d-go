package b3

// GetWorld returns the world of the body.
func (id BodyId) GetWorld() WorldId {
	w, _, _ := readBody(id)
	return w.makeWorldId()
}

// SetName replaces the name of the body.
func (id BodyId) SetName(name string) {
	w, b, _ := readBody(id)
	w.record(opBodySetName, &id, &name)
	b.name = name
}

// SetUserData replaces the user data of the body.
func (id BodyId) SetUserData(userData any) {
	_, b, _ := readBody(id)
	b.userData = userData
}

// GetShapeCount returns the number of shapes of the body.
func (id BodyId) GetShapeCount() int {
	_, b, _ := readBody(id)
	return b.shapeCount
}

// GetJointCount returns the number of joints of the body.
func (id BodyId) GetJointCount() int {
	_, b, _ := readBody(id)
	return b.jointCount
}

// GetContactData returns the contacts of the body whose shapes touch.
func (id BodyId) GetContactData() []ContactData {
	w, b, _ := readBody(id)
	return w.mustBeUnlocked().touchingContacts(b, nullIndex)
}

// GetLocalPoint turns a world point into a point in the frame of the body.
func (id BodyId) GetLocalPoint(worldPoint Pos) Vec3 {
	return InvTransformPoint(id.GetTransform(), worldPoint)
}

// GetWorldPoint turns a point in the frame of the body into a world point.
func (id BodyId) GetWorldPoint(localPoint Vec3) Pos {
	return TransformPoint(id.GetTransform(), localPoint)
}

// GetLocalVector turns a world direction into a direction in the frame of the
// body.
func (id BodyId) GetLocalVector(worldVector Vec3) Vec3 {
	return InvRotateVector(id.GetRotation(), worldVector)
}

// GetWorldVector turns a direction in the frame of the body into a world
// direction.
func (id BodyId) GetWorldVector(localVector Vec3) Vec3 {
	return RotateVector(id.GetRotation(), localVector)
}

// pointVelocity returns the velocity of a point of the body. The lever goes
// from the center of mass to the point.
func (s *bodyState) pointVelocity(lever Vec3) Vec3 {
	return s.linearVelocity.Add(Cross(s.angularVelocity, lever))
}

// GetLocalPointVelocity returns the world velocity of a point in the frame of
// the body. It is zero for a body that is not awake.
func (id BodyId) GetLocalPointVelocity(localPoint Vec3) Vec3 {
	w, b, sim := readBody(id)
	if state := w.bodyState(b); state != nil {
		return state.pointVelocity(RotateVector(sim.transform.Q, localPoint.Sub(sim.localCenter)))
	}
	return Vec3{}
}

// GetWorldPointVelocity returns the world velocity of the body at a world
// point. It is zero for a body that is not awake.
func (id BodyId) GetWorldPointVelocity(worldPoint Pos) Vec3 {
	w, b, sim := readBody(id)
	if state := w.bodyState(b); state != nil {
		return state.pointVelocity(worldPoint.Sub(sim.center))
	}
	return Vec3{}
}

// SetTargetTransform sets the velocities that move the body to a pose in
// timeStep seconds. Use it for a kinematic body, for example a platform, so
// that it pushes the others. The result is close but not exact.
//
// A sleeping body ignores it unless wake is true and the pose is far enough.
func (id BodyId) SetTargetTransform(target WorldTransform, timeStep float32, wake bool) {
	if !IsValidTransform(target) {
		panic("box3d: SetTargetTransform needs a valid transform")
	}
	if !IsValidFloat(timeStep) {
		panic("box3d: SetTargetTransform needs a valid time step")
	}
	w, b, sim := readBody(id)
	w.mustBeUnlocked()
	w.record(opBodySetTargetTransform, &id, &target, &timeStep, &wake)
	if b.setIndex == disabledSet || b.bodyType == StaticBody || timeStep <= 0 || b.setIndex != awakeSet && !wake {
		return
	}

	invTimeStep := 1 / timeStep
	linearVelocity := TransformPoint(target, sim.localCenter).Sub(sim.center).Mul(invTimeStep)

	// The derivative of a rotation is q' = 0.5 * w * q. The sign of q2 selects
	// the short way around.
	q1, q2 := sim.transform.Q, target.Q
	if DotQuat(q1, q2) < 0 {
		q2 = NegateQuat(q2)
	}
	omega := MulQuat(Quat{V: q2.V.Sub(q1.V), S: q2.S - q1.S}, Conjugate(q1))
	angularVelocity := omega.V.Mul(float32(2 * invTimeStep))
	if b.flags&fixedRotation != 0 {
		angularVelocity = Vec3{}
	}

	if b.setIndex != awakeSet {
		if linearVelocity.Len()+MulComponents(angularVelocity, sim.maxExtent).Len() < b.sleepThreshold {
			return
		}
		w.wakeBody(b)
	}
	state := w.bodyState(b)
	state.linearVelocity = linearVelocity
	state.angularVelocity = angularVelocity
}

// addLinearImpulse changes the velocity at once, up to the speed limit.
func (w *world) addLinearImpulse(b *body, impulse Vec3) {
	state := w.bodyState(b)
	state.linearVelocity = MulAdd(state.linearVelocity, w.bodySim(b).invMass, impulse)
	if state.linearVelocity.LenSq() > w.maxLinearSpeed*w.maxLinearSpeed {
		state.linearVelocity = state.linearVelocity.Normalize().Mul(w.maxLinearSpeed)
	}
}

// ApplyLinearImpulse changes the velocity at once, like a hit at a world point,
// in newton seconds. A point away from the center of mass also turns the body.
// For a push that lasts, use ApplyForce. A sleeping body ignores the impulse
// unless wake is true.
func (id BodyId) ApplyLinearImpulse(impulse Vec3, point Pos, wake bool) {
	if !IsValidVec3(impulse) || !IsValidVec3(point) {
		panic("box3d: ApplyLinearImpulse needs a valid impulse and point")
	}
	w, b := changeBody(id, wake)
	w.record(opBodyApplyLinearImpulse, &id, &impulse, &point, &wake)
	if b.setIndex == awakeSet {
		w.addLinearImpulse(b, impulse)
		sim, state := w.bodySim(b), w.bodyState(b)
		delta := MulMV(sim.invInertiaWorld, Cross(point.Sub(sim.center), impulse))
		state.angularVelocity = state.angularVelocity.Add(delta)
	}
}

// ApplyLinearImpulseToCenter changes the velocity at once, like a hit at the
// center of mass, in newton seconds. A sleeping body ignores the impulse unless
// wake is true.
func (id BodyId) ApplyLinearImpulseToCenter(impulse Vec3, wake bool) {
	if !IsValidVec3(impulse) {
		panic("box3d: ApplyLinearImpulseToCenter needs a valid impulse")
	}
	w, b := changeBody(id, wake)
	w.record(opBodyApplyLinearImpulseToCenter, &id, &impulse, &wake)
	if b.setIndex == awakeSet {
		w.addLinearImpulse(b, impulse)
	}
}

// ApplyAngularImpulse changes the angular velocity at once, in newton meter
// seconds. For a turn that lasts, use ApplyTorque. A sleeping body ignores the
// impulse unless wake is true.
func (id BodyId) ApplyAngularImpulse(impulse Vec3, wake bool) {
	if !IsValidVec3(impulse) {
		panic("box3d: ApplyAngularImpulse needs a valid impulse")
	}
	w, b := changeBody(id, wake)
	w.record(opBodyApplyAngularImpulse, &id, &impulse, &wake)
	if b.setIndex == awakeSet {
		sim, state := w.bodySim(b), w.bodyState(b)
		delta := MulMV(sim.invInertiaLocal, InvRotateVector(sim.transform.Q, impulse))
		state.angularVelocity = state.angularVelocity.Add(RotateVector(sim.transform.Q, delta))
	}
}

// GetMass returns the mass, in kilograms. It is zero for a static or kinematic
// body.
func (id BodyId) GetMass() float32 {
	_, b, _ := readBody(id)
	return b.mass
}

// GetInverseMass returns 1 / mass, or zero when the mass is zero.
func (id BodyId) GetInverseMass() float32 {
	_, _, sim := readBody(id)
	return sim.invMass
}

// GetLocalCenter returns the center of mass in the frame of the body.
func (id BodyId) GetLocalCenter() Vec3 {
	_, _, sim := readBody(id)
	return sim.localCenter
}

// GetLocalRotationalInertia returns the inertia about the center of mass, in
// the frame of the body.
func (id BodyId) GetLocalRotationalInertia() Mat3 {
	_, _, sim := readBody(id)
	return sim.inertia
}

// GetWorldInverseRotationalInertia returns the inverse of the inertia about the
// center of mass, in world space.
func (id BodyId) GetWorldInverseRotationalInertia() Mat3 {
	_, _, sim := readBody(id)
	return sim.invInertiaWorld
}

// GetMinExtent returns the smallest distance from the centroid of a shape to
// its surface.
func (id BodyId) GetMinExtent() float32 {
	_, _, sim := readBody(id)
	return sim.minExtent
}

// GetMaxExtent returns how far the shapes reach from the center of mass, on
// each axis of the body.
func (id BodyId) GetMaxExtent() Vec3 {
	_, _, sim := readBody(id)
	return sim.maxExtent
}

// GetMaxExtentOrigin returns how far the shapes can reach from the origin of the
// body, on each of its axes. The shapes can be smaller.
func (id BodyId) GetMaxExtentOrigin() Vec3 {
	_, _, sim := readBody(id)
	return sim.maxExtent.Add(Abs(sim.localCenter))
}

// SetLinearDamping sets how fast the body loses its velocity. See
// [BodyDef].LinearDamping.
func (id BodyId) SetLinearDamping(damping float32) {
	if !isValidNonNegative(damping) {
		panic("box3d: SetLinearDamping needs a damping that is not negative")
	}
	w, b := changeBody(id, false)
	w.record(opBodySetLinearDamping, &id, &damping)
	w.bodySim(b).linearDamping = damping
}

// GetLinearDamping returns the linear damping.
func (id BodyId) GetLinearDamping() float32 {
	_, _, sim := readBody(id)
	return sim.linearDamping
}

// SetAngularDamping sets how fast the body loses its angular velocity. See
// [BodyDef].AngularDamping.
func (id BodyId) SetAngularDamping(damping float32) {
	if !isValidNonNegative(damping) {
		panic("box3d: SetAngularDamping needs a damping that is not negative")
	}
	w, b := changeBody(id, false)
	w.record(opBodySetAngularDamping, &id, &damping)
	w.bodySim(b).angularDamping = damping
}

// GetAngularDamping returns the angular damping.
func (id BodyId) GetAngularDamping() float32 {
	_, _, sim := readBody(id)
	return sim.angularDamping
}

// SetGravityScale sets how strong the gravity is for this body. Zero makes it
// float. It does not wake the body.
func (id BodyId) SetGravityScale(scale float32) {
	if !IsValidFloat(scale) {
		panic("box3d: SetGravityScale needs a valid scale")
	}
	w, b := changeBody(id, false)
	w.record(opBodySetGravityScale, &id, &scale)
	w.bodySim(b).gravityScale = scale
}

// GetGravityScale returns how strong the gravity is for this body.
func (id BodyId) GetGravityScale() float32 {
	_, _, sim := readBody(id)
	return sim.gravityScale
}

// EnableSleep lets the body sleep. Turning it off wakes the body.
func (id BodyId) EnableSleep(enable bool) {
	w, b := changeBody(id, false)
	w.record(opBodyEnableSleep, &id, &enable)
	if enable == (b.flags&enableSleep != 0) {
		return
	}
	w.setBodyFlag(b, enableSleep, enable)
	if !enable {
		w.wakeBody(b)
	}
}

// IsSleepEnabled reports whether the body can sleep.
func (id BodyId) IsSleepEnabled() bool {
	_, b, _ := readBody(id)
	return b.flags&enableSleep != 0
}

// SetSleepThreshold sets the speed under which the body can sleep, in meters
// per second.
func (id BodyId) SetSleepThreshold(threshold float32) {
	if !isValidNonNegative(threshold) {
		panic("box3d: SetSleepThreshold needs a speed that is not negative")
	}
	w, b := changeBody(id, false)
	w.record(opBodySetSleepThreshold, &id, &threshold)
	b.sleepThreshold = threshold
}

// GetSleepThreshold returns the speed under which the body can sleep.
func (id BodyId) GetSleepThreshold() float32 {
	_, b, _ := readBody(id)
	return b.sleepThreshold
}

// SetSafetyFactor sets how far the body can move in a step before continuous
// collision looks at it. See [BodyDef].SafetyFactor.
func (id BodyId) SetSafetyFactor(factor float32) {
	if !isValidNonNegative(factor) {
		panic("box3d: SetSafetyFactor needs a factor that is not negative")
	}
	w, b := changeBody(id, false)
	w.record(opBodySetSafetyFactor, &id, &factor)
	b.safetyFactor = factor
}

// GetSafetyFactor returns the safety factor of continuous collision.
func (id BodyId) GetSafetyFactor() float32 {
	_, b, _ := readBody(id)
	return b.safetyFactor
}

// SetFixedRotation stops the body from turning, or lets it turn again.
func (id BodyId) SetFixedRotation(fixed bool) {
	w, b := changeBody(id, false)
	w.record(opBodySetFixedRotation, &id, &fixed)
	if fixed == (b.flags&fixedRotation != 0) {
		return
	}
	w.setBodyFlag(b, fixedRotation, fixed)
	if state := w.bodyState(b); state != nil && fixed {
		state.angularVelocity = Vec3{}
	}
	sim := w.bodySim(b)
	sim.updateInverseInertia()
	w.updateIsotropicInertia(b, sim)
}

// IsFixedRotation reports whether the body cannot turn.
func (id BodyId) IsFixedRotation() bool {
	_, b, _ := readBody(id)
	return b.flags&fixedRotation != 0
}

// AllowFastRotation removes the limit of the angular speed. Use it only for a
// round body, such as a wheel. See [BodyDef].AllowFastRotation.
func (id BodyId) AllowFastRotation(allow bool) {
	w, b := changeBody(id, false)
	w.record(opBodyAllowFastRotation, &id, &allow)
	w.setBodyFlag(b, allowFastRotation, allow)
}

// IsFastRotationAllowed reports whether the body has no limit of the angular
// speed.
func (id BodyId) IsFastRotationAllowed() bool {
	_, b, _ := readBody(id)
	return b.flags&allowFastRotation != 0
}

// EnableContactRecycling lets a step keep the contacts of a body that almost
// does not move. Only the contacts that begin after this call use it. See
// [BodyDef].EnableContactRecycling.
func (id BodyId) EnableContactRecycling(enable bool) {
	w, b := changeBody(id, false)
	w.record(opBodyEnableContactRecycling, &id, &enable)
	w.setBodyFlag(b, enableContactRecycling, enable)
}

// IsContactRecyclingEnabled reports whether a step can keep the contacts of the
// body.
func (id BodyId) IsContactRecyclingEnabled() bool {
	_, b, _ := readBody(id)
	return b.flags&enableContactRecycling != 0
}

// EnableHitEvents turns the hit events of every shape of the body on or off. A
// contact that exists can need a move before it uses the change.
func (id BodyId) EnableHitEvents(enable bool) {
	w, b := changeBody(id, false)
	w.record(opBodyEnableHitEvents, &id, &enable)
	for shapeId := b.headShapeId; shapeId != nullIndex; shapeId = w.shapes[shapeId].nextShapeId {
		w.shapes[shapeId].setFlag(enableHitEvents, enable)
	}
}
