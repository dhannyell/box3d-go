package b3

// newJointSolver returns an empty solver, or nil for a type that does not
// exist.
func newJointSolver(jointType JointType) jointSolver {
	switch jointType {
	case FilterJoint:
		return filterJoint{}
	case DistanceJoint:
		return &distanceJoint{}
	case MotionLockJoint:
		return &motionLockJoint{}
	case MotorJoint:
		return &motorJoint{}
	case MoverJoint:
		return &moverJoint{}
	case ParallelJoint:
		return &parallelJoint{}
	case PogoJoint:
		return &pogoJoint{}
	case PrismaticJoint:
		return &prismaticJoint{}
	case RevoluteJoint:
		return &revoluteJoint{}
	case SphericalJoint:
		return &sphericalJoint{}
	case TireJoint:
		return &tireJoint{}
	case WeldJoint:
		return &weldJoint{}
	case WheelJoint:
		return &wheelJoint{}
	}
	return nil
}

func (c *codec) joint(j *joint) {
	integers(c, &j.setIndex, &j.colorIndex, &j.localIndex, &j.jointId, &j.islandId, &j.islandIndex)
	for i := range j.edges {
		integers(c, &j.edges[i].bodyId, &j.edges[i].prevKey, &j.edges[i].nextKey)
	}
	c.transform(&j.localFrameA)
	c.transform(&j.localFrameB)
	c.floats(&j.forceThreshold, &j.torqueThreshold, &j.constraintHertz, &j.constraintDampingRatio, &j.drawScale)
	c.bools(&j.fixedRotation, &j.collideConnected)
	integer(c, &j.generation)

	// The last step left these, and the Get functions can read them.
	integers(c, &j.indexA, &j.indexB)
	c.solverBody(&j.bodyA)
	c.solverBody(&j.bodyB)
	c.vec3(&j.motion.offset)
	c.quat(&j.motion.rotationA)
	c.quat(&j.motion.rotationB)
	c.mat3(&j.inertiaSum)
	c.transform(&j.frameA)
	c.transform(&j.frameB)
	c.vec3s(&j.deltaCenter, &j.separation, &j.deltaA, &j.deltaB)
	c.quat(&j.rotationA)
	c.softness(&j.constraintSoftness)

	// A free slot has no solver.
	jointType := JointType(nullIndex)
	if j.solver != nil {
		jointType = j.solver.jointType()
	}
	integer(c, &jointType)
	if jointType == nullIndex {
		return
	}
	if c.decoding {
		j.solver = newJointSolver(jointType)
		j.flat, j.copied = flatOf(j.solver), copiedOf(j.solver)
	}
	if j.solver == nil {
		c.fail()
		return
	}
	j.solver.code(c)
}

func (c *codec) solverBody(b *solverBody) {
	c.vec3s(&b.v, &b.w)
	c.float(&b.invMass)
	c.mat3(&b.invI)
}

func (c *codec) softness(values ...*softness) {
	for _, s := range values {
		c.floats(&s.biasRate, &s.massScale, &s.impulseScale)
	}
}

func (c *codec) hingeAxes(a *hingeAxes) { c.vec3s(&a.x, &a.y) }

func (filterJoint) code(*codec) {}

func (j *distanceJoint) code(c *codec) {
	c.floats(
		&j.length, &j.hertz, &j.dampingRatio, &j.lowerSpringForce, &j.upperSpringForce, &j.minLength,
		&j.maxLength, &j.maxMotorForce, &j.motorSpeed, &j.impulse, &j.lowerImpulse, &j.upperImpulse,
		&j.motorImpulse, &j.axialMass,
	)
	c.softness(&j.spring)
	c.bools(&j.enableSpring, &j.enableLimit, &j.enableMotor)
}

func (j *motionLockJoint) code(c *codec) {
	c.bools(&j.lockLinear[0], &j.lockLinear[1], &j.lockLinear[2])
	c.bools(&j.lockAngularXY, &j.diagonal)
	c.floats(&j.axisImpulse[0], &j.axisImpulse[1], &j.axisImpulse[2])
	c.vec2(&j.perpImpulse)
	c.hingeAxes(&j.perpAxes)
}

func (j *motorJoint) code(c *codec) {
	c.vec3s(
		&j.linearVelocity, &j.angularVelocity, &j.linearVelocityImpulse, &j.angularVelocityImpulse,
		&j.linearSpringImpulse, &j.angularSpringImpulse,
	)
	c.floats(
		&j.maxVelocityForce, &j.maxVelocityTorque, &j.linearHertz, &j.linearDampingRatio,
		&j.maxSpringForce, &j.angularHertz, &j.angularDampingRatio, &j.maxSpringTorque,
	)
	c.softness(&j.linearSpring, &j.angularSpring)
	c.mat3(&j.angularMass)
}

func (j *moverJoint) code(c *codec) {
	c.vec3s(&j.linearVelocity, &j.axisX, &j.axisZ)
	c.floats(&j.maxForce, &j.linearMass)
	c.vec2(&j.impulse)
}

func (j *parallelJoint) code(c *codec) {
	c.floats(&j.hertz, &j.dampingRatio, &j.maxTorque)
	c.vec2(&j.perpImpulse)
	c.hingeAxes(&j.perpAxes)
	c.softness(&j.spring)
}

func (j *pogoJoint) code(c *codec) {
	c.vec3s(&j.normal)
	c.floats(
		&j.restLength, &j.hertz, &j.dampingRatio, &j.maxTensionForce, &j.maxCompressionForce, &j.impulse,
		&j.velocity, &j.linearMass,
	)
}

func (j *prismaticJoint) code(c *codec) {
	c.floats(
		&j.hertz, &j.dampingRatio, &j.targetTranslation, &j.lowerTranslation, &j.upperTranslation,
		&j.maxMotorForce, &j.motorSpeed, &j.springImpulse, &j.motorImpulse, &j.lowerImpulse,
		&j.upperImpulse,
	)
	c.vec2(&j.perpImpulse)
	c.vec3s(&j.rotationImpulse)
	c.mat3(&j.axes)
	c.mat3(&j.rotationMass)
	c.softness(&j.spring)
	c.bools(&j.enableSpring, &j.enableLimit, &j.enableMotor)
}

func (j *revoluteJoint) code(c *codec) {
	c.floats(
		&j.hertz, &j.dampingRatio, &j.maxSpringTorque, &j.targetAngle, &j.lowerAngle, &j.upperAngle,
		&j.maxMotorTorque, &j.motorSpeed, &j.springImpulse, &j.motorImpulse, &j.lowerImpulse,
		&j.upperImpulse, &j.axialMass,
	)
	c.vec3s(&j.pointImpulse, &j.axis)
	c.vec2(&j.perpImpulse)
	c.hingeAxes(&j.perpAxes)
	c.softness(&j.spring)
	c.bools(&j.enableSpring, &j.enableLimit, &j.enableMotor)
}

func (j *sphericalJoint) code(c *codec) {
	c.floats(
		&j.hertz, &j.dampingRatio, &j.coneAngle, &j.lowerTwistAngle, &j.upperTwistAngle, &j.maxMotorTorque,
		&j.swingImpulse, &j.lowerTwistImpulse, &j.upperTwistImpulse, &j.swingMass, &j.twistMass,
	)
	c.quat(&j.targetRotation)
	c.vec3s(&j.motorVelocity, &j.pointImpulse, &j.springImpulse, &j.motorImpulse, &j.swingAxis, &j.twistJacobian)
	c.mat3(&j.rotationMass)
	c.softness(&j.spring)
	c.bools(&j.enableSpring, &j.enableConeLimit, &j.enableTwistLimit, &j.enableMotor)
}

func (j *tireJoint) code(c *codec) {
	c.vec3s(&j.localNormal, &j.normal, &j.lateralAxis, &j.rollingAxis, &j.anchorA, &j.anchorB, &j.frictionAnchorB)
	c.floats(
		&j.radius, &j.halfWidth, &j.maxLength, &j.restLength, &j.hertz, &j.dampingRatio,
		&j.bumpDampingRatio, &j.maxSuspensionForce, &j.stopHertz, &j.stopDampingRatio, &j.lateralFriction,
		&j.rollingFriction, &j.rollingResistance, &j.brakeForce, &j.forceHeight, &j.suspensionImpulse,
		&j.stopImpulse, &j.lateralImpulse, &j.rollingImpulse, &j.normalMass, &j.lateralMass,
		&j.rollingMass, &j.cosine, &j.contactRadius,
	)
	c.softness(&j.spring, &j.bump, &j.stop)
	c.bools(&j.saturated)
}

func (j *weldJoint) code(c *codec) {
	c.floats(&j.linearHertz, &j.linearDampingRatio, &j.angularHertz, &j.angularDampingRatio)
	c.vec3s(&j.pointImpulse, &j.rotationImpulse)
	c.softness(&j.linearSpring, &j.angularSpring)
	c.mat3(&j.angularMass)
}

func (j *wheelJoint) code(c *codec) {
	c.floats(
		&j.suspensionHertz, &j.suspensionDampingRatio, &j.lowerSuspensionLimit, &j.upperSuspensionLimit,
		&j.maxSpinTorque, &j.spinSpeed, &j.steeringHertz, &j.steeringDampingRatio, &j.targetSteeringAngle,
		&j.maxSteeringTorque, &j.lowerSteeringLimit, &j.upperSteeringLimit, &j.spinImpulse,
		&j.suspensionSpringImpulse, &j.lowerSuspensionImpulse, &j.upperSuspensionImpulse,
		&j.steeringSpringImpulse, &j.lowerSteeringImpulse, &j.upperSteeringImpulse, &j.spinMass,
		&j.suspensionMass, &j.steeringMass,
	)
	c.vec2(&j.acrossImpulse)
	c.vec2(&j.perpImpulse)
	c.softness(&j.suspensionSpring, &j.steeringSpring)
	c.bools(
		&j.enableSuspensionSpring, &j.enableSuspensionLimit, &j.enableSpinMotor, &j.enableSteering,
		&j.enableSteeringLimit,
	)
}
