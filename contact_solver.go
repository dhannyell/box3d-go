package b3

const (
	// minFrictionWeight is the weight of a point far from the surface in the
	// friction center. It is not zero, because the sum is a divisor.
	minFrictionWeight float32 = 1e-10

	// toiRigidSeparation moves the points of a body with a time of impact a
	// little apart. The solver then keeps them rigid and does not push them.
	toiRigidSeparation = 0.01 * LinearSlop

	// toiRigidSeparationLimit excludes the deeper points, which need the push.
	toiRigidSeparationLimit = -MeshRestOffset - LinearSlop
)

// softness makes a constraint act as a spring with a damper. See
// https://box2d.org/files/ErinCatto_SoftConstraints_GDC2011.pdf
type softness struct {
	biasRate     float32
	massScale    float32
	impulseScale float32
}

// makeSoft returns the softness of a spring with a frequency in hertz, for a
// time step h. The two scales add up to one.
func makeSoft(hertz, dampingRatio, h float32) softness {
	if hertz == 0 {
		return softness{}
	}
	omega := float32(2 * Pi * hertz)
	a1 := float32(2*dampingRatio) + float32(h*omega)
	a2 := float32(h * omega * a1)
	a3 := 1 / (1 + a2)
	return softness{biasRate: omega / a1, massScale: float32(a2 * a3), impulseScale: a3}
}

// contactConstraint is a contact of the overflow color, as the solver needs
// it. The other colors use contactConstraintW.
type contactConstraint struct {
	// manifolds follows the manifolds of the contact.
	manifolds []manifoldConstraint

	contactId int

	// These index the awake bodies. They are nullIndex for a static body.
	indexA, indexB int

	invMassA, invMassB float32
	invIA, invIB       Mat3
	rollingMass        Mat3
	softness           softness

	friction          float32
	restitution       float32
	rollingResistance float32
}

type manifoldConstraint struct {
	points     [MaxManifoldPoints]pointConstraint
	pointCount int

	normal   Vec3
	tangent1 Vec3
	tangent2 Vec3

	// Friction acts at the center of the points.
	centerA, centerB Vec3
	tangentMass      mat2
	frictionImpulse  Vec2
	tangentVelocity  Vec2

	twistMass      float32
	twistImpulse   float32
	rollingImpulse Vec3
}

type pointConstraint struct {
	anchorA, anchorB Vec3

	// baseSeparation is the separation without the anchors. A sub-step adds the
	// part that the motion of the bodies changes:
	//
	//	s = base + dot(dpB - dpA + rotate(dqB, rB) - rotate(dqA, rA), normal)
	baseSeparation float32

	// relativeVelocity is the normal velocity before the step.
	relativeVelocity float32

	normalImpulse      float32
	totalNormalImpulse float32
	restitutionImpulse float32
	normalMass         float32

	// leverArm is the distance to the friction center, for the twist friction.
	leverArm float32
}

// decodeAwakeIndex returns the index of an awake body, and nullIndex for any
// other. See encodeBodySimIndex.
func decodeAwakeIndex(encoded int) int { return max(encoded, nullIndex) }

// identityState stands for a static body, which has no state.
var identityState = bodyState{deltaRotation: QuatIdentity()}

// solverBody is the part of a body that the overflow constraints change. A
// local copy keeps the writes out of the shared states.
type solverBody struct {
	v, w    Vec3
	invMass float32
	invI    Mat3
}

// push adds an impulse at an anchor.
func (b *solverBody) push(anchor, impulse Vec3) {
	b.v = MulAdd(b.v, b.invMass, impulse)
	b.w = b.w.Add(MulMV(b.invI, Cross(anchor, impulse)))
}

// pull subtracts an impulse at an anchor.
func (b *solverBody) pull(anchor, impulse Vec3) {
	b.v = MulSub(b.v, b.invMass, impulse)
	b.w = b.w.Sub(MulMV(b.invI, Cross(anchor, impulse)))
}

func (b *solverBody) velocityAt(anchor Vec3) Vec3 { return b.v.Add(Cross(b.w, anchor)) }

// loadBodies returns the bodies of a constraint and how they moved in the step.
func (c *contactConstraint) loadBodies(states []bodyState) (a, b solverBody, motion pairMotion) {
	stateA, stateB := &identityState, &identityState
	if c.indexA != nullIndex {
		stateA = &states[c.indexA]
	}
	if c.indexB != nullIndex {
		stateB = &states[c.indexB]
	}
	a = solverBody{v: stateA.linearVelocity, w: stateA.angularVelocity, invMass: c.invMassA, invI: c.invIA}
	b = solverBody{v: stateB.linearVelocity, w: stateB.angularVelocity, invMass: c.invMassB, invI: c.invIB}
	motion = pairMotion{
		offset:    stateB.deltaPosition.Sub(stateA.deltaPosition),
		rotationA: stateA.deltaRotation,
		rotationB: stateB.deltaRotation,
	}
	return a, b, motion
}

func (c *contactConstraint) storeBodies(states []bodyState, a, b *solverBody) {
	storeBody(states, c.indexA, a)
	storeBody(states, c.indexB, b)
}

// storeBody writes only to a dynamic body, because workers can share the others.
func storeBody(states []bodyState, index int, b *solverBody) {
	if index != nullIndex && states[index].flags&dynamicFlag != 0 {
		states[index].linearVelocity = b.v
		states[index].angularVelocity = b.w
	}
}

// pairMotion is how far two bodies moved since the start of the step.
type pairMotion struct {
	offset               Vec3
	rotationA, rotationB Quat
}

func (p *pointConstraint) separation(motion *pairMotion, normal Vec3) float32 {
	rB := RotateVector(motion.rotationB, p.anchorB)
	rA := RotateVector(motion.rotationA, p.anchorA)
	return motion.offset.Add(rB.Sub(rA)).Dot(normal) + p.baseSeparation
}

// prepareOverflow loads the contacts of the overflow color.
func prepareOverflow(context *stepContext) {
	w := context.world
	for i, contactId := range w.constraintGraph[overflowIndex].contacts {
		context.prepareContact(&w.overflowConstraints[i], &w.contacts[contactId])
	}
}

func (context *stepContext) prepareContact(constraint *contactConstraint, c *contact) {
	c.prepareRecycledContact(context.sims, context.staticSims)

	indexA, indexB := decodeAwakeIndex(c.encodedBodySimA), decodeAwakeIndex(c.encodedBodySimB)
	simA, simB := context.solverSim(indexA), context.solverSim(indexB)

	constraint.contactId = c.contactId
	constraint.indexA, constraint.indexB = indexA, indexB
	constraint.invMassA, constraint.invIA = simA.invMass, simA.invInertiaWorld
	constraint.invMassB, constraint.invIB = simB.invMass, simB.invInertiaWorld
	constraint.rollingMass = InvertMatrix(AddMM(simA.invInertiaWorld, simB.invInertiaWorld))
	constraint.softness = context.contactSoftness
	if c.flags&contactStaticFlag != 0 {
		constraint.softness = context.staticSoftness
	}
	constraint.friction = c.friction
	constraint.restitution = c.restitution
	constraint.rollingResistance = c.rollingResistance

	hitEvents := c.flags&simEnableHitEvent != 0
	context.anyHitEvents = context.anyHitEvents || hitEvents
	context.anyRestitution = context.anyRestitution || c.restitution > 0
	sampleVelocity := hitEvents || c.restitution > 0
	floor := separationFloor(simA, simB)

	for i := range c.manifolds {
		manifold, m := &c.manifolds[i], &constraint.manifolds[i]
		m.prepare(constraint, c, manifold, floor, context.warmStartScale)

		if sampleVelocity {
			bodyA, bodyB, _ := constraint.loadBodies(context.states)
			for j := range m.pointCount {
				p := &m.points[j]
				p.relativeVelocity = m.normal.Dot(bodyB.velocityAt(p.anchorB).Sub(bodyA.velocityAt(p.anchorA)))
				if hitEvents {
					manifold.Points[j].NormalVelocity = p.relativeVelocity
				}
			}
		}
	}
}

// separationFloor is the smallest separation of the points of two bodies.
func separationFloor(simA, simB *bodySim) float32 {
	if (simA.flags|simB.flags)&hadTimeOfImpact != 0 {
		return toiRigidSeparation
	}
	return -Huge
}

// prepare loads a manifold.
func (m *manifoldConstraint) prepare(
	constraint *contactConstraint, c *contact, manifold *Manifold, floor, warmStartScale float32,
) {
	mA, iA := constraint.invMassA, constraint.invIA
	mB, iB := constraint.invMassB, constraint.invIB
	normal := manifold.Normal
	tangent1 := Perp(normal)
	tangent2 := Cross(tangent1, normal)

	m.pointCount = manifold.PointCount
	m.normal, m.tangent1, m.tangent2 = normal, tangent1, tangent2
	m.tangentVelocity = Vec2{X: c.tangentVelocity.Dot(tangent1), Y: c.tangentVelocity.Dot(tangent2)}

	var centerA, centerB Vec3
	var totalWeight float32
	for i := range manifold.PointCount {
		source := &manifold.Points[i]
		rA, rB := source.AnchorA, source.AnchorB

		separation := source.Separation
		if separation > toiRigidSeparationLimit {
			separation = MaxFloat(separation, floor)
		}

		rnA, rnB := Cross(rA, normal), Cross(rB, normal)
		kNormal := mA + mB + rnA.Dot(MulMV(iA, rnA)) + rnB.Dot(MulMV(iB, rnB))
		var normalMass float32
		if kNormal > 0 {
			normalMass = 1 / kNormal
		}
		m.points[i] = pointConstraint{
			anchorA:        rA,
			anchorB:        rB,
			baseSeparation: separation - rB.Sub(rA).Dot(normal),
			normalImpulse:  float32(warmStartScale * source.NormalImpulse),
			normalMass:     normalMass,
		}

		// The friction center must move smoothly when a point begins to touch,
		// so a point loses its weight slowly with the distance.
		weight := ClampFloat(2-float32(separation*(1/SpeculativeDistance)), minFrictionWeight, 1)
		centerA = MulAdd(centerA, weight, rA)
		centerB = MulAdd(centerB, weight, rB)
		totalWeight += weight
	}

	invWeight := 1 / totalWeight
	centerA, centerB = centerA.Mul(invWeight), centerB.Mul(invWeight)
	m.centerA, m.centerB = centerA, centerB
	for i := range m.pointCount {
		m.points[i].leverArm = m.points[i].anchorA.Distance(centerA)
	}

	rtA1, rtA2 := Cross(centerA, tangent1), Cross(centerA, tangent2)
	rtB1, rtB2 := Cross(centerB, tangent1), Cross(centerB, tangent2)
	kxy := rtA1.Dot(MulMV(iA, rtA2)) + rtB1.Dot(MulMV(iB, rtB2))
	m.tangentMass = invert2(mat2{
		cx: Vec2{X: mA + mB + rtA1.Dot(MulMV(iA, rtA1)) + rtB1.Dot(MulMV(iB, rtB1)), Y: kxy},
		cy: Vec2{X: kxy, Y: mA + mB + rtA2.Dot(MulMV(iA, rtA2)) + rtB2.Dot(MulMV(iB, rtB2))},
	})
	m.frictionImpulse = Vec2{
		X: float32(warmStartScale * manifold.FrictionImpulse.Dot(tangent1)),
		Y: float32(warmStartScale * manifold.FrictionImpulse.Dot(tangent2)),
	}

	m.twistMass = 0
	if k := normal.Dot(MulMV(AddMM(iA, iB), normal)); k > 0 {
		m.twistMass = 1 / k
	}
	m.twistImpulse = float32(warmStartScale * manifold.TwistImpulse)
	m.rollingImpulse = manifold.RollingImpulse.Mul(warmStartScale)
}

// warmStartOverflow applies the impulses of the last sub-step, so that the
// solver starts near the solution.
func warmStartOverflow(context *stepContext) {
	for i := range context.world.overflowConstraints {
		c := &context.world.overflowConstraints[i]

		var linearImpulse, angularImpulseA, angularImpulseB Vec3
		for j := range c.manifolds {
			m := &c.manifolds[j]
			var normalImpulse float32
			var momentA, momentB Vec3
			for k := range m.pointCount {
				p := &m.points[k]
				normalImpulse += p.normalImpulse
				momentA = MulAdd(momentA, p.normalImpulse, p.anchorA)
				momentB = MulAdd(momentB, p.normalImpulse, p.anchorB)
			}

			friction := Blend2(m.frictionImpulse.X, m.tangent1, m.frictionImpulse.Y, m.tangent2)
			twist := m.normal.Mul(m.twistImpulse)
			linearImpulse = linearImpulse.Add(MulAdd(friction, normalImpulse, m.normal))

			angularA := Cross(momentA, m.normal).Add(Cross(m.centerA, friction)).Add(twist)
			angularB := Cross(momentB, m.normal).Add(Cross(m.centerB, friction)).Add(twist)
			angularImpulseA = angularImpulseA.Add(angularA.Add(m.rollingImpulse))
			angularImpulseB = angularImpulseB.Add(angularB.Add(m.rollingImpulse))
		}

		bodyA, bodyB, _ := c.loadBodies(context.states)
		bodyA.v = MulSub(bodyA.v, bodyA.invMass, linearImpulse)
		bodyA.w = bodyA.w.Sub(MulMV(bodyA.invI, angularImpulseA))
		bodyB.v = MulAdd(bodyB.v, bodyB.invMass, linearImpulse)
		bodyB.w = bodyB.w.Add(MulMV(bodyB.invI, angularImpulseB))
		c.storeBodies(context.states, &bodyA, &bodyB)
	}
}

// pushOverflow keeps the shapes apart, with a soft push where they overlap. It
// has no friction and no restitution.
func pushOverflow(context *stepContext) {
	for i := range context.world.overflowConstraints {
		c := &context.world.overflowConstraints[i]
		bodyA, bodyB, motion := c.loadBodies(context.states)

		for j := range c.manifolds {
			m := &c.manifolds[j]
			for k := range m.pointCount {
				p := &m.points[k]

				// A point that is still apart can close the distance in one
				// sub-step, but no more.
				s := p.separation(&motion, m.normal)
				bias := float32(s * context.invH)
				massScale, impulseScale := float32(1), float32(0)
				if !(s > 0) {
					bias = MaxFloat(float32(c.softness.massScale*c.softness.biasRate*s), -context.world.contactSpeed)
					massScale, impulseScale = c.softness.massScale, c.softness.impulseScale
				}

				vn := bodyB.velocityAt(p.anchorB).Sub(bodyA.velocityAt(p.anchorA)).Dot(m.normal)
				delta := float32(-p.normalMass*(float32(massScale*vn)+bias)) - float32(impulseScale*p.normalImpulse)
				p.applyNormalImpulse(delta, m.normal, &bodyA, &bodyB)
			}
		}
		c.storeBodies(context.states, &bodyA, &bodyB)
	}
}

// applyNormalImpulse adds an impulse, but never pulls the bodies together.
func (p *pointConstraint) applyNormalImpulse(delta float32, normal Vec3, bodyA, bodyB *solverBody) {
	newImpulse := MaxFloat(p.normalImpulse+delta, 0)
	impulse := normal.Mul(newImpulse - p.normalImpulse)
	p.normalImpulse = newImpulse
	bodyA.pull(p.anchorA, impulse)
	bodyB.push(p.anchorB, impulse)
}

// solveOverflow solves the contacts again without the push, which removes the
// speed that it added. It also solves the friction and the rolling resistance.
func solveOverflow(context *stepContext) {
	for i := range context.world.overflowConstraints {
		c := &context.world.overflowConstraints[i]
		bodyA, bodyB, motion := c.loadBodies(context.states)

		for j := range c.manifolds {
			m := &c.manifolds[j]
			var totalImpulse, twistLimit float32
			for k := range m.pointCount {
				p := &m.points[k]
				var bias float32
				if s := p.separation(&motion, m.normal); s > 0 {
					bias = float32(s * context.invH)
				}
				vn := bodyB.velocityAt(p.anchorB).Sub(bodyA.velocityAt(p.anchorA)).Dot(m.normal)
				p.applyNormalImpulse(float32(-p.normalMass*(vn+bias)), m.normal, &bodyA, &bodyB)

				p.totalNormalImpulse += p.normalImpulse
				totalImpulse += p.normalImpulse
				twistLimit += float32(p.leverArm * p.normalImpulse)
			}

			m.solveTwist(float32(c.friction*twistLimit), &bodyA, &bodyB)
			if c.rollingResistance > 0 {
				m.solveRolling(&c.rollingMass, float32(c.rollingResistance*totalImpulse), &bodyA, &bodyB)
			}
			m.solveFriction(float32(c.friction*totalImpulse), &bodyA, &bodyB)
		}
		c.storeBodies(context.states, &bodyA, &bodyB)
	}
}

// solveTwist is the friction against a rotation about the normal.
func (m *manifoldConstraint) solveTwist(maxImpulse float32, bodyA, bodyB *solverBody) {
	speed := m.normal.Dot(bodyB.w.Sub(bodyA.w))
	oldImpulse := m.twistImpulse
	m.twistImpulse = ClampFloat(oldImpulse+float32(-m.twistMass*speed), -maxImpulse, maxImpulse)
	impulse := m.normal.Mul(m.twistImpulse - oldImpulse)
	bodyA.w = bodyA.w.Sub(MulMV(bodyA.invI, impulse))
	bodyB.w = bodyB.w.Add(MulMV(bodyB.invI, impulse))
}

func (m *manifoldConstraint) solveRolling(rollingMass *Mat3, maxImpulse float32, bodyA, bodyB *solverBody) {
	oldImpulse := m.rollingImpulse
	m.rollingImpulse = oldImpulse.Add(Neg(MulMV(*rollingMass, bodyB.w.Sub(bodyA.w))))
	if lengthSq := m.rollingImpulse.LenSq(); lengthSq > float32(maxImpulse*maxImpulse)+scalarEpsilon {
		m.rollingImpulse = m.rollingImpulse.Mul(maxImpulse / sqrt(lengthSq))
	}
	impulse := m.rollingImpulse.Sub(oldImpulse)
	bodyA.w = bodyA.w.Sub(MulMV(bodyA.invI, impulse))
	bodyB.w = bodyB.w.Add(MulMV(bodyB.invI, impulse))
}

func (m *manifoldConstraint) solveFriction(maxImpulse float32, bodyA, bodyB *solverBody) {
	velocity := bodyB.velocityAt(m.centerB).Sub(bodyA.velocityAt(m.centerA))
	slip := mulMV2(m.tangentMass, Vec2{
		X: velocity.Dot(m.tangent1) - m.tangentVelocity.X,
		Y: velocity.Dot(m.tangent2) - m.tangentVelocity.Y,
	})
	newImpulse := sub2(m.frictionImpulse, slip)
	if lengthSq := dot2(newImpulse, newImpulse); lengthSq > maxImpulse*maxImpulse {
		newImpulse = mulSV2(maxImpulse/sqrt(lengthSq), newImpulse)
	}
	delta := sub2(newImpulse, m.frictionImpulse)
	m.frictionImpulse = newImpulse

	impulse := Blend2(delta.X, m.tangent1, delta.Y, m.tangent2)
	bodyA.pull(m.centerA, impulse)
	bodyB.push(m.centerB, impulse)
}

// restituteOverflow makes the fast contacts bounce.
func restituteOverflow(context *stepContext) {
	w := context.world
	for i := range w.overflowConstraints {
		c := &w.overflowConstraints[i]
		if !w.enableRestitutionPropagation && c.restitution == 0 {
			continue
		}
		bodyA, bodyB, motion := c.loadBodies(context.states)
		for j := range c.manifolds {
			m := &c.manifolds[j]
			for k := range m.pointCount {
				p := &m.points[k]

				// A point that was only close has no impulse, and does not bounce.
				compression := p.totalNormalImpulse - p.restitutionImpulse
				bounces := c.restitution > 0 && p.relativeVelocity < -w.restitutionThreshold && compression > 0
				var bias float32
				if bounces {
					bias = float32(c.restitution * p.relativeVelocity)
				} else if s := p.separation(&motion, m.normal); s > 0 {
					bias = float32(s * context.invH)
				}

				vn := bodyB.velocityAt(p.anchorB).Sub(bodyA.velocityAt(p.anchorA)).Dot(m.normal)
				newImpulse := MaxFloat(p.normalImpulse+float32(-p.normalMass*(vn+bias)), 0)
				impulse := newImpulse - p.normalImpulse

				// This part of the impulse only stops the bodies.
				approach := MinFloat(MaxFloat(float32(-p.normalMass*vn), 0), MaxFloat(impulse, 0))
				if bounces {
					// The bounce returns a part of the compression, so it can
					// never add energy.
					allowance := float32(c.restitution*(compression+approach)) - p.restitutionImpulse
					impulse = MinFloat(impulse, approach+MaxFloat(allowance, 0))
				}

				p.normalImpulse += impulse
				p.restitutionImpulse += impulse - approach
				p.totalNormalImpulse += impulse
				bodyA.pull(p.anchorA, m.normal.Mul(impulse))
				bodyB.push(p.anchorB, m.normal.Mul(impulse))
			}
		}
		c.storeBodies(context.states, &bodyA, &bodyB)
	}
}

// storeOverflow keeps the impulses for the next step and for the application.
func storeOverflow(context *stepContext) {
	w := context.world
	for i := range w.overflowConstraints {
		constraint := &w.overflowConstraints[i]
		c := &w.contacts[constraint.contactId]
		for j := range c.manifolds {
			manifold, m := &c.manifolds[j], &constraint.manifolds[j]
			manifold.TwistImpulse = m.twistImpulse
			manifold.FrictionImpulse = Blend2(m.frictionImpulse.X, m.tangent1, m.frictionImpulse.Y, m.tangent2)
			manifold.RollingImpulse = m.rollingImpulse
			for k := range m.pointCount {
				manifold.Points[k].NormalImpulse = m.points[k].normalImpulse
				manifold.Points[k].TotalNormalImpulse = m.points[k].totalNormalImpulse
			}
		}
		w.checkHit(c, &w.hitContacts)
	}
}
