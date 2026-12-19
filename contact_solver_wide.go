package b3

// This file solves four contacts of one color at a time. The contacts do not
// share a dynamic body. See contact_solver.go for the scalar form of the same
// stages, which the overflow color uses. The two forms order some operations
// differently, so their bits differ.

// contactConstraintW holds one contact in each lane. The last lanes of a color
// can be empty.
type contactConstraintW struct {
	// manifolds is as long as the longest list of the lanes.
	manifolds []manifoldConstraintW

	// contactIds is nullIndex in an empty lane.
	contactIds [laneCount]int

	// These index the awake bodies. They are nullIndex for a static body.
	indexA, indexB [laneCount]int

	invMassA, invMassB floatW
	invIA, invIB       symMat3W
	rollingMass        symMat3W

	friction          floatW
	rollingResistance floatW
	restitution       floatW
}

type manifoldConstraintW struct {
	normal   vec3W
	tangent1 vec3W
	tangent2 vec3W

	centerA, centerB vec3W
	tangentMass      symMat2W
	frictionImpulse  vec2W
	tangentVelocity  vec2W

	twistMass      floatW
	twistImpulse   floatW
	rollingImpulse vec3W

	// rollingMask selects the lanes with rolling resistance.
	rollingMask floatW

	// pointCount is the largest count of the lanes. An extra point has no mass,
	// so it does nothing.
	pointCount int
	points     [MaxManifoldPoints]pointConstraintW
}

type pointConstraintW struct {
	anchorA, anchorB   vec3W
	baseSeparation     floatW
	relativeVelocity   floatW
	normalImpulse      floatW
	totalNormalImpulse floatW
	restitutionImpulse floatW
	normalMass         floatW
	leverArm           floatW
}

type bodyStateW struct {
	v, w vec3W
	dp   vec3W
	dq   quatW
}

func gatherBodies(states []bodyState, indices *[laneCount]int) bodyStateW {
	var lanes [laneCount]*bodyState
	for i, index := range indices {
		lanes[i] = &identityState
		if index != nullIndex {
			lanes[i] = &states[index]
		}
	}
	a, b, c, d := lanes[0], lanes[1], lanes[2], lanes[3]
	return bodyStateW{
		v:  gatherVec3(a.linearVelocity, b.linearVelocity, c.linearVelocity, d.linearVelocity),
		w:  gatherVec3(a.angularVelocity, b.angularVelocity, c.angularVelocity, d.angularVelocity),
		dp: gatherVec3(a.deltaPosition, b.deltaPosition, c.deltaPosition, d.deltaPosition),
		dq: quatW{
			v: gatherVec3(a.deltaRotation.V, b.deltaRotation.V, c.deltaRotation.V, d.deltaRotation.V),
			s: floatW{a.deltaRotation.S, b.deltaRotation.S, c.deltaRotation.S, d.deltaRotation.S},
		},
	}
}

// scatterBodies writes the velocities. It skips a body that is not dynamic,
// because workers can share it.
func scatterBodies(states []bodyState, indices *[laneCount]int, body *bodyStateW) {
	v, w := body.v.lanes(), body.w.lanes()
	for i, index := range indices {
		if index != nullIndex && states[index].flags&dynamicFlag != 0 {
			states[index].linearVelocity = v[i]
			states[index].angularVelocity = w[i]
		}
	}
}

// An empty lane reads these. Nothing writes to them.
var (
	zeroSim      bodySim
	zeroContact  contact
	zeroManifold Manifold
)

// prepareColor loads the contacts of a color.
func prepareColor(color *graphColor, context *stepContext) {
	for i := range color.constraints {
		contactIds := color.contacts[laneCount*i:]
		context.prepareContactsW(&color.constraints[i], contactIds[:min(len(contactIds), laneCount)])
	}
}

func (context *stepContext) prepareContactsW(c *contactConstraintW, contactIds []int) {
	var (
		contacts     [laneCount]*contact
		simsA, simsB [laneCount]*bodySim
		floors       [laneCount]float32
		sampleHits   bool
	)
	for lane := range laneCount {
		contacts[lane], simsA[lane], simsB[lane] = &zeroContact, &zeroSim, &zeroSim
		c.contactIds[lane], c.indexA[lane], c.indexB[lane] = nullIndex, nullIndex, nullIndex
		if lane >= len(contactIds) {
			continue
		}
		contact := &context.world.contacts[contactIds[lane]]
		contact.prepareRecycledContact(context.sims, context.staticSims)

		indexA, indexB := decodeAwakeIndex(contact.encodedBodySimA), decodeAwakeIndex(contact.encodedBodySimB)
		contacts[lane], simsA[lane], simsB[lane] = contact, context.solverSim(indexA), context.solverSim(indexB)
		c.contactIds[lane], c.indexA[lane], c.indexB[lane] = contact.contactId, indexA, indexB
		floors[lane] = separationFloor(simsA[lane], simsB[lane])
		sampleHits = sampleHits || contact.flags&simEnableHitEvent != 0
	}

	c.invMassA = floatW{simsA[0].invMass, simsA[1].invMass, simsA[2].invMass, simsA[3].invMass}
	c.invMassB = floatW{simsB[0].invMass, simsB[1].invMass, simsB[2].invMass, simsB[3].invMass}
	c.invIA = gatherSymMat3(&simsA[0].invInertiaWorld, &simsA[1].invInertiaWorld, &simsA[2].invInertiaWorld, &simsA[3].invInertiaWorld)
	c.invIB = gatherSymMat3(&simsB[0].invInertiaWorld, &simsB[1].invInertiaWorld, &simsB[2].invInertiaWorld, &simsB[3].invInertiaWorld)

	c0, c1, c2, c3 := contacts[0], contacts[1], contacts[2], contacts[3]
	c.friction = floatW{c0.friction, c1.friction, c2.friction, c3.friction}
	c.restitution = floatW{c0.restitution, c1.restitution, c2.restitution, c3.restitution}
	c.rollingResistance = floatW{c0.rollingResistance, c1.rollingResistance, c2.rollingResistance, c3.rollingResistance}
	tangentVelocity := gatherVec3(c0.tangentVelocity, c1.tangentVelocity, c2.tangentVelocity, c3.tangentVelocity)

	invI := c.invIA.add(&c.invIB)
	if !c.rollingResistance.isZero() {
		c.rollingMass = invI.invert()
	}

	for i := range c.manifolds {
		var manifolds [laneCount]*Manifold
		for lane, contact := range contacts {
			manifolds[lane] = &zeroManifold
			if i < len(contact.manifolds) {
				manifolds[lane] = &contact.manifolds[i]
			}
		}
		c.manifolds[i].prepare(c, &manifolds, &invI, tangentVelocity,
			floatW{floors[0], floors[1], floors[2], floors[3]}, splatW(context.warmStartScale))
	}

	sampleRestitution := !c.restitution.where(c.restitution.greater(floatW{})).isZero()
	context.anyHitEvents = context.anyHitEvents || sampleHits
	context.anyRestitution = context.anyRestitution || sampleRestitution
	if sampleHits || sampleRestitution {
		c.sampleVelocities(context.states, &contacts)
	}
}

// sampleVelocities keeps the normal velocities before the step. The contacts
// with hit events get them too.
func (c *contactConstraintW) sampleVelocities(states []bodyState, contacts *[laneCount]*contact) {
	bodyA, bodyB := gatherBodies(states, &c.indexA), gatherBodies(states, &c.indexB)
	for i := range c.manifolds {
		m := &c.manifolds[i]
		for j := range m.pointCount {
			p := &m.points[j]
			vrA := bodyA.v.add(crossW(bodyA.w, p.anchorA))
			vrB := bodyB.v.add(crossW(bodyB.w, p.anchorB))
			p.relativeVelocity = dotW(m.normal, vrB.sub(vrA))

			velocities := p.relativeVelocity.lanes()
			for lane, contact := range contacts {
				if contact.flags&simEnableHitEvent != 0 && i < len(contact.manifolds) {
					contact.manifolds[i].Points[j].NormalVelocity = velocities[lane]
				}
			}
		}
	}
}

func (m *manifoldConstraintW) prepare(
	c *contactConstraintW, manifolds *[laneCount]*Manifold, invI *symMat3W,
	tangentVelocity vec3W, floor, warmStartScale floatW,
) {
	m0, m1, m2, m3 := manifolds[0], manifolds[1], manifolds[2], manifolds[3]
	one := splatW(1)

	normal := gatherVec3(m0.Normal, m1.Normal, m2.Normal, m3.Normal)
	tangent1 := perpW(normal)
	tangent2 := crossW(tangent1, normal)
	m.normal, m.tangent1, m.tangent2 = normal, tangent1, tangent2
	m.tangentVelocity = vec2W{dotW(tangentVelocity, tangent1), dotW(tangentVelocity, tangent2)}

	friction := gatherVec3(m0.FrictionImpulse, m1.FrictionImpulse, m2.FrictionImpulse, m3.FrictionImpulse)
	rolling := gatherVec3(m0.RollingImpulse, m1.RollingImpulse, m2.RollingImpulse, m3.RollingImpulse)
	m.frictionImpulse = vec2W{
		warmStartScale.mul(dotW(friction, tangent1)),
		warmStartScale.mul(dotW(friction, tangent2)),
	}
	m.twistImpulse = warmStartScale.mul(floatW{m0.TwistImpulse, m1.TwistImpulse, m2.TwistImpulse, m3.TwistImpulse})

	m.pointCount = max(m0.PointCount, m1.PointCount, m2.PointCount, m3.PointCount)
	pointCounts := floatW{float32(m0.PointCount), float32(m1.PointCount), float32(m2.PointCount), float32(m3.PointCount)}
	m.rollingMask = c.rollingResistance.greater(floatW{}).and(pointCounts.greater(floatW{}))
	m.rollingImpulse = rolling.mul(warmStartScale).where(m.rollingMask)

	var centerA, centerB vec3W
	var totalWeight floatW
	for i := range m.pointCount {
		p := &m.points[i]
		p0, p1, p2, p3 := &m0.Points[i], &m1.Points[i], &m2.Points[i], &m3.Points[i]
		mask := pointCounts.greater(splatW(float32(i)))

		rA := gatherVec3(p0.AnchorA, p1.AnchorA, p2.AnchorA, p3.AnchorA).where(mask)
		rB := gatherVec3(p0.AnchorB, p1.AnchorB, p2.AnchorB, p3.AnchorB).where(mask)
		separation := floatW{p0.Separation, p1.Separation, p2.Separation, p3.Separation}.where(mask)
		impulse := floatW{p0.NormalImpulse, p1.NormalImpulse, p2.NormalImpulse, p3.NormalImpulse}.where(mask)

		weight := splatW(2).sub(separation.mul(splatW(1 / SpeculativeDistance)))
		weight = weight.max(splatW(minFrictionWeight)).min(one).where(mask)
		centerA = centerA.mulAdd(weight, rA)
		centerB = centerB.mulAdd(weight, rB)
		totalWeight = totalWeight.add(weight)

		p.anchorA, p.anchorB = rA, rB
		lifted := separation.blend(separation.max(floor), separation.greater(splatW(toiRigidSeparationLimit)))
		p.baseSeparation = lifted.sub(dotW(rB.sub(rA), normal))
		p.normalImpulse = warmStartScale.mul(impulse)
		p.totalNormalImpulse, p.relativeVelocity, p.restitutionImpulse = floatW{}, floatW{}, floatW{}

		rnA, rnB := crossW(rA, normal), crossW(rB, normal)
		k := c.invMassA.add(c.invMassB).add(dotW(rnA, c.invIA.mul(rnA))).add(dotW(rnB, c.invIB.mul(rnB)))
		p.normalMass = one.div(k).where(k.greater(floatW{}).and(mask))
	}

	// An empty lane has no weight.
	hasPoints := totalWeight.greater(floatW{})
	invWeight := one.div(totalWeight).where(hasPoints)
	centerA, centerB = centerA.mul(invWeight), centerB.mul(invWeight)
	m.centerA, m.centerB = centerA, centerB
	for i := range m.pointCount {
		arm := m.points[i].anchorA.sub(centerA)
		m.points[i].leverArm = dotW(arm, arm).sqrt().where(pointCounts.greater(splatW(float32(i))))
	}

	rtA1, rtA2 := crossW(centerA, tangent1), crossW(centerA, tangent2)
	rtB1, rtB2 := crossW(centerB, tangent1), crossW(centerB, tangent2)
	iArtA2, iBrtB2 := c.invIA.mul(rtA2), c.invIB.mul(rtB2)
	invMass := c.invMassA.add(c.invMassB)
	kxx := invMass.add(dotW(rtA1, c.invIA.mul(rtA1))).add(dotW(rtB1, c.invIB.mul(rtB1)))
	kyy := invMass.add(dotW(rtA2, iArtA2)).add(dotW(rtB2, iBrtB2))
	kxy := dotW(rtA1, iArtA2).add(dotW(rtB1, iBrtB2))
	det := kxx.mul(kyy).sub(kxy.mul(kxy))
	invDet := one.div(det).where(det.abs().greater(splatW(scalarTiny)).and(hasPoints))
	m.tangentMass = symMat2W{xx: invDet.mul(kyy), xy: invDet.mul(kxy).neg(), yy: invDet.mul(kxx)}

	kTwist := dotW(normal, invI.mul(normal))
	m.twistMass = one.div(kTwist).where(kTwist.greater(floatW{}))
}

// warmStartColor applies the impulses of the last sub-step.
func warmStartColor(color *graphColor, context *stepContext) {
	for i := range color.constraints {
		c := &color.constraints[i]
		anyRolling := !c.rollingResistance.isZero()

		var linearImpulse, angularImpulseA, angularImpulseB vec3W
		for j := range c.manifolds {
			m := &c.manifolds[j]
			var normalImpulse floatW
			var momentA, momentB vec3W
			for k := range m.pointCount {
				p := &m.points[k]
				normalImpulse = normalImpulse.add(p.normalImpulse)
				momentA = momentA.mulAdd(p.normalImpulse, p.anchorA)
				momentB = momentB.mulAdd(p.normalImpulse, p.anchorB)
			}

			friction := m.tangent1.mul(m.frictionImpulse.x).mulAdd(m.frictionImpulse.y, m.tangent2)
			twist := m.normal.mul(m.twistImpulse)
			angularA := crossW(momentA, m.normal).add(crossW(m.centerA, friction)).add(twist)
			angularB := crossW(momentB, m.normal).add(crossW(m.centerB, friction)).add(twist)
			if anyRolling {
				angularA = angularA.add(m.rollingImpulse)
				angularB = angularB.add(m.rollingImpulse)
			}
			linearImpulse = linearImpulse.add(friction.mulAdd(normalImpulse, m.normal))
			angularImpulseA = angularImpulseA.add(angularA)
			angularImpulseB = angularImpulseB.add(angularB)
		}

		bodyA, bodyB := gatherBodies(context.states, &c.indexA), gatherBodies(context.states, &c.indexB)
		bodyA.w = bodyA.w.sub(c.invIA.mul(angularImpulseA))
		bodyA.v = bodyA.v.mulSub(c.invMassA, linearImpulse)
		bodyB.w = bodyB.w.add(c.invIB.mul(angularImpulseB))
		bodyB.v = bodyB.v.mulAdd(c.invMassB, linearImpulse)
		scatterBodies(context.states, &c.indexA, &bodyA)
		scatterBodies(context.states, &c.indexB, &bodyB)
	}
}

// normalMotion holds what the points of one manifold share in a sub-step. The
// normals in the frames of the bodies replace a rotation of each anchor.
type normalMotion struct {
	separation       floatW
	normalA, normalB vec3W
}

func (m *manifoldConstraintW) normalMotion(bodyA, bodyB *bodyStateW) normalMotion {
	return normalMotion{
		separation: dotW(m.normal, bodyB.dp.sub(bodyA.dp)),
		normalA:    invRotateW(bodyA.dq, m.normal),
		normalB:    invRotateW(bodyB.dq, m.normal),
	}
}

func (p *pointConstraintW) separation(motion *normalMotion) floatW {
	rotated := dotW(motion.normalB, p.anchorB).sub(dotW(motion.normalA, p.anchorA))
	return motion.separation.add(rotated).add(p.baseSeparation)
}

// pushColor keeps the shapes apart. See pushOverflow.
func pushColor(color *graphColor, context *stepContext) {
	invH := splatW(context.invH)
	contactSpeed := splatW(-context.world.contactSpeed)
	for i := range color.constraints {
		c := &color.constraints[i]
		bodyA, bodyB := gatherBodies(context.states, &c.indexA), gatherBodies(context.states, &c.indexB)
		biasRate, massScale, impulseScale := context.contactSoftnessW(c)
		invMass := c.invMassA.add(c.invMassB)

		for j := range c.manifolds {
			m := &c.manifolds[j]
			motion := m.normalMotion(&bodyA, &bodyB)
			normalVelocity := dotW(m.normal, bodyB.v.sub(bodyA.v))
			var totalImpulse floatW

			for k := range m.pointCount {
				p := &m.points[k]
				s := p.separation(&motion)
				apart := s.greater(floatW{})
				bias := biasRate.mul(s).max(contactSpeed).blend(s.mul(invH), apart)
				pointMassScale := massScale.blend(splatW(1), apart)
				pointImpulseScale := impulseScale.blend(floatW{}, apart)

				// Only the angular velocity changes between two points. The
				// linear part follows as a speed along the normal.
				uA, uB := crossW(p.anchorA, m.normal), crossW(p.anchorB, m.normal)
				vn := normalVelocity.add(dotW(uB, bodyB.w).sub(dotW(uA, bodyA.w)))
				negImpulse := p.normalMass.mul(pointMassScale.mul(vn).add(bias)).add(pointImpulseScale.mul(p.normalImpulse))
				impulse := negImpulse.neg().max(p.normalImpulse.neg())
				p.normalImpulse = p.normalImpulse.add(impulse)

				normalVelocity = normalVelocity.add(invMass.mul(impulse))
				totalImpulse = totalImpulse.add(impulse)
				bodyA.w = bodyA.w.mulSub(impulse, c.invIA.mul(uA))
				bodyB.w = bodyB.w.mulAdd(impulse, c.invIB.mul(uB))
			}

			impulse := m.normal.mul(totalImpulse)
			bodyA.v = bodyA.v.mulSub(c.invMassA, impulse)
			bodyB.v = bodyB.v.mulAdd(c.invMassB, impulse)
		}
		scatterBodies(context.states, &c.indexA, &bodyA)
		scatterBodies(context.states, &c.indexB, &bodyB)
	}
}

// contactSoftnessW returns the softness of each lane. A contact with a static
// body is stiffer, so that the bodies do not get pushed through the ground.
func (context *stepContext) contactSoftnessW(c *contactConstraintW) (biasRate, massScale, impulseScale floatW) {
	var static [laneCount]float32
	for lane := range static {
		static[lane] = maskLane(c.indexA[lane] == nullIndex || c.indexB[lane] == nullIndex)
	}
	mask := floatW{static[0], static[1], static[2], static[3]}
	soft, stiff := &context.contactSoftness, &context.staticSoftness
	biasRate = splatW(float32(soft.massScale*soft.biasRate)).blend(splatW(float32(stiff.massScale*stiff.biasRate)), mask)
	massScale = splatW(soft.massScale).blend(splatW(stiff.massScale), mask)
	impulseScale = splatW(soft.impulseScale).blend(splatW(stiff.impulseScale), mask)
	return biasRate, massScale, impulseScale
}

// solveColor solves the contacts again without the push, and then the friction.
// See solveOverflow.
func solveColor(color *graphColor, context *stepContext) {
	invH := splatW(context.invH)
	for i := range color.constraints {
		c := &color.constraints[i]
		bodyA, bodyB := gatherBodies(context.states, &c.indexA), gatherBodies(context.states, &c.indexB)
		anyRolling := !c.rollingResistance.isZero()
		invMass := c.invMassA.add(c.invMassB)

		for j := range c.manifolds {
			m := &c.manifolds[j]
			motion := m.normalMotion(&bodyA, &bodyB)
			linearVelocity := bodyB.v.sub(bodyA.v)
			normalVelocity := dotW(m.normal, linearVelocity)

			// appliedImpulse is what this pass adds. totalImpulse and twistLimit
			// limit the friction.
			var appliedImpulse, totalImpulse, twistLimit floatW
			for k := range m.pointCount {
				p := &m.points[k]
				bias := floatW{}.max(p.separation(&motion).mul(invH))

				uA, uB := crossW(p.anchorA, m.normal), crossW(p.anchorB, m.normal)
				vn := normalVelocity.add(dotW(uB, bodyB.w).sub(dotW(uA, bodyA.w)))
				impulse := p.normalMass.mul(vn.add(bias)).neg().max(p.normalImpulse.neg())
				p.normalImpulse = p.normalImpulse.add(impulse)
				p.totalNormalImpulse = p.totalNormalImpulse.add(p.normalImpulse)
				totalImpulse = totalImpulse.add(p.normalImpulse)
				twistLimit = twistLimit.add(p.leverArm.mul(p.normalImpulse))

				normalVelocity = normalVelocity.add(invMass.mul(impulse))
				appliedImpulse = appliedImpulse.add(impulse)
				bodyA.w = bodyA.w.mulSub(impulse, c.invIA.mul(uA))
				bodyB.w = bodyB.w.mulAdd(impulse, c.invIB.mul(uB))
			}

			// The friction goes last, which keeps a stack more stable.
			if anyRolling {
				m.solveRolling(c, totalImpulse, &bodyA, &bodyB)
			}
			m.solveTwist(c, twistLimit, &bodyA, &bodyB)
			impulse := m.solveFriction(c, totalImpulse, linearVelocity, &bodyA, &bodyB)

			impulse = impulse.mulAdd(appliedImpulse, m.normal)
			bodyA.v = bodyA.v.mulSub(c.invMassA, impulse)
			bodyB.v = bodyB.v.mulAdd(c.invMassB, impulse)
		}
		scatterBodies(context.states, &c.indexA, &bodyA)
		scatterBodies(context.states, &c.indexB, &bodyB)
	}
}

func (m *manifoldConstraintW) solveRolling(c *contactConstraintW, totalImpulse floatW, bodyA, bodyB *bodyStateW) {
	epsilon := splatW(scalarEpsilon)
	oldImpulse := m.rollingImpulse
	newImpulse := oldImpulse.add(c.rollingMass.mul(bodyA.w.sub(bodyB.w)))

	maxImpulse := c.rollingResistance.mul(totalImpulse)
	lengthSq := dotW(newImpulse, newImpulse)
	tooLong := lengthSq.greater(epsilon.add(maxImpulse.mul(maxImpulse)))
	scale := splatW(1).blend(maxImpulse.div(lengthSq.sqrt().add(epsilon)), tooLong)

	// The mask keeps a negative zero out of the lanes without resistance.
	m.rollingImpulse = newImpulse.mul(scale).where(m.rollingMask)
	impulse := m.rollingImpulse.sub(oldImpulse)
	bodyA.w = bodyA.w.sub(c.invIA.mul(impulse))
	bodyB.w = bodyB.w.add(c.invIB.mul(impulse))
}

func (m *manifoldConstraintW) solveTwist(c *contactConstraintW, twistLimit floatW, bodyA, bodyB *bodyStateW) {
	speed := dotW(m.normal, bodyB.w.sub(bodyA.w))
	maxImpulse := c.friction.mul(twistLimit)
	oldImpulse := m.twistImpulse
	impulse := m.twistMass.mul(speed).neg().min(maxImpulse.sub(oldImpulse))
	impulse = maxImpulse.neg().sub(oldImpulse).max(impulse)
	m.twistImpulse = oldImpulse.add(impulse)
	bodyA.w = bodyA.w.mulSub(impulse, c.invIA.mul(m.normal))
	bodyB.w = bodyB.w.mulAdd(impulse, c.invIB.mul(m.normal))
}

// solveFriction returns the linear impulse. The caller applies it together with
// the normal impulse.
func (m *manifoldConstraintW) solveFriction(
	c *contactConstraintW, totalImpulse floatW, linearVelocity vec3W, bodyA, bodyB *bodyStateW,
) vec3W {
	angularVelocity := crossW(bodyB.w, m.centerB).sub(crossW(bodyA.w, m.centerA))
	slip := m.tangentMass.mul(vec2W{
		x: dotW(m.tangent1, linearVelocity).sub(m.tangentVelocity.x).add(dotW(angularVelocity, m.tangent1)),
		y: dotW(m.tangent2, linearVelocity).sub(m.tangentVelocity.y).add(dotW(angularVelocity, m.tangent2)),
	})
	newImpulse := vec2W{m.frictionImpulse.x.sub(slip.x), m.frictionImpulse.y.sub(slip.y)}

	// The epsilon prevents a division by zero.
	maxImpulse := c.friction.mul(totalImpulse)
	lengthSq := newImpulse.x.mul(newImpulse.x).add(newImpulse.y.mul(newImpulse.y))
	tooLong := lengthSq.greater(maxImpulse.mul(maxImpulse))
	scale := splatW(1).blend(maxImpulse.div(lengthSq.sqrt().add(splatW(scalarEpsilon))), tooLong)
	newImpulse = vec2W{scale.mul(newImpulse.x), scale.mul(newImpulse.y)}

	deltaX, deltaY := newImpulse.x.sub(m.frictionImpulse.x), newImpulse.y.sub(m.frictionImpulse.y)
	m.frictionImpulse = newImpulse
	impulse := m.tangent1.mul(deltaX).add(m.tangent2.mul(deltaY))
	bodyA.w = bodyA.w.sub(c.invIA.mul(crossW(m.centerA, impulse)))
	bodyB.w = bodyB.w.add(c.invIB.mul(crossW(m.centerB, impulse)))
	return impulse
}

// restituteColor makes the fast contacts bounce. See restituteOverflow.
func restituteColor(color *graphColor, context *stepContext) {
	w := context.world
	invH := splatW(context.invH)
	threshold := splatW(-w.restitutionThreshold)
	for i := range color.constraints {
		c := &color.constraints[i]
		if !w.enableRestitutionPropagation && c.restitution.isZero() {
			continue
		}
		bodyA, bodyB := gatherBodies(context.states, &c.indexA), gatherBodies(context.states, &c.indexB)
		canBounce := c.restitution.greater(floatW{})

		for j := range c.manifolds {
			m := &c.manifolds[j]
			motion := m.normalMotion(&bodyA, &bodyB)
			for k := range m.pointCount {
				p := &m.points[k]
				normalMass := p.normalMass
				if !w.enableRestitutionPropagation {
					normalMass = normalMass.where(canBounce)
				}

				compression := p.totalNormalImpulse.sub(p.restitutionImpulse)
				bounces := canBounce.and(p.relativeVelocity.less(threshold)).and(compression.greater(floatW{}))
				bias := floatW{}.max(p.separation(&motion).mul(invH))
				bias = bias.blend(c.restitution.mul(p.relativeVelocity), bounces)

				vrA := bodyA.v.add(crossW(bodyA.w, p.anchorA))
				vrB := bodyB.v.add(crossW(bodyB.w, p.anchorB))
				vn := dotW(vrB.sub(vrA), m.normal)
				newImpulse := p.normalImpulse.sub(normalMass.mul(vn.add(bias))).max(floatW{})
				impulse := newImpulse.sub(p.normalImpulse)

				approach := normalMass.mul(vn).neg().max(floatW{}).min(impulse.max(floatW{}))
				allowance := c.restitution.mul(compression.add(approach)).sub(p.restitutionImpulse)
				impulse = impulse.blend(impulse.min(approach.add(allowance.max(floatW{}))), bounces)

				p.normalImpulse = p.normalImpulse.add(impulse)
				p.restitutionImpulse = p.restitutionImpulse.add(impulse.sub(approach))
				p.totalNormalImpulse = p.totalNormalImpulse.add(impulse)

				push := m.normal.mul(impulse)
				bodyA.w = bodyA.w.sub(c.invIA.mul(crossW(p.anchorA, push)))
				bodyA.v = bodyA.v.mulSub(c.invMassA, push)
				bodyB.w = bodyB.w.add(c.invIB.mul(crossW(p.anchorB, push)))
				bodyB.v = bodyB.v.mulAdd(c.invMassB, push)
			}
		}
		scatterBodies(context.states, &c.indexA, &bodyA)
		scatterBodies(context.states, &c.indexB, &bodyB)
	}
}

// storeColor keeps the impulses for the next step and for the application.
func storeColor(color *graphColor, context *stepContext) {
	w := context.world
	for i := range color.constraints {
		constraint := &color.constraints[i]
		for j := range constraint.manifolds {
			m := &constraint.manifolds[j]
			friction := m.tangent1.mul(m.frictionImpulse.x).add(m.tangent2.mul(m.frictionImpulse.y)).lanes()
			twist, rolling := m.twistImpulse.lanes(), m.rollingImpulse.lanes()
			var impulses, totals [MaxManifoldPoints][laneCount]float32
			for k := range m.pointCount {
				impulses[k], totals[k] = m.points[k].normalImpulse.lanes(), m.points[k].totalNormalImpulse.lanes()
			}

			for lane, contactId := range constraint.contactIds {
				if contactId == nullIndex || j >= len(w.contacts[contactId].manifolds) {
					continue
				}
				manifold := &w.contacts[contactId].manifolds[j]
				manifold.FrictionImpulse = friction[lane]
				manifold.TwistImpulse = twist[lane]
				manifold.RollingImpulse = rolling[lane]
				for k := range manifold.PointCount {
					manifold.Points[k].NormalImpulse = impulses[k][lane]
					manifold.Points[k].TotalNormalImpulse = totals[k][lane]
				}
			}
		}
		for _, contactId := range constraint.contactIds {
			if contactId != nullIndex {
				w.checkHit(&w.contacts[contactId])
			}
		}
	}
}
