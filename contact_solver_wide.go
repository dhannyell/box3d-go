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

func gatherBodies(states []bodyState, indices *[laneCount]int, out *bodyStateW) {
	var lanes [laneCount]*bodyState
	for i, index := range indices {
		lanes[i] = &identityState
		if index != nullIndex {
			lanes[i] = &states[index]
		}
	}
	a, b, c, d := lanes[0], lanes[1], lanes[2], lanes[3]
	out.v.gather(&a.linearVelocity, &b.linearVelocity, &c.linearVelocity, &d.linearVelocity)
	out.w.gather(&a.angularVelocity, &b.angularVelocity, &c.angularVelocity, &d.angularVelocity)
	out.dp.gather(&a.deltaPosition, &b.deltaPosition, &c.deltaPosition, &d.deltaPosition)
	out.dq.v.gather(&a.deltaRotation.V, &b.deltaRotation.V, &c.deltaRotation.V, &d.deltaRotation.V)
	out.dq.s = makeW(a.deltaRotation.S, b.deltaRotation.S, c.deltaRotation.S, d.deltaRotation.S)
}

// gatherVelocities loads only the velocities, for the stages that do not need
// the motion of the sub-step.
func gatherVelocities(states []bodyState, indices *[laneCount]int, out *bodyStateW) {
	var lanes [laneCount]*bodyState
	for i, index := range indices {
		lanes[i] = &identityState
		if index != nullIndex {
			lanes[i] = &states[index]
		}
	}
	a, b, c, d := lanes[0], lanes[1], lanes[2], lanes[3]
	out.v.gather(&a.linearVelocity, &b.linearVelocity, &c.linearVelocity, &d.linearVelocity)
	out.w.gather(&a.angularVelocity, &b.angularVelocity, &c.angularVelocity, &d.angularVelocity)
}

// scatterBodies writes the velocities. It skips a body that is not dynamic,
// because workers can share it.
func scatterBodies(states []bodyState, indices *[laneCount]int, body *bodyStateW) {
	var skipped bodyState
	var lanes [laneCount]*bodyState
	for i, index := range indices {
		lanes[i] = &skipped
		if index != nullIndex && states[index].flags&dynamicFlag != 0 {
			lanes[i] = &states[index]
		}
	}
	a, b, c, d := lanes[0], lanes[1], lanes[2], lanes[3]
	body.v.scatter(&a.linearVelocity, &b.linearVelocity, &c.linearVelocity, &d.linearVelocity)
	body.w.scatter(&a.angularVelocity, &b.angularVelocity, &c.angularVelocity, &d.angularVelocity)
}

// An empty lane reads these. Nothing writes to them.
var (
	zeroSim      bodySim
	zeroContact  contact
	zeroManifold Manifold
)

// prepareGroups loads the contact groups [startIndex, endIndex) of a color.
func prepareGroups(color *graphColor, startIndex, endIndex int, context *stepContext, worker *workerContext) {
	for i := startIndex; i < endIndex; i++ {
		context.prepareContactsW(&color.constraints[i], color.group(i), worker)
	}
}

func (context *stepContext) prepareContactsW(c *contactConstraintW, contactIds []int, worker *workerContext) {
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

	c.invMassA = makeW(simsA[0].invMass, simsA[1].invMass, simsA[2].invMass, simsA[3].invMass)
	c.invMassB = makeW(simsB[0].invMass, simsB[1].invMass, simsB[2].invMass, simsB[3].invMass)
	c.invIA = gatherSymMat3(&simsA[0].invInertiaWorld, &simsA[1].invInertiaWorld, &simsA[2].invInertiaWorld, &simsA[3].invInertiaWorld)
	c.invIB = gatherSymMat3(&simsB[0].invInertiaWorld, &simsB[1].invInertiaWorld, &simsB[2].invInertiaWorld, &simsB[3].invInertiaWorld)

	c0, c1, c2, c3 := contacts[0], contacts[1], contacts[2], contacts[3]
	c.friction = makeW(c0.friction, c1.friction, c2.friction, c3.friction)
	c.restitution = makeW(c0.restitution, c1.restitution, c2.restitution, c3.restitution)
	c.rollingResistance = makeW(c0.rollingResistance, c1.rollingResistance, c2.rollingResistance, c3.rollingResistance)
	var tangentVelocity vec3W
	tangentVelocity.gather(&c0.tangentVelocity, &c1.tangentVelocity, &c2.tangentVelocity, &c3.tangentVelocity)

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
		c.manifolds[i].prepare(c, &manifolds, &invI, &tangentVelocity,
			makeW(floors[0], floors[1], floors[2], floors[3]), splatW(context.warmStartScale))
	}

	sampleRestitution := !c.restitution.where(c.restitution.greater(floatW{})).isZero()
	worker.anyHitEvents = worker.anyHitEvents || sampleHits
	worker.anyRestitution = worker.anyRestitution || sampleRestitution
	if sampleHits || sampleRestitution {
		c.sampleVelocities(context.states, &contacts)
	}
}

// sampleVelocities keeps the normal velocities before the step. The contacts
// with hit events get them too.
func (c *contactConstraintW) sampleVelocities(states []bodyState, contacts *[laneCount]*contact) {
	var bodyA, bodyB bodyStateW
	var vrA, vrB vec3W
	gatherVelocities(states, &c.indexA, &bodyA)
	gatherVelocities(states, &c.indexB, &bodyB)
	for i := range c.manifolds {
		m := &c.manifolds[i]
		for j := range m.pointCount {
			p := &m.points[j]
			vrA = bodyA.v
			vrA.addCross(&bodyA.w, &p.anchorA)
			vrB = bodyB.v
			vrB.addCross(&bodyB.w, &p.anchorB)
			vrB.subFrom(&vrA)
			p.relativeVelocity = dotP(&m.normal, &vrB)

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
	tangentVelocity *vec3W, floor, warmStartScale floatW,
) {
	m0, m1, m2, m3 := manifolds[0], manifolds[1], manifolds[2], manifolds[3]
	one := splatW(1)

	m.normal.gather(&m0.Normal, &m1.Normal, &m2.Normal, &m3.Normal)
	m.tangent1 = perpW(m.normal)
	m.tangent2.setCross(&m.tangent1, &m.normal)
	m.tangentVelocity = vec2W{dotP(tangentVelocity, &m.tangent1), dotP(tangentVelocity, &m.tangent2)}

	var friction vec3W
	friction.gather(&m0.FrictionImpulse, &m1.FrictionImpulse, &m2.FrictionImpulse, &m3.FrictionImpulse)
	var rolling vec3W
	rolling.gather(&m0.RollingImpulse, &m1.RollingImpulse, &m2.RollingImpulse, &m3.RollingImpulse)
	m.frictionImpulse = vec2W{
		warmStartScale.mul(dotP(&friction, &m.tangent1)),
		warmStartScale.mul(dotP(&friction, &m.tangent2)),
	}
	m.twistImpulse = warmStartScale.mul(makeW(m0.TwistImpulse, m1.TwistImpulse, m2.TwistImpulse, m3.TwistImpulse))

	m.pointCount = max(m0.PointCount, m1.PointCount, m2.PointCount, m3.PointCount)
	pointCounts := makeW(float32(m0.PointCount), float32(m1.PointCount), float32(m2.PointCount), float32(m3.PointCount))
	m.rollingMask = c.rollingResistance.greater(floatW{}).and(pointCounts.greater(floatW{}))
	m.rollingImpulse.setScaled(&rolling, warmStartScale)
	m.rollingImpulse.keep(m.rollingMask)

	var centerA, centerB, arm, rnA, rnB, mass vec3W
	var totalWeight floatW
	for i := range m.pointCount {
		p := &m.points[i]
		p0, p1, p2, p3 := &m0.Points[i], &m1.Points[i], &m2.Points[i], &m3.Points[i]
		mask := pointCounts.greater(splatW(float32(i)))

		p.anchorA.gather(&p0.AnchorA, &p1.AnchorA, &p2.AnchorA, &p3.AnchorA)
		p.anchorA.keep(mask)
		p.anchorB.gather(&p0.AnchorB, &p1.AnchorB, &p2.AnchorB, &p3.AnchorB)
		p.anchorB.keep(mask)
		separation := makeW(p0.Separation, p1.Separation, p2.Separation, p3.Separation).where(mask)
		impulse := makeW(p0.NormalImpulse, p1.NormalImpulse, p2.NormalImpulse, p3.NormalImpulse).where(mask)

		weight := splatW(2).sub(separation.mul(splatW(1 / SpeculativeDistance)))
		weight = weight.max(splatW(minFrictionWeight)).min(one).where(mask)
		centerA.addScaled(&p.anchorA, weight)
		centerB.addScaled(&p.anchorB, weight)
		totalWeight = totalWeight.add(weight)

		arm = p.anchorB
		arm.subFrom(&p.anchorA)
		lifted := separation.blend(separation.max(floor), separation.greater(splatW(toiRigidSeparationLimit)))
		p.baseSeparation = lifted.sub(dotP(&arm, &m.normal))
		p.normalImpulse = warmStartScale.mul(impulse)
		p.totalNormalImpulse, p.relativeVelocity, p.restitutionImpulse = floatW{}, floatW{}, floatW{}

		rnA.setCross(&p.anchorA, &m.normal)
		rnB.setCross(&p.anchorB, &m.normal)
		mass.setMul(&c.invIA, &rnA)
		k := c.invMassA.add(c.invMassB).add(dotP(&rnA, &mass))
		mass.setMul(&c.invIB, &rnB)
		k = k.add(dotP(&rnB, &mass))
		p.normalMass = one.div(k).where(k.greater(floatW{}).and(mask))
	}

	// An empty lane has no weight.
	hasPoints := totalWeight.greater(floatW{})
	invWeight := one.div(totalWeight).where(hasPoints)
	m.centerA.setScaled(&centerA, invWeight)
	m.centerB.setScaled(&centerB, invWeight)
	for i := range m.pointCount {
		arm = m.points[i].anchorA
		arm.subFrom(&m.centerA)
		m.points[i].leverArm = dotP(&arm, &arm).sqrt().where(pointCounts.greater(splatW(float32(i))))
	}

	var rtA1, rtA2, rtB1, rtB2, iArtA2, iBrtB2 vec3W
	rtA1.setCross(&m.centerA, &m.tangent1)
	rtA2.setCross(&m.centerA, &m.tangent2)
	rtB1.setCross(&m.centerB, &m.tangent1)
	rtB2.setCross(&m.centerB, &m.tangent2)
	iArtA2.setMul(&c.invIA, &rtA2)
	iBrtB2.setMul(&c.invIB, &rtB2)
	invMass := c.invMassA.add(c.invMassB)
	mass.setMul(&c.invIA, &rtA1)
	kxx := invMass.add(dotP(&rtA1, &mass))
	mass.setMul(&c.invIB, &rtB1)
	kxx = kxx.add(dotP(&rtB1, &mass))
	kyy := invMass.add(dotP(&rtA2, &iArtA2)).add(dotP(&rtB2, &iBrtB2))
	kxy := dotP(&rtA1, &iArtA2).add(dotP(&rtB1, &iBrtB2))
	det := kxx.mul(kyy).sub(kxy.mul(kxy))
	invDet := one.div(det).where(det.abs().greater(splatW(scalarTiny)).and(hasPoints))
	m.tangentMass = symMat2W{xx: invDet.mul(kyy), xy: invDet.mul(kxy).neg(), yy: invDet.mul(kxx)}

	mass.setMul(invI, &m.normal)
	kTwist := dotP(&m.normal, &mass)
	m.twistMass = one.div(kTwist).where(kTwist.greater(floatW{}))
}

// normalMoments returns the sum of the normal impulses, and sets the sums of the
// anchors scaled by them. One loop for each axis keeps the sums in registers.
func (m *manifoldConstraintW) normalMoments(momentA, momentB *vec3W) floatW {
	points := m.points[:m.pointCount]
	var total, a, b floatW
	for i := range points {
		total = total.add(points[i].normalImpulse)
	}
	for i := range points {
		p := &points[i]
		a, b = a.add(p.normalImpulse.mul(p.anchorA.x)), b.add(p.normalImpulse.mul(p.anchorB.x))
	}
	momentA.x, momentB.x = a, b
	a, b = floatW{}, floatW{}
	for i := range points {
		p := &points[i]
		a, b = a.add(p.normalImpulse.mul(p.anchorA.y)), b.add(p.normalImpulse.mul(p.anchorB.y))
	}
	momentA.y, momentB.y = a, b
	a, b = floatW{}, floatW{}
	for i := range points {
		p := &points[i]
		a, b = a.add(p.normalImpulse.mul(p.anchorA.z)), b.add(p.normalImpulse.mul(p.anchorB.z))
	}
	momentA.z, momentB.z = a, b
	return total
}

// warmStartContactsW applies the impulses of the last sub-step.
func warmStartContactsW(constraints []contactConstraintW, context *stepContext) {
	var bodyA, bodyB bodyStateW
	for i := range constraints {
		c := &constraints[i]
		anyRolling := !c.rollingResistance.isZero()

		var linearImpulse, angularImpulseA, angularImpulseB vec3W
		for j := range c.manifolds {
			m := &c.manifolds[j]
			var momentA, momentB vec3W
			normalImpulse := m.normalMoments(&momentA, &momentB)

			var friction, twist, angularA, angularB vec3W
			friction.setScaled(&m.tangent1, m.frictionImpulse.x)
			friction.addScaled(&m.tangent2, m.frictionImpulse.y)
			twist.setScaled(&m.normal, m.twistImpulse)
			angularA.setCrossSum(&momentA, &m.normal, &m.centerA, &friction, &twist)
			angularB.setCrossSum(&momentB, &m.normal, &m.centerB, &friction, &twist)
			if anyRolling {
				angularA.addTo(&m.rollingImpulse)
				angularB.addTo(&m.rollingImpulse)
			}
			friction.addScaled(&m.normal, normalImpulse)
			linearImpulse.addTo(&friction)
			angularImpulseA.addTo(&angularA)
			angularImpulseB.addTo(&angularB)
		}

		gatherVelocities(context.states, &c.indexA, &bodyA)
		gatherVelocities(context.states, &c.indexB, &bodyB)
		bodyA.w.subMul(&c.invIA, &angularImpulseA)
		bodyA.v.subScaled(&linearImpulse, c.invMassA)
		bodyB.w.addMul(&c.invIB, &angularImpulseB)
		bodyB.v.addScaled(&linearImpulse, c.invMassB)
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

func (m *manifoldConstraintW) normalMotion(out *normalMotion, bodyA, bodyB *bodyStateW) {
	delta := bodyB.dp
	delta.subFrom(&bodyA.dp)
	out.separation = dotP(&m.normal, &delta)
	out.normalA.setInvRotate(&bodyA.dq, &m.normal)
	out.normalB.setInvRotate(&bodyB.dq, &m.normal)
}

func (p *pointConstraintW) separation(motion *normalMotion) floatW {
	rotated := dotP(&motion.normalB, &p.anchorB).sub(dotP(&motion.normalA, &p.anchorA))
	return motion.separation.add(rotated).add(p.baseSeparation)
}

// pushContactsW keeps the shapes apart. See pushOverflow.
func pushContactsW(constraints []contactConstraintW, context *stepContext) {
	invH := splatW(context.invH)
	contactSpeed := splatW(-context.world.contactSpeed)
	var bodyA, bodyB bodyStateW
	var motion normalMotion
	var relative, uA, uB, mass, push vec3W
	for i := range constraints {
		c := &constraints[i]
		gatherBodies(context.states, &c.indexA, &bodyA)
		gatherBodies(context.states, &c.indexB, &bodyB)
		biasRate, massScale, impulseScale := context.contactSoftnessW(c)
		invMass := c.invMassA.add(c.invMassB)

		for j := range c.manifolds {
			m := &c.manifolds[j]
			m.normalMotion(&motion, &bodyA, &bodyB)
			relative = bodyB.v
			relative.subFrom(&bodyA.v)
			normalVelocity := dotP(&m.normal, &relative)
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
				uA.setCross(&p.anchorA, &m.normal)
				uB.setCross(&p.anchorB, &m.normal)
				vn := normalVelocity.add(dotP(&uB, &bodyB.w).sub(dotP(&uA, &bodyA.w)))
				negImpulse := p.normalMass.mul(pointMassScale.mul(vn).add(bias)).add(pointImpulseScale.mul(p.normalImpulse))
				impulse := negImpulse.neg().max(p.normalImpulse.neg())
				p.normalImpulse = p.normalImpulse.add(impulse)

				normalVelocity = normalVelocity.add(invMass.mul(impulse))
				totalImpulse = totalImpulse.add(impulse)
				mass.setMul(&c.invIA, &uA)
				bodyA.w.subScaled(&mass, impulse)
				mass.setMul(&c.invIB, &uB)
				bodyB.w.addScaled(&mass, impulse)
			}

			push.setScaled(&m.normal, totalImpulse)
			bodyA.v.subScaled(&push, c.invMassA)
			bodyB.v.addScaled(&push, c.invMassB)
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
	mask := makeW(static[0], static[1], static[2], static[3])
	soft, stiff := &context.contactSoftness, &context.staticSoftness
	biasRate = splatW(float32(soft.massScale*soft.biasRate)).blend(splatW(float32(stiff.massScale*stiff.biasRate)), mask)
	massScale = splatW(soft.massScale).blend(splatW(stiff.massScale), mask)
	impulseScale = splatW(soft.impulseScale).blend(splatW(stiff.impulseScale), mask)
	return biasRate, massScale, impulseScale
}

// solveContactsW solves the contacts again without the push, and then the friction.
// See solveOverflow.
func solveContactsW(constraints []contactConstraintW, context *stepContext) {
	invH := splatW(context.invH)
	var bodyA, bodyB bodyStateW
	var motion normalMotion
	var linearVelocity, uA, uB, mass, impulse vec3W
	for i := range constraints {
		c := &constraints[i]
		gatherBodies(context.states, &c.indexA, &bodyA)
		gatherBodies(context.states, &c.indexB, &bodyB)
		anyRolling := !c.rollingResistance.isZero()
		invMass := c.invMassA.add(c.invMassB)

		for j := range c.manifolds {
			m := &c.manifolds[j]
			m.normalMotion(&motion, &bodyA, &bodyB)
			linearVelocity = bodyB.v
			linearVelocity.subFrom(&bodyA.v)
			normalVelocity := dotP(&m.normal, &linearVelocity)

			// appliedImpulse is what this pass adds. totalImpulse and twistLimit
			// limit the friction.
			var appliedImpulse, totalImpulse, twistLimit floatW
			for k := range m.pointCount {
				p := &m.points[k]
				bias := floatW{}.max(p.separation(&motion).mul(invH))

				uA.setCross(&p.anchorA, &m.normal)
				uB.setCross(&p.anchorB, &m.normal)
				vn := normalVelocity.add(dotP(&uB, &bodyB.w).sub(dotP(&uA, &bodyA.w)))
				pointImpulse := p.normalMass.mul(vn.add(bias)).neg().max(p.normalImpulse.neg())
				p.normalImpulse = p.normalImpulse.add(pointImpulse)
				p.totalNormalImpulse = p.totalNormalImpulse.add(p.normalImpulse)
				totalImpulse = totalImpulse.add(p.normalImpulse)
				twistLimit = twistLimit.add(p.leverArm.mul(p.normalImpulse))

				normalVelocity = normalVelocity.add(invMass.mul(pointImpulse))
				appliedImpulse = appliedImpulse.add(pointImpulse)
				mass.setMul(&c.invIA, &uA)
				bodyA.w.subScaled(&mass, pointImpulse)
				mass.setMul(&c.invIB, &uB)
				bodyB.w.addScaled(&mass, pointImpulse)
			}

			// The friction goes last, which keeps a stack more stable.
			if anyRolling {
				m.solveRolling(c, totalImpulse, &bodyA, &bodyB)
			}
			m.solveTwist(c, twistLimit, &bodyA, &bodyB)
			m.solveFriction(&impulse, c, totalImpulse, &linearVelocity, &bodyA, &bodyB)

			impulse.addScaled(&m.normal, appliedImpulse)
			bodyA.v.subScaled(&impulse, c.invMassA)
			bodyB.v.addScaled(&impulse, c.invMassB)
		}
		scatterBodies(context.states, &c.indexA, &bodyA)
		scatterBodies(context.states, &c.indexB, &bodyB)
	}
}

func (m *manifoldConstraintW) solveRolling(c *contactConstraintW, totalImpulse floatW, bodyA, bodyB *bodyStateW) {
	epsilon := splatW(scalarEpsilon)
	oldImpulse := m.rollingImpulse
	spin := bodyA.w
	spin.subFrom(&bodyB.w)
	newImpulse := oldImpulse
	newImpulse.addMul(&c.rollingMass, &spin)

	maxImpulse := c.rollingResistance.mul(totalImpulse)
	lengthSq := dotP(&newImpulse, &newImpulse)
	tooLong := lengthSq.greater(epsilon.add(maxImpulse.mul(maxImpulse)))
	scale := splatW(1).blend(maxImpulse.div(lengthSq.sqrt().add(epsilon)), tooLong)

	// The mask keeps a negative zero out of the lanes without resistance.
	m.rollingImpulse.setScaled(&newImpulse, scale)
	m.rollingImpulse.keep(m.rollingMask)
	impulse := m.rollingImpulse
	impulse.subFrom(&oldImpulse)
	bodyA.w.subMul(&c.invIA, &impulse)
	bodyB.w.addMul(&c.invIB, &impulse)
}

func (m *manifoldConstraintW) solveTwist(c *contactConstraintW, twistLimit floatW, bodyA, bodyB *bodyStateW) {
	spin := bodyB.w
	spin.subFrom(&bodyA.w)
	speed := dotP(&m.normal, &spin)
	maxImpulse := c.friction.mul(twistLimit)
	oldImpulse := m.twistImpulse
	impulse := m.twistMass.mul(speed).neg().min(maxImpulse.sub(oldImpulse))
	impulse = maxImpulse.neg().sub(oldImpulse).max(impulse)
	m.twistImpulse = oldImpulse.add(impulse)
	var mass vec3W
	mass.setMul(&c.invIA, &m.normal)
	bodyA.w.subScaled(&mass, impulse)
	mass.setMul(&c.invIB, &m.normal)
	bodyB.w.addScaled(&mass, impulse)
}

// solveFriction sets the linear impulse. The caller applies it together with
// the normal impulse.
func (m *manifoldConstraintW) solveFriction(
	impulse *vec3W, c *contactConstraintW, totalImpulse floatW, linearVelocity *vec3W, bodyA, bodyB *bodyStateW,
) {
	var angularVelocity, arm vec3W
	angularVelocity.setCross(&bodyB.w, &m.centerB)
	arm.setCross(&bodyA.w, &m.centerA)
	angularVelocity.subFrom(&arm)
	slip := m.tangentMass.mul(vec2W{
		x: dotP(&m.tangent1, linearVelocity).sub(m.tangentVelocity.x).add(dotP(&angularVelocity, &m.tangent1)),
		y: dotP(&m.tangent2, linearVelocity).sub(m.tangentVelocity.y).add(dotP(&angularVelocity, &m.tangent2)),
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
	impulse.setScaled(&m.tangent1, deltaX)
	impulse.addScaled(&m.tangent2, deltaY)
	arm.setCross(&m.centerA, impulse)
	bodyA.w.subMul(&c.invIA, &arm)
	arm.setCross(&m.centerB, impulse)
	bodyB.w.addMul(&c.invIB, &arm)
}

// restituteContactsW makes the fast contacts bounce. See restituteOverflow.
func restituteContactsW(constraints []contactConstraintW, context *stepContext) {
	w := context.world
	invH := splatW(context.invH)
	threshold := splatW(-w.restitutionThreshold)
	var bodyA, bodyB bodyStateW
	var motion normalMotion
	var vrA, vrB, push, arm vec3W
	for i := range constraints {
		c := &constraints[i]
		if !w.enableRestitutionPropagation && c.restitution.isZero() {
			continue
		}
		gatherBodies(context.states, &c.indexA, &bodyA)
		gatherBodies(context.states, &c.indexB, &bodyB)
		canBounce := c.restitution.greater(floatW{})

		for j := range c.manifolds {
			m := &c.manifolds[j]
			m.normalMotion(&motion, &bodyA, &bodyB)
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

				vrA = bodyA.v
				vrA.addCross(&bodyA.w, &p.anchorA)
				vrB = bodyB.v
				vrB.addCross(&bodyB.w, &p.anchorB)
				vrB.subFrom(&vrA)
				vn := dotP(&vrB, &m.normal)
				newImpulse := p.normalImpulse.sub(normalMass.mul(vn.add(bias))).max(floatW{})
				impulse := newImpulse.sub(p.normalImpulse)

				approach := normalMass.mul(vn).neg().max(floatW{}).min(impulse.max(floatW{}))
				allowance := c.restitution.mul(compression.add(approach)).sub(p.restitutionImpulse)
				impulse = impulse.blend(impulse.min(approach.add(allowance.max(floatW{}))), bounces)

				p.normalImpulse = p.normalImpulse.add(impulse)
				p.restitutionImpulse = p.restitutionImpulse.add(impulse.sub(approach))
				p.totalNormalImpulse = p.totalNormalImpulse.add(impulse)

				push.setScaled(&m.normal, impulse)
				arm.setCross(&p.anchorA, &push)
				bodyA.w.subMul(&c.invIA, &arm)
				bodyA.v.subScaled(&push, c.invMassA)
				arm.setCross(&p.anchorB, &push)
				bodyB.w.addMul(&c.invIB, &arm)
				bodyB.v.addScaled(&push, c.invMassB)
			}
		}
		scatterBodies(context.states, &c.indexA, &bodyA)
		scatterBodies(context.states, &c.indexB, &bodyB)
	}
}

// storeContactsW keeps the impulses for the next step and for the
// application. It adds the contacts that hit to hits.
func storeContactsW(constraints []contactConstraintW, context *stepContext, hits *bitSet) {
	w := context.world
	for i := range constraints {
		constraint := &constraints[i]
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
				w.checkHit(&w.contacts[contactId], hits)
			}
		}
	}
}
