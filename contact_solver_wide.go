package b3

// This file solves laneCount contacts of one color at a time. The contacts do
// not share a dynamic body. See contact_solver.go for the scalar form of the same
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

	surfaceW

	// static selects the lanes with a static body.
	static maskW
}

// surfaceW holds what the materials of each contact give.
type surfaceW struct {
	friction          floatW
	rollingResistance floatW
	restitution       floatW
	tangentVelocity   vec3W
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
	rollingMask maskW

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

// manifoldW and manifoldPointW hold what the prepare loads.
type manifoldW struct {
	normal, friction, rolling vec3W
	twist, pointCounts        floatW
}

type manifoldPointW struct {
	anchorA, anchorB          vec3W
	separation, normalImpulse floatW
}

type bodyStateW struct {
	v, w vec3W
	dp   vec3W
	dq   quatW
}

func gatherBodies(states []bodyState, indices *[laneCount]int, out *bodyStateW) {
	var lanes [laneCount]*bodyState
	selectStates(states, indices, &lanes)
	out.gatherVelocities(&lanes)
	out.gatherMotion(&lanes)
}

// gatherVelocities loads only the velocities, for the stages that do not need
// the motion of the sub-step.
func gatherVelocities(states []bodyState, indices *[laneCount]int, out *bodyStateW) {
	var lanes [laneCount]*bodyState
	selectStates(states, indices, &lanes)
	out.gatherVelocities(&lanes)
}

func selectStates(states []bodyState, indices *[laneCount]int, lanes *[laneCount]*bodyState) {
	for i, index := range indices {
		lanes[i] = &identityState
		if index != nullIndex {
			lanes[i] = &states[index]
		}
	}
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
	body.scatter(&lanes)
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
		static       [laneCount]float32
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
		static[lane] = maskLane(indexA == nullIndex || indexB == nullIndex)
		floors[lane] = separationFloor(simsA[lane], simsB[lane])
		sampleHits = sampleHits || contact.flags&simEnableHitEvent != 0
	}

	floor, warmStartScale := fromLanes(&floors), splatW(context.warmStartScale)
	c.static = fromLanes(&static).greater(floatW{})
	gatherMass(&simsA, &c.invMassA, &c.invIA)
	gatherMass(&simsB, &c.invMassB, &c.invIB)
	c.gatherSurface(&contacts)

	invI := c.invIA.add(&c.invIB)
	if !c.rollingResistance.isZero() {
		c.rollingMass = invI.invert()
	}

	for i := range c.manifolds {
		var manifolds [laneCount]*Manifold
		for lane, contact := range &contacts {
			manifolds[lane] = &zeroManifold
			if i < len(contact.manifolds) {
				manifolds[lane] = &contact.manifolds[i]
			}
		}
		c.manifolds[i].prepare(c, &manifolds, &invI, floor, warmStartScale)
	}

	sampleRestitution := !c.restitution.where(c.restitution.greater(floatW{})).isZero()
	worker.anyHitEvents = worker.anyHitEvents || sampleHits
	worker.anyRestitution = worker.anyRestitution || sampleRestitution
	if sampleHits || sampleRestitution {
		c.sampleVelocities(context.states, &contacts)
	}
	clearUpper()
}

// sampleVelocities keeps the normal velocities before the step. The contacts
// with hit events get them too.
func (c *contactConstraintW) sampleVelocities(states []bodyState, contacts *[laneCount]*contact) {
	var bodyA, bodyB bodyStateW
	var vrA, vrB vec3W
	var velocities [laneCount]float32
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

			p.relativeVelocity.store(&velocities)
			for lane, contact := range contacts {
				if contact.flags&simEnableHitEvent != 0 && i < len(contact.manifolds) {
					contact.manifolds[i].Points[j].NormalVelocity = velocities[lane]
				}
			}
		}
	}
}

func (m *manifoldConstraintW) prepare(
	c *contactConstraintW, manifolds *[laneCount]*Manifold, invI *symMat3W, floor, warmStartScale floatW,
) {
	var in manifoldW
	in.gather(manifolds)
	m.normal = in.normal
	m.tangent1 = perpW(m.normal)
	m.tangent2.setCross(&m.tangent1, &m.normal)
	m.tangentVelocity = vec2W{dotP(&c.tangentVelocity, &m.tangent1), dotP(&c.tangentVelocity, &m.tangent2)}
	m.frictionImpulse = vec2W{
		warmStartScale.mul(dotP(&in.friction, &m.tangent1)),
		warmStartScale.mul(dotP(&in.friction, &m.tangent2)),
	}
	m.twistImpulse = warmStartScale.mul(in.twist)

	m.pointCount = 0
	for _, manifold := range manifolds {
		m.pointCount = max(m.pointCount, manifold.PointCount)
	}
	pointCounts := in.pointCounts
	m.rollingMask = c.rollingResistance.greater(floatW{}).and(pointCounts.greater(floatW{}))
	m.rollingImpulse.setScaled(&in.rolling, warmStartScale)
	m.rollingImpulse.keep(m.rollingMask)

	var centerA, centerB, arm, rnA, rnB, mass vec3W
	var totalWeight floatW
	var point manifoldPointW
	for i := range m.pointCount {
		p := &m.points[i]
		mask := pointCounts.greater(indexW(i))
		point.gather(manifolds, i)
		p.anchorA, p.anchorB = point.anchorA, point.anchorB
		p.anchorA.keep(mask)
		p.anchorB.keep(mask)
		separation, impulse := point.separation.where(mask), point.normalImpulse.where(mask)

		weight := twoW().sub(separation.mul(speculativeW()))
		weight = weight.max(minFrictionW()).min(oneW()).where(mask)
		centerA.addScaled(&p.anchorA, weight)
		centerB.addScaled(&p.anchorB, weight)
		totalWeight = totalWeight.add(weight)

		arm = p.anchorB
		arm.subFrom(&p.anchorA)
		lifted := separation.blend(separation.max(floor), separation.greater(toiW()))
		p.baseSeparation = lifted.sub(dotP(&arm, &m.normal))
		p.normalImpulse = warmStartScale.mul(impulse)
		p.totalNormalImpulse, p.relativeVelocity, p.restitutionImpulse = floatW{}, floatW{}, floatW{}

		rnA.setCross(&p.anchorA, &m.normal)
		rnB.setCross(&p.anchorB, &m.normal)
		mass.setMul(&c.invIA, &rnA)
		k := c.invMassA.add(c.invMassB).add(dotP(&rnA, &mass))
		mass.setMul(&c.invIB, &rnB)
		k = k.add(dotP(&rnB, &mass))
		p.normalMass = oneW().div(k).where(k.greater(floatW{}).and(mask))
	}

	// An empty lane has no weight.
	hasPoints := totalWeight.greater(floatW{})
	invWeight := oneW().div(totalWeight).where(hasPoints)
	m.centerA.setScaled(&centerA, invWeight)
	m.centerB.setScaled(&centerB, invWeight)
	for i := range m.pointCount {
		arm = m.points[i].anchorA
		arm.subFrom(&m.centerA)
		m.points[i].leverArm = dotP(&arm, &arm).sqrt().where(pointCounts.greater(indexW(i)))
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
	invDet := oneW().div(det).where(det.abs().greater(tinyW()).and(hasPoints))
	m.tangentMass = symMat2W{xx: invDet.mul(kyy), xy: invDet.mul(kxy).neg(), yy: invDet.mul(kxx)}

	mass.setMul(invI, &m.normal)
	kTwist := dotP(&m.normal, &mass)
	m.twistMass = oneW().div(kTwist).where(kTwist.greater(floatW{}))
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
	clearUpper()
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
	soft := softnessW{
		invH: splatW(context.invH), contactSpeed: splatW(-context.world.contactSpeed),
		normal: spreadSoftness(&context.contactSoftness), stiff: spreadSoftness(&context.staticSoftness),
	}
	var bodyA, bodyB bodyStateW
	var motion normalMotion
	var relative, push vec3W
	for i := range constraints {
		c := &constraints[i]
		gatherBodies(context.states, &c.indexA, &bodyA)
		gatherBodies(context.states, &c.indexB, &bodyB)
		soft.set(c.static)

		for j := range c.manifolds {
			m := &c.manifolds[j]
			m.normalMotion(&motion, &bodyA, &bodyB)
			relative = bodyB.v
			relative.subFrom(&bodyA.v)
			normalVelocity := dotP(&m.normal, &relative)
			totalImpulse := m.pushPoints(c, &soft, &motion, normalVelocity, &bodyA, &bodyB)

			push.setScaled(&m.normal, totalImpulse)
			bodyA.v.subScaled(&push, c.invMassA)
			bodyB.v.addScaled(&push, c.invMassB)
		}
		scatterBodies(context.states, &c.indexA, &bodyA)
		scatterBodies(context.states, &c.indexB, &bodyB)
	}
	clearUpper()
}

// softnessW holds what the push needs beside the constraint.
type softnessW struct {
	springW
	normal, stiff      springW
	contactSpeed, invH floatW
}

type springW struct {
	biasRate, massScale, impulseScale floatW
}

func spreadSoftness(s *softness) springW {
	return springW{
		biasRate:  splatW(float32(s.massScale * s.biasRate)),
		massScale: splatW(s.massScale), impulseScale: splatW(s.impulseScale),
	}
}

// set sets the softness of each lane. A contact with a static body is stiffer,
// so that the bodies do not get pushed through the ground.
func (s *softnessW) set(static maskW) {
	s.biasRate = s.normal.biasRate.blend(s.stiff.biasRate, static)
	s.massScale = s.normal.massScale.blend(s.stiff.massScale, static)
	s.impulseScale = s.normal.impulseScale.blend(s.stiff.impulseScale, static)
}

// solveContactsW solves the contacts again without the push, and then the friction.
// See solveOverflow.
func solveContactsW(constraints []contactConstraintW, context *stepContext) {
	invH := splatW(context.invH)
	var bodyA, bodyB bodyStateW
	var motion normalMotion
	var linearVelocity, impulse vec3W
	for i := range constraints {
		c := &constraints[i]
		gatherBodies(context.states, &c.indexA, &bodyA)
		gatherBodies(context.states, &c.indexB, &bodyB)
		anyRolling := !c.rollingResistance.isZero()

		for j := range c.manifolds {
			m := &c.manifolds[j]
			m.normalMotion(&motion, &bodyA, &bodyB)
			linearVelocity = bodyB.v
			linearVelocity.subFrom(&bodyA.v)
			normalVelocity := dotP(&m.normal, &linearVelocity)

			appliedImpulse, totalImpulse, twistLimit := m.solvePoints(c, invH, &motion, normalVelocity, &bodyA, &bodyB)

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
	clearUpper()
}

func (m *manifoldConstraintW) solveRolling(c *contactConstraintW, totalImpulse floatW, bodyA, bodyB *bodyStateW) {
	oldImpulse := m.rollingImpulse
	spin := bodyA.w
	spin.subFrom(&bodyB.w)
	newImpulse := oldImpulse
	newImpulse.addMul(&c.rollingMass, &spin)

	maxImpulse := c.rollingResistance.mul(totalImpulse)
	lengthSq := dotP(&newImpulse, &newImpulse)
	tooLong := lengthSq.greater(epsilonW().add(maxImpulse.mul(maxImpulse)))
	scale := oneW().blend(maxImpulse.div(lengthSq.sqrt().add(epsilonW())), tooLong)

	// The mask keeps a negative zero out of the lanes without resistance.
	m.rollingImpulse.setScaled(&newImpulse, scale)
	m.rollingImpulse.keep(m.rollingMask)
	impulse := m.rollingImpulse
	impulse.subFrom(&oldImpulse)
	bodyA.w.subMul(&c.invIA, &impulse)
	bodyB.w.addMul(&c.invIB, &impulse)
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
	clearUpper()
}

// impulsesW holds the impulses of one manifold, one array for each number.
type impulsesW struct {
	friction, rolling [3][laneCount]float32
	twist             [laneCount]float32
	normal, total     [MaxManifoldPoints][laneCount]float32
}

func (r *impulsesW) load(m *manifoldConstraintW) {
	var friction vec3W
	friction.setScaled(&m.tangent1, m.frictionImpulse.x)
	friction.addScaled(&m.tangent2, m.frictionImpulse.y)
	friction.store(&r.friction)
	m.rollingImpulse.store(&r.rolling)
	m.twistImpulse.store(&r.twist)
	for i := range m.pointCount {
		m.points[i].normalImpulse.store(&r.normal[i])
		m.points[i].totalNormalImpulse.store(&r.total[i])
	}
}

// storeContactsW keeps the impulses for the next step and for the
// application. It adds the contacts that hit to hits.
func storeContactsW(constraints []contactConstraintW, context *stepContext, hits *bitSet) {
	w := context.world
	var out impulsesW
	for i := range constraints {
		constraint := &constraints[i]
		for j := range constraint.manifolds {
			out.load(&constraint.manifolds[j])
			clearUpper()
			for lane, contactId := range constraint.contactIds {
				if contactId == nullIndex || j >= len(w.contacts[contactId].manifolds) {
					continue
				}
				manifold := &w.contacts[contactId].manifolds[j]
				manifold.FrictionImpulse = Vec3{out.friction[0][lane], out.friction[1][lane], out.friction[2][lane]}
				manifold.TwistImpulse = out.twist[lane]
				manifold.RollingImpulse = Vec3{out.rolling[0][lane], out.rolling[1][lane], out.rolling[2][lane]}
				for k := range manifold.PointCount {
					manifold.Points[k].NormalImpulse = out.normal[k][lane]
					manifold.Points[k].TotalNormalImpulse = out.total[k][lane]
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
