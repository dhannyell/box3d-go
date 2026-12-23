//go:build !(box3d_simd && goexperiment.simd && go1.27 && amd64)

package b3

// The point loops, the twist and the friction have two forms, with the same
// bits. This one uses pointers: without vectors, there are too few registers.

func (m *manifoldConstraintW) normalMotion(out *normalMotion, bodyA, bodyB *bodyStateW) {
	var delta vec3W
	delta.setSub(&bodyB.dp, &bodyA.dp)
	out.separation = dotP(&m.normal, &delta)
	out.normalA.setInvRotate(&bodyA.dq, &m.normal)
	out.normalB.setInvRotate(&bodyB.dq, &m.normal)
}

func (r *vec3W) addTo(a *vec3W) {
	r.x, r.y, r.z = r.x.add(a.x), r.y.add(a.y), r.z.add(a.z)
}

// setInvRotate sets r to a rotated by the inverse of q.
func (r *vec3W) setInvRotate(q *quatW, a *vec3W) {
	var t vec3W
	t.setCross(&q.v, a)
	t.addTo(&t)
	r.x = a.x.sub(q.s.mul(t.x)).add(q.v.y.mul(t.z).sub(q.v.z.mul(t.y)))
	r.y = a.y.sub(q.s.mul(t.y)).add(q.v.z.mul(t.x).sub(q.v.x.mul(t.z)))
	r.z = a.z.sub(q.s.mul(t.z)).add(q.v.x.mul(t.y).sub(q.v.y.mul(t.x)))
}

// prepare fills the point from the manifolds and adds its anchors to the sums.
// The mask selects the lanes that have the point.
func (p *pointConstraintW) prepare(
	c *contactConstraintW, normal *vec3W, point *manifoldPointW, sums *anchorSums, mask maskW,
	floor, warmStartScale floatW,
) {
	p.anchorA, p.anchorB = point.anchorA, point.anchorB
	p.anchorA.keep(mask)
	p.anchorB.keep(mask)
	separation, impulse := point.separation.where(mask), point.normalImpulse.where(mask)

	weight := twoW().sub(separation.mul(speculativeW()))
	weight = weight.max(minFrictionW()).min(oneW()).where(mask)
	sums.anchorA.addScaled(&p.anchorA, weight)
	sums.anchorB.addScaled(&p.anchorB, weight)
	sums.weight = sums.weight.add(weight)

	var arm, rnA, rnB, mass vec3W
	arm.setSub(&p.anchorB, &p.anchorA)
	lifted := separation.blend(separation.max(floor), separation.greater(toiW()))
	p.baseSeparation = lifted.sub(dotP(&arm, normal))
	p.normalImpulse = warmStartScale.mul(impulse)
	p.totalNormalImpulse, p.relativeVelocity, p.restitutionImpulse = floatW{}, floatW{}, floatW{}

	rnA.setCross(&p.anchorA, normal)
	rnB.setCross(&p.anchorB, normal)
	mass.setMul(&c.invIA, &rnA)
	k := c.invMassA.add(c.invMassB).add(dotP(&rnA, &mass))
	mass.setMul(&c.invIB, &rnB)
	k = k.add(dotP(&rnB, &mass))
	p.normalMass = oneW().div(k).where(k.greater(floatW{}).and(mask))
}

// pushPoints pushes the points of a manifold apart, and returns the sum of the
// impulses.
func (m *manifoldConstraintW) pushPoints(
	c *contactConstraintW, soft *softnessW, motion *normalMotion, normalVelocity floatW, bodyA, bodyB *bodyStateW,
) floatW {
	invMass := c.invMassA.add(c.invMassB)
	var totalImpulse floatW
	var uA, uB, mass vec3W
	for k := range m.pointCount {
		p := &m.points[k]
		s := p.separation(motion)
		apart := s.greater(floatW{})
		bias := soft.biasRate.mul(s).max(soft.contactSpeed).blend(s.mul(soft.invH), apart)
		pointMassScale := soft.massScale.blend(oneW(), apart)
		pointImpulseScale := soft.impulseScale.blend(floatW{}, apart)

		// Only the angular velocity changes between two points. The linear part
		// follows as a speed along the normal.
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
	return totalImpulse
}

// solvePoints solves the points without the push. appliedImpulse is what this
// pass adds. totalImpulse and twistLimit limit the friction.
func (m *manifoldConstraintW) solvePoints(
	c *contactConstraintW, invH floatW, motion *normalMotion, normalVelocity floatW, bodyA, bodyB *bodyStateW,
) (appliedImpulse, totalImpulse, twistLimit floatW) {
	invMass := c.invMassA.add(c.invMassB)
	var uA, uB, mass vec3W
	for k := range m.pointCount {
		p := &m.points[k]
		bias := floatW{}.max(p.separation(motion).mul(invH))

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
	return appliedImpulse, totalImpulse, twistLimit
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
	scale := oneW().blend(maxImpulse.div(lengthSq.sqrt().add(epsilonW())), tooLong)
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

func (m symMat2W) mul(a vec2W) vec2W {
	return vec2W{
		x: m.xx.mul(a.x).add(m.xy.mul(a.y)),
		y: m.xy.mul(a.x).add(m.yy.mul(a.y)),
	}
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

// addImpulses adds the impulses of the last sub-step to the sums of the contact.
func (m *manifoldConstraintW) addImpulses(anyRolling bool, linearImpulse, angularImpulseA, angularImpulseB *vec3W) {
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

// setCrossSum sets r to a x b + c x d + e. r must not be an argument.
func (r *vec3W) setCrossSum(a, b, c, d, e *vec3W) {
	r.x = a.y.mul(b.z).sub(a.z.mul(b.y)).add(c.y.mul(d.z).sub(c.z.mul(d.y))).add(e.x)
	r.y = a.z.mul(b.x).sub(a.x.mul(b.z)).add(c.z.mul(d.x).sub(c.x.mul(d.z))).add(e.y)
	r.z = a.x.mul(b.y).sub(a.y.mul(b.x)).add(c.x.mul(d.y).sub(c.y.mul(d.x))).add(e.z)
}
