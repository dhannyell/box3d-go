//go:build !(box3d_simd && goexperiment.simd && go1.27 && amd64)

package b3

// The point loops, the twist and the friction have two forms, with the same
// bits. This one uses pointers: without vectors, there are too few registers.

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
		pointMassScale := soft.massScale.blend(splatW(1), apart)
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

func (m symMat2W) mul(a vec2W) vec2W {
	return vec2W{
		x: m.xx.mul(a.x).add(m.xy.mul(a.y)),
		y: m.xy.mul(a.x).add(m.yy.mul(a.y)),
	}
}
