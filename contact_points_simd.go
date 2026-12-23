//go:build box3d_simd && goexperiment.simd && go1.27 && amd64

package b3

// The point loops, the twist and the friction have two forms, with the same
// bits. This one keeps the numbers in locals, so that they stay in registers.
// The loops step a slice, because an index costs two instructions for each load.

// crossW returns a*b - c*d, and dot3W returns ax*bx + ay*by + az*bz. They take
// plain numbers, so that the numbers of a hot loop can stay in registers.
func crossW(a, b, c, d floatW) floatW { return a.mul(b).sub(c.mul(d)) }

func dot3W(ax, bx, ay, by, az, bz floatW) floatW { return ax.mul(bx).add(ay.mul(by)).add(az.mul(bz)) }

func (m *manifoldConstraintW) normalMotion(out *normalMotion, bodyA, bodyB *bodyStateW) {
	nx, ny, nz := m.normal.x, m.normal.y, m.normal.z
	dpA, dpB := &bodyA.dp, &bodyB.dp
	out.separation = dot3W(nx, dpB.x.sub(dpA.x), ny, dpB.y.sub(dpA.y), nz, dpB.z.sub(dpA.z))
	invRotateTo(&out.normalA, &bodyA.dq, nx, ny, nz)
	invRotateTo(&out.normalB, &bodyB.dq, nx, ny, nz)
}

// invRotateTo sets r to the vector rotated by the inverse of q.
func invRotateTo(r *vec3W, q *quatW, x, y, z floatW) {
	qx, qy, qz, qs := q.v.x, q.v.y, q.v.z, q.s
	tx, ty, tz := crossW(qy, z, qz, y), crossW(qz, x, qx, z), crossW(qx, y, qy, x)
	tx, ty, tz = tx.add(tx), ty.add(ty), tz.add(tz)
	r.x = x.sub(qs.mul(tx)).add(crossW(qy, tz, qz, ty))
	r.y = y.sub(qs.mul(ty)).add(crossW(qz, tx, qx, tz))
	r.z = z.sub(qs.mul(tz)).add(crossW(qx, ty, qy, tx))
}

// pushPoints pushes the points of a manifold apart, and returns the sum of the
// impulses.
func (m *manifoldConstraintW) pushPoints(
	c *contactConstraintW, soft *softnessW, motion *normalMotion, normalVelocity floatW, bodyA, bodyB *bodyStateW,
) floatW {
	invMass := c.invMassA.add(c.invMassB)
	var totalImpulse floatW
	n, nA, nB := &m.normal, &motion.normalA, &motion.normalB
	ax, ay, az := bodyA.w.x, bodyA.w.y, bodyA.w.z
	bx, by, bz := bodyB.w.x, bodyB.w.y, bodyB.w.z
	for points := m.points[:m.pointCount]; len(points) > 0; points = points[1:] {
		p := &points[0]
		rA, rB := &p.anchorA, &p.anchorB
		rotated := dot3W(nB.x, rB.x, nB.y, rB.y, nB.z, rB.z).sub(dot3W(nA.x, rA.x, nA.y, rA.y, nA.z, rA.z))
		s := motion.separation.add(rotated).add(p.baseSeparation)
		apart := s.greater(floatW{})
		bias := soft.biasRate.mul(s).max(soft.contactSpeed).blend(s.mul(soft.invH), apart)
		pointMassScale := soft.massScale.blend(oneW(), apart)
		pointImpulseScale := soft.impulseScale.blend(floatW{}, apart)

		// Only the angular velocity changes between two points. The linear part
		// follows as a speed along the normal.
		uAx, uAy, uAz := crossW(rA.y, n.z, rA.z, n.y), crossW(rA.z, n.x, rA.x, n.z), crossW(rA.x, n.y, rA.y, n.x)
		uBx, uBy, uBz := crossW(rB.y, n.z, rB.z, n.y), crossW(rB.z, n.x, rB.x, n.z), crossW(rB.x, n.y, rB.y, n.x)
		vn := normalVelocity.add(dot3W(uBx, bx, uBy, by, uBz, bz).sub(dot3W(uAx, ax, uAy, ay, uAz, az)))
		negImpulse := p.normalMass.mul(pointMassScale.mul(vn).add(bias)).add(pointImpulseScale.mul(p.normalImpulse))
		impulse := negImpulse.neg().max(p.normalImpulse.neg())
		p.normalImpulse = p.normalImpulse.add(impulse)

		normalVelocity = normalVelocity.add(invMass.mul(impulse))
		totalImpulse = totalImpulse.add(impulse)
		iA := &c.invIA
		ax = ax.sub(impulse.mul(iA.xx.mul(uAx).add(iA.xy.mul(uAy).add(iA.xz.mul(uAz)))))
		ay = ay.sub(impulse.mul(iA.xy.mul(uAx).add(iA.yy.mul(uAy).add(iA.yz.mul(uAz)))))
		az = az.sub(impulse.mul(iA.xz.mul(uAx).add(iA.yz.mul(uAy).add(iA.zz.mul(uAz)))))
		iB := &c.invIB
		bx = bx.add(impulse.mul(iB.xx.mul(uBx).add(iB.xy.mul(uBy).add(iB.xz.mul(uBz)))))
		by = by.add(impulse.mul(iB.xy.mul(uBx).add(iB.yy.mul(uBy).add(iB.yz.mul(uBz)))))
		bz = bz.add(impulse.mul(iB.xz.mul(uBx).add(iB.yz.mul(uBy).add(iB.zz.mul(uBz)))))
	}
	bodyA.w.x, bodyA.w.y, bodyA.w.z = ax, ay, az
	bodyB.w.x, bodyB.w.y, bodyB.w.z = bx, by, bz
	return totalImpulse
}

// solvePoints solves the points without the push. appliedImpulse is what this
// pass adds. totalImpulse and twistLimit limit the friction.
func (m *manifoldConstraintW) solvePoints(
	c *contactConstraintW, invH floatW, motion *normalMotion, normalVelocity floatW, bodyA, bodyB *bodyStateW,
) (appliedImpulse, totalImpulse, twistLimit floatW) {
	invMass := c.invMassA.add(c.invMassB)
	n, nA, nB := &m.normal, &motion.normalA, &motion.normalB
	ax, ay, az := bodyA.w.x, bodyA.w.y, bodyA.w.z
	bx, by, bz := bodyB.w.x, bodyB.w.y, bodyB.w.z
	for points := m.points[:m.pointCount]; len(points) > 0; points = points[1:] {
		p := &points[0]
		rA, rB := &p.anchorA, &p.anchorB
		rotated := dot3W(nB.x, rB.x, nB.y, rB.y, nB.z, rB.z).sub(dot3W(nA.x, rA.x, nA.y, rA.y, nA.z, rA.z))
		s := motion.separation.add(rotated).add(p.baseSeparation)
		bias := floatW{}.max(s.mul(invH))

		uAx, uAy, uAz := crossW(rA.y, n.z, rA.z, n.y), crossW(rA.z, n.x, rA.x, n.z), crossW(rA.x, n.y, rA.y, n.x)
		uBx, uBy, uBz := crossW(rB.y, n.z, rB.z, n.y), crossW(rB.z, n.x, rB.x, n.z), crossW(rB.x, n.y, rB.y, n.x)
		vn := normalVelocity.add(dot3W(uBx, bx, uBy, by, uBz, bz).sub(dot3W(uAx, ax, uAy, ay, uAz, az)))
		pointImpulse := p.normalMass.mul(vn.add(bias)).neg().max(p.normalImpulse.neg())
		p.normalImpulse = p.normalImpulse.add(pointImpulse)
		p.totalNormalImpulse = p.totalNormalImpulse.add(p.normalImpulse)
		totalImpulse = totalImpulse.add(p.normalImpulse)
		twistLimit = twistLimit.add(p.leverArm.mul(p.normalImpulse))

		normalVelocity = normalVelocity.add(invMass.mul(pointImpulse))
		appliedImpulse = appliedImpulse.add(pointImpulse)
		iA := &c.invIA
		ax = ax.sub(pointImpulse.mul(iA.xx.mul(uAx).add(iA.xy.mul(uAy).add(iA.xz.mul(uAz)))))
		ay = ay.sub(pointImpulse.mul(iA.xy.mul(uAx).add(iA.yy.mul(uAy).add(iA.yz.mul(uAz)))))
		az = az.sub(pointImpulse.mul(iA.xz.mul(uAx).add(iA.yz.mul(uAy).add(iA.zz.mul(uAz)))))
		iB := &c.invIB
		bx = bx.add(pointImpulse.mul(iB.xx.mul(uBx).add(iB.xy.mul(uBy).add(iB.xz.mul(uBz)))))
		by = by.add(pointImpulse.mul(iB.xy.mul(uBx).add(iB.yy.mul(uBy).add(iB.yz.mul(uBz)))))
		bz = bz.add(pointImpulse.mul(iB.xz.mul(uBx).add(iB.yz.mul(uBy).add(iB.zz.mul(uBz)))))
	}
	bodyA.w.x, bodyA.w.y, bodyA.w.z = ax, ay, az
	bodyB.w.x, bodyB.w.y, bodyB.w.z = bx, by, bz
	return appliedImpulse, totalImpulse, twistLimit
}

func (m *manifoldConstraintW) solveTwist(c *contactConstraintW, twistLimit floatW, bodyA, bodyB *bodyStateW) {
	ax, ay, az := bodyA.w.x, bodyA.w.y, bodyA.w.z
	bx, by, bz := bodyB.w.x, bodyB.w.y, bodyB.w.z
	nx, ny, nz := m.normal.x, m.normal.y, m.normal.z
	speed := dot3W(nx, bx.sub(ax), ny, by.sub(ay), nz, bz.sub(az))
	maxImpulse := c.friction.mul(twistLimit)
	oldImpulse := m.twistImpulse
	impulse := m.twistMass.mul(speed).neg().min(maxImpulse.sub(oldImpulse))
	impulse = maxImpulse.neg().sub(oldImpulse).max(impulse)
	m.twistImpulse = oldImpulse.add(impulse)
	iA, iB := &c.invIA, &c.invIB
	ax = ax.sub(impulse.mul(iA.xx.mul(nx).add(iA.xy.mul(ny).add(iA.xz.mul(nz)))))
	ay = ay.sub(impulse.mul(iA.xy.mul(nx).add(iA.yy.mul(ny).add(iA.yz.mul(nz)))))
	az = az.sub(impulse.mul(iA.xz.mul(nx).add(iA.yz.mul(ny).add(iA.zz.mul(nz)))))
	bx = bx.add(impulse.mul(iB.xx.mul(nx).add(iB.xy.mul(ny).add(iB.xz.mul(nz)))))
	by = by.add(impulse.mul(iB.xy.mul(nx).add(iB.yy.mul(ny).add(iB.yz.mul(nz)))))
	bz = bz.add(impulse.mul(iB.xz.mul(nx).add(iB.yz.mul(ny).add(iB.zz.mul(nz)))))
	bodyA.w.x, bodyA.w.y, bodyA.w.z = ax, ay, az
	bodyB.w.x, bodyB.w.y, bodyB.w.z = bx, by, bz
}

// solveFriction sets the linear impulse. The caller applies it together with
// the normal impulse.
func (m *manifoldConstraintW) solveFriction(
	impulse *vec3W, c *contactConstraintW, totalImpulse floatW, linearVelocity *vec3W, bodyA, bodyB *bodyStateW,
) {
	ax, ay, az := bodyA.w.x, bodyA.w.y, bodyA.w.z
	bx, by, bz := bodyB.w.x, bodyB.w.y, bodyB.w.z
	rA, rB, t1, t2 := &m.centerA, &m.centerB, &m.tangent1, &m.tangent2
	sx := crossW(by, rB.z, bz, rB.y).sub(crossW(ay, rA.z, az, rA.y))
	sy := crossW(bz, rB.x, bx, rB.z).sub(crossW(az, rA.x, ax, rA.z))
	sz := crossW(bx, rB.y, by, rB.x).sub(crossW(ax, rA.y, ay, rA.x))
	v := linearVelocity
	slipX := dot3W(t1.x, v.x, t1.y, v.y, t1.z, v.z).sub(m.tangentVelocity.x).add(dot3W(sx, t1.x, sy, t1.y, sz, t1.z))
	slipY := dot3W(t2.x, v.x, t2.y, v.y, t2.z, v.z).sub(m.tangentVelocity.y).add(dot3W(sx, t2.x, sy, t2.y, sz, t2.z))
	mass := &m.tangentMass
	oldX, oldY := m.frictionImpulse.x, m.frictionImpulse.y
	newX := oldX.sub(mass.xx.mul(slipX).add(mass.xy.mul(slipY)))
	newY := oldY.sub(mass.xy.mul(slipX).add(mass.yy.mul(slipY)))

	// The epsilon prevents a division by zero.
	maxImpulse := c.friction.mul(totalImpulse)
	lengthSq := newX.mul(newX).add(newY.mul(newY))
	tooLong := lengthSq.greater(maxImpulse.mul(maxImpulse))
	scale := oneW().blend(maxImpulse.div(lengthSq.sqrt().add(epsilonW())), tooLong)
	newX, newY = scale.mul(newX), scale.mul(newY)
	m.frictionImpulse.x, m.frictionImpulse.y = newX, newY

	deltaX, deltaY := newX.sub(oldX), newY.sub(oldY)
	px := deltaX.mul(t1.x).add(deltaY.mul(t2.x))
	py := deltaX.mul(t1.y).add(deltaY.mul(t2.y))
	pz := deltaX.mul(t1.z).add(deltaY.mul(t2.z))
	impulse.x, impulse.y, impulse.z = px, py, pz
	ux, uy, uz := crossW(rA.y, pz, rA.z, py), crossW(rA.z, px, rA.x, pz), crossW(rA.x, py, rA.y, px)
	iA, iB := &c.invIA, &c.invIB
	ax = ax.sub(iA.xx.mul(ux).add(iA.xy.mul(uy).add(iA.xz.mul(uz))))
	ay = ay.sub(iA.xy.mul(ux).add(iA.yy.mul(uy).add(iA.yz.mul(uz))))
	az = az.sub(iA.xz.mul(ux).add(iA.yz.mul(uy).add(iA.zz.mul(uz))))
	ux, uy, uz = crossW(rB.y, pz, rB.z, py), crossW(rB.z, px, rB.x, pz), crossW(rB.x, py, rB.y, px)
	bx = bx.add(iB.xx.mul(ux).add(iB.xy.mul(uy).add(iB.xz.mul(uz))))
	by = by.add(iB.xy.mul(ux).add(iB.yy.mul(uy).add(iB.yz.mul(uz))))
	bz = bz.add(iB.xz.mul(ux).add(iB.yz.mul(uy).add(iB.zz.mul(uz))))
	bodyA.w.x, bodyA.w.y, bodyA.w.z = ax, ay, az
	bodyB.w.x, bodyB.w.y, bodyB.w.z = bx, by, bz
}

// addImpulses adds the impulses of the last sub-step to the sums of the contact.
func (m *manifoldConstraintW) addImpulses(anyRolling bool, linearImpulse, angularImpulseA, angularImpulseB *vec3W) {
	var total, ax, ay, az, bx, by, bz floatW
	points := m.points[:m.pointCount]
	for i := range points {
		p := &points[i]
		impulse := p.normalImpulse
		total = total.add(impulse)
		ax, ay, az = ax.add(impulse.mul(p.anchorA.x)), ay.add(impulse.mul(p.anchorA.y)), az.add(impulse.mul(p.anchorA.z))
		bx, by, bz = bx.add(impulse.mul(p.anchorB.x)), by.add(impulse.mul(p.anchorB.y)), bz.add(impulse.mul(p.anchorB.z))
	}

	n, t1, t2 := &m.normal, &m.tangent1, &m.tangent2
	fx := m.frictionImpulse.x.mul(t1.x).add(m.frictionImpulse.y.mul(t2.x))
	fy := m.frictionImpulse.x.mul(t1.y).add(m.frictionImpulse.y.mul(t2.y))
	fz := m.frictionImpulse.x.mul(t1.z).add(m.frictionImpulse.y.mul(t2.z))
	linearImpulse.x = linearImpulse.x.add(fx.add(total.mul(n.x)))
	linearImpulse.y = linearImpulse.y.add(fy.add(total.mul(n.y)))
	linearImpulse.z = linearImpulse.z.add(fz.add(total.mul(n.z)))

	m.addAngularImpulse(anyRolling, angularImpulseA, &m.centerA, ax, ay, az, fx, fy, fz)
	m.addAngularImpulse(anyRolling, angularImpulseB, &m.centerB, bx, by, bz, fx, fy, fz)
}

// addAngularImpulse adds the angular impulse of one body. The moment is the sum
// of the anchors scaled by the normal impulses, and f is the friction.
func (m *manifoldConstraintW) addAngularImpulse(
	anyRolling bool, sum, center *vec3W, momentX, momentY, momentZ, fx, fy, fz floatW,
) {
	n, twist := &m.normal, m.twistImpulse
	x := crossW(momentY, n.z, momentZ, n.y).add(crossW(center.y, fz, center.z, fy)).add(twist.mul(n.x))
	y := crossW(momentZ, n.x, momentX, n.z).add(crossW(center.z, fx, center.x, fz)).add(twist.mul(n.y))
	z := crossW(momentX, n.y, momentY, n.x).add(crossW(center.x, fy, center.y, fx)).add(twist.mul(n.z))
	if anyRolling {
		x, y, z = x.add(m.rollingImpulse.x), y.add(m.rollingImpulse.y), z.add(m.rollingImpulse.z)
	}
	sum.x, sum.y, sum.z = sum.x.add(x), sum.y.add(y), sum.z.add(z)
}
