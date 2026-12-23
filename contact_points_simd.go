//go:build box3d_simd && goexperiment.simd && go1.27 && amd64

package b3

import "simd/archsimd"

// The point loops, the twist and the friction have two forms, with the same
// bits. This one keeps the numbers in locals, so that they stay in registers.
// The loops step a slice, because an index costs two instructions for each load.

// vectorW is the bare register of a floatW. This file calls its operations
// directly: Go can leave a nop for each small function that it inlines, and a
// third of the instructions of the point loops were nops.
type vectorW = archsimd.Float32x8

func crossV(a, b, c, d vectorW) vectorW { return a.Mul(b).Sub(c.Mul(d)) }

func dot3V(ax, bx, ay, by, az, bz vectorW) vectorW {
	return ax.Mul(bx).Add(ay.Mul(by)).Add(az.Mul(bz))
}

// dotRight is dot3V with the sum from the last term, as in setMul.
func dotRight(ax, bx, ay, by, az, bz vectorW) vectorW {
	return ax.Mul(bx).Add(ay.Mul(by).Add(az.Mul(bz)))
}

func (m *manifoldConstraintW) normalMotion(out *normalMotion, bodyA, bodyB *bodyStateW) {
	nx, ny, nz := m.normal.x.v, m.normal.y.v, m.normal.z.v
	dpA, dpB := &bodyA.dp, &bodyB.dp
	out.separation.v = dot3V(nx, dpB.x.v.Sub(dpA.x.v), ny, dpB.y.v.Sub(dpA.y.v), nz, dpB.z.v.Sub(dpA.z.v))
	invRotateTo(&out.normalA, &bodyA.dq, nx, ny, nz)
	invRotateTo(&out.normalB, &bodyB.dq, nx, ny, nz)
}

// invRotateTo sets r to the vector rotated by the inverse of q.
func invRotateTo(r *vec3W, q *quatW, x, y, z vectorW) {
	qx, qy, qz, qs := q.v.x.v, q.v.y.v, q.v.z.v, q.s.v
	tx, ty, tz := crossV(qy, z, qz, y), crossV(qz, x, qx, z), crossV(qx, y, qy, x)
	tx, ty, tz = tx.Add(tx), ty.Add(ty), tz.Add(tz)
	r.x.v = x.Sub(qs.Mul(tx)).Add(crossV(qy, tz, qz, ty))
	r.y.v = y.Sub(qs.Mul(ty)).Add(crossV(qz, tx, qx, tz))
	r.z.v = z.Sub(qs.Mul(tz)).Add(crossV(qx, ty, qy, tx))
}

// prepare fills the point from the manifolds and adds its anchors to the sums.
// The mask selects the lanes that have the point.
func (p *pointConstraintW) prepare(
	c *contactConstraintW, normal *vec3W, point *manifoldPointW, sums *anchorSums, mask maskW,
	floor, warmStartScale floatW,
) {
	var zero vectorW
	in, one, keep := point, constants.one.v, mask.m
	ax, ay, az := in.anchorA.x.v.IfElse(keep, zero), in.anchorA.y.v.IfElse(keep, zero), in.anchorA.z.v.IfElse(keep, zero)
	bx, by, bz := in.anchorB.x.v.IfElse(keep, zero), in.anchorB.y.v.IfElse(keep, zero), in.anchorB.z.v.IfElse(keep, zero)
	p.anchorA.x.v, p.anchorA.y.v, p.anchorA.z.v = ax, ay, az
	p.anchorB.x.v, p.anchorB.y.v, p.anchorB.z.v = bx, by, bz
	separation := in.separation.v.IfElse(keep, zero)

	weight, least := constants.two.v.Sub(separation.Mul(constants.speculative.v)), constants.minFriction.v
	weight = least.IfElse(weight.Less(least), weight)
	weight = one.IfElse(one.Less(weight), weight).IfElse(keep, zero)
	sumA, sumB := &sums.anchorA, &sums.anchorB
	sumA.x.v, sumA.y.v, sumA.z.v = sumA.x.v.Add(weight.Mul(ax)), sumA.y.v.Add(weight.Mul(ay)), sumA.z.v.Add(weight.Mul(az))
	sumB.x.v, sumB.y.v, sumB.z.v = sumB.x.v.Add(weight.Mul(bx)), sumB.y.v.Add(weight.Mul(by)), sumB.z.v.Add(weight.Mul(bz))
	sums.weight.v = sums.weight.v.Add(weight)

	nx, ny, nz := normal.x.v, normal.y.v, normal.z.v
	raised := floor.v.IfElse(separation.Less(floor.v), separation)
	lifted := raised.IfElse(constants.toi.v.Less(separation), separation)
	p.baseSeparation.v = lifted.Sub(dot3V(bx.Sub(ax), nx, by.Sub(ay), ny, bz.Sub(az), nz))
	p.normalImpulse.v = warmStartScale.v.Mul(in.normalImpulse.v.IfElse(keep, zero))
	p.totalNormalImpulse.v, p.relativeVelocity.v, p.restitutionImpulse.v = zero, zero, zero

	k := c.invMassA.v.Add(c.invMassB.v)
	var rx, ry, rz vectorW
	var inertia *symMat3W
	rx, ry, rz = crossV(ay, nz, az, ny), crossV(az, nx, ax, nz), crossV(ax, ny, ay, nx)
	inertia = &c.invIA
	k = k.Add(dot3V(
		rx, dotRight(inertia.xx.v, rx, inertia.xy.v, ry, inertia.xz.v, rz),
		ry, dotRight(inertia.xy.v, rx, inertia.yy.v, ry, inertia.yz.v, rz),
		rz, dotRight(inertia.xz.v, rx, inertia.yz.v, ry, inertia.zz.v, rz)))
	rx, ry, rz = crossV(by, nz, bz, ny), crossV(bz, nx, bx, nz), crossV(bx, ny, by, nx)
	inertia = &c.invIB
	k = k.Add(dot3V(
		rx, dotRight(inertia.xx.v, rx, inertia.xy.v, ry, inertia.xz.v, rz),
		ry, dotRight(inertia.xy.v, rx, inertia.yy.v, ry, inertia.yz.v, rz),
		rz, dotRight(inertia.xz.v, rx, inertia.yz.v, ry, inertia.zz.v, rz)))
	p.normalMass.v = one.Div(k).IfElse(zero.Less(k).And(keep), zero)
}

// pushPoints pushes the points of a manifold apart, and returns the sum of the
// impulses.
func (m *manifoldConstraintW) pushPoints(
	c *contactConstraintW, soft *softnessW, motion *normalMotion, normalVelocity floatW, bodyA, bodyB *bodyStateW,
) floatW {
	invMass := c.invMassA.v.Add(c.invMassB.v)
	var zero, totalImpulse vectorW
	speed := normalVelocity.v
	n, nA, nB := &m.normal, &motion.normalA, &motion.normalB
	ax, ay, az := bodyA.w.x.v, bodyA.w.y.v, bodyA.w.z.v
	bx, by, bz := bodyB.w.x.v, bodyB.w.y.v, bodyB.w.z.v
	for points := m.points[:m.pointCount]; len(points) > 0; points = points[1:] {
		p := &points[0]
		rA, rB := &p.anchorA, &p.anchorB
		rotated := dot3V(nB.x.v, rB.x.v, nB.y.v, rB.y.v, nB.z.v, rB.z.v).Sub(dot3V(nA.x.v, rA.x.v, nA.y.v, rA.y.v, nA.z.v, rA.z.v))
		s := motion.separation.v.Add(rotated).Add(p.baseSeparation.v)
		apart := zero.Less(s)
		overlapBias := soft.biasRate.v.Mul(s)
		overlapBias = soft.contactSpeed.v.IfElse(overlapBias.Less(soft.contactSpeed.v), overlapBias)
		bias := s.Mul(soft.invH.v).IfElse(apart, overlapBias)
		pointMassScale := constants.one.v.IfElse(apart, soft.massScale.v)
		pointImpulseScale := zero.IfElse(apart, soft.impulseScale.v)

		// Only the angular velocity changes between two points. The linear part
		// follows as a speed along the normal.
		uAx, uAy, uAz := crossV(rA.y.v, n.z.v, rA.z.v, n.y.v), crossV(rA.z.v, n.x.v, rA.x.v, n.z.v), crossV(rA.x.v, n.y.v, rA.y.v, n.x.v)
		uBx, uBy, uBz := crossV(rB.y.v, n.z.v, rB.z.v, n.y.v), crossV(rB.z.v, n.x.v, rB.x.v, n.z.v), crossV(rB.x.v, n.y.v, rB.y.v, n.x.v)
		vn := speed.Add(dot3V(uBx, bx, uBy, by, uBz, bz).Sub(dot3V(uAx, ax, uAy, ay, uAz, az)))
		// The impulse has the opposite sign, which saves a negation.
		old := p.normalImpulse.v
		impulse := p.normalMass.v.Mul(pointMassScale.Mul(vn).Add(bias)).Add(pointImpulseScale.Mul(old))
		impulse = old.IfElse(old.Less(impulse), impulse)
		p.normalImpulse.v = old.Sub(impulse)

		speed = speed.Sub(invMass.Mul(impulse))
		totalImpulse = totalImpulse.Sub(impulse)
		iA := &c.invIA
		ax = ax.Add(impulse.Mul(iA.xx.v.Mul(uAx).Add(iA.xy.v.Mul(uAy).Add(iA.xz.v.Mul(uAz)))))
		ay = ay.Add(impulse.Mul(iA.xy.v.Mul(uAx).Add(iA.yy.v.Mul(uAy).Add(iA.yz.v.Mul(uAz)))))
		az = az.Add(impulse.Mul(iA.xz.v.Mul(uAx).Add(iA.yz.v.Mul(uAy).Add(iA.zz.v.Mul(uAz)))))
		iB := &c.invIB
		bx = bx.Sub(impulse.Mul(iB.xx.v.Mul(uBx).Add(iB.xy.v.Mul(uBy).Add(iB.xz.v.Mul(uBz)))))
		by = by.Sub(impulse.Mul(iB.xy.v.Mul(uBx).Add(iB.yy.v.Mul(uBy).Add(iB.yz.v.Mul(uBz)))))
		bz = bz.Sub(impulse.Mul(iB.xz.v.Mul(uBx).Add(iB.yz.v.Mul(uBy).Add(iB.zz.v.Mul(uBz)))))
	}
	bodyA.w.x.v, bodyA.w.y.v, bodyA.w.z.v = ax, ay, az
	bodyB.w.x.v, bodyB.w.y.v, bodyB.w.z.v = bx, by, bz
	return floatW{totalImpulse}
}

// solvePoints solves the points without the push. appliedImpulse is what this
// pass adds. totalImpulse and twistLimit limit the friction.
func (m *manifoldConstraintW) solvePoints(
	c *contactConstraintW, invH floatW, motion *normalMotion, normalVelocity floatW, bodyA, bodyB *bodyStateW,
) (appliedImpulse, totalImpulse, twistLimit floatW) {
	invMass := c.invMassA.v.Add(c.invMassB.v)
	var zero, applied, total, twist vectorW
	speed, stepRate := normalVelocity.v, invH.v
	n, nA, nB := &m.normal, &motion.normalA, &motion.normalB
	ax, ay, az := bodyA.w.x.v, bodyA.w.y.v, bodyA.w.z.v
	bx, by, bz := bodyB.w.x.v, bodyB.w.y.v, bodyB.w.z.v
	for points := m.points[:m.pointCount]; len(points) > 0; points = points[1:] {
		p := &points[0]
		rA, rB := &p.anchorA, &p.anchorB
		rotated := dot3V(nB.x.v, rB.x.v, nB.y.v, rB.y.v, nB.z.v, rB.z.v).Sub(dot3V(nA.x.v, rA.x.v, nA.y.v, rA.y.v, nA.z.v, rA.z.v))
		s := motion.separation.v.Add(rotated).Add(p.baseSeparation.v)
		bias := s.Mul(stepRate)
		bias = bias.IfElse(zero.Less(bias), zero)

		uAx, uAy, uAz := crossV(rA.y.v, n.z.v, rA.z.v, n.y.v), crossV(rA.z.v, n.x.v, rA.x.v, n.z.v), crossV(rA.x.v, n.y.v, rA.y.v, n.x.v)
		uBx, uBy, uBz := crossV(rB.y.v, n.z.v, rB.z.v, n.y.v), crossV(rB.z.v, n.x.v, rB.x.v, n.z.v), crossV(rB.x.v, n.y.v, rB.y.v, n.x.v)
		vn := speed.Add(dot3V(uBx, bx, uBy, by, uBz, bz).Sub(dot3V(uAx, ax, uAy, ay, uAz, az)))
		// The impulse has the opposite sign, which saves a negation.
		old := p.normalImpulse.v
		pointImpulse := p.normalMass.v.Mul(vn.Add(bias))
		pointImpulse = old.IfElse(old.Less(pointImpulse), pointImpulse)
		newImpulse := old.Sub(pointImpulse)
		p.normalImpulse.v = newImpulse
		p.totalNormalImpulse.v = p.totalNormalImpulse.v.Add(newImpulse)
		total = total.Add(newImpulse)
		twist = twist.Add(p.leverArm.v.Mul(newImpulse))

		speed = speed.Sub(invMass.Mul(pointImpulse))
		applied = applied.Sub(pointImpulse)
		iA := &c.invIA
		ax = ax.Add(pointImpulse.Mul(iA.xx.v.Mul(uAx).Add(iA.xy.v.Mul(uAy).Add(iA.xz.v.Mul(uAz)))))
		ay = ay.Add(pointImpulse.Mul(iA.xy.v.Mul(uAx).Add(iA.yy.v.Mul(uAy).Add(iA.yz.v.Mul(uAz)))))
		az = az.Add(pointImpulse.Mul(iA.xz.v.Mul(uAx).Add(iA.yz.v.Mul(uAy).Add(iA.zz.v.Mul(uAz)))))
		iB := &c.invIB
		bx = bx.Sub(pointImpulse.Mul(iB.xx.v.Mul(uBx).Add(iB.xy.v.Mul(uBy).Add(iB.xz.v.Mul(uBz)))))
		by = by.Sub(pointImpulse.Mul(iB.xy.v.Mul(uBx).Add(iB.yy.v.Mul(uBy).Add(iB.yz.v.Mul(uBz)))))
		bz = bz.Sub(pointImpulse.Mul(iB.xz.v.Mul(uBx).Add(iB.yz.v.Mul(uBy).Add(iB.zz.v.Mul(uBz)))))
	}
	bodyA.w.x.v, bodyA.w.y.v, bodyA.w.z.v = ax, ay, az
	bodyB.w.x.v, bodyB.w.y.v, bodyB.w.z.v = bx, by, bz
	return floatW{applied}, floatW{total}, floatW{twist}
}

func (m *manifoldConstraintW) solveTwist(c *contactConstraintW, twistLimit floatW, bodyA, bodyB *bodyStateW) {
	ax, ay, az := bodyA.w.x.v, bodyA.w.y.v, bodyA.w.z.v
	bx, by, bz := bodyB.w.x.v, bodyB.w.y.v, bodyB.w.z.v
	nx, ny, nz := m.normal.x.v, m.normal.y.v, m.normal.z.v
	speed := dot3V(nx, bx.Sub(ax), ny, by.Sub(ay), nz, bz.Sub(az))
	maxImpulse := c.friction.v.Mul(twistLimit.v)
	oldImpulse := m.twistImpulse.v
	sign := constants.sign.v.ToBits()
	impulse := m.twistMass.v.Mul(speed).ToBits().Xor(sign).BitsToFloat32()
	upper := maxImpulse.Sub(oldImpulse)
	impulse = upper.IfElse(upper.Less(impulse), impulse)
	lower := maxImpulse.ToBits().Xor(sign).BitsToFloat32().Sub(oldImpulse)
	impulse = impulse.IfElse(lower.Less(impulse), lower)
	m.twistImpulse.v = oldImpulse.Add(impulse)
	iA, iB := &c.invIA, &c.invIB
	ax = ax.Sub(impulse.Mul(iA.xx.v.Mul(nx).Add(iA.xy.v.Mul(ny).Add(iA.xz.v.Mul(nz)))))
	ay = ay.Sub(impulse.Mul(iA.xy.v.Mul(nx).Add(iA.yy.v.Mul(ny).Add(iA.yz.v.Mul(nz)))))
	az = az.Sub(impulse.Mul(iA.xz.v.Mul(nx).Add(iA.yz.v.Mul(ny).Add(iA.zz.v.Mul(nz)))))
	bx = bx.Add(impulse.Mul(iB.xx.v.Mul(nx).Add(iB.xy.v.Mul(ny).Add(iB.xz.v.Mul(nz)))))
	by = by.Add(impulse.Mul(iB.xy.v.Mul(nx).Add(iB.yy.v.Mul(ny).Add(iB.yz.v.Mul(nz)))))
	bz = bz.Add(impulse.Mul(iB.xz.v.Mul(nx).Add(iB.yz.v.Mul(ny).Add(iB.zz.v.Mul(nz)))))
	bodyA.w.x.v, bodyA.w.y.v, bodyA.w.z.v = ax, ay, az
	bodyB.w.x.v, bodyB.w.y.v, bodyB.w.z.v = bx, by, bz
}

// solveFriction sets the linear impulse. The caller applies it together with
// the normal impulse.
func (m *manifoldConstraintW) solveFriction(
	impulse *vec3W, c *contactConstraintW, totalImpulse floatW, linearVelocity *vec3W, bodyA, bodyB *bodyStateW,
) {
	ax, ay, az := bodyA.w.x.v, bodyA.w.y.v, bodyA.w.z.v
	bx, by, bz := bodyB.w.x.v, bodyB.w.y.v, bodyB.w.z.v
	rA, rB, t1, t2 := &m.centerA, &m.centerB, &m.tangent1, &m.tangent2
	sx := crossV(by, rB.z.v, bz, rB.y.v).Sub(crossV(ay, rA.z.v, az, rA.y.v))
	sy := crossV(bz, rB.x.v, bx, rB.z.v).Sub(crossV(az, rA.x.v, ax, rA.z.v))
	sz := crossV(bx, rB.y.v, by, rB.x.v).Sub(crossV(ax, rA.y.v, ay, rA.x.v))
	v := linearVelocity
	slipX := dot3V(t1.x.v, v.x.v, t1.y.v, v.y.v, t1.z.v, v.z.v).Sub(m.tangentVelocity.x.v).Add(dot3V(sx, t1.x.v, sy, t1.y.v, sz, t1.z.v))
	slipY := dot3V(t2.x.v, v.x.v, t2.y.v, v.y.v, t2.z.v, v.z.v).Sub(m.tangentVelocity.y.v).Add(dot3V(sx, t2.x.v, sy, t2.y.v, sz, t2.z.v))
	mass := &m.tangentMass
	oldX, oldY := m.frictionImpulse.x.v, m.frictionImpulse.y.v
	newX := oldX.Sub(mass.xx.v.Mul(slipX).Add(mass.xy.v.Mul(slipY)))
	newY := oldY.Sub(mass.xy.v.Mul(slipX).Add(mass.yy.v.Mul(slipY)))

	// The epsilon prevents a division by zero.
	maxImpulse := c.friction.v.Mul(totalImpulse.v)
	lengthSq := newX.Mul(newX).Add(newY.Mul(newY))
	tooLong := maxImpulse.Mul(maxImpulse).Less(lengthSq)
	scale := maxImpulse.Div(lengthSq.Sqrt().Add(constants.epsilon.v)).IfElse(tooLong, constants.one.v)
	newX, newY = scale.Mul(newX), scale.Mul(newY)
	m.frictionImpulse.x.v, m.frictionImpulse.y.v = newX, newY

	deltaX, deltaY := newX.Sub(oldX), newY.Sub(oldY)
	px := deltaX.Mul(t1.x.v).Add(deltaY.Mul(t2.x.v))
	py := deltaX.Mul(t1.y.v).Add(deltaY.Mul(t2.y.v))
	pz := deltaX.Mul(t1.z.v).Add(deltaY.Mul(t2.z.v))
	impulse.x.v, impulse.y.v, impulse.z.v = px, py, pz
	ux, uy, uz := crossV(rA.y.v, pz, rA.z.v, py), crossV(rA.z.v, px, rA.x.v, pz), crossV(rA.x.v, py, rA.y.v, px)
	iA, iB := &c.invIA, &c.invIB
	ax = ax.Sub(iA.xx.v.Mul(ux).Add(iA.xy.v.Mul(uy).Add(iA.xz.v.Mul(uz))))
	ay = ay.Sub(iA.xy.v.Mul(ux).Add(iA.yy.v.Mul(uy).Add(iA.yz.v.Mul(uz))))
	az = az.Sub(iA.xz.v.Mul(ux).Add(iA.yz.v.Mul(uy).Add(iA.zz.v.Mul(uz))))
	ux, uy, uz = crossV(rB.y.v, pz, rB.z.v, py), crossV(rB.z.v, px, rB.x.v, pz), crossV(rB.x.v, py, rB.y.v, px)
	bx = bx.Add(iB.xx.v.Mul(ux).Add(iB.xy.v.Mul(uy).Add(iB.xz.v.Mul(uz))))
	by = by.Add(iB.xy.v.Mul(ux).Add(iB.yy.v.Mul(uy).Add(iB.yz.v.Mul(uz))))
	bz = bz.Add(iB.xz.v.Mul(ux).Add(iB.yz.v.Mul(uy).Add(iB.zz.v.Mul(uz))))
	bodyA.w.x.v, bodyA.w.y.v, bodyA.w.z.v = ax, ay, az
	bodyB.w.x.v, bodyB.w.y.v, bodyB.w.z.v = bx, by, bz
}

// addImpulses adds the impulses of the last sub-step to the sums of the contact.
func (m *manifoldConstraintW) addImpulses(anyRolling bool, linearImpulse, angularImpulseA, angularImpulseB *vec3W) {
	var total, ax, ay, az, bx, by, bz vectorW
	points := m.points[:m.pointCount]
	for i := range points {
		p := &points[i]
		impulse := p.normalImpulse.v
		total = total.Add(impulse)
		ax, ay, az = ax.Add(impulse.Mul(p.anchorA.x.v)), ay.Add(impulse.Mul(p.anchorA.y.v)), az.Add(impulse.Mul(p.anchorA.z.v))
		bx, by, bz = bx.Add(impulse.Mul(p.anchorB.x.v)), by.Add(impulse.Mul(p.anchorB.y.v)), bz.Add(impulse.Mul(p.anchorB.z.v))
	}

	n, t1, t2 := &m.normal, &m.tangent1, &m.tangent2
	fx := m.frictionImpulse.x.v.Mul(t1.x.v).Add(m.frictionImpulse.y.v.Mul(t2.x.v))
	fy := m.frictionImpulse.x.v.Mul(t1.y.v).Add(m.frictionImpulse.y.v.Mul(t2.y.v))
	fz := m.frictionImpulse.x.v.Mul(t1.z.v).Add(m.frictionImpulse.y.v.Mul(t2.z.v))
	linearImpulse.x.v = linearImpulse.x.v.Add(fx.Add(total.Mul(n.x.v)))
	linearImpulse.y.v = linearImpulse.y.v.Add(fy.Add(total.Mul(n.y.v)))
	linearImpulse.z.v = linearImpulse.z.v.Add(fz.Add(total.Mul(n.z.v)))

	m.addAngularImpulse(anyRolling, angularImpulseA, &m.centerA, ax, ay, az, fx, fy, fz)
	m.addAngularImpulse(anyRolling, angularImpulseB, &m.centerB, bx, by, bz, fx, fy, fz)
}

// addAngularImpulse adds the angular impulse of one body. The moment is the sum
// of the anchors scaled by the normal impulses, and f is the friction.
func (m *manifoldConstraintW) addAngularImpulse(
	anyRolling bool, sum, center *vec3W, momentX, momentY, momentZ, fx, fy, fz vectorW,
) {
	n, twist := &m.normal, m.twistImpulse.v
	x := crossV(momentY, n.z.v, momentZ, n.y.v).Add(crossV(center.y.v, fz, center.z.v, fy)).Add(twist.Mul(n.x.v))
	y := crossV(momentZ, n.x.v, momentX, n.z.v).Add(crossV(center.z.v, fx, center.x.v, fz)).Add(twist.Mul(n.y.v))
	z := crossV(momentX, n.y.v, momentY, n.x.v).Add(crossV(center.x.v, fy, center.y.v, fx)).Add(twist.Mul(n.z.v))
	if anyRolling {
		x, y, z = x.Add(m.rollingImpulse.x.v), y.Add(m.rollingImpulse.y.v), z.Add(m.rollingImpulse.z.v)
	}
	sum.x.v, sum.y.v, sum.z.v = sum.x.v.Add(x), sum.y.v.Add(y), sum.z.v.Add(z)
}
