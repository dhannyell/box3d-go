package b3

// laneCount is the number of contacts that the wide solver handles together.
const laneCount = 4

// maskLane returns the mask of one lane.
func maskLane(a bool) float32 {
	if a {
		return 1
	}
	return 0
}

type vec2W struct {
	x, y floatW
}

type vec3W struct {
	x, y, z floatW
}

type quatW struct {
	v vec3W
	s floatW
}

// symMat2W and symMat3W are symmetric matrices. They keep the upper half.
type symMat2W struct {
	xx, xy, yy floatW
}

type symMat3W struct {
	xx, xy, xz, yy, yz, zz floatW
}

// gather puts one vector in each lane. It stores one axis at a time, because a
// literal of a vec3W goes through the stack.
func (r *vec3W) gather(a, b, c, d *Vec3) {
	r.x = makeW(a.X, b.X, c.X, d.X)
	r.y = makeW(a.Y, b.Y, c.Y, d.Y)
	r.z = makeW(a.Z, b.Z, c.Z, d.Z)
}

func (a vec3W) add(b vec3W) vec3W { return vec3W{a.x.add(b.x), a.y.add(b.y), a.z.add(b.z)} }

func (a vec3W) mul(s floatW) vec3W { return vec3W{s.mul(a.x), s.mul(a.y), s.mul(a.z)} }

func dotW(a, b vec3W) floatW { return a.x.mul(b.x).add(a.y.mul(b.y)).add(a.z.mul(b.z)) }

// perpW returns a unit vector perpendicular to the unit vector of each lane,
// and zero for a zero vector. See Perp.
func perpW(a vec3W) vec3W {
	half := splatW(0.5)
	mask := half.less(a.x.abs())
	p := vec3W{
		x: a.y.where(mask),
		y: a.z.blend(a.x.neg(), mask),
		z: a.y.neg().blend(floatW{}, mask),
	}
	lengthSquared := dotW(p, p)
	return p.mul(splatW(1).div(lengthSquared.sqrt()).where(lengthSquared.greater(splatW(scalarTiny))))
}

func (m symMat2W) mul(a vec2W) vec2W {
	return vec2W{
		x: m.xx.mul(a.x).add(m.xy.mul(a.y)),
		y: m.xy.mul(a.x).add(m.yy.mul(a.y)),
	}
}

func gatherSymMat3(a, b, c, d *Mat3) symMat3W {
	return symMat3W{
		xx: makeW(a.Cx.X, b.Cx.X, c.Cx.X, d.Cx.X),
		xy: makeW(a.Cx.Y, b.Cx.Y, c.Cx.Y, d.Cx.Y),
		xz: makeW(a.Cx.Z, b.Cx.Z, c.Cx.Z, d.Cx.Z),
		yy: makeW(a.Cy.Y, b.Cy.Y, c.Cy.Y, d.Cy.Y),
		yz: makeW(a.Cy.Z, b.Cy.Z, c.Cy.Z, d.Cy.Z),
		zz: makeW(a.Cz.Z, b.Cz.Z, c.Cz.Z, d.Cz.Z),
	}
}

func (m *symMat3W) add(b *symMat3W) symMat3W {
	return symMat3W{
		xx: m.xx.add(b.xx), xy: m.xy.add(b.xy), xz: m.xz.add(b.xz),
		yy: m.yy.add(b.yy), yz: m.yz.add(b.yz), zz: m.zz.add(b.zz),
	}
}

// invert returns the inverse of each lane, or zero for a singular matrix.
func (m *symMat3W) invert() symMat3W {
	xx := m.yy.mul(m.zz).sub(m.yz.mul(m.yz))
	xy := m.xz.mul(m.yz).sub(m.xy.mul(m.zz))
	xz := m.xy.mul(m.yz).sub(m.xz.mul(m.yy))
	yy := m.xx.mul(m.zz).sub(m.xz.mul(m.xz))
	yz := m.xy.mul(m.xz).sub(m.xx.mul(m.yz))
	zz := m.xx.mul(m.yy).sub(m.xy.mul(m.xy))

	det := m.xx.mul(xx).add(m.xy.mul(xy).add(m.xz.mul(xz)))
	inv := splatW(1).div(det).where(det.abs().greater(splatW(scalarTiny)))
	return symMat3W{
		xx: inv.mul(xx), xy: inv.mul(xy), xz: inv.mul(xz),
		yy: inv.mul(yy), yz: inv.mul(yz), zz: inv.mul(zz),
	}
}

// The helpers below read and write through pointers. A vec3W is too large for
// the registers, so a copy at each call costs more than the arithmetic.

func (r *vec3W) addTo(a *vec3W) {
	r.x, r.y, r.z = r.x.add(a.x), r.y.add(a.y), r.z.add(a.z)
}

func (r *vec3W) subFrom(a *vec3W) {
	r.x, r.y, r.z = r.x.sub(a.x), r.y.sub(a.y), r.z.sub(a.z)
}

// setScaled sets r to s * a.
func (r *vec3W) setScaled(a *vec3W, s floatW) {
	r.x, r.y, r.z = s.mul(a.x), s.mul(a.y), s.mul(a.z)
}

// addScaled adds s * a to r.
func (r *vec3W) addScaled(a *vec3W, s floatW) {
	r.x, r.y, r.z = r.x.add(s.mul(a.x)), r.y.add(s.mul(a.y)), r.z.add(s.mul(a.z))
}

// subScaled subtracts s * a from r.
func (r *vec3W) subScaled(a *vec3W, s floatW) {
	r.x, r.y, r.z = r.x.sub(s.mul(a.x)), r.y.sub(s.mul(a.y)), r.z.sub(s.mul(a.z))
}

// keep sets the lanes outside the mask to zero.
func (r *vec3W) keep(mask floatW) {
	r.x, r.y, r.z = r.x.where(mask), r.y.where(mask), r.z.where(mask)
}

func dotP(a, b *vec3W) floatW { return a.x.mul(b.x).add(a.y.mul(b.y)).add(a.z.mul(b.z)) }

// setCross sets r to a x b. r can be a or b.
func (r *vec3W) setCross(a, b *vec3W) {
	x := a.y.mul(b.z).sub(a.z.mul(b.y))
	y := a.z.mul(b.x).sub(a.x.mul(b.z))
	z := a.x.mul(b.y).sub(a.y.mul(b.x))
	r.x, r.y, r.z = x, y, z
}

// addCross adds a x b to r.
func (r *vec3W) addCross(a, b *vec3W) {
	x := a.y.mul(b.z).sub(a.z.mul(b.y))
	y := a.z.mul(b.x).sub(a.x.mul(b.z))
	z := a.x.mul(b.y).sub(a.y.mul(b.x))
	r.x, r.y, r.z = r.x.add(x), r.y.add(y), r.z.add(z)
}

// setCrossSum sets r to a x b + c x d + e. r must not be an argument.
func (r *vec3W) setCrossSum(a, b, c, d, e *vec3W) {
	r.x = a.y.mul(b.z).sub(a.z.mul(b.y)).add(c.y.mul(d.z).sub(c.z.mul(d.y))).add(e.x)
	r.y = a.z.mul(b.x).sub(a.x.mul(b.z)).add(c.z.mul(d.x).sub(c.x.mul(d.z))).add(e.y)
	r.z = a.x.mul(b.y).sub(a.y.mul(b.x)).add(c.x.mul(d.y).sub(c.y.mul(d.x))).add(e.z)
}

// setInvRotate sets r to a rotated by the inverse of q. r must not be a.
func (r *vec3W) setInvRotate(q *quatW, a *vec3W) {
	var t vec3W
	t.setCross(&q.v, a)
	t.addTo(&t)
	*r = *a
	r.subScaled(&t, q.s)
	r.addCross(&q.v, &t)
}

// setMul sets r to m * a. The sum starts at the last term, unlike in MulMV.
func (r *vec3W) setMul(m *symMat3W, a *vec3W) {
	x := m.xx.mul(a.x).add(m.xy.mul(a.y).add(m.xz.mul(a.z)))
	y := m.xy.mul(a.x).add(m.yy.mul(a.y).add(m.yz.mul(a.z)))
	z := m.xz.mul(a.x).add(m.yz.mul(a.y).add(m.zz.mul(a.z)))
	r.x, r.y, r.z = x, y, z
}

// addMul adds m * a to r, and subMul subtracts it. r must not be a.
func (r *vec3W) addMul(m *symMat3W, a *vec3W) {
	r.x = r.x.add(m.xx.mul(a.x).add(m.xy.mul(a.y).add(m.xz.mul(a.z))))
	r.y = r.y.add(m.xy.mul(a.x).add(m.yy.mul(a.y).add(m.yz.mul(a.z))))
	r.z = r.z.add(m.xz.mul(a.x).add(m.yz.mul(a.y).add(m.zz.mul(a.z))))
}

func (r *vec3W) subMul(m *symMat3W, a *vec3W) {
	r.x = r.x.sub(m.xx.mul(a.x).add(m.xy.mul(a.y).add(m.xz.mul(a.z))))
	r.y = r.y.sub(m.xy.mul(a.x).add(m.yy.mul(a.y).add(m.yz.mul(a.z))))
	r.z = r.z.sub(m.xz.mul(a.x).add(m.yz.mul(a.y).add(m.zz.mul(a.z))))
}
