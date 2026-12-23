//go:build box3d_simd && goexperiment.simd && go1.27 && amd64

package b3

import (
	"math"
	"unsafe"
)

// setTurn sets the matrix to the rotation from old to q. It has the operation
// order of MulQuat and MakeMatrixFromQuat.
func (m *matrixW) setTurn(q, old *quatW) {
	ax, ay, az, as := q.v.x.v, q.v.y.v, q.v.z.v, q.s.v
	bx, by, bz, bs := old.v.x.neg().v, old.v.y.neg().v, old.v.z.neg().v, old.s.v
	x := crossV(ay, bz, az, by).Add(as.Mul(bx)).Add(bs.Mul(ax))
	y := crossV(az, bx, ax, bz).Add(as.Mul(by)).Add(bs.Mul(ay))
	z := crossV(ax, by, ay, bx).Add(as.Mul(bz)).Add(bs.Mul(az))
	s := as.Mul(bs).Sub(dot3V(ax, bx, ay, by, az, bz))

	one, two := constants.one.v, constants.two.v
	xx, yy, zz := x.Mul(x), y.Mul(y), z.Mul(z)
	m.xx.v = one.Sub(two.Mul(yy.Add(zz)))
	m.yy.v = one.Sub(two.Mul(xx.Add(zz)))
	m.zz.v = one.Sub(two.Mul(xx.Add(yy)))
	xy, zs := x.Mul(y), z.Mul(s)
	m.xy.v, m.yx.v = two.Mul(xy.Add(zs)), two.Mul(xy.Sub(zs))
	xz, ys := x.Mul(z), y.Mul(s)
	m.xz.v, m.zx.v = two.Mul(xz.Sub(ys)), two.Mul(xz.Add(ys))
	yz, xs := y.Mul(z), x.Mul(s)
	m.yz.v, m.zy.v = two.Mul(yz.Add(xs)), two.Mul(yz.Sub(xs))
}

// recycleW does the work of contact.prepareRecycledContact for all the lanes. It
// updates each point when the prepare loads it.
type recycleW struct {
	turnA, turnB matrixW
	offset       vec3W

	// lanes selects the recycled contacts, and so does recycled.
	lanes    maskW
	recycled [laneCount]bool
	any      bool
}

func (r *recycleW) load(context *stepContext, contacts *[laneCount]*contact) {
	var (
		cached       [laneCount]*contact
		simsA, simsB [laneCount]*bodySim
		lanes        [laneCount]float32
	)
	for lane, c := range contacts {
		cached[lane], simsA[lane], simsB[lane] = &zeroContact, &zeroSim, &zeroSim
		if c.flags&simRecycled != 0 {
			c.flags &^= simRecycled
			cached[lane] = c
			simsA[lane], simsB[lane] = context.encodedSim(c.encodedBodySimA), context.encodedSim(c.encodedBodySimB)
			r.recycled[lane], r.any = true, true
			lanes[lane] = 1
		}
	}
	if !r.any {
		return
	}
	r.lanes = fromLanes(&lanes).greater(floatW{})

	const rotation = unsafe.Offsetof(bodySim{}.transform) + unsafe.Offsetof(WorldTransform{}.Q)
	var q, old quatW
	var centerA vec3W
	c, a, b := pointers(&cached), pointers(&simsA), pointers(&simsB)
	q.gather(a, rotation)
	old.gather(c, unsafe.Offsetof(contact{}.cachedRotationA))
	r.turnA.setTurn(&q, &old)
	q.gather(b, rotation)
	old.gather(c, unsafe.Offsetof(contact{}.cachedRotationB))
	r.turnB.setTurn(&q, &old)
	centerA.gather(a, unsafe.Offsetof(bodySim{}.center))
	r.offset.gather(b, unsafe.Offsetof(bodySim{}.center))
	r.offset.subFrom(&centerA)
}

// update measures the separation of point i of the recycled contacts. It also
// writes the result to the manifolds, for the application.
func (r *recycleW) update(point *manifoldPointW, normal *vec3W, manifolds *[laneCount]*Manifold, i int) {
	base := gatherFloat(pointers(manifolds), unsafe.Offsetof(Manifold{}.Points)+
		uintptr(i)*unsafe.Sizeof(ManifoldPoint{})+unsafe.Offsetof(ManifoldPoint{}.baseSeparation))
	ax, ay, az := point.anchorA.x.v, point.anchorA.y.v, point.anchorA.z.v
	bx, by, bz := point.anchorB.x.v, point.anchorB.y.v, point.anchorB.z.v
	a, b := &r.turnA, &r.turnB
	x := r.offset.x.v.Add(dot3V(b.xx.v, bx, b.yx.v, by, b.zx.v, bz).Sub(dot3V(a.xx.v, ax, a.yx.v, ay, a.zx.v, az)))
	y := r.offset.y.v.Add(dot3V(b.xy.v, bx, b.yy.v, by, b.zy.v, bz).Sub(dot3V(a.xy.v, ax, a.yy.v, ay, a.zy.v, az)))
	z := r.offset.z.v.Add(dot3V(b.xz.v, bx, b.yz.v, by, b.zz.v, bz).Sub(dot3V(a.xz.v, ax, a.yz.v, ay, a.zz.v, az)))
	separation := base.v.Add(dot3V(x, normal.x.v, y, normal.y.v, z, normal.z.v))
	point.separation = point.separation.blend(floatW{separation}, r.lanes)

	var separations [laneCount]uint32
	separation.ToBits().StoreArray(&separations)
	for lane, manifold := range manifolds {
		if r.recycled[lane] && i < manifold.PointCount {
			p := &manifold.Points[i]
			p.Separation = math.Float32frombits(separations[lane])
			p.NormalVelocity = 0
			p.Persisted = true
		}
	}
}
