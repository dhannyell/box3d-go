//go:build box3d_simd && goexperiment.simd && go1.27 && amd64

package b3

import (
	"math"
	"unsafe"
)

// setTurn sets the matrix to the rotation from old to q. It has the operation
// order of MulQuat and MakeMatrixFromQuat.
func (m *matrixW) setTurn(q, old *quatW) {
	ax, ay, az, as := q.v.x, q.v.y, q.v.z, q.s
	bx, by, bz, bs := old.v.x.neg(), old.v.y.neg(), old.v.z.neg(), old.s
	x := crossW(ay, bz, az, by).add(as.mul(bx)).add(bs.mul(ax))
	y := crossW(az, bx, ax, bz).add(as.mul(by)).add(bs.mul(ay))
	z := crossW(ax, by, ay, bx).add(as.mul(bz)).add(bs.mul(az))
	s := as.mul(bs).sub(dot3W(ax, bx, ay, by, az, bz))

	one, two := oneW(), twoW()
	xx, yy, zz := x.mul(x), y.mul(y), z.mul(z)
	m.xx = one.sub(two.mul(yy.add(zz)))
	m.yy = one.sub(two.mul(xx.add(zz)))
	m.zz = one.sub(two.mul(xx.add(yy)))
	xy, zs := x.mul(y), z.mul(s)
	m.xy, m.yx = two.mul(xy.add(zs)), two.mul(xy.sub(zs))
	xz, ys := x.mul(z), y.mul(s)
	m.xz, m.zx = two.mul(xz.sub(ys)), two.mul(xz.add(ys))
	yz, xs := y.mul(z), x.mul(s)
	m.yz, m.zy = two.mul(yz.add(xs)), two.mul(yz.sub(xs))
}

// prepareRecycledContacts does the work of contact.prepareRecycledContact for
// all the lanes at once. The caller clears the upper halves.
func (context *stepContext) prepareRecycledContacts(contacts *[laneCount]*contact) {
	var (
		recycled     [laneCount]*contact
		simsA, simsB [laneCount]*bodySim
		count        int
	)
	for lane, c := range contacts {
		recycled[lane], simsA[lane], simsB[lane] = &zeroContact, &zeroSim, &zeroSim
		if c.flags&simRecycled != 0 {
			c.flags &^= simRecycled
			recycled[lane] = c
			simsA[lane], simsB[lane] = context.encodedSim(c.encodedBodySimA), context.encodedSim(c.encodedBodySimB)
			count = max(count, len(c.manifolds))
		}
	}
	if count == 0 {
		return
	}

	const rotation = unsafe.Offsetof(bodySim{}.transform) + unsafe.Offsetof(WorldTransform{}.Q)
	var q, old quatW
	var turnA, turnB matrixW
	var centerA, offset vec3W
	c, a, b := pointers(&recycled), pointers(&simsA), pointers(&simsB)
	q.gather(a, rotation)
	old.gather(c, unsafe.Offsetof(contact{}.cachedRotationA))
	turnA.setTurn(&q, &old)
	q.gather(b, rotation)
	old.gather(c, unsafe.Offsetof(contact{}.cachedRotationB))
	turnB.setTurn(&q, &old)
	centerA.gather(a, unsafe.Offsetof(bodySim{}.center))
	offset.gather(b, unsafe.Offsetof(bodySim{}.center))
	offset.subFrom(&centerA)

	for i := range count {
		var manifolds [laneCount]*Manifold
		pointCount := 0
		for lane, c := range &recycled {
			manifolds[lane] = &zeroManifold
			if i < len(c.manifolds) {
				manifolds[lane] = &c.manifolds[i]
				pointCount = max(pointCount, c.manifolds[i].PointCount)
			}
		}
		turnPoints(&manifolds, pointCount, &turnA, &turnB, &offset)
	}
}

// turnPoints measures the separation of the points of one manifold of each lane.
func turnPoints(manifolds *[laneCount]*Manifold, pointCount int, turnA, turnB *matrixW, offset *vec3W) {
	var normal, rA, rB vec3W
	var separations [laneCount]uint32
	p := pointers(manifolds)
	normal.gather(p, unsafe.Offsetof(Manifold{}.Normal))
	for j := range pointCount {
		point := unsafe.Offsetof(Manifold{}.Points) + uintptr(j)*unsafe.Sizeof(ManifoldPoint{})
		rA.gather(p, point+unsafe.Offsetof(ManifoldPoint{}.AnchorA))
		rB.gather(p, point+unsafe.Offsetof(ManifoldPoint{}.AnchorB))
		base := gatherFloat(p, point+unsafe.Offsetof(ManifoldPoint{}.baseSeparation))

		ax, ay, az := rA.x, rA.y, rA.z
		bx, by, bz := rB.x, rB.y, rB.z
		a, b := turnA, turnB
		x := offset.x.add(dot3W(b.xx, bx, b.yx, by, b.zx, bz).sub(dot3W(a.xx, ax, a.yx, ay, a.zx, az)))
		y := offset.y.add(dot3W(b.xy, bx, b.yy, by, b.zy, bz).sub(dot3W(a.xy, ax, a.yy, ay, a.zy, az)))
		z := offset.z.add(dot3W(b.xz, bx, b.yz, by, b.zz, bz).sub(dot3W(a.xz, ax, a.yz, ay, a.zz, az)))
		base.add(dot3W(x, normal.x, y, normal.y, z, normal.z)).v.ToBits().StoreArray(&separations)

		for lane, manifold := range manifolds {
			if j < manifold.PointCount {
				p := &manifold.Points[j]
				p.Separation = math.Float32frombits(separations[lane])
				p.NormalVelocity = 0
				p.Persisted = true
			}
		}
	}
}
