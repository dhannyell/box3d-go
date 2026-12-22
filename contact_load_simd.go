//go:build box3d_simd && goexperiment.simd && go1.27 && amd64

package b3

import (
	"math"
	"simd/archsimd"
	"unsafe"
)

// This file moves the data between the structs of the world and the lanes. It
// loads 16 or 32 bytes at once, so it also reads the fields behind a vector.
// Each of these loads stays inside its struct.

// lanePointers holds the address of one struct for each lane.
type lanePointers = [laneCount]unsafe.Pointer

func pointers[T any](s *[laneCount]*T) *lanePointers { return (*lanePointers)(unsafe.Pointer(s)) }

// gatherFloat loads the float at the offset in each struct.
func gatherFloat(s *lanePointers, offset uintptr) floatW {
	return makeW(
		*(*uint32)(unsafe.Add(s[0], offset)), *(*uint32)(unsafe.Add(s[1], offset)),
		*(*uint32)(unsafe.Add(s[2], offset)), *(*uint32)(unsafe.Add(s[3], offset)),
		*(*uint32)(unsafe.Add(s[4], offset)), *(*uint32)(unsafe.Add(s[5], offset)),
		*(*uint32)(unsafe.Add(s[6], offset)), *(*uint32)(unsafe.Add(s[7], offset)),
	)
}

func load4(p unsafe.Pointer, offset uintptr) archsimd.Uint32x4 {
	return archsimd.LoadUint32x4Array((*[4]uint32)(unsafe.Add(p, offset)))
}

func load8(p unsafe.Pointer, offset uintptr) archsimd.Uint32x8 {
	return archsimd.LoadUint32x8Array((*[8]uint32)(unsafe.Add(p, offset)))
}

// gather loads the Vec3 at the offset in each struct. It reads four bytes more.
func (r *vec3W) gather(s *lanePointers, offset uintptr) {
	var zero archsimd.Uint32x8
	ae := zero.SetLo(load4(s[0], offset)).SetHi(load4(s[4], offset))
	bf := zero.SetLo(load4(s[1], offset)).SetHi(load4(s[5], offset))
	cg := zero.SetLo(load4(s[2], offset)).SetHi(load4(s[6], offset))
	dh := zero.SetLo(load4(s[3], offset)).SetHi(load4(s[7], offset))
	lo, hi := ae.InterleaveLoGrouped(bf).ReshapeToUint64s(), cg.InterleaveLoGrouped(dh).ReshapeToUint64s()
	r.x.v = lo.InterleaveLoGrouped(hi).ReshapeToUint32s().BitsToFloat32()
	r.y.v = lo.InterleaveHiGrouped(hi).ReshapeToUint32s().BitsToFloat32()
	lo, hi = ae.InterleaveHiGrouped(bf).ReshapeToUint64s(), cg.InterleaveHiGrouped(dh).ReshapeToUint64s()
	r.z.v = lo.InterleaveLoGrouped(hi).ReshapeToUint32s().BitsToFloat32()
}

// lowHalves joins the low halves of a and b, and highHalves the high ones.
func lowHalves(a, b archsimd.Uint64x4) floatW {
	return floatW{a.ConcatPermute128Scalars(0, 2, b).ReshapeToUint32s().BitsToFloat32()}
}

func highHalves(a, b archsimd.Uint64x4) floatW {
	return floatW{a.ConcatPermute128Scalars(1, 3, b).ReshapeToUint32s().BitsToFloat32()}
}

// gatherPair loads the eight floats at the offset in each struct: a Vec3, a
// field that it skips, another Vec3 and a float.
func gatherPair(s *lanePointers, offset uintptr, first, second *vec3W, last *floatW) {
	a, b, c, d := load8(s[0], offset), load8(s[1], offset), load8(s[2], offset), load8(s[3], offset)
	e, f, g, h := load8(s[4], offset), load8(s[5], offset), load8(s[6], offset), load8(s[7], offset)
	ab, cd := a.InterleaveLoGrouped(b).ReshapeToUint64s(), c.InterleaveLoGrouped(d).ReshapeToUint64s()
	ef, gh := e.InterleaveLoGrouped(f).ReshapeToUint64s(), g.InterleaveLoGrouped(h).ReshapeToUint64s()
	x0, x1 := ab.InterleaveLoGrouped(cd), ef.InterleaveLoGrouped(gh)
	y0, y1 := ab.InterleaveHiGrouped(cd), ef.InterleaveHiGrouped(gh)
	ab, cd = a.InterleaveHiGrouped(b).ReshapeToUint64s(), c.InterleaveHiGrouped(d).ReshapeToUint64s()
	ef, gh = e.InterleaveHiGrouped(f).ReshapeToUint64s(), g.InterleaveHiGrouped(h).ReshapeToUint64s()
	z0, z1 := ab.InterleaveLoGrouped(cd), ef.InterleaveLoGrouped(gh)
	w0, w1 := ab.InterleaveHiGrouped(cd), ef.InterleaveHiGrouped(gh)
	first.x, second.x = lowHalves(x0, x1), highHalves(x0, x1)
	first.y, second.y = lowHalves(y0, y1), highHalves(y0, y1)
	first.z, second.z = lowHalves(z0, z1), highHalves(z0, z1)
	*last = highHalves(w0, w1)
}

func (r *bodyStateW) gatherVelocities(s *[laneCount]*bodyState) {
	var padding floatW
	gatherPair(pointers(s), unsafe.Offsetof(bodyState{}.linearVelocity), &r.v, &r.w, &padding)
}

func (r *bodyStateW) gatherMotion(s *[laneCount]*bodyState) {
	gatherPair(pointers(s), unsafe.Offsetof(bodyState{}.deltaPosition), &r.dp, &r.dq.v, &r.dq.s)
}

// rows turns the lanes of a vector into rows of x, y, z and zero. Row i holds
// lane i in its low half, and lane i+4 in its high half.
func rows(a *vec3W) (r0, r1, r2, r3 archsimd.Uint64x4) {
	var zero archsimd.Uint32x8
	x, y, z := a.x.v.ToBits(), a.y.v.ToBits(), a.z.v.ToBits()
	xy, zw := x.InterleaveLoGrouped(y).ReshapeToUint64s(), z.InterleaveLoGrouped(zero).ReshapeToUint64s()
	r0, r1 = xy.InterleaveLoGrouped(zw), xy.InterleaveHiGrouped(zw)
	xy, zw = x.InterleaveHiGrouped(y).ReshapeToUint64s(), z.InterleaveHiGrouped(zero).ReshapeToUint64s()
	return r0, r1, xy.InterleaveLoGrouped(zw), xy.InterleaveHiGrouped(zw)
}

// scatter writes the velocities of each lane, and a zero in the padding.
func (r *bodyStateW) scatter(s *[laneCount]*bodyState) {
	v0, v1, v2, v3 := rows(&r.v)
	w0, w1, w2, w3 := rows(&r.w)
	lowHalves(v0, w0).store(velocities(s[0]))
	lowHalves(v1, w1).store(velocities(s[1]))
	lowHalves(v2, w2).store(velocities(s[2]))
	lowHalves(v3, w3).store(velocities(s[3]))
	highHalves(v0, w0).store(velocities(s[4]))
	highHalves(v1, w1).store(velocities(s[5]))
	highHalves(v2, w2).store(velocities(s[6]))
	highHalves(v3, w3).store(velocities(s[7]))
}

// velocities returns the two velocities of a body, with their padding.
func velocities(s *bodyState) *[8]float32 { return (*[8]float32)(unsafe.Pointer(&s.linearVelocity)) }

// gatherMass loads the inverse mass and the inverse inertia.
func gatherMass(s *[laneCount]*bodySim, invMass *floatW, invI *symMat3W) {
	const inertia = unsafe.Offsetof(bodySim{}.invInertiaWorld)
	p := pointers(s)
	*invMass = gatherFloat(p, unsafe.Offsetof(bodySim{}.invMass))

	// The matrix is symmetric. The second load starts at Cy.Y.
	var x, y vec3W
	x.gather(p, inertia)
	y.gather(p, inertia+unsafe.Offsetof(Mat3{}.Cy)+unsafe.Offsetof(Vec3{}.Y))
	invI.xx, invI.xy, invI.xz = x.x, x.y, x.z
	invI.yy, invI.yz = y.x, y.y
	invI.zz = gatherFloat(p, inertia+unsafe.Offsetof(Mat3{}.Cz)+unsafe.Offsetof(Vec3{}.Z))
}

func (r *surfaceW) gatherSurface(s *[laneCount]*contact) {
	p := pointers(s)
	r.friction = gatherFloat(p, unsafe.Offsetof(contact{}.friction))
	r.restitution = gatherFloat(p, unsafe.Offsetof(contact{}.restitution))
	r.rollingResistance = gatherFloat(p, unsafe.Offsetof(contact{}.rollingResistance))
	r.tangentVelocity.gather(p, unsafe.Offsetof(contact{}.tangentVelocity))
}

// countBits holds the bits of each point count as a float. A conversion of an
// integer is a legacy instruction, which is slow between the vectors.
var countBits [MaxManifoldPoints + 1]uint32

func init() {
	for i := range countBits {
		countBits[i] = math.Float32bits(float32(i))
	}
}

func (r *manifoldW) gather(s *[laneCount]*Manifold) {
	p := pointers(s)
	r.normal.gather(p, unsafe.Offsetof(Manifold{}.Normal))
	r.friction.gather(p, unsafe.Offsetof(Manifold{}.FrictionImpulse))
	r.rolling.gather(p, unsafe.Offsetof(Manifold{}.RollingImpulse))
	r.twist = gatherFloat(p, unsafe.Offsetof(Manifold{}.TwistImpulse))
	r.pointCounts = makeW(
		countBits[s[0].PointCount], countBits[s[1].PointCount], countBits[s[2].PointCount], countBits[s[3].PointCount],
		countBits[s[4].PointCount], countBits[s[5].PointCount], countBits[s[6].PointCount], countBits[s[7].PointCount],
	)
}

// gather loads point i of each manifold.
func (r *manifoldPointW) gather(s *[laneCount]*Manifold, i int) {
	p := pointers(s)
	point := unsafe.Offsetof(Manifold{}.Points) + uintptr(i)*unsafe.Sizeof(ManifoldPoint{})
	r.anchorA.gather(p, point+unsafe.Offsetof(ManifoldPoint{}.AnchorA))
	r.anchorB.gather(p, point+unsafe.Offsetof(ManifoldPoint{}.AnchorB))
	r.separation = gatherFloat(p, point+unsafe.Offsetof(ManifoldPoint{}.Separation))
	r.normalImpulse = gatherFloat(p, point+unsafe.Offsetof(ManifoldPoint{}.NormalImpulse))
}
