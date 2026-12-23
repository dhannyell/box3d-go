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

// gather loads the Quat at the offset in each struct.
func (r *quatW) gather(s *lanePointers, offset uintptr) {
	r.v.x, r.v.y, r.v.z, r.s = gatherFour(s[0], s[1], s[2], s[3], s[4], s[5], s[6], s[7], offset)
}

// gatherFour loads the four floats at the offset in each struct. A load into
// one half of a vector is cheaper than a shuffle between the halves.
func gatherFour(a, b, c, d, e, f, g, h unsafe.Pointer, offset uintptr) (r0, r1, r2, r3 floatW) {
	var zero archsimd.Uint32x8
	ae := zero.SetLo(load4(a, offset)).SetHi(load4(e, offset))
	bf := zero.SetLo(load4(b, offset)).SetHi(load4(f, offset))
	cg := zero.SetLo(load4(c, offset)).SetHi(load4(g, offset))
	dh := zero.SetLo(load4(d, offset)).SetHi(load4(h, offset))
	lo, hi := ae.InterleaveLoGrouped(bf).ReshapeToUint64s(), cg.InterleaveLoGrouped(dh).ReshapeToUint64s()
	r0.v = lo.InterleaveLoGrouped(hi).ReshapeToUint32s().BitsToFloat32()
	r1.v = lo.InterleaveHiGrouped(hi).ReshapeToUint32s().BitsToFloat32()
	lo, hi = ae.InterleaveHiGrouped(bf).ReshapeToUint64s(), cg.InterleaveHiGrouped(dh).ReshapeToUint64s()
	r2.v = lo.InterleaveLoGrouped(hi).ReshapeToUint32s().BitsToFloat32()
	r3.v = lo.InterleaveHiGrouped(hi).ReshapeToUint32s().BitsToFloat32()
	return r0, r1, r2, r3
}

// lowHalves joins the low halves of a and b, and highHalves the high ones.
func lowHalves(a, b archsimd.Uint64x4) floatW {
	return floatW{a.ConcatPermute128Scalars(0, 2, b).ReshapeToUint32s().BitsToFloat32()}
}

func highHalves(a, b archsimd.Uint64x4) floatW {
	return floatW{a.ConcatPermute128Scalars(1, 3, b).ReshapeToUint32s().BitsToFloat32()}
}

// transpose turns eight rows into eight columns. The rows and the columns go in
// registers.
func transpose(a, b, c, d, e, f, g, h archsimd.Uint32x8) (r0, r1, r2, r3, r4, r5, r6, r7 floatW) {
	ab, cd := a.InterleaveLoGrouped(b).ReshapeToUint64s(), c.InterleaveLoGrouped(d).ReshapeToUint64s()
	ef, gh := e.InterleaveLoGrouped(f).ReshapeToUint64s(), g.InterleaveLoGrouped(h).ReshapeToUint64s()
	lo, hi := ab.InterleaveLoGrouped(cd), ef.InterleaveLoGrouped(gh)
	r0, r4 = lowHalves(lo, hi), highHalves(lo, hi)
	lo, hi = ab.InterleaveHiGrouped(cd), ef.InterleaveHiGrouped(gh)
	r1, r5 = lowHalves(lo, hi), highHalves(lo, hi)
	ab, cd = a.InterleaveHiGrouped(b).ReshapeToUint64s(), c.InterleaveHiGrouped(d).ReshapeToUint64s()
	ef, gh = e.InterleaveHiGrouped(f).ReshapeToUint64s(), g.InterleaveHiGrouped(h).ReshapeToUint64s()
	lo, hi = ab.InterleaveLoGrouped(cd), ef.InterleaveLoGrouped(gh)
	r2, r6 = lowHalves(lo, hi), highHalves(lo, hi)
	lo, hi = ab.InterleaveHiGrouped(cd), ef.InterleaveHiGrouped(gh)
	r3, r7 = lowHalves(lo, hi), highHalves(lo, hi)
	return r0, r1, r2, r3, r4, r5, r6, r7
}

// gatherEight loads the eight floats at the offset in each struct.
func gatherEight(s *lanePointers, offset uintptr) (r0, r1, r2, r3, r4, r5, r6, r7 floatW) {
	return transpose(
		load8(s[0], offset), load8(s[1], offset), load8(s[2], offset), load8(s[3], offset),
		load8(s[4], offset), load8(s[5], offset), load8(s[6], offset), load8(s[7], offset),
	)
}

// statePointer gives the state of a body, or the identity for a static body.
func statePointer(states []bodyState, index int) unsafe.Pointer {
	if uint(index) < uint(len(states)) {
		return unsafe.Pointer(&states[index])
	}
	return unsafe.Pointer(&identityState)
}

func gatherBodies(states []bodyState, indices *[laneCount]int, out *bodyStateW) {
	const (
		linear   = unsafe.Offsetof(bodyState{}.linearVelocity)
		angular  = unsafe.Offsetof(bodyState{}.angularVelocity)
		position = unsafe.Offsetof(bodyState{}.deltaPosition)
		rotation = unsafe.Offsetof(bodyState{}.deltaRotation)
	)
	a, b := statePointer(states, indices[0]), statePointer(states, indices[1])
	c, d := statePointer(states, indices[2]), statePointer(states, indices[3])
	e, f := statePointer(states, indices[4]), statePointer(states, indices[5])
	g, h := statePointer(states, indices[6]), statePointer(states, indices[7])
	out.v.x, out.v.y, out.v.z, _ = gatherFour(a, b, c, d, e, f, g, h, linear)
	out.w.x, out.w.y, out.w.z, _ = gatherFour(a, b, c, d, e, f, g, h, angular)
	out.dp.x, out.dp.y, out.dp.z, _ = gatherFour(a, b, c, d, e, f, g, h, position)
	out.dq.v.x, out.dq.v.y, out.dq.v.z, out.dq.s = gatherFour(a, b, c, d, e, f, g, h, rotation)
}

// gatherVelocities loads only the velocities, for the stages that do not need
// the motion of the sub-step.
func gatherVelocities(states []bodyState, indices *[laneCount]int, out *bodyStateW) {
	const (
		linear  = unsafe.Offsetof(bodyState{}.linearVelocity)
		angular = unsafe.Offsetof(bodyState{}.angularVelocity)
	)
	a, b := statePointer(states, indices[0]), statePointer(states, indices[1])
	c, d := statePointer(states, indices[2]), statePointer(states, indices[3])
	e, f := statePointer(states, indices[4]), statePointer(states, indices[5])
	g, h := statePointer(states, indices[6]), statePointer(states, indices[7])
	out.v.x, out.v.y, out.v.z, _ = gatherFour(a, b, c, d, e, f, g, h, linear)
	out.w.x, out.w.y, out.w.z, _ = gatherFour(a, b, c, d, e, f, g, h, angular)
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

// scatterBodies writes the velocities, and a zero in the padding. It skips a
// body that is not dynamic, because workers can share it.
func scatterBodies(states []bodyState, indices *[laneCount]int, body *bodyStateW) {
	v0, v1, v2, v3 := rows(&body.v)
	w0, w1, w2, w3 := rows(&body.w)
	storeVelocities(states, indices[0], lowHalves(v0, w0))
	storeVelocities(states, indices[1], lowHalves(v1, w1))
	storeVelocities(states, indices[2], lowHalves(v2, w2))
	storeVelocities(states, indices[3], lowHalves(v3, w3))
	storeVelocities(states, indices[4], highHalves(v0, w0))
	storeVelocities(states, indices[5], highHalves(v1, w1))
	storeVelocities(states, indices[6], highHalves(v2, w2))
	storeVelocities(states, indices[7], highHalves(v3, w3))
}

func storeVelocities(states []bodyState, index int, row floatW) {
	if uint(index) < uint(len(states)) && states[index].flags&dynamicFlag != 0 {
		row.store((*[laneCount]float32)(unsafe.Pointer(&states[index].linearVelocity)))
	}
}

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
	const rolling = unsafe.Offsetof(Manifold{}.RollingImpulse)
	r.normal.x, r.normal.y, r.normal.z, r.twist, r.friction.x, r.friction.y, r.friction.z, r.rolling.x = gatherEight(
		p, unsafe.Offsetof(Manifold{}.Normal))
	r.rolling.y = gatherFloat(p, rolling+unsafe.Offsetof(Vec3{}.Y))
	r.rolling.z = gatherFloat(p, rolling+unsafe.Offsetof(Vec3{}.Z))
	r.pointCounts = makeW(
		countBits[s[0].PointCount], countBits[s[1].PointCount], countBits[s[2].PointCount], countBits[s[3].PointCount],
		countBits[s[4].PointCount], countBits[s[5].PointCount], countBits[s[6].PointCount], countBits[s[7].PointCount],
	)
}

// gather loads point i of each manifold.
func (r *manifoldPointW) gather(s *[laneCount]*Manifold, i int) {
	p := pointers(s)
	point := unsafe.Offsetof(Manifold{}.Points) + uintptr(i)*unsafe.Sizeof(ManifoldPoint{})
	r.anchorA.x, r.anchorA.y, r.anchorA.z, r.anchorB.x, r.anchorB.y, r.anchorB.z, r.separation, r.normalImpulse = gatherEight(
		p, point+unsafe.Offsetof(ManifoldPoint{}.AnchorA))
}
