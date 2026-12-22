//go:build box3d_simd && goexperiment.simd && go1.27 && amd64

package b3

import (
	"simd/archsimd"
	"unsafe"
)

// The vector instructions of this file need AVX2, for the broadcast of a register.
func init() {
	if !archsimd.X86.AVX2() {
		panic("b3: the box3d_simd tag needs a CPU with AVX2")
	}
}

// floatW holds one number for each of four contacts, in one vector register.
// Each operation works on each lane alone, so the results are the same bits as
// the scalar form.
type floatW struct {
	v archsimd.Float32x4
}

// maskW holds true or false for each lane.
type maskW struct {
	m archsimd.Mask32x4
}

// makeW builds the vector in registers. An array in memory is slow here: the
// processor waits for the four small stores before it can do the wide load.
func makeW(a, b, c, d float32) floatW {
	var zero archsimd.Float32x4
	ac := zero.SetElem(0, a).ToBits().InterleaveLo(zero.SetElem(0, c).ToBits())
	bd := zero.SetElem(0, b).ToBits().InterleaveLo(zero.SetElem(0, d).ToBits())
	return floatW{ac.InterleaveLo(bd).BitsToFloat32()}
}

func splatW(a float32) floatW { return floatW{archsimd.BroadcastFloat32x4(a)} }

func (a floatW) lanes() [laneCount]float32 {
	var out [laneCount]float32
	a.v.StoreArray(&out)
	return out
}

// neg flips the sign bit, so that a zero changes its sign too.
func (a floatW) neg() floatW {
	return floatW{a.v.ToBits().Xor(archsimd.BroadcastUint32x4(1 << 31)).BitsToFloat32()}
}

func (a floatW) add(b floatW) floatW { return floatW{a.v.Add(b.v)} }

func (a floatW) sub(b floatW) floatW { return floatW{a.v.Sub(b.v)} }

func (a floatW) mul(b floatW) floatW { return floatW{a.v.Mul(b.v)} }

func (a floatW) div(b floatW) floatW { return floatW{a.v.Div(b.v)} }

func (a floatW) sqrt() floatW { return floatW{a.v.Sqrt()} }

func (a floatW) abs() floatW { return a.blend(a.neg(), a.less(floatW{})) }

// min returns the smaller number of each lane, and a on a tie. The vector
// instruction returns the other number on a tie, so it does not fit.
func (a floatW) min(b floatW) floatW { return floatW{b.v.IfElse(b.v.Less(a.v), a.v)} }

// max returns the larger number of each lane, and a on a tie.
func (a floatW) max(b floatW) floatW { return floatW{b.v.IfElse(a.v.Less(b.v), a.v)} }

func (a floatW) less(b floatW) maskW { return maskW{a.v.Less(b.v)} }

func (a floatW) greater(b floatW) maskW { return maskW{b.v.Less(a.v)} }

func (a maskW) and(b maskW) maskW { return maskW{a.m.And(b.m)} }

// blend returns b where the mask is true, and a elsewhere.
func (a floatW) blend(b floatW, mask maskW) floatW { return floatW{b.v.IfElse(mask.m, a.v)} }

// where returns a where the mask is true, and zero elsewhere.
func (a floatW) where(mask maskW) floatW { return floatW{a.v.IfElse(mask.m, archsimd.Float32x4{})} }

// isZero reports whether every lane is zero.
func (a floatW) isZero() bool { return a.v.Equal(archsimd.Float32x4{}).ToBits() == 0xF }

func (a vec3W) lanes() [laneCount]Vec3 {
	x, y, z := a.x.lanes(), a.y.lanes(), a.z.lanes()
	return [laneCount]Vec3{
		{X: x[0], Y: y[0], Z: z[0]},
		{X: x[1], Y: y[1], Z: z[1]},
		{X: x[2], Y: y[2], Z: z[2]},
		{X: x[3], Y: y[3], Z: z[3]},
	}
}

// wide returns the vector and the four bytes after it. Each vector of a
// bodyState has a field of four bytes behind it, so this stays in the struct.
func wide(a *Vec3) *[laneCount]float32 { return (*[laneCount]float32)(unsafe.Pointer(a)) }

// scatter writes the velocities of each lane, and a zero in the padding.
func (r *bodyStateW) scatter(a, b, c, d *bodyState) {
	r.v.scatter(&a.linearVelocity, &b.linearVelocity, &c.linearVelocity, &d.linearVelocity)
	r.w.scatter(&a.angularVelocity, &b.angularVelocity, &c.angularVelocity, &d.angularVelocity)
}

func (r *vec3W) scatter(a, b, c, d *Vec3) {
	var zero archsimd.Uint32x4
	x, y, z := r.x.v.ToBits(), r.y.v.ToBits(), r.z.v.ToBits()
	xy, zw := x.InterleaveLo(y).ReshapeToUint64s(), z.InterleaveLo(zero).ReshapeToUint64s()
	xy.InterleaveLo(zw).ReshapeToUint32s().BitsToFloat32().StoreArray(wide(a))
	xy.InterleaveHi(zw).ReshapeToUint32s().BitsToFloat32().StoreArray(wide(b))
	xy, zw = x.InterleaveHi(y).ReshapeToUint64s(), z.InterleaveHi(zero).ReshapeToUint64s()
	xy.InterleaveLo(zw).ReshapeToUint32s().BitsToFloat32().StoreArray(wide(c))
	xy.InterleaveHi(zw).ReshapeToUint32s().BitsToFloat32().StoreArray(wide(d))
}
