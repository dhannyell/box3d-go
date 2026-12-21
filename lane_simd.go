//go:build box3d_simd && goexperiment.simd && amd64

package b3

import "simd/archsimd"

// The vector instructions of this file need AVX2, for the broadcast of a register.
func init() {
	if !archsimd.X86.AVX2() {
		panic("b3: the box3d_simd tag needs a CPU with AVX2")
	}
}

// floatW holds one number for each of four contacts, in one vector register.
// Each operation works on each lane alone, so the results are the same bits as
// the scalar form.
//
// A comparison returns a mask, with 1 for true and 0 for false.
type floatW struct {
	v archsimd.Float32x4
}

// makeW builds the vector in registers. An array in memory is slow here: the
// processor waits for the four small stores before it can do the wide load.
func makeW(a, b, c, d float32) floatW {
	var zero archsimd.Float32x4
	ac := zero.SetElem(0, a).AsInt32x4().InterleaveLo(zero.SetElem(0, c).AsInt32x4())
	bd := zero.SetElem(0, b).AsInt32x4().InterleaveLo(zero.SetElem(0, d).AsInt32x4())
	return floatW{ac.InterleaveLo(bd).AsFloat32x4()}
}

func splatW(a float32) floatW { return floatW{archsimd.BroadcastFloat32x4(a)} }

func (a floatW) lanes() [laneCount]float32 {
	var out [laneCount]float32
	a.v.Store(&out)
	return out
}

// neg multiplies by -1, so that a zero changes its sign too.
func (a floatW) neg() floatW { return floatW{a.v.Mul(archsimd.BroadcastFloat32x4(-1))} }

func (a floatW) add(b floatW) floatW { return floatW{a.v.Add(b.v)} }

func (a floatW) sub(b floatW) floatW { return floatW{a.v.Sub(b.v)} }

func (a floatW) mul(b floatW) floatW { return floatW{a.v.Mul(b.v)} }

func (a floatW) div(b floatW) floatW { return floatW{a.v.Div(b.v)} }

func (a floatW) sqrt() floatW { return floatW{a.v.Sqrt()} }

func (a floatW) abs() floatW { return a.blend(a.neg(), a.less(floatW{})) }

// min returns the smaller number of each lane, and a on a tie. The vector
// instruction returns the other number on a tie, so it does not fit.
func (a floatW) min(b floatW) floatW { return a.blend(b, b.less(a)) }

// max returns the larger number of each lane, and a on a tie.
func (a floatW) max(b floatW) floatW { return a.blend(b, a.less(b)) }

func (a floatW) less(b floatW) floatW {
	return floatW{archsimd.BroadcastFloat32x4(1).Merge(archsimd.Float32x4{}, a.v.Less(b.v))}
}

func (a floatW) greater(b floatW) floatW { return b.less(a) }

// and combines two masks.
func (a floatW) and(b floatW) floatW { return a.mul(b) }

// blend returns b where the mask is true, and a elsewhere.
func (a floatW) blend(b, mask floatW) floatW {
	return floatW{b.v.Merge(a.v, mask.v.NotEqual(archsimd.Float32x4{}))}
}

// where returns a where the mask is true, and zero elsewhere.
func (a floatW) where(mask floatW) floatW { return floatW{}.blend(a, mask) }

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

// scatter writes the vector of each lane.
func (r *vec3W) scatter(a, b, c, d *Vec3) {
	x, y, z := r.x.lanes(), r.y.lanes(), r.z.lanes()
	a.X, b.X, c.X, d.X = x[0], x[1], x[2], x[3]
	a.Y, b.Y, c.Y, d.Y = y[0], y[1], y[2], y[3]
	a.Z, b.Z, c.Z, d.Z = z[0], z[1], z[2], z[3]
}
