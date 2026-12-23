//go:build box3d_simd && goexperiment.simd && go1.27 && amd64

package b3

import (
	"math"
	"simd/archsimd"
	"unsafe"
)

const laneCount = 8

// The vector instructions of the lanes need AVX2.
func init() {
	if !archsimd.X86.AVX2() {
		panic("b3: the box3d_simd tag needs a CPU with AVX2")
	}
	constants.one, constants.two, constants.half = splatW(1), splatW(2), splatW(0.5)
	constants.tiny, constants.epsilon = splatW(scalarTiny), splatW(scalarEpsilon)
	constants.speculative = splatW(1 / SpeculativeDistance)
	constants.minFriction = splatW(minFrictionWeight)
	constants.toi = splatW(toiRigidSeparationLimit)
	constants.sign = floatW{archsimd.BroadcastUint32x8(1 << 31).BitsToFloat32()}
	for i := range constants.index {
		constants.index[i] = splatW(float32(i))
	}
	clearUpper()
}

// floatW holds one number for each of eight contacts, in one vector register.
// Each operation works on each lane alone, so the results are the same bits as
// the scalar form.
type floatW struct {
	v archsimd.Float32x8
}

// maskW holds true or false for each lane.
type maskW struct {
	m archsimd.Mask32x8
}

// makeW builds the vector in registers. An array in memory is slow here: the
// processor waits for the small stores before it can do the wide load. The
// numbers are the bits of floats, because a scalar float load is a legacy
// instruction. See clearUpper.
func makeW(a, b, c, d, e, f, g, h uint32) floatW {
	var out archsimd.Uint32x8
	return floatW{out.SetLo(make4(a, b, c, d)).SetHi(make4(e, f, g, h)).BitsToFloat32()}
}

func make4(a, b, c, d uint32) archsimd.Uint32x4 {
	var out archsimd.Uint32x4
	return out.SetElem(0, a).SetElem(1, b).SetElem(2, c).SetElem(3, d)
}

func splatW(a float32) floatW {
	return floatW{archsimd.BroadcastUint32x8(math.Float32bits(a)).BitsToFloat32()}
}

// splatAt returns the number in every lane. It takes a pointer, because a scalar
// float load is a legacy instruction.
func splatAt(a *float32) floatW {
	return floatW{archsimd.BroadcastUint32x8(*(*uint32)(unsafe.Pointer(a))).BitsToFloat32()}
}

func fromLanes(a *[laneCount]float32) floatW {
	b := (*[laneCount]uint32)(unsafe.Pointer(a))
	return makeW(b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7])
}

func (a floatW) store(out *[laneCount]float32) { a.v.StoreArray(out) }

// clearUpper clears the upper halves of the vector registers. Go uses legacy
// instructions for a float32, and each one is slow while these halves hold
// data. Go does not clear them by itself, so each stage does it at the end.
func clearUpper() { archsimd.ClearAVXUpperBits() }

// neg flips the sign bit, so that a zero changes its sign too.
func (a floatW) neg() floatW {
	return floatW{a.v.ToBits().Xor(constants.sign.v.ToBits()).BitsToFloat32()}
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
func (a floatW) where(mask maskW) floatW { return floatW{a.v.IfElse(mask.m, archsimd.Float32x8{})} }

// isZero reports whether every lane is zero.
func (a floatW) isZero() bool { return a.v.Equal(archsimd.Float32x8{}).ToBits() == 0xFF }

// constants holds the constants of the solver as vectors. A new vector for each
// use costs more than a load.
var constants struct {
	one, two, half, tiny, epsilon floatW
	speculative, minFriction, toi floatW
	sign                          floatW
	index                         [MaxManifoldPoints]floatW
}

func oneW() floatW { return constants.one }

func twoW() floatW { return constants.two }

func halfW() floatW { return constants.half }

func tinyW() floatW { return constants.tiny }

func epsilonW() floatW { return constants.epsilon }

func speculativeW() floatW { return constants.speculative }

func minFrictionW() floatW { return constants.minFriction }

func toiW() floatW { return constants.toi }

func indexW(i int) floatW { return constants.index[i] }
