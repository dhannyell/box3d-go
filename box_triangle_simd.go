//go:build box3d_simd && goexperiment.simd && go1.27 && amd64

package b3

import (
	"simd/archsimd"
	"unsafe"
)

// loadVec3 fills the first three lanes. It reads only the bytes of the vector,
// because the last vertex of a mesh has nothing after it.
func loadVec3(a *Vec3) archsimd.Float32x4 {
	var v archsimd.Uint64x2
	v = v.SetElem(0, *(*uint64)(unsafe.Pointer(a)))
	return v.ReshapeToUint32s().SetElem(2, *(*uint32)(unsafe.Pointer(&a.Z))).BitsToFloat32()
}

// turned returns the lanes Y, Z, X.
func turned(a archsimd.Float32x4) archsimd.Float32x4 { return a.ConcatPermuteScalars(1, 2, 0, 3, a) }

func anyPositive(a archsimd.Float32x4) bool {
	return a.Greater(archsimd.Float32x4{}).ToBits()&7 != 0
}

// sumLanes adds the first three lanes from left to right, into the first lane.
func sumLanes(a archsimd.Float32x4) archsimd.Float32x4 {
	return a.Add(a.ConcatPermuteScalars(1, 1, 1, 1, a)).Add(a.ConcatPermuteScalars(2, 2, 2, 2, a))
}

// triangleEdge holds an edge and its turned form. The products below have the
// lanes Z, X, Y, and no step needs to turn them back.
type triangleEdge struct{ lanes, turned archsimd.Float32x4 }

func (e triangleEdge) absCross(a, turnedA archsimd.Float32x4) archsimd.Float32x4 {
	return e.lanes.Mul(turnedA).Sub(e.turned.Mul(a)).Abs()
}

// separation is positive in a lane if that axis keeps the edge off the box. The
// sum is the one of two corners, and other is another edge.
func (e triangleEdge) separation(sum archsimd.Float32x4, other triangleEdge, extent, turnedExtent archsimd.Float32x4) archsimd.Float32x4 {
	radius := e.lanes.Abs().Mul(turnedExtent).Add(e.turned.Abs().Mul(extent))
	distance := e.absCross(sum, turned(sum)).Sub(e.absCross(other.lanes, other.turned))
	return distance.Sub(radius.Add(radius))
}

// boxOverlapsTriangle uses the separating axis test. The registers have 128
// bits, so it needs no clearUpper.
func boxOverlapsTriangle(boxCenter, boxExtent, a, b, c *Vec3) bool {
	center, extent := loadVec3(boxCenter), loadVec3(boxExtent)
	v1, v2, v3 := loadVec3(a).Sub(center), loadVec3(b).Sub(center), loadVec3(c).Sub(center)
	lower, upper := v1.Min(v2).Min(v3), v1.Max(v2).Max(v3)
	if lower.Greater(extent).Or(extent.Neg().Greater(upper)).ToBits()&7 != 0 {
		return false
	}

	d1, d2, d3 := v2.Sub(v1), v3.Sub(v2), v1.Sub(v3)
	edge1, edge2, edge3 := triangleEdge{d1, turned(d1)}, triangleEdge{d2, turned(d2)}, triangleEdge{d3, turned(d3)}
	normal := turned(edge1.lanes.Mul(edge2.turned).Sub(edge1.turned.Mul(edge2.lanes)))
	if sumLanes(normal.Mul(v1)).Abs().Greater(sumLanes(normal.Abs().Mul(extent))).ToBits()&1 != 0 {
		return false
	}

	turnedExtent := turned(extent)
	return !anyPositive(edge1.separation(v1.Add(v3), edge3, extent, turnedExtent)) &&
		!anyPositive(edge2.separation(v1.Add(v2), edge1, extent, turnedExtent)) &&
		!anyPositive(edge3.separation(v2.Add(v3), edge2, extent, turnedExtent))
}
