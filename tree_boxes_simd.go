//go:build box3d_simd && goexperiment.simd && go1.27 && amd64

package b3

import (
	"simd/archsimd"
	"unsafe"
)

// nodeBounds holds the two corners of a box. The fourth lane has no meaning.
// The registers have 128 bits, so the callers need no clearUpper.
type nodeBounds struct{ lower, upper archsimd.Float32x4 }

func loadBounds(n *treeNode) nodeBounds {
	p := unsafe.Pointer(n)
	return nodeBounds{
		lower: archsimd.LoadFloat32x4Array((*[4]float32)(p)),
		upper: archsimd.LoadFloat32x4Array((*[4]float32)(unsafe.Add(p, unsafe.Offsetof(n.aabb.UpperBound)))),
	}
}

// overlaps returns one if the boxes overlap, and zero if they do not.
func (a nodeBounds) overlaps(b nodeBounds) uint32 {
	axes := a.lower.LessEqual(b.upper).And(b.lower.LessEqual(a.upper)).ToBits() & 7
	return (uint32(axes) + 1) >> 3
}

// overlapChildren tests two siblings against two others. The bit 2*i+j is set
// if a[i] and b[j] overlap.
func overlapChildren(a, b *[2]treeNode) uint32 {
	a0, a1 := loadBounds(&a[0]), loadBounds(&a[1])
	b0, b1 := loadBounds(&b[0]), loadBounds(&b[1])
	return a0.overlaps(b0) | a0.overlaps(b1)<<1 | a1.overlaps(b0)<<2 | a1.overlaps(b1)<<3
}

// overlapSiblings sets the bit i if the leaf and b[i] overlap.
func overlapSiblings(leaf *treeNode, b *[2]treeNode) uint32 {
	a := loadBounds(leaf)
	return a.overlaps(loadBounds(&b[0])) | a.overlaps(loadBounds(&b[1]))<<1
}

// enclose gives the node the box around two siblings. Min and Max have no fixed
// order for the two zeros, so it selects the lanes like MinFloat and MaxFloat.
func (n *treeNode) enclose(children *[2]treeNode) {
	a, b := loadBounds(&children[0]), loadBounds(&children[1])
	flagIndex := n.flagIndex
	p := unsafe.Pointer(n)
	a.lower.IfElse(a.lower.Less(b.lower), b.lower).StoreArray((*[4]float32)(p))
	a.upper.IfElse(a.upper.Greater(b.upper), b.upper).StoreArray((*[4]float32)(unsafe.Add(p, unsafe.Offsetof(n.aabb.UpperBound))))
	// The last lane went over the flags.
	n.flagIndex = flagIndex
}

// centerBounds finds the smallest and the largest number of each axis.
func centerBounds(centers []treeCenter, lower, upper *treeCenter) {
	low := archsimd.LoadFloat32x4Array((*[4]float32)(&centers[0]))
	high := low
	for i := range centers {
		c := archsimd.LoadFloat32x4Array((*[4]float32)(&centers[i]))
		low, high = low.Min(c), high.Max(c)
	}
	low.StoreArray((*[4]float32)(lower))
	high.StoreArray((*[4]float32)(upper))
}
