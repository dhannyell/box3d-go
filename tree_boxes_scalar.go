//go:build !(box3d_simd && goexperiment.simd && go1.27 && amd64)

package b3

// overlapChildren tests two siblings against two others. The bit 2*i+j is set
// if a[i] and b[j] overlap.
func overlapChildren(a, b *[2]treeNode) uint32 {
	return overlapSiblings(&a[0], b) | overlapSiblings(&a[1], b)<<2
}

// overlapSiblings sets the bit i if the leaf and b[i] overlap.
func overlapSiblings(leaf *treeNode, b *[2]treeNode) uint32 {
	var hits uint32
	if boxesOverlap(&leaf.aabb, &b[0].aabb) {
		hits = 1
	}
	if boxesOverlap(&leaf.aabb, &b[1].aabb) {
		hits |= 2
	}
	return hits
}

// enclose gives the node the box around two siblings.
func (n *treeNode) enclose(children *[2]treeNode) {
	n.aabb = AABBUnion(children[0].aabb, children[1].aabb)
}

// centerBounds finds the smallest and the largest number of each axis. New
// limits are rare, so the processor predicts these branches well.
func centerBounds(centers []treeCenter, lower, upper *treeCenter) {
	lowerX, lowerY, lowerZ := centers[0][0], centers[0][1], centers[0][2]
	upperX, upperY, upperZ := lowerX, lowerY, lowerZ
	for i := range centers {
		c := &centers[i]
		if x := c[0]; x < lowerX {
			lowerX = x
		} else if x > upperX {
			upperX = x
		}
		if y := c[1]; y < lowerY {
			lowerY = y
		} else if y > upperY {
			upperY = y
		}
		if z := c[2]; z < lowerZ {
			lowerZ = z
		} else if z > upperZ {
			upperZ = z
		}
	}
	*lower = treeCenter{lowerX, lowerY, lowerZ}
	*upper = treeCenter{upperX, upperY, upperZ}
}
