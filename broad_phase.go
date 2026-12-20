package b3

import "slices"

// A proxy key is the proxy id of a shape and, in the low bits, the body type.
// The type selects the tree.
const (
	proxyTypeBits = 2
	proxyTypeMask = 1<<proxyTypeBits - 1
)

// broadPhase finds the shapes that are close to each other.
type broadPhase struct {
	// trees has one tree for each body type, with the fat boxes of the shapes.
	trees [BodyTypeCount]DynamicTree

	// What updatePairs uses. The memory stays for the next step.
	pairKeys  []uint64
	pairStack []nodePair
	nodeStack []int
}

// nodePair holds the first child of two nodes, whose children to compare.
type nodePair struct{ a, b int }

func (w *world) createShapeProxy(s *shape, proxyType BodyType, transform WorldTransform, forcePairCreation bool) {
	w.updateShapeAABBs(s, transform, proxyType)

	// A static shape finds no pairs of its own, unless the caller asks.
	moved := proxyType != StaticBody || forcePairCreation
	proxyId := w.broadPhase.trees[proxyType].createProxy(w.fatAABBs[s.id], s.filter.CategoryBits, uint64(s.id), moved)
	s.proxyKey = proxyId<<proxyTypeBits | int(proxyType)
}

// shapeProxy returns the tree and the proxy id of a shape.
func (bp *broadPhase) shapeProxy(s *shape) (*DynamicTree, int) {
	return &bp.trees[s.proxyKey&proxyTypeMask], s.proxyKey >> proxyTypeBits
}

func (bp *broadPhase) destroyShapeProxy(s *shape) {
	if s.proxyKey != nullIndex {
		tree, proxyId := bp.shapeProxy(s)
		tree.DestroyProxy(proxyId)
		s.proxyKey = nullIndex
	}
}

// updatePairs creates a contact for each new pair of shapes whose fat boxes
// overlap. Only a pair with a box that moved can be new.
func (w *world) updatePairs() {
	bp := &w.broadPhase
	static, kinematic, dynamic := &bp.trees[StaticBody], &bp.trees[KinematicBody], &bp.trees[DynamicBody]
	if !static.hasMoved() && !kinematic.needsRebuild() && !dynamic.needsRebuild() {
		return
	}

	bp.pairKeys = bp.pairKeys[:0]
	w.collideTrees(dynamic.nodes, static.nodes, rootNode, rootNode)
	w.collideTrees(dynamic.nodes, kinematic.nodes, rootNode, rootNode)
	for pair := 2; pair < len(dynamic.nodes); pair += 2 {
		w.collideTrees(dynamic.nodes, dynamic.nodes, pair, pair+1)
	}

	// The order of the contacts must not depend on the shape of the trees.
	slices.Sort(bp.pairKeys)
	for _, key := range bp.pairKeys {
		shapeIdA, shapeIdB, childIndex := splitPairKey(key)
		w.createContact(&w.shapes[shapeIdA], &w.shapes[shapeIdB], childIndex)
	}

	static.clearMoved(rootNode)
	kinematic.Rebuild(false)
	dynamic.Rebuild(false)
}

// testNodes reports whether one of two nodes moved and they overlap.
func testNodes(a, b *treeNode) bool {
	return (a.flagIndex|b.flagIndex)&movedNode != 0 && boxesOverlap(&a.aabb, &b.aabb)
}

// collideTrees finds the pairs between two subtrees, and none inside one of
// them. Both can be in the same tree. A call for each pair of siblings finds
// every pair of a tree once. For the tree A(B(D, E), C(F, G)):
//
//   - B against C finds DF, DG, EF and EG;
//   - D against E finds DE, and F against G finds FG.
//
// This costs less than a query for each proxy that moved. See Ericson,
// Real-Time Collision Detection, section 6.3.2.
func (w *world) collideTrees(nodesA, nodesB []treeNode, rootA, rootB int) {
	stack := w.collideNodes(nodesA, nodesB, rootA, rootB, w.broadPhase.pairStack[:0])
	for len(stack) > 0 {
		pair := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		for i := range 2 {
			for j := range 2 {
				stack = w.collideNodes(nodesA, nodesB, pair.a+i, pair.b+j, stack)
			}
		}
	}
	w.broadPhase.pairStack = stack
}

func (w *world) collideNodes(nodesA, nodesB []treeNode, indexA, indexB int, stack []nodePair) []nodePair {
	a, b := &nodesA[indexA], &nodesB[indexB]
	if !testNodes(a, b) {
		return stack
	}
	switch {
	case a.isLeaf() && b.isLeaf():
		w.addPair(a, b)
	case a.isLeaf():
		w.collideLeaf(a, nodesB, b.index())
	case b.isLeaf():
		w.collideLeaf(b, nodesA, a.index())
	default:
		stack = append(stack, nodePair{a: a.index(), b: b.index()})
	}
	return stack
}

// collideLeaf finds the pairs of one leaf and the nodes below a pair.
func (w *world) collideLeaf(leaf *treeNode, nodes []treeNode, pair int) {
	stack := append(w.broadPhase.nodeStack[:0], pair)
	for len(stack) > 0 {
		pair = stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		for i := pair; i < pair+2; i++ {
			node := &nodes[i]
			if !testNodes(leaf, node) {
				continue
			}
			if node.isLeaf() {
				w.addPair(leaf, node)
			} else {
				stack = append(stack, node.index())
			}
		}
	}
	w.broadPhase.nodeStack = stack
}

// addPair keeps the pair of two leaves, if it needs a new contact.
func (w *world) addPair(a, b *treeNode) {
	shapeIdA, shapeIdB := int(a.heightOrShape), int(b.heightOrShape)
	if compound := &w.shapes[shapeIdA]; compound.shapeType == CompoundShape {
		w.addChildPairs(compound, shapeIdB, &b.aabb)
		return
	}
	if compound := &w.shapes[shapeIdB]; compound.shapeType == CompoundShape {
		w.addChildPairs(compound, shapeIdA, &a.aabb)
		return
	}
	key := shapePairKey(shapeIdA, shapeIdB, 0)
	if !w.pairs.contains(key) && w.shouldCreatePair(min(shapeIdA, shapeIdB), max(shapeIdA, shapeIdB)) {
		w.broadPhase.pairKeys = append(w.broadPhase.pairKeys, key)
	}
}

// addChildPairs keeps one pair for each child that overlaps the box of the
// other shape. The filters see the two shapes only once.
func (w *world) addChildPairs(compound *shape, otherId int, box *AABB) {
	bp := &w.broadPhase
	count := len(bp.pairKeys)
	toCompound := InvertTransform(w.bodySim(&w.bodies[compound.bodyId]).transform)
	QueryCompound(compound.compound, AABBTransform(toCompound, *box), func(childIndex int) bool {
		if key := shapePairKey(compound.id, otherId, childIndex); !w.pairs.contains(key) {
			bp.pairKeys = append(bp.pairKeys, key)
		}
		return true
	})
	if len(bp.pairKeys) > count && !w.shouldCreatePair(compound.id, otherId) {
		bp.pairKeys = bp.pairKeys[:count]
	}
}

// shouldCreatePair applies the filters. One of the bodies is dynamic, because
// the search always starts in the dynamic tree.
func (w *world) shouldCreatePair(shapeIdA, shapeIdB int) bool {
	a, b := &w.shapes[shapeIdA], &w.shapes[shapeIdB]
	if a.bodyId == b.bodyId || a.sensorIndex != nullIndex || b.sensorIndex != nullIndex {
		return false
	}
	if !shouldShapesCollide(&a.filter, &b.filter) {
		return false
	}
	if !w.jointAllowsContact(&w.bodies[a.bodyId], &w.bodies[b.bodyId]) {
		return false
	}
	if w.customFilterCallback != nil && (a.flags|b.flags)&enableCustomFiltering != 0 {
		return w.customFilterCallback(w.makeShapeId(a), w.makeShapeId(b))
	}
	return true
}

func shouldShapesCollide(a, b *Filter) bool {
	if a.GroupIndex == b.GroupIndex && a.GroupIndex != 0 {
		return a.GroupIndex > 0
	}
	return a.MaskBits&b.CategoryBits != 0 && a.CategoryBits&b.MaskBits != 0
}
