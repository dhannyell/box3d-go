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
	pairKeys      []uint64
	crossSeeds    []nodePair
	staticSeeds   int
	movedSiblings []int

	// rebuildPending is set when the pairs need a rebuild of the trees.
	rebuildPending bool
}

// nodePair holds two node indices. On a stack, they are the first children
// of two nodes, whose children to compare.
type nodePair struct{ a, b int }

// pairScratch is the memory that one worker uses to find pairs.
type pairScratch struct {
	keys      []uint64
	pairStack []nodePair
	nodeStack []int
}

// crossSeedCount bounds the serial search that splits two trees into seeds.
const crossSeedCount = 64

// selfPairsMinRange is the smallest block of sibling pairs for one worker.
const selfPairsMinRange = 64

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
func (w *world) updatePairs(context *stepContext) {
	bp := &w.broadPhase
	static, kinematic, dynamic := &bp.trees[StaticBody], &bp.trees[KinematicBody], &bp.trees[DynamicBody]
	if !static.hasMoved() && !kinematic.needsRebuild() && !dynamic.needsRebuild() {
		return
	}

	workers := w.workerContexts[:w.executor.activeWorkerCount()]
	for i := range workers {
		workers[i].pairs.keys = workers[i].pairs.keys[:0]
	}
	bp.crossSeeds = gatherCrossSeeds(dynamic.nodes, static.nodes, bp.crossSeeds[:0])
	bp.staticSeeds = len(bp.crossSeeds)
	bp.crossSeeds = gatherCrossSeeds(dynamic.nodes, kinematic.nodes, bp.crossSeeds)
	w.executor.parallelFor(len(bp.crossSeeds), 1, crossPairsTask, context)
	bp.movedSiblings = gatherMovedSiblings(dynamic.nodes, bp.movedSiblings[:0])
	w.executor.parallelFor(len(bp.movedSiblings), selfPairsMinRange, selfPairsTask, context)

	// The order of the contacts must not depend on the trees or the workers.
	bp.pairKeys = bp.pairKeys[:0]
	for i := range workers {
		bp.pairKeys = append(bp.pairKeys, workers[i].pairs.keys...)
	}
	slices.Sort(bp.pairKeys)
	bp.pairKeys = slices.Compact(bp.pairKeys)
	for _, key := range bp.pairKeys {
		shapeIdA, shapeIdB, childIndex := splitPairKey(key)
		w.createContact(&w.shapes[shapeIdA], &w.shapes[shapeIdB], childIndex)
	}

	static.clearMoved(rootNode)
	bp.rebuildPending = true
}

// rebuildTrees rebuilds the trees that moved. Nothing reads them between the
// pairs and the refit, so the rebuild can run beside the solver.
func (w *world) rebuildTrees() {
	w.broadPhase.trees[DynamicBody].Rebuild(false)
	w.broadPhase.trees[KinematicBody].Rebuild(false)
	w.broadPhase.rebuildPending = false
}

// gatherCrossSeeds searches two trees breadth first until the queue is
// almost full. The pairs left in the queue are the seeds. No two seeds find
// the same pair.
func gatherCrossSeeds(nodesA, nodesB []treeNode, seeds []nodePair) []nodePair {
	var queue [2 * crossSeedCount]nodePair
	const mask = len(queue) - 1
	head, tail := 0, 0
	if testNodes(&nodesA[rootNode], &nodesB[rootNode]) {
		queue[0] = nodePair{a: rootNode, b: rootNode}
		tail = 1
	}
	count := 0
	for head < tail && count+(tail-head)+3 < crossSeedCount {
		pair := queue[head&mask]
		head++
		a, b := &nodesA[pair.a], &nodesB[pair.b]
		if a.isLeaf() || b.isLeaf() {
			seeds = append(seeds, pair)
			count++
			continue
		}
		for i := range 2 {
			for j := range 2 {
				indexA, indexB := a.index()+i, b.index()+j
				if testNodes(&nodesA[indexA], &nodesB[indexB]) {
					queue[tail&mask] = nodePair{a: indexA, b: indexB}
					tail++
				}
			}
		}
	}
	for ; head < tail; head++ {
		seeds = append(seeds, queue[head&mask])
	}
	return seeds
}

// gatherMovedSiblings returns the first node of each pair of siblings with a
// node that moved. The root has no sibling.
func gatherMovedSiblings(nodes []treeNode, pairs []int) []int {
	for pair := 2; pair < len(nodes); pair += 2 {
		if (nodes[pair].flagIndex|nodes[pair+1].flagIndex)&movedNode != 0 {
			pairs = append(pairs, pair)
		}
	}
	return pairs
}

// crossPairsTask finds the pairs between the dynamic tree and the static and
// kinematic trees. The static seeds come first.
func crossPairsTask(startIndex, endIndex, workerIndex int, context *stepContext) {
	w := context.world
	bp := &w.broadPhase
	scratch := &w.workerContexts[workerIndex].pairs
	dynamic := bp.trees[DynamicBody].nodes
	for i := startIndex; i < endIndex; i++ {
		other := bp.trees[StaticBody].nodes
		if i >= bp.staticSeeds {
			other = bp.trees[KinematicBody].nodes
		}
		seed := bp.crossSeeds[i]
		w.collideTrees(scratch, dynamic, other, seed.a, seed.b)
	}
}

// selfPairsTask finds the pairs inside the dynamic tree.
func selfPairsTask(startIndex, endIndex, workerIndex int, context *stepContext) {
	w := context.world
	scratch := &w.workerContexts[workerIndex].pairs
	nodes := w.broadPhase.trees[DynamicBody].nodes
	for _, pair := range w.broadPhase.movedSiblings[startIndex:endIndex] {
		w.collideTrees(scratch, nodes, nodes, pair, pair+1)
	}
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
func (w *world) collideTrees(scratch *pairScratch, nodesA, nodesB []treeNode, rootA, rootB int) {
	stack := w.collideNodes(scratch, nodesA, nodesB, rootA, rootB, scratch.pairStack[:0])
	for len(stack) > 0 {
		pair := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		for i := range 2 {
			for j := range 2 {
				stack = w.collideNodes(scratch, nodesA, nodesB, pair.a+i, pair.b+j, stack)
			}
		}
	}
	scratch.pairStack = stack
}

func (w *world) collideNodes(scratch *pairScratch, nodesA, nodesB []treeNode, indexA, indexB int, stack []nodePair) []nodePair {
	a, b := &nodesA[indexA], &nodesB[indexB]
	if !testNodes(a, b) {
		return stack
	}
	switch {
	case a.isLeaf() && b.isLeaf():
		w.addPair(scratch, a, b)
	case a.isLeaf():
		w.collideLeaf(scratch, a, nodesB, b.index())
	case b.isLeaf():
		w.collideLeaf(scratch, b, nodesA, a.index())
	default:
		stack = append(stack, nodePair{a: a.index(), b: b.index()})
	}
	return stack
}

// collideLeaf finds the pairs of one leaf and the nodes below a pair.
func (w *world) collideLeaf(scratch *pairScratch, leaf *treeNode, nodes []treeNode, pair int) {
	stack := append(scratch.nodeStack[:0], pair)
	for len(stack) > 0 {
		pair = stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		for i := pair; i < pair+2; i++ {
			node := &nodes[i]
			if !testNodes(leaf, node) {
				continue
			}
			if node.isLeaf() {
				w.addPair(scratch, leaf, node)
			} else {
				stack = append(stack, node.index())
			}
		}
	}
	scratch.nodeStack = stack
}

// addPair keeps the pair of two leaves, if it needs a new contact.
func (w *world) addPair(scratch *pairScratch, a, b *treeNode) {
	shapeIdA, shapeIdB := int(a.heightOrShape), int(b.heightOrShape)
	if compound := &w.shapes[shapeIdA]; compound.shapeType == CompoundShape {
		w.addChildPairs(scratch, compound, shapeIdB, &b.aabb)
		return
	}
	if compound := &w.shapes[shapeIdB]; compound.shapeType == CompoundShape {
		w.addChildPairs(scratch, compound, shapeIdA, &a.aabb)
		return
	}
	key := shapePairKey(shapeIdA, shapeIdB, 0)
	if !w.pairs.contains(key) && w.shouldCreatePair(min(shapeIdA, shapeIdB), max(shapeIdA, shapeIdB)) {
		scratch.keys = append(scratch.keys, key)
	}
}

// addChildPairs keeps one pair for each child that overlaps the box of the
// other shape. The filters see the two shapes only once.
func (w *world) addChildPairs(scratch *pairScratch, compound *shape, otherId int, box *AABB) {
	count := len(scratch.keys)
	toCompound := InvertTransform(w.bodySim(&w.bodies[compound.bodyId]).transform)
	QueryCompound(compound.compound, AABBTransform(toCompound, *box), func(childIndex int) bool {
		if key := shapePairKey(compound.id, otherId, childIndex); !w.pairs.contains(key) {
			scratch.keys = append(scratch.keys, key)
		}
		return true
	})
	if len(scratch.keys) > count && !w.shouldCreatePair(compound.id, otherId) {
		scratch.keys = scratch.keys[:count]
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
