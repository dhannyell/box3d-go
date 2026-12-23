package b3

import (
	"math"
	"sync/atomic"
)

// A node index or a proxy id takes the low 30 bits of treeNode.flagIndex.
const (
	// movedNode marks a leaf that moved since the last search for pairs, and
	// the nodes above it.
	movedNode uint32 = 1 << 30

	leafNode      uint32 = 1 << 31
	nodeIndexMask        = ^(movedNode | leafNode)

	// emptyNode passes as a leaf, so that a loop over the internal nodes skips
	// it.
	emptyNode = nodeIndexMask | leafNode
)

// rootNode is the index of the root. The node beside it is always empty.
const rootNode = 0

// treeStackSize is enough for most trees. A deeper tree moves its stack to the
// heap.
const treeStackSize = 64

// treeNode takes 32 bytes, so that two siblings fit in a cache line.
type treeNode struct {
	aabb AABB

	// flagIndex holds the flags and an index: the first child of an internal
	// node, or the proxy of a leaf.
	flagIndex uint32

	// heightOrShape is the height of an internal node, or the low bits of the
	// user data of a leaf. In a world they are the shape id.
	heightOrShape int32
}

func (n *treeNode) isLeaf() bool  { return n.flagIndex&leafNode != 0 }
func (n *treeNode) isMoved() bool { return n.flagIndex&movedNode != 0 }

// index is the first child of an internal node, or the proxy of a leaf.
func (n *treeNode) index() int { return int(n.flagIndex & nodeIndexMask) }

func (n *treeNode) height() int32 {
	if n.isLeaf() {
		return 0
	}
	return n.heightOrShape
}

func makeEmptyNode() treeNode {
	inf := float32(math.Inf(1))
	return treeNode{
		aabb: AABB{
			LowerBound: Vec3{X: inf, Y: inf, Z: inf},
			UpperBound: Vec3{X: -inf, Y: -inf, Z: -inf},
		},
		flagIndex: emptyNode,
	}
}

// makeInternalNode returns the node above a pair of siblings.
func makeInternalNode(nodes []treeNode, pair int) treeNode {
	c1, c2 := &nodes[pair], &nodes[pair+1]
	return treeNode{
		aabb:          AABBUnion(c1.aabb, c2.aabb),
		flagIndex:     uint32(pair) | (c1.flagIndex|c2.flagIndex)&movedNode,
		heightOrShape: 1 + max(c1.height(), c2.height()),
	}
}

type treeProxy struct {
	userData     uint64
	categoryBits uint64

	// node is the leaf. It is nullIndex in a free slot.
	node int32

	// next is the next free slot.
	next int32
}

// DynamicTree finds the boxes that overlap a box or a ray, without a look at
// each one. A world uses it for its shapes. Use it for other objects, for
// example the triggers or the sounds of a game. Make one with
// [NewDynamicTree].
//
// Each box has a proxy id and a number for the user. A proxy id can be used
// again after DestroyProxy. The tree must not change during a query.
type DynamicTree struct {
	// nodes holds the siblings next to each other, at an even index. It has
	// holes, where the pairs are free.
	nodes []treeNode

	// parents follows nodes. In a free pair, the first one is the next free
	// pair.
	parents      []int32
	pairFreeList int32

	proxies       []treeProxy
	proxyFreeList int32
	proxyCount    int

	// swapNodes is the spare array of a rebuild.
	swapNodes []treeNode

	// The leaves of a rebuild. One can stand for a subtree that did not move.
	leafNodes   []treeNode
	leafIndices []int32
	leafCenters []treeCenter

	// ordered tells that each parent comes before its children. A rebuild
	// gives this order, and a new proxy can break it.
	ordered bool
}

// treeCenter is the middle of a box. The fourth number has no meaning: it lets
// a register load the others at once.
type treeCenter [4]float32

// TreeStats counts the work of one query.
type TreeStats struct {
	// NodeVisits is the number of internal nodes that the query visited.
	NodeVisits int

	// LeafVisits is the number of calls of the callback.
	LeafVisits int
}

// NewDynamicTree returns an empty tree with memory for proxyCapacity boxes. It
// grows when it needs more.
func NewDynamicTree(proxyCapacity int) *DynamicTree {
	t := makeDynamicTree(proxyCapacity)
	return &t
}

func makeDynamicTree(proxyCapacity int) DynamicTree {
	capacity := max(proxyCapacity, 16)
	t := DynamicTree{
		nodes:         make([]treeNode, 2, 2*capacity),
		parents:       make([]int32, 2, 2*capacity),
		pairFreeList:  nullIndex,
		proxies:       make([]treeProxy, 0, capacity),
		proxyFreeList: nullIndex,
		ordered:       true,
	}
	for i := range t.nodes {
		t.nodes[i] = makeEmptyNode()
		t.parents[i] = nullIndex
	}
	return t
}

func (t *DynamicTree) allocPair() int {
	if pair := t.pairFreeList; pair != nullIndex {
		t.pairFreeList = t.parents[pair]
		return int(pair)
	}
	t.nodes = append(t.nodes, treeNode{}, treeNode{})
	t.parents = append(t.parents, 0, 0)
	return len(t.nodes) - 2
}

func (t *DynamicTree) freePair(pair int) {
	t.nodes[pair] = makeEmptyNode()
	t.nodes[pair+1] = makeEmptyNode()
	t.parents[pair] = t.pairFreeList
	t.parents[pair+1] = nullIndex
	t.pairFreeList = int32(pair)
}

// linkChildren tells what hangs below a node that the node moved.
func (t *DynamicTree) linkChildren(nodeIndex int) {
	node := &t.nodes[nodeIndex]
	if node.isLeaf() {
		t.proxies[node.index()].node = int32(nodeIndex)
		return
	}
	t.parents[node.index()] = int32(nodeIndex)
	t.parents[node.index()+1] = int32(nodeIndex)
}

// checkOrder notes a node that comes after its children.
func (t *DynamicTree) checkOrder(nodeIndex int) {
	node := &t.nodes[nodeIndex]
	if !node.isLeaf() && nodeIndex > node.index() {
		t.ordered = false
	}
}

// refreshAncestors computes a node and the nodes above it again.
func (t *DynamicTree) refreshAncestors(index int, rotate bool) {
	for index != nullIndex {
		if rotate {
			t.rotateNodes(index)
		}
		t.nodes[index] = makeInternalNode(t.nodes, t.nodes[index].index())
		index = int(t.parents[index])
	}
}

// findBestSibling goes down one path of the tree and returns the node where a
// new box costs the least surface. The cost of a node H is the surface of
// union(H, box), plus the surface that the nodes above it gain.
//
// Below an internal node, the box can become a sibling of the node, or go
// deeper. The lower of both costs decides whether to go on.
func (t *DynamicTree) findBestSibling(box AABB) int {
	nodes := t.nodes
	index := rootNode
	if nodes[index].isLeaf() {
		return index
	}

	center := AABBCenter(box)
	area := perimeter(box)

	// The surface of the node now, and with the box in it.
	areaBase := perimeter(nodes[index].aabb)
	directCost := perimeter(AABBUnion(nodes[index].aabb, box))
	var inheritedCost float32

	bestSibling := index
	bestCost := directCost

	for {
		child1 := nodes[index].index()

		if cost := directCost + inheritedCost; cost < bestCost {
			bestSibling = index
			bestCost = cost
		}

		// What the children add to the nodes above them.
		inheritedCost += directCost - areaBase

		var leaf [2]bool
		var lowerCost, childCost, childArea [2]float32
		for i := range 2 {
			child := &nodes[child1+i]
			leaf[i] = child.isLeaf()
			lowerCost[i] = math.MaxFloat32
			childCost[i] = perimeter(AABBUnion(child.aabb, box))
			if leaf[i] {
				if cost := childCost[i] + inheritedCost; cost < bestCost {
					bestSibling = child1 + i
					bestCost = cost
				}
				continue
			}
			childArea[i] = perimeter(child.aabb)
			lowerCost[i] = inheritedCost + childCost[i] + MinFloat(area-childArea[i], 0)
		}

		if leaf[0] && leaf[1] {
			break
		}
		if bestCost <= lowerCost[0] && bestCost <= lowerCost[1] {
			break
		}

		if lowerCost[0] == lowerCost[1] && !leaf[0] {
			// Both children can contain the box. Take the closer one.
			for i := range 2 {
				lowerCost[i] = AABBCenter(nodes[child1+i].aabb).Sub(center).LenSq()
			}
		}

		// The test of the second leaf counts only when a cost overflows.
		next := 1
		if !leaf[0] && (leaf[1] || lowerCost[0] < lowerCost[1]) {
			next = 0
		}
		index = child1 + next
		areaBase = childArea[next]
		directCost = childCost[next]
	}
	return bestSibling
}

// rotateNodes swaps a child of a node with a grandchild below the other child,
// when that makes the other child smaller.
func (t *DynamicTree) rotateNodes(index int) {
	nodes := t.nodes
	children := nodes[index].index()

	bestDown, bestUp := nullIndex, nullIndex
	var bestDelta float32
	for i := range 2 {
		down := children + i
		other := &nodes[children+1-i]
		if other.isLeaf() {
			continue
		}
		area := perimeter(other.aabb)
		for j := range 2 {
			// The grandchild that stays gets the child as its sibling.
			stays := &nodes[other.index()+1-j]
			delta := perimeter(AABBUnion(nodes[down].aabb, stays.aabb)) - area
			if delta < bestDelta {
				bestDown = down
				bestUp = other.index() + j
				bestDelta = delta
			}
		}
	}
	if bestDown == nullIndex {
		return
	}

	nodes[bestDown], nodes[bestUp] = nodes[bestUp], nodes[bestDown]
	t.linkChildren(bestDown)
	t.linkChildren(bestUp)
	t.checkOrder(bestDown)
	t.checkOrder(bestUp)

	// The sibling of the child has other nodes below it now.
	sibling := bestDown ^ 1
	nodes[sibling] = makeInternalNode(nodes, nodes[sibling].index())
}

func (t *DynamicTree) insertLeaf(aabb AABB, proxyId int, moved, rotate bool) {
	proxy := &t.proxies[proxyId]
	leaf := treeNode{
		aabb:          aabb,
		flagIndex:     uint32(proxyId) | leafNode,
		heightOrShape: int32(uint32(proxy.userData)),
	}
	if moved {
		leaf.flagIndex |= movedNode
	}

	if t.nodes[rootNode].flagIndex == emptyNode {
		t.nodes[rootNode] = leaf
		proxy.node = rootNode
		return
	}

	// The sibling moves down into a new pair beside the leaf, and the new
	// parent takes its place.
	sibling := t.findBestSibling(aabb)
	pair := t.allocPair()
	t.nodes[pair] = t.nodes[sibling]
	t.nodes[pair+1] = leaf
	t.parents[pair] = int32(sibling)
	t.parents[pair+1] = int32(sibling)
	t.linkChildren(pair)
	proxy.node = int32(pair + 1)

	t.nodes[sibling] = makeInternalNode(t.nodes, pair)
	t.checkOrder(sibling)
	t.checkOrder(pair)
	t.refreshAncestors(sibling, rotate)
}

func (t *DynamicTree) removeLeaf(proxyId int) {
	leaf := int(t.proxies[proxyId].node)
	if leaf == rootNode {
		t.nodes[rootNode] = makeEmptyNode()
		return
	}

	// The sibling takes the place of the parent. The order stays, because the
	// sibling moves to a lower index.
	parent := int(t.parents[leaf])
	t.nodes[parent] = t.nodes[leaf^1]
	t.linkChildren(parent)
	t.freePair(leaf &^ 1)
	t.refreshAncestors(int(t.parents[parent]), false)
}

func (t *DynamicTree) createProxy(aabb AABB, categoryBits, userData uint64, moved bool) int {
	proxyId := int(t.proxyFreeList)
	if proxyId != nullIndex {
		t.proxyFreeList = t.proxies[proxyId].next
	} else {
		proxyId = len(t.proxies)
		t.proxies = append(t.proxies, treeProxy{})
	}
	t.proxies[proxyId] = treeProxy{userData: userData, categoryBits: categoryBits, next: nullIndex}
	t.proxyCount++
	t.insertLeaf(aabb, proxyId, moved, true)
	return proxyId
}

func (t *DynamicTree) moveProxy(proxyId int, aabb AABB, moved bool) {
	t.removeLeaf(proxyId)
	t.insertLeaf(aabb, proxyId, moved, false)
}

// proxy panics for an id that is not in use.
func (t *DynamicTree) proxy(proxyId int) *treeProxy {
	if proxyId < 0 || len(t.proxies) <= proxyId || t.proxies[proxyId].node == nullIndex {
		panic("box3d: the proxy id is not in use")
	}
	return &t.proxies[proxyId]
}

func checkTreeBox(aabb AABB) {
	if !IsValidAABB(aabb) {
		panic("box3d: the box of a proxy is not valid")
	}
}

// CreateProxy adds a box and returns its id. A query can skip the box by its
// category bits. The callback of a query receives userData.
func (t *DynamicTree) CreateProxy(aabb AABB, categoryBits, userData uint64) int {
	checkTreeBox(aabb)
	return t.createProxy(aabb, categoryBits, userData, false)
}

// DestroyProxy removes a box.
func (t *DynamicTree) DestroyProxy(proxyId int) {
	proxy := t.proxy(proxyId)
	t.removeLeaf(proxyId)
	proxy.node = nullIndex
	proxy.next = t.proxyFreeList
	t.proxyFreeList = int32(proxyId)
	t.proxyCount--
}

// MoveProxy gives a proxy a new box, in any place.
func (t *DynamicTree) MoveProxy(proxyId int, aabb AABB) {
	t.proxy(proxyId)
	checkTreeBox(aabb)
	t.moveProxy(proxyId, aabb, false)
}

// EnlargeProxy gives a proxy a box that is larger than its old one. It is
// faster than MoveProxy, but queries get slower after many calls. Rebuild
// makes them fast again.
func (t *DynamicTree) EnlargeProxy(proxyId int, aabb AABB) {
	index := t.proxy(proxyId).node
	checkTreeBox(aabb)

	t.nodes[index].aabb = aabb
	t.nodes[index].flagIndex |= movedNode

	index = t.parents[index]
	for grew := true; grew && index != nullIndex; index = t.parents[index] {
		grew = enlargeAABB(&t.nodes[index].aabb, aabb)
		t.nodes[index].flagIndex |= movedNode
	}
	t.markMoved(index)
}

// markMoved marks a node and the nodes above it. It stops at a marked node,
// because the nodes above that one have the mark already.
// Many workers can mark one tree, so the flags change with atomics. A worker
// stops at a node that another worker marked.
func (t *DynamicTree) markMoved(index int32) {
	for index != nullIndex {
		flags := &t.nodes[index].flagIndex
		if atomic.LoadUint32(flags)&movedNode != 0 || atomic.OrUint32(flags, movedNode)&movedNode != 0 {
			return
		}
		index = t.parents[index]
	}
}

// markProxyMoved gives a proxy a new box. The boxes above it stay wrong until
// refit.
func (t *DynamicTree) markProxyMoved(proxyId int, aabb AABB) {
	index := t.proxies[proxyId].node
	t.nodes[index].aabb = aabb
	t.nodes[index].flagIndex |= movedNode
	t.markMoved(t.parents[index])
}

// refit computes the boxes above the proxies that moved. The tree must be
// ordered, so that the children come first in this loop.
func (t *DynamicTree) refit() {
	if !t.hasMoved() {
		return
	}
	for i := len(t.nodes) - 1; i >= 0; i-- {
		node := &t.nodes[i]
		if node.flagIndex&(leafNode|movedNode) == movedNode {
			pair := node.index()
			node.aabb = AABBUnion(t.nodes[pair].aabb, t.nodes[pair+1].aabb)
		}
	}
}

func (t *DynamicTree) hasMoved() bool { return t.nodes[rootNode].isMoved() }

func (t *DynamicTree) needsRebuild() bool { return t.hasMoved() || !t.ordered }

// clearMoved removes the marks from a node and from the nodes below it.
func (t *DynamicTree) clearMoved(index int) {
	node := &t.nodes[index]
	if !node.isMoved() {
		return
	}
	node.flagIndex &^= movedNode
	if !node.isLeaf() {
		t.clearMoved(node.index())
		t.clearMoved(node.index() + 1)
	}
}

// SetCategoryBits changes the category bits of a proxy.
func (t *DynamicTree) SetCategoryBits(proxyId int, categoryBits uint64) {
	t.proxy(proxyId).categoryBits = categoryBits
}

// GetCategoryBits returns the category bits of a proxy.
func (t *DynamicTree) GetCategoryBits(proxyId int) uint64 { return t.proxy(proxyId).categoryBits }

// GetUserData returns the number that CreateProxy received.
func (t *DynamicTree) GetUserData(proxyId int) uint64 { return t.proxy(proxyId).userData }

// GetAABB returns the box of a proxy.
func (t *DynamicTree) GetAABB(proxyId int) AABB { return t.nodes[t.proxy(proxyId).node].aabb }

// GetProxyCount returns the number of boxes in the tree.
func (t *DynamicTree) GetProxyCount() int { return t.proxyCount }

// GetHeight returns the number of levels below the root. A low tree is faster
// to query.
func (t *DynamicTree) GetHeight() int { return int(t.nodes[rootNode].height()) }

// GetRootBounds returns a box around the whole tree. It is zero for an empty
// tree.
func (t *DynamicTree) GetRootBounds() AABB {
	if t.proxyCount == 0 {
		return AABB{}
	}
	return t.nodes[rootNode].aabb
}

// GetAreaRatio returns the surface of the internal nodes, divided by the
// surface of the root. A low ratio makes a fast tree.
func (t *DynamicTree) GetAreaRatio() float32 {
	if t.proxyCount == 0 {
		return 0
	}
	rootArea := perimeter(t.nodes[rootNode].aabb)
	if rootArea <= 0 {
		return 0
	}
	var area float32
	for i := 2; i < len(t.nodes); i++ {
		if !t.nodes[i].isLeaf() {
			area += perimeter(t.nodes[i].aabb)
		}
	}
	return area / rootArea
}

// accepts reports whether a query wants a proxy.
func (p *treeProxy) accepts(maskBits uint64, requireAllBits bool) bool {
	if requireAllBits {
		return p.categoryBits&maskBits == maskBits
	}
	return p.categoryBits&maskBits != 0
}

// firstPair is where a query starts. A root without children is in a pair with
// the empty node.
func (t *DynamicTree) firstPair() int {
	root := &t.nodes[rootNode]
	if root.isLeaf() {
		return rootNode
	}
	return root.index()
}

// Query calls callback for each proxy whose box overlaps aabb. The callback
// returns false to stop.
//
// The query skips a proxy that has no bit of maskBits in its category bits.
// With requireAllBits, the proxy needs every bit.
func (t *DynamicTree) Query(aabb AABB, maskBits uint64, requireAllBits bool, callback func(proxyId int, userData uint64) bool) TreeStats {
	var stats TreeStats
	if t.proxyCount == 0 {
		return stats
	}
	var buffer [treeStackSize]int
	stack := append(buffer[:0], t.firstPair())
	for len(stack) > 0 {
		pair := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		stats.NodeVisits++

		for i := pair; i < pair+2; i++ {
			node := &t.nodes[i]
			if !boxesOverlap(&aabb, &node.aabb) {
				continue
			}
			if !node.isLeaf() {
				stack = append(stack, node.index())
				continue
			}
			proxy := &t.proxies[node.index()]
			if !proxy.accepts(maskBits, requireAllBits) {
				continue
			}
			stats.LeafVisits++
			if !callback(node.index(), proxy.userData) {
				return stats
			}
		}
	}
	return stats
}

// closestItem is a node that QueryClosest still has to visit.
type closestItem struct {
	node       int
	distanceSq float32
}

func (t *DynamicTree) closestItem(point Vec3, nodeIndex int) closestItem {
	r := point.Sub(ClosestPointToAABB(point, t.nodes[nodeIndex].aabb))
	return closestItem{node: nodeIndex, distanceSq: r.Dot(r)}
}

// QueryClosest finds the proxy that is closest to a point. It calls callback
// for each proxy whose box is closer than the best squared distance so far.
// The callback returns the squared distance to its own object, and can return
// the best one to ignore the proxy.
//
// The search starts with maxDistanceSq and returns the best squared distance.
// A small start makes the query faster. See [DynamicTree.Query] for the bits.
func (t *DynamicTree) QueryClosest(point Vec3, maxDistanceSq float32, maskBits uint64, requireAllBits bool, callback func(bestDistanceSq float32, proxyId int, userData uint64) float32) (float32, TreeStats) {
	var stats TreeStats
	best := maxDistanceSq
	if t.proxyCount == 0 {
		return best, stats
	}

	// The root does not count as a visit, unless it is the only node.
	var buffer [treeStackSize]closestItem
	stack := append(buffer[:0], t.closestItem(point, rootNode))
	if !t.nodes[rootNode].isLeaf() {
		stats.NodeVisits--
		stack[0].distanceSq = -1
	}
	for len(stack) > 0 {
		top := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		stats.NodeVisits++

		if top.distanceSq >= best {
			continue
		}
		node := &t.nodes[top.node]
		if !node.isLeaf() {
			// The closer child goes on top.
			item1 := t.closestItem(point, node.index())
			item2 := t.closestItem(point, node.index()+1)
			if item2.distanceSq < item1.distanceSq {
				stack = append(stack, item1, item2)
			} else {
				stack = append(stack, item2, item1)
			}
			continue
		}
		proxy := &t.proxies[node.index()]
		if !proxy.accepts(maskBits, requireAllBits) {
			continue
		}
		if d := callback(best, node.index(), proxy.userData); d < best {
			best = d
		}
		stats.LeafVisits++
	}
	return best, stats
}

// BoxCastInput is the input of [DynamicTree.BoxCast]. The box ends at Box +
// Translation.
type BoxCastInput struct {
	Box         AABB
	Translation Vec3

	// MaxFraction is the largest fraction of the translation to consider,
	// typically 1.
	MaxFraction float32
}

// RayCast calls callback for each proxy whose box the ray hits. The callback
// does the exact ray cast against its object, and returns:
//
//   - the fraction of the hit, to look only for closer proxies;
//   - input.MaxFraction, to go on without a change;
//   - zero, to stop.
//
// See [DynamicTree.Query] for the bits.
func (t *DynamicTree) RayCast(input *RayCastInput, maskBits uint64, requireAllBits bool, callback func(input RayCastInput, proxyId int, userData uint64) float32) TreeStats {
	sweep := treeSweep{
		box:         AABB{LowerBound: input.Origin, UpperBound: input.Origin},
		center:      input.Origin,
		translation: input.Translation,
		maxFraction: input.MaxFraction,
	}
	return t.cast(&sweep, maskBits, requireAllBits, func(maxFraction float32, proxyId int, userData uint64) float32 {
		return callback(RayCastInput{
			Origin:      input.Origin,
			Translation: input.Translation,
			MaxFraction: maxFraction,
		}, proxyId, userData)
	})
}

// BoxCast calls callback for each proxy whose box is in the way of a moving
// box. The callback works as the one of [DynamicTree.RayCast].
func (t *DynamicTree) BoxCast(input *BoxCastInput, maskBits uint64, requireAllBits bool, callback func(input BoxCastInput, proxyId int, userData uint64) float32) TreeStats {
	sweep := treeSweep{
		box:         input.Box,
		center:      AABBCenter(input.Box),
		extent:      AABBExtents(input.Box),
		translation: input.Translation,
		maxFraction: input.MaxFraction,
	}
	return t.cast(&sweep, maskBits, requireAllBits, func(maxFraction float32, proxyId int, userData uint64) float32 {
		return callback(BoxCastInput{
			Box:         input.Box,
			Translation: input.Translation,
			MaxFraction: maxFraction,
		}, proxyId, userData)
	})
}

// treeSweep is a box on the move. A ray is a box without a size.
type treeSweep struct {
	box         AABB
	center      Vec3
	extent      Vec3
	translation Vec3
	maxFraction float32
}

// bounds is a box around the whole sweep.
func (s *treeSweep) bounds() AABB {
	t := s.translation.Mul(s.maxFraction)
	return AABB{
		LowerBound: Min(s.box.LowerBound, s.box.LowerBound.Add(t)),
		UpperBound: Max(s.box.UpperBound, s.box.UpperBound.Add(t)),
	}
}

// hits tests the edges of a box against the line of the sweep. The test of the
// faces is the overlap with bounds.
func (s *treeSweep) hits(aabb *AABB) bool {
	lower := aabb.LowerBound.Sub(s.extent)
	upper := aabb.UpperBound.Add(s.extent)
	nodeCenter := lower.Add(upper).Mul(0.5)
	nodeExtent := upper.Sub(nodeCenter)
	start := s.center.Sub(nodeCenter)

	separation := Abs(Cross(s.translation, start)).Sub(modifiedCross(Abs(s.translation), nodeExtent))
	return separation.X <= 0 && separation.Y <= 0 && separation.Z <= 0
}

func (t *DynamicTree) cast(sweep *treeSweep, maskBits uint64, requireAllBits bool, callback func(maxFraction float32, proxyId int, userData uint64) float32) TreeStats {
	var stats TreeStats
	if t.proxyCount == 0 {
		return stats
	}
	bounds := sweep.bounds()

	var buffer [treeStackSize]int
	stack := append(buffer[:0], t.firstPair())
	for len(stack) > 0 {
		pair := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		stats.NodeVisits++

		// Test both siblings before the callback shortens the sweep.
		var hits [2]*treeNode
		hitCount := 0
		for i := range 2 {
			node := &t.nodes[pair+i]
			if boxesOverlap(&bounds, &node.aabb) && sweep.hits(&node.aabb) {
				hits[hitCount] = node
				hitCount++
			}
		}

		// The closer one goes last, on top of the stack.
		if hitCount == 2 && !hits[0].isLeaf() && !hits[1].isLeaf() &&
			AABBCenter(hits[0].aabb).DistanceSq(sweep.center) < AABBCenter(hits[1].aabb).DistanceSq(sweep.center) {
			hits[0], hits[1] = hits[1], hits[0]
		}

		for _, node := range hits[:hitCount] {
			if !node.isLeaf() {
				stack = append(stack, node.index())
				continue
			}
			proxy := &t.proxies[node.index()]
			if !proxy.accepts(maskBits, requireAllBits) {
				continue
			}
			stats.LeafVisits++
			fraction := callback(sweep.maxFraction, node.index(), proxy.userData)
			if fraction == 0 {
				return stats
			}
			if 0 < fraction && fraction < sweep.maxFraction {
				sweep.maxFraction = fraction
				bounds = sweep.bounds()
			}
		}
	}
	return stats
}

// partitionMid splits the leaves of a subtree at the middle of their longest
// axis. It returns the number of leaves on the left.
func partitionMid(indices []int32, centers []treeCenter) int {
	if len(centers) <= 2 {
		return len(centers) / 2
	}

	var lower, upper treeCenter
	centerBounds(centers, &lower, &upper)
	dx, dy, dz := upper[0]-lower[0], upper[1]-lower[1], upper[2]-lower[2]
	axis := 2
	if dx >= dy && dx >= dz {
		axis = 0
	} else if dy >= dz {
		axis = 1
	}
	pivot := float32(0.5 * (lower[axis] + upper[axis]))

	left, right := 0, len(centers)
	for left < right {
		for left < right && centers[left][axis] < pivot {
			left++
		}
		for left < right && centers[right-1][axis] >= pivot {
			right--
		}
		if left < right {
			right--
			indices[left], indices[right] = indices[right], indices[left]
			centers[left], centers[right] = centers[right], centers[left]
			left++
		}
	}

	if left > 0 && left < len(centers) {
		return left
	}
	return len(centers) / 2
}

// bumpPair adds a pair to the array of a rebuild.
func (t *DynamicTree) bumpPair(parent int) int {
	pair := len(t.swapNodes)
	t.swapNodes = append(t.swapNodes, treeNode{}, treeNode{})
	t.parents[pair] = int32(parent)
	t.parents[pair+1] = int32(parent)
	return pair
}

// copySubtree copies a node of the old array, and the nodes below it, to the
// array of a rebuild.
func (t *DynamicTree) copySubtree(node treeNode, newIndex int) {
	if node.isLeaf() {
		t.swapNodes[newIndex] = node
		t.proxies[node.index()].node = int32(newIndex)
		return
	}
	oldPair := node.index()
	newPair := t.bumpPair(newIndex)
	// A node that stays whole has no mark.
	node.flagIndex = uint32(newPair)
	t.swapNodes[newIndex] = node
	t.copySubtree(t.nodes[oldPair], newPair)
	t.copySubtree(t.nodes[oldPair+1], newPair+1)
}

// buildSubtree builds the nodes above a range of leaves.
func (t *DynamicTree) buildSubtree(nodeIndex, startIndex, endIndex int) {
	if endIndex-startIndex == 1 {
		t.copySubtree(t.leafNodes[t.leafIndices[startIndex]], nodeIndex)
		return
	}
	pair := t.bumpPair(nodeIndex)
	split := startIndex + partitionMid(t.leafIndices[startIndex:endIndex], t.leafCenters[startIndex:endIndex])
	t.buildSubtree(pair, startIndex, split)
	t.buildSubtree(pair+1, split, endIndex)
	t.swapNodes[nodeIndex] = makeInternalNode(t.swapNodes, pair)
}

// gatherLeaves finds the leaves of a rebuild. A node that moved falls apart,
// and any other node stays whole.
func (t *DynamicTree) gatherLeaves(fullBuild bool) {
	t.leafNodes = t.leafNodes[:0]
	t.leafIndices = t.leafIndices[:0]
	t.leafCenters = t.leafCenters[:0]

	var buffer [treeStackSize]int
	stack := append(buffer[:0], t.firstPair())
	if root := &t.nodes[rootNode]; !root.isLeaf() && !fullBuild && !root.isMoved() {
		// Only the order of the nodes is wrong.
		t.addLeaf(*root, fullBuild)
		return
	}
	for len(stack) > 0 {
		pair := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		for i := pair; i < pair+2; i++ {
			node := &t.nodes[i]
			switch {
			case !node.isLeaf() && (fullBuild || node.isMoved()):
				stack = append(stack, node.index())
			case node.flagIndex != emptyNode:
				t.addLeaf(*node, fullBuild)
			}
		}
	}
}

func (t *DynamicTree) addLeaf(node treeNode, fullBuild bool) {
	if !fullBuild {
		node.flagIndex &^= movedNode
	}
	center := AABBCenter(node.aabb)
	t.leafIndices = append(t.leafIndices, int32(len(t.leafNodes)))
	t.leafNodes = append(t.leafNodes, node)
	t.leafCenters = append(t.leafCenters, treeCenter{center.X, center.Y, center.Z})
}

// Rebuild makes the queries fast again after many changes. It keeps the parts
// of the tree that EnlargeProxy did not change, unless fullBuild is true. It
// returns the number of boxes that it sorted.
func (t *DynamicTree) Rebuild(fullBuild bool) int {
	if t.proxyCount == 0 || !fullBuild && !t.needsRebuild() {
		return 0
	}
	t.gatherLeaves(fullBuild)

	if cap(t.swapNodes) < len(t.nodes) {
		t.swapNodes = make([]treeNode, 0, cap(t.nodes))
	}
	t.swapNodes = append(t.swapNodes[:0], makeEmptyNode(), makeEmptyNode())
	t.buildSubtree(rootNode, 0, len(t.leafNodes))

	t.nodes, t.swapNodes = t.swapNodes, t.nodes
	t.parents = t.parents[:len(t.nodes)]
	t.pairFreeList = nullIndex
	t.ordered = true
	return len(t.leafNodes)
}
