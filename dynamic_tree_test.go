package b3

import (
	"encoding/binary"
	"hash"
	"hash/fnv"
	"testing"
)

func hashValues(digest hash.Hash64, values ...any) {
	for _, value := range values {
		if err := binary.Write(digest, binary.LittleEndian, value); err != nil {
			panic(err)
		}
	}
}

// flatTree hashes the nodes and the first proxies of a tree.
func flatTree(t *DynamicTree, proxyEnd int) []float32 {
	digest := fnv.New64a()
	hashValues(digest, t.nodes, t.parents)
	for i := range t.proxies[:proxyEnd] {
		p := &t.proxies[i]
		hashValues(digest, p.userData, p.categoryBits, p.node)
	}
	return flat(digest.Sum64(), int(t.pairFreeList), t.ordered)
}

// validateTree panics when the links, the boxes, the heights or the marks of a
// tree do not agree.
func validateTree(t *DynamicTree) {
	check := func(ok bool, what string) {
		if !ok {
			panic("invalid tree: " + what)
		}
	}
	leafCount := 0
	var visit func(index int) int32
	visit = func(index int) int32 {
		node := &t.nodes[index]
		if node.isLeaf() {
			leafCount++
			check(int(t.proxies[node.index()].node) == index, "proxy")
			return 0
		}
		pair := node.index()
		c1, c2 := &t.nodes[pair], &t.nodes[pair+1]
		check(int(t.parents[pair]) == index && int(t.parents[pair+1]) == index, "parent")
		check(AABBContains(node.aabb, c1.aabb) && AABBContains(node.aabb, c2.aabb), "box")
		check(node.isMoved() == (c1.isMoved() || c2.isMoved()), "mark")
		check(!t.ordered || index < pair, "order")
		height := 1 + max(visit(pair), visit(pair+1))
		check(node.heightOrShape == height, "height")
		return height
	}
	if t.proxyCount > 0 {
		visit(rootNode)
	}
	check(leafCount == t.proxyCount, "count")
	check(t.nodes[rootNode+1].flagIndex == emptyNode, "empty node")
}

func pickBox(pick int) AABB {
	lower := Vec3{X: float32(0.75 * float32(pick%23-11)), Y: float32(0.75 * float32(pick/23%19-9)), Z: float32(0.75 * float32(pick/437%17-8))}
	size := Vec3{X: float32(0.6 * float32(pick/7429%5)), Y: float32(0.6 * float32(pick/37145%4)), Z: float32(0.6 * float32(1+pick/148580%6))}
	return AABB{LowerBound: lower, UpperBound: lower.Add(size)}
}

func traceDynamicTree(a *traceArgs) []float32 {
	tree := NewDynamicTree(0)
	var out []float32
	var ids []int
	for len(a.in) > 0 {
		kind, pick := int(a.f()), int(a.f())
		box := pickBox(pick)
		bits := uint64(1)<<(pick%4) | 1<<(pick/4%4)
		if kind >= 24 {
			out = append(out, traceTreeQuery(tree, kind, pick, box, bits)...)
			continue
		}

		slot, id := 0, 0
		if len(ids) > 0 {
			slot = pick % len(ids)
			id = ids[slot]
		}
		switch {
		case kind < 10 || len(ids) == 0:
			id = tree.createProxy(box, bits, uint64(pick), pick%3 == 0)
			ids = append(ids, id)
			out = append(out, float32(id))
		case kind < 13:
			tree.DestroyProxy(id)
			ids, _ = removeSwap(ids, slot)
		case kind < 16:
			tree.moveProxy(id, box, pick%2 == 0)
		case kind < 18:
			tree.EnlargeProxy(id, AABBUnion(box, tree.GetAABB(id)))
		case kind < 19:
			tree.SetCategoryBits(id, bits)
		case kind < 21:
			out = append(out, float32(tree.Rebuild(kind == 20)))
		case kind < 22:
			tree.clearMoved(rootNode)
		case tree.ordered:
			for j := range 3 {
				tree.markProxyMoved(ids[(pick+j)%len(ids)], pickBox(pick/(1+j)))
			}
			tree.refit()
		}
		validateTree(tree)
		out = append(out, flatTree(tree, len(tree.proxies))...)
	}
	return append(out, flat(tree.GetProxyCount(), tree.GetHeight(), tree.GetAreaRatio(), tree.GetRootBounds())...)
}

func traceTreeQuery(tree *DynamicTree, kind, pick int, box AABB, bits uint64) []float32 {
	other := pickBox(pick / 3)
	start := box.LowerBound
	delta := other.UpperBound.Sub(start)
	all := pick%5 == 0
	maxFraction := float32(1)
	if pick%4 == 0 {
		maxFraction = 0.5
	}
	count, limit := 0, 1000
	if pick%9 == 0 {
		limit = 2
	}

	digest := fnv.New64a()
	record := func(proxyId int, userData uint64, value float32) {
		hashValues(digest, int32(proxyId), userData, value)
		count++
	}
	visitCast := func(maxFraction float32, proxyId int, userData uint64) float32 {
		record(proxyId, userData, maxFraction)
		switch {
		case count >= limit:
			return 0
		case proxyId%4 == 0:
			return -1
		case proxyId%4 == 1:
			return 0.75 * maxFraction
		}
		return maxFraction
	}

	var value float32
	var stats TreeStats
	switch {
	case kind < 26:
		stats = tree.Query(AABBUnion(box, other), bits, all, func(proxyId int, userData uint64) bool {
			record(proxyId, userData, 0)
			return count < limit
		})
	case kind < 28:
		value = 4
		if pick%2 != 0 {
			value = 1000
		}
		value, stats = tree.QueryClosest(start, value, bits, all, func(best float32, proxyId int, userData uint64) float32 {
			record(proxyId, userData, best)
			if proxyId%5 == 0 {
				return best
			}
			return AABBCenter(tree.GetAABB(proxyId)).DistanceSq(start)
		})
	case kind < 30:
		stats = tree.RayCast(&RayCastInput{Origin: start, Translation: delta, MaxFraction: maxFraction}, bits, all,
			func(input RayCastInput, proxyId int, userData uint64) float32 {
				return visitCast(input.MaxFraction, proxyId, userData)
			})
	default:
		stats = tree.BoxCast(&BoxCastInput{Box: box, Translation: delta, MaxFraction: maxFraction}, bits, all,
			func(input BoxCastInput, proxyId int, userData uint64) float32 {
				return visitCast(input.MaxFraction, proxyId, userData)
			})
	}
	return flat(stats.NodeVisits, stats.LeafVisits, value, digest.Sum64())
}

// A tree uses its memory again, and a query needs none.
func TestDynamicTreeDoesNotAllocate(t *testing.T) {
	tree := NewDynamicTree(100)
	for i := range 100 {
		tree.CreateProxy(pickBox(i*7919), DefaultCategoryBits, uint64(i))
	}
	tree.Rebuild(true)
	everything := tree.GetRootBounds()
	found := 0
	if n := testing.AllocsPerRun(10, func() {
		tree.MoveProxy(3, pickBox(found))
		tree.EnlargeProxy(4, everything)
		tree.Rebuild(false)
		found = 0
		tree.Query(everything, DefaultMaskBits, false, func(int, uint64) bool { found++; return true })
		tree.QueryClosest(Vec3{}, 1000, DefaultMaskBits, false, func(best float32, _ int, _ uint64) float32 { return best })
		ray := RayCastInput{Origin: Vec3{X: -50}, Translation: Vec3{X: 100}, MaxFraction: 1}
		tree.RayCast(&ray, DefaultMaskBits, false, func(input RayCastInput, _ int, _ uint64) float32 { return input.MaxFraction })
		sweep := BoxCastInput{Box: pickBox(1), Translation: Vec3{X: 100}, MaxFraction: 1}
		tree.BoxCast(&sweep, DefaultMaskBits, false, func(input BoxCastInput, _ int, _ uint64) float32 { return input.MaxFraction })
	}); n != 0 {
		t.Errorf("the tree allocates %v times, want 0", n)
	}
	if found != 100 {
		t.Errorf("the query found %d boxes, want 100", found)
	}
}

func TestEmptyDynamicTree(t *testing.T) {
	tree := NewDynamicTree(0)
	everything := AABB{LowerBound: Vec3{X: -1, Y: -1, Z: -1}, UpperBound: Vec3{X: 1, Y: 1, Z: 1}}
	visit := func(int, uint64) bool { t.Error("a query found a box"); return true }
	if stats := tree.Query(everything, DefaultMaskBits, false, visit); stats != (TreeStats{}) {
		t.Errorf("a query made the visits %+v", stats)
	}
	best, _ := tree.QueryClosest(Vec3{}, 9, DefaultMaskBits, false, func(float32, int, uint64) float32 { return 0 })
	if best != 9 || tree.GetRootBounds() != (AABB{}) || tree.GetAreaRatio() != 0 || tree.Rebuild(true) != 0 {
		t.Error("an empty tree has a content")
	}
}

// Boxes this far away make the costs overflow. The search must not go below a
// leaf then.
func TestTreeSearchWhenTheCostOverflows(t *testing.T) {
	const far = 1.7e38
	tree := NewDynamicTree(60)
	for i := range 60 {
		corner := Vec3{X: float32(i % 7), Y: float32(i % 5), Z: float32(i % 3)}
		if i%3 == 0 {
			corner.X = far
		}
		tree.createProxy(AABB{LowerBound: corner, UpperBound: corner.Add(Vec3{1, 1, 1})}, 1, uint64(i), false)
		validateTree(tree)
	}
}
