package b3

// contactLink copies the bodies of a contact, so that a split does not read the
// contacts.
type contactLink struct {
	contactId int
	bodyIdA   int
	bodyIdB   int
}

// island is a group of bodies that touch each other. The whole island sleeps
// and wakes at once. A static body is in no island, so two piles on the same
// ground stay apart.
type island struct {
	// setIndex is the solver set, and localIndex the place in its islandIds.
	// Both are nullIndex in a free slot.
	setIndex   int
	localIndex int

	// constraintRemoveCount counts the contacts that ended. When it is not
	// zero, the island can be in parts already.
	constraintRemoveCount int

	// The slot keeps this memory for its next island.
	bodies   []int
	contacts []contactLink
}

// createIsland adds an empty island to a set. It can move w.islands.
func (w *world) createIsland(setIndex int) int {
	islandId := w.islandIdPool.alloc()
	if islandId == len(w.islands) {
		w.islands = append(w.islands, island{})
	}
	set := w.solverSet(setIndex)
	island := &w.islands[islandId]
	island.setIndex = setIndex
	island.localIndex = len(set.islandIds)
	island.constraintRemoveCount = 0
	set.islandIds = append(set.islandIds, islandId)
	return islandId
}

// destroyIsland frees an island, after its bodies and contacts left.
func (w *world) destroyIsland(islandId int) {
	if w.splitIslandId == islandId {
		w.splitIslandId = nullIndex
	}
	island := &w.islands[islandId]
	w.removeIslandId(island)
	island.setIndex = nullIndex
	island.localIndex = nullIndex
	island.bodies = island.bodies[:0]
	island.contacts = island.contacts[:0]
	w.islandIdPool.free(islandId)
}

// removeIslandId takes an island out of the list of its set.
func (w *world) removeIslandId(island *island) {
	set := w.solverSet(island.setIndex)
	var movedIndex int
	set.islandIds, movedIndex = removeSwap(set.islandIds, island.localIndex)
	if movedIndex != nullIndex {
		w.islands[set.islandIds[island.localIndex]].localIndex = island.localIndex
	}
}

func (w *world) addBodyToIsland(islandId int, b *body) {
	island := &w.islands[islandId]
	b.islandId = islandId
	b.islandIndex = len(island.bodies)
	island.bodies = append(island.bodies, b.id)
}

func (w *world) removeBodyFromIsland(b *body) {
	if b.islandId == nullIndex {
		return
	}
	island := &w.islands[b.islandId]
	var movedIndex int
	island.bodies, movedIndex = removeSwap(island.bodies, b.islandIndex)
	if movedIndex != nullIndex {
		w.bodies[island.bodies[b.islandIndex]].islandIndex = b.islandIndex
	}
	if len(island.bodies) == 0 {
		w.destroyIsland(b.islandId)
	}
	b.islandId = nullIndex
	b.islandIndex = nullIndex
}

func (w *world) addLinkToIsland(islandId int, link contactLink) {
	island := &w.islands[islandId]
	c := &w.contacts[link.contactId]
	c.islandId = islandId
	c.islandIndex = len(island.contacts)
	island.contacts = append(island.contacts, link)
}

// mergeIslands moves the smaller island into the larger one, and returns the
// id of the result. One of the ids can be nullIndex.
func (w *world) mergeIslands(islandIdA, islandIdB int) int {
	if islandIdA == islandIdB || islandIdB == nullIndex {
		return islandIdA
	}
	if islandIdA == nullIndex {
		return islandIdB
	}

	bigId, smallId := islandIdA, islandIdB
	if len(w.islands[bigId].bodies) < len(w.islands[smallId].bodies) {
		bigId, smallId = smallId, bigId
	}
	small := &w.islands[smallId]
	for _, bodyId := range small.bodies {
		w.addBodyToIsland(bigId, &w.bodies[bodyId])
	}
	for _, link := range small.contacts {
		w.addLinkToIsland(bigId, link)
	}
	w.islands[bigId].constraintRemoveCount += small.constraintRemoveCount
	w.destroyIsland(smallId)
	return bigId
}

// linkIslands joins the islands of two bodies that start to touch. An awake
// body wakes a sleeping one.
func (w *world) linkIslands(c *contact) {
	bodyA, bodyB := &w.bodies[c.edges[0].bodyId], &w.bodies[c.edges[1].bodyId]
	if bodyA.setIndex == awakeSet {
		w.wakeBody(bodyB)
	}
	if bodyB.setIndex == awakeSet {
		w.wakeBody(bodyA)
	}
	islandId := w.mergeIslands(bodyA.islandId, bodyB.islandId)
	w.addLinkToIsland(islandId, contactLink{contactId: c.contactId, bodyIdA: bodyA.id, bodyIdB: bodyB.id})
}

// unlinkIsland removes a contact that ends from its island. The island stays
// whole until it wants to sleep.
func (w *world) unlinkIsland(c *contact) {
	island := &w.islands[c.islandId]
	var movedIndex int
	island.contacts, movedIndex = removeSwap(island.contacts, c.islandIndex)
	if movedIndex != nullIndex {
		w.contacts[island.contacts[c.islandIndex].contactId].islandIndex = c.islandIndex
	}
	island.constraintRemoveCount++
	c.islandId = nullIndex
	c.islandIndex = nullIndex
}

// findRoot returns the first node of a group. It makes the path shorter for
// the next search.
func findRoot(parents []int, node int) int {
	for parents[node] != node {
		parents[node] = parents[parents[node]]
		node = parents[node]
	}
	return node
}

// splitIsland makes an island of each group of bodies that still touch. It
// uses a union-find, and it is slow for a large island.
func (w *world) splitIsland(baseId int) {
	// createIsland can move the islands, so keep the slices.
	base := &w.islands[baseId]
	bodies, contacts := base.bodies, base.contacts

	parents := w.splitParents[:0]
	for i := range bodies {
		parents = append(parents, i)
	}
	groupCount := len(bodies)
	for _, link := range contacts {
		indexA, indexB := w.bodies[link.bodyIdA].islandIndex, w.bodies[link.bodyIdB].islandIndex
		if indexA == nullIndex || indexB == nullIndex {
			// A static body does not join two groups.
			continue
		}
		rootA, rootB := findRoot(parents, indexA), findRoot(parents, indexB)
		if rootA != rootB {
			// The first body stays the root, which fixes the order of the new
			// islands.
			parents[max(rootA, rootB)] = min(rootA, rootB)
			groupCount--
		}
	}
	w.splitParents = parents

	if groupCount == 1 {
		base.constraintRemoveCount = 0
		return
	}

	// A root comes before the rest of its group.
	for i, bodyId := range bodies {
		b := &w.bodies[bodyId]
		if root := findRoot(parents, i); root == i {
			w.addBodyToIsland(w.createIsland(awakeSet), b)
		} else {
			w.addBodyToIsland(w.bodies[bodies[root]].islandId, b)
		}
	}
	for _, link := range contacts {
		islandId := w.bodies[link.bodyIdA].islandId
		if islandId == nullIndex {
			islandId = w.bodies[link.bodyIdB].islandId
		}
		w.addLinkToIsland(islandId, link)
	}
	w.destroyIsland(baseId)
}
