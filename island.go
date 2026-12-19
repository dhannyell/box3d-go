package b3

// contactLink copies the bodies of a contact, so that a split does not read the
// contacts.
type contactLink struct {
	contactId int
	bodyIdA   int
	bodyIdB   int
}

// jointLink copies the bodies of a joint, as contactLink does.
type jointLink struct {
	jointId int
	bodyIdA int
	bodyIdB int
}

// island is a group of bodies that contacts and joints connect. The whole island sleeps
// and wakes at once. A static body is in no island, so two piles on the same
// ground stay apart.
type island struct {
	// setIndex is the solver set, and localIndex the place in its islandIds.
	// Both are nullIndex in a free slot.
	setIndex   int
	localIndex int

	// constraintRemoveCount counts the contacts and the joints that ended. When it is not
	// zero, the island can be in parts already.
	constraintRemoveCount int

	// The slot keeps this memory for its next island.
	bodies   []int
	contacts []contactLink
	joints   []jointLink
}

// createIsland adds an empty island to a set. It can move w.islands.
func (w *world) createIsland(setIndex int) int {
	islandId := w.islandIdPool.alloc()
	if islandId == len(w.islands) {
		w.islands = append(w.islands, island{})
	}
	w.islands[islandId].constraintRemoveCount = 0
	w.addIslandId(setIndex, islandId)
	return islandId
}

// destroyIsland frees an island, after its bodies and constraints left.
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
	island.joints = island.joints[:0]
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

func (w *world) addJointToIsland(islandId int, link jointLink) {
	island := &w.islands[islandId]
	j := &w.joints[link.jointId]
	j.islandId = islandId
	j.islandIndex = len(island.joints)
	island.joints = append(island.joints, link)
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
	for _, link := range small.joints {
		w.addJointToIsland(bigId, link)
	}
	w.islands[bigId].constraintRemoveCount += small.constraintRemoveCount
	w.destroyIsland(smallId)
	return bigId
}

// linkIslands joins the islands of two bodies that start to touch.
func (w *world) linkIslands(c *contact) {
	bodyIdA, bodyIdB := c.edges[0].bodyId, c.edges[1].bodyId
	islandId := w.joinIslands(bodyIdA, bodyIdB)
	w.addLinkToIsland(islandId, contactLink{contactId: c.contactId, bodyIdA: bodyIdA, bodyIdB: bodyIdB})
}

// linkJointIsland joins the islands of two bodies that get a joint.
func (w *world) linkJointIsland(j *joint) {
	bodyIdA, bodyIdB := j.edges[0].bodyId, j.edges[1].bodyId
	islandId := w.joinIslands(bodyIdA, bodyIdB)
	w.addJointToIsland(islandId, jointLink{jointId: j.jointId, bodyIdA: bodyIdA, bodyIdB: bodyIdB})
}

// joinIslands returns the one island of two bodies. An awake body wakes a
// sleeping one.
func (w *world) joinIslands(bodyIdA, bodyIdB int) int {
	bodyA, bodyB := &w.bodies[bodyIdA], &w.bodies[bodyIdB]
	if bodyA.setIndex == awakeSet {
		w.wakeBody(bodyB)
	}
	if bodyB.setIndex == awakeSet {
		w.wakeBody(bodyA)
	}
	return w.mergeIslands(bodyA.islandId, bodyB.islandId)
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

// unlinkJointIsland removes a joint that ends from its island.
func (w *world) unlinkJointIsland(j *joint) {
	island := &w.islands[j.islandId]
	var movedIndex int
	island.joints, movedIndex = removeSwap(island.joints, j.islandIndex)
	if movedIndex != nullIndex {
		w.joints[island.joints[j.islandIndex].jointId].islandIndex = j.islandIndex
	}
	island.constraintRemoveCount++
	j.islandId = nullIndex
	j.islandIndex = nullIndex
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

// splitIsland makes an island of each group of bodies that a constraint still
// connects. It uses a union-find, and it is slow for a large island.
func (w *world) splitIsland(baseId int) {
	// createIsland can move the islands, so keep the slices.
	base := &w.islands[baseId]
	bodies, contacts, joints := base.bodies, base.contacts, base.joints

	parents := w.splitParents[:0]
	for i := range bodies {
		parents = append(parents, i)
	}
	groupCount := len(bodies)
	union := func(bodyIdA, bodyIdB int) {
		indexA, indexB := w.bodies[bodyIdA].islandIndex, w.bodies[bodyIdB].islandIndex
		if indexA == nullIndex || indexB == nullIndex {
			// A static body does not join two groups.
			return
		}
		rootA, rootB := findRoot(parents, indexA), findRoot(parents, indexB)
		if rootA != rootB {
			// The first body stays the root, which fixes the order of the new
			// islands.
			parents[max(rootA, rootB)] = min(rootA, rootB)
			groupCount--
		}
	}
	for _, link := range contacts {
		union(link.bodyIdA, link.bodyIdB)
	}
	for _, link := range joints {
		union(link.bodyIdA, link.bodyIdB)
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
	islandOf := func(bodyIdA, bodyIdB int) int {
		if islandId := w.bodies[bodyIdA].islandId; islandId != nullIndex {
			return islandId
		}
		return w.bodies[bodyIdB].islandId
	}
	for _, link := range contacts {
		w.addLinkToIsland(islandOf(link.bodyIdA, link.bodyIdB), link)
	}
	for _, link := range joints {
		w.addJointToIsland(islandOf(link.bodyIdA, link.bodyIdB), link)
	}
	w.destroyIsland(baseId)
}
