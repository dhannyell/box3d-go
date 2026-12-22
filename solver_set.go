package b3

// solverSet keeps the bodies that the solver handles together next to each
// other in memory. There is one set for the static bodies, one for the
// disabled bodies, one for the awake bodies and one for each group of bodies
// that sleeps.
type solverSet struct {
	bodySims []bodySim

	// bodyStates follows bodySims in the awake set. The other sets have none.
	bodyStates []bodyState

	// contactIndices holds the contacts that touch in a sleeping set, and the
	// contacts that do not touch in the awake set. The disabled set holds the
	// contacts between sleeping bodies that do not touch.
	contactIndices []int

	// joints holds the ids of the joints. It is empty in the awake set, whose
	// joints are in the constraint graph.
	joints []int

	// islandIds is empty in the static and in the disabled set.
	islandIds []int

	// setIndex is nullIndex in a free slot.
	setIndex int
}

// createSleepingSet returns the index of an empty set.
func (w *world) createSleepingSet() int {
	setIndex := w.solverSetIdPool.alloc()
	if setIndex == w.solverSetCount() {
		w.sleepingSets = append(w.sleepingSets, solverSet{})
	}
	w.solverSet(setIndex).setIndex = setIndex
	return setIndex
}

// destroySolverSet frees a sleeping set. The slot keeps the memory, because
// bodies often sleep and wake again.
func (w *world) destroySolverSet(setIndex int) {
	set := w.solverSet(setIndex)
	*set = solverSet{
		setIndex:       nullIndex,
		bodySims:       set.bodySims[:0],
		contactIndices: set.contactIndices[:0],
		joints:         set.joints[:0],
		islandIds:      set.islandIds[:0],
	}
	w.solverSetIdPool.free(setIndex)
}

// addContactIndex puts a contact in the list of a set.
func (w *world) addContactIndex(setIndex int, c *contact) {
	set := w.solverSet(setIndex)
	c.setIndex = setIndex
	c.localIndex = len(set.contactIndices)
	set.contactIndices = append(set.contactIndices, c.contactId)
}

// removeContactIndex takes a contact out of the list of its set.
func (w *world) removeContactIndex(c *contact) {
	set := w.solverSet(c.setIndex)
	var movedIndex int
	set.contactIndices, movedIndex = removeSwap(set.contactIndices, c.localIndex)
	if movedIndex != nullIndex {
		w.contacts[set.contactIndices[c.localIndex]].localIndex = c.localIndex
	}
}

// addJointIndex puts a joint in the list of a set.
func (w *world) addJointIndex(setIndex int, j *joint) {
	set := w.solverSet(setIndex)
	j.setIndex = setIndex
	j.localIndex = len(set.joints)
	set.joints = append(set.joints, j.jointId)
}

// removeJointIndex takes a joint out of the list of its set.
func (w *world) removeJointIndex(j *joint) {
	set := w.solverSet(j.setIndex)
	var movedIndex int
	set.joints, movedIndex = removeSwap(set.joints, j.localIndex)
	if movedIndex != nullIndex {
		w.joints[set.joints[j.localIndex]].localIndex = j.localIndex
	}
}

// addIslandId puts an island in the list of a set.
func (w *world) addIslandId(setIndex, islandId int) {
	set := w.solverSet(setIndex)
	w.islands[islandId].setIndex = setIndex
	w.islands[islandId].localIndex = len(set.islandIds)
	set.islandIds = append(set.islandIds, islandId)
}

// mergeSolverSets joins two sleeping sets, because a new joint connects them.
// The set with fewer bodies moves.
func (w *world) mergeSolverSets(setIndexA, setIndexB int) {
	bigIndex, smallIndex := setIndexA, setIndexB
	if len(w.solverSet(bigIndex).bodySims) < len(w.solverSet(smallIndex).bodySims) {
		bigIndex, smallIndex = smallIndex, bigIndex
	}
	big, small := w.solverSet(bigIndex), w.solverSet(smallIndex)
	for _, sim := range small.bodySims {
		b := &w.bodies[sim.bodyId]
		b.setIndex = bigIndex
		b.localIndex = len(big.bodySims)
		big.bodySims = append(big.bodySims, sim)
	}
	for _, contactId := range small.contactIndices {
		w.addContactIndex(bigIndex, &w.contacts[contactId])
	}
	for _, jointId := range small.joints {
		w.addJointIndex(bigIndex, &w.joints[jointId])
	}
	for _, islandId := range small.islandIds {
		w.addIslandId(bigIndex, islandId)
	}
	w.destroySolverSet(smallIndex)
}

// wakeSolverSet moves the bodies, the constraints and the islands of a sleeping
// set to the awake set.
func (w *world) wakeSolverSet(setIndex int) {
	set := w.solverSet(setIndex)
	awake := &w.fixedSets[awakeSet]
	for _, sim := range set.bodySims {
		b := &w.bodies[sim.bodyId]
		b.setIndex = awakeSet
		b.localIndex = len(awake.bodySims)
		b.sleepTime = 0
		awake.bodySims = append(awake.bodySims, sim)
		awake.bodyStates = append(awake.bodyStates, bodyState{deltaRotation: QuatIdentity(), flags: b.flags})

		w.refreshBodyContactIndices(b)
		for key := b.headContactKey; key != nullIndex; {
			c := &w.contacts[key>>1]
			key = c.edges[key&1].nextKey
			if c.setIndex == disabledSet {
				w.removeContactIndex(c)
				w.addContactIndex(awakeSet, c)
			}
		}
	}

	for _, contactId := range set.contactIndices {
		w.addContactToGraph(&w.contacts[contactId])
	}
	for _, jointId := range set.joints {
		w.addJointToGraph(&w.joints[jointId])
	}
	for _, islandId := range set.islandIds {
		w.addIslandId(awakeSet, islandId)
	}
	w.destroySolverSet(setIndex)
}

// trySleepIsland moves an awake island to a set of its own. It does nothing
// when the island must split first.
func (w *world) trySleepIsland(islandId int) {
	island := &w.islands[islandId]
	if island.constraintRemoveCount > 0 && len(island.bodies) > 1 {
		return
	}

	setIndex := w.createSleepingSet()
	for _, bodyId := range island.bodies {
		w.sleepBody(&w.bodies[bodyId], setIndex)
	}
	for _, link := range island.contacts {
		c := &w.contacts[link.contactId]
		w.removeContactFromGraph(c)
		w.addContactIndex(setIndex, c)
	}
	for _, link := range island.joints {
		j := &w.joints[link.jointId]
		w.removeJointFromGraph(j)
		w.addJointIndex(setIndex, j)
	}

	w.removeIslandId(island)
	w.addIslandId(setIndex, islandId)
	if w.splitIslandId == islandId {
		w.splitIslandId = nullIndex
	}
}

// sleepBody moves an awake body to a sleeping set, as a part of
// trySleepIsland.
func (w *world) sleepBody(b *body, setIndex int) {
	// A step with a time of zero has no events, but keeps the old index.
	if i := b.bodyMoveIndex; i != nullIndex {
		if i < len(w.bodyMoveEvents) {
			w.bodyMoveEvents[i].FellAsleep = true
		}
		b.bodyMoveIndex = nullIndex
	}

	awake, set := &w.fixedSets[awakeSet], w.solverSet(setIndex)
	index := b.localIndex
	b.setIndex = setIndex
	b.localIndex = len(set.bodySims)
	set.bodySims = append(set.bodySims, awake.bodySims[index])

	var movedIndex int
	awake.bodySims, movedIndex = removeSwap(awake.bodySims, index)
	awake.bodyStates, _ = removeSwap(awake.bodyStates, index)
	if movedIndex != nullIndex {
		movedBody := &w.bodies[awake.bodySims[index].bodyId]
		movedBody.localIndex = index
		// The next bodies of the island lose their awake index anyway.
		if movedBody.islandId != b.islandId {
			w.refreshBodyContactIndices(movedBody)
		}
	}

	// A contact that does not touch can be between two islands. It sleeps with
	// the last one of them.
	w.refreshBodyContactIndices(b)
	for key := b.headContactKey; key != nullIndex; {
		c := &w.contacts[key>>1]
		other := &w.bodies[c.edges[key&1^1].bodyId]
		key = c.edges[key&1].nextKey
		if c.colorIndex == nullIndex && other.setIndex != awakeSet {
			w.removeContactIndex(c)
			w.addContactIndex(disabledSet, c)
		}
	}
}

// IsAwake reports whether the body is awake. A static body never is.
func (id BodyId) IsAwake() bool {
	_, b, _ := readBody(id)
	return b.setIndex == awakeSet
}

// SetAwake wakes a body, or puts it to sleep, with every body that it touches or
// that a joint connects to it.
// A static or a disabled body ignores it.
func (id BodyId) SetAwake(awake bool) {
	w, b := changeBody(id, awake)
	w.record(opBodySetAwake, &id, &awake)
	if awake || b.setIndex != awakeSet {
		return
	}
	if w.islands[b.islandId].constraintRemoveCount > 0 {
		w.splitIsland(b.islandId)
	}
	w.trySleepIsland(b.islandId)
}

// EnableSleeping lets the bodies at rest sleep. Turning it off wakes every
// body. After that, only SetAwake puts a body to sleep.
func (id WorldId) EnableSleeping(enable bool) {
	w := getWorldFromId(id).mustBeUnlocked()
	if enable == w.enableSleep {
		return
	}
	w.record(opWorldEnableSleeping, &id, &enable)
	w.enableSleep = enable
	if enable {
		return
	}
	for i := firstSleepingSet; i < w.solverSetCount(); i++ {
		if w.solverSet(i).setIndex != nullIndex {
			w.wakeSolverSet(i)
		}
	}
}

// IsSleepingEnabled reports whether the bodies at rest can sleep.
func (id WorldId) IsSleepingEnabled() bool { return getWorldFromId(id).enableSleep }

// GetAwakeBodyCount returns the number of bodies that the next step moves.
func (id WorldId) GetAwakeBodyCount() int {
	return len(getWorldFromId(id).fixedSets[awakeSet].bodySims)
}
