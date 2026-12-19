package b3

// solverSet keeps the bodies that the solver handles together next to each
// other in memory. There is one set for the static bodies, one for the
// disabled bodies, one for the awake bodies and one for each group of bodies
// that sleeps.
type solverSet struct {
	bodySims []bodySim

	// bodyStates follows bodySims in the awake set. The other sets have none.
	bodyStates []bodyState

	// contactIndices holds the contacts that do not touch. A contact between
	// sleeping bodies is in the disabled set.
	contactIndices []int

	// setIndex is nullIndex in a free slot.
	setIndex int
}

// wakeSolverSet moves the bodies of a sleeping set to the awake set, and
// their contacts too.
func (w *world) wakeSolverSet(setIndex int) {
	awake := &w.fixedSets[awakeSet]
	for _, sim := range w.solverSet(setIndex).bodySims {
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
			if c.setIndex != disabledSet {
				continue
			}
			w.removeContactIndex(&w.fixedSets[disabledSet], c.localIndex)
			c.setIndex = awakeSet
			c.localIndex = len(awake.contactIndices)
			awake.contactIndices = append(awake.contactIndices, c.contactId)
		}
	}
	w.destroySolverSet(setIndex)
}

func (w *world) destroySolverSet(setIndex int) {
	w.solverSetIdPool.free(setIndex)
	*w.solverSet(setIndex) = solverSet{setIndex: nullIndex}
}
