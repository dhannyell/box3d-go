package b3

import "math/bits"

// contactBodySim finds the sim of a body from its number in a contact. See
// encodeBodySimIndex.
func (w *world) contactBodySim(encoded, bodyId int) *bodySim {
	switch {
	case encoded >= 0:
		return &w.fixedSets[awakeSet].bodySims[encoded]
	case encoded < nullIndex:
		return &w.fixedSets[staticSet].bodySims[-encoded-2]
	}
	return w.bodySim(&w.bodies[bodyId])
}

// collide finds the points of every awake contact, and then handles the
// contacts that begin or end. With deferRecycled, the solver updates the
// contacts that did not move much.
func (w *world) collide(context *stepContext, deferRecycled bool) {
	contactIds := w.collideContacts[:0]
	for i := range w.constraintGraph {
		contactIds = append(contactIds, w.constraintGraph[i].contacts...)
		contactIds = append(contactIds, w.constraintGraph[i].meshContacts...)
	}
	contactIds = append(contactIds, w.fixedSets[awakeSet].contactIndices...)
	w.collideContacts = contactIds
	context.deferRecycled = deferRecycled
	if len(contactIds) == 0 {
		// As in the reference, the counts of the narrow phase stay from the
		// last step with contacts.
		w.recycledContactCount = 0
		return
	}

	workers := w.workerContexts[:w.executor.activeWorkerCount()]
	for i := range workers {
		workers[i].changedContacts.reset(len(w.contacts))
		workers[i].recycledContactCount = 0
		workers[i].manifoldCounts = [maxManifolds]int{}
		workers[i].meshScratch.satCalls, workers[i].meshScratch.satCacheHits = 0, 0
	}
	w.executor.parallelFor(len(contactIds), collideMinRange, collideTask, context)

	changed := &workers[0].changedContacts
	w.recycledContactCount = workers[0].recycledContactCount
	for i := 1; i < len(workers); i++ {
		changed.union(&workers[i].changedContacts)
		w.recycledContactCount += workers[i].recycledContactCount
	}
	w.satCallCount, w.satCacheHitCount, w.manifoldCounts = 0, 0, [maxManifolds]int{}
	for i := range workers {
		// A step without time does not count its hull tests.
		if deferRecycled {
			w.satCallCount += workers[i].meshScratch.satCalls
			w.satCacheHitCount += workers[i].meshScratch.satCacheHits
		}
		for j, count := range workers[i].manifoldCounts {
			w.manifoldCounts[j] += count
		}
	}
	w.updateChangedContacts(changed)
}

// collideMinRange is the smallest block of contacts for one worker.
const collideMinRange = 20

func collideTask(startIndex, endIndex, workerIndex int, context *stepContext) {
	w := context.world
	worker := &w.workerContexts[workerIndex]
	for _, contactId := range w.collideContacts[startIndex:endIndex] {
		c := &w.contacts[contactId]
		if w.collideContact(c, context.deferRecycled, &worker.meshScratch) {
			worker.recycledContactCount++
		}
		if n := min(len(c.manifolds), maxManifolds); n > 0 && c.flags&simDisjoint == 0 {
			worker.manifoldCounts[n-1]++
		}
		if c.flags&simChanged != 0 {
			worker.changedContacts.set(contactId)
		}
	}
}

// collideContact updates one contact, and reports whether it kept the old
// manifolds. It writes nothing else but the scratch memory of a mesh, so many
// workers can run it when each one has its own.
func (w *world) collideContact(c *contact, deferRecycled bool, scratch *meshScratch) (recycled bool) {
	if !boxesOverlap(&w.fatAABBs[c.shapeIdA], &w.fatAABBs[c.shapeIdB]) {
		c.flags |= simDisjoint
		return false
	}

	simA := w.contactBodySim(c.encodedBodySimA, c.edges[0].bodyId)
	simB := w.contactBodySim(c.encodedBodySimB, c.edges[1].bodyId)
	relativePose := InvMulTransforms(simA.transform, simB.transform)
	if c.canRecycle(simA, simB, relativePose, w.contactRecycleDistance) {
		if len(c.manifolds) > 0 {
			if deferRecycled {
				c.flags |= simRecycled
			} else {
				c.updateRecycledManifolds(simA, simB)
			}
		}
		return true
	}

	wasTouching := c.flags&simTouchingFlag != 0
	c.flags |= relativeTransformValid
	c.cachedRotationA = simA.transform.Q
	c.cachedRotationB = simB.transform.Q
	c.cachedRelativePose = relativePose

	touching := w.updateContact(c, simA, simB, scratch)
	if touching && !wasTouching {
		c.flags |= simStartedTouching
	} else if !touching && wasTouching {
		c.flags |= simStoppedTouching
	}
	for i := range c.manifolds {
		manifold := &c.manifolds[i]
		for j := range manifold.PointCount {
			manifold.Points[j].baseSeparation = manifold.Points[j].Separation
		}
	}
	return false
}

// canRecycle reports whether the bodies moved so little, since the manifolds
// were computed, that the points still fit. A tolerance of zero always fails.
func (c *contact) canRecycle(simA, simB *bodySim, relativePose Transform, tolerance float32) bool {
	const needed = relativeTransformValid | contactRecycleFlag
	if c.flags&needed != needed || (simA.flags|simB.flags)&isFast != 0 {
		return false
	}

	// Shapes that do not touch have no point to update, so they must not get
	// close enough for one.
	if c.flags&simTouchingFlag == 0 {
		tolerance = MinFloat(tolerance, SpeculativeDistance)
	}

	// The product of two unit quaternions is the cosine of half the angle
	// between them. The square removes its sign.
	cosA := DotQuat(simA.transform.Q, c.cachedRotationA)
	cosB := DotQuat(simB.transform.Q, c.cachedRotationB)
	distanceSq := relativePose.P.DistanceSq(c.cachedRelativePose.P)
	if !(MinFloat(float32(cosA*cosA), float32(cosB*cosB)) > contactRecycleAngularDistance) ||
		!(distanceSq < tolerance*tolerance) {
		return false
	}

	// The farthest point of the larger body moves by this arc. The vector part
	// of a small rotation is half of its angle.
	var maxExtent Vec3
	if c.encodedBodySimA >= nullIndex {
		maxExtent = simA.maxExtent
	}
	if c.encodedBodySimB >= nullIndex {
		maxExtent = Max(maxExtent, simB.maxExtent)
	}
	rotation := InvMulQuat(c.cachedRelativePose.Q, relativePose.Q)
	halfArc := modifiedCross(Abs(rotation.V), maxExtent)
	slack := tolerance - sqrt(distanceSq)
	return 4*halfArc.LenSq() < slack*slack
}

// updateChangedContacts moves the contacts that begin or end between the graph,
// the sets and the islands. It goes by contact id, because the order is part of
// the state of the world.
func (w *world) updateChangedContacts(changed *bitSet) {
	for i, word := range changed.words {
		for ; word != 0; word &= word - 1 {
			c := &w.contacts[64*i+bits.TrailingZeros64(word)]
			switch {
			case c.flags&simDisjoint != 0:
				w.destroyContact(c, false)
			case c.flags&simStartedTouching != 0:
				w.beginTouch(c)
			default:
				w.endTouch(c)
			}
		}
	}
}

func (w *world) beginTouch(c *contact) {
	c.flags &^= simStartedTouching
	c.flags |= contactTouchingFlag
	if c.flags&contactEnableContactEvents != 0 {
		w.contactBeginEvents = append(w.contactBeginEvents, ContactBeginTouchEvent{
			ShapeIdA:  w.makeShapeId(&w.shapes[c.shapeIdA]),
			ShapeIdB:  w.makeShapeId(&w.shapes[c.shapeIdB]),
			ContactId: w.makeContactId(c),
		})
	}

	// This can wake a body, so it comes before the graph, which keeps the
	// place of the body.
	w.linkIslands(c)
	w.removeContactIndex(c)
	w.addContactToGraph(c)
}

func (w *world) endTouch(c *contact) {
	c.flags &^= simStoppedTouching | contactTouchingFlag
	w.reportEndTouch(c)
	w.unlinkIsland(c)
	w.removeContactFromGraph(c)
	w.addContactIndex(awakeSet, c)
}

// reportEndTouch adds an end event, if the shapes ask for it.
func (w *world) reportEndTouch(c *contact) {
	if c.flags&contactEnableContactEvents == 0 {
		return
	}
	events := &w.contactEndEvents[w.endEventIndex]
	*events = append(*events, ContactEndTouchEvent{
		ShapeIdA:  w.makeShapeId(&w.shapes[c.shapeIdA]),
		ShapeIdB:  w.makeShapeId(&w.shapes[c.shapeIdB]),
		ContactId: w.makeContactId(c),
	})
}

// GetContactEvents returns the contacts that began, ended or hit in the last
// step. A shape reports them when its [ShapeDef] has EnableContactEvents or
// EnableHitEvents.
// The slices are valid until the next step or [WorldId.RestoreFromSnapshot].
func (id WorldId) GetContactEvents() ContactEvents {
	w := getWorldFromId(id).mustBeUnlocked()
	return ContactEvents{
		BeginEvents: w.contactBeginEvents,
		HitEvents:   w.contactHitEvents,
		EndEvents:   w.contactEndEvents[1-w.endEventIndex],
	}
}
