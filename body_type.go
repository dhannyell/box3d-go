package b3

// transferBody moves a body to another set. The body must not have contacts.
func (w *world) transferBody(b *body, setIndex int) {
	if b.setIndex == setIndex {
		return
	}
	source, target := w.solverSet(b.setIndex), w.solverSet(setIndex)
	b.flags &^= bodyTransientFlags
	sim := source.bodySims[b.localIndex]
	sim.flags &^= isFast | bodyTransientFlags

	var movedIndex int
	source.bodySims, movedIndex = removeSwap(source.bodySims, b.localIndex)
	if movedIndex != nullIndex {
		movedBody := &w.bodies[source.bodySims[b.localIndex].bodyId]
		movedBody.localIndex = b.localIndex
		w.refreshBodyContactIndices(movedBody)
	}
	if b.setIndex == awakeSet {
		source.bodyStates, _ = removeSwap(source.bodyStates, b.localIndex)
	} else if setIndex == awakeSet {
		target.bodyStates = append(target.bodyStates, bodyState{deltaRotation: QuatIdentity(), flags: b.flags})
	}

	b.setIndex = setIndex
	b.localIndex = len(target.bodySims)
	target.bodySims = append(target.bodySims, sim)
}

// createBodyProxies puts the shapes of a body in the tree of its type.
func (w *world) createBodyProxies(b *body) {
	transform := w.bodySim(b).transform
	for shapeId := b.headShapeId; shapeId != nullIndex; shapeId = w.shapes[shapeId].nextShapeId {
		s := &w.shapes[shapeId]
		w.broadPhase.destroyShapeProxy(s)
		w.createShapeProxy(s, b.bodyType, transform, true)
	}
}

// SetType changes the type of the body, and computes its mass from the shapes.
// It costs almost as much as a new body. A body with a height field or
// a compound stays static.
func (id BodyId) SetType(bodyType BodyType) {
	if bodyType < 0 || BodyTypeCount <= bodyType {
		panic("box3d: SetType needs a valid type")
	}
	w, b := changeBody(id, false)
	oldType := b.bodyType
	if oldType == bodyType {
		return
	}
	for shapeId := b.headShapeId; shapeId != nullIndex && bodyType != StaticBody; shapeId = w.shapes[shapeId].nextShapeId {
		if t := w.shapes[shapeId].shapeType; t == HeightShape || t == CompoundShape {
			panic("box3d: SetType cannot move a body with a height field or a compound")
		}
	}
	w.record(opBodySetType, &id, &bodyType)
	setType := func() {
		b.bodyType = bodyType
		b.flags &^= dynamicFlag
		if bodyType == DynamicBody {
			b.flags |= dynamicFlag
		}
	}
	if b.setIndex == disabledSet {
		setType()
		w.updateBodyMassData(b)
		return
	}

	w.destroyBodyContacts(b, false)
	w.wakeBody(b)

	// The joints wait in the static set, so that they get their colors again.
	for key := b.headJointKey; key != nullIndex; {
		j := &w.joints[key>>1]
		key = j.edges[key&1].nextKey
		if j.setIndex == disabledSet {
			continue
		}
		w.wakeBody(&w.bodies[j.edges[0].bodyId])
		w.wakeBody(&w.bodies[j.edges[1].bodyId])
		if j.islandId != nullIndex {
			w.unlinkJointIsland(j)
		}
		w.transferJoint(j, staticSet)
	}

	setType()
	if bodyType == StaticBody {
		w.transferBody(b, staticSet)
		w.removeBodyFromIsland(b)
	} else {
		w.transferBody(b, awakeSet)
		if oldType == StaticBody {
			w.addBodyToIsland(w.createIsland(awakeSet), b)
		}
	}

	w.createBodyProxies(b)
	for key := b.headJointKey; key != nullIndex; {
		j := &w.joints[key>>1]
		key = j.edges[key&1].nextKey
		if j.setIndex != disabledSet && w.movesBody(j) {
			w.transferJoint(j, awakeSet)
			w.linkJointIsland(j)
		}
	}
	w.updateBodyMassData(b)
}

// IsEnabled reports whether the body is in the simulation.
func (id BodyId) IsEnabled() bool {
	_, b, _ := readBody(id)
	return b.setIndex != disabledSet
}

// Disable takes the body out of the simulation, with its shapes and its joints.
// The bodies that touch it wake up. It costs almost as much as [DestroyBody],
// but Enable brings the body back.
func (id BodyId) Disable() {
	w, b := changeBody(id, false)
	w.record(opBodyDisable, &id)
	if b.setIndex == disabledSet {
		return
	}
	w.destroyBodyContacts(b, true)
	for key := b.headJointKey; key != nullIndex; {
		j := &w.joints[key>>1]
		key = j.edges[key&1].nextKey
		if j.islandId != nullIndex {
			w.unlinkJointIsland(j)
		}
		w.transferJoint(j, disabledSet)
	}
	for shapeId := b.headShapeId; shapeId != nullIndex; shapeId = w.shapes[shapeId].nextShapeId {
		w.broadPhase.destroyShapeProxy(&w.shapes[shapeId])
	}
	w.removeBodyFromIsland(b)
	w.transferBody(b, disabledSet)
}

// Enable puts a disabled body back in the simulation. The body is awake and at
// rest. A joint comes back when both of its bodies are enabled.
func (id BodyId) Enable() {
	w, b := changeBody(id, false)
	w.record(opBodyEnable, &id)
	if b.setIndex != disabledSet {
		return
	}
	if b.bodyType == StaticBody {
		w.transferBody(b, staticSet)
	} else {
		w.transferBody(b, awakeSet)
		w.addBodyToIsland(w.createIsland(awakeSet), b)
	}
	w.createBodyProxies(b)

	for key := b.headJointKey; key != nullIndex; {
		j := &w.joints[key>>1]
		key = j.edges[key&1].nextKey
		bodyA, bodyB := &w.bodies[j.edges[0].bodyId], &w.bodies[j.edges[1].bodyId]
		if bodyA.setIndex == disabledSet || bodyB.setIndex == disabledSet {
			continue
		}
		if !w.movesBody(j) {
			w.transferJoint(j, staticSet)
			continue
		}
		setIndex := bodyA.setIndex
		if setIndex == staticSet {
			setIndex = bodyB.setIndex
		}
		w.transferJoint(j, setIndex)
		// An awake body wakes the other one here.
		w.linkJointIsland(j)
	}
}

// movesBody reports whether a joint can move one of its bodies.
func (w *world) movesBody(j *joint) bool {
	return w.bodies[j.edges[0].bodyId].bodyType == DynamicBody || w.bodies[j.edges[1].bodyId].bodyType == DynamicBody
}

// transferJoint moves a joint to another set. The graph holds the joints of the
// awake set.
func (w *world) transferJoint(j *joint, setIndex int) {
	if j.setIndex == setIndex {
		return
	}
	if j.setIndex == awakeSet {
		w.removeJointFromGraph(j)
	} else {
		w.removeJointIndex(j)
	}
	if setIndex == awakeSet {
		w.addJointToGraph(j)
	} else {
		w.addJointIndex(setIndex, j)
	}
}
