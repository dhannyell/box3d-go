package b3

import "slices"

// SetUserData replaces the user data of the world.
func (id WorldId) SetUserData(userData any) { getWorldFromId(id).userData = userData }

// GetWorldCount returns the number of worlds that exist.
func GetWorldCount() int {
	count := 0
	for i := range worlds {
		if worlds[i].inUse {
			count++
		}
	}
	return count
}

// SetGravity changes the gravity, in meters per second squared. It does not wake
// the bodies that sleep.
func (id WorldId) SetGravity(gravity Vec3) {
	if !IsValidVec3(gravity) {
		panic("box3d: SetGravity needs a valid gravity")
	}
	w := getWorldFromId(id).mustBeUnlocked()
	w.record(opWorldSetGravity, &id, &gravity)
	w.gravity = gravity
}

// SetFrictionCallback sets the function that mixes the friction of two shapes.
// A nil callback goes back to the default, the square root of the product.
func (id WorldId) SetFrictionCallback(callback FrictionCallback) {
	if callback == nil {
		callback = defaultFrictionCallback
	}
	getWorldFromId(id).mustBeUnlocked().frictionCallback = callback
}

// SetRestitutionCallback sets the function that mixes the restitution of two
// shapes. A nil callback goes back to the default, the larger one.
func (id WorldId) SetRestitutionCallback(callback RestitutionCallback) {
	if callback == nil {
		callback = defaultRestitutionCallback
	}
	getWorldFromId(id).mustBeUnlocked().restitutionCallback = callback
}

// clampSetting returns a setting that is not negative.
func clampSetting(value float32, name string) float32 {
	if !IsValidFloat(value) {
		panic("box3d: " + name + " needs a valid number")
	}
	return MaxFloat(0, value)
}

// SetRestitutionThreshold sets the speed that two shapes need to bounce, in
// meters per second. With a very small value, the bodies do not fall asleep.
func (id WorldId) SetRestitutionThreshold(threshold float32) {
	w := getWorldFromId(id).mustBeUnlocked()
	w.restitutionThreshold = clampSetting(threshold, "SetRestitutionThreshold")
	w.record(opWorldSetRestitutionThreshold, &id, &w.restitutionThreshold)
}

// GetRestitutionThreshold returns the speed that two shapes need to bounce.
func (id WorldId) GetRestitutionThreshold() float32 { return getWorldFromId(id).restitutionThreshold }

// SetRestitutionIterations sets how many times a step solves the bounces. The
// limit is 63. See [WorldDef].RestitutionIterations.
func (id WorldId) SetRestitutionIterations(iterations int) {
	if iterations < 0 {
		panic("box3d: SetRestitutionIterations needs a count that is not negative")
	}
	w := getWorldFromId(id).mustBeUnlocked()
	w.restitutionIterations = min(iterations, maxRestitutionIterations)
	w.record(opWorldSetRestitutionIterations, &id, &w.restitutionIterations)
}

// GetRestitutionIterations returns how many times a step solves the bounces.
func (id WorldId) GetRestitutionIterations() int { return getWorldFromId(id).restitutionIterations }

// EnableRestitutionPropagation turns the propagation of the bounces on or off.
// See [WorldDef].EnableRestitutionPropagation.
func (id WorldId) EnableRestitutionPropagation(enable bool) {
	w := getWorldFromId(id).mustBeUnlocked()
	w.record(opWorldEnableRestitutionPropagation, &id, &enable)
	w.enableRestitutionPropagation = enable
}

// IsRestitutionPropagationEnabled reports whether the world propagates the
// bounces.
func (id WorldId) IsRestitutionPropagationEnabled() bool {
	return getWorldFromId(id).enableRestitutionPropagation
}

// SetHitEventThreshold sets the speed that two shapes need for a
// [ContactHitEvent], in meters per second.
func (id WorldId) SetHitEventThreshold(threshold float32) {
	w := getWorldFromId(id).mustBeUnlocked()
	w.hitEventThreshold = clampSetting(threshold, "SetHitEventThreshold")
	w.record(opWorldSetHitEventThreshold, &id, &w.hitEventThreshold)
}

// GetHitEventThreshold returns the speed that two shapes need for a hit event.
func (id WorldId) GetHitEventThreshold() float32 { return getWorldFromId(id).hitEventThreshold }

// SetContactTuning changes how the solver separates the shapes that overlap.
// See ContactHertz, ContactDampingRatio and ContactSpeed of [WorldDef]. The
// defaults are good for almost every game.
func (id WorldId) SetContactTuning(hertz, dampingRatio, contactSpeed float32) {
	hertz = clampSetting(hertz, "SetContactTuning")
	dampingRatio = clampSetting(dampingRatio, "SetContactTuning")
	contactSpeed = clampSetting(contactSpeed, "SetContactTuning")
	w := getWorldFromId(id).mustBeUnlocked()
	w.record(opWorldSetContactTuning, &id, &hertz, &dampingRatio, &contactSpeed)
	w.contactHertz = hertz
	w.contactDampingRatio = dampingRatio
	w.contactSpeed = contactSpeed
}

// SetContactRecycleDistance sets how far a body can move before a step computes
// its contacts again, in meters. Zero computes them in every step. It starts at
// [ContactRecycleDistance].
func (id WorldId) SetContactRecycleDistance(distance float32) {
	w := getWorldFromId(id).mustBeUnlocked()
	w.contactRecycleDistance = clampSetting(distance, "SetContactRecycleDistance")
	w.record(opWorldSetContactRecycleDistance, &id, &w.contactRecycleDistance)
}

// GetContactRecycleDistance returns how far a body can move before a step
// computes its contacts again.
func (id WorldId) GetContactRecycleDistance() float32 {
	return getWorldFromId(id).contactRecycleDistance
}

// SetMaximumLinearSpeed sets the speed limit of the bodies, in meters per
// second.
func (id WorldId) SetMaximumLinearSpeed(speed float32) {
	if !IsValidFloat(speed) || speed <= 0 {
		panic("box3d: SetMaximumLinearSpeed needs a positive speed")
	}
	w := getWorldFromId(id).mustBeUnlocked()
	w.record(opWorldSetMaximumLinearSpeed, &id, &speed)
	w.maxLinearSpeed = speed
}

// GetMaximumLinearSpeed returns the speed limit of the bodies.
func (id WorldId) GetMaximumLinearSpeed() float32 { return getWorldFromId(id).maxLinearSpeed }

// SetIsotropicInertiaTolerance changes which bodies get a gyroscopic torque,
// from 0 to 1. Only a body whose mass changes after this call uses it. See
// [WorldDef].IsotropicInertiaTolerance.
func (id WorldId) SetIsotropicInertiaTolerance(tolerance float32) {
	tolerance = MinFloat(1, clampSetting(tolerance, "SetIsotropicInertiaTolerance"))
	w := getWorldFromId(id).mustBeUnlocked()
	w.record(opWorldSetIsotropicInertiaTolerance, &id, &tolerance)
	w.isotropicInertiaTolerance = tolerance
}

// GetIsotropicInertiaTolerance returns the tolerance of the gyroscopic torque.
func (id WorldId) GetIsotropicInertiaTolerance() float32 {
	return getWorldFromId(id).isotropicInertiaTolerance
}

// GetBounds returns a box around every shape, with a margin. A world without
// shapes gives an empty box at the origin.
func (id WorldId) GetBounds() AABB {
	bounds, _ := getWorldFromId(id).mustBeUnlocked().bounds()
	return bounds
}

// bounds returns false when the world has no shapes.
func (w *world) bounds() (bounds AABB, ok bool) {
	for i := range w.broadPhase.trees {
		tree := &w.broadPhase.trees[i]
		if tree.GetProxyCount() == 0 {
			continue
		}
		if ok {
			bounds = AABBUnion(bounds, tree.GetRootBounds())
		} else {
			bounds = tree.GetRootBounds()
		}
		ok = true
	}
	return bounds, ok
}

// GetCounters returns the size of the world, for example to show it on the
// screen.
func (id WorldId) GetCounters() Counters {
	w := getWorldFromId(id).mustBeUnlocked()
	trees := &w.broadPhase.trees
	counters := Counters{
		ColorCounts:          make([]int, len(w.constraintGraph)),
		BodyCount:            w.bodyIdPool.count(),
		ShapeCount:           w.shapeIdPool.count(),
		ContactCount:         w.contactIdPool.count(),
		JointCount:           w.jointIdPool.count(),
		IslandCount:          w.islandIdPool.count(),
		AwakeContactCount:    len(w.fixedSets[awakeSet].contactIndices),
		RecycledContactCount: w.recycledContactCount,
		StaticTreeHeight:     trees[StaticBody].GetHeight(),
		TreeHeight:           max(trees[DynamicBody].GetHeight(), trees[KinematicBody].GetHeight()),
		SATCallCount:         w.satCallCount,
		SATCacheHitCount:     w.satCacheHitCount,
		ManifoldCounts:       slices.Clone(w.manifoldCounts[:]),
		DistanceIterations:   w.toiIterations.distance,
		PushBackIterations:   w.toiIterations.pushBack,
		RootIterations:       w.toiIterations.root,
	}
	for i := range w.constraintGraph {
		color := &w.constraintGraph[i]
		counters.ColorCounts[i] = len(color.contacts) + len(color.meshContacts) + len(color.joints)
		counters.AwakeContactCount += len(color.contacts) + len(color.meshContacts)
	}
	return counters
}

// GetMaxCapacity returns the largest size of the world at the start of a step.
// Give it to [WorldDef].Capacity, and the next world does not copy memory while
// it grows.
func (id WorldId) GetMaxCapacity() Capacity { return getWorldFromId(id).mustBeUnlocked().maxCapacity }

func (w *world) updateMaxCapacity() {
	c := &w.maxCapacity
	staticBodyCount := len(w.fixedSets[staticSet].bodySims)
	c.StaticShapeCount = max(c.StaticShapeCount, w.broadPhase.trees[StaticBody].GetProxyCount())
	c.DynamicShapeCount = max(c.DynamicShapeCount, w.broadPhase.trees[DynamicBody].GetProxyCount())
	c.StaticBodyCount = max(c.StaticBodyCount, staticBodyCount)
	c.DynamicBodyCount = max(c.DynamicBodyCount, w.bodyIdPool.count()-staticBodyCount)
	c.ContactCount = max(c.ContactCount, w.contactIdPool.count())
}

// SetWorkerCount changes the number of goroutines that step the world. See
// [WorldDef].WorkerCount.
func (id WorldId) SetWorkerCount(count int) {
	getWorldFromId(id).mustBeUnlocked().setWorkerCount(count)
}

// GetWorkerCount returns the number of goroutines that step the world.
func (id WorldId) GetWorkerCount() int { return getWorldFromId(id).executor.workerCount }

func (w *world) setWorkerCount(requested int) {
	count := effectiveWorkerCount(requested)
	if count == w.executor.workerCount {
		return
	}
	w.executor.stop()
	w.executor.workerCount = count
	w.workerContexts = make([]workerContext, count)
}
