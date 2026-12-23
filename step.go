package b3

// stepContext holds what the stages of one step share.
type stepContext struct {
	world *world

	dt    float32
	invDt float32

	// h is the time of one sub-step, and invH is 1 / h.
	h    float32
	invH float32

	subStepCount int

	// The bodies of the awake set. The two slices have the same order.
	sims   []bodySim
	states []bodyState

	staticSims []bodySim

	contactSoftness softness
	staticSoftness  softness

	// warmStartScale is zero when the world does not use warm starting.
	warmStartScale float32

	// The prepare stage looks for these, so that a step can skip their stages.
	anyRestitution bool
	anyHitEvents   bool

	// deferRecycled lets the solver update the contacts that did not move much.
	deferRecycled bool

	// bullets holds the fast bullets, by their index in sims.
	bullets []int
}

// Step moves the world forward by timeStep seconds. Use the same time step for
// every call, usually 1.0/60. Each step solves subStepCount smaller steps,
// usually 4: more of them cost time and gain accuracy. A time step of zero
// moves nothing, but still finds the shapes that touch.
//
// The order of the calls on a world is part of its state. Two worlds that get
// the same calls in the same order stay equal, bit for bit.
func (id WorldId) Step(timeStep float32, subStepCount int) {
	if !isValidNonNegative(timeStep) {
		panic("box3d: Step needs a time step that is not negative")
	}
	if subStepCount < 1 {
		panic("box3d: Step needs at least one sub-step")
	}
	w := getWorldFromId(id).mustBeUnlocked()
	w.record(opStep, &id, &timeStep, &subStepCount)
	start := now()
	w.profile = Profile{}
	mark := start

	w.bodyMoveEvents = w.bodyMoveEvents[:0]
	w.sensorBeginEvents = w.sensorBeginEvents[:0]
	w.contactBeginEvents = w.contactBeginEvents[:0]
	w.contactHitEvents = w.contactHitEvents[:0]
	w.jointEvents = w.jointEvents[:0]
	w.invH = 0
	w.invDt = 0
	w.updateMaxCapacity()
	w.locked = true
	w.executor.serial = len(w.fixedSets[awakeSet].bodySims) < serialBodyThreshold

	// The workers keep a pointer to the context, so it lives in the world.
	context := &w.stepContext
	*context = stepContext{world: w}
	w.updatePairs(context)
	w.profile.Pairs = lap(&mark)
	if timeStep > 0 {
		*context = w.makeStepContext(timeStep, subStepCount)
	}
	w.collide(context, timeStep > 0)
	w.profile.Collide = lap(&mark)
	if timeStep > 0 {
		w.invH = context.invH
		w.invDt = context.invDt
		w.solve(context)
	}
	if w.broadPhase.rebuildPending {
		// The step did not reach the solver.
		w.rebuildTrees()
	}
	w.profile.Solve = lap(&mark)
	w.updateSensors(context)
	w.profile.Sensors = lap(&mark)
	w.endEventIndex = 1 - w.endEventIndex
	w.sensorEndEvents[w.endEventIndex] = w.sensorEndEvents[w.endEventIndex][:0]
	w.contactEndEvents[w.endEventIndex] = w.contactEndEvents[w.endEventIndex][:0]
	w.profile.Step = lap(&start)
	w.locked = false
	w.recordStepEnd()
}

// GetProfile returns the times of the last step. They change from run to run,
// and never change a result.
func (id WorldId) GetProfile() Profile { return getWorldFromId(id).mustBeUnlocked().profile }

func (w *world) makeStepContext(timeStep float32, subStepCount int) stepContext {
	context := stepContext{
		world:        w,
		dt:           timeStep,
		invDt:        1 / timeStep,
		h:            timeStep / float32(subStepCount),
		subStepCount: subStepCount,
		bullets:      w.bullets[:0],
	}
	context.invH = float32(float32(subStepCount) * context.invDt)
	if w.enableWarmStarting {
		context.warmStartScale = 1
	}

	// A spring much faster than the sub-steps cannot work.
	hertz := MinFloat(w.contactHertz, float32(0.125*context.invH))
	context.contactSoftness = makeSoft(hertz, w.contactDampingRatio, context.h)
	context.staticSoftness = makeSoft(float32(2*hertz), float32(0.5*w.contactDampingRatio), context.h)
	return context
}

// solverSim returns the sim of an awake body. Any other body gives a zero sim,
// which nothing can move.
func (context *stepContext) solverSim(index int) *bodySim {
	if index == nullIndex {
		return &zeroSim
	}
	return &context.sims[index]
}

// encodedSim returns the body of an index from encodeBodySimIndex. A contact in
// the constraint graph only has awake and static bodies.
func (context *stepContext) encodedSim(index int) *bodySim {
	if index >= 0 {
		return &context.sims[index]
	}
	return &context.staticSims[-index-2]
}

// GetBodyEvents returns the bodies that the last step moved. It is the fast
// way to update the objects of an application.
// The slice is valid until the next step or [WorldId.RestoreFromSnapshot].
func (id WorldId) GetBodyEvents() BodyEvents {
	return BodyEvents{MoveEvents: getWorldFromId(id).mustBeUnlocked().bodyMoveEvents}
}
