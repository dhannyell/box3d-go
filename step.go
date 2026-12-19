package b3

// stepContext holds what the stages of one step share.
type stepContext struct {
	world *world

	dt    float32
	invDt float32

	// h is the time of one sub-step.
	h float32

	subStepCount int

	// The bodies of the awake set. The two slices have the same order.
	sims   []bodySim
	states []bodyState
}

// Step moves the world forward by timeStep seconds. Use the same time step for
// every call, usually 1.0/60. Each step solves subStepCount smaller steps,
// usually 4: more of them cost time and gain accuracy. A time step of zero
// moves nothing.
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

	w.bodyMoveEvents = w.bodyMoveEvents[:0]
	if timeStep == 0 {
		return
	}

	w.locked = true
	w.solve(&stepContext{
		world:        w,
		dt:           timeStep,
		invDt:        1 / timeStep,
		h:            timeStep / float32(subStepCount),
		subStepCount: subStepCount,
	})
	w.endEventIndex = 1 - w.endEventIndex
	w.contactEndEvents[w.endEventIndex] = w.contactEndEvents[w.endEventIndex][:0]
	w.locked = false
}

// GetBodyEvents returns the bodies that the last step moved. It is the fast
// way to update the objects of an application.
func (id WorldId) GetBodyEvents() BodyEvents {
	return BodyEvents{MoveEvents: getWorldFromId(id).mustBeUnlocked().bodyMoveEvents}
}
