package b3

// maxWorlds is the size of the world registry.
const maxWorlds = 128

// The solver sets with a fixed index. Every later set holds sleeping bodies.
const (
	staticSet = iota
	disabledSet
	awakeSet
	firstSleepingSet
)

// world owns the bodies and the shapes of one simulation.
type world struct {
	bodyIdPool idPool

	// bodies is sparse: an id from the pool indexes it. The data that the
	// solver reads lives in the solver sets.
	bodies []body

	solverSetIdPool idPool
	fixedSets       [firstSleepingSet]solverSet
	sleepingSets    []solverSet

	islandIdPool idPool
	islands      []island

	// splitIslandId is the island that the next step splits, so that its parts
	// can sleep. It is nullIndex when there is none.
	splitIslandId int

	constraintGraph [graphColorCount]graphColor

	shapeIdPool idPool
	shapes      []shape

	// fatAABBs follows shapes. It is apart because the narrow phase reads only
	// the boxes.
	fatAABBs []AABB

	broadPhase broadPhase

	contactIdPool idPool
	contacts      []contact

	// pairs holds the shapes that have a contact already.
	pairs pairSet

	jointIdPool idPool
	joints      []joint

	sensors            []sensor
	sensorBeginEvents  []SensorBeginTouchEvent
	contactBeginEvents []ContactBeginTouchEvent
	contactHitEvents   []ContactHitEvent

	// The end events have two buffers. A step empties one, so that the events
	// between two steps stay until the end of the next step.
	contactEndEvents [2][]ContactEndTouchEvent
	sensorEndEvents  [2][]SensorEndTouchEvent
	endEventIndex    int

	// bodyMoveEvents has one event for each body of the last step.
	bodyMoveEvents []BodyMoveEvent

	jointEvents []JointEvent

	// The memory that a step uses. It stays for the next one.
	collideContacts []int
	splitParents    []int
	bullets         []int

	executor    executor
	solver      solverState
	stepContext stepContext

	// workerContexts has one context for each worker.
	workerContexts []workerContext

	wideConstraints     []contactConstraintW
	wideManifolds       []manifoldConstraintW
	overflowConstraints []contactConstraint
	overflowManifolds   []manifoldConstraint

	// hitContacts holds the ids of the contacts that can have a hit event.
	hitContacts   bitSet
	hitVelocities []bodyVelocity

	// loadedJoints holds the ids of the joints that passed a threshold.
	loadedJoints bitSet

	// invH is 1 / h in the last step, or zero when its time was zero. It turns
	// an impulse of a joint into a force.
	invH float32

	// invDt is 1 / dt in the last step, or zero when its time was zero.
	invDt float32

	recycledContactCount int
	maxCapacity          Capacity
	satCallCount         int
	satCacheHitCount     int
	manifoldCounts       [maxManifolds]int

	// toiIterations holds the largest counts since the world began.
	toiIterations toiIterations
	profile       Profile

	gravity                      Vec3
	hitEventThreshold            float32
	restitutionThreshold         float32
	restitutionIterations        int
	enableRestitutionPropagation bool
	maxLinearSpeed               float32
	isotropicInertiaTolerance    float32
	contactSpeed                 float32
	contactHertz                 float32
	contactDampingRatio          float32
	contactRecycleDistance       float32

	frictionCallback     FrictionCallback
	restitutionCallback  RestitutionCallback
	customFilterCallback CustomFilterCallback
	preSolveCallback     PreSolveCallback

	createDebugShape  func(shapeId ShapeId) any
	destroyDebugShape func(userShape any)

	// These hold the ids of what Draw already showed.
	drawnBodies, drawnJoints, drawnContacts, drawnIslands bitSet

	userData any

	// recording is nil most of the time.
	recording *Recording

	// generation grows when the slot is freed, so that an old id stops
	// working.
	generation uint16
	worldId    uint16

	enableSleep        bool
	enableContinuous   bool
	enableWarmStarting bool
	inUse              bool

	// locked is true while the world steps. A callback must not change it.
	locked bool
}

// maxRestitutionIterations caps WorldDef.RestitutionIterations.
const maxRestitutionIterations = 63

var worlds [maxWorlds]world

func defaultFrictionCallback(frictionA float32, _ uint64, frictionB float32, _ uint64) float32 {
	return sqrt(float32(frictionA * frictionB))
}

func defaultRestitutionCallback(restitutionA float32, _ uint64, restitutionB float32, _ uint64) float32 {
	return MaxFloat(restitutionA, restitutionB)
}

func getWorldFromId(id WorldId) *world {
	if !id.IsValid() {
		panic("box3d: the WorldId is null or its world was destroyed")
	}
	return &worlds[id.index1-1]
}

// getWorld finds the world of a body or a shape id.
func getWorld(index uint16) *world {
	if index >= maxWorlds || !worlds[index].inUse {
		panic("box3d: the world of the id was destroyed")
	}
	return &worlds[index]
}

func (w *world) mustBeUnlocked() *world {
	if w.locked {
		panic("box3d: a callback cannot change the world during a step")
	}
	return w
}

// solverSet returns a set. The pointer is valid until a new sleeping set
// appears.
func (w *world) solverSet(setIndex int) *solverSet {
	if setIndex < firstSleepingSet {
		return &w.fixedSets[setIndex]
	}
	return &w.sleepingSets[setIndex-firstSleepingSet]
}

func (w *world) solverSetCount() int { return firstSleepingSet + len(w.sleepingSets) }

// CreateWorld creates an empty world. Start the definition from
// [DefaultWorldDef]. At most 128 worlds can exist at once, and the id is null
// when there is no room. Do not create or destroy worlds from two goroutines
// at the same time.
func CreateWorld(def *WorldDef) WorldId {
	checkDef(def.internalValue)
	if !IsValidVec3(def.Gravity) {
		panic("box3d: WorldDef.Gravity is not valid")
	}
	if !IsValidFloat(def.RestitutionThreshold) {
		panic("box3d: WorldDef.RestitutionThreshold is not valid")
	}
	if def.RestitutionIterations < 0 {
		panic("box3d: WorldDef.RestitutionIterations is negative")
	}
	if !IsValidFloat(def.HitEventThreshold) {
		panic("box3d: WorldDef.HitEventThreshold is not valid")
	}
	if !IsValidFloat(def.ContactHertz) {
		panic("box3d: WorldDef.ContactHertz is not valid")
	}
	if !IsValidFloat(def.ContactDampingRatio) {
		panic("box3d: WorldDef.ContactDampingRatio is not valid")
	}
	if !IsValidFloat(def.ContactSpeed) {
		panic("box3d: WorldDef.ContactSpeed is not valid")
	}
	if !IsValidFloat(def.MaximumLinearSpeed) || def.MaximumLinearSpeed <= 0 {
		panic("box3d: WorldDef.MaximumLinearSpeed must be positive")
	}
	if !IsValidFloat(def.IsotropicInertiaTolerance) {
		panic("box3d: WorldDef.IsotropicInertiaTolerance is not valid")
	}

	worldId := nullIndex
	for i := range worlds {
		if !worlds[i].inUse {
			worldId = i
			break
		}
	}
	if worldId == nullIndex {
		return WorldId{}
	}

	capacity := def.Capacity
	bodyCapacity := max(16, capacity.StaticBodyCount+capacity.DynamicBodyCount)
	shapeCapacity := max(16, capacity.StaticShapeCount+capacity.DynamicShapeCount)
	awakeCapacity := max(16, capacity.DynamicBodyCount)
	contactCapacity := max(16, capacity.ContactCount)

	w := &worlds[worldId]
	*w = world{
		worldId:    uint16(worldId),
		generation: w.generation,
		inUse:      true,

		bodies:       make([]body, 0, bodyCapacity),
		sleepingSets: make([]solverSet, 0, 8),
		shapes:       make([]shape, 0, shapeCapacity),
		fatAABBs:     make([]AABB, 0, shapeCapacity),
		contacts:     make([]contact, 0, contactCapacity),
		pairs:        newPairSet(2 * contactCapacity),

		splitIslandId: nullIndex,

		createDebugShape:  def.CreateDebugShape,
		destroyDebugShape: def.DestroyDebugShape,

		gravity:                      def.Gravity,
		hitEventThreshold:            def.HitEventThreshold,
		restitutionThreshold:         def.RestitutionThreshold,
		restitutionIterations:        min(def.RestitutionIterations, maxRestitutionIterations),
		enableRestitutionPropagation: def.EnableRestitutionPropagation,
		maxLinearSpeed:               def.MaximumLinearSpeed,
		isotropicInertiaTolerance:    ClampFloat(def.IsotropicInertiaTolerance, 0, 1),
		contactSpeed:                 def.ContactSpeed,
		contactHertz:                 def.ContactHertz,
		contactDampingRatio:          def.ContactDampingRatio,
		contactRecycleDistance:       ContactRecycleDistance,
		userData:                     def.UserData,
		enableSleep:                  def.EnableSleep,
		enableContinuous:             def.EnableContinuous,
		enableWarmStarting:           true,
	}
	w.setWorkerCount(def.WorkerCount)

	// The pool starts at zero, so these are the fixed indices.
	for i := range w.fixedSets {
		w.fixedSets[i].setIndex = w.solverSetIdPool.alloc()
	}
	w.broadPhase.trees = [BodyTypeCount]DynamicTree{
		StaticBody:    makeDynamicTree(capacity.StaticShapeCount),
		KinematicBody: makeDynamicTree(0),
		DynamicBody:   makeDynamicTree(capacity.DynamicShapeCount),
	}
	w.fixedSets[staticSet].bodySims = make([]bodySim, 0, max(16, capacity.StaticBodyCount))
	w.fixedSets[awakeSet].bodySims = make([]bodySim, 0, awakeCapacity)
	w.fixedSets[awakeSet].bodyStates = make([]bodyState, 0, awakeCapacity)
	w.fixedSets[awakeSet].contactIndices = make([]int, 0, contactCapacity)

	id := w.makeWorldId()
	id.SetFrictionCallback(def.FrictionCallback)
	id.SetRestitutionCallback(def.RestitutionCallback)
	return id
}

// makeWorldId starts the index at one, so that the zero id is null.
func (w *world) makeWorldId() WorldId {
	return WorldId{index1: w.worldId + 1, generation: w.generation}
}

// DestroyWorld destroys a world with its bodies, its shapes and its joints. Every id of
// the world stops being valid.
func DestroyWorld(worldId WorldId) {
	w := getWorldFromId(worldId).mustBeUnlocked()
	w.stopRecording()
	for i := range w.shapes {
		w.destroyUserShape(&w.shapes[i])
	}
	w.executor.stop()
	*w = world{generation: w.generation + 1}
}

// IsValid reports whether the world exists.
func (id WorldId) IsValid() bool {
	if id.index1 < 1 || maxWorlds < id.index1 {
		return false
	}
	w := &worlds[id.index1-1]
	return w.inUse && id.generation == w.generation
}

// IsValid reports whether the body exists.
func (id BodyId) IsValid() bool {
	if maxWorlds <= id.world0 || id.index1 < 1 {
		return false
	}
	w := &worlds[id.world0]
	if len(w.bodies) < int(id.index1) {
		return false
	}
	b := &w.bodies[id.index1-1]
	return b.setIndex != nullIndex && b.generation == id.generation
}

// IsValid reports whether the shape exists.
func (id ShapeId) IsValid() bool {
	if maxWorlds <= id.world0 || id.index1 < 1 {
		return false
	}
	w := &worlds[id.world0]
	if len(w.shapes) < int(id.index1) {
		return false
	}
	s := &w.shapes[id.index1-1]
	return s.id != nullIndex && s.generation == id.generation
}

// IsValid reports whether the contact exists.
func (id ContactId) IsValid() bool {
	if maxWorlds <= id.world0 || id.index1 < 1 {
		return false
	}
	w := &worlds[id.world0]
	if len(w.contacts) < int(id.index1) {
		return false
	}
	c := &w.contacts[id.index1-1]
	return c.contactId != nullIndex && c.generation == id.generation
}

// SetCustomFilterCallback sets the function that can keep two shapes apart. A
// nil callback keeps every pair. Only the shapes with
// [ShapeDef].EnableCustomFiltering call it.
func (id WorldId) SetCustomFilterCallback(callback CustomFilterCallback) {
	getWorldFromId(id).mustBeUnlocked().customFilterCallback = callback
}

// SetPreSolveCallback sets the function that can turn off a contact. A nil
// callback keeps every contact. Only the shapes with
// [ShapeDef].EnablePreSolveEvents call it.
func (id WorldId) SetPreSolveCallback(callback PreSolveCallback) {
	getWorldFromId(id).mustBeUnlocked().preSolveCallback = callback
}

// GetGravity returns the gravity, in meters per second squared.
func (id WorldId) GetGravity() Vec3 { return getWorldFromId(id).gravity }

// EnableContinuous stops the fast bodies at the static ones, so that they do
// not pass through. It is on by default.
func (id WorldId) EnableContinuous(enable bool) {
	w := getWorldFromId(id).mustBeUnlocked()
	w.record(opWorldEnableContinuous, &id, &enable)
	w.enableContinuous = enable
}

// IsContinuousEnabled reports whether the world stops the fast bodies.
func (id WorldId) IsContinuousEnabled() bool { return getWorldFromId(id).enableContinuous }

// EnableWarmStarting lets the solver start from the impulses of the last step.
// It is on by default. Off, a stack of boxes is less stable, so turn it off only
// for a test.
func (id WorldId) EnableWarmStarting(enable bool) {
	w := getWorldFromId(id).mustBeUnlocked()
	w.record(opWorldEnableWarmStarting, &id, &enable)
	w.enableWarmStarting = enable
}

// IsWarmStartingEnabled reports whether the solver uses the last impulses.
func (id WorldId) IsWarmStartingEnabled() bool { return getWorldFromId(id).enableWarmStarting }

// GetUserData returns the user data of the definition.
func (id WorldId) GetUserData() any { return getWorldFromId(id).userData }
