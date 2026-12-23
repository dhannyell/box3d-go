package b3

// The flags of a body. A copy lives in body, in bodySim and in bodyState.
const (
	fixedRotation uint32 = 0x00000001

	// isFast lives only on bodySim.
	isFast uint32 = 0x00000002

	isBullet uint32 = 0x00000004

	// isSpeedCapped marks a body that reached the speed limit in this step.
	isSpeedCapped uint32 = 0x00000008

	// hadTimeOfImpact marks a body that continuous collision stopped in this
	// step.
	hadTimeOfImpact uint32 = 0x00000010

	allowFastRotation uint32 = 0x00000020

	// dynamicFlag lets the solver skip the write to a kinematic body, which
	// the workers share.
	dynamicFlag uint32 = 0x00000080

	enableSleep            uint32 = 0x00000100
	enableContactRecycling uint32 = 0x00000200

	// dirtyMass marks a body with a shape whose mass it does not count yet.
	dirtyMass uint32 = 0x00000400

	enableGyroscopicTorque uint32 = 0x00000800

	// bodyTransientFlags last one step.
	bodyTransientFlags = isSpeedCapped | hadTimeOfImpact
)

// body holds what the solver does not read.
type body struct {
	userData any
	name     string

	// setIndex is the solver set, and localIndex the place of the sim and the
	// state in it. Both are nullIndex in a free slot.
	setIndex   int
	localIndex int

	headShapeId int
	shapeCount  int

	// headContactKey starts the list of contacts. See contactEdge.
	headContactKey int
	contactCount   int

	// headJointKey starts the list of joints. See jointEdge.
	headJointKey int
	jointCount   int

	// The island of the body, and the place in its bodies. A static or a
	// disabled body has none.
	islandId    int
	islandIndex int

	// bodyMoveIndex is the event of the last step that moved the body.
	bodyMoveIndex int

	sleepThreshold float32

	// sleepTime is how long the body has been slower than sleepThreshold.
	sleepTime float32

	// sleepVelocity is the speed that the last step compared with
	// sleepThreshold. Only debug draw reads it.
	sleepVelocity float32

	safetyFactor float32
	mass         float32

	id       int
	flags    uint32
	bodyType BodyType

	// generation grows when the slot is used again, so that an old id stops
	// working.
	generation uint16
}

// bodyState is what the constraint solver reads and writes. Only an awake body
// has one. It takes 64 bytes, so that a SIMD path can gather it.
type bodyState struct {
	linearVelocity  Vec3
	_               float32
	angularVelocity Vec3
	_               float32

	// The solver moves a body by a delta, which keeps the precision of a
	// position far from the origin.
	deltaPosition Vec3
	flags         uint32
	deltaRotation Quat
}

// bodySim holds the pose and the mass of a body.
type bodySim struct {
	transform WorldTransform

	// center is the center of mass in world space.
	center Pos

	flags     uint32
	minExtent float32
	maxExtent Vec3

	// rotation0 and center0 are the pose before the step, for continuous
	// collision.
	rotation0 Quat
	center0   Pos

	localCenter Vec3

	// force and torque act during the next step only.
	force  Vec3
	torque Vec3

	invMass float32

	// inertia is about the center of mass, in local space. A change of the
	// rotation must update invInertiaWorld.
	inertia         Mat3
	invInertiaLocal Mat3
	invInertiaWorld Mat3

	linearDamping  float32
	angularDamping float32
	gravityScale   float32

	bodyId int
}

func (w *world) bodyFromId(id BodyId) *body {
	if !id.IsValid() {
		panic("box3d: the BodyId is null or its body was destroyed")
	}
	return &w.bodies[id.index1-1]
}

func (w *world) bodySim(b *body) *bodySim {
	return &w.solverSet(b.setIndex).bodySims[b.localIndex]
}

// bodyState returns nil for a body that is not awake.
func (w *world) bodyState(b *body) *bodyState {
	if b.setIndex != awakeSet {
		return nil
	}
	return &w.fixedSets[awakeSet].bodyStates[b.localIndex]
}

// encodeBodySimIndex tells where the sim of a body is, so that a contact does
// not read the body. An awake body gives its local index. A static body gives
// a number below nullIndex. Any other body gives nullIndex.
func (b *body) encodeBodySimIndex() int {
	switch b.setIndex {
	case awakeSet:
		return b.localIndex
	case staticSet:
		return -b.localIndex - 2
	}
	return nullIndex
}

// refreshBodyContactIndices tells the contacts that the sim of a body moved.
func (w *world) refreshBodyContactIndices(b *body) {
	encoded := b.encodeBodySimIndex()
	for key := b.headContactKey; key != nullIndex; {
		c := &w.contacts[key>>1]
		if key&1 == 0 {
			c.encodedBodySimA = encoded
		} else {
			c.encodedBodySimB = encoded
		}
		key = c.edges[key&1].nextKey
	}
}

func (w *world) wakeBody(b *body) {
	if b.setIndex >= firstSleepingSet {
		w.wakeSolverSet(b.setIndex)
	}
}

// setBodyFlag turns a flag on or off in the body, the sim and the state.
func (w *world) setBodyFlag(b *body, flag uint32, on bool) {
	b.flags &^= flag
	if on {
		b.flags |= flag
	}
	w.syncBodyFlags(b)
}

// syncBodyFlags copies the flags of a body to its sim and its state.
func (w *world) syncBodyFlags(b *body) {
	sim := w.bodySim(b)
	sim.flags = sim.flags&(isFast|hadTimeOfImpact) | b.flags&^bodyTransientFlags
	if state := w.bodyState(b); state != nil {
		state.flags = b.flags &^ bodyTransientFlags
	}
}

func checkBodyDef(def *BodyDef) {
	checkDef(def.internalValue)
	if def.Type < 0 || BodyTypeCount <= def.Type {
		panic("box3d: BodyDef.Type is not valid")
	}
	if !IsValidVec3(def.Position) {
		panic("box3d: BodyDef.Position is not valid")
	}
	if !IsValidQuat(def.Rotation) {
		panic("box3d: BodyDef.Rotation is not a unit quaternion")
	}
	if !IsValidVec3(def.LinearVelocity) {
		panic("box3d: BodyDef.LinearVelocity is not valid")
	}
	if !IsValidVec3(def.AngularVelocity) {
		panic("box3d: BodyDef.AngularVelocity is not valid")
	}
	if !isValidNonNegative(def.LinearDamping) {
		panic("box3d: BodyDef.LinearDamping is negative or not valid")
	}
	if !isValidNonNegative(def.AngularDamping) {
		panic("box3d: BodyDef.AngularDamping is negative or not valid")
	}
	if !isValidNonNegative(def.SleepThreshold) {
		panic("box3d: BodyDef.SleepThreshold is negative or not valid")
	}
	if !isValidNonNegative(def.SafetyFactor) {
		panic("box3d: BodyDef.SafetyFactor is negative or not valid")
	}
	if !IsValidFloat(def.GravityScale) {
		panic("box3d: BodyDef.GravityScale is not valid")
	}
}

func isValidNonNegative(a float32) bool { return IsValidFloat(a) && a >= 0 }

// CreateBody creates a body without shapes. Start the definition from
// [DefaultBodyDef]. The package does not keep the definition.
func CreateBody(worldId WorldId, def *BodyDef) BodyId {
	checkBodyDef(def)
	w := getWorldFromId(worldId).mustBeUnlocked()

	var setId int
	switch {
	case !def.IsEnabled:
		setId = disabledSet
	case def.Type == StaticBody:
		setId = staticSet
	case def.IsAwake || !def.EnableSleep:
		setId = awakeSet
	default:
		// A body that starts asleep has a set of its own.
		setId = w.createSleepingSet()
	}

	var flags uint32
	setFlag := func(flag uint32, on bool) {
		if on {
			flags |= flag
		}
	}
	setFlag(fixedRotation, def.FixedRotation)
	setFlag(isBullet, def.IsBullet)
	setFlag(allowFastRotation, def.AllowFastRotation)
	setFlag(dynamicFlag, def.Type == DynamicBody)
	setFlag(enableSleep, def.EnableSleep)
	setFlag(enableContactRecycling, def.EnableContactRecycling)

	bodyId := w.bodyIdPool.alloc()
	set := w.solverSet(setId)
	set.bodySims = append(set.bodySims, bodySim{
		transform:      WorldTransform{P: def.Position, Q: def.Rotation},
		center:         def.Position,
		rotation0:      def.Rotation,
		center0:        def.Position,
		minExtent:      Huge,
		linearDamping:  def.LinearDamping,
		angularDamping: def.AngularDamping,
		gravityScale:   def.GravityScale,
		bodyId:         bodyId,
		flags:          flags,
	})

	if setId == awakeSet {
		state := bodyState{
			linearVelocity:  def.LinearVelocity,
			angularVelocity: def.AngularVelocity,
			deltaRotation:   QuatIdentity(),
			flags:           flags,
		}
		if def.FixedRotation {
			state.angularVelocity = Vec3{}
		}
		set.bodyStates = append(set.bodyStates, state)
	}

	if bodyId == len(w.bodies) {
		w.bodies = append(w.bodies, body{})
	}
	b := &w.bodies[bodyId]
	*b = body{
		userData:       def.UserData,
		name:           def.Name,
		setIndex:       setId,
		localIndex:     len(set.bodySims) - 1,
		headShapeId:    nullIndex,
		headContactKey: nullIndex,
		headJointKey:   nullIndex,
		islandId:       nullIndex,
		islandIndex:    nullIndex,
		bodyMoveIndex:  nullIndex,
		sleepThreshold: def.SleepThreshold,
		safetyFactor:   def.SafetyFactor,
		id:             bodyId,
		flags:          flags,
		bodyType:       def.Type,
		generation:     b.generation + 1,
	}
	if setId >= awakeSet {
		w.addBodyToIsland(w.createIsland(setId), b)
	}
	id := w.makeBodyId(b)
	w.record(opCreateBody, &worldId, def, &id)
	return id
}

func (w *world) makeBodyId(b *body) BodyId {
	return BodyId{index1: int32(b.id) + 1, world0: w.worldId, generation: b.generation}
}

// DestroyBody destroys a body with its shapes and its joints. It wakes the
// bodies that touch it, and the ones at the other end of its joints.
func DestroyBody(bodyId BodyId) {
	w := getWorld(bodyId.world0).mustBeUnlocked()
	b := w.bodyFromId(bodyId)
	w.record(opDestroyBody, &bodyId)

	for key := b.headJointKey; key != nullIndex; {
		j := &w.joints[key>>1]
		key = j.edges[key&1].nextKey
		w.destroyJoint(j, true)
	}
	w.destroyBodyContacts(b, true)
	for shapeId := b.headShapeId; shapeId != nullIndex; {
		next := w.shapes[shapeId].nextShapeId
		w.freeShape(&w.shapes[shapeId])
		shapeId = next
	}

	w.removeBodyFromIsland(b)

	set := w.solverSet(b.setIndex)
	var movedIndex int
	set.bodySims, movedIndex = removeSwap(set.bodySims, b.localIndex)
	if movedIndex != nullIndex {
		movedBody := &w.bodies[set.bodySims[b.localIndex].bodyId]
		movedBody.localIndex = b.localIndex
		w.refreshBodyContactIndices(movedBody)
	}

	if b.setIndex == awakeSet {
		set.bodyStates, _ = removeSwap(set.bodyStates, b.localIndex)
	} else if b.setIndex >= firstSleepingSet && len(set.bodySims) == 0 {
		w.destroySolverSet(b.setIndex)
	}

	// The slot keeps its generation and drops the references of the user.
	w.bodyIdPool.free(b.id)
	*b = body{setIndex: nullIndex, localIndex: nullIndex, id: nullIndex, generation: b.generation}
}

// updateIsotropicInertia turns the gyroscopic torque off for a body that is
// nearly a sphere. It compares the deviation of the principal inertias,
//
//	((I1 - I2)^2 + (I1 - I3)^2 + (I2 - I3)^2) / (I1^2 + I2^2 + I3^2)
//
// without computing them.
func (w *world) updateIsotropicInertia(b *body, sim *bodySim) {
	i := &sim.inertia
	mean := (i.Cx.X + i.Cy.Y + i.Cz.Z) / 3
	dx := i.Cx.X - mean
	dy := i.Cy.Y - mean
	dz := i.Cz.Z - mean
	offDiagonal := float32(i.Cy.X*i.Cy.X) + float32(i.Cz.X*i.Cz.X) + float32(i.Cz.Y*i.Cz.Y)
	deviation := float32(dx*dx) + float32(dy*dy) + float32(dz*dz) + float32(2*offDiagonal)

	tolerance := w.isotropicInertiaTolerance
	if b.flags&fixedRotation == 0 && 2*deviation > 3*tolerance*tolerance*mean*mean {
		b.flags |= enableGyroscopicTorque
	} else {
		b.flags &^= enableGyroscopicTorque
	}
	w.syncBodyFlags(b)
}

// turnInertia computes (R * I) * R^T. The other order of rotateInertia rounds
// differently. It writes the products out, because the matrix functions copy
// each matrix through the stack.
func turnInertia(result *Mat3, q Quat, inertia *Mat3) {
	r := MakeMatrixFromQuat(q)

	x, y, z := inertia.Cx.X, inertia.Cx.Y, inertia.Cx.Z
	xx := float32(r.Cx.X*x) + float32(r.Cy.X*y) + float32(r.Cz.X*z)
	xy := float32(r.Cx.Y*x) + float32(r.Cy.Y*y) + float32(r.Cz.Y*z)
	xz := float32(r.Cx.Z*x) + float32(r.Cy.Z*y) + float32(r.Cz.Z*z)
	x, y, z = inertia.Cy.X, inertia.Cy.Y, inertia.Cy.Z
	yx := float32(r.Cx.X*x) + float32(r.Cy.X*y) + float32(r.Cz.X*z)
	yy := float32(r.Cx.Y*x) + float32(r.Cy.Y*y) + float32(r.Cz.Y*z)
	yz := float32(r.Cx.Z*x) + float32(r.Cy.Z*y) + float32(r.Cz.Z*z)
	x, y, z = inertia.Cz.X, inertia.Cz.Y, inertia.Cz.Z
	zx := float32(r.Cx.X*x) + float32(r.Cy.X*y) + float32(r.Cz.X*z)
	zy := float32(r.Cx.Y*x) + float32(r.Cy.Y*y) + float32(r.Cz.Y*z)
	zz := float32(r.Cx.Z*x) + float32(r.Cy.Z*y) + float32(r.Cz.Z*z)

	x, y, z = r.Cx.X, r.Cy.X, r.Cz.X
	result.Cx.X = float32(xx*x) + float32(yx*y) + float32(zx*z)
	result.Cx.Y = float32(xy*x) + float32(yy*y) + float32(zy*z)
	result.Cx.Z = float32(xz*x) + float32(yz*y) + float32(zz*z)
	x, y, z = r.Cx.Y, r.Cy.Y, r.Cz.Y
	result.Cy.X = float32(xx*x) + float32(yx*y) + float32(zx*z)
	result.Cy.Y = float32(xy*x) + float32(yy*y) + float32(zy*z)
	result.Cy.Z = float32(xz*x) + float32(yz*y) + float32(zz*z)
	x, y, z = r.Cx.Z, r.Cy.Z, r.Cz.Z
	result.Cz.X = float32(xx*x) + float32(yx*y) + float32(zx*z)
	result.Cz.Y = float32(xy*x) + float32(yy*y) + float32(zy*z)
	result.Cz.Z = float32(xz*x) + float32(yz*y) + float32(zz*z)
}

func (sim *bodySim) updateInverseInertia() {
	if Det(sim.inertia) > 0 && sim.flags&fixedRotation == 0 {
		sim.invInertiaLocal = InvertT(sim.inertia)
		turnInertia(&sim.invInertiaWorld, sim.transform.Q, &sim.invInertiaLocal)
	} else {
		sim.invInertiaLocal = Mat3{}
		sim.invInertiaWorld = Mat3{}
	}
}

// moveCenterOfMass keeps the velocity field of the body. The anchors of the
// contacts start at the center, so no contact can recycle them.
func (w *world) moveCenterOfMass(b *body, sim *bodySim, localCenter Vec3) {
	oldCenter := sim.center
	sim.localCenter = localCenter
	sim.center = TransformPoint(sim.transform, localCenter)
	sim.center0 = sim.center

	if state := w.bodyState(b); state != nil {
		delta := Cross(state.angularVelocity, sim.center.Sub(oldCenter))
		state.linearVelocity = state.linearVelocity.Add(delta)
	}
	for key := b.headContactKey; key != nullIndex; {
		c := &w.contacts[key>>1]
		c.flags &^= relativeTransformValid
		key = c.edges[key&1].nextKey
	}
}

// updateExtents measures how far the shapes reach from a local center.
func (w *world) updateExtents(b *body, sim *bodySim, localCenter Vec3) {
	sim.minExtent = Huge
	sim.maxExtent = Vec3{}
	for shapeId := b.headShapeId; shapeId != nullIndex; shapeId = w.shapes[shapeId].nextShapeId {
		extent := w.shapes[shapeId].computeExtent(localCenter)
		sim.minExtent = MinFloat(sim.minExtent, extent.minExtent)
		sim.maxExtent = Max(sim.maxExtent, extent.maxExtent)
	}
}

// updateBodyMassData computes the mass of a body from its shapes.
func (w *world) updateBodyMassData(b *body) {
	sim := w.bodySim(b)

	b.flags &^= dirtyMass | enableGyroscopicTorque
	w.syncBodyFlags(b)

	b.mass = 0
	sim.inertia = Mat3{}
	sim.invMass = 0
	sim.invInertiaLocal = Mat3{}
	sim.invInertiaWorld = Mat3{}
	sim.localCenter = Vec3{}
	sim.minExtent = Huge
	sim.maxExtent = Vec3{}

	if b.headShapeId == nullIndex {
		return
	}

	if b.bodyType != DynamicBody {
		sim.center = sim.transform.P
		sim.center0 = sim.center

		// A kinematic body needs its extents to fall asleep.
		if b.bodyType == KinematicBody {
			w.updateExtents(b, sim, Vec3{})
		}
		return
	}

	// Most bodies have few shapes, and then this does not allocate.
	var buffer [8]MassData
	masses := buffer[:0]

	var localCenter Vec3
	for shapeId := b.headShapeId; shapeId != nullIndex; shapeId = w.shapes[shapeId].nextShapeId {
		s := &w.shapes[shapeId]
		if s.density == 0 {
			continue
		}
		massData := s.computeMass()
		b.mass += massData.Mass
		localCenter = MulAdd(localCenter, massData.Mass, massData.Center)
		masses = append(masses, massData)
	}

	if b.mass > 0 {
		sim.invMass = 1 / b.mass
		localCenter = localCenter.Mul(sim.invMass)
	}

	for _, massData := range masses {
		if massData.Mass == 0 {
			continue
		}
		offset := localCenter.Sub(massData.Center)
		inertia := AddMM(massData.Inertia, Steiner(massData.Mass, offset))
		sim.inertia = AddMM(sim.inertia, inertia)
	}

	sim.updateInverseInertia()
	w.moveCenterOfMass(b, sim, localCenter)
	w.updateExtents(b, sim, localCenter)
	w.updateIsotropicInertia(b, sim)
}

// readBody returns the world, the body and the sim of an id.
func readBody(id BodyId) (*world, *body, *bodySim) {
	w := getWorld(id.world0)
	b := w.bodyFromId(id)
	return w, b, w.bodySim(b)
}

// GetType returns the type of the body.
func (id BodyId) GetType() BodyType {
	_, b, _ := readBody(id)
	return b.bodyType
}

// GetName returns the name of the body. It is empty when there is none.
func (id BodyId) GetName() string {
	_, b, _ := readBody(id)
	return b.name
}

// GetUserData returns the user data of the body.
func (id BodyId) GetUserData() any {
	_, b, _ := readBody(id)
	return b.userData
}

// GetPosition returns the world position of the body origin.
func (id BodyId) GetPosition() Pos { return id.GetTransform().P }

// GetRotation returns the world rotation of the body.
func (id BodyId) GetRotation() Quat { return id.GetTransform().Q }

// GetTransform returns the position and the rotation of the body.
func (id BodyId) GetTransform() WorldTransform {
	_, _, sim := readBody(id)
	return sim.transform
}

// SetTransform moves the body. It costs almost as much as a new body, so
// create a body where it belongs instead.
func (id BodyId) SetTransform(position Pos, rotation Quat) {
	if !IsValidVec3(position) {
		panic("box3d: SetTransform needs a valid position")
	}
	if !IsValidQuat(rotation) {
		panic("box3d: SetTransform needs a unit quaternion")
	}
	w, b, sim := readBody(id)
	w.mustBeUnlocked()
	w.record(opBodySetTransform, &id, &position, &rotation)

	sim.transform = WorldTransform{P: position, Q: rotation}
	sim.center = TransformPoint(sim.transform, sim.localCenter)
	turnInertia(&sim.invInertiaWorld, rotation, &sim.invInertiaLocal)
	sim.rotation0 = rotation
	sim.center0 = sim.center

	for shapeId := b.headShapeId; shapeId != nullIndex; shapeId = w.shapes[shapeId].nextShapeId {
		s := &w.shapes[shapeId]
		s.aabb = s.computeFatAABB(sim.transform, SpeculativeDistance)
		if w.enlargeFatAABB(s) && s.proxyKey != nullIndex {
			tree, proxyId := w.broadPhase.shapeProxy(s)
			tree.moveProxy(proxyId, w.fatAABBs[shapeId], true)
		}
	}
}

// GetLinearVelocity returns the velocity of the center of mass, in meters per
// second. It is zero for a body that is not awake.
func (id BodyId) GetLinearVelocity() Vec3 {
	w, b, _ := readBody(id)
	if state := w.bodyState(b); state != nil {
		return state.linearVelocity
	}
	return Vec3{}
}

// GetAngularVelocity returns the angular velocity, in radians per second. It
// is zero for a body that is not awake.
func (id BodyId) GetAngularVelocity() Vec3 {
	w, b, _ := readBody(id)
	if state := w.bodyState(b); state != nil {
		return state.angularVelocity
	}
	return Vec3{}
}

// changeBody returns the world and the body of an id, for a call that changes
// the motion of the body. It wakes a sleeping body when wake is true.
func changeBody(id BodyId, wake bool) (*world, *body) {
	w := getWorld(id.world0).mustBeUnlocked()
	b := w.bodyFromId(id)
	if wake {
		w.wakeBody(b)
	}
	return w, b
}

// SetLinearVelocity sets the velocity of the center of mass, in meters per
// second. A velocity that is not zero wakes the body. A static or a disabled
// body ignores it.
func (id BodyId) SetLinearVelocity(linearVelocity Vec3) {
	if !IsValidVec3(linearVelocity) {
		panic("box3d: SetLinearVelocity needs a valid velocity")
	}
	w, b := changeBody(id, linearVelocity.LenSq() > 0)
	w.record(opBodySetLinearVelocity, &id, &linearVelocity)
	if state := w.bodyState(b); state != nil {
		state.linearVelocity = linearVelocity
	}
}

// SetAngularVelocity sets the angular velocity, in radians per second. A
// velocity that is not zero wakes the body. A static body, a disabled body and
// a body with a fixed rotation ignore it.
func (id BodyId) SetAngularVelocity(angularVelocity Vec3) {
	if !IsValidVec3(angularVelocity) {
		panic("box3d: SetAngularVelocity needs a valid velocity")
	}
	w, b, _ := readBody(id)
	w.mustBeUnlocked().record(opBodySetAngularVelocity, &id, &angularVelocity)
	if b.flags&fixedRotation != 0 {
		angularVelocity = Vec3{}
	}
	w, b = changeBody(id, angularVelocity.LenSq() != 0)
	if state := w.bodyState(b); state != nil {
		state.angularVelocity = angularVelocity
	}
}

// SetBullet turns the continuous collision against the bodies that move on or
// off. See [BodyDef].IsBullet.
func (id BodyId) SetBullet(flag bool) {
	w, b := changeBody(id, false)
	w.record(opBodySetBullet, &id, &flag)
	w.setBodyFlag(b, isBullet, flag)
}

// IsBullet reports whether the body is a bullet.
func (id BodyId) IsBullet() bool {
	_, b, _ := readBody(id)
	return b.flags&isBullet != 0
}

// ApplyForce pushes the body at a world point during the next step, in
// newtons. A point away from the center of mass also turns the body. A
// sleeping body ignores the force unless wake is true.
func (id BodyId) ApplyForce(force Vec3, point Pos, wake bool) {
	if !IsValidVec3(force) || !IsValidVec3(point) {
		panic("box3d: ApplyForce needs a valid force and point")
	}
	w, b := changeBody(id, wake)
	w.record(opBodyApplyForce, &id, &force, &point, &wake)
	if b.setIndex == awakeSet {
		sim := w.bodySim(b)
		sim.force = sim.force.Add(force)
		sim.torque = sim.torque.Add(Cross(point.Sub(sim.center), force))
	}
}

// ApplyForceToCenter pushes the body at its center of mass during the next
// step, in newtons. A sleeping body ignores the force unless wake is true.
func (id BodyId) ApplyForceToCenter(force Vec3, wake bool) {
	if !IsValidVec3(force) {
		panic("box3d: ApplyForceToCenter needs a valid force")
	}
	w, b := changeBody(id, wake)
	w.record(opBodyApplyForceToCenter, &id, &force, &wake)
	if b.setIndex == awakeSet {
		sim := w.bodySim(b)
		sim.force = sim.force.Add(force)
	}
}

// ApplyTorque turns the body during the next step, in newton meters. A
// sleeping body ignores the torque unless wake is true.
func (id BodyId) ApplyTorque(torque Vec3, wake bool) {
	if !IsValidVec3(torque) {
		panic("box3d: ApplyTorque needs a valid torque")
	}
	w, b := changeBody(id, wake)
	w.record(opBodyApplyTorque, &id, &torque, &wake)
	if b.setIndex == awakeSet {
		sim := w.bodySim(b)
		sim.torque = sim.torque.Add(torque)
	}
}

// GetMassData returns the mass, the local center of mass and the rotational
// inertia about it.
func (id BodyId) GetMassData() MassData {
	_, b, sim := readBody(id)
	return MassData{Mass: b.mass, Center: sim.localCenter, Inertia: sim.inertia}
}

// SetMassData replaces the mass that comes from the shapes. The inertia is
// about the center of mass, in local space. A new shape computes the mass
// again, unless ShapeDef.UpdateBodyMass is off.
func (id BodyId) SetMassData(massData MassData) {
	if !isValidNonNegative(massData.Mass) {
		panic("box3d: SetMassData needs a mass that is not negative")
	}
	if !IsValidMat3(massData.Inertia) || Det(massData.Inertia) < 0 {
		panic("box3d: SetMassData needs a valid inertia")
	}
	if !IsValidVec3(massData.Center) {
		panic("box3d: SetMassData needs a valid center")
	}
	w, b, sim := readBody(id)
	w.mustBeUnlocked()
	w.record(opBodySetMassData, &id, &massData)

	b.flags &^= dirtyMass
	w.syncBodyFlags(b)

	b.mass = massData.Mass
	sim.invMass = 0
	if b.mass > 0 {
		sim.invMass = 1 / b.mass
	}
	sim.inertia = massData.Inertia

	w.moveCenterOfMass(b, sim, massData.Center)
	sim.updateInverseInertia()
	w.updateIsotropicInertia(b, sim)
	w.updateExtents(b, sim, massData.Center)
}

// ApplyMassFromShapes computes the mass of the body from its shapes. Call it
// after SetMassData to go back, or after shapes whose ShapeDef.UpdateBodyMass
// is off.
func (id BodyId) ApplyMassFromShapes() {
	w := getWorld(id.world0).mustBeUnlocked()
	w.record(opBodyApplyMassFromShapes, &id)
	w.updateBodyMassData(w.bodyFromId(id))
}

// GetWorldCenter returns the center of mass in world space.
func (id BodyId) GetWorldCenter() Pos {
	_, _, sim := readBody(id)
	return sim.center
}

// GetShapes returns the shapes of the body. The newest shape is first.
func (id BodyId) GetShapes() []ShapeId {
	w, b, _ := readBody(id)
	ids := make([]ShapeId, 0, b.shapeCount)
	for shapeId := b.headShapeId; shapeId != nullIndex; shapeId = w.shapes[shapeId].nextShapeId {
		ids = append(ids, w.makeShapeId(&w.shapes[shapeId]))
	}
	return ids
}

// GetJoints returns the joints of the body. The newest joint is first.
func (id BodyId) GetJoints() []JointId {
	w, b, _ := readBody(id)
	ids := make([]JointId, 0, b.jointCount)
	for key := b.headJointKey; key != nullIndex; {
		j := &w.joints[key>>1]
		ids = append(ids, w.makeJointId(j))
		key = j.edges[key&1].nextKey
	}
	return ids
}

// ComputeAABB returns a box around every shape of the body, with a small
// margin. A body without shapes gives its position.
func (id BodyId) ComputeAABB() AABB {
	w, b, sim := readBody(id)
	if b.headShapeId == nullIndex {
		return AABB{LowerBound: sim.transform.P, UpperBound: sim.transform.P}
	}
	s := &w.shapes[b.headShapeId]
	aabb := s.aabb
	for s.nextShapeId != nullIndex {
		s = &w.shapes[s.nextShapeId]
		aabb = AABBUnion(aabb, s.aabb)
	}
	return aabb
}
