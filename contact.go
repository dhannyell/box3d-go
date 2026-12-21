package b3

import "math"

// contactFlags holds the state of a contact. The sim flags belong to the
// narrow phase, which runs on many workers. The others change on one.
type contactFlags uint32

const (
	// contactTouchingFlag marks shapes that touch.
	contactTouchingFlag contactFlags = 0x00000001

	contactEnableContactEvents contactFlags = 0x00000004

	// contactStaticFlag marks a contact with a static body.
	contactStaticFlag contactFlags = 0x00000008

	// contactRecycleFlag lets a step reuse the points of the last one.
	contactRecycleFlag contactFlags = 0x00000010

	// simTouchingFlag is the result of the last updateContact.
	simTouchingFlag contactFlags = 0x00010000

	// simDisjoint marks a contact whose fat boxes do not overlap any more.
	simDisjoint contactFlags = 0x00020000

	simStartedTouching contactFlags = 0x00040000
	simStoppedTouching contactFlags = 0x00080000

	// simChanged needs an update of the graph and the islands.
	simChanged = simDisjoint | simStartedTouching | simStoppedTouching

	simEnableHitEvent       contactFlags = 0x00100000
	simEnablePreSolveEvents contactFlags = 0x00200000

	// simMeshContact marks a contact whose shape A is a mesh.
	simMeshContact contactFlags = 0x00400000

	// relativeTransformValid marks a contact with a pose to compare the next
	// one with.
	relativeTransformValid contactFlags = 0x00800000

	enableSpeculativePoints contactFlags = 0x01000000

	// simRecycled marks a contact that still needs updateRecycledManifolds.
	simRecycled contactFlags = 0x02000000
)

// contactEdge links a contact into the list of one body. A key is the contact
// id times two, plus the index of the edge.
type contactEdge struct {
	bodyId  int
	prevKey int
	nextKey int
}

// contact is two shapes with boxes that overlap. It exists before the shapes
// touch, and keeps what the next step can use again.
type contact struct {
	// setIndex is the solver set. An awake contact that touches has a color in
	// the constraint graph, and any other one has nullIndex. localIndex is the
	// place in the contacts of the color, or in the contactIndices of the set.
	// All of them are nullIndex in a free slot, and contactId too.
	setIndex   int
	colorIndex int
	localIndex int
	contactId  int

	// The island of a contact that touches, and the place in its contacts.
	islandId    int
	islandIndex int

	edges    [2]contactEdge
	shapeIdA int
	shapeIdB int

	// childIndex is the child of shape A, when it is a compound.
	childIndex int

	// These come from encodeBodySimIndex.
	encodedBodySimA int
	encodedBodySimB int

	flags contactFlags

	// manifolds is empty when the shapes do not touch. The slot keeps the
	// memory for its next contact.
	manifolds []Manifold

	// The rotations of the bodies when the manifolds were computed.
	cachedRotationA Quat
	cachedRotationB Quat

	// cachedRelativePose is the pose of B in the frame of A at that time.
	cachedRelativePose Transform

	friction          float32
	restitution       float32
	rollingResistance float32
	tangentVelocity   Vec3

	// The shapes select which cache the contact uses.
	simplexCache SimplexCache
	satCache     SATCache

	// triangleCaches holds the triangles of a mesh that overlap queryBounds. The
	// slot keeps the memory for its next contact.
	triangleCaches []triangleCache
	queryBounds    AABB

	// generation grows when the slot is used again, so that an old id stops
	// working.
	generation uint32
}

func (w *world) makeContactId(c *contact) ContactId {
	return ContactId{index1: int32(c.contactId) + 1, world0: w.worldId, generation: c.generation}
}

// GetData returns the shapes and the points of the contact.
func (id ContactId) GetData() ContactData {
	if !id.IsValid() {
		panic("box3d: the ContactId is null or its contact was destroyed")
	}
	w := getWorld(id.world0)
	c := &w.contacts[id.index1-1]
	return ContactData{
		ContactId: id,
		ShapeIdA:  w.makeShapeId(&w.shapes[c.shapeIdA]),
		ShapeIdB:  w.makeShapeId(&w.shapes[c.shapeIdB]),
		Manifolds: c.manifolds,
	}
}

// resizeManifolds clears the manifolds and sets their count.
func (c *contact) resizeManifolds(count int) {
	if cap(c.manifolds) < count {
		c.manifolds = make([]Manifold, count)
		return
	}
	c.manifolds = c.manifolds[:count]
	clear(c.manifolds)
}

// updateRecycledManifolds measures the separation of the old points at the new
// poses, as a sub-step does.
func (c *contact) updateRecycledManifolds(bodySimA, bodySimB *bodySim) {
	matrixA := MakeMatrixFromQuat(MulQuat(bodySimA.transform.Q, Conjugate(c.cachedRotationA)))
	matrixB := MakeMatrixFromQuat(MulQuat(bodySimB.transform.Q, Conjugate(c.cachedRotationB)))
	centerOffset := bodySimB.center.Sub(bodySimA.center)

	for i := range c.manifolds {
		manifold := &c.manifolds[i]
		for j := range manifold.PointCount {
			p := &manifold.Points[j]
			rA := MulMV(matrixA, p.AnchorA)
			rB := MulMV(matrixB, p.AnchorB)
			p.Separation = p.baseSeparation + centerOffset.Add(rB.Sub(rA)).Dot(manifold.Normal)
			p.NormalVelocity = 0
			p.Persisted = true
		}
	}
}

// prepareRecycledContact does the update that the narrow phase left to the
// solver. The solver loads the manifolds anyway.
func (c *contact) prepareRecycledContact(awakeSims, staticSims []bodySim) {
	if c.flags&simRecycled == 0 {
		return
	}
	decode := func(index int) *bodySim {
		if index >= 0 {
			return &awakeSims[index]
		}
		return &staticSims[-index-2]
	}
	c.updateRecycledManifolds(decode(c.encodedBodySimA), decode(c.encodedBodySimB))
	c.flags &^= simRecycled
}

// collideRank orders the shapes of a contact. Shape A has the higher rank, so
// that each pair of types has one collide function.
func (t ShapeType) collideRank() int {
	switch t {
	case MeshShape, HeightShape, CompoundShape:
		return 3
	case HullShape:
		return 2
	case CapsuleShape:
		return 1
	default:
		return 0
	}
}

// linkContact puts an edge at the head of the list of a body.
func (w *world) linkContact(c *contact, edgeIndex int, b *body) {
	key := c.contactId<<1 | edgeIndex
	c.edges[edgeIndex] = contactEdge{bodyId: b.id, prevKey: nullIndex, nextKey: b.headContactKey}
	if head := b.headContactKey; head != nullIndex {
		w.contacts[head>>1].edges[head&1].prevKey = key
	}
	b.headContactKey = key
	b.contactCount++
}

func (w *world) unlinkContact(c *contact, edgeIndex int) {
	edge := &c.edges[edgeIndex]
	b := &w.bodies[edge.bodyId]
	if prev := edge.prevKey; prev != nullIndex {
		w.contacts[prev>>1].edges[prev&1].nextKey = edge.nextKey
	}
	if next := edge.nextKey; next != nullIndex {
		w.contacts[next>>1].edges[next&1].prevKey = edge.prevKey
	}
	if b.headContactKey == c.contactId<<1|edgeIndex {
		b.headContactKey = edge.nextKey
	}
	b.contactCount--
}

// createContact adds a contact that does not touch yet. The caller checks the
// filters, and that one of the bodies can move.
//
// The solver depends on the order of the contacts, so the caller must create
// them in the same order in every run.
func (w *world) createContact(shapeA, shapeB *shape, childIndex int) {
	if shapeA.shapeType.collideRank() < shapeB.shapeType.collideRank() {
		shapeA, shapeB = shapeB, shapeA
	}
	if !shapeB.isConvex() {
		// Two surfaces, for example two meshes, do not collide.
		return
	}
	bodyA := &w.bodies[shapeA.bodyId]
	bodyB := &w.bodies[shapeB.bodyId]

	// The disabled set holds the contacts of sleeping bodies that do not touch.
	setIndex := disabledSet
	if bodyA.setIndex == awakeSet || bodyB.setIndex == awakeSet {
		setIndex = awakeSet
	}

	contactId := w.contactIdPool.alloc()
	if contactId == len(w.contacts) {
		w.contacts = append(w.contacts, contact{})
	}
	c := &w.contacts[contactId]
	*c = contact{
		colorIndex:      nullIndex,
		contactId:       contactId,
		islandId:        nullIndex,
		islandIndex:     nullIndex,
		shapeIdA:        shapeA.id,
		shapeIdB:        shapeB.id,
		childIndex:      childIndex,
		encodedBodySimA: bodyA.encodeBodySimIndex(),
		encodedBodySimB: bodyB.encodeBodySimIndex(),
		manifolds:       c.manifolds[:0],
		triangleCaches:  c.triangleCaches[:0],
		generation:      c.generation + 1,
	}
	w.addContactIndex(setIndex, c)

	anyShape := shapeA.flags | shapeB.flags
	if shapeA.hasTriangles(childIndex) {
		c.flags |= simMeshContact
	}
	if bodyA.bodyType == StaticBody || bodyB.bodyType == StaticBody {
		c.flags |= contactStaticFlag
	}
	if anyShape&enableContactEvents != 0 {
		c.flags |= contactEnableContactEvents
	}
	if anyShape&enablePreSolveEvents != 0 {
		c.flags |= simEnablePreSolveEvents
	}
	// Old points are useful only while the shapes can be a little apart.
	if shapeA.flags&shapeB.flags&enableSpeculative != 0 {
		c.flags |= enableSpeculativePoints
		if bodyA.flags&bodyB.flags&enableContactRecycling != 0 {
			c.flags |= contactRecycleFlag
		}
	}

	w.linkContact(c, 0, bodyA)
	w.linkContact(c, 1, bodyB)
	w.pairs.add(shapePairKey(c.shapeIdA, c.shapeIdB, childIndex))

	// Until the shapes touch, a hull does not count as round.
	c.rollingResistance = float32(
		MaxFloat(shapeA.firstMaterial().RollingResistance, shapeB.firstMaterial().RollingResistance) *
			MaxFloat(shapeA.radius(), shapeB.radius()))
}

// destroyContact removes a contact. With wakeBodies, it wakes the bodies if
// the shapes touch.
func (w *world) destroyContact(c *contact, wakeBodies bool) {
	w.pairs.remove(shapePairKey(c.shapeIdA, c.shapeIdB, c.childIndex))

	touching := c.flags&contactTouchingFlag != 0
	if touching {
		w.reportEndTouch(c)
	}

	w.unlinkContact(c, 0)
	w.unlinkContact(c, 1)
	if c.islandId != nullIndex {
		w.unlinkIsland(c)
	}
	if c.colorIndex != nullIndex {
		w.removeContactFromGraph(c)
	} else {
		w.removeContactIndex(c)
	}

	w.contactIdPool.free(c.contactId)
	c.contactId = nullIndex
	c.setIndex = nullIndex
	c.localIndex = nullIndex

	if wakeBodies && touching {
		w.wakeBody(&w.bodies[c.edges[0].bodyId])
		w.wakeBody(&w.bodies[c.edges[1].bodyId])
	}
}

// destroyBodyContacts destroys the contacts of a body.
func (w *world) destroyBodyContacts(b *body, wakeBodies bool) {
	for key := b.headContactKey; key != nullIndex; {
		c := &w.contacts[key>>1]
		key = c.edges[key&1].nextKey
		w.destroyContact(c, wakeBodies)
	}
}

// invalidateRecycling makes the next step compute the contacts of a shape
// again, even when the bodies do not move.
func (w *world) invalidateRecycling(s *shape) {
	for key := w.bodies[s.bodyId].headContactKey; key != nullIndex; {
		c := &w.contacts[key>>1]
		key = c.edges[key&1].nextKey
		if c.shapeIdA == s.id || c.shapeIdB == s.id {
			c.flags &^= relativeTransformValid
		}
	}
}

// touchingContacts returns the contacts of a body whose shapes touch. With a
// shapeId, it returns only the ones of that shape.
func (w *world) touchingContacts(b *body, shapeId int) []ContactData {
	var contacts []ContactData
	for key := b.headContactKey; key != nullIndex; {
		c := &w.contacts[key>>1]
		key = c.edges[key&1].nextKey
		if c.flags&contactTouchingFlag != 0 && (shapeId == nullIndex || c.shapeIdA == shapeId || c.shapeIdB == shapeId) {
			contacts = append(contacts, w.makeContactId(c).GetData())
		}
	}
	return contacts
}

// destroyShapeContacts destroys the contacts of one shape of a body.
func (w *world) destroyShapeContacts(b *body, shapeId int) {
	for key := b.headContactKey; key != nullIndex; {
		c := &w.contacts[key>>1]
		key = c.edges[key&1].nextKey
		if c.shapeIdA == shapeId || c.shapeIdB == shapeId {
			w.destroyContact(c, true)
		}
	}
}

// collide finds the points of the contact in the frame of shape A.
func (c *contact) collide(shapeA, shapeB *shape, transformBtoA Transform) LocalManifold {
	switch shapeA.shapeType {
	case SphereShape:
		return CollideSpheres(&shapeA.sphere, &shapeB.sphere, transformBtoA)
	case CapsuleShape:
		if shapeB.shapeType == SphereShape {
			return CollideCapsuleAndSphere(&shapeA.capsule, &shapeB.sphere, transformBtoA)
		}
		return CollideCapsules(&shapeA.capsule, &shapeB.capsule, transformBtoA)
	case HullShape:
		switch shapeB.shapeType {
		case SphereShape:
			return CollideHullAndSphere(shapeA.hull, &shapeB.sphere, transformBtoA, &c.simplexCache)
		case CapsuleShape:
			return CollideHullAndCapsule(shapeA.hull, &shapeB.capsule, transformBtoA, &c.simplexCache)
		}
		return CollideHulls(shapeA.hull, shapeB.hull, transformBtoA, &c.satCache)
	}
	panic("box3d: the shapes of the contact cannot collide")
}

// updateConvexManifold computes the manifold of two convex shapes, and keeps
// the impulses of the points that stay. The anchors start at the origin of each
// body. It reports whether the shapes touch.
func (c *contact) updateConvexManifold(shapeA *shape, xfA WorldTransform, shapeB *shape, xfB WorldTransform, scratch *meshScratch) bool {
	local := c.collide(shapeA, shapeB, InvMulTransforms(xfA, xfB))
	if shapeA.shapeType == HullShape && shapeB.shapeType == HullShape {
		scratch.countSAT(&c.satCache)
	}
	if local.PointCount == 0 {
		c.resizeManifolds(0)
		return false
	}

	// The friction impulses stay too, so an old manifold is not cleared.
	if len(c.manifolds) == 0 {
		c.resizeManifolds(1)
	}
	manifold := &c.manifolds[0]
	oldPoints := manifold.Points
	oldCount := manifold.PointCount

	matrixA := MakeMatrixFromQuat(xfA.Q)
	originOffset := xfA.P.Sub(xfB.P)
	manifold.Normal = MulMV(matrixA, local.Normal)
	manifold.PointCount = local.PointCount

	for i := range local.PointCount {
		source := &local.Points[i]
		p := &manifold.Points[i]
		p.AnchorA = MulMV(matrixA, source.Point)
		p.AnchorB = p.AnchorA.Add(originOffset)
		p.Separation = source.Separation
		p.FeatureId = source.Pair.id()
		p.TriangleIndex = nullIndex
		p.NormalVelocity = 0
		p.NormalImpulse = 0
		p.TotalNormalImpulse = 0
		p.Persisted = false

		for j := range oldCount {
			old := &oldPoints[j]
			if old.FeatureId == p.FeatureId {
				p.NormalImpulse = old.NormalImpulse
				p.Persisted = true
				// Another new point must not match it.
				old.FeatureId = math.MaxUint32
				break
			}
		}
	}
	return true
}

// updateContact computes the manifolds and the mixed material of a contact. It
// reports whether the shapes touch. The shapes can be anywhere.
func (w *world) updateContact(c *contact, bodySimA, bodySimB *bodySim, scratch *meshScratch) bool {
	shapeA, shapeB := &w.shapes[c.shapeIdA], &w.shapes[c.shapeIdB]
	xfA, xfB := bodySimA.transform, bodySimB.transform

	c.flags &^= simTouchingFlag
	fast := (bodySimA.flags|bodySimB.flags)&isFast != 0
	touching := false
	switch {
	case shapeA.shapeType == CompoundShape:
		touching = w.updateCompoundContact(c, shapeA, xfA, shapeB, xfB, fast, scratch)
	case c.flags&simMeshContact != 0:
		touching = w.updateMeshContact(c, shapeA, xfA, shapeB, xfB, fast, scratch)
	default:
		touching = w.updateConvexContact(c, shapeA, xfA, shapeB, xfB, scratch)
	}
	if !touching {
		return false
	}

	c.flags &^= simEnableHitEvent
	if (shapeA.flags|shapeB.flags)&enableHitEvents != 0 {
		c.flags |= simEnableHitEvent
	}

	// The solver needs the anchors relative to the centers of mass.
	centerA := RotateVector(xfA.Q, bodySimA.localCenter)
	centerB := RotateVector(xfB.Q, bodySimB.localCenter)
	for i := range c.manifolds {
		manifold := &c.manifolds[i]
		for j := range manifold.PointCount {
			p := &manifold.Points[j]
			p.AnchorA = p.AnchorA.Sub(centerA)
			p.AnchorB = p.AnchorB.Sub(centerB)
		}
	}
	c.flags |= simTouchingFlag
	return true
}

// updateMeshContact does the part of updateContact for a mesh or a height field.
func (w *world) updateMeshContact(c *contact, shapeA *shape, xfA WorldTransform, shapeB *shape, xfB WorldTransform, fast bool, scratch *meshScratch) bool {
	if !c.updateMeshManifolds(shapeA, xfA, shapeB, xfB, fast, scratch) {
		c.flags &^= simEnableHitEvent
		return false
	}
	w.mixMeshMaterials(c, shapeA, xfA, shapeB, xfB)
	return true
}

// flip makes a manifold of B and A from the one of A and B.
func (m *Manifold) flip() {
	m.Normal = Neg(m.Normal)
	for i := range m.PointCount {
		p := &m.Points[i]
		p.AnchorA, p.AnchorB = p.AnchorB, p.AnchorA
	}
}

// updateConvexContact does the part of updateContact for two convex shapes.
func (w *world) updateConvexContact(c *contact, shapeA *shape, xfA WorldTransform, shapeB *shape, xfB WorldTransform, scratch *meshScratch) bool {
	// Only the child of a compound can have the lower rank.
	flipped := shapeA.shapeType.collideRank() < shapeB.shapeType.collideRank()
	if flipped {
		shapeA, xfA, shapeB, xfB = shapeB, xfB, shapeA, xfA
	}
	if !c.updateConvexManifold(shapeA, xfA, shapeB, xfB, scratch) {
		return false
	}
	manifold := &c.manifolds[0]

	// The application can change the materials of a shape at any time.
	a, b := shapeA.firstMaterial(), shapeB.firstMaterial()
	c.friction = w.frictionCallback(a.Friction, a.UserMaterialId, b.Friction, b.UserMaterialId)
	c.restitution = w.restitutionCallback(a.Restitution, a.UserMaterialId, b.Restitution, b.UserMaterialId)
	c.rollingResistance = 0
	if a.RollingResistance > 0 || b.RollingResistance > 0 {
		c.rollingResistance = float32(MaxFloat(a.RollingResistance, b.RollingResistance) *
			MaxFloat(shapeA.rollingRadius(), shapeB.rollingRadius()))
	}
	if flipped {
		manifold.flip()
		shapeA, xfA, shapeB, xfB = shapeB, xfB, shapeA, xfA
		a, b = b, a
	}
	c.tangentVelocity = RotateVector(xfA.Q, a.TangentVelocity).Sub(RotateVector(xfB.Q, b.TangentVelocity))

	if w.preSolveCallback != nil && c.flags&simEnablePreSolveEvents != 0 {
		point := xfA.P.Add(manifold.Points[0].AnchorA)
		if !w.preSolveCallback(w.makeShapeId(shapeA), w.makeShapeId(shapeB), point, manifold.Normal) {
			c.resizeManifolds(0)
			// The answer can change, so do not recycle it.
			c.flags &^= relativeTransformValid
			return false
		}
	}
	return true
}
