package b3

import (
	"errors"
	"hash/fnv"
	"math"
	"testing"
)

func createTestWorld(t *testing.T) WorldId {
	t.Helper()
	def := DefaultWorldDef()
	id := CreateWorld(&def)
	t.Cleanup(func() { DestroyWorld(id) })
	return id
}

// flatBody lists the whole state of a body and of its shapes.
func flatBody(id BodyId) []float32 {
	w, b, sim := readBody(id)
	state := w.bodyState(b)
	if state == nil {
		state = &bodyState{}
	}
	out := flat(
		int(sim.flags), int(b.flags), int(state.flags), b.shapeCount, b.mass, sim.invMass,
		sim.transform, sim.localCenter, sim.center, sim.center0, sim.rotation0,
		sim.inertia, sim.invInertiaLocal, sim.invInertiaWorld, sim.minExtent, sim.maxExtent,
		state.linearVelocity, state.angularVelocity, state.deltaPosition, state.deltaRotation, id.ComputeAABB(),
	)
	for shapeId := b.headShapeId; shapeId != nullIndex; shapeId = w.shapes[shapeId].nextShapeId {
		s := &w.shapes[shapeId]
		out = append(out, flat(
			s.id, int(s.shapeType), int(s.flags), s.aabbMargin, s.aabb, w.fatAABBs[shapeId], s.localCentroid,
		)...)
	}
	return out
}

func traceBodyLifetime(a *traceArgs) []float32 {
	worldDef := DefaultWorldDef()
	worldDef.IsotropicInertiaTolerance = a.f()
	worldId := CreateWorld(&worldDef)
	defer DestroyWorld(worldId)

	bodyDef := DefaultBodyDef()
	bodyDef.Type = BodyType(a.f())
	bodyDef.FixedRotation = a.f() != 0
	bodyDef.IsEnabled = a.f() != 0
	bodyDef.IsAwake = a.f() != 0
	updateBodyMass := a.f() != 0
	bodyDef.Position = a.v3()
	bodyDef.Rotation = a.quat()
	bodyDef.LinearVelocity = a.v3()
	bodyDef.AngularVelocity = a.v3()
	bodyId := CreateBody(worldId, &bodyDef)

	shapeDef := DefaultShapeDef()
	shapeDef.UpdateBodyMass = updateBodyMass
	shapeDef.Density = a.f()
	CreateSphereShape(bodyId, &shapeDef, a.sphere())
	shapeDef.Density = 500
	shapeDef.EnableHitEvents = true
	capsuleId := CreateCapsuleShape(bodyId, &shapeDef, a.capsule())
	box := MakeBoxHull(a.f(), a.f(), a.f())
	_, _ = CreateTransformedHullShape(bodyId, &shapeDef, box, a.transform(), a.v3())
	out := flatBody(bodyId)

	DestroyShape(capsuleId, updateBodyMass)
	bodyId.ApplyMassFromShapes()
	bodyId.SetTransform(a.v3(), a.quat())
	out = append(out, flatBody(bodyId)...)

	massData := MassData{Mass: a.f(), Center: a.v3(), Inertia: Mat3{
		Cx: Vec3{X: a.f(), Y: 0.25},
		Cy: Vec3{X: 0.25, Y: a.f(), Z: 0.125},
		Cz: Vec3{Y: 0.125, Z: a.f()},
	}}
	bodyId.SetMassData(massData)
	return append(out, flatBody(bodyId)...)
}

func traceWorldLinks(a *traceArgs) []float32 {
	worldDef := DefaultWorldDef()
	worldId := CreateWorld(&worldDef)
	defer DestroyWorld(worldId)

	var bodies []BodyId
	for len(a.in) > 0 {
		kind, pick := int(a.f()), int(a.f())
		if kind < 6 || len(bodies) == 0 {
			def := DefaultBodyDef()
			def.Type = BodyType(pick % 3)
			def.IsEnabled = pick%5 != 0
			def.IsAwake = pick%4 != 0
			bodies = append(bodies, CreateBody(worldId, &def))
			continue
		}

		target := pick % len(bodies)
		switch {
		case kind < 11:
			def := DefaultShapeDef()
			CreateSphereShape(bodies[target], &def, &Sphere{Radius: 1})
		case kind < 13:
			if shapes := bodies[target].GetShapes(); len(shapes) > 0 {
				DestroyShape(shapes[pick/7%len(shapes)], true)
			}
		default:
			DestroyBody(bodies[target])
			bodies, _ = removeSwap(bodies, target)
		}
	}

	return flatLinks(worldId)
}

// flatLinks lists the fields that link the bodies, the shapes and the solver
// sets.
func flatLinks(worldId WorldId) []float32 {
	w := getWorldFromId(worldId)
	var out []float32
	for i := range w.bodies {
		b := &w.bodies[i]
		out = append(out, flat(int(b.generation), b.setIndex, b.localIndex, b.headShapeId, b.shapeCount)...)
		if b.setIndex != nullIndex && w.bodySim(b).bodyId != i {
			panic("the sim does not point back at its body")
		}
	}
	for i := range w.shapes {
		s := &w.shapes[i]
		out = append(out, flat(int(s.generation), s.id, s.bodyId, s.prevShapeId, s.nextShapeId)...)
	}
	for i := range w.solverSetCount() {
		set := w.solverSet(i)
		out = append(out, flat(set.setIndex, len(set.bodySims))...)
	}
	return out
}

func traceBodySteps(a *traceArgs) []float32 {
	timeStep, subStepCount, stepCount := a.f(), int(a.f()), int(a.f())
	worldDef := DefaultWorldDef()
	worldDef.Gravity = a.v3()
	worldDef.MaximumLinearSpeed = a.f()
	worldDef.IsotropicInertiaTolerance = a.f()
	worldDef.EnableSleep = a.f() != 0
	worldDef.EnableContinuous = a.f() != 0
	worldId := CreateWorld(&worldDef)
	defer DestroyWorld(worldId)

	bodyDef := DefaultBodyDef()
	bodyDef.Type = BodyType(a.f())
	bodyDef.FixedRotation = a.f() != 0
	bodyDef.IsBullet = a.f() != 0
	bodyDef.AllowFastRotation = a.f() != 0
	bodyDef.EnableSleep = a.f() != 0
	bodyDef.IsAwake = a.f() != 0
	bodyDef.GravityScale = a.f()
	bodyDef.LinearDamping = a.f()
	bodyDef.AngularDamping = a.f()
	bodyDef.SleepThreshold = a.f()
	bodyDef.SafetyFactor = a.f()
	bodyDef.Position = a.v3()
	bodyDef.Rotation = a.quat()
	bodyDef.LinearVelocity = a.v3()
	bodyDef.AngularVelocity = a.v3()
	bodyId := CreateBody(worldId, &bodyDef)

	shapeDef := DefaultShapeDef()
	CreateHullShape(bodyId, &shapeDef, MakeBoxHull(a.f(), a.f(), a.f()))
	CreateSphereShape(bodyId, &shapeDef, a.sphere())

	bodyId.ApplyForce(a.v3(), bodyDef.Position, true)
	bodyId.ApplyForceToCenter(a.v3(), false)
	bodyId.ApplyTorque(a.v3(), false)
	torque := a.v3()

	var out []float32
	for i := range stepCount {
		worldId.Step(timeStep, subStepCount)
		if i == 0 || i == stepCount-1 {
			events := worldId.GetBodyEvents().MoveEvents
			out = append(out, flatBody(bodyId)...)
			out = append(out, flat(getWorldFromId(worldId).bodies[0].sleepTime, len(events))...)
			if len(events) > 0 {
				out = append(out, flat(events[0].Transform)...)
			}
		}
		bodyId.ApplyTorque(torque, false)
	}
	return append(out, flat(Checksum(worldId))...)
}

func traceWorldSteps(a *traceArgs) []float32 {
	worldDef := DefaultWorldDef()
	worldId := CreateWorld(&worldDef)
	defer DestroyWorld(worldId)

	var bodies [20]BodyId
	var defs [20]BodyDef
	for i := range bodies {
		kind := int(a.f())
		def := DefaultBodyDef()
		def.Type = BodyType(kind % 3)
		def.IsAwake = kind%4 != 0
		def.IsEnabled = kind%7 != 0
		def.FixedRotation = kind%5 == 0
		def.Position = Vec3{X: 100 * float32(i)}
		def.LinearVelocity = a.v3()
		def.AngularVelocity = a.v3()
		defs[i], bodies[i] = def, CreateBody(worldId, &def)
		shapeDef := DefaultShapeDef()
		CreateHullShape(bodies[i], &shapeDef, MakeBoxHull(0.5, 1, 2))
	}

	var out []float32
	for i, body := range bodies {
		worldId.Step(1.0/60, 4)
		out = append(out, flat(Checksum(worldId))...)
		switch i % 4 {
		case 0:
			body.SetLinearVelocity(defs[i].AngularVelocity)
		case 1:
			body.SetAngularVelocity(defs[i].LinearVelocity)
		case 2:
			body.ApplyForceToCenter(Vec3{X: 1e4, Y: 2e4, Z: 3e4}, true)
		default:
			DestroyBody(body)
		}
	}
	return append(out, flatLinks(worldId)...)
}

func tracePairSet(a *traceArgs) []float32 {
	set := newPairSet(1)
	var out []float32
	for len(a.in) > 0 {
		change := set.add
		if a.f() >= 5 {
			change = set.remove
		}
		out = append(out, flat(change(shapePairKey(int(a.f()), int(a.f()))))...)
	}
	out = append(out, float32(set.count))
	for _, item := range set.items {
		out = append(out, flat(item.key)...)
	}
	return out
}

// createContactShape adds a small shape with options that depend on pick.
func createContactShape(body BodyId, kind, pick int) ShapeId {
	def := DefaultShapeDef()
	def.BaseMaterial.RollingResistance = 0.01 * float32(pick%4)
	def.EnableContactEvents = pick%2 == 0
	def.EnableHitEvents = pick%5 == 0
	def.EnablePreSolveEvents = pick%6 == 0
	def.EnableSpeculativeContact = pick%7 != 0
	switch kind {
	case 0:
		return CreateSphereShape(body, &def, &Sphere{Radius: 0.5})
	case 1:
		return CreateCapsuleShape(body, &def, &Capsule{Center1: Vec3{X: -1}, Center2: Vec3{X: 1}, Radius: 0.25})
	default:
		return CreateHullShape(body, &def, MakeCubeHull(0.5))
	}
}

func traceContactLinks(a *traceArgs) []float32 {
	worldDef := DefaultWorldDef()
	worldId := CreateWorld(&worldDef)
	defer DestroyWorld(worldId)
	w := getWorldFromId(worldId)

	var bodies []BodyId
	for len(a.in) > 0 {
		kind, pick := int(a.f()), int(a.f())
		if kind < 4 || len(bodies) < 2 {
			def := DefaultBodyDef()
			def.Type = BodyType(pick % 3)
			def.IsEnabled = pick%11 != 0
			def.IsAwake = pick%5 > 1
			def.EnableContactRecycling = pick%13 != 0
			body := CreateBody(worldId, &def)
			createContactShape(body, pick/7%3, pick)
			bodies = append(bodies, body)
			continue
		}

		target := pick % len(bodies)
		switch {
		case kind < 5:
			createContactShape(bodies[target], pick/7%3, pick)
		case kind < 14:
			shapeA, shapeB := &w.shapes[pick%len(w.shapes)], &w.shapes[pick/100%len(w.shapes)]
			if shapeA.id == nullIndex || shapeB.id == nullIndex || shapeA.bodyId == shapeB.bodyId {
				continue
			}
			setA, setB := w.bodies[shapeA.bodyId].setIndex, w.bodies[shapeB.bodyId].setIndex
			key := shapePairKey(shapeA.id, shapeB.id)
			if setA == disabledSet || setB == disabledSet || setA == staticSet && setB == staticSet ||
				w.pairs.contains(key) {
				continue
			}
			w.createContact(shapeA, shapeB)
			if c := &w.contacts[len(w.contacts)-1]; pick%3 != 0 && c.setIndex == awakeSet {
				c.flags |= contactTouchingFlag
			}
		case kind < 16 && len(w.contacts) > 0:
			if c := &w.contacts[pick%len(w.contacts)]; c.contactId != nullIndex {
				w.destroyContact(c, pick%2 == 0)
			}
		case kind < 17:
			w.wakeBody(w.bodyFromId(bodies[target]))
		case kind < 18:
			if shapes := bodies[target].GetShapes(); len(shapes) > 0 {
				DestroyShape(shapes[pick/7%len(shapes)], true)
			}
		default:
			DestroyBody(bodies[target])
			bodies, _ = removeSwap(bodies, target)
		}
	}

	out := flatLinks(worldId)
	for i := range w.bodies {
		out = append(out, flat(w.bodies[i].headContactKey, w.bodies[i].contactCount)...)
	}
	for i := range w.contacts {
		c := &w.contacts[i]
		out = append(out, flat(int(c.generation), c.contactId)...)
		if c.contactId == nullIndex {
			continue
		}
		out = append(out, flat(
			c.setIndex, c.localIndex, c.shapeIdA, c.shapeIdB, c.encodedBodySimA, c.encodedBodySimB,
			uint64(c.flags), c.rollingResistance,
		)...)
		for _, edge := range c.edges {
			out = append(out, flat(edge.bodyId, edge.prevKey, edge.nextKey)...)
		}
	}
	for i := range w.solverSetCount() {
		indices := w.solverSet(i).contactIndices
		out = append(out, float32(len(indices)))
		for _, contactId := range indices {
			out = append(out, float32(contactId))
		}
	}
	out = append(out, float32(w.pairs.count))
	for _, event := range w.contactEndEvents[0] {
		out = append(out, flat(
			StoreShapeId(event.ShapeIdA), StoreShapeId(event.ShapeIdB),
			int(event.ContactId.index1), int(event.ContactId.generation),
		)...)
	}
	return out
}

// An old id must not reach the body, the shape or the world that takes its
// slot.
func createPairShape(body BodyId, pick int, fast bool) {
	def := DefaultShapeDef()
	def.Filter.CategoryBits = 1 << (pick % 3)
	switch {
	case fast:
		def.Filter.MaskBits = 0
	case pick%6 == 0:
		def.Filter.MaskBits = 3
	}
	switch {
	case fast:
	case pick%11 == 0:
		def.Filter.GroupIndex = 1
	case pick%13 == 0:
		def.Filter.GroupIndex = -2
	}
	def.EnableCustomFiltering = pick%4 == 0
	def.InvokeContactCreation = pick%5 != 0
	if pick%2 != 0 {
		CreateSphereShape(body, &def, &Sphere{Center: Vec3{X: 0.3 * float32(pick%7-3)}, Radius: 0.5})
		return
	}
	CreateHullShape(body, &def, MakeBoxHull(0.3, 0.6, 0.9))
}

func createPairBody(worldId WorldId, pick int, fast bool) BodyId {
	def := DefaultBodyDef()
	def.Type = [5]BodyType{DynamicBody, DynamicBody, DynamicBody, StaticBody, KinematicBody}[pick%5]
	def.IsEnabled = pick%19 != 0
	def.IsAwake = pick%7 > 1
	def.IsBullet = pick%3 == 0
	def.Position = Vec3{X: 0.6 * float32(pick/5%9-4), Y: 0.6 * float32(pick/45%5-2), Z: 0.6 * float32(pick/225%9-4)}
	speed := float32(2)
	if fast {
		speed = 30
	}
	def.LinearVelocity = Vec3{X: speed * float32(pick/2025%7-3), Y: speed * float32(pick/14175%7-3), Z: speed}
	def.AngularVelocity = Vec3{X: 1, Y: 2, Z: 3}
	body := CreateBody(worldId, &def)
	createPairShape(body, pick/7, fast)
	return body
}

// flatPairs hashes the fields that link the contacts.
func flatPairs(w *world) []float32 {
	digest := fnv.New64a()
	for i := range w.contacts {
		c := &w.contacts[i]
		words := [14]int32{int32(c.generation), int32(c.contactId)}
		if c.contactId != nullIndex {
			for j, link := range []int{
				c.setIndex, c.localIndex, c.shapeIdA, c.shapeIdB, c.encodedBodySimA, c.encodedBodySimB,
				c.edges[0].bodyId, c.edges[0].prevKey, c.edges[0].nextKey,
				c.edges[1].bodyId, c.edges[1].prevKey, c.edges[1].nextKey,
			} {
				words[2+j] = int32(link)
			}
		}
		hashValues(digest, words)
	}
	return flat(digest.Sum64(), w.pairs.count)
}

// traceBroadPhase steps bodies whose boxes overlap. The reference keeps the
// shapes from touching, so that only its broad phase acts.
func traceBroadPhase(a *traceArgs) []float32 {
	fast := a.f() != 0
	worldDef := DefaultWorldDef()
	worldDef.EnableContinuous = fast
	worldId := CreateWorld(&worldDef)
	defer DestroyWorld(worldId)
	w := getWorldFromId(worldId)
	worldId.SetCustomFilterCallback(func(shapeIdA, shapeIdB ShapeId) bool {
		return (7*shapeIdA.index1+2*shapeIdB.index1)%4 != 0
	})

	var out []float32
	var bodies []BodyId
	stepCount := 0
	for len(a.in) > 1 {
		kind, pick := int(a.f()), int(a.f())
		if kind < 4 || len(bodies) == 0 {
			bodies = append(bodies, createPairBody(worldId, pick, fast))
			continue
		}
		target := bodies[pick%len(bodies)]
		switch {
		case kind < 13:
			// The bodies would fall asleep after half a second.
			if stepCount == 28 {
				continue
			}
			stepCount++
			timeStep := float32(1.0 / 60)
			if pick%6 == 0 {
				timeStep = 0
			}
			worldId.Step(timeStep, 2)
			for i := range w.broadPhase.trees {
				tree := &w.broadPhase.trees[i]
				validateTree(tree)
				proxyEnd := 0
				for j := range tree.proxies {
					if tree.proxies[j].node != nullIndex {
						proxyEnd = j + 1
					}
				}
				out = append(out, flatTree(tree, proxyEnd)...)
			}
			out = append(out, flatPairs(w)...)
		case kind < 15:
			if pick%4 == 0 {
				// The fat box still holds the shape.
				target.SetTransform(target.GetPosition().Add(Vec3{X: 0.001}), target.GetRotation())
				continue
			}
			p := Vec3{X: 0.6 * float32(pick%9-4), Y: 0.6 * float32(pick/9%5-2), Z: 0.6 * float32(pick/45%9-4)}
			target.SetTransform(p, MakeQuatFromAxisAngle(Vec3{Y: 1}, 0.1*float32(pick%30)))
		case kind < 16:
			createPairShape(target, pick/3, fast)
		case kind < 17:
			if shapes := target.GetShapes(); len(shapes) > 0 {
				DestroyShape(shapes[pick/7%len(shapes)], true)
			}
		case kind < 18:
			target.SetLinearVelocity(Vec3{X: float32(pick%9 - 4), Y: 1})
		default:
			DestroyBody(target)
			bodies, _ = removeSwap(bodies, pick%len(bodies))
		}
	}
	return append(out, flatLinks(worldId)...)
}

func TestOldIdsStopWorking(t *testing.T) {
	worldId := createTestWorld(t)
	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	oldBody := CreateBody(worldId, &bodyDef)
	oldShape := CreateSphereShape(oldBody, &shapeDef, &Sphere{Radius: 1})
	DestroyBody(oldBody)
	if oldBody.IsValid() || oldShape.IsValid() {
		t.Error("the ids of a destroyed body are still valid")
	}

	newBody := CreateBody(worldId, &bodyDef)
	newShape := CreateSphereShape(newBody, &shapeDef, &Sphere{Radius: 1})
	if newBody.index1 != oldBody.index1 || newShape.index1 != oldShape.index1 {
		t.Fatal("the new body does not reuse the slot")
	}
	if oldBody.IsValid() || oldShape.IsValid() || !newBody.IsValid() || !newShape.IsValid() {
		t.Error("a reused slot confuses the old id and the new one")
	}
	if newShape.GetBody() != newBody {
		t.Error("the shape does not know its body")
	}

	w := getWorldFromId(worldId)
	bodyDef.Type = DynamicBody
	newContact := func() ContactId {
		ball := CreateBody(worldId, &bodyDef)
		CreateSphereShape(ball, &shapeDef, &Sphere{Radius: 1})
		w.createContact(&w.shapes[0], &w.shapes[1])
		return w.makeContactId(&w.contacts[0])
	}
	oldContact := newContact()
	if data := oldContact.GetData(); data.ShapeIdA != newShape || len(data.Manifolds) != 0 {
		t.Errorf("a new contact has the data %+v", data)
	}
	DestroyBody(oldContact.GetData().ShapeIdB.GetBody())
	if oldContact.IsValid() || !newContact().IsValid() || oldContact.IsValid() || (ContactId{}).IsValid() {
		t.Error("a contact id does not follow its contact")
	}

	// An event between two steps lasts until the end of the second next step.
	w.contacts[0].flags |= contactTouchingFlag | contactEnableContactEvents
	w.destroyContact(&w.contacts[0], false)
	for _, want := range []int{1, 0} {
		worldId.Step(1.0/60, 4)
		if got := len(w.contactEndEvents[0]) + len(w.contactEndEvents[1]); got != want {
			t.Errorf("the world holds %d end events, want %d", got, want)
		}
	}

	def := DefaultWorldDef()
	oldWorld := CreateWorld(&def)
	body := CreateBody(oldWorld, &bodyDef)
	DestroyWorld(oldWorld)
	if oldWorld.IsValid() || body.IsValid() || (WorldId{}).IsValid() || (BodyId{}).IsValid() || (ShapeId{}).IsValid() {
		t.Error("an id of a destroyed world or a null id is valid")
	}
	if LoadWorldId(StoreWorldId(WorldId{index1: maxWorlds})).IsValid() {
		t.Error("an id of a slot that never held a world is valid")
	}
}

func TestInvalidCallsPanic(t *testing.T) {
	worldId := createTestWorld(t)
	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	body := CreateBody(worldId, &bodyDef)
	sphere := &Sphere{Radius: 1}

	mustPanic := func(name string, call func()) {
		t.Helper()
		defer func() {
			if recover() == nil {
				t.Errorf("%s does not panic", name)
			}
		}()
		call()
	}
	mustPanic("a zero WorldDef", func() { CreateWorld(&WorldDef{}) })
	mustPanic("a zero BodyDef", func() { CreateBody(worldId, &BodyDef{}) })
	mustPanic("a zero ShapeDef", func() { CreateSphereShape(body, &ShapeDef{}, sphere) })
	mustPanic("a null world", func() { CreateBody(WorldId{}, &bodyDef) })
	mustPanic("a null body", func() { CreateSphereShape(BodyId{}, &shapeDef, sphere) })
	mustPanic("a zero hull", func() { CreateHullShape(body, &shapeDef, &HullData{}) })
	mustPanic("a negative inertia", func() {
		body.SetMassData(MassData{Mass: 1, Inertia: makeDiagonalMatrix(-1, 1, 1)})
	})
	mustPanic("a sensor", func() {
		sensorDef := shapeDef
		sensorDef.IsSensor = true
		CreateSphereShape(body, &sensorDef, sphere)
	})

	nan := float32(math.NaN())
	mustPanic("a negative time step", func() { worldId.Step(-1, 4) })
	mustPanic("a step without sub-steps", func() { worldId.Step(1.0/60, 0) })
	mustPanic("a velocity that is not a number", func() { body.SetLinearVelocity(Vec3{X: nan}) })
	mustPanic("a force that is not a number", func() { body.ApplyForceToCenter(Vec3{X: nan}, true) })

	tree := NewDynamicTree(0)
	tree.DestroyProxy(tree.CreateProxy(AABB{}, 1, 0))
	mustPanic("an inverted box", func() { tree.CreateProxy(AABB{LowerBound: Vec3{X: 1}}, 1, 0) })
	mustPanic("a proxy id of another tree", func() { tree.MoveProxy(5, AABB{}) })
	mustPanic("a destroyed proxy", func() { tree.DestroyProxy(0) })

	w := getWorldFromId(worldId)
	w.locked = true
	mustPanic("a step in a locked world", func() { worldId.Step(1.0/60, 4) })
	mustPanic("a body in a locked world", func() { CreateBody(worldId, &bodyDef) })
	mustPanic("a move in a locked world", func() { body.SetTransform(Vec3{}, QuatIdentity()) })
	w.locked = false

	if len(w.bodies) != 1 || len(body.GetShapes()) != 0 {
		t.Error("a call that panics changed the world")
	}
}

// A game steps every frame, so a step must not leave work to the garbage
// collector.
func TestStepDoesNotAllocate(t *testing.T) {
	worldId := createTestWorld(t)
	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	bodyDef.Type = DynamicBody
	for range 3 {
		CreateSphereShape(CreateBody(worldId, &bodyDef), &shapeDef, &Sphere{Radius: 1})
	}
	bodyDef.IsBullet = true
	bodyDef.LinearVelocity = Vec3{X: 200}
	CreateSphereShape(CreateBody(worldId, &bodyDef), &shapeDef, &Sphere{Radius: 0.1})

	if n := testing.AllocsPerRun(10, func() { worldId.Step(1.0/60, 4) }); n != 0 {
		t.Errorf("a step allocates %v times, want 0", n)
	}
}

func TestFlatHullShapeLeavesTheBody(t *testing.T) {
	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	body := CreateBody(createTestWorld(t), &bodyDef)

	// So far from the origin, the points of a small hull round to one point.
	far := Transform{P: Vec3{X: 9e4, Y: 9e4, Z: 9e4}, Q: QuatIdentity()}
	id, err := CreateTransformedHullShape(body, &shapeDef, MakeCubeHull(LinearSlop), far, Vec3{X: 0.01, Y: 0.01, Z: 0.01})
	if !errors.Is(err, ErrDegenerateHull) {
		t.Errorf("got %v, want ErrDegenerateHull", err)
	}
	if !id.IsNull() || len(body.GetShapes()) != 0 {
		t.Error("a hull without a volume changed the body")
	}
}
