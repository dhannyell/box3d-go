package b3

import (
	"errors"
	"fmt"
	"hash"
	"hash/fnv"
	"math"
	"math/bits"
	"slices"
	"strings"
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
	return append(out, flat(worldId.Checksum())...)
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
		out = append(out, flat(worldId.Checksum())...)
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
		out = append(out, flat(change(shapePairKey(int(a.f()), int(a.f()), 0)))...)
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
			key := shapePairKey(shapeA.id, shapeB.id, 0)
			if setA == disabledSet || setB == disabledSet || setA == staticSet && setB == staticSet ||
				w.pairs.contains(key) {
				continue
			}
			w.createContact(shapeA, shapeB, 0)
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

// hashInts adds integers of 32 bits to a digest.
func hashInts(digest hash.Hash64, values ...int) {
	for _, value := range values {
		hashValues(digest, int32(value))
	}
}

// flatIslands hashes the links of the bodies, the contacts, the islands, the
// solver sets and the graph colors, and the events.
func flatIslands(worldId WorldId) []float32 {
	w := getWorldFromId(worldId)
	var digests [6]hash.Hash64
	for i := range digests {
		digests[i] = fnv.New64a()
	}
	bodies, contacts, islands, sets, colors, events := digests[0], digests[1], digests[2], digests[3], digests[4], digests[5]

	for i := range w.bodies {
		b := &w.bodies[i]
		hashInts(bodies, b.id)
		if b.id != nullIndex {
			hashInts(bodies, b.setIndex, b.localIndex, b.islandId, b.islandIndex, b.bodyMoveIndex, b.headContactKey, b.contactCount)
			hashValues(bodies, b.sleepTime)
		}
	}
	for i := range w.contacts {
		c := &w.contacts[i]
		hashInts(contacts, c.contactId)
		if c.contactId == nullIndex {
			continue
		}
		hashInts(contacts, c.setIndex, c.localIndex, c.colorIndex, c.islandId, c.islandIndex,
			c.encodedBodySimA, c.encodedBodySimB, int(c.flags), len(c.manifolds))
		for j := range c.manifolds {
			m := &c.manifolds[j]
			hashInts(contacts, m.PointCount)
			for _, p := range m.Points[:m.PointCount] {
				hashValues(contacts, p.Separation, p.baseSeparation, p.FeatureId)
				persisted := 0
				if p.Persisted {
					persisted = 1
				}
				hashInts(contacts, persisted)
			}
		}
	}
	for i := range w.islands {
		island := &w.islands[i]
		hashInts(islands, island.setIndex)
		if island.setIndex == nullIndex {
			continue
		}
		hashInts(islands, island.localIndex, island.constraintRemoveCount, len(island.bodies), len(island.contacts))
		hashInts(islands, island.bodies...)
		for _, link := range island.contacts {
			hashInts(islands, link.contactId, link.bodyIdA, link.bodyIdB)
		}
	}
	hashInts(islands, w.splitIslandId)
	for i := range w.solverSetCount() {
		set := w.solverSet(i)
		hashInts(sets, set.setIndex, len(set.bodySims), len(set.contactIndices), len(set.islandIds))
		for j := range set.bodySims {
			hashInts(sets, set.bodySims[j].bodyId)
		}
		hashInts(sets, set.contactIndices...)
		hashInts(sets, set.islandIds...)
	}
	for i := range w.constraintGraph {
		color := &w.constraintGraph[i]
		hashInts(colors, len(color.contacts)+len(color.meshContacts))
		hashInts(colors, color.contacts...)
		hashInts(colors, color.meshContacts...)
		for j, word := range color.bodies.words {
			if word != 0 {
				hashInts(colors, j)
				hashValues(colors, word)
			}
		}
	}

	contactEvents := worldId.GetContactEvents()
	for _, e := range contactEvents.BeginEvents {
		hashValues(events, e.ShapeIdA.index1, e.ShapeIdB.index1, e.ContactId.index1, e.ContactId.generation)
	}
	for _, e := range contactEvents.EndEvents {
		hashValues(events, e.ShapeIdA.index1, e.ShapeIdB.index1, -e.ContactId.index1, e.ContactId.generation)
	}
	for _, e := range worldId.GetBodyEvents().MoveEvents {
		fellAsleep := int32(0)
		if e.FellAsleep {
			fellAsleep = 1
		}
		hashValues(events, e.BodyId.index1, fellAsleep)
	}

	var out []float32
	for _, digest := range digests {
		out = append(out, flat(digest.Sum64())...)
	}
	return out
}

func createIslandShape(body BodyId, pick int, size float32) {
	def := DefaultShapeDef()
	def.Density = 0
	def.EnableContactEvents = pick%3 != 0
	def.EnableSpeculativeContact = pick%11 != 0
	if pick%2 != 0 {
		CreateSphereShape(body, &def, &Sphere{Radius: 0.5 * size})
		return
	}
	CreateHullShape(body, &def, MakeBoxHull(0.4*size, 0.5*size, 0.6*size))
}

func pickPlace(pick int, spacing float32) Vec3 {
	return Vec3{
		X: float32(spacing * float32(pick%7-3)),
		Y: float32(spacing * float32(pick/7%5-2)),
		Z: float32(spacing * float32(pick/35%7-3)),
	}
}

func pickVelocity(pick int) Vec3 {
	if pick%3 != 0 {
		return Vec3{}
	}
	return Vec3{X: float32(0.1 * float32(pick%13-6)), Y: float32(0.1 * float32(pick/13%9-4))}
}

// traceIslands steps bodies without a mass, which the solver of the reference
// cannot move. They begin and stop to touch, sleep and wake.
func traceIslands(a *traceArgs) []float32 {
	worldKind := a.f()
	crowded := worldKind != 0
	worldDef := DefaultWorldDef()
	worldDef.EnableContinuous = false
	worldId := CreateWorld(&worldDef)
	defer DestroyWorld(worldId)
	w := getWorldFromId(worldId)
	spacing := float32(0.7)
	if crowded {
		spacing = 0.45
	}

	var out []float32
	var bodies []BodyId
	for len(a.in) > 1 {
		kind, pick := int(a.f()), int(a.f())
		if kind < 2 || len(bodies) == 0 {
			def := DefaultBodyDef()
			switch {
			case len(bodies) == 0:
				def.Type = DynamicBody
			case worldKind == 2:
			case pick%8 < 6:
				def.Type = DynamicBody
			case pick%8 == 7:
				def.Type = KinematicBody
			}
			def.IsAwake = pick%9 != 0
			def.EnableSleep = pick%31 != 0
			def.EnableContactRecycling = pick%10 != 0
			def.Position = pickPlace(pick/8, spacing)
			def.LinearVelocity = pickVelocity(pick / 5)
			def.AngularVelocity = Vec3{Y: def.LinearVelocity.X}
			body := CreateBody(worldId, &def)
			size := float32(1)
			if crowded && len(bodies) == 0 {
				size = 5
			}
			createIslandShape(body, pick/3, size)
			bodies = append(bodies, body)
			validateWorld(w)
			continue
		}

		target := bodies[pick%len(bodies)]
		switch {
		case kind < 13:
			timeStep := float32(0.1)
			if pick%10 == 0 {
				timeStep = 0
			}
			worldId.Step(timeStep, 1)
			out = append(out, flatIslands(worldId)...)
		case kind < 14:
			target.SetTransform(pickPlace(pick/5, spacing), target.GetRotation())
		case kind < 16:
			target.SetLinearVelocity(pickVelocity(pick / 7))
			target.SetAngularVelocity(Vec3{})
		case kind < 17:
			if shapes := target.GetShapes(); pick%3 != 0 || len(shapes) == 0 {
				createIslandShape(target, pick/3, 1.2)
			} else {
				DestroyShape(shapes[pick/7%len(shapes)], true)
			}
		case kind < 18:
			target.SetAwake(pick%3 == 0)
		case kind < 19:
			worldId.EnableSleeping(pick%4 != 0)
		default:
			DestroyBody(target)
			bodies, _ = removeSwap(bodies, pick%len(bodies))
		}
		validateWorld(w)
	}
	return append(out, flatIslands(worldId)...)
}

// validateWorld panics when the bodies, the contacts, the joints, the islands, the solver
// sets and the graph do not agree.
func validateWorld(w *world) {
	check := func(ok bool, what string) {
		if !ok {
			panic("invalid world: " + what)
		}
	}
	bodyCount, contactCount, jointCount, islandCount := 0, 0, 0, 0
	for i := range w.solverSetCount() {
		set := w.solverSet(i)
		check(set.setIndex == i || len(set.bodySims)+len(set.contactIndices)+len(set.joints)+len(set.islandIds) == 0, "free set")
		for j := range set.bodySims {
			b := &w.bodies[set.bodySims[j].bodyId]
			check(b.setIndex == i && b.localIndex == j, "body")
			check((b.islandId != nullIndex) == (i >= awakeSet), "island of a body")
		}
		for j, contactId := range set.contactIndices {
			c := &w.contacts[contactId]
			touching := c.flags&contactTouchingFlag != 0
			check(c.setIndex == i && c.localIndex == j && c.colorIndex == nullIndex, "contact of a set")
			check(touching == (i >= firstSleepingSet) && touching == (len(c.manifolds) > 0), "contact that touches")
		}
		for j, jointId := range set.joints {
			joint := &w.joints[jointId]
			check(i != awakeSet && joint.setIndex == i && joint.localIndex == j && joint.colorIndex == nullIndex, "joint of a set")
		}
		for j, islandId := range set.islandIds {
			check(w.islands[islandId].setIndex == i && w.islands[islandId].localIndex == j, "island of a set")
		}
		bodyCount += len(set.bodySims)
		contactCount += len(set.contactIndices)
		jointCount += len(set.joints)
		islandCount += len(set.islandIds)
	}
	check(bodyCount == w.bodyIdPool.nextIndex-len(w.bodyIdPool.freeIds), "body count")
	check(islandCount == w.islandIdPool.nextIndex-len(w.islandIdPool.freeIds), "island count")

	for i := range w.constraintGraph {
		color := &w.constraintGraph[i]
		bitCount := 0
		for list, contacts := range [2][]int{color.contacts, color.meshContacts} {
			for j, contactId := range contacts {
				c := &w.contacts[contactId]
				check(c.setIndex == awakeSet && c.colorIndex == i && c.localIndex == j && len(c.manifolds) > 0, "contact of a color")
				check(i == overflowIndex || (c.flags&simMeshContact != 0) == (list == 1), "list of a color")
				for _, edge := range c.edges {
					if w.bodies[edge.bodyId].bodyType == DynamicBody && i != overflowIndex {
						check(color.bodies.get(edge.bodyId), "body of a color")
						bitCount++
					}
				}
			}
		}
		for j, jointId := range color.joints {
			joint := &w.joints[jointId]
			check(joint.setIndex == awakeSet && joint.colorIndex == i && joint.localIndex == j, "joint of a color")
			for _, edge := range joint.edges {
				if w.bodies[edge.bodyId].bodyType == DynamicBody && i != overflowIndex {
					check(color.bodies.get(edge.bodyId), "body of a color")
					bitCount++
				}
			}
		}
		for _, word := range color.bodies.words {
			bitCount -= bits.OnesCount64(word)
		}
		check(bitCount == 0, "bits of a color")
		contactCount += len(color.contacts) + len(color.meshContacts)
		jointCount += len(color.joints)
	}
	check(jointCount == w.jointIdPool.nextIndex-len(w.jointIdPool.freeIds), "joint count")
	check(contactCount == w.pairs.count, "contact count")

	for i := range w.contacts {
		c := &w.contacts[i]
		if c.contactId == nullIndex {
			continue
		}
		check((c.islandId != nullIndex) == (c.flags&contactTouchingFlag != 0), "island of a contact")
		check(c.encodedBodySimA == w.bodies[c.edges[0].bodyId].encodeBodySimIndex() &&
			c.encodedBodySimB == w.bodies[c.edges[1].bodyId].encodeBodySimIndex(), "sim of a contact")
	}
	for i := range w.islands {
		island := &w.islands[i]
		check(island.setIndex == nullIndex || len(island.bodies) > 0, "island without a body")
		for j, bodyId := range island.bodies {
			b := &w.bodies[bodyId]
			check(b.islandId == i && b.islandIndex == j && b.setIndex == island.setIndex, "body of an island")
		}
		for j, link := range island.contacts {
			c := &w.contacts[link.contactId]
			check(c.islandId == i && c.islandIndex == j && c.setIndex == island.setIndex, "contact of an island")
		}
		for j, link := range island.joints {
			joint := &w.joints[link.jointId]
			check(joint.islandId == i && joint.islandIndex == j && joint.setIndex == island.setIndex, "joint of an island")
		}
	}
}

// flatImpulses hashes the state of the world, the impulses and the hit events.
func flatImpulses(worldId WorldId) []float32 {
	w := getWorldFromId(worldId)
	impulses, hits := fnv.New64a(), fnv.New64a()
	for i := range w.contacts {
		c := &w.contacts[i]
		if c.contactId == nullIndex {
			continue
		}
		for j := range c.manifolds {
			m := &c.manifolds[j]
			hashValues(impulses, m.Normal, m.TwistImpulse, m.FrictionImpulse, m.RollingImpulse)
			for _, p := range m.Points[:m.PointCount] {
				hashValues(impulses, p.NormalImpulse, p.TotalNormalImpulse, p.NormalVelocity)
			}
		}
	}
	for _, e := range worldId.GetContactEvents().HitEvents {
		hashValues(hits, e.ShapeIdA.index1, e.ShapeIdB.index1, e.ContactId.index1,
			int32(e.UserMaterialIdA), int32(e.UserMaterialIdB), e.Point, e.Normal, e.ApproachSpeed,
			e.LinearVelocityA, e.AngularVelocityA, e.LinearVelocityB, e.AngularVelocityB)
	}
	return flat(worldId.Checksum(), impulses.Sum64(), hits.Sum64())
}

func createSolverShape(body BodyId, pick int, size float32, continuous bool) {
	def := DefaultShapeDef()
	if continuous {
		def.EnableCustomFiltering = pick%5 == 0
		def.EnablePreSolveEvents = pick%6 == 0
		if pick%7 == 0 {
			def.Filter.GroupIndex = -1
		}
	}
	if pick%13 == 0 {
		def.Density = 50
	}
	def.EnableContactEvents = true
	def.EnableHitEvents = pick%4 == 0
	material := &def.BaseMaterial
	material.Friction = float32(0.3 * float32(pick%5))
	if pick%3 == 0 {
		material.Restitution = float32(0.4 * float32(pick%4))
	}
	if pick%7 < 2 {
		material.RollingResistance = 0.1
	}
	if pick%11 == 0 {
		material.TangentVelocity = Vec3{X: 2, Y: 0.5, Z: 1}
	}
	material.UserMaterialId = uint64(pick % 100)
	pick /= 8
	switch pick % 4 {
	case 0:
		CreateSphereShape(body, &def, &Sphere{Center: Vec3{X: 0.1 * size}, Radius: 0.5 * size})
	case 1:
		CreateCapsuleShape(body, &def, &Capsule{
			Center1: Vec3{X: -0.3 * size}, Center2: Vec3{X: 0.3 * size}, Radius: 0.3 * size,
		})
	default:
		CreateHullShape(body, &def, MakeBoxHull(0.5*size, 0.4*size, 0.6*size))
	}
}

// traceContactSteps steps bodies that fall, push each other, slide, roll and
// bounce.
func traceContactSteps(a *traceArgs) []float32 {
	worldKind, settings, subStepCount := int(a.f()), int(a.f()), int(a.f())
	pickSetting := func(condition bool, yes, no float32) float32 {
		if condition {
			return yes
		}
		return no
	}
	// The kinds from 3 are the same worlds with continuous collision, where the
	// bodies are faster and the ground is thin.
	continuous := worldKind >= 3
	worldKind %= 3
	speed := pickSetting(continuous, 90, 15)
	worldDef := DefaultWorldDef()
	worldDef.EnableContinuous = continuous
	if settings%3 == 0 {
		worldDef.Gravity = Vec3{X: 3, Y: -9, Z: 1}
	}
	worldDef.RestitutionIterations = settings % 4
	worldDef.EnableRestitutionPropagation = settings%5 == 0
	worldDef.RestitutionThreshold = pickSetting(settings%7 != 0, 1, 0.1)
	worldDef.ContactHertz = pickSetting(settings%11 == 0, 0, pickSetting(settings%11 == 1, 5, 30))
	worldDef.ContactDampingRatio = pickSetting(settings%13 != 0, 10, 0.5)
	worldDef.ContactSpeed = pickSetting(settings%17 != 0, 3, 0.2)
	worldId := CreateWorld(&worldDef)
	defer DestroyWorld(worldId)
	worldId.EnableWarmStarting(settings%6 != 5)
	if continuous {
		worldId.SetPreSolveCallback(func(shapeIdA, shapeIdB ShapeId, point Pos, normal Vec3) bool {
			return (shapeIdA.index1+3*shapeIdB.index1)%5 != 0 || point.X+normal.Y > 0.5
		})
		worldId.SetCustomFilterCallback(func(shapeIdA, shapeIdB ShapeId) bool {
			return (7*shapeIdA.index1+2*shapeIdB.index1)%4 != 0
		})
	}

	var out []float32
	var bodies []BodyId
	for len(a.in) > 1 {
		kind, pick := int(a.f()), int(a.f())
		if len(bodies) == 0 {
			bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
			if worldKind == 0 {
				bodies = append(bodies, CreateBody(worldId, &bodyDef))
				CreateHullShape(bodies[0], &shapeDef, MakeBoxHull(8, pickSetting(continuous, 0.05, 1), 8))
				continue
			}
			bodyDef.Type = DynamicBody
			bodyDef.FixedRotation = settings%8 == 5
			bodies = append(bodies, CreateBody(worldId, &bodyDef))
			shapeDef.EnableHitEvents = settings%2 == 0
			if settings%3 == 0 {
				CreateHullShape(bodies[0], &shapeDef, MakeBoxHull(2.2, 2, 2.1))
			} else {
				CreateSphereShape(bodies[0], &shapeDef, &Sphere{Radius: 2.5})
			}
			continue
		}

		target := bodies[pick%len(bodies)]
		switch {
		case kind < 2:
			def := DefaultBodyDef()
			switch {
			case worldKind == 2:
			case pick%16 == 0:
				def.Type = KinematicBody
			default:
				def.Type = DynamicBody
			}
			def.FixedRotation = pick%9 == 0
			def.Position = pickPlace(pick/16, pickSetting(worldKind != 0, 0.8, 1))
			def.Position.Y += pickSetting(worldKind != 0, 0, 3.5)
			def.Rotation = NormalizeQuat(Quat{V: Vec3{
				X: 0.3 * float32(pick%5), Y: 0.2 * float32(pick%3), Z: 0.1 * float32(pick%7),
			}, S: 1})
			def.LinearVelocity = pickVelocity(pick / 5).Mul(speed)
			if continuous {
				def.LinearVelocity = pickVelocity(3 * (pick / 5)).Mul(speed)
				def.GravityScale = pickSetting(pick%3 == 0, 4, 1)
				def.IsBullet = pick%5 < 2
				def.SafetyFactor = pickSetting(pick%4 == 0, 0.1, def.SafetyFactor)
			}
			def.AngularVelocity = pickVelocity(pick / 7).Mul(10)
			body := CreateBody(worldId, &def)
			createSolverShape(body, pick/3, 1, continuous)
			bodies = append(bodies, body)
		case kind < 13:
			timeStep := pickSetting(pick%40 < 4, 0, pickSetting(pick%40 < 10, 1.0/30, 1.0/60))
			for range 1 + pick%4 {
				worldId.Step(timeStep, subStepCount)
			}
			for _, event := range worldId.GetBodyEvents().MoveEvents {
				if event.Transform != event.BodyId.GetTransform() {
					panic("a move event does not have the last pose of its body")
				}
			}
			out = append(out, flatImpulses(worldId)...)
			out = append(out, flatIslands(worldId)...)
		case kind < 15:
			target.SetLinearVelocity(pickVelocity(3 * (pick / 7)).Mul(speed))
		case kind < 16:
			target.SetTransform(pickPlace(pick/5, 1), target.GetRotation())
		case kind < 17:
			createSolverShape(target, pick/3, 1.2, continuous)
		case kind < 18 && continuous:
			target.SetBullet(pick%3 != 0)
			worldId.EnableContinuous(pick%8 != 0)
		case kind < 19:
			// Only continuous collision sets this flag.
			if pick%2 != 0 {
				target = bodies[0]
			}
			_, _, sim := readBody(target)
			sim.flags |= hadTimeOfImpact
		case target != bodies[0]:
			DestroyBody(target)
			bodies, _ = removeSwap(bodies, pick%len(bodies))
		}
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
	def.EnablePreSolveEvents = true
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
	worldId.SetPreSolveCallback(func(_, _ ShapeId, _ Pos, _ Vec3) bool { return false })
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
		w.createContact(&w.shapes[0], &w.shapes[1], 0)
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

func expectPanic(t *testing.T, name string, call func()) {
	t.Helper()
	defer func() {
		if recover() == nil {
			t.Errorf("%s does not panic", name)
		}
	}()
	call()
}

func TestInvalidCallsPanic(t *testing.T) {
	worldId := createTestWorld(t)
	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	body := CreateBody(worldId, &bodyDef)
	sphere := &Sphere{Radius: 1}

	expectPanic(t, "a zero WorldDef", func() { CreateWorld(&WorldDef{}) })
	expectPanic(t, "a zero BodyDef", func() { CreateBody(worldId, &BodyDef{}) })
	expectPanic(t, "a zero ShapeDef", func() { CreateSphereShape(body, &ShapeDef{}, sphere) })
	expectPanic(t, "a null world", func() { CreateBody(WorldId{}, &bodyDef) })
	expectPanic(t, "a null body", func() { CreateSphereShape(BodyId{}, &shapeDef, sphere) })
	expectPanic(t, "a zero hull", func() { CreateHullShape(body, &shapeDef, &HullData{}) })
	expectPanic(t, "a negative inertia", func() {
		body.SetMassData(MassData{Mass: 1, Inertia: makeDiagonalMatrix(-1, 1, 1)})
	})

	nan := float32(math.NaN())
	expectPanic(t, "a negative time step", func() { worldId.Step(-1, 4) })
	expectPanic(t, "a step without sub-steps", func() { worldId.Step(1.0/60, 0) })
	expectPanic(t, "a velocity that is not a number", func() { body.SetLinearVelocity(Vec3{X: nan}) })
	expectPanic(t, "a force that is not a number", func() { body.ApplyForceToCenter(Vec3{X: nan}, true) })

	shape := CreateSphereShape(body, &shapeDef, sphere)
	expectPanic(t, "a gravity that is not a number", func() { worldId.SetGravity(Vec3{Y: nan}) })
	expectPanic(t, "a threshold that is not a number", func() { worldId.SetHitEventThreshold(nan) })
	expectPanic(t, "negative iterations", func() { worldId.SetRestitutionIterations(-1) })
	expectPanic(t, "a speed limit of zero", func() { worldId.SetMaximumLinearSpeed(0) })
	expectPanic(t, "an unknown body type", func() { body.SetType(BodyTypeCount) })
	expectPanic(t, "a negative damping", func() { body.SetLinearDamping(-1) })
	expectPanic(t, "a target that is not a pose", func() { body.SetTargetTransform(WorldTransform{}, 1.0/60, true) })
	expectPanic(t, "an impulse that is not a number", func() { body.ApplyLinearImpulse(Vec3{X: nan}, Pos{}, true) })
	expectPanic(t, "a negative density", func() { shape.SetDensity(-1, true) })
	expectPanic(t, "a negative friction", func() { shape.SetFriction(-1) })
	expectPanic(t, "a negative radius", func() { shape.SetSphere(&Sphere{Radius: -1}) })
	expectPanic(t, "a change to a zero hull", func() { shape.SetHull(&HullData{}) })
	expectPanic(t, "the hull of a sphere", func() { shape.GetHull() })
	expectPanic(t, "a wind that is not a number", func() { shape.ApplyWind(Vec3{X: nan}, 1, 1, true) })
	expectPanic(t, "water without a normal", func() { shape.ApplyBuoyancy(&Water{}, true) })
	DestroyShape(shape, true)

	tree := NewDynamicTree(0)
	tree.DestroyProxy(tree.CreateProxy(AABB{}, 1, 0))
	expectPanic(t, "an inverted box", func() { tree.CreateProxy(AABB{LowerBound: Vec3{X: 1}}, 1, 0) })
	expectPanic(t, "a proxy id of another tree", func() { tree.MoveProxy(5, AABB{}) })
	expectPanic(t, "a destroyed proxy", func() { tree.DestroyProxy(0) })

	w := getWorldFromId(worldId)
	w.locked = true
	expectPanic(t, "a step in a locked world", func() { worldId.Step(1.0/60, 4) })
	expectPanic(t, "a body in a locked world", func() { CreateBody(worldId, &bodyDef) })
	expectPanic(t, "a query in a locked world", func() { worldId.CastRayClosest(Vec3{}, Vec3AxisX(), DefaultQueryFilter()) })
	expectPanic(t, "a move in a locked world", func() { body.SetTransform(Vec3{}, QuatIdentity()) })
	expectPanic(t, "a type change in a locked world", func() { body.SetType(DynamicBody) })
	w.locked = false

	if len(w.bodies) != 1 || len(body.GetShapes()) != 0 {
		t.Error("a call that panics changed the world")
	}
}

// A game steps every frame, so a step must not leave work to the garbage
// collector.
func TestStepDoesNotAllocate(t *testing.T) {
	worldId := createTestWorld(t)
	groundDef, bodyDef, shapeDef := DefaultBodyDef(), DefaultBodyDef(), DefaultShapeDef()
	bodyDef.Type = DynamicBody
	shapeDef.EnableSensorEvents = true
	for range 3 {
		CreateSphereShape(CreateBody(worldId, &bodyDef), &shapeDef, &Sphere{Radius: 1})
	}
	bodyDef.IsBullet = true
	bodyDef.LinearVelocity = Vec3{X: 200}
	CreateSphereShape(CreateBody(worldId, &bodyDef), &shapeDef, &Sphere{Radius: 0.1})

	ground := CreateBody(worldId, &groundDef)
	shapeDef.IsSensor = true
	CreateSphereShape(ground, &shapeDef, &Sphere{Radius: 1000})
	for pick := range 13 {
		createTraceJoint(worldId, ground, CreateBody(worldId, &bodyDef), pick, 0)
	}

	if n := testing.AllocsPerRun(10, func() { worldId.Step(1.0/60, 4) }); n != 0 {
		t.Errorf("a step allocates %v times, want 0", n)
	}
}

// A pile that sleeps and wakes again uses the memory of the last time.
func TestSleepDoesNotAllocate(t *testing.T) {
	worldDef := DefaultWorldDef()
	worldDef.Gravity = Vec3{}
	worldId := CreateWorld(&worldDef)
	defer DestroyWorld(worldId)
	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	bodyDef.Type = DynamicBody
	shapeDef.Density = 0
	var bodies [3]BodyId
	for i := range bodies {
		bodyDef.Position = Vec3{X: 0.9 * float32(i)}
		bodies[i] = CreateBody(worldId, &bodyDef)
		CreateSphereShape(bodies[i], &shapeDef, &Sphere{Radius: 0.5})
	}
	if n := testing.AllocsPerRun(5, func() {
		for range 31 {
			worldId.Step(1.0/60, 4)
		}
		for _, body := range bodies {
			if body.IsAwake() {
				t.Fatal("a body at rest does not sleep")
			}
		}
		bodies[0].SetAwake(true)
		if worldId.GetAwakeBodyCount() != len(bodies) {
			t.Fatal("a body wakes without the bodies that it touches")
		}
	}); n != 0 {
		t.Errorf("sleep allocates %v times, want 0", n)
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

// The worker count changes where each block runs, but never a bit. The scene
// has meshes, sensors, fast bodies, bullets and bodies that fall asleep.
func TestStepIsWorkerCountIndependent(t *testing.T) {
	if platformMaxWorkers == 1 {
		t.Skip("this platform steps on one worker")
	}
	defer func(threshold int) { serialBodyThreshold = threshold }(serialBodyThreshold)
	serialBodyThreshold = 0

	// The last run changes its count in the middle.
	want, _ := stepWorkerScene(1, 1)
	for _, counts := range [][2]int{{2, 2}, {3, 3}, {8, 8}, {2, 8}} {
		got, workerCount := stepWorkerScene(counts[0], counts[1])
		if !slices.Equal(got, want) {
			t.Errorf("%v workers give the checksums %x, want %x", counts, got, want)
		}
		if workerCount != counts[1] {
			t.Errorf("the world has %d workers, want %d", workerCount, counts[1])
		}
	}
}

// createWorkerScene fills a world with 245 bodies over a mesh, a hull and a
// compound.
func createWorkerScene(workerCount int) WorldId {
	worldDef := DefaultWorldDef()
	worldDef.WorkerCount = workerCount
	worldId := CreateWorld(&worldDef)

	groundDef := DefaultBodyDef()
	groundDef.Position.Y = -4
	ground := CreateBody(worldId, &groundDef)
	createWorldMesh(ground, 1, meshGround)
	plateDef := DefaultShapeDef()
	CreateHullShape(ground, &plateDef, MakeOffsetBoxHull(20, 1, 20, Vec3{Y: -1}))

	// The compound and the kinematic body take the pairs off the dynamic tree.
	var floor CompoundDef
	for i := range 16 {
		center := Vec3{X: float32(i%4) - 1.5, Z: float32(i/4) - 1.5}
		floor.Spheres = append(floor.Spheres, CompoundSphereDef{Sphere: Sphere{Center: center, Radius: 0.6}, Material: DefaultSurfaceMaterial()})
	}
	compound, err := CreateCompound(&floor)
	if err != nil {
		panic(err)
	}
	CreateBakedCompoundShape(ground, &plateDef, compound)
	sweeperDef := DefaultBodyDef()
	sweeperDef.Type = KinematicBody
	sweeperDef.Position = Vec3{X: -12, Y: -2.5}
	sweeperDef.LinearVelocity = Vec3{X: 4}
	createSolverShape(CreateBody(worldId, &sweeperDef), 1, 1.5, false)

	for i := range 245 {
		def := DefaultBodyDef()
		def.Type = DynamicBody
		def.Position = pickPlace(i, 1).Add(Vec3{Y: 4})
		def.Rotation = pickRotation(i)
		def.IsBullet = i%25 == 0
		if i%10 == 0 {
			def.LinearVelocity = Vec3{X: 3, Y: -90}
		}
		body := CreateBody(worldId, &def)
		createSolverShape(body, i, 0.7, true)
		if i%4 == 0 {
			createSensorShape(body, i)
		}
	}
	return worldId
}

// stepWorkerScene returns the checksums of the scene and the last worker count.
func stepWorkerScene(firstCount, secondCount int) ([]uint64, int) {
	worldId := createWorkerScene(firstCount)
	defer DestroyWorld(worldId)

	var checksums []uint64
	var events uint64
	for i := range 300 {
		if i == 150 {
			worldId.SetWorkerCount(secondCount)
		}
		worldId.Step(1.0/60, 4)
		events = foldSensorEvents(events, worldId.GetSensorEvents())
		if i%20 == 0 {
			// The counters are sums and maxima, so the workers cannot change them.
			c := worldId.GetCounters()
			checksums = append(checksums, worldId.Checksum(), events, uint64(c.SATCallCount), uint64(c.SATCacheHitCount),
				uint64(c.DistanceIterations), uint64(c.PushBackIterations), uint64(c.RootIterations))
			for _, count := range c.ManifoldCounts {
				checksums = append(checksums, uint64(count))
			}
		}
	}
	return append(checksums, uint64(worldId.GetAwakeBodyCount())), worldId.GetWorkerCount()
}

// The parts of a step take no more time than the step.
func TestProfileCoversTheStep(t *testing.T) {
	worldId := createTestWorld(t)
	shapeDef := DefaultShapeDef()
	CreateHullShape(CreateBody(worldId, new(DefaultBodyDef())), &shapeDef, MakeOffsetBoxHull(10, 1, 10, Vec3{Y: -1}))
	bodyDef := DefaultBodyDef()
	bodyDef.Type = DynamicBody
	for i := range 10 {
		bodyDef.Position = Vec3{Y: 0.5 + float32(i)}
		CreateHullShape(CreateBody(worldId, &bodyDef), &shapeDef, MakeBoxHull(0.5, 0.5, 0.5))
	}
	for range 10 {
		worldId.Step(1.0/60, 4)
	}
	p := worldId.GetProfile()
	if !(p.Step > 0 && p.Constraints > 0 && p.SolveImpulses > 0) {
		t.Fatalf("the profile misses a stage: %+v", p)
	}
	const rounding = 1e-3
	if parts := p.Pairs + p.Collide + p.Solve + p.Sensors; parts > p.Step+rounding {
		t.Errorf("the parts take %v ms, more than the step of %v ms", parts, p.Step)
	}
}

// foldSensorEvents mixes the sensor events of a step, in order, into a hash.
func foldSensorEvents(hash uint64, events SensorEvents) uint64 {
	for _, e := range events.BeginEvents {
		hash = hash*1099511628211 ^ uint64(e.SensorShapeId.index1)<<32 ^ uint64(e.VisitorShapeId.index1)
	}
	for _, e := range events.EndEvents {
		hash = hash*1099511628211 ^ uint64(e.VisitorShapeId.index1)<<32 ^ uint64(e.SensorShapeId.index1)
	}
	return hash
}

// A panic on a worker reaches the caller of Step, and the world stays locked.
func TestWorkerPanicReachesTheCaller(t *testing.T) {
	if platformMaxWorkers == 1 {
		t.Skip("this platform steps on one worker")
	}
	defer func(threshold int) { serialBodyThreshold = threshold }(serialBodyThreshold)
	serialBodyThreshold = 0

	worldDef := DefaultWorldDef()
	worldDef.WorkerCount = 4
	worldId := CreateWorld(&worldDef)
	// Only the package can unlock a failed world, to free it for other tests.
	t.Cleanup(func() {
		getWorldFromId(worldId).locked = false
		DestroyWorld(worldId)
	})
	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	bodyDef.Type = DynamicBody
	for i := range 64 {
		// The last body has a mass that it does not count, and the
		// finalization panics.
		shapeDef.UpdateBodyMass = i < 63
		bodyDef.Position = pickPlace(i, 2)
		CreateSphereShape(CreateBody(worldId, &bodyDef), &shapeDef, &Sphere{Radius: 0.5})
	}

	var failure *WorkerPanic
	func() {
		defer func() { failure, _ = recover().(*WorkerPanic) }()
		worldId.Step(1.0/60, 4)
	}()
	if failure == nil || !strings.Contains(fmt.Sprint(failure.Value), "ApplyMassFromShapes") {
		t.Fatalf("Step panics with %v, want a WorkerPanic about the mass", failure)
	}
	defer func() {
		if recover() == nil {
			t.Error("a second Step on the failed world did not panic")
		}
	}()
	worldId.Step(1.0/60, 4)
}
