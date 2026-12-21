package b3

import (
	"hash"
	"hash/fnv"
	"slices"
)

func mixFriction(frictionA float32, idA uint64, frictionB float32, idB uint64) float32 {
	return float32(0.5*(frictionA+frictionB)) + float32(0.01*float32((idA+2*idB)%30))
}

func mixRestitution(restitutionA float32, _ uint64, restitutionB float32, _ uint64) float32 {
	return 0.5 * (restitutionA + restitutionB)
}

func hashFlags(digest hash.Hash64, flags ...bool) {
	for _, flag := range flags {
		if flag {
			hashInts(digest, 1)
		} else {
			hashInts(digest, 0)
		}
	}
}

func hashContacts(digest hash.Hash64, contacts []ContactData) {
	hashInts(digest, len(contacts))
	for _, c := range contacts {
		hashInts(digest, int(c.ContactId.index1), int(c.ShapeIdA.index1), int(c.ShapeIdB.index1), len(c.Manifolds))
	}
}

// flatAccess hashes what the accessors of a body, of its shapes and of the
// world return.
func flatAccess(worldId WorldId, id BodyId, point Vec3) []float32 {
	bodyHash, shapeHash, worldHash := fnv.New64a(), fnv.New64a(), fnv.New64a()
	hashValues(bodyHash,
		id.GetLocalPoint(point), id.GetWorldPoint(point), id.GetLocalVector(point), id.GetWorldVector(point),
		id.GetLocalPointVelocity(point), id.GetWorldPointVelocity(point),
		id.GetLocalCenter(), id.GetMaxExtent(), id.GetMaxExtentOrigin(),
		id.GetLinearVelocity(), id.GetAngularVelocity(),
		id.GetLocalRotationalInertia(), id.GetWorldInverseRotationalInertia(),
		id.GetMass(), id.GetInverseMass(), id.GetMinExtent(), id.GetLinearDamping(), id.GetAngularDamping(),
		id.GetGravityScale(), id.GetSleepThreshold(), id.GetSafetyFactor())
	hashFlags(bodyHash, id.IsSleepEnabled(), id.IsFixedRotation(), id.IsFastRotationAllowed(),
		id.IsContactRecyclingEnabled(), id.IsEnabled())
	hashInts(bodyHash, id.GetShapeCount(), id.GetJointCount(), int(id.GetType()))
	hashInts(bodyHash, int(getWorldFromId(worldId).bodies[id.index1-1].flags))
	hashContacts(bodyHash, id.GetContactData())

	for _, shapeId := range id.GetShapes() {
		mass, filter := shapeId.ComputeMassData(), shapeId.GetFilter()
		hashValues(shapeHash, shapeId.GetDensity(), shapeId.GetFriction(), shapeId.GetRestitution(),
			shapeId.GetSurfaceMaterial().RollingResistance, mass.Mass, shapeId.GetAABB(), mass.Center, mass.Inertia)
		hashFlags(shapeHash, shapeId.AreContactEventsEnabled(), shapeId.ArePreSolveEventsEnabled(), shapeId.AreHitEventsEnabled())
		hashInts(shapeHash, int(shapeId.GetType()), int(filter.GroupIndex), int(int32(filter.CategoryBits)))
		hashContacts(shapeHash, shapeId.GetContactData())
		switch shapeId.GetType() {
		case SphereShape:
			hashValues(shapeHash, shapeId.GetSphere())
		case CapsuleShape:
			hashValues(shapeHash, shapeId.GetCapsule())
		case MeshShape:
			mesh := shapeId.GetMesh()
			hashValues(shapeHash, mesh.Scale, int32(len(mesh.Data.Triangles())))
		case HeightShape:
			heightField := shapeId.GetHeightField()
			hashInts(shapeHash, heightField.CountX(), heightField.CountZ())
		case CompoundShape:
			hashInts(shapeHash, shapeId.GetCompound().ChildCount())
		default:
			hashValues(shapeHash, shapeId.GetHull().points)
		}
	}

	c, m := worldId.GetCounters(), worldId.GetMaxCapacity()
	hashValues(worldHash, worldId.GetBounds())
	hashInts(worldHash, c.BodyCount, c.ShapeCount, c.ContactCount, c.JointCount, c.IslandCount, c.AwakeContactCount,
		c.RecycledContactCount, c.StaticTreeHeight, c.TreeHeight)
	hashInts(worldHash, c.ColorCounts[:]...)
	hashInts(worldHash, c.SATCallCount, c.SATCacheHitCount, c.DistanceIterations, c.PushBackIterations, c.RootIterations)
	hashInts(worldHash, c.ManifoldCounts[:]...)
	hashInts(worldHash, m.StaticShapeCount, m.DynamicShapeCount, m.StaticBodyCount, m.DynamicBodyCount, m.ContactCount)
	propagate := float32(0)
	if worldId.IsRestitutionPropagationEnabled() {
		propagate = 1
	}
	hashValues(worldHash, worldId.GetRestitutionThreshold(), worldId.GetHitEventThreshold(),
		worldId.GetContactRecycleDistance(), worldId.GetMaximumLinearSpeed(), worldId.GetIsotropicInertiaTolerance(),
		float32(worldId.GetRestitutionIterations()), propagate, worldId.GetGravity())
	return flat(bodyHash.Sum64(), shapeHash.Sum64(), worldHash.Sum64())
}

func changeTraceGeometry(shapeId ShapeId, pick int) {
	size := pickNumber(pick, 3, 3, 0.6, 0.3)
	switch pick % 3 {
	case 0:
		shapeId.SetSphere(&Sphere{Center: Vec3{X: 0.1 * size}, Radius: 0.5 * size})
	case 1:
		shapeId.SetCapsule(&Capsule{Center1: Vec3{X: -0.3 * size}, Center2: Vec3{X: 0.3 * size, Y: 0.1}, Radius: 0.3 * size})
	default:
		shapeId.SetHull(MakeBoxHull(0.5*size, 0.4*size, 0.6*size))
	}
}

func changeTraceBody(id BodyId, change, pick int) {
	flag := pick%2 == 0
	switch change {
	case 0:
		id.SetLinearDamping(pickNumber(pick, 1, 4, 0, 0.5))
		id.SetAngularDamping(pickNumber(pick, 4, 4, 0, 0.7))
	case 1:
		id.SetGravityScale(pickNumber(pick, 1, 5, -0.5, 0.5))
	case 2:
		id.EnableSleep(flag)
	case 3:
		id.SetSleepThreshold(pickNumber(pick, 1, 4, 0, 0.4))
	case 4:
		id.SetSafetyFactor(pickNumber(pick, 1, 4, 0, 0.3))
	case 5:
		id.SetFixedRotation(flag)
	case 6:
		id.AllowFastRotation(flag)
	case 7:
		id.EnableContactRecycling(flag)
	case 8:
		id.EnableHitEvents(flag)
	default:
		id.SetAwake(flag)
	}
}

func changeTraceShape(id ShapeId, change, pick int) {
	flag := pick%2 == 0
	switch change {
	case 0:
		id.SetDensity(pickNumber(pick, 2, 4, 0, 500), flag)
	case 1:
		id.SetFriction(pickNumber(pick, 1, 4, 0, 0.4))
	case 2:
		id.SetRestitution(pickNumber(pick, 1, 4, 0, 0.3))
	case 3:
		material := id.GetSurfaceMaterial()
		material.Friction = pickNumber(pick, 1, 4, 0, 0.4)
		material.RollingResistance = pickNumber(pick, 4, 3, 0, 0.1)
		material.TangentVelocity = pickVelocity(pick / 12)
		id.SetSurfaceMaterial(material)
	case 4, 5:
		filter := DefaultFilter()
		filter.CategoryBits = 1 << (pick / 2 % 3)
		if pick/6%3 == 0 {
			filter.MaskBits = 3
		}
		filter.GroupIndex = pick/18%5 - 2
		id.SetFilter(filter, flag)
	case 6:
		id.EnableContactEvents(flag)
	case 7:
		id.EnablePreSolveEvents(flag)
	case 8:
		id.EnableHitEvents(flag)
	default:
		id.EnableSensorEvents(flag)
	}
}

func changeTraceWorld(id WorldId, change, pick int) {
	flag := pick%2 == 0
	switch change {
	case 0:
		id.SetGravity(pickVelocity(pick).Mul(5))
	case 1:
		id.SetRestitutionThreshold(pickNumber(pick, 1, 4, -0.5, 0.5))
	case 2:
		if pick%5 == 0 {
			id.SetRestitutionIterations(100)
		} else {
			id.SetRestitutionIterations(pick % 5)
		}
	case 3:
		id.EnableRestitutionPropagation(flag)
	case 4:
		id.SetHitEventThreshold(pickNumber(pick, 1, 4, -0.5, 0.5))
	case 5:
		id.SetContactTuning(pickNumber(pick, 1, 4, 0, 20), pickNumber(pick, 4, 3, 1, 5), pickNumber(pick, 12, 3, -1, 2))
	case 6:
		id.SetContactRecycleDistance(pickNumber(pick, 1, 5, -0.02, 0.02))
	case 7:
		id.SetMaximumLinearSpeed(pickNumber(pick, 1, 3, 4, 50))
	case 8:
		id.SetIsotropicInertiaTolerance(pickNumber(pick, 1, 4, -0.5, 0.6))
	case 9:
		if flag {
			id.SetFrictionCallback(mixFriction)
		} else {
			id.SetFrictionCallback(nil)
		}
	default:
		if flag {
			id.SetRestitutionCallback(mixRestitution)
		} else {
			id.SetRestitutionCallback(nil)
		}
	}
}

func pushWithFluid(id ShapeId, pick int, wake bool) {
	flow := pickVelocity(pick / 2).Mul(4)
	if pick%2 != 0 {
		// A strong wind reaches the limit of the force.
		strength := float32(4)
		if pick%11 == 0 {
			strength = 900
		} else if pick%11 < 4 {
			strength = 40
		}
		wind := Vec3{
			X: pickNumber(pick, 2, 9, -1, 0.25),
			Y: pickNumber(pick, 18, 5, -0.5, 0.25),
			Z: pickNumber(pick, 90, 7, -0.75, 0.25),
		}
		id.ApplyWind(wind.Mul(strength), pickNumber(pick, 5, 4, 0, 0.7), pickNumber(pick, 7, 3, 0, 0.6), wake)
		return
	}
	normal := Vec3AxisY()
	if pick%3 == 0 {
		normal = Vec3{X: 0.2, Y: 1, Z: -0.3}.Normalize()
	}
	id.ApplyBuoyancy(&Water{
		Normal:      normal,
		Position:    Vec3{Y: pickNumber(pick, 11, 5, -3, 1)},
		Density:     pickNumber(pick, 13, 3, 500, 700),
		Velocity:    flow,
		LinearDrag:  pickNumber(pick, 17, 4, 0, 15),
		AngularDrag: pickNumber(pick, 19, 4, 0, 15),
	}, wake)
}

// traceSurfaceSteps changes every setting of the world, the bodies and the
// shapes between the steps, with joints and sensors.
func traceSurfaceSteps(a *traceArgs) []float32 { return a.surfaceSteps(plainGround) }

// traceMeshSteps does the same with meshes on the static and the kinematic
// bodies, and asks queries.
func traceMeshSteps(a *traceArgs) []float32 { return a.surfaceSteps(meshGround) }

// traceHeightFieldSteps also puts height fields on the static bodies.
func traceHeightFieldSteps(a *traceArgs) []float32 { return a.surfaceSteps(terrainGround) }

// traceCompoundSteps also puts compounds on the static bodies.
func traceCompoundSteps(a *traceArgs) []float32 { return a.surfaceSteps(compoundGround) }

// traceGround is what the static bodies of surfaceSteps have.
type traceGround int

const (
	plainGround traceGround = iota
	meshGround
	terrainGround
	compoundGround
)

// groundOf returns the ground for a body. Only a mesh can move.
func (g traceGround) of(bodyType BodyType) traceGround {
	if bodyType == StaticBody {
		return g
	}
	return meshGround
}

// stopBelts skips the belts of the bodies in a world with compounds. The
// reference turns some of them around: see D-025.
func (g traceGround) stopBelts(body BodyId) {
	if g != compoundGround {
		return
	}
	for _, id := range body.GetShapes() {
		if id.GetType() != CompoundShape {
			material := id.GetSurfaceMaterial()
			material.TangentVelocity = Vec3{}
			id.SetSurfaceMaterial(material)
		}
	}
}

func (a *traceArgs) surfaceSteps(ground traceGround) []float32 {
	meshes, terrain := ground != plainGround, ground == terrainGround
	settings := int(a.f())
	worldDef := DefaultWorldDef()
	a.drawing.addCallbacks(&worldDef)
	worldId := CreateWorld(&worldDef)
	defer DestroyWorld(worldId)
	worldId.SetPreSolveCallback(func(shapeIdA, shapeIdB ShapeId, point Pos, normal Vec3) bool {
		if ground == compoundGround {
			// The reference gives a wrong point here: see D-025.
			return (shapeIdA.index1+shapeIdB.index1)%5 != 0
		}
		return (shapeIdA.index1+3*shapeIdB.index1)%5 != 0 || point.X+normal.Y > 0.5
	})
	worldId.SetCustomFilterCallback(func(shapeIdA, shapeIdB ShapeId) bool {
		return (7*shapeIdA.index1+2*shapeIdB.index1)%4 != 0
	})

	var out []float32
	var bodies []BodyId
	for len(a.in) > 0 {
		kind, pick, part := int(a.f()), int(a.f()), int(a.f())
		if kind == 0 {
			def := DefaultBodyDef()
			def.IsEnabled = part%13 != 0
			def.IsAwake = part%5 != 0
			def.IsBullet = part%6 == 0
			speed := float32(5)
			if meshes && part%3 == 0 {
				speed = 90
			}
			def.LinearVelocity = pickVelocity(part / 11).Mul(speed)
			if len(bodies) == 0 {
				def.Position.Y = -4
				if terrain {
					// A height field starts at the origin of its body.
					def.Position = Vec3{X: -5, Y: -4, Z: -5}
				}
				shapeDef := DefaultShapeDef()
				bodies = append(bodies, CreateBody(worldId, &def))
				switch ground {
				case terrainGround:
					CreateHeightFieldShape(bodies[0], &shapeDef, pickHeightField(settings, 8))
				case compoundGround:
					CreateBakedCompoundShape(bodies[0], &shapeDef, pickCompound(settings, 60, 1.2))
				case meshGround:
					// Many meshes in one place need more colors than there are.
					createWorldMesh(bodies[0], settings, meshGround)
					for j := 1; j < 30 && settings%5 == 0; j++ {
						createWorldMesh(bodies[0], settings+96*j, meshGround)
					}
				default:
					CreateHullShape(bodies[0], &shapeDef, MakeBoxHull(8, 1, 8))
				}
				continue
			}
			switch pick % 7 {
			case 0:
			case 1:
				def.Type = KinematicBody
			default:
				def.Type = DynamicBody
			}
			def.Position = pickPlace(pick/7, 0.7)
			def.Rotation = pickRotation(part / 7)
			body := CreateBody(worldId, &def)
			switch {
			case meshes && def.Type != DynamicBody:
				createWorldMesh(body, part/4, ground.of(def.Type))
			case part%4 == 0:
				createSensorShape(body, part/4)
			default:
				createSolverShape(body, part/4, 0.7, true)
				ground.stopBelts(body)
			}
			bodies = append(bodies, body)
			continue
		}

		target := bodies[pick%len(bodies)]
		var shapeId ShapeId
		shapeIds := target.GetShapes()
		if len(shapeIds) > 0 {
			shapeId = shapeIds[pick/64%len(shapeIds)]
		}
		isCompound := len(shapeIds) > 0 && shapeId.GetType() == CompoundShape
		switch {
		case kind < 8:
			timeStep := float32(1.0 / 60)
			if pick%20 == 0 {
				timeStep = 0
			}
			stepCount := 20
			if settings%2 != 0 {
				stepCount = 4
			}
			for range 1 + part%stepCount {
				for k := 0; k < len(bodies) && settings%3 != 0; k++ {
					for _, id := range bodies[k].GetShapes() {
						pushWithFluid(id, settings/3+k, settings%5 == 0)
					}
				}
				if !stepInOnePiece(worldId, timeStep, 4) {
					a.in = nil
					return out
				}
			}
			validateWorld(getWorldFromId(worldId))
			out = append(out, flatImpulses(worldId)...)
			out = append(out, flatIslands(worldId)...)
			out = append(out, flatJoints(worldId)...)
			out = append(out, flatSensors(worldId)...)
		case kind < 10:
			if other := bodies[part%len(bodies)]; target != other {
				createTraceJoint(worldId, target, other, pick/7, part/3)
			}
		case kind < 12:
			bodyType := BodyType(part % 3)
			if slices.ContainsFunc(shapeIds, func(id ShapeId) bool {
				return id.GetType() == HeightShape || id.GetType() == CompoundShape
			}) {
				bodyType = StaticBody
			}
			target.SetType(bodyType)
		case kind < 14:
			if target.IsEnabled() {
				target.Disable()
			} else {
				target.Enable()
			}
		case kind < 16:
			changeTraceBody(target, part%10, part/10)
		case kind < 18:
			changeTraceWorld(worldId, part%11, part/11)
		case kind == 18:
			impulse := pickVelocity(part / 27).Mul(pickNumber(part, 9, 3, 20, 900))
			wake := part%2 != 0
			switch part % 3 {
			case 0:
				target.ApplyLinearImpulse(impulse, pickPlace(part/5, 0.7), wake)
			case 1:
				target.ApplyLinearImpulseToCenter(impulse, wake)
			default:
				target.ApplyAngularImpulse(impulse.Mul(0.1), wake)
			}
		case kind == 19:
			transform := target.GetTransform()
			if part%4 != 0 {
				distance := float32(0.1)
				if part%4 == 1 {
					distance = 0.0001
				}
				transform.P = transform.P.Add(pickVelocity(part / 4).Mul(distance))
				if part%5 == 0 {
					transform.Q = pickRotation(part / 5)
				}
				if part%7 == 0 {
					transform.Q = NegateQuat(transform.Q)
				}
			}
			timeStep := float32(1.0 / 60)
			if part%11 == 0 {
				timeStep = 0
			}
			if part%3 == 0 {
				target.SetFixedRotation(true)
			}
			target.SetTargetTransform(transform, timeStep, part%2 != 0)
		case kind > 25:
			out = append(out, askMeshes(worldId, target, part)...)
		case kind == 20 && len(shapeIds) < 16 && meshes && target.GetType() != DynamicBody:
			createWorldMesh(target, part, ground.of(target.GetType()))
		case kind == 20 && len(shapeIds) < 16:
			createSolverShape(target, part, 0.8, true)
			ground.stopBelts(target)
		case len(shapeIds) > 0 && kind < 23 && !isCompound && meshes && part%4 != 0 && target.GetType() != DynamicBody:
			shapeId.SetMesh(pickMesh(part / 4))
		case len(shapeIds) > 0 && kind < 23 && !isCompound:
			changeTraceGeometry(shapeId, part)
			if part%2 != 0 {
				target.ApplyMassFromShapes()
			}
		case len(shapeIds) > 0:
			change := part % 10
			if isCompound && change < 4 {
				// The materials of a compound cannot change.
				change = 0
			}
			if count := shapeId.GetMeshMaterialCount(); meshes && part/10%2 != 0 && count > 0 && !isCompound {
				material := shapeId.GetMeshSurfaceMaterial(part / 20 % count)
				material.Friction = pickNumber(part, 100, 4, 0, 0.4)
				material.Restitution = pickNumber(part, 400, 3, 0, 0.4)
				shapeId.SetMeshMaterial(material, part/20%count)
			}
			changeTraceShape(shapeId, change, part/10)
			ground.stopBelts(target)
		}
		out = append(out, flatAccess(worldId, target, pickPlace(part, 0.3))...)
		out = append(out, a.drawing.flat(worldId, part)...)
	}
	return out
}

// traceSubmerged measures a sphere, a capsule and a box below a surface. Some
// surfaces are exactly along or across the axis of the capsule.
func traceSubmerged(a *traceArgs) []float32 {
	kind, normal, offset := int(a.f()), a.v3(), a.f()
	axis, sizes := a.v3(), a.v3()
	if kind == 5 {
		axis = Vec3{}
	}
	switch kind {
	case 0:
		normal = axis
	case 1:
		normal = Cross(normal, axis)
	}
	if normal.LenSq() > 1e-6 {
		normal = normal.Normalize()
	} else {
		normal = Vec3AxisY()
	}
	far := Plane{Normal: normal, Offset: 2 * offset}
	near := Plane{Normal: normal, Offset: offset}
	half := Abs(sizes).Add(Vec3{X: 0.1, Y: 0.1, Z: 0.1})

	sphereVolume, sphereCenter := submergedSphere(&Sphere{Center: axis, Radius: 0.5 + float32(0.5*sizes.X)}, far)
	capsuleVolume, capsuleCenter := submergedCapsule(&Capsule{Center1: axis.Mul(-1), Center2: axis, Radius: half.Y}, far)
	hullVolume, hullCenter := submergedHull(MakeBoxHull(half.X, half.Y, half.Z), near)
	return flat(sphereVolume, sphereCenter, capsuleVolume, capsuleCenter, hullVolume, hullCenter)
}
