package b3

import "hash/fnv"

// flatSensors hashes the events of the last step and the overlaps of every
// sensor.
func flatSensors(worldId WorldId) []float32 {
	w := getWorldFromId(worldId)
	digest, overlaps := fnv.New64a(), fnv.New64a()
	events := worldId.GetSensorEvents()
	for _, e := range events.BeginEvents {
		hashInts(digest, int(e.SensorShapeId.index1), int(e.SensorShapeId.generation),
			int(e.VisitorShapeId.index1), int(e.VisitorShapeId.generation))
	}
	for _, e := range events.EndEvents {
		hashInts(digest, int(e.SensorShapeId.index1), int(e.SensorShapeId.generation),
			int(e.VisitorShapeId.index1), int(e.VisitorShapeId.generation))
	}
	for i := range w.shapes {
		s := &w.shapes[i]
		if s.id == nullIndex {
			continue
		}
		visitors := w.makeShapeId(s).GetSensorOverlaps()
		hashInts(overlaps, s.sensorIndex, len(visitors))
		for _, v := range visitors {
			hashInts(overlaps, int(v.index1), int(v.generation))
		}
	}
	return flat(len(events.BeginEvents), len(events.EndEvents), digest.Sum64(), overlaps.Sum64(), worldId.Checksum())
}

// createSensorShape picks a shape. A thin one lets a fast body pass it in one
// step.
func createSensorShape(body BodyId, pick int) {
	def := DefaultShapeDef()
	def.IsSensor = pick%5 < 2
	def.EnableSensorEvents = pick%11 != 0
	def.EnableCustomFiltering = pick%13 == 0
	def.EnablePreSolveEvents = pick%17 == 0
	def.Filter.CategoryBits = 1 << (pick % 3)
	if pick%7 == 0 {
		def.Filter.MaskBits = 3
	}
	switch group := pick % 19; {
	case group < 6:
		def.Filter.GroupIndex = 1
	case group < 9:
		def.Filter.GroupIndex = -1
	}
	pick /= 11
	size := 0.5 + float32(0.4*float32(pick%4))
	pick /= 4
	switch pick % 4 {
	case 0:
		CreateSphereShape(body, &def, &Sphere{Center: Vec3{X: 0.1 * float32(pick%5)}, Radius: 0.4 * size})
	case 1:
		CreateCapsuleShape(body, &def, &Capsule{Center1: Vec3{X: -0.4 * size}, Center2: Vec3{X: 0.4 * size}, Radius: 0.2 * size})
	case 2:
		CreateHullShape(body, &def, MakeBoxHull(size, 0.05, size))
	default:
		CreateHullShape(body, &def, MakeBoxHull(size, 0.5*size, size))
	}
}

// traceSensorSteps moves bodies through sensors, and changes the shapes between
// the steps.
func traceSensorSteps(a *traceArgs) []float32 {
	settings := int(a.f())
	worldDef := DefaultWorldDef()
	if settings%3 != 0 {
		worldDef.Gravity = Vec3{}
	}
	worldDef.EnableContinuous = settings%5 != 0
	worldId := CreateWorld(&worldDef)
	defer DestroyWorld(worldId)
	worldId.SetPreSolveCallback(func(shapeIdA, shapeIdB ShapeId, point Pos, normal Vec3) bool {
		return (shapeIdA.index1+3*shapeIdB.index1)%5 != 0 || point.X+normal.Y > 0.5
	})
	worldId.SetCustomFilterCallback(func(shapeIdA, shapeIdB ShapeId) bool {
		return (7*shapeIdA.index1+2*shapeIdB.index1)%4 != 0
	})

	var out []float32
	var bodies []BodyId
	for len(a.in) > 0 {
		kind, pick := int(a.f()), int(a.f())
		if kind == 0 {
			def := DefaultBodyDef()
			def.Type = [4]BodyType{StaticBody, KinematicBody, DynamicBody, DynamicBody}[pick%4]
			def.Position = pickPlace(pick/4, 0.6)
			if pick%3 == 0 {
				def.Rotation = pickRotation(pick / 5)
			}
			speed := float32(10)
			if pick%5 == 0 {
				speed = 120
			}
			def.LinearVelocity = pickVelocity(3 * (pick / 7)).Mul(speed)
			def.IsBullet = pick%9 < 3
			body := CreateBody(worldId, &def)
			for j := range 1 + pick/9%2 {
				createSensorShape(body, pick/(2+j))
			}
			bodies = append(bodies, body)
			continue
		}

		target := bodies[pick%len(bodies)]
		var shapeId ShapeId
		if shapeIds := target.GetShapes(); len(shapeIds) > 0 {
			shapeId = shapeIds[pick/7%len(shapeIds)]
		}
		switch {
		case kind < 10:
			timeStep := float32(1.0 / 60)
			if pick%10 == 0 {
				timeStep = 0
			}
			for range 1 + pick%3 {
				worldId.Step(timeStep, 4)
				out = append(out, flatSensors(worldId)...)
			}
		case kind < 12:
			target.SetTransform(pickPlace(pick/5, 0.6), target.GetRotation())
		case kind < 14:
			target.SetLinearVelocity(pickVelocity(3 * (pick / 7)).Mul(120))
		case kind == 14:
			createSensorShape(target, pick/3)
		case kind == 15 && !shapeId.IsNull():
			shapeId.EnableSensorEvents(!shapeId.AreSensorEventsEnabled())
		case kind == 16 && !shapeId.IsNull():
			// A new shape often takes the slot at once.
			DestroyShape(shapeId, true)
			if pick%2 != 0 {
				createSensorShape(target, pick/3)
			}
		case kind == 17 && len(bodies) > 4:
			DestroyBody(target)
			bodies, _ = removeSwap(bodies, pick%len(bodies))
		case kind == 18:
			// A query finds the sensors too.
			result := worldId.CastRayClosest(pickPlace(pick/3, 1), pickPlace(pick/11, 2), DefaultQueryFilter())
			out = append(out, flat(int(result.ShapeId.index1), result.Hit && result.ShapeId.IsSensor())...)
		}
	}
	return out
}
