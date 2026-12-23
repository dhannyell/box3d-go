package b3

import (
	"hash"
	"hash/fnv"
	"math"
	"testing"
)

// queryLog collects what a query gives to its callback. The mode picks the
// results of the callback.
type queryLog struct {
	digest hash.Hash64
	count  int
	mode   int
	planes []CollisionPlane
}

func (l *queryLog) hit(hit CastHit, last int) {
	l.count++
	hashValues(l.digest, hit.ShapeId.index1, hit.Point, hit.Normal, hit.Fraction, int32(hit.UserMaterialId),
		int32(hit.TriangleIndex), int32(last))
}

func (l *queryLog) overlap(shapeId ShapeId) bool {
	l.count++
	hashValues(l.digest, shapeId.index1)
	return l.mode != 3 || l.count%2 == 0
}

func (l *queryLog) cast(hit CastHit) float32 {
	l.hit(hit, hit.ChildIndex)
	odd := l.count%2 != 0
	switch {
	case l.mode == 0, l.mode == 2 && !odd:
		return hit.Fraction
	case l.mode == 2:
		return -1
	case l.mode == 3 && l.count == 2:
		return 0
	case l.mode == 4 && odd:
		return 0.5 + float32(0.5*hit.Fraction)
	default:
		return 1
	}
}

func (l *queryLog) plane(shapeId ShapeId, result PlaneResult) bool {
	l.count++
	hashValues(l.digest, shapeId.index1, result.Plane, result.Point)
	if i := len(l.planes); i < 8 {
		plane := CollisionPlane{Plane: result.Plane, PushLimit: math.MaxFloat32, Push: 1, ClipVelocity: (i+l.mode)%4 != 0}
		if (i+l.mode)%3 == 0 {
			plane.PushLimit = 0.05
		}
		l.planes = append(l.planes, plane)
	}
	return l.mode != 3 || l.count%2 == 0
}

func flatBodyCast(r BodyCastResult) []float32 {
	log := queryLog{digest: fnv.New64a()}
	log.hit(r.CastHit, r.Iterations)
	return flat(r.Hit, 1, log.digest.Sum64())
}

func createQueryShape(body BodyId, pick int) {
	def := DefaultShapeDef()
	def.Filter.CategoryBits = 1 << (pick % 3)
	if pick%5 == 0 {
		def.Filter.MaskBits = 2
	}
	def.ExplosionScale = float32(0.5 * float32(pick%4))
	def.BaseMaterial.UserMaterialId = uint64(pick % 100)
	pick /= 7
	size := 0.6 + float32(0.3*float32(pick%4))
	offset := pickPlace(pick/4, 1).Mul(0.2)
	switch pick % 3 {
	case 0:
		CreateSphereShape(body, &def, &Sphere{Center: offset, Radius: 0.5 * size})
	case 1:
		CreateCapsuleShape(body, &def, &Capsule{Center1: Vec3{X: -0.4 * size}, Center2: offset, Radius: 0.3 * size})
	default:
		CreateHullShape(body, &def, MakeOffsetBoxHull(0.5*size, 0.4*size, 0.6*size, offset))
	}
}

// traceWorldQueries asks a world of mixed bodies every kind of question,
// between steps, explosions and moves.
func traceWorldQueries(a *traceArgs) []float32 {
	worldDef := DefaultWorldDef()
	worldDef.Gravity = Vec3{}
	worldId := CreateWorld(&worldDef)
	defer DestroyWorld(worldId)

	var out []float32
	put := func(values ...any) { out = append(out, flat(values...)...) }
	var bodies []BodyId
	for len(a.in) > 0 {
		kind, pick := int(a.f()), int(a.f())
		origin, translation := a.v3(), a.v3()
		if kind == 0 {
			def := DefaultBodyDef()
			def.Type = [4]BodyType{StaticBody, KinematicBody, DynamicBody, DynamicBody}[pick%4]
			def.Position, def.Rotation = origin, pickRotation(pick/3)
			def.LinearVelocity = translation.Mul(0.5)
			body := CreateBody(worldId, &def)
			bodies = append(bodies, body)
			if pick/4%8 != 0 {
				for j := range 1 + pick/32%3 {
					createQueryShape(body, pick/(5+j))
				}
			}
			continue
		}

		log := queryLog{digest: fnv.New64a(), mode: pick / 13 % 5}
		filter := DefaultQueryFilter()
		if pick%4 == 0 {
			filter.MaskBits = 1 << (pick / 4 % 3)
		}
		if pick%3 == 0 {
			filter.CategoryBits = 1
		}
		proxy := ShapeProxy{Points: MakeBoxHull(0.5, 0.3, 0.4).Points()}
		if pick%5 < 2 {
			proxy.Points = proxy.Points[:1+pick%5]
		}
		if pick%7 < 3 {
			proxy.Radius = 0.2
		}
		mover := Capsule{Center1: Vec3{X: 0.05 * float32(pick%6), Y: -0.4}, Center2: Vec3{Y: 0.4, Z: 0.1}, Radius: 0.3}
		if pick%11 == 0 {
			mover.Radius = 0
		}
		target := bodies[pick/11%len(bodies)]
		pose := target.GetTransform()
		if pick%3 == 0 {
			pose = Transform{P: pose.P.Add(translation.Mul(0.1)), Q: pickRotation(pick / 17)}
		}
		maxFraction := float32(1)
		if pick%8 == 0 {
			maxFraction = 0.4
		}
		// towards aims near the body.
		towards := func(scale float32) Vec3 { return MulAdd(pose.P.Sub(origin), scale, translation) }

		switch kind {
		case 1:
			for range 1 + pick%4 {
				worldId.Step(1.0/60, 4)
			}
		case 2:
			end := origin.Add(translation)
			stats := worldId.OverlapAABB(AABB{LowerBound: Min(origin, end), UpperBound: Max(origin, end)}, filter, log.overlap)
			put(stats.NodeVisits, stats.LeafVisits)
		case 3:
			stats := worldId.OverlapShape(origin, &proxy, filter, log.overlap)
			put(stats.NodeVisits, stats.LeafVisits)
		case 4:
			stats := worldId.CastRay(origin, translation, filter, log.cast)
			put(stats.NodeVisits, stats.LeafVisits)
		case 5:
			result := worldId.CastRayClosest(origin, translation, filter)
			log.hit(result.CastHit, result.ChildIndex)
			put(result.Stats.NodeVisits, result.Stats.LeafVisits, result.Hit)
		case 6:
			stats := worldId.CastShape(origin, &proxy, translation, filter, log.cast)
			put(stats.NodeVisits, stats.LeafVisits)
		case 7:
			var callback MoverFilterCallback
			if pick%2 != 0 {
				callback = func(shapeId ShapeId) bool {
					hashValues(log.digest, shapeId.index1)
					return shapeId.index1%4 != 1
				}
			}
			put(worldId.CastMover(origin, &mover, translation, filter, callback))
		case 8, 9:
			if kind == 8 {
				worldId.CollideMover(origin, &mover, filter, log.plane)
			} else {
				// Start near the body, so that the two touch. The reference has no
				// callback here, so it always goes on.
				target.CollideMover(pose.P.Add(origin.Mul(0.15)), &mover, filter, pose, func(shapeId ShapeId, result PlaneResult) bool {
					log.plane(shapeId, result)
					return true
				})
			}
			result := SolvePlanes(translation.Mul(0.1), log.planes)
			put(result.Delta, result.IterationCount, ClipVector(translation, log.planes))
			for _, plane := range log.planes {
				hashValues(log.digest, plane.Push)
			}
		case 10:
			out = append(out, flatBodyCast(target.CastRay(origin, towards(0.2), filter, maxFraction, pose))...)
		case 11:
			out = append(out, flatBodyCast(target.CastShape(origin, &proxy, towards(0.2), filter, maxFraction, pick%2 == 0, pose))...)
		case 12:
			put(target.OverlapShape(pose.P.Add(origin.Mul(0.6)), &proxy, filter, pose))
		case 13:
			end := Transform{P: MulAdd(pose.P, 0.2, translation), Q: pickRotation(pick / 19)}
			result := target.TimeOfImpactMover(origin, &mover, towards(0.1), filter, pose, end)
			put(result.Point, result.Normal, result.Fraction, int(result.ShapeId.index1))
		case 14:
			if pick%2 != 0 {
				// Inside more than one shape.
				origin = target.GetPosition().Add(origin.Mul(0.1))
			}
			point, distance := target.GetClosestPoint(origin)
			put(distance, point)
			ray := MulAdd(target.GetPosition().Sub(origin), 0.2, translation)
			for _, shapeId := range target.GetShapes() {
				output := shapeId.RayCast(origin, ray)
				put(shapeId.GetClosestPoint(origin), output.Point, output.Normal, output.Fraction, output.Hit)
			}
		case 15:
			def := DefaultExplosionDef()
			def.MaskBits = filter.MaskBits
			def.Position = origin
			if pick%5 == 0 {
				def.Position = target.GetWorldCenter()
			}
			def.Radius = float32(0.5 * float32(pick%4))
			def.Falloff = float32(0.7 * float32(pick/4%3))
			def.ImpulsePerArea = 500
			if pick%7 == 0 {
				def.ImpulsePerArea = -300
			}
			if pick%2 != 0 {
				target.SetAwake(false)
				def.Position = target.GetPosition().Add(origin.Mul(0.5))
			}
			worldId.Explode(&def)
			put(worldId.GetAwakeBodyCount(), worldId.Checksum())
		case 16:
			target.SetAwake(pick%5 == 0)
		default:
			target.SetTransform(origin, pickRotation(pick/23))
		}
		put(log.count, log.digest.Sum64())
	}
	put(worldId.GetAwakeBodyCount(), worldId.Checksum())
	return out
}

func TestInvalidQueriesPanic(t *testing.T) {
	worldId := createTestWorld(t)
	bodyDef, filter := DefaultBodyDef(), DefaultQueryFilter()
	body := CreateBody(worldId, &bodyDef)
	createQueryShape(body, 1)
	shapeId := body.GetShapes()[0]

	pose := TransformIdentity()
	nan := Vec3{X: float32(math.NaN())}
	proxy := &ShapeProxy{Points: []Vec3{{}}}
	expectPanic(t, "an inverted box", func() { worldId.OverlapAABB(AABB{LowerBound: Vec3AxisX()}, filter, nil) })
	expectPanic(t, "an origin that is not a number", func() { worldId.OverlapShape(nan, proxy, filter, nil) })
	expectPanic(t, "a proxy without points", func() { worldId.CastShape(Vec3{}, &ShapeProxy{}, Vec3{}, filter, nil) })
	expectPanic(t, "a ray that is not a number", func() { worldId.CastRay(Vec3{}, nan, filter, nil) })
	expectPanic(t, "a mover with a negative radius", func() { worldId.CollideMover(Vec3{}, &Capsule{Radius: -1}, filter, nil) })
	expectPanic(t, "a negative fraction", func() { body.CastRay(Vec3{}, Vec3AxisX(), filter, -1, pose) })
	expectPanic(t, "a zero pose", func() { body.OverlapShape(Vec3{}, proxy, filter, Transform{}) })
	expectPanic(t, "a target of a body that is not a number", func() { body.GetClosestPoint(nan) })
	expectPanic(t, "a target of a shape that is not a number", func() { shapeId.GetClosestPoint(nan) })

	for _, def := range []ExplosionDef{{Position: nan}, {Radius: -1}, {Falloff: -1}, {ImpulsePerArea: nan.X}} {
		expectPanic(t, "an explosion that is not valid", func() { worldId.Explode(&def) })
	}

	// The workers of the step change the trees while a callback runs.
	shapeDef := DefaultShapeDef()
	shapeDef.EnablePreSolveEvents = true
	CreateSphereShape(body, &shapeDef, &Sphere{Radius: 1})
	bodyDef.Type = DynamicBody
	CreateSphereShape(CreateBody(worldId, &bodyDef), &shapeDef, &Sphere{Radius: 1})
	worldId.SetPreSolveCallback(func(ShapeId, ShapeId, Pos, Vec3) bool {
		worldId.OverlapAABB(AABB{UpperBound: Vec3AxisX()}, filter, nil)
		return true
	})
	expectPanic(t, "a query during a step", func() { worldId.Step(1.0/60, 4) })
	getWorldFromId(worldId).locked = false
}

// A game asks many questions every frame, so a query must not leave work to the
// garbage collector.
func TestQueriesDoNotAllocate(t *testing.T) {
	worldId := createTestWorld(t)
	bodyDef, filter := DefaultBodyDef(), DefaultQueryFilter()
	bodyDef.Type = DynamicBody
	for pick := range 21 {
		createQueryShape(CreateBody(worldId, &bodyDef), 1+10*pick)
	}
	proxy := &ShapeProxy{Points: []Vec3{{}}, Radius: 1}
	mover := &Capsule{Center2: Vec3AxisY(), Radius: 1}
	explosion := DefaultExplosionDef()
	explosion.Radius, explosion.ImpulsePerArea = 1, 1
	origin, translation := Vec3{X: -5}, Vec3{X: 10}

	found := 0
	overlap := func(ShapeId) bool { found++; return true }
	plane := func(ShapeId, PlaneResult) bool { found++; return true }
	cast := func(CastHit) float32 { found++; return 1 }
	n := testing.AllocsPerRun(10, func() {
		worldId.OverlapShape(Vec3{}, proxy, filter, overlap)
		worldId.CastRay(origin, translation, filter, cast)
		worldId.CastRayClosest(origin, translation, filter)
		worldId.CastShape(origin, proxy, translation, filter, cast)
		worldId.CastMover(origin, mover, translation, filter, overlap)
		worldId.CollideMover(Vec3{}, mover, filter, plane)
		worldId.Explode(&explosion)
	})
	if n != 0 || found == 0 {
		t.Errorf("the queries allocate %v times and find %d shapes, want 0 and some", n, found)
	}
}
