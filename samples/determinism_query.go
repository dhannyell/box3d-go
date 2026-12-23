package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

const spawnLimit = 50

// querySpawn makes each new body from the results of queries. So a different
// result changes all the steps after it.
type querySpawn struct {
	restScene
	random    xorShift
	frames    int
	hits      int
	queryHash sceneHash

	// These are the last queries, for the drawing.
	ray      b3.RayResult
	origin   b3.Pos
	along    b3.Vec3
	overlaps b3.AABB
	cast     queryShape
	fraction float32
}

func newQuerySpawn(ctx *Context) Sample {
	s := &querySpawn{
		restScene: restScene{
			Base: NewBase(ctx, View{Yaw: 30, Pitch: 20, Radius: 35}),
			want: sleepResult{step: 242, hash: 0xF3AD9BA6},
		},
		random: 71689,
		cast:   pointShape(0.5),
	}
	s.World.SetGravity(b3.Vec3{})
	return s
}

// Step adds one body for each step. It runs one step in ten frames until all
// bodies are there, so that you can see the queries.
func (s *querySpawn) Step() {
	const framesForEachStep = 10
	s.frames++
	if len(s.bodies) < spawnLimit {
		if s.frames%framesForEachStep == 0 {
			s.Base.Step()
			s.spawn()
		}
		return
	}
	s.restScene.Step()
}

func (s *querySpawn) spawn() {
	const rayRange, rayLength, spawnGap, spawnRange = 12, 30, 1.2, 6
	filter := b3.DefaultQueryFilter()

	// A ray finds the place of the body.
	s.origin = s.random.vector(-rayRange, rayRange)
	unit := s.random.rotation().V
	s.along = unit.Mul(rayLength)
	s.ray = s.World.CastRayClosest(s.origin, s.along, filter)
	var position b3.Pos
	if s.ray.Hit {
		s.hits++
		s.queryHash.add(math.Float32bits(s.ray.Fraction))
		s.queryHash.addVector(s.ray.Normal)
		position = s.ray.Point.Add(s.ray.Normal.Mul(spawnGap))
	} else {
		position = s.random.vector(-spawnRange, spawnRange)
	}

	// The number of shapes in a box helps to choose the kind of shape.
	center, extent := s.random.vector(-10, 10), s.random.between(1, 4)
	half := b3.Vec3{X: extent, Y: extent, Z: extent}
	s.overlaps = b3.AABB{LowerBound: center.Sub(half), UpperBound: center.Add(half)}
	count := 0
	s.World.OverlapAABB(s.overlaps, filter, func(shape b3.ShapeId) bool {
		count++
		s.queryHash.add(uint32(b3.StoreShapeId(shape) >> 32)) // the index of the shape
		return true
	})
	s.hits += count

	// A moving sphere gives the size.
	var hit b3.CastHit
	var isHit bool
	s.World.CastShape(s.origin, &s.cast.ShapeProxy, s.along, filter, closestTo(&hit, &isHit, true))
	s.fraction = 1
	if isHit && hit.Fraction < 1 {
		s.fraction = hit.Fraction
		s.hits++
		s.queryHash.add(math.Float32bits(s.fraction))
	}
	size := 0.3 + float32(0.2*s.fraction)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.Position, bodyDef.Rotation = position, s.random.rotation()
	bodyDef.LinearVelocity, bodyDef.AngularVelocity = s.random.vector(-0.2, 0.2), s.random.vector(-0.5, 0.5)
	bodyDef.LinearDamping, bodyDef.AngularDamping = 1, 1 // all bodies come to rest
	shapeDef.BaseMaterial.RollingResistance = 0.2
	body := b3.CreateBody(s.World, &bodyDef)
	switch (len(s.bodies) + count) % 3 {
	case 0:
		b3.CreateSphereShape(body, &shapeDef, &b3.Sphere{Radius: size})
	case 1:
		b3.CreateCapsuleShape(body, &shapeDef, &b3.Capsule{Center1: b3.Vec3{Y: -size}, Center2: b3.Vec3{Y: size}, Radius: 0.7 * size})
	default:
		b3.CreateHullShape(body, &shapeDef, b3.MakeBoxHull(size, 0.7*size, 0.5*size))
	}
	s.bodies = append(s.bodies, body)
}

func (s *querySpawn) Render() {
	s.restScene.Render()
	s.Print("bodies: %d of %d, query hits: %d, query hash: 0x%08X", len(s.bodies), spawnLimit, s.hits, uint32(s.queryHash))
	s.Print("ray: yellow, overlap box: magenta, moving sphere: cyan")
	if len(s.bodies) == 0 {
		return
	}
	end := s.origin.Add(s.along)
	if s.ray.Hit {
		end = s.ray.Point
		s.drawHit(s.ray.Point, s.ray.Normal)
	}
	s.DrawLine(s.origin, end, b3.ColorYellow)
	if draw := s.Context.Draw.DrawAABB; draw != nil {
		draw(s.overlaps, b3.ColorMagenta)
	}
	color := b3.ColorCyan
	if s.fraction == 1 {
		color = b3.ColorGray
	}
	s.drawShape(&s.cast, poseAt(s.origin.Add(s.along.Mul(s.fraction))), color)
}
