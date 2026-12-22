package samples

import (
	"math"
	"math/rand/v2"
	"slices"

	b3 "github.com/dhannyell/box3d-go"
)

// castMode is one of the four usual ways to write a cast callback.
type castMode int

const (
	castAny castMode = iota
	castClosest
	castMultiple
	castSorted
)

var castModeNames = [...]string{
	"any: is something in the way?",
	"closest: the first shape along the cast",
	"multiple: some shapes, in any order",
	"sorted: the nearest shapes, in order",
}

type castKind int

const (
	rayCastKind castKind = iota
	sphereCastKind
	capsuleCastKind
	boxCastKind
)

var castKindNames = [...]string{"ray", "sphere", "capsule", "box"}

// ignoredByCast is the user data of the shapes that the casts pass through.
type ignoredByCast struct{}

// These are the user material ids of the shapes. A hit gives the id back.
const (
	sphereMaterial      = 11
	capsuleMaterial     = 22
	boxMaterial         = 33
	ringMaterial        = 44
	heightFieldMaterial = 55
)

const (
	mostCastBodies = 64
	ignoredEvery   = 8
	bodiesPerClick = 10
	mostHits       = 3
)

type castWorld struct {
	Base
	random *rand.Rand
	bodies [mostCastBodies]b3.BodyId
	next   int

	mode           int
	kind           int
	radius         float32
	initialOverlap bool

	origin      b3.Pos
	translation b3.Vec3
	isAiming    bool
}

// newCastWorld casts a ray or a shape through many shapes. The four modes show
// what the result of the callback does.
func newCastWorld(ctx *Context) Sample {
	s := &castWorld{
		Base:   NewBase(ctx, View{Yaw: 45, Pitch: 30, Radius: 45}),
		random: rand.New(rand.NewPCG(1, 2)),
		mode:   int(castClosest), radius: 0.5,
		origin: b3.Vec3{X: -20, Y: 10},
	}
	s.addSpheres()
	s.addCapsules()
	s.addBoxes()
	// Aim at the first body, and twice as far.
	s.translation = s.bodies[0].GetPosition().Sub(s.origin).Mul(2)
	return s
}

// nextBody makes a body at a random place, in place of the oldest one.
func (s *castWorld) nextBody(kind b3.BodyType, material uint64) (b3.BodyId, b3.ShapeDef) {
	const extent = 20
	if old := s.bodies[s.next]; old.IsValid() {
		b3.DestroyBody(old)
	}
	low, high := b3.Vec3{X: -1, Y: -1, Z: -1}, b3.Vec3{X: 1, Y: 1, Z: 1}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.GravityScale = kind, 0
	bodyDef.Position = randomVec3(s.random, low, high).Mul(extent)
	bodyDef.Rotation = b3.MakeQuatFromAxisAngle(randomVec3(s.random, low, high).Normalize(), between(s.random, -math.Pi, math.Pi))
	shapeDef.BaseMaterial.UserMaterialId = material
	if s.isIgnored(s.next) {
		shapeDef.UserData = ignoredByCast{}
	}
	body := b3.CreateBody(s.World, &bodyDef)
	s.bodies[s.next] = body
	s.next = (s.next + 1) % mostCastBodies
	return body, shapeDef
}

func (s *castWorld) isIgnored(index int) bool { return index%ignoredEvery == ignoredEvery-1 }

// mixedKind gives static, kinematic and dynamic bodies in turn.
func (s *castWorld) mixedKind() b3.BodyType {
	kinds := [...]b3.BodyType{b3.StaticBody, b3.KinematicBody, b3.DynamicBody}
	return kinds[s.next%len(kinds)]
}

func (s *castWorld) addSpheres() {
	for range bodiesPerClick {
		body, def := s.nextBody(s.mixedKind(), sphereMaterial)
		b3.CreateSphereShape(body, &def, &b3.Sphere{Radius: 0.9})
	}
}

func (s *castWorld) addCapsules() {
	for range bodiesPerClick {
		body, def := s.nextBody(s.mixedKind(), capsuleMaterial)
		b3.CreateCapsuleShape(body, &def, &b3.Capsule{Center1: b3.Vec3{X: -0.5}, Center2: b3.Vec3{X: 0.5}, Radius: 0.8})
	}
}

func (s *castWorld) addBoxes() {
	for range bodiesPerClick {
		body, def := s.nextBody(s.mixedKind(), boxMaterial)
		b3.CreateHullShape(body, &def, b3.MakeCubeHull(0.6))
	}
}

func (s *castWorld) addRing() {
	body, def := s.nextBody(b3.StaticBody, ringMaterial)
	b3.CreateMeshShape(body, &def, makeRing(), b3.Vec3{X: 4, Y: 3, Z: -2})
}

func (s *castWorld) addHeightField() {
	body, def := s.nextBody(b3.StaticBody, heightFieldMaterial)
	b3.CreateHeightFieldShape(body, &def, makeWaveField(0.5, 0.03, 0.09))
}

func (s *castWorld) destroyOne() {
	for _, body := range s.bodies {
		if body.IsValid() {
			b3.DestroyBody(body)
			return
		}
	}
}

func (s *castWorld) Panel(c Controls) {
	c.IntSlider("Cast: "+castKindNames[s.kind], &s.kind, 0, len(castKindNames)-1)
	if castKind(s.kind) != rayCastKind {
		c.Slider("Radius", &s.radius, 0.1, 2)
	}
	c.IntSlider("Mode", &s.mode, 0, len(castModeNames)-1)
	c.Checkbox("Initial overlap", &s.initialOverlap)
	if c.Button("Add spheres") {
		s.addSpheres()
	}
	if c.Button("Add capsules") {
		s.addCapsules()
	}
	if c.Button("Add boxes") {
		s.addBoxes()
	}
	if c.Button("Add a ring") {
		s.addRing()
	}
	if c.Button("Add a height field") {
		s.addHeightField()
	}
	if c.Button("Destroy a body") {
		s.destroyOne()
	}
}

// Grab aims the cast through the cursor when the user clicks on a shape. A
// click next to the shapes turns the camera, as in the other samples.
func (s *castWorld) Grab(x, y float32) bool {
	origin, translation := s.Context.Camera.PickRay(x, y)
	s.isAiming = s.World.CastRayClosest(origin, translation, b3.DefaultQueryFilter()).Hit
	if s.isAiming {
		s.Drag(x, y)
	}
	return s.isAiming
}

func (s *castWorld) Drag(x, y float32) {
	const length = 100
	if s.isAiming {
		origin, translation := s.Context.Camera.PickRay(x, y)
		s.origin, s.translation = origin, translation.Normalize().Mul(length)
	}
}

func (s *castWorld) Release() { s.isAiming = false }

// castShape returns the shape to cast. It has no points for a ray.
func (s *castWorld) castShape() queryShape {
	switch castKind(s.kind) {
	case sphereCastKind:
		return pointShape(s.radius)
	case capsuleCastKind:
		return segmentShape(b3.Vec3{}, b3.Vec3{Y: 1}, s.radius)
	case boxCastKind:
		return hullShape(b3.MakeBoxHull(s.radius, s.radius/2, s.radius/4))
	default:
		return queryShape{}
	}
}

// collect returns the hits of one cast. The result of the callback decides how
// the cast goes on.
func (s *castWorld) collect(shape *queryShape) []b3.CastHit {
	var hits []b3.CastHit
	callback := func(hit b3.CastHit) float32 {
		if _, isIgnored := hit.ShapeId.GetUserData().(ignoredByCast); isIgnored {
			return ignoreHit
		}
		if hit.Fraction == 0 && !s.initialOverlap {
			return ignoreHit
		}
		switch castMode(s.mode) {
		case castAny:
			hits = append(hits, hit)
			return stopCast
		case castClosest:
			hits = []b3.CastHit{hit}
			return hit.Fraction
		case castMultiple:
			// The first hits can be the far ones, so this can miss the closest.
			hits = append(hits, hit)
			if len(hits) == mostHits {
				return stopCast
			}
			return keepCasting
		default:
			hits = append(hits, hit)
			slices.SortFunc(hits, func(a, b b3.CastHit) int {
				if a.Fraction < b.Fraction {
					return -1
				}
				return 1
			})
			if len(hits) < mostHits {
				return keepCasting
			}
			// Three hits are enough. From now on, only closer shapes count.
			hits = hits[:mostHits]
			return hits[mostHits-1].Fraction
		}
	}
	if castKind(s.kind) == rayCastKind {
		s.World.CastRay(s.origin, s.translation, b3.DefaultQueryFilter(), callback)
	} else {
		s.World.CastShape(s.origin, &shape.ShapeProxy, s.translation, b3.DefaultQueryFilter(), callback)
	}
	return hits
}

func (s *castWorld) Render() {
	s.Base.Render()
	shape := s.castShape()
	hits := s.collect(&shape)
	end := s.origin.Add(s.translation)
	s.DrawPoint(s.origin, b3.ColorGreen)
	s.DrawLine(s.origin, end, b3.ColorAqua)
	s.Print("drag from a shape to aim the cast through the cursor")
	s.Print("the cast passes through the shapes in yellow boxes")
	s.Print("%s", castModeNames[s.mode])
	colors := [mostHits]b3.HexColor{b3.ColorRed, b3.ColorGreen, b3.ColorBlue}
	for i, hit := range hits {
		s.drawShape(&shape, poseAt(s.origin.Add(s.translation.Mul(hit.Fraction))), colors[i])
		s.DrawPoint(hit.Point, colors[i])
		s.DrawLine(hit.Point, hit.Point.Add(hit.Normal), b3.ColorOrange)
		s.Print("hit %d: fraction %.2f, material %d, triangle %d", i+1, hit.Fraction, hit.UserMaterialId, hit.TriangleIndex)
	}
	if len(hits) == 0 {
		s.drawShape(&shape, poseAt(end), b3.ColorGray)
	}
	if draw := s.Context.Draw.DrawAABB; draw != nil {
		for i, body := range s.bodies {
			if s.isIgnored(i) && body.IsValid() {
				draw(body.ComputeAABB(), b3.ColorYellow)
			}
		}
	}
}

type overlapWorld struct {
	Base
	z float32
}

// newOverlapWorld asks what a shape touches at one place. The query shapes are
// red while they touch something.
func newOverlapWorld(ctx *Context) Sample {
	const spacing, fieldX, fieldCell = 3, 5, 0.2
	s := &overlapWorld{
		Base: NewBase(ctx, View{Yaw: 120, Pitch: 30, Radius: 20, Pivot: b3.Vec3{Y: 4}}),
		z:    -1,
	}
	s.World.SetGravity(b3.Vec3{})
	shapeDef := b3.DefaultShapeDef()
	// Each row has one type of body: static, kinematic and dynamic.
	for row, kind := range [targetRows]b3.BodyType{b3.StaticBody, b3.KinematicBody, b3.DynamicBody} {
		bodyDef := b3.DefaultBodyDef()
		bodyDef.Type, bodyDef.Position.Y = kind, firstTargetRowY+targetRowSpacing*float32(row)
		s.addTargets(bodyDef, spacing, b3.Vec3{X: -0.5, Y: 1.5, Z: -1})
		// A height field works only on a static body.
		bodyDef.Type = b3.StaticBody
		bodyDef.Position = b3.Vec3{X: fieldX, Y: bodyDef.Position.Y - 1}
		bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisX(), -math.Pi/2)
		b3.CreateHeightFieldShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, makeWaveField(fieldCell, 0.03, 0.09))
	}
	return s
}

func (s *overlapWorld) Panel(c Controls) { c.Slider("Position Z", &s.z, -5, 5) }

func (s *overlapWorld) isTouching(shape *queryShape, origin b3.Pos) (isTouching bool) {
	s.World.OverlapShape(origin, &shape.ShapeProxy, b3.DefaultQueryFilter(), func(b3.ShapeId) bool {
		isTouching = true
		return false // One shape is enough, so stop here.
	})
	return isTouching
}

func (s *overlapWorld) Render() {
	const columns, spacing = 5, 3
	s.Base.Render()
	for row, shape := range queryRows() {
		for column := range columns {
			origin := b3.Vec3{
				X: firstTargetX + spacing*float32(column),
				Y: firstTargetRowY + targetRowSpacing*float32(row),
				Z: s.z,
			}
			color := b3.ColorGreen
			if s.isTouching(&shape, origin) {
				color = b3.ColorRed
			}
			s.drawShape(&shape, poseAt(origin), color)
		}
	}
	s.Print("move the slider: a query shape is red while it touches another shape")
	s.Print("the solid red ring is a dynamic body without mass, because a mesh has no volume")
}
