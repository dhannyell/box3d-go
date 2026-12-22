package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Character", "Capsule Plane", newCapsulePlane)
	register("Character", "Mover Overlap", newMoverOverlap)
}

// queryCapsule is a capsule that the user drags with the mouse. It is not in
// the world: the sample only asks the world what the capsule touches.
type queryCapsule struct {
	b3.Capsule
	position b3.Pos

	isDragged    bool
	dragFraction float32
	dragOffset   b3.Vec3
}

func (q *queryCapsule) grab(camera *Camera, x, y float32) bool {
	origin, translation := camera.PickRay(x, y)
	hit := b3.RayCastCapsule(&q.Capsule, &b3.RayCastInput{
		Origin: origin.Sub(q.position), Translation: translation, MaxFraction: 1,
	})
	if hit.Hit {
		q.isDragged, q.dragFraction, q.dragOffset = true, hit.Fraction, hit.Point.Mul(-1)
	}
	return hit.Hit
}

func (q *queryCapsule) drag(camera *Camera, x, y float32) {
	origin, translation := camera.PickRay(x, y)
	q.position = origin.Add(translation.Mul(q.dragFraction)).Add(q.dragOffset)
}

func (q *queryCapsule) draw(ctx *Context, position b3.Pos, color b3.HexColor) {
	if draw := ctx.Draw.DrawCapsule; draw != nil {
		draw(position.Add(q.Center1), position.Add(q.Center2), q.Radius, color, 1)
	}
}

// collide returns the planes that push the capsule out of the shapes.
func (q *queryCapsule) collide(world b3.WorldId) []b3.PlaneResult {
	var results []b3.PlaneResult
	world.CollideMover(q.position, &q.Capsule, b3.DefaultQueryFilter(), func(_ b3.ShapeId, result b3.PlaneResult) bool {
		results = append(results, result)
		return true
	})
	return results
}

// pushOut returns the shortest way out of the planes.
func pushOut(results []b3.PlaneResult) b3.Vec3 {
	planes := make([]b3.CollisionPlane, len(results))
	for i, result := range results {
		planes[i] = b3.CollisionPlane{Plane: result.Plane, PushLimit: math.MaxFloat32, ClipVelocity: true}
	}
	return b3.SolvePlanes(b3.Vec3{}, planes).Delta
}

// capsuleQuery is the part that the two samples share.
type capsuleQuery struct {
	Base
	capsule queryCapsule
}

func (s *capsuleQuery) Grab(x, y float32) bool {
	return s.capsule.grab(&s.Context.Camera, x, y) || s.Base.Grab(x, y)
}

func (s *capsuleQuery) Drag(x, y float32) {
	if s.capsule.isDragged {
		s.capsule.drag(&s.Context.Camera, x, y)
		return
	}
	s.Base.Drag(x, y)
}

func (s *capsuleQuery) Release() {
	s.capsule.isDragged = false
	s.Base.Release()
}

type capsulePlane struct{ capsuleQuery }

// newCapsulePlane shows the planes between a capsule and a box. A button moves
// the capsule out of the box.
func newCapsulePlane(ctx *Context) Sample {
	s := &capsulePlane{capsuleQuery{
		Base: NewBase(ctx, View{Yaw: 120, Pitch: 30, Radius: 8, Pivot: b3.Vec3{Y: 1}}),
		capsule: queryCapsule{
			Capsule:  b3.Capsule{Center1: b3.Vec3{Y: -0.5}, Center2: b3.Vec3{Y: 0.5}, Radius: 0.25},
			position: b3.Vec3{Y: 1, Z: 0.4},
		},
	}}
	s.addStaticHull(b3.Transform{P: b3.Vec3{Y: 1, Z: 1}, Q: b3.QuatIdentity()}, b3.MakeCubeHull(0.5))
	return s
}

func (s *capsulePlane) Panel(c Controls) {
	if c.Button("Solve") {
		s.capsule.position = s.capsule.position.Add(pushOut(s.capsule.collide(s.World)))
	}
}

func (s *capsulePlane) Render() {
	s.Base.Render()
	results := s.capsule.collide(s.World)
	s.Print("drag the capsule into the box, then solve the planes")
	s.Print("planes: %d", len(results))
	s.Print("a box gives no plane when the center line of the capsule is inside it")
	s.capsule.draw(s.Context, s.capsule.position, b3.ColorGreen)
	const normalLength = 0.3
	for _, result := range results {
		point := s.capsule.position.Add(result.Point)
		s.DrawPoint(point, b3.ColorYellow)
		s.DrawLine(point, point.Add(result.Plane.Normal.Mul(normalLength)), b3.ColorYellow)
	}
}

type moverOverlap struct{ capsuleQuery }

// newMoverOverlap pushes a capsule out of three kinds of shape. The capsule can
// be deep inside the sphere and the capsule, and each plane still needs a
// normal. The box gives no plane when the center line of the capsule is inside.
func newMoverOverlap(ctx *Context) Sample {
	s := &moverOverlap{capsuleQuery{
		Base: NewBase(ctx, View{Yaw: 120, Pitch: 25, Radius: 10, Pivot: b3.Vec3{Y: 1}}),
		capsule: queryCapsule{
			Capsule:  b3.Capsule{Center1: b3.Vec3{Y: -0.5}, Center2: b3.Vec3{Y: 0.5}, Radius: 0.35},
			position: b3.Vec3{Y: 1.7},
		},
	}}
	shapeDef := b3.DefaultShapeDef()
	bodyAt := func(x float32) b3.BodyId {
		bodyDef := b3.DefaultBodyDef()
		bodyDef.Position = b3.Vec3{X: x, Y: 1}
		return b3.CreateBody(s.World, &bodyDef)
	}
	b3.CreateSphereShape(bodyAt(-3), &shapeDef, &b3.Sphere{Radius: 0.6})
	b3.CreateCapsuleShape(bodyAt(0), &shapeDef, &b3.Capsule{Center1: b3.Vec3{Z: -0.7}, Center2: b3.Vec3{Z: 0.7}, Radius: 0.4})
	b3.CreateHullShape(bodyAt(3), &shapeDef, b3.MakeCubeHull(0.6))
	return s
}

func (s *moverOverlap) Render() {
	s.Base.Render()
	results := s.capsule.collide(s.World)
	s.capsule.draw(s.Context, s.capsule.position, b3.ColorYellow)
	const normalLength = 0.5
	withoutNormal := 0
	for _, result := range results {
		point, color := s.capsule.position.Add(result.Point), b3.ColorLimeGreen
		if !b3.IsNormalized(result.Plane.Normal) {
			withoutNormal++
			color = b3.ColorRed
		}
		s.DrawPoint(point, color)
		s.DrawArrow(point, result.Plane.Normal.Mul(normalLength), color)
	}
	s.capsule.draw(s.Context, s.capsule.position.Add(pushOut(results)), b3.ColorCyan)
	s.Print("drag the yellow capsule into the shapes. The cyan one is the way out")
	s.Print("a box gives no plane when the center line of the capsule is inside it")
	s.Print("planes: %d, without a normal: %d", len(results), withoutNormal)
}
