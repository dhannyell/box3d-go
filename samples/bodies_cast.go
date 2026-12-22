package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

type bodyCast struct {
	Base
	body     b3.BodyId
	cylinder *b3.HullData

	// pose is the pose that the queries use for the body.
	pose b3.WorldTransform

	dragged      bool
	dragFraction float32
	dragOffset   b3.Vec3
}

// newBodyCast asks one body where a ray or a shape hits it. The queries take a
// pose, so they work for a place where the body is not.
func newBodyCast(ctx *Context) Sample {
	s := &bodyCast{
		Base:     NewBase(ctx, View{Yaw: 120, Pitch: 30, Radius: 20, Pivot: b3.Vec3{Y: 1.5}}),
		cylinder: mustCylinder(2, 0.5, 0, 16),
		pose: b3.WorldTransform{
			P: b3.Vec3{X: -10, Y: 2},
			Q: b3.MakeQuatFromAxisAngle(b3.Vec3{X: 1, Y: -2, Z: 3}.Normalize(), 0.75*math.Pi),
		},
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position = b3.KinematicBody, b3.Vec3{X: 5, Y: 5}
	bodyDef.AngularVelocity = b3.Vec3{X: 0.1, Y: -0.1, Z: 0.1}
	s.body = b3.CreateBody(s.World, &bodyDef)
	b3.CreateHullShape(s.body, &shapeDef, s.cylinder)
	return s
}

// Grab takes the blue cylinder, which is only a pose and not a body.
func (s *bodyCast) Grab(x, y float32) bool {
	origin, translation := s.Context.Camera.PickRay(x, y)
	hit := s.body.CastRay(origin, translation, b3.DefaultQueryFilter(), 1, s.pose)
	if !hit.Hit {
		return s.Base.Grab(x, y)
	}
	s.dragged, s.dragFraction, s.dragOffset = true, hit.Fraction, s.pose.P.Sub(hit.Point)
	return true
}

func (s *bodyCast) Drag(x, y float32) {
	if !s.dragged {
		s.Base.Drag(x, y)
		return
	}
	origin, translation := s.Context.Camera.PickRay(x, y)
	s.pose.P = origin.Add(translation.Mul(s.dragFraction)).Add(s.dragOffset)
}

func (s *bodyCast) Release() {
	s.dragged = false
	s.Base.Release()
}

func (s *bodyCast) Render() {
	s.Base.Render()
	s.Print("drag the blue cylinder to move it")
	edges, points := s.cylinder.Edges(), s.cylinder.Points()
	for i := 0; i < len(edges); i += 2 {
		start, end := points[edges[i].Origin], points[edges[i+1].Origin]
		s.DrawLine(b3.TransformPoint(s.pose, start), b3.TransformPoint(s.pose, end), b3.ColorBlue)
	}
	s.castRay()
	s.castSphere()
	s.overlapCapsule()
	s.collideMover()
}

func (s *bodyCast) castRay() {
	origin, translation := b3.Vec3{X: -9.75, Y: 3, Z: -4}, b3.Vec3{Z: 8}
	hit := s.body.CastRay(origin, translation, b3.DefaultQueryFilter(), 1, s.pose)
	s.drawCast(origin, translation, hit, b3.ColorCyan)
}

func (s *bodyCast) castSphere() {
	const radius, canEncroach = 0.2, true
	origin, translation := b3.Vec3{X: -14.5, Y: 2.5, Z: 0.5}, b3.Vec3{X: 8}
	proxy := b3.ShapeProxy{Points: []b3.Vec3{{}}, Radius: radius}
	hit := s.body.CastShape(origin, &proxy, translation, b3.DefaultQueryFilter(), 1, canEncroach, s.pose)
	s.drawCast(origin, translation, hit, b3.ColorWhite)
	if s.Context.Draw.DrawSphere == nil {
		return
	}
	end, color := origin.Add(translation), b3.ColorWhite
	if hit.Hit {
		end, color = origin.Add(translation.Mul(hit.Fraction)), b3.ColorGreen
	}
	s.Context.Draw.DrawSphere(end, radius, color, 1)
}

// drawCast draws the path from green to red, and the hit in yellow.
func (s *bodyCast) drawCast(origin, translation b3.Vec3, hit b3.BodyCastResult, path b3.HexColor) {
	s.DrawLine(origin, origin.Add(translation), path)
	s.DrawPoint(origin, b3.ColorGreen)
	s.DrawPoint(origin.Add(translation), b3.ColorRed)
	if hit.Hit {
		s.drawNormal(hit.Point, hit.Normal, b3.ColorYellow)
	}
}

func (s *bodyCast) drawNormal(point, normal b3.Vec3, color b3.HexColor) {
	const length = 0.2
	s.DrawLine(point, point.Add(normal.Mul(length)), color)
	s.DrawPoint(point, color)
}

// overlapCapsule draws the capsule in green while it touches the cylinder.
func (s *bodyCast) overlapCapsule() {
	origin := b3.Vec3{X: -10, Y: 1, Z: 0.5}
	capsule := b3.Capsule{Center1: b3.Vec3{X: -0.5, Y: 1}, Center2: b3.Vec3{X: 0.5}, Radius: 0.5}
	proxy := b3.ShapeProxy{Points: []b3.Vec3{capsule.Center1, capsule.Center2}, Radius: capsule.Radius}
	color := b3.ColorGray
	if s.body.OverlapShape(origin, &proxy, b3.DefaultQueryFilter(), s.pose) {
		color = b3.ColorGreen
	}
	s.drawCapsule(origin, capsule, color)
}

// collideMover draws the planes that push a character away from the cylinder.
func (s *bodyCast) collideMover() {
	origin := b3.Vec3{X: -10, Y: 2, Z: -0.75}
	capsule := b3.Capsule{Center1: b3.Vec3{X: -0.25}, Center2: b3.Vec3{X: 0.25, Y: 1}, Radius: 0.3}
	s.drawCapsule(origin, capsule, b3.ColorPurple)
	s.body.CollideMover(origin, &capsule, b3.DefaultQueryFilter(), s.pose, func(_ b3.ShapeId, plane b3.PlaneResult) bool {
		s.drawNormal(origin.Add(plane.Point), plane.Plane.Normal, b3.ColorOrange)
		return true
	})
}

func (s *bodyCast) drawCapsule(origin b3.Vec3, capsule b3.Capsule, color b3.HexColor) {
	if s.Context.Draw.DrawCapsule != nil {
		const alpha = 0.5
		s.Context.Draw.DrawCapsule(origin.Add(capsule.Center1), origin.Add(capsule.Center2), capsule.Radius, color, alpha)
	}
}
