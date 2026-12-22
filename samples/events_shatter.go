package samples

import (
	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Events", "Shatter", newShatter)
}

const poleRadius = 0.35

type shatter struct {
	Base
	panel  b3.BodyId
	pieces []b3.BodyId

	speed, spin float32
	// keep is the part of the old velocity that the pieces get. At zero they
	// get the velocity after the hit.
	keep float32

	hit                 b3.ContactHitEvent
	before, after       b3.Vec3
	spinBefore, spinNow b3.Vec3
}

// newShatter throws a panel at a pole. The hit event has the velocity before
// the hit, so the pieces can fly on past the pole.
func newShatter(ctx *Context) Sample {
	s := &shatter{
		Base:  NewBase(ctx, View{Yaw: 25, Pitch: 22, Radius: 28, Pivot: b3.Vec3{X: 2, Y: 3}}),
		speed: 30, spin: 2, keep: 0.5,
	}
	s.AddGround(40)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	shapeDef.BaseMaterial.CustomColor = b3.MakeDebugColor(b3.ColorSlateGray, b3.DebugMaterialMetallic)
	b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, mustCylinder(8, poleRadius, 0, 16))

	s.World.SetHitEventThreshold(5)
	s.launch()
	return s
}

func (s *shatter) launch() {
	for _, body := range append(s.pieces, s.panel) {
		if body.IsValid() {
			b3.DestroyBody(body)
		}
	}
	s.pieces = nil

	const (
		rows, columns = 3, 7
		startX        = -25
	)
	half := b3.Vec3{X: 0.25, Y: 0.3, Z: 0.35} // of one piece
	travelTime := (-startX - poleRadius - half.X) / s.speed

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Name = b3.DynamicBody, "panel"
	bodyDef.Position = b3.Vec3{X: startX, Y: 6}
	// The panel gets to the pole level and at the same height.
	bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisX(), -s.spin*travelTime)
	bodyDef.LinearVelocity = b3.Vec3{X: s.speed, Y: -0.5 * s.World.GetGravity().Y * travelTime}
	bodyDef.AngularVelocity.X = s.spin
	s.panel = b3.CreateBody(s.World, &bodyDef)

	shapeDef.EnableHitEvents, shapeDef.UpdateBodyMass = true, false
	shapeDef.BaseMaterial.Friction = 0.5
	for row := range rows {
		for column := range columns {
			shapeDef.BaseMaterial.CustomColor = b3.ColorTan
			if (row+column)%2 == 0 {
				shapeDef.BaseMaterial.CustomColor = b3.ColorPeru
			}
			offset := b3.Vec3{Y: float32(2*row-rows+1) * half.Y, Z: float32(2*column-columns+1) * half.Z}
			b3.CreateHullShape(s.panel, &shapeDef, b3.MakeOffsetBoxHull(half.X, half.Y, half.Z, offset))
		}
	}
	s.panel.ApplyMassFromShapes()
}

func (s *shatter) Panel(c Controls) {
	c.Slider("Speed", &s.speed, 10, 60)
	c.Slider("Spin", &s.spin, -8, 8)
	c.Slider("Keep velocity", &s.keep, 0, 1)
	if c.Button("Launch") {
		s.launch()
	}
}

func (s *shatter) Step() {
	s.Base.Step()
	if len(s.pieces) > 0 {
		return
	}
	for _, hit := range s.World.GetContactEvents().HitEvents {
		switch s.panel {
		case hit.ShapeIdA.GetBody():
			s.before, s.spinBefore = hit.LinearVelocityA, hit.AngularVelocityA
		case hit.ShapeIdB.GetBody():
			s.before, s.spinBefore = hit.LinearVelocityB, hit.AngularVelocityB
		default:
			continue
		}
		s.hit = hit
		s.after, s.spinNow = s.panel.GetLinearVelocity(), s.panel.GetAngularVelocity()
		s.breakPanel(b3.Lerp(s.after, s.before, s.keep), b3.Lerp(s.spinNow, s.spinBefore, s.keep))
		return
	}
}

// breakPanel makes a body for each shape of the panel. Each piece moves as its
// place in the panel moved.
func (s *shatter) breakPanel(velocity, spin b3.Vec3) {
	pose, center := s.panel.GetTransform(), s.panel.GetWorldCenter()
	for _, shape := range s.panel.GetShapes() {
		hull := shape.GetHull()
		bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
		bodyDef.Type = b3.DynamicBody
		bodyDef.Position, bodyDef.Rotation = b3.TransformPoint(pose, hull.Center()), pose.Q
		bodyDef.LinearVelocity = velocity.Add(b3.Cross(spin, bodyDef.Position.Sub(center)))
		bodyDef.AngularVelocity = spin
		piece := b3.CreateBody(s.World, &bodyDef)

		shapeDef.Density, shapeDef.BaseMaterial = shape.GetDensity(), shape.GetSurfaceMaterial()
		toOrigin := b3.Transform{P: b3.Neg(hull.Center()), Q: b3.QuatIdentity()}
		if _, err := b3.CreateTransformedHullShape(piece, &shapeDef, hull, toOrigin, b3.Vec3{X: 1, Y: 1, Z: 1}); err != nil {
			panic(err)
		}
		s.pieces = append(s.pieces, piece)
	}
	b3.DestroyBody(s.panel)
	s.panel = b3.BodyId{}
}

func (s *shatter) Render() {
	s.Base.Render()
	if len(s.pieces) == 0 {
		return
	}
	const lineSeconds = 0.1 // the line is as long as the way in this time
	s.DrawPoint(s.hit.Point, b3.ColorYellow)
	s.DrawLine(s.hit.Point, s.hit.Point.Add(s.before.Mul(lineSeconds)), b3.ColorYellow)
	s.Print("approach speed: %.1f m/s", s.hit.ApproachSpeed)
	s.Print("before the hit: velocity %.1f %.1f %.1f, spin %.1f %.1f %.1f",
		s.before.X, s.before.Y, s.before.Z, s.spinBefore.X, s.spinBefore.Y, s.spinBefore.Z)
	s.Print("after the hit: velocity %.1f %.1f %.1f, spin %.1f %.1f %.1f",
		s.after.X, s.after.Y, s.after.Z, s.spinNow.X, s.spinNow.Y, s.spinNow.Z)
}
