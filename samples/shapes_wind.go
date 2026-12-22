package samples

import (
	"math/rand/v2"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Shapes", "Wind", newWind)
	register("Shapes", "Wind Drop", newWindDrop)
	register("Shapes", "Wind Flap", newWindFlap)
}

// airForce is how strongly the air acts on a shape. The drag pushes along the
// wind, and the lift pushes across it.
type airForce struct{ drag, lift float32 }

func (a *airForce) Panel(c Controls) {
	c.Slider("Drag", &a.drag, 0, 1)
	c.Slider("Lift", &a.lift, 0, 4)
}

type wind struct {
	Base
	airForce
	random *rand.Rand
	anchor b3.BodyId
	links  []b3.ShapeId
	kind   shapeKind
	count  int

	// speed is the wind along the x axis. The gust turns it a little.
	speed float32
	gust  b3.Vec3
}

// newWind hangs a chain in the wind.
func newWind(ctx *Context) Sample {
	s := &wind{
		Base:     NewBase(ctx, View{Radius: 5, Pivot: b3.Vec3{Y: 1}}),
		airForce: airForce{drag: 1, lift: 0.75},
		random:   rand.New(rand.NewPCG(1, 2)),
		kind:     kindBox, count: 10, speed: 6,
	}
	s.AddGround(20)
	bodyDef := b3.DefaultBodyDef()
	s.anchor = b3.CreateBody(s.World, &bodyDef)
	s.hangChain()
	return s
}

func (s *wind) hangChain() {
	for _, link := range s.links {
		b3.DestroyBody(link.GetBody())
	}
	s.links = s.links[:0]

	const radius, height = 0.1, 2
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.GravityScale, bodyDef.EnableSleep = b3.DynamicBody, 0.5, false
	shapeDef.Density = 20

	joint := b3.DefaultSphericalJointDef()
	joint.DrawScale = 0.1
	joint.BodyIdA, joint.LocalFrameA.P = s.anchor, b3.Vec3{Y: height}
	joint.LocalFrameB.P.X = -radius
	for i := range s.count {
		bodyDef.Position = b3.Vec3{X: radius * float32(2*i+1), Y: height}
		body := b3.CreateBody(s.World, &bodyDef)
		var link b3.ShapeId
		switch s.kind {
		case kindSphere:
			link = b3.CreateSphereShape(body, &shapeDef, &b3.Sphere{Radius: radius})
		case kindCapsule:
			link = b3.CreateCapsuleShape(body, &shapeDef, &b3.Capsule{Center1: b3.Vec3{X: -radius}, Center2: b3.Vec3{X: radius}, Radius: 0.5 * radius})
		case kindBox:
			link = b3.CreateHullShape(body, &shapeDef, b3.MakeBoxHull(1.25*radius, 0.75*radius, 0.125*radius))
		}
		s.links = append(s.links, link)

		joint.BodyIdB = body
		b3.CreateSphericalJoint(s.World, &joint)
		joint.BodyIdA, joint.LocalFrameA.P = body, b3.Vec3{X: radius}
	}
}

func (s *wind) Panel(c Controls) {
	changed := kindSlider(c, &s.kind)
	changed = c.IntSlider("Count", &s.count, 1, 60) || changed
	if changed {
		s.hangChain()
	}
	c.Slider("Wind", &s.speed, -50, 50)
	s.airForce.Panel(c)
}

// velocity returns the wind with the gust.
func (s *wind) velocity() b3.Vec3 {
	return b3.Vec3{X: s.speed}.Add(s.gust.Mul(b3.AbsFloat(s.speed)))
}

func (s *wind) Step() {
	s.Base.Step()
	for _, link := range s.links {
		link.ApplyWind(s.velocity(), s.drag, s.lift, true)
	}
	// Move a small part of the way to a random gust, so the wind changes slowly.
	const strength, part = 0.3, 0.05
	next := b3.Vec3{
		X: between(s.random, -strength, strength),
		Y: between(s.random, -strength, strength),
		Z: between(s.random, -strength, strength),
	}
	s.gust = b3.Lerp(s.gust, next, part)
}

func (s *wind) Render() {
	s.Print("shape: %s", s.kind)
	s.Base.Render()
	s.DrawArrow(b3.Vec3{Y: 0.5}, s.velocity().Mul(0.2), b3.ColorFuchsia)
}

type windDrop struct {
	Base
	airForce
	plate b3.ShapeId
}

// newWindDrop drops a thin plate in still air. It glides as a sheet of paper.
func newWindDrop(ctx *Context) Sample {
	s := &windDrop{
		Base:     NewBase(ctx, View{Yaw: -45, Pitch: 15, Radius: 20, Pivot: b3.Vec3{Y: 5}}),
		airForce: airForce{drag: 1, lift: 4},
	}
	s.AddGround(15)
	s.drop()
	return s
}

func (s *windDrop) drop() {
	if s.plate.IsValid() {
		b3.DestroyBody(s.plate.GetBody())
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.GravityScale, bodyDef.Position.Y = b3.DynamicBody, 0.5, 10
	bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisX(), 0.25)
	shapeDef.Density = 2
	s.plate = b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, b3.MakeBoxHull(0.4, 0.01, 0.4))
}

func (s *windDrop) Panel(c Controls) {
	s.airForce.Panel(c)
	if c.Button("Drop again") {
		s.drop()
	}
}

func (s *windDrop) Step() {
	s.Base.Step()
	s.plate.ApplyWind(b3.Vec3{}, s.drag, s.lift, true)
}

type windFlap struct {
	Base
	airForce
	wings [2]flappingWing
	time  float32
}

type flappingWing struct {
	shape b3.ShapeId
	joint b3.RevoluteJointId

	// side is -1 for the left wing and 1 for the right one.
	side float32
}

// newWindFlap flies a bird with two wings. They slow its fall and carry it
// forward.
func newWindFlap(ctx *Context) Sample {
	s := &windFlap{
		Base:     NewBase(ctx, View{Yaw: -35, Pitch: 15, Radius: 65, Pivot: b3.Vec3{Y: 5, Z: 10}}),
		airForce: airForce{drag: 1, lift: 2},
		wings:    [2]flappingWing{{side: -1}, {side: 1}},
	}
	s.AddGround(50)

	const size, height = 0.4, 20
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position.Y = b3.DynamicBody, height
	torso := b3.CreateBody(s.World, &bodyDef)
	shapeDef.Density = 10
	b3.CreateCapsuleShape(torso, &shapeDef, &b3.Capsule{Center1: b3.Vec3{Z: -size}, Center2: b3.Vec3{Z: size}, Radius: 0.25 * size})

	joint := b3.DefaultRevoluteJointDef()
	joint.DrawScale, joint.BodyIdA = 0.1, torso
	joint.EnableSpring, joint.Hertz, joint.DampingRatio = true, 6, 0.5
	joint.EnableLimit, joint.LowerAngle, joint.UpperAngle = true, -30*degToRad, 30*degToRad

	// The tilt of the wings pushes the bird forward.
	tilt := b3.Transform{Q: b3.MakeQuatFromAxisAngle(b3.Vec3AxisX(), 0.1)}
	hull := b3.MakeTransformedBoxHull(2*size, 0.01, size, tilt)
	shapeDef.Density = 5
	filter := b3.DefaultFilterJointDef()
	for i := range s.wings {
		wing := &s.wings[i]
		bodyDef.Position.X = 2 * size * wing.side
		body := b3.CreateBody(s.World, &bodyDef)
		wing.shape = b3.CreateHullShape(body, &shapeDef, hull)
		joint.BodyIdB, joint.LocalFrameB.P.X = body, -2*size*wing.side
		wing.joint = b3.CreateRevoluteJoint(s.World, &joint)
		filter.BodyIdA, filter.BodyIdB = filter.BodyIdB, body
	}
	// The wings do not collide with each other.
	b3.CreateFilterJoint(s.World, &filter)
	return s
}

func (s *windFlap) Panel(c Controls) { s.airForce.Panel(c) }

func (s *windFlap) Step() {
	s.Base.Step()
	const flapSpeed = 10
	angle := b3.ComputeCosSin(b3.UnwindAngle(flapSpeed * s.time)).Sine
	for _, wing := range s.wings {
		wing.shape.ApplyWind(b3.Vec3{}, s.drag, s.lift, false)
		wing.joint.SetTargetAngle(-wing.side * angle)
	}
	s.time += 1 / s.Context.Settings.Hertz
}
