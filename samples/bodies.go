package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Bodies", "Body Type", newBodyTypes)
	register("Bodies", "Cast", newBodyCast)
	register("Bodies", "Disable", newDisableBody)
	register("Bodies", "Fixed Rotation", newFixedRotation)
	register("Bodies", "Kinematic", newKinematic)
	register("Bodies", "Offset Kinematic", newOffsetKinematic)
	register("Bodies", "Weeble", newWeeble)
}

type weeble struct {
	Base
	body b3.BodyId
}

// newWeeble puts the mass of a capsule at its foot, so it always stands up.
func newWeeble(ctx *Context) Sample {
	s := &weeble{Base: NewBase(ctx, View{Yaw: 45, Pitch: 25, Radius: 25})}
	s.AddGround(30)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position.Y = b3.DynamicBody, 3
	shapeDef.BaseMaterial.RollingResistance = 0.1
	s.body = b3.CreateBody(s.World, &bodyDef)
	b3.CreateCapsuleShape(s.body, &shapeDef, &b3.Capsule{Center1: b3.Vec3{Y: -1}, Center2: b3.Vec3{Y: 1}, Radius: 1})

	mass := s.body.GetMassData()
	mass.Center = b3.Vec3{Y: -1.5}
	// The parallel axis theorem gives the inertia around the new center.
	mass.Inertia = b3.AddMM(mass.Inertia, b3.Steiner(mass.Mass, mass.Center))
	s.body.SetMassData(mass)
	return s
}

func (s *weeble) Panel(c Controls) {
	if c.Button("Turn over") {
		s.body.SetTransform(b3.Vec3{Y: 5}, b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), 0.95*math.Pi))
		s.body.SetAwake(true)
	}
	if c.Button("Explode") {
		def := b3.DefaultExplosionDef()
		def.Position, def.Radius, def.Falloff = b3.Vec3{Y: -0.1}, 8, 0.1
		def.ImpulsePerArea = 20000
		s.World.Explode(&def)
	}
}

// platformSpeed is the speed of the platform while it is kinematic.
const platformSpeed = 3

type bodyTypes struct {
	Base
	attachment, secondAttachment b3.BodyId
	platform, crate              b3.BodyId
	debris, floater              b3.BodyId
	bodyType                     int
	enabled                      bool
}

// newBodyTypes changes the type of bodies while they have joints and contacts.
func newBodyTypes(ctx *Context) Sample {
	s := &bodyTypes{
		Base:     NewBase(ctx, View{Pitch: 30, Radius: 30, Pivot: b3.Vec3{Y: 1.5}}),
		bodyType: int(b3.DynamicBody),
		enabled:  true,
	}
	ground := s.AddGround(20)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	add := func(position b3.Vec3) b3.BodyId {
		bodyDef.Position = position
		return b3.CreateBody(s.World, &bodyDef)
	}

	shapeDef.Density = 1
	post := b3.MakeBoxHull(0.5, 2, 0.5)
	s.attachment = add(b3.Vec3{X: -2, Y: 3})
	b3.CreateHullShape(s.attachment, &shapeDef, post)
	s.secondAttachment = add(b3.Vec3{X: 3, Y: 3})
	b3.CreateHullShape(s.secondAttachment, &shapeDef, post)

	shapeDef.Density = 2
	const platformHeight = 5
	s.platform = add(b3.Vec3{X: -4, Y: platformHeight})
	b3.CreateHullShape(s.platform, &shapeDef, b3.MakeOffsetBoxHull(4, 0.5, 0.5, b3.Vec3{X: 4}))

	hinge := b3.DefaultRevoluteJointDef()
	hinge.EnableMotor, hinge.MaxMotorTorque = true, 50
	for _, post := range []b3.BodyId{s.attachment, s.secondAttachment} {
		pivot := b3.Vec3{X: post.GetPosition().X, Y: platformHeight}
		hinge.BodyIdA, hinge.BodyIdB = post, s.platform
		hinge.LocalFrameA.P, hinge.LocalFrameB.P = post.GetLocalPoint(pivot), s.platform.GetLocalPoint(pivot)
		b3.CreateRevoluteJoint(s.World, &hinge)
	}

	// The motor has no speed, so it works as a brake.
	rail := b3.DefaultPrismaticJointDef()
	anchor := b3.Vec3{Y: platformHeight}
	rail.BodyIdA, rail.BodyIdB = ground, s.platform
	rail.LocalFrameA.P, rail.LocalFrameB.P = ground.GetLocalPoint(anchor), s.platform.GetLocalPoint(anchor)
	rail.EnableMotor, rail.MaxMotorForce = true, 1000
	rail.EnableLimit, rail.LowerTranslation, rail.UpperTranslation = true, -10, 10
	b3.CreatePrismaticJoint(s.World, &rail)

	crate := b3.MakeCubeHull(0.75)
	b3.CreateHullShape(add(b3.Vec3{X: -3, Y: 8}), &shapeDef, crate)
	s.crate = add(b3.Vec3{X: 2, Y: 8})
	b3.CreateHullShape(s.crate, &shapeDef, crate)

	s.debris = add(b3.Vec3{X: 8, Y: 0.2})
	b3.CreateCapsuleShape(s.debris, &shapeDef, &b3.Capsule{Center2: b3.Vec3{X: 1}, Radius: 0.25})

	bodyDef.GravityScale = 0
	s.floater = add(b3.Vec3{X: -8, Y: 12})
	b3.CreateSphereShape(s.floater, &shapeDef, &b3.Sphere{Center: b3.Vec3{Y: 0.5}, Radius: 0.25})
	return s
}

func (s *bodyTypes) Panel(c Controls) {
	if c.IntSlider("Type", &s.bodyType, int(b3.StaticBody), int(b3.DynamicBody)) {
		s.setType(b3.BodyType(s.bodyType))
	}
	if c.Checkbox("Enable", &s.enabled) {
		for _, body := range []b3.BodyId{s.attachment, s.crate, s.floater} {
			if s.enabled {
				body.Enable()
			} else {
				body.Disable()
			}
		}
	}
}

func (s *bodyTypes) setType(bodyType b3.BodyType) {
	for _, body := range []b3.BodyId{s.platform, s.secondAttachment, s.crate, s.debris, s.floater} {
		body.SetType(bodyType)
	}
	if bodyType == b3.KinematicBody {
		// Nothing slows a kinematic body down, so stop the old motion.
		for _, body := range []b3.BodyId{s.platform, s.secondAttachment} {
			body.SetLinearVelocity(b3.Vec3{})
			body.SetAngularVelocity(b3.Vec3{})
		}
		s.platform.SetLinearVelocity(b3.Vec3{X: -platformSpeed})
	}
}

func (s *bodyTypes) Step() {
	if s.bodyType == int(b3.KinematicBody) {
		const left, right = -14, 6
		x, velocity := s.platform.GetPosition().X, s.platform.GetLinearVelocity()
		if (x < left && velocity.X < 0) || (x > right && velocity.X > 0) {
			velocity.X = -velocity.X
			s.platform.SetLinearVelocity(velocity)
		}
	}
	s.Base.Step()
}

func (s *bodyTypes) Render() {
	s.Print("type: %s", [...]string{"static", "kinematic", "dynamic"}[s.bodyType])
	s.Base.Render()
}

type disableBody struct {
	Base
	link, ball b3.BodyId
}

// newDisableBody takes a link out of a chain, and puts it back.
func newDisableBody(ctx *Context) Sample {
	s := &disableBody{Base: NewBase(ctx, View{Yaw: 45, Pitch: 25, Radius: 10})}
	s.AddGround(20)

	const linkCount, disabledLink, radius, length = 4, 2, 0.1, 0.5
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.KinematicBody
	weld := b3.DefaultWeldJointDef()
	weld.LocalFrameA.P.Y = -length
	weld.AngularHertz, weld.AngularDampingRatio = 10, 1
	for i := range linkCount {
		bodyDef.Position.Y = 1 + length*float32(linkCount-i)
		body := b3.CreateBody(s.World, &bodyDef)
		b3.CreateCapsuleShape(body, &shapeDef, &b3.Capsule{Center2: b3.Vec3{Y: -length}, Radius: radius})
		if i > 0 {
			weld.BodyIdB = body
			b3.CreateWeldJoint(s.World, &weld)
		}
		if i == disabledLink {
			s.link = body
		}
		// The first link stays in place, and the others hang from it.
		weld.BodyIdA, bodyDef.Type = body, b3.DynamicBody
	}

	bodyDef.Position = b3.Vec3{X: 3, Y: 3}
	s.ball = b3.CreateBody(s.World, &bodyDef)
	b3.CreateSphereShape(s.ball, &shapeDef, &b3.Sphere{Radius: 0.5})
	return s
}

func (s *disableBody) Panel(c Controls) {
	enableCheckbox(c, "Enable link", s.link)
	enableCheckbox(c, "Enable ball", s.ball)
}

func enableCheckbox(c Controls, label string, body b3.BodyId) {
	enabled := body.IsEnabled()
	if !c.Checkbox(label, &enabled) {
		return
	}
	if enabled {
		body.Enable()
	} else {
		body.Disable()
	}
}

func (s *disableBody) Step() {
	// A disabled body ignores the impulse.
	s.link.ApplyLinearImpulseToCenter(b3.Vec3{Y: 0.1}, true)
	s.Base.Step()
}

type kinematic struct {
	Base
	body   b3.BodyId
	target b3.WorldTransform
	time   float32
}

// kinematicDelay is the time before the body starts to move, in seconds.
const kinematicDelay = 2

// newKinematic drives a body along a figure eight. The body gets the velocity
// that takes it to the target in one step.
func newKinematic(ctx *Context) Sample {
	s := &kinematic{Base: NewBase(ctx, View{Pitch: 30, Radius: 10, Pivot: b3.Vec3{Y: 1.5}})}
	s.AddGround(20)
	s.target = kinematicTarget(0)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position = b3.KinematicBody, s.target.P
	s.body = b3.CreateBody(s.World, &bodyDef)
	b3.CreateHullShape(s.body, &shapeDef, b3.MakeBoxHull(0.1, 1, 0.2))
	return s
}

func kinematicTarget(time float32) b3.WorldTransform {
	const amplitude = 2
	once, twice := b3.ComputeCosSin(b3.UnwindAngle(time)), b3.ComputeCosSin(b3.UnwindAngle(2*time))
	return b3.WorldTransform{
		P: b3.Vec3{X: 2 * amplitude * once.Cosine, Y: 1 + amplitude*(1+twice.Sine)},
		Q: b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), b3.UnwindAngle(2*time)),
	}
}

func (s *kinematic) Step() {
	timeStep := 1 / s.Context.Settings.Hertz
	if s.time > kinematicDelay {
		s.target = kinematicTarget(s.time - kinematicDelay)
		s.body.SetTargetTransform(s.target, timeStep, true)
	}
	s.time += timeStep
	s.Base.Step()
}

func (s *kinematic) Render() {
	s.Base.Render()
	half := b3.RotateVector(s.target.Q, b3.Vec3{Y: 0.5})
	s.DrawLine(s.target.P.Sub(half), s.target.P.Add(half), b3.ColorPlum)
	s.DrawPoint(s.target.P, b3.ColorPlum)
}

type fixedRotation struct{ Base }

// newFixedRotation starts two capsules inside each other. The moving one cannot
// turn, so it only slides out.
func newFixedRotation(ctx *Context) Sample {
	s := &fixedRotation{NewBase(ctx, View{Pitch: 15, Radius: 10})}
	s.AddGround(20)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position.Y = 0.5
	capsule := b3.Capsule{Center2: b3.Vec3{Y: 1}, Radius: 0.3}
	b3.CreateCapsuleShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, &capsule)

	bodyDef.Type, bodyDef.FixedRotation = b3.DynamicBody, true
	bodyDef.Position.X, bodyDef.GravityScale, bodyDef.EnableSleep = 0.3, 0, false
	capsule.Radius = 0.2
	b3.CreateCapsuleShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, &capsule)
	return s
}

type offsetKinematic struct{ Base }

// newOffsetKinematic turns a kinematic body around the center of its box. The
// engine finds no center of mass for a kinematic body, so the sample sets it.
func newOffsetKinematic(ctx *Context) Sample {
	s := &offsetKinematic{NewBase(ctx, View{Pitch: 30, Radius: 10, Pivot: b3.Vec3{Y: 1.5}})}
	s.AddGround(20)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position.Y = b3.KinematicBody, 3
	body := b3.CreateBody(s.World, &bodyDef)
	center := b3.Vec3{X: 0.5, Y: 0.5, Z: 1}
	b3.CreateHullShape(body, &shapeDef, b3.MakeOffsetBoxHull(0.5, 0.5, 1, center))

	mass := body.GetMassData()
	mass.Center = center
	body.SetMassData(mass)
	body.SetAngularVelocity(b3.Vec3{X: 1, Y: -1, Z: 2})
	return s
}
