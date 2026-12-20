package samples

import (
	"math"
	"math/rand/v2"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Bodies", "Weeble", newWeeble)
	register("Continuous", "Thin Wall", newThinWall)
	register("Joints", "Ball and Chain", newBallAndChain)
	register("Joints", "Bridge", newBridge)
	register("Mesh", "Height Field", newHeightField)
	register("Shapes", "Buoyancy", newBuoyancy)
	register("Shapes", "Conveyor Belt", newConveyorBelt)
	register("Shapes", "Rolling Resistance", newRollingResistance)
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

type thinWall struct{ Base }

// newThinWall shoots small bodies at a wall. They would pass through it without
// continuous collision.
func newThinWall(ctx *Context) Sample {
	s := &thinWall{NewBase(ctx, View{Yaw: 45, Pitch: 30, Radius: 30, Pivot: b3.Vec3{Y: 5}})}
	s.AddGround(40)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position.Y = 10
	b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, b3.MakeBoxHull(10, 10, 0.1))
	s.shoot()
	return s
}

func (s *thinWall) shoot() {
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.LinearVelocity = b3.Vec3{Z: -180}
	shapeDef.BaseMaterial.RollingResistance = 0.1
	shoot := func(x, spin float32) b3.BodyId {
		bodyDef.Position = b3.Vec3{X: x, Y: 10, Z: 20}
		bodyDef.AngularVelocity = b3.Vec3{X: 20, Y: spin}
		return b3.CreateBody(s.World, &bodyDef)
	}
	b3.CreateSphereShape(shoot(-5, 0), &shapeDef, &b3.Sphere{Radius: 0.1})
	b3.CreateCapsuleShape(shoot(0, -5), &shapeDef, &b3.Capsule{Center1: b3.Vec3{X: -0.3}, Center2: b3.Vec3{X: 0.3}, Radius: 0.1})
	b3.CreateHullShape(shoot(5, 5), &shapeDef, b3.MakeBoxHull(0.4, 0.1, 0.1))
}

func (s *thinWall) Panel(c Controls) {
	if c.Button("Shoot again") {
		s.shoot()
	}
}

type ballAndChain struct{ Base }

// newBallAndChain hangs a heavy ball on a chain of capsules.
func newBallAndChain(ctx *Context) Sample {
	s := &ballAndChain{NewBase(ctx, View{Pitch: 15, Radius: 50, Pivot: b3.Vec3{Y: -15}})}

	const linkCount, half, ballRadius = 32, 0.5, 2
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	parent := b3.CreateBody(s.World, &bodyDef)
	bodyDef.Type = b3.DynamicBody

	// A weak motor without speed works as friction in the joint.
	def := b3.DefaultSphericalJointDef()
	def.EnableMotor, def.MaxMotorTorque = true, 10
	def.LocalFrameB.P = b3.Vec3{X: -half}
	link := b3.Capsule{Center1: b3.Vec3{X: -half}, Center2: b3.Vec3{X: half}, Radius: 0.125}
	for i := range linkCount {
		bodyDef.Position = b3.Vec3{X: float32(1+2*i) * half}
		body := b3.CreateBody(s.World, &bodyDef)
		b3.CreateCapsuleShape(body, &shapeDef, &link)
		def.BodyIdA, def.BodyIdB = parent, body
		b3.CreateSphericalJoint(s.World, &def)
		def.LocalFrameA.P = b3.Vec3{X: half}
		parent = body
	}

	bodyDef.Position = b3.Vec3{X: 2*linkCount*half + ballRadius}
	ball := b3.CreateBody(s.World, &bodyDef)
	b3.CreateSphereShape(ball, &shapeDef, &b3.Sphere{Radius: ballRadius})
	def.BodyIdA, def.BodyIdB = parent, ball
	def.LocalFrameB.P = b3.Vec3{X: -ballRadius}
	b3.CreateSphericalJoint(s.World, &def)
	return s
}

type bridge struct {
	Base
	planks       []b3.BodyId
	gravityScale float32
}

// newBridge joins each plank to the next one at two corners.
func newBridge(ctx *Context) Sample {
	s := &bridge{
		Base:         NewBase(ctx, View{Pitch: 20, Radius: 35, Pivot: b3.Vec3{Y: 10}}),
		gravityScale: 1,
	}
	s.AddGround(60)

	const plankCount, half, height = 150, 0.125, 20
	left := float32(-plankCount * half)
	plank := b3.MakeBoxHull(half, 0.125, 0.5)
	shapeDef := b3.DefaultShapeDef()
	shapeDef.Density = 20

	def := b3.DefaultSphericalJointDef()
	def.ConstraintHertz = 1000
	def.EnableSpring, def.Hertz, def.DampingRatio = true, 2, 1
	join := func(a, b b3.BodyId, x float32) {
		def.BodyIdA, def.BodyIdB = a, b
		for _, z := range []float32{-0.5, 0.5} {
			pivot := b3.Vec3{X: x, Y: height, Z: z}
			def.LocalFrameA.P, def.LocalFrameB.P = a.GetLocalPoint(pivot), b.GetLocalPoint(pivot)
			b3.CreateSphericalJoint(s.World, &def)
		}
	}

	bodyDef := b3.DefaultBodyDef()
	ground := b3.CreateBody(s.World, &bodyDef)
	bodyDef.Type = b3.DynamicBody
	bodyDef.LinearDamping, bodyDef.AngularDamping = 0.1, 0.1
	previous := ground
	for i := range plankCount {
		x := left + 2*half*float32(i)
		bodyDef.Position = b3.Vec3{X: x + half, Y: height}
		body := b3.CreateBody(s.World, &bodyDef)
		b3.CreateHullShape(body, &shapeDef, plank)
		join(previous, body, x)
		s.planks = append(s.planks, body)
		previous = body
	}
	join(previous, ground, -left)
	return s
}

func (s *bridge) Panel(c Controls) {
	if c.Slider("Gravity", &s.gravityScale, -1, 1) {
		for _, plank := range s.planks {
			plank.SetGravityScale(s.gravityScale)
			plank.SetAwake(true)
		}
	}
}

type heightField struct {
	Base
	random *rand.Rand
}

// newHeightField drops shapes on hills with holes.
func newHeightField(ctx *Context) Sample {
	s := &heightField{
		Base:   NewBase(ctx, View{Yaw: 45, Pitch: 30, Radius: 40}),
		random: rand.New(rand.NewPCG(1, 2)),
	}
	const pointCount, cell = 80, 2
	field, err := b3.CreateWaveHeightField(pointCount, pointCount, b3.Vec3{X: cell, Y: 1.5, Z: cell}, 0.1, 0.0333, true)
	if err != nil {
		panic(err)
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	corner := float32(-0.5 * cell * (pointCount - 1))
	bodyDef.Position = b3.Vec3{X: corner, Z: corner}
	b3.CreateHeightFieldShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, field)
	s.drop()
	return s
}

func (s *heightField) drop() {
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	shapeDef.BaseMaterial.RollingResistance = 0.05
	rock, err := b3.CreateRock(0.8)
	if err != nil {
		panic(err)
	}
	for i := range 60 {
		bodyDef.Position = b3.Vec3{X: between(s.random, -12, 12), Y: between(s.random, 5, 15), Z: between(s.random, -12, 12)}
		body := b3.CreateBody(s.World, &bodyDef)
		switch i % 3 {
		case 0:
			b3.CreateSphereShape(body, &shapeDef, &b3.Sphere{Radius: 0.6})
		case 1:
			b3.CreateHullShape(body, &shapeDef, rock)
		default:
			b3.CreateCapsuleShape(body, &shapeDef, &b3.Capsule{Center1: b3.Vec3{X: -0.6}, Center2: b3.Vec3{X: 0.6}, Radius: 0.4})
		}
	}
}

func (s *heightField) Panel(c Controls) {
	if c.Button("Drop more") {
		s.drop()
	}
}

// between returns a random number from low to high.
func between(random *rand.Rand, low, high float32) float32 {
	return low + (high-low)*random.Float32()
}

type conveyorBelt struct{ Base }

// newConveyorBelt gives a surface a velocity. The platform itself does not move.
func newConveyorBelt(ctx *Context) Sample {
	s := &conveyorBelt{NewBase(ctx, View{Pitch: 25, Radius: 25, Pivot: b3.Vec3{Y: 3}})}
	s.AddGround(20)

	bodyDef, beltDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position = b3.Vec3{X: -5, Y: 5}
	bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisY(), 0.2)
	beltDef.BaseMaterial.Friction = 0.8
	beltDef.BaseMaterial.TangentVelocity = b3.Vec3{X: 2}
	b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &beltDef, b3.MakeBoxHull(10, 0.25, 2))

	boxDef, box := b3.DefaultShapeDef(), b3.MakeCubeHull(0.5)
	bodyDef = b3.DefaultBodyDef()
	bodyDef.Type = b3.DynamicBody
	for i := range 5 {
		bodyDef.Position = b3.Vec3{X: -10 + 2*float32(i), Y: 7}
		b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &boxDef, box)
	}
	return s
}

type rollingResistance struct{ Base }

// newRollingResistance compares the resistance of round shapes on a slope. The
// shapes on one side roll freely.
func newRollingResistance(ctx *Context) Sample {
	s := &rollingResistance{NewBase(ctx, View{Yaw: -140, Pitch: 17, Radius: 60, Pivot: b3.Vec3{Y: 7.5}})}
	s.AddGround(80)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position = b3.Vec3{Y: 2, Z: -20}
	bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisX(), 10*degToRad)
	b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, b3.MakeBoxHull(32, 0.5, 15))

	bodyDef = b3.DefaultBodyDef()
	bodyDef.Type = b3.DynamicBody
	add := func(x float32) b3.BodyId {
		bodyDef.Position = b3.Vec3{X: x, Y: 8, Z: -24}
		return b3.CreateBody(s.World, &bodyDef)
	}
	for i := range 5 {
		shapeDef.BaseMaterial.RollingResistance = 0.05 * float32(i)
		offset := 5 * float32(i)
		b3.CreateSphereShape(add(-25+offset), &shapeDef, &b3.Sphere{Radius: 1})
		b3.CreateCapsuleShape(add(2+offset), &shapeDef, &b3.Capsule{Center1: b3.Vec3{X: -1}, Center2: b3.Vec3{X: 1}, Radius: 0.5})
	}
	return s
}

const (
	poolHalfWidth = 10
	poolHeight    = 4
)

type buoyancy struct {
	Base
	random                  *rand.Rand
	cylinder, rock, boat    *b3.HullData
	bodies                  []b3.BodyId
	level, density, current float32
	wake                    bool
}

// newBuoyancy fills a pool with things that float and things that sink.
func newBuoyancy(ctx *Context) Sample {
	s := &buoyancy{
		Base:   NewBase(ctx, View{Yaw: 20, Pitch: 25, Radius: 22, Pivot: b3.Vec3{Y: 2}}),
		random: rand.New(rand.NewPCG(1, 2)),
		level:  3, density: 2, wake: true,
	}

	const thick, halfHeight, outer = 0.25, 0.5 * poolHeight, poolHalfWidth + 0.25
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	pool := b3.CreateBody(s.World, &bodyDef)
	s.Context.Ground = b3.CreateHullShape(pool, &shapeDef, b3.MakeOffsetBoxHull(outer, thick, outer, b3.Vec3{Y: -thick}))
	for _, side := range []float32{-outer, outer} {
		b3.CreateHullShape(pool, &shapeDef, b3.MakeOffsetBoxHull(thick, halfHeight, outer, b3.Vec3{X: side, Y: halfHeight}))
		b3.CreateHullShape(pool, &shapeDef, b3.MakeOffsetBoxHull(outer, halfHeight, thick, b3.Vec3{Y: halfHeight, Z: side}))
	}

	var err error
	if s.cylinder, err = b3.CreateCylinder(1, 0.5, -0.5, 16); err != nil {
		panic(err)
	}
	if s.rock, err = b3.CreateRock(0.5); err != nil {
		panic(err)
	}
	s.boat = mustHull([]b3.Vec3{
		{X: -1.2, Y: 0.3, Z: -0.6}, {X: -1.2, Y: 0.3, Z: 0.6}, {X: 1, Y: 0.3, Z: -0.6}, {X: 1, Y: 0.3, Z: 0.6},
		{X: 1.7, Y: 0.35}, {X: -1.1, Y: -0.1, Z: -0.4}, {X: -1.1, Y: -0.1, Z: 0.4}, {X: 0.8, Y: -0.1, Z: -0.35},
		{X: 0.8, Y: -0.1, Z: 0.35}, {X: -1, Y: -0.3}, {X: 0.7, Y: -0.3},
	})
	s.drop()
	return s
}

func (s *buoyancy) drop() {
	bodyDef := b3.DefaultBodyDef()
	bodyDef.Type = b3.DynamicBody
	const reach = 0.8 * poolHalfWidth
	for i := range 30 {
		bodyDef.Position = b3.Vec3{X: between(s.random, -reach, reach), Y: between(s.random, 6, 9), Z: between(s.random, -reach, reach)}
		axis := b3.Vec3{X: between(s.random, -1, 1), Y: between(s.random, 0.1, 1), Z: between(s.random, -1, 1)}.Normalize()
		bodyDef.Rotation = b3.MakeQuatFromAxisAngle(axis, between(s.random, -math.Pi, math.Pi))
		body := b3.CreateBody(s.World, &bodyDef)
		s.bodies = append(s.bodies, body)

		// Some float high, some float low and some sink.
		shapeDef := b3.DefaultShapeDef()
		shapeDef.Density = [...]float32{0.5, 1, 1.5, 3}[s.random.IntN(4)]
		size := between(s.random, 0.25, 0.5)
		switch i % 6 {
		case 0:
			b3.CreateSphereShape(body, &shapeDef, &b3.Sphere{Radius: size})
		case 1:
			b3.CreateCapsuleShape(body, &shapeDef, &b3.Capsule{Center1: b3.Vec3{X: -size}, Center2: b3.Vec3{X: size}, Radius: 0.5 * size})
		case 2:
			b3.CreateHullShape(body, &shapeDef, b3.MakeBoxHull(2*size, 0.5*size, size))
		case 3:
			b3.CreateHullShape(body, &shapeDef, s.cylinder)
		case 4:
			b3.CreateHullShape(body, &shapeDef, s.rock)
		default:
			shapeDef.Density = 0.5
			b3.CreateHullShape(body, &shapeDef, s.boat)
			shapeDef.Density = 0.1
			b3.CreateHullShape(body, &shapeDef, b3.MakeOffsetBoxHull(0.4, 0.3, 0.4, b3.Vec3{X: -0.4, Y: 0.6}))
		}
	}
}

func (s *buoyancy) Panel(c Controls) {
	// Calm water lets the bodies sleep, so a change wakes them.
	for _, changed := range []bool{
		c.Slider("Level", &s.level, 0, 0.75*poolHeight),
		c.Slider("Density", &s.density, 0, 5),
		c.Slider("Current", &s.current, -5, 5),
	} {
		s.wake = s.wake || changed
	}
	if c.Button("Drop more") {
		s.drop()
	}
}

func (s *buoyancy) Step() {
	water := b3.Water{
		Normal: b3.Vec3AxisY(), Position: b3.Vec3{Y: s.level}, Velocity: b3.Vec3{X: s.current},
		Density: s.density, LinearDrag: 4, AngularDrag: 4,
	}
	for _, body := range s.bodies {
		for _, shape := range body.GetShapes() {
			shape.ApplyBuoyancy(&water, s.wake)
		}
	}
	s.wake = false
	s.Base.Step()
}

func (s *buoyancy) Render() {
	s.Base.Render()
	if s.Context.Draw.DrawSegment == nil {
		return
	}
	// A grid marks the surface of the water.
	for i := -poolHalfWidth; i <= poolHalfWidth; i++ {
		at := float32(i)
		s.Context.Draw.DrawSegment(b3.Vec3{X: at, Y: s.level, Z: -poolHalfWidth}, b3.Vec3{X: at, Y: s.level, Z: poolHalfWidth}, b3.ColorDodgerBlue)
		s.Context.Draw.DrawSegment(b3.Vec3{X: -poolHalfWidth, Y: s.level, Z: at}, b3.Vec3{X: poolHalfWidth, Y: s.level, Z: at}, b3.ColorDodgerBlue)
	}
}
