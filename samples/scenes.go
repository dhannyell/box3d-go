package samples

import (
	"math/rand/v2"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Continuous", "Thin Wall", newThinWall)
	register("Mesh", "Height Field", newHeightField)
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
	const cell = 2
	pointCount := pick(ctx, 80, 400)
	field, err := b3.CreateWaveHeightField(pointCount, pointCount, b3.Vec3{X: cell, Y: 1.5, Z: cell}, 0.1, 0.0333, true)
	if err != nil {
		panic(err)
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	corner := -0.5 * cell * float32(pointCount-1)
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
