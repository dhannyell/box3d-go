package samples

import (
	"math"
	"math/rand/v2"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Ragdoll", "Box", newRagdollBox)
	register("Ragdoll", "Mesh", newRagdollMesh)
	register("Ragdoll", "Pile", newRagdollPile)
	register("Ragdoll", "Buoyancy", newRagdollBuoyancy)
	register("Ragdoll", "Incline", newRagdollIncline)
}

// ragdoll is one human with controls for its joints.
type ragdoll struct {
	Base
	def     humanDef
	upright bool
	human   *human
}

// newRagdollBox drops a human on a box.
func newRagdollBox(ctx *Context) Sample {
	s := &ragdoll{
		Base: NewBase(ctx, View{Yaw: 45, Pitch: 30, Radius: 6}),
		def:  humanDef{position: b3.Vec3{Y: 2}, frictionTorque: 5, hertz: 1, dampingRatio: 0.7, group: 1},
	}
	s.AddGround(20)
	s.spawn()
	return s
}

// newRagdollMesh drops a human on a mesh. Joints to fixed bodies keep the human
// upright.
func newRagdollMesh(ctx *Context) Sample {
	s := &ragdoll{
		Base:    NewBase(ctx, View{Yaw: 45, Pitch: 30, Radius: 6}),
		def:     humanDef{position: b3.Vec3{Y: 1}, frictionTorque: 5, hertz: 2, dampingRatio: 0.7, group: 1},
		upright: true,
	}
	const cells, cell, halfWidth, halfHeight, thick = 20, 2, 20, 5, 0.1
	s.addGrid(b3.Transform{Q: b3.QuatIdentity()}, cells, cell, 1)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	walls := b3.CreateBody(s.World, &bodyDef)
	for _, side := range []float32{-halfWidth, halfWidth} {
		b3.CreateHullShape(walls, &shapeDef, b3.MakeOffsetBoxHull(halfWidth, halfHeight, thick, b3.Vec3{Y: halfHeight, Z: side}))
		b3.CreateHullShape(walls, &shapeDef, b3.MakeOffsetBoxHull(thick, halfHeight, halfWidth, b3.Vec3{X: side, Y: halfHeight}))
	}
	s.spawn()
	return s
}

// addGrid makes a flat square mesh and uses it as the ground.
func (b *Base) addGrid(at b3.Transform, cells int, cell, scale float32) {
	mesh, err := b3.CreateGridMesh(cells, cells, cell, 1, true)
	if err != nil {
		panic(err)
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position, bodyDef.Rotation = at.P, at.Q
	b.Context.Ground = b3.CreateMeshShape(b3.CreateBody(b.World, &bodyDef), &shapeDef, mesh, b3.Vec3{X: scale, Y: scale, Z: scale})
}

func (s *ragdoll) spawn() {
	if s.human != nil {
		s.human.destroy()
	}
	s.human = newHuman(s.World, s.def)
	if s.upright {
		s.human.keepUpright(s.World)
	}
}

func (s *ragdoll) Panel(c Controls) {
	if c.Slider("Joint friction", &s.def.frictionTorque, 0, 20) {
		s.human.setFrictionTorque(s.def.frictionTorque)
	}
	springChanged := c.Slider("Hertz", &s.def.hertz, 0, 20)
	if c.Slider("Damping", &s.def.dampingRatio, 0, 4) || springChanged {
		s.human.setSpring(s.def.hertz, s.def.dampingRatio)
	}
	if c.Button("Respawn") {
		s.spawn()
	}
}

type ragdollPile struct{ Base }

// newRagdollPile drops 20 humans on one place.
func newRagdollPile(ctx *Context) Sample {
	s := &ragdollPile{NewBase(ctx, View{Yaw: 180, Pitch: 30, Radius: 20})}
	s.addGrid(b3.Transform{P: b3.Vec3{Y: -1}, Q: b3.QuatIdentity()}, 20, 1, 1)

	const count, spread = 20, 0.1 * 20
	random := rand.New(rand.NewPCG(1, 2))
	for i := range count {
		newHuman(s.World, humanDef{
			position:       b3.Vec3{X: between(random, -spread, spread), Y: 2, Z: between(random, -spread, spread)},
			frictionTorque: 10, hertz: 0.5, dampingRatio: 0.7, group: i + 1,
		})
	}
	return s
}

const (
	tankHalfWidth = 12
	tankHeight    = 4
	swimmerRows   = 6
)

type ragdollBuoyancy struct {
	Base
	random *rand.Rand
	humans []*human
	water  b3.Water
	spin   float32
	wake   bool
}

// newRagdollBuoyancy drops humans into a tank of water.
func newRagdollBuoyancy(ctx *Context) Sample {
	s := &ragdollBuoyancy{
		Base:   NewBase(ctx, View{Yaw: 20, Pitch: 30, Radius: 26, Pivot: b3.Vec3{Y: 2}}),
		random: rand.New(rand.NewPCG(1, 2)),
		water:  b3.Water{Normal: b3.Vec3AxisY(), Position: b3.Vec3{Y: 3}, Density: 1200, LinearDrag: 4, AngularDrag: 4},
		spin:   10, wake: true,
	}
	s.addPool(tankHalfWidth, tankHeight)
	s.spawn()
	return s
}

func (s *ragdollBuoyancy) spawn() {
	for _, h := range s.humans {
		h.destroy()
	}
	s.humans = s.humans[:0]
	const spacing, jitter = 2.0 * tankHalfWidth / swimmerRows, 0.25 * 2.0 * tankHalfWidth / swimmerRows
	for i := range swimmerRows * swimmerRows {
		row, column := float32(i/swimmerRows), float32(i%swimmerRows)
		h := newHuman(s.World, humanDef{
			position: b3.Vec3{
				X: (column+0.5)*spacing - tankHalfWidth + between(s.random, -jitter, jitter),
				Y: s.water.Position.Y + between(s.random, 1, 4),
				Z: (row+0.5)*spacing - tankHalfWidth + between(s.random, -jitter, jitter),
			},
			frictionTorque: 5, hertz: 1, dampingRatio: 0.7, group: i + 1,
		})
		h.spin(s.random, s.spin)
		s.humans = append(s.humans, h)
	}
}

func (s *ragdollBuoyancy) Panel(c Controls) {
	// Calm water lets the bodies sleep, so a change wakes them.
	for _, changed := range []bool{
		c.Slider("Level", &s.water.Position.Y, 0, 0.75*tankHeight),
		c.Slider("Density", &s.water.Density, 0, 2000),
		c.Slider("Current", &s.water.Velocity.X, -5, 5),
		c.Slider("Linear drag", &s.water.LinearDrag, 0, 5),
		c.Slider("Angular drag", &s.water.AngularDrag, 0, 5),
	} {
		s.wake = s.wake || changed
	}
	c.Slider("Spin", &s.spin, 0, 50)
	if c.Button("Respawn") {
		s.spawn()
	}
}

func (s *ragdollBuoyancy) Step() {
	for _, h := range s.humans {
		for _, body := range h.bodies {
			for _, shape := range body.GetShapes() {
				shape.ApplyBuoyancy(&s.water, s.wake)
			}
		}
	}
	s.wake = false
	s.Base.Step()
}

func (s *ragdollBuoyancy) Render() {
	s.Base.Render()
	s.drawWater(tankHalfWidth, s.water.Position.Y)
}

type ragdollIncline struct {
	Base
	human *human
	time  float32
}

// limpTime is when the human goes limp, in seconds.
const limpTime = 2

// newRagdollIncline drops a stiff human on a slope. After two seconds, the human
// goes limp and slides down.
func newRagdollIncline(ctx *Context) Sample {
	s := &ragdollIncline{Base: NewBase(ctx, View{Yaw: -20, Pitch: 30, Radius: 25, Pivot: b3.Vec3{X: -6}})}
	const cells, cell, floorScale, tilt = 4, 2, 4, -0.2 * math.Pi
	s.addGrid(b3.Transform{P: b3.Vec3{X: -10, Y: 2}, Q: b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), tilt)}, cells, cell, 1)
	s.addGrid(b3.Transform{Q: b3.QuatIdentity()}, cells, cell, floorScale)
	s.human = newHuman(s.World, humanDef{
		position: b3.Vec3{X: -12, Y: 6}, frictionTorque: 10, hertz: 2, dampingRatio: 0.7, group: 1,
	})
	return s
}

func (s *ragdollIncline) Step() {
	before := s.time
	s.time += 1 / s.Context.Settings.Hertz
	if before < limpTime && s.time >= limpTime {
		s.human.setFrictionTorque(0.5)
		s.human.setSpring(0.5, 0.7)
	}
	s.Base.Step()
}
