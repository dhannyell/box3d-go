package samples

import (
	"math"
	"math/rand/v2"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Continuous", "Bounce House", newBounceHouse)
	register("Continuous", "Spinning Stick", newSpinningStick)
	register("Continuous", "Bullet vs Stack", newBulletStack)
	register("Continuous", "Needle Mesh", newNeedleMesh)
	register("Continuous", "Hump Mesh", newHumpMesh)
	register("Continuous", "Is Fast", newIsFast)
	register("Continuous", "Stall", newStall)
	register("Continuous", "Safety Factor", newSafetyFactor)
}

type bounceHouse struct {
	Base
	ball b3.BodyId
}

// newBounceHouse keeps a fast ball between four walls. The ball loses no speed.
func newBounceHouse(ctx *Context) Sample {
	s := &bounceHouse{Base: NewBase(ctx, View{Yaw: 45, Pitch: 45, Radius: 50})}
	const extent, halfHeight, halfThickness = 10, 5, 0.1
	ground := s.AddGround(extent)
	shapeDef := b3.DefaultShapeDef()
	for _, side := range []float32{-extent, extent} {
		// The body of the ground is one meter below the floor.
		const y = 1 + halfHeight
		b3.CreateHullShape(ground, &shapeDef, b3.MakeOffsetBoxHull(halfThickness, halfHeight, extent, b3.Vec3{X: side, Y: y}))
		b3.CreateHullShape(ground, &shapeDef, b3.MakeOffsetBoxHull(extent, halfHeight, halfThickness, b3.Vec3{Y: y, Z: side}))
	}

	bodyDef := b3.DefaultBodyDef()
	bodyDef.Type, bodyDef.GravityScale = b3.DynamicBody, 0
	bodyDef.Position, bodyDef.LinearVelocity = b3.Vec3{X: -8, Y: 4}, b3.Vec3{X: 120, Z: 120}
	s.ball = b3.CreateBody(s.World, &bodyDef)
	shapeDef.BaseMaterial.Friction, shapeDef.BaseMaterial.Restitution = 0, 1
	b3.CreateSphereShape(s.ball, &shapeDef, &b3.Sphere{Radius: 0.5})
	return s
}

func (s *bounceHouse) Render() {
	s.Base.Render()
	speed := s.ball.GetLinearVelocity().Len()
	s.Print("speed: %.1f m/s, %.2f m in each step", speed, speed/s.Context.Settings.Hertz)
}

type spinningStick struct {
	Base
	random *rand.Rand
	stick  b3.BodyId
}

// newSpinningStick throws a stick at a low wall, with a random spin.
func newSpinningStick(ctx *Context) Sample {
	s := &spinningStick{
		Base:   NewBase(ctx, View{Yaw: 45, Pitch: 25, Radius: 20, Pivot: b3.Vec3{Y: 2}}),
		random: rand.New(rand.NewPCG(1, 2)),
	}
	s.AddGround(10)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position.Y = 0.5
	b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, b3.MakeBoxHull(0.125, 0.5, 10))
	s.throw()
	return s
}

func (s *spinningStick) throw() {
	if s.stick.IsValid() {
		b3.DestroyBody(s.stick)
	}
	const fallSpeed, mostSpin = 100, 50
	spin := func() float32 { return between(s.random, -mostSpin, mostSpin) }
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position = b3.DynamicBody, b3.Vec3{Y: 20, Z: 0.5}
	bodyDef.LinearVelocity.Y = -fallSpeed
	bodyDef.AngularVelocity = b3.Vec3{X: spin(), Y: spin(), Z: spin()}
	shapeDef.BaseMaterial.RollingResistance = 0.1
	s.stick = b3.CreateBody(s.World, &bodyDef)
	b3.CreateHullShape(s.stick, &shapeDef, b3.MakeBoxHull(2, 0.1, 0.1))
}

func (s *spinningStick) Panel(c Controls) {
	if c.Button("Throw again") {
		s.throw()
	}
}

type bulletStack struct {
	Base
	bullet b3.BodyId
}

// newBulletStack shoots a bullet at a stack in front of a wall. Continuous
// collision is always on for static bodies. A bullet also has it for dynamic ones.
func newBulletStack(ctx *Context) Sample {
	s := &bulletStack{Base: NewBase(ctx, View{Yaw: 15, Pitch: 20, Radius: 30, Pivot: b3.Vec3{Y: 2}})}
	s.AddGround(50)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position = b3.Vec3{X: -1, Y: 4}
	b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, b3.MakeBoxHull(0.1, 5, 10))

	const rows, half, spacing = 10, 0.5, 1.1
	box := b3.MakeCubeHull(half)
	bodyDef.Type = b3.DynamicBody
	for row := range rows {
		bodyDef.Position = b3.Vec3{Y: half + spacing*float32(row)}
		b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, box)
	}
	return s
}

func (s *bulletStack) launch() {
	if s.bullet.IsValid() {
		b3.DestroyBody(s.bullet)
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.IsBullet = b3.DynamicBody, true
	bodyDef.Position, bodyDef.LinearVelocity = b3.Vec3{X: 20.5, Y: 5.5}, b3.Vec3{X: -500}
	const heavy = 10
	shapeDef.Density *= heavy
	s.bullet = b3.CreateBody(s.World, &bodyDef)
	b3.CreateSphereShape(s.bullet, &shapeDef, &b3.Sphere{Radius: 0.25})
}

func (s *bulletStack) Step() {
	if s.Context.IsKeyPressed(KeyL) {
		s.launch()
	}
	s.Base.Step()
}

func (s *bulletStack) Panel(c Controls) {
	if c.Button("Launch") {
		s.launch()
	}
}

func (s *bulletStack) Render() {
	s.Base.Render()
	s.Print("L: launch the bullet")
}

type needleMesh struct{ Base }

// newNeedleMesh drops a thin plate on the points of four needles.
func newNeedleMesh(ctx *Context) Sample {
	s := &needleMesh{NewBase(ctx, View{Yaw: 45, Pitch: 25, Radius: 4, Pivot: b3.Vec3{Y: 1.2}})}
	s.AddGround(5)
	const side, fallSpeed = 0.2, 10
	needles := []struct{ x, z, height float32 }{
		{side, side, 0.99}, {side, -side, 1.01}, {-side, -side, 0.98}, {-side, side, 1.02},
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	ground := b3.CreateBody(s.World, &bodyDef)
	for _, needle := range needles {
		mesh := makeNeedle(b3.Vec3{X: needle.x, Z: needle.z}, needle.height)
		b3.CreateMeshShape(ground, &shapeDef, mesh, b3.Vec3{X: 1, Y: 1, Z: 1})
	}
	bodyDef.Type, bodyDef.Position.Y, bodyDef.LinearVelocity.Y = b3.DynamicBody, 5, -fallSpeed
	b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, b3.MakeBoxHull(0.3, 0.01, 0.3))
	return s
}

// makeNeedle makes a cone without a bottom.
func makeNeedle(center b3.Vec3, height float32) *b3.MeshData {
	const radius, slices = 0.1, 8
	vertices := []b3.Vec3{center.Add(b3.Vec3{Y: height})}
	var indices []int32
	previous := int32(slices)
	for i := range int32(slices) {
		angle := 2 * math.Pi * float32(i) / slices
		vertices = append(vertices, center.Add(b3.Vec3{X: radius * cos(angle), Z: radius * sin(angle)}))
		indices = append(indices, 0, i+1, previous)
		previous = i + 1
	}
	return mustMesh(b3.CreateMesh(&b3.MeshDef{Vertices: vertices, Indices: indices, UseMedianSplit: true}))
}

type humpMesh struct{ Base }

// newHumpMesh throws a thin plate at the edge of a low roof of four triangles.
func newHumpMesh(ctx *Context) Sample {
	s := &humpMesh{NewBase(ctx, View{Yaw: 45, Pitch: 25, Radius: 10, Pivot: b3.Vec3{Y: 1.2}})}
	s.AddGround(20)
	const halfWidth, length, height, fallSpeed = 4, 8, 0.4, 50
	hump := mustMesh(b3.CreateMesh(&b3.MeshDef{
		Vertices: []b3.Vec3{
			{X: -halfWidth, Z: -length}, {X: -halfWidth, Y: height}, {X: -halfWidth, Z: length},
			{X: halfWidth, Z: -length}, {X: halfWidth, Y: height}, {X: halfWidth, Z: length},
		},
		Indices:       []int32{0, 1, 4, 4, 3, 0, 1, 2, 5, 5, 4, 1},
		IdentifyEdges: true,
	}))
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	b3.CreateMeshShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, hump, b3.Vec3{X: 1, Y: 1, Z: 1})
	bodyDef.Type, bodyDef.Position.Y, bodyDef.LinearVelocity.Y = b3.DynamicBody, 5, -fallSpeed
	b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, b3.MakeBoxHull(0.5, 0.05, 1))
	return s
}

type isFast struct{ Base }

// newIsFast turns three long boxes at the same speed. The one that turns around
// its long axis barely moves its surface, so it needs no continuous collision.
func newIsFast(ctx *Context) Sample {
	s := &isFast{NewBase(ctx, View{Pitch: 15, Radius: 50, Pivot: b3.Vec3{Y: 15}})}
	s.AddGround(40)
	const spin, spacing = 4, 12
	box := b3.MakeBoxHull(0.5, 10, 0.5)
	for i, velocity := range []b3.Vec3{{Z: spin}, {Y: spin}, {X: spin}} {
		bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
		bodyDef.Type, bodyDef.GravityScale = b3.DynamicBody, 0
		bodyDef.Position = b3.Vec3{X: spacing * float32(i-1), Y: 20}
		bodyDef.AngularVelocity = velocity
		b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, box)
	}
	return s
}

func (s *isFast) Render() {
	s.Base.Render()
	s.Print("an orange box is fast enough for continuous collision")
}

type stall struct {
	Base
	rock      *b3.HullData
	bullet    b3.BodyId
	slowest   float32
	triangles int
}

// newStall shoots a rock at a torus with many triangles. Each fast step looks at
// all the triangles along the path, so the step takes longer.
func newStall(ctx *Context) Sample {
	s := &stall{Base: NewBase(ctx, View{Yaw: 130, Pitch: 15, Radius: 15, Pivot: b3.Vec3{Y: 2}})}
	s.AddGround(500)
	const resolution, radius, thickness = 200, 2, 1
	torus := mustMesh(b3.CreateTorusMesh(resolution, resolution, radius, thickness))
	s.triangles = len(torus.Triangles())
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position.Y = 2
	b3.CreateMeshShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, torus, b3.Vec3{X: 1, Y: 1, Z: 1})
	rock, err := b3.CreateRock(0.25)
	if err != nil {
		panic(err)
	}
	s.rock = rock
	s.launch()
	return s
}

func (s *stall) launch() {
	if s.bullet.IsValid() {
		b3.DestroyBody(s.bullet)
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.IsBullet = b3.DynamicBody, true
	bodyDef.Position = b3.Vec3{Y: 1, Z: -10}
	// The world limits this speed.
	bodyDef.LinearVelocity, bodyDef.AngularVelocity = b3.Vec3{Z: 600}, b3.Vec3{Z: 20}
	s.bullet = b3.CreateBody(s.World, &bodyDef)
	b3.CreateHullShape(s.bullet, &shapeDef, s.rock)
	s.slowest = 0
}

func (s *stall) Step() {
	s.Base.Step()
	s.slowest = max(s.slowest, s.World.GetProfile().Step)
}

func (s *stall) Panel(c Controls) {
	if c.Button("Launch") {
		s.launch()
	}
}

func (s *stall) Render() {
	s.Base.Render()
	s.Print("%d triangles, slowest step: %.2f ms", s.triangles, s.slowest)
}

type safetyFactor struct {
	Base
	body                    b3.BodyId
	height, factor, overlap float32
}

const safetyBoxHalf = 0.5

// newSafetyFactor drops a box from a low height. A lower safety factor starts
// continuous collision at a lower speed, so the box sinks less into the ground.
func newSafetyFactor(ctx *Context) Sample {
	s := &safetyFactor{
		Base:   NewBase(ctx, View{Pitch: 3, Radius: 8, Pivot: b3.Vec3{Y: 1}}),
		height: 0.3, factor: 0.1,
	}
	s.AddGround(20)
	s.drop()
	return s
}

func (s *safetyFactor) drop() {
	if s.body.IsValid() {
		b3.DestroyBody(s.body)
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.SafetyFactor = b3.DynamicBody, s.factor
	bodyDef.Position.Y = s.height + safetyBoxHalf
	s.body = b3.CreateBody(s.World, &bodyDef)
	b3.CreateHullShape(s.body, &shapeDef, b3.MakeCubeHull(safetyBoxHalf))
	s.overlap = 0
}

func (s *safetyFactor) Step() {
	s.Base.Step()
	// A contact holds the separation from the start of the step.
	for _, contact := range s.body.GetContactData() {
		for i := range contact.Manifolds {
			manifold := &contact.Manifolds[i]
			for _, point := range manifold.Points[:manifold.PointCount] {
				s.overlap = max(s.overlap, -point.Separation)
			}
		}
	}
}

func (s *safetyFactor) Panel(c Controls) {
	changedHeight := c.Slider("Height", &s.height, 0, 2)
	changedFactor := c.Slider("Safety", &s.factor, 0, 1)
	if c.Button("Drop") || changedHeight || changedFactor {
		s.drop()
	}
}

func (s *safetyFactor) Render() {
	s.Base.Render()
	const halfLine = 3
	s.DrawLine(b3.Vec3{X: -halfLine, Y: -s.overlap}, b3.Vec3{X: halfLine, Y: -s.overlap}, b3.ColorRed)
	s.Print("movement in a step: %.3f m", s.body.GetLinearVelocity().Len()/s.Context.Settings.Hertz)
	s.Print("continuous collision starts near: %.3f m", s.factor*safetyBoxHalf)
	s.Print("greatest overlap: %.4f m", s.overlap)
}
