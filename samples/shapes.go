package samples

import (
	"math"
	"math/rand/v2"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Shapes", "Buoyancy", newBuoyancy)
	register("Shapes", "Conveyor Belt", newConveyorBelt)
	register("Shapes", "Conveyor Mesh", newConveyorMesh)
	register("Shapes", "High Resistance", newHighResistance)
	register("Shapes", "Inclined Plane", newInclinedPlane)
	register("Shapes", "Isotropic Friction", newIsotropicFriction)
	register("Shapes", "Rolling Resistance", newRollingResistance)
	register("Shapes", "Single Buoyancy", newSingleBuoyancy)
	register("Shapes", "Slide Twist", newSlideTwist)
	register("Shapes", "Static Invoke", newStaticInvoke)
}

type inclinedPlane struct{ Base }

// newInclinedPlane puts boxes with different friction on a steep slope.
func newInclinedPlane(ctx *Context) Sample {
	s := &inclinedPlane{NewBase(ctx, View{Yaw: -55, Pitch: 30, Radius: 60, Pivot: b3.Vec3{Y: 7.5}})}
	s.AddGround(50)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position = b3.Vec3{Y: 7.5, Z: -5}
	bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisX(), 40*degToRad)
	shapeDef.BaseMaterial.Friction = 1
	b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, b3.MakeBoxHull(16, 0.5, 10))

	bodyDef.Type = b3.DynamicBody
	box := b3.MakeCubeHull(1)
	for i := range 5 {
		bodyDef.Position = b3.Vec3{X: -10 + 5*float32(i), Y: 14.25, Z: -10.6}
		shapeDef.BaseMaterial.Friction = 0.04 * float32((i+1)*(i+1))
		b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, box)
	}
	return s
}

type highResistance struct{ Base }

// newHighResistance drops tilted capsules. The rolling resistance grows from
// the left to the right, and a high one keeps a capsule from falling over.
func newHighResistance(ctx *Context) Sample {
	s := &highResistance{NewBase(ctx, View{Pitch: 5, Radius: 40, Pivot: b3.Vec3{Y: 7.5}})}
	s.AddGround(50)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), 30*degToRad)
	capsule := b3.Capsule{Center1: b3.Vec3{Y: -1}, Center2: b3.Vec3{Y: 1}, Radius: 0.5}
	for i := range 10 {
		bodyDef.Position = b3.Vec3{X: -22 + 5*float32(i), Y: 1.5}
		shapeDef.BaseMaterial.RollingResistance = 0.2 * float32(i)
		b3.CreateCapsuleShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, &capsule)
	}
	return s
}

type isotropicFriction struct{ Base }

// newIsotropicFriction slides boxes in all directions. They must stop on a
// circle, because friction does not depend on the direction.
func newIsotropicFriction(ctx *Context) Sample {
	s := &isotropicFriction{NewBase(ctx, View{Yaw: 45, Pitch: 30, Radius: 150})}
	s.AddGround(100)

	const boxCount, radius, speed = 32, 15, 25
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	shapeDef.BaseMaterial.Friction = 0.6
	box := b3.MakeCubeHull(1)
	for i := range boxCount {
		angle := b3.UnwindAngle(2 * math.Pi / boxCount * float32(i))
		turn := b3.ComputeCosSin(angle)
		direction := b3.Vec3{X: turn.Cosine, Z: turn.Sine}
		bodyDef.Position = direction.Mul(radius).Add(b3.Vec3AxisY())
		bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisY(), -angle)
		bodyDef.LinearVelocity = direction.Mul(speed)
		b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, box)
	}
	return s
}

type slideTwist struct{ Base }

// newSlideTwist spins a box on a slope. The spin uses up the friction, so the
// box slides until the spin ends.
func newSlideTwist(ctx *Context) Sample {
	s := &slideTwist{NewBase(ctx, View{Yaw: -30, Pitch: 17, Radius: 30, Pivot: b3.Vec3{Y: 5}})}
	s.AddGround(50)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position.Y = 4
	bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisX(), 20*degToRad)
	shapeDef.BaseMaterial.Friction = 0.6
	b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, b3.MakeBoxHull(10, 0.5, 10))

	bodyDef.Type, bodyDef.Position.Y = b3.DynamicBody, 5
	bodyDef.AngularVelocity = b3.RotateVector(bodyDef.Rotation, b3.Vec3{Y: 25})
	shapeDef.BaseMaterial.Friction = 0.3
	b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, b3.MakeBoxHull(1, 0.5, 1))
	return s
}

type staticInvoke struct {
	Base
	ball   b3.BodyId
	invoke bool
}

// newStaticInvoke adds a static ball inside a moving one. A new static shape
// does not have to look for contacts. This is faster for a big level, but a
// body that is already there falls through until it moves far enough.
func newStaticInvoke(ctx *Context) Sample {
	s := &staticInvoke{Base: NewBase(ctx, View{Pitch: 25, Radius: 10, Pivot: b3.Vec3{Y: 1}})}
	s.AddGround(20)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position = b3.DynamicBody, b3.Vec3{X: 0.25, Y: 1}
	shapeDef.BaseMaterial.RollingResistance = 0.2
	b3.CreateSphereShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, &b3.Sphere{Radius: 0.5})
	return s
}

func (s *staticInvoke) createBall() {
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position.Y = 0.5
	shapeDef.InvokeContactCreation = s.invoke
	s.ball = b3.CreateBody(s.World, &bodyDef)
	b3.CreateSphereShape(s.ball, &shapeDef, &b3.Sphere{Radius: 0.5})
}

func (s *staticInvoke) Panel(c Controls) {
	c.Checkbox("Find contacts", &s.invoke)
	if s.ball.IsValid() {
		if c.Button("Destroy") {
			b3.DestroyBody(s.ball)
		}
	} else if c.Button("Create") {
		s.createBall()
	}
}

func (s *staticInvoke) Step() {
	s.Base.Step()
	const createStep = 20
	if s.StepCount == createStep && !s.ball.IsValid() {
		s.createBall()
	}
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

type conveyorMesh struct {
	Base
	corners [beltCorners]b3.Vec3
}

const (
	beltCorners = 8
	beltHeight  = 0.5
	beltSpeed   = 2
)

// newConveyorMesh makes a closed belt from one mesh. Each side of the belt has
// a material, and the material moves things along that side.
func newConveyorMesh(ctx *Context) Sample {
	s := &conveyorMesh{Base: NewBase(ctx, View{Yaw: 65, Pitch: 25, Radius: 28, Pivot: b3.Vec3{Y: 1}})}
	s.AddGround(20)

	const halfBelt = 1.25
	s.corners = beltLoop(0, beltHeight)
	inner, outer := beltLoop(-halfBelt, beltHeight), beltLoop(halfBelt, beltHeight)
	innerFoot, outerFoot := beltLoop(-halfBelt, 0), beltLoop(halfBelt, 0)

	def := b3.MeshDef{IdentifyEdges: true}
	for _, loop := range [][beltCorners]b3.Vec3{inner, outer, innerFoot, outerFoot} {
		def.Vertices = append(def.Vertices, loop[:]...)
	}
	const innerAt, outerAt, innerFootAt, outerFootAt = 0, beltCorners, 2 * beltCorners, 3 * beltCorners
	addQuad := func(material uint8, a, b, c, d int) {
		def.Indices = append(def.Indices, int32(a), int32(b), int32(c), int32(a), int32(c), int32(d))
		def.MaterialIndices = append(def.MaterialIndices, material, material)
	}

	// Material zero is for the walls below the belt, which do not move.
	wall := b3.DefaultShapeDef().BaseMaterial
	beltDef := b3.DefaultShapeDef()
	beltDef.Materials = []b3.SurfaceMaterial{wall}
	for i := range beltCorners {
		next := (i + 1) % beltCorners
		side := b3.DefaultShapeDef().BaseMaterial
		side.Friction = 0.8
		side.TangentVelocity = s.direction(i).Mul(beltSpeed)
		beltDef.Materials = append(beltDef.Materials, side)

		addQuad(uint8(i+1), innerAt+i, innerAt+next, outerAt+next, outerAt+i)
		addQuad(0, outerAt+i, outerAt+next, outerFootAt+next, outerFootAt+i)
		addQuad(0, innerAt+i, innerFootAt+i, innerFootAt+next, innerAt+next)
	}
	mesh, err := b3.CreateMesh(&def)
	if err != nil {
		panic(err)
	}
	bodyDef := b3.DefaultBodyDef()
	b3.CreateMeshShape(b3.CreateBody(s.World, &bodyDef), &beltDef, mesh, b3.Vec3{X: 1, Y: 1, Z: 1})

	// The many sides are a hard test for the contacts. A game needs 16 or less.
	puck, puckDef := mustCylinder(0.3, 0.15, 0, 32), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	for i := range 20 {
		const perRow, spacing = 10, 1.4
		row, column := i/perRow, i%perRow
		bodyDef.Position = b3.Vec3{X: spacing * (float32(column) - 4.5), Y: 1.5, Z: float32(2*row-1) * beltHalfDepth}
		b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &puckDef, puck)
	}
	return s
}

const beltHalfDepth = 5

// beltLoop returns the corners of a rectangle with cut corners. The offset
// moves all the sides out by the same distance.
func beltLoop(offset, height float32) [beltCorners]b3.Vec3 {
	const halfWidth, cut = 9, 2
	x, z := halfWidth+offset, beltHalfDepth+offset
	// A cut that grows by this amount keeps the short sides parallel.
	c := cut + (2-math.Sqrt2)*offset
	return [beltCorners]b3.Vec3{
		{X: x, Y: height, Z: c - z}, {X: x, Y: height, Z: z - c},
		{X: x - c, Y: height, Z: z}, {X: c - x, Y: height, Z: z},
		{X: -x, Y: height, Z: z - c}, {X: -x, Y: height, Z: c - z},
		{X: c - x, Y: height, Z: -z}, {X: x - c, Y: height, Z: -z},
	}
}

// direction returns the direction of a side of the belt.
func (s *conveyorMesh) direction(side int) b3.Vec3 {
	return s.corners[(side+1)%beltCorners].Sub(s.corners[side]).Normalize()
}

func (s *conveyorMesh) Render() {
	s.Base.Render()
	for i := range beltCorners {
		middle := s.corners[i].Add(s.corners[(i+1)%beltCorners]).Mul(0.5)
		s.DrawArrow(middle, s.direction(i), b3.ColorBlueViolet)
	}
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

	s.addPool(poolHalfWidth, poolHeight)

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
	s.drawWater(poolHalfWidth, s.level)
}

// addPool makes a floor with its top at y = 0 and four walls.
func (b *Base) addPool(halfWidth, height float32) {
	const thick = 0.25
	outer, halfHeight := halfWidth+thick, 0.5*height
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	pool := b3.CreateBody(b.World, &bodyDef)
	b.Context.Ground = b3.CreateHullShape(pool, &shapeDef, b3.MakeOffsetBoxHull(outer, thick, outer, b3.Vec3{Y: -thick}))
	for _, side := range []float32{-outer, outer} {
		b3.CreateHullShape(pool, &shapeDef, b3.MakeOffsetBoxHull(thick, halfHeight, outer, b3.Vec3{X: side, Y: halfHeight}))
		b3.CreateHullShape(pool, &shapeDef, b3.MakeOffsetBoxHull(outer, halfHeight, thick, b3.Vec3{Y: halfHeight, Z: side}))
	}
}

// drawWater marks the surface of the water with a grid.
func (b *Base) drawWater(halfWidth int, level float32) {
	end := float32(halfWidth)
	for i := -halfWidth; i <= halfWidth; i++ {
		at := float32(i)
		b.DrawLine(b3.Vec3{X: at, Y: level, Z: -end}, b3.Vec3{X: at, Y: level, Z: end}, b3.ColorDodgerBlue)
		b.DrawLine(b3.Vec3{X: -end, Y: level, Z: at}, b3.Vec3{X: end, Y: level, Z: at}, b3.ColorDodgerBlue)
	}
}

// shapeKind is a simple shape that the user can choose.
type shapeKind int

const (
	kindSphere shapeKind = iota
	kindCapsule
	kindBox
)

func (k shapeKind) String() string { return [...]string{"sphere", "capsule", "box"}[k] }

// kindSlider shows the choice of a shape.
func kindSlider(c Controls, kind *shapeKind) bool {
	value := int(*kind)
	if !c.IntSlider("Shape", &value, int(kindSphere), int(kindBox)) {
		return false
	}
	*kind = shapeKind(value)
	return true
}

type singleBuoyancy struct {
	Base
	shape b3.ShapeId
	kind  shapeKind
}

// newSingleBuoyancy starts one shape under water. The shape is half as dense as
// the water.
func newSingleBuoyancy(ctx *Context) Sample {
	s := &singleBuoyancy{Base: NewBase(ctx, View{Yaw: 20, Pitch: 15, Radius: 8}), kind: kindBox}
	s.addBody()
	return s
}

func (s *singleBuoyancy) addBody() {
	if s.shape.IsValid() {
		b3.DestroyBody(s.shape.GetBody())
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position.Y = b3.DynamicBody, -1
	shapeDef.Density = 1
	body := b3.CreateBody(s.World, &bodyDef)
	switch s.kind {
	case kindSphere:
		s.shape = b3.CreateSphereShape(body, &shapeDef, &b3.Sphere{Radius: 0.5})
	case kindCapsule:
		s.shape = b3.CreateCapsuleShape(body, &shapeDef, &b3.Capsule{Center1: b3.Vec3{X: -0.5}, Center2: b3.Vec3{X: 0.5}, Radius: 0.3})
	case kindBox:
		s.shape = b3.CreateHullShape(body, &shapeDef, b3.MakeBoxHull(0.8, 0.3, 0.5))
	}
}

func (s *singleBuoyancy) Panel(c Controls) {
	if kindSlider(c, &s.kind) {
		s.addBody()
	}
}

func (s *singleBuoyancy) Step() {
	water := b3.Water{Normal: b3.Vec3AxisY(), Density: 2, LinearDrag: 1, AngularDrag: 1}
	s.shape.ApplyBuoyancy(&water, false)
	s.Base.Step()
}

func (s *singleBuoyancy) Render() {
	s.Print("shape: %s", s.kind)
	s.Base.Render()
	s.drawWater(5, 0)
}
