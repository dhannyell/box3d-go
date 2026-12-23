package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Benchmark", "Large Pyramid", newLargePyramid)
	register("Benchmark", "Many Pyramids", newManyPyramids)
	register("Benchmark", "Joint Grid", newJointGrid)
	register("Benchmark", "Candy Cups", newCandyCups)
	register("Benchmark", "Convex Pile", newConvexPile)
	register("Benchmark", "Junkyard", newJunkyard)
	register("Benchmark", "Washer", newWasher)
	register("Benchmark", "Spinner", newSpinner)
	register("Benchmark", "Rain", newRain)
	register("Benchmark", "Chains", newWindChains)
	register("Benchmark", "Sensor", newSensorGrid)
	register("Benchmark", "Explosion", newExplosionField)
	register("Benchmark", "Destruction", newDestruction)
}

// sizeRange is a slider for the size of a scene. The high end is the size of
// the C benchmark. A browser starts with a smaller size.
type sizeRange struct {
	label              string
	low, browser, high int

	// far is the view for the high end, if it does not fit in the first view.
	far View
}

// benchmark is a scene with many bodies. The slider builds it again.
type benchmark struct {
	Base
	sizes  sizeRange
	size   int
	bodies []b3.BodyId
	build  func()
}

func newBenchmark(ctx *Context, view View, sizes sizeRange) benchmark {
	if ctx.FullSize && sizes.far != (View{}) {
		view = sizes.far
	}
	return benchmark{Base: NewBase(ctx, view), sizes: sizes, size: pick(ctx, sizes.browser, sizes.high)}
}

func (s *benchmark) rebuild() {
	s.bodies = destroyBodies(s.bodies)
	s.build()
}

// add creates a body that goes away when the scene changes.
func (s *benchmark) add(def *b3.BodyDef) b3.BodyId {
	body := b3.CreateBody(s.World, def)
	s.bodies = append(s.bodies, body)
	return body
}

func (s *benchmark) Panel(c Controls) {
	changed := c.IntSlider(s.sizes.label, &s.size, s.sizes.low, s.sizes.high)
	if c.Button("Reset") || changed {
		s.rebuild()
	}
}

func (s *benchmark) Render() {
	s.Base.Render()
	counters := s.World.GetCounters()
	s.Print("bodies: %d, contacts: %d, joints: %d", counters.BodyCount, counters.ContactCount, counters.JointCount)
	s.Print("step: %.2f ms", s.World.GetProfile().Step)
}

// addPyramid makes a pyramid of cubes with its lower left corner at a place.
func (s *benchmark) addPyramid(corner b3.Pos, base int, shapeDef *b3.ShapeDef) {
	const half = 0.5
	cube := b3.MakeCubeHull(half)
	bodyDef := b3.DefaultBodyDef()
	bodyDef.Type = b3.DynamicBody
	for row := range base {
		for column := range base - row {
			bodyDef.Position = corner.Add(b3.Vec3{X: half*float32(row+1) + float32(column), Y: half + float32(row)})
			b3.CreateHullShape(s.add(&bodyDef), shapeDef, cube)
		}
	}
}

type largePyramid struct{ benchmark }

func newLargePyramid(ctx *Context) Sample {
	view := View{Yaw: 40, Pitch: 10, Radius: 60, Pivot: b3.Vec3{Y: 15}}
	s := &largePyramid{newBenchmark(ctx, view, sizeRange{label: "Base", low: 10, browser: 40, high: 100, far: View{Yaw: 40, Pitch: 10, Radius: 130, Pivot: b3.Vec3{Y: 40}}})}
	s.AddGround(400)
	s.build = func() {
		shapeDef := b3.DefaultShapeDef()
		shapeDef.Density = 100
		s.addPyramid(b3.Vec3{X: -0.5 * float32(s.size)}, s.size, &shapeDef)
	}
	s.rebuild()
	return s
}

type manyPyramids struct{ benchmark }

// newManyPyramids makes pyramids that do not touch. Each one can sleep and can
// run on another worker.
func newManyPyramids(ctx *Context) Sample {
	view := View{Yaw: -10, Pitch: 25, Radius: 80, Pivot: b3.Vec3{Y: 3}}
	s := &manyPyramids{newBenchmark(ctx, view, sizeRange{label: "Rows", low: 2, browser: 5, high: 14, far: View{Yaw: -10, Pitch: 25, Radius: 160, Pivot: b3.Vec3{Y: 3}}})}
	s.AddGround(100)
	s.build = func() {
		const base, spacing = 10, 11
		shapeDef := b3.DefaultShapeDef()
		start := -0.5 * spacing * float32(s.size)
		for row := range s.size {
			for column := range s.size {
				corner := b3.Vec3{X: start + spacing*float32(column), Z: start + spacing*(float32(row)+0.5)}
				s.addPyramid(corner, base, &shapeDef)
			}
		}
	}
	s.rebuild()
	return s
}

type jointGrid struct{ benchmark }

// newJointGrid hangs a cloth of balls from its top row. The balls do not touch
// each other, so only the joints work.
func newJointGrid(ctx *Context) Sample {
	view := View{Yaw: -25, Pitch: 10, Radius: 70, Pivot: b3.Vec3{Y: -18}}
	s := &jointGrid{newBenchmark(ctx, view, sizeRange{label: "Balls per side", low: 10, browser: 40, high: 100, far: View{Yaw: -25, Pitch: 10, Radius: 140, Pivot: b3.Vec3{Y: -45}}})}
	s.build = func() {
		const clothBit = 2
		bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
		bodyDef.EnableSleep = false
		shapeDef.Filter.CategoryBits, shapeDef.Filter.MaskBits = clothBit, ^uint64(clothBit)
		ball := b3.Sphere{Radius: 0.4}
		connect := func(bodyA, bodyB b3.BodyId, half b3.Vec3) {
			jointDef := b3.DefaultSphericalJointDef()
			jointDef.BodyIdA, jointDef.BodyIdB = bodyA, bodyB
			jointDef.LocalFrameA.P, jointDef.LocalFrameB.P = half, half.Mul(-1)
			b3.CreateSphericalJoint(s.World, &jointDef)
		}
		for column := range s.size {
			for row := range s.size {
				bodyDef.Type = b3.DynamicBody
				if row == 0 {
					bodyDef.Type = b3.StaticBody
				}
				bodyDef.Position = b3.Vec3{X: float32(column) - 0.5*float32(s.size), Y: -float32(row)}
				body := s.add(&bodyDef)
				b3.CreateSphereShape(body, &shapeDef, &ball)
				last := len(s.bodies) - 1
				if row > 0 {
					connect(s.bodies[last-1], body, b3.Vec3{Y: -0.5})
				}
				if column > 0 {
					connect(s.bodies[last-s.size], body, b3.Vec3{X: 0.5})
				}
			}
		}
	}
	s.rebuild()
	return s
}

type candyCups struct{ benchmark }

// newCandyCups stacks cups with eight sides.
func newCandyCups(ctx *Context) Sample {
	view := View{Yaw: 45, Pitch: 20, Radius: 45, Pivot: b3.Vec3{Y: 3}}
	s := &candyCups{newBenchmark(ctx, view, sizeRange{label: "Cups per side", low: 2, browser: 8, high: 16, far: View{Yaw: 45, Pitch: 20, Radius: 70, Pivot: b3.Vec3{Y: 6}}})}
	s.AddGround(60)
	const sides, bottomRadius, topRadius, height, spacing = 8, 0.6, 0.95, 1, 2.5
	points := make([]b3.Vec3, 0, 2*sides)
	for i := range sides {
		around := b3.ComputeCosSin(2 * b3.Pi * float32(i) / sides)
		points = append(points,
			b3.Vec3{X: bottomRadius * around.Cosine, Z: bottomRadius * around.Sine},
			b3.Vec3{X: topRadius * around.Cosine, Y: height, Z: topRadius * around.Sine})
	}
	cup := mustHull(points)
	s.build = func() {
		bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
		bodyDef.Type = b3.DynamicBody
		start := -0.5 * spacing * float32(s.size-1)
		for layer := range s.size {
			for i := range s.size {
				for j := range s.size {
					bodyDef.Position = b3.Vec3{X: start + spacing*float32(i), Y: height * float32(layer), Z: start + spacing*float32(j)}
					b3.CreateHullShape(s.add(&bodyDef), &shapeDef, cup)
				}
			}
		}
	}
	s.rebuild()
	return s
}

type convexPile struct{ benchmark }

// newConvexPile drops towers of stones with many faces.
func newConvexPile(ctx *Context) Sample {
	view := View{Yaw: 45, Pitch: 20, Radius: 90, Pivot: b3.Vec3{Y: 15}}
	s := &convexPile{newBenchmark(ctx, view, sizeRange{label: "Layers", low: 1, browser: 8, high: 80, far: View{Yaw: 45, Pitch: 20, Radius: 200, Pivot: b3.Vec3{Y: 40}}})}
	s.AddGround(250)
	const pointCount, radius, side = 32, 2, 8
	random := xorShift(1)
	points := make([]b3.Vec3, pointCount)
	for i := range points {
		points[i] = random.vector(-1, 1).Normalize().Mul(radius)
	}
	stone := mustHull(points)
	s.build = func() {
		bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
		bodyDef.Type = b3.DynamicBody
		for layer := range s.size {
			for i := range side {
				for j := range side {
					bodyDef.Position = b3.Vec3{X: 2 * radius * float32(i-side/2), Y: radius * float32(2*layer+1), Z: 2 * radius * float32(j-side/2)}
					b3.CreateHullShape(s.add(&bodyDef), &shapeDef, stone)
				}
			}
		}
	}
	s.rebuild()
	return s
}

const (
	pusherOrbit  = 35
	pusherHeight = 24
)

type junkyard struct {
	benchmark
	pusher b3.BodyId
	angle  float32
}

// newJunkyard has a pusher that goes in a circle through a yard of rocks.
func newJunkyard(ctx *Context) Sample {
	view := View{Yaw: 45, Pitch: 35, Radius: 125}
	s := &junkyard{benchmark: newBenchmark(ctx, view, sizeRange{label: "Layers", low: 1, browser: 2, high: 24, far: View{Yaw: 45, Pitch: 30, Radius: 230, Pivot: b3.Vec3{Y: 40}}})}
	s.AddGround(120)
	const wall, wallHeight, wallThickness = 50, 8, 1
	for _, side := range []float32{-wall, wall} {
		s.addStaticHull(b3.Transform{P: b3.Vec3{X: side, Y: wallHeight}, Q: b3.QuatIdentity()}, b3.MakeBoxHull(wallThickness, wallHeight, wall))
		s.addStaticHull(b3.Transform{P: b3.Vec3{Y: wallHeight, Z: side}, Q: b3.QuatIdentity()}, b3.MakeBoxHull(wall, wallHeight, wallThickness))
	}

	pusherDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	pusherDef.Type = b3.KinematicBody
	pusherDef.Position.X = pusherOrbit
	s.pusher = b3.CreateBody(s.World, &pusherDef)
	b3.CreateHullShape(s.pusher, &shapeDef, mustCylinder(pusherHeight, 4, 0, 16))

	rock, err := b3.CreateRock(1.5)
	if err != nil {
		panic(err)
	}
	s.build = func() {
		const side, spacing = 21, 4
		bodyDef := b3.DefaultBodyDef()
		bodyDef.Type = b3.DynamicBody
		for layer := range s.size {
			for i := range side {
				for j := range side {
					bodyDef.Position = b3.Vec3{X: spacing * float32(i-side/2), Y: pusherHeight + 1 + spacing*float32(layer), Z: spacing * float32(j-side/2)}
					b3.CreateHullShape(s.add(&bodyDef), &shapeDef, rock)
				}
			}
		}
	}
	s.rebuild()
	return s
}

func (s *junkyard) Step() {
	const degreesPerSecond = -6
	if hertz := s.Context.Settings.Hertz; hertz > 0 {
		s.angle += degreesPerSecond * degToRad / hertz
		around := b3.ComputeCosSin(s.angle)
		target := poseAt(b3.Vec3{X: pusherOrbit * around.Cosine, Z: pusherOrbit * around.Sine})
		s.pusher.SetTargetTransform(target, 1/hertz, false)
	}
	s.benchmark.Step()
}

type washer struct{ benchmark }

// newWasher turns a drum with four paddles and many small cubes in it.
func newWasher(ctx *Context) Sample {
	const center = 21
	view := View{Yaw: 15, Pitch: 20, Radius: 60, Pivot: b3.Vec3{Y: center}}
	s := &washer{newBenchmark(ctx, view, sizeRange{label: "Cubes per side", low: 4, browser: 10, high: 20})}
	s.AddGround(60)

	drumDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	drumDef.Type = b3.KinematicBody
	drumDef.Position.Y = center
	drumDef.AngularVelocity.Z = 25 * degToRad
	drum := b3.CreateBody(s.World, &drumDef)
	const parts, partsPerPaddle, halfDepth = 36, 9, 10
	const paddleRadius, innerRadius, outerRadius = 14, 16, 18
	const partAngle, overlap = 2 * b3.Pi / parts, 0.1
	for i := range parts {
		start, end := partAngle*float32(i), partAngle*float32(i+1)
		wall := drumPart(start-overlap*partAngle, end+overlap*partAngle, innerRadius, outerRadius, halfDepth)
		b3.CreateHullShape(drum, &shapeDef, wall)
		if i%partsPerPaddle == 0 {
			b3.CreateHullShape(drum, &shapeDef, drumPart(start, end, paddleRadius, innerRadius, halfDepth))
		}
	}

	s.build = func() {
		const half, spacing = 0.2, 0.8
		cube := b3.MakeCubeHull(half)
		bodyDef := b3.DefaultBodyDef()
		bodyDef.Type = b3.DynamicBody
		start := -0.5 * spacing * float32(s.size)
		for i := range s.size {
			for j := range s.size {
				for k := range s.size {
					bodyDef.Position = b3.Vec3{X: start + spacing*float32(i), Y: center + start + spacing*float32(j), Z: start + spacing*float32(k)}
					b3.CreateHullShape(s.add(&bodyDef), &shapeDef, cube)
				}
			}
		}
	}
	s.rebuild()
	return s
}

// drumPart makes a slice of a ring around the Z axis.
func drumPart(startAngle, endAngle, innerRadius, outerRadius, halfDepth float32) *b3.HullData {
	points := make([]b3.Vec3, 0, 8)
	for _, angle := range []float32{startAngle, endAngle} {
		around := b3.ComputeCosSin(angle)
		for _, radius := range []float32{innerRadius, outerRadius} {
			for _, z := range []float32{-halfDepth, halfDepth} {
				points = append(points, b3.Vec3{X: radius * around.Cosine, Y: radius * around.Sine, Z: z})
			}
		}
	}
	return mustHull(points)
}

type spinner struct{ benchmark }

// newSpinner turns a paddle in a closed drum full of balls. A mesh makes the
// drum. All balls touch, so they are one large group for the solver.
func newSpinner(ctx *Context) Sample {
	const radius, halfDepth = 12, 1
	view := View{Pitch: 12, Radius: 45, Pivot: b3.Vec3{Y: radius}}
	s := &spinner{newBenchmark(ctx, view, sizeRange{label: "Balls", low: 100, browser: 500, high: 1500})}

	drumDef, drumShapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	drumShapeDef.BaseMaterial.Friction = 0.1
	drum := b3.CreateBody(s.World, &drumDef)
	b3.CreateMeshShape(drum, &drumShapeDef, makeClosedDrum(radius, halfDepth), b3.Vec3{X: 1, Y: 1, Z: 1})

	const halfLength = radius / 2
	paddleDef, paddleShapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	paddleDef.Type = b3.DynamicBody
	paddleDef.Position.Y = halfLength
	paddleDef.EnableSleep = false
	paddleShapeDef.BaseMaterial.Friction = 0
	paddle := b3.CreateBody(s.World, &paddleDef)
	b3.CreateHullShape(paddle, &paddleShapeDef, b3.MakeBoxHull(0.3, halfLength+0.1, halfDepth+0.1))
	motorDef := b3.DefaultRevoluteJointDef()
	motorDef.BodyIdA, motorDef.BodyIdB = drum, paddle
	motorDef.LocalFrameA.P.Y = halfLength
	motorDef.EnableMotor, motorDef.MotorSpeed, motorDef.MaxMotorTorque = true, 8, math.MaxFloat32
	b3.CreateRevoluteJoint(s.World, &motorDef)

	s.build = func() {
		const ballRadius, spacing, firstY = 0.2, 0.55, 2
		ballDef, ballShapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
		ballDef.Type = b3.DynamicBody
		ballShapeDef.Density = 0.25
		ballShapeDef.BaseMaterial.Friction, ballShapeDef.BaseMaterial.Restitution = 0.1, 0.1
		// The lowest row must fit in the narrow part of the drum.
		const below = radius - firstY
		limitX := float32(math.Sqrt(radius*radius-below*below)) - 2*spacing
		const limitZ = halfDepth - 2*ballRadius
		position := b3.Vec3{X: -limitX, Y: firstY, Z: -limitZ}
		for range s.size {
			ballDef.Position = position
			b3.CreateSphereShape(s.add(&ballDef), &ballShapeDef, &b3.Sphere{Radius: ballRadius})
			if position.Z += spacing; position.Z > limitZ {
				position.X, position.Z = position.X+spacing, -limitZ
			}
			if position.X > limitX {
				position.X, position.Y = -limitX, position.Y+spacing
			}
		}
	}
	s.rebuild()
	return s
}

// makeClosedDrum makes a drum that stands on the origin. All triangles look at
// the inside, so they hold what is in it.
func makeClosedDrum(radius, halfDepth float32) *b3.MeshData {
	const segments = 90
	def := b3.MeshDef{IdentifyEdges: true}
	for i := range segments {
		around := b3.ComputeCosSin(2 * b3.Pi * float32(i) / segments)
		x, y := radius*around.Cosine, radius*around.Sine+radius
		def.Vertices = append(def.Vertices, b3.Vec3{X: x, Y: y, Z: -halfDepth}, b3.Vec3{X: x, Y: y, Z: halfDepth})
	}
	const backCenter, frontCenter = 2 * segments, 2*segments + 1
	def.Vertices = append(def.Vertices, b3.Vec3{Y: radius, Z: -halfDepth}, b3.Vec3{Y: radius, Z: halfDepth})
	for i := range int32(segments) {
		back, front := 2*i, 2*i+1
		nextBack := 2 * ((i + 1) % segments)
		nextFront := nextBack + 1
		def.Indices = append(def.Indices,
			back, front, nextFront,
			back, nextFront, nextBack,
			backCenter, back, nextBack,
			frontCenter, nextFront, front)
	}
	return mustMesh(b3.CreateMesh(&def))
}
