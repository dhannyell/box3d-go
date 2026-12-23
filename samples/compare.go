package samples

import (
	b3 "github.com/dhannyell/box3d-go"
)

// CompareScene is a benchmark scene that the Box3D reference also has. Both
// build it from the same numbers, so that they do the same work and end with
// the same bits.
type CompareScene struct {
	Name     string
	Steps    int
	Capacity b3.Capacity
	// Build adds the bodies to an empty world. The function that it returns runs
	// before each step, and can be nil.
	Build func(world b3.WorldId) func(step int)
}

// CompareScenes has the names, the sizes and the step counts of the benchmark
// application of Box3D. The products are inside float32, so that no computer
// joins a product and a sum in one operation with other bits.
var CompareScenes = []CompareScene{
	{Name: "large_pyramid", Steps: 200, Build: compareLargePyramid},
	{Name: "many_pyramids", Steps: 100, Build: compareManyPyramids},
	{Name: "joint_grid", Steps: 100, Build: compareJointGrid},
	{Name: "rain", Steps: 400, Build: compareRain},
	{
		Name: "convex_pile", Steps: 500, Build: compareConvexPile,
		Capacity: b3.Capacity{DynamicShapeCount: 5120, DynamicBodyCount: 5120, ContactCount: 64 * 1024},
	},
	{
		Name: "washer", Steps: 1000, Build: compareWasher,
		Capacity: b3.Capacity{
			StaticShapeCount: 16, StaticBodyCount: 16,
			DynamicShapeCount: 10000, DynamicBodyCount: 10000, ContactCount: 60000,
		},
	},
	{Name: "mesh_drop", Steps: 170, Build: compareMeshDrop},
}

func compareGround(world b3.WorldId, halfWidth float32) {
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position.Y = -1
	b3.CreateHullShape(b3.CreateBody(world, &bodyDef), &shapeDef, b3.MakeBoxHull(halfWidth, 1, halfWidth))
}

// comparePyramid adds a wall of cubes. Each row has one cube less than the row
// below it.
func comparePyramid(world b3.WorldId, base int, offsetX, z float32, enableSleep bool) {
	const half = 0.5
	cube := b3.MakeBoxHull(half, half, half)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.EnableSleep = enableSleep
	shapeDef.Density = 100
	for row := range base {
		for column := range base - row {
			x := float32(half*float32(row+1)) + float32(column) + offsetX
			bodyDef.Position = b3.Vec3{X: x, Y: half + float32(row), Z: z}
			b3.CreateHullShape(b3.CreateBody(world, &bodyDef), &shapeDef, cube)
		}
	}
}

func compareLargePyramid(world b3.WorldId) func(int) {
	const base = 100
	world.EnableSleeping(false)
	compareGround(world, 400)
	comparePyramid(world, base, -0.5*base, 0, true)
	return nil
}

func compareManyPyramids(world b3.WorldId) func(int) {
	const side, base = 14, 10
	const spacing = base + 1
	const groundHalfWidth float32 = 0.5 * side * spacing
	compareGround(world, groundHalfWidth)
	z := 1 - groundHalfWidth
	for range side {
		for column := range side {
			center := 1 - groundHalfWidth + float32(spacing*column)
			comparePyramid(world, base, center-0.5, z, false)
		}
		z += 2 * (groundHalfWidth - 1) / (side - 1)
	}
	return nil
}

func compareJointGrid(world b3.WorldId) func(int) {
	const side = 100
	const clothBit = 2
	world.EnableSleeping(false)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.EnableSleep = false
	shapeDef.Filter.CategoryBits, shapeDef.Filter.MaskBits = clothBit, ^uint64(clothBit)
	ball := b3.Sphere{Radius: 0.4}
	bodies := make([]b3.BodyId, 0, side*side)
	connect := func(bodyA, bodyB b3.BodyId, half b3.Vec3) {
		jointDef := b3.DefaultSphericalJointDef()
		jointDef.BodyIdA, jointDef.BodyIdB = bodyA, bodyB
		jointDef.LocalFrameA.P, jointDef.LocalFrameB.P = half, half.Mul(-1)
		b3.CreateSphericalJoint(world, &jointDef)
	}
	for column := range side {
		for row := range side {
			bodyDef.Type = b3.DynamicBody
			if row == 0 {
				bodyDef.Type = b3.StaticBody
			}
			bodyDef.Position = b3.Vec3{X: float32(column), Y: -float32(row)}
			body := b3.CreateBody(world, &bodyDef)
			b3.CreateSphereShape(body, &shapeDef, &ball)
			if row > 0 {
				connect(bodies[len(bodies)-1], body, b3.Vec3{Y: -0.5})
			}
			if column > 0 {
				connect(bodies[len(bodies)-side], body, b3.Vec3{X: 0.5})
			}
			bodies = append(bodies, body)
		}
	}
	return nil
}

// compareRain drops columns of ragdolls. When all columns are full, it replaces
// the oldest one.
func compareRain(world b3.WorldId) func(int) {
	const side = 10
	const firstCenter = 0.5 * rainTileSize * (1 - side)
	floor, ring := makeRagdollTile(rainTileSize)
	center := func(i int) float32 { return firstCenter + float32(rainTileSize*i) }
	shapeDef := b3.DefaultShapeDef()
	one := b3.Vec3{X: 1, Y: 1, Z: 1}
	for i := range side {
		for j := range side {
			bodyDef := b3.DefaultBodyDef()
			bodyDef.Position = b3.Vec3{X: center(i), Z: center(j)}
			tile := b3.CreateBody(world, &bodyDef)
			b3.CreateMeshShape(tile, &shapeDef, floor, one)
			b3.CreateMeshShape(tile, &shapeDef, ring, one)
		}
	}
	// The reference tests the bits of the step, so the drops are 16 or 32 steps
	// apart.
	const delayBits = 0x2F
	var groups [side][side][rainGroupSize]*human
	next := 0
	return func(step int) {
		if step&delayBits != 0 {
			return
		}
		column := next % side
		next++
		for row := range side {
			group := &groups[column][row]
			if group[0] != nil {
				for _, h := range group {
					h.destroy()
				}
			}
			position := b3.Vec3{X: center(column), Y: rainDropHeight, Z: center(row)}
			for i := range group {
				group[i] = newHuman(world, humanDef{
					position: position, frictionTorque: 5, hertz: 1, dampingRatio: 0.7,
					group: row*side + column,
				})
				position.X += 0.75
			}
		}
	}
}

func compareConvexPile(world b3.WorldId) func(int) {
	const side, layers = 8, 80
	const radius = 2
	compareGround(world, 250)
	stone, err := b3.CreateComplexHull(radius)
	if err != nil {
		panic(err)
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	for layer := range layers {
		for z := range side {
			for x := range side {
				bodyDef.Position = b3.Vec3{
					X: float32(2 * radius * (x - side/2)),
					Y: float32(radius * (2*layer + 1)),
					Z: float32(2 * radius * (z - side/2)),
				}
				b3.CreateHullShape(b3.CreateBody(world, &bodyDef), &shapeDef, stone)
			}
		}
	}
	return nil
}

func compareWasher(world b3.WorldId) func(int) {
	const center = 21
	compareGround(world, 60)
	compareDrum(world, center)

	const side = 20
	half := float32(0.2)
	spacing := 4 * half
	start := -2 * half * side
	cube := b3.MakeBoxHull(half, half, half)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	x := start
	for range side {
		y := start + center
		for range side {
			z := start
			for range side {
				bodyDef.Position = b3.Vec3{X: x, Y: y, Z: z}
				b3.CreateHullShape(b3.CreateBody(world, &bodyDef), &shapeDef, cube)
				z += spacing
			}
			y += spacing
		}
		x += spacing
	}
	return nil
}

// compareDrum adds a drum with four paddles that turns around the Z axis.
func compareDrum(world b3.WorldId, height float32) {
	const degreesPerSecond = 25
	const parts, partsPerPaddle, halfDepth = 36, 9, 10
	const paddleRadius, innerRadius, outerRadius = 14, 16, 18
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.KinematicBody
	bodyDef.Position.Y = height
	bodyDef.AngularVelocity.Z = float32(b3.Pi) / 180 * degreesPerSecond
	bodyDef.LinearVelocity = b3.Vec3{X: 0.001, Y: -0.002}
	drum := b3.CreateBody(world, &bodyDef)

	addPart := func(from, to b3.Vec3, inner, outer float32) {
		points := make([]b3.Vec3, 0, 8)
		for _, z := range []float32{-halfDepth, halfDepth} {
			end := b3.Vec3{Z: z}
			points = append(points,
				b3.MulAdd(end, inner, from), b3.MulAdd(end, outer, from),
				b3.MulAdd(end, inner, to), b3.MulAdd(end, outer, to))
		}
		hull, err := b3.CreateHull(points, len(points))
		if err != nil {
			panic(err)
		}
		b3.CreateHullShape(drum, &shapeDef, hull)
	}

	partAngle := float32(b3.Pi) / (parts / 2)
	turn := b3.MakeQuatFromAxisAngle(b3.Vec3{Z: 1}, partAngle)
	overlap := b3.MakeQuatFromAxisAngle(b3.Vec3{Z: 1}, 0.1*partAngle)
	first := b3.Vec3{X: 1}
	from := first
	for i := range parts {
		to := b3.RotateVector(turn, from)
		if i == parts-1 {
			to = first
		}
		addPart(b3.InvRotateVector(overlap, from), b3.RotateVector(overlap, to), innerRadius, outerRadius)
		if i%partsPerPaddle == 0 {
			addPart(from, to, paddleRadius, innerRadius)
		}
		from = to
	}
}

func compareMeshDrop(world b3.WorldId) func(int) {
	const cells, side = 120, 100
	const firstCenter = 0.5 * (1 - side)
	const groundBit, boxBit = 1, 2
	hills := mustMesh(b3.CreateWaveMesh(cells, cells, 1, 0.5, 0.1, 0.2))
	hillsDef, hillsShapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	hillsShapeDef.Filter.CategoryBits = groundBit
	b3.CreateMeshShape(b3.CreateBody(world, &hillsDef), &hillsShapeDef, hills, b3.Vec3{X: 1, Y: 1, Z: 1})

	random := xorShift(3963634789)
	box := b3.MakeBoxHull(0.02, 0.2, 0.04)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	shapeDef.Filter.CategoryBits, shapeDef.Filter.MaskBits = boxBit, groundBit
	shapeDef.BaseMaterial.RollingResistance = 0.1
	for i := range side {
		for j := range side {
			bodyDef.LinearVelocity, bodyDef.AngularVelocity = random.vector(-1, 1), random.vector(-5, 5)
			bodyDef.Position = b3.Vec3{X: firstCenter + float32(i), Y: 5, Z: firstCenter + float32(j)}
			b3.CreateHullShape(b3.CreateBody(world, &bodyDef), &shapeDef, box)
		}
	}
	return nil
}
