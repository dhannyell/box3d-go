package samples

import (
	"time"

	b3 "github.com/dhannyell/box3d-go"
)

const (
	rainTileSize   = 15
	rainGroupSize  = 3
	rainDropHeight = 20
	rainDelay      = 48 // steps between two columns of groups
)

type rain struct {
	benchmark
	tiles  []b3.BodyId
	groups [][]*human
	column int
}

// newRain drops groups of ragdolls on a grid of tiles. When the grid is full,
// the oldest column goes away and falls again.
func newRain(ctx *Context) Sample {
	view := View{Yaw: 45, Pitch: 30, Radius: 60}
	s := &rain{benchmark: newBenchmark(ctx, view, sizeRange{label: "Tiles per side", low: 1, browser: 3, high: 10, far: View{Yaw: 45, Pitch: 30, Radius: 130}})}
	floor, ring := makeRagdollTile(rainTileSize)
	s.build = func() {
		s.tiles = destroyBodies(s.tiles)
		s.dropAll()
		s.groups, s.column = make([][]*human, s.size), 0
		shapeDef := b3.DefaultShapeDef()
		one := b3.Vec3{X: 1, Y: 1, Z: 1}
		for row := range s.size {
			for column := range s.size {
				bodyDef := b3.DefaultBodyDef()
				bodyDef.Position = s.tileCenter(row, column)
				tile := b3.CreateBody(s.World, &bodyDef)
				b3.CreateMeshShape(tile, &shapeDef, floor, one)
				b3.CreateMeshShape(tile, &shapeDef, ring, one)
				s.tiles = append(s.tiles, tile)
			}
		}
		s.fillColumn()
	}
	s.rebuild()
	return s
}

func (s *rain) tileCenter(row, column int) b3.Vec3 {
	center := 0.5 * float32(s.size-1)
	return b3.Vec3{X: rainTileSize * (float32(column) - center), Z: rainTileSize * (float32(row) - center)}
}

func (s *rain) dropAll() {
	for _, group := range s.groups {
		for _, h := range group {
			h.destroy()
		}
	}
}

// fillColumn replaces the ragdolls of one column of tiles.
func (s *rain) fillColumn() {
	const shoulderSpace = 0.75
	for _, h := range s.groups[s.column] {
		h.destroy()
	}
	s.groups[s.column] = nil
	for row := range s.size {
		position := s.tileCenter(row, s.column).Add(b3.Vec3{Y: rainDropHeight})
		for range rainGroupSize {
			h := newHuman(s.World, humanDef{
				position: position, frictionTorque: 5, hertz: 1, dampingRatio: 0.7,
				group: row*s.size + s.column + 1,
			})
			s.groups[s.column] = append(s.groups[s.column], h)
			position.X += shoulderSpace
		}
	}
	s.column = (s.column + 1) % s.size
}

func (s *rain) Step() {
	s.benchmark.Step()
	if s.StepCount%rainDelay == 0 {
		s.fillColumn()
	}
}

type windChains struct {
	benchmark
	lastLinks []b3.ShapeId
	random    xorShift
	gust      b3.Vec3
}

// newWindChains hangs short chains in a wind that changes a little each step.
func newWindChains(ctx *Context) Sample {
	view := View{Pitch: 15, Radius: 40, Pivot: b3.Vec3{Y: 3}}
	s := &windChains{benchmark: newBenchmark(ctx, view, sizeRange{label: "Chains per side", low: 2, browser: 10, high: 25, far: View{Pitch: 15, Radius: 70, Pivot: b3.Vec3{Y: 3}}}), random: 1}
	groundDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	waves := mustMesh(b3.CreateWaveMesh(80, 80, 1, 0.5, 0.05, 0.01))
	b3.CreateMeshShape(b3.CreateBody(s.World, &groundDef), &shapeDef, waves, b3.Vec3{X: 1, Y: 1, Z: 1})
	s.build = func() {
		s.lastLinks = s.lastLinks[:0]
		const spacing = 2
		start := -0.5 * spacing * float32(s.size-1)
		for i := range s.size {
			for j := range s.size {
				s.addChain(start+spacing*float32(i), start+spacing*float32(j))
			}
		}
	}
	s.rebuild()
	return s
}

func (s *windChains) addChain(x, z float32) {
	const links, halfLink, topHeight = 4, 0.25, 3.25
	link := b3.Capsule{Center1: b3.Vec3{Y: -halfLink}, Center2: b3.Vec3{Y: halfLink}, Radius: 0.125}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.EnableSleep = false
	jointDef := b3.DefaultSphericalJointDef()
	jointDef.LocalFrameA.P.Y, jointDef.LocalFrameB.P.Y = -halfLink, halfLink
	jointDef.EnableSpring, jointDef.Hertz, jointDef.DampingRatio = true, 1, 0.7
	jointDef.EnableMotor, jointDef.MaxMotorTorque = true, 1
	for i := range links {
		bodyDef.Position = b3.Vec3{X: x, Y: topHeight - 2*halfLink*float32(i), Z: z}
		if i > 0 {
			bodyDef.Type = b3.DynamicBody
		}
		body := s.add(&bodyDef)
		shape := b3.CreateCapsuleShape(body, &shapeDef, &link)
		if i > 0 {
			jointDef.BodyIdB = body
			b3.CreateSphericalJoint(s.World, &jointDef)
		}
		if i == links-1 {
			s.lastLinks = append(s.lastLinks, shape)
		}
		jointDef.BodyIdA = body
	}
}

func (s *windChains) Step() {
	const windSpeed, maxGust, gustChange, drag, lift = 20, 0.3, 0.05, 1, 1
	wind := b3.Vec3{X: 1}.Add(s.gust).Mul(windSpeed)
	for _, shape := range s.lastLinks {
		shape.ApplyWind(wind, drag, lift, false)
	}
	s.gust = s.gust.Mul(1 - gustChange).Add(s.random.vector(-maxGust, maxGust).Mul(gustChange))
	s.benchmark.Step()
}

const (
	sensorSpacing   = 5
	sensorStart     = 10
	sensorRowDelay  = 32 // steps between two rows of balls
	sensorFallSpeed = 5
)

// sensorRow is the user data of a sensor.
type sensorRow struct {
	destroysBalls bool // the row at the bottom
	ignoresBalls  bool // the pink row in the middle
}

type sensorGrid struct {
	benchmark
	random             xorShift
	maxBegin, maxEnd   int
	bottom, open, pink *sensorRow
}

// newSensorGrid lets rows of balls fall through a wall of sensors. A ball is
// green while a sensor sees it. The pink sensors see nothing, because of a
// custom filter. The sensors at the bottom destroy the balls.
func newSensorGrid(ctx *Context) Sample {
	view := View{Radius: 150, Pivot: b3.Vec3{Y: 55}}
	s := &sensorGrid{
		benchmark: newBenchmark(ctx, view, sizeRange{label: "Sensors per side", low: 4, browser: 20, high: 40, far: View{Radius: 250, Pivot: b3.Vec3{Y: 110}}}),
		random:    1,
		bottom:    &sensorRow{destroysBalls: true},
		open:      &sensorRow{},
		pink:      &sensorRow{ignoresBalls: true},
	}
	s.World.SetCustomFilterCallback(func(shapeA, shapeB b3.ShapeId) bool {
		for _, shape := range []b3.ShapeId{shapeA, shapeB} {
			if row, isSensor := shape.GetUserData().(*sensorRow); isSensor {
				return !row.ignoresBalls
			}
		}
		return true
	})
	s.build = func() {
		s.maxBegin, s.maxEnd = 0, 0
		s.addBottom()
		for row := range s.size {
			s.addSensorRow(row)
		}
	}
	s.rebuild()
	return s
}

func (s *sensorGrid) columnX(column int) float32 {
	return sensorSpacing * (float32(column) - 0.5*float32(s.size-1))
}

func (s *sensorGrid) addSensor(position b3.Pos, half float32, row *sensorRow, color b3.HexColor) {
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position = position
	shapeDef.IsSensor, shapeDef.EnableSensorEvents = true, true
	shapeDef.EnableCustomFiltering = row.ignoresBalls
	shapeDef.UserData = row
	shapeDef.BaseMaterial.CustomColor = color
	b3.CreateHullShape(s.add(&bodyDef), &shapeDef, b3.MakeCubeHull(half))
}

func (s *sensorGrid) addBottom() {
	const width, gapFactor = 3, 0.48
	// The bottom is wider than the wall, to catch each ball.
	count := s.size*sensorSpacing/width + 4
	for i := range count {
		x := width * (float32(i) - 0.5*float32(count-1))
		s.addSensor(b3.Vec3{X: x}, gapFactor*width, s.bottom, b3.ColorDimGray)
	}
}

func (s *sensorGrid) addSensorRow(row int) {
	kind, color := s.open, b3.HexColor(0)
	if row == s.size/2 {
		kind, color = s.pink, b3.ColorFuchsia
	}
	for column := range s.size {
		s.addSensor(b3.Vec3{X: s.columnX(column), Y: sensorStart + sensorSpacing*float32(row)}, 0.5, kind, color)
	}
}

func (s *sensorGrid) addBallRow() {
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.GravityScale = b3.DynamicBody, 0
	bodyDef.LinearVelocity.Y = -sensorFallSpeed
	shapeDef.EnableSensorEvents = true
	top := sensorStart + sensorSpacing*float32(s.size)
	for column := range s.size {
		// Different heights spread the events over some steps.
		bodyDef.Position = b3.Vec3{X: s.columnX(column), Y: top + s.random.between(-1, 1)}
		addBall(s.add(&bodyDef), &shapeDef)
	}
}

func (s *sensorGrid) Step() {
	s.benchmark.Step()
	events := s.World.GetSensorEvents()
	s.maxBegin, s.maxEnd = max(s.maxBegin, len(events.BeginEvents)), max(s.maxEnd, len(events.EndEvents))
	// Two sensors can see one ball in the same step, so collect the balls first.
	fallen := map[b3.BodyId]bool{}
	for _, event := range events.BeginEvents {
		if row, ok := event.SensorShapeId.GetUserData().(*sensorRow); ok && row.destroysBalls {
			fallen[event.VisitorShapeId.GetBody()] = true
		} else {
			paint(event.VisitorShapeId, b3.ColorLime)
		}
	}
	for _, event := range events.EndEvents {
		if event.VisitorShapeId.IsValid() {
			paint(event.VisitorShapeId, 0)
		}
	}
	kept := s.bodies[:0]
	for _, body := range s.bodies {
		if fallen[body] {
			b3.DestroyBody(body)
		} else {
			kept = append(kept, body)
		}
	}
	s.bodies = kept
	if s.StepCount%sensorRowDelay == 0 {
		s.addBallRow()
	}
}

func paint(shape b3.ShapeId, color b3.HexColor) {
	material := shape.GetSurfaceMaterial()
	material.CustomColor = color
	shape.SetSurfaceMaterial(material)
}

func (s *sensorGrid) Render() {
	s.benchmark.Render()
	s.Print("most events in a step: %d begin, %d end", s.maxBegin, s.maxEnd)
}

type explosionField struct {
	benchmark
	explosion b3.ExplosionDef
}

// newExplosionField blows up a field of flat cylinders from below.
func newExplosionField(ctx *Context) Sample {
	view := View{Yaw: 45, Pitch: 20, Radius: 30}
	s := &explosionField{
		benchmark: newBenchmark(ctx, view, sizeRange{label: "Cylinders per side", low: 5, browser: 17, high: 33}),
		explosion: b3.DefaultExplosionDef(),
	}
	s.explosion.Position.Y, s.explosion.Radius, s.explosion.ImpulsePerArea = -4, 16, 1000
	const half, wallHeight, wallThickness = 20, 1, 0.1
	s.addGrid(b3.TransformIdentity(), 2*half, 1, 1)
	for _, side := range []float32{-half, half} {
		s.addStaticHull(b3.Transform{P: b3.Vec3{Y: wallHeight, Z: side}, Q: b3.QuatIdentity()}, b3.MakeBoxHull(half, wallHeight, wallThickness))
		s.addStaticHull(b3.Transform{P: b3.Vec3{X: side, Y: wallHeight}, Q: b3.QuatIdentity()}, b3.MakeBoxHull(wallThickness, wallHeight, half))
	}
	// With an odd number of sides, two cylinders never have parallel faces.
	cylinder := mustCylinder(0.5, 0.2, 0, 15)
	s.build = func() {
		bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
		bodyDef.Type = b3.DynamicBody
		shapeDef.ExplosionScale = 2
		center := 0.5 * float32(s.size-1)
		for i := range s.size {
			for j := range s.size {
				bodyDef.Position = b3.Vec3{X: float32(i) - center, Z: float32(j) - center}
				b3.CreateHullShape(s.add(&bodyDef), &shapeDef, cylinder)
			}
		}
	}
	s.rebuild()
	return s
}

func (s *explosionField) Panel(c Controls) {
	s.benchmark.Panel(c)
	c.Slider("Magnitude", &s.explosion.ImpulsePerArea, 0, 2000)
	if c.Button("Explode") {
		s.World.Explode(&s.explosion)
	}
}

type destruction struct {
	benchmark
	random    xorShift
	explosion b3.ExplosionDef

	destroyTime, spawnTime time.Duration
}

// newDestruction makes a block of small cubes and blows it up. After some
// time, a new block takes its place.
func newDestruction(ctx *Context) Sample {
	const half = 2.5 // half the width of the block
	view := View{Pitch: 40, Radius: 30}
	s := &destruction{
		benchmark: newBenchmark(ctx, view, sizeRange{label: "Cubes per side", low: 4, browser: 10, high: 20}),
		random:    1,
		explosion: b3.DefaultExplosionDef(),
	}
	s.explosion.Position.Y = 2 * half
	s.explosion.Radius, s.explosion.Falloff, s.explosion.ImpulsePerArea = half, half/2, 1000
	s.addGrid(b3.TransformIdentity(), 40, 1, 1)
	s.build = func() {
		start := time.Now()
		cell := half / float32(s.size)
		cube := b3.MakeCubeHull(0.8 * cell)
		bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
		bodyDef.Type = b3.DynamicBody
		center := float32(s.size - 1)
		for i := range s.size {
			for j := range s.size {
				for k := range s.size {
					if s.random.between(0, 1) < 0.5 {
						continue // half of the cubes are missing
					}
					bodyDef.Position = b3.Vec3{X: (2*float32(i) - center) * cell, Y: (2*float32(j) + 1) * cell, Z: (2*float32(k) - center) * cell}
					b3.CreateHullShape(s.add(&bodyDef), &shapeDef, cube)
				}
			}
		}
		s.World.Explode(&s.explosion)
		s.spawnTime = time.Since(start)
	}
	s.build()
	return s
}

func (s *destruction) Render() {
	s.benchmark.Render()
	s.Print("spawn: %.2f ms, destroy: %.2f ms", 1000*s.spawnTime.Seconds(), 1000*s.destroyTime.Seconds())
	// The impulse is full in the first sphere and falls to zero at the second.
	s.DrawSphere(s.explosion.Position, s.explosion.Radius, b3.ColorAqua)
	s.DrawSphere(s.explosion.Position, s.explosion.Radius+s.explosion.Falloff, b3.ColorCornsilk)
}

func (s *destruction) Step() {
	const stepsPerBlock = 140
	s.benchmark.Step()
	if s.StepCount%stepsPerBlock == 0 {
		start := time.Now()
		s.bodies = destroyBodies(s.bodies)
		s.destroyTime = time.Since(start)
		s.build()
	}
}
