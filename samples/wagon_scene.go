package samples

import (
	"math"
	"math/rand/v2"

	b3 "github.com/dhannyell/box3d-go"
)

func init() { register("Vehicle", "Wagon", newWagonScene) }

// wagonScene is a horse and a wagon on a ground with slopes, rocks, logs, waves
// and trees.
type wagonScene struct {
	Base
	wagon  *wagon
	tuning wagonTuning
	gait   gait
	follow bool
}

func newWagonScene(ctx *Context) Sample {
	s := &wagonScene{
		Base:   NewBase(ctx, View{Yaw: 20, Pitch: 20, Radius: 12, Pivot: b3.Vec3{Y: 1}}),
		tuning: defaultWagonTuning(), gait: gaitHalt, follow: true,
	}
	s.AddGround(200)
	s.addSlopes()
	s.addStaticHull(b3.Transform{P: b3.Vec3{X: 15, Y: 0.05, Z: -15}, Q: b3.QuatIdentity()}, b3.MakeBoxHull(10, 0.05, 6))
	random := rand.New(rand.NewPCG(1, 2))
	s.addRocks(random)
	s.addCrates()
	s.addWaves(random)
	s.addLogs(random)
	s.addTrees(random)
	s.wagon = newWagon(s.World, b3.Vec3{Y: 0.1}, b3.QuatIdentity(), s.tuning)
	return s
}

// addSlopes makes five hills with a flat top, from 10 percent to 45 degrees.
func (s *wagonScene) addSlopes() {
	const height, halfWidth, halfDepth, top, start, firstZ, spacing = 4, 6, 0.5, 20, 25, 20, 14
	for i, angle := range []float32{atan2(0.1, 1), 15 * degToRad, 25 * degToRad, 35 * degToRad, 45 * degToRad} {
		run, z := height/tan(angle), float32(firstZ+spacing*i)
		slab := b3.MakeBoxHull(0.5*sqrt(run*run+height*height), halfDepth, halfWidth)
		// The top face of a slab goes from the ground to the flat top.
		slope := func(x, angle float32) {
			up := b3.Vec3{X: -sin(angle), Y: cos(angle)}
			s.addStaticHull(b3.Transform{
				P: b3.MulSub(b3.Vec3{X: x, Y: 0.5 * height, Z: z}, halfDepth, up),
				Q: b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), angle),
			}, slab)
		}
		slope(start+0.5*run, angle)
		s.addStaticHull(b3.Transform{P: b3.Vec3{X: start + run + 0.5*top, Y: 0.5 * height, Z: z}, Q: b3.QuatIdentity()},
			b3.MakeBoxHull(0.5*top, 0.5*height, halfWidth))
		slope(start+1.5*run+top, -angle)
	}
}

// addRocks makes small rocks that a wheel can roll over.
func (s *wagonScene) addRocks(random *rand.Rand) {
	const count = 80
	for range count {
		size := between(random, 0.06, 0.14)
		axis := b3.Vec3{X: between(random, -1, 1), Y: between(random, 0.5, 2.5), Z: between(random, -1, 1)}.Normalize()
		s.addStaticHull(b3.Transform{
			P: b3.Vec3{X: between(random, -45, -25), Y: 0.25 * size, Z: between(random, -6, 6)},
			Q: b3.MakeQuatFromAxisAngle(axis, between(random, -math.Pi, math.Pi)),
		}, b3.MakeBoxHull(size, 0.5*size, 0.8*size))
	}
}

// addCrates puts light boxes in the way of the wheels.
func (s *wagonScene) addCrates() {
	const count, halfHeight, halfWidth = 4, 0.1, 0.4
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	shapeDef.Density = 150
	for i := range count {
		z := float32(-wagonHalfTrack)
		if i%2 == 1 {
			z = wagonHalfTrack
		}
		bodyDef.Position = b3.Vec3{X: 8 + 2.5*float32(i), Y: halfHeight, Z: z}
		b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, b3.MakeBoxHull(halfWidth, halfHeight, halfWidth))
	}
}

const (
	waveLength = 60
	waveWidth  = 30
)

// waveHeight is the height of the waves. It is zero at the border, so the wagon
// can drive in from all sides.
func waveHeight(x, z float32) float32 {
	const amplitude, border, turn = 1.2, 5, 2 * math.Pi
	smooth := func(distance float32) float32 {
		t := b3.ClampFloat(distance/border, 0, 1)
		return t * t * (3 - 2*t)
	}
	edge := smooth(min(x, waveLength-x)) * smooth(min(z, waveWidth-z))
	swell := sin(turn*x/26) * sin(turn*z/18)
	chop := sin(turn * (x/11 + z/14))
	return amplitude * edge * (0.5 + 0.3*swell + 0.2*chop)
}

// addWaves makes a mesh of waves with rocks that are half in the ground.
func (s *wagonScene) addWaves(random *rand.Rand) {
	const cell, rows, columns = 0.5, 2 * waveLength, 2 * waveWidth
	def := b3.MeshDef{UseMedianSplit: true}
	for i := range rows + 1 {
		for j := range columns + 1 {
			x, z := cell*float32(i), cell*float32(j)
			def.Vertices = append(def.Vertices, b3.Vec3{X: x, Y: waveHeight(x, z), Z: z})
		}
	}
	for i := range int32(rows) {
		for j := range int32(columns) {
			corner := i*(columns+1) + j
			next := corner + columns + 1
			def.Indices = append(def.Indices, corner, corner+1, next, next, corner+1, next+1)
		}
	}
	mesh, err := b3.CreateMesh(&def)
	if err != nil {
		panic(err)
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position = b3.Vec3{X: -30, Z: -65}
	body := b3.CreateBody(s.World, &bodyDef)
	one := b3.Vec3{X: 1, Y: 1, Z: 1}
	b3.CreateMeshShape(body, &shapeDef, mesh, one)

	const rocks, margin, boulderShare = 75, 6, 0.3
	for range rocks {
		x, z := between(random, margin, waveLength-margin), between(random, margin, waveWidth-margin)
		size := between(random, 0.1, 0.35)
		if random.Float32() < boulderShare {
			size *= 2
		}
		at := b3.Transform{P: b3.Vec3{X: x, Y: waveHeight(x, z), Z: z}, Q: aroundY(between(random, -math.Pi, math.Pi))}
		rock, err := b3.CreateRock(size)
		if err == nil {
			_, err = b3.CreateTransformedHullShape(body, &shapeDef, rock, at, one)
		}
		if err != nil {
			panic(err)
		}
	}
}

// addLogs puts thin and thick logs across the road.
func (s *wagonScene) addLogs(random *rand.Rand) {
	const count, start, spacing = 10, 30, 3
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	for i := range count {
		radius, halfLength := between(random, 0.06, 0.22), between(random, 1.5, 3)
		x := float32(start+spacing*i) + between(random, -0.5, 0.5)
		bodyDef.Position = b3.Vec3{X: x, Y: radius, Z: between(random, -0.8, 0.8)}
		bodyDef.Rotation = aroundY(between(random, -0.35, 0.35))
		b3.CreateCapsuleShape(b3.CreateBody(s.World, &bodyDef), &shapeDef,
			&b3.Capsule{Center1: b3.Vec3{Z: -halfLength}, Center2: b3.Vec3{Z: halfLength}, Radius: radius})
	}
}

// addTrees makes a small forest. The wagon can drive between the trees.
func (s *wagonScene) addTrees(random *rand.Rand) {
	const rows, columns, spacing, shift, height, sides = 8, 6, 5, 1.5, 8, 12
	for i := range rows {
		for j := range columns {
			s.addStaticHull(b3.Transform{P: b3.Vec3{
				X: float32(-38+spacing*i) + between(random, -shift, shift),
				Z: float32(14+spacing*j) + between(random, -shift, shift),
			}, Q: b3.QuatIdentity()}, mustCylinder(height, between(random, 0.15, 0.4), 0, sides))
		}
	}
}

func (s *wagonScene) Step() {
	if s.Context.IsKeyPressed(KeyT) {
		s.follow = !s.follow
		if !s.follow {
			s.gait = gaitHalt
		}
	}
	// The keys drive only while the camera follows the wagon.
	input := wagonInput{}
	if s.follow {
		if s.Context.IsKeyPressed(KeyW) {
			s.gait = min(s.gait+1, gaitGallop)
		}
		if s.Context.IsKeyPressed(KeyS) {
			s.gait = max(s.gait-1, gaitBack)
		}
		input.steer = wagonMaxSteer * s.Context.keyAxis(KeyD, KeyA)
	}
	input.gait = s.gait
	input.brake = s.gait == gaitHalt || s.Context.IsKeyDown(KeySpace)

	timeStep := 1 / s.Context.Settings.Hertz
	s.wagon.update(input, timeStep)
	s.Base.Step()
	s.wagon.readResults(timeStep)
	if s.follow {
		s.Context.Camera.Pivot = s.wagon.chassis.GetPosition()
	}
}

func (s *wagonScene) Render() {
	s.Base.Render()
	w := s.wagon
	s.drawWagon()
	onOff := map[bool]string{true: "on", false: "off"}
	s.Print("W, S: faster, slower, A, D: steer, Space: brake, T: follow the wagon")
	s.Print("gait %v, speed %.1f m/s, steering %.0f degrees, brake %s", w.gait, w.speed, w.steer/degToRad, onOff[w.brake])
	s.Print("pull %.2f of the weight, the horse digs in %.0f%%", w.draftForce/w.weight, 100*w.strain)
	for i, name := range []string{"front left", "front right", "rear left", "rear right"} {
		wheel := &w.wheels[i]
		if !wheel.grounded {
			s.Print("%s: in the air", name)
			continue
		}
		s.Print("%s: spring %.0f cm, load %.0f N", name, 100*(wagonTravel-wheel.suspension), wheel.normalForce)
	}
}

func (s *wagonScene) drawWagon() {
	w := s.wagon
	for i := range w.wheels {
		wheel := &w.wheels[i]
		color := b3.ColorPeru
		if !wheel.grounded {
			color = b3.ColorGray
		} else {
			if wheel.saturated {
				color = b3.ColorRed // the tire slides
			}
			s.DrawPoint(wheel.contactPoint, b3.ColorYellow)
		}
		s.drawWheel(w.wheelPose(wheel), wheel.radius, wagonHalfTire, color)
	}
	s.DrawLine(w.wheelPose(&w.wheels[0]).P, w.wheelPose(&w.wheels[1]).P, b3.ColorSaddleBrown)

	const shaftSpacing, pullScale = 0.35, 2
	bolt := w.kingboltPoint()
	side := b3.RotateVector(w.horsePose.Q, b3.Vec3AxisZ())
	for _, offset := range []float32{-shaftSpacing, shaftSpacing} {
		start := b3.MulAdd(bolt, offset, side)
		s.DrawLine(start, b3.MulAdd(start, wagonShaftLength, w.shaftDirection), b3.ColorSienna)
	}
	for i, hoof := range w.hooves {
		color := b3.ColorYellow
		if !w.hoofGrounded[i] {
			color = b3.ColorGray
		}
		s.DrawPoint(hoof, color)
	}
	if w.draftForce != 0 {
		s.DrawArrow(bolt, w.shaftDirection.Mul(pullScale*w.draftForce/w.weight), b3.ColorCyan)
	}
}

func (s *wagonScene) Panel(c Controls) {
	number := int(s.gait)
	if c.IntSlider("Gait", &number, int(gaitBack), int(gaitGallop)) {
		s.gait = gait(number)
	}
	c.Checkbox("Follow the wagon", &s.follow)

	t := &s.tuning
	changed := c.Slider("Suspension hertz", &t.suspensionHertz, 0.5, 10)
	changed = c.Slider("Suspension damping", &t.suspensionDamping, 0, 2) || changed
	changed = c.Slider("Tire friction", &t.friction, 0, 1.5) || changed
	changed = c.Slider("Brake force", &t.brakeForce, 0, 1) || changed
	changed = c.Slider("Anti roll hertz", &t.antiRollHertz, 0, 10) || changed
	changed = c.Slider("Pull factor", &t.pulling, 0, 4) || changed
	changed = c.Slider("Pull of a stalled horse", &t.strainDraft, 0, 2) || changed

	// A new mass needs a new wagon. It starts where the old one is.
	rebuild := c.Slider("Wagon mass", &t.mass, 200, 3000)
	rebuild = c.Slider("Horse mass", &t.horseMass, 20, 800) || rebuild
	if c.Button("Reset the wagon") {
		s.replaceWagon(b3.Transform{P: b3.Vec3{Y: 0.1}, Q: b3.QuatIdentity()})
	} else if rebuild {
		s.replaceWagon(s.wagon.chassis.GetTransform())
	} else if changed {
		s.wagon.setTuning(s.tuning)
	}
}

func (s *wagonScene) replaceWagon(at b3.Transform) {
	s.wagon.destroy()
	s.gait = gaitHalt
	s.wagon = newWagon(s.World, at.P, at.Q, s.tuning)
}
