package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Robustness", "High Mass Ratio", newHighMassRatio)
	register("Robustness", "Tiny Pyramid", newTinyPyramid)
	register("Robustness", "Overlap Recovery", newOverlapRecovery)
	register("Robustness", "Overflow Color Pile", newOverflowColorPile)
	register("Robustness", "Hinge Joint Motors", newHingeJointMotors)
	register("Robustness", "Bricard Linkage", newBricardLinkage)
}

type highMassRatio struct{ Base }

// newHighMassRatio drops a heavy box on top of three pyramids. The boxes on top
// are 100, 200 and 300 times heavier than the others.
func newHighMassRatio(ctx *Context) Sample {
	s := &highMassRatio{NewBase(ctx, View{Yaw: 30, Pitch: 15, Radius: 70})}
	s.AddGround(50)
	const extent, baseCount, dropHeight = 1, 10, 2
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	box := b3.MakeCubeHull(extent)
	for pyramid := range 3 {
		center := float32(pyramid-1) * 2 * (baseCount + 1) * extent
		for row := range baseCount {
			count := baseCount - row
			y := float32(2*row+1) * extent
			shapeDef.Density = 1
			if count == 1 {
				y += dropHeight
				shapeDef.Density = float32(pyramid+1) * 100
			}
			for i := range count {
				bodyDef.Position = b3.Vec3{X: center + float32(2*i-count+1)*extent, Y: y}
				b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, box)
			}
		}
	}
	return s
}

const tinyExtent = 0.025

type tinyPyramid struct{ Base }

// newTinyPyramid stacks very small boxes. This is hard, because the margins of
// the engine are almost as large as the boxes.
func newTinyPyramid(ctx *Context) Sample {
	s := &tinyPyramid{NewBase(ctx, View{Yaw: -30, Pitch: 20, Radius: 10, Pivot: b3.Vec3{Y: 0.5}})}
	s.AddGround(20)
	const baseCount = 30
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	box := b3.MakeCubeHull(tinyExtent)
	for row := range baseCount {
		count := baseCount - row
		for i := range count {
			bodyDef.Position = b3.Vec3{X: float32(2*i-count+1) * tinyExtent, Y: float32(2*row+1) * tinyExtent}
			b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, box)
		}
	}
	return s
}

func (s *tinyPyramid) Render() {
	s.Base.Render()
	const centimeters = 100
	s.Print("%.1f cm boxes", 2*centimeters*tinyExtent)
}

type overlapRecovery struct {
	Base
	bodies                     []b3.BodyId
	extent, overlap            float32
	baseCount                  int
	speed, hertz, dampingRatio float32
}

// newOverlapRecovery starts with boxes that are inside each other. The contact
// settings say how fast they come apart.
func newOverlapRecovery(ctx *Context) Sample {
	s := &overlapRecovery{
		Base:   NewBase(ctx, View{Yaw: 45, Pitch: 20, Radius: 15}),
		extent: 0.5, overlap: 0.25, baseCount: 4,
		speed: 3, hertz: 30, dampingRatio: 10,
	}
	s.AddGround(20)
	s.build()
	return s
}

func (s *overlapRecovery) build() {
	for _, body := range s.bodies {
		b3.DestroyBody(body)
	}
	s.bodies = nil
	s.World.SetContactTuning(s.hertz, s.dampingRatio, s.speed)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, shapeDef.Density = b3.DynamicBody, 1
	box := b3.MakeCubeHull(s.extent)
	distance := 2 * (1 - s.overlap) * s.extent
	for row := range s.baseCount {
		count := s.baseCount - row
		for i := range count {
			bodyDef.Position = b3.Vec3{X: 0.5 * float32(2*i-count) * distance, Y: s.extent + float32(row)*distance}
			body := b3.CreateBody(s.World, &bodyDef)
			b3.CreateHullShape(body, &shapeDef, box)
			s.bodies = append(s.bodies, body)
		}
	}
}

func (s *overlapRecovery) Panel(c Controls) {
	changed := c.Slider("Extent (m)", &s.extent, 0.1, 1)
	changed = c.IntSlider("Base count", &s.baseCount, 1, 10) || changed
	changed = c.Slider("Overlap", &s.overlap, 0, 1) || changed
	changed = c.Slider("Speed (m/s)", &s.speed, 0, 10) || changed
	changed = c.Slider("Hertz", &s.hertz, 0, 240) || changed
	changed = c.Slider("Damping ratio", &s.dampingRatio, 0, 20) || changed
	if c.Button("Build again") || changed {
		s.build()
	}
}

const (
	ringCount    = 5
	boxesPerRing = 5
)

type overflowColorPile struct{ Base }

// newOverflowColorPile puts 25 boxes around one heavy box. The solver gives a
// color to each contact, and two contacts of one body never share a color. Here
// one body has more contacts than there are colors, and the rest is solved apart.
func newOverflowColorPile(ctx *Context) Sample {
	s := &overflowColorPile{NewBase(ctx, View{Yaw: 30, Pitch: 35, Radius: 15})}
	s.AddGround(20)

	const hubHalfWidth, hubHalfHeight = 0.5, 2.5
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position.Y = b3.DynamicBody, hubHalfHeight
	shapeDef.Density = 50 // the boxes must not move the hub
	b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, b3.MakeBoxHull(hubHalfWidth, hubHalfHeight, hubHalfWidth))

	const (
		boxExtent   = 0.2
		overlap     = 0.03 // so the boxes touch the hub from the first step
		ringRadius  = hubHalfWidth + boxExtent - overlap
		ringSpacing = 0.5
		slotAngle   = 2 * math.Pi / boxesPerRing
	)
	box := b3.MakeCubeHull(boxExtent)
	shapeDef = b3.DefaultShapeDef()
	for ring := range ringCount {
		for slot := range boxesPerRing {
			angle := slotAngle * float32(slot)
			if ring%2 == 1 {
				angle += slotAngle / 2
			}
			bodyDef.Position = b3.Vec3{X: ringRadius * cos(angle), Y: boxExtent + 0.05 + ringSpacing*float32(ring), Z: ringRadius * sin(angle)}
			b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, box)
		}
	}
	return s
}

func (s *overflowColorPile) Render() {
	s.Base.Render()
	counters := s.World.GetCounters()
	overflow := counters.ColorCounts[len(counters.ColorCounts)-1]
	s.Print("boxes around the hub: %d", ringCount*boxesPerRing)
	s.Print("contacts: %d, without a color: %d (0 while the boxes sleep)", counters.ContactCount, overflow)
}

const (
	// The solver limits the stiffness of a joint to a quarter of the sub-step
	// rate. With 16 sub-steps at 60 Hz, that is 240 Hz.
	stiffSubSteps   = 16
	stiffJointHertz = 240
)

// stepStiff makes a step with at least the sub-steps that a stiff joint needs.
func (b *Base) stepStiff() {
	settings := &b.Context.Settings
	subStepCount := settings.SubStepCount
	settings.SubStepCount = max(subStepCount, stiffSubSteps)
	b.Step()
	settings.SubStepCount = subStepCount
}

type hingeJointMotors struct {
	Base
	base   b3.BodyId
	bodies []b3.BodyId
	joints []b3.RevoluteJointId
	count  int
	speed  float32
	torque float32 // MN m
}

const newtonMetersPerMega = 1e6

// newHingeJointMotors turns a chain of boxes with a motor in each hinge. Each
// box is half as long again as the one before, so the first motor moves a lot.
func newHingeJointMotors(ctx *Context) Sample {
	s := &hingeJointMotors{
		Base:  NewBase(ctx, View{Pitch: 22, Radius: 31, Pivot: b3.Vec3{X: 4.5, Y: 1, Z: 13}}),
		count: 5, speed: 1, torque: 1,
	}
	s.World.SetGravity(b3.Vec3{})
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position.Y = 1
	s.base = b3.CreateBody(s.World, &bodyDef)
	b3.CreateHullShape(s.base, &shapeDef, b3.MakeCubeHull(1))
	s.build()
	return s
}

func (s *hingeJointMotors) build() {
	for _, body := range s.bodies {
		b3.DestroyBody(body) // this destroys the joints too
	}
	s.bodies, s.joints = nil, nil

	const halfWidth, growth, firstMass = 1, 1.5, 100
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position.Y = b3.DynamicBody, 1

	def := b3.DefaultRevoluteJointDef()
	zToX := b3.ComputeQuatBetweenUnitVectors(b3.Vec3AxisZ(), b3.Vec3AxisX())
	def.LocalFrameA.Q, def.LocalFrameB.Q = zToX, zToX
	def.DrawScale, def.ConstraintHertz = 2, stiffJointHertz
	def.EnableMotor, def.MotorSpeed, def.MaxMotorTorque = true, s.speed, s.torque*newtonMetersPerMega

	previous, halfLength := s.base, float32(1)
	for i := range s.count {
		def.LocalFrameA.P = b3.Vec3{X: halfWidth, Z: halfLength}
		bodyDef.Position.X += 2 * halfWidth
		bodyDef.Position.Z += halfLength
		halfLength *= growth
		bodyDef.Position.Z += halfLength
		def.LocalFrameB.P = b3.Vec3{X: -halfWidth, Z: -halfLength}

		body := b3.CreateBody(s.World, &bodyDef)
		shapeDef.Density = firstMass * float32(i+1) / (8 * halfWidth * halfWidth * halfLength)
		b3.CreateHullShape(body, &shapeDef, b3.MakeBoxHull(halfWidth, halfWidth, halfLength))
		def.BodyIdA, def.BodyIdB = previous, body
		s.bodies = append(s.bodies, body)
		s.joints = append(s.joints, b3.CreateRevoluteJoint(s.World, &def))
		previous = body
	}
}

func (s *hingeJointMotors) Panel(c Controls) {
	if c.IntSlider("Count", &s.count, 1, 10) {
		s.build()
	}
	changed := c.Slider("Speed (rad/s)", &s.speed, -5, 5)
	changed = c.Slider("Torque (MN m)", &s.torque, 0, 10) || changed
	if changed {
		for _, joint := range s.joints {
			joint.SetMotorSpeed(s.speed)
			joint.SetMaxMotorTorque(s.torque * newtonMetersPerMega)
			joint.WakeBodies()
		}
	}
	if c.Button("Build again") {
		s.build()
	}
}

func (s *hingeJointMotors) Step() { s.stepStiff() }

func (s *hingeJointMotors) Render() {
	s.Base.Render()
	for i, body := range s.bodies {
		// Each motor adds its speed to the ones before it.
		s.Print("box %d turns at %.2f rad/s, want %.2f", i+1, body.GetAngularVelocity().X, float32(i+1)*s.speed)
	}
}

const barCount = 6

type bricardLinkage struct {
	Base
	hinges [barCount]b3.RevoluteJointId
}

// newBricardLinkage joins six bars into a closed loop with six hinges. The bars
// follow the edges of a cube. A count of the hinges says that the loop cannot
// move, but it does. The first bar is static.
func newBricardLinkage(ctx *Context) Sample {
	s := &bricardLinkage{Base: NewBase(ctx, View{Yaw: 35, Pitch: 25, Radius: 12, Pivot: b3.Vec3{Y: 3}})}
	s.AddGround(20)

	const side, halfWidth = 2, 0.1
	origin := b3.Vec3{X: -side / 2, Y: 4, Z: -side / 2}
	corners := [barCount]b3.Vec3{
		{}, {X: side}, {X: side, Y: side}, {X: side, Y: side, Z: side}, {Y: side, Z: side}, {Z: side},
	}
	axes := [3]b3.Vec3{b3.Vec3AxisY(), b3.Vec3AxisZ(), b3.Vec3AxisX()}

	shapeDef := b3.DefaultShapeDef()
	shapeDef.Filter.GroupIndex = -1 // the bars pass through each other
	var bars [barCount]b3.BodyId
	var centers [barCount]b3.Vec3
	for i := range barCount {
		next := corners[(i+1)%barCount]
		centers[i] = b3.Lerp(corners[i], next, 0.5)
		half := b3.Abs(next.Sub(corners[i])).Mul(0.5).Add(b3.Vec3{X: halfWidth, Y: halfWidth, Z: halfWidth})
		bodyDef := b3.DefaultBodyDef()
		if i > 0 {
			bodyDef.Type = b3.DynamicBody
		}
		bodyDef.Position = origin.Add(centers[i])
		bars[i] = b3.CreateBody(s.World, &bodyDef)
		b3.CreateHullShape(bars[i], &shapeDef, b3.MakeBoxHull(half.X, half.Y, half.Z))
	}

	for i := range barCount {
		previous := (i + barCount - 1) % barCount
		def := b3.DefaultRevoluteJointDef()
		def.BodyIdA, def.BodyIdB = bars[previous], bars[i]
		def.LocalFrameA.P, def.LocalFrameB.P = corners[i].Sub(centers[previous]), corners[i].Sub(centers[i])
		turn := b3.ComputeQuatBetweenUnitVectors(b3.Vec3AxisZ(), axes[i%len(axes)])
		def.LocalFrameA.Q, def.LocalFrameB.Q = turn, turn
		def.DrawScale, def.ConstraintHertz = 0.5, stiffJointHertz
		s.hinges[i] = b3.CreateRevoluteJoint(s.World, &def)
	}
	return s
}

func (s *bricardLinkage) Step() { s.stepStiff() }

func (s *bricardLinkage) Render() {
	s.Base.Render()
	var linear, angular float32
	for _, hinge := range s.hinges {
		linear = max(linear, hinge.GetLinearSeparation())
		angular = max(angular, hinge.GetAngularSeparation())
	}
	const millimeters = 1000
	s.Print("angle of the second hinge: %.1f degrees", s.hinges[1].GetAngle()/degToRad)
	s.Print("largest joint error: %.2f mm, %.3f degrees", linear*millimeters, angular/degToRad)
}
