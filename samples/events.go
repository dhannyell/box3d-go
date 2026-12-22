package samples

import (
	"math"
	"math/rand/v2"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Events", "Sensor Visit", newSensorVisit)
	register("Events", "Sensor Hits", newSensorHits)
	register("Events", "Move", newMoveEvents)
	register("Events", "Joint", newJointEvents)
}

type sensorVisit struct {
	Base
	sensor  b3.ShapeId
	visitor b3.BodyId
}

// newSensorVisit drops a box into a sensor. The begin event destroys the box.
func newSensorVisit(ctx *Context) Sample {
	s := &sensorVisit{Base: NewBase(ctx, View{Pitch: 30, Radius: 20, Pivot: b3.Vec3{Y: 5}})}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position.Y = b3.KinematicBody, 2
	shapeDef.IsSensor, shapeDef.EnableSensorEvents = true, true
	s.sensor = b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, b3.MakeCubeHull(2))
	s.drop()
	return s
}

func (s *sensorVisit) drop() {
	if s.visitor.IsValid() {
		b3.DestroyBody(s.visitor)
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position.Y = b3.DynamicBody, 12.5
	// A sensor sees only the shapes that ask for sensor events.
	shapeDef.EnableSensorEvents = true
	s.visitor = b3.CreateBody(s.World, &bodyDef)
	b3.CreateHullShape(s.visitor, &shapeDef, b3.MakeCubeHull(0.5))
}

func (s *sensorVisit) Panel(c Controls) {
	if c.Button("Drop") {
		s.drop()
	}
}

func (s *sensorVisit) Step() {
	s.Base.Step()
	for _, event := range s.World.GetSensorEvents().BeginEvents {
		if event.SensorShapeId == s.sensor && event.VisitorShapeId.GetBody() == s.visitor {
			b3.DestroyBody(s.visitor)
			s.visitor = b3.BodyId{}
			break
		}
	}
}

func (s *sensorVisit) Render() {
	s.Base.Render()
	if !s.visitor.IsValid() {
		s.Print("the sensor destroyed the box")
	}
}

const (
	// The two moving sensors go this far from their first place, at this speed.
	sensorTravel = 1
	sensorSpeed  = 0.5

	maxSensorMarks = 20
)

type sensorHits struct {
	Base
	random    *rand.Rand
	kinematic b3.BodyId
	slide     b3.PrismaticJointId
	ball      b3.BodyId
	bullet    bool

	begins, ends int
	marks        []b3.WorldTransform // the sensors at the time of a hit
}

// newSensorHits shoots a fast ball through three thin sensors: a static one, a
// kinematic one and a dynamic one.
func newSensorHits(ctx *Context) Sample {
	s := &sensorHits{
		Base:   NewBase(ctx, View{Pitch: 30, Radius: 40, Pivot: b3.Vec3{Y: 5}}),
		random: rand.New(rand.NewPCG(1, 2)),
		bullet: true,
	}
	ground := s.AddGround(10)
	wallDef := b3.DefaultShapeDef()
	b3.CreateHullShape(ground, &wallDef, b3.MakeOffsetBoxHull(0.1, 5, 5, b3.Vec3{X: 10, Y: 5}))

	grid, err := b3.CreateGridMesh(2, 2, 5, 1, true)
	if err != nil {
		panic(err)
	}
	sensorDef := b3.DefaultShapeDef()
	sensorDef.IsSensor, sensorDef.EnableSensorEvents = true, true
	unitScale := b3.Vec3{X: 1, Y: 1, Z: 1}

	bodyDef := b3.DefaultBodyDef()
	bodyDef.Position = b3.Vec3{X: -4, Y: 6}
	bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), math.Pi/2)
	b3.CreateMeshShape(b3.CreateBody(s.World, &bodyDef), &sensorDef, grid, unitScale)

	bodyDef.Type, bodyDef.Position.X, bodyDef.LinearVelocity.X = b3.KinematicBody, 0, sensorSpeed
	s.kinematic = b3.CreateBody(s.World, &bodyDef)
	b3.CreateMeshShape(s.kinematic, &sensorDef, grid, unitScale)

	bodyDef = b3.DefaultBodyDef()
	bodyDef.Type, bodyDef.Position = b3.DynamicBody, b3.Vec3{X: 4, Y: 1}
	dynamic := b3.CreateBody(s.World, &bodyDef)
	b3.CreateCapsuleShape(dynamic, &sensorDef, &b3.Capsule{Center1: b3.Vec3{Y: 1}, Center2: b3.Vec3{Y: 9}, Radius: 0.1})

	pivot := bodyDef.Position.Add(b3.Vec3{Y: 6})
	slideDef := b3.DefaultPrismaticJointDef()
	slideDef.BodyIdA, slideDef.BodyIdB = ground, dynamic
	slideDef.LocalFrameA.P, slideDef.LocalFrameB.P = ground.GetLocalPoint(pivot), dynamic.GetLocalPoint(pivot)
	slideDef.EnableMotor, slideDef.MaxMotorForce, slideDef.MotorSpeed = true, 1000, sensorSpeed
	s.slide = b3.CreatePrismaticJoint(s.World, &slideDef)

	s.launch()
	return s
}

func (s *sensorHits) launch() {
	if s.ball.IsValid() {
		b3.DestroyBody(s.ball)
	}
	s.begins, s.ends, s.marks = 0, 0, nil

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.IsBullet = b3.DynamicBody, s.bullet
	bodyDef.Position = b3.Vec3{X: -26.7, Y: 6}
	bodyDef.LinearVelocity.X = between(s.random, 200, 300)
	shapeDef.EnableSensorEvents = true
	shapeDef.BaseMaterial.Friction, shapeDef.BaseMaterial.RollingResistance = 0.8, 0.01
	s.ball = b3.CreateBody(s.World, &bodyDef)
	b3.CreateSphereShape(s.ball, &shapeDef, &b3.Sphere{Radius: 0.25})
}

func (s *sensorHits) Panel(c Controls) {
	c.Checkbox("Bullet", &s.bullet)
	if c.Button("Launch (B)") {
		s.launch()
	}
}

func (s *sensorHits) Step() {
	if s.Context.IsKeyDown(KeyB) {
		s.launch()
	}
	if x := s.kinematic.GetPosition().X; x > sensorTravel {
		s.kinematic.SetLinearVelocity(b3.Vec3{X: -sensorSpeed})
	} else if x < -sensorTravel {
		s.kinematic.SetLinearVelocity(b3.Vec3{X: sensorSpeed})
	}
	if x := s.slide.GetTranslation(); x > sensorTravel {
		s.slide.SetMotorSpeed(-sensorSpeed)
	} else if x < -sensorTravel {
		s.slide.SetMotorSpeed(sensorSpeed)
	}
	s.Base.Step()

	events := s.World.GetSensorEvents()
	s.begins += len(events.BeginEvents)
	s.ends += len(events.EndEvents)
	for _, event := range events.BeginEvents {
		if len(s.marks) < maxSensorMarks {
			sensor := event.SensorShapeId.GetBody()
			s.marks = append(s.marks, b3.WorldTransform{P: sensor.GetWorldCenter(), Q: sensor.GetRotation()})
		}
	}
}

func (s *sensorHits) Render() {
	s.Base.Render()
	for _, mark := range s.marks {
		s.DrawPoint(mark.P, b3.ColorYellow)
	}
	s.Print("begin events: %d", s.begins)
	s.Print("end events: %d", s.ends)
}

const bigBoxHalfHeight = 10

type moveEvents struct {
	Base
	body b3.BodyId

	// news is the last thing that an event told about the box.
	news string
}

// newMoveEvents tips a tall box over. The events tell when it moves and when it
// falls asleep.
func newMoveEvents(ctx *Context) Sample {
	s := &moveEvents{Base: NewBase(ctx, View{Pitch: 30, Radius: 40, Pivot: b3.Vec3{Y: 5}})}
	s.AddGround(40)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position.Y, bodyDef.Name = b3.DynamicBody, 1, "big box"
	shapeDef.EnableHitEvents = true
	s.body = b3.CreateBody(s.World, &bodyDef)
	b3.CreateHullShape(s.body, &shapeDef, b3.MakeOffsetBoxHull(0.5, bigBoxHalfHeight, 0.5, b3.Vec3{Y: bigBoxHalfHeight}))

	// With this spin, the bottom of the box starts at rest.
	velocity := b3.Vec3{X: -10}
	toPivot := s.body.GetPosition().Sub(s.body.GetWorldCenter())
	s.body.SetLinearVelocity(velocity)
	s.body.SetAngularVelocity(b3.Cross(velocity, toPivot).Mul(1 / toPivot.LenSq()))
	return s
}

func (s *moveEvents) Step() {
	s.Base.Step()
	for _, event := range s.World.GetBodyEvents().MoveEvents {
		if event.BodyId != s.body {
			continue
		}
		s.news = "moves"
		if event.FellAsleep {
			s.news = "fell asleep"
		}
	}
}

func (s *moveEvents) Render() {
	s.Base.Render()
	v, w := s.body.GetLinearVelocity(), s.body.GetAngularVelocity()
	pivot := s.body.GetWorldPointVelocity(s.body.GetPosition())
	s.Print("velocity of the bottom: %.2f %.2f %.2f", pivot.X, pivot.Y, pivot.Z)
	s.Print("velocity of the center: %.2f %.2f %.2f", v.X, v.Y, v.Z)
	s.Print("angular velocity: %.2f %.2f %.2f", w.X, w.Y, w.Z)
	s.Print("%s %s", s.body.GetName(), s.news)
}

type jointEvents struct {
	Base
	broken int
}

// newJointEvents holds boxes with joints that report a large force or torque.
// The sample then destroys the joint, so it seems to break.
func newJointEvents(ctx *Context) Sample {
	s := &jointEvents{Base: NewBase(ctx, View{Pitch: 30, Radius: 40, Pivot: b3.Vec3{Y: 5}})}
	ground := s.AddGround(20)

	const (
		spacing         = 5
		ropeLength      = 2
		forceThreshold  = 3000  // newtons
		torqueThreshold = 10000 // newton meters
	)
	position := b3.Vec3{X: -1.5 * spacing, Y: 10}
	// hang makes a box and fills the part that all the joints share. The pivots
	// are relative to the center of the box.
	hang := func(joint *b3.JointDef, groundPivot, boxPivot b3.Vec3) {
		bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
		bodyDef.Type, bodyDef.Position, bodyDef.EnableSleep = b3.DynamicBody, position, false
		shapeDef.Density = 1
		joint.BodyIdA, joint.BodyIdB = ground, b3.CreateBody(s.World, &bodyDef)
		b3.CreateHullShape(joint.BodyIdB, &shapeDef, b3.MakeBoxHull(1, 1, 0.5))
		joint.LocalFrameA.P = ground.GetLocalPoint(position.Add(groundPivot))
		joint.LocalFrameB.P = boxPivot
		joint.ForceThreshold, joint.TorqueThreshold = forceThreshold, torqueThreshold
		joint.CollideConnected = true
		position.X += spacing
	}

	rope := b3.DefaultDistanceJointDef()
	hang(&rope.JointDef, b3.Vec3{Y: 1 + ropeLength}, b3.Vec3{Y: 1})
	rope.Length = ropeLength
	b3.CreateDistanceJoint(s.World, &rope)

	edge := b3.Vec3{X: -1}
	slide := b3.DefaultPrismaticJointDef()
	hang(&slide.JointDef, edge, edge)
	b3.CreatePrismaticJoint(s.World, &slide)

	hinge := b3.DefaultRevoluteJointDef()
	hang(&hinge.JointDef, edge, edge)
	b3.CreateRevoluteJoint(s.World, &hinge)

	weld := b3.DefaultWeldJointDef()
	hang(&weld.JointDef, edge, edge)
	weld.AngularHertz, weld.AngularDampingRatio = 2, 0.5
	b3.CreateWeldJoint(s.World, &weld)
	return s
}

func (s *jointEvents) Step() {
	s.Base.Step()
	for _, event := range s.World.GetJointEvents().JointEvents {
		if event.JointId.IsValid() {
			b3.DestroyJoint(event.JointId, true)
			s.broken++
		}
	}
}

func (s *jointEvents) Render() {
	s.Base.Render()
	s.Print("pull a box hard to break its joint")
	s.Print("broken joints: %d", s.broken)
}
