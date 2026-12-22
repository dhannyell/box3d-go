package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

const (
	wheelSphere = iota
	wheelCapsule
	wheelCylinder
)

type driving struct {
	Base
	chassis     b3.BodyId
	wheels      []b3.BodyId
	wheelShapes []b3.ShapeId
	front, rear []b3.WheelJointId

	wheelType, sides int
	throttle, steer  float32
	follow           bool

	def b3.WheelJointDef
}

// newDriving makes a car with four wheel joints. The front wheels steer and
// the rear wheels have the motor. W, A, S and D drive the car.
func newDriving(ctx *Context) Sample {
	s := &driving{
		Base:   NewBase(ctx, View{Yaw: 25, Pitch: 20, Radius: 12, Pivot: b3.Vec3{Y: 2}}),
		sides:  16,
		follow: true,
		def:    b3.DefaultWheelJointDef(),
	}

	const pointCount, cell, waveHeight, margin = 50, 4, 2, 20
	field, err := b3.CreateWaveHeightField(pointCount, pointCount, b3.Vec3{X: cell, Y: waveHeight, Z: cell}, 0.02, 0.04, false)
	if err != nil {
		panic(err)
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position = b3.Vec3{X: -margin, Z: -margin}
	ground := b3.CreateBody(s.World, &bodyDef)
	b3.CreateHeightFieldShape(ground, &shapeDef, field)

	bodyDef.Type = b3.DynamicBody
	bodyDef.Position = b3.Vec3{Y: 2.5}
	shapeDef.Density = 0.5
	s.chassis = b3.CreateBody(s.World, &bodyDef)
	b3.CreateHullShape(s.chassis, &shapeDef, b3.MakeBoxHull(2, 0.5, 1))

	// A weak spring turns the car back on its wheels.
	upright := b3.DefaultParallelJointDef()
	upright.BodyIdA, upright.BodyIdB = ground, s.chassis
	upright.LocalFrameA.Q, upright.LocalFrameB.Q = zToY(), zToY()
	upright.CollideConnected = true
	upright.Hertz, upright.DampingRatio = 0.5, 1
	b3.CreateParallelJoint(s.World, &upright)

	s.def.BodyIdA = s.chassis
	s.def.LocalFrameA.Q = b3.ComputeQuatBetweenUnitVectors(b3.Vec3AxisX(), b3.Vec3AxisY())
	s.def.LocalFrameB.Q = zToY()
	s.def.EnableSuspensionSpring, s.def.SuspensionHertz, s.def.SuspensionDampingRatio = true, 4, 0.7
	s.def.EnableSuspensionLimit, s.def.LowerSuspensionLimit, s.def.UpperSuspensionLimit = true, -0.2, 0.2
	s.def.MaxSpinTorque, s.def.SpinSpeed = 5, 30
	s.def.SteeringHertz, s.def.SteeringDampingRatio, s.def.MaxSteeringTorque = 10, 0.7, 5
	s.def.EnableSteeringLimit = true
	s.def.LowerSteeringLimit, s.def.UpperSteeringLimit = -45*degToRad, 45*degToRad

	bodyDef.AllowFastRotation = true
	bodyDef.Rotation = b3.ComputeQuatBetweenUnitVectors(b3.Vec3AxisY(), b3.Vec3AxisZ())
	for _, mount := range []b3.Vec3{
		{X: 1.5, Y: -0.5, Z: 0.8}, {X: 1.5, Y: -0.5, Z: -0.8},
		{X: -1.5, Y: -0.5, Z: 0.8}, {X: -1.5, Y: -0.5, Z: -0.8},
	} {
		isFront := mount.X > 0
		bodyDef.Position = s.chassis.GetWorldPoint(mount)
		wheel := b3.CreateBody(s.World, &bodyDef)
		def := s.def
		def.BodyIdB = wheel
		def.LocalFrameA.P = mount
		def.EnableSteering, def.EnableSpinMotor = isFront, !isFront
		def.SpinSpeed = 0
		joint := b3.CreateWheelJoint(s.World, &def)
		if isFront {
			s.front = append(s.front, joint)
		} else {
			s.rear = append(s.rear, joint)
		}
		s.wheels = append(s.wheels, wheel)
	}
	s.makeWheelShapes()
	return s
}

func (s *driving) makeWheelShapes() {
	const radius, width = 0.4, 0.25
	for _, shape := range s.wheelShapes {
		b3.DestroyShape(shape, false)
	}
	s.wheelShapes = nil

	shapeDef := b3.DefaultShapeDef()
	shapeDef.Density = 2
	shapeDef.BaseMaterial.Friction = 3
	for _, wheel := range s.wheels {
		var shape b3.ShapeId
		switch s.wheelType {
		case wheelSphere:
			shape = b3.CreateSphereShape(wheel, &shapeDef, &b3.Sphere{Radius: radius})
		case wheelCapsule:
			half := b3.Vec3{Y: width / 2}
			shape = b3.CreateCapsuleShape(wheel, &shapeDef, &b3.Capsule{Center1: half.Mul(-1), Center2: half, Radius: radius})
		case wheelCylinder:
			const wide = 1.5 * width
			shape = b3.CreateHullShape(wheel, &shapeDef, mustCylinder(wide, radius, -wide/2, s.sides))
		}
		s.wheelShapes = append(s.wheelShapes, shape)
	}
}

func (s *driving) Step() {
	const maxSteering = math.Pi / 4
	throttle, steer := s.throttle, s.steer
	if held := s.Context.keyAxis(KeyS, KeyW); held != 0 {
		throttle = held
	}
	if held := s.Context.keyAxis(KeyA, KeyD); held != 0 {
		steer = held
	}
	if s.Context.IsKeyPressed(KeyT) {
		s.follow = !s.follow
	}

	for _, joint := range s.front {
		joint.SetTargetSteeringAngle(-maxSteering * steer)
	}
	for _, joint := range s.rear {
		joint.SetSpinMotorSpeed(-s.def.SpinSpeed * throttle)
	}
	if throttle != 0 || steer != 0 {
		s.chassis.SetAwake(true)
	}
	s.Base.Step()
	if s.follow {
		s.Context.Camera.Pivot = s.chassis.GetPosition()
	}
}

func (s *driving) Render() {
	s.Base.Render()
	forward := s.chassis.GetWorldVector(b3.Vec3AxisX())
	s.Print("W, A, S, D: drive, T: follow the car")
	s.Print("speed %.1f m/s", s.chassis.GetLinearVelocity().Dot(forward))
	s.Print("spin torque %.1f and %.1f", s.rear[0].GetSpinTorque(), s.rear[1].GetSpinTorque())
	s.Print("steering %.1f degrees", s.front[0].GetSteeringAngle()*180/math.Pi)
}

func (s *driving) Panel(c Controls) {
	c.Slider("Throttle", &s.throttle, -1, 1)
	c.Slider("Steer", &s.steer, -1, 1)
	if c.Button("Let go") {
		s.throttle, s.steer = 0, 0
	}
	c.Checkbox("Follow the car", &s.follow)

	changed := c.IntSlider("Wheel type", &s.wheelType, wheelSphere, wheelCylinder)
	changed = c.IntSlider("Cylinder sides", &s.sides, 3, 32) || changed
	if changed {
		s.makeWheelShapes()
	}

	changed = limitSliders(c, &s.def.LowerSuspensionLimit, &s.def.UpperSuspensionLimit, -1, 1)
	changed = c.Slider("Suspension hertz", &s.def.SuspensionHertz, 0, 10) || changed
	changed = c.Slider("Suspension damping", &s.def.SuspensionDampingRatio, 0, 2) || changed
	changed = c.Slider("Motor torque", &s.def.MaxSpinTorque, 0, 100) || changed
	c.Slider("Motor speed", &s.def.SpinSpeed, 0, 100)
	changed = c.Slider("Steering hertz", &s.def.SteeringHertz, 0, 10) || changed
	changed = c.Slider("Steering damping", &s.def.SteeringDampingRatio, 0, 2) || changed
	changed = c.Slider("Steering torque", &s.def.MaxSteeringTorque, 0, 20) || changed
	if !changed {
		return
	}
	for _, joint := range append(s.front[:2:2], s.rear...) {
		joint.SetSuspensionLimits(s.def.LowerSuspensionLimit, s.def.UpperSuspensionLimit)
		joint.SetSuspensionHertz(s.def.SuspensionHertz)
		joint.SetSuspensionDampingRatio(s.def.SuspensionDampingRatio)
		joint.SetMaxSpinTorque(s.def.MaxSpinTorque)
		joint.SetSteeringHertz(s.def.SteeringHertz)
		joint.SetSteeringDampingRatio(s.def.SteeringDampingRatio)
		joint.SetMaxSteeringTorque(s.def.MaxSteeringTorque)
	}
}
