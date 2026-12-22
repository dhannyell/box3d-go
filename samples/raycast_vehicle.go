package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

func init() { register("Vehicle", "Raycast Vehicle", newRaycastVehicle) }

const (
	carHalfLength   = 2.2
	carHalfHeight   = 0.7
	carHalfWidth    = 0.9
	carWheelRadius  = 0.35
	carHalfTire     = 0.125
	carTravel       = 0.3 // of the suspension
	carWheels       = 4
	carEngine       = 5.0 // m/s²
	carBraking      = 8.0 // m/s²
	carMaxSteering  = 0.15 * math.Pi
	carBits         = uint64(0x2)
	carRayLength    = carTravel + carWheelRadius
	carAxleDistance = 0.75 * carHalfLength
)

// rayWheel is a ray with a spring. The wheel has no body and no joint.
type rayWheel struct {
	mount      b3.Vec3
	front      bool
	suspension float32 // from the mount to the center of the wheel
	grounded   bool

	// The rotation is only for the drawing.
	spinAngle, spinSpeed float32
}

// raycastVehicle is a car made of one box and four rays. On each step, a wheel
// that finds the ground pushes the box two times:
//   - A spring pushes along the normal of the ground and carries the car.
//   - The tire pushes along the ground. It drives, brakes and stops the slide to
//     the side.
//
// The friction limits the tire, so a wheel with less load has less grip.
type raycastVehicle struct {
	Base
	chassis                  b3.BodyId
	wheels                   [carWheels]rayWheel
	hertz, damping, friction float32
	steering                 float32
	follow                   bool
}

func newRaycastVehicle(ctx *Context) Sample {
	s := &raycastVehicle{
		Base:  NewBase(ctx, View{Yaw: 25, Pitch: 20, Radius: 12, Pivot: b3.Vec3{Y: 1}}),
		hertz: 1.5, damping: 0.45, friction: 1, follow: true,
	}
	s.AddGround(100)
	const rampAngle = 0.1
	s.addStaticHull(b3.Transform{
		P: b3.Vec3{X: 15, Y: -0.5},
		Q: b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), rampAngle),
	}, b3.MakeBoxHull(6, 0.5, 4))

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.Position = b3.Vec3{Y: 1.2}
	s.chassis = b3.CreateBody(s.World, &bodyDef)
	shapeDef.Density = 130
	shapeDef.Filter.CategoryBits = carBits // the rays skip the car
	b3.CreateHullShape(s.chassis, &shapeDef, b3.MakeBoxHull(carHalfLength, carHalfHeight, carHalfWidth))

	// The heavy parts of a car are low. With a high center, the car tips over
	// before the tires slide.
	mass := s.chassis.GetMassData()
	mass.Center = b3.Vec3{Y: -0.45}
	s.chassis.SetMassData(mass)

	for i := range s.wheels {
		x, z := float32(carAxleDistance), float32(carHalfWidth)
		if i >= 2 {
			x = -x
		}
		if i%2 == 1 {
			z = -z
		}
		s.wheels[i] = rayWheel{mount: b3.Vec3{X: x, Y: -0.3, Z: z}, front: i < 2, suspension: carTravel}
	}
	return s
}

func (s *raycastVehicle) Step() {
	if s.Context.IsKeyPressed(KeyT) {
		s.follow = !s.follow
	}
	s.steering = carMaxSteering * s.Context.keyAxis(KeyD, KeyA)
	s.updateWheels(1/s.Context.Settings.Hertz, s.Context.keyAxis(KeyS, KeyW), s.Context.IsKeyDown(KeySpace))
	s.Base.Step()
	if s.follow {
		s.Context.Camera.Pivot = s.chassis.GetPosition()
	}
}

func (s *raycastVehicle) speed() float32 {
	return s.chassis.GetLinearVelocity().Dot(s.chassis.GetWorldVector(b3.Vec3AxisX()))
}

func (s *raycastVehicle) updateWheels(timeStep, throttle float32, brake bool) {
	acceleration := carEngine * throttle
	if brake {
		// The brake stops the car in this step at most, so it never drives the car
		// back.
		stop := s.speed() / timeStep
		acceleration -= b3.ClampFloat(stop, -carBraking, carBraking)
	}
	for i := range s.wheels {
		s.updateWheel(&s.wheels[i], timeStep, acceleration)
	}
}

// updateWheel casts the ray of a wheel and applies the forces of its spring and
// its tire.
func (s *raycastVehicle) updateWheel(wheel *rayWheel, timeStep, acceleration float32) {
	up := s.chassis.GetWorldVector(b3.Vec3AxisY())
	forward := s.chassis.GetWorldVector(b3.Vec3AxisX())
	mount := s.chassis.GetWorldPoint(wheel.mount)
	filter := b3.QueryFilter{CategoryBits: carBits, MaskBits: ^carBits}
	hit := s.World.CastRayClosest(mount, up.Mul(-carRayLength), filter)

	wheel.grounded = hit.Hit
	wheel.spinAngle = b3.UnwindAngle(wheel.spinAngle + wheel.spinSpeed*timeStep)
	if !hit.Hit {
		wheel.suspension = carTravel
		return
	}
	wheel.suspension = hit.Fraction*carRayLength - carWheelRadius

	// Each wheel carries one part of the mass. The spring only pushes: a pull
	// would hold the car on the ground in a jump.
	mass := s.chassis.GetMass() / carWheels
	omega := 2 * math.Pi * s.hertz
	compression := (1 - hit.Fraction) * carRayLength
	compressionSpeed := -s.chassis.GetWorldPointVelocity(mount).Dot(up)
	load := max(mass*omega*(omega*compression+2*s.damping*compressionSpeed), 0)
	s.chassis.ApplyForce(hit.Normal.Mul(load), hit.Point, true)

	// The directions of the tire on the ground: along the wheel and across it.
	heading := forward
	if wheel.front {
		heading = b3.RotateVector(b3.MakeQuatFromAxisAngle(up, s.steering), forward)
	}
	rolling := b3.MulSub(heading, heading.Dot(hit.Normal), hit.Normal).Normalize()
	lateral := b3.Cross(hit.Normal, rolling)
	velocity := s.chassis.GetWorldPointVelocity(hit.Point)
	wheel.spinSpeed = -velocity.Dot(rolling) / carWheelRadius

	// The force across the wheel stops the slide in one step, if the friction is
	// enough.
	force := b3.Blend2(mass*acceleration*forward.Dot(rolling), rolling, -mass*velocity.Dot(lateral)/timeStep, lateral)
	if size, limit := force.Len(), s.friction*load; size > limit {
		force = force.Mul(limit / size)
	}
	s.chassis.ApplyForce(force, hit.Point, true)
}

func (s *raycastVehicle) Render() {
	s.Base.Render()
	pose := s.chassis.GetTransform()
	for i := range s.wheels {
		wheel := &s.wheels[i]
		steering := float32(0)
		if wheel.front {
			steering = s.steering
		}
		spin := b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), wheel.spinAngle)
		center := b3.MulTransforms(pose, b3.Transform{
			P: b3.MulSub(wheel.mount, wheel.suspension, b3.Vec3AxisY()),
			Q: b3.MulQuat(aroundY(steering), spin),
		})
		color := b3.ColorGreen
		if !wheel.grounded {
			color = b3.ColorRed
		}
		s.DrawLine(b3.TransformPoint(pose, wheel.mount), center.P, color)
		s.drawWheel(center, carWheelRadius, carHalfTire, b3.ColorGray)
	}
	s.Print("W, S: drive, A, D: steer, Space: brake, T: follow the car")
	s.Print("speed %.1f m/s", s.speed())
}

func (s *raycastVehicle) Panel(c Controls) {
	c.Slider("Suspension hertz", &s.hertz, 0.5, 5)
	c.Slider("Suspension damping", &s.damping, 0, 2)
	c.Slider("Tire friction", &s.friction, 0, 2)
	c.Checkbox("Follow the car", &s.follow)
}
