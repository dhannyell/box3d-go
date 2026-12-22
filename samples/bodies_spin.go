package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Bodies", "Class Ring", newClassRing)
	register("Bodies", "Gyroscopic Precession", newGyroscopicPrecession)
	register("Bodies", "Gyroscopic Torque", newGyroscopicTorque)
	register("Bodies", "Spinning Book", newSpinningBook)
	register("Bodies", "Spinning Capsule", newSpinningCapsule)
}

type spinningBook struct{ Base }

// newSpinningBook turns a book around each of its axes. The spin around the
// middle axis is not stable, so that book tumbles.
func newSpinningBook(ctx *Context) Sample {
	s := &spinningBook{NewBase(ctx, View{Pitch: 30, Radius: 10, Pivot: b3.Vec3{Y: 1}})}
	s.AddGround(10)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.GravityScale = b3.DynamicBody, 0
	book := b3.MakeBoxHull(0.35, 0.08, 0.5)
	// The small parts disturb the spin.
	const spin, small = 5, 0.01
	for i, velocity := range []b3.Vec3{
		{X: spin, Y: small, Z: small},
		{X: small, Y: spin, Z: small},
		{X: small, Y: small, Z: -spin},
	} {
		bodyDef.Position = b3.Vec3{X: 2 * float32(i-1), Y: 2}
		bodyDef.AngularVelocity = velocity
		b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, book)
	}
	return s
}

type gyroscopicTorque struct {
	Base
	body b3.BodyId
}

// newGyroscopicTorque spins a T handle without gravity. The handle turns over
// again and again. This is the Dzhanibekov effect.
func newGyroscopicTorque(ctx *Context) Sample {
	s := &gyroscopicTorque{Base: NewBase(ctx, View{Pitch: 20, Radius: 4, Pivot: b3.Vec3{Y: 2}})}
	s.AddGround(20)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.GravityScale, bodyDef.Position.Y = b3.DynamicBody, 0, 2
	bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisX(), -0.5*math.Pi)
	s.body = b3.CreateBody(s.World, &bodyDef)

	// Find the mass once, after the last shape.
	shapeDef.UpdateBodyMass = false
	b3.CreateHullShape(s.body, &shapeDef, mustCylinder(0.6, 0.15, 0, 32))
	b3.CreateHullShape(s.body, &shapeDef, b3.MakeBoxHull(1, 0.05, 0.1))
	s.body.ApplyMassFromShapes()

	// The shapes move the center of mass, so the spin comes after them.
	s.body.SetAngularVelocity(b3.Vec3{X: 0.01, Y: 0.01, Z: 10})
	return s
}

func (s *gyroscopicTorque) Render() {
	s.Base.Render()
	center := s.body.GetWorldCenter()
	s.Print("center %.3g %.3g %.3g", center.X, center.Y, center.Z)
}

type gyroscopicPrecession struct {
	Base
	top b3.BodyId

	// The tip is at the origin of the body, and the top spins around its y axis.
	mass, centerHeight              float32
	spinInertia, transverseInertia  float32
	groundTime, measuredTime        float32
	azimuth, turned, expectedToTurn float32
	rate                            float32
}

// newGyroscopicPrecession spins 64 tops. It compares one of them with the
// solution for a heavy top.
func newGyroscopicPrecession(ctx *Context) Sample {
	s := &gyroscopicPrecession{Base: NewBase(ctx, View{Yaw: 40, Pitch: 30, Radius: 75, Pivot: b3.Vec3{Y: 2}})}
	s.AddGround(40)

	const sides, radius, height = 7, 2, 2
	points := []b3.Vec3{{}}
	for i := range sides {
		angle := b3.ComputeCosSin(b3.UnwindAngle(2 * math.Pi / sides * float32(i)))
		points = append(points, b3.Vec3{X: radius * angle.Cosine, Y: height, Z: radius * angle.Sine})
	}
	hull := mustHull(points)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	shapeDef.BaseMaterial.RollingResistance = 0.1
	bodyDef.Type = b3.DynamicBody
	bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), 15*degToRad)
	// This spin is faster than the normal limit.
	bodyDef.AllowFastRotation = true
	spin := b3.RotateVector(bodyDef.Rotation, b3.Vec3{Y: 75})

	const count, separation = 8, 6
	for x := range count {
		for z := range count {
			bodyDef.Position = b3.Vec3{X: separation * float32(x-count/2), Y: height, Z: separation * float32(z-count/2)}
			body := b3.CreateBody(s.World, &bodyDef)
			b3.CreateHullShape(body, &shapeDef, hull)
			body.SetAngularVelocity(spin)
			if x == 0 && z == 0 {
				s.top = body
			}
		}
	}

	mass := s.top.GetMassData()
	s.mass, s.centerHeight, s.spinInertia = mass.Mass, mass.Center.Y, mass.Inertia.Cy.Y
	// The top turns around its tip, not around its center of mass.
	s.transverseInertia = 0.5*(mass.Inertia.Cx.X+mass.Inertia.Cz.Z) + mass.Mass*mass.Center.Y*mass.Center.Y
	return s
}

// expectedRate returns the steady precession of a heavy top (Goldstein, 5.7).
// It is the slow root w of a*w*w - momentum*w + torque = 0.
func (s *gyroscopicPrecession) expectedRate(spin, cosTilt float32) float32 {
	momentum := s.spinInertia * spin
	torque := s.mass * s.World.GetGravity().Len() * s.centerHeight
	if momentum <= 0 {
		return 0
	}
	a := s.transverseInertia * cosTilt
	discriminant := momentum*momentum - 4*a*torque
	if a <= 0 || discriminant < 0 {
		// The top is too low or too slow for a steady precession.
		return torque / momentum
	}
	return (momentum - float32(math.Sqrt(float64(discriminant)))) / (2 * a)
}

// state returns the axis of the top, its spin and the rate that it should have.
func (s *gyroscopicPrecession) state() (axis b3.Vec3, spin, expected float32) {
	axis = s.top.GetWorldVector(b3.Vec3AxisY())
	spin = s.top.GetAngularVelocity().Dot(axis)
	return axis, spin, s.expectedRate(spin, axis.Y)
}

func (s *gyroscopicPrecession) Step() {
	s.Base.Step()
	if !s.top.IsAwake() {
		return
	}
	// The solution needs the tip on the ground. The landing also needs time to
	// fade, or it changes the average.
	const landedHeight, settleTime, filterTime = 0.05, 0.5, 1
	timeStep := 1 / s.Context.Settings.Hertz
	axis, _, expected := s.state()
	azimuth := b3.Atan2(-axis.Z, axis.X)
	delta := b3.UnwindAngle(azimuth - s.azimuth)
	s.azimuth = azimuth
	if s.groundTime > settleTime {
		s.turned += delta
		s.expectedToTurn += expected * timeStep
		s.measuredTime += timeStep
		// The rate swings around its mean, so filter it.
		s.rate += timeStep / (timeStep + filterTime) * (delta/timeStep - s.rate)
	}
	if s.top.GetPosition().Y < landedHeight {
		s.groundTime += timeStep
	}
}

func (s *gyroscopicPrecession) Render() {
	s.Base.Render()
	if !s.top.IsAwake() {
		s.Print("the top sleeps")
		return
	}
	axis, spin, expected := s.state()
	tip := s.top.GetPosition()
	s.DrawLine(tip, tip.Add(axis.Mul(5)), b3.ColorYellow)
	s.Print("spin %.1f rad/s, tilt %.1f deg", spin, tiltDegrees(axis))
	s.Print("precession: expected %.4f rad/s, measured %.4f rad/s", expected, s.rate)
	if s.measuredTime == 0 {
		s.Print("waiting for the tip to land")
		return
	}
	wanted, measured := s.expectedToTurn/s.measuredTime, s.turned/s.measuredTime
	s.Print("average of %.1f s: expected %.4f, measured %.4f", s.measuredTime, wanted, measured)
}

// tiltDegrees returns the angle between an axis and the vertical.
func tiltDegrees(axis b3.Vec3) float32 {
	return float32(math.Acos(float64(min(max(axis.Y, -1), 1)))) / degToRad
}

type spinningCapsule struct {
	Base
	body              b3.BodyId
	length, tolerance float32
}

// newSpinningCapsule spins a long capsule on its end. Without the gyroscopic
// torque it does not fall as a real one does.
func newSpinningCapsule(ctx *Context) Sample {
	s := &spinningCapsule{Base: NewBase(ctx, View{Yaw: 30, Pitch: 25, Radius: 15, Pivot: b3.Vec3{Y: 1}}), length: 4}
	s.AddGround(20)
	s.tolerance = s.World.GetIsotropicInertiaTolerance()
	s.spin()
	return s
}

func (s *spinningCapsule) spin() {
	if s.body.IsValid() {
		b3.DestroyBody(s.body)
	}
	// The tolerance is only for the bodies that come after it.
	s.World.SetIsotropicInertiaTolerance(s.tolerance)

	const radius, speed = 0.2, 20
	half := b3.Vec3{Y: 0.5 * s.length}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), 15*degToRad)
	axis := b3.RotateVector(bodyDef.Rotation, b3.Vec3AxisY())
	bodyDef.Position = b3.Vec3{Y: radius}.Add(axis.Mul(half.Y))
	bodyDef.AngularVelocity = axis.Mul(speed)
	s.body = b3.CreateBody(s.World, &bodyDef)
	b3.CreateCapsuleShape(s.body, &shapeDef, &b3.Capsule{Center1: b3.Neg(half), Center2: half, Radius: radius})
}

func (s *spinningCapsule) Panel(c Controls) {
	changed := c.Slider("Length", &s.length, 0, 8)
	changed = c.Slider("Tolerance", &s.tolerance, 0, 1) || changed
	if c.Button("Spin again") || changed {
		s.spin()
	}
}

func (s *spinningCapsule) Render() {
	s.Base.Render()
	torque := "off"
	difference := anisotropy(s.body.GetLocalRotationalInertia())
	if difference > s.tolerance {
		torque = "on"
	}
	center, velocity := s.body.GetWorldCenter(), s.body.GetAngularVelocity()
	axis := s.body.GetWorldVector(b3.Vec3AxisY())
	s.DrawLine(center, center.Add(velocity.Mul(0.2)), b3.ColorYellow)
	s.Print("anisotropy %.2f, gyroscopic torque %s", difference, torque)
	s.Print("tilt %.0f deg, spin %.1f rad/s", tiltDegrees(axis), velocity.Dot(axis))
}

// anisotropy tells how much the inertia differs between the axes. The world
// skips the gyroscopic torque when this is below its tolerance.
func anisotropy(inertia b3.Mat3) float32 {
	mean := (inertia.Cx.X + inertia.Cy.Y + inertia.Cz.Z) / 3
	if mean <= 0 {
		return 0
	}
	diagonal := b3.Vec3{X: inertia.Cx.X - mean, Y: inertia.Cy.Y - mean, Z: inertia.Cz.Z - mean}
	others := b3.Vec3{X: inertia.Cy.X, Y: inertia.Cz.X, Z: inertia.Cz.Y}
	deviation := diagonal.Dot(diagonal) + 2*others.Dot(others)
	return float32(math.Sqrt(float64(2*deviation/3))) / mean
}

type classRing struct{ Base }

// newClassRing spins a ring with a heavy gem at the bottom. The gem climbs,
// and the ring jumps.
func newClassRing(ctx *Context) Sample {
	s := &classRing{NewBase(ctx, View{Yaw: 40, Pitch: 30, Radius: 15, Pivot: b3.Vec3{Y: 2}})}
	s.AddGround(100)

	const ringRadius, tubeRadius, capsuleCount = 1, 0.1, 24
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position.Y = b3.DynamicBody, ringRadius
	bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisX(), 13*degToRad)
	bodyDef.AllowFastRotation, bodyDef.EnableContactRecycling = true, false
	ring := b3.CreateBody(s.World, &bodyDef)

	point := func(i int) b3.Vec3 {
		angle := b3.ComputeCosSin(b3.UnwindAngle(2 * math.Pi / capsuleCount * float32(i)))
		return b3.Vec3{X: angle.Cosine, Y: angle.Sine}.Mul(ringRadius - tubeRadius)
	}
	shapeDef.Density = 1
	for i := range capsuleCount {
		b3.CreateCapsuleShape(ring, &shapeDef, &b3.Capsule{Center1: point(i), Center2: point((i + 1) % capsuleCount), Radius: tubeRadius})
	}
	shapeDef.Density = 2
	b3.CreateSphereShape(ring, &shapeDef, &b3.Sphere{Center: b3.Vec3{Y: -0.65 * ringRadius}, Radius: 0.3})

	ring.SetAngularVelocity(b3.RotateVector(bodyDef.Rotation, b3.Vec3{Y: 100}))
	return s
}

// Step makes many short steps, because the contact points of the ring move
// very fast.
func (s *classRing) Step() {
	const shortSteps, subSteps = 16, 8
	settings := &s.Context.Settings
	hertz, subStepCount := settings.Hertz, settings.SubStepCount
	settings.Hertz, settings.SubStepCount = shortSteps*hertz, subSteps
	for range shortSteps {
		s.Base.Step()
	}
	settings.Hertz, settings.SubStepCount = hertz, subStepCount
}
