package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

// rotationLock says which rotation a body keeps. The axes are world axes.
type rotationLock int

const (
	rotationFree rotationLock = iota
	rotationSpinX
	rotationSpinY
	rotationSpinZ
	rotationFixed
)

func (r rotationLock) String() string {
	return [...]string{"free", "spin x", "spin y", "spin z", "fixed"}[r]
}

type lockedJoints struct {
	Base
	anchor              b3.BodyId
	bodies              []b3.BodyId
	locks               []b3.MotionLockJointId
	lockX, lockY, lockZ bool
	rotation            int
}

// newLockedJoints adds a motion lock to bodies that already have a joint. The
// joint and the lock must work together.
func newLockedJoints(ctx *Context) Sample {
	s := &lockedJoints{
		Base:  NewBase(ctx, View{Pitch: 30, Radius: 40, Pivot: b3.Vec3{Y: 5}}),
		lockX: true, lockY: true, lockZ: true,
	}
	s.AddGround(20)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	s.anchor = b3.CreateBody(s.World, &bodyDef)

	const firstX, spacing, height, ropeLength = -12.5, 5, 10, 2
	bodyDef.Type = b3.DynamicBody
	bodyDef.EnableSleep = false
	shapeDef.Density = 1
	box := b3.MakeBoxHull(1, 1, 0.5)

	// add makes the next box and joins it to the anchor. The pivot is relative
	// to the center of the box.
	add := func(def *b3.JointDef, pivot b3.Vec3) {
		bodyDef.Position = b3.Vec3{X: firstX + spacing*float32(len(s.bodies)), Y: height}
		body := b3.CreateBody(s.World, &bodyDef)
		b3.CreateHullShape(body, &shapeDef, box)
		s.bodies = append(s.bodies, body)
		def.BodyIdA, def.BodyIdB = s.anchor, body
		def.LocalFrameA.P, def.LocalFrameB.P = bodyDef.Position.Add(pivot), pivot
		def.CollideConnected = true
	}
	top, left := b3.Vec3{Y: 1}, b3.Vec3{X: -1}

	distance := b3.DefaultDistanceJointDef()
	bodyDef.AngularDamping = 0.5
	add(&distance.JointDef, top)
	distance.Length = ropeLength
	distance.LocalFrameA.P.Y += ropeLength
	b3.CreateDistanceJoint(s.World, &distance)

	motor := b3.DefaultMotorJointDef()
	add(&motor.JointDef, b3.Vec3{})
	motor.MaxSpringForce, motor.MaxSpringTorque = 1000, 20
	b3.CreateMotorJoint(s.World, &motor)

	prismatic := b3.DefaultPrismaticJointDef()
	add(&prismatic.JointDef, left)
	b3.CreatePrismaticJoint(s.World, &prismatic)

	revolute := b3.DefaultRevoluteJointDef()
	add(&revolute.JointDef, left)
	b3.CreateRevoluteJoint(s.World, &revolute)

	weld := b3.DefaultWeldJointDef()
	add(&weld.JointDef, left)
	weld.AngularHertz, weld.AngularDampingRatio = 2, 0.5
	b3.CreateWeldJoint(s.World, &weld)

	wheel := b3.DefaultWheelJointDef()
	add(&wheel.JointDef, left)
	wheel.SuspensionHertz, wheel.SuspensionDampingRatio = 1, 0.7
	wheel.EnableSuspensionLimit, wheel.LowerSuspensionLimit, wheel.UpperSuspensionLimit = true, -1, 1
	wheel.EnableSpinMotor, wheel.MaxSpinTorque, wheel.SpinSpeed = true, 10, 1
	b3.CreateWheelJoint(s.World, &wheel)

	s.applyLocks()
	return s
}

func (s *lockedJoints) applyLocks() {
	for _, lock := range s.locks {
		b3.DestroyJoint(lock.JointId, true)
	}
	s.locks = nil
	for _, body := range s.bodies {
		s.lock(body)
		body.SetAwake(true)
	}
}

// lock holds a body with a motion lock joint. The joint leaves only the
// rotation about the z axis of its frame, so the frame turns that axis to the
// world axis to keep free. The linear locks turn with the frame.
func (s *lockedJoints) lock(body b3.BodyId) {
	rotation := rotationLock(s.rotation)
	body.SetFixedRotation(rotation == rotationFixed)

	frame := b3.QuatIdentity()
	def := b3.DefaultMotionLockJointDef()
	def.LockLinearX, def.LockLinearY, def.LockLinearZ = s.lockX, s.lockY, s.lockZ
	switch rotation {
	case rotationSpinX:
		frame = b3.MakeQuatFromAxisAngle(b3.Vec3AxisY(), math.Pi/2)
		def.LockLinearX, def.LockLinearZ = s.lockZ, s.lockX
		def.LockAngularXY = true
	case rotationSpinY:
		frame = b3.MakeQuatFromAxisAngle(b3.Vec3AxisX(), -math.Pi/2)
		def.LockLinearY, def.LockLinearZ = s.lockZ, s.lockY
		def.LockAngularXY = true
	case rotationSpinZ:
		def.LockAngularXY = true
	}
	if !def.LockLinearX && !def.LockLinearY && !def.LockLinearZ && !def.LockAngularXY {
		return
	}
	def.BodyIdA, def.BodyIdB = s.anchor, body
	def.LocalFrameA = b3.Transform{P: body.GetWorldCenter(), Q: frame}
	def.LocalFrameB = b3.Transform{P: body.GetLocalCenter(), Q: b3.InvMulQuat(body.GetRotation(), frame)}
	s.locks = append(s.locks, b3.CreateMotionLockJoint(s.World, &def))
}

func (s *lockedJoints) Step() {
	if s.Context.IsKeyDown(KeyL) {
		s.push()
	}
	s.Base.Step()
}

func (s *lockedJoints) push() {
	s.bodies[0].ApplyLinearImpulseToCenter(b3.Vec3{X: 100}, true)
}

func (s *lockedJoints) Render() {
	s.Base.Render()
	s.Print("L: push the first box")
	s.Print("rotation: %v", rotationLock(s.rotation))
}

func (s *lockedJoints) Panel(c Controls) {
	changed := c.Checkbox("Lock X", &s.lockX)
	changed = c.Checkbox("Lock Y", &s.lockY) || changed
	changed = c.Checkbox("Lock Z", &s.lockZ) || changed
	changed = c.IntSlider("Rotation", &s.rotation, int(rotationFree), int(rotationFixed)) || changed
	if changed {
		s.applyLocks()
	}
	if c.Button("Push the first box") {
		s.push()
	}
}

type motionLockJoint struct {
	Base
	bodies []b3.BodyId
	ball   b3.BodyId
}

const (
	platformHeight        = 8
	platformHalfThickness = 0.05
	platformBallRadius    = 0.5
)

// newMotionLockJoint shows what a motion lock can hold: a point, a line, a
// plane, or a plane without tilt. At the back, a light platform carries a
// ball that is ten times heavier.
func newMotionLockJoint(ctx *Context) Sample {
	s := &motionLockJoint{Base: NewBase(ctx, View{Pitch: 20, Radius: 30, Pivot: b3.Vec3{Y: 3}})}
	ground := s.AddGround(20)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.EnableSleep = false

	box := b3.MakeBoxHull(1, 0.5, 0.25)
	for i, lock := range []struct{ x, y, z, rotation bool }{
		{x: true, y: true, z: true},
		{y: true, z: true},
		{y: true},
		{z: true, rotation: true},
	} {
		bodyDef.Position = b3.Vec3{X: -9 + 6*float32(i), Y: 4}
		body := b3.CreateBody(s.World, &bodyDef)
		b3.CreateHullShape(body, &shapeDef, box)
		s.bodies = append(s.bodies, body)

		def := b3.DefaultMotionLockJointDef()
		def.BodyIdA, def.BodyIdB = ground, body
		def.LocalFrameA.P = ground.GetLocalPoint(bodyDef.Position)
		def.CollideConnected = true
		def.LockLinearX, def.LockLinearY, def.LockLinearZ = lock.x, lock.y, lock.z
		def.LockAngularXY = lock.rotation
		b3.CreateMotionLockJoint(s.World, &def)
	}

	const depth = 6
	bodyDef.Position = b3.Vec3{Y: platformHeight, Z: depth}
	platform := b3.CreateBody(s.World, &bodyDef)
	b3.CreateHullShape(platform, &shapeDef, b3.MakeBoxHull(2, platformHalfThickness, 0.5))
	setMass(platform, 1)
	def := b3.DefaultMotionLockJointDef()
	def.BodyIdA, def.BodyIdB = ground, platform
	def.LocalFrameA.P = ground.GetLocalPoint(bodyDef.Position)
	def.LockLinearX, def.LockLinearY, def.LockLinearZ, def.LockAngularXY = true, true, true, true
	b3.CreateMotionLockJoint(s.World, &def)

	bodyDef.Position = b3.Vec3{Y: platformHeight + 1, Z: depth}
	s.ball = b3.CreateBody(s.World, &bodyDef)
	b3.CreateSphereShape(s.ball, &shapeDef, &b3.Sphere{Radius: platformBallRadius})
	setMass(s.ball, 10)
	return s
}

// setMass gives a body a new mass and scales its inertia by the same factor.
func setMass(body b3.BodyId, mass float32) {
	data := body.GetMassData()
	scale := mass / data.Mass
	data.Mass = mass
	data.Inertia.Cx = data.Inertia.Cx.Mul(scale)
	data.Inertia.Cy = data.Inertia.Cy.Mul(scale)
	data.Inertia.Cz = data.Inertia.Cz.Mul(scale)
	body.SetMassData(data)
}

func (s *motionLockJoint) Step() {
	if s.Context.IsKeyDown(KeyL) {
		s.push(5, 2)
	}
	s.Base.Step()
}

// push moves and turns the boxes with the same impulse on each axis.
func (s *motionLockJoint) push(linear, angular float32) {
	for _, body := range s.bodies {
		body.ApplyLinearImpulseToCenter(b3.Vec3{X: linear, Y: linear, Z: linear}, true)
		body.ApplyAngularImpulse(b3.Vec3{X: angular, Y: angular, Z: angular}, true)
	}
}

func (s *motionLockJoint) Render() {
	s.Base.Render()
	s.Print("L: push the boxes")
	const restHeight = platformHeight + platformHalfThickness + platformBallRadius
	s.Print("point, line, plane and flat plane")
	s.Print("10 kg ball on a 1 kg platform: gap %.3f m", s.ball.GetPosition().Y-restHeight)
}

func (s *motionLockJoint) Panel(c Controls) {
	if c.Button("Push") {
		// The key pushes on each step, but the button pushes once, so it is stronger.
		s.push(500, 200)
	}
}
