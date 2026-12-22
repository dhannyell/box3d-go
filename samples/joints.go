package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Joints", "Ball and Chain", newBallAndChain)
	register("Joints", "Bridge", newBridge)
	register("Joints", "Distance Joint", newDistanceJoint)
	register("Joints", "Door", newDoor)
	register("Joints", "Driving", newDriving)
	register("Joints", "Filter Joint", newFilterJoint)
	register("Joints", "Fold Out", newFoldOut)
	register("Joints", "Gear Lift", newGearLift)
	register("Joints", "Locked Joints", newLockedJoints)
	register("Joints", "Motion Lock Joint", newMotionLockJoint)
	register("Joints", "Motor Joint", newMotorJoint)
	register("Joints", "Parallel Spring", newParallelSpring)
	register("Joints", "Prismatic Joint", newPrismaticJoint)
	register("Joints", "Revolute Joint", newRevoluteJoint)
	register("Joints", "Spherical Joint", newSphericalJoint)
	register("Joints", "Spherical Motor Frame", newSphericalMotorFrame)
	register("Joints", "Top Down Friction", newTopDownFriction)
	register("Joints", "Weld Joint", newWeldJoint)
	register("Joints", "Wheel Joint", newWheelJoint)
}

// limitSliders shows the two limits of a joint and keeps them in order.
func limitSliders(c Controls, lower, upper *float32, least, most float32) bool {
	changed := false
	if c.Slider("Lower limit", lower, least, most) {
		*lower, changed = min(*lower, *upper), true
	}
	if c.Slider("Upper limit", upper, least, most) {
		*upper, changed = max(*lower, *upper), true
	}
	return changed
}

// zToY turns the axis of a revolute joint from Z to Y.
func zToY() b3.Quat {
	return b3.ComputeQuatBetweenUnitVectors(b3.Vec3AxisZ(), b3.Vec3AxisY())
}

// hangingBox is a tall box below a joint. Several samples try a joint on it.
type hangingBox struct {
	Base
	body b3.BodyId
}

// newHangingBox makes the box. Pass the returned definition to the joint.
func newHangingBox(ctx *Context, gravityScale, density float32) (hangingBox, b3.JointDef) {
	const halfHeight, height = 1.5, 4
	s := hangingBox{Base: NewBase(ctx, View{Yaw: 45, Pitch: 30, Radius: 15, Pivot: b3.Vec3{Y: 2}})}
	s.AddGround(20)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	anchor := b3.CreateBody(s.World, &bodyDef)

	bodyDef.Type = b3.DynamicBody
	bodyDef.Position = b3.Vec3{Y: height}
	bodyDef.GravityScale = gravityScale
	shapeDef.Density = density
	s.body = b3.CreateBody(s.World, &bodyDef)
	b3.CreateHullShape(s.body, &shapeDef, b3.MakeBoxHull(0.5, halfHeight, 0.25))

	def := b3.DefaultWeldJointDef().JointDef
	def.BodyIdA, def.BodyIdB = anchor, s.body
	def.LocalFrameA.P = b3.Vec3{Y: height + halfHeight + 1}
	def.LocalFrameB.P = b3.Vec3{Y: halfHeight}
	def.DrawScale = 2
	return s, def
}

type distanceJoint struct {
	Base
	anchor               b3.BodyId
	balls                []b3.BodyId
	joints               []b3.DistanceJointId
	def                  b3.DistanceJointDef
	count                int
	tension, compression float32
}

// newDistanceJoint hangs a row of balls. The joint keeps their distance, or
// acts as a spring or a rope.
func newDistanceJoint(ctx *Context) Sample {
	s := &distanceJoint{
		Base:        NewBase(ctx, View{Radius: 40, Pivot: b3.Vec3{Y: 10}}),
		def:         b3.DefaultDistanceJointDef(),
		count:       1,
		tension:     2000,
		compression: 100,
	}
	s.AddGround(20)
	bodyDef := b3.DefaultBodyDef()
	s.anchor = b3.CreateBody(s.World, &bodyDef)

	s.def.Hertz, s.def.DampingRatio = 5, 0.5
	s.def.Length, s.def.MinLength, s.def.MaxLength = 1, 1, 1
	s.build()
	return s
}

func (s *distanceJoint) build() {
	const radius, height = 0.25, 20
	for i, joint := range s.joints {
		b3.DestroyJoint(joint.JointId, false)
		b3.DestroyBody(s.balls[i])
	}
	s.joints, s.balls = nil, nil

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.AngularDamping = 1
	shapeDef.Density = 20
	s.def.LowerSpringForce, s.def.UpperSpringForce = -s.tension, s.compression

	previous := s.anchor
	for i := range s.count {
		bodyDef.Position = b3.Vec3{X: s.def.Length * float32(i+1), Y: height}
		ball := b3.CreateBody(s.World, &bodyDef)
		b3.CreateSphereShape(ball, &shapeDef, &b3.Sphere{Radius: radius})

		pivot := b3.Vec3{X: s.def.Length * float32(i), Y: height}
		s.def.BodyIdA, s.def.BodyIdB = previous, ball
		s.def.LocalFrameA.P = previous.GetLocalPoint(pivot)
		s.joints = append(s.joints, b3.CreateDistanceJoint(s.World, &s.def))
		s.balls = append(s.balls, ball)
		previous = ball
	}
}

func (s *distanceJoint) Panel(c Controls) {
	const shortest, longest = 0.1, 4
	changed := c.Slider("Length", &s.def.Length, shortest, longest)
	changed = c.Checkbox("Spring", &s.def.EnableSpring) || changed
	changed = c.Slider("Tension", &s.tension, 0, 4000) || changed
	changed = c.Slider("Compression", &s.compression, 0, 200) || changed
	changed = c.Slider("Spring hertz", &s.def.Hertz, 0, 15) || changed
	changed = c.Slider("Damping", &s.def.DampingRatio, 0, 4) || changed
	changed = c.Checkbox("Limit", &s.def.EnableLimit) || changed
	changed = limitSliders(c, &s.def.MinLength, &s.def.MaxLength, shortest, longest) || changed
	if changed {
		for _, joint := range s.joints {
			joint.SetLength(s.def.Length)
			joint.EnableSpring(s.def.EnableSpring)
			joint.SetSpringForceRange(-s.tension, s.compression)
			joint.SetSpringHertz(s.def.Hertz)
			joint.SetSpringDampingRatio(s.def.DampingRatio)
			joint.EnableLimit(s.def.EnableLimit)
			joint.SetLengthRange(s.def.MinLength, s.def.MaxLength)
			joint.WakeBodies()
		}
	}
	if c.IntSlider("Count", &s.count, 1, 20) {
		s.build()
	}
}

type filterJoint struct{ Base }

// newFilterJoint makes two boxes that do not collide with each other. The
// joint has no other effect.
func newFilterJoint(ctx *Context) Sample {
	s := &filterJoint{NewBase(ctx, View{Yaw: 45, Pitch: 30, Radius: 15, Pivot: b3.Vec3{Y: 2}})}
	s.AddGround(20)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	box := b3.MakeCubeHull(0.5)
	addBox := func(x float32) b3.BodyId {
		bodyDef.Position = b3.Vec3{X: x, Y: 4}
		body := b3.CreateBody(s.World, &bodyDef)
		b3.CreateHullShape(body, &shapeDef, box)
		return body
	}
	def := b3.DefaultFilterJointDef()
	def.BodyIdA, def.BodyIdB = addBox(-2), addBox(2)
	b3.CreateFilterJoint(s.World, &def)
	return s
}

type motorJoint struct {
	Base
	target, body        b3.BodyId
	joint               b3.MotorJointId
	speed, time         float32
	maxForce, maxTorque float32
}

// newMotorJoint pulls a box to a kinematic target. A second box hangs on a
// spring at its corner.
func newMotorJoint(ctx *Context) Sample {
	s := &motorJoint{
		Base:      NewBase(ctx, View{Radius: 25, Pivot: b3.Vec3{Y: 8}}),
		maxForce:  400000,
		maxTorque: 500000,
	}
	ground := s.AddGround(20)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.KinematicBody
	bodyDef.Position = b3.Vec3{Y: 10}
	s.target = b3.CreateBody(s.World, &bodyDef)

	bodyDef.Type = b3.DynamicBody
	s.body = b3.CreateBody(s.World, &bodyDef)
	b3.CreateHullShape(s.body, &shapeDef, b3.MakeBoxHull(1, 0.25, 0.25))
	def := b3.DefaultMotorJointDef()
	def.BodyIdA, def.BodyIdB = s.target, s.body
	def.LinearHertz, def.LinearDampingRatio = 4, 0.7
	def.AngularHertz, def.AngularDampingRatio = 4, 0.7
	def.MaxSpringForce, def.MaxSpringTorque = s.maxForce, s.maxTorque
	s.joint = b3.CreateMotorJoint(s.World, &def)

	bodyDef.Position = b3.Vec3{X: -2, Y: 2}
	hanging := b3.CreateBody(s.World, &bodyDef)
	b3.CreateHullShape(hanging, &shapeDef, b3.MakeCubeHull(0.5))
	corner := b3.Vec3{X: 0.25, Y: 0.25}
	def = b3.DefaultMotorJointDef()
	def.BodyIdA, def.BodyIdB = ground, hanging
	def.LocalFrameA.P = ground.GetLocalPoint(bodyDef.Position.Add(corner))
	def.LocalFrameB.P = corner
	def.CollideConnected = true
	def.LinearHertz, def.LinearDampingRatio = 7.5, 0.7
	def.AngularHertz, def.AngularDampingRatio = 7.5, 0.7
	def.MaxSpringForce, def.MaxSpringTorque = 200000, 10000
	b3.CreateMotorJoint(s.World, &def)
	return s
}

func (s *motorJoint) Step() {
	timeStep := 1 / s.Context.Settings.Hertz
	s.time += s.speed * timeStep
	path, turn := b3.ComputeCosSin(s.time), b3.ComputeCosSin(2*s.time)
	s.target.SetTargetTransform(b3.WorldTransform{
		P: b3.Vec3{X: 6 * turn.Sine, Y: 10 + 4*path.Sine},
		Q: b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), 2*s.time),
	}, timeStep, true)
	s.Base.Step()
}

func (s *motorJoint) Render() {
	s.Base.Render()
	s.Print("force %.0f, torque %.0f", s.joint.GetConstraintForce().Len(), s.joint.GetConstraintTorque().Len())
}

func (s *motorJoint) Panel(c Controls) {
	c.Slider("Target speed", &s.speed, -5, 5)
	if c.Slider("Max force", &s.maxForce, 0, 1e6) {
		s.joint.SetMaxSpringForce(s.maxForce)
	}
	if c.Slider("Max torque", &s.maxTorque, 0, 1e6) {
		s.joint.SetMaxSpringTorque(s.maxTorque)
	}
	if c.Button("Apply impulse") {
		s.body.ApplyLinearImpulseToCenter(b3.Vec3{X: 1e5}, true)
	}
}

type topDownFriction struct{ Base }

// newTopDownFriction gives each body a motor joint without speed. The joint
// slows the body down, like the floor of a game seen from above.
func newTopDownFriction(ctx *Context) Sample {
	s := &topDownFriction{NewBase(ctx, View{Radius: 26, Pivot: b3.Vec3{Y: 10}})}

	const half, thickness, depth = 10, 0.5, 4
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	walls := b3.CreateBody(s.World, &bodyDef)
	for _, side := range []float32{-half, half} {
		b3.CreateHullShape(walls, &shapeDef, b3.MakeOffsetBoxHull(half, thickness, depth, b3.Vec3{Y: half + side}))
		b3.CreateHullShape(walls, &shapeDef, b3.MakeOffsetBoxHull(thickness, half, depth, b3.Vec3{X: side, Y: half}))
	}

	def := b3.DefaultMotorJointDef()
	def.BodyIdA, def.CollideConnected = walls, true
	def.MaxVelocityForce, def.MaxVelocityTorque = 1000, 1000

	const rows, columns = 10, 10
	capsule := b3.Capsule{Center1: b3.Vec3{X: -0.25}, Center2: b3.Vec3{X: 0.25}, Radius: 0.25}
	cube := b3.MakeCubeHull(0.35)
	bodyDef.Type, bodyDef.GravityScale = b3.DynamicBody, 0
	shapeDef.BaseMaterial.Restitution = 0.8
	for i := range rows * columns {
		bodyDef.Position = b3.Vec3{X: float32(i%columns) - 5, Y: 15 - float32(i/columns)}
		body := b3.CreateBody(s.World, &bodyDef)
		switch i % 4 {
		case 0:
			b3.CreateCapsuleShape(body, &shapeDef, &capsule)
		case 1:
			b3.CreateSphereShape(body, &shapeDef, &b3.Sphere{Radius: 0.35})
		default:
			b3.CreateHullShape(body, &shapeDef, cube)
		}
		def.BodyIdB = body
		def.LocalFrameA.P = bodyDef.Position
		b3.CreateMotorJoint(s.World, &def)
	}
	return s
}

func (s *topDownFriction) Panel(c Controls) {
	if c.Button("Explode") {
		def := b3.DefaultExplosionDef()
		def.Position = b3.Vec3{Y: 10}
		def.Radius, def.Falloff, def.ImpulsePerArea = 10, 5, 10000
		s.World.Explode(&def)
	}
}

type prismaticJoint struct {
	hangingBox
	joint b3.PrismaticJointId
	def   b3.PrismaticJointDef
}

// newPrismaticJoint lets the box slide along one axis.
func newPrismaticJoint(ctx *Context) Sample {
	rig, base := newHangingBox(ctx, 0, 1000)
	s := &prismaticJoint{hangingBox: rig, def: b3.DefaultPrismaticJointDef()}
	base.ConstraintHertz = 120
	s.def.JointDef = base
	s.def.EnableSpring, s.def.Hertz, s.def.DampingRatio = true, 2, 0.7
	s.def.LowerTranslation, s.def.UpperTranslation = -1, 1
	s.def.MaxMotorForce = 20
	s.joint = b3.CreatePrismaticJoint(s.World, &s.def)
	return s
}

func (s *prismaticJoint) Panel(c Controls) {
	changed := c.Checkbox("Limit", &s.def.EnableLimit)
	changed = limitSliders(c, &s.def.LowerTranslation, &s.def.UpperTranslation, -10, 10) || changed
	changed = c.Checkbox("Motor", &s.def.EnableMotor) || changed
	changed = c.Slider("Max force", &s.def.MaxMotorForce, 0, 1e5) || changed
	changed = c.Slider("Motor speed", &s.def.MotorSpeed, -10, 10) || changed
	changed = c.Checkbox("Spring", &s.def.EnableSpring) || changed
	changed = c.Slider("Spring hertz", &s.def.Hertz, 0, 10) || changed
	changed = c.Slider("Damping", &s.def.DampingRatio, 0, 2) || changed
	changed = c.Slider("Target", &s.def.TargetTranslation, -20, 20) || changed
	if !changed {
		return
	}
	s.joint.EnableLimit(s.def.EnableLimit)
	s.joint.SetLimits(s.def.LowerTranslation, s.def.UpperTranslation)
	s.joint.EnableMotor(s.def.EnableMotor)
	s.joint.SetMaxMotorForce(s.def.MaxMotorForce)
	s.joint.SetMotorSpeed(s.def.MotorSpeed)
	s.joint.EnableSpring(s.def.EnableSpring)
	s.joint.SetSpringHertz(s.def.Hertz)
	s.joint.SetSpringDampingRatio(s.def.DampingRatio)
	s.joint.SetTargetTranslation(s.def.TargetTranslation)
	s.joint.WakeBodies()
}

type sphericalJoint struct {
	hangingBox
	joint b3.SphericalJointId
	def   b3.SphericalJointDef

	coneDegrees, lowerDegrees, upperDegrees float32
	targetDegrees                           b3.Vec3
}

// newSphericalJoint lets the box turn about all axes, as a shoulder does.
func newSphericalJoint(ctx *Context) Sample {
	rig, base := newHangingBox(ctx, 0, 100)
	s := &sphericalJoint{
		hangingBox: rig, def: b3.DefaultSphericalJointDef(),
		coneDegrees: 30, lowerDegrees: -35, upperDegrees: 35,
	}
	s.def.JointDef = base
	s.def.EnableSpring, s.def.Hertz, s.def.DampingRatio = true, 2, 0.7
	s.def.ConeAngle = s.coneDegrees * degToRad
	s.def.LowerTwistAngle, s.def.UpperTwistAngle = s.lowerDegrees*degToRad, s.upperDegrees*degToRad
	s.def.MaxMotorTorque = 20
	s.joint = b3.CreateSphericalJoint(s.World, &s.def)
	return s
}

func (s *sphericalJoint) Panel(c Controls) {
	changed := c.Checkbox("Cone limit", &s.def.EnableConeLimit)
	changed = c.Slider("Cone angle", &s.coneDegrees, 0, 90) || changed
	changed = c.Checkbox("Twist limit", &s.def.EnableTwistLimit) || changed
	changed = limitSliders(c, &s.lowerDegrees, &s.upperDegrees, -180, 180) || changed
	changed = c.Checkbox("Motor", &s.def.EnableMotor) || changed
	changed = c.Slider("Max torque", &s.def.MaxMotorTorque, 0, 10000) || changed
	changed = c.Slider("Motor X", &s.def.MotorVelocity.X, -10, 10) || changed
	changed = c.Slider("Motor Y", &s.def.MotorVelocity.Y, -10, 10) || changed
	changed = c.Slider("Motor Z", &s.def.MotorVelocity.Z, -10, 10) || changed
	changed = c.Checkbox("Spring", &s.def.EnableSpring) || changed
	changed = c.Slider("Spring hertz", &s.def.Hertz, 0, 10) || changed
	changed = c.Slider("Damping", &s.def.DampingRatio, 0, 2) || changed
	changed = c.Slider("Target X", &s.targetDegrees.X, -180, 180) || changed
	changed = c.Slider("Target Y", &s.targetDegrees.Y, -180, 180) || changed
	changed = c.Slider("Target Z", &s.targetDegrees.Z, -180, 180) || changed
	if !changed {
		return
	}
	s.joint.EnableConeLimit(s.def.EnableConeLimit)
	s.joint.SetConeLimit(s.coneDegrees * degToRad)
	s.joint.EnableTwistLimit(s.def.EnableTwistLimit)
	s.joint.SetTwistLimits(s.lowerDegrees*degToRad, s.upperDegrees*degToRad)
	s.joint.EnableMotor(s.def.EnableMotor)
	s.joint.SetMaxMotorTorque(s.def.MaxMotorTorque)
	s.joint.SetMotorVelocity(s.def.MotorVelocity)
	s.joint.EnableSpring(s.def.EnableSpring)
	s.joint.SetSpringHertz(s.def.Hertz)
	s.joint.SetSpringDampingRatio(s.def.DampingRatio)

	turnX := b3.MakeQuatFromAxisAngle(b3.Vec3AxisX(), s.targetDegrees.X*degToRad)
	turnY := b3.MakeQuatFromAxisAngle(b3.Vec3AxisY(), s.targetDegrees.Y*degToRad)
	turnZ := b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), s.targetDegrees.Z*degToRad)
	s.joint.SetTargetRotation(b3.MulQuat(turnZ, b3.MulQuat(turnY, turnX)))
	s.joint.WakeBodies()
}

type sphericalMotorFrame struct {
	Base
	base, head b3.BodyId
	joint      b3.SphericalJointId
	def        b3.SphericalJointDef
	baseSpeed  float32
}

// newSphericalMotorFrame puts a motor on a base that can turn. The motor
// velocity is in the frame of the base.
func newSphericalMotorFrame(ctx *Context) Sample {
	s := &sphericalMotorFrame{
		Base: NewBase(ctx, View{Yaw: 45, Pitch: 25, Radius: 12, Pivot: b3.Vec3{Y: 3}}),
		def:  b3.DefaultSphericalJointDef(),
	}
	s.AddGround(20)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Rotation = b3.ComputeQuatBetweenUnitVectors(b3.Vec3AxisY(), b3.Vec3AxisX())
	bodyDef.Type = b3.KinematicBody
	bodyDef.Position = b3.Vec3{Y: 2}
	s.base = b3.CreateBody(s.World, &bodyDef)
	b3.CreateHullShape(s.base, &shapeDef, b3.MakeBoxHull(1.4, 0.3, 0.3))

	bodyDef.Type, bodyDef.GravityScale = b3.DynamicBody, 0
	bodyDef.Position = b3.Vec3{Y: 4}
	s.head = b3.CreateBody(s.World, &bodyDef)
	b3.CreateHullShape(s.head, &shapeDef, b3.MakeCubeHull(0.5))
	b3.CreateHullShape(s.head, &shapeDef, b3.MakeOffsetBoxHull(0.1, 0.1, 0.25, b3.Vec3{Z: 0.75}))

	s.def.BodyIdA, s.def.BodyIdB = s.base, s.head
	s.def.LocalFrameA.P = b3.Vec3{X: -2}
	s.def.DrawScale = 1.5
	s.def.EnableMotor, s.def.MaxMotorTorque, s.def.MotorVelocity = true, 1000, b3.Vec3AxisZ()
	s.joint = b3.CreateSphericalJoint(s.World, &s.def)
	return s
}

func (s *sphericalMotorFrame) Render() {
	s.Base.Render()
	relative := s.head.GetAngularVelocity().Sub(s.base.GetAngularVelocity())
	actual := b3.InvRotateVector(s.base.GetRotation(), relative)
	target := s.def.MotorVelocity
	s.Print("target velocity %.2f %.2f %.2f", target.X, target.Y, target.Z)
	s.Print("actual velocity %.2f %.2f %.2f", actual.X, actual.Y, actual.Z)
}

func (s *sphericalMotorFrame) Panel(c Controls) {
	if c.Slider("Base speed", &s.baseSpeed, -5, 5) {
		s.base.SetAngularVelocity(b3.Vec3{Y: s.baseSpeed})
	}
	changed := c.Slider("Max torque", &s.def.MaxMotorTorque, 0, 1000)
	changed = c.Slider("Motor X", &s.def.MotorVelocity.X, -5, 5) || changed
	changed = c.Slider("Motor Y", &s.def.MotorVelocity.Y, -5, 5) || changed
	changed = c.Slider("Motor Z", &s.def.MotorVelocity.Z, -5, 5) || changed
	if changed {
		s.joint.SetMaxMotorTorque(s.def.MaxMotorTorque)
		s.joint.SetMotorVelocity(s.def.MotorVelocity)
		s.joint.WakeBodies()
	}
}

type parallelSpring struct {
	Base
	joint b3.ParallelJointId
	def   b3.ParallelJointDef
}

// newParallelSpring holds the tilt of a box. The box can still move and turn
// about the vertical axis.
func newParallelSpring(ctx *Context) Sample {
	s := &parallelSpring{
		Base: NewBase(ctx, View{Yaw: 45, Pitch: 30, Radius: 15, Pivot: b3.Vec3{Y: 2}}),
		def:  b3.DefaultParallelJointDef(),
	}
	const extent, wallHeight, thickness = 20, 5, 0.1
	ground := s.AddGround(extent)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	walls := b3.CreateBody(s.World, &bodyDef)
	for _, side := range []float32{-extent, extent} {
		b3.CreateHullShape(walls, &shapeDef,
			b3.MakeOffsetBoxHull(thickness, wallHeight, extent, b3.Vec3{X: side, Y: wallHeight}))
		b3.CreateHullShape(walls, &shapeDef,
			b3.MakeOffsetBoxHull(extent, wallHeight, thickness, b3.Vec3{Y: wallHeight, Z: side}))
	}

	bodyDef.Type = b3.DynamicBody
	bodyDef.Position = b3.Vec3{Y: 4}
	bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisX(), 45*degToRad)
	body := b3.CreateBody(s.World, &bodyDef)
	b3.CreateHullShape(body, &shapeDef, b3.MakeBoxHull(0.5, 1.5, 0.25))

	// The joint keeps the Z axes of the two frames parallel. Both frames point
	// up at the start, so the joint holds the tilt of the box.
	s.def.BodyIdA, s.def.BodyIdB = ground, body
	s.def.LocalFrameA.Q = zToY()
	s.def.LocalFrameB.Q = b3.InvMulQuat(bodyDef.Rotation, s.def.LocalFrameA.Q)
	s.def.CollideConnected = true
	s.def.Hertz, s.def.DampingRatio = 10, 0.7
	s.joint = b3.CreateParallelJoint(s.World, &s.def)
	return s
}

func (s *parallelSpring) Panel(c Controls) {
	changed := c.Slider("Spring hertz", &s.def.Hertz, 0, 10)
	changed = c.Slider("Damping", &s.def.DampingRatio, 0, 2) || changed
	if changed {
		s.joint.SetSpringHertz(s.def.Hertz)
		s.joint.SetSpringDampingRatio(s.def.DampingRatio)
		s.joint.WakeBodies()
	}
}

type revoluteJoint struct {
	hangingBox
	joint b3.RevoluteJointId
	def   b3.RevoluteJointDef

	lowerDegrees, upperDegrees, targetDegrees float32
}

// newRevoluteJoint lets the box turn about one axis, as a hinge does.
func newRevoluteJoint(ctx *Context) Sample {
	rig, base := newHangingBox(ctx, 1, 1000)
	s := &revoluteJoint{
		hangingBox: rig, def: b3.DefaultRevoluteJointDef(),
		lowerDegrees: -35, upperDegrees: 35,
	}
	s.def.JointDef = base
	s.def.Hertz, s.def.DampingRatio, s.def.MaxSpringTorque = 2, 0.7, 50000
	s.def.LowerAngle, s.def.UpperAngle = s.lowerDegrees*degToRad, s.upperDegrees*degToRad
	s.def.MaxMotorTorque = 5000
	s.joint = b3.CreateRevoluteJoint(s.World, &s.def)
	return s
}

func (s *revoluteJoint) Render() {
	s.Base.Render()
	mass := s.body.GetMassData()
	velocity := s.body.GetLinearVelocity()
	spin := b3.InvRotateVector(s.body.GetRotation(), s.body.GetAngularVelocity())
	kinetic := 0.5 * (mass.Mass*velocity.LenSq() + spin.Dot(b3.MulMV(mass.Inertia, spin)))
	potential := -mass.Mass * s.World.GetGravity().Dot(s.body.GetWorldCenter())
	s.Print("angle %.1f degrees", s.joint.GetAngle()*180/math.Pi)
	s.Print("kinetic %.0f, potential %.0f, total %.0f", kinetic, potential, kinetic+potential)
}

func (s *revoluteJoint) Panel(c Controls) {
	changed := c.Checkbox("Limit", &s.def.EnableLimit)
	changed = limitSliders(c, &s.lowerDegrees, &s.upperDegrees, -180, 180) || changed
	changed = c.Checkbox("Motor", &s.def.EnableMotor) || changed
	changed = c.Slider("Max torque", &s.def.MaxMotorTorque, 0, 50000) || changed
	changed = c.Slider("Motor speed", &s.def.MotorSpeed, -10, 10) || changed
	changed = c.Checkbox("Spring", &s.def.EnableSpring) || changed
	changed = c.Slider("Spring hertz", &s.def.Hertz, 0, 10) || changed
	changed = c.Slider("Damping", &s.def.DampingRatio, 0, 2) || changed
	changed = c.Slider("Spring torque", &s.def.MaxSpringTorque, 0, 5e5) || changed
	changed = c.Slider("Target", &s.targetDegrees, -180, 180) || changed
	if !changed {
		return
	}
	s.joint.EnableLimit(s.def.EnableLimit)
	s.joint.SetLimits(s.lowerDegrees*degToRad, s.upperDegrees*degToRad)
	s.joint.EnableMotor(s.def.EnableMotor)
	s.joint.SetMaxMotorTorque(s.def.MaxMotorTorque)
	s.joint.SetMotorSpeed(s.def.MotorSpeed)
	s.joint.EnableSpring(s.def.EnableSpring)
	s.joint.SetSpringHertz(s.def.Hertz)
	s.joint.SetSpringDampingRatio(s.def.DampingRatio)
	s.joint.SetMaxSpringTorque(s.def.MaxSpringTorque)
	s.joint.SetTargetAngle(s.targetDegrees * degToRad)
	s.joint.WakeBodies()
}

type weldJoint struct {
	hangingBox
	joint b3.WeldJointId
	def   b3.WeldJointDef
}

// newWeldJoint holds the box in place. Zero hertz makes the weld rigid.
func newWeldJoint(ctx *Context) Sample {
	rig, base := newHangingBox(ctx, 0, 1000)
	s := &weldJoint{hangingBox: rig, def: b3.DefaultWeldJointDef()}
	base.ConstraintHertz = 240
	s.def.JointDef = base
	s.def.AngularHertz, s.def.AngularDampingRatio = 2, 0.7
	s.joint = b3.CreateWeldJoint(s.World, &s.def)
	return s
}

func (s *weldJoint) Panel(c Controls) {
	changed := c.Slider("Linear hertz", &s.def.LinearHertz, 0, 10)
	changed = c.Slider("Linear damping", &s.def.LinearDampingRatio, 0, 2) || changed
	changed = c.Slider("Angular hertz", &s.def.AngularHertz, 0, 10) || changed
	changed = c.Slider("Angular damping", &s.def.AngularDampingRatio, 0, 2) || changed
	if changed {
		s.joint.SetLinearHertz(s.def.LinearHertz)
		s.joint.SetLinearDampingRatio(s.def.LinearDampingRatio)
		s.joint.SetAngularHertz(s.def.AngularHertz)
		s.joint.SetAngularDampingRatio(s.def.AngularDampingRatio)
		s.joint.WakeBodies()
	}
}

type wheelJoint struct {
	Base
	joint b3.WheelJointId
	def   b3.WheelJointDef

	lowerDegrees, upperDegrees, targetDegrees float32
}

// newWheelJoint shows one wheel with its suspension, motor and steering.
func newWheelJoint(ctx *Context) Sample {
	s := &wheelJoint{
		Base:         NewBase(ctx, View{Yaw: 25, Pitch: 20, Radius: 7, Pivot: b3.Vec3{Y: 2}}),
		def:          b3.DefaultWheelJointDef(),
		lowerDegrees: -45, upperDegrees: 45,
	}
	const mountHeight, width, radius, sides = 2, 0.25, 0.4, 12
	ground := s.AddGround(20)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.Position = b3.Vec3{Y: mountHeight}
	bodyDef.Rotation = b3.ComputeQuatBetweenUnitVectors(b3.Vec3AxisY(), b3.Vec3AxisZ())
	wheel := b3.CreateBody(s.World, &bodyDef)
	b3.CreateHullShape(wheel, &shapeDef, mustCylinder(width, radius, -width/2, sides))

	// The X axis of frame A is the suspension. The Z axis of frame B is the axle.
	s.def.BodyIdA, s.def.BodyIdB = ground, wheel
	s.def.LocalFrameA.P = ground.GetLocalPoint(bodyDef.Position)
	s.def.LocalFrameA.Q = b3.ComputeQuatBetweenUnitVectors(b3.Vec3AxisX(), b3.Vec3AxisY())
	s.def.LocalFrameB.Q = zToY()
	s.def.CollideConnected = true
	s.def.EnableSuspensionSpring = false
	s.def.SuspensionHertz, s.def.SuspensionDampingRatio = 2, 0.7
	s.def.LowerSuspensionLimit, s.def.UpperSuspensionLimit = -1, 1
	s.def.MaxSpinTorque = 20
	s.def.SteeringHertz, s.def.SteeringDampingRatio, s.def.MaxSteeringTorque = 1, 0.7, 20
	s.def.LowerSteeringLimit, s.def.UpperSteeringLimit = s.lowerDegrees*degToRad, s.upperDegrees*degToRad
	s.joint = b3.CreateWheelJoint(s.World, &s.def)
	return s
}

func (s *wheelJoint) Render() {
	s.Base.Render()
	s.Print("steering %.1f degrees", s.joint.GetSteeringAngle()*180/math.Pi)
}

func (s *wheelJoint) Panel(c Controls) {
	changed := c.Checkbox("Suspension", &s.def.EnableSuspensionSpring)
	changed = c.Slider("Suspension hertz", &s.def.SuspensionHertz, 0, 10) || changed
	changed = c.Slider("Suspension damping", &s.def.SuspensionDampingRatio, 0, 2) || changed
	changed = c.Checkbox("Suspension limit", &s.def.EnableSuspensionLimit) || changed
	changed = limitSliders(c, &s.def.LowerSuspensionLimit, &s.def.UpperSuspensionLimit, -10, 10) || changed
	changed = c.Checkbox("Motor", &s.def.EnableSpinMotor) || changed
	changed = c.Slider("Motor torque", &s.def.MaxSpinTorque, 0, 100) || changed
	changed = c.Slider("Motor speed", &s.def.SpinSpeed, -10, 10) || changed
	changed = c.Checkbox("Steering", &s.def.EnableSteering) || changed
	changed = c.Slider("Steering hertz", &s.def.SteeringHertz, 0, 10) || changed
	changed = c.Slider("Steering damping", &s.def.SteeringDampingRatio, 0, 2) || changed
	changed = c.Slider("Steering torque", &s.def.MaxSteeringTorque, 0, 100) || changed
	changed = c.Slider("Steering target", &s.targetDegrees, -90, 90) || changed
	changed = c.Checkbox("Steering limit", &s.def.EnableSteeringLimit) || changed
	changed = c.Slider("Steering min", &s.lowerDegrees, -90, 0) || changed
	changed = c.Slider("Steering max", &s.upperDegrees, 0, 90) || changed
	if !changed {
		return
	}
	s.joint.EnableSuspension(s.def.EnableSuspensionSpring)
	s.joint.SetSuspensionHertz(s.def.SuspensionHertz)
	s.joint.SetSuspensionDampingRatio(s.def.SuspensionDampingRatio)
	s.joint.EnableSuspensionLimit(s.def.EnableSuspensionLimit)
	s.joint.SetSuspensionLimits(s.def.LowerSuspensionLimit, s.def.UpperSuspensionLimit)
	s.joint.EnableSpinMotor(s.def.EnableSpinMotor)
	s.joint.SetMaxSpinTorque(s.def.MaxSpinTorque)
	s.joint.SetSpinMotorSpeed(s.def.SpinSpeed)
	s.joint.EnableSteering(s.def.EnableSteering)
	s.joint.SetSteeringHertz(s.def.SteeringHertz)
	s.joint.SetSteeringDampingRatio(s.def.SteeringDampingRatio)
	s.joint.SetMaxSteeringTorque(s.def.MaxSteeringTorque)
	s.joint.SetTargetSteeringAngle(s.targetDegrees * degToRad)
	s.joint.EnableSteeringLimit(s.def.EnableSteeringLimit)
	s.joint.SetSteeringLimits(s.lowerDegrees*degToRad, s.upperDegrees*degToRad)
	s.joint.WakeBodies()
}

const doorHalfWidth, doorHalfHeight = 0.75, 1.5

type door struct {
	Base
	ground, door b3.BodyId
	hinges       []b3.RevoluteJointId
	twoHinges    bool
	enableLimit  bool
	impulse      float32

	hertz, damping float32
	separation     [2]float32
}

// newDoor hits a heavy door hard, to show how well its hinges hold.
func newDoor(ctx *Context) Sample {
	s := &door{
		Base:        NewBase(ctx, View{Yaw: 45, Pitch: 30, Radius: 15, Pivot: b3.Vec3{Y: 2}}),
		enableLimit: true,
		impulse:     50000,
		hertz:       120,
	}
	s.ground = s.AddGround(20)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.Position = b3.Vec3{Y: doorHalfHeight}
	bodyDef.GravityScale = 2
	s.door = b3.CreateBody(s.World, &bodyDef)
	b3.CreateHullShape(s.door, &shapeDef, b3.MakeBoxHull(doorHalfWidth, doorHalfHeight, 0.1))
	s.hang()
	return s
}

func (s *door) hang() {
	for _, hinge := range s.hinges {
		b3.DestroyJoint(hinge.JointId, true)
	}
	s.hinges, s.separation = nil, [2]float32{}

	def := b3.DefaultRevoluteJointDef()
	def.BodyIdA, def.BodyIdB = s.ground, s.door
	def.LocalFrameA.Q, def.LocalFrameB.Q = zToY(), zToY()
	def.ConstraintHertz, def.ConstraintDampingRatio = s.hertz, s.damping
	def.DrawScale = 2
	def.EnableSpring, def.Hertz, def.DampingRatio = true, 1, 0.5
	def.EnableLimit = s.enableLimit
	def.LowerAngle, def.UpperAngle = -90*degToRad, 90*degToRad

	heights := []float32{0}
	if s.twoHinges {
		heights = append(heights, 2*doorHalfHeight)
	}
	for _, height := range heights {
		def.LocalFrameA.P = s.ground.GetLocalPoint(b3.Vec3{X: -doorHalfWidth, Y: height})
		def.LocalFrameB.P = b3.Vec3{X: -doorHalfWidth, Y: height - doorHalfHeight}
		s.hinges = append(s.hinges, b3.CreateRevoluteJoint(s.World, &def))
	}
}

func (s *door) Step() {
	s.Base.Step()
	for i, hinge := range s.hinges {
		s.separation[i] = max(s.separation[i], hinge.GetLinearSeparation())
	}
}

func (s *door) Render() {
	s.Base.Render()
	for i := range s.hinges {
		s.Print("hinge %d: largest gap %.4f m", i+1, s.separation[i])
	}
}

func (s *door) Panel(c Controls) {
	if c.Button("Hit the door") {
		edge := s.door.GetWorldPoint(b3.Vec3{X: doorHalfWidth})
		s.door.ApplyLinearImpulse(b3.Vec3{Z: -s.impulse}, edge, true)
		s.separation = [2]float32{}
	}
	c.Slider("Impulse", &s.impulse, 1000, 1e5)
	if c.Checkbox("Two hinges", &s.twoHinges) {
		s.hang()
	}
	changed := c.Checkbox("Limit", &s.enableLimit)
	changed = c.Slider("Joint hertz", &s.hertz, 15, 240) || changed
	changed = c.Slider("Joint damping", &s.damping, 0, 10) || changed
	if changed {
		for _, hinge := range s.hinges {
			hinge.EnableLimit(s.enableLimit)
			hinge.SetConstraintTuning(s.hertz, s.damping)
			hinge.WakeBodies()
		}
	}
}

type foldOut struct{ Base }

// newFoldOut folds six plates together. Each hinge has a strong motor without
// speed, so the plates keep their angles.
func newFoldOut(ctx *Context) Sample {
	s := &foldOut{NewBase(ctx, View{Yaw: 20, Pitch: 10, Radius: 28, Pivot: b3.Vec3{Y: 7}})}

	const plateCount, halfWidth, spacing = 6, 2, 1.0
	previous := s.AddGround(20)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	shapeDef.Density *= 2
	plate := b3.MakeBoxHull(halfWidth, 0.1, 0.25)

	def := b3.DefaultRevoluteJointDef()
	def.LocalFrameA.Q, def.LocalFrameB.Q = zToY(), zToY()
	def.DrawScale, def.ConstraintHertz = 0.5, 240
	def.EnableMotor, def.MaxMotorTorque = true, 1000
	side := float32(-halfWidth)
	for i := range plateCount {
		bodyDef.Position = b3.Vec3{Y: spacing * (float32(i) + 0.5)}
		body := b3.CreateBody(s.World, &bodyDef)
		b3.CreateHullShape(body, &shapeDef, plate)

		pivot := b3.Vec3{X: side, Y: spacing * float32(i)}
		def.BodyIdA, def.BodyIdB = previous, body
		def.LocalFrameA.P, def.LocalFrameB.P = previous.GetLocalPoint(pivot), body.GetLocalPoint(pivot)
		b3.CreateRevoluteJoint(s.World, &def)
		previous, side = body, -side
	}
	return s
}

type ballAndChain struct{ Base }

// newBallAndChain hangs a heavy ball on a chain of capsules.
func newBallAndChain(ctx *Context) Sample {
	s := &ballAndChain{NewBase(ctx, View{Pitch: 15, Radius: 50, Pivot: b3.Vec3{Y: -15}})}

	const linkCount, half, ballRadius = 32, 0.5, 2
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	parent := b3.CreateBody(s.World, &bodyDef)
	bodyDef.Type = b3.DynamicBody

	// A weak motor without speed works as friction in the joint.
	def := b3.DefaultSphericalJointDef()
	def.EnableMotor, def.MaxMotorTorque = true, 10
	def.LocalFrameB.P = b3.Vec3{X: -half}
	link := b3.Capsule{Center1: b3.Vec3{X: -half}, Center2: b3.Vec3{X: half}, Radius: 0.125}
	for i := range linkCount {
		bodyDef.Position = b3.Vec3{X: float32(1+2*i) * half}
		body := b3.CreateBody(s.World, &bodyDef)
		b3.CreateCapsuleShape(body, &shapeDef, &link)
		def.BodyIdA, def.BodyIdB = parent, body
		b3.CreateSphericalJoint(s.World, &def)
		def.LocalFrameA.P = b3.Vec3{X: half}
		parent = body
	}

	bodyDef.Position = b3.Vec3{X: 2*linkCount*half + ballRadius}
	ball := b3.CreateBody(s.World, &bodyDef)
	b3.CreateSphereShape(ball, &shapeDef, &b3.Sphere{Radius: ballRadius})
	def.BodyIdA, def.BodyIdB = parent, ball
	def.LocalFrameB.P = b3.Vec3{X: -ballRadius}
	b3.CreateSphericalJoint(s.World, &def)
	return s
}

type bridge struct {
	Base
	planks       []b3.BodyId
	gravityScale float32
}

// newBridge joins each plank to the next one at two corners.
func newBridge(ctx *Context) Sample {
	s := &bridge{
		Base:         NewBase(ctx, View{Pitch: 20, Radius: 35, Pivot: b3.Vec3{Y: 10}}),
		gravityScale: 1,
	}
	s.AddGround(60)

	const plankCount, half, height = 150, 0.125, 20
	left := float32(-plankCount * half)
	plank := b3.MakeBoxHull(half, 0.125, 0.5)
	shapeDef := b3.DefaultShapeDef()
	shapeDef.Density = 20

	def := b3.DefaultSphericalJointDef()
	def.ConstraintHertz = 1000
	def.EnableSpring, def.Hertz, def.DampingRatio = true, 2, 1
	join := func(a, b b3.BodyId, x float32) {
		def.BodyIdA, def.BodyIdB = a, b
		for _, z := range []float32{-0.5, 0.5} {
			pivot := b3.Vec3{X: x, Y: height, Z: z}
			def.LocalFrameA.P, def.LocalFrameB.P = a.GetLocalPoint(pivot), b.GetLocalPoint(pivot)
			b3.CreateSphericalJoint(s.World, &def)
		}
	}

	bodyDef := b3.DefaultBodyDef()
	ground := b3.CreateBody(s.World, &bodyDef)
	bodyDef.Type = b3.DynamicBody
	bodyDef.LinearDamping, bodyDef.AngularDamping = 0.1, 0.1
	previous := ground
	for i := range plankCount {
		x := left + 2*half*float32(i)
		bodyDef.Position = b3.Vec3{X: x + half, Y: height}
		body := b3.CreateBody(s.World, &bodyDef)
		b3.CreateHullShape(body, &shapeDef, plank)
		join(previous, body, x)
		s.planks = append(s.planks, body)
		previous = body
	}
	join(previous, ground, -left)
	return s
}

func (s *bridge) Panel(c Controls) {
	if c.Slider("Gravity", &s.gravityScale, -1, 1) {
		for _, plank := range s.planks {
			plank.SetGravityScale(s.gravityScale)
			plank.SetAwake(true)
		}
	}
}
