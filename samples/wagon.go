package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

// gait is how fast the horse goes.
type gait int

const (
	gaitBack gait = iota
	gaitHalt
	gaitWalk
	gaitTrot
	gaitCanter
	gaitGallop
	gaitCount
)

func (g gait) String() string {
	return [...]string{"back", "halt", "walk", "trot", "canter", "gallop"}[g]
}

var (
	// gaitSpeed is in meters per second.
	gaitSpeed = [gaitCount]float32{-1, 0, 1.6, 4, 7, 12}
	// gaitDraft is the largest pull, as a part of the weight of the wagon.
	gaitDraft = [gaitCount]float32{0.1, 0, 0.1, 0.15, 0.2, 0.25}
)

// The sizes of the wagon, in meters. The origin is on the ground, between the
// axles. X looks forward and Z looks to the right.
const (
	wagonFrontRadius   = 0.45
	wagonRearRadius    = 0.55
	wagonHalfTire      = 0.04
	wagonHalfTrack     = 0.725
	wagonAxle          = 1.0
	wagonWheelbase     = 2 * wagonAxle
	wagonTravel        = 0.2 // of the suspension
	wagonRestLength    = 0.3 // where the spring has no force
	wagonKingboltY     = wagonFrontRadius + wagonTravel
	wagonShaftLength   = 2.75
	horseTugDistance   = 1.65 // from the kingbolt to the harness
	horseTugHeight     = 1.1
	horseHalfStride    = 0.5 * 1.4
	horsePitchHertz    = 3
	wagonRingPoints    = 12
	wagonWheelCount    = 4
	wagonDraftGain     = 5 // 1/s
	wagonHoldback      = 0.15
	wagonStrainSpeed   = 0.5
	wagonStrainTime    = 3.0
	wagonStrainRest    = 6.0
	wagonSteerRate     = math.Pi / 6
	wagonMaxSteer      = math.Pi / 4
	wagonMaxLateral    = 0.35 // the hardest turn of the horse, in g
	wagonMaxGround     = 85 * degToRad
	wagonBumperFactor  = 0.1
	wagonRollingFactor = 0.02
)

// wagonBits is the category of the wagon. Its own casts skip it.
const wagonBits uint64 = 1 << 62

// kingbolt is where the front axle turns, in the chassis.
var kingbolt = b3.Vec3{X: wagonAxle, Y: wagonKingboltY}

// wagonTuning holds what the user can change. The forces are parts of the
// weight, so a heavier wagon drives the same.
type wagonTuning struct {
	mass, horseMass                     float32
	suspensionHertz, suspensionDamping  float32
	friction, brakeForce                float32
	antiRollHertz, strainDraft, pulling float32
}

func defaultWagonTuning() wagonTuning {
	return wagonTuning{
		mass: 700, horseMass: 100,
		suspensionHertz: 2, suspensionDamping: 1,
		friction: 0.55, brakeForce: 0.5,
		antiRollHertz: 1, strainDraft: 0.6, pulling: 1,
	}
}

// wagonInput is what the driver wants. A positive steer turns left.
type wagonInput struct {
	gait  gait
	steer float32
	brake bool
}

// wagonWheel is not a body. It is a shape cast and, while it finds ground, a
// tire joint between the ground and the chassis.
type wagonWheel struct {
	radius float32
	mount  b3.Vec3 // with the front axle straight
	front  bool

	joint      b3.TireJointId
	ground     b3.BodyId
	steer      float32 // of the joint
	brakeForce float32

	grounded      bool
	contactPoint  b3.Vec3
	contactNormal b3.Vec3
	suspension    float32 // from the mount to the hub
	normalForce   float32
	saturated     bool

	// The rotation is only for the drawing.
	spinAngle, spinSpeed float32
}

// horseFrames are the joint frames that hold the horse on its feet.
type horseFrames struct{ legA, legB, shaftB, tugA, tugB b3.Transform }

// wagon is a horse and a wagon with four wheels. The front axle turns around
// the kingbolt. The horse pulls there, with a force along the shafts.
//
// The horse is a capsule. A joint to a static anchor is its legs: it holds the
// height and the pitch that the hooves give. Two joints to the chassis are the
// shafts. They act only across the ground.
type wagon struct {
	world         b3.WorldId
	tuning        wagonTuning
	tuningChanged bool
	weight        float32

	chassis b3.BodyId
	wheels  [wagonWheelCount]wagonWheel

	rollAnchor b3.BodyId
	rollJoint  b3.ParallelJointId
	rollUp     b3.Vec3

	horse, horseAnchor     b3.BodyId
	legs, shafts, tugs     b3.MotionLockJointId
	frames                 horseFrames
	horsePose              b3.Transform // at the ground, under the harness
	hooves                 [2]b3.Vec3   // front and back
	hoofGrounded           [2]bool
	shaftPitch, horsePitch springValue
	targetShaftPitch       float32
	shaftDirection         b3.Vec3

	gait         gait
	brake        bool
	steer, speed float32
	draftForce   float32

	// A stalled horse digs in and pulls harder for a short time. Then it must
	// rest.
	strain, strainTime float32
	strainSpent        bool
}

// springValue moves to a target like a damped spring.
type springValue struct{ value, rate float32 }

// toward takes one implicit step, which is stable at any time step. A step of
// zero jumps to the target.
func (s *springValue) toward(target, hertz, timeStep float32) {
	if timeStep == 0 {
		s.value, s.rate = target, 0
		return
	}
	const dampingRatio = 1
	omega := 2 * math.Pi * hertz
	turn := omega * timeStep
	s.rate = (s.rate + turn*omega*(target-s.value)) / (1 + 2*dampingRatio*turn + turn*turn)
	s.value += timeStep * s.rate
}

func newWagon(world b3.WorldId, position b3.Vec3, rotation b3.Quat, tuning wagonTuning) *wagon {
	w := &wagon{world: world, tuning: tuning, gait: gaitHalt, brake: true}
	bodyDef := b3.DefaultBodyDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.Name = "wagon"
	bodyDef.Position, bodyDef.Rotation = position, rotation
	w.chassis = b3.CreateBody(world, &bodyDef)

	// One hull covers the wheels. Its nose goes into the horse, so a tree cannot
	// get between them. The hull has no mass.
	const rear, shoulder, nose, halfWidth, bottom, top, noseBottom = -1.6, 1.25, 3, 0.8, 0.57, 1.75, 1.2
	var points []b3.Vec3
	for _, z := range []float32{-halfWidth, halfWidth} {
		points = append(points,
			b3.Vec3{X: rear, Y: bottom, Z: z}, b3.Vec3{X: rear, Y: top, Z: z},
			b3.Vec3{X: shoulder, Y: bottom, Z: z}, b3.Vec3{X: shoulder, Y: top, Z: z})
	}
	points = append(points, b3.Vec3{X: nose, Y: noseBottom}, b3.Vec3{X: nose, Y: top})
	shapeDef := b3.DefaultShapeDef()
	shapeDef.Density = 0
	shapeDef.Filter.CategoryBits = wagonBits
	shapeDef.BaseMaterial.Friction = wagonBumperFactor
	b3.CreateHullShape(w.chassis, &shapeDef, mustHull(points))

	// The mass is that of a flat bed, with a low center because of the wheels and
	// the axles.
	const bedX, bedY, bedZ = 1.6, 0.2, 0.6
	mass := b3.ComputeHullMass(b3.MakeBoxHull(bedX, bedY, bedZ), tuning.mass/(8*bedX*bedY*bedZ))
	mass.Center = b3.Vec3{X: -0.1, Y: 0.8}
	w.chassis.SetMassData(mass)
	w.weight = tuning.mass * world.GetGravity().Len()

	for i := range w.wheels {
		wheel := &w.wheels[i]
		wheel.front = i < 2
		wheel.radius = wagonRearRadius
		x, z := float32(-wagonAxle), float32(-wagonHalfTrack)
		if wheel.front {
			wheel.radius, x = wagonFrontRadius, wagonAxle
		}
		if i%2 == 1 {
			z = wagonHalfTrack
		}
		wheel.mount = b3.Vec3{X: x, Y: wheel.radius + wagonTravel, Z: z}
		wheel.suspension = wagonTravel
	}
	w.placeHorse(0)
	w.createHorse()
	return w
}

func (w *wagon) destroy() {
	for _, body := range []b3.BodyId{w.rollAnchor, w.horse, w.horseAnchor, w.chassis} {
		if body.IsValid() {
			b3.DestroyBody(body)
		}
	}
}

func (w *wagon) setTuning(tuning wagonTuning) { w.tuning, w.tuningChanged = tuning, true }

func (w *wagon) kingboltPoint() b3.Vec3 { return w.chassis.GetWorldPoint(kingbolt) }

func (w *wagon) up() b3.Vec3 { return b3.Neg(w.world.GetGravity()).Normalize() }

func aroundY(angle float32) b3.Quat { return b3.MakeQuatFromAxisAngle(b3.Vec3AxisY(), angle) }

// heading is the horizontal direction of the front axle.
func (w *wagon) heading() b3.Vec3 {
	heading := b3.RotateVector(b3.MulQuat(w.chassis.GetRotation(), aroundY(w.steer)), b3.Vec3AxisX())
	heading.Y = 0
	return heading.Normalize()
}

func wagonFilter() b3.QueryFilter {
	return b3.QueryFilter{CategoryBits: wagonBits, MaskBits: ^wagonBits}
}

// castHoof finds the ground under a hoof. The ray starts high, so a hoof on a
// slope starts outside the ground.
func (w *wagon) castHoof(point, up b3.Vec3) (b3.Vec3, bool) {
	const above, below = 2 * horseTugHeight, 2*horseTugHeight + horseTugDistance
	ray := w.world.CastRayClosest(b3.MulAdd(point, above, up), up.Mul(-(above + below)), wagonFilter())
	return ray.Point, ray.Hit && ray.Fraction > 0
}

// placeHorse finds the pose of the horse. The harness is at a fixed height above
// the hooves, and that gives the pitch of the shafts. The hooves move with the
// pitch, so the function repeats the search.
func (w *wagon) placeHorse(timeStep float32) {
	const minShaft, maxShaft = -25 * degToRad, 45 * degToRad
	const minPitch, maxPitch, stride = -25 * degToRad, 35 * degToRad, 2 * horseHalfStride
	up, bolt, heading := w.up(), w.kingboltPoint(), w.heading()
	minRise, maxRise := stride*tan(minPitch), stride*tan(maxPitch)

	pitch := w.targetShaftPitch
	fore, hind := float32(-horseTugHeight), float32(-horseTugHeight)
	for range 3 {
		under := b3.MulAdd(bolt, horseTugDistance*cos(pitch), heading)
		front, frontHit := w.castHoof(b3.MulAdd(under, horseHalfStride, heading), up)
		back, backHit := w.castHoof(b3.MulAdd(under, -horseHalfStride, heading), up)
		w.hoofGrounded = [2]bool{frontHit, backHit}
		if !frontHit && !backHit {
			break
		}
		// A hoof without ground takes the height of the other hoof.
		if !frontHit {
			front = back
		} else if !backHit {
			back = front
		}
		fore, hind = front.Sub(bolt).Dot(up), back.Sub(bolt).Dot(up)

		// A hoof over a hole floats. The horse does not fall on its nose.
		if rise := fore - hind; rise < minRise {
			fore = hind + minRise
		} else if rise > maxRise {
			hind = fore - maxRise
		}
		sine := (0.5*(fore+hind) + horseTugHeight) / horseTugDistance
		pitch = asin(b3.ClampFloat(sine, sin(minShaft), sin(maxShaft)))
	}

	// The legs are soft, so a step in the ground does not make a jump.
	w.targetShaftPitch = pitch
	w.shaftPitch.toward(pitch, horsePitchHertz, timeStep)
	pitch = b3.ClampFloat(w.shaftPitch.value, minShaft, maxShaft)
	w.horsePitch.toward(atan2(fore-hind, stride), horsePitchHertz, timeStep)

	w.shaftDirection = b3.Blend2(cos(pitch), heading, sin(pitch), up)
	reach := horseTugDistance * cos(pitch)
	yaw := atan2(-heading.Z, heading.X)
	w.horsePose = b3.Transform{
		P: bolt.Add(b3.Blend2(reach, heading, horseTugDistance*sin(pitch)-horseTugHeight, up)),
		Q: b3.MulQuat(aroundY(yaw), b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), w.horsePitch.value)),
	}
	w.hooves = [2]b3.Vec3{
		bolt.Add(b3.Blend2(reach+horseHalfStride, heading, fore, up)),
		bolt.Add(b3.Blend2(reach-horseHalfStride, heading, hind, up)),
	}
}

func (w *wagon) createHorse() {
	const radius, height, halfLength = 0.4, 1.55, 1.1
	barrel := b3.Capsule{
		Center1: b3.Vec3{X: radius - halfLength, Y: height},
		Center2: b3.Vec3{X: halfLength - radius, Y: height},
		Radius:  radius,
	}

	// The legs carry the horse, so it needs no gravity.
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.Name = "horse"
	bodyDef.Position, bodyDef.Rotation = w.horsePose.P, w.horsePose.Q
	bodyDef.LinearVelocity = w.chassis.GetWorldPointVelocity(w.horsePose.P)
	bodyDef.AngularVelocity = w.chassis.GetAngularVelocity()
	bodyDef.GravityScale = 0
	w.horse = b3.CreateBody(w.world, &bodyDef)
	shapeDef.Density = w.tuning.horseMass / b3.ComputeCapsuleMass(&barrel, 1).Mass
	shapeDef.Filter.CategoryBits = wagonBits
	shapeDef.BaseMaterial.Friction = wagonBumperFactor
	shapeDef.BaseMaterial.CustomColor = b3.ColorSaddleBrown
	b3.CreateCapsuleShape(w.horse, &shapeDef, &barrel)

	anchorDef := b3.DefaultBodyDef()
	anchorDef.Name = "horse anchor"
	anchorDef.Position = w.horsePose.P
	w.horseAnchor = b3.CreateBody(w.world, &anchorDef)
	w.frames = w.computeFrames()

	// The legs hold the height, the pitch and the roll. The horse can move over
	// the ground and turn.
	legDef := b3.DefaultMotionLockJointDef()
	legDef.BodyIdA, legDef.BodyIdB = w.horseAnchor, w.horse
	legDef.LocalFrameA, legDef.LocalFrameB = w.frames.legA, w.frames.legB
	legDef.LockLinearZ, legDef.LockAngularXY = true, true
	w.legs = b3.CreateMotionLockJoint(w.world, &legDef)

	// The shafts keep the horse at its distance from the kingbolt.
	shaftDef := b3.DefaultMotionLockJointDef()
	shaftDef.BodyIdA, shaftDef.BodyIdB = w.chassis, w.horse
	shaftDef.LocalFrameA = b3.Transform{P: kingbolt, Q: b3.QuatIdentity()}
	shaftDef.LocalFrameB = w.frames.shaftB
	shaftDef.LockLinearX, shaftDef.LockLinearZ = true, true
	w.shafts = b3.CreateMotionLockJoint(w.world, &shaftDef)

	// The harness keeps the horse in line with the front axle.
	tugDef := b3.DefaultMotionLockJointDef()
	tugDef.BodyIdA, tugDef.BodyIdB = w.chassis, w.horse
	tugDef.LocalFrameA, tugDef.LocalFrameB = w.frames.tugA, w.frames.tugB
	tugDef.LockLinearZ = true
	w.tugs = b3.CreateMotionLockJoint(w.world, &tugDef)
}

// zAxisUp turns the Z axis of a joint frame to Y.
func zAxisUp() b3.Quat { return b3.MakeQuatFromAxisAngle(b3.Vec3AxisX(), -0.5*math.Pi) }

func (w *wagon) computeFrames() horseFrames {
	chassis, anchor := w.chassis.GetTransform(), w.horseAnchor.GetTransform()

	// The legs push along the up axis of the chassis. The shafts leave only that
	// direction free, so the joints do not work against each other.
	steer := aroundY(w.steer)
	legs := b3.MulQuat(b3.MulQuat(chassis.Q, steer), zAxisUp())
	tug := b3.MulAdd(kingbolt, horseTugDistance, b3.RotateVector(steer, b3.Vec3AxisX()))
	return horseFrames{
		legA:   b3.InvMulTransforms(anchor, b3.Transform{P: w.horsePose.P, Q: legs}),
		legB:   b3.Transform{Q: b3.InvMulQuat(w.horsePose.Q, legs)},
		shaftB: b3.Transform{P: b3.InvTransformPoint(w.horsePose, w.kingboltPoint()), Q: b3.QuatIdentity()},
		tugA:   b3.Transform{P: tug, Q: steer},
		tugB:   b3.Transform{P: b3.InvTransformPoint(w.horsePose, b3.TransformPoint(chassis, tug)), Q: b3.QuatIdentity()},
	}
}

// updateHorseJoints moves the joint frames to the new pose of the horse.
func (w *wagon) updateHorseJoints() {
	// The anchor follows, because a frame far from its body is not exact.
	const maxAnchorDistance = 10
	if w.horsePose.P.Distance(w.horseAnchor.GetPosition()) > maxAnchorDistance {
		w.horseAnchor.SetTransform(w.horsePose.P, b3.QuatIdentity())
	}

	next := w.computeFrames()
	set := func(old *b3.Transform, frame b3.Transform, apply func(b3.Transform)) {
		// A small change is not important, and without it the wagon can sleep.
		if old.P.Distance(frame.P) > 1e-3 || float32(math.Abs(float64(b3.DotQuat(old.Q, frame.Q)))) < 1-1e-6 {
			apply(frame)
			*old = frame
		}
	}
	set(&w.frames.legA, next.legA, w.legs.SetLocalFrameA)
	set(&w.frames.legB, next.legB, w.legs.SetLocalFrameB)
	set(&w.frames.shaftB, next.shaftB, w.shafts.SetLocalFrameB)
	set(&w.frames.tugA, next.tugA, w.tugs.SetLocalFrameA)
	set(&w.frames.tugB, next.tugB, w.tugs.SetLocalFrameB)
}

func (w *wagon) wheelSteer(wheel *wagonWheel) float32 {
	if wheel.front {
		return w.steer
	}
	return 0
}

// wheelMount is where the wheel is at full compression. The front axle turns
// around the kingbolt with its two wheels.
func (w *wagon) wheelMount(wheel *wagonWheel) b3.Vec3 {
	arm := wheel.mount.Sub(kingbolt)
	if !wheel.front {
		return wheel.mount
	}
	return kingbolt.Add(b3.RotateVector(aroundY(w.steer), arm))
}

// wheelFrame is the joint frame of a wheel. X goes up along the suspension and Z
// goes along the axle.
func (w *wagon) wheelFrame(wheel *wagonWheel) b3.Transform {
	upright := b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), 0.5*math.Pi)
	return b3.Transform{P: w.wheelMount(wheel), Q: b3.MulQuat(aroundY(w.wheelSteer(wheel)), upright)}
}

type wheelContact struct {
	ground        b3.BodyId
	point, normal b3.Vec3
}

// castWheel moves a ring down from the mount and finds the ground. A ring finds a
// rock in front of the wheel, so the wheel rolls over it.
func (w *wagon) castWheel(wheel *wagonWheel) (wheelContact, bool) {
	chassis := w.chassis.GetTransform()
	up := b3.RotateVector(chassis.Q, b3.Vec3AxisY())
	forward := b3.RotateVector(b3.MulQuat(chassis.Q, aroundY(w.wheelSteer(wheel))), b3.Vec3AxisX())

	ringRadius := wheel.radius - wagonHalfTire
	var ring [wagonRingPoints]b3.Vec3
	for i := range ring {
		angle := 2 * math.Pi / wagonRingPoints * float32(i)
		ring[i] = b3.Blend2(ringRadius*cos(angle), up, ringRadius*sin(angle), forward)
	}

	// The cast starts above the mount and goes a little past the full extension.
	lift := 0.5 * wheel.radius
	reach := lift + wagonTravel + 0.05
	mount := w.wheelMount(wheel)
	origin := b3.TransformPoint(chassis, b3.MulAdd(mount, lift, b3.Vec3AxisY()))
	var hit b3.CastHit
	found := false
	w.world.CastShape(origin, &b3.ShapeProxy{Points: ring[:], Radius: wagonHalfTire}, up.Mul(-reach), wagonFilter(),
		func(closest b3.CastHit) float32 {
			hit, found = closest, true
			return closest.Fraction
		})
	if !found {
		return wheelContact{}, false
	}

	minUp := cos(wagonMaxGround)
	if hit.Fraction > 0 {
		// The ring has corners but the wheel is round. So the normal goes from the
		// contact to the hub, and keeps only its lean to the side.
		axle := b3.Cross(forward, up)
		hub := b3.MulAdd(origin, -hit.Fraction*reach, up)
		toHub := hub.Sub(hit.Point)
		distance, inPlane := b3.GetLengthAndNormalize(b3.MulSub(toHub, toHub.Dot(axle), axle))
		normal, lean := hit.Normal, hit.Normal.Dot(axle)
		upright := sqrt(max(0, 1-lean*lean))
		if distance > 0.5*wheel.radius {
			normal = b3.Blend2(upright, inPlane, lean, axle)
		}
		if normal.Dot(up) >= minUp {
			point := b3.MulAdd(hub, -(ringRadius*upright + wagonHalfTire), normal)
			return wheelContact{hit.ShapeId.GetBody(), point, normal}, true
		}
	}

	// The ring started in the ground or touched a wall. A ray finds the ground
	// below the hub.
	from := b3.TransformPoint(chassis, b3.MulAdd(mount, lift+wheel.radius, b3.Vec3AxisY()))
	ray := w.world.CastRayClosest(from, up.Mul(-(reach + 2*wheel.radius)), wagonFilter())
	if !ray.Hit || ray.Fraction <= 0 || ray.Normal.Dot(up) < minUp {
		return wheelContact{}, false
	}
	return wheelContact{ray.ShapeId.GetBody(), ray.Point, ray.Normal}, true
}

// updateWheel casts a wheel and moves its joint to the new contact.
func (w *wagon) updateWheel(wheel *wagonWheel) {
	contact, grounded := w.castWheel(wheel)
	valid := wheel.joint.IsValid()
	wheel.grounded = grounded
	if !grounded {
		if valid {
			b3.DestroyJoint(wheel.joint.JointId, false)
		}
		return
	}
	wheel.contactPoint, wheel.contactNormal = contact.point, contact.normal

	steer, brakeForce := w.wheelSteer(wheel), float32(0)
	if w.brake && !wheel.front {
		brakeForce = w.tuning.brakeForce * w.weight
	}
	localPoint := contact.ground.GetLocalPoint(contact.point)
	if valid && !w.tuningChanged && wheel.ground == contact.ground {
		wheel.joint.SetContact(localPoint, contact.normal)
		if wheel.steer != steer {
			wheel.joint.SetLocalFrameB(w.wheelFrame(wheel))
		}
		if wheel.brakeForce != brakeForce {
			wheel.joint.SetBrakeForce(brakeForce)
		}
		wheel.steer, wheel.brakeForce = steer, brakeForce
		return
	}

	// A new ground needs a new joint. It takes the impulses of the old joint, so
	// the wheel does not drop.
	def := b3.DefaultTireJointDef()
	if valid {
		def.SuspensionImpulse = wheel.joint.GetSuspensionImpulse()
		def.StopImpulse = wheel.joint.GetStopImpulse()
		def.LateralImpulse = wheel.joint.GetLateralImpulse()
		def.RollingImpulse = wheel.joint.GetRollingImpulse()
		b3.DestroyJoint(wheel.joint.JointId, false)
	}
	def.BodyIdA, def.BodyIdB = contact.ground, w.chassis
	def.LocalFrameA.P = localPoint
	def.LocalFrameB = w.wheelFrame(wheel)
	def.CollideConnected = true
	def.Normal = contact.normal
	def.Radius, def.HalfWidth = wheel.radius, wagonHalfTire
	def.MaxSuspensionLength, def.RestLength = wagonTravel, wagonRestLength
	def.SuspensionHertz, def.SuspensionDampingRatio = w.tuning.suspensionHertz, w.tuning.suspensionDamping
	// Less damping up than down lets a wheel climb without a push to the chassis.
	def.BumpDampingRatio = 0.15 * w.tuning.suspensionDamping
	def.MaxSuspensionForce = w.weight
	def.BumpStopHertz, def.BumpStopDampingRatio = 5, 1
	def.LateralFriction, def.RollingFriction = w.tuning.friction, w.tuning.friction
	def.RollingResistance = wagonRollingFactor
	def.BrakeForce = brakeForce
	wheel.joint = b3.CreateTireJoint(w.world, &def)
	wheel.ground, wheel.steer, wheel.brakeForce = contact.ground, steer, brakeForce
}

// updateRoll holds the wagon level across the ground, so it does not tip over.
// The pitch stays free for the hills.
func (w *wagon) updateRoll() {
	if w.tuning.antiRollHertz <= 0 {
		if w.rollAnchor.IsValid() {
			b3.DestroyBody(w.rollAnchor)
		}
		return
	}

	var ground b3.Vec3
	for i := range w.wheels {
		if w.wheels[i].grounded {
			ground = ground.Add(w.wheels[i].contactNormal)
		}
	}
	if ground.LenSq() == 0 {
		ground = w.up()
	}
	forward := w.chassis.GetWorldVector(b3.Vec3AxisX())
	length, up := b3.GetLengthAndNormalize(b3.MulSub(ground, ground.Dot(forward), forward))
	const minLength = 0.1
	if length < minLength && w.rollJoint.IsValid() {
		up = w.rollUp // the wagon points straight up or down
	}

	frame := b3.Transform{Q: b3.ComputeQuatBetweenUnitVectors(b3.Vec3AxisZ(), up)}
	if !w.rollJoint.IsValid() {
		bodyDef := b3.DefaultBodyDef()
		bodyDef.Name = "wagon roll anchor"
		bodyDef.Position = w.chassis.GetPosition()
		w.rollAnchor = b3.CreateBody(w.world, &bodyDef)

		def := b3.DefaultParallelJointDef()
		def.BodyIdA, def.BodyIdB = w.rollAnchor, w.chassis
		def.LocalFrameA = frame
		def.LocalFrameB = b3.Transform{P: w.chassis.GetMassData().Center, Q: zAxisUp()}
		def.Hertz, def.DampingRatio = w.tuning.antiRollHertz, 1
		// Gravity gives the same torque against a fall.
		def.MaxTorque = w.weight * wagonHalfTrack
		w.rollJoint, w.rollUp = b3.CreateParallelJoint(w.world, &def), up
		return
	}
	if w.tuningChanged {
		w.rollJoint.SetSpringHertz(w.tuning.antiRollHertz)
	}
	if up.Dot(w.rollUp) < 0.99999 {
		w.rollJoint.SetLocalFrameA(frame)
		w.rollUp = up
	}
}

// update drives the wagon. Call it before the step of the world.
func (w *wagon) update(input wagonInput, timeStep float32) {
	// The horse takes a fast turn wider.
	forward := w.chassis.GetWorldVector(b3.Vec3AxisX())
	speed := w.chassis.GetLinearVelocity().Dot(forward)
	turn := wagonWheelbase * wagonMaxLateral * w.world.GetGravity().Len()
	maxSteer := float32(wagonMaxSteer)
	if speed*speed*tan(maxSteer) > turn {
		maxSteer = atan2(turn, speed*speed)
	}
	maxTurn := wagonSteerRate * timeStep
	steer := w.steer + b3.ClampFloat(b3.ClampFloat(input.steer, -maxSteer, maxSteer)-w.steer, -maxTurn, maxTurn)

	if !w.chassis.IsAwake() {
		// A parked wagon sleeps until the driver does something.
		if input.gait == gaitHalt && steer == w.steer && input.brake == w.brake && !w.tuningChanged {
			w.gait = gaitHalt
			return
		}
		w.chassis.SetAwake(true)
	}
	w.gait, w.brake, w.steer = input.gait, input.brake, steer

	for i := range w.wheels {
		w.updateWheel(&w.wheels[i])
	}
	w.updateRoll()
	w.placeHorse(timeStep)
	w.updateHorseJoints()
	w.tuningChanged = false
	w.pull(timeStep)
}

// pull applies the force of the horse. The force goes along the shafts.
func (w *wagon) pull(timeStep float32) {
	bolt := w.kingboltPoint()
	w.speed = w.chassis.GetWorldPointVelocity(bolt).Dot(w.shaftDirection)
	target := gaitSpeed[w.gait]

	straining := target > 0 && w.speed < wagonStrainSpeed && !w.strainSpent
	strainTarget := float32(0)
	if straining {
		strainTarget = 1
		w.strainTime += timeStep
		w.strainSpent = w.strainTime >= wagonStrainTime
	} else {
		w.strainTime = max(w.strainTime-wagonStrainTime/wagonStrainRest*timeStep, 0)
		w.strainSpent = w.strainSpent && w.strainTime > 0
	}
	// The horse needs half a second to dig in.
	maxChange := 2 * timeStep
	w.strain += b3.ClampFloat(strainTarget-w.strain, -maxChange, maxChange)

	w.draftForce = 0
	if w.gait == gaitHalt {
		return
	}
	draft := w.tuning.pulling * gaitDraft[w.gait]
	draft += w.strain * max(w.tuning.strainDraft-draft, 0)
	force := w.tuning.mass * wagonDraftGain * (target - w.speed)
	w.draftForce = b3.ClampFloat(force, -wagonHoldback*w.weight, draft*w.weight)
	w.chassis.ApplyForce(w.shaftDirection.Mul(w.draftForce), bolt, true)
}

// readResults gets the forces and turns the wheels. Call it after the step of the
// world.
func (w *wagon) readResults(timeStep float32) {
	for i := range w.wheels {
		wheel := &w.wheels[i]
		if !wheel.joint.IsValid() {
			wheel.grounded, wheel.saturated, wheel.normalForce = false, false, 0
			wheel.suspension = wagonTravel
		} else {
			wheel.suspension = b3.ClampFloat(wheel.joint.GetSuspensionLength(), 0, wagonTravel)
			wheel.normalForce = wheel.joint.GetNormalForce()
			wheel.saturated = wheel.joint.IsSaturated()

			// A wheel with a locked brake slides and does not turn.
			hub := w.wheelPose(wheel)
			forward := b3.RotateVector(b3.MulQuat(w.chassis.GetRotation(), aroundY(w.wheelSteer(wheel))), b3.Vec3AxisX())
			wheel.spinSpeed = -w.chassis.GetWorldPointVelocity(hub.P).Dot(forward) / wheel.radius
			if wheel.saturated && w.brake && !wheel.front {
				wheel.spinSpeed = 0
			}
		}
		wheel.spinAngle = b3.UnwindAngle(wheel.spinAngle + wheel.spinSpeed*timeStep)
	}
}

// wheelPose is the hub of a wheel in the world. Z goes along the axle.
func (w *wagon) wheelPose(wheel *wagonWheel) b3.Transform {
	hub := b3.MulSub(w.wheelMount(wheel), wheel.suspension, b3.Vec3AxisY())
	spin := b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), wheel.spinAngle)
	return b3.MulTransforms(w.chassis.GetTransform(), b3.Transform{P: hub, Q: b3.MulQuat(aroundY(w.wheelSteer(wheel)), spin)})
}

func sin(angle float32) float32  { return float32(math.Sin(float64(angle))) }
func cos(angle float32) float32  { return float32(math.Cos(float64(angle))) }
func tan(angle float32) float32  { return float32(math.Tan(float64(angle))) }
func asin(sine float32) float32  { return float32(math.Asin(float64(sine))) }
func atan2(y, x float32) float32 { return float32(math.Atan2(float64(y), float64(x))) }
func sqrt(x float32) float32     { return float32(math.Sqrt(float64(x))) }
