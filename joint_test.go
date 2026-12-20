package b3

import (
	"fmt"
	"hash/fnv"
	"math"
	"strings"
	"testing"
)

// pickNumber returns one of n numbers that start at low.
func pickNumber(pick, divisor, n int, low, step float32) float32 {
	return low + float32(step*float32(pick/divisor%n))
}

func pickRotation(pick int) Quat {
	return NormalizeQuat(Quat{V: Vec3{
		X: pickNumber(pick, 1, 5, -0.4, 0.2),
		Y: pickNumber(pick, 5, 3, -0.3, 0.3),
		Z: pickNumber(pick, 15, 7, -0.9, 0.3),
	}, S: 1})
}

// pickJoint fills the common part of a definition. Most joints start at rest.
// The others must pull their bodies together first.
func pickJoint(def JointDef, bodyIdA, bodyIdB BodyId, pick int) JointDef {
	def.BodyIdA, def.BodyIdB = bodyIdA, bodyIdB
	def.UserData = pick
	def.LocalFrameA.P = pickPlace(pick/3, 1).Mul(0.2)
	if pick%5 != 0 {
		def.LocalFrameA.Q = pickRotation(pick / 11)
	}
	if pick%8 == 0 {
		def.LocalFrameB.P = pickPlace(pick/17, 1).Mul(0.1)
		def.LocalFrameB.Q = pickRotation(pick / 19)
	} else {
		def.LocalFrameB = InvMulTransforms(bodyIdB.GetTransform(), MulTransforms(bodyIdA.GetTransform(), def.LocalFrameA))
		def.LocalFrameB.Q = NormalizeQuat(def.LocalFrameB.Q)
	}
	if pick%3 == 0 {
		def.ForceThreshold = pickNumber(pick, 7, 9, 0, 600)
	}
	if pick%7 == 0 {
		def.TorqueThreshold = pickNumber(pick, 9, 9, 0, 150)
	}
	if pick%11 == 0 {
		def.ConstraintHertz = pickNumber(pick, 13, 5, 0, 30)
	}
	if pick%13 == 0 {
		def.ConstraintDampingRatio = pickNumber(pick, 11, 4, 1, 1)
	}
	def.CollideConnected = pick%9 < 3
	def.DrawScale = pickNumber(pick, 3, 4, 0.5, 0.6)
	return def
}

func createTraceJoint(worldId WorldId, bodyIdA, bodyIdB BodyId, pick, part int) JointId {
	spring, limit, motor := part%2 == 0, part/2%3 != 0, part/6%3 == 0
	hertz, damping := pickNumber(part, 18, 5, 0, 2.5), pickNumber(part, 90, 4, 0, 0.5)
	lower, upper := pickNumber(part, 23, 5, -1, 0.25), pickNumber(part, 29, 6, 0, 0.25)
	strength, speed := pickNumber(part, 31, 6, 0, 400), pickNumber(part, 37, 5, -4, 2)
	switch pick % 13 {
	case 0:
		def := DefaultDistanceJointDef()
		def.JointDef = pickJoint(def.JointDef, bodyIdA, bodyIdB, pick/13)
		// Two anchors at one point have no axis.
		def.LocalFrameB.P = Vec3{}
		def.Length = pickNumber(part, 41, 6, 0.3, 0.3)
		def.EnableSpring = part%4 != 0
		def.Hertz, def.DampingRatio = hertz, damping
		if part%5 == 0 {
			def.LowerSpringForce = -strength
		}
		if part%7 == 0 {
			def.UpperSpringForce = 0.5 * strength
		}
		def.EnableLimit = limit
		def.MinLength, def.MaxLength = 1+lower, 1+upper
		if part%11 == 0 {
			def.MaxLength = def.MinLength
		}
		def.EnableMotor = motor
		def.MaxMotorForce, def.MotorSpeed = 4*strength, speed
		return CreateDistanceJoint(worldId, &def).JointId
	case 1:
		def := DefaultFilterJointDef()
		def.JointDef = pickJoint(def.JointDef, bodyIdA, bodyIdB, pick/13)
		return CreateFilterJoint(worldId, &def)
	case 2:
		def := DefaultPrismaticJointDef()
		def.JointDef = pickJoint(def.JointDef, bodyIdA, bodyIdB, pick/13)
		def.EnableSpring = spring
		def.Hertz, def.DampingRatio, def.TargetTranslation = hertz, damping, 0.5*speed
		def.EnableLimit = limit
		def.LowerTranslation, def.UpperTranslation = lower, upper
		def.EnableMotor = motor
		def.MaxMotorForce, def.MotorSpeed = 4*strength, speed
		return CreatePrismaticJoint(worldId, &def).JointId
	case 3:
		def := DefaultRevoluteJointDef()
		def.JointDef = pickJoint(def.JointDef, bodyIdA, bodyIdB, pick/13)
		def.EnableSpring = spring
		def.Hertz, def.DampingRatio, def.TargetAngle = hertz, damping, speed
		if part%5 == 0 {
			def.MaxSpringTorque = strength
		}
		def.EnableLimit = limit
		def.LowerAngle, def.UpperAngle = lower, upper
		if part%13 == 0 {
			def.LowerAngle, def.UpperAngle = upper, 4*lower
		}
		def.EnableMotor = motor
		def.MaxMotorTorque, def.MotorSpeed = strength, 2*speed
		return CreateRevoluteJoint(worldId, &def).JointId
	case 4:
		def := DefaultSphericalJointDef()
		def.JointDef = pickJoint(def.JointDef, bodyIdA, bodyIdB, pick/13)
		def.EnableSpring = spring
		def.Hertz, def.DampingRatio, def.TargetRotation = hertz, damping, pickRotation(part/43)
		def.EnableConeLimit, def.ConeAngle = part%5 < 3, upper
		def.EnableTwistLimit = limit
		def.LowerTwistAngle, def.UpperTwistAngle = lower, upper
		def.EnableMotor = motor
		def.MaxMotorTorque, def.MotorVelocity = strength, Vec3{X: speed, Y: upper, Z: lower}
		return CreateSphericalJoint(worldId, &def).JointId
	case 5:
		def := DefaultMotorJointDef()
		def.JointDef = pickJoint(def.JointDef, bodyIdA, bodyIdB, pick/13)
		def.LinearVelocity = Vec3{X: speed, Y: upper, Z: lower}
		if motor {
			def.MaxVelocityForce = 4 * strength
		}
		def.AngularVelocity = Vec3{X: lower, Y: speed, Z: upper}
		if part%3 == 0 {
			def.MaxVelocityTorque = strength
		}
		def.LinearHertz, def.LinearDampingRatio = hertz, damping
		if spring {
			def.MaxSpringForce = 8 * strength
		}
		def.AngularHertz, def.AngularDampingRatio = hertz, 0.5*damping
		if limit {
			def.MaxSpringTorque = 2 * strength
		}
		return CreateMotorJoint(worldId, &def).JointId
	case 6:
		def := DefaultParallelJointDef()
		def.JointDef = pickJoint(def.JointDef, bodyIdA, bodyIdB, pick/13)
		def.Hertz, def.DampingRatio = hertz, damping
		if spring {
			def.MaxTorque = strength
		}
		return CreateParallelJoint(worldId, &def).JointId
	case 7:
		def := DefaultMotionLockJointDef()
		def.JointDef = pickJoint(def.JointDef, bodyIdA, bodyIdB, pick/13)
		if part%3 == 0 {
			// An anchor at the center of mass cannot turn body B.
			def.LocalFrameB.P = Vec3{}
		}
		def.LockLinearX, def.LockLinearY, def.LockLinearZ = spring, limit, part%5 < 3
		def.LockAngularXY = part%7 < 4
		return CreateMotionLockJoint(worldId, &def).JointId
	case 8:
		def := DefaultWheelJointDef()
		// An odd number starts the joint at rest. Its mass is too old for a wheel
		// that is far from its axis, which tears the world apart.
		def.JointDef = pickJoint(def.JointDef, bodyIdA, bodyIdB, pick/13|1)
		def.ForceThreshold, def.TorqueThreshold = 4*strength, 0.5*strength
		def.EnableSuspensionSpring = spring
		def.SuspensionHertz, def.SuspensionDampingRatio = hertz, damping
		def.EnableSuspensionLimit = limit
		def.LowerSuspensionLimit, def.UpperSuspensionLimit = lower, upper
		def.EnableSpinMotor = motor
		def.MaxSpinTorque, def.SpinSpeed = strength, 2*speed
		def.EnableSteering = part%5 < 3
		def.SteeringHertz, def.SteeringDampingRatio = 2*hertz, damping
		def.TargetSteeringAngle, def.MaxSteeringTorque = 0.5*speed, strength
		def.EnableSteeringLimit = part%7 < 4
		def.LowerSteeringLimit, def.UpperSteeringLimit = lower, upper
		return CreateWheelJoint(worldId, &def).JointId
	case 9:
		def := DefaultMoverJointDef()
		def.JointDef = pickJoint(def.JointDef, bodyIdA, bodyIdB, pick/13)
		def.LinearVelocity = Vec3{X: speed, Y: upper, Z: lower}
		def.MaxForce = 4 * strength
		return CreateMoverJoint(worldId, &def).JointId
	case 10:
		def := DefaultPogoJointDef()
		def.JointDef = pickJoint(def.JointDef, bodyIdA, bodyIdB, pick/13)
		def.Normal = RotateVector(pickRotation(part/43), Vec3AxisY())
		def.Hertz, def.DampingRatio, def.RestLength = hertz, damping, upper
		if spring {
			def.MaxTensionForce = strength
		}
		def.MaxCompressionForce = 4 * strength
		def.Impulse, def.Velocity = 2*lower, speed
		return CreatePogoJoint(worldId, &def).JointId
	case 11:
		return createTraceTire(worldId, bodyIdA, bodyIdB, pick, part)
	}
	def := DefaultWeldJointDef()
	def.JointDef = pickJoint(def.JointDef, bodyIdA, bodyIdB, pick/13)
	if spring {
		def.LinearHertz = hertz
	}
	if limit {
		def.AngularHertz = 2 * hertz
	}
	def.LinearDampingRatio, def.AngularDampingRatio = damping, 0.5*damping
	return CreateWeldJoint(worldId, &def).JointId
}

func createTraceTire(worldId WorldId, bodyIdA, bodyIdB BodyId, pick, part int) JointId {
	hertz, damping := pickNumber(part, 18, 5, 0, 2.5), pickNumber(part, 90, 4, 0, 0.5)
	lower, upper := pickNumber(part, 23, 5, -1, 0.25), pickNumber(part, 29, 6, 0, 0.25)
	strength, speed := pickNumber(part, 31, 6, 0, 400), pickNumber(part, 37, 5, -4, 2)

	def := DefaultTireJointDef()
	def.JointDef = pickJoint(def.JointDef, bodyIdA, bodyIdB, pick/13)
	rotationB := bodyIdB.GetRotation()
	if part%5 > 0 {
		// The suspension points up, more or less.
		up := NormalizeQuat(Quat{V: Vec3{Z: 1}, S: 1})
		tilt := pickRotation(part / 47)
		if part%5 > 2 {
			tilt = QuatIdentity()
		}
		def.LocalFrameB.Q = NormalizeQuat(InvMulQuat(rotationB, MulQuat(tilt, up)))
		slope := 37
		if part%25 < 5 {
			slope = part / 53
		}
		def.Normal = RotateVector(pickRotation(slope), Vec3AxisY())
	}
	def.Radius = pickNumber(part, 41, 5, 0, 0.1)
	if part%3 == 0 {
		def.HalfWidth = 0.5 * def.Radius
	}
	def.MaxSuspensionLength = pickNumber(part, 7, 5, 0, 0.1)
	def.RestLength = def.MaxSuspensionLength
	switch part % 4 {
	case 0:
		def.RestLength = 0.5 + upper
	case 1:
		def.RestLength = 0.5 * def.MaxSuspensionLength
	}
	// Lift the mount, so that the suspension has any length.
	lift := Vec3{Y: def.Radius + pickNumber(part, 11, 9, -0.1, 0.075)}
	def.LocalFrameB.P = def.LocalFrameB.P.Add(InvRotateVector(rotationB, lift))
	def.SuspensionHertz, def.SuspensionDampingRatio, def.BumpDampingRatio = hertz, damping, 0.5*damping
	if part/2%3 != 0 {
		def.MaxSuspensionForce = 8 * strength
	}
	if part%2 != 0 {
		def.BumpStopHertz = 2 * hertz
	}
	def.BumpStopDampingRatio = damping
	def.LateralFriction, def.RollingFriction = pickNumber(part, 13, 4, 0, 0.3), pickNumber(part, 17, 4, 0, 0.3)
	def.RollingResistance = pickNumber(part, 19, 3, 0, 0.02)
	if part/6%3 == 0 {
		def.BrakeForce = 2 * strength
	}
	def.TireForceHeight = upper
	def.SuspensionImpulse, def.StopImpulse = float32(2*lower)+1, lower
	def.LateralImpulse, def.RollingImpulse = 0.25*speed, -0.5*speed
	return CreateTireJoint(worldId, &def).JointId
}

// checkSetter panics when a Get function does not return what Set got.
func checkSetter[T comparable](got, want T) {
	if got != want {
		panic("a Get function does not return the value of its Set function")
	}
}

// changeTraceJoint calls one of the functions that change a joint.
func changeTraceJoint(id JointId, pick, part int) {
	value, other := pickNumber(part, 3, 7, 0, 0.25), pickNumber(part, 23, 9, -1, 0.25)
	flag := part%2 == 0
	frame := Transform{P: pickPlace(part, 1).Mul(0.1), Q: pickRotation(part / 3)}
	switch pick % 20 {
	case 0:
		id.SetLocalFrameA(frame)
		checkSetter(id.GetLocalFrameA(), frame)
		return
	case 1:
		id.SetLocalFrameB(frame)
		checkSetter(id.GetLocalFrameB(), frame)
		return
	case 2:
		id.SetConstraintTuning(40*value, 1+value)
		hertz, dampingRatio := id.GetConstraintTuning()
		checkSetter([2]float32{hertz, dampingRatio}, [2]float32{40 * value, 1 + value})
		return
	case 3:
		id.SetForceThreshold(1000 * value)
		id.SetTorqueThreshold(300 * value)
		checkSetter(id.GetForceThreshold(), 1000*value)
		checkSetter(id.GetTorqueThreshold(), 300*value)
		return
	}
	function := pick / 20
	switch id.GetType() {
	case MoverJoint:
		joint, velocity := MoverJointId{id}, Vec3{X: 3 * other, Y: value, Z: other}
		joint.SetLinearVelocity(velocity)
		joint.SetMaxVelocityForce(2000 * value)
		checkSetter(joint.GetLinearVelocity(), velocity)
		checkSetter(joint.GetMaxVelocityForce(), 2000*value)
	case PogoJoint:
		changePogoJoint(PogoJointId{id}, function%4, value, RotateVector(frame.Q, Vec3AxisY()))
	case TireJoint:
		joint := TireJointId{id}
		if flag {
			joint.SetContact(frame.P, RotateVector(frame.Q, Vec3AxisY()))
			checkSetter(id.GetLocalFrameA().P, frame.P)
		} else {
			joint.SetBrakeForce(1000 * value)
			checkSetter(joint.GetBrakeForce(), 1000*value)
		}
	case DistanceJoint:
		changeDistanceJoint(DistanceJointId{id}, function%9, flag, value, other)
	case PrismaticJoint:
		changePrismaticJoint(PrismaticJointId{id}, function%7, flag, value, other)
	case RevoluteJoint:
		changeRevoluteJoint(RevoluteJointId{id}, function%7, flag, value, other)
	case SphericalJoint:
		changeSphericalJoint(SphericalJointId{id}, function%9, flag, value, other, frame.Q)
	case MotorJoint:
		changeMotorJoint(MotorJointId{id}, function%6, value, other)
	case ParallelJoint:
		joint := ParallelJointId{id}
		if flag {
			joint.SetSpringHertz(4 * value)
			joint.SetSpringDampingRatio(value)
			checkSetter(joint.GetSpringHertz(), 4*value)
			checkSetter(joint.GetSpringDampingRatio(), value)
		} else {
			joint.SetMaxTorque(800 * value)
			checkSetter(joint.GetMaxTorque(), 800*value)
		}
	case MotionLockJoint:
		joint := MotionLockJointId{id}
		if axis := function % 4; axis == 3 {
			joint.EnableAngularLock(flag)
			checkSetter(joint.IsAngularLockEnabled(), flag)
		} else {
			joint.EnableLinearLock(axis, flag)
			checkSetter(joint.IsLinearLockEnabled(axis), flag)
		}
	case WheelJoint:
		changeWheelJoint(WheelJointId{id}, function%10, flag, value, other)
	case WeldJoint:
		joint := WeldJointId{id}
		if flag {
			joint.SetLinearHertz(4 * value)
			joint.SetLinearDampingRatio(value)
			checkSetter(joint.GetLinearHertz(), 4*value)
			checkSetter(joint.GetLinearDampingRatio(), value)
		} else {
			joint.SetAngularHertz(4 * value)
			joint.SetAngularDampingRatio(value)
			checkSetter(joint.GetAngularHertz(), 4*value)
			checkSetter(joint.GetAngularDampingRatio(), value)
		}
	}
}

func changeDistanceJoint(id DistanceJointId, function int, flag bool, value, other float32) {
	switch function {
	case 0:
		id.SetLength(other + 0.5)
		checkSetter(id.GetLength(), max(other+0.5, LinearSlop))
	case 1:
		id.EnableSpring(flag)
		checkSetter(id.IsSpringEnabled(), flag)
	case 2:
		id.SetSpringForceRange(-1000*value, 500*value)
		lower, upper := id.GetSpringForceRange()
		checkSetter([2]float32{lower, upper}, [2]float32{-1000 * value, 500 * value})
	case 3:
		id.SetSpringHertz(4 * value)
		checkSetter(id.GetSpringHertz(), 4*value)
	case 4:
		id.SetSpringDampingRatio(value)
		checkSetter(id.GetSpringDampingRatio(), value)
	case 5:
		id.EnableLimit(flag)
		checkSetter(id.IsLimitEnabled(), flag)
	case 6:
		id.SetLengthRange(value, other)
		checkSetter(id.GetMinLength(), max(min(value, other), LinearSlop))
		checkSetter(id.GetMaxLength(), max(value, other, LinearSlop))
	case 7:
		id.EnableMotor(flag)
		checkSetter(id.IsMotorEnabled(), flag)
	default:
		id.SetMotorSpeed(3 * other)
		id.SetMaxMotorForce(2000 * value)
		checkSetter(id.GetMotorSpeed(), 3*other)
		checkSetter(id.GetMaxMotorForce(), 2000*value)
	}
}

func changePrismaticJoint(id PrismaticJointId, function int, flag bool, value, other float32) {
	switch function {
	case 0:
		id.EnableSpring(flag)
		checkSetter(id.IsSpringEnabled(), flag)
	case 1:
		id.SetSpringHertz(4 * value)
		id.SetSpringDampingRatio(value)
		checkSetter(id.GetSpringHertz(), 4*value)
		checkSetter(id.GetSpringDampingRatio(), value)
	case 2:
		id.SetTargetTranslation(other)
		checkSetter(id.GetTargetTranslation(), other)
	case 3:
		id.EnableLimit(flag)
		checkSetter(id.IsLimitEnabled(), flag)
	case 4:
		id.SetLimits(value, other)
		checkSetter(id.GetLowerLimit(), min(value, other))
		checkSetter(id.GetUpperLimit(), max(value, other))
	case 5:
		id.EnableMotor(flag)
		checkSetter(id.IsMotorEnabled(), flag)
	default:
		id.SetMotorSpeed(3 * other)
		id.SetMaxMotorForce(2000 * value)
		checkSetter(id.GetMotorSpeed(), 3*other)
		checkSetter(id.GetMaxMotorForce(), 2000*value)
	}
}

func changeRevoluteJoint(id RevoluteJointId, function int, flag bool, value, other float32) {
	switch function {
	case 0:
		id.EnableSpring(flag)
		checkSetter(id.IsSpringEnabled(), flag)
	case 1:
		id.SetSpringHertz(4 * value)
		id.SetSpringDampingRatio(value)
		checkSetter(id.GetSpringHertz(), 4*value)
		checkSetter(id.GetSpringDampingRatio(), value)
	case 2:
		id.SetTargetAngle(3 * other)
		id.SetMaxSpringTorque(800 * value)
		checkSetter(id.GetTargetAngle(), 3*other)
		checkSetter(id.GetMaxSpringTorque(), 800*value)
	case 3:
		id.EnableLimit(flag)
		checkSetter(id.IsLimitEnabled(), flag)
	case 4:
		id.SetLimits(value, 4*other)
		checkSetter(id.GetLowerLimit(), max(min(value, 4*other), -maxLimitAngle))
		checkSetter(id.GetUpperLimit(), min(max(value, 4*other), maxLimitAngle))
	case 5:
		id.EnableMotor(flag)
		checkSetter(id.IsMotorEnabled(), flag)
	default:
		id.SetMotorSpeed(5 * other)
		id.SetMaxMotorTorque(800 * value)
		checkSetter(id.GetMotorSpeed(), 5*other)
		checkSetter(id.GetMaxMotorTorque(), 800*value)
	}
}

func changeSphericalJoint(id SphericalJointId, function int, flag bool, value, other float32, rotation Quat) {
	switch function {
	case 0:
		id.EnableSpring(flag)
		checkSetter(id.IsSpringEnabled(), flag)
	case 1:
		id.SetSpringHertz(4 * value)
		id.SetSpringDampingRatio(value)
		checkSetter(id.GetSpringHertz(), 4*value)
		checkSetter(id.GetSpringDampingRatio(), value)
	case 2:
		id.SetTargetRotation(rotation)
		checkSetter(id.GetTargetRotation(), rotation)
	case 3:
		id.EnableConeLimit(flag)
		checkSetter(id.IsConeLimitEnabled(), flag)
	case 4:
		id.SetConeLimit(value)
		checkSetter(id.GetConeLimit(), value)
	case 5:
		id.EnableTwistLimit(flag)
		checkSetter(id.IsTwistLimitEnabled(), flag)
	case 6:
		id.SetTwistLimits(value, 4*other)
		checkSetter(id.GetLowerTwistLimit(), max(min(value, 4*other), -maxLimitAngle))
		checkSetter(id.GetUpperTwistLimit(), min(max(value, 4*other), maxLimitAngle))
	case 7:
		id.EnableMotor(flag)
		checkSetter(id.IsMotorEnabled(), flag)
	default:
		velocity := Vec3{X: other, Y: 3 * other, Z: value}
		id.SetMotorVelocity(velocity)
		id.SetMaxMotorTorque(800 * value)
		checkSetter(id.GetMotorVelocity(), velocity)
		checkSetter(id.GetMaxMotorTorque(), 800*value)
	}
}

func changeMotorJoint(id MotorJointId, function int, value, other float32) {
	switch function {
	case 0:
		linear, angular := Vec3{X: other, Y: 3 * other, Z: value}, Vec3{X: 3 * other, Y: value, Z: other}
		id.SetLinearVelocity(linear)
		id.SetAngularVelocity(angular)
		checkSetter(id.GetLinearVelocity(), linear)
		checkSetter(id.GetAngularVelocity(), angular)
	case 1:
		id.SetMaxVelocityForce(2000 * value)
		checkSetter(id.GetMaxVelocityForce(), 2000*value)
	case 2:
		id.SetMaxVelocityTorque(800 * value)
		checkSetter(id.GetMaxVelocityTorque(), 800*value)
	case 3:
		id.SetLinearHertz(4 * value)
		id.SetLinearDampingRatio(value)
		checkSetter(id.GetLinearHertz(), 4*value)
		checkSetter(id.GetLinearDampingRatio(), value)
	case 4:
		id.SetAngularHertz(4 * value)
		id.SetAngularDampingRatio(value)
		checkSetter(id.GetAngularHertz(), 4*value)
		checkSetter(id.GetAngularDampingRatio(), value)
	default:
		id.SetMaxSpringForce(4000 * value)
		id.SetMaxSpringTorque(1000 * value)
		checkSetter(id.GetMaxSpringForce(), 4000*value)
		checkSetter(id.GetMaxSpringTorque(), 1000*value)
	}
}

func changePogoJoint(id PogoJointId, function int, value float32, normal Vec3) {
	switch function {
	case 0:
		id.SetRestLength(value)
		checkSetter(id.GetRestLength(), value)
	case 1:
		id.SetSpringHertz(4 * value)
		id.SetSpringDampingRatio(value)
		checkSetter(id.GetSpringHertz(), 4*value)
		checkSetter(id.GetSpringDampingRatio(), value)
	case 2:
		id.SetMaxTensionForce(1000 * value)
		id.SetMaxCompressionForce(4000 * value)
		checkSetter(id.GetMaxTensionForce(), 1000*value)
		checkSetter(id.GetMaxCompressionForce(), 4000*value)
	default:
		id.SetNormal(normal)
		checkSetter(id.GetNormal(), normal)
	}
}

func changeWheelJoint(id WheelJointId, function int, flag bool, value, other float32) {
	lower, upper := min(value, other), max(value, other)
	switch function {
	case 0:
		id.EnableSuspension(flag)
		checkSetter(id.IsSuspensionEnabled(), flag)
	case 1:
		id.SetSuspensionHertz(4 * value)
		id.SetSuspensionDampingRatio(value)
		checkSetter(id.GetSuspensionHertz(), 4*value)
		checkSetter(id.GetSuspensionDampingRatio(), value)
	case 2:
		id.EnableSuspensionLimit(flag)
		checkSetter(id.IsSuspensionLimitEnabled(), flag)
	case 3:
		id.SetSuspensionLimits(lower, upper)
		checkSetter(id.GetLowerSuspensionLimit(), lower)
		checkSetter(id.GetUpperSuspensionLimit(), upper)
	case 4:
		id.EnableSpinMotor(flag)
		checkSetter(id.IsSpinMotorEnabled(), flag)
	case 5:
		id.SetSpinMotorSpeed(5 * other)
		id.SetMaxSpinTorque(800 * value)
		checkSetter(id.GetSpinMotorSpeed(), 5*other)
		checkSetter(id.GetMaxSpinTorque(), 800*value)
	case 6:
		id.EnableSteering(flag)
		checkSetter(id.IsSteeringEnabled(), flag)
	case 7:
		id.SetSteeringHertz(4 * value)
		id.SetSteeringDampingRatio(value)
		id.SetMaxSteeringTorque(800 * value)
		id.SetTargetSteeringAngle(3 * other)
		checkSetter(id.GetSteeringHertz(), 4*value)
		checkSetter(id.GetSteeringDampingRatio(), value)
		checkSetter(id.GetMaxSteeringTorque(), 800*value)
		checkSetter(id.GetTargetSteeringAngle(), 3*other)
	case 8:
		id.EnableSteeringLimit(flag)
		checkSetter(id.IsSteeringLimitEnabled(), flag)
	default:
		id.SetSteeringLimits(lower, upper)
		checkSetter(id.GetLowerSteeringLimit(), lower)
		checkSetter(id.GetUpperSteeringLimit(), upper)
	}
}

// flatJoints hashes the links of the joints, what their functions return and
// the events.
func flatJoints(worldId WorldId) []float32 {
	w := getWorldFromId(worldId)
	links, values, events := fnv.New64a(), fnv.New64a(), fnv.New64a()
	for i := range w.joints {
		j := &w.joints[i]
		hashInts(links, int(j.generation), j.jointId)
		if j.jointId == nullIndex {
			continue
		}
		hashInts(links, j.setIndex, j.localIndex, j.colorIndex, j.islandId, j.islandIndex,
			j.edges[0].bodyId, j.edges[0].prevKey, j.edges[0].nextKey,
			j.edges[1].bodyId, j.edges[1].prevKey, j.edges[1].nextKey)

		id := w.makeJointId(j)
		torque := id.GetConstraintTorque()
		numbers := [9]float32{id.GetLinearSeparation(), id.GetAngularSeparation()}
		switch id.GetType() {
		case DistanceJoint:
			joint := DistanceJointId{id}
			numbers[2], numbers[3] = joint.GetCurrentLength(), joint.GetMotorForce()
		case PrismaticJoint:
			joint := PrismaticJointId{id}
			numbers[2], numbers[3], numbers[4] = joint.GetTranslation(), joint.GetMotorForce(), joint.GetSpeed()
		case RevoluteJoint:
			joint := RevoluteJointId{id}
			numbers[2], numbers[3] = joint.GetAngle(), joint.GetMotorTorque()
		case SphericalJoint:
			joint := SphericalJointId{id}
			numbers[2], numbers[3] = joint.GetConeAngle(), joint.GetTwistAngle()
			torque = torque.Add(joint.GetMotorTorque())
		case WheelJoint:
			joint := WheelJointId{id}
			numbers[2], numbers[3] = joint.GetSpinSpeed(), joint.GetSpinTorque()
			numbers[4], numbers[5] = joint.GetSteeringAngle(), joint.GetSteeringTorque()
		case PogoJoint:
			joint := PogoJointId{id}
			numbers[2], numbers[3], numbers[4] = joint.GetCurrentLength(), joint.GetCurrentSpeed(), joint.GetImpulse()
		case TireJoint:
			joint := TireJointId{id}
			if joint.IsSaturated() {
				numbers[0] = 1
			}
			numbers[1], numbers[2] = joint.GetSuspensionLength(), joint.GetNormalForce()
			numbers[3], numbers[4] = joint.GetLateralForce(), joint.GetRollingForce()
			numbers[5], numbers[6] = joint.GetSuspensionImpulse(), joint.GetStopImpulse()
			numbers[7], numbers[8] = joint.GetLateralImpulse(), joint.GetRollingImpulse()
			torque = joint.GetNormal()
		}
		hashValues(values, id.GetConstraintForce(), torque, numbers)
	}
	for i := range w.bodies {
		if b := &w.bodies[i]; b.id != nullIndex {
			hashInts(links, b.headJointKey, b.jointCount)
		}
	}
	for i := range w.islands {
		if island := &w.islands[i]; island.setIndex != nullIndex {
			hashInts(links, len(island.joints))
			for _, link := range island.joints {
				hashInts(links, link.jointId, link.bodyIdA, link.bodyIdB)
			}
		}
	}
	for i := range w.solverSetCount() {
		hashInts(links, len(w.solverSet(i).joints))
		hashInts(links, w.solverSet(i).joints...)
	}
	for i := range w.constraintGraph {
		hashInts(links, len(w.constraintGraph[i].joints))
		hashInts(links, w.constraintGraph[i].joints...)
	}
	for _, event := range worldId.GetJointEvents().JointEvents {
		hashInts(events, int(event.JointId.index1), event.UserData.(int))
	}
	return flat(links.Sum64(), values.Sum64(), events.Sum64())
}

// stepInOnePiece steps a world, and reports whether every body has a sane speed.
// A joint with a bad definition can tear the world apart, even in one step. The
// step panics then, but the reference goes on.
func stepInOnePiece(worldId WorldId, timeStep float32, subStepCount int) (ok bool) {
	defer func() {
		if message := recover(); message != nil {
			if !strings.Contains(fmt.Sprint(message), "is not finite") {
				panic(message)
			}
			getWorldFromId(worldId).locked = false
		}
	}()
	worldId.Step(timeStep, subStepCount)
	for _, state := range getWorldFromId(worldId).fixedSets[awakeSet].bodyStates {
		if state.angularVelocity.LenSq() > 1e6 || state.linearVelocity.LenSq() > 1e6 {
			return false
		}
	}
	return true
}

// traceJointSteps steps bodies that joints connect. The first kind of world has
// a ground, the second one puts the bodies around a large one, so that some
// joints get the overflow color, and the third one has no gravity and many
// bodies that sleep.
func traceJointSteps(a *traceArgs) []float32 {
	worldKind, settings, subStepCount := int(a.f()), int(a.f()), int(a.f())
	worldDef := DefaultWorldDef()
	a.drawing.addCallbacks(&worldDef)
	worldDef.EnableContinuous = settings%2 == 0
	worldDef.Gravity = Vec3{X: 0.5, Y: -10}
	if worldKind == 2 {
		worldDef.Gravity = Vec3{}
	}
	worldId := CreateWorld(&worldDef)
	defer DestroyWorld(worldId)
	worldId.EnableWarmStarting(settings%7 != 5)

	var out []float32
	var bodies []BodyId
	var joints []JointId
	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	if worldKind == 1 {
		bodyDef.Type = DynamicBody
		bodies = append(bodies, CreateBody(worldId, &bodyDef))
		CreateHullShape(bodies[0], &shapeDef, MakeBoxHull(1, 1.2, 1.1))
	} else {
		bodyDef.Position.Y = -4
		bodies = append(bodies, CreateBody(worldId, &bodyDef))
		CreateHullShape(bodies[0], &shapeDef, MakeBoxHull(8, 1, 8))
	}

	for a.in = a.in[3:]; len(a.in) > 0; {
		kind, pick, part := int(a.f()), int(a.f()), int(a.f())
		target := bodies[pick%len(bodies)]
		switch {
		case kind == 0:
			def := DefaultBodyDef()
			switch pick % 16 {
			case 0:
				def.Type = KinematicBody
			case 1:
			default:
				def.Type = DynamicBody
			}
			def.FixedRotation = part%9 == 0
			def.IsEnabled = part%23 != 0
			def.IsBullet = part%6 == 0
			def.Position = pickPlace(pick/16, 0.7)
			def.Rotation = pickRotation(part / 5)
			if worldKind == 2 {
				def.IsAwake = part%4 == 0
			} else {
				def.IsAwake = part%31 != 0
				speed := float32(10)
				if part%11 == 0 {
					speed = 90
				}
				def.LinearVelocity = pickVelocity(part / 7).Mul(speed)
				def.AngularVelocity = pickVelocity(part / 13).Mul(10)
			}
			body := CreateBody(worldId, &def)
			createSolverShape(body, part/3, 0.6, false)
			bodies = append(bodies, body)
		case kind == 1:
			other := bodies[part%len(bodies)]
			if worldKind == 1 && part%3 != 0 {
				other = bodies[0]
			}
			if target != other {
				joints = append(joints, createTraceJoint(worldId, target, other, pick/7, part/3))
			}
		case kind < 10:
			timeStep := float32(1.0 / 60)
			if pick%40 < 2 {
				timeStep = 0
			} else if pick%40 < 20 {
				timeStep = 1.0 / 30
			}
			for range 1 + part%12 {
				if !stepInOnePiece(worldId, timeStep, subStepCount) {
					a.in = nil
					return out
				}
			}
			out = append(out, flatImpulses(worldId)...)
			out = append(out, flatIslands(worldId)...)
			out = append(out, flatJoints(worldId)...)
			out = append(out, a.drawing.flat(worldId, pick/40)...)
		case kind == 10:
			target.SetLinearVelocity(pickVelocity(3 * (part / 7)).Mul(10))
		case kind == 11:
			target.SetTransform(pickPlace(part/5, 0.7), target.GetRotation())
		case kind == 12:
			target.SetAwake(part%3 == 0)
		case kind == 13:
			worldId.EnableSleeping(part%4 != 0)
		case kind == 14:
			if target == bodies[0] {
				break
			}
			attached := target.GetJoints()
			DestroyBody(target)
			bodies, _ = removeSwap(bodies, pick%len(bodies))
			for i := len(joints) - 1; i >= 0; i-- {
				if !joints[i].IsValid() {
					joints, _ = removeSwap(joints, i)
					attached = attached[1:]
				}
			}
			checkSetter(len(attached), 0)
		case len(joints) == 0:
		case kind == 15:
			DestroyJoint(joints[pick%len(joints)], part%2 == 0)
			joints, _ = removeSwap(joints, pick%len(joints))
		default:
			for i := range 6 {
				joint := joints[(pick+i)%len(joints)]
				switch kind {
				case 16:
					joint.SetCollideConnected((part+i)%2 == 0)
				case 17:
					joint.WakeBodies()
				default:
					changeTraceJoint(joint, pick/3+7*i, part+i)
				}
			}
		}
		validateWorld(getWorldFromId(worldId))
	}
	return out
}

func TestJointIds(t *testing.T) {
	worldId := createTestWorld(t)
	bodyDef := DefaultBodyDef()
	def := DefaultRevoluteJointDef()
	def.BodyIdA = CreateBody(worldId, &bodyDef)
	def.BodyIdB = CreateBody(worldId, &bodyDef)
	def.UserData = "hinge"
	hinge := CreateRevoluteJoint(worldId, &def)

	if hinge.GetWorld() != worldId || hinge.GetBodyA() != def.BodyIdA || hinge.GetBodyB() != def.BodyIdB {
		t.Error("the joint does not know its world or its bodies")
	}
	if hinge.GetUserData() != "hinge" || hinge.GetCollideConnected() || hinge.IsAwake() {
		t.Error("the joint does not have the values of its definition")
	}
	hinge.SetUserData(nil)
	if hinge.GetUserData() != nil {
		t.Error("the user data did not change")
	}
	if (JointId{}).IsValid() || !hinge.IsValid() {
		t.Error("only the hinge is a joint")
	}
	expectPanic(t, "a hinge is not a weld", func() { WeldJointId(hinge).GetLinearHertz() })

	old := hinge
	DestroyJoint(hinge.JointId, true)
	hinge = CreateRevoluteJoint(worldId, &def)
	if old.IsValid() || old.index1 != hinge.index1 {
		t.Error("an old id reaches the joint that takes its slot")
	}
	expectPanic(t, "an old id", func() { old.GetAngle() })
}

func TestInvalidJointsPanic(t *testing.T) {
	worldId, otherWorldId := createTestWorld(t), createTestWorld(t)
	bodyDef := DefaultBodyDef()
	bodyA, bodyB := CreateBody(worldId, &bodyDef), CreateBody(worldId, &bodyDef)
	nan := float32(math.NaN())

	base := DefaultFilterJointDef().JointDef
	base.BodyIdA, base.BodyIdB = bodyA, bodyB
	for name, change := range map[string]func(def *JointDef){
		"no Default function": func(def *JointDef) { *def = JointDef{BodyIdA: bodyA, BodyIdB: bodyB} },
		"one body":            func(def *JointDef) { def.BodyIdB = bodyA },
		"no body":             func(def *JointDef) { def.BodyIdB = BodyId{} },
		"other world":         func(def *JointDef) { def.BodyIdB = CreateBody(otherWorldId, &bodyDef) },
		"frame A":             func(def *JointDef) { def.LocalFrameA.Q = Quat{} },
		"frame B":             func(def *JointDef) { def.LocalFrameB.P.X = nan },
		"force threshold":     func(def *JointDef) { def.ForceThreshold = -1 },
		"constraint hertz":    func(def *JointDef) { def.ConstraintHertz = nan },
	} {
		def := FilterJointDef{JointDef: base}
		change(&def.JointDef)
		expectPanic(t, name, func() { CreateFilterJoint(worldId, &def) })
	}

	distance := DefaultDistanceJointDef()
	distance.JointDef, distance.Length, distance.MinLength, distance.MaxLength = base, 1e-9, 2, 1
	rod := CreateDistanceJoint(worldId, &distance)
	if rod.GetLength() != LinearSlop || rod.GetMaxLength() != 2 {
		t.Error("a distance joint does not correct its lengths")
	}
	expectPanic(t, "SetLocalFrameA", func() { rod.SetLocalFrameA(Transform{}) })
	expectPanic(t, "SetLocalFrameB", func() { rod.SetLocalFrameB(Transform{}) })
	expectPanic(t, "SetSpringForceRange", func() { rod.SetSpringForceRange(1, -1) })
	distance.Length = 0
	expectPanic(t, "Length", func() { CreateDistanceJoint(worldId, &distance) })

	prismatic := DefaultPrismaticJointDef()
	prismatic.JointDef, prismatic.LowerTranslation = base, 1
	expectPanic(t, "LowerTranslation", func() { CreatePrismaticJoint(worldId, &prismatic) })

	revolute := DefaultRevoluteJointDef()
	revolute.JointDef = base
	hinge := CreateRevoluteJoint(worldId, &revolute)
	expectPanic(t, "SetTargetAngle", func() { hinge.SetTargetAngle(4) })

	spherical := DefaultSphericalJointDef()
	spherical.JointDef = base
	ball := CreateSphericalJoint(worldId, &spherical)
	expectPanic(t, "SetConeLimit", func() { ball.SetConeLimit(2) })
	expectPanic(t, "SetTargetRotation", func() { ball.SetTargetRotation(Quat{}) })
	expectPanic(t, "SetMotorVelocity", func() { ball.SetMotorVelocity(Vec3{X: nan}) })
	spherical.TargetRotation = Quat{}
	expectPanic(t, "TargetRotation", func() { CreateSphericalJoint(worldId, &spherical) })
	spherical.TargetRotation, spherical.MotorVelocity.X = QuatIdentity(), nan
	expectPanic(t, "MotorVelocity", func() { CreateSphericalJoint(worldId, &spherical) })

	motor := DefaultMotorJointDef()
	motor.JointDef = base
	drive := CreateMotorJoint(worldId, &motor)
	expectPanic(t, "SetLinearVelocity", func() { drive.SetLinearVelocity(Vec3{X: nan}) })
	expectPanic(t, "SetAngularVelocity", func() { drive.SetAngularVelocity(Vec3{X: nan}) })
	motor.AngularVelocity.X = nan
	expectPanic(t, "AngularVelocity", func() { CreateMotorJoint(worldId, &motor) })

	lock := DefaultMotionLockJointDef()
	lock.JointDef = base
	rail := CreateMotionLockJoint(worldId, &lock)
	expectPanic(t, "EnableLinearLock", func() { rail.EnableLinearLock(3, true) })

	wheel := DefaultWheelJointDef()
	wheel.JointDef = base
	front := CreateWheelJoint(worldId, &wheel)
	expectPanic(t, "SetSuspensionLimits", func() { front.SetSuspensionLimits(1, 0) })
	expectPanic(t, "SetSteeringLimits", func() { front.SetSteeringLimits(1, 0) })
	expectPanic(t, "SetSpinMotorSpeed", func() { front.SetSpinMotorSpeed(nan) })

	mover := DefaultMoverJointDef()
	mover.JointDef = base
	legs := CreateMoverJoint(worldId, &mover)
	expectPanic(t, "SetLinearVelocity", func() { legs.SetLinearVelocity(Vec3{X: nan}) })
	mover.LinearVelocity.X = nan
	expectPanic(t, "LinearVelocity", func() { CreateMoverJoint(worldId, &mover) })

	pogo := DefaultPogoJointDef()
	pogo.JointDef, pogo.Normal = base, Vec3{Y: 2}
	expectPanic(t, "Normal", func() { CreatePogoJoint(worldId, &pogo) })

	tire := DefaultTireJointDef()
	tire.JointDef = base
	contact := CreateTireJoint(worldId, &tire)
	expectPanic(t, "SetContact", func() { contact.SetContact(Vec3{X: nan}, Vec3AxisY()) })
	expectPanic(t, "SetContact normal", func() { contact.SetContact(Vec3{}, Vec3{}) })
	tire.HalfWidth = 1
	expectPanic(t, "HalfWidth", func() { CreateTireJoint(worldId, &tire) })
}

// The impulses of the last step start the next one, so a Set function must not
// lose them without a reason, and must not keep those of a part that changed.
func TestWheelSettersKeepImpulses(t *testing.T) {
	worldId := createTestWorld(t)
	bodyDef := DefaultBodyDef()
	def := DefaultWheelJointDef()
	def.BodyIdA, def.BodyIdB = CreateBody(worldId, &bodyDef), CreateBody(worldId, &bodyDef)
	wheel := CreateWheelJoint(worldId, &def)
	d := readPart[wheelJoint](wheel.JointId)

	d.lowerSuspensionImpulse, d.lowerSteeringImpulse = 1, 1
	wheel.SetSuspensionLimits(0, 0)
	wheel.EnableSteering(false)
	if d.lowerSuspensionImpulse != 1 || d.lowerSteeringImpulse != 1 {
		t.Error("a Set function that changes nothing clears an impulse")
	}
	wheel.SetSuspensionLimits(0, 1)
	wheel.EnableSteering(true)
	if d.lowerSuspensionImpulse != 0 || d.lowerSteeringImpulse != 0 {
		t.Error("a Set function keeps the impulse of a part that changed")
	}
}

// A joint between two piles that sleep makes one set of them, and wakes none.
func TestJointBetweenSleepingBodies(t *testing.T) {
	worldDef := DefaultWorldDef()
	worldDef.Gravity = Vec3{}
	worldId := CreateWorld(&worldDef)
	defer DestroyWorld(worldId)
	w := getWorldFromId(worldId)

	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	bodyDef.Type = DynamicBody
	var bodies [4]BodyId
	for i, x := range []float32{0, 0.99, 5, 5.99} {
		bodyDef.Position.X = x
		bodies[i] = CreateBody(worldId, &bodyDef)
		CreateSphereShape(bodies[i], &shapeDef, &Sphere{Radius: 0.5})
	}
	for range 60 {
		worldId.Step(1.0/60, 4)
	}
	if len(w.sleepingSets) != 2 || worldId.GetAwakeBodyCount() != 0 {
		t.Fatal("the two piles do not sleep")
	}

	def := DefaultWeldJointDef()
	def.BodyIdA, def.BodyIdB = bodies[1], bodies[2]
	def.LocalFrameB.P.X = -4
	weld := CreateWeldJoint(worldId, &def)
	validateWorld(w)
	if worldId.GetAwakeBodyCount() != 0 || len(w.solverSet(w.bodies[0].setIndex).bodySims) != 4 {
		t.Error("the joint does not make one set of the two piles")
	}
	DestroyJoint(weld.JointId, false)
	if worldId.GetAwakeBodyCount() != 0 {
		t.Error("the end of the joint wakes the bodies, but must not")
	}
	DestroyJoint(CreateWeldJoint(worldId, &def).JointId, true)
	if worldId.GetAwakeBodyCount() != 4 {
		t.Error("the end of the joint does not wake the bodies")
	}
}

// The bodies of a joint overlap freely, until the joint lets them collide.
func TestSetCollideConnected(t *testing.T) {
	worldId := createTestWorld(t)
	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	bodyDef.Type = DynamicBody
	def := DefaultFilterJointDef()
	def.BodyIdA, def.BodyIdB = CreateBody(worldId, &bodyDef), CreateBody(worldId, &bodyDef)
	for _, body := range []BodyId{def.BodyIdA, def.BodyIdB, def.BodyIdB} {
		CreateSphereShape(body, &shapeDef, &Sphere{Radius: 0.5})
	}
	filter := CreateFilterJoint(worldId, &def)

	for _, test := range []struct {
		collide      bool
		contactCount int
	}{{false, 0}, {true, 2}, {false, 0}} {
		filter.SetCollideConnected(test.collide)
		worldId.Step(1.0/60, 4)
		if got := getWorldFromId(worldId).pairs.count; got != test.contactCount {
			t.Errorf("with CollideConnected %v there are %d contacts, want %d", test.collide, got, test.contactCount)
		}
	}
}
