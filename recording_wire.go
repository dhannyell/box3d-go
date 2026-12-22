package b3

import (
	"encoding/binary"
	"math"
)

// recordWriter writes the values of a record. Every value has a fixed width and
// is little-endian, so that a tool can read the records without this package.
type recordWriter struct {
	data []byte
}

// The mark of an empty name, and the longest name that a record can hold.
const (
	noName        = math.MaxUint16
	maxNameLength = noName - 1
)

// values writes what the pointers point at.
//
// A call that is not recorded must not allocate, so the pointers must not
// escape. The compiler proves this only without recursion. That is why the
// large types use fields and not values.
func (r *recordWriter) values(values ...any) {
	for _, value := range values {
		switch v := value.(type) {
		case *AABB:
			r.fields(&v.LowerBound, &v.UpperBound)
		case *Sphere:
			r.fields(&v.Center, &v.Radius)
		case *Capsule:
			r.fields(&v.Center1, &v.Center2, &v.Radius)
		case *QueryFilter:
			r.fields(&v.CategoryBits, &v.MaskBits)
		case *SurfaceMaterial:
			r.material(v)
		case *MassData:
			r.fields(&v.Mass, &v.Center, &v.Inertia.Cx, &v.Inertia.Cy, &v.Inertia.Cz)
		case *ShapeProxy:
			r.proxy(v)
		case *ExplosionDef:
			r.fields(&v.MaskBits, &v.Position, &v.Radius, &v.Falloff, &v.ImpulsePerArea)
		case *Water:
			r.fields(&v.Normal, &v.Position, &v.Density, &v.Velocity, &v.LinearDrag, &v.AngularDrag)
		case *TreeStats:
			r.fields(&v.NodeVisits, &v.LeafVisits)
		case *CastHit:
			r.fields(&v.ShapeId, &v.Point, &v.Normal, &v.Fraction, &v.UserMaterialId, &v.TriangleIndex, &v.ChildIndex)
		case *PlaneResult:
			r.fields(&v.Plane.Normal, &v.Plane.Offset, &v.Point, &v.TriangleIndex, &v.ChildIndex, &v.MaterialIndex)
		case *BodyDef:
			r.bodyDef(v)
		case *ShapeDef:
			r.shapeDef(v)
		default:
			if !r.field(value) {
				r.jointDefinition(value)
			}
		}
	}
}

// fields writes values of the small types.
func (r *recordWriter) fields(fields ...any) {
	for _, field := range fields {
		if !r.field(field) {
			panic("box3d: a record cannot hold this field")
		}
	}
}

func (r *recordWriter) field(field any) bool {
	switch v := field.(type) {
	case *bool:
		r.bool(*v)
	case *int:
		r.u32(uint32(int32(*v)))
	case *uint32:
		r.u32(*v)
	case *uint64:
		r.u64(*v)
	case *float32:
		r.f32(*v)
	case *string:
		r.name(*v)
	case *Vec3:
		r.f32(v.X, v.Y, v.Z)
	case *Quat:
		r.f32(v.V.X, v.V.Y, v.V.Z, v.S)
	case *Transform:
		r.f32(v.P.X, v.P.Y, v.P.Z, v.Q.V.X, v.Q.V.Y, v.Q.V.Z, v.Q.S)
	case *WorldId:
		r.u32(StoreWorldId(*v))
	case *BodyId:
		r.u64(StoreBodyId(*v))
	case *ShapeId:
		r.u64(StoreShapeId(*v))
	case *JointId:
		r.u64(StoreJointId(*v))
	case *BodyType:
		r.u32(uint32(*v))
	case *Filter:
		r.u64(v.CategoryBits)
		r.u64(v.MaskBits)
		r.u32(uint32(int32(v.GroupIndex)))
	default:
		return false
	}
	return true
}

func (r *recordWriter) bool(v bool) {
	if v {
		r.data = append(r.data, 1)
	} else {
		r.data = append(r.data, 0)
	}
}

func (r *recordWriter) u32(v uint32) { r.data = binary.LittleEndian.AppendUint32(r.data, v) }
func (r *recordWriter) u64(v uint64) { r.data = binary.LittleEndian.AppendUint64(r.data, v) }

func (r *recordWriter) f32(values ...float32) {
	for _, v := range values {
		r.u32(math.Float32bits(v))
	}
}

func (r *recordWriter) name(name string) {
	if name == "" {
		r.data = binary.LittleEndian.AppendUint16(r.data, noName)
		return
	}
	name = name[:min(len(name), maxNameLength)]
	r.data = binary.LittleEndian.AppendUint16(r.data, uint16(len(name)))
	r.data = append(r.data, name...)
}

func (r *recordWriter) proxy(p *ShapeProxy) {
	r.u32(uint32(len(p.Points)))
	for i := range p.Points {
		r.fields(&p.Points[i])
	}
	r.f32(p.Radius)
}

func (r *recordWriter) material(m *SurfaceMaterial) {
	r.fields(&m.Friction, &m.Restitution, &m.RollingResistance, &m.TangentVelocity, &m.UserMaterialId)
	r.u32(uint32(m.CustomColor))
}

// noUserData fills the place of the user data, which a record cannot hold.
const noUserData uint64 = 0

func (r *recordWriter) bodyDef(d *BodyDef) {
	r.fields(&d.Type, &d.Position, &d.Rotation, &d.LinearVelocity, &d.AngularVelocity)
	r.fields(&d.LinearDamping, &d.AngularDamping, &d.GravityScale, &d.SleepThreshold, &d.SafetyFactor, &d.Name)
	r.u64(noUserData)
	r.fields(&d.FixedRotation, &d.EnableSleep, &d.IsAwake, &d.IsBullet, &d.IsEnabled)
	r.fields(&d.AllowFastRotation, &d.EnableContactRecycling)
}

func (r *recordWriter) shapeDef(d *ShapeDef) {
	r.fields(&d.Name)
	r.u64(noUserData)
	r.u32(uint32(len(d.Materials)))
	for i := range d.Materials {
		r.material(&d.Materials[i])
	}
	r.material(&d.BaseMaterial)
	r.fields(&d.Density, &d.ExplosionScale, &d.Filter)
	r.fields(&d.EnableCustomFiltering, &d.IsSensor, &d.EnableSensorEvents, &d.EnableContactEvents)
	r.fields(&d.EnableHitEvents, &d.EnablePreSolveEvents, &d.InvokeContactCreation, &d.UpdateBodyMass)
	r.fields(&d.EnableSpeculativeContact)
}

func (r *recordWriter) jointDef(d *JointDef) {
	r.u64(noUserData)
	r.fields(&d.BodyIdA, &d.BodyIdB, &d.LocalFrameA, &d.LocalFrameB, &d.ForceThreshold, &d.TorqueThreshold)
	r.fields(&d.ConstraintHertz, &d.ConstraintDampingRatio, &d.DrawScale, &d.CollideConnected)
}

// jointDefinition writes the definition of any type of joint.
func (r *recordWriter) jointDefinition(definition any) {
	switch d := definition.(type) {
	case *ParallelJointDef:
		r.jointDef(&d.JointDef)
		r.fields(&d.Hertz, &d.DampingRatio, &d.MaxTorque)
	case *DistanceJointDef:
		r.jointDef(&d.JointDef)
		r.fields(&d.Length, &d.EnableSpring, &d.LowerSpringForce, &d.UpperSpringForce)
		r.fields(&d.Hertz, &d.DampingRatio, &d.EnableLimit, &d.MinLength, &d.MaxLength)
		r.fields(&d.EnableMotor, &d.MaxMotorForce, &d.MotorSpeed)
	case *FilterJointDef:
		r.jointDef(&d.JointDef)
	case *MotorJointDef:
		r.jointDef(&d.JointDef)
		r.fields(&d.LinearVelocity, &d.MaxVelocityForce, &d.AngularVelocity, &d.MaxVelocityTorque)
		r.fields(&d.LinearHertz, &d.LinearDampingRatio, &d.MaxSpringForce, &d.AngularHertz, &d.AngularDampingRatio)
		r.fields(&d.MaxSpringTorque)
	case *PrismaticJointDef:
		r.jointDef(&d.JointDef)
		r.fields(&d.EnableSpring, &d.Hertz, &d.DampingRatio, &d.TargetTranslation)
		r.fields(&d.EnableLimit, &d.LowerTranslation, &d.UpperTranslation, &d.EnableMotor, &d.MaxMotorForce)
		r.fields(&d.MotorSpeed)
	case *RevoluteJointDef:
		r.jointDef(&d.JointDef)
		r.fields(&d.TargetAngle, &d.EnableSpring, &d.Hertz, &d.DampingRatio)
		r.fields(&d.MaxSpringTorque, &d.EnableLimit, &d.LowerAngle, &d.UpperAngle, &d.EnableMotor)
		r.fields(&d.MaxMotorTorque, &d.MotorSpeed)
	case *SphericalJointDef:
		r.jointDef(&d.JointDef)
		r.fields(&d.EnableSpring, &d.Hertz, &d.DampingRatio, &d.TargetRotation)
		r.fields(&d.EnableConeLimit, &d.ConeAngle, &d.EnableTwistLimit, &d.LowerTwistAngle, &d.UpperTwistAngle)
		r.fields(&d.EnableMotor, &d.MaxMotorTorque, &d.MotorVelocity)
	case *WeldJointDef:
		r.jointDef(&d.JointDef)
		r.fields(&d.LinearHertz, &d.AngularHertz, &d.LinearDampingRatio, &d.AngularDampingRatio)
	case *WheelJointDef:
		r.jointDef(&d.JointDef)
		r.fields(&d.EnableSuspensionSpring, &d.SuspensionHertz, &d.SuspensionDampingRatio, &d.EnableSuspensionLimit)
		r.fields(&d.LowerSuspensionLimit, &d.UpperSuspensionLimit, &d.EnableSpinMotor, &d.MaxSpinTorque, &d.SpinSpeed)
		r.fields(&d.EnableSteering, &d.SteeringHertz, &d.SteeringDampingRatio, &d.TargetSteeringAngle, &d.MaxSteeringTorque)
		r.fields(&d.EnableSteeringLimit, &d.LowerSteeringLimit, &d.UpperSteeringLimit)
	case *MoverJointDef:
		r.jointDef(&d.JointDef)
		r.fields(&d.LinearVelocity, &d.MaxForce)
	case *PogoJointDef:
		r.jointDef(&d.JointDef)
		r.fields(&d.Normal, &d.Hertz, &d.DampingRatio, &d.RestLength)
		r.fields(&d.MaxTensionForce, &d.MaxCompressionForce, &d.Impulse, &d.Velocity)
	case *MotionLockJointDef:
		r.jointDef(&d.JointDef)
		r.fields(&d.LockLinearX, &d.LockLinearY, &d.LockLinearZ, &d.LockAngularXY)
	case *TireJointDef:
		r.jointDef(&d.JointDef)
		r.fields(&d.Normal, &d.Radius, &d.HalfWidth, &d.MaxSuspensionLength)
		r.fields(&d.RestLength, &d.SuspensionHertz, &d.SuspensionDampingRatio, &d.BumpDampingRatio, &d.MaxSuspensionForce)
		r.fields(&d.BumpStopHertz, &d.BumpStopDampingRatio, &d.LateralFriction, &d.RollingFriction, &d.RollingResistance)
		r.fields(&d.BrakeForce, &d.TireForceHeight, &d.SuspensionImpulse, &d.StopImpulse, &d.LateralImpulse)
		r.fields(&d.RollingImpulse)
	default:
		panic("box3d: a record cannot hold this type")
	}
}
