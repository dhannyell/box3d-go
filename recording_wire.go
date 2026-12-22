package b3

import (
	"encoding/binary"
	"math"
)

// recordCodec writes the values of a record, or reads them back. Every value has
// a fixed width and is little-endian, so that a tool can read the records
// without this package. While it writes, it must not change the values: other
// goroutines can read them.
type recordCodec struct {
	codec

	// target is the world of a replay. The ids that the codec reads belong to it.
	target WorldId
}

// The mark of an empty name, and the longest name that a record can hold.
const (
	noName        = math.MaxUint16
	maxNameLength = noName - 1
)

// values codes what the pointers point at.
//
// A call that is not recorded must not allocate, so the pointers must not
// escape. The compiler proves this only without recursion. That is why the
// large types use fields and not values.
func (r *recordCodec) values(values ...any) {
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

// fields codes values of the small types.
func (r *recordCodec) fields(fields ...any) {
	for _, field := range fields {
		if !r.field(field) {
			panic("box3d: a record cannot hold this field")
		}
	}
}

func (r *recordCodec) field(field any) bool {
	switch v := field.(type) {
	case *bool:
		r.bool(v)
	case *int:
		r.int(v)
	case *uint32:
		r.u32(v)
	case *uint64:
		r.u64(v)
	case *float32:
		r.float(v)
	case *string:
		r.name(v)
	case *Vec3:
		r.vec3(v)
	case *Quat:
		r.quat(v)
	case *Transform:
		r.transform(v)
	case *WorldId:
		packed := StoreWorldId(*v)
		r.u32(&packed)
		if r.decoding {
			*v = r.target
		}
	case *BodyId:
		packed := StoreBodyId(*v)
		r.id(&packed)
		if r.decoding {
			*v = LoadBodyId(packed)
		}
	case *ShapeId:
		packed := StoreShapeId(*v)
		r.id(&packed)
		if r.decoding {
			*v = LoadShapeId(packed)
		}
	case *JointId:
		packed := StoreJointId(*v)
		r.id(&packed)
		if r.decoding {
			*v = LoadJointId(packed)
		}
	case *BodyType:
		value := int(*v)
		r.int(&value)
		if r.decoding {
			*v = BodyType(value)
		}
	case *Filter:
		r.u64(&v.CategoryBits)
		r.u64(&v.MaskBits)
		r.int(&v.GroupIndex)
	default:
		return false
	}
	return true
}

func (r *recordCodec) bool(v *bool) {
	if !r.decoding {
		var bit byte
		if *v {
			bit = 1
		}
		r.data = append(r.data, bit)
		return
	}
	if taken := r.take(1); taken != nil {
		*v = taken[0] != 0
	}
}

func (r *recordCodec) u32(v *uint32) {
	if !r.decoding {
		r.data = binary.LittleEndian.AppendUint32(r.data, *v)
		return
	}
	if taken := r.take(4); taken != nil {
		*v = binary.LittleEndian.Uint32(taken)
	}
}

func (r *recordCodec) u64(v *uint64) {
	if !r.decoding {
		r.data = binary.LittleEndian.AppendUint64(r.data, *v)
		return
	}
	if taken := r.take(8); taken != nil {
		*v = binary.LittleEndian.Uint64(taken)
	}
}

func (r *recordCodec) int(v *int) {
	value := uint32(int32(*v))
	r.u32(&value)
	if r.decoding {
		*v = int(int32(value))
	}
}

// id codes a packed id. A replay keeps the index and the generation, but the
// world can have another place in the registry. The null id has no world.
func (r *recordCodec) id(packed *uint64) {
	r.u64(packed)
	if r.decoding && *packed>>32 != 0 {
		*packed = *packed&^(0xFFFF<<16) | uint64(r.target.index1-1)<<16
	}
}

// count codes the length of a list. Each element takes at least size bytes, so
// a damaged length cannot ask for much more memory than the data has.
func (r *recordCodec) count(length, size int) int {
	value := uint32(length)
	r.u32(&value)
	if r.decoding && int64(value)*int64(size) > int64(len(r.data)) {
		r.fail()
		return 0
	}
	return int(value)
}

func (r *recordCodec) name(name *string) {
	if r.decoding {
		*name = ""
		taken := r.take(2)
		if taken == nil {
			return
		}
		if length := binary.LittleEndian.Uint16(taken); length != noName {
			*name = string(r.take(int(length)))
		}
		return
	}
	if *name == "" {
		r.data = binary.LittleEndian.AppendUint16(r.data, noName)
		return
	}
	text := (*name)[:min(len(*name), maxNameLength)]
	r.data = binary.LittleEndian.AppendUint16(r.data, uint16(len(text)))
	r.data = append(r.data, text...)
}

func (r *recordCodec) proxy(p *ShapeProxy) {
	count := r.count(len(p.Points), 12)
	if r.decoding {
		p.Points = make([]Vec3, count)
	}
	for i := range p.Points {
		r.vec3(&p.Points[i])
	}
	r.float(&p.Radius)
}

func (r *recordCodec) material(m *SurfaceMaterial) {
	r.fields(&m.Friction, &m.Restitution, &m.RollingResistance, &m.TangentVelocity, &m.UserMaterialId)
	color := uint32(m.CustomColor)
	r.u32(&color)
	if r.decoding {
		m.CustomColor = HexColor(color)
	}
}

// noUserData fills the place of the user data, which a record cannot hold.
func (r *recordCodec) noUserData() {
	var none uint64
	r.u64(&none)
}

// defaults marks a definition that the codec reads as valid.
func (r *recordCodec) defaults(internalValue *int) {
	if r.decoding {
		*internalValue = secretCookie
	}
}

func (r *recordCodec) bodyDef(d *BodyDef) {
	r.defaults(&d.internalValue)
	r.fields(&d.Type, &d.Position, &d.Rotation, &d.LinearVelocity, &d.AngularVelocity)
	r.fields(&d.LinearDamping, &d.AngularDamping, &d.GravityScale, &d.SleepThreshold, &d.SafetyFactor, &d.Name)
	r.noUserData()
	r.fields(&d.FixedRotation, &d.EnableSleep, &d.IsAwake, &d.IsBullet, &d.IsEnabled)
	r.fields(&d.AllowFastRotation, &d.EnableContactRecycling)
}

func (r *recordCodec) shapeDef(d *ShapeDef) {
	r.defaults(&d.internalValue)
	r.fields(&d.Name)
	r.noUserData()
	count := r.count(len(d.Materials), 36)
	if r.decoding {
		d.Materials = make([]SurfaceMaterial, count)
	}
	for i := range d.Materials {
		r.material(&d.Materials[i])
	}
	r.material(&d.BaseMaterial)
	r.fields(&d.Density, &d.ExplosionScale, &d.Filter)
	r.fields(&d.EnableCustomFiltering, &d.IsSensor, &d.EnableSensorEvents, &d.EnableContactEvents)
	r.fields(&d.EnableHitEvents, &d.EnablePreSolveEvents, &d.InvokeContactCreation, &d.UpdateBodyMass)
	r.fields(&d.EnableSpeculativeContact)
}

func (r *recordCodec) jointDef(d *JointDef) {
	r.defaults(&d.internalValue)
	r.noUserData()
	r.fields(&d.BodyIdA, &d.BodyIdB, &d.LocalFrameA, &d.LocalFrameB, &d.ForceThreshold, &d.TorqueThreshold)
	r.fields(&d.ConstraintHertz, &d.ConstraintDampingRatio, &d.DrawScale, &d.CollideConnected)
}

// jointDefinition codes the definition of any type of joint.
func (r *recordCodec) jointDefinition(definition any) {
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
