package b3

import (
	"bufio"
	"encoding/binary"
	"hash/fnv"
	"math"
	"os"
	"strconv"
	"strings"
	"testing"
)

// traceArgs hands out the inputs of one trace case in order.
type traceArgs struct {
	in []float32

	drawing *traceDrawing
}

func (a *traceArgs) f() float32 {
	f := a.in[0]
	a.in = a.in[1:]
	return f
}

func (a *traceArgs) v2() Vec2 { return Vec2{X: a.f(), Y: a.f()} }

func (a *traceArgs) v3() Vec3 { return Vec3{X: a.f(), Y: a.f(), Z: a.f()} }

func (a *traceArgs) quat() Quat { return Quat{V: a.v3(), S: a.f()} }

func (a *traceArgs) transform() Transform { return Transform{P: a.v3(), Q: a.quat()} }

func (a *traceArgs) mat3() Mat3 { return Mat3{Cx: a.v3(), Cy: a.v3(), Cz: a.v3()} }

func (a *traceArgs) mat2() mat2 { return mat2{cx: a.v2(), cy: a.v2()} }

func (a *traceArgs) aabb() AABB { return AABB{LowerBound: a.v3(), UpperBound: a.v3()} }

func (a *traceArgs) sphere() *Sphere { return &Sphere{Center: a.v3(), Radius: a.f()} }

func (a *traceArgs) capsule() *Capsule {
	return &Capsule{Center1: a.v3(), Center2: a.v3(), Radius: a.f()}
}

func (a *traceArgs) ray() *RayCastInput {
	return &RayCastInput{Origin: a.v3(), Translation: a.v3(), MaxFraction: a.f()}
}

// hull builds the cloud that takes the rest of the inputs, or returns nil.
func (a *traceArgs) hull() *HullData {
	limit := int(a.f())
	points := make([]Vec3, len(a.in)/3)
	for i := range points {
		points[i] = a.v3()
	}
	h, _ := CreateHull(points, limit)
	return h
}

func (a *traceArgs) plane() Plane { return Plane{Normal: a.v3(), Offset: a.f()} }

// flatHull lists the numbers of a hull and a digest of its arrays. The trace
// holds a single zero when there is no hull.
func flatHull(h *HullData, _ error) []float32 {
	if h == nil {
		return []float32{0}
	}

	digest := fnv.New64a()
	for _, array := range []any{h.Points(), h.Planes(), h.Vertices(), h.Edges(), h.Faces()} {
		if err := binary.Write(digest, binary.LittleEndian, array); err != nil {
			panic(err)
		}
	}
	out := []float32{float32(len(h.Points())), float32(len(h.Edges())), float32(len(h.Faces()))}
	return append(out, flat(
		h.AABB(), h.SurfaceArea(), h.Volume(), h.InnerRadius(), h.Center(), h.CentralInertia(), digest.Sum64(),
	)...)
}

// flat lists the scalars of a result in the order of the trace.
func flat(values ...any) []float32 {
	var out []float32
	for _, value := range values {
		switch x := value.(type) {
		case float32:
			out = append(out, x)
		case Vec2:
			out = append(out, x.X, x.Y)
		case Vec3:
			out = append(out, x.X, x.Y, x.Z)
		case Quat:
			out = append(out, flat(x.V, x.S)...)
		case Transform:
			out = append(out, flat(x.P, x.Q)...)
		case Mat3:
			out = append(out, flat(x.Cx, x.Cy, x.Cz)...)
		case mat2:
			out = append(out, flat(x.cx, x.cy)...)
		case AABB:
			out = append(out, flat(x.LowerBound, x.UpperBound)...)
		case int:
			out = append(out, float32(x))
		case uint64:
			for i := range 4 {
				out = append(out, float32(x>>(16*i)&0xffff))
			}
		case bool:
			b := float32(0)
			if x {
				b = 1
			}
			out = append(out, b)
		case Plane:
			out = append(out, flat(x.Normal, x.Offset)...)
		case MassData:
			out = append(out, flat(x.Mass, x.Center, x.Inertia)...)
		case CastOutput:
			out = append(out, flat(x.Normal, x.Point, x.Fraction, x.Hit)...)
		case PlaneResult:
			out = append(out, flat(x.Plane, x.Point)...)
		case SegmentDistanceResult:
			out = append(out, flat(x.Point1, x.Fraction1, x.Point2, x.Fraction2)...)
		default:
			panic("flat: unknown type")
		}
	}
	return out
}

// mathTrace maps each function of the trace to its port. An argument reads
// the next inputs, and Go evaluates the calls from left to right.
var mathTrace = map[string]func(a *traceArgs) []float32{
	"atan2":       func(a *traceArgs) []float32 { return flat(Atan2(a.f(), a.f())) },
	"unwindAngle": func(a *traceArgs) []float32 { return flat(UnwindAngle(a.f())) },
	"computeCosSin": func(a *traceArgs) []float32 {
		cs := ComputeCosSin(a.f())
		return flat(cs.Cosine, cs.Sine)
	},

	"lerpFloat":       func(a *traceArgs) []float32 { return flat(LerpFloat(a.f(), a.f(), a.f())) },
	"add":             func(a *traceArgs) []float32 { return flat(a.v3().Add(a.v3())) },
	"sub":             func(a *traceArgs) []float32 { return flat(a.v3().Sub(a.v3())) },
	"mul":             func(a *traceArgs) []float32 { return flat(MulComponents(a.v3(), a.v3())) },
	"mulSV":           func(a *traceArgs) []float32 { s := a.f(); return flat(a.v3().Mul(s)) },
	"mulAdd":          func(a *traceArgs) []float32 { return flat(MulAdd(a.v3(), a.f(), a.v3())) },
	"mulSub":          func(a *traceArgs) []float32 { return flat(MulSub(a.v3(), a.f(), a.v3())) },
	"cross":           func(a *traceArgs) []float32 { return flat(Cross(a.v3(), a.v3())) },
	"modifiedCross":   func(a *traceArgs) []float32 { return flat(modifiedCross(a.v3(), a.v3())) },
	"dot":             func(a *traceArgs) []float32 { return flat(a.v3().Dot(a.v3())) },
	"length":          func(a *traceArgs) []float32 { return flat(a.v3().Len()) },
	"distance":        func(a *traceArgs) []float32 { return flat(a.v3().Distance(a.v3())) },
	"distanceSquared": func(a *traceArgs) []float32 { return flat(a.v3().DistanceSq(a.v3())) },
	"normalize":       func(a *traceArgs) []float32 { return flat(a.v3().Normalize()) },
	"getLengthAndNormalize": func(a *traceArgs) []float32 {
		length, u := GetLengthAndNormalize(a.v3())
		return flat(length, u)
	},
	"perp":                func(a *traceArgs) []float32 { return flat(Perp(a.v3())) },
	"arbitraryPerp":       func(a *traceArgs) []float32 { return flat(arbitraryPerp(a.v3())) },
	"lerp":                func(a *traceArgs) []float32 { return flat(Lerp(a.v3(), a.v3(), a.f())) },
	"blend2":              func(a *traceArgs) []float32 { return flat(Blend2(a.f(), a.v3(), a.f(), a.v3())) },
	"blend3":              func(a *traceArgs) []float32 { return flat(blend3(a.f(), a.v3(), a.f(), a.v3(), a.f(), a.v3())) },
	"abs":                 func(a *traceArgs) []float32 { return flat(Abs(a.v3())) },
	"sign":                func(a *traceArgs) []float32 { return flat(Sign(a.v3())) },
	"min":                 func(a *traceArgs) []float32 { return flat(Min(a.v3(), a.v3())) },
	"max":                 func(a *traceArgs) []float32 { return flat(Max(a.v3(), a.v3())) },
	"clamp":               func(a *traceArgs) []float32 { return flat(Clamp(a.v3(), a.v3(), a.v3())) },
	"safeScale":           func(a *traceArgs) []float32 { return flat(SafeScale(a.v3())) },
	"clampLength":         func(a *traceArgs) []float32 { return flat(clampLength(a.v3(), a.f())) },
	"scalarTripleProduct": func(a *traceArgs) []float32 { return flat(scalarTripleProduct(a.v3(), a.v3(), a.v3())) },
	"majorAxis":           func(a *traceArgs) []float32 { return flat(float32(majorAxis(a.v3()))) },
	"minElement":          func(a *traceArgs) []float32 { return flat(minElement(a.v3())) },
	"maxElement":          func(a *traceArgs) []float32 { return flat(maxElement(a.v3())) },
	"signedVolume":        func(a *traceArgs) []float32 { return flat(signedVolume(a.v3(), a.v3(), a.v3(), a.v3())) },

	"rotateVector":          func(a *traceArgs) []float32 { return flat(RotateVector(a.quat(), a.v3())) },
	"invRotateVector":       func(a *traceArgs) []float32 { return flat(InvRotateVector(a.quat(), a.v3())) },
	"dotQuat":               func(a *traceArgs) []float32 { return flat(DotQuat(a.quat(), a.quat())) },
	"mulQuat":               func(a *traceArgs) []float32 { return flat(MulQuat(a.quat(), a.quat())) },
	"invMulQuat":            func(a *traceArgs) []float32 { return flat(InvMulQuat(a.quat(), a.quat())) },
	"normalizeQuat":         func(a *traceArgs) []float32 { return flat(NormalizeQuat(a.quat())) },
	"makeQuatFromAxisAngle": func(a *traceArgs) []float32 { return flat(MakeQuatFromAxisAngle(a.v3(), a.f())) },
	"getAxisAngle": func(a *traceArgs) []float32 {
		axis, radians := GetAxisAngle(a.quat())
		return flat(radians, axis)
	},
	"getQuatAngle":       func(a *traceArgs) []float32 { return flat(GetQuatAngle(a.quat())) },
	"makeQuatFromMatrix": func(a *traceArgs) []float32 { return flat(MakeQuatFromMatrix(MakeMatrixFromQuat(a.quat()))) },
	"computeQuatBetweenUnitVectors": func(a *traceArgs) []float32 {
		return flat(ComputeQuatBetweenUnitVectors(a.v3(), a.v3()))
	},
	"getTwistAngle":          func(a *traceArgs) []float32 { return flat(GetTwistAngle(a.quat())) },
	"getSwingAngle":          func(a *traceArgs) []float32 { return flat(GetSwingAngle(a.quat())) },
	"nlerp":                  func(a *traceArgs) []float32 { return flat(NLerp(a.quat(), a.quat(), a.f())) },
	"quatFromExponentialMap": func(a *traceArgs) []float32 { return flat(quatFromExponentialMap(a.v3())) },
	"integrateRotation":      func(a *traceArgs) []float32 { return flat(integrateRotation(a.quat(), a.v3())) },
	"deltaQuatToRotation":    func(a *traceArgs) []float32 { return flat(deltaQuatToRotation(a.quat(), a.quat())) },

	"mulTransforms":     func(a *traceArgs) []float32 { return flat(MulTransforms(a.transform(), a.transform())) },
	"invMulTransforms":  func(a *traceArgs) []float32 { return flat(InvMulTransforms(a.transform(), a.transform())) },
	"invertTransform":   func(a *traceArgs) []float32 { return flat(InvertTransform(a.transform())) },
	"transformPoint":    func(a *traceArgs) []float32 { return flat(TransformPoint(a.transform(), a.v3())) },
	"invTransformPoint": func(a *traceArgs) []float32 { return flat(InvTransformPoint(a.transform(), a.v3())) },

	"det":                func(a *traceArgs) []float32 { return flat(Det(a.mat3())) },
	"mulMV":              func(a *traceArgs) []float32 { return flat(MulMV(a.mat3(), a.v3())) },
	"addMM":              func(a *traceArgs) []float32 { return flat(AddMM(a.mat3(), a.mat3())) },
	"subMM":              func(a *traceArgs) []float32 { return flat(SubMM(a.mat3(), a.mat3())) },
	"mulSM":              func(a *traceArgs) []float32 { return flat(MulSM(a.f(), a.mat3())) },
	"mulMM":              func(a *traceArgs) []float32 { return flat(MulMM(a.mat3(), a.mat3())) },
	"invertMatrix":       func(a *traceArgs) []float32 { return flat(InvertMatrix(a.mat3())) },
	"invertT":            func(a *traceArgs) []float32 { return flat(InvertT(a.mat3())) },
	"solve3":             func(a *traceArgs) []float32 { return flat(Solve3(a.mat3(), a.v3())) },
	"absMat3":            func(a *traceArgs) []float32 { return flat(AbsMat3(a.mat3())) },
	"makeMatrixFromQuat": func(a *traceArgs) []float32 { return flat(MakeMatrixFromQuat(a.quat())) },
	"steiner":            func(a *traceArgs) []float32 { return flat(Steiner(a.f(), a.v3())) },
	"sphereInertia":      func(a *traceArgs) []float32 { return flat(sphereInertia(a.f(), a.f())) },
	"cylinderInertia":    func(a *traceArgs) []float32 { return flat(cylinderInertia(a.f(), a.f(), a.f())) },
	"boxInertia":         func(a *traceArgs) []float32 { return flat(boxInertia(a.f(), a.v3(), a.v3())) },
	"transformInertia":   func(a *traceArgs) []float32 { return flat(transformInertia(a.transform(), a.mat3(), a.f())) },
	"maxAbsRowSum":       func(a *traceArgs) []float32 { return flat(maxAbsRowSum(a.mat3())) },

	"normalizePlane":      func(a *traceArgs) []float32 { return flat(normalizePlane(a.plane())) },
	"makePlaneFromPoints": func(a *traceArgs) []float32 { return flat(makePlaneFromPoints(a.v3(), a.v3(), a.v3())) },
	"transformPlane":      func(a *traceArgs) []float32 { return flat(transformPlane(a.transform(), a.plane())) },
	"planeSeparation":     func(a *traceArgs) []float32 { return flat(planeSeparation(a.plane(), a.v3())) },

	"springDamper":           func(a *traceArgs) []float32 { return flat(SpringDamper(a.f(), a.f(), a.f(), a.f(), a.f())) },
	"pointToSegmentDistance": func(a *traceArgs) []float32 { return flat(PointToSegmentDistance(a.v3(), a.v3(), a.v3())) },
	"lineDistance":           func(a *traceArgs) []float32 { return flat(LineDistance(a.v3(), a.v3(), a.v3(), a.v3())) },
	"segmentDistance":        func(a *traceArgs) []float32 { return flat(SegmentDistance(a.v3(), a.v3(), a.v3(), a.v3())) },

	"length2":          func(a *traceArgs) []float32 { return flat(length2(a.v2())) },
	"cross2":           func(a *traceArgs) []float32 { return flat(cross2(a.v2(), a.v2())) },
	"distanceSquared2": func(a *traceArgs) []float32 { return flat(distanceSquared2(a.v2(), a.v2())) },
	"mulAdd2":          func(a *traceArgs) []float32 { return flat(mulAdd2(a.v2(), a.f(), a.v2())) },
	"mulSub2":          func(a *traceArgs) []float32 { return flat(mulSub2(a.v2(), a.f(), a.v2())) },
	"mulMV2":           func(a *traceArgs) []float32 { return flat(mulMV2(a.mat2(), a.v2())) },
	"solve2":           func(a *traceArgs) []float32 { return flat(solve2(a.mat2(), a.v2())) },
	"invert2":          func(a *traceArgs) []float32 { return flat(invert2(a.mat2())) },

	"makeAABB":            func(a *traceArgs) []float32 { return flat(MakeAABB([]Vec3{a.v3(), a.v3(), a.v3()}, a.f())) },
	"aabbContains":        func(a *traceArgs) []float32 { return flat(AABBContains(a.aabb(), a.aabb())) },
	"aabbOverlaps":        func(a *traceArgs) []float32 { return flat(AABBOverlaps(a.aabb(), a.aabb())) },
	"aabbArea":            func(a *traceArgs) []float32 { return flat(AABBArea(a.aabb())) },
	"perimeter":           func(a *traceArgs) []float32 { return flat(perimeter(a.aabb())) },
	"aabbCenter":          func(a *traceArgs) []float32 { return flat(AABBCenter(a.aabb())) },
	"aabbExtents":         func(a *traceArgs) []float32 { return flat(AABBExtents(a.aabb())) },
	"aabbUnion":           func(a *traceArgs) []float32 { return flat(AABBUnion(a.aabb(), a.aabb())) },
	"aabbInflate":         func(a *traceArgs) []float32 { return flat(AABBInflate(a.aabb(), a.f())) },
	"aabbTransform":       func(a *traceArgs) []float32 { return flat(AABBTransform(a.transform(), a.aabb())) },
	"offsetAABB":          func(a *traceArgs) []float32 { return flat(OffsetAABB(a.aabb(), a.v3())) },
	"closestPointToAABB":  func(a *traceArgs) []float32 { return flat(ClosestPointToAABB(a.v3(), a.aabb())) },
	"farthestPointOnAABB": func(a *traceArgs) []float32 { return flat(farthestPointOnAABB(a.aabb(), a.v3())) },
	"enlargeAABB": func(a *traceArgs) []float32 {
		box, other := a.aabb(), a.aabb()
		grew := enlargeAABB(&box, other)
		return flat(box, grew)
	},
	"rayCastAABB":     traceRayCastAABB,
	"rayCastAABBGrid": traceRayCastAABB,

	"sphereMass":  func(a *traceArgs) []float32 { return flat(ComputeSphereMass(a.sphere(), a.f())) },
	"capsuleMass": func(a *traceArgs) []float32 { return flat(ComputeCapsuleMass(a.capsule(), a.f())) },
	"sphereAABB": func(a *traceArgs) []float32 {
		xf := a.transform()
		return flat(ComputeSphereAABB(a.sphere(), xf))
	},
	"sweptSphereAABB": func(a *traceArgs) []float32 {
		xf1, xf2 := a.transform(), a.transform()
		return flat(computeSweptSphereAABB(a.sphere(), xf1, xf2))
	},
	"capsuleAABB": func(a *traceArgs) []float32 {
		xf := a.transform()
		return flat(ComputeCapsuleAABB(a.capsule(), xf))
	},
	"sweptCapsuleAABB": func(a *traceArgs) []float32 {
		xf1, xf2 := a.transform(), a.transform()
		return flat(computeSweptCapsuleAABB(a.capsule(), xf1, xf2))
	},

	"rayCastSphere":         func(a *traceArgs) []float32 { return flat(RayCastSphere(a.sphere(), a.ray())) },
	"rayCastSphereSurface":  func(a *traceArgs) []float32 { return flat(RayCastSphere(a.sphere(), a.ray())) },
	"rayCastHollowSphere":   func(a *traceArgs) []float32 { return flat(RayCastHollowSphere(a.sphere(), a.ray())) },
	"rayCastCapsule":        func(a *traceArgs) []float32 { return flat(RayCastCapsule(a.capsule(), a.ray())) },
	"rayCastCapsuleSurface": func(a *traceArgs) []float32 { return flat(RayCastCapsule(a.capsule(), a.ray())) },
	"collideMoverAndSphere": func(a *traceArgs) []float32 {
		plane, hit := collideMoverAndSphere(a.sphere(), a.capsule())
		return flat(plane, hit)
	},
	"collideMoverAndCapsule": func(a *traceArgs) []float32 {
		plane, hit := collideMoverAndCapsule(a.capsule(), a.capsule())
		return flat(plane, hit)
	},

	"createHull":              func(a *traceArgs) []float32 { return flatHull(a.hull(), nil) },
	"createNoisyHull":         func(a *traceArgs) []float32 { return flatHull(a.hull(), nil) },
	"createStaleConflictHull": func(a *traceArgs) []float32 { return flatHull(a.hull(), nil) },
	"cloneAndTransformHull": func(a *traceArgs) []float32 {
		xf, scale, hull := a.transform(), a.v3(), a.hull()
		if hull == nil {
			return []float32{0}
		}
		return flatHull(CloneAndTransformHull(hull, xf, scale))
	},
	"hullQueries": func(a *traceArgs) []float32 {
		xf1, xf2, direction, ray, hull := a.transform(), a.transform(), a.v3(), a.ray(), a.hull()
		if hull == nil {
			return []float32{0}
		}
		extent := computeHullExtent(hull, direction)
		return flat(
			RayCastHull(hull, ray),
			float32(findHullSupportVertex(hull, direction)),
			float32(findHullSupportFace(hull, direction)),
			ComputeHullMass(hull, 2.5),
			ComputeHullAABB(hull, xf1),
			computeSweptHullAABB(hull, xf1, xf2),
			extent.minExtent, extent.maxExtent,
			computeHullProjectedArea(hull, direction),
		)
	},
	"createCylinder": func(a *traceArgs) []float32 {
		return flatHull(CreateCylinder(a.f(), a.f(), a.f(), int(a.f())))
	},
	"createCone": func(a *traceArgs) []float32 {
		return flatHull(CreateCone(a.f(), a.f(), a.f(), int(a.f())))
	},
	"createRock":        func(a *traceArgs) []float32 { return flatHull(CreateRock(a.f())) },
	"createComplexHull": func(a *traceArgs) []float32 { return flatHull(CreateComplexHull(a.f())) },
	"makeTransformedBoxHull": func(a *traceArgs) []float32 {
		return flatHull(MakeTransformedBoxHull(a.f(), a.f(), a.f(), a.transform()), nil)
	},
	"makeScaledBoxHull": func(a *traceArgs) []float32 {
		return flatHull(MakeScaledBoxHull(a.v3(), a.transform(), a.v3()), nil)
	},

	"defaultDefinitions": func(*traceArgs) []float32 {
		w, b, s, q := DefaultWorldDef(), DefaultBodyDef(), DefaultShapeDef(), DefaultQueryFilter()
		m := s.BaseMaterial
		return flat(
			w.Gravity, w.RestitutionThreshold, w.RestitutionIterations, w.EnableRestitutionPropagation, w.HitEventThreshold,
			w.ContactHertz, w.ContactDampingRatio, w.ContactSpeed, w.MaximumLinearSpeed, w.IsotropicInertiaTolerance,
			w.EnableSleep, w.EnableContinuous,

			int(b.Type), b.Position, b.Rotation, b.LinearVelocity, b.AngularVelocity,
			b.LinearDamping, b.AngularDamping, b.GravityScale, b.SleepThreshold, b.SafetyFactor, b.FixedRotation,
			b.EnableSleep, b.IsAwake, b.IsBullet, b.IsEnabled, b.AllowFastRotation, b.EnableContactRecycling,

			m.Friction, m.Restitution, m.RollingResistance, int(m.UserMaterialId), int(m.CustomColor), s.Density,
			s.ExplosionScale, s.EnableCustomFiltering, s.IsSensor, s.EnableSensorEvents, s.EnableContactEvents,
			s.EnableHitEvents, s.EnablePreSolveEvents, s.InvokeContactCreation, s.UpdateBodyMass,
			s.EnableSpeculativeContact, m.TangentVelocity,

			s.Filter.CategoryBits, s.Filter.MaskBits, s.Filter.GroupIndex,
			q.CategoryBits, q.MaskBits, int(q.Id),

			int(StaticBody), int(KinematicBody), int(DynamicBody), BodyTypeCount,
			int(CapsuleShape), int(CompoundShape), int(HeightShape), int(HullShape), int(MeshShape), int(SphereShape),
			ShapeTypeCount,
		)
	},

	"bodyLifetime":              traceBodyLifetime,
	"worldLinks":                traceWorldLinks,
	"bodySteps":                 traceBodySteps,
	"shapeDistance":             traceShapeDistance,
	"shapeCast":                 traceShapeCast,
	"timeOfImpact":              traceTimeOfImpact,
	"solveSimplex":              traceSolveSimplex,
	"separation":                traceSeparation,
	"shapeQueries":              traceShapeQueries,
	"findIncidentFace":          traceFindIncidentFace,
	"clipPolygon":               traceClipPolygon,
	"collideSpheres":            traceCollideSpheres,
	"collideCapsuleAndSphere":   traceCollideCapsuleAndSphere,
	"collideCapsules":           traceCollideCapsules,
	"collideHullAndSphere":      traceCollideHullAndSphere,
	"collideHullAndCapsule":     traceCollideHullAndCapsule,
	"separatingAxis":            traceSeparatingAxis,
	"collideHulls":              traceCollideHulls,
	"collideTriangleAndSphere":  traceCollideTriangleAndSphere,
	"collideTriangleAndCapsule": traceCollideTriangleAndCapsule,
	"collideTriangleAndHull":    traceCollideTriangleAndHull,
	"closestPointOnTriangle": func(a *traceArgs) []float32 {
		point, feature := closestPointOnTriangle(a.v3(), a.v3(), a.v3(), a.v3())
		return flat(point, int(feature))
	},
	"worldSteps":       traceWorldSteps,
	"pairSet":          tracePairSet,
	"contactLinks":     traceContactLinks,
	"dynamicTree":      traceDynamicTree,
	"broadPhase":       traceBroadPhase,
	"islands":          traceIslands,
	"contactSteps":     traceContactSteps,
	"continuousSteps":  traceContactSteps,
	"jointSteps":       traceJointSteps,
	"worldQueries":     traceWorldQueries,
	"sensorSteps":      traceSensorSteps,
	"submerged":        traceSubmerged,
	"surfaceSteps":     traceSurfaceSteps,
	"createMesh":       traceCreateMesh,
	"queryMesh":        traceQueryMesh,
	"collideMesh":      traceCollideMesh,
	"meshSteps":        traceMeshSteps,
	"queryHeightField": traceQueryHeightField,
	"heightFieldSteps": traceHeightFieldSteps,
	"queryCompound":    traceQueryCompound,
	"compoundSteps":    traceCompoundSteps,
	"drawSteps":        traceDrawSteps,
	"drawJoints":       traceDrawJoints,
	"updateContact":    traceUpdateContact,
}

func traceRayCastAABB(a *traceArgs) []float32 {
	minFraction, maxFraction, hit := rayCastAABB(a.aabb(), a.v3(), a.v3())
	return flat(minFraction, maxFraction, hit)
}

func parseTraceFloats(t *testing.T, text string) []float32 {
	t.Helper()
	var out []float32
	for _, token := range strings.Fields(text) {
		bits, err := strconv.ParseUint(token, 16, 32)
		if err != nil {
			t.Fatalf("invalid trace float %q: %v", token, err)
		}
		out = append(out, math.Float32frombits(uint32(bits)))
	}
	return out
}

// TestMathConformance compares every bit with the C reference. See
// tools/conformance/README.md.
func TestMathConformance(t *testing.T) {
	file, err := os.Open("testdata/conformance/math.txt")
	if err != nil {
		t.Fatal(err)
	}
	defer func() { _ = file.Close() }()

	scanner := bufio.NewScanner(file)
	if !scanner.Scan() || !strings.HasPrefix(scanner.Text(), "# box3d-go conformance trace v1 ") {
		t.Fatal("the trace has no v1 header")
	}

	seen := map[string]bool{}
	for scanner.Scan() {
		header := strings.Fields(scanner.Text())
		if len(header) != 3 || header[0] != "fn" {
			t.Fatalf("invalid function header %q", scanner.Text())
		}
		name := header[1]
		count, err := strconv.Atoi(header[2])
		if err != nil {
			t.Fatal(err)
		}
		port, ok := mathTrace[name]
		if !ok {
			t.Fatalf("the trace holds %s, which has no port", name)
		}
		seen[name] = true

		failures := 0
		for i := range count {
			if !scanner.Scan() {
				t.Fatalf("%s ends at case %d of %d", name, i, count)
			}
			input, output, _ := strings.Cut(scanner.Text(), " | ")
			in := parseTraceFloats(t, input)
			want := parseTraceFloats(t, output)
			args := &traceArgs{in: in}
			got := port(args)
			if len(args.in) != 0 || len(got) != len(want) {
				t.Fatalf("%s leaves %d inputs and returns %d values, want 0 and %d", name, len(args.in), len(got), len(want))
			}
			for j := range want {
				if !sameBits(got[j], want[j]) {
					failures++
					if failures <= 3 {
						t.Errorf("%s case %d value %d: got %v, want %v, inputs %v", name, i, j, got[j], want[j], in)
					}
				}
			}
		}
	}
	if err := scanner.Err(); err != nil {
		t.Fatal(err)
	}
	for name := range mathTrace {
		if !seen[name] {
			t.Errorf("the trace does not hold %s", name)
		}
	}
}

// sameBits tells the two zeros apart. Every NaN is the same, because C and
// Go do not promise its payload.
func sameBits(a, b float32) bool {
	return math.Float32bits(a) == math.Float32bits(b) || a != a && b != b
}
