package b3

import "math"

// This package computes in float32. A compiler can fuse a product with the
// sum that takes it, which rounds once and not twice, and only some targets
// do. So every product sits inside an explicit float32 conversion, which the
// Go specification makes a rounding point. TestProductsAreRounded checks it.

// Vec2 is a 2D vector.
type Vec2 struct {
	X, Y float32
}

// Vec3 is a 3D vector. It represents a point or a free vector.
type Vec3 struct {
	X, Y, Z float32
}

// Quat is a quaternion: a vector part V and a scalar part S. A rotation is a
// quaternion of unit length.
type Quat struct {
	V Vec3
	S float32
}

// Transform is a rigid transform: a rotation Q followed by a translation P.
type Transform struct {
	P Vec3
	Q Quat
}

// Pos is a position in the world.
//
// Pos and WorldTransform keep their own names so that a signature tells a
// world position from a local one.
type Pos = Vec3

// WorldTransform is the transform of a body in the world.
type WorldTransform = Transform

// Mat3 is a 3-by-3 matrix, stored as its columns.
type Mat3 struct {
	Cx, Cy, Cz Vec3
}

// CosSin is a cosine and sine pair.
type CosSin struct {
	Cosine, Sine float32
}

// Plane separates space. The separation of a point is
// dot(normal, point) - offset.
type Plane struct {
	Normal Vec3
	Offset float32
}

// SegmentDistanceResult is the pair of closest points of two segments or two
// lines. Each fraction locates its point between the two ends.
type SegmentDistanceResult struct {
	Point1    Vec3
	Fraction1 float32
	Point2    Vec3
	Fraction2 float32
}

// Pi is the ratio of a circumference to its diameter.
const Pi float32 = 3.14159265359

const (
	// tau is one full turn in radians.
	tau = 2 * Pi

	// scalarEpsilon is FLT_EPSILON, the spacing of float32 at one.
	scalarEpsilon float32 = 0x1p-23

	// scalarTiny is 1000 * FLT_MIN. A squared length or a determinant at or
	// below it is too small to divide by.
	scalarTiny float32 = 1000 * 0x1p-126

	// upstream 100.0f * FLT_EPSILON
	normalizedTolerance = 100 * scalarEpsilon

	// upstream 20.0f * FLT_EPSILON
	quatNormalizedTolerance = 20 * scalarEpsilon
)

// Vec3AxisX returns the unit vector along x.
func Vec3AxisX() Vec3 { return Vec3{X: 1} }

// Vec3AxisY returns the unit vector along y.
func Vec3AxisY() Vec3 { return Vec3{Y: 1} }

// Vec3AxisZ returns the unit vector along z.
func Vec3AxisZ() Vec3 { return Vec3{Z: 1} }

// QuatIdentity returns the rotation that rotates nothing. The zero Quat is
// not a rotation.
func QuatIdentity() Quat { return Quat{S: 1} }

// TransformIdentity returns the transform that moves and rotates nothing.
// The zero Transform is not valid, because its rotation is not.
func TransformIdentity() Transform { return Transform{Q: QuatIdentity()} }

// Mat3Identity returns the identity matrix.
func Mat3Identity() Mat3 { return makeDiagonalMatrix(1, 1, 1) }

// MinFloat returns the smaller of a and b. Equal values return b, which
// tells the two zeros apart. The min of Go orders them by sign.
func MinFloat(a, b float32) float32 {
	if a < b {
		return a
	}
	return b
}

// MaxFloat returns the larger of a and b. Equal values return b, which tells
// the two zeros apart. The max of Go orders them by sign.
func MaxFloat(a, b float32) float32 {
	if a > b {
		return a
	}
	return b
}

// AbsFloat returns the absolute value of a. Negative zero stays negative
// zero.
func AbsFloat(a float32) float32 {
	if a < 0 {
		return -a
	}
	return a
}

// ClampFloat returns a limited to [lower, upper].
func ClampFloat(a, lower, upper float32) float32 {
	if a < lower {
		return lower
	}
	if upper < a {
		return upper
	}
	return a
}

// IsValidFloat reports whether a is neither NaN nor an infinity.
func IsValidFloat(a float32) bool {
	return math.Float32bits(a)&0x7f800000 != 0x7f800000
}

// sqrt returns the square root, rounded once to float32.
func sqrt(a float32) float32 { return float32(math.Sqrt(float64(a))) }

// LerpFloat interpolates between a and b by alpha.
func LerpFloat(a, b, alpha float32) float32 {
	return float32((1-alpha)*a) + float32(alpha*b)
}

// Atan2 returns an approximate angle of the point (x, y) in radians, in the
// range [-pi, pi]. It is accurate to about 0.0023 degrees. The angle of the
// origin is zero.
//
// The standard library is not used because its result can differ between
// architectures.
func Atan2(y, x float32) float32 {
	if x == 0 && y == 0 {
		return 0
	}

	ax := AbsFloat(x)
	ay := AbsFloat(y)
	mx := MaxFloat(ay, ax)
	mn := MinFloat(ay, ax)
	a := mn / mx

	// Minimax polynomial approximation to atan(a) on [0,1]
	s := float32(a * a)
	c := float32(s * a)
	q := float32(s * s)
	r := float32(0.024840285*q) + 0.18681418
	t := float32(-0.094097948*q) - 0.33213072
	r = float32(r*s) + t
	r = float32(r*c) + a

	// Map to full circle
	if ay > ax {
		r = 1.57079637 - r
	}
	if x < 0 {
		r = 3.14159274 - r
	}
	if y < 0 {
		r = -r
	}
	return r
}

// UnwindAngle converts any angle in radians into the range [-pi, pi].
//
// The remainder of two float32 values is exact, so the float64 remainder
// rounds to it unchanged. math.Remainder is a software loop, so the two
// common cases are inline. The nearest multiple of tau is zero up to pi, and
// the angle returns unchanged. Between pi and three pi it is one, and the
// difference is exact because the angle is within a factor of two of tau.
func UnwindAngle(radians float32) float32 {
	const threePi = 3 * float64(Pi)

	a := radians
	if -Pi <= a && a <= Pi {
		return radians
	}
	if Pi < a && float64(a) < threePi {
		return a - tau
	}
	if -threePi < float64(a) && a < -Pi {
		// Negated so that minus tau gives the negative zero of the remainder.
		return -(-a - tau)
	}
	return float32(math.Remainder(float64(a), float64(tau)))
}

// ComputeCosSin returns the approximate cosine and sine of an angle in
// radians. The pair has unit length, and its angle is accurate to about 0.1
// degrees.
//
// https://en.wikipedia.org/wiki/Bh%C4%81skara_I%27s_sine_approximation_formula
func ComputeCosSin(radians float32) CosSin {
	x := UnwindAngle(radians)
	pi2 := float32(Pi * Pi)

	// cosine needs angle in [-pi/2, pi/2]
	var c float32
	if x < -0.5*Pi {
		y := x + Pi
		y2 := float32(y * y)
		c = -(pi2 - float32(4*y2)) / (pi2 + y2)
	} else if x > 0.5*Pi {
		y := x - Pi
		y2 := float32(y * y)
		c = -(pi2 - float32(4*y2)) / (pi2 + y2)
	} else {
		y2 := float32(x * x)
		c = (pi2 - float32(4*y2)) / (pi2 + y2)
	}

	// sine needs angle in [0, pi]
	var s float32
	if x < 0 {
		y := x + Pi
		p := Pi - y
		s = -16 * y * p / (float32(5*pi2) - float32(4*y*p))
	} else {
		p := Pi - x
		s = 16 * x * p / (float32(5*pi2) - float32(4*x*p))
	}

	mag := sqrt(float32(s*s) + float32(c*c))
	invMag := float32(0)
	if mag > 0 {
		invMag = 1 / mag
	}
	return CosSin{Cosine: float32(c * invMag), Sine: float32(s * invMag)}
}

// Add returns v + o.
func (v Vec3) Add(o Vec3) Vec3 {
	return Vec3{X: v.X + o.X, Y: v.Y + o.Y, Z: v.Z + o.Z}
}

// Sub returns v - o.
func (v Vec3) Sub(o Vec3) Vec3 {
	return Vec3{X: v.X - o.X, Y: v.Y - o.Y, Z: v.Z - o.Z}
}

// Mul returns v scaled by s.
func (v Vec3) Mul(s float32) Vec3 {
	return Vec3{X: float32(s * v.X), Y: float32(s * v.Y), Z: float32(s * v.Z)}
}

// Dot returns the dot product of v and o.
func (v Vec3) Dot(o Vec3) float32 {
	return float32(v.X*o.X) + float32(v.Y*o.Y) + float32(v.Z*o.Z)
}

// LenSq returns the squared length of v.
func (v Vec3) LenSq() float32 { return v.Dot(v) }

// Len returns the length of v.
func (v Vec3) Len() float32 { return sqrt(v.LenSq()) }

// Distance returns the distance between v and o.
func (v Vec3) Distance(o Vec3) float32 { return o.Sub(v).Len() }

// DistanceSq returns the squared distance between v and o.
func (v Vec3) DistanceSq(o Vec3) float32 { return o.Sub(v).LenSq() }

// Normalize returns the unit vector with the direction of v. A vector too
// short to have a direction returns the zero vector.
func (v Vec3) Normalize() Vec3 {
	lengthSquared := v.LenSq()
	if !(lengthSquared > scalarTiny) {
		return Vec3{}
	}
	return v.Mul(1 / sqrt(lengthSquared))
}

// GetLengthAndNormalize returns the length of v and the unit vector with its
// direction. A vector too short to have a direction returns zero for both.
func GetLengthAndNormalize(v Vec3) (float32, Vec3) {
	lengthSquared := v.LenSq()
	if !(lengthSquared > scalarTiny) {
		return 0, Vec3{}
	}
	length := sqrt(lengthSquared)
	return length, v.Mul(1 / length)
}

// Neg returns the negation of a.
func Neg(a Vec3) Vec3 {
	return Vec3{X: -a.X, Y: -a.Y, Z: -a.Z}
}

// MulComponents returns the component-wise product of a and b.
func MulComponents(a, b Vec3) Vec3 {
	return Vec3{X: float32(a.X * b.X), Y: float32(a.Y * b.Y), Z: float32(a.Z * b.Z)}
}

// MulAdd returns a + s * b.
func MulAdd(a Vec3, s float32, b Vec3) Vec3 {
	return Vec3{
		X: a.X + float32(s*b.X),
		Y: a.Y + float32(s*b.Y),
		Z: a.Z + float32(s*b.Z),
	}
}

// MulSub returns a - s * b.
func MulSub(a Vec3, s float32, b Vec3) Vec3 {
	return Vec3{
		X: a.X - float32(s*b.X),
		Y: a.Y - float32(s*b.Y),
		Z: a.Z - float32(s*b.Z),
	}
}

// Cross returns the cross product of a and b.
func Cross(a, b Vec3) Vec3 {
	return Vec3{
		X: float32(a.Y*b.Z) - float32(a.Z*b.Y),
		Y: float32(a.Z*b.X) - float32(a.X*b.Z),
		Z: float32(a.X*b.Y) - float32(a.Y*b.X),
	}
}

// Perp returns a unit vector perpendicular to the unit vector a.
func Perp(a Vec3) Vec3 {
	// Suppose vector a has all equal components and is a unit vector: a = (s, s, s)
	// Then 3*s*s = 1, s = sqrt(1/3) = 0.57735. This means that at least one component
	// of a unit vector must be greater or equal to 0.57735.
	var p Vec3
	if exceedsHalf(a.X) {
		p = Vec3{X: a.Y, Y: -a.X}
	} else {
		p = Vec3{Y: a.Z, Z: -a.Y}
	}
	return p.Normalize()
}

// exceedsHalf reports whether a is outside [-0.5, 0.5].
func exceedsHalf(a float32) bool {
	return a < -0.5 || 0.5 < a
}

// IsNormalized reports whether a has unit length.
func IsNormalized(a Vec3) bool {
	return AbsFloat(1-a.LenSq()) < normalizedTolerance
}

// Lerp interpolates between a and b by alpha, in the range [0, 1].
func Lerp(a, b Vec3, alpha float32) Vec3 {
	return Blend2(1-alpha, a, alpha, b)
}

// Blend2 returns s * a + t * b.
func Blend2(s float32, a Vec3, t float32, b Vec3) Vec3 {
	return Vec3{
		X: float32(s*a.X) + float32(t*b.X),
		Y: float32(s*a.Y) + float32(t*b.Y),
		Z: float32(s*a.Z) + float32(t*b.Z),
	}
}

// Abs returns the component-wise absolute value of a.
func Abs(a Vec3) Vec3 {
	return Vec3{X: AbsFloat(a.X), Y: AbsFloat(a.Y), Z: AbsFloat(a.Z)}
}

// Sign returns -1 or 1 for each component of a. Zero returns 1.
func Sign(a Vec3) Vec3 {
	return Vec3{X: signFloat(a.X), Y: signFloat(a.Y), Z: signFloat(a.Z)}
}

func signFloat(a float32) float32 {
	if a >= 0 {
		return 1
	}
	return -1
}

// Min returns the component-wise minimum of a and b.
func Min(a, b Vec3) Vec3 {
	return Vec3{X: MinFloat(a.X, b.X), Y: MinFloat(a.Y, b.Y), Z: MinFloat(a.Z, b.Z)}
}

// Max returns the component-wise maximum of a and b.
func Max(a, b Vec3) Vec3 {
	return Vec3{X: MaxFloat(a.X, b.X), Y: MaxFloat(a.Y, b.Y), Z: MaxFloat(a.Z, b.Z)}
}

// Clamp returns a limited component-wise to the box [lower, upper].
func Clamp(a, lower, upper Vec3) Vec3 {
	return Vec3{
		X: ClampFloat(a.X, lower.X, upper.X),
		Y: ClampFloat(a.Y, lower.Y, upper.Y),
		Z: ClampFloat(a.Z, lower.Z, upper.Z),
	}
}

// SafeScale returns the scale a with each component kept at least MinScale
// away from zero. A negative scale stays negative.
func SafeScale(a Vec3) Vec3 {
	least := Vec3{X: MinScale, Y: MinScale, Z: MinScale}
	return MulComponents(Sign(a), Max(Abs(a), least))
}

// IsNormalizedQuat reports whether q has unit length.
func IsNormalizedQuat(q Quat) bool {
	qq := DotQuat(q, q)
	return 1-quatNormalizedTolerance < qq && qq < 1+quatNormalizedTolerance
}

// RotateVector rotates v by q.
func RotateVector(q Quat, v Vec3) Vec3 {
	// v + 2 * cross(q.v, cross(q.v, v) + q.s * v)
	t1 := Cross(q.V, v)
	t2 := MulAdd(t1, q.S, v)
	t3 := Cross(q.V, t2)
	return MulAdd(v, 2, t3)
}

// InvRotateVector rotates v by the inverse of q.
func InvRotateVector(q Quat, v Vec3) Vec3 {
	// v + 2 * cross(q.v, cross(q.v, v) - q.s * v)
	t1 := Cross(q.V, v)
	t2 := MulSub(t1, q.S, v)
	t3 := Cross(q.V, t2)
	return MulAdd(v, 2, t3)
}

// DotQuat returns the dot product of two quaternions. A negative result
// means that they have opposite polarity.
func DotQuat(a, b Quat) float32 {
	return a.V.Dot(b.V) + float32(a.S*b.S)
}

// MulQuat returns the rotation that applies q2, then q1.
func MulQuat(q1, q2 Quat) Quat {
	t1 := Cross(q1.V, q2.V)
	t2 := MulAdd(t1, q1.S, q2.V)
	t3 := MulAdd(t2, q2.S, q1.V)
	return Quat{V: t3, S: float32(q1.S*q2.S) - q1.V.Dot(q2.V)}
}

// InvMulQuat returns inv(q1) * q2, the rotation of q2 relative to q1.
func InvMulQuat(q1, q2 Quat) Quat {
	t1 := Cross(q2.V, q1.V)
	t2 := MulAdd(t1, q1.S, q2.V)
	t3 := MulSub(t2, q2.S, q1.V)
	return Quat{V: t3, S: float32(q1.S*q2.S) + q1.V.Dot(q2.V)}
}

// Conjugate returns the inverse of the rotation q.
func Conjugate(q Quat) Quat { return Quat{V: Neg(q.V), S: q.S} }

// NegateQuat returns q with every component negated. It is the same rotation
// with the opposite polarity.
func NegateQuat(q Quat) Quat { return Quat{V: Neg(q.V), S: -q.S} }

// NormalizeQuat rescales q to unit length. A quaternion too short to be a
// rotation returns the identity.
func NormalizeQuat(q Quat) Quat {
	lengthSquared := DotQuat(q, q)
	if !(lengthSquared > scalarTiny) {
		return QuatIdentity()
	}
	inv := 1 / sqrt(lengthSquared)
	return Quat{V: q.V.Mul(inv), S: float32(inv * q.S)}
}

// MakeQuatFromAxisAngle returns the rotation by an angle in radians around
// an axis. It panics when the axis is not a unit vector.
func MakeQuatFromAxisAngle(axis Vec3, radians float32) Quat {
	if !IsNormalized(axis) {
		panic("box3d: MakeQuatFromAxisAngle needs a unit axis")
	}
	cs := ComputeCosSin(float32(0.5 * radians))
	return Quat{V: axis.Mul(cs.Sine), S: cs.Cosine}
}

// GetAxisAngle returns the axis and the angle in radians of the rotation q.
// The identity has no axis and returns the zero vector.
func GetAxisAngle(q Quat) (Vec3, float32) {
	length := q.V.Len()
	radians := float32(2 * Atan2(length, q.S))
	if !(length > 0) {
		return Vec3{}, radians
	}
	return q.V.Mul(1 / length), radians
}

// GetQuatAngle returns the angle of the rotation q, in radians.
func GetQuatAngle(q Quat) float32 {
	return float32(2 * Atan2(q.V.Len(), q.S))
}

// MakeQuatFromMatrix returns the rotation of a rotation matrix.
func MakeQuatFromMatrix(m Mat3) Quat {
	c1, c2, c3 := m.Cx, m.Cy, m.Cz

	var q Quat
	trace := c1.X + c2.Y + c3.Z
	switch {
	case trace >= 0:
		q.V.X = c2.Z - c3.Y
		q.V.Y = c3.X - c1.Z
		q.V.Z = c1.Y - c2.X
		q.S = trace + 1
	case c1.X > c2.Y && c1.X > c3.Z:
		q.V.X = c1.X - c2.Y - c3.Z + 1
		q.V.Y = c2.X + c1.Y
		q.V.Z = c3.X + c1.Z
		q.S = c2.Z - c3.Y
	case c2.Y > c3.Z:
		q.V.X = c1.Y + c2.X
		q.V.Y = c2.Y - c3.Z - c1.X + 1
		q.V.Z = c3.Y + c2.Z
		q.S = c3.X - c1.Z
	default:
		q.V.X = c1.Z + c3.X
		q.V.Y = c2.Z + c3.Y
		q.V.Z = c3.Z - c1.X - c2.Y + 1
		q.S = c1.Y - c2.X
	}

	// The algorithm is simplified and made more accurate by normalizing at the end
	return NormalizeQuat(q)
}

// ComputeQuatBetweenUnitVectors returns the rotation that carries v1 onto
// v2. It panics when either is not a unit vector.
func ComputeQuatBetweenUnitVectors(v1, v2 Vec3) Quat {
	if !IsNormalized(v1) || !IsNormalized(v2) {
		panic("box3d: ComputeQuatBetweenUnitVectors needs two unit vectors")
	}

	var out Quat
	m := Lerp(v1, v2, 0.5)
	if m.LenSq() > normalizedTolerance*normalizedTolerance {
		out.V = Cross(v1, m)
		out.S = v1.Dot(m)
	} else if AbsFloat(v1.X) > 0.5 {
		// Anti-parallel: Use a perpendicular vector
		out.V = Vec3{X: v1.Y, Y: -v1.X}
	} else {
		out.V = Vec3{Y: v1.Z, Z: -v1.Y}
	}

	// The algorithm is simplified and made more accurate by normalizing at the end
	return NormalizeQuat(out)
}

// GetTwistAngle returns the rotation of q around the z-axis in radians, in
// the range [-pi, pi].
func GetTwistAngle(q Quat) float32 {
	// Account for polarity to keep the twist angle in range.
	// This is simpler than asking the user to check polarity or unwinding.
	y, x := q.V.Z, q.S
	if q.S < 0 {
		y, x = -y, -x
	}
	return float32(Atan2(y, x) * 2)
}

// GetSwingAngle returns the angle between the z-axis and the z-axis rotated
// by q in radians, in the range [0, pi].
func GetSwingAngle(q Quat) float32 {
	// Polarity should not matter because all terms are squared.
	x := sqrt(float32(q.V.Z*q.V.Z) + float32(q.S*q.S))
	y := sqrt(float32(q.V.X*q.V.X) + float32(q.V.Y*q.V.Y))
	return float32(2 * Atan2(y, x))
}

// NLerp interpolates between q1 and q2 by alpha and renormalizes. It takes
// the short way around.
func NLerp(q1, q2 Quat, alpha float32) Quat {
	if DotQuat(q1, q2) < 0 {
		q1 = NegateQuat(q1)
	}
	return NormalizeQuat(Quat{V: Lerp(q1.V, q2.V, alpha), S: LerpFloat(q1.S, q2.S, alpha)})
}

// MulTransforms composes two transforms. Applied to a point local to frame
// b, the result converts it to a point local to frame a, then to a point in
// the world frame. This is useful if frame b is a child of frame a.
func MulTransforms(a, b Transform) Transform {
	return Transform{P: RotateVector(a.Q, b.P).Add(a.P), Q: MulQuat(a.Q, b.Q)}
}

// InvMulTransforms returns the transform that converts a point local to
// frame b into a point local to frame a.
func InvMulTransforms(a, b Transform) Transform {
	return Transform{P: InvRotateVector(a.Q, b.P.Sub(a.P)), Q: InvMulQuat(a.Q, b.Q)}
}

// InvertTransform returns the inverse of t.
func InvertTransform(t Transform) Transform {
	return Transform{P: InvRotateVector(t.Q, Neg(t.P)), Q: Conjugate(t.Q)}
}

// TransformPoint carries the point p from the frame of t into the parent
// frame, for example from local space into world space.
func TransformPoint(t Transform, p Vec3) Vec3 {
	return RotateVector(t.Q, p).Add(t.P)
}

// InvTransformPoint carries the point p from the parent frame into the frame
// of t, for example from world space into local space.
func InvTransformPoint(t Transform, p Vec3) Vec3 {
	return InvRotateVector(t.Q, p.Sub(t.P))
}

// Det returns the determinant of m.
func Det(m Mat3) float32 { return m.Cx.Dot(Cross(m.Cy, m.Cz)) }

// InvertMatrix returns the inverse of m. A singular matrix returns the zero
// matrix.
func InvertMatrix(m Mat3) Mat3 {
	var out Mat3
	invertTo(&out, &m)
	return out
}

// invertTo is InvertMatrix without copies. It stores one float at a time,
// because a wide load of a Mat3 waits for the narrow stores of a literal.
func invertTo(out, m *Mat3) {
	x := Cross(m.Cy, m.Cz)
	det := m.Cx.Dot(x)
	if !(AbsFloat(det) > scalarTiny) {
		*out = Mat3{}
		return
	}

	inv := 1 / det
	x = x.Mul(inv)
	y := Cross(m.Cz, m.Cx).Mul(inv)
	z := Cross(m.Cx, m.Cy).Mul(inv)
	out.Cx.X, out.Cx.Y, out.Cx.Z = x.X, y.X, z.X
	out.Cy.X, out.Cy.Y, out.Cy.Z = x.Y, y.Y, z.Y
	out.Cz.X, out.Cz.Y, out.Cz.Z = x.Z, y.Z, z.Z
}

// InvertT returns the transpose of the inverse of m. The two are the same
// for a symmetric matrix, such as an inertia tensor. A singular matrix
// returns the zero matrix.
func InvertT(m Mat3) Mat3 {
	det := Det(m)
	if !(AbsFloat(det) > scalarTiny) {
		return Mat3{}
	}

	inv := 1 / det
	return Mat3{
		Cx: Cross(m.Cy, m.Cz).Mul(inv),
		Cy: Cross(m.Cz, m.Cx).Mul(inv),
		Cz: Cross(m.Cx, m.Cy).Mul(inv),
	}
}

// Solve3 solves m * x = a for the vector x. It is cheaper than the inverse
// for a single use. A singular matrix returns the zero vector.
func Solve3(m Mat3, a Vec3) Vec3 {
	det := Det(m)
	if !(AbsFloat(det) > scalarTiny) {
		return Vec3{}
	}

	inv := 1 / det
	return Vec3{
		X: float32(inv * Cross(m.Cy, m.Cz).Dot(a)),
		Y: float32(inv * Cross(m.Cz, m.Cx).Dot(a)),
		Z: float32(inv * Cross(m.Cx, m.Cy).Dot(a)),
	}
}

// MulMV returns the product of the matrix m and the vector a.
func MulMV(m Mat3, a Vec3) Vec3 {
	return Vec3{
		X: float32(m.Cx.X*a.X) + float32(m.Cy.X*a.Y) + float32(m.Cz.X*a.Z),
		Y: float32(m.Cx.Y*a.X) + float32(m.Cy.Y*a.Y) + float32(m.Cz.Y*a.Z),
		Z: float32(m.Cx.Z*a.X) + float32(m.Cy.Z*a.Y) + float32(m.Cz.Z*a.Z),
	}
}

// NegateMat3 returns the negation of a.
func NegateMat3(a Mat3) Mat3 {
	return Mat3{Cx: Neg(a.Cx), Cy: Neg(a.Cy), Cz: Neg(a.Cz)}
}

// AddMM returns a + b.
func AddMM(a, b Mat3) Mat3 {
	return Mat3{Cx: a.Cx.Add(b.Cx), Cy: a.Cy.Add(b.Cy), Cz: a.Cz.Add(b.Cz)}
}

// SubMM returns a - b.
func SubMM(a, b Mat3) Mat3 {
	return Mat3{Cx: a.Cx.Sub(b.Cx), Cy: a.Cy.Sub(b.Cy), Cz: a.Cz.Sub(b.Cz)}
}

// MulSM returns a scaled by s.
func MulSM(s float32, a Mat3) Mat3 {
	return Mat3{Cx: a.Cx.Mul(s), Cy: a.Cy.Mul(s), Cz: a.Cz.Mul(s)}
}

// MulMM returns the matrix product a * b.
func MulMM(a, b Mat3) Mat3 {
	return Mat3{Cx: MulMV(a, b.Cx), Cy: MulMV(a, b.Cy), Cz: MulMV(a, b.Cz)}
}

// Transpose returns the transpose of m.
func Transpose(m Mat3) Mat3 {
	return Mat3{
		Cx: Vec3{X: m.Cx.X, Y: m.Cy.X, Z: m.Cz.X},
		Cy: Vec3{X: m.Cx.Y, Y: m.Cy.Y, Z: m.Cz.Y},
		Cz: Vec3{X: m.Cx.Z, Y: m.Cy.Z, Z: m.Cz.Z},
	}
}

// AbsMat3 returns the component-wise absolute value of m.
func AbsMat3(m Mat3) Mat3 {
	return Mat3{Cx: Abs(m.Cx), Cy: Abs(m.Cy), Cz: Abs(m.Cz)}
}

// MakeMatrixFromQuat returns the rotation matrix of q. It is faster than
// RotateVector when many vectors share a rotation.
func MakeMatrixFromQuat(q Quat) Mat3 {
	xx := float32(q.V.X * q.V.X)
	yy := float32(q.V.Y * q.V.Y)
	zz := float32(q.V.Z * q.V.Z)
	xy := float32(q.V.X * q.V.Y)
	xz := float32(q.V.X * q.V.Z)
	xw := float32(q.V.X * q.S)
	yz := float32(q.V.Y * q.V.Z)
	yw := float32(q.V.Y * q.S)
	zw := float32(q.V.Z * q.S)

	return Mat3{
		Cx: Vec3{X: 1 - float32(2*(yy+zz)), Y: float32(2 * (xy + zw)), Z: float32(2 * (xz - yw))},
		Cy: Vec3{X: float32(2 * (xy - zw)), Y: 1 - float32(2*(xx+zz)), Z: float32(2 * (yz + xw))},
		Cz: Vec3{X: float32(2 * (xz + yw)), Y: float32(2 * (yz - xw)), Z: 1 - float32(2*(xx+yy))},
	}
}

// Steiner returns the inertia tensor of a point mass at an offset from the
// origin. Add it to a central inertia to move the reference point.
//
// https://en.wikipedia.org/wiki/Parallel_axis_theorem
func Steiner(mass float32, origin Vec3) Mat3 {
	// Usage: Io = Ic + Is and Ic = Io - Is
	xx := float32(origin.X * origin.X)
	yy := float32(origin.Y * origin.Y)
	zz := float32(origin.Z * origin.Z)
	ixx := float32(mass * (yy + zz))
	iyy := float32(mass * (xx + zz))
	izz := float32(mass * (xx + yy))
	ixy := float32(-mass * origin.X * origin.Y)
	ixz := float32(-mass * origin.X * origin.Z)
	iyz := float32(-mass * origin.Y * origin.Z)

	return Mat3{
		Cx: Vec3{X: ixx, Y: ixy, Z: ixz},
		Cy: Vec3{X: ixy, Y: iyy, Z: iyz},
		Cz: Vec3{X: ixz, Y: iyz, Z: izz},
	}
}

// SpringDamper simulates a one-dimensional mass-spring-damper and returns
// the new velocity. The caller then computes the new position:
//
//	position += timeStep * newVelocity
//
// It drives towards a zero position. Implicit integration makes the solution
// stable and free of transcendental functions.
func SpringDamper(hertz, dampingRatio, position, velocity, timeStep float32) float32 {
	omega := float32(tau * hertz)
	omegaH := float32(omega * timeStep)
	num := velocity - float32(omega*omegaH*position)
	den := 1 + float32(2*dampingRatio*omegaH) + float32(omegaH*omegaH)
	return num / den
}

// PointToSegmentDistance returns the point of the segment a-b that is
// closest to q.
func PointToSegmentDistance(a, b, q Vec3) Vec3 {
	ab := b.Sub(a)
	alpha := ab.Dot(q.Sub(a))
	if alpha <= 0 {
		// q projects outside interval [a, b] on the side of a
		return a
	}

	denominator := ab.Dot(ab)
	if alpha > denominator {
		// q projects outside interval [a, b] on the side of b
		return b
	}

	// q projects inside interval [a, b]
	return MulAdd(a, alpha/denominator, ab)
}

// LineDistance returns the closest points of two infinite lines. Each line
// is a point p and a direction d, and a fraction is a multiple of d.
func LineDistance(p1, d1, p2, d2 Vec3) SegmentDistanceResult {
	// Solve A*x = b
	a11 := d1.Dot(d1)
	a12 := -d1.Dot(d2)
	a21 := d2.Dot(d1)
	a22 := -d2.Dot(d2)

	w := p1.Sub(p2)
	b1 := -d1.Dot(w)
	b2 := -d2.Dot(w)

	det := float32(a11*a22) - float32(a12*a21)
	if det*det < scalarTiny {
		// Lines are parallel - project p2 onto line L1: x1 = p1 + s1 * d1
		s1 := p2.Sub(p1).Dot(d1) / d1.Dot(d1)
		return segmentPoints(p1, d1, s1, p2, d2, 0)
	}

	s1 := (float32(a22*b1) - float32(a12*b2)) / det
	s2 := (float32(a11*b2) - float32(a21*b1)) / det
	return segmentPoints(p1, d1, s1, p2, d2, s2)
}

// segmentPoints evaluates two lines at their fractions.
func segmentPoints(p1, d1 Vec3, s1 float32, p2, d2 Vec3, s2 float32) SegmentDistanceResult {
	return SegmentDistanceResult{
		Point1:    MulAdd(p1, s1, d1),
		Fraction1: s1,
		Point2:    MulAdd(p2, s2, d2),
		Fraction2: s2,
	}
}

// SegmentDistance returns the closest points of the segments p1-q1 and
// p2-q2.
func SegmentDistance(p1, q1, p2, q2 Vec3) SegmentDistanceResult {
	d1 := q1.Sub(p1)
	d2 := q2.Sub(p2)
	r := p1.Sub(p2)

	a := d1.Dot(d1)
	b := d1.Dot(d2)
	c := d1.Dot(r)
	e := d2.Dot(d2)
	f := d2.Dot(r)

	// Check if one of the segments degenerates into a point
	point1 := a < normalizedTolerance
	point2 := e < normalizedTolerance
	if point1 && point2 {
		return SegmentDistanceResult{Point1: p1, Point2: p2}
	}
	if point1 {
		s2 := ClampFloat(f/e, 0, 1)
		return SegmentDistanceResult{Point1: p1, Point2: MulAdd(p2, s2, d2), Fraction2: s2}
	}
	if point2 {
		s1 := ClampFloat(-c/a, 0, 1)
		return SegmentDistanceResult{Point1: MulAdd(p1, s1, d1), Fraction1: s1, Point2: p2}
	}

	// Non-degenerate case
	denom := float32(a*e) - float32(b*b)
	s1 := float32(0)
	if denom > scalarTiny {
		s1 = ClampFloat((float32(b*f)-float32(c*e))/denom, 0, 1)
	}
	s2 := (float32(b*s1) + f) / e

	// Clamp s2 and recompute s1 if necessary
	if s2 < 0 {
		s1 = ClampFloat(-c/a, 0, 1)
		s2 = 0
	} else if s2 > 1 {
		s1 = ClampFloat((b-c)/a, 0, 1)
		s2 = 1
	}
	return segmentPoints(p1, d1, s1, p2, d2, s2)
}

// IsValidVec3 reports whether no component of a is NaN or an infinity.
func IsValidVec3(a Vec3) bool {
	return IsValidFloat(a.X) && IsValidFloat(a.Y) && IsValidFloat(a.Z)
}

// IsValidQuat reports whether q is finite and has unit length.
func IsValidQuat(q Quat) bool {
	return IsValidVec3(q.V) && IsValidFloat(q.S) && IsNormalizedQuat(q)
}

// IsValidTransform reports whether a is finite and its rotation has unit
// length.
func IsValidTransform(a Transform) bool {
	return IsValidVec3(a.P) && IsValidQuat(a.Q)
}

// IsValidMat3 reports whether no entry of a is NaN or an infinity.
func IsValidMat3(a Mat3) bool {
	return IsValidVec3(a.Cx) && IsValidVec3(a.Cy) && IsValidVec3(a.Cz)
}

// IsValidPlane reports whether a has a unit normal and a finite offset.
func IsValidPlane(a Plane) bool {
	return IsValidVec3(a.Normal) && IsNormalized(a.Normal) && IsValidFloat(a.Offset)
}
