// The Go gopher was designed by Renée French and is licensed under CC BY 4.0.

package samples

import (
	"math/rand/v2"

	b3 "github.com/dhannyell/box3d-go"
)

func init() { register("Ragdoll", "Gophers", newGopherPile) }

const (
	gopherBlue  b3.HexColor = 0x6AD7E5
	gopherBeige b3.HexColor = 0xF6D2A2
	gopherWhite b3.HexColor = 0xFFFFFF
	gopherBlack b3.HexColor = 0x303030
	gopherBrown b3.HexColor = 0x5A4636
)

// gopherPart is a capsule of the gopher. It is a sphere when both ends are the
// same.
type gopherPart struct {
	from, to b3.Vec3
	radius   float32
	color    b3.HexColor
}

// The gopher looks along the Z axis. It is about two meters high, and the origin
// is the middle of its body.
var (
	gopherBody = []gopherPart{
		{b3.Vec3{Y: -0.5}, b3.Vec3{Y: 0.5}, 0.5, gopherBlue},
		{b3.Vec3{X: -0.4, Y: 0.88}, b3.Vec3{X: -0.4, Y: 0.88}, 0.12, gopherBlue},
		{b3.Vec3{X: 0.4, Y: 0.88}, b3.Vec3{X: 0.4, Y: 0.88}, 0.12, gopherBlue},
	}

	// The face stands out of the body, so that the body does not hide it.
	gopherFace = []gopherPart{
		{b3.Vec3{X: -0.23, Y: 0.55, Z: 0.34}, b3.Vec3{X: -0.23, Y: 0.55, Z: 0.34}, 0.22, gopherWhite},
		{b3.Vec3{X: 0.23, Y: 0.55, Z: 0.34}, b3.Vec3{X: 0.23, Y: 0.55, Z: 0.34}, 0.22, gopherWhite},
		{b3.Vec3{X: -0.18, Y: 0.55, Z: 0.5}, b3.Vec3{X: -0.18, Y: 0.55, Z: 0.5}, 0.09, gopherBlack},
		{b3.Vec3{X: 0.28, Y: 0.55, Z: 0.5}, b3.Vec3{X: 0.28, Y: 0.55, Z: 0.5}, 0.09, gopherBlack},
		{b3.Vec3{X: -0.08, Y: 0.2, Z: 0.48}, b3.Vec3{X: 0.08, Y: 0.2, Z: 0.48}, 0.11, gopherBeige},
		{b3.Vec3{X: -0.04, Y: 0.29, Z: 0.55}, b3.Vec3{X: 0.04, Y: 0.29, Z: 0.55}, 0.06, gopherBrown},
		{b3.Vec3{Y: -0.4, Z: -0.52}, b3.Vec3{Y: -0.4, Z: -0.52}, 0.1, gopherBeige},
	}

	// The joint of a limb is at its first end.
	gopherLimbs = [...]gopherPart{
		{b3.Vec3{X: -0.5, Y: 0.05, Z: 0.1}, b3.Vec3{X: -0.64, Y: -0.12, Z: 0.22}, 0.08, gopherBeige},
		{b3.Vec3{X: 0.5, Y: 0.05, Z: 0.1}, b3.Vec3{X: 0.64, Y: -0.12, Z: 0.22}, 0.08, gopherBeige},
		{b3.Vec3{X: -0.24, Y: -0.95, Z: 0.1}, b3.Vec3{X: -0.27, Y: -0.95, Z: 0.36}, 0.1, gopherBeige},
		{b3.Vec3{X: 0.24, Y: -0.95, Z: 0.1}, b3.Vec3{X: 0.27, Y: -0.95, Z: 0.36}, 0.1, gopherBeige},
	}
)

type gopherDef struct {
	pose  b3.Transform
	scale float32
	// group is a different number for each gopher, above zero. The parts of one
	// gopher do not touch each other.
	group int
}

// gopher is a body with two arms and two feet on springs.
type gopher struct {
	body  b3.BodyId
	limbs [len(gopherLimbs)]b3.BodyId
}

func newGopher(world b3.WorldId, def gopherDef) *gopher {
	g := &gopher{}
	bodyDef, solid := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.Position, bodyDef.Rotation = def.pose.P, def.pose.Q
	solid.Filter.GroupIndex = -def.group

	// The face has no mass and touches nothing. It keeps its category, because the
	// debug draw needs one.
	paint := b3.DefaultShapeDef()
	paint.Density = 0
	paint.Filter.MaskBits = 0

	g.body = b3.CreateBody(world, &bodyDef)
	for _, part := range gopherBody {
		part.addTo(g.body, solid, b3.Vec3{}, def.scale)
	}
	for _, part := range gopherFace {
		part.addTo(g.body, paint, b3.Vec3{}, def.scale)
	}
	for _, side := range []float32{-0.037, 0.037} {
		tooth := b3.MakeOffsetBoxHull(0.033*def.scale, 0.07*def.scale, 0.03*def.scale, b3.Vec3{X: side, Y: 0.06, Z: 0.52}.Mul(def.scale))
		paint.BaseMaterial.CustomColor = gopherWhite
		b3.CreateHullShape(g.body, &paint, tooth)
	}

	for i, part := range gopherLimbs {
		const maxAngle, hertz, dampingRatio = 0.5, 4, 0.5
		joint := part.from.Mul(def.scale)
		bodyDef.Position = b3.TransformPoint(def.pose, joint)
		g.limbs[i] = b3.CreateBody(world, &bodyDef)
		part.addTo(g.limbs[i], solid, part.from, def.scale)

		jointDef := b3.DefaultSphericalJointDef()
		jointDef.BodyIdA, jointDef.BodyIdB = g.body, g.limbs[i]
		jointDef.LocalFrameA.P = joint
		jointDef.EnableConeLimit, jointDef.ConeAngle = true, maxAngle
		jointDef.EnableTwistLimit, jointDef.LowerTwistAngle, jointDef.UpperTwistAngle = true, -maxAngle, maxAngle
		jointDef.EnableSpring, jointDef.Hertz, jointDef.DampingRatio = true, hertz, dampingRatio
		b3.CreateSphericalJoint(world, &jointDef)
	}
	return g
}

// addTo adds the part to a body. The origin is the place of the body in the
// gopher.
func (p gopherPart) addTo(body b3.BodyId, def b3.ShapeDef, origin b3.Vec3, scale float32) {
	def.BaseMaterial.CustomColor = p.color
	from, to, radius := p.from.Sub(origin).Mul(scale), p.to.Sub(origin).Mul(scale), p.radius*scale
	if from == to {
		b3.CreateSphereShape(body, &def, &b3.Sphere{Center: from, Radius: radius})
		return
	}
	b3.CreateCapsuleShape(body, &def, &b3.Capsule{Center1: from, Center2: to, Radius: radius})
}

// destroy removes the gopher with its joints.
func (g *gopher) destroy() {
	for _, limb := range g.limbs {
		b3.DestroyBody(limb)
	}
	b3.DestroyBody(g.body)
}

type gopherPile struct {
	Base
	count   int
	gophers []*gopher
}

// newGopherPile drops gophers into a box. This scene is not in the C samples.
func newGopherPile(ctx *Context) Sample {
	s := &gopherPile{
		Base:  NewBase(ctx, View{Yaw: 15, Pitch: 35, Radius: 9, Pivot: b3.Vec3{Y: 0.5}}),
		count: pick(ctx, 60, 120),
	}
	const halfWidth, height = 3, 1
	s.addPool(halfWidth, height)
	s.spawn()
	return s
}

// spawn drops the gophers again, in layers.
func (s *gopherPile) spawn() {
	for _, g := range s.gophers {
		g.destroy()
	}
	s.gophers = s.gophers[:0]

	const scale, columns, spacing, layerHeight, jitter, maxTurn = 0.5, 4, 1.4, 1.5, 0.2, 60 * degToRad
	random := rand.New(rand.NewPCG(1, 2))
	for i := range s.count {
		column, row, layer := i%columns, i/columns%columns, i/(columns*columns)
		const middle = 0.5 * (columns - 1)
		position := b3.Vec3{
			X: (float32(column)-middle)*spacing + between(random, -jitter, jitter),
			Y: 1.5 + float32(layer)*layerHeight,
			Z: (float32(row)-middle)*spacing + between(random, -jitter, jitter),
		}
		turn := b3.MakeQuatFromAxisAngle(b3.Vec3AxisY(), between(random, -maxTurn, maxTurn))
		s.gophers = append(s.gophers, newGopher(s.World, gopherDef{
			pose: b3.Transform{P: position, Q: turn}, scale: scale, group: i + 1,
		}))
	}
}

func (s *gopherPile) Panel(c Controls) {
	if c.IntSlider("Gophers", &s.count, 1, 150) {
		s.spawn()
	}
	if c.Button("Drop again") {
		s.spawn()
	}
}
