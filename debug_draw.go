package b3

import (
	"fmt"
	"math"
)

// DebugDraw shows a world on the screen of the application. Each function draws
// one kind of mark, in world space, and the options choose what [WorldId.Draw]
// shows. A function that is nil draws nothing.
//
// Start from [DefaultDebugDraw], set the functions that you have, and turn some
// options on. DrawShape and DrawSegment with DrawShapes and DrawJoints are a
// good first choice.
//
// The functions must not change the world.
type DebugDraw struct {
	// DrawShape draws a shape with the transform of its body. The userShape is
	// what WorldDef.CreateDebugShape returned for it, or nil without one.
	DrawShape func(shapeId ShapeId, userShape any, transform WorldTransform, color HexColor)

	DrawSegment func(p1, p2 Pos, color HexColor)

	// DrawTransform draws the three axes of a frame. Choose their length.
	DrawTransform func(transform WorldTransform)

	// DrawPoint draws a point. The size is in pixels.
	DrawPoint func(p Pos, size float32, color HexColor)

	// DrawSphere and DrawCapsule show the shapes of recorded queries. An alpha
	// of one is opaque.
	DrawSphere  func(p Pos, radius float32, color HexColor, alpha float32)
	DrawCapsule func(p1, p2 Pos, radius float32, color HexColor, alpha float32)

	DrawAABB func(box AABB, color HexColor)

	// DrawBox draws a box around the origin of the transform. The extents are
	// half widths.
	DrawBox func(extents Vec3, transform WorldTransform, color HexColor)

	DrawString func(p Pos, text string, color HexColor)

	// DrawingBounds is the part of the world to show. A body without a shape in
	// it does not appear.
	DrawingBounds AABB

	// MaskBits selects the shapes by the categories of their filter.
	MaskBits uint64

	// ForceScale is the length of a force of one newton, in meters.
	ForceScale float32

	// JointScale multiplies the DrawScale of each joint.
	JointScale float32

	DrawShapes bool
	DrawJoints bool

	// DrawJointExtras adds the force and the torque of each joint. It needs
	// DrawJoints.
	DrawJointExtras bool

	// DrawBounds shows the box that the broad phase keeps around each shape.
	DrawBounds bool

	// DrawMass shows the center of mass, and the mass of a dynamic body.
	DrawMass bool

	// DrawSleep shows how fast each awake body is, next to the speed that lets
	// it sleep. Blue is slow and red is fast.
	DrawSleep bool

	DrawBodyNames bool

	// DrawContacts shows the points where awake dynamic bodies touch. The next
	// options need it.
	DrawContacts bool

	// DrawAnchorA puts the contact points on body A, and not on body B.
	DrawAnchorA bool

	// Only the first one of these three that is on has an effect on the points.
	DrawContactNormals  bool
	DrawContactForces   bool
	DrawContactFeatures bool

	// DrawGraphColors shows the group in which the solver handles each contact
	// and each joint.
	DrawGraphColors bool

	// DrawIslands shows a box around the bodies that sleep together.
	DrawIslands bool
}

// DefaultDebugDraw returns a DebugDraw that shows nothing yet. Its bounds go
// 100 meters from the origin in each direction.
func DefaultDebugDraw() DebugDraw {
	return DebugDraw{
		DrawingBounds: AABB{LowerBound: Vec3{X: -100, Y: -100, Z: -100}, UpperBound: Vec3{X: 100, Y: 100, Z: 100}},
		MaskBits:      DefaultMaskBits,
		ForceScale:    0.001,
		JointScale:    1,
	}
}

// drawer is a DebugDraw that has all its functions.
type drawer struct {
	DebugDraw
	w *world
}

// fill replaces the functions that the application left out.
func (d *drawer) fill() {
	if d.DrawShape == nil {
		d.DrawShape = func(ShapeId, any, WorldTransform, HexColor) {}
	}
	if d.DrawSegment == nil {
		d.DrawSegment = func(Pos, Pos, HexColor) {}
	}
	if d.DrawTransform == nil {
		d.DrawTransform = func(WorldTransform) {}
	}
	if d.DrawPoint == nil {
		d.DrawPoint = func(Pos, float32, HexColor) {}
	}
	if d.DrawSphere == nil {
		d.DrawSphere = func(Pos, float32, HexColor, float32) {}
	}
	if d.DrawCapsule == nil {
		d.DrawCapsule = func(Pos, Pos, float32, HexColor, float32) {}
	}
	if d.DrawAABB == nil {
		d.DrawAABB = func(AABB, HexColor) {}
	}
	if d.DrawBox == nil {
		d.DrawBox = func(Vec3, WorldTransform, HexColor) {}
	}
	if d.DrawString == nil {
		d.DrawString = func(Pos, string, HexColor) {}
	}
}

// Draw shows the world with the functions and the options of draw. Call it
// between two steps.
func (id WorldId) Draw(draw *DebugDraw) {
	if !IsValidAABB(draw.DrawingBounds) {
		panic("box3d: DebugDraw.DrawingBounds is not valid, see DefaultDebugDraw")
	}
	w := getWorldFromId(id).mustBeUnlocked()
	w.drawnBodies.reset(len(w.bodies))
	w.drawnJoints.reset(len(w.joints))
	w.drawnContacts.reset(len(w.contacts))
	w.drawnIslands.reset(len(w.islands))

	d := drawer{DebugDraw: *draw, w: w}
	d.fill()
	for i := range w.broadPhase.trees {
		w.broadPhase.trees[i].Query(d.DrawingBounds, d.MaskBits, false, func(_ int, shapeId uint64) bool {
			d.shape(&w.shapes[shapeId])
			return true
		})
	}
	for bodyId := range w.bodies {
		if w.drawnBodies.get(bodyId) {
			d.body(&w.bodies[bodyId])
		}
	}
}

// destroyUserShape gives the debug shape back to the application.
func (w *world) destroyUserShape(s *shape) {
	if s.userShape != nil && w.destroyDebugShape != nil {
		w.destroyDebugShape(s.userShape)
	}
	s.userShape = nil
}

// shapeColor shows the state of the body, unless the shape has its own color.
// The states that can be a problem have a strong color.
func (w *world) shapeColor(s *shape, b *body, sim *bodySim) HexColor {
	custom, awake := s.firstMaterial().CustomColor, b.setIndex == awakeSet
	switch {
	case custom != 0:
		return custom
	case b.bodyType == DynamicBody && b.mass == 0:
		return ColorRed
	case b.setIndex == disabledSet:
		return ColorSlateGray
	case s.sensorIndex != nullIndex:
		return ColorWheat
	case sim.flags&hadTimeOfImpact != 0:
		return ColorLime
	case sim.flags&isBullet != 0 && awake:
		return ColorTurquoise
	case b.flags&isSpeedCapped != 0:
		return ColorYellow
	case sim.flags&isFast != 0:
		return MakeDebugColor(ColorOrange, DebugMaterialGlossy)
	case b.bodyType == StaticBody:
		return MakeDebugColor(ColorDarkGray, DebugMaterialMatte)
	case b.bodyType == KinematicBody && awake:
		return MakeDebugColor(ColorSteelBlue, DebugMaterialMetallic)
	case b.bodyType == KinematicBody:
		return MakeDebugColor(ColorLightSteelBlue, DebugMaterialMatte)
	case awake:
		return MakeDebugColor(ColorTan, DebugMaterialSoft)
	default:
		return MakeDebugColor(ColorLightSlateGray, DebugMaterialDead)
	}
}

func (d *drawer) shape(s *shape) {
	w := d.w
	w.drawnBodies.set(s.bodyId)
	if d.DrawShapes {
		b := &w.bodies[s.bodyId]
		sim := w.bodySim(b)
		shapeId := w.makeShapeId(s)
		if s.userShape == nil && w.createDebugShape != nil {
			s.userShape = w.createDebugShape(shapeId)
		}
		d.DrawShape(shapeId, s.userShape, sim.transform, w.shapeColor(s, b, sim))
	}
	if d.DrawBounds {
		d.DrawAABB(w.fatAABBs[s.id], ColorGold)
	}
}

// body draws what belongs to a body, but not its shapes.
func (d *drawer) body(b *body) {
	w := d.w
	sim := w.bodySim(b)
	frame := WorldTransform{P: sim.center, Q: sim.transform.Q}
	label := TransformPoint(frame, Vec3{X: 0.05, Y: 0.05, Z: 0.05})

	if d.DrawBodyNames && b.name != "" {
		d.DrawString(label, b.name, ColorWhite)
	}
	if d.DrawMass {
		d.DrawTransform(frame)
		if b.bodyType == DynamicBody {
			d.DrawString(label, fmt.Sprintf("%.2f", b.mass), ColorWhite)
		}
	}
	if d.DrawSleep && b.setIndex == awakeSet {
		color := ColorBlack
		if b.sleepThreshold > 0 {
			ratio := ClampFloat(b.sleepVelocity/b.sleepThreshold, 0, 3)
			color = [...]HexColor{ColorBlue, ColorSkyBlue, ColorOrange, ColorRed}[int(ratio)]
		}
		d.DrawPoint(sim.center, 10, color)
		d.DrawString(sim.center.Add(Vec3{X: 0.1, Y: 0.1, Z: 0.1}), fmt.Sprintf("  %.3f", b.sleepVelocity), color)
	}
	if d.DrawJoints {
		for key := b.headJointKey; key != nullIndex; {
			j := &w.joints[key>>1]
			key = j.edges[key&1].nextKey
			// The joint is also in the list of the other body.
			if !w.drawnJoints.get(j.jointId) {
				w.drawnJoints.set(j.jointId)
				d.joint(j)
			}
		}
	}
	if d.DrawContacts && b.bodyType == DynamicBody && b.setIndex == awakeSet {
		for key := b.headContactKey; key != nullIndex; {
			c := &w.contacts[key>>1]
			key = c.edges[key&1].nextKey
			if c.setIndex == awakeSet && c.colorIndex != nullIndex && !w.drawnContacts.get(c.contactId) {
				w.drawnContacts.set(c.contactId)
				for i := range c.manifolds {
					d.manifold(c, &c.manifolds[i])
				}
			}
		}
	}
	if d.DrawIslands && b.islandId != nullIndex && !w.drawnIslands.get(b.islandId) {
		w.drawnIslands.set(b.islandId)
		d.island(&w.islands[b.islandId])
	}
}

func (d *drawer) manifold(c *contact, m *Manifold) {
	w := d.w
	// A step without time has no rate.
	rate := w.invDt
	if rate <= 0 {
		rate = 60
	}
	center := w.bodySim(&w.bodies[c.edges[1].bodyId]).center
	if d.DrawAnchorA {
		center = w.bodySim(&w.bodies[c.edges[0].bodyId]).center
	}

	var frictionAnchor Vec3
	totalWeight := float32(0)
	for i := range m.PointCount {
		mp := &m.Points[i]
		anchor := mp.AnchorB
		if d.DrawAnchorA {
			anchor = mp.AnchorA
		}
		p := center.Add(anchor)
		// The solver weighs the points in the same way to place the friction.
		weight := ClampFloat(2-float32(mp.Separation*(1/SpeculativeDistance)), minFrictionWeight, 1)
		frictionAnchor = MulAdd(frictionAnchor, weight, anchor)
		totalWeight += weight

		switch {
		case d.DrawContactNormals:
			d.ray(p, m.Normal.Mul(0.3), ColorLightGray)
			d.DrawString(p, fmt.Sprintf("   %.2f", float32(100*mp.Separation)), ColorWhite)
		case d.DrawContactForces:
			force := float32(mp.TotalNormalImpulse * rate)
			d.ray(p, m.Normal.Mul(float32(d.ForceScale*force)), ColorMagenta)
			d.DrawString(p, fmt.Sprintf("  %.1f", force), ColorWhite)
		case d.DrawContactFeatures:
			d.DrawString(p, fmt.Sprintf("   %#X", mp.FeatureId), ColorWhite)
		}

		switch {
		case d.DrawGraphColors && c.colorIndex == overflowIndex:
			d.DrawPoint(p, 15, graphColors[c.colorIndex])
		case d.DrawGraphColors:
			d.DrawPoint(p, 10, graphColors[c.colorIndex])
		case !mp.Persisted:
			d.DrawPoint(p, 20, ColorLimeGreen)
		case mp.Separation > SpeculativeDistance:
			d.DrawPoint(p, 10, ColorDarkBlue)
		case mp.Separation > 0:
			d.DrawPoint(p, 10, ColorBlue)
		default:
			d.DrawPoint(p, 10, ColorLightBlue)
		}
	}

	if d.DrawContactForces {
		p := center.Add(frictionAnchor.Mul(1 / totalWeight))
		force := m.FrictionImpulse.Mul(float32(0.5 * rate))
		d.ray(p, force.Mul(d.ForceScale), ColorYellow)
		d.DrawPoint(p, 5, ColorYellow)
		d.DrawString(p.Add(m.Normal.Mul(0.05)), fmt.Sprintf("%.2f", force.Len()), ColorWhite)
	}
}

// island draws one box around the shapes of an island.
func (d *drawer) island(island *island) {
	w := d.w
	const far = math.MaxFloat32
	box := AABB{LowerBound: Vec3{X: far, Y: far, Z: far}, UpperBound: Vec3{X: -far, Y: -far, Z: -far}}
	shapeCount := 0
	for _, bodyId := range island.bodies {
		for shapeId := w.bodies[bodyId].headShapeId; shapeId != nullIndex; shapeId = w.shapes[shapeId].nextShapeId {
			box = AABBUnion(box, w.fatAABBs[shapeId])
			shapeCount++
		}
	}
	if shapeCount > 0 {
		d.DrawAABB(box, ColorOrangeRed)
	}
}
