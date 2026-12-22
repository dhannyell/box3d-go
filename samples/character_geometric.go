package samples

import (
	"fmt"
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

func init() { register("Character", "Geometric Mover", newGeometricMover) }

const (
	courseHalfWidth = 20
	courseFloor     = -20 // a mover below it starts again

	fallingBoxHalfWidth, fallingBoxHalfHeight = 1, 0.1

	// A body that sleeps this long falls again.
	secondsToFallAgain = 1
)

var (
	courseStart     = b3.Vec3{X: 7.5, Y: 1.5, Z: 9}
	fallingBoxStart = b3.Vec3{X: 10.5, Y: 30}
	treeStart       = b3.Vec3{X: 22, Y: 1.5, Z: 2}
	treeSpin        = b3.Vec3{X: 1, Z: -1}.Normalize().Mul(0.5)
)

// moverImpact is the place where a body hit the mover.
type moverImpact struct {
	point   b3.Pos
	normal  b3.Vec3
	speed   float32
	isValid bool
}

// fallingBody hits the mover from above and falls again after it sleeps.
type fallingBody struct {
	body          b3.BodyId
	secondsAsleep float32
	impact        moverImpact
}

type geometricMover struct {
	Base
	mover  mover
	follow bool

	box, tree fallingBody

	// boxAtImpact is the pose of the box when it hit the mover.
	boxAtImpact b3.WorldTransform
}

// newGeometricMover is a course for a character without a body: stairs, hills,
// a door, soft characters, and bodies that fall on it.
func newGeometricMover(ctx *Context) Sample {
	s := &geometricMover{
		Base:   NewBase(ctx, View{Yaw: 120, Pitch: 30, Radius: 8, Pivot: courseStart}),
		follow: true,
	}
	s.mover = mover{
		world: s.World, position: courseStart,
		surfaces: map[b3.ShapeId]moverSurface{}, ignored: map[b3.ShapeId]bool{},
	}
	s.AddGround(courseHalfWidth)
	s.addCourse()
	s.addSoftCharacters()
	s.addSpringDoor(b3.Vec3{X: -2, Y: 1.6})

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position = b3.DynamicBody, b3.Vec3{X: 7, Y: 5}
	b3.CreateSphereShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, &b3.Sphere{Radius: 0.5})

	bodyDef.Position = fallingBoxStart
	s.box.body = b3.CreateBody(s.World, &bodyDef)
	shapeDef.BaseMaterial.CustomColor = b3.ColorGold
	b3.CreateHullShape(s.box.body, &shapeDef, b3.MakeBoxHull(fallingBoxHalfWidth, fallingBoxHalfHeight, fallingBoxHalfWidth))
	s.plantTree()
	return s
}

func (s *geometricMover) addCourse() {
	const stepCount, stepHeight, stepDepth = 10, 0.25, 0.4
	for i := range stepCount {
		height := stepHeight * float32(i+1)
		position := b3.Vec3{X: 7.5, Y: 0.5 * height, Z: 4 - stepDepth*float32(i)}
		s.addStaticHull(b3.Transform{P: position, Q: b3.QuatIdentity()}, b3.MakeBoxHull(1.5, 0.5*height, 0.5*stepDepth))
	}
	for i := range 3 {
		position := b3.Vec3{X: 1 + 1.2*float32(i), Y: 0.5, Z: 13.5}
		s.addStaticHull(b3.Transform{P: position, Q: b3.QuatIdentity()}, b3.MakeCubeHull(0.4+0.05*float32(i)))
	}

	torus, err := b3.CreateTorusMesh(10, 12, 2, 1)
	if err != nil {
		panic(err)
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position = b3.Vec3{X: -10, Y: 1, Z: -8}
	bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisY(), 0.5*math.Pi)
	b3.CreateMeshShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, torus, b3.Vec3{X: -0.75, Y: 1.5, Z: 0.5})

	const pointCount = 50
	hills, err := b3.CreateWaveHeightField(pointCount, pointCount, b3.Vec3{X: 1, Y: 1, Z: 1}, 0.02, 0.04, true)
	if err != nil {
		panic(err)
	}
	bodyDef = b3.DefaultBodyDef()
	bodyDef.Position.X = courseHalfWidth
	b3.CreateHeightFieldShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, hills)

	bodyDef.Position = b3.Vec3{X: 7, Y: 0.25, Z: 7}
	shapeDef.BaseMaterial.CustomColor = b3.ColorFloralWhite
	ghost := b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, b3.MakeBoxHull(0.5, 0.25, 0.5))
	s.mover.ignored[ghost] = true
}

// addSoftCharacters adds an enemy that stops the mover slowly, and a friend that
// the mover can walk through.
func (s *geometricMover) addSoftCharacters() {
	add := func(z float32, color b3.HexColor, surface moverSurface) {
		bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
		bodyDef.Position = b3.Vec3{Y: 1.4, Z: z}
		shapeDef.BaseMaterial.CustomColor = color
		shape := b3.CreateCapsuleShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, &moverCapsule)
		s.mover.surfaces[shape] = surface
	}
	add(6, b3.ColorMediumVioletRed, moverSurface{pushLimit: 1, clipVelocity: true})
	add(5, b3.ColorLimeGreen, moverSurface{pushLimit: 0.01})
}

// addSpringDoor adds a heavy door that a spring closes.
func (s *geometricMover) addSpringDoor(position b3.Pos) {
	const halfWidth, halfHeight, halfDepth = 0.75, 1.5, 0.1
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	wall := b3.CreateBody(s.World, &bodyDef)
	bodyDef.Type, bodyDef.Position, bodyDef.GravityScale = b3.DynamicBody, position, 2
	door := b3.CreateBody(s.World, &bodyDef)
	shapeDef.Density = 1000
	b3.CreateHullShape(door, &shapeDef, b3.MakeBoxHull(halfWidth, halfHeight, halfDepth))

	def := b3.DefaultRevoluteJointDef()
	hinge := b3.Vec3{X: -halfWidth}
	def.BodyIdA, def.BodyIdB = wall, door
	def.LocalFrameA = b3.Transform{P: position.Add(hinge), Q: zToY()}
	def.LocalFrameB = b3.Transform{P: hinge, Q: zToY()}
	def.EnableLimit, def.LowerAngle, def.UpperAngle = true, -90*degToRad, 90*degToRad
	def.EnableSpring, def.Hertz, def.DampingRatio = true, 1, 0.5
	b3.CreateRevoluteJoint(s.World, &def)
}

// plantTree makes a tall trunk that turns around its base and falls.
func (s *geometricMover) plantTree() {
	const (
		partCount, sides = 22, 6
		partLength       = 1.5
		firstRadius      = 0.75
		taper            = 0.95
	)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position, bodyDef.SleepThreshold = b3.DynamicBody, treeStart, 0.2
	s.tree.body = b3.CreateBody(s.World, &bodyDef)
	shapeDef.BaseMaterial.Friction, shapeDef.BaseMaterial.RollingResistance = 0.9, 0.05
	shapeDef.UpdateBodyMass = false // once at the end is enough

	y, radius := float32(1), float32(firstRadius)
	for range partCount {
		height := partLength + 2*radius
		shape := b3.CreateHullShape(s.tree.body, &shapeDef, mustCylinder(height, radius, y-radius, sides))
		s.mover.surfaces[shape] = moverSurface{pushLimit: 10, clipVelocity: true, stops: true}
		y += height
		radius *= taper
	}
	s.tree.body.ApplyMassFromShapes()
	lever := s.tree.body.GetWorldCenter().Sub(treeStart)
	s.tree.body.SetAngularVelocity(treeSpin)
	s.tree.body.SetLinearVelocity(b3.Cross(treeSpin, lever))
}

func (s *geometricMover) replantTree() {
	for _, shape := range s.tree.body.GetShapes() {
		delete(s.mover.surfaces, shape)
	}
	b3.DestroyBody(s.tree.body)
	s.plantTree()
}

func (s *geometricMover) dropBox() {
	s.box.body.SetTransform(fallingBoxStart, b3.QuatIdentity())
	s.box.body.SetLinearVelocity(b3.Vec3{})
	s.box.body.SetAngularVelocity(b3.Vec3{})
	s.box.body.SetAwake(true)
}

func (s *geometricMover) Step() {
	if s.Context.IsKeyPressed(KeyT) {
		s.follow = !s.follow
	}
	moverStart := s.mover.position
	boxFrom, treeFrom := s.box.body.GetTransform(), s.tree.body.GetTransform()
	s.mover.updateFromKeys(s.Context)
	s.Base.Step()

	// The mover and the bodies went at the same time, so both paths count.
	path := s.mover.position.Sub(moverStart)
	if fraction := s.findImpact(&s.box, moverStart, path, boxFrom); fraction < 1 {
		boxEnd := s.box.body.GetTransform()
		s.boxAtImpact = b3.WorldTransform{
			P: boxFrom.P.Add(boxEnd.P.Sub(boxFrom.P).Mul(fraction)),
			Q: b3.NLerp(boxFrom.Q, boxEnd.Q, fraction),
		}
	}
	s.findImpact(&s.tree, moverStart, path, treeFrom)
	if s.isSettled(&s.box) {
		s.dropBox()
	}
	if s.isSettled(&s.tree) {
		s.replantTree()
	}
	if s.mover.position.Y < courseFloor {
		s.mover.position, s.mover.velocity = courseStart, b3.Vec3{}
	}
	if s.follow {
		s.Context.Camera.Pivot = s.mover.position
	}
}

// findImpact looks for the first touch of the falling body and the mover in
// this step. It returns the time of the touch, or one.
func (s *geometricMover) findImpact(falling *fallingBody, start b3.Pos, path b3.Vec3, bodyStart b3.WorldTransform) float32 {
	hit := falling.body.TimeOfImpactMover(start, &moverCapsule, path, b3.DefaultQueryFilter(), bodyStart, falling.body.GetTransform())
	if hit.Fraction < 1 {
		// The normal points to the mover, so a body that comes closer is fast.
		closing := falling.body.GetWorldPointVelocity(hit.Point).Sub(s.mover.velocity)
		falling.impact = moverImpact{hit.Point, hit.Normal, closing.Dot(hit.Normal), true}
	}
	return hit.Fraction
}

func (s *geometricMover) isSettled(falling *fallingBody) bool {
	if falling.body.IsAwake() && falling.body.GetPosition().Y > courseFloor {
		falling.secondsAsleep = 0
		return false
	}
	falling.secondsAsleep += 1 / s.Context.Settings.Hertz
	if falling.secondsAsleep < secondsToFallAgain {
		return false
	}
	falling.secondsAsleep = 0
	return true
}

func (s *geometricMover) Panel(c Controls) {
	c.Checkbox("Measure velocity", &s.mover.measureVelocity)
	if c.Button("Drop the box") {
		s.dropBox()
	}
	if c.Button("Drop the tree") {
		s.replantTree()
	}
}

func (s *geometricMover) Render() {
	s.Base.Render()
	s.mover.draw(&s.Base)
	s.Print("W, A, S, D: walk, Space: jump, Shift: run, Q: walk slowly, T: follow (%t)", s.follow)
	s.Print("green: walk through it, red: it pushes softly, white box: ignored")
	s.drawImpact(s.box.impact, b3.ColorYellow)
	s.drawImpact(s.tree.impact, b3.ColorCyan)
	if draw := s.Context.Draw.DrawBox; draw != nil && s.box.impact.isValid {
		extents := b3.Vec3{X: fallingBoxHalfWidth, Y: fallingBoxHalfHeight, Z: fallingBoxHalfWidth}
		draw(extents, s.boxAtImpact, b3.ColorYellow)
	}
}

func (s *geometricMover) drawImpact(impact moverImpact, color b3.HexColor) {
	if !impact.isValid {
		return
	}
	const arrowLength = 0.5
	arrow := impact.normal.Mul(arrowLength)
	s.DrawPoint(impact.point, color)
	s.DrawArrow(impact.point, arrow, color)
	s.DrawText(impact.point.Add(arrow), fmt.Sprintf(" %.1f m/s", impact.speed), color)
}
