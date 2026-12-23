package samples

import (
	"fmt"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Restitution", "Varying", newVaryingRestitution)
	register("Restitution", "Single Box", newSingleBoxBounce)
	register("Restitution", "Single Sphere", newSingleSphereBounce)
	register("Restitution", "Sphere Stack", newSphereStackBounce)
	register("Restitution", "Propagation", newBouncePropagation)
	register("Restitution", "Flat Box", newFlatBoxBounce)
	register("Restitution", "Rotated Box", newRotatedBoxBounce)
	register("Restitution", "Two Boxes", newTwoBoxBounce)
	register("Restitution", "Two Spheres", newTwoSphereBounce)
	register("Restitution", "Bounce Impulse", newBounceImpulse)
}

// energyMeter compares the energy of some bodies with their energy at the
// start. A bounce can lose energy, but it must not add much.
type energyMeter struct {
	bodies                     []b3.BodyId
	linear, angular, potential float32
	start, peak                float32
}

func newEnergyMeter(bodies ...b3.BodyId) energyMeter {
	e := energyMeter{bodies: bodies}
	e.measure()
	e.start, e.peak = e.total(), e.total()
	return e
}

func (e *energyMeter) total() float32 { return e.linear + e.angular + e.potential }

func (e *energyMeter) percent(energy float32) float32 {
	if e.start == 0 {
		return 0
	}
	return 100 * energy / e.start
}

func (e *energyMeter) measure() {
	e.linear, e.angular, e.potential = 0, 0, 0
	for _, body := range e.bodies {
		mass := body.GetMassData()
		v := body.GetLinearVelocity()
		// The inertia is in the frame of the body, so the spin must be too.
		w := b3.InvRotateVector(body.GetRotation(), body.GetAngularVelocity())
		e.linear += 0.5 * mass.Mass * v.Dot(v)
		e.angular += 0.5 * w.Dot(b3.MulMV(mass.Inertia, w))
		e.potential -= mass.Mass * body.GetWorld().GetGravity().Dot(body.GetWorldCenter())
	}
	e.peak = max(e.peak, e.total())
}

func (b *Base) printEnergy(e *energyMeter) {
	b.Print("kinetic: %.3f J linear, %.3f J angular", e.linear, e.angular)
	b.Print("potential: %.3f J", e.potential)
	b.Print("total: %.3f J, %.2f%% of the start, at most %.2f%%", e.total(), e.percent(e.total()), e.percent(e.peak))
}

// drawLevel draws a line at a height, to compare a bounce with it.
func (b *Base) drawLevel(centerX, y, halfWidth float32, color b3.HexColor) {
	b.DrawLine(b3.Vec3{X: centerX - halfWidth, Y: y}, b3.Vec3{X: centerX + halfWidth, Y: y}, color)
}

// ballRadius is the radius of a ball and half the width of a cube.
const ballRadius = 0.5

func addBall(body b3.BodyId, def *b3.ShapeDef) {
	b3.CreateSphereShape(body, def, &b3.Sphere{Radius: ballRadius})
}

func addCube(body b3.BodyId, def *b3.ShapeDef) {
	b3.CreateHullShape(body, def, b3.MakeCubeHull(ballRadius))
}

const varyingCount = 40

type varyingRestitution struct {
	Base
	bodies   []b3.BodyId
	useBoxes bool
}

// newVaryingRestitution drops a row of shapes. The restitution goes from 0 on
// the left to 1 on the right.
func newVaryingRestitution(ctx *Context) Sample {
	s := &varyingRestitution{Base: NewBase(ctx, View{Pitch: 25, Radius: 85, Pivot: b3.Vec3{Y: 20}})}
	s.AddGround(50)
	s.drop()
	return s
}

const varyingDropHeight = 40

func (s *varyingRestitution) drop() {
	s.bodies = destroyBodies(s.bodies)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	shapeDef.BaseMaterial.Friction = 0
	for i := range varyingCount {
		shapeDef.BaseMaterial.Restitution = float32(i) / (varyingCount - 1)
		bodyDef.Position = b3.Vec3{X: float32(2*i - (varyingCount - 1)), Y: varyingDropHeight}
		body := b3.CreateBody(s.World, &bodyDef)
		if s.useBoxes {
			addCube(body, &shapeDef)
		} else {
			addBall(body, &shapeDef)
		}
		s.bodies = append(s.bodies, body)
	}
}

// destroyBodies returns the empty slice, to fill it again.
func destroyBodies(bodies []b3.BodyId) []b3.BodyId {
	for _, body := range bodies {
		b3.DestroyBody(body)
	}
	return bodies[:0]
}

func (s *varyingRestitution) Panel(c Controls) {
	changed := c.Checkbox("Boxes", &s.useBoxes)
	if c.Button("Reset") || changed {
		s.drop()
	}
}

func (s *varyingRestitution) Render() {
	s.Base.Render()
	s.drawLevel(0, varyingDropHeight+ballRadius, varyingCount, b3.ColorRed)
	s.Print("Restitution is 0 on the left and 1 on the right.")
}

// singleBounce drops one shape that must come back to the red line.
type singleBounce struct {
	Base
	energy      energyMeter
	startHeight float32
	highest     float32
}

func newSingleBoxBounce(ctx *Context) Sample {
	view := View{Yaw: 20, Pitch: 10, Radius: 16, Pivot: b3.Vec3{Y: 3}}
	return newSingleBounce(ctx, view, 5, addCube)
}

func newSingleSphereBounce(ctx *Context) Sample {
	view := View{Yaw: 20, Pitch: 10, Radius: 24, Pivot: b3.Vec3{Y: 5}}
	return newSingleBounce(ctx, view, 10, addBall)
}

func newSingleBounce(ctx *Context, view View, height float32, addShape func(b3.BodyId, *b3.ShapeDef)) *singleBounce {
	s := &singleBounce{Base: NewBase(ctx, view), startHeight: height, highest: height}
	s.AddGround(4)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.Position.Y = height
	// A small factor makes the engine find the exact time of the hit.
	bodyDef.SafetyFactor = 0.01
	shapeDef.BaseMaterial.Friction, shapeDef.BaseMaterial.Restitution = 0, 1
	shapeDef.EnableHitEvents = true
	body := b3.CreateBody(s.World, &bodyDef)
	addShape(body, &shapeDef)
	s.energy = newEnergyMeter(body)
	return s
}

func (s *singleBounce) Step() {
	s.Base.Step()
	s.energy.measure()
	y := s.energy.bodies[0].GetPosition().Y
	if len(s.World.GetContactEvents().HitEvents) > 0 {
		s.highest = y // start again for the next bounce
	}
	s.highest = max(s.highest, y)
}

func (s *singleBounce) Render() {
	s.Base.Render()
	s.drawLevel(0, s.startHeight+ballRadius, 4, b3.ColorRed)
	s.Print("highest point of this bounce: %.3f m, start: %.0f m", s.highest, s.startHeight)
	s.printEnergy(&s.energy)
}

// bounceSpeed is the speed of a body when it hits the ground or a stack.
const bounceSpeed = 5

// halfStepTravel puts a body above the contact, so that the hit comes in the
// middle of a step.
const halfStepTravel = 0.5 * bounceSpeed / 60.0

// reboundMeter compares the speed after a hit with the speed before it.
type reboundMeter struct {
	body              b3.BodyId
	isHit, isMeasured bool
	coefficient       float32
}

func (r *reboundMeter) step(world b3.WorldId) {
	if len(world.GetContactEvents().HitEvents) > 0 {
		r.isHit = true
	}
	if speed := r.body.GetLinearVelocity().Y; !r.isMeasured && r.isHit && speed > 0 {
		r.isMeasured, r.coefficient = true, speed/bounceSpeed
	}
}

func (b *Base) printRebound(r *reboundMeter, target float32) {
	speed := r.body.GetLinearVelocity().Y
	b.Print("vertical speed: %.3f m/s", speed)
	b.Print("restitution now: %.4f, set to %.2f", speed/bounceSpeed, target)
	if r.isMeasured {
		b.Print("restitution at the first rebound: %.4f", r.coefficient)
	}
}

type sphereStackBounce struct {
	Base
	energy      energyMeter
	rebound     reboundMeter
	support     []b3.BodyId
	startHeight float32
	stack       int
	restitution float32
	hasGravity  bool
}

// newSphereStackBounce shoots a ball at a stack of balls. The balls below take
// a part of the hit, so the ball comes back slower than with only the ground.
func newSphereStackBounce(ctx *Context) Sample {
	s := &sphereStackBounce{
		Base:  NewBase(ctx, View{Yaw: 20, Pitch: 10, Radius: 12, Pivot: b3.Vec3{Y: 2.5}}),
		stack: 2, restitution: 1,
	}
	s.AddGround(40)
	s.shoot()
	return s
}

func (s *sphereStackBounce) shoot() {
	destroyBodies(s.energy.bodies)
	var gravity b3.Vec3
	if s.hasGravity {
		gravity.Y = -10
	}
	s.World.SetGravity(gravity)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.EnableSleep = false
	shapeDef.BaseMaterial.Friction = 0
	var bodies []b3.BodyId
	for i := range s.stack {
		bodyDef.Position.Y = ballRadius + float32(i)
		body := b3.CreateBody(s.World, &bodyDef)
		addBall(body, &shapeDef)
		bodies = append(bodies, body)
	}
	s.support = bodies

	s.startHeight = ballRadius + float32(s.stack) + halfStepTravel
	bodyDef.Position.Y, bodyDef.LinearVelocity.Y = s.startHeight, -bounceSpeed
	shapeDef.BaseMaterial.Restitution, shapeDef.EnableHitEvents = s.restitution, true
	ball := b3.CreateBody(s.World, &bodyDef)
	addBall(ball, &shapeDef)
	s.rebound = reboundMeter{body: ball}
	s.energy = newEnergyMeter(append(bodies, ball)...)
}

func (s *sphereStackBounce) Panel(c Controls) {
	const maxStack = 3
	changed := c.Slider("Restitution", &s.restitution, 0, 1)
	changed = c.IntSlider("Stack", &s.stack, 0, maxStack) || changed
	changed = c.Checkbox("Gravity", &s.hasGravity) || changed
	if c.Button("Reset") || changed {
		s.shoot()
	}
}

func (s *sphereStackBounce) Step() {
	s.Base.Step()
	s.energy.measure()
	s.rebound.step(s.World)
}

func (s *sphereStackBounce) Render() {
	s.Base.Render()
	s.drawLevel(0, s.startHeight, 2, b3.ColorRed)
	s.printRebound(&s.rebound, s.restitution)
	var speed float32
	for _, body := range s.support {
		speed = max(speed, body.GetLinearVelocity().Len())
	}
	s.Print("fastest ball of the stack: %.4f m/s", speed)
	s.printEnergy(&s.energy)
}

const (
	bounceColumns    = 3
	columnSpacing    = 4
	columnDropHeight = 5
)

// bounceColumn is a ball over a stack of crates.
type bounceColumn struct {
	name             string
	ball             b3.BodyId
	x                float32
	restHeight       float32
	apex             float32
	isRising, isDone bool
}

type bouncePropagation struct {
	Base
	columns       [bounceColumns]bounceColumn
	bodies        []b3.BodyId
	crates        []b3.BodyId
	restitution   float32
	fastestCrates float32
}

// newBouncePropagation drops balls on the ground, on one crate and on two
// crates. The green line shows the height of the first bounce.
func newBouncePropagation(ctx *Context) Sample {
	s := &bouncePropagation{
		Base:        NewBase(ctx, View{Pitch: 10, Radius: 24, Pivot: b3.Vec3{Y: 4}}),
		restitution: 0.9,
	}
	s.AddGround(40)
	s.drop()
	return s
}

func (s *bouncePropagation) drop() {
	s.bodies = destroyBodies(s.bodies)
	s.crates, s.fastestCrates = nil, 0
	names := [bounceColumns]string{"ground", "one crate", "two crates"}
	bodyDef, crateDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.EnableSleep = false
	ballDef := crateDef
	ballDef.BaseMaterial.Restitution = s.restitution
	for i := range s.columns {
		x := float32(columnSpacing * (i - bounceColumns/2))
		for crate := range i {
			bodyDef.Position = b3.Vec3{X: x, Y: ballRadius + float32(crate)}
			body := b3.CreateBody(s.World, &bodyDef)
			addCube(body, &crateDef)
			s.crates = append(s.crates, body)
		}
		restHeight := ballRadius + float32(i)
		bodyDef.Position = b3.Vec3{X: x, Y: restHeight + columnDropHeight}
		ball := b3.CreateBody(s.World, &bodyDef)
		addBall(ball, &ballDef)
		s.bodies = append(s.bodies, ball)
		s.columns[i] = bounceColumn{name: names[i], ball: ball, x: x, restHeight: restHeight}
	}
	s.bodies = append(s.bodies, s.crates...)
}

func (s *bouncePropagation) Panel(c Controls) {
	changed := c.Slider("Restitution", &s.restitution, 0, 1)
	if c.Button("Reset") || changed {
		s.drop()
	}
}

func (s *bouncePropagation) Step() {
	s.Base.Step()
	for i := range s.columns {
		column := &s.columns[i]
		speed := column.ball.GetLinearVelocity().Y
		switch {
		case column.isDone:
		case speed > 0: // the ball started downward, so it bounced
			column.isRising = true
			column.apex = max(column.apex, column.ball.GetPosition().Y-column.restHeight)
		case column.isRising:
			column.isDone = true
		}
	}
	for _, crate := range s.crates {
		s.fastestCrates = max(s.fastestCrates, crate.GetLinearVelocity().Len())
	}
}

func (s *bouncePropagation) Render() {
	s.Base.Render()
	for i := range s.columns {
		column := &s.columns[i]
		s.drawLevel(column.x, column.restHeight+columnDropHeight, 1, b3.ColorRed)
		if column.apex > 0 {
			s.drawLevel(column.x, column.restHeight+column.apex, 1, b3.ColorGreen)
		}
		s.Print("%s: bounce %.2f m, %.0f%% of the drop", column.name, column.apex, 100*column.apex/columnDropHeight)
	}
	s.Print("fastest crate: %.2f m/s", s.fastestCrates)
}

// flatBoxHalf is the half size of the box in the Flat Box sample.
var flatBoxHalf = b3.Vec3{X: 1, Y: 0.25, Z: 1}

type flatBoxBounce struct {
	Base
	energy            energyMeter
	rebound           reboundMeter
	restitution, spin float32
}

// newFlatBoxBounce shoots a box at the ground, so that its four corners hit at
// the same time. There is no gravity, because it would change the result.
func newFlatBoxBounce(ctx *Context) Sample {
	s := &flatBoxBounce{
		Base:        NewBase(ctx, View{Yaw: 20, Pitch: 10, Radius: 14, Pivot: b3.Vec3{Y: 3}}),
		restitution: 0.9,
	}
	s.World.SetGravity(b3.Vec3{})
	s.AddGround(40)
	s.shoot()
	return s
}

func (s *flatBoxBounce) shoot() {
	destroyBodies(s.energy.bodies)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.EnableSleep = false
	bodyDef.Position.Y = flatBoxHalf.Y + halfStepTravel
	bodyDef.LinearVelocity.Y, bodyDef.AngularVelocity.Z = -bounceSpeed, s.spin
	shapeDef.BaseMaterial.Friction, shapeDef.BaseMaterial.Restitution = 0, s.restitution
	shapeDef.EnableHitEvents = true
	box := b3.CreateBody(s.World, &bodyDef)
	b3.CreateHullShape(box, &shapeDef, b3.MakeBoxHull(flatBoxHalf.X, flatBoxHalf.Y, flatBoxHalf.Z))
	s.rebound = reboundMeter{body: box}
	s.energy = newEnergyMeter(box)
}

func (s *flatBoxBounce) Panel(c Controls) {
	changed := c.Slider("Restitution", &s.restitution, 0, 1)
	changed = c.Slider("Spin", &s.spin, 0, 2) || changed
	if c.Button("Reset") || changed {
		s.shoot()
	}
}

func (s *flatBoxBounce) Step() {
	s.Base.Step()
	s.energy.measure()
	s.rebound.step(s.World)
}

func (s *flatBoxBounce) Render() {
	s.Base.Render()
	box := s.rebound.body
	for _, x := range []float32{-flatBoxHalf.X, flatBoxHalf.X} {
		for _, z := range []float32{-flatBoxHalf.Z, flatBoxHalf.Z} {
			s.DrawPoint(box.GetWorldPoint(b3.Vec3{X: x, Y: -flatBoxHalf.Y, Z: z}), b3.ColorYellow)
		}
	}
	s.printRebound(&s.rebound, s.restitution)
	// The spin is around Z, so a spin around another axis is an error.
	w := box.GetAngularVelocity()
	s.Print("spin before: %.2f, now: %.4f, on other axes: %.4f", s.spin, w.Z, b3.Vec3{X: w.X, Y: w.Y}.Len())
	s.printEnergy(&s.energy)
}

const (
	rotatedCount      = 12
	rotatedDropHeight = 10
)

type rotatedBoxBounce struct {
	Base
	boxes                               [rotatedCount]energyMeter
	restitution, friction, safetyFactor float32
}

// newRotatedBoxBounce drops cubes at different angles. The number over each
// cube is its energy, in percent of the start.
func newRotatedBoxBounce(ctx *Context) Sample {
	s := &rotatedBoxBounce{
		Base:        NewBase(ctx, View{Pitch: 15, Radius: 36, Pivot: b3.Vec3{Y: 5}}),
		restitution: 0.9, safetyFactor: 0.5,
	}
	s.AddGround(2*rotatedCount + 1)
	s.drop()
	return s
}

func (s *rotatedBoxBounce) drop() {
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.SafetyFactor = s.safetyFactor
	shapeDef.BaseMaterial.Friction, shapeDef.BaseMaterial.Restitution = s.friction, s.restitution
	shapeDef.Filter.GroupIndex = -1 // the cubes do not touch each other
	for i := range s.boxes {
		destroyBodies(s.boxes[i].bodies)
		// A cube looks the same after a quarter turn.
		angle := 0.5 * b3.Pi * float32(i) / rotatedCount
		bodyDef.Position = b3.Vec3{X: rotatedX(i), Y: rotatedDropHeight}
		bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3{Z: 1}, angle)
		body := b3.CreateBody(s.World, &bodyDef)
		addCube(body, &shapeDef)
		s.boxes[i] = newEnergyMeter(body)
	}
}

func rotatedX(i int) float32 { return float32(2*i - (rotatedCount - 1)) }

func (s *rotatedBoxBounce) Panel(c Controls) {
	changed := c.Slider("Restitution", &s.restitution, 0, 1)
	changed = c.Slider("Friction", &s.friction, 0, 1) || changed
	changed = c.Slider("Safety factor", &s.safetyFactor, 0.01, 0.5) || changed
	if c.Button("Reset") || changed {
		s.drop()
	}
}

func (s *rotatedBoxBounce) Step() {
	s.Base.Step()
	for i := range s.boxes {
		s.boxes[i].measure()
	}
}

func (s *rotatedBoxBounce) Render() {
	s.Base.Render()
	s.drawLevel(0, rotatedDropHeight+ballRadius, rotatedCount, b3.ColorRed)
	var low, high float32
	for i := range s.boxes {
		box := &s.boxes[i]
		percent := box.percent(box.total())
		if i == 0 {
			low, high = percent, percent
		}
		low, high = min(low, percent), max(high, percent)
		label := b3.Vec3{X: rotatedX(i) - 0.5, Y: rotatedDropHeight + 1.5}
		s.DrawText(label, fmt.Sprintf("%.0f%%", percent), b3.ColorWhite)
	}
	s.Print("energy: %.2f%% to %.2f%% of the start", low, high)
}

type twoBoxBounce struct {
	Base
	energy energyMeter
}

// newTwoBoxBounce drops a box a little off the center of another box.
func newTwoBoxBounce(ctx *Context) Sample {
	s := &twoBoxBounce{Base: NewBase(ctx, View{Yaw: 20, Pitch: 10, Radius: 14, Pivot: b3.Vec3{Y: 3}})}
	s.AddGround(10)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	shapeDef.BaseMaterial.Restitution = 0.9
	var bodies []b3.BodyId
	for _, position := range []b3.Pos{{Y: ballRadius}, {X: 0.1, Y: 6}} {
		bodyDef.Position = position
		body := b3.CreateBody(s.World, &bodyDef)
		addCube(body, &shapeDef)
		bodies = append(bodies, body)
	}
	s.energy = newEnergyMeter(bodies...)
	return s
}

func (s *twoBoxBounce) Step() {
	s.Base.Step()
	s.energy.measure()
}

func (s *twoBoxBounce) Render() {
	s.Base.Render()
	s.printEnergy(&s.energy)
}

type twoSphereBounce struct{ Base }

// newTwoSphereBounce drops pairs of balls. The restitution goes from 0 on the
// left to 1 on the right.
func newTwoSphereBounce(ctx *Context) Sample {
	s := &twoSphereBounce{Base: NewBase(ctx, View{Pitch: 15, Radius: 30, Pivot: b3.Vec3{Y: 3}})}
	const pairs = 10
	s.AddGround(2 * pairs)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	for i := range pairs {
		shapeDef.BaseMaterial.Restitution = float32(i) / (pairs - 1)
		for _, y := range []float32{1, 4} {
			bodyDef.Position = b3.Vec3{X: float32(2*i - (pairs - 1)), Y: y}
			addBall(b3.CreateBody(s.World, &bodyDef), &shapeDef)
		}
	}
	return s
}

func (s *twoSphereBounce) Render() {
	s.Base.Render()
	s.Print("Restitution is 0 on the left and 1 on the right.")
}

type bounceImpulse struct {
	Base
	bodies                  []b3.BodyId
	restitution, dropHeight float32
	isHit, isTouching       bool
	approachSpeed           float32
	impulse, expected       float32
	contactSteps            int
}

// newBounceImpulse adds the impulses of the first bounce. To turn the ball
// around, they must be near (1 + restitution) * mass * speed. The sum is a
// little higher, because the ground also carries the weight of the ball.
func newBounceImpulse(ctx *Context) Sample {
	s := &bounceImpulse{
		Base:        NewBase(ctx, View{Yaw: 20, Pitch: 10, Radius: 36, Pivot: b3.Vec3{Y: 8}}),
		restitution: 0.5, dropHeight: 20,
	}
	s.AddGround(40)
	s.drop()
	return s
}

func (s *bounceImpulse) drop() {
	bodies := destroyBodies(s.bodies)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.EnableSleep = false
	bodyDef.Position.Y = ballRadius + s.dropHeight
	shapeDef.BaseMaterial.Friction, shapeDef.BaseMaterial.Restitution = 0, s.restitution
	shapeDef.EnableHitEvents = true
	ball := b3.CreateBody(s.World, &bodyDef)
	addBall(ball, &shapeDef)
	s.bodies = append(bodies, ball)
	s.isHit, s.isTouching = false, false
	s.impulse, s.contactSteps = 0, 0
}

func (s *bounceImpulse) Panel(c Controls) {
	changed := c.Slider("Restitution", &s.restitution, 0, 1)
	changed = c.Slider("Height", &s.dropHeight, 0.5, 50) || changed
	if c.Button("Reset") || changed {
		s.drop()
	}
}

func (s *bounceImpulse) Step() {
	s.Base.Step()
	ball := s.bodies[0]
	if hits := s.World.GetContactEvents().HitEvents; !s.isHit && len(hits) > 0 {
		s.isHit, s.isTouching = true, true
		s.approachSpeed = hits[0].ApproachSpeed
		s.expected = (1 + s.restitution) * ball.GetMass() * s.approachSpeed
	}
	if !s.isTouching {
		return
	}
	// A slow bounce can touch the ground for some steps.
	contacts := ball.GetContactData()
	if len(contacts) == 0 {
		s.isTouching = false
		return
	}
	s.contactSteps++
	for _, contact := range contacts {
		for i := range contact.Manifolds {
			manifold := &contact.Manifolds[i]
			for _, point := range manifold.Points[:manifold.PointCount] {
				s.impulse += point.TotalNormalImpulse
			}
		}
	}
}

func (s *bounceImpulse) Render() {
	s.Base.Render()
	s.drawLevel(0, ballRadius+s.dropHeight, 2, b3.ColorRed)
	s.Print("vertical speed: %.3f m/s", s.bodies[0].GetLinearVelocity().Y)
	if !s.isHit {
		s.Print("The ball did not hit the ground yet.")
		return
	}
	s.Print("speed at the hit: %.3f m/s", s.approachSpeed)
	s.Print("impulse: %.2f N s in %d steps", s.impulse, s.contactSteps)
	s.Print("expected: %.2f N s", s.expected)
}
