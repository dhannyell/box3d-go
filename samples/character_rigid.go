package samples

import (
	"math"
	"math/rand/v2"

	b3 "github.com/dhannyell/box3d-go"
)

func init() { register("Character", "Rigid Body", newRigidCharacter) }

const (
	rigidWidth     = 0.4
	rigidHeight    = 1.8
	rigidMass      = 500
	rigidWalkSpeed = 5.8
	rigidRunSpeed  = 8.9
	rigidJumpSpeed = 7.6

	rigidGravityScale = 1.5
	rigidMaxSlope     = 45 // degrees
	rigidStepHeight   = 0.45

	// After a jump, the character does not look for the ground at once.
	rigidJumpCooldown = 0.2 // seconds

	// The feet have friction only to brake, so the character does not stick.
	rigidBrakeFriction = 13
	rigidBrakeDamping  = 2 // per second
	rigidAirDamping    = 0.1

	// How much of the wanted speed the character gets in one step.
	rigidAirControl = 0.05

	// The queries start this far from a surface, so they do not start inside it.
	rigidSkin = 0.02
)

// rigidCharacter is a dynamic body that cannot turn. The solver moves it, so
// other bodies can push it.
type rigidCharacter struct {
	world b3.WorldId
	body  b3.BodyId
	feet  b3.ShapeId

	onGround       bool
	groundNormal   b3.Vec3
	wish           b3.Vec3
	jumpWait       float32
	stepUpPosition b3.Pos
	didStepUp      bool

	// marks are the paths of the last queries.
	marks []castMark
}

type castMark struct {
	start, end b3.Pos
	color      b3.HexColor
}

func newRigidCharacterBody(world b3.WorldId, position b3.Pos) *rigidCharacter {
	c := &rigidCharacter{world: world, groundNormal: b3.Vec3AxisY()}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position = b3.DynamicBody, position
	bodyDef.FixedRotation, bodyDef.EnableSleep = true, false
	bodyDef.GravityScale = rigidGravityScale
	c.body = b3.CreateBody(world, &bodyDef)

	// The box makes the lower half, and the capsule slides along walls.
	const quarter, capsuleRadius = 0.25 * rigidHeight, 0.7 * rigidWidth
	shapeDef.BaseMaterial.Friction = 0
	shapeDef.BaseMaterial.CustomColor = b3.ColorLimeGreen
	c.feet = b3.CreateHullShape(c.body, &shapeDef, b3.MakeOffsetBoxHull(0.5*rigidWidth, quarter, 0.5*rigidWidth, b3.Vec3{Y: -quarter}))
	shapeDef.BaseMaterial.CustomColor = b3.ColorCornflowerBlue
	b3.CreateCapsuleShape(c.body, &shapeDef, &b3.Capsule{
		Center1: b3.Vec3{Y: capsuleRadius - quarter},
		Center2: b3.Vec3{Y: 0.5*rigidHeight - capsuleRadius},
		Radius:  capsuleRadius,
	})
	massData := c.body.GetMassData()
	massData.Mass = rigidMass
	c.body.SetMassData(massData)
	return c
}

// boxCast is the result of a box that moves through the world.
type boxCast struct {
	hit           bool
	startsInside  bool
	fraction      float32
	point, normal b3.Vec3
	end           b3.Pos
}

// cast moves a box along a path. The start is the middle of the bottom of the
// box. The box gets thinner while it starts inside a shape.
func (c *rigidCharacter) cast(start b3.Pos, path b3.Vec3, height float32) boxCast {
	const smallest, shrink = 0.7, 0.1
	var result boxCast
	for scale := float32(1); scale > smallest; scale -= shrink {
		result = c.castBox(start, path, 0.5*scale*rigidWidth, height)
		if !result.startsInside {
			break
		}
	}
	color := b3.ColorGray
	if result.startsInside {
		color = b3.ColorRed
	} else if result.hit {
		color = b3.ColorYellow
	}
	c.marks = append(c.marks, castMark{start, result.end, color})
	return result
}

func (c *rigidCharacter) castBox(start b3.Pos, path b3.Vec3, halfWidth, height float32) boxCast {
	result := boxCast{fraction: 1, end: start.Add(path)}
	var corners []b3.Vec3
	for _, x := range []float32{-halfWidth, halfWidth} {
		for _, y := range []float32{0, height} {
			for _, z := range []float32{-halfWidth, halfWidth} {
				corners = append(corners, b3.Vec3{X: x, Y: y, Z: z})
			}
		}
	}
	c.world.CastShape(start, &b3.ShapeProxy{Points: corners}, path, b3.DefaultQueryFilter(), func(hit b3.CastHit) float32 {
		const ignore = -1
		if hit.ShapeId.GetBody() == c.body {
			return ignore
		}
		if hit.Fraction == 0 {
			result.startsInside = true
			return ignore
		}
		if hit.Fraction < result.fraction {
			result.hit, result.fraction, result.point, result.normal = true, hit.Fraction, hit.Point, hit.Normal
			result.end = start.Add(path.Mul(hit.Fraction))
		}
		return result.fraction
	})
	return result
}

func isStandable(normal b3.Vec3) bool {
	return normal.Y >= float32(math.Cos(float64(rigidMaxSlope*degToRad)))
}

func (c *rigidCharacter) feetPosition() b3.Pos {
	return c.body.GetPosition().Sub(b3.Vec3{Y: 0.5 * rigidHeight})
}

func (c *rigidCharacter) moveFeetTo(position b3.Pos) {
	c.body.SetTransform(position.Add(b3.Vec3{Y: 0.5 * rigidHeight}), b3.QuatIdentity())
}

// beforeStep gives the body its velocity. The length of the wish is the speed.
func (c *rigidCharacter) beforeStep(timeStep float32, wish b3.Vec3) {
	c.marks = c.marks[:0]
	c.jumpWait = max(0, c.jumpWait-timeStep)
	c.wish = wish
	c.brake()
	c.accelerate()
	c.didStepUp = c.onGround && c.stepUp(timeStep)
}

// brake changes the friction and the damping, so the character stops when the
// user lets the keys go.
func (c *rigidCharacter) brake() {
	const isStill, isSlower = 0.03, 0.9
	speed, wanted := c.body.GetLinearVelocity().Len(), c.wish.Len()
	var friction float32
	damping, gravityScale := float32(rigidAirDamping), float32(rigidGravityScale)
	if c.onGround {
		if wanted < isStill || wanted < isSlower*speed {
			friction = rigidBrakeFriction
		}
		if wanted < isStill {
			damping = rigidBrakeDamping
		}
		if speed < isStill {
			gravityScale = 0 // so it does not slide down a slope
		}
	}
	c.feet.SetFriction(friction)
	c.body.SetLinearDamping(damping)
	c.body.SetGravityScale(gravityScale)
}

// accelerate adds the wish to the velocity. It never makes the character faster
// than the wish, but a character that is already faster stays fast.
func (c *rigidCharacter) accelerate() {
	wanted := c.wish.Len()
	if wanted == 0 {
		return
	}
	velocity := c.body.GetLinearVelocity()
	upSpeed := velocity.Y
	velocity.Y = 0
	fastest := max(wanted, velocity.Len())
	control := float32(1)
	if !c.onGround {
		control = rigidAirControl
	}
	velocity = velocity.Add(c.wish.Mul(control))
	if speed := velocity.Len(); speed > fastest {
		velocity = velocity.Mul(fastest / speed)
	}
	velocity.Y = upSpeed
	c.body.SetLinearVelocity(velocity)
}

func (c *rigidCharacter) jump() {
	if !c.onGround || c.jumpWait > 0 {
		return
	}
	velocity := c.body.GetLinearVelocity()
	velocity.Y = rigidJumpSpeed
	c.body.SetLinearVelocity(velocity)
	c.onGround, c.jumpWait = false, rigidJumpCooldown
}

// stepUp looks for a low step in the way with four casts: forward, up, over the
// step and down. It puts the character on the step.
func (c *rigidCharacter) stepUp(timeStep float32) bool {
	const lookAhead, slowdown = 0.05, 0.9
	velocity := c.body.GetLinearVelocity()
	speed, direction := b3.GetLengthAndNormalize(b3.Vec3{X: velocity.X, Z: velocity.Z})
	if speed < rigidSkin {
		return false
	}
	up := b3.Vec3AxisY()
	feet := c.feetPosition()

	start := feet.Add(up.Mul(rigidSkin)).Sub(direction.Mul(rigidSkin))
	distance := speed*timeStep + lookAhead
	forward := c.cast(start, direction.Mul(distance), rigidHeight)
	if !forward.hit || isStandable(forward.normal) {
		return false
	}
	wall := forward.end.Sub(direction.Mul(rigidSkin))
	rise := c.cast(wall, up.Mul(rigidStepHeight), rigidHeight)
	if rise.startsInside {
		return false
	}
	over := c.cast(rise.end.Sub(up.Mul(rigidSkin)), direction.Mul(distance*(1-forward.fraction)+lookAhead), rigidHeight)
	if over.startsInside {
		return false
	}
	down := c.cast(over.end, up.Mul(-rigidStepHeight), rigidHeight)
	if !down.hit || !isStandable(down.normal) || down.end.Y < feet.Y+rigidSkin {
		return false
	}
	c.stepUpPosition = down.end
	c.moveFeetTo(down.end)
	c.body.SetLinearVelocity(b3.Vec3{X: slowdown * velocity.X, Z: slowdown * velocity.Z})
	return true
}

// afterStep looks for the ground.
func (c *rigidCharacter) afterStep() {
	if c.didStepUp {
		// The step of the world moved the body again, which is too far.
		c.moveFeetTo(c.stepUpPosition)
	}
	up := b3.Vec3AxisY()
	reach := float32(2 * rigidSkin)
	if c.onGround {
		reach = rigidStepHeight // walk down a step without a fall
	}
	start := c.feetPosition().Add(up.Mul(rigidSkin))
	ground := c.cast(start, up.Mul(-reach-rigidSkin), 0.5*rigidHeight)
	c.onGround = ground.hit && isStandable(ground.normal) && c.jumpWait == 0
	if !c.onGround {
		c.groundNormal = up
		return
	}
	c.groundNormal = ground.normal
	if drop := c.feetPosition().Y - ground.end.Y; drop > rigidSkin {
		c.moveFeetTo(ground.end)
	}
}

func (c *rigidCharacter) draw(b *Base) {
	position := c.body.GetPosition()
	b.DrawLine(position, position.Add(c.body.GetLinearVelocity()), b3.ColorPurple)
	b.DrawLine(position, position.Add(c.wish), b3.ColorOrange)
	if c.onGround {
		b.DrawArrow(c.feetPosition(), c.groundNormal.Mul(0.5), b3.ColorGreen)
	}
	for _, mark := range c.marks {
		b.DrawLine(mark.start, mark.end, mark.color)
		b.DrawPoint(mark.end, mark.color)
	}
}

type rigidCourse struct {
	Base
	character *rigidCharacter
	follow    bool
	showCasts bool
}

// newRigidCharacter is a character that is a normal dynamic body. Casts find
// the ground and the steps, and the solver does the rest.
func newRigidCharacter(ctx *Context) Sample {
	start := b3.Vec3{X: 7.5, Y: 2, Z: 9}
	s := &rigidCourse{
		Base:   NewBase(ctx, View{Yaw: 120, Pitch: 30, Radius: 8, Pivot: start}),
		follow: true, showCasts: true,
	}
	s.AddGround(40)
	s.addRamps()
	s.addSteps()
	s.addBodies()
	s.character = newRigidCharacterBody(s.World, start)
	return s
}

// addRamps adds a slope that the character can walk up, and one that is too
// steep.
func (s *rigidCourse) addRamps() {
	const halfLength, halfWidth, halfThickness = 4, 2, 0.1
	for i, degrees := range []float32{20, 50} {
		bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
		slope := degrees * degToRad
		bodyDef.Position = b3.Vec3{X: -4 - 6*float32(i), Y: halfLength * float32(math.Sin(float64(slope))), Z: 0}
		bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisX(), slope)
		shapeDef.BaseMaterial.CustomColor = b3.ColorOliveDrab
		b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, b3.MakeBoxHull(halfWidth, halfThickness, halfLength))
	}
}

// addSteps adds stairs, and curbs that get higher. The character cannot step on
// the last curb.
func (s *rigidCourse) addSteps() {
	const stepCount, stepHeight, stepDepth, halfWidth = 10, 0.2, 0.4, 1.5
	for i := range stepCount {
		height := stepHeight * float32(i+1)
		position := b3.Vec3{X: 7.5, Y: 0.5 * height, Z: 4 - stepDepth*float32(i)}
		s.addStaticHull(b3.Transform{P: position, Q: b3.QuatIdentity()}, b3.MakeBoxHull(halfWidth, 0.5*height, 0.5*stepDepth))
	}
	const curbCount, lowest, difference = 6, 0.05, 0.1
	for i := range curbCount {
		height := lowest + difference*float32(i)
		position := b3.Vec3{X: 12 + 2.5*float32(i), Y: 0.5 * height, Z: 9}
		s.addStaticHull(b3.Transform{P: position, Q: b3.QuatIdentity()}, b3.MakeBoxHull(0.5, 0.5*height, 2))
	}
}

// addBodies adds boxes and balls that the character can push.
func (s *rigidCourse) addBodies() {
	random := rand.New(rand.NewPCG(1, 2))
	const count, spread = 12, 4
	for i := range count {
		bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
		bodyDef.Type = b3.DynamicBody
		bodyDef.Position = b3.Vec3{X: between(random, -spread, spread), Y: 1, Z: 14 + between(random, -spread, spread)}
		body := b3.CreateBody(s.World, &bodyDef)
		if i%2 == 0 {
			b3.CreateHullShape(body, &shapeDef, b3.MakeCubeHull(between(random, 0.2, 0.5)))
		} else {
			shapeDef.BaseMaterial.RollingResistance = 0.05
			b3.CreateSphereShape(body, &shapeDef, &b3.Sphere{Radius: between(random, 0.2, 0.5)})
		}
	}
}

func (s *rigidCourse) Step() {
	ctx := s.Context
	if ctx.IsKeyPressed(KeyT) {
		s.follow = !s.follow
	}
	if ctx.IsKeyPressed(KeyV) {
		s.showCasts = !s.showCasts
	}
	speed := float32(rigidWalkSpeed)
	if ctx.IsKeyDown(KeyShift) {
		speed = rigidRunSpeed
	}
	if ctx.IsKeyDown(KeySpace) {
		s.character.jump()
	}
	s.character.beforeStep(1/ctx.Settings.Hertz, ctx.walkDirection().Mul(speed))
	s.Base.Step()
	s.character.afterStep()
	if s.follow {
		ctx.Camera.Pivot = s.character.body.GetPosition()
	}
}

func (s *rigidCourse) Render() {
	s.Base.Render()
	s.Print("W, A, S, D: walk, Space: jump, Shift: run, T: follow (%t), V: show the casts (%t)", s.follow, s.showCasts)
	s.Print("on the ground: %t, speed: %.1f m/s", s.character.onGround, s.character.body.GetLinearVelocity().Len())
	if s.showCasts {
		s.character.draw(&s.Base)
	}
}
