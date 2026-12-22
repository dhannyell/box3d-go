package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

const (
	moverRadius     = 0.3
	moverHalfLength = 0.5

	moverMaxSpeed     = 6
	moverJumpSpeed    = 5
	moverAcceleration = 30
	moverGravity      = 15

	// Below the stop speed, the friction no longer gets weaker.
	moverFriction  = 4 // per second
	moverStopSpeed = 1
	moverMinSpeed  = 0.01

	// The capsule floats at this height on a spring, so it moves up steps.
	pogoLength       = 0.9
	pogoHertz        = 4
	pogoDampingRatio = 0.7

	moverWalkScale, moverSprintScale = 0.25, 1.5
)

var moverCapsule = b3.Capsule{
	Center1: b3.Vec3{Y: -moverHalfLength},
	Center2: b3.Vec3{Y: moverHalfLength},
	Radius:  moverRadius,
}

// touchedPlane is a place where a shape touches the mover.
type touchedPlane struct {
	point b3.Pos
	body  b3.BodyId

	// canPush is true when the mover can push the body away.
	canPush bool
}

// moverSurface tells how a shape acts on a mover. A shape without one is hard.
type moverSurface struct {
	// pushLimit is how far the shape can push the mover in one step. The mover
	// sinks into a shape with a small limit.
	pushLimit float32

	// clipVelocity stops the speed of the mover into the shape.
	clipVelocity bool

	// stops tells whether the shape stops the mover on its way. Without it, the
	// shape only pushes the mover out.
	stops bool

	canPush bool
}

var hardSurface = moverSurface{pushLimit: math.MaxFloat32, clipVelocity: true, stops: true, canPush: true}

// mover is a character without a body. It asks the world what is around it and
// moves itself, so the game has full control of the motion.
type mover struct {
	world        b3.WorldId
	position     b3.Pos
	velocity     b3.Vec3
	pogoVelocity float32
	onGround     bool

	// surfaces has the shapes that are not hard, and ignored the shapes that the
	// mover passes through. Both can be nil.
	surfaces map[b3.ShapeId]moverSurface
	ignored  map[b3.ShapeId]bool

	// With measureVelocity, the velocity comes from the distance that the mover
	// went. A soft shape that pushes the mover out then also gives it speed.
	measureVelocity bool

	// The planes of the last update. Both slices have the same order.
	planes  []b3.CollisionPlane
	touched []touchedPlane

	pogoStart, pogoEnd b3.Pos
}

// updateFromKeys moves the character with the keys, relative to the camera.
func (m *mover) updateFromKeys(ctx *Context) {
	if ctx.IsKeyDown(KeySpace) {
		m.jump()
	}
	speedScale := float32(1)
	if ctx.IsKeyDown(KeyQ) {
		speedScale = moverWalkScale
	} else if m.onGround && ctx.IsKeyDown(KeyShift) {
		speedScale = moverSprintScale
	}
	m.update(1/ctx.Settings.Hertz, ctx.walkDirection(), speedScale*moverMaxSpeed)
}

func (m *mover) jump() {
	if m.onGround {
		m.velocity.Y = moverJumpSpeed
		m.onGround = false
	}
}

// update moves the character by one step. The wish is the direction to go, with
// a length from 0 to 1.
func (m *mover) update(timeStep float32, wish b3.Vec3, maxSpeed float32) {
	start := m.position
	m.changeVelocity(timeStep, wish, maxSpeed)
	m.updatePogo(timeStep)
	m.slide(m.position.Add(m.velocity.Add(b3.Vec3{Y: m.pogoVelocity}).Mul(timeStep)))
	m.pushBodies()

	if m.measureVelocity {
		m.velocity = m.position.Sub(start).Mul(1 / timeStep)
		return
	}
	// Without this, the speed into a wall would grow.
	m.velocity = b3.ClipVector(m.velocity, m.planes)
}

func (m *mover) changeVelocity(timeStep float32, wish b3.Vec3, maxSpeed float32) {
	if speed := m.velocity.Len(); speed < moverMinSpeed {
		m.velocity.X, m.velocity.Z = 0, 0
	} else {
		drop := max(speed, moverStopSpeed) * moverFriction * timeStep
		ratio := max(0, speed-drop) / speed
		m.velocity.X *= ratio
		m.velocity.Z *= ratio
	}
	if m.onGround {
		m.velocity.Y = 0
	}

	length, direction := b3.GetLengthAndNormalize(wish)
	wanted := min(length, 1) * maxSpeed
	if missing := wanted - m.velocity.Dot(direction); missing > 0 {
		m.velocity = m.velocity.Add(direction.Mul(min(moverAcceleration*maxSpeed*timeStep, missing)))
	}
	m.velocity.Y -= moverGravity * timeStep
}

// updatePogo looks for the ground with a ray and updates the spring.
func (m *mover) updatePogo(timeStep float32) {
	// The ray is longer than the spring at rest, so the spring can also pull.
	const rayLength = pogoLength + moverRadius
	down := b3.Vec3{Y: -rayLength}
	m.pogoStart = m.position.Add(moverCapsule.Center1)
	m.pogoEnd = m.pogoStart.Add(down)
	hit := m.world.CastRayClosest(m.pogoStart, down, b3.DefaultQueryFilter())

	// The spring must not pull a character back from a jump.
	isRising := m.velocity.Y > 0
	m.onGround = hit.Hit && !isRising
	if !m.onGround {
		m.pogoVelocity = 0
		return
	}
	m.pogoEnd = hit.Point
	stretch := hit.Fraction*rayLength - pogoLength
	m.pogoVelocity = b3.SpringDamper(pogoHertz, pogoDampingRatio, stretch, m.pogoVelocity, timeStep)
}

// slide moves the capsule to the target, along the surfaces in the way.
func (m *mover) slide(target b3.Pos) {
	const maxIterations, maxPlanes, tolerance = 5, 8, 0.01
	filter := b3.DefaultQueryFilter()
	for range maxIterations {
		m.planes, m.touched = m.planes[:0], m.touched[:0]
		m.world.CollideMover(m.position, &moverCapsule, filter, func(shapeId b3.ShapeId, result b3.PlaneResult) bool {
			if len(m.planes) == maxPlanes || m.ignored[shapeId] {
				return true
			}
			surface := m.surface(shapeId)
			m.planes = append(m.planes, b3.CollisionPlane{
				Plane: result.Plane, PushLimit: surface.pushLimit, ClipVelocity: surface.clipVelocity,
			})
			m.touched = append(m.touched, touchedPlane{m.position.Add(result.Point), shapeId.GetBody(), surface.canPush})
			return true
		})
		delta := b3.SolvePlanes(target.Sub(m.position), m.planes).Delta
		fraction := m.world.CastMover(m.position, &moverCapsule, delta, filter, m.stopsMover)
		delta = delta.Mul(fraction)
		m.position = m.position.Add(delta)
		if delta.LenSq() < tolerance*tolerance {
			return
		}
	}
}

func (m *mover) stopsMover(shapeId b3.ShapeId) bool {
	return m.surface(shapeId).stops && !m.ignored[shapeId]
}

func (m *mover) surface(shapeId b3.ShapeId) moverSurface {
	if surface, isSoft := m.surfaces[shapeId]; isSoft {
		return surface
	}
	return hardSurface
}

// pushBodies gives an impulse to each body in the way. The bodies do not push
// the character back.
func (m *mover) pushBodies() {
	for i, touched := range m.touched {
		body := touched.body
		if !touched.canPush || body.GetType() != b3.DynamicBody {
			continue
		}
		normal := m.planes[i].Plane.Normal.Mul(-1) // from the character to the body
		lever := touched.point.Sub(body.GetWorldCenter())
		turn := b3.Cross(lever, normal)
		inverseMass := body.GetInverseMass() + turn.Dot(b3.MulMV(body.GetWorldInverseRotationalInertia(), turn))
		pointVelocity := body.GetLinearVelocity().Add(b3.Cross(body.GetAngularVelocity(), lever))
		closing := m.velocity.Sub(pointVelocity).Dot(normal)
		if inverseMass > 0 && closing > 0 {
			body.ApplyLinearImpulse(normal.Mul(closing/inverseMass), touched.point, true)
		}
	}
}

// draw shows the capsule, the spring, the velocity and the planes.
func (m *mover) draw(b *Base) {
	pogoColor := b3.ColorGray
	if m.onGround {
		pogoColor = b3.ColorGreen
	}
	b.DrawLine(m.pogoStart, m.pogoEnd, pogoColor)
	b.DrawLine(m.position, m.position.Add(m.velocity), b3.ColorPurple)
	for _, plane := range m.planes {
		point := m.position.Add(plane.Plane.Normal.Mul(plane.Plane.Offset - moverRadius))
		b.DrawPoint(point, b3.ColorYellow)
	}
	if draw := b.Context.Draw.DrawCapsule; draw != nil {
		draw(m.position.Add(moverCapsule.Center1), m.position.Add(moverCapsule.Center2), moverRadius, b3.ColorBlue, 1)
	}
}
