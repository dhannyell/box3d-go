package samples

import (
	"fmt"
	"math/rand/v2"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Events", "Hit", newHitEvents)
	register("Events", "Persistent Contact", newPersistentContact)
	register("Events", "Contact", newContactEvents)
}

const maxHits = 32

type hitEvents struct {
	Base
	hits []b3.ContactHitEvent
}

// newHitEvents drops a long tail on a floor with six materials. Each hit event
// gives the place, the speed and the material.
func newHitEvents(ctx *Context) Sample {
	s := &hitEvents{Base: NewBase(ctx, View{Pitch: 30, Radius: 100, Pivot: b3.Vec3{Y: 5}})}

	const cells, cell, materials = 20, 8, 6
	floor, err := b3.CreateGridMesh(cells, cells, cell, materials, true)
	if err != nil {
		panic(err)
	}
	groundDef, floorDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	for i := range materials {
		material := b3.DefaultSurfaceMaterial()
		material.UserMaterialId = uint64(i + 1)
		floorDef.Materials = append(floorDef.Materials, material)
	}
	s.Context.Ground = b3.CreateMeshShape(b3.CreateBody(s.World, &groundDef), &floorDef, floor, b3.Vec3{X: 1, Y: 1, Z: 1})
	s.addTail()
	return s
}

// addTail makes a tower of capsules that get thinner, with three on each body.
func (s *hitEvents) addTail() {
	const (
		capsules, perBody = 22, 3
		halfLength        = 1.5
		thinner, slower   = 0.95, 0.75
	)
	shapeDef := b3.DefaultShapeDef()
	shapeDef.EnableHitEvents, shapeDef.UpdateBodyMass = true, false
	shapeDef.BaseMaterial.RollingResistance = 0.2
	shapeDef.BaseMaterial.UserMaterialId = 42

	var radius, offset, spin float32 = 0.75, 0.05, 0.5
	y := radius
	var body, previous b3.BodyId
	for i := range capsules {
		if i%perBody == 0 {
			bodyDef := b3.DefaultBodyDef()
			bodyDef.Type = b3.DynamicBody
			body = b3.CreateBody(s.World, &bodyDef)
		}
		b3.CreateCapsuleShape(body, &shapeDef, &b3.Capsule{
			Center1: b3.Vec3{X: offset, Y: y}, Center2: b3.Vec3{Y: y + halfLength, Z: -offset}, Radius: radius,
		})
		if i%perBody == perBody-1 || i == capsules-1 {
			body.ApplyMassFromShapes()
			omega := b3.Vec3{Z: -spin}
			body.SetAngularVelocity(omega)
			body.SetLinearVelocity(b3.Cross(omega, body.GetWorldCenter()))
			spin *= slower
		}
		if i%perBody == 0 && i > 0 {
			weld := b3.DefaultWeldJointDef()
			weld.BodyIdA, weld.BodyIdB = previous, body
			// The bodies have the same origin, so the frames are the same.
			weld.LocalFrameA.P.Y = y
			weld.LocalFrameB.P.Y = y
			weld.AngularHertz, weld.AngularDampingRatio = 10, 2
			b3.CreateWeldJoint(s.World, &weld)
		}
		previous = body
		y += halfLength + 2*radius
		radius *= thinner
		offset = -offset
	}
}

func (s *hitEvents) Step() {
	s.Base.Step()
	hits := s.World.GetContactEvents().HitEvents
	s.hits = append(s.hits, hits[:min(len(hits), maxHits-len(s.hits))]...)
}

func (s *hitEvents) Render() {
	s.Base.Render()
	for _, hit := range s.hits {
		s.DrawPoint(hit.Point, b3.ColorYellow)
		// A faster hit has a longer line, so most of the texts stay apart.
		end := hit.Point.Add(hit.Normal.Mul(hit.ApproachSpeed))
		s.DrawLine(hit.Point, end, b3.ColorYellow)
		s.DrawText(end, fmt.Sprintf("%.1f (%d)", hit.ApproachSpeed, hit.UserMaterialIdA), b3.ColorWhite)
	}
	s.Print("each text is the speed in m/s and the material of the floor")
	s.Print("hit events: %d, at most %d", len(s.hits), maxHits)
}

type persistentContact struct {
	Base
	contact b3.ContactId
}

// newPersistentContact follows one contact of a ball that rolls over a mesh.
// The begin event gives the contact, and the sample reads it at each step.
func newPersistentContact(ctx *Context) Sample {
	s := &persistentContact{Base: NewBase(ctx, View{Pitch: 30, Radius: 40, Pivot: b3.Vec3{Y: 5}})}
	const cells, cell = 20, 2
	s.addGrid(b3.Transform{Q: b3.QuatIdentity()}, cells, cell, 1)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.Position, bodyDef.LinearVelocity = b3.Vec3{X: -18, Y: 1, Z: 0.5}, b3.Vec3{X: 4}
	shapeDef.Density, shapeDef.EnableContactEvents = 20, true
	shapeDef.BaseMaterial.RollingResistance = 0.01
	b3.CreateSphereShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, &b3.Sphere{Radius: 0.5})
	return s
}

func (s *persistentContact) Step() {
	s.Base.Step()
	events := s.World.GetContactEvents()
	if len(events.BeginEvents) > 0 {
		s.contact = events.BeginEvents[0].ContactId
	}
	for _, event := range events.EndEvents {
		if event.ContactId == s.contact {
			s.contact = b3.ContactId{}
		}
	}
}

func (s *persistentContact) Render() {
	s.Base.Render()
	if !s.contact.IsValid() {
		s.Print("no contact")
		return
	}
	data := s.contact.GetData()
	center := data.ShapeIdA.GetBody().GetWorldCenter()
	for i := range data.Manifolds {
		manifold := &data.Manifolds[i]
		for _, point := range manifold.Points[:manifold.PointCount] {
			start := center.Add(point.AnchorA)
			s.DrawPoint(start, b3.ColorCrimson)
			s.DrawLine(start, start.Add(manifold.Normal.Mul(point.TotalNormalImpulse)), b3.ColorCrimson)
			s.DrawText(start, fmt.Sprintf("%.2f", point.TotalNormalImpulse), b3.ColorWhite)
		}
	}
	s.Print("the line shows the impulse of the contact")
}

const (
	arenaHalfWidth = 80
	maxDebris      = 200
	debrisInterval = 0.5 // seconds
	playerSpin     = 5   // radians per second
)

type contactEvents struct {
	Base
	random *rand.Rand
	player b3.BodyId
	core   b3.ShapeId // the ball that the player starts with
	motor  b3.MotorJointId
	walls  b3.BodyId
	debris [maxDebris]b3.BodyId

	torque      float32 // in kilonewton meters
	startWeight float32
	wait        float32 // until the next debris
}

// newContactEvents rolls a ball that picks up the bodies that it touches. A
// wall takes them off again. The contact events tell what the ball touches.
func newContactEvents(ctx *Context) Sample {
	s := &contactEvents{
		Base:   NewBase(ctx, View{Pitch: 35, Radius: 60}),
		random: rand.New(rand.NewPCG(1, 2)),
		torque: 30,
		wait:   debrisInterval,
	}
	ground := s.AddGround(arenaHalfWidth)
	s.addWalls()

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position.Y, bodyDef.Name = b3.DynamicBody, 1, "player"
	bodyDef.AngularDamping, bodyDef.EnableSleep = 0.1, false
	s.player = b3.CreateBody(s.World, &bodyDef)
	// One of the two shapes must ask for the events. Only the player asks, so
	// the events of the debris stay out.
	shapeDef.EnableContactEvents = true
	shapeDef.BaseMaterial.Friction, shapeDef.BaseMaterial.RollingResistance = 0.6, 0.1
	shapeDef.BaseMaterial.CustomColor = b3.MakeDebugColor(b3.ColorPlum, b3.DebugMaterialMetallic)
	s.core = b3.CreateSphereShape(s.player, &shapeDef, &b3.Sphere{Radius: 1})
	s.startWeight = s.weight()

	motorDef := b3.DefaultMotorJointDef()
	motorDef.BodyIdA, motorDef.BodyIdB = ground, s.player
	motorDef.CollideConnected = true
	motorDef.MaxVelocityTorque = 1000 * s.torque
	s.motor = b3.CreateMotorJoint(s.World, &motorDef)
	return s
}

// addWalls puts the walls on their own body. The ground must not take the
// debris off, because the player always touches it.
func (s *contactEvents) addWalls() {
	const halfHeight, halfThick, edge = 5, 0.5, arenaHalfWidth + 0.5
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Name = "walls"
	s.walls = b3.CreateBody(s.World, &bodyDef)
	for _, side := range []float32{-edge, edge} {
		b3.CreateHullShape(s.walls, &shapeDef, b3.MakeOffsetBoxHull(halfThick, halfHeight, edge, b3.Vec3{X: side, Y: halfHeight}))
		b3.CreateHullShape(s.walls, &shapeDef, b3.MakeOffsetBoxHull(edge, halfHeight, halfThick, b3.Vec3{Y: halfHeight, Z: side}))
	}
}

// weight tells how hard it is to roll the player: the mass times the size.
func (s *contactEvents) weight() float32 {
	size := b3.AABBExtents(s.player.ComputeAABB())
	return s.player.GetMass() * (size.X + size.Y + size.Z) / 3
}

func (s *contactEvents) Panel(c Controls) {
	c.Slider("Torque (kN m)", &s.torque, 0, 60)
}

func (s *contactEvents) Step() {
	s.drive()
	s.Base.Step()
	s.readContacts()

	s.wait -= 1 / s.Context.Settings.Hertz
	if s.wait < 0 {
		s.wait += debrisInterval
		s.addDebris()
	}
}

// drive rolls the player away from the camera with W, and to its sides with A
// and D.
func (s *contactEvents) drive() {
	right, _, back := s.Context.Camera.Basis()
	forward := b3.Neg(back)
	forward.Y, right.Y = 0, 0
	direction := forward.Normalize().Mul(s.Context.keyAxis(KeyS, KeyW)).
		Add(right.Normalize().Mul(s.Context.keyAxis(KeyA, KeyD)))
	if direction.LenSq() == 0 {
		s.motor.SetAngularVelocity(b3.Vec3{})
		return
	}
	// The axis is level and at a right angle to the direction.
	axis := b3.Cross(b3.Vec3AxisY(), direction.Normalize())
	s.motor.SetMaxVelocityTorque(1000 * s.torque * s.weight() / s.startWeight)
	s.motor.SetAngularVelocity(axis.Mul(playerSpin))
}

// readContacts first collects the changes and then makes them, because the
// events are not valid after a change of the world.
func (s *contactEvents) readContacts() {
	attach, scrape := map[int]bool{}, map[b3.ShapeId]bool{}
	var attachOrder []int
	var scrapeOrder []b3.ShapeId
	for _, event := range s.World.GetContactEvents().BeginEvents {
		mine, other := event.ShapeIdA, event.ShapeIdB
		if mine.GetBody() != s.player {
			mine, other = other, mine
		}
		if index, isDebris := other.GetBody().GetUserData().(int); isDebris {
			if !attach[index] {
				attach[index] = true
				attachOrder = append(attachOrder, index)
			}
		} else if other.GetBody() == s.walls && mine != s.core && !scrape[mine] {
			scrape[mine] = true
			scrapeOrder = append(scrapeOrder, mine)
		}
	}
	for _, index := range attachOrder {
		s.attach(index)
	}
	for _, shape := range scrapeOrder {
		b3.DestroyShape(shape, false)
	}
	if len(attachOrder)+len(scrapeOrder) > 0 {
		s.player.ApplyMassFromShapes()
	}
}

// attach copies the shape of a debris to the player and destroys the debris.
func (s *contactEvents) attach(index int) {
	body := s.debris[index]
	pose := b3.InvMulTransforms(s.player.GetTransform(), body.GetTransform())
	shapeDef := b3.DefaultShapeDef()
	shapeDef.EnableContactEvents = true
	shapeDef.BaseMaterial.CustomColor = b3.ColorGold
	// The mass changes once, after all the shapes of this step.
	shapeDef.UpdateBodyMass = false

	switch shape := body.GetShapes()[0]; shape.GetType() {
	case b3.SphereShape:
		sphere := shape.GetSphere()
		sphere.Center = b3.TransformPoint(pose, sphere.Center)
		b3.CreateSphereShape(s.player, &shapeDef, &sphere)
	case b3.CapsuleShape:
		capsule := shape.GetCapsule()
		capsule.Center1 = b3.TransformPoint(pose, capsule.Center1)
		capsule.Center2 = b3.TransformPoint(pose, capsule.Center2)
		b3.CreateCapsuleShape(s.player, &shapeDef, &capsule)
	case b3.HullShape:
		if _, err := b3.CreateTransformedHullShape(s.player, &shapeDef, shape.GetHull(), pose, b3.Vec3{X: 1, Y: 1, Z: 1}); err != nil {
			panic(err)
		}
	}
	b3.DestroyBody(body)
	s.debris[index] = b3.BodyId{}
}

func (s *contactEvents) addDebris() {
	index := 0
	for index < maxDebris && !s.debris[index].IsNull() {
		index++
	}
	if index == maxDebris {
		return
	}
	vector := func(limit float32) b3.Vec3 {
		return b3.Vec3{X: between(s.random, -limit, limit), Y: between(s.random, -limit, limit), Z: between(s.random, -limit, limit)}
	}
	const edge = arenaHalfWidth - 2
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.Position = b3.Vec3{X: between(s.random, -edge, edge), Y: between(s.random, 1, 6), Z: between(s.random, -edge, edge)}
	bodyDef.Rotation = b3.MakeQuatFromAxisAngle(vector(1).Normalize(), between(s.random, 0, 180*degToRad))
	bodyDef.LinearVelocity, bodyDef.AngularVelocity = vector(2), vector(1)
	// The contact events find the debris with this number.
	bodyDef.UserData = index
	shapeDef.BaseMaterial.Restitution = 0.3

	body := b3.CreateBody(s.World, &bodyDef)
	switch {
	case index%3 == 2:
		b3.CreateSphereShape(body, &shapeDef, &b3.Sphere{Radius: 0.5})
	case index%2 == 1:
		b3.CreateCapsuleShape(body, &shapeDef, &b3.Capsule{Center1: b3.Vec3{Y: -0.25}, Center2: b3.Vec3{Y: 0.25}, Radius: 0.25})
	default:
		b3.CreateHullShape(body, &shapeDef, b3.MakeBoxHull(0.4, 0.6, 0.5))
	}
	s.debris[index] = body
}

func (s *contactEvents) Render() {
	s.Base.Render()
	s.Print("W, A, S, D: roll")
	s.Print("raise the torque if the ball gets stuck")
	s.Print("shapes on the player: %d", s.player.GetShapeCount())
}
