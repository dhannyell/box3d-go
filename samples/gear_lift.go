package samples

import (
	"math"
	"math/rand/v2"

	b3 "github.com/dhannyell/box3d-go"
)

const (
	gearRadius    = 1.0
	gearHalfDepth = 0.125
	gearZ         = 1.5 // Each gear body has a disk at -gearZ and one at gearZ.

	toothHalfWidth  = 0.11
	toothHalfHeight = 0.09
	toothBevel      = 0.03

	linkCount      = 40
	linkHalfLength = 0.07

	liftDoorHalfHeight = 1.5
)

type gearLift struct {
	Base
	driver      b3.RevoluteJointId
	enableMotor bool
	torque      float32
	speed       float32
}

// newGearLift opens a door with two gears and two chains. The door holds back
// a pile of rocks.
func newGearLift(ctx *Context) Sample {
	s := &gearLift{
		Base:        NewBase(ctx, View{Yaw: 18, Pitch: 12, Radius: 17, Pivot: b3.Vec3{X: -1.5, Y: 4.5}}),
		enableMotor: true,
		torque:      30000,
		speed:       -0.3,
	}
	s.AddGround(20)
	bodyDef := b3.DefaultBodyDef()
	ground := b3.CreateBody(s.World, &bodyDef)
	addStairs(ground)

	driverPosition, followerPosition := b3.Vec3{X: -4.25, Y: 9.75}, b3.Vec3{X: -2.25, Y: 10.75}
	driver := s.addGear(driverPosition, gearRadius+toothHalfHeight)
	follower := s.addGear(followerPosition, gearRadius+toothHalfWidth)

	def := b3.DefaultRevoluteJointDef()
	def.BodyIdA, def.BodyIdB = ground, driver
	def.LocalFrameA.P = driverPosition
	def.EnableMotor, def.MaxMotorTorque, def.MotorSpeed = s.enableMotor, s.torque, s.speed
	s.driver = b3.CreateRevoluteJoint(s.World, &def)

	// The follower has no drive. Its weak motor is friction, and its limits
	// stop the door at both ends.
	def = b3.DefaultRevoluteJointDef()
	def.BodyIdA, def.BodyIdB = ground, follower
	def.LocalFrameA.P = followerPosition
	def.LocalFrameA.Q = b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), math.Pi/4)
	def.EnableMotor, def.MaxMotorTorque = true, 0.5
	def.EnableLimit, def.LowerAngle, def.UpperAngle = true, -0.3*math.Pi, 0.8*math.Pi
	b3.CreateRevoluteJoint(s.World, &def)

	// The chains hang from the tips of the teeth.
	top := followerPosition.Add(b3.Vec3{X: gearRadius + 2*toothHalfWidth + toothBevel})
	near := s.addChain(follower, top.Add(b3.Vec3{Z: -gearZ}))
	far := s.addChain(follower, top.Add(b3.Vec3{Z: gearZ}))
	doorPosition := top.Sub(b3.Vec3{Y: 2*linkCount*linkHalfLength + liftDoorHalfHeight})
	s.addDoor(ground, doorPosition, near, far)
	s.addRocks()
	return s
}

// addStairs makes the slope for the rocks, with a wall at each end.
func addStairs(ground b3.BodyId) {
	const (
		left, right, bottom   = -11.3, 9.3375, -0.2167
		floorTop, top         = 0.3125, 7.1917
		stairRight, stepCount = 0.3417, 13
		step                  = 0.52917
		halfDepth             = 2
	)
	shapeDef := b3.DefaultShapeDef()
	shapeDef.BaseMaterial.CustomColor = b3.ColorDarkSeaGreen
	addBox := func(x1, y1, z1, x2, y2, z2 float32) {
		center := b3.Vec3{X: (x1 + x2) / 2, Y: (y1 + y2) / 2, Z: (z1 + z2) / 2}
		b3.CreateHullShape(ground, &shapeDef, b3.MakeOffsetBoxHull((x2-x1)/2, (y2-y1)/2, (z2-z1)/2, center))
	}

	addBox(left, bottom, -halfDepth, right, floorTop, halfDepth)
	addBox(right-step, floorTop, -halfDepth, right, top, halfDepth)
	for i := range stepCount {
		stepRight := stairRight - step*float32(i)
		stepLeft := stepRight - step
		if i == stepCount-1 {
			stepLeft = left
		}
		addBox(stepLeft, floorTop, -halfDepth, stepRight, floorTop+step*float32(i+1), halfDepth)
	}

	const wallThickness = 0.1
	addBox(left, bottom, -halfDepth-wallThickness, right, top, -halfDepth)
}

// addGear makes a body with two toothed disks on one axle.
func (s *gearLift) addGear(position b3.Vec3, toothRadius float32) b3.BodyId {
	const diskSides, axleSides, axleRadius = 24, 12, 0.2
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.Position = position
	body := b3.CreateBody(s.World, &bodyDef)

	shapeDef.BaseMaterial.Friction = 0.1
	shapeDef.BaseMaterial.CustomColor = b3.ColorSlateGray
	b3.CreateHullShape(body, &shapeDef, zCylinder(axleRadius, -gearZ, gearZ, axleSides))
	for _, z := range []float32{-gearZ, gearZ} {
		shapeDef.BaseMaterial.CustomColor = b3.ColorSaddleBrown
		b3.CreateHullShape(body, &shapeDef, zCylinder(gearRadius, z-gearHalfDepth, z+gearHalfDepth, diskSides))
		shapeDef.BaseMaterial.CustomColor = b3.ColorGray
		addTeeth(body, &shapeDef, toothRadius, z)
	}
	return body
}

// zCylinder makes a cylinder along the z axis.
func zCylinder(radius, zMin, zMax float32, sides int) *b3.HullData {
	var points []b3.Vec3
	for i := range sides {
		turn := b3.ComputeCosSin(2 * math.Pi * float32(i) / float32(sides))
		x, y := radius*turn.Cosine, radius*turn.Sine
		points = append(points, b3.Vec3{X: x, Y: y, Z: zMin}, b3.Vec3{X: x, Y: y, Z: zMax})
	}
	return mustHull(points)
}

// addTeeth puts teeth around a disk. A tooth is narrower at its tip, so the
// gears mesh without a jam.
func addTeeth(body b3.BodyId, shapeDef *b3.ShapeDef, radius, z float32) {
	const toothCount, tip = 16, toothHalfHeight - toothBevel
	for i := range toothCount {
		turn := b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), 2*math.Pi*float32(i)/toothCount)
		var points []b3.Vec3
		for _, side := range []float32{-1, 1} {
			for _, depth := range []float32{z - gearHalfDepth, z + gearHalfDepth} {
				points = append(points,
					b3.RotateVector(turn, b3.Vec3{X: radius - toothHalfWidth, Y: side * toothHalfHeight, Z: depth}),
					b3.RotateVector(turn, b3.Vec3{X: radius + toothHalfWidth, Y: side * tip, Z: depth}))
			}
		}
		b3.CreateHullShape(body, shapeDef, mustHull(points))
	}
}

// addChain hangs a chain on a body and returns the last link.
func (s *gearLift) addChain(parent b3.BodyId, top b3.Vec3) b3.BodyId {
	half := b3.Vec3{Y: linkHalfLength}
	capsule := b3.Capsule{Center1: half.Mul(-1), Center2: half, Radius: 0.05}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	shapeDef.BaseMaterial.CustomColor = b3.ColorLightSteelBlue
	def := b3.DefaultRevoluteJointDef()
	def.EnableMotor, def.MaxMotorTorque = true, 0.05
	def.DrawScale = 0.2
	for i := range linkCount {
		pivot := top.Sub(half.Mul(2 * float32(i)))
		bodyDef.Position = pivot.Sub(half)
		link := b3.CreateBody(s.World, &bodyDef)
		b3.CreateCapsuleShape(link, &shapeDef, &capsule)
		def.BodyIdA, def.BodyIdB = parent, link
		def.LocalFrameA.P, def.LocalFrameB.P = parent.GetLocalPoint(pivot), half
		b3.CreateRevoluteJoint(s.World, &def)
		parent = link
	}
	return parent
}

// addDoor joins the door to both chains and lets it slide up and down only.
func (s *gearLift) addDoor(ground b3.BodyId, position b3.Vec3, near, far b3.BodyId) {
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.Position = position
	door := b3.CreateBody(s.World, &bodyDef)
	shapeDef.Density *= 0.5
	shapeDef.BaseMaterial.Friction = 0.1
	shapeDef.BaseMaterial.CustomColor = b3.MakeDebugColor(b3.ColorDarkCyan, b3.DebugMaterialMetallic)
	b3.CreateHullShape(door, &shapeDef, b3.MakeBoxHull(0.05, liftDoorHalfHeight, 1.95))

	hinge := b3.DefaultRevoluteJointDef()
	hinge.EnableMotor, hinge.MaxMotorTorque = true, 50
	hinge.BodyIdB = door
	for _, end := range []struct {
		link b3.BodyId
		z    float32
	}{{near, -gearZ}, {far, gearZ}} {
		hinge.BodyIdA = end.link
		hinge.LocalFrameB.P = b3.Vec3{Y: liftDoorHalfHeight, Z: end.z}
		hinge.LocalFrameA.P = end.link.GetLocalPoint(door.GetWorldPoint(hinge.LocalFrameB.P))
		b3.CreateRevoluteJoint(s.World, &hinge)
	}

	slide := b3.DefaultPrismaticJointDef()
	slide.BodyIdA, slide.BodyIdB = ground, door
	slide.LocalFrameA.P = position
	slide.LocalFrameA.Q = b3.ComputeQuatBetweenUnitVectors(b3.Vec3AxisX(), b3.Vec3AxisY())
	slide.LocalFrameB.Q = slide.LocalFrameA.Q
	slide.EnableMotor, slide.MaxMotorForce = true, 200
	slide.CollideConnected = true
	b3.CreatePrismaticJoint(s.World, &slide)
}

func (s *gearLift) addRocks() {
	const columns, rows, radius = 12, 10, 0.3
	rock, err := b3.CreateRock(radius)
	if err != nil {
		panic(err)
	}
	colors := []b3.HexColor{
		b3.ColorGray, b3.ColorGainsboro, b3.ColorLightGray, b3.ColorLightSlateGray, b3.ColorDarkGray,
	}
	random := rand.New(rand.NewPCG(1, 2))
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	shapeDef.BaseMaterial.RollingResistance = 0.3
	for i := range columns {
		for j := range rows {
			bodyDef.Position = b3.Vec3{
				X: -5 + 0.3*float32(i),
				Y: 6.5 - 0.25*float32(i) + 0.2*float32(j),
				Z: between(random, -1.65, 0.35),
			}
			axis := b3.Vec3{X: between(random, -1, 1), Y: between(random, -1, 1), Z: 1}.Normalize()
			bodyDef.Rotation = b3.MakeQuatFromAxisAngle(axis, between(random, -math.Pi, math.Pi))
			body := b3.CreateBody(s.World, &bodyDef)
			shapeDef.BaseMaterial.CustomColor = colors[random.IntN(len(colors))]
			b3.CreateHullShape(body, &shapeDef, rock)
		}
	}
}

func (s *gearLift) Panel(c Controls) {
	changed := c.Checkbox("Motor", &s.enableMotor)
	changed = c.Slider("Max torque", &s.torque, 0, 1e5) || changed
	changed = c.Slider("Motor speed", &s.speed, -0.3, 0.3) || changed
	if changed {
		s.driver.EnableMotor(s.enableMotor)
		s.driver.SetMaxMotorTorque(s.torque)
		s.driver.SetMotorSpeed(s.speed)
		s.driver.WakeBodies()
	}
}
