package b3_test

import (
	"fmt"
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

// A body gets its mass from the density and the volume of its shapes.
func Example() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	bodyDef := b3.DefaultBodyDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.Position = b3.Pos{Y: 4}
	crate := b3.CreateBody(world, &bodyDef)

	// The box is 1 meter wide, because the arguments are half widths.
	shapeDef := b3.DefaultShapeDef()
	shapeDef.Density = 200
	b3.CreateHullShape(crate, &shapeDef, b3.MakeBoxHull(0.5, 0.5, 0.5))

	fmt.Printf("%.0f kg at %v\n", crate.GetMassData().Mass, crate.GetPosition())
	// Output: 200 kg at {0 4 0}
}

// Measure the gap between two balls. The pose of B is relative to A.
func ExampleShapeDistance() {
	ball := b3.ShapeProxy{Points: []b3.Vec3{{}}, Radius: 0.5}

	result := b3.ShapeDistance(&b3.DistanceInput{
		ProxyA:    ball,
		ProxyB:    ball,
		Transform: b3.Transform{P: b3.Vec3{X: 3}, Q: b3.QuatIdentity()},
		UseRadii:  true,
	}, nil, nil)

	fmt.Printf("gap %v m, from %v to %v\n", result.Distance, result.PointA, result.PointB)
	// Output: gap 2 m, from {0.5 0 0} to {2.5 0 0}
}

// Step the world with the same time step every time, then read the bodies.
func ExampleWorldId_Step() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)
	shapeDef := b3.DefaultShapeDef()

	// The top of the ground is at a height of zero.
	groundDef := b3.DefaultBodyDef()
	groundDef.Position = b3.Pos{Y: -1}
	ground := b3.CreateBody(world, &groundDef)
	b3.CreateHullShape(ground, &shapeDef, b3.MakeBoxHull(10, 1, 10))

	ballDef := b3.DefaultBodyDef()
	ballDef.Type = b3.DynamicBody
	ballDef.Position = b3.Pos{Y: 10}
	ball := b3.CreateBody(world, &ballDef)
	b3.CreateSphereShape(ball, &shapeDef, &b3.Sphere{Radius: 0.5})

	for second := range 2 {
		for range 60 {
			world.Step(1.0/60, 4)
		}
		fmt.Printf("after %d s: height %.1f m, awake %t\n", second+1, ball.GetPosition().Y, ball.IsAwake())
	}
	// Output:
	// after 1 s: height 5.0 m, awake true
	// after 2 s: height 0.5 m, awake false
}

// Stop a fast ball at a wall that is 2 centimeters thick. The ball moves more
// than 3 meters in one step, so without continuous collision it would pass
// through. Set IsBullet when the ball must also stop at the bodies that move.
func ExampleWorldId_EnableContinuous() {
	for _, enable := range []bool{false, true} {
		worldDef := b3.DefaultWorldDef()
		worldDef.EnableContinuous = enable
		world := b3.CreateWorld(&worldDef)
		shapeDef := b3.DefaultShapeDef()

		wallDef := b3.DefaultBodyDef()
		wallDef.Position = b3.Pos{X: 5}
		wall := b3.CreateBody(world, &wallDef)
		b3.CreateHullShape(wall, &shapeDef, b3.MakeBoxHull(0.01, 2, 2))

		ballDef := b3.DefaultBodyDef()
		ballDef.Type = b3.DynamicBody
		ballDef.LinearVelocity = b3.Vec3{X: 200}
		ball := b3.CreateBody(world, &ballDef)
		b3.CreateSphereShape(ball, &shapeDef, &b3.Sphere{Radius: 0.1})

		for range 10 {
			world.Step(1.0/60, 4)
		}
		fmt.Printf("continuous %t: the ball passed the wall: %t\n", enable, ball.GetPosition().X > 5)
		b3.DestroyWorld(world)
	}
	// Output:
	// continuous false: the ball passed the wall: true
	// continuous true: the ball passed the wall: false
}

// Put a crate on another one. The pose of the top crate is relative to the
// bottom one, and they overlap by 1 cm.
func ExampleCollideHulls() {
	crate := b3.MakeCubeHull(0.5)
	pose := b3.Transform{P: b3.Vec3{Y: 0.99}, Q: b3.QuatIdentity()}

	var cache b3.SATCache
	contact := b3.CollideHulls(crate, crate, pose, &cache)

	fmt.Printf("%d points, normal %.0f up\n", contact.PointCount, contact.Normal.Y)
	for _, p := range contact.Points[:contact.PointCount] {
		fmt.Printf("%.1f m, %.1f m: depth %.2f m\n", p.Point.X, p.Point.Z, -p.Separation)
	}
	// Output:
	// 4 points, normal 1 up
	// 0.5 m, 0.5 m: depth 0.01 m
	// 0.5 m, -0.5 m: depth 0.01 m
	// -0.5 m, -0.5 m: depth 0.01 m
	// -0.5 m, 0.5 m: depth 0.01 m
}

// Find the triggers of a game around a player. The category bits select the
// kind of trigger, and the user data says which one it is.
func ExampleDynamicTree() {
	const doors, traps = 1 << 0, 1 << 1
	names := []string{"north door", "south door", "spikes"}
	centers := []b3.Vec3{{X: 2}, {X: 40}, {X: -1}}
	categories := []uint64{doors, doors, traps}

	tree := b3.NewDynamicTree(len(names))
	for i, center := range centers {
		box := b3.MakeAABB([]b3.Vec3{center}, 1)
		tree.CreateProxy(box, categories[i], uint64(i))
	}

	player := b3.MakeAABB([]b3.Vec3{{}}, 3)
	tree.Query(player, doors, false, func(proxyId int, userData uint64) bool {
		fmt.Println("near the", names[userData])
		return true // go on with the next box
	})
	// Output: near the north door
}

// Play a sound when a ball hits the ground, louder for a faster hit. Read the
// events after each step. At least one of the two shapes must ask for them.
func ExampleWorldId_GetContactEvents() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	shapeDef := b3.DefaultShapeDef()
	groundDef := b3.DefaultBodyDef()
	ground := b3.CreateBody(world, &groundDef)
	b3.CreateHullShape(ground, &shapeDef, b3.MakeBoxHull(10, 1, 10))

	ballDef := b3.DefaultBodyDef()
	ballDef.Type = b3.DynamicBody
	ballDef.Position = b3.Vec3{Y: 3}
	ball := b3.CreateBody(world, &ballDef)
	shapeDef.EnableHitEvents = true
	ballShape := b3.CreateSphereShape(ball, &shapeDef, &b3.Sphere{Radius: 0.5})

	for range 60 {
		world.Step(1.0/60, 4)
		for _, event := range world.GetContactEvents().HitEvents {
			if event.ShapeIdA == ballShape || event.ShapeIdB == ballShape {
				fmt.Printf("the ball hit at %.1f m/s\n", event.ApproachSpeed)
			}
		}
	}
	// Output: the ball hit at 5.5 m/s
}

// Open a door with a motor. The limit stops it at a quarter turn. The joint is
// at the side of the door, and its local frames turn the z axis up, because a
// hinge turns about the z axis.
func ExampleCreateRevoluteJoint() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	frameDef := b3.DefaultBodyDef()
	frame := b3.CreateBody(world, &frameDef)

	doorDef := b3.DefaultBodyDef()
	doorDef.Type = b3.DynamicBody
	doorDef.Position = b3.Vec3{X: 0.5}
	door := b3.CreateBody(world, &doorDef)
	shapeDef := b3.DefaultShapeDef()
	b3.CreateHullShape(door, &shapeDef, b3.MakeBoxHull(0.5, 1, 0.05))

	up := b3.MakeQuatFromAxisAngle(b3.Vec3AxisX(), -b3.Pi/2)
	hingeDef := b3.DefaultRevoluteJointDef()
	hingeDef.BodyIdA, hingeDef.BodyIdB = frame, door
	hingeDef.LocalFrameA = b3.Transform{Q: up}
	hingeDef.LocalFrameB = b3.Transform{P: b3.Vec3{X: -0.5}, Q: up}
	hingeDef.EnableMotor = true
	hingeDef.MotorSpeed = 2
	hingeDef.MaxMotorTorque = 500
	hingeDef.EnableLimit = true
	hingeDef.UpperAngle = b3.Pi / 2
	hinge := b3.CreateRevoluteJoint(world, &hingeDef)

	for i := 1; i <= 60; i++ {
		world.Step(1.0/60, 4)
		if i%20 == 0 {
			fmt.Printf("%.0f degrees\n", hinge.GetAngle()*180/b3.Pi)
		}
	}
	// Output:
	// 23 degrees
	// 61 degrees
	// 90 degrees
}

// Break a rope when its load is too large. The joint does not break alone: read
// the events after each step, and destroy the joint.
// A cart drives on four wheels. Each wheel is a sphere.
func ExampleCreateWheelJoint() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	shapeDef := b3.DefaultShapeDef()
	groundDef := b3.DefaultBodyDef()
	groundDef.Position = b3.Vec3{Y: -1}
	ground := b3.CreateBody(world, &groundDef)
	b3.CreateHullShape(ground, &shapeDef, b3.MakeBoxHull(50, 1, 50))

	cartDef := b3.DefaultBodyDef()
	cartDef.Type = b3.DynamicBody
	cartDef.Position = b3.Vec3{Y: 0.8}
	cart := b3.CreateBody(world, &cartDef)
	b3.CreateHullShape(cart, &shapeDef, b3.MakeBoxHull(1, 0.2, 0.5))

	// The x axis of the joint is the suspension, so it must point up.
	up := b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), b3.Pi/2)
	for _, corner := range []b3.Vec3{{X: 1, Z: 1}, {X: 1, Z: -1}, {X: -1, Z: 1}, {X: -1, Z: -1}} {
		corner.Y = -0.4
		wheelDef := b3.DefaultBodyDef()
		wheelDef.Type = b3.DynamicBody
		wheelDef.Position = cartDef.Position.Add(corner)
		wheel := b3.CreateBody(world, &wheelDef)
		b3.CreateSphereShape(wheel, &shapeDef, &b3.Sphere{Radius: 0.4})

		jointDef := b3.DefaultWheelJointDef()
		jointDef.BodyIdA, jointDef.BodyIdB = cart, wheel
		jointDef.LocalFrameA = b3.Transform{P: corner, Q: up}
		jointDef.LocalFrameB.Q = up
		jointDef.SuspensionHertz = 4
		jointDef.EnableSpinMotor = true
		jointDef.SpinSpeed = -5
		jointDef.MaxSpinTorque = 200
		b3.CreateWheelJoint(world, &jointDef)
	}

	for range 120 {
		world.Step(1.0/60, 4)
	}
	fmt.Printf("%.1f meters\n", cart.GetPosition().X)
	// Output: 1.7 meters
}

// A motion lock joint keeps a ball on the plane of a 2D game.
func ExampleCreateMotionLockJoint() {
	worldDef := b3.DefaultWorldDef()
	worldDef.Gravity = b3.Vec3{}
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	planeDef := b3.DefaultBodyDef()
	plane := b3.CreateBody(world, &planeDef)

	ballDef := b3.DefaultBodyDef()
	ballDef.Type = b3.DynamicBody
	ballDef.LinearVelocity = b3.Vec3{X: 3, Z: 3}
	ball := b3.CreateBody(world, &ballDef)
	shapeDef := b3.DefaultShapeDef()
	b3.CreateSphereShape(ball, &shapeDef, &b3.Sphere{Radius: 0.5})

	lockDef := b3.DefaultMotionLockJointDef()
	lockDef.BodyIdA, lockDef.BodyIdB = plane, ball
	lockDef.LockLinearZ = true
	lockDef.LockAngularXY = true
	b3.CreateMotionLockJoint(world, &lockDef)

	for range 60 {
		world.Step(1.0/60, 4)
	}
	position := ball.GetPosition()
	fmt.Printf("x %.1f, z %.1f\n", position.X, position.Z)
	// Output: x 3.0, z 0.0
}

// A character walks on a flat ground. The pogo joint holds it above the ground,
// and the mover joint walks it.
func ExampleCreateMoverJoint() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	groundDef := b3.DefaultBodyDef()
	ground := b3.CreateBody(world, &groundDef)

	heroDef := b3.DefaultBodyDef()
	heroDef.Type = b3.DynamicBody
	heroDef.Position.Y = 1
	heroDef.FixedRotation = true
	hero := b3.CreateBody(world, &heroDef)
	shapeDef := b3.DefaultShapeDef()
	b3.CreateSphereShape(hero, &shapeDef, &b3.Sphere{Radius: 0.3})
	weight := 10 * hero.GetMassData().Mass

	pogoDef := b3.DefaultPogoJointDef()
	pogoDef.BodyIdA, pogoDef.BodyIdB = ground, hero
	pogoDef.RestLength = 1
	pogoDef.Hertz = 5
	pogoDef.DampingRatio = 1
	pogoDef.MaxTensionForce = weight
	pogoDef.MaxCompressionForce = 10 * weight
	b3.CreatePogoJoint(world, &pogoDef)

	moverDef := b3.DefaultMoverJointDef()
	moverDef.BodyIdA, moverDef.BodyIdB = ground, hero
	moverDef.LinearVelocity = b3.Vec3{X: 2}
	moverDef.MaxForce = 4 * weight
	b3.CreateMoverJoint(world, &moverDef)

	for range 60 {
		world.Step(1.0/60, 4)
	}
	position := hero.GetPosition()
	fmt.Printf("x %.1f, y %.1f\n", position.X, position.Y)
	// Output: x 2.0, y 1.0
}

// A car brakes on four tires. A game casts a ray down from each tire in each
// frame, and calls SetContact. On this flat ground one contact is enough.
func ExampleCreateTireJoint() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	groundDef := b3.DefaultBodyDef()
	ground := b3.CreateBody(world, &groundDef)

	carDef := b3.DefaultBodyDef()
	carDef.Type = b3.DynamicBody
	carDef.Position.Y = 0.6
	carDef.LinearVelocity.X = 10
	car := b3.CreateBody(world, &carDef)
	shapeDef := b3.DefaultShapeDef()
	b3.CreateHullShape(car, &shapeDef, b3.MakeBoxHull(2, 0.2, 1))

	// The x axis of frame B points up, and the z axis is the axle.
	up := b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), b3.Pi/2)
	var tires []b3.TireJointId
	for _, corner := range []b3.Vec3{{X: 1.5, Z: 1}, {X: 1.5, Z: -1}, {X: -1.5, Z: 1}, {X: -1.5, Z: -1}} {
		tireDef := b3.DefaultTireJointDef()
		tireDef.BodyIdA, tireDef.BodyIdB = ground, car
		tireDef.LocalFrameB = b3.Transform{P: corner, Q: up}
		tireDef.Radius = 0.4
		tireDef.MaxSuspensionLength, tireDef.RestLength = 0.3, 0.3
		tires = append(tires, b3.CreateTireJoint(world, &tireDef))
	}

	for frame := range 120 {
		if frame == 30 {
			for _, tire := range tires {
				tire.SetBrakeForce(10000)
			}
		}
		world.Step(1.0/60, 4)
	}
	fmt.Printf("%.1f meters, %.1f meters per second\n", car.GetPosition().X, car.GetLinearVelocity().Len())
	// Output: 11.1 meters, 0.0 meters per second
}

func ExampleWorldId_GetJointEvents() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	hookDef := b3.DefaultBodyDef()
	hook := b3.CreateBody(world, &hookDef)

	loadDef := b3.DefaultBodyDef()
	loadDef.Type = b3.DynamicBody
	loadDef.Position = b3.Vec3{Y: -2}
	load := b3.CreateBody(world, &loadDef)
	shapeDef := b3.DefaultShapeDef()
	b3.CreateHullShape(load, &shapeDef, b3.MakeBoxHull(0.5, 0.5, 0.5))

	ropeDef := b3.DefaultDistanceJointDef()
	ropeDef.BodyIdA, ropeDef.BodyIdB = hook, load
	ropeDef.Length = 2
	ropeDef.ForceThreshold = 5000 // the load weighs about 10000 N
	ropeDef.UserData = "rope"
	b3.CreateDistanceJoint(world, &ropeDef)

	for range 60 {
		world.Step(1.0/60, 4)
		for _, event := range world.GetJointEvents().JointEvents {
			fmt.Println("the", event.UserData, "breaks")
			b3.DestroyJoint(event.JointId, true)
		}
	}
	fmt.Println("the load falls:", load.GetPosition().Y < -4)
	// Output:
	// the rope breaks
	// the load falls: true
}

// Look for the ground below a point, for example to place a wheel or a foot.
func ExampleWorldId_CastRayClosest() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	b3.CreateHullShape(b3.CreateBody(world, &bodyDef), &shapeDef, b3.MakeBoxHull(10, 1, 10))

	// The ray starts 5 meters up and goes 8 meters down.
	result := world.CastRayClosest(b3.Pos{Y: 5}, b3.Vec3{Y: -8}, b3.DefaultQueryFilter())
	if result.Hit {
		fmt.Printf("ground at y %.1f, %.1f meters below\n", result.Point.Y, 8*result.Fraction)
	}
	// Output: ground at y 1.0, 4.0 meters below
}

// Find every body near a point, for example for the area of a spell.
func ExampleWorldId_OverlapShape() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	shapeDef := b3.DefaultShapeDef()
	for _, x := range []float32{0, 2, 4, 6} {
		bodyDef := b3.DefaultBodyDef()
		bodyDef.Position.X = x
		b3.CreateSphereShape(b3.CreateBody(world, &bodyDef), &shapeDef, &b3.Sphere{Radius: 0.5})
	}

	// A proxy with one point and a radius is a ball.
	ball := b3.ShapeProxy{Points: []b3.Vec3{{}}, Radius: 2}
	count := 0
	world.OverlapShape(b3.Pos{X: 5}, &ball, b3.DefaultQueryFilter(), func(shape b3.ShapeId) bool {
		count++
		return true
	})
	fmt.Println(count, "shapes")
	// Output: 2 shapes
}

// Walk a character without a body. Each frame finds the planes around its
// capsule, and slides along them. This one walks into a wall at an angle.
func ExampleSolvePlanes() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	wallDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	wallDef.Position.X = 2
	b3.CreateHullShape(b3.CreateBody(world, &wallDef), &shapeDef, b3.MakeBoxHull(0.5, 2, 10))

	capsule := b3.Capsule{Center1: b3.Vec3{Y: -0.5}, Center2: b3.Vec3{Y: 0.5}, Radius: 0.3}
	filter := b3.DefaultQueryFilter()
	var position b3.Pos
	velocity := b3.Vec3{X: 3, Z: 2}
	var planes []b3.CollisionPlane

	const timeStep = 1.0 / 60
	for range 60 {
		planes = planes[:0]
		world.CollideMover(position, &capsule, filter, func(shape b3.ShapeId, result b3.PlaneResult) bool {
			planes = append(planes, b3.CollisionPlane{Plane: result.Plane, PushLimit: math.MaxFloat32, ClipVelocity: true})
			return true
		})
		move := b3.SolvePlanes(velocity.Mul(timeStep), planes).Delta

		// The cast stops a fast character before it enters a wall.
		free := world.CastMover(position, &capsule, move, filter, nil)
		position = position.Add(move.Mul(free))
		velocity = b3.ClipVector(velocity, planes)
	}
	fmt.Printf("x %.1f, z %.1f\n", position.X, position.Z)
	fmt.Printf("velocity %.1f along the wall, %.1f into it\n", velocity.Z, velocity.X)
	// Output:
	// x 1.2, z 2.0
	// velocity 2.0 along the wall, 0.0 into it
}

// Throw a crate with an explosion next to it.
func ExampleWorldId_Explode() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	crate := b3.CreateBody(world, &bodyDef)
	shapeDef.Density = 100
	b3.CreateHullShape(crate, &shapeDef, b3.MakeCubeHull(0.5))

	explosion := b3.DefaultExplosionDef()
	explosion.Position.X = -2
	explosion.Radius = 3
	explosion.ImpulsePerArea = 400
	world.Explode(&explosion)

	fmt.Printf("%.1f m/s\n", crate.GetLinearVelocity().X)
	// Output: 4.0 m/s
}

// Open a door when a player comes near. A sensor watches the area in front of
// the door, and both shapes ask for sensor events.
func ExampleWorldId_GetSensorEvents() {
	worldDef := b3.DefaultWorldDef()
	worldDef.Gravity = b3.Vec3{}
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	areaDef, sensorDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	areaDef.Position.X = 5
	sensorDef.IsSensor = true
	sensorDef.EnableSensorEvents = true
	b3.CreateHullShape(b3.CreateBody(world, &areaDef), &sensorDef, b3.MakeCubeHull(1))

	playerDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	playerDef.Type = b3.DynamicBody
	playerDef.LinearVelocity.X = 5
	playerDef.Name = "player"
	shapeDef.EnableSensorEvents = true
	b3.CreateSphereShape(b3.CreateBody(world, &playerDef), &shapeDef, &b3.Sphere{Radius: 0.5})

	for range 120 {
		world.Step(1.0/60, 4)
		events := world.GetSensorEvents()
		for _, event := range events.BeginEvents {
			fmt.Println("open the door for the", event.VisitorShapeId.GetBody().GetName())
		}
		for range events.EndEvents {
			fmt.Println("close the door")
		}
	}
	// Output:
	// open the door for the player
	// close the door
}

// Raise an elevator with a crate on it. A kinematic body has no mass, so the
// crate cannot stop it.
func ExampleBodyId_SetTargetTransform() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.KinematicBody
	elevator := b3.CreateBody(world, &bodyDef)
	b3.CreateHullShape(elevator, &shapeDef, b3.MakeBoxHull(2, 0.5, 2))

	bodyDef.Type = b3.DynamicBody
	bodyDef.Position.Y = 1
	crate := b3.CreateBody(world, &bodyDef)
	b3.CreateHullShape(crate, &shapeDef, b3.MakeCubeHull(0.5))

	const timeStep = 1.0 / 60
	target := elevator.GetTransform()
	for range 120 {
		target.P.Y += 2 * timeStep
		elevator.SetTargetTransform(target, timeStep, true)
		world.Step(timeStep, 4)
	}
	fmt.Printf("elevator at %.1f m, crate at %.1f m\n", elevator.GetPosition().Y, crate.GetPosition().Y)
	// Output: elevator at 4.0 m, crate at 5.0 m
}

// Float a wooden crate. Its density is half the density of the water, so half
// of it stays below the surface.
func ExampleShapeId_ApplyBuoyancy() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	bodyDef.Position.Y = 2
	crate := b3.CreateBody(world, &bodyDef)
	shapeDef.Density = 500
	shape := b3.CreateHullShape(crate, &shapeDef, b3.MakeCubeHull(0.5))

	sea := b3.Water{
		Normal:      b3.Vec3{Y: 1},
		Density:     1000,
		LinearDrag:  3,
		AngularDrag: 3,
	}
	for range 600 {
		shape.ApplyBuoyancy(&sea, true)
		world.Step(1.0/60, 4)
	}
	fmt.Printf("the center is %.1f m from the surface\n", b3.AbsFloat(crate.GetPosition().Y))
	// Output: the center is 0.0 m from the surface
}

// Freeze a crate in the air, and let it fall later.
func ExampleBodyId_Disable() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	crate := b3.CreateBody(world, &bodyDef)
	b3.CreateHullShape(crate, &shapeDef, b3.MakeCubeHull(0.5))

	fall := func() float32 {
		start := crate.GetPosition().Y
		for range 60 {
			world.Step(1.0/60, 4)
		}
		return start - crate.GetPosition().Y
	}
	crate.Disable()
	fmt.Printf("disabled: falls %.0f m\n", fall())
	crate.Enable()
	fmt.Printf("enabled: falls %.0f m\n", fall())
	// Output:
	// disabled: falls 0 m
	// enabled: falls 5 m
}

// Find the height of a ramp with a ray. The mesh is two triangles with their
// front up.
func ExampleCreateMesh() {
	ramp, err := b3.CreateMesh(&b3.MeshDef{
		Vertices: []b3.Vec3{
			{X: 0, Y: 0, Z: 0},
			{X: 0, Y: 0, Z: 4},
			{X: 4, Y: 2, Z: 4},
			{X: 4, Y: 2, Z: 0},
		},
		Indices:       []int32{0, 1, 2, 2, 3, 0},
		IdentifyEdges: true,
	})
	if err != nil {
		fmt.Println(err)
		return
	}

	mesh := b3.Mesh{Data: ramp, Scale: b3.Vec3{X: 1, Y: 1, Z: 1}}
	hit := b3.RayCastMesh(&mesh, &b3.RayCastInput{
		Origin:      b3.Vec3{X: 2, Y: 10, Z: 2},
		Translation: b3.Vec3{Y: -20},
		MaxFraction: 1,
	})
	fmt.Printf("hit %t at a height of %.1f m\n", hit.Hit, hit.Point.Y)
	// Output: hit true at a height of 1.0 m
}

// Use a mesh as the ground of a level. Each triangle has a material, and the
// events tell which one a body hits.
func ExampleCreateMeshShape() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	// The left square is grass, and the right one is stone.
	const grass, stone = 1, 2
	mesh, err := b3.CreateMesh(&b3.MeshDef{
		Vertices: []b3.Vec3{
			{X: -4, Z: -2}, {X: -4, Z: 2}, {X: 0, Z: 2}, {X: 0, Z: -2},
			{X: 4, Z: 2}, {X: 4, Z: -2},
		},
		Indices:         []int32{0, 1, 2, 2, 3, 0, 3, 2, 4, 4, 5, 3},
		MaterialIndices: []uint8{0, 0, 1, 1},
		IdentifyEdges:   true,
	})
	if err != nil {
		fmt.Println(err)
		return
	}
	groundDef := b3.DefaultBodyDef()
	meshDef := b3.DefaultShapeDef()
	meshDef.Materials = []b3.SurfaceMaterial{b3.DefaultSurfaceMaterial(), b3.DefaultSurfaceMaterial()}
	meshDef.Materials[0].UserMaterialId = grass
	meshDef.Materials[1].UserMaterialId = stone
	b3.CreateMeshShape(b3.CreateBody(world, &groundDef), &meshDef, mesh, b3.Vec3{X: 1, Y: 1, Z: 1})

	ballDef := b3.DefaultBodyDef()
	ballDef.Type = b3.DynamicBody
	ballDef.Position = b3.Vec3{X: 2, Y: 3}
	ball := b3.CreateBody(world, &ballDef)
	ballShapeDef := b3.DefaultShapeDef()
	ballShapeDef.EnableHitEvents = true
	b3.CreateSphereShape(ball, &ballShapeDef, &b3.Sphere{Radius: 0.5})

	for range 120 {
		world.Step(1.0/60, 4)
		for _, hit := range world.GetContactEvents().HitEvents {
			fmt.Printf("the ball hits stone: %t\n", hit.UserMaterialIdA == stone)
		}
	}
	fmt.Printf("the ball rests at a height of %.1f m\n", ball.GetPosition().Y)
	// Output:
	// the ball hits stone: true
	// the ball rests at a height of 0.5 m
}

// Make a terrain from a grid of heights. One cell is a hole, so a ball falls
// through it.
func ExampleCreateHeightFieldShape() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	// Four points along x and three along z make three by two cells.
	terrain, err := b3.CreateHeightField(&b3.HeightFieldDef{
		Heights: []float32{
			0, 0, 0, 2,
			0, 0, 0, 2,
			0, 0, 0, 2,
		},
		MaterialIndices: []uint8{
			b3.HeightFieldHole, 0, 0,
			0, 0, 0,
		},
		Scale:  b3.Vec3{X: 4, Y: 1, Z: 4},
		CountX: 4,
		CountZ: 3,
	})
	if err != nil {
		fmt.Println(err)
		return
	}
	fmt.Printf("the hill is %.1f m high\n", terrain.Point(3, 1).Y)

	groundDef, terrainDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	b3.CreateHeightFieldShape(b3.CreateBody(world, &groundDef), &terrainDef, terrain)

	ballDef, ballShapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	ballDef.Type = b3.DynamicBody
	var balls []b3.BodyId
	for _, position := range []b3.Vec3{{X: 6, Y: 1, Z: 6}, {X: 2, Y: 1, Z: 2}} {
		ballDef.Position = position
		ball := b3.CreateBody(world, &ballDef)
		b3.CreateSphereShape(ball, &ballShapeDef, &b3.Sphere{Radius: 0.5})
		balls = append(balls, ball)
	}

	for range 60 {
		world.Step(1.0/60, 4)
	}
	fmt.Printf("the first ball rests at a height of %.1f m\n", balls[0].GetPosition().Y)
	fmt.Printf("the second ball is below the ground: %t\n", balls[1].GetPosition().Y < -1)
	// Output:
	// the hill is 2.0 m high
	// the first ball rests at a height of 0.5 m
	// the second ball is below the ground: true
}

func ExampleCreateBakedCompoundShape() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	// A stair with three steps. Each step is one child.
	step, stone := b3.MakeBoxHull(1, 0.25, 2), b3.DefaultSurfaceMaterial()
	var def b3.CompoundDef
	for i := range 3 {
		position := b3.Vec3{X: 2 * float32(i), Y: 0.5 * float32(i)}
		def.Hulls = append(def.Hulls, b3.CompoundHullDef{
			Hull:      step,
			Transform: b3.Transform{P: position, Q: b3.QuatIdentity()},
			Material:  stone,
		})
	}
	stair, err := b3.CreateCompound(&def)
	if err != nil {
		fmt.Println(err)
		return
	}
	groundDef, stairDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	b3.CreateBakedCompoundShape(b3.CreateBody(world, &groundDef), &stairDef, stair)

	// Look down on the last step.
	hit := world.CastRayClosest(b3.Vec3{X: 4, Y: 10}, b3.Vec3{Y: -20}, b3.DefaultQueryFilter())
	fmt.Printf("the ray hits child %d at a height of %.1f m\n", hit.ChildIndex, hit.Point.Y)
	// Output: the ray hits child 2 at a height of 1.2 m
}

func ExampleWorldId_Draw() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	groundDef, ballDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultBodyDef(), b3.DefaultShapeDef()
	b3.CreateHullShape(b3.CreateBody(world, &groundDef), &shapeDef, b3.MakeBoxHull(10, 1, 10))
	ballDef.Type, ballDef.Position = b3.DynamicBody, b3.Vec3{Y: 5}
	b3.CreateSphereShape(b3.CreateBody(world, &ballDef), &shapeDef, &b3.Sphere{Radius: 0.5})

	// A renderer would draw the shape here.
	draw := b3.DefaultDebugDraw()
	draw.DrawShapes = true
	draw.DrawShape = func(shape b3.ShapeId, _ any, transform b3.WorldTransform, color b3.HexColor) {
		red, green, blue := color.RGB()
		if shape.GetType() == b3.SphereShape {
			fmt.Printf("a ball at a height of %.1f m, color %d %d %d\n", transform.P.Y, red, green, blue)
		}
	}
	world.Draw(&draw)
	// Output: a ball at a height of 5.0 m, color 210 180 140
}
