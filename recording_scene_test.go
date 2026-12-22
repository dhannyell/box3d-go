package b3

// recordGoldenScene makes at least one call for every record. It is the twin of
// tools/recordgolden/scene.inl: change both files together.
func recordGoldenScene(world WorldId) {
	overlap := func(ShapeId) bool { return true }
	cast := func(hit CastHit) float32 { return hit.Fraction }
	planes := func(ShapeId, PlaneResult) bool { return true }

	var bodyDef BodyDef
	plain := DefaultShapeDef()
	var shapeDef ShapeDef
	ball := Sphere{Radius: 0.5}
	pill := Capsule{Center1: Vec3{Y: -0.25}, Center2: Vec3{Y: 0.5}, Radius: 0.375}

	// Bodies and shapes with every field set
	bodyDef = DefaultBodyDef()
	bodyDef.Type = StaticBody
	bodyDef.Position = Vec3{-5.0, 6.0, 0.0}
	bodyDef.Rotation = Quat{V: Vec3{0, 0.6, 0}, S: 0.8}
	bodyDef.LinearVelocity = Vec3{0.609375, 0.71875, 0.828125}
	bodyDef.AngularVelocity = Vec3{0.9375, 1.046875, 1.15625}
	bodyDef.LinearDamping = 1.265625
	bodyDef.AngularDamping = 1.375
	bodyDef.GravityScale = 1.484375
	bodyDef.SleepThreshold = 1.59375
	bodyDef.SafetyFactor = 1.703125
	bodyDef.Name = "name 0"
	bodyDef.FixedRotation = false
	bodyDef.EnableSleep = true
	bodyDef.IsAwake = false
	bodyDef.IsBullet = true
	bodyDef.IsEnabled = false
	bodyDef.AllowFastRotation = true
	bodyDef.EnableContactRecycling = false
	full0 := CreateBody(world, &bodyDef)
	bodyDef = DefaultBodyDef()
	bodyDef.Type = KinematicBody
	bodyDef.Position = Vec3{-10.0, 6.0, 0.0}
	bodyDef.Rotation = Quat{V: Vec3{0, 0.6, 0}, S: 0.8}
	bodyDef.LinearVelocity = Vec3{1.8125, 1.921875, 0.515625}
	bodyDef.AngularVelocity = Vec3{0.625, 0.734375, 0.84375}
	bodyDef.LinearDamping = 0.953125
	bodyDef.AngularDamping = 1.0625
	bodyDef.GravityScale = 1.171875
	bodyDef.SleepThreshold = 1.28125
	bodyDef.SafetyFactor = 1.390625
	bodyDef.Name = "name 1"
	bodyDef.FixedRotation = false
	bodyDef.EnableSleep = false
	bodyDef.IsAwake = true
	bodyDef.IsBullet = true
	bodyDef.IsEnabled = false
	bodyDef.AllowFastRotation = false
	bodyDef.EnableContactRecycling = true
	full1 := CreateBody(world, &bodyDef)
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{-15.0, 6.0, 0.0}
	bodyDef.Rotation = Quat{V: Vec3{0, 0.6, 0}, S: 0.8}
	bodyDef.LinearVelocity = Vec3{1.5, 1.609375, 1.71875}
	bodyDef.AngularVelocity = Vec3{1.828125, 1.9375, 0.53125}
	bodyDef.LinearDamping = 0.640625
	bodyDef.AngularDamping = 0.75
	bodyDef.GravityScale = 0.859375
	bodyDef.SleepThreshold = 0.96875
	bodyDef.SafetyFactor = 1.078125
	bodyDef.Name = "name 2"
	bodyDef.FixedRotation = false
	bodyDef.EnableSleep = false
	bodyDef.IsAwake = false
	bodyDef.IsBullet = false
	bodyDef.IsEnabled = true
	bodyDef.AllowFastRotation = true
	bodyDef.EnableContactRecycling = true
	full2 := CreateBody(world, &bodyDef)
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{-20.0, 6.0, 0.0}
	bodyDef.Rotation = Quat{V: Vec3{0, 0.6, 0}, S: 0.8}
	bodyDef.LinearVelocity = Vec3{1.1875, 1.296875, 1.40625}
	bodyDef.AngularVelocity = Vec3{1.515625, 1.625, 1.734375}
	bodyDef.LinearDamping = 1.84375
	bodyDef.AngularDamping = 1.953125
	bodyDef.GravityScale = 0.546875
	bodyDef.SleepThreshold = 0.65625
	bodyDef.SafetyFactor = 0.765625
	bodyDef.Name = "name 3"
	bodyDef.FixedRotation = true
	bodyDef.EnableSleep = true
	bodyDef.IsAwake = true
	bodyDef.IsBullet = true
	bodyDef.IsEnabled = true
	bodyDef.AllowFastRotation = true
	bodyDef.EnableContactRecycling = true
	full3 := CreateBody(world, &bodyDef)
	shapeDef = DefaultShapeDef()
	shapeDef.Name = "name 0"
	shapeDef.Density = 0.875
	shapeDef.ExplosionScale = 0.984375
	shapeDef.EnableCustomFiltering = false
	shapeDef.IsSensor = true
	shapeDef.EnableSensorEvents = false
	shapeDef.EnableContactEvents = true
	shapeDef.EnableHitEvents = false
	shapeDef.EnablePreSolveEvents = true
	shapeDef.InvokeContactCreation = false
	shapeDef.UpdateBodyMass = true
	shapeDef.EnableSpeculativeContact = false
	shapeDef.BaseMaterial.Friction = 1.09375
	shapeDef.BaseMaterial.Restitution = 0.25
	shapeDef.BaseMaterial.RollingResistance = 0.125
	shapeDef.BaseMaterial.TangentVelocity = Vec3{1.203125, 0.0, 1.3125}
	shapeDef.BaseMaterial.UserMaterialId = 77
	shapeDef.BaseMaterial.CustomColor = 0x123450
	shapeDef.Filter = Filter{CategoryBits: 1, MaskBits: 0xFFFFFFFFFF, GroupIndex: 0}
	CreateCapsuleShape(full0, &shapeDef, &pill)
	shapeDef = DefaultShapeDef()
	shapeDef.Name = "name 1"
	shapeDef.Density = 1.421875
	shapeDef.ExplosionScale = 1.53125
	shapeDef.EnableCustomFiltering = false
	shapeDef.IsSensor = false
	shapeDef.EnableSensorEvents = true
	shapeDef.EnableContactEvents = true
	shapeDef.EnableHitEvents = false
	shapeDef.EnablePreSolveEvents = false
	shapeDef.InvokeContactCreation = true
	shapeDef.UpdateBodyMass = true
	shapeDef.EnableSpeculativeContact = false
	shapeDef.BaseMaterial.Friction = 1.640625
	shapeDef.BaseMaterial.Restitution = 0.25
	shapeDef.BaseMaterial.RollingResistance = 0.125
	shapeDef.BaseMaterial.TangentVelocity = Vec3{1.75, 0.0, 1.859375}
	shapeDef.BaseMaterial.UserMaterialId = 78
	shapeDef.BaseMaterial.CustomColor = 0x123451
	shapeDef.Filter = Filter{CategoryBits: 2, MaskBits: 0xFFFFFFFFFF, GroupIndex: -1}
	CreateSphereShape(full1, &shapeDef, &ball)
	shapeDef = DefaultShapeDef()
	shapeDef.Name = "name 2"
	shapeDef.Density = 1.96875
	shapeDef.ExplosionScale = 0.5625
	shapeDef.EnableCustomFiltering = false
	shapeDef.IsSensor = false
	shapeDef.EnableSensorEvents = false
	shapeDef.EnableContactEvents = false
	shapeDef.EnableHitEvents = true
	shapeDef.EnablePreSolveEvents = true
	shapeDef.InvokeContactCreation = true
	shapeDef.UpdateBodyMass = true
	shapeDef.EnableSpeculativeContact = false
	shapeDef.BaseMaterial.Friction = 0.671875
	shapeDef.BaseMaterial.Restitution = 0.25
	shapeDef.BaseMaterial.RollingResistance = 0.125
	shapeDef.BaseMaterial.TangentVelocity = Vec3{0.78125, 0.0, 0.890625}
	shapeDef.BaseMaterial.UserMaterialId = 79
	shapeDef.BaseMaterial.CustomColor = 0x123452
	shapeDef.Filter = Filter{CategoryBits: 4, MaskBits: 0xFFFFFFFFFF, GroupIndex: -2}
	CreateCapsuleShape(full2, &shapeDef, &pill)
	shapeDef = DefaultShapeDef()
	shapeDef.Name = "name 3"
	shapeDef.Density = 1.0
	shapeDef.ExplosionScale = 1.109375
	shapeDef.EnableCustomFiltering = true
	shapeDef.IsSensor = true
	shapeDef.EnableSensorEvents = true
	shapeDef.EnableContactEvents = true
	shapeDef.EnableHitEvents = true
	shapeDef.EnablePreSolveEvents = true
	shapeDef.InvokeContactCreation = true
	shapeDef.UpdateBodyMass = true
	shapeDef.EnableSpeculativeContact = true
	shapeDef.BaseMaterial.Friction = 1.21875
	shapeDef.BaseMaterial.Restitution = 0.25
	shapeDef.BaseMaterial.RollingResistance = 0.125
	shapeDef.BaseMaterial.TangentVelocity = Vec3{1.328125, 0.0, 1.4375}
	shapeDef.BaseMaterial.UserMaterialId = 80
	shapeDef.BaseMaterial.CustomColor = 0x123453
	shapeDef.Filter = Filter{CategoryBits: 8, MaskBits: 0xFFFFFFFFFF, GroupIndex: -3}
	CreateSphereShape(full3, &shapeDef, &ball)

	// Shared geometry
	bodyDef = DefaultBodyDef()
	bodyDef.Position = Vec3{0.0, 0.0, 0.0}
	ground := CreateBody(world, &bodyDef)
	box := MakeBoxHull(1, 0.5, 0.75)
	mesh := must(CreateGridMesh(6, 6, 2, 2, true))
	otherMesh := must(CreateGridMesh(4, 4, 3, 2, true))
	heights := must(CreateGridHeightField(6, 5, Vec3{1, 1, 2}, false))
	materials := []SurfaceMaterial{DefaultSurfaceMaterial(), DefaultSurfaceMaterial()}
	materials[1].Friction = 0.25
	shapeDef = DefaultShapeDef()
	shapeDef.Materials = materials

	meshShape := CreateMeshShape(ground, &shapeDef, mesh, Vec3{1, 1, -1.5})
	bodyDef = DefaultBodyDef()
	bodyDef.Position = Vec3{30.0, 0.0, 0.0}
	hills := CreateBody(world, &bodyDef)
	CreateHeightFieldShape(hills, &plain, heights)
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{0.0, 4.0, 0.0}
	crate := CreateBody(world, &bodyDef)
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{3.0, 4.0, 0.0}
	crate2 := CreateBody(world, &bodyDef)
	crateShape := CreateHullShape(crate, &plain, box)
	CreateHullShape(crate2, &plain, box)
	must(CreateTransformedHullShape(crate2, &plain, box, Transform{P: Vec3{0.0, 1.0, 0.0}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}, Vec3{1, 2, 1}))

	// Parallel joints
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{40.0, 4.0, 0.0}
	parallelA := CreateBody(world, &bodyDef)
	CreateSphereShape(parallelA, &plain, &ball)
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{41.5, 4.0, 0.0}
	parallelB := CreateBody(world, &bodyDef)
	CreateSphereShape(parallelB, &plain, &ball)
	parallelDef0 := DefaultParallelJointDef()
	parallelDef0.BodyIdA = parallelA
	parallelDef0.BodyIdB = parallelB
	parallelDef0.LocalFrameA = Transform{P: Vec3{0.609375, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	parallelDef0.LocalFrameB = Transform{P: Vec3{0.71875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	parallelDef0.ForceThreshold = 0.828125
	parallelDef0.TorqueThreshold = 0.9375
	parallelDef0.ConstraintHertz = 1.046875
	parallelDef0.ConstraintDampingRatio = 1.15625
	parallelDef0.CollideConnected = false
	parallelDef0.Hertz = 1.265625
	parallelDef0.DampingRatio = 1.375
	parallelDef0.MaxTorque = 1.484375
	parallelJoint0 := CreateParallelJoint(world, &parallelDef0)
	parallelDef1 := DefaultParallelJointDef()
	parallelDef1.BodyIdA = parallelA
	parallelDef1.BodyIdB = parallelB
	parallelDef1.LocalFrameA = Transform{P: Vec3{1.953125, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	parallelDef1.LocalFrameB = Transform{P: Vec3{0.546875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	parallelDef1.ForceThreshold = 0.65625
	parallelDef1.TorqueThreshold = 0.765625
	parallelDef1.ConstraintHertz = 0.875
	parallelDef1.ConstraintDampingRatio = 0.984375
	parallelDef1.CollideConnected = true
	parallelDef1.Hertz = 1.09375
	parallelDef1.DampingRatio = 1.203125
	parallelDef1.MaxTorque = 1.3125
	CreateParallelJoint(world, &parallelDef1)
	parallelJoint0.SetSpringHertz(1.421875)
	parallelJoint0.SetSpringDampingRatio(1.53125)
	parallelJoint0.SetMaxTorque(1.640625)

	// Distance joints
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{45.0, 4.0, 0.0}
	distanceA := CreateBody(world, &bodyDef)
	CreateSphereShape(distanceA, &plain, &ball)
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{46.5, 4.0, 0.0}
	distanceB := CreateBody(world, &bodyDef)
	CreateSphereShape(distanceB, &plain, &ball)
	distanceDef0 := DefaultDistanceJointDef()
	distanceDef0.BodyIdA = distanceA
	distanceDef0.BodyIdB = distanceB
	distanceDef0.LocalFrameA = Transform{P: Vec3{0.609375, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	distanceDef0.LocalFrameB = Transform{P: Vec3{0.71875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	distanceDef0.ForceThreshold = 0.828125
	distanceDef0.TorqueThreshold = 0.9375
	distanceDef0.ConstraintHertz = 1.046875
	distanceDef0.ConstraintDampingRatio = 1.15625
	distanceDef0.CollideConnected = false
	distanceDef0.Length = 1.265625
	distanceDef0.EnableSpring = false
	distanceDef0.LowerSpringForce = -0.25
	distanceDef0.UpperSpringForce = 0.5
	distanceDef0.Hertz = 1.375
	distanceDef0.DampingRatio = 1.484375
	distanceDef0.EnableLimit = true
	distanceDef0.MinLength = 0.5
	distanceDef0.MaxLength = 3.0
	distanceDef0.EnableMotor = false
	distanceDef0.MaxMotorForce = 1.59375
	distanceDef0.MotorSpeed = 1.703125
	distanceJoint0 := CreateDistanceJoint(world, &distanceDef0)
	distanceDef1 := DefaultDistanceJointDef()
	distanceDef1.BodyIdA = distanceA
	distanceDef1.BodyIdB = distanceB
	distanceDef1.LocalFrameA = Transform{P: Vec3{1.953125, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	distanceDef1.LocalFrameB = Transform{P: Vec3{0.546875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	distanceDef1.ForceThreshold = 0.65625
	distanceDef1.TorqueThreshold = 0.765625
	distanceDef1.ConstraintHertz = 0.875
	distanceDef1.ConstraintDampingRatio = 0.984375
	distanceDef1.CollideConnected = true
	distanceDef1.Length = 1.09375
	distanceDef1.EnableSpring = false
	distanceDef1.LowerSpringForce = -0.25
	distanceDef1.UpperSpringForce = 0.5
	distanceDef1.Hertz = 1.203125
	distanceDef1.DampingRatio = 1.3125
	distanceDef1.EnableLimit = false
	distanceDef1.MinLength = 0.5
	distanceDef1.MaxLength = 3.0
	distanceDef1.EnableMotor = true
	distanceDef1.MaxMotorForce = 1.421875
	distanceDef1.MotorSpeed = 1.53125
	CreateDistanceJoint(world, &distanceDef1)
	distanceJoint0.SetLength(1.640625)
	distanceJoint0.EnableSpring(false)
	distanceJoint0.EnableSpring(true)
	distanceJoint0.SetSpringForceRange(1.75, 2.0)
	distanceJoint0.SetSpringHertz(1.96875)
	distanceJoint0.SetSpringDampingRatio(0.5625)
	distanceJoint0.EnableLimit(false)
	distanceJoint0.EnableLimit(true)
	distanceJoint0.SetLengthRange(0.671875, 0.921875)
	distanceJoint0.EnableMotor(false)
	distanceJoint0.EnableMotor(true)
	distanceJoint0.SetMotorSpeed(0.890625)
	distanceJoint0.SetMaxMotorForce(1.0)

	// Filter joints
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{50.0, 4.0, 0.0}
	filterA := CreateBody(world, &bodyDef)
	CreateSphereShape(filterA, &plain, &ball)
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{51.5, 4.0, 0.0}
	filterB := CreateBody(world, &bodyDef)
	CreateSphereShape(filterB, &plain, &ball)
	filterDef0 := DefaultFilterJointDef()
	filterDef0.BodyIdA = filterA
	filterDef0.BodyIdB = filterB
	filterDef0.LocalFrameA = Transform{P: Vec3{0.609375, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	filterDef0.LocalFrameB = Transform{P: Vec3{0.71875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	filterDef0.ForceThreshold = 0.828125
	filterDef0.TorqueThreshold = 0.9375
	filterDef0.ConstraintHertz = 1.046875
	filterDef0.ConstraintDampingRatio = 1.15625
	filterDef0.CollideConnected = false
	CreateFilterJoint(world, &filterDef0)
	filterDef1 := DefaultFilterJointDef()
	filterDef1.BodyIdA = filterA
	filterDef1.BodyIdB = filterB
	filterDef1.LocalFrameA = Transform{P: Vec3{1.953125, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	filterDef1.LocalFrameB = Transform{P: Vec3{0.546875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	filterDef1.ForceThreshold = 0.65625
	filterDef1.TorqueThreshold = 0.765625
	filterDef1.ConstraintHertz = 0.875
	filterDef1.ConstraintDampingRatio = 0.984375
	filterDef1.CollideConnected = true
	CreateFilterJoint(world, &filterDef1)

	// Motor joints
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{55.0, 4.0, 0.0}
	motorA := CreateBody(world, &bodyDef)
	CreateSphereShape(motorA, &plain, &ball)
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{56.5, 4.0, 0.0}
	motorB := CreateBody(world, &bodyDef)
	CreateSphereShape(motorB, &plain, &ball)
	motorDef0 := DefaultMotorJointDef()
	motorDef0.BodyIdA = motorA
	motorDef0.BodyIdB = motorB
	motorDef0.LocalFrameA = Transform{P: Vec3{0.609375, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	motorDef0.LocalFrameB = Transform{P: Vec3{0.71875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	motorDef0.ForceThreshold = 0.828125
	motorDef0.TorqueThreshold = 0.9375
	motorDef0.ConstraintHertz = 1.046875
	motorDef0.ConstraintDampingRatio = 1.15625
	motorDef0.CollideConnected = false
	motorDef0.LinearVelocity = Vec3{1.265625, 1.375, 1.484375}
	motorDef0.MaxVelocityForce = 1.59375
	motorDef0.AngularVelocity = Vec3{1.703125, 1.8125, 1.921875}
	motorDef0.MaxVelocityTorque = 0.515625
	motorDef0.LinearHertz = 0.625
	motorDef0.LinearDampingRatio = 0.734375
	motorDef0.MaxSpringForce = 0.84375
	motorDef0.AngularHertz = 0.953125
	motorDef0.AngularDampingRatio = 1.0625
	motorDef0.MaxSpringTorque = 1.171875
	motorJoint0 := CreateMotorJoint(world, &motorDef0)
	motorDef1 := DefaultMotorJointDef()
	motorDef1.BodyIdA = motorA
	motorDef1.BodyIdB = motorB
	motorDef1.LocalFrameA = Transform{P: Vec3{1.953125, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	motorDef1.LocalFrameB = Transform{P: Vec3{0.546875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	motorDef1.ForceThreshold = 0.65625
	motorDef1.TorqueThreshold = 0.765625
	motorDef1.ConstraintHertz = 0.875
	motorDef1.ConstraintDampingRatio = 0.984375
	motorDef1.CollideConnected = true
	motorDef1.LinearVelocity = Vec3{1.09375, 1.203125, 1.3125}
	motorDef1.MaxVelocityForce = 1.421875
	motorDef1.AngularVelocity = Vec3{1.53125, 1.640625, 1.75}
	motorDef1.MaxVelocityTorque = 1.859375
	motorDef1.LinearHertz = 1.96875
	motorDef1.LinearDampingRatio = 0.5625
	motorDef1.MaxSpringForce = 0.671875
	motorDef1.AngularHertz = 0.78125
	motorDef1.AngularDampingRatio = 0.890625
	motorDef1.MaxSpringTorque = 1.0
	CreateMotorJoint(world, &motorDef1)
	motorJoint0.SetLinearVelocity(Vec3{1.109375, 1.21875, 1.328125})
	motorJoint0.SetAngularVelocity(Vec3{1.4375, 1.546875, 1.65625})
	motorJoint0.SetMaxVelocityForce(1.765625)
	motorJoint0.SetMaxVelocityTorque(1.875)
	motorJoint0.SetLinearHertz(1.984375)
	motorJoint0.SetLinearDampingRatio(0.578125)
	motorJoint0.SetAngularHertz(0.6875)
	motorJoint0.SetAngularDampingRatio(0.796875)
	motorJoint0.SetMaxSpringForce(0.90625)
	motorJoint0.SetMaxSpringTorque(1.015625)

	// Prismatic joints
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{60.0, 4.0, 0.0}
	prismaticA := CreateBody(world, &bodyDef)
	CreateSphereShape(prismaticA, &plain, &ball)
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{61.5, 4.0, 0.0}
	prismaticB := CreateBody(world, &bodyDef)
	CreateSphereShape(prismaticB, &plain, &ball)
	prismaticDef0 := DefaultPrismaticJointDef()
	prismaticDef0.BodyIdA = prismaticA
	prismaticDef0.BodyIdB = prismaticB
	prismaticDef0.LocalFrameA = Transform{P: Vec3{0.609375, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	prismaticDef0.LocalFrameB = Transform{P: Vec3{0.71875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	prismaticDef0.ForceThreshold = 0.828125
	prismaticDef0.TorqueThreshold = 0.9375
	prismaticDef0.ConstraintHertz = 1.046875
	prismaticDef0.ConstraintDampingRatio = 1.15625
	prismaticDef0.CollideConnected = false
	prismaticDef0.EnableSpring = false
	prismaticDef0.Hertz = 1.265625
	prismaticDef0.DampingRatio = 1.375
	prismaticDef0.TargetTranslation = 1.484375
	prismaticDef0.EnableLimit = true
	prismaticDef0.LowerTranslation = -0.25
	prismaticDef0.UpperTranslation = 0.5
	prismaticDef0.EnableMotor = false
	prismaticDef0.MaxMotorForce = 1.59375
	prismaticDef0.MotorSpeed = 1.703125
	prismaticJoint0 := CreatePrismaticJoint(world, &prismaticDef0)
	prismaticDef1 := DefaultPrismaticJointDef()
	prismaticDef1.BodyIdA = prismaticA
	prismaticDef1.BodyIdB = prismaticB
	prismaticDef1.LocalFrameA = Transform{P: Vec3{1.953125, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	prismaticDef1.LocalFrameB = Transform{P: Vec3{0.546875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	prismaticDef1.ForceThreshold = 0.65625
	prismaticDef1.TorqueThreshold = 0.765625
	prismaticDef1.ConstraintHertz = 0.875
	prismaticDef1.ConstraintDampingRatio = 0.984375
	prismaticDef1.CollideConnected = true
	prismaticDef1.EnableSpring = false
	prismaticDef1.Hertz = 1.09375
	prismaticDef1.DampingRatio = 1.203125
	prismaticDef1.TargetTranslation = 1.3125
	prismaticDef1.EnableLimit = false
	prismaticDef1.LowerTranslation = -0.25
	prismaticDef1.UpperTranslation = 0.5
	prismaticDef1.EnableMotor = true
	prismaticDef1.MaxMotorForce = 1.421875
	prismaticDef1.MotorSpeed = 1.53125
	CreatePrismaticJoint(world, &prismaticDef1)
	prismaticJoint0.EnableSpring(false)
	prismaticJoint0.EnableSpring(true)
	prismaticJoint0.SetSpringHertz(1.640625)
	prismaticJoint0.SetSpringDampingRatio(1.75)
	prismaticJoint0.SetTargetTranslation(1.859375)
	prismaticJoint0.EnableLimit(false)
	prismaticJoint0.EnableLimit(true)
	prismaticJoint0.SetLimits(-0.75, 1.25)
	prismaticJoint0.EnableMotor(false)
	prismaticJoint0.EnableMotor(true)
	prismaticJoint0.SetMotorSpeed(1.96875)
	prismaticJoint0.SetMaxMotorForce(0.5625)

	// Revolute joints
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{65.0, 4.0, 0.0}
	revoluteA := CreateBody(world, &bodyDef)
	CreateSphereShape(revoluteA, &plain, &ball)
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{66.5, 4.0, 0.0}
	revoluteB := CreateBody(world, &bodyDef)
	CreateSphereShape(revoluteB, &plain, &ball)
	revoluteDef0 := DefaultRevoluteJointDef()
	revoluteDef0.BodyIdA = revoluteA
	revoluteDef0.BodyIdB = revoluteB
	revoluteDef0.LocalFrameA = Transform{P: Vec3{0.609375, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	revoluteDef0.LocalFrameB = Transform{P: Vec3{0.71875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	revoluteDef0.ForceThreshold = 0.828125
	revoluteDef0.TorqueThreshold = 0.9375
	revoluteDef0.ConstraintHertz = 1.046875
	revoluteDef0.ConstraintDampingRatio = 1.15625
	revoluteDef0.CollideConnected = false
	revoluteDef0.TargetAngle = 1.265625
	revoluteDef0.EnableSpring = false
	revoluteDef0.Hertz = 1.375
	revoluteDef0.DampingRatio = 1.484375
	revoluteDef0.MaxSpringTorque = 1.59375
	revoluteDef0.EnableLimit = true
	revoluteDef0.LowerAngle = -0.25
	revoluteDef0.UpperAngle = 0.5
	revoluteDef0.EnableMotor = false
	revoluteDef0.MaxMotorTorque = 1.703125
	revoluteDef0.MotorSpeed = 1.8125
	revoluteJoint0 := CreateRevoluteJoint(world, &revoluteDef0)
	revoluteDef1 := DefaultRevoluteJointDef()
	revoluteDef1.BodyIdA = revoluteA
	revoluteDef1.BodyIdB = revoluteB
	revoluteDef1.LocalFrameA = Transform{P: Vec3{1.953125, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	revoluteDef1.LocalFrameB = Transform{P: Vec3{0.546875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	revoluteDef1.ForceThreshold = 0.65625
	revoluteDef1.TorqueThreshold = 0.765625
	revoluteDef1.ConstraintHertz = 0.875
	revoluteDef1.ConstraintDampingRatio = 0.984375
	revoluteDef1.CollideConnected = true
	revoluteDef1.TargetAngle = 1.09375
	revoluteDef1.EnableSpring = false
	revoluteDef1.Hertz = 1.203125
	revoluteDef1.DampingRatio = 1.3125
	revoluteDef1.MaxSpringTorque = 1.421875
	revoluteDef1.EnableLimit = false
	revoluteDef1.LowerAngle = -0.25
	revoluteDef1.UpperAngle = 0.5
	revoluteDef1.EnableMotor = true
	revoluteDef1.MaxMotorTorque = 1.53125
	revoluteDef1.MotorSpeed = 1.640625
	CreateRevoluteJoint(world, &revoluteDef1)
	revoluteJoint0.EnableSpring(false)
	revoluteJoint0.EnableSpring(true)
	revoluteJoint0.SetSpringHertz(1.75)
	revoluteJoint0.SetSpringDampingRatio(1.859375)
	revoluteJoint0.SetTargetAngle(1.96875)
	revoluteJoint0.EnableLimit(false)
	revoluteJoint0.EnableLimit(true)
	revoluteJoint0.SetLimits(-0.75, 1.25)
	revoluteJoint0.EnableMotor(false)
	revoluteJoint0.EnableMotor(true)
	revoluteJoint0.SetMotorSpeed(0.5625)
	revoluteJoint0.SetMaxMotorTorque(0.671875)
	revoluteJoint0.SetMaxSpringTorque(0.78125)

	// Spherical joints
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{70.0, 4.0, 0.0}
	sphericalA := CreateBody(world, &bodyDef)
	CreateSphereShape(sphericalA, &plain, &ball)
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{71.5, 4.0, 0.0}
	sphericalB := CreateBody(world, &bodyDef)
	CreateSphereShape(sphericalB, &plain, &ball)
	sphericalDef0 := DefaultSphericalJointDef()
	sphericalDef0.BodyIdA = sphericalA
	sphericalDef0.BodyIdB = sphericalB
	sphericalDef0.LocalFrameA = Transform{P: Vec3{0.609375, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	sphericalDef0.LocalFrameB = Transform{P: Vec3{0.71875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	sphericalDef0.ForceThreshold = 0.828125
	sphericalDef0.TorqueThreshold = 0.9375
	sphericalDef0.ConstraintHertz = 1.046875
	sphericalDef0.ConstraintDampingRatio = 1.15625
	sphericalDef0.CollideConnected = false
	sphericalDef0.EnableSpring = false
	sphericalDef0.Hertz = 1.265625
	sphericalDef0.DampingRatio = 1.375
	sphericalDef0.TargetRotation = Quat{V: Vec3{0, 0.6, 0}, S: 0.8}
	sphericalDef0.EnableConeLimit = true
	sphericalDef0.ConeAngle = 1.484375
	sphericalDef0.EnableTwistLimit = false
	sphericalDef0.LowerTwistAngle = -0.25
	sphericalDef0.UpperTwistAngle = 0.5
	sphericalDef0.EnableMotor = true
	sphericalDef0.MaxMotorTorque = 1.59375
	sphericalDef0.MotorVelocity = Vec3{1.703125, 1.8125, 1.921875}
	sphericalJoint0 := CreateSphericalJoint(world, &sphericalDef0)
	sphericalDef1 := DefaultSphericalJointDef()
	sphericalDef1.BodyIdA = sphericalA
	sphericalDef1.BodyIdB = sphericalB
	sphericalDef1.LocalFrameA = Transform{P: Vec3{1.953125, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	sphericalDef1.LocalFrameB = Transform{P: Vec3{0.546875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	sphericalDef1.ForceThreshold = 0.65625
	sphericalDef1.TorqueThreshold = 0.765625
	sphericalDef1.ConstraintHertz = 0.875
	sphericalDef1.ConstraintDampingRatio = 0.984375
	sphericalDef1.CollideConnected = true
	sphericalDef1.EnableSpring = false
	sphericalDef1.Hertz = 1.09375
	sphericalDef1.DampingRatio = 1.203125
	sphericalDef1.TargetRotation = Quat{V: Vec3{0, 0.6, 0}, S: 0.8}
	sphericalDef1.EnableConeLimit = false
	sphericalDef1.ConeAngle = 1.3125
	sphericalDef1.EnableTwistLimit = true
	sphericalDef1.LowerTwistAngle = -0.25
	sphericalDef1.UpperTwistAngle = 0.5
	sphericalDef1.EnableMotor = true
	sphericalDef1.MaxMotorTorque = 1.421875
	sphericalDef1.MotorVelocity = Vec3{1.53125, 1.640625, 1.75}
	CreateSphericalJoint(world, &sphericalDef1)
	sphericalJoint0.EnableConeLimit(false)
	sphericalJoint0.EnableConeLimit(true)
	sphericalJoint0.SetConeLimit(1.25)
	sphericalJoint0.EnableTwistLimit(false)
	sphericalJoint0.EnableTwistLimit(true)
	sphericalJoint0.SetTwistLimits(-0.75, 1.25)
	sphericalJoint0.EnableSpring(false)
	sphericalJoint0.EnableSpring(true)
	sphericalJoint0.SetSpringHertz(1.859375)
	sphericalJoint0.SetSpringDampingRatio(1.96875)
	sphericalJoint0.SetTargetRotation(Quat{V: Vec3{0, 0.6, 0}, S: 0.8})
	sphericalJoint0.EnableMotor(false)
	sphericalJoint0.EnableMotor(true)
	sphericalJoint0.SetMotorVelocity(Vec3{0.5625, 0.671875, 0.78125})
	sphericalJoint0.SetMaxMotorTorque(0.890625)

	// Weld joints
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{75.0, 4.0, 0.0}
	weldA := CreateBody(world, &bodyDef)
	CreateSphereShape(weldA, &plain, &ball)
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{76.5, 4.0, 0.0}
	weldB := CreateBody(world, &bodyDef)
	CreateSphereShape(weldB, &plain, &ball)
	weldDef0 := DefaultWeldJointDef()
	weldDef0.BodyIdA = weldA
	weldDef0.BodyIdB = weldB
	weldDef0.LocalFrameA = Transform{P: Vec3{0.609375, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	weldDef0.LocalFrameB = Transform{P: Vec3{0.71875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	weldDef0.ForceThreshold = 0.828125
	weldDef0.TorqueThreshold = 0.9375
	weldDef0.ConstraintHertz = 1.046875
	weldDef0.ConstraintDampingRatio = 1.15625
	weldDef0.CollideConnected = false
	weldDef0.LinearHertz = 1.265625
	weldDef0.AngularHertz = 1.375
	weldDef0.LinearDampingRatio = 1.484375
	weldDef0.AngularDampingRatio = 1.59375
	weldJoint0 := CreateWeldJoint(world, &weldDef0)
	weldDef1 := DefaultWeldJointDef()
	weldDef1.BodyIdA = weldA
	weldDef1.BodyIdB = weldB
	weldDef1.LocalFrameA = Transform{P: Vec3{1.953125, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	weldDef1.LocalFrameB = Transform{P: Vec3{0.546875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	weldDef1.ForceThreshold = 0.65625
	weldDef1.TorqueThreshold = 0.765625
	weldDef1.ConstraintHertz = 0.875
	weldDef1.ConstraintDampingRatio = 0.984375
	weldDef1.CollideConnected = true
	weldDef1.LinearHertz = 1.09375
	weldDef1.AngularHertz = 1.203125
	weldDef1.LinearDampingRatio = 1.3125
	weldDef1.AngularDampingRatio = 1.421875
	weldJoint1 := CreateWeldJoint(world, &weldDef1)
	weldJoint0.SetLinearHertz(1.53125)
	weldJoint0.SetLinearDampingRatio(1.640625)
	weldJoint0.SetAngularHertz(1.75)
	weldJoint0.SetAngularDampingRatio(1.859375)

	// Wheel joints
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{80.0, 4.0, 0.0}
	wheelA := CreateBody(world, &bodyDef)
	CreateSphereShape(wheelA, &plain, &ball)
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{81.5, 4.0, 0.0}
	wheelB := CreateBody(world, &bodyDef)
	CreateSphereShape(wheelB, &plain, &ball)
	wheelDef0 := DefaultWheelJointDef()
	wheelDef0.BodyIdA = wheelA
	wheelDef0.BodyIdB = wheelB
	wheelDef0.LocalFrameA = Transform{P: Vec3{0.609375, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	wheelDef0.LocalFrameB = Transform{P: Vec3{0.71875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	wheelDef0.ForceThreshold = 0.828125
	wheelDef0.TorqueThreshold = 0.9375
	wheelDef0.ConstraintHertz = 1.046875
	wheelDef0.ConstraintDampingRatio = 1.15625
	wheelDef0.CollideConnected = false
	wheelDef0.EnableSuspensionSpring = false
	wheelDef0.SuspensionHertz = 1.265625
	wheelDef0.SuspensionDampingRatio = 1.375
	wheelDef0.EnableSuspensionLimit = true
	wheelDef0.LowerSuspensionLimit = -0.25
	wheelDef0.UpperSuspensionLimit = 0.5
	wheelDef0.EnableSpinMotor = false
	wheelDef0.MaxSpinTorque = 1.484375
	wheelDef0.SpinSpeed = 1.59375
	wheelDef0.EnableSteering = true
	wheelDef0.SteeringHertz = 1.703125
	wheelDef0.SteeringDampingRatio = 1.8125
	wheelDef0.TargetSteeringAngle = 1.921875
	wheelDef0.MaxSteeringTorque = 0.515625
	wheelDef0.EnableSteeringLimit = false
	wheelDef0.LowerSteeringLimit = -0.25
	wheelDef0.UpperSteeringLimit = 0.5
	wheelJoint0 := CreateWheelJoint(world, &wheelDef0)
	wheelDef1 := DefaultWheelJointDef()
	wheelDef1.BodyIdA = wheelA
	wheelDef1.BodyIdB = wheelB
	wheelDef1.LocalFrameA = Transform{P: Vec3{1.953125, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	wheelDef1.LocalFrameB = Transform{P: Vec3{0.546875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	wheelDef1.ForceThreshold = 0.65625
	wheelDef1.TorqueThreshold = 0.765625
	wheelDef1.ConstraintHertz = 0.875
	wheelDef1.ConstraintDampingRatio = 0.984375
	wheelDef1.CollideConnected = true
	wheelDef1.EnableSuspensionSpring = false
	wheelDef1.SuspensionHertz = 1.09375
	wheelDef1.SuspensionDampingRatio = 1.203125
	wheelDef1.EnableSuspensionLimit = false
	wheelDef1.LowerSuspensionLimit = -0.25
	wheelDef1.UpperSuspensionLimit = 0.5
	wheelDef1.EnableSpinMotor = true
	wheelDef1.MaxSpinTorque = 1.3125
	wheelDef1.SpinSpeed = 1.421875
	wheelDef1.EnableSteering = true
	wheelDef1.SteeringHertz = 1.53125
	wheelDef1.SteeringDampingRatio = 1.640625
	wheelDef1.TargetSteeringAngle = 1.75
	wheelDef1.MaxSteeringTorque = 1.859375
	wheelDef1.EnableSteeringLimit = false
	wheelDef1.LowerSteeringLimit = -0.25
	wheelDef1.UpperSteeringLimit = 0.5
	CreateWheelJoint(world, &wheelDef1)
	wheelJoint0.EnableSuspension(false)
	wheelJoint0.EnableSuspension(true)
	wheelJoint0.SetSuspensionHertz(1.96875)
	wheelJoint0.SetSuspensionDampingRatio(0.5625)
	wheelJoint0.EnableSuspensionLimit(false)
	wheelJoint0.EnableSuspensionLimit(true)
	wheelJoint0.SetSuspensionLimits(-0.75, 1.25)
	wheelJoint0.EnableSpinMotor(false)
	wheelJoint0.EnableSpinMotor(true)
	wheelJoint0.SetSpinMotorSpeed(0.671875)
	wheelJoint0.SetMaxSpinTorque(0.78125)
	wheelJoint0.EnableSteering(false)
	wheelJoint0.EnableSteering(true)
	wheelJoint0.SetSteeringHertz(0.890625)
	wheelJoint0.SetSteeringDampingRatio(1.0)
	wheelJoint0.SetMaxSteeringTorque(1.109375)
	wheelJoint0.EnableSteeringLimit(false)
	wheelJoint0.EnableSteeringLimit(true)
	wheelJoint0.SetSteeringLimits(-0.75, 1.25)
	wheelJoint0.SetTargetSteeringAngle(1.21875)

	// Mover joints
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{85.0, 4.0, 0.0}
	moverA := CreateBody(world, &bodyDef)
	CreateSphereShape(moverA, &plain, &ball)
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{86.5, 4.0, 0.0}
	moverB := CreateBody(world, &bodyDef)
	CreateSphereShape(moverB, &plain, &ball)
	moverDef0 := DefaultMoverJointDef()
	moverDef0.BodyIdA = moverA
	moverDef0.BodyIdB = moverB
	moverDef0.LocalFrameA = Transform{P: Vec3{0.609375, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	moverDef0.LocalFrameB = Transform{P: Vec3{0.71875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	moverDef0.ForceThreshold = 0.828125
	moverDef0.TorqueThreshold = 0.9375
	moverDef0.ConstraintHertz = 1.046875
	moverDef0.ConstraintDampingRatio = 1.15625
	moverDef0.CollideConnected = false
	moverDef0.LinearVelocity = Vec3{1.265625, 1.375, 1.484375}
	moverDef0.MaxForce = 1.59375
	moverJoint0 := CreateMoverJoint(world, &moverDef0)
	moverDef1 := DefaultMoverJointDef()
	moverDef1.BodyIdA = moverA
	moverDef1.BodyIdB = moverB
	moverDef1.LocalFrameA = Transform{P: Vec3{1.953125, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	moverDef1.LocalFrameB = Transform{P: Vec3{0.546875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	moverDef1.ForceThreshold = 0.65625
	moverDef1.TorqueThreshold = 0.765625
	moverDef1.ConstraintHertz = 0.875
	moverDef1.ConstraintDampingRatio = 0.984375
	moverDef1.CollideConnected = true
	moverDef1.LinearVelocity = Vec3{1.09375, 1.203125, 1.3125}
	moverDef1.MaxForce = 1.421875
	CreateMoverJoint(world, &moverDef1)
	moverJoint0.SetLinearVelocity(Vec3{1.53125, 1.640625, 1.75})
	moverJoint0.SetMaxVelocityForce(1.859375)

	// Pogo joints
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{90.0, 4.0, 0.0}
	pogoA := CreateBody(world, &bodyDef)
	CreateSphereShape(pogoA, &plain, &ball)
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{91.5, 4.0, 0.0}
	pogoB := CreateBody(world, &bodyDef)
	CreateSphereShape(pogoB, &plain, &ball)
	pogoDef0 := DefaultPogoJointDef()
	pogoDef0.BodyIdA = pogoA
	pogoDef0.BodyIdB = pogoB
	pogoDef0.LocalFrameA = Transform{P: Vec3{0.609375, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	pogoDef0.LocalFrameB = Transform{P: Vec3{0.71875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	pogoDef0.ForceThreshold = 0.828125
	pogoDef0.TorqueThreshold = 0.9375
	pogoDef0.ConstraintHertz = 1.046875
	pogoDef0.ConstraintDampingRatio = 1.15625
	pogoDef0.CollideConnected = false
	pogoDef0.Normal = Vec3{0.0, 1.0, 0.0}
	pogoDef0.Hertz = 1.265625
	pogoDef0.DampingRatio = 1.375
	pogoDef0.RestLength = 1.484375
	pogoDef0.MaxTensionForce = 1.59375
	pogoDef0.MaxCompressionForce = 1.703125
	pogoDef0.Impulse = 1.8125
	pogoDef0.Velocity = 1.921875
	pogoJoint0 := CreatePogoJoint(world, &pogoDef0)
	pogoDef1 := DefaultPogoJointDef()
	pogoDef1.BodyIdA = pogoA
	pogoDef1.BodyIdB = pogoB
	pogoDef1.LocalFrameA = Transform{P: Vec3{1.953125, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	pogoDef1.LocalFrameB = Transform{P: Vec3{0.546875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	pogoDef1.ForceThreshold = 0.65625
	pogoDef1.TorqueThreshold = 0.765625
	pogoDef1.ConstraintHertz = 0.875
	pogoDef1.ConstraintDampingRatio = 0.984375
	pogoDef1.CollideConnected = true
	pogoDef1.Normal = Vec3{0.0, 1.0, 0.0}
	pogoDef1.Hertz = 1.09375
	pogoDef1.DampingRatio = 1.203125
	pogoDef1.RestLength = 1.3125
	pogoDef1.MaxTensionForce = 1.421875
	pogoDef1.MaxCompressionForce = 1.53125
	pogoDef1.Impulse = 1.640625
	pogoDef1.Velocity = 1.75
	CreatePogoJoint(world, &pogoDef1)
	pogoJoint0.SetRestLength(1.859375)
	pogoJoint0.SetSpringHertz(1.96875)
	pogoJoint0.SetSpringDampingRatio(0.5625)
	pogoJoint0.SetMaxTensionForce(0.671875)
	pogoJoint0.SetMaxCompressionForce(0.78125)
	pogoJoint0.SetNormal(Vec3{1.0, 0.0, 0.0})

	// MotionLock joints
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{95.0, 4.0, 0.0}
	motionLockA := CreateBody(world, &bodyDef)
	CreateSphereShape(motionLockA, &plain, &ball)
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{96.5, 4.0, 0.0}
	motionLockB := CreateBody(world, &bodyDef)
	CreateSphereShape(motionLockB, &plain, &ball)
	motionLockDef0 := DefaultMotionLockJointDef()
	motionLockDef0.BodyIdA = motionLockA
	motionLockDef0.BodyIdB = motionLockB
	motionLockDef0.LocalFrameA = Transform{P: Vec3{0.609375, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	motionLockDef0.LocalFrameB = Transform{P: Vec3{0.71875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	motionLockDef0.ForceThreshold = 0.828125
	motionLockDef0.TorqueThreshold = 0.9375
	motionLockDef0.ConstraintHertz = 1.046875
	motionLockDef0.ConstraintDampingRatio = 1.15625
	motionLockDef0.CollideConnected = false
	motionLockDef0.LockLinearX = false
	motionLockDef0.LockLinearY = true
	motionLockDef0.LockLinearZ = false
	motionLockDef0.LockAngularXY = true
	motionLockJoint0 := CreateMotionLockJoint(world, &motionLockDef0)
	motionLockDef1 := DefaultMotionLockJointDef()
	motionLockDef1.BodyIdA = motionLockA
	motionLockDef1.BodyIdB = motionLockB
	motionLockDef1.LocalFrameA = Transform{P: Vec3{1.953125, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	motionLockDef1.LocalFrameB = Transform{P: Vec3{0.546875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	motionLockDef1.ForceThreshold = 0.65625
	motionLockDef1.TorqueThreshold = 0.765625
	motionLockDef1.ConstraintHertz = 0.875
	motionLockDef1.ConstraintDampingRatio = 0.984375
	motionLockDef1.CollideConnected = true
	motionLockDef1.LockLinearX = false
	motionLockDef1.LockLinearY = false
	motionLockDef1.LockLinearZ = true
	motionLockDef1.LockAngularXY = true
	CreateMotionLockJoint(world, &motionLockDef1)
	motionLockJoint0.EnableLinearLock(2, false)
	motionLockJoint0.EnableLinearLock(2, true)
	motionLockJoint0.EnableAngularLock(false)
	motionLockJoint0.EnableAngularLock(true)

	// Tire joints
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{100.0, 4.0, 0.0}
	tireA := CreateBody(world, &bodyDef)
	CreateSphereShape(tireA, &plain, &ball)
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{101.5, 4.0, 0.0}
	tireB := CreateBody(world, &bodyDef)
	CreateSphereShape(tireB, &plain, &ball)
	tireDef0 := DefaultTireJointDef()
	tireDef0.BodyIdA = tireA
	tireDef0.BodyIdB = tireB
	tireDef0.LocalFrameA = Transform{P: Vec3{0.609375, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	tireDef0.LocalFrameB = Transform{P: Vec3{0.71875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	tireDef0.ForceThreshold = 0.828125
	tireDef0.TorqueThreshold = 0.9375
	tireDef0.ConstraintHertz = 1.046875
	tireDef0.ConstraintDampingRatio = 1.15625
	tireDef0.CollideConnected = false
	tireDef0.Normal = Vec3{0.0, 1.0, 0.0}
	tireDef0.Radius = 0.75
	tireDef0.HalfWidth = 0.25
	tireDef0.MaxSuspensionLength = 1.265625
	tireDef0.RestLength = 1.375
	tireDef0.SuspensionHertz = 1.484375
	tireDef0.SuspensionDampingRatio = 1.59375
	tireDef0.BumpDampingRatio = 1.703125
	tireDef0.MaxSuspensionForce = 1.8125
	tireDef0.BumpStopHertz = 1.921875
	tireDef0.BumpStopDampingRatio = 0.515625
	tireDef0.LateralFriction = 0.625
	tireDef0.RollingFriction = 0.734375
	tireDef0.RollingResistance = 0.84375
	tireDef0.BrakeForce = 3.0
	tireDef0.TireForceHeight = 0.953125
	tireDef0.SuspensionImpulse = 1.0625
	tireDef0.StopImpulse = 1.171875
	tireDef0.LateralImpulse = 1.28125
	tireDef0.RollingImpulse = 1.390625
	tireJoint0 := CreateTireJoint(world, &tireDef0)
	tireDef1 := DefaultTireJointDef()
	tireDef1.BodyIdA = tireA
	tireDef1.BodyIdB = tireB
	tireDef1.LocalFrameA = Transform{P: Vec3{1.953125, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	tireDef1.LocalFrameB = Transform{P: Vec3{0.546875, 0.25, 0.5}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}
	tireDef1.ForceThreshold = 0.65625
	tireDef1.TorqueThreshold = 0.765625
	tireDef1.ConstraintHertz = 0.875
	tireDef1.ConstraintDampingRatio = 0.984375
	tireDef1.CollideConnected = true
	tireDef1.Normal = Vec3{0.0, 1.0, 0.0}
	tireDef1.Radius = 0.75
	tireDef1.HalfWidth = 0.25
	tireDef1.MaxSuspensionLength = 1.09375
	tireDef1.RestLength = 1.203125
	tireDef1.SuspensionHertz = 1.3125
	tireDef1.SuspensionDampingRatio = 1.421875
	tireDef1.BumpDampingRatio = 1.53125
	tireDef1.MaxSuspensionForce = 1.640625
	tireDef1.BumpStopHertz = 1.75
	tireDef1.BumpStopDampingRatio = 1.859375
	tireDef1.LateralFriction = 1.96875
	tireDef1.RollingFriction = 0.5625
	tireDef1.RollingResistance = 0.671875
	tireDef1.BrakeForce = 3.0
	tireDef1.TireForceHeight = 0.78125
	tireDef1.SuspensionImpulse = 0.890625
	tireDef1.StopImpulse = 1.0
	tireDef1.LateralImpulse = 1.109375
	tireDef1.RollingImpulse = 1.21875
	CreateTireJoint(world, &tireDef1)
	tireJoint0.SetContact(Vec3{1.328125, 1.4375, 1.546875}, Vec3{1.0, 0.0, 0.0})
	tireJoint0.SetBrakeForce(1.65625)

	// Settings of a joint, a body, a shape and the world
	weldJoint0.SetLocalFrameA(Transform{P: Vec3{1.765625, 1.875, 1.984375}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}})
	weldJoint0.SetLocalFrameB(Transform{P: Vec3{0.578125, 0.6875, 0.796875}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}})
	weldJoint0.SetCollideConnected(false)
	weldJoint0.SetCollideConnected(true)
	weldJoint0.WakeBodies()
	weldJoint0.SetConstraintTuning(0.90625, 1.15625)
	weldJoint0.SetForceThreshold(1.125)
	weldJoint0.SetTorqueThreshold(1.234375)
	bodyDef = DefaultBodyDef()
	bodyDef.Type = DynamicBody
	bodyDef.Position = Vec3{-30.0, 4.0, 0.0}
	busy := CreateBody(world, &bodyDef)
	sphereShape := CreateSphereShape(busy, &plain, &ball)
	capsuleShape := CreateCapsuleShape(busy, &plain, &pill)
	world.Step(1.0/60, 4)
	mass := busy.GetMassData()
	mass.Mass = 3
	busy.SetTransform(Vec3{1.34375, 1.453125, 1.5625}, Quat{V: Vec3{0, 0.6, 0}, S: 0.8})
	busy.SetLinearVelocity(Vec3{1.671875, 1.78125, 1.890625})
	busy.SetType(KinematicBody)
	busy.SetName("renamed")
	busy.SetAngularVelocity(Vec3{2.0, 0.59375, 0.703125})
	busy.SetTargetTransform(Transform{P: Vec3{0.8125, 0.921875, 1.03125}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}, 1.140625, false)
	busy.SetTargetTransform(Transform{P: Vec3{1.25, 1.359375, 1.46875}, Q: Quat{V: Vec3{0, 0.6, 0}, S: 0.8}}, 1.578125, true)
	busy.ApplyForce(Vec3{1.6875, 1.796875, 1.90625}, Vec3{0.5, 0.609375, 0.71875}, false)
	busy.ApplyForce(Vec3{0.828125, 0.9375, 1.046875}, Vec3{1.15625, 1.265625, 1.375}, true)
	busy.ApplyForceToCenter(Vec3{1.484375, 1.59375, 1.703125}, false)
	busy.ApplyForceToCenter(Vec3{1.8125, 1.921875, 0.515625}, true)
	busy.ApplyTorque(Vec3{0.625, 0.734375, 0.84375}, false)
	busy.ApplyTorque(Vec3{0.953125, 1.0625, 1.171875}, true)
	busy.ApplyLinearImpulse(Vec3{1.28125, 1.390625, 1.5}, Vec3{1.609375, 1.71875, 1.828125}, false)
	busy.ApplyLinearImpulse(Vec3{1.9375, 0.53125, 0.640625}, Vec3{0.75, 0.859375, 0.96875}, true)
	busy.ApplyLinearImpulseToCenter(Vec3{1.078125, 1.1875, 1.296875}, false)
	busy.ApplyLinearImpulseToCenter(Vec3{1.40625, 1.515625, 1.625}, true)
	busy.ApplyAngularImpulse(Vec3{1.734375, 1.84375, 1.953125}, false)
	busy.ApplyAngularImpulse(Vec3{0.546875, 0.65625, 0.765625}, true)
	busy.SetMassData(mass)
	busy.ApplyMassFromShapes()
	busy.SetLinearDamping(0.875)
	busy.SetAngularDamping(0.984375)
	busy.SetGravityScale(1.09375)
	busy.SetAwake(false)
	busy.SetAwake(true)
	busy.EnableSleep(false)
	busy.EnableSleep(true)
	busy.SetSleepThreshold(1.203125)
	busy.Disable()
	busy.Enable()
	busy.SetFixedRotation(false)
	busy.SetFixedRotation(true)
	busy.SetBullet(false)
	busy.SetBullet(true)
	busy.EnableContactRecycling(false)
	busy.EnableContactRecycling(true)
	busy.EnableHitEvents(false)
	busy.EnableHitEvents(true)
	busy.AllowFastRotation(false)
	busy.AllowFastRotation(true)
	busy.SetSafetyFactor(1.3125)
	busy.SetType(DynamicBody)
	materials[0].RollingResistance = 0.5
	sphereShape.SetDensity(1.421875, false)
	sphereShape.SetDensity(1.53125, true)
	sphereShape.SetFriction(1.640625)
	sphereShape.SetRestitution(1.75)
	sphereShape.SetSurfaceMaterial(materials[0])
	sphereShape.SetFilter(Filter{CategoryBits: 4, MaskBits: 0xFF, GroupIndex: -3}, true)
	sphereShape.SetFilter(Filter{CategoryBits: 4, MaskBits: 0xFF, GroupIndex: -3}, true)
	sphereShape.EnableSensorEvents(false)
	sphereShape.EnableSensorEvents(true)
	sphereShape.EnableContactEvents(false)
	sphereShape.EnableContactEvents(true)
	sphereShape.EnablePreSolveEvents(false)
	sphereShape.EnablePreSolveEvents(true)
	sphereShape.EnableHitEvents(false)
	sphereShape.EnableHitEvents(true)
	sphereShape.SetSphere(&Sphere{Center: Vec3{Y: 1}, Radius: 0.25})
	sphereShape.ApplyWind(Vec3{1.859375, 1.96875, 0.5625}, 0.671875, 0.921875, false)
	sphereShape.ApplyWind(Vec3{0.890625, 1.0, 1.109375}, 1.21875, 1.46875, true)
	sphereShape.SetName("renamed")
	capsuleShape.SetCapsule(&Capsule{Center2: Vec3{Y: 1}, Radius: 0.25})
	meshShape.SetMeshMaterial(materials[0], 1)
	otherBox := MakeBoxHull(0.75, 0.5, 1)
	crateShape.SetHull(otherBox)
	meshShape.SetMesh(otherMesh, Vec3{1, 1, 1})
	crateShape.ApplyBuoyancy(&Water{Normal: Vec3{0.0, 1.0, 0.0}, Position: Vec3{0.0, 5.0, 0.0}, Density: 2, Velocity: Vec3{1.4375, 0.0, 1.546875}, LinearDrag: 0.5, AngularDrag: 0.75}, true)
	world.EnableSleeping(false)
	world.EnableSleeping(true)
	world.EnableContinuous(false)
	world.EnableContinuous(true)
	world.SetRestitutionThreshold(1.65625)
	world.SetHitEventThreshold(1.765625)
	world.SetGravity(Vec3{0.0, -9.0, 0.5})
	world.SetContactTuning(1.875, 2.125, 2.375)
	world.SetContactRecycleDistance(0.6875)
	world.SetMaximumLinearSpeed(0.796875)
	world.EnableWarmStarting(false)
	world.EnableWarmStarting(true)
	world.SetRestitutionIterations(3)
	world.EnableRestitutionPropagation(true)
	world.SetIsotropicInertiaTolerance(0.90625)
	explosion := ExplosionDef{MaskBits: 0xFFFF, Position: Vec3{1.0, 3.0, 0.0}, Radius: 4, Falloff: 2, ImpulsePerArea: 3}
	world.Explode(&explosion)

	// A compound without hulls or meshes, because the port numbers those first
	part := CompoundSphereDef{Sphere: ball, Material: DefaultSurfaceMaterial()}
	compoundDef := CompoundDef{Spheres: []CompoundSphereDef{part}}
	compound := must(CreateCompound(&compoundDef))
	CreateBakedCompoundShape(hills, &plain, compound)

	// Steps and queries
	for range 20 {

		world.Step(1.0/60, 4)
	}
	filter := DefaultQueryFilter()
	proxy := ShapeProxy{Points: []Vec3{{}}, Radius: 1.5}
	world.OverlapAABB(AABB{LowerBound: Vec3{-4, -1, -4}, UpperBound: Vec3{4, 6, 4}}, filter, overlap)
	world.OverlapShape(Vec3{0.25, 1.0, 0.25}, &proxy, filter, overlap)
	world.CastRay(Vec3{0.25, 8.0, 0.25}, Vec3{0.5, -12.0, 0.25}, filter, cast)
	world.CastRayClosest(Vec3{0.25, 8.0, 0.25}, Vec3{0.5, -12.0, 0.25}, filter)
	world.CastShape(Vec3{0.25, 8.0, 0.25}, &proxy, Vec3{0.5, -12.0, 0.25}, filter, cast)
	world.CastMover(Vec3{0.25, 8.0, 0.25}, &pill, Vec3{0.5, -12.0, 0.25}, filter, nil)
	world.CollideMover(Vec3{0.25, 0.25, 0.25}, &pill, filter, planes)
	filter.Name = "ray"
	world.OverlapAABB(AABB{LowerBound: Vec3{-4, -1, -4}, UpperBound: Vec3{4, 6, 4}}, filter, overlap)
	world.OverlapShape(Vec3{0.25, 2.0, 0.25}, &proxy, filter, overlap)
	world.CastRay(Vec3{0.25, 8.0, 0.25}, Vec3{0.5, -12.0, 0.25}, filter, cast)
	world.CastRayClosest(Vec3{0.25, 8.0, 0.25}, Vec3{0.5, -12.0, 0.25}, filter)
	world.CastShape(Vec3{0.25, 8.0, 0.25}, &proxy, Vec3{0.5, -12.0, 0.25}, filter, cast)
	world.CastMover(Vec3{0.25, 8.0, 0.25}, &pill, Vec3{0.5, -12.0, 0.25}, filter, overlap)
	world.CollideMover(Vec3{0.25, 0.5, 0.25}, &pill, filter, planes)
	filter.Name = "mover"
	filter.Id = 42
	world.OverlapAABB(AABB{LowerBound: Vec3{-4, -1, -4}, UpperBound: Vec3{4, 6, 4}}, filter, overlap)
	world.OverlapShape(Vec3{0.25, 3.0, 0.25}, &proxy, filter, overlap)
	world.CastRay(Vec3{0.25, 8.0, 0.25}, Vec3{0.5, -12.0, 0.25}, filter, cast)
	world.CastRayClosest(Vec3{0.25, 8.0, 0.25}, Vec3{0.5, -12.0, 0.25}, filter)
	world.CastShape(Vec3{0.25, 8.0, 0.25}, &proxy, Vec3{0.5, -12.0, 0.25}, filter, cast)
	world.CastMover(Vec3{0.25, 8.0, 0.25}, &pill, Vec3{0.5, -12.0, 0.25}, filter, overlap)
	world.CollideMover(Vec3{0.25, 2.5, 0.25}, &pill, filter, planes)

	// The end
	DestroyShape(capsuleShape, true)
	DestroyJoint(weldJoint1.JointId, true)
	DestroyBody(crate2)
	world.Step(1.0/60, 4)
}

func must[T any](value T, err error) T {
	if err != nil {
		panic(err)
	}
	return value
}
