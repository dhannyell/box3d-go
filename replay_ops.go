package b3

import "slices"

// call repeats the call of one record. A record of a newer version has no case,
// and the player skips it.
func (p *Player) call(op recordOp) {
	switch op {
	case opDestroyWorld:
		p.atEnd = true
	case opWorldEnableSleeping:
		call2(p, WorldId.EnableSleeping)
	case opWorldEnableContinuous:
		call2(p, WorldId.EnableContinuous)
	case opWorldSetRestitutionThreshold:
		call2(p, WorldId.SetRestitutionThreshold)
	case opWorldSetHitEventThreshold:
		call2(p, WorldId.SetHitEventThreshold)
	case opWorldSetGravity:
		call2(p, WorldId.SetGravity)
	case opWorldExplode:
		changeTo(p, WorldId.Explode)
	case opWorldSetContactTuning:
		call4(p, WorldId.SetContactTuning)
	case opWorldSetContactRecycleDistance:
		call2(p, WorldId.SetContactRecycleDistance)
	case opWorldSetMaximumLinearSpeed:
		call2(p, WorldId.SetMaximumLinearSpeed)
	case opWorldEnableWarmStarting:
		call2(p, WorldId.EnableWarmStarting)
	case opWorldSetRestitutionIterations:
		call2(p, WorldId.SetRestitutionIterations)
	case opWorldEnableRestitutionPropagation:
		call2(p, WorldId.EnableRestitutionPropagation)
	case opCreateBody:
		p.createBody()
	case opDestroyBody:
		p.destroyBody()
	case opBodySetTransform:
		call3(p, BodyId.SetTransform)
	case opBodySetLinearVelocity:
		call2(p, BodyId.SetLinearVelocity)
	case opBodySetType:
		call2(p, BodyId.SetType)
	case opBodySetName:
		call2(p, BodyId.SetName)
	case opBodySetAngularVelocity:
		call2(p, BodyId.SetAngularVelocity)
	case opBodySetTargetTransform:
		call4(p, BodyId.SetTargetTransform)
	case opBodyApplyForce:
		call4(p, BodyId.ApplyForce)
	case opBodyApplyForceToCenter:
		call3(p, BodyId.ApplyForceToCenter)
	case opBodyApplyTorque:
		call3(p, BodyId.ApplyTorque)
	case opBodyApplyLinearImpulse:
		call4(p, BodyId.ApplyLinearImpulse)
	case opBodyApplyLinearImpulseToCenter:
		call3(p, BodyId.ApplyLinearImpulseToCenter)
	case opBodyApplyAngularImpulse:
		call3(p, BodyId.ApplyAngularImpulse)
	case opBodySetMassData:
		call2(p, BodyId.SetMassData)
	case opBodyApplyMassFromShapes:
		call1(p, BodyId.ApplyMassFromShapes)
	case opBodySetLinearDamping:
		call2(p, BodyId.SetLinearDamping)
	case opBodySetAngularDamping:
		call2(p, BodyId.SetAngularDamping)
	case opBodySetGravityScale:
		call2(p, BodyId.SetGravityScale)
	case opBodySetAwake:
		call2(p, BodyId.SetAwake)
	case opBodyEnableSleep:
		call2(p, BodyId.EnableSleep)
	case opBodySetSleepThreshold:
		call2(p, BodyId.SetSleepThreshold)
	case opBodyDisable:
		call1(p, BodyId.Disable)
	case opBodyEnable:
		call1(p, BodyId.Enable)
	case opBodySetFixedRotation:
		call2(p, BodyId.SetFixedRotation)
	case opBodySetBullet:
		call2(p, BodyId.SetBullet)
	case opBodyEnableContactRecycling:
		call2(p, BodyId.EnableContactRecycling)
	case opBodyEnableHitEvents:
		call2(p, BodyId.EnableHitEvents)
	case opBodyAllowFastRotation:
		call2(p, BodyId.AllowFastRotation)
	case opBodySetSafetyFactor:
		call2(p, BodyId.SetSafetyFactor)
	case opCreateSphereShape:
		repeatShape(p, CreateSphereShape)
	case opCreateCapsuleShape:
		repeatShape(p, CreateCapsuleShape)
	case opCreateHullShape:
		repeatSharedShape(p, CreateHullShape)
	case opCreateMeshShape:
		p.createMeshShape()
	case opCreateHeightFieldShape:
		repeatSharedShape(p, CreateHeightFieldShape)
	case opCreateCompoundShape:
		repeatSharedShape(p, CreateBakedCompoundShape)
	case opDestroyShape:
		call2(p, DestroyShape)
	case opShapeSetDensity:
		call3(p, ShapeId.SetDensity)
	case opShapeSetFriction:
		call2(p, ShapeId.SetFriction)
	case opShapeSetRestitution:
		call2(p, ShapeId.SetRestitution)
	case opShapeSetSurfaceMaterial:
		call2(p, ShapeId.SetSurfaceMaterial)
	case opShapeSetFilter:
		call3(p, ShapeId.SetFilter)
	case opShapeEnableSensorEvents:
		call2(p, ShapeId.EnableSensorEvents)
	case opShapeEnableContactEvents:
		call2(p, ShapeId.EnableContactEvents)
	case opShapeEnablePreSolveEvents:
		call2(p, ShapeId.EnablePreSolveEvents)
	case opShapeEnableHitEvents:
		call2(p, ShapeId.EnableHitEvents)
	case opShapeSetSphere:
		changeTo(p, ShapeId.SetSphere)
	case opShapeSetCapsule:
		changeTo(p, ShapeId.SetCapsule)
	case opShapeApplyWind:
		call5(p, ShapeId.ApplyWind)
	case opShapeSetName:
		call2(p, ShapeId.SetName)
	case opShapeSetMeshMaterial:
		call3(p, ShapeId.SetMeshMaterial)
	case opShapeSetHull:
		p.setHull()
	case opShapeSetMesh:
		p.setMesh()
	case opShapeApplyBuoyancy:
		p.applyBuoyancy()
	case opWorldSetIsotropicInertiaTolerance:
		call2(p, WorldId.SetIsotropicInertiaTolerance)
	case opTireJointSetBrakeForce:
		joint1(p, TireJointId.SetBrakeForce)
	case opRevoluteJointSetMaxSpringTorque:
		joint1(p, RevoluteJointId.SetMaxSpringTorque)
	case opStep:
		p.replayStep()
	case opCreateMoverJoint:
		repeatJoint(p, CreateMoverJoint)
	case opMoverJointSetLinearVelocity:
		joint1(p, MoverJointId.SetLinearVelocity)
	case opMoverJointSetMaxVelocityForce:
		joint1(p, MoverJointId.SetMaxVelocityForce)
	case opCreatePogoJoint:
		repeatJoint(p, CreatePogoJoint)
	case opPogoJointSetRestLength:
		joint1(p, PogoJointId.SetRestLength)
	case opPogoJointSetSpringHertz:
		joint1(p, PogoJointId.SetSpringHertz)
	case opPogoJointSetSpringDampingRatio:
		joint1(p, PogoJointId.SetSpringDampingRatio)
	case opPogoJointSetMaxTensionForce:
		joint1(p, PogoJointId.SetMaxTensionForce)
	case opPogoJointSetMaxCompressionForce:
		joint1(p, PogoJointId.SetMaxCompressionForce)
	case opPogoJointSetNormal:
		joint1(p, PogoJointId.SetNormal)
	case opCreateMotionLockJoint:
		repeatJoint(p, CreateMotionLockJoint)
	case opMotionLockJointEnableLinearLock:
		joint2(p, MotionLockJointId.EnableLinearLock)
	case opMotionLockJointEnableAngularLock:
		joint1(p, MotionLockJointId.EnableAngularLock)
	case opCreateTireJoint:
		repeatJoint(p, CreateTireJoint)
	case opTireJointSetContact:
		joint2(p, TireJointId.SetContact)
	case opCreateParallelJoint:
		repeatJoint(p, CreateParallelJoint)
	case opCreateDistanceJoint:
		repeatJoint(p, CreateDistanceJoint)
	case opCreateFilterJoint:
		p.createFilterJoint()
	case opCreateMotorJoint:
		repeatJoint(p, CreateMotorJoint)
	case opCreatePrismaticJoint:
		repeatJoint(p, CreatePrismaticJoint)
	case opCreateRevoluteJoint:
		repeatJoint(p, CreateRevoluteJoint)
	case opCreateSphericalJoint:
		repeatJoint(p, CreateSphericalJoint)
	case opCreateWeldJoint:
		repeatJoint(p, CreateWeldJoint)
	case opCreateWheelJoint:
		repeatJoint(p, CreateWheelJoint)
	case opDestroyJoint:
		call2(p, DestroyJoint)
	case opJointSetLocalFrameA:
		call2(p, JointId.SetLocalFrameA)
	case opJointSetLocalFrameB:
		call2(p, JointId.SetLocalFrameB)
	case opJointSetCollideConnected:
		call2(p, JointId.SetCollideConnected)
	case opJointWakeBodies:
		call1(p, JointId.WakeBodies)
	case opJointSetConstraintTuning:
		call3(p, JointId.SetConstraintTuning)
	case opJointSetForceThreshold:
		call2(p, JointId.SetForceThreshold)
	case opJointSetTorqueThreshold:
		call2(p, JointId.SetTorqueThreshold)
	case opParallelJointSetSpringHertz:
		joint1(p, ParallelJointId.SetSpringHertz)
	case opParallelJointSetSpringDampingRatio:
		joint1(p, ParallelJointId.SetSpringDampingRatio)
	case opParallelJointSetMaxTorque:
		joint1(p, ParallelJointId.SetMaxTorque)
	case opDistanceJointSetLength:
		joint1(p, DistanceJointId.SetLength)
	case opDistanceJointEnableSpring:
		joint1(p, DistanceJointId.EnableSpring)
	case opDistanceJointSetSpringForceRange:
		joint2(p, DistanceJointId.SetSpringForceRange)
	case opDistanceJointSetSpringHertz:
		joint1(p, DistanceJointId.SetSpringHertz)
	case opDistanceJointSetSpringDampingRatio:
		joint1(p, DistanceJointId.SetSpringDampingRatio)
	case opDistanceJointEnableLimit:
		joint1(p, DistanceJointId.EnableLimit)
	case opDistanceJointSetLengthRange:
		joint2(p, DistanceJointId.SetLengthRange)
	case opDistanceJointEnableMotor:
		joint1(p, DistanceJointId.EnableMotor)
	case opDistanceJointSetMotorSpeed:
		joint1(p, DistanceJointId.SetMotorSpeed)
	case opDistanceJointSetMaxMotorForce:
		joint1(p, DistanceJointId.SetMaxMotorForce)
	case opMotorJointSetLinearVelocity:
		joint1(p, MotorJointId.SetLinearVelocity)
	case opMotorJointSetAngularVelocity:
		joint1(p, MotorJointId.SetAngularVelocity)
	case opMotorJointSetMaxVelocityForce:
		joint1(p, MotorJointId.SetMaxVelocityForce)
	case opMotorJointSetMaxVelocityTorque:
		joint1(p, MotorJointId.SetMaxVelocityTorque)
	case opMotorJointSetLinearHertz:
		joint1(p, MotorJointId.SetLinearHertz)
	case opMotorJointSetLinearDampingRatio:
		joint1(p, MotorJointId.SetLinearDampingRatio)
	case opMotorJointSetAngularHertz:
		joint1(p, MotorJointId.SetAngularHertz)
	case opMotorJointSetAngularDampingRatio:
		joint1(p, MotorJointId.SetAngularDampingRatio)
	case opMotorJointSetMaxSpringForce:
		joint1(p, MotorJointId.SetMaxSpringForce)
	case opMotorJointSetMaxSpringTorque:
		joint1(p, MotorJointId.SetMaxSpringTorque)
	case opPrismaticJointEnableSpring:
		joint1(p, PrismaticJointId.EnableSpring)
	case opPrismaticJointSetSpringHertz:
		joint1(p, PrismaticJointId.SetSpringHertz)
	case opPrismaticJointSetSpringDampingRatio:
		joint1(p, PrismaticJointId.SetSpringDampingRatio)
	case opPrismaticJointSetTargetTranslation:
		joint1(p, PrismaticJointId.SetTargetTranslation)
	case opPrismaticJointEnableLimit:
		joint1(p, PrismaticJointId.EnableLimit)
	case opPrismaticJointSetLimits:
		joint2(p, PrismaticJointId.SetLimits)
	case opPrismaticJointEnableMotor:
		joint1(p, PrismaticJointId.EnableMotor)
	case opPrismaticJointSetMotorSpeed:
		joint1(p, PrismaticJointId.SetMotorSpeed)
	case opPrismaticJointSetMaxMotorForce:
		joint1(p, PrismaticJointId.SetMaxMotorForce)
	case opRevoluteJointEnableSpring:
		joint1(p, RevoluteJointId.EnableSpring)
	case opRevoluteJointSetSpringHertz:
		joint1(p, RevoluteJointId.SetSpringHertz)
	case opRevoluteJointSetSpringDampingRatio:
		joint1(p, RevoluteJointId.SetSpringDampingRatio)
	case opRevoluteJointSetTargetAngle:
		joint1(p, RevoluteJointId.SetTargetAngle)
	case opRevoluteJointEnableLimit:
		joint1(p, RevoluteJointId.EnableLimit)
	case opRevoluteJointSetLimits:
		joint2(p, RevoluteJointId.SetLimits)
	case opRevoluteJointEnableMotor:
		joint1(p, RevoluteJointId.EnableMotor)
	case opRevoluteJointSetMotorSpeed:
		joint1(p, RevoluteJointId.SetMotorSpeed)
	case opRevoluteJointSetMaxMotorTorque:
		joint1(p, RevoluteJointId.SetMaxMotorTorque)
	case opSphericalJointEnableConeLimit:
		joint1(p, SphericalJointId.EnableConeLimit)
	case opSphericalJointSetConeLimit:
		joint1(p, SphericalJointId.SetConeLimit)
	case opSphericalJointEnableTwistLimit:
		joint1(p, SphericalJointId.EnableTwistLimit)
	case opSphericalJointSetTwistLimits:
		joint2(p, SphericalJointId.SetTwistLimits)
	case opSphericalJointEnableSpring:
		joint1(p, SphericalJointId.EnableSpring)
	case opSphericalJointSetSpringHertz:
		joint1(p, SphericalJointId.SetSpringHertz)
	case opSphericalJointSetSpringDampingRatio:
		joint1(p, SphericalJointId.SetSpringDampingRatio)
	case opSphericalJointSetTargetRotation:
		joint1(p, SphericalJointId.SetTargetRotation)
	case opSphericalJointEnableMotor:
		joint1(p, SphericalJointId.EnableMotor)
	case opSphericalJointSetMotorVelocity:
		joint1(p, SphericalJointId.SetMotorVelocity)
	case opSphericalJointSetMaxMotorTorque:
		joint1(p, SphericalJointId.SetMaxMotorTorque)
	case opWeldJointSetLinearHertz:
		joint1(p, WeldJointId.SetLinearHertz)
	case opWeldJointSetLinearDampingRatio:
		joint1(p, WeldJointId.SetLinearDampingRatio)
	case opWeldJointSetAngularHertz:
		joint1(p, WeldJointId.SetAngularHertz)
	case opWeldJointSetAngularDampingRatio:
		joint1(p, WeldJointId.SetAngularDampingRatio)
	case opWheelJointEnableSuspension:
		joint1(p, WheelJointId.EnableSuspension)
	case opWheelJointSetSuspensionHertz:
		joint1(p, WheelJointId.SetSuspensionHertz)
	case opWheelJointSetSuspensionDampingRatio:
		joint1(p, WheelJointId.SetSuspensionDampingRatio)
	case opWheelJointEnableSuspensionLimit:
		joint1(p, WheelJointId.EnableSuspensionLimit)
	case opWheelJointSetSuspensionLimits:
		joint2(p, WheelJointId.SetSuspensionLimits)
	case opWheelJointEnableSpinMotor:
		joint1(p, WheelJointId.EnableSpinMotor)
	case opWheelJointSetSpinMotorSpeed:
		joint1(p, WheelJointId.SetSpinMotorSpeed)
	case opWheelJointSetMaxSpinTorque:
		joint1(p, WheelJointId.SetMaxSpinTorque)
	case opWheelJointEnableSteering:
		joint1(p, WheelJointId.EnableSteering)
	case opWheelJointSetSteeringHertz:
		joint1(p, WheelJointId.SetSteeringHertz)
	case opWheelJointSetSteeringDampingRatio:
		joint1(p, WheelJointId.SetSteeringDampingRatio)
	case opWheelJointSetMaxSteeringTorque:
		joint1(p, WheelJointId.SetMaxSteeringTorque)
	case opWheelJointEnableSteeringLimit:
		joint1(p, WheelJointId.EnableSteeringLimit)
	case opWheelJointSetSteeringLimits:
		joint2(p, WheelJointId.SetSteeringLimits)
	case opWheelJointSetTargetSteeringAngle:
		joint1(p, WheelJointId.SetTargetSteeringAngle)
	case opQueryOverlapAABB:
		p.queryOverlapAABB()
	case opQueryOverlapShape:
		p.queryOverlapShape()
	case opQueryCastRay:
		p.queryCastRay()
	case opQueryCastShape:
		p.queryCastShape()
	case opQueryCastRayClosest:
		p.queryCastRayClosest()
	case opQueryCastMover:
		p.queryCastMover()
	case opQueryCollideMover:
		p.queryCollideMover()
	case opStateHash:
		p.replayStateHash()
	case opQueryTag:
		p.read(&p.queryKey)
	default:
		// The player read opRecordingBounds at the start.
	}
}

// The functions below read the arguments of a call and make it.

func call1[A any](p *Player, f func(A)) {
	var a A
	p.read(&a)
	f(a)
}

func call2[A, B any](p *Player, f func(A, B)) {
	var a A
	var b B
	p.read(&a, &b)
	f(a, b)
}

func call3[A, B, C any](p *Player, f func(A, B, C)) {
	var a A
	var b B
	var c C
	p.read(&a, &b, &c)
	f(a, b, c)
}

func call4[A, B, C, D any](p *Player, f func(A, B, C, D)) {
	var a A
	var b B
	var c C
	var d D
	p.read(&a, &b, &c, &d)
	f(a, b, c, d)
}

func call5[A, B, C, D, E any](p *Player, f func(A, B, C, D, E)) {
	var a A
	var b B
	var c C
	var d D
	var e E
	p.read(&a, &b, &c, &d, &e)
	f(a, b, c, d, e)
}

// changeTo makes a call that takes its value by pointer.
func changeTo[Id, V any](p *Player, f func(Id, *V)) {
	var id Id
	var value V
	p.read(&id, &value)
	f(id, &value)
}

// typedJointId is the id of one type of joint.
type typedJointId interface{ ~struct{ JointId } }

func joint1[J typedJointId, A any](p *Player, f func(J, A)) {
	call2(p, func(id JointId, a A) { f(J{id}, a) })
}

func joint2[J typedJointId, A, B any](p *Player, f func(J, A, B)) {
	call3(p, func(id JointId, a A, b B) { f(J{id}, a, b) })
}

func repeatJoint[J typedJointId, Def any](p *Player, create func(WorldId, *Def) J) {
	var def Def
	var want JointId
	p.read(&p.worldId, &def, &want)
	mustRepeatId(struct{ JointId }(create(p.worldId, &def)).JointId, want)
}

func (p *Player) createFilterJoint() {
	var def FilterJointDef
	var want JointId
	p.read(&p.worldId, &def, &want)
	mustRepeatId(CreateFilterJoint(p.worldId, &def), want)
}

func (p *Player) createBody() {
	var def BodyDef
	var want BodyId
	p.read(&p.worldId, &def, &want)
	mustRepeatId(CreateBody(p.worldId, &def), want)
	p.bodies = append(p.bodies, want)
	p.createdBody = true
}

func (p *Player) destroyBody() {
	var bodyId BodyId
	p.read(&bodyId)
	DestroyBody(bodyId)
	if i := slices.Index(p.bodies, bodyId); i >= 0 {
		p.bodies[i] = BodyId{}
	}
}

func repeatShape[G any](p *Player, create func(BodyId, *ShapeDef, *G) ShapeId) {
	var bodyId BodyId
	var def ShapeDef
	var geometry G
	var want ShapeId
	p.read(&bodyId, &def, &geometry, &want)
	mustRepeatId(create(bodyId, &def, &geometry), want)
}

// repeatSharedShape is for the geometry that the recording holds only once.
func repeatSharedShape[G any](p *Player, create func(BodyId, *ShapeDef, *G) ShapeId) {
	var bodyId BodyId
	var def ShapeDef
	var index uint32
	var want ShapeId
	p.read(&bodyId, &def, &index, &want)
	mustRepeatId(create(bodyId, &def, sharedGeometry[G](p, index)), want)
}

func (p *Player) createMeshShape() {
	var bodyId BodyId
	var def ShapeDef
	var index uint32
	var scale Vec3
	var want ShapeId
	p.read(&bodyId, &def, &index, &scale, &want)
	mustRepeatId(CreateMeshShape(bodyId, &def, sharedGeometry[MeshData](p, index), scale), want)
}

func (p *Player) setHull() {
	var id ShapeId
	var index uint32
	p.read(&id, &index)
	id.SetHull(sharedGeometry[HullData](p, index))
}

func (p *Player) setMesh() {
	var id ShapeId
	var index uint32
	var scale Vec3
	p.read(&id, &index, &scale)
	id.SetMesh(sharedGeometry[MeshData](p, index), scale)
}

func (p *Player) applyBuoyancy() {
	var id ShapeId
	var water Water
	var wake bool
	p.read(&id, &water, &wake)
	id.ApplyBuoyancy(&water, wake)
}

func sharedGeometry[G any](p *Player, index uint32) *G {
	if uint64(index) < uint64(len(p.geometries.items)) {
		if data, ok := p.geometries.items[index].data.(*G); ok {
			return data
		}
	}
	panic(errDamagedData)
}

// mustRepeatId checks a new id. The later records use the recorded id, so the
// replay cannot go on with another one.
func mustRepeatId[Id comparable](got, want Id) {
	if got != want {
		panic(errOtherId)
	}
}
