package samples

import (
	"math/rand/v2"

	b3 "github.com/dhannyell/box3d-go"
)

// boneId names a bone of a human.
type boneId int

const (
	bonePelvis boneId = iota
	boneSpine01
	boneSpine03
	boneNeck
	boneThighL
	boneCalfL
	boneThighR
	boneCalfR
	boneUpperArmL
	boneLowerArmL
	boneUpperArmR
	boneLowerArmR
	boneCount
)

// cloth is the part of the clothes that covers a bone.
type cloth int

const (
	pant cloth = iota
	shirt
	skin
)

// boneDef describes a bone and the joint to its parent. The angles are in
// degrees.
type boneDef struct {
	name     string
	parent   boneId
	color    cloth
	pose     b3.Transform // in a standing human
	capsules []b3.Capsule // the second capsule is a foot

	friction, rolling float32
	// sharesGroup stops contacts between this bone and the others that share.
	sharesGroup bool

	// A hinge is a revolute joint. The other joints are spherical and have a
	// swing limit too.
	hinge         bool
	frameA        b3.Transform
	frameB        b3.Quat
	swing         float32
	twist         [2]float32
	jointFriction float32
}

// humanBones is a human of 1.7 meters. The numbers come from an animation rig.
var humanBones = [boneCount]boneDef{
	bonePelvis: {
		name: "pelvis", color: pant,
		pose: b3.Transform{P: b3.Vec3{Y: 0.996219, Z: -0.023868}, Q: b3.Quat{V: b3.Vec3{X: 1}}},
		capsules: []b3.Capsule{
			{Center1: b3.Vec3{X: 0.04, Y: 0.000001}, Center2: b3.Vec3{X: -0.04, Y: -0.000001}, Radius: 0.15},
		},
		friction: 0.6, rolling: 0.1,
	},
	boneSpine01: {
		name: "spine_01", parent: bonePelvis, color: shirt, sharesGroup: true,
		pose: b3.Transform{P: b3.Vec3{Y: 1.017288, Z: -0.024882}, Q: b3.Quat{V: b3.Vec3{X: 1}}},
		capsules: []b3.Capsule{
			{Center1: b3.Vec3{X: 0.029876, Y: -0.146581, Z: 0.00626}, Center2: b3.Vec3{X: -0.029876, Y: -0.146574, Z: 0.00626}, Radius: 0.145663},
		},
		friction: 0.5, rolling: 0.1,
		frameA: b3.Transform{P: b3.Vec3{Y: -0.021069, Z: 0.001014}, Q: b3.Quat{V: b3.Vec3{X: -0.642737}, S: -0.766087}},
		frameB: b3.Quat{V: b3.Vec3{X: -0.707107}, S: -0.707107},
		swing:  35, twist: [2]float32{-17.5, 17.5}, jointFriction: 1,
	},
	boneSpine03: {
		name: "spine_03", parent: boneSpine01, color: shirt,
		pose: b3.Transform{P: b3.Vec3{Y: 1.267766, Z: -0.02232}, Q: b3.Quat{V: b3.Vec3{X: 1}}},
		capsules: []b3.Capsule{
			{Center1: b3.Vec3{X: 0.063996, Y: -0.117434, Z: -0.040199}, Center2: b3.Vec3{X: -0.063996, Y: -0.117432, Z: -0.040199}, Radius: 0.165004},
		},
		friction: 0.5, rolling: 0.1,
		frameA: b3.Transform{P: b3.Vec3{Y: -0.250478, Z: -0.002562}, Q: b3.Quat{V: b3.Vec3{X: -0.642766}, S: -0.766063}},
		frameB: b3.Quat{V: b3.Vec3{X: -0.707107}, S: -0.707107},
		swing:  35, twist: [2]float32{-17.5, 17.5}, jointFriction: 1,
	},
	boneNeck: {
		name: "neck_01", parent: boneSpine03, color: skin,
		pose: b3.Transform{P: b3.Vec3{Y: 1.498783, Z: 0.024462}, Q: b3.Quat{V: b3.Vec3{X: 0.987879}, S: 0.155228}},
		capsules: []b3.Capsule{
			{Center1: b3.Vec3{Y: -0.21234}, Center2: b3.Vec3{Y: -0.08734}, Radius: 0.11},
		},
		friction: 0.2, rolling: 0.05,
		frameA: b3.Transform{P: b3.Vec3{Y: -0.231017, Z: -0.046781}, Q: b3.Quat{V: b3.Vec3{X: -0.516157, Y: -0.000002, Z: 0.000003}, S: -0.856494}},
		frameB: b3.Quat{V: b3.Vec3{X: -0.707108, Y: -0.000002, Z: 0.000002}, S: -0.707106},
		swing:  30, twist: [2]float32{-17.5, 17.5}, jointFriction: 1,
	},
	boneThighL: {
		name: "thigh_l", parent: bonePelvis, color: pant, sharesGroup: true,
		pose: b3.Transform{P: b3.Vec3{X: 0.092175, Y: 0.971562, Z: -0.011177}, Q: b3.Quat{V: b3.Vec3{X: 0.471412, Y: 0.52951, Z: -0.499888}, S: -0.497495}},
		capsules: []b3.Capsule{
			{Center1: b3.Vec3{X: -0.047269, Y: 0.000001}, Center2: b3.Vec3{X: -0.379769, Y: 0.000005}, Radius: 0.091539},
		},
		friction: 0.6, rolling: 0.1,
		frameA: b3.Transform{P: b3.Vec3{X: 0.092175, Y: 0.024656, Z: -0.012691}, Q: b3.Quat{V: b3.Vec3{X: -0.460186, Y: -0.365368, Z: -0.637662}, S: 0.498118}},
		frameB: b3.Quat{V: b3.Vec3{X: -0.499997, Y: -0.500003, Z: 0.500002}, S: 0.499998},
		swing:  30, twist: [2]float32{-10, 10}, jointFriction: 1,
	},
	boneCalfL: {
		name: "calf_l", parent: boneThighL, color: pant,
		pose: b3.Transform{P: b3.Vec3{X: 0.11872, Y: 0.534541, Z: -0.035362}, Q: b3.Quat{V: b3.Vec3{X: 0.521188, Y: 0.480597, Z: -0.54638}, S: -0.445935}},
		capsules: []b3.Capsule{
			{Center1: b3.Vec3{X: -0.445, Y: 0.000001}, Center2: b3.Vec3{X: 0.005, Y: -0.000001}, Radius: 0.08},
			{Center1: b3.Vec3{X: -0.456371, Y: 0.129321, Z: 0.000013}, Center2: b3.Vec3{X: -0.359977, Y: 0.014394, Z: 0.000013}, Radius: 0.07},
		},
		friction: 0.1,
		frameA:   b3.Transform{P: b3.Vec3{X: -0.438494, Y: -0.000175}, Q: b3.Quat{V: b3.Vec3{X: 0.344866, Y: -0.938652, Z: 0.000002}, S: -0.000008}},
		frameB:   b3.Quat{V: b3.Vec3{X: -0.008182, Y: -0.999967, Z: 0.000001}, S: -0.000007},
		hinge:    true, twist: [2]float32{-30, 30}, jointFriction: 1,
	},
	boneThighR: {
		name: "thigh_r", parent: bonePelvis, color: pant, sharesGroup: true,
		pose: b3.Transform{P: b3.Vec3{X: -0.092175, Y: 0.971562, Z: -0.011177}, Q: b3.Quat{V: b3.Vec3{X: -0.497495, Y: 0.499888, Z: 0.52951}, S: -0.471412}},
		capsules: []b3.Capsule{
			{Center1: b3.Vec3{X: 0.047269, Y: -0.000001}, Center2: b3.Vec3{X: 0.379769, Y: -0.000005}, Radius: 0.092587},
		},
		friction: 0.6, rolling: 0.1,
		frameA: b3.Transform{P: b3.Vec3{X: -0.092175, Y: 0.024656, Z: -0.012691}, Q: b3.Quat{V: b3.Vec3{X: 0.380666, Y: 0.491846, Z: 0.488644}, S: -0.611889}},
		frameB: b3.Quat{V: b3.Vec3{X: -0.500002, Y: 0.499998, Z: -0.499998}, S: 0.500002},
		swing:  30, twist: [2]float32{-10, 10}, jointFriction: 1,
	},
	boneCalfR: {
		name: "calf_r", parent: boneThighR, color: pant,
		pose: b3.Transform{P: b3.Vec3{X: -0.11872, Y: 0.534541, Z: -0.035362}, Q: b3.Quat{V: b3.Vec3{X: -0.445935, Y: 0.54638, Z: 0.480597}, S: -0.521188}},
		capsules: []b3.Capsule{
			{Center1: b3.Vec3{X: 0.445, Y: -0.000002, Z: 0.000003}, Center2: b3.Vec3{X: -0.005, Z: 0.000003}, Radius: 0.08},
			{Center1: b3.Vec3{X: 0.369113, Y: -0.00683, Z: 0.000017}, Center2: b3.Vec3{X: 0.465507, Y: -0.121757, Z: 0.000017}, Radius: 0.07},
		},
		friction: 0.1,
		frameA:   b3.Transform{P: b3.Vec3{X: 0.438494, Y: 0.000175}, Q: b3.Quat{V: b3.Vec3{X: 0.000007, Y: 0.000005, Z: -0.34486}, S: -0.938654}},
		frameB:   b3.Quat{V: b3.Vec3{X: 0.000006, Y: 0.000005, Z: 0.008188}, S: -0.999966},
		hinge:    true, twist: [2]float32{-30, 30}, jointFriction: 1,
	},
	boneUpperArmL: {
		name: "upperarm_l", parent: boneSpine03, color: shirt,
		pose: b3.Transform{P: b3.Vec3{X: 0.185817, Y: 1.44363, Z: 0.031306}, Q: b3.Quat{V: b3.Vec3{X: 0.56022, Y: -0.307179, Z: 0.366233}, S: -0.676512}},
		capsules: []b3.Capsule{
			{Center1: b3.Vec3{X: 0.296038, Y: 0.004386, Z: -0.000794}, Center2: b3.Vec3{X: -0.016086, Y: 0.004384, Z: -0.016127}, Radius: 0.065},
		},
		friction: 0.6, rolling: 0.1,
		frameA: b3.Transform{P: b3.Vec3{X: 0.185817, Y: -0.175865, Z: -0.053625}, Q: b3.Quat{V: b3.Vec3{X: -0.559466, Y: -0.213784, Z: -0.670199}, S: 0.438323}},
		frameB: b3.Quat{V: b3.Vec3{X: -0.500953, Y: -0.502617, Z: -0.509318}, S: -0.486844},
		swing:  45, twist: [2]float32{-20, 20}, jointFriction: 0.8,
	},
	boneLowerArmL: {
		name: "lowerarm_l", parent: boneUpperArmL, color: skin,
		pose: b3.Transform{P: b3.Vec3{X: 0.347683, Y: 1.193455, Z: 0.029378}, Q: b3.Quat{V: b3.Vec3{X: 0.406736, Y: -0.493012, Z: 0.089135}, S: -0.763911}},
		capsules: []b3.Capsule{
			{Center1: b3.Vec3{X: 0.312329, Y: -0.008256, Z: -0.016454}, Center2: b3.Vec3{X: 0.033153, Y: 0.008259, Z: -0.002741}, Radius: 0.06},
		},
		friction: 0.3, rolling: 0.1,
		frameA: b3.Transform{P: b3.Vec3{X: 0.297979, Y: 0.000361}, Q: b3.Quat{V: b3.Vec3{X: 0.916726, Y: 0.399352, Z: 0.000839}, S: -0.011456}},
		frameB: b3.Quat{V: b3.Vec3{X: 0.999922, Y: -0.003857, Z: 0.004659}, S: -0.010908},
		hinge:  true, twist: [2]float32{-35, 35}, jointFriction: 0.06,
	},
	boneUpperArmR: {
		name: "upperarm_r", parent: boneSpine03, color: shirt,
		pose: b3.Transform{P: b3.Vec3{X: -0.185817, Y: 1.44363, Z: 0.031306}, Q: b3.Quat{V: b3.Vec3{X: 0.676512, Y: 0.366233, Z: 0.307179}, S: 0.56022}},
		capsules: []b3.Capsule{
			{Center1: b3.Vec3{X: -0.300237, Y: -0.000001, Z: -0.000319}, Center2: b3.Vec3{X: 0.011887, Y: 0.000001, Z: 0.015013}, Radius: 0.065},
		},
		friction: 0.6, rolling: 0.1,
		frameA: b3.Transform{P: b3.Vec3{X: -0.185817, Y: -0.175865, Z: -0.053625}, Q: b3.Quat{V: b3.Vec3{X: 0.213793, Y: 0.559449, Z: 0.438334}, S: -0.670204}},
		frameB: b3.Quat{V: b3.Vec3{X: -0.509319, Y: 0.486843, Z: 0.500954}, S: -0.502617},
		swing:  45, twist: [2]float32{-20, 20}, jointFriction: 0.8,
	},
	boneLowerArmR: {
		name: "lowerarm_r", parent: boneUpperArmR, color: skin,
		pose: b3.Transform{P: b3.Vec3{X: -0.347683, Y: 1.193455, Z: 0.029378}, Q: b3.Quat{V: b3.Vec3{X: 0.763911, Y: 0.089135, Z: 0.493012}, S: 0.406736}},
		capsules: []b3.Capsule{
			{Center1: b3.Vec3{X: -0.312649, Y: -0.000003, Z: 0.016471}, Center2: b3.Vec3{X: -0.032986, Z: 0.002732}, Radius: 0.06},
		},
		friction: 0.3, rolling: 0.1,
		frameA: b3.Transform{P: b3.Vec3{X: -0.297979, Y: -0.000361}, Q: b3.Quat{V: b3.Vec3{X: -0.405444, Y: 0.914059, Z: 0.010541}, S: 0.000852}},
		frameB: b3.Quat{V: b3.Vec3{X: -0.002794, Y: 0.999936, Z: 0.010042}, S: 0.004364},
		hinge:  true, twist: [2]float32{-35, 35}, jointFriction: 0.06,
	},
}

// humanDef holds the choices for a new human.
type humanDef struct {
	position b3.Vec3
	// frictionTorque makes the joints stiff. The springs pull them to the
	// standing pose.
	frictionTorque, hertz, dampingRatio float32
	// group is a different number for each human. With zero, its bones can touch
	// each other.
	group int
}

// human is a ragdoll: a body for each bone and a joint to its parent.
type human struct {
	bodies  [boneCount]b3.BodyId
	hinges  [boneCount]b3.RevoluteJointId
	balls   [boneCount]b3.SphericalJointId
	filters [3]b3.JointId
	anchors []b3.BodyId
}

func newHuman(world b3.WorldId, def humanDef) *human {
	h := &human{}
	skins := [...]b3.HexColor{b3.ColorNavajoWhite, b3.ColorLightYellow, b3.ColorPeru, b3.ColorTan}
	colors := [...]b3.HexColor{pant: b3.ColorDodgerBlue, shirt: b3.ColorMediumTurquoise, skin: skins[def.group%len(skins)]}

	for i, bone := range humanBones {
		bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
		bodyDef.Type = b3.DynamicBody
		bodyDef.Name = bone.name
		bodyDef.Position = def.position.Add(bone.pose.P)
		bodyDef.Rotation = bone.pose.Q
		h.bodies[i] = b3.CreateBody(world, &bodyDef)

		if bone.sharesGroup {
			shapeDef.Filter.GroupIndex = -def.group
		}
		shapeDef.BaseMaterial.CustomColor = colors[bone.color]
		shapeDef.BaseMaterial.Friction = bone.friction
		shapeDef.BaseMaterial.RollingResistance = bone.rolling
		for _, capsule := range bone.capsules {
			b3.CreateCapsuleShape(h.bodies[i], &shapeDef, &capsule)
			shapeDef.Density *= 0.5
		}
	}

	for i := boneSpine01; i < boneCount; i++ {
		h.connect(world, i, def)
	}
	for i, pair := range [len(h.filters)][2]boneId{{boneThighL, boneThighR}, {boneNeck, boneUpperArmL}, {boneNeck, boneUpperArmR}} {
		filterDef := b3.DefaultFilterJointDef()
		filterDef.BodyIdA, filterDef.BodyIdB = h.bodies[pair[0]], h.bodies[pair[1]]
		h.filters[i] = b3.CreateFilterJoint(world, &filterDef)
	}
	return h
}

// connect makes the joint between a bone and its parent.
func (h *human) connect(world b3.WorldId, i boneId, def humanDef) {
	bone := &humanBones[i]
	frameA := b3.Transform{P: bone.frameA.P, Q: b3.NormalizeQuat(bone.frameA.Q)}
	frameB := b3.Transform{Q: b3.NormalizeQuat(bone.frameB)}
	lower, upper := bone.twist[0]*degToRad, bone.twist[1]*degToRad
	torque := bone.jointFriction * def.frictionTorque

	if bone.hinge {
		jointDef := b3.DefaultRevoluteJointDef()
		jointDef.BodyIdA, jointDef.BodyIdB = h.bodies[bone.parent], h.bodies[i]
		jointDef.LocalFrameA, jointDef.LocalFrameB = frameA, frameB
		jointDef.EnableLimit, jointDef.LowerAngle, jointDef.UpperAngle = true, lower, upper
		jointDef.EnableSpring, jointDef.Hertz, jointDef.DampingRatio = true, def.hertz, def.dampingRatio
		jointDef.EnableMotor, jointDef.MaxMotorTorque = true, torque
		h.hinges[i] = b3.CreateRevoluteJoint(world, &jointDef)
		return
	}
	jointDef := b3.DefaultSphericalJointDef()
	jointDef.BodyIdA, jointDef.BodyIdB = h.bodies[bone.parent], h.bodies[i]
	jointDef.LocalFrameA, jointDef.LocalFrameB = frameA, frameB
	jointDef.EnableConeLimit, jointDef.ConeAngle = true, bone.swing*degToRad
	jointDef.EnableTwistLimit, jointDef.LowerTwistAngle, jointDef.UpperTwistAngle = true, lower, upper
	jointDef.EnableSpring, jointDef.Hertz, jointDef.DampingRatio = true, def.hertz, def.dampingRatio
	jointDef.EnableMotor, jointDef.MaxMotorTorque = true, torque
	h.balls[i] = b3.CreateSphericalJoint(world, &jointDef)
}

// destroy removes the joints and then the bodies. The order decides which ids
// the next human gets, and with them the results of the simulation.
func (h *human) destroy() {
	for _, joint := range h.filters {
		b3.DestroyJoint(joint, false)
	}
	for i := boneSpine01; i < boneCount; i++ {
		if humanBones[i].hinge {
			b3.DestroyJoint(h.hinges[i].JointId, false)
		} else {
			b3.DestroyJoint(h.balls[i].JointId, false)
		}
	}
	for _, body := range h.bodies {
		b3.DestroyBody(body)
	}
	for _, anchor := range h.anchors {
		b3.DestroyBody(anchor)
	}
}

func (h *human) setFrictionTorque(torque float32) {
	for i := boneSpine01; i < boneCount; i++ {
		if bone := &humanBones[i]; bone.hinge {
			h.hinges[i].SetMaxMotorTorque(bone.jointFriction * torque)
		} else {
			h.balls[i].SetMaxMotorTorque(bone.jointFriction * torque)
		}
	}
}

func (h *human) setSpring(hertz, dampingRatio float32) {
	for i := boneSpine01; i < boneCount; i++ {
		if humanBones[i].hinge {
			h.hinges[i].SetSpringHertz(hertz)
			h.hinges[i].SetSpringDampingRatio(dampingRatio)
		} else {
			h.balls[i].SetSpringHertz(hertz)
			h.balls[i].SetSpringDampingRatio(dampingRatio)
		}
	}
}

// spin turns the human around a random axis.
func (h *human) spin(random *rand.Rand, magnitude float32) {
	h.bodies[boneSpine01].ApplyAngularImpulse(b3.Vec3{
		X: between(random, -magnitude, magnitude),
		Y: between(random, -magnitude, magnitude),
		Z: between(random, -magnitude, magnitude),
	}, true)
}

// keepUpright holds the direction of each bone with a joint to a body that does
// not move. The bones can still fall and turn around the vertical axis.
func (h *human) keepUpright(world b3.WorldId) {
	jointDef := b3.DefaultParallelJointDef()
	jointDef.Hertz, jointDef.DampingRatio, jointDef.MaxTorque = 8, 1, 800
	for _, body := range h.bodies {
		anchorDef := b3.DefaultBodyDef()
		anchorDef.Type = b3.KinematicBody
		anchorDef.Position, anchorDef.Rotation = body.GetPosition(), body.GetRotation()
		anchor := b3.CreateBody(world, &anchorDef)
		h.anchors = append(h.anchors, anchor)

		// The joint keeps the Z axes of the two frames parallel.
		frame := b3.InvMulQuat(anchorDef.Rotation, zToY())
		jointDef.BodyIdA, jointDef.BodyIdB = anchor, body
		jointDef.LocalFrameA.Q, jointDef.LocalFrameB.Q = frame, frame
		b3.CreateParallelJoint(world, &jointDef)
	}
}
