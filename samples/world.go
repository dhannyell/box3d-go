package samples

import (
	"math/rand/v2"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("World", "Far Stack", newFarStack)
	register("World", "Far Motion Lock", newFarMotionLock)
	register("World", "Far Pyramid", newFarPyramid)
	register("World", "Far Ragdolls", newFarRagdolls)
	register("World", "Far Mesh Drop", newFarMeshDrop)
}

// farScene is a scene that the user can build again far from the origin. The
// positions are float32 numbers, so they get coarser with the distance: the step
// between two numbers is 0.06 mm at 1 km, 1 mm at 10 km and 4 mm at 50 km.
type farScene struct {
	Base
	view     View
	axes     b3.Vec3 // the directions that the scene moves in
	distance float32 // in kilometers, on each axis
	origin   b3.Pos  // the middle of the scene
	floor    b3.BodyId
	bodies   []b3.BodyId // all the others
	build    func()      // makes the bodies
}

func newFarScene(ctx *Context, view View, axes b3.Vec3) farScene {
	return farScene{Base: NewBase(ctx, view), view: view, axes: axes}
}

// moveTo builds the scene at a distance and takes the camera there.
func (s *farScene) moveTo(kilometers float32) {
	s.Release()
	for _, body := range s.bodies {
		b3.DestroyBody(body)
	}
	s.bodies = nil
	s.distance, s.origin = kilometers, s.axes.Mul(1000*kilometers)
	if s.floor.IsValid() {
		s.floor.SetTransform(s.origin, b3.QuatIdentity())
	}
	s.Context.Home.Pivot = s.origin.Add(s.view.Pivot)
	s.Context.Camera.Pivot = s.Context.Home.Pivot
	s.build()
}

// addBody makes a body. The position is relative to the middle of the scene.
func (s *farScene) addBody(def b3.BodyDef) b3.BodyId {
	def.Position = s.origin.Add(def.Position)
	body := b3.CreateBody(s.World, &def)
	s.bodies = append(s.bodies, body)
	return body
}

// addFloor makes a flat ground with its top at zero.
func (s *farScene) addFloor(halfWidth float32) {
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	s.floor = b3.CreateBody(s.World, &bodyDef)
	s.Context.Ground = b3.CreateHullShape(s.floor, &shapeDef, b3.MakeOffsetBoxHull(halfWidth, 1, halfWidth, b3.Vec3{Y: -1}))
}

func (s *farScene) Panel(c Controls) {
	for _, place := range []struct {
		label      string
		kilometers float32
	}{{"Origin", 0}, {"1 km", 1}, {"10 km", 10}, {"50 km", 50}} {
		if c.Button(place.label) {
			s.moveTo(place.kilometers)
		}
	}
}

func (s *farScene) Render() {
	s.Base.Render()
	s.Print("distance from the origin: %.0f km", s.distance)
}

type farStack struct {
	farScene
	top b3.BodyId
}

// newFarStack builds a stack of boxes that are a little out of line.
func newFarStack(ctx *Context) Sample {
	s := &farStack{farScene: newFarScene(ctx, View{Pitch: 8, Radius: 16, Pivot: b3.Vec3{Y: 2}}, b3.Vec3{X: 1})}
	s.addFloor(12)
	s.build = func() {
		const count, skew = 6, 0.02
		shapeDef := b3.DefaultShapeDef()
		for i := range count {
			bodyDef := b3.DefaultBodyDef()
			bodyDef.Type, bodyDef.Position = b3.DynamicBody, b3.Vec3{X: skew, Y: float32(i) + 0.5}
			if i%2 == 0 {
				bodyDef.Position.X = -skew
			}
			s.top = s.addBody(bodyDef)
			b3.CreateHullShape(s.top, &shapeDef, b3.MakeCubeHull(0.5))
		}
	}
	s.moveTo(0)
	return s
}

func (s *farStack) Render() {
	s.farScene.Render()
	top := s.top.GetWorldCenter().Sub(s.origin)
	s.Print("top box: height %.4f m, x %.4f m", top.Y, top.X)
}

// farLock is a motion lock joint and the largest error that it had.
type farLock struct {
	name  string
	body  b3.BodyId
	joint b3.MotionLockJointId
	error float32
}

type farMotionLock struct {
	farScene
	locks []farLock
	steps int
}

// newFarMotionLock joins boxes to a ground body that stays at the origin. Each
// joint is as long as the distance.
func newFarMotionLock(ctx *Context) Sample {
	s := &farMotionLock{farScene: newFarScene(ctx, View{Pitch: 20, Radius: 30, Pivot: b3.Vec3{Y: -2}}, b3.Vec3{X: 1, Y: 1, Z: 1})}
	groundDef := b3.DefaultBodyDef()
	ground := b3.CreateBody(s.World, &groundDef)
	s.build = func() {
		s.locks, s.steps = nil, 0
		shapeDef := b3.DefaultShapeDef()
		for i, preset := range []struct {
			name              string
			x, y, z, rotation bool
			anchor            b3.Vec3 // on the box
		}{
			{name: "line", x: true, y: true},
			{name: "plane", y: true},
			{name: "corner", x: true, y: true, z: true, anchor: b3.Vec3{X: 0.5, Y: 0.5, Z: 0.5}},
			{name: "flat", z: true, rotation: true},
		} {
			anchor := b3.Vec3{X: -6 + 4*float32(i)}
			bodyDef := b3.DefaultBodyDef()
			bodyDef.Type, bodyDef.Position, bodyDef.EnableSleep = b3.DynamicBody, anchor.Sub(preset.anchor), false
			body := s.addBody(bodyDef)
			b3.CreateHullShape(body, &shapeDef, b3.MakeCubeHull(0.5))

			def := b3.DefaultMotionLockJointDef()
			def.BodyIdA, def.BodyIdB = ground, body
			def.LocalFrameA.P, def.LocalFrameB.P = s.origin.Add(anchor), preset.anchor
			def.LockLinearX, def.LockLinearY, def.LockLinearZ = preset.x, preset.y, preset.z
			def.LockAngularXY = preset.rotation
			s.locks = append(s.locks, farLock{name: preset.name, body: body, joint: b3.CreateMotionLockJoint(s.World, &def)})
		}
	}
	s.moveTo(0)
	return s
}

func (s *farMotionLock) Step() {
	// The push goes back and forth. The flat lock leaves its box free to fall.
	const pushForce, pushRate = 2, 1.0 / 60
	push := pushForce * cos(pushRate*float32(s.steps))
	for _, lock := range s.locks {
		lock.body.ApplyForceToCenter(b3.Vec3{X: push, Z: -push}, true)
	}
	s.steps++
	s.Base.Step()
	for i := range s.locks {
		s.locks[i].error = max(s.locks[i].error, s.locks[i].joint.GetLinearSeparation())
	}
}

func (s *farMotionLock) Render() {
	s.farScene.Render()
	for _, lock := range s.locks {
		s.Print("%s: largest error %.3f mm", lock.name, 1000*lock.error)
	}
}

type farPyramid struct{ farScene }

// newFarPyramid builds a pyramid of 820 boxes.
func newFarPyramid(ctx *Context) Sample {
	s := &farPyramid{newFarScene(ctx, View{Yaw: 40, Pitch: 5, Radius: 60, Pivot: b3.Vec3{Y: 20}}, b3.Vec3{X: 1})}
	s.addFloor(400)
	s.build = func() {
		const rows, half = 40, 0.5
		shapeDef := b3.DefaultShapeDef()
		shapeDef.Density = 100
		box := b3.MakeCubeHull(half)
		for row := range rows {
			for column := range rows - row {
				bodyDef := b3.DefaultBodyDef()
				bodyDef.Type = b3.DynamicBody
				bodyDef.Position = b3.Vec3{X: half * float32(row+1+2*column-rows), Y: half * float32(2*row+1)}
				b3.CreateHullShape(s.addBody(bodyDef), &shapeDef, box)
			}
		}
	}
	s.moveTo(farStart)
	return s
}

// farStart is the first distance of the large scenes, in kilometers. At this
// distance they still act as they do at the origin.
const farStart = 1

type farRagdolls struct{ farScene }

// newFarRagdolls drops a column of humans on a mesh.
func newFarRagdolls(ctx *Context) Sample {
	s := &farRagdolls{newFarScene(ctx, View{Yaw: 180, Pitch: 30, Radius: 20, Pivot: b3.Vec3{Y: 1}}, b3.Vec3{X: 1})}
	floor, err := b3.CreateGridMesh(20, 20, 1, 1, true)
	if err != nil {
		panic(err)
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	s.floor = b3.CreateBody(s.World, &bodyDef)
	s.Context.Ground = b3.CreateMeshShape(s.floor, &shapeDef, floor, b3.Vec3{X: 1, Y: 1, Z: 1})
	s.build = func() {
		const count = 20
		for i := range count {
			side := 0.15 * float32(i-count/2)
			human := newHuman(s.World, humanDef{
				position:       s.origin.Add(b3.Vec3{X: side, Y: 3 + 0.25*float32(i), Z: -side}),
				frictionTorque: 10, hertz: 0.5, dampingRatio: 0.7, group: i + 1,
			})
			s.bodies = append(s.bodies, human.bodies[:]...)
		}
	}
	s.moveTo(farStart)
	return s
}

type farMeshDrop struct {
	farScene
	moving int
}

// newFarMeshDrop drops thin boxes on a floor with hills. All of them must come
// to rest.
func newFarMeshDrop(ctx *Context) Sample {
	s := &farMeshDrop{farScene: newFarScene(ctx, View{Pitch: 30, Radius: 20}, b3.Vec3{X: 1, Z: 1})}
	const (
		cells, cell, waveHeight = 40, 1, 0.5
		rowWaves, columnWaves   = 0.1, 0.2 // per meter
	)
	hills, err := b3.CreateWaveMesh(cells, cells, cell, waveHeight, rowWaves, columnWaves)
	if err != nil {
		panic(err)
	}
	const groundBit, boxBit = 1, 2
	floorDef, hillsDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	hillsDef.Filter.CategoryBits = groundBit
	s.floor = b3.CreateBody(s.World, &floorDef)
	s.Context.Ground = b3.CreateMeshShape(s.floor, &hillsDef, hills, b3.Vec3{X: 1, Y: 1, Z: 1})
	s.build = func() {
		bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
		// The boxes touch only the ground.
		shapeDef.Filter.CategoryBits, shapeDef.Filter.MaskBits = boxBit, groundBit
		shapeDef.BaseMaterial.RollingResistance = 0.1
		box := b3.MakeBoxHull(0.02, 0.2, 0.04)
		random := rand.New(rand.NewPCG(1, 2))
		vector := func(limit float32) b3.Vec3 {
			return b3.Vec3{X: between(random, -limit, limit), Y: between(random, -limit, limit), Z: between(random, -limit, limit)}
		}
		bodyDef.Type = b3.DynamicBody
		const side, spacing = 20, 0.5
		for i := range side {
			for j := range side {
				bodyDef.Position = b3.Vec3{X: spacing * float32(i-side/2), Y: 5, Z: spacing * float32(j-side/2)}
				bodyDef.LinearVelocity, bodyDef.AngularVelocity = vector(1), vector(5)
				b3.CreateHullShape(s.addBody(bodyDef), &shapeDef, box)
			}
		}
	}
	s.moveTo(farStart)
	return s
}

func (s *farMeshDrop) Step() {
	s.farScene.Step()
	s.moving = len(s.World.GetBodyEvents().MoveEvents)
}

func (s *farMeshDrop) Render() {
	s.farScene.Render()
	s.Print("boxes that move: %d", s.moving)
}
