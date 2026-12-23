package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Determinism", "Falling Ragdolls", newFallingRagdolls)
	register("Determinism", "Wave Pile", newWavePile)
	register("Determinism", "Query Spawn", newQuerySpawn)
	register("Determinism", "Mesh Drop", newMeshDrop)
}

// xorShift is the random generator of the Box3D samples. With the same seed it
// gives the same numbers as the C code.
type xorShift uint32

func (x *xorShift) between(low, high float32) float32 {
	const limit = 1 << 15
	v := uint32(*x)
	v ^= v << 13
	v ^= v >> 17
	v ^= v << 5
	*x = xorShift(v)
	// The conversion rounds the product, so all computers get the same number.
	return float32((high-low)*(float32(v%limit)/(limit-1))) + low
}

func (x *xorShift) vector(low, high float32) b3.Vec3 {
	return b3.Vec3{X: x.between(low, high), Y: x.between(low, high), Z: x.between(low, high)}
}

// rotation uses the method of Ken Shoemake in Graphics Gems III.
func (x *xorShift) rotation() b3.Quat {
	u := x.between(0, 1)
	angle1, angle2 := x.between(0, 2*b3.Pi), x.between(0, 2*b3.Pi)
	r1, r2 := float32(math.Sqrt(float64(1-u))), float32(math.Sqrt(float64(u)))
	cs1, cs2 := b3.ComputeCosSin(angle1), b3.ComputeCosSin(angle2)
	return b3.Quat{V: b3.Vec3{X: r1 * cs1.Sine, Y: r1 * cs1.Cosine, Z: r2 * cs2.Sine}, S: r2 * cs2.Cosine}
}

// sceneHash is the hash function of Box3D. It reads eight bytes at a time as
// two words, and the bytes that remain one by one.
type sceneHash uint32

const firstHash sceneHash = 5381

func (h *sceneHash) add(words ...uint32) {
	for len(words) >= 2 {
		*h = (*h*33+sceneHash(words[0]))*33 + sceneHash(words[1])
		words = words[2:]
	}
	for _, word := range words {
		for shift := 0; shift < 32; shift += 8 {
			*h = *h*33 + sceneHash(byte(word>>shift))
		}
	}
}

func (h *sceneHash) addVector(v b3.Vec3) {
	h.add(math.Float32bits(v.X), math.Float32bits(v.Y), math.Float32bits(v.Z))
}

func (h *sceneHash) addPose(pose b3.WorldTransform) {
	p, q := pose.P, pose.Q
	h.add(math.Float32bits(p.X), math.Float32bits(p.Y), math.Float32bits(p.Z),
		math.Float32bits(q.V.X), math.Float32bits(q.V.Y), math.Float32bits(q.V.Z), math.Float32bits(q.S))
}

// sleepResult tells when a scene came to rest, and gives the hash of all the
// poses at that time.
type sleepResult struct {
	step int
	hash sceneHash
}

// restScene runs until all bodies sleep. Then it compares the result with the
// one that the tests of the C engine expect. One different bit in one position
// gives another hash.
type restScene struct {
	Base
	bodies       []b3.BodyId
	result, want sleepResult
	isDone       bool
}

func (s *restScene) Step() {
	s.Base.Step()
	if s.World.GetAwakeBodyCount() == 0 {
		s.finish(s.StepCount - 1)
	}
}

func (s *restScene) finish(step int) {
	if s.isDone {
		return
	}
	s.isDone = true
	s.result = sleepResult{step: step, hash: firstHash}
	for _, body := range s.bodies {
		s.result.hash.addPose(body.GetTransform())
	}
}

func (s *restScene) Render() {
	s.Base.Render()
	s.Print("C engine: sleep step %d, hash 0x%08X", s.want.step, uint32(s.want.hash))
	switch {
	case !s.isDone:
		s.Print("this run: step %d, %d bodies move", s.StepCount, s.World.GetAwakeBodyCount())
	case s.result == s.want:
		s.Print("this run: sleep step %d, hash 0x%08X: all bits are equal", s.result.step, uint32(s.result.hash))
	default:
		s.Print("this run: sleep step %d, hash 0x%08X: different", s.result.step, uint32(s.result.hash))
		s.Print("The mouse and the settings of the panel change the result.")
	}
}

type fallingRagdolls struct{ restScene }

// newFallingRagdolls drops ragdolls on rings. It tests the joints and the
// contacts with meshes.
func newFallingRagdolls(ctx *Context) Sample {
	s := &fallingRagdolls{restScene{
		Base: NewBase(ctx, View{Pitch: 30, Radius: 50}),
		want: sleepResult{step: 306, hash: 0xACFD7F3B},
	}}
	const rows, tileSize, dropHeight = 2, 15, 15
	floor, ring := makeRagdollTile(tileSize)
	shapeDef := b3.DefaultShapeDef()
	center := func(i int) float32 { return tileSize * (float32(i) - 0.5*(rows-1)) }

	for i := range rows {
		for j := range rows {
			tileDef := b3.DefaultBodyDef()
			tileDef.Position = b3.Vec3{X: center(i), Z: center(j)}
			tile := b3.CreateBody(s.World, &tileDef)
			b3.CreateMeshShape(tile, &shapeDef, floor, b3.Vec3{X: 1, Y: 1, Z: 1})
			b3.CreateMeshShape(tile, &shapeDef, ring, b3.Vec3{X: 1, Y: 1, Z: 1})

			position := b3.Vec3{X: center(j), Y: dropHeight, Z: center(i)}
			for range 2 {
				human := newHuman(s.World, humanDef{
					position: position, frictionTorque: 5, hertz: 1, dampingRatio: 0.7, group: i*rows + j,
				})
				s.bodies = append(s.bodies, human.bodies[:]...)
				position.X += 0.75
			}
		}
	}
	return s
}

// makeRagdollTile makes a square floor and a ring to put on it.
func makeRagdollTile(size float32) (floor, ring *b3.MeshData) {
	const cells = 8
	floor = mustMesh(b3.CreateGridMesh(cells, cells, size/cells, 1, true))
	ring = mustMesh(b3.CreateTorusMesh(16, 16, 0.25*size, 1))
	return floor, ring
}

// Step waits for the first step without move events, as the C test does.
func (s *fallingRagdolls) Step() {
	s.Base.Step()
	if len(s.World.GetBodyEvents().MoveEvents) == 0 {
		s.finish(s.StepCount - 1)
	}
}

// newWavePile drops four kinds of shapes on a height field.
func newWavePile(ctx *Context) Sample {
	s := &restScene{
		Base: NewBase(ctx, View{Yaw: 30, Pitch: 25, Radius: 25}),
		want: sleepResult{step: 300, hash: 0x3155DA54},
	}
	const points, waveHeight = 21, 0.6
	field, err := b3.CreateWaveHeightField(points, points, b3.Vec3{X: 1, Y: waveHeight, Z: 1}, 0.08, 0.06, false)
	if err != nil {
		panic(err)
	}
	// A height field starts at its corner.
	fieldDef, fieldShapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	fieldDef.Position = b3.Vec3{X: -0.5 * (points - 1), Z: -0.5 * (points - 1)}
	s.Context.Ground = b3.CreateHeightFieldShape(b3.CreateBody(s.World, &fieldDef), &fieldShapeDef, field)

	rock, err := b3.CreateRock(0.55)
	if err != nil {
		panic(err)
	}
	box := b3.MakeBoxHull(0.45, 0.3, 0.55)
	sphere := b3.Sphere{Radius: 0.5}
	capsule := b3.Capsule{Center1: b3.Vec3{Y: -0.3}, Center2: b3.Vec3{Y: 0.3}, Radius: 0.35}

	const layers, side, spacing, layerHeight = 4, 5, 1.7, 1.6
	random := xorShift(52977)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	shapeDef.BaseMaterial.RollingResistance = 0.3 // the pile sleeps sooner
	place := func(i int) float32 { return float32(spacing * (float32(i) - 0.5*(side-1))) }
	for layer := range layers {
		for i := range side {
			for j := range side {
				jitter := random.vector(-0.3, 0.3)
				bodyDef.Position = b3.Vec3{
					X: place(i) + jitter.X,
					Y: 2.5 + float32(layerHeight*float32(layer)) + float32(0.3*jitter.Y),
					Z: place(j) + jitter.Z,
				}
				bodyDef.Rotation = random.rotation()
				body := b3.CreateBody(s.World, &bodyDef)
				switch len(s.bodies) % 4 {
				case 0:
					b3.CreateSphereShape(body, &shapeDef, &sphere)
				case 1:
					b3.CreateCapsuleShape(body, &shapeDef, &capsule)
				case 2:
					b3.CreateHullShape(body, &shapeDef, box)
				default:
					b3.CreateHullShape(body, &shapeDef, rock)
				}
				s.bodies = append(s.bodies, body)
			}
		}
	}
	return s
}

// newMeshDrop drops thin boxes on a floor with hills. The boxes do not touch
// each other.
func newMeshDrop(ctx *Context) Sample {
	s := &restScene{
		Base: NewBase(ctx, View{Pitch: 30, Radius: 20}),
		want: sleepResult{step: 221, hash: 0xD1421FCF},
	}
	const cells, side, spacing = 40, 20, 0.5
	const groundBit, boxBit = 1, 2
	hills := mustMesh(b3.CreateWaveMesh(cells, cells, 1, 0.5, 0.1, 0.2))
	hillsDef, hillsShapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	hillsShapeDef.Filter.CategoryBits = groundBit
	s.Context.Ground = b3.CreateMeshShape(b3.CreateBody(s.World, &hillsDef), &hillsShapeDef, hills, b3.Vec3{X: 1, Y: 1, Z: 1})

	random := xorShift(3963634789)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	shapeDef.Filter.CategoryBits, shapeDef.Filter.MaskBits = boxBit, groundBit
	shapeDef.BaseMaterial.RollingResistance = 0.1
	box := b3.MakeBoxHull(0.02, 0.2, 0.04)
	for i := range side {
		for j := range side {
			bodyDef.LinearVelocity, bodyDef.AngularVelocity = random.vector(-1, 1), random.vector(-5, 5)
			bodyDef.Position = b3.Vec3{X: spacing * float32(i-side/2), Y: 5, Z: spacing * float32(j-side/2)}
			body := b3.CreateBody(s.World, &bodyDef)
			b3.CreateHullShape(body, &shapeDef, box)
			s.bodies = append(s.bodies, body)
		}
	}
	return s
}
