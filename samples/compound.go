package samples

import (
	"math"
	"math/rand/v2"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Compound", "Simple", newSimpleCompound)
	register("Compound", "Spheres", newCompoundSpheres)
	register("Compound", "Hulls", newCompoundHulls)
	register("Compound", "Tile Floor", newTileFloor)
	register("Compound", "Mesh Tile", newMeshTile)
}

// compoundScene shows one compound: many shapes that a static body holds as one
// shape, with a search tree inside.
type compoundScene struct {
	Base
	compound *b3.CompoundData
}

func newCompoundScene(ctx *Context) *compoundScene {
	return &compoundScene{Base: NewBase(ctx, View{Yaw: 45, Pitch: 30, Radius: 45})}
}

// addCompound makes a compound and gives it to a new static body.
func (b *Base) addCompound(at b3.Transform, def *b3.CompoundDef) *b3.CompoundData {
	compound, err := b3.CreateCompound(def)
	if err != nil {
		panic(err)
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position, bodyDef.Rotation = at.P, at.Q
	b3.CreateBakedCompoundShape(b3.CreateBody(b.World, &bodyDef), &shapeDef, compound)
	return compound
}

func (s *compoundScene) dropBall(position b3.Pos) {
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position = b3.DynamicBody, position
	b3.CreateSphereShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, &b3.Sphere{Radius: 0.25})
}

func (s *compoundScene) Render() {
	s.Base.Render()
	counters := s.World.GetCounters()
	s.Print("shapes in the compound: %d, shapes in the world: %d", s.compound.ChildCount(), counters.ShapeCount)
	s.Print("hold Shift and click to throw a ball")
}

// newSimpleCompound drops a ball on a compound of one box.
func newSimpleCompound(ctx *Context) Sample {
	s := newCompoundScene(ctx)
	s.World.SetContactRecycleDistance(0) // find new contact points at each step
	box := b3.Transform{P: b3.Vec3{X: 1, Y: -0.5}, Q: b3.QuatIdentity()}
	at := b3.Transform{P: b3.Vec3{X: 2, Y: -1}, Q: b3.MakeQuatFromAxisAngle(b3.Vec3AxisY(), 0.25*math.Pi)}
	s.compound = s.addCompound(at, &b3.CompoundDef{Hulls: []b3.CompoundHullDef{
		{Hull: b3.MakeBoxHull(4, 0.5, 4), Transform: box, Material: b3.DefaultSurfaceMaterial()},
	}})
	s.dropBall(b3.Vec3{Y: 2})
	return s
}

const (
	scatterCount  = 20
	scatterExtent = 10
	scatterSmall  = 0.1
	scatterLarge  = 0.5
)

func randomVec3(random *rand.Rand, low, high b3.Vec3) b3.Vec3 {
	return b3.Vec3{X: between(random, low.X, high.X), Y: between(random, low.Y, high.Y), Z: between(random, low.Z, high.Z)}
}

func scatterPoint(random *rand.Rand) b3.Vec3 {
	corner := b3.Vec3{X: scatterExtent, Y: scatterExtent, Z: scatterExtent}
	return randomVec3(random, corner.Mul(-1), corner)
}

// newCompoundSpheres holds spheres in the air with one body.
func newCompoundSpheres(ctx *Context) Sample {
	s := newCompoundScene(ctx)
	random := rand.New(rand.NewPCG(1, 2))
	var def b3.CompoundDef
	for range scatterCount {
		def.Spheres = append(def.Spheres, b3.CompoundSphereDef{
			Sphere:   b3.Sphere{Center: scatterPoint(random), Radius: between(random, scatterSmall, scatterLarge)},
			Material: b3.DefaultSurfaceMaterial(),
		})
	}
	s.compound = s.addCompound(b3.TransformIdentity(), &def)
	return s
}

// newCompoundHulls holds boxes in the air with one body.
func newCompoundHulls(ctx *Context) Sample {
	s := newCompoundScene(ctx)
	random := rand.New(rand.NewPCG(3, 4))
	size := func() float32 { return between(random, scatterSmall, scatterLarge) }
	var def b3.CompoundDef
	for range scatterCount {
		axis := scatterPoint(random).Normalize()
		def.Hulls = append(def.Hulls, b3.CompoundHullDef{
			Hull:      b3.MakeBoxHull(size(), size(), size()),
			Transform: b3.Transform{P: scatterPoint(random), Q: b3.MakeQuatFromAxisAngle(axis, between(random, -math.Pi, math.Pi))},
			Material:  b3.DefaultSurfaceMaterial(),
		})
	}
	s.compound = s.addCompound(b3.TransformIdentity(), &def)
	return s
}

// tileExtent is half the width of a floor tile. A tile is half as high as wide.
const tileExtent = 4

// tilePosition returns the place of a tile in a square floor.
func tilePosition(i, j, count int) b3.Vec3 {
	return b3.Vec3{X: float32(2*i-count) * tileExtent, Z: float32(2*j-count) * tileExtent}
}

// newTileFloor makes an uneven floor of 2500 boxes. All of them share one hull.
func newTileFloor(ctx *Context) Sample {
	s := newCompoundScene(ctx)
	const gridCount = 50
	random := rand.New(rand.NewPCG(5, 6))
	tile := b3.MakeBoxHull(tileExtent, tileExtent/2, tileExtent)
	var def b3.CompoundDef
	for i := range gridCount {
		for j := range gridCount {
			position := tilePosition(i, j, gridCount)
			position.Y = between(random, -0.5*tileExtent, 0.25*tileExtent)
			def.Hulls = append(def.Hulls, b3.CompoundHullDef{
				Hull: tile, Transform: b3.Transform{P: position, Q: b3.QuatIdentity()}, Material: b3.DefaultSurfaceMaterial(),
			})
		}
	}
	s.compound = s.addCompound(b3.Transform{P: b3.Vec3{X: -2, Y: 1, Z: -3}, Q: b3.QuatIdentity()}, &def)
	s.dropBall(b3.Vec3{X: 3, Y: 12})
	return s
}

// newMeshTile makes a floor of four triangle meshes. All of them share one mesh.
func newMeshTile(ctx *Context) Sample {
	s := newCompoundScene(ctx)
	const gridCount, identifyEdges = 2, true
	mesh, err := b3.CreateBoxMesh(b3.Vec3{}, b3.Vec3{X: tileExtent, Y: tileExtent / 2, Z: tileExtent}, identifyEdges)
	if err != nil {
		panic(err)
	}
	var def b3.CompoundDef
	for i := range gridCount {
		for j := range gridCount {
			def.Meshes = append(def.Meshes, b3.CompoundMeshDef{
				Mesh:      mesh,
				Transform: b3.Transform{P: tilePosition(i, j, gridCount), Q: b3.QuatIdentity()},
				Scale:     b3.Vec3{X: 1, Y: 1, Z: 1},
				Materials: []b3.SurfaceMaterial{b3.DefaultSurfaceMaterial()},
			})
		}
	}
	s.compound = s.addCompound(b3.TransformIdentity(), &def)
	return s
}
