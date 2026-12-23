package samples

import (
	"math"
	"math/rand/v2"
	"time"

	b3 "github.com/dhannyell/box3d-go"
)

func init() { register("Compound", "Village", newVillage) }

const probeHeight = 20

// The ids tell a query what it hits. The materials of the houses come last.
const (
	capsuleMaterialId = iota + 1
	sphereMaterialId
	tileMaterialId
	wallMaterialId
	roofMaterialId
)

// village is one compound with a floor, rocks and houses. A character walks in
// it, and three queries look at it.
type village struct {
	Base
	edge     float32 // the queries stay inside this distance
	compound *b3.CompoundData
	mover    mover
	follow   bool

	probe      b3.Pos // where the ray starts
	ray, shape b3.CastHit
	overlaps   bool

	isStressed         bool
	rayCount, boxCount int
	rays               [][2]b3.Vec3 // start and translation
	boxes              []b3.AABB
	stress             stressResult
}

type stressResult struct {
	rayHits, shapes, children int
	rayTime, boxTime          time.Duration
}

func newVillage(ctx *Context) Sample {
	start := b3.Vec3{Y: 10}
	tileCount := pick(ctx, 40, 200) // on a side
	width := 2 * tileExtent * float32(tileCount)
	edge := 0.45 * width
	yaw := pick[float32](ctx, 45, 135) // looks along the street, not at a wall
	s := &village{
		Base:     NewBase(ctx, View{Yaw: yaw, Pitch: 10, Radius: 5, Pivot: start}),
		edge:     edge,
		probe:    b3.Vec3{X: -edge, Y: probeHeight, Z: -edge},
		follow:   true,
		rayCount: 1000, boxCount: 1000,
	}
	random := rand.New(rand.NewPCG(7, 8))
	var def b3.CompoundDef
	addVillageFloor(&def, tileCount, random)
	addHouses(&def, tileCount/4, random)
	s.compound = s.addCompound(b3.Transform{
		P: b3.Vec3{X: -1, Y: -0.5, Z: 2},
		Q: b3.MakeQuatFromAxisAngle(b3.Vec3AxisY(), -1.15*math.Pi),
	}, &def)
	s.mover = mover{world: s.World, position: start}
	return s
}

func materialWithId(id uint64) b3.SurfaceMaterial {
	material := b3.DefaultSurfaceMaterial()
	material.UserMaterialId = id
	return material
}

// addVillageFloor adds the tiles, and a capsule or a sphere on every fourth one.
func addVillageFloor(def *b3.CompoundDef, tileCount int, random *rand.Rand) {
	const a = tileExtent
	tile := b3.MakeBoxHull(a, a/2, a)
	for i := range tileCount {
		for j := range tileCount {
			position := tilePosition(i, j, tileCount)
			position.Y = between(random, -0.25*a, 0.125*a)
			def.Hulls = append(def.Hulls, b3.CompoundHullDef{
				Hull: tile, Transform: b3.Transform{P: position, Q: b3.QuatIdentity()}, Material: materialWithId(tileMaterialId),
			})
			if i%2 == 0 || j%2 == 0 {
				continue
			}
			pointAbove := func() b3.Vec3 {
				return position.Add(randomVec3(random, b3.Vec3{X: -a, Y: a, Z: -a}, b3.Vec3{X: a, Y: 2 * a, Z: a}))
			}
			radius := between(random, 0.1, 0.5)
			if len(def.Capsules) < len(def.Spheres) {
				def.Capsules = append(def.Capsules, b3.CompoundCapsuleDef{
					Capsule:  b3.Capsule{Center1: pointAbove(), Center2: pointAbove(), Radius: radius},
					Material: materialWithId(capsuleMaterialId),
				})
			} else {
				def.Spheres = append(def.Spheres, b3.CompoundSphereDef{
					Sphere: b3.Sphere{Center: pointAbove(), Radius: radius}, Material: materialWithId(sphereMaterialId),
				})
			}
		}
	}
}

// addHouses adds one mesh many times, each with its own size. A negative scale
// makes the mirror image.
func addHouses(def *b3.CompoundDef, houseCount int, random *rand.Rand) {
	mesh := newHouseMesh()
	walls, roof := materialWithId(wallMaterialId), materialWithId(roofMaterialId)
	walls.Friction, roof.Restitution = 0, 0.5

	const plot = 4 * tileExtent // half the distance between two houses
	for i := range houseCount {
		for j := range houseCount {
			scale := randomVec3(random, b3.Vec3{X: 0.5, Y: 0.5, Z: 0.5}, b3.Vec3{X: 2, Y: 2, Z: 2})
			if j%2 == 1 {
				scale.X = -scale.X
			}
			if i%2 == 1 {
				scale.Z = -scale.Z
			}
			def.Meshes = append(def.Meshes, b3.CompoundMeshDef{
				Mesh: mesh,
				Transform: b3.Transform{
					P: b3.Vec3{
						X: (float32(2*i-houseCount) + 0.5) * plot,
						Y: tileExtent / 2,
						Z: (float32(2*j-houseCount) + 0.5) * plot,
					},
					Q: b3.MakeQuatFromAxisAngle(b3.Vec3AxisY(), between(random, -math.Pi, math.Pi)),
				},
				Scale:     scale,
				Materials: []b3.SurfaceMaterial{walls, roof},
			})
		}
	}
}

// newHouseMesh makes four walls and a roof. The first material is for the walls
// and the second is for the roof.
func newHouseMesh() *b3.MeshData {
	const (
		x, z, eaves, ridge = 4, 3, 3, 5
		foot               = -1 // below the floor, so the walls have no gap
		wall, roof         = 0, 1
	)
	def := b3.MeshDef{IdentifyEdges: true, Vertices: []b3.Vec3{
		{X: -x, Y: foot, Z: -z}, {X: x, Y: foot, Z: -z}, {X: x, Y: foot, Z: z}, {X: -x, Y: foot, Z: z},
		{X: -x, Y: eaves, Z: -z}, {X: x, Y: eaves, Z: -z}, {X: x, Y: eaves, Z: z}, {X: -x, Y: eaves, Z: z},
		{X: -x, Y: ridge}, {X: x, Y: ridge},
	}}
	addFace := func(material uint8, corners ...int32) {
		for i := 2; i < len(corners); i++ {
			def.Indices = append(def.Indices, corners[0], corners[i-1], corners[i])
			def.MaterialIndices = append(def.MaterialIndices, material)
		}
	}
	addFace(wall, 3, 2, 6, 7)
	addFace(wall, 1, 0, 4, 5)
	addFace(wall, 2, 1, 5, 9, 6)
	addFace(wall, 0, 3, 7, 8, 4)
	addFace(roof, 7, 6, 9, 8)
	addFace(roof, 5, 4, 8, 9)
	mesh, err := b3.CreateMesh(&def)
	if err != nil {
		panic(err)
	}
	return mesh
}

func (s *village) Step() {
	if s.Context.IsKeyPressed(KeyT) {
		s.follow = !s.follow
	}
	s.mover.updateFromKeys(s.Context)
	if s.follow {
		s.Context.Camera.Pivot = s.mover.position
	}
	if s.isStressed {
		s.runStress()
	}
	s.moveProbe()
	s.runProbe()
	s.Base.Step()
}

const (
	probeShapeRadius   = 0.25
	probeOverlapRadius = 0.3
)

var probePath = b3.Vec3{X: 10, Y: -40, Z: -5}

// shapeProbe is where the moving sphere starts, and overlapProbe is where the
// still sphere is.
func (s *village) shapeProbe() b3.Pos { return s.probe.Sub(b3.Vec3{X: 1, Z: 1}) }
func (s *village) overlapProbe() b3.Pos {
	return b3.Vec3{X: s.probe.X - 1, Y: 2, Z: s.probe.Z - 1}
}

// moveProbe scans the village line by line.
func (s *village) moveProbe() {
	const speed, lineDistance = 2, 8
	s.probe.X += speed / s.Context.Settings.Hertz
	if s.probe.X > s.edge {
		s.probe.X = -s.edge
		s.probe.Z += lineDistance
	}
	if s.probe.Z > s.edge {
		s.probe.Z = -s.edge
	}
}

func (s *village) runProbe() {
	filter := b3.DefaultQueryFilter()
	s.ray = s.World.CastRayClosest(s.probe, probePath, filter).CastHit

	s.shape = b3.CastHit{}
	sphere := b3.ShapeProxy{Points: []b3.Vec3{{}}, Radius: probeShapeRadius}
	s.World.CastShape(s.shapeProbe(), &sphere, probePath, filter, func(hit b3.CastHit) float32 {
		s.shape = hit
		return hit.Fraction
	})

	s.overlaps = false
	sphere.Radius = probeOverlapRadius
	s.World.OverlapShape(s.overlapProbe(), &sphere, filter, func(b3.ShapeId) bool {
		s.overlaps = true
		return false
	})
}

// createStress makes the queries. The seed is fixed, so that two runs compare.
func (s *village) createStress() {
	random := rand.New(rand.NewPCG(9, 10))
	place := func(low, high float32) b3.Vec3 {
		return randomVec3(random, b3.Vec3{X: -s.edge, Y: low, Z: -s.edge}, b3.Vec3{X: s.edge, Y: high, Z: s.edge})
	}
	s.rays, s.boxes = nil, nil
	for range s.rayCount {
		translation := randomVec3(random, b3.Vec3{X: -10, Y: -40, Z: -10}, b3.Vec3{X: 10, Y: -40, Z: 10})
		s.rays = append(s.rays, [2]b3.Vec3{place(probeHeight, probeHeight), translation})
	}
	for range s.boxCount {
		center := place(0, 8)
		extents := randomVec3(random, b3.Vec3{X: 0.5, Y: 0.5, Z: 0.5}, b3.Vec3{X: 4, Y: 4, Z: 4})
		s.boxes = append(s.boxes, b3.AABB{LowerBound: center.Sub(extents), UpperBound: center.Add(extents)})
	}
}

func (s *village) runStress() {
	filter := b3.DefaultQueryFilter()
	s.stress = stressResult{}
	start := time.Now()
	for _, ray := range s.rays {
		if s.World.CastRayClosest(ray[0], ray[1], filter).Hit {
			s.stress.rayHits++
		}
	}
	s.stress.rayTime = time.Since(start)

	start = time.Now()
	for _, box := range s.boxes {
		s.World.OverlapAABB(box, filter, func(shapeId b3.ShapeId) bool {
			s.stress.shapes++
			s.stress.children += countChildren(shapeId, box)
			return true
		})
	}
	s.stress.boxTime = time.Since(start)
}

// countChildren looks inside a compound. A query of the world finds only the
// compound as a whole.
func countChildren(shapeId b3.ShapeId, box b3.AABB) int {
	if shapeId.GetType() != b3.CompoundShape {
		return 0
	}
	count := 0
	toLocal := b3.InvertTransform(shapeId.GetBody().GetTransform())
	b3.QueryCompound(shapeId.GetCompound(), b3.AABBTransform(toLocal, box), func(int) bool {
		count++
		return true
	})
	return count
}

func (s *village) Panel(c Controls) {
	const maxQueries = 10000
	changed := c.Checkbox("Query stress", &s.isStressed)
	changed = c.IntSlider("Rays", &s.rayCount, 1, maxQueries) || changed
	changed = c.IntSlider("Box queries", &s.boxCount, 1, maxQueries) || changed
	if changed && s.isStressed {
		s.createStress()
	}
}

func (s *village) Render() {
	s.Base.Render()
	s.mover.draw(&s.Base)
	s.Print("W, A, S, D: walk, Space: jump, Shift: run, Q: walk slowly, T: follow (%t)", s.follow)
	s.Print("shapes in the compound: %d", s.compound.ChildCount())
	s.drawHit("ray", s.probe, s.ray)
	s.drawHit("sphere", s.shapeProbe(), s.shape)
	if draw := s.Context.Draw.DrawSphere; draw != nil {
		if s.shape.ShapeId.IsValid() {
			draw(s.shapeProbe().Add(probePath.Mul(s.shape.Fraction)), probeShapeRadius, b3.ColorOrchid, 1)
		}
		color := b3.ColorDarkSeaGreen
		if s.overlaps {
			color = b3.ColorDarkMagenta
		}
		draw(s.overlapProbe(), probeOverlapRadius, color, 1)
	}
	if s.isStressed {
		milliseconds := func(d time.Duration) float64 { return d.Seconds() * 1000 }
		s.Print("%d rays: %d hits, %.2f ms", len(s.rays), s.stress.rayHits, milliseconds(s.stress.rayTime))
		s.Print("%d boxes: %d shapes with %d children, %.2f ms",
			len(s.boxes), s.stress.shapes, s.stress.children, milliseconds(s.stress.boxTime))
	}
}

func (s *village) drawHit(name string, origin b3.Pos, hit b3.CastHit) {
	s.DrawLine(origin, origin.Add(probePath), b3.ColorAliceBlue)
	if !hit.ShapeId.IsValid() {
		s.Print("%s: no hit", name)
		return
	}
	s.DrawPoint(hit.Point, b3.ColorLightCoral)
	s.DrawLine(hit.Point, hit.Point.Add(hit.Normal.Mul(0.5)), b3.ColorYellow)
	s.Print("%s: child %d, triangle %d, material %d", name, hit.ChildIndex, hit.TriangleIndex, hit.UserMaterialId)
}
