package b3

import (
	"errors"
	"hash/fnv"
	"math"
	"testing"
)

// traceMesh creates a ready shape, or triangles on a coarse grid that overlap
// and share vertices. It returns nil for a mesh that is not valid.
func (a *traceArgs) mesh() *MeshData {
	kind, pick := int(a.f()), int(a.f())
	size, center := a.v3(), a.v3()
	xCount, zCount := 1+pick%7, 1+pick/7%5
	var m *MeshData
	switch kind {
	case 0:
		m, _ = CreateGridMesh(xCount, zCount, size.X, 1+pick/35%4, pick/140%2 != 0)
	case 1:
		m, _ = CreateWaveMesh(xCount, zCount, size.X, size.Y, 0.5*size.Z, float32(0.3*size.Y))
	case 2:
		m, _ = CreateTorusMesh(2+xCount, 2+zCount, 1+size.X, size.Y)
	case 3:
		m, _ = CreateBoxMesh(center, size, pick%2 != 0)
	case 4:
		m, _ = CreateHollowBoxMesh(center, size)
	case 5:
		m, _ = CreatePlatformMesh(center, size.X, size.Y, size.Z)
	default:
		def := MeshDef{
			UseMedianSplit:   pick/132%2 != 0,
			IdentifyEdges:    pick/264%4 != 0,
			ClockwiseWinding: pick/1056%2 != 0,
		}
		if weld := pick / 44 % 3; weld == 1 {
			def.WeldTolerance = 0.01
		} else if weld == 2 {
			def.WeldTolerance = 0.5
		}
		vertexCount := 3 + pick%22
		for range vertexCount {
			def.Vertices = append(def.Vertices, a.v3())
		}
		for len(a.in) > 0 {
			for range 3 {
				def.Indices = append(def.Indices, int32(int(a.f())%vertexCount))
			}
			if material := int(a.f()) % 9; pick/22%2 != 0 {
				def.MaterialIndices = append(def.MaterialIndices, uint8(material))
			}
		}
		m, _ = CreateMesh(&def)
	}
	return m
}

// traceCreateMesh lists the numbers of a mesh, and hashes its arrays.
func traceCreateMesh(a *traceArgs) []float32 {
	m := a.mesh()
	if m == nil {
		return []float32{0}
	}
	arrays, edges := fnv.New64a(), fnv.New64a()
	hashValues(arrays, m.nodes, m.vertices, m.triangles, m.materialIndices)
	hashValues(edges, m.edgeAngles, m.vertexFlags, m.ringStarts, m.rings)
	return flat(m.AABB(), m.SurfaceArea(), m.Height(), m.MaterialCount(), len(m.DegenerateTriangles()),
		len(m.nodes), len(m.Vertices()), len(m.Triangles()), arrays.Sum64(), edges.Sum64())
}

func flatMeshCast(o CastOutput) []float32 {
	return flat(o.Hit, o.Fraction, o.TriangleIndex, o.MaterialIndex, o.Point, o.Normal)
}

// traceQueryMesh asks one mesh every query.
func traceQueryMesh(a *traceArgs) []float32 {
	scale, pick := a.v3(), int(a.f())
	p1, extent, translation, transform := a.v3(), a.v3(), a.v3(), a.transform()
	radius, maxFraction := a.f(), a.f()
	a.in = a.in[2:]
	data := a.mesh()
	if data == nil {
		return []float32{0}
	}
	mesh := &Mesh{Data: data, Scale: scale}
	p2 := p1.Add(extent)
	points := []Vec3{p1, p2, {X: p2.X, Y: p1.Y, Z: p1.Z - extent.Z}, {X: p1.X, Y: p1.Y - extent.Y, Z: p1.Z}}

	out := flat(ComputeMeshAABB(mesh, transform))
	out = append(out, flatMeshCast(RayCastMesh(mesh, &RayCastInput{Origin: p1, Translation: translation, MaxFraction: maxFraction}))...)
	proxy := ShapeProxy{Points: points[:1+pick%4], Radius: radius}
	out = append(out, flatMeshCast(ShapeCastMesh(mesh, &ShapeCastInput{
		Proxy: proxy, Translation: translation, MaxFraction: maxFraction, CanEncroach: pick/4%2 != 0,
	}))...)
	out = append(out, flat(OverlapMesh(mesh, transform, &proxy), OverlapMesh(mesh, TransformIdentity(), &proxy))...)

	planeCount, planes := 0, fnv.New64a()
	collideMoverAndMesh(mesh, &Capsule{Center1: p1, Center2: p2, Radius: radius}, func(result PlaneResult) bool {
		planeCount++
		hashValues(planes, result.Plane, result.Point)
		hashInts(planes, result.TriangleIndex, result.MaterialIndex)
		return true
	})
	out = append(out, flat(planeCount, planes.Sum64())...)

	count, limit, triangles := 0, 2, fnv.New64a()
	if pick/8%2 != 0 {
		limit = 1000
	}
	QueryMesh(mesh, AABB{LowerBound: Min(p1, p2), UpperBound: Max(p1, p2)}, func(index int, triangle [3]Vec3) bool {
		count++
		hashInts(triangles, index)
		hashValues(triangles, triangle)
		return count != limit
	})
	out = append(out, flat(count, triangles.Sum64())...)

	triangleIndex := pick / 16 % len(data.triangles)
	t := mesh.scaled(mesh.vertices(triangleIndex))
	faceNormal := makeNormalFromPoints(t[0], t[1], t[2])
	if mesh.isReflected() {
		faceNormal = Neg(faceNormal)
	}
	tilted := faceNormal.Add(translation.Normalize().Mul(0.3)).Normalize()
	for k := range 3 {
		normal, ok := mesh.neighborNormal(triangleIndex, k)
		out = append(out, flat(ok, normal, mesh.isConvexVertex(triangleIndex, k),
			mesh.isInVertexRing(triangleIndex, k, faceNormal, 0.01),
			mesh.isInVertexRing(triangleIndex, k, tilted, 0.01),
			mesh.isInVertexRing(triangleIndex, k, tilted, 0.2),
			mesh.isInVertexRing(triangleIndex, k, Neg(faceNormal), 0.2))...)
	}
	return out
}

// traceCollideMesh collides one mesh with a sphere or a hull.
func traceCollideMesh(a *traceArgs) []float32 {
	scale, options, capacity := a.v3(), int(a.f()), int(a.f())
	var other geometry
	if options&1 != 0 {
		other = geometry{shapeType: SphereShape, sphere: *a.sphere()}
	} else {
		other = geometry{shapeType: HullShape, hull: a.convex()}
	}
	transform := a.transform()
	var data *MeshData
	if options&8 != 0 {
		data, _ = CreateWaveMesh(24, 24, 0.1, float32(0.02*float32(options/16%3)), 0.2, 0.3)
	} else {
		data = a.mesh()
	}
	if data == nil {
		return []float32{0}
	}
	manifolds := collideMesh(&Mesh{Data: data, Scale: scale}, &other, transform, options&2 != 0, options&4 != 0, capacity)
	out := flat(len(manifolds))
	for i := range manifolds {
		m := &manifolds[i]
		out = append(out, flat(m.Normal, m.PointCount)...)
		for _, p := range m.Points[:m.PointCount] {
			out = append(out, flat(p.AnchorA, p.AnchorB, p.Separation, uint64(p.FeatureId), p.TriangleIndex,
				int(p.TriangleFeature), int(p.MeshFlags))...)
		}
	}
	return out
}

// pickMesh returns one of the ready meshes and a scale.
func pickMesh(pick int) (*MeshData, Vec3) {
	scale := Vec3{X: 1, Y: 0.5 + float32(0.5*float32(pick/7%3)), Z: 1}
	if pick/5%4 == 0 {
		scale.X = -1
	}
	if pick/11%3 == 0 {
		scale.Z = 1.5
	}
	size := 1 + float32(0.2*float32(pick/3%3))
	args := traceArgs{in: []float32{float32(pick % 6), float32(pick / 6), size, 0.4, 0.6, 0, 0, 0}}
	return args.mesh(), scale
}

func pickMaterials(pick int) []SurfaceMaterial {
	materials := make([]SurfaceMaterial, 16)
	for i := range materials {
		material := DefaultSurfaceMaterial()
		material.Friction = float32(0.3 * float32((pick+i)%4))
		if (pick+i)%3 == 0 {
			material.Restitution = 0.5
		}
		if (pick+i)%5 == 0 {
			material.RollingResistance = 0.1
		}
		if (pick+i)%6 == 0 {
			material.TangentVelocity = Vec3{X: 2, Z: 1}
		}
		material.UserMaterialId = uint64(10 + (pick+i)%80)
		materials[i] = material
	}
	return materials
}

// createWorldMesh adds a mesh. A terrain and a compound take its place most of
// the time.
func createWorldMesh(body BodyId, pick int, ground traceGround) {
	materials := pickMaterials(pick)[:4]
	def := DefaultShapeDef()
	if pick%3 != 0 {
		def.Materials = materials[:1+pick/3%4]
	}
	def.BaseMaterial = materials[1]
	def.IsSensor = pick%7 == 0
	def.EnableSensorEvents = pick%2 == 0
	def.EnableContactEvents = pick%5 != 0
	def.EnableHitEvents = pick%4 == 0
	def.EnablePreSolveEvents = pick%7 == 0
	if ground == compoundGround && pick%11 != 0 {
		def.IsSensor = false
		CreateBakedCompoundShape(body, &def, pickCompound(pick/16, 1+pick%24, 0.6))
		return
	}
	if ground == terrainGround && pick%11 != 0 {
		CreateHeightFieldShape(body, &def, pickHeightField(pick/16, 2))
		return
	}
	mesh, scale := pickMesh(pick / 16)
	CreateMeshShape(body, &def, mesh, scale)
}

// askMeshes asks the world, a body and its shapes every query that a mesh
// answers.
func askMeshes(worldId WorldId, target BodyId, pick int) []float32 {
	log := queryLog{digest: fnv.New64a(), mode: pick % 5}
	filter := DefaultQueryFilter()
	origin, translation := pickPlace(pick/5, 0.9), pickPlace(pick/1225, 2.3)
	proxy := ShapeProxy{Points: MakeBoxHull(0.5, 0.3, 0.4).Points()}
	if pick%3 == 0 {
		proxy.Points = proxy.Points[:1]
	}
	if pick%2 != 0 {
		proxy.Radius = 0.2
	}
	mover := Capsule{Center1: Vec3{Y: -0.4}, Center2: Vec3{X: 0.1, Y: 0.4}, Radius: 0.3}
	pose, end := target.GetTransform(), origin.Add(translation)

	worldId.OverlapAABB(AABB{LowerBound: Min(origin, end), UpperBound: Max(origin, end)}, filter, log.overlap)
	worldId.OverlapShape(origin, &proxy, filter, log.overlap)
	worldId.CastRay(origin, translation, filter, log.cast)
	closest := worldId.CastRayClosest(origin, translation, filter)
	log.hit(closest.CastHit, closest.ChildIndex)
	worldId.CastShape(origin, &proxy, translation, filter, log.cast)
	// The reference can only stop between two shapes, not between two planes.
	log.mode = 0
	worldId.CollideMover(origin, &mover, filter, log.plane)
	out := flat(worldId.CastMover(origin, &mover, translation, filter, nil))

	towards := MulAdd(pose.P.Sub(origin), 0.2, translation)
	out = append(out, flatBodyCast(target.CastRay(origin, towards, filter, 1, pose))...)
	out = append(out, flatBodyCast(target.CastShape(origin, &proxy, towards, filter, 1, pick%2 == 0, pose))...)
	out = append(out, flat(target.OverlapShape(origin, &proxy, filter, pose))...)
	for _, shapeId := range target.GetShapes() {
		output := shapeId.RayCast(origin, towards)
		hashValues(log.digest, output.Point, output.Normal, output.Fraction)
	}
	return append(out, flat(log.count, log.digest.Sum64())...)
}

func TestCreateMeshReportsInvalidDefinitions(t *testing.T) {
	nan := float32(math.NaN())
	square := []Vec3{{}, {X: 1}, {X: 1, Z: 1}, {Z: 1}}
	for name, def := range map[string]MeshDef{
		"no triangle":       {Vertices: square},
		"half a triangle":   {Vertices: square, Indices: []int32{0, 1}},
		"a missing vertex":  {Vertices: square, Indices: []int32{0, 1, 4}},
		"a negative index":  {Vertices: square, Indices: []int32{0, 1, -1}},
		"materials":         {Vertices: square, Indices: []int32{0, 1, 2}, MaterialIndices: []uint8{0, 1}},
		"a bad tolerance":   {Vertices: square, Indices: []int32{0, 1, 2}, WeldTolerance: nan},
		"a bad vertex":      {Vertices: []Vec3{{}, {X: nan}, {Z: 1}}, Indices: []int32{0, 1, 2}},
		"a distant vertex":  {Vertices: []Vec3{{}, {X: 2 * Huge}, {Z: 1}}, Indices: []int32{0, 1, 2}},
		"no triangle areas": {Vertices: []Vec3{{}, {X: 1}, {X: 2}}, Indices: []int32{0, 1, 2}},
	} {
		if m, err := CreateMesh(&def); !errors.Is(err, ErrInvalidMesh) || m != nil {
			t.Errorf("%s: got %v and %v, want ErrInvalidMesh", name, m, err)
		}
	}

	_, emptyGrid := CreateGridMesh(0, 4, 1, 1, true)
	_, noMaterial := CreateGridMesh(4, 4, 1, 0, true)
	_, emptyWave := CreateWaveMesh(4, 0, 1, 1, 1, 1)
	_, flatTorus := CreateTorusMesh(2, 8, 2, 1)
	for _, err := range []error{emptyGrid, noMaterial, emptyWave, flatTorus} {
		if !errors.Is(err, ErrInvalidMesh) {
			t.Errorf("got %v, want ErrInvalidMesh", err)
		}
	}
}

// A character queries the level many times in each frame.
func TestMeshQueriesDoNotAllocate(t *testing.T) {
	data, err := CreateWaveMesh(20, 20, 0.5, 0.5, 0.2, 0.2)
	if err != nil {
		t.Fatal(err)
	}
	mesh := &Mesh{Data: data, Scale: Vec3{X: 1, Y: 1, Z: 1}}
	points := []Vec3{{Y: 1}, {Y: 2}}
	mover := &Capsule{Center1: Vec3{Y: 0.3}, Center2: Vec3{Y: 1.3}, Radius: 0.5}
	hits := 0
	queries := func() {
		if RayCastMesh(mesh, &RayCastInput{Origin: Vec3{Y: 5}, Translation: Vec3{Y: -10}, MaxFraction: 1}).Hit {
			hits++
		}
		proxy := ShapeProxy{Points: points, Radius: 0.5}
		if ShapeCastMesh(mesh, &ShapeCastInput{Proxy: proxy, Translation: Vec3{Y: -10}, MaxFraction: 1}).Hit {
			hits++
		}
		if !OverlapMesh(mesh, TransformIdentity(), &proxy) {
			hits++
		}
		collideMoverAndMesh(mesh, mover, func(PlaneResult) bool { hits++; return false })
	}
	if n := testing.AllocsPerRun(10, queries); n != 0 || hits < 33 {
		t.Errorf("the queries allocate %v times and hit %d times, want 0 and at least 33", n, hits)
	}
}

// The edges between the triangles of a flat floor must not add contact points
// or tilt the normal.
func TestFlatMeshActsAsOnePlane(t *testing.T) {
	data, err := CreateGridMesh(8, 8, 0.5, 1, true)
	if err != nil {
		t.Fatal(err)
	}
	mesh := &Mesh{Data: data, Scale: Vec3{X: 1, Y: 1, Z: 1}}
	pose := Transform{P: Vec3{X: 0.1, Y: 0.499, Z: 0.1}, Q: QuatIdentity()}
	up := Vec3AxisY()

	manifolds := CollideMeshAndHull(mesh, MakeCubeHull(0.5), pose, true, true)
	if len(manifolds) != 1 || manifolds[0].Normal != up || manifolds[0].PointCount != 4 {
		t.Errorf("a box on a flat floor has the manifolds %v, want one with the normal up and four points", manifolds)
	}
	manifolds = CollideMeshAndSphere(mesh, &Sphere{Radius: 0.5}, pose, true, true)
	if len(manifolds) != 1 || manifolds[0].Normal != up || manifolds[0].PointCount != 1 {
		t.Errorf("a ball on a flat floor has the manifolds %v, want one with the normal up and one point", manifolds)
	}
}

func TestMeshContactsDoNotAllocate(t *testing.T) {
	worldId := createTestWorld(t)
	mesh, err := CreateWaveMesh(20, 20, 0.5, 0.1, 0.3, 0.2)
	if err != nil {
		t.Fatal(err)
	}
	groundDef, bodyDef, shapeDef := DefaultBodyDef(), DefaultBodyDef(), DefaultShapeDef()
	ground := CreateBody(worldId, &groundDef)
	CreateMeshShape(ground, &shapeDef, mesh, Vec3{X: 1, Y: 1, Z: 1})
	bodyDef.Type = DynamicBody
	bodyDef.EnableSleep = false
	shapeDef.BaseMaterial.TangentVelocity = Vec3{X: 1}
	for i := range 3 {
		bodyDef.Position = Vec3{X: 2 * float32(i-1), Y: 1}
		body := CreateBody(worldId, &bodyDef)
		CreateHullShape(body, &shapeDef, MakeCubeHull(0.5))
	}
	for range 120 {
		worldId.Step(1.0/60, 4)
	}
	if len(ground.GetContactData()) != 3 {
		t.Fatal("the boxes do not touch the ground")
	}
	if n := testing.AllocsPerRun(60, func() { worldId.Step(1.0/60, 4) }); n != 0 {
		t.Errorf("a step with mesh contacts allocates %v times, want 0", n)
	}
}

func TestInvalidMeshShapesPanic(t *testing.T) {
	mesh, err := CreateBoxMesh(Vec3{}, Vec3{X: 1, Y: 1, Z: 1}, true)
	if err != nil {
		t.Fatal(err)
	}
	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	body := CreateBody(createTestWorld(t), &bodyDef)
	shapeDef.Materials = []SurfaceMaterial{DefaultSurfaceMaterial()}
	shapeId := CreateMeshShape(body, &shapeDef, mesh, Vec3{X: 1, Y: 1, Z: 1})
	nan := Vec3{X: float32(math.NaN())}

	expectPanic(t, "a shape without a mesh", func() { CreateMeshShape(body, &shapeDef, nil, Vec3{X: 1, Y: 1, Z: 1}) })
	expectPanic(t, "a scale that is not a number", func() { shapeId.SetMesh(mesh, nan) })
	expectPanic(t, "a material that the shape does not have", func() { shapeId.GetMeshSurfaceMaterial(1) })
	expectPanic(t, "a friction below zero", func() { shapeId.SetMeshMaterial(SurfaceMaterial{Friction: -1}, 0) })
	expectPanic(t, "the closest point of a mesh", func() { shapeId.GetClosestPoint(Vec3{}) })
}
