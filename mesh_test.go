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
