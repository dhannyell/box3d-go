package b3

import (
	"errors"
	"hash/fnv"
	"math"
	"testing"
)

// heightField creates a ready or a random height field.
func (a *traceArgs) heightField() *HeightFieldData {
	def := HeightFieldDef{Scale: a.v3(), MinHeight: a.f(), MaxHeight: a.f(), CountX: int(a.f()), CountZ: int(a.f())}
	options := int(a.f())
	makeHoles := options/8%2 != 0
	var h *HeightFieldData
	switch options % 8 {
	case 0:
		h, _ = CreateGridHeightField(def.CountX, def.CountZ, def.Scale, makeHoles)
	case 1:
		h, _ = CreateWaveHeightField(def.CountX, def.CountZ, def.Scale, a.f(), a.f(), makeHoles)
	default:
		def.ClockwiseWinding = options/16%2 != 0
		def.Heights, a.in = a.in[:def.CountX*def.CountZ], a.in[def.CountX*def.CountZ:]
		for _, material := range a.in {
			def.MaterialIndices = append(def.MaterialIndices, uint8(material))
		}
		h, _ = CreateHeightField(&def)
	}
	a.in = nil
	return h
}

// traceQueryHeightField asks one height field every query.
func traceQueryHeightField(a *traceArgs) []float32 {
	pick, p1, extent, translation, transform := int(a.f()), a.v3(), a.v3(), a.v3(), a.transform()
	radius, maxFraction := a.f(), a.f()
	h := a.heightField()
	p2 := p1.Add(extent)
	points := []Vec3{p1, p2, {X: p2.X, Y: p1.Y, Z: p1.Z - extent.Z}, {X: p1.X, Y: p1.Y - extent.Y, Z: p1.Z}}

	out := flat(h.AABB(), ComputeHeightFieldAABB(h, transform))
	out = append(out, flatMeshCast(RayCastHeightField(h, &RayCastInput{Origin: p1, Translation: translation, MaxFraction: maxFraction}))...)
	proxy := ShapeProxy{Points: points[:1+pick%4], Radius: radius}
	out = append(out, flatMeshCast(ShapeCastHeightField(h, &ShapeCastInput{
		Proxy: proxy, Translation: translation, MaxFraction: maxFraction, CanEncroach: pick/4%2 != 0,
	}))...)
	out = append(out, flat(OverlapHeightField(h, transform, &proxy), OverlapHeightField(h, TransformIdentity(), &proxy))...)

	planeCount, planes := 0, fnv.New64a()
	collideMoverAndHeightField(h, &Capsule{Center1: p1, Center2: p2, Radius: radius}, func(result PlaneResult) bool {
		planeCount++
		hashValues(planes, result.Plane, result.Point)
		hashInts(planes, result.TriangleIndex, result.MaterialIndex)
		return true
	})
	out = append(out, flat(planeCount, planes.Sum64())...)

	count, triangles := 0, fnv.New64a()
	QueryHeightField(h, AABB{LowerBound: Min(p1, p2), UpperBound: Max(p1, p2)}, func(index int, triangle [3]Vec3) bool {
		count++
		hashInts(triangles, index)
		hashValues(triangles, triangle)
		return true
	})
	out = append(out, flat(count, triangles.Sum64())...)

	edgeCount, edges := 0, fnv.New64a()
	for i := range 2 * (h.CountX() - 1) * (h.CountZ() - 1) {
		material := h.triangleMaterialIndex(i)
		hashInts(edges, material)
		if material == int(HeightFieldHole) {
			continue
		}
		hashValues(edges, h.triangle(i))
		for k := range 3 {
			normal, ok := h.neighborNormal(i, k)
			if ok {
				edgeCount++
			}
			hashValues(edges, normal)
			convex := 0
			if h.isConvexVertex(i, k) {
				convex = 1
			}
			hashInts(edges, convex)
			edgeCount += 1000 * convex
		}
	}
	return append(out, flat(edgeCount, edges.Sum64())...)
}

// pickHeightField returns one of the ready or bumpy height fields.
func pickHeightField(pick, least int) *HeightFieldData {
	countX, countZ := least+pick/8%12, least+pick/96%12
	scale := Vec3{
		X: 0.6 + float32(0.3*float32(pick/5%4)),
		Y: 0.5 + float32(0.5*float32(pick/7%3)),
		Z: 0.6 + float32(0.3*float32(pick/11%4)),
	}
	var h *HeightFieldData
	switch pick % 4 {
	case 0:
		h, _ = CreateGridHeightField(countX, countZ, scale, pick/4%2 != 0)
	case 1:
		h, _ = CreateWaveHeightField(countX, countZ, scale, float32(0.05*float32(pick/13%5)), float32(0.04*float32(pick/17%6)), pick/4%2 != 0)
	default:
		def := HeightFieldDef{
			Scale: scale, CountX: countX, CountZ: countZ, MinHeight: 0.05, MaxHeight: 0.5,
			ClockwiseWinding: pick%4 == 3 && pick/4%3 == 0,
		}
		for i := range countX * countZ {
			step := (7*(i/countX) + 5*(i%countX)*(i%countX) + pick) % (1 + pick/19%7)
			def.Heights = append(def.Heights, float32(0.1*float32(step)))
		}
		for i := range (countX - 1) * (countZ - 1) {
			material := uint8((i + pick) % 6)
			if i%9 == 5 {
				material = HeightFieldHole
			}
			def.MaterialIndices = append(def.MaterialIndices, material)
		}
		h, _ = CreateHeightField(&def)
	}
	return h
}

func TestCreateHeightFieldReportsInvalidDefinitions(t *testing.T) {
	nan := float32(math.NaN())
	one := Vec3{X: 1, Y: 1, Z: 1}
	for name, def := range map[string]HeightFieldDef{
		"one row":               {Heights: make([]float32, 2), Scale: one, CountX: 2, CountZ: 1},
		"too many points":       {Scale: one, CountX: math.MaxInt32, CountZ: math.MaxInt32},
		"a missing height":      {Heights: make([]float32, 3), Scale: one, CountX: 2, CountZ: 2},
		"an extra material":     {Heights: make([]float32, 4), MaterialIndices: make([]uint8, 2), Scale: one, CountX: 2, CountZ: 2},
		"a scale of zero":       {Heights: make([]float32, 4), Scale: Vec3{X: 1, Z: 1}, CountX: 2, CountZ: 2},
		"limits that cross":     {Heights: make([]float32, 4), Scale: one, CountX: 2, CountZ: 2, MinHeight: 1},
		"a limit not a number":  {Heights: make([]float32, 4), Scale: one, CountX: 2, CountZ: 2, MaxHeight: nan},
		"a height not a number": {Heights: []float32{0, 0, nan, 0}, Scale: one, CountX: 2, CountZ: 2},
	} {
		if h, err := CreateHeightField(&def); !errors.Is(err, ErrInvalidHeightField) || h != nil {
			t.Errorf("%s: got %v and %v, want ErrInvalidHeightField", name, h, err)
		}
	}
	_, emptyGrid := CreateGridHeightField(0, 4, one, true)
	_, emptyWave := CreateWaveHeightField(4, -1, one, 1, 1, true)
	for _, err := range []error{emptyGrid, emptyWave} {
		if !errors.Is(err, ErrInvalidHeightField) {
			t.Errorf("got %v, want ErrInvalidHeightField", err)
		}
	}
}

func TestInvalidHeightFieldShapesPanic(t *testing.T) {
	h, err := CreateGridHeightField(4, 4, Vec3{X: 1, Y: 1, Z: 1}, false)
	if err != nil {
		t.Fatal(err)
	}
	worldId := createTestWorld(t)
	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	body := CreateBody(worldId, &bodyDef)
	if got := CreateHeightFieldShape(body, &shapeDef, h).GetHeightField(); got != h {
		t.Errorf("the shape has the height field %p, want %p", got, h)
	}
	bodyDef.Type = KinematicBody
	moving := CreateBody(worldId, &bodyDef)
	expectPanic(t, "a shape without a height field", func() { CreateHeightFieldShape(body, &shapeDef, nil) })
	expectPanic(t, "a height field that moves", func() { CreateHeightFieldShape(moving, &shapeDef, h) })
	expectPanic(t, "a body with a height field that starts to move", func() { body.SetType(DynamicBody) })
}

// A callback that returns false stops the query, also between the two triangles
// of a cell. A box far larger than the terrain still works.
func TestQueryHeightFieldStops(t *testing.T) {
	h, err := CreateGridHeightField(3, 3, Vec3{X: 1, Y: 1, Z: 1}, false)
	if err != nil {
		t.Fatal(err)
	}
	everything := AABB{LowerBound: Vec3{X: -1e30, Y: -1e30, Z: -1e30}, UpperBound: Vec3{X: 1e30, Y: 1e30, Z: 1e30}}
	for _, limit := range []int{1, 2, 3, 8} {
		count := 0
		QueryHeightField(h, everything, func(int, [3]Vec3) bool { count++; return count < limit })
		if count != limit {
			t.Errorf("the query calls the function %d times, want %d", count, limit)
		}
	}
}

func TestHeightFieldsDoNotAllocate(t *testing.T) {
	h, err := CreateWaveHeightField(20, 20, Vec3{X: 0.5, Y: 0.1, Z: 0.5}, 0.15, 0.1, false)
	if err != nil {
		t.Fatal(err)
	}
	worldId := createTestWorld(t)
	groundDef, bodyDef, shapeDef := DefaultBodyDef(), DefaultBodyDef(), DefaultShapeDef()
	groundDef.Position = Vec3{X: -4, Z: -4}
	ground := CreateBody(worldId, &groundDef)
	CreateHeightFieldShape(ground, &shapeDef, h)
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

	proxy := ShapeProxy{Points: []Vec3{{X: 4, Y: 1, Z: 4}, {X: 4, Y: 2, Z: 4}}, Radius: 0.5}
	mover := &Capsule{Center1: Vec3{X: 4, Y: 0.3, Z: 4}, Center2: Vec3{X: 4, Y: 1.3, Z: 4}, Radius: 0.5}
	down := Vec3{X: 3, Y: -10}
	hits := 0
	frame := func() {
		worldId.Step(1.0/60, 4)
		if RayCastHeightField(h, &RayCastInput{Origin: Vec3{X: 2, Y: 5, Z: 4}, Translation: down, MaxFraction: 1}).Hit {
			hits++
		}
		if ShapeCastHeightField(h, &ShapeCastInput{Proxy: proxy, Translation: down, MaxFraction: 1}).Hit {
			hits++
		}
		if !OverlapHeightField(h, TransformIdentity(), &proxy) {
			hits++
		}
		collideMoverAndHeightField(h, mover, func(PlaneResult) bool { hits++; return false })
	}
	if n := testing.AllocsPerRun(60, frame); n != 0 || hits != 4*61 {
		t.Errorf("a frame with a height field allocates %v times and hits %d times, want 0 and %d", n, hits, 4*61)
	}
}
