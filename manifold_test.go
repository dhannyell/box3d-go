package b3

import "testing"

func traceFindIncidentFace(a *traceArgs) []float32 {
	normal := a.v3()
	hull := a.hull()
	if hull == nil {
		return []float32{0}
	}
	var out []float32
	for i := range hull.Points() {
		out = append(out, flat(findIncidentFace(hull, normal, i))...)
	}
	return out
}

func traceClipPolygon(a *traceArgs) []float32 {
	refPlane := a.plane()
	var planes [3]Plane
	for i := range planes {
		planes[i] = a.plane()
	}
	count := int(a.f())
	polygon := make([]clipVertex, count)
	for i := range polygon {
		position := a.v3()
		polygon[i] = clipVertex{
			position:   position,
			separation: planeSeparation(refPlane, position),
			pair:       makeFeaturePair(featureShapeB, 2*i, featureShapeB, 2*((i+1)%count)),
		}
	}

	var out []float32
	for i, plane := range planes {
		polygon = clipPolygon(nil, polygon, plane, 200+i, refPlane)
		out = append(out, flat(len(polygon))...)
		for _, v := range polygon {
			ids := uint64(v.pair.id())<<32 | uint64(v.pair.flip().id())
			out = append(out, flat(v.position, v.separation, ids)...)
		}
		if len(polygon) < 3 {
			break
		}
	}
	return out
}

// convex reads a box or a cloud.
func (a *traceArgs) convex() *HullData {
	count := int(a.f())
	if count == 0 {
		return MakeTransformedBoxHull(a.f(), a.f(), a.f(), a.transform())
	}
	points := make([]Vec3, count)
	for i := range points {
		points[i] = a.v3()
	}
	hull, err := CreateHull(points, MaxHullVertices)
	if err != nil {
		panic(err)
	}
	return hull
}

func flatManifold(m LocalManifold) []float32 {
	out := flat(m.PointCount)
	if m.PointCount > 0 {
		out = append(out, flat(m.Normal)...)
	}
	for _, p := range m.Points[:m.PointCount] {
		out = append(out, flat(p.Point, p.Separation, uint64(p.Pair.id()))...)
	}
	return out
}

func traceCollideSpheres(a *traceArgs) []float32 {
	return flatManifold(CollideSpheres(a.sphere(), a.sphere(), a.transform()))
}

func traceCollideCapsuleAndSphere(a *traceArgs) []float32 {
	return flatManifold(CollideCapsuleAndSphere(a.capsule(), a.sphere(), a.transform()))
}

func traceCollideCapsules(a *traceArgs) []float32 {
	return flatManifold(CollideCapsules(a.capsule(), a.capsule(), a.transform()))
}

func traceCollideHullAndSphere(a *traceArgs) []float32 {
	hull, sphere := a.convex(), a.sphere()
	var cache SimplexCache
	var out []float32
	for range 3 {
		out = append(out, flatManifold(CollideHullAndSphere(hull, sphere, a.transform(), &cache))...)
		out = append(out, float32(cache.Count))
	}
	return out
}

func traceCollideHullAndCapsule(a *traceArgs) []float32 {
	hull, capsule := a.convex(), a.capsule()
	var cache SimplexCache
	var out []float32
	for range 3 {
		out = append(out, flatManifold(CollideHullAndCapsule(hull, capsule, a.transform(), &cache))...)
		out = append(out, float32(cache.Count))
	}
	return out
}

func traceSeparatingAxis(a *traceArgs) []float32 {
	hullA, hullB := a.convex(), a.convex()
	transform := a.transform()
	var out []float32
	for _, earlyReturn := range []bool{false, true} {
		q := computeSeparatingAxis(hullA, hullB, transform, earlyReturn)
		for _, axis := range []separatingAxis{q.faceA, q.faceB, q.edge} {
			out = append(out, flat(axis.normal, axis.separation, axis.indexA, axis.indexB)...)
		}
		out = append(out, float32(q.separatedFeature))
	}
	return out
}

func traceCollideHulls(a *traceArgs) []float32 {
	hullA, hullB := a.convex(), a.convex()
	manual := SeparatingFeature(a.f())
	var cache SATCache
	var out []float32
	for range 4 {
		if manual != InvalidAxis {
			cache = SATCache{Type: manual}
		}
		out = append(out, flatManifold(CollideHulls(hullA, hullB, a.transform(), &cache))...)
		out = append(out, flat(cache.Separation, int(cache.Type), int(cache.IndexA), int(cache.IndexB), cache.Hit)...)
	}
	return out
}

func (a *traceArgs) triangle() *[3]Vec3 { return &[3]Vec3{a.v3(), a.v3(), a.v3()} }

func flatTriangleManifold(m TriangleManifold) []float32 {
	out := flat(len(m.Points))
	if len(m.Points) == 0 {
		return out
	}
	out = append(out, flat(m.Normal)...)
	for _, p := range m.Points {
		out = append(out, flat(p.Point, p.Separation, uint64(p.Pair.id()))...)
	}
	return append(out, float32(m.Feature))
}

func traceCollideTriangleAndSphere(a *traceArgs) []float32 {
	sphere := a.sphere()
	return flatTriangleManifold(CollideTriangleAndSphere(a.triangle(), sphere, nil))
}

func traceCollideTriangleAndCapsule(a *traceArgs) []float32 {
	capsule := a.capsule()
	var cache SimplexCache
	var out []float32
	for range 3 {
		out = append(out, flatTriangleManifold(CollideTriangleAndCapsule(a.triangle(), capsule, &cache, nil))...)
		out = append(out, float32(cache.Count))
	}
	return out
}

func traceCollideTriangleAndHull(a *traceArgs) []float32 {
	hull := a.convex()
	manual := SeparatingFeature(a.f())
	speculative := a.f() != 0
	var cache SATCache
	var out []float32
	for range 4 {
		if manual != InvalidAxis {
			cache = SATCache{Type: manual}
		}
		m := CollideTriangleAndHull(a.triangle(), hull, &cache, speculative, nil)
		out = append(out, flatTriangleManifold(m)...)
		out = append(out, flat(cache.Separation, int(cache.Type), int(cache.IndexA), int(cache.IndexB), cache.Hit)...)
	}
	return out
}

// A step runs these for every pair of shapes that are close.
func TestCollideDoesNotAllocate(t *testing.T) {
	box := MakeCubeHull(0.5)
	sphere := &Sphere{Radius: 0.5}
	capsule := &Capsule{Center1: Vec3{X: -0.3}, Center2: Vec3{X: 0.3}, Radius: 0.5}
	touching := Transform{P: Vec3{Y: 0.99}, Q: QuatIdentity()}
	triangle := &[3]Vec3{{X: -1, Y: -0.49, Z: -1}, {X: -1, Y: -0.49, Z: 1}, {X: 1, Y: -0.49, Z: -1}}
	points := make([]LocalManifoldPoint, 16)
	single := func(m TriangleManifold) LocalManifold { return LocalManifold{PointCount: len(m.Points)} }
	for name, collide := range map[string]func() LocalManifold{
		"hulls":           func() LocalManifold { return CollideHulls(box, box, touching, nil) },
		"hull, sphere":    func() LocalManifold { return CollideHullAndSphere(box, sphere, touching, nil) },
		"hull, capsule":   func() LocalManifold { return CollideHullAndCapsule(box, capsule, touching, nil) },
		"capsules":        func() LocalManifold { return CollideCapsules(capsule, capsule, touching) },
		"capsule, sphere": func() LocalManifold { return CollideCapsuleAndSphere(capsule, sphere, touching) },
		"triangle, sphere": func() LocalManifold {
			return single(CollideTriangleAndSphere(triangle, sphere, points))
		},
		"triangle, capsule": func() LocalManifold {
			return single(CollideTriangleAndCapsule(triangle, capsule, nil, points))
		},
		"triangle, hull": func() LocalManifold {
			return single(CollideTriangleAndHull(triangle, box, nil, true, points))
		},
	} {
		if collide().PointCount == 0 {
			t.Errorf("%s: no contact", name)
		}
		if n := testing.AllocsPerRun(10, func() { collide() }); n != 0 {
			t.Errorf("%s: %v allocations", name, n)
		}
	}
}

func TestCollideHullsRejectsAnotherCache(t *testing.T) {
	defer func() {
		if recover() == nil {
			t.Error("a cache with ClosestPointsAxis must panic")
		}
	}()
	box := MakeCubeHull(0.5)
	CollideHulls(box, box, TransformIdentity(), &SATCache{Type: ClosestPointsAxis})
}
