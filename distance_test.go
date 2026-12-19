package b3

import "testing"

func (a *traceArgs) proxy() ShapeProxy {
	proxy := ShapeProxy{Points: make([]Vec3, int(a.f())), Radius: a.f()}
	for i := range proxy.Points {
		proxy.Points[i] = a.v3()
	}
	return proxy
}

func (a *traceArgs) sweep() Sweep {
	return Sweep{LocalCenter: a.v3(), C1: a.v3(), C2: a.v3(), Q1: a.quat(), Q2: a.quat()}
}

func traceShapeDistance(a *traceArgs) []float32 {
	input := DistanceInput{ProxyA: a.proxy(), ProxyB: a.proxy(), Transform: a.transform(), UseRadii: a.f() != 0}
	next := a.transform()

	var out []float32
	var cache SimplexCache
	for range 2 {
		var simplexes [5]Simplex
		d := ShapeDistance(&input, &cache, simplexes[:])
		out = append(out, flat(d.PointA, d.PointB, d.Normal, d.Distance, d.Iterations, d.SimplexCount)...)
		for _, simplex := range simplexes[:d.SimplexCount] {
			out = append(out, flat(simplex.Count)...)
			for _, v := range simplex.Vertices[:simplex.Count] {
				out = append(out, flat(v.IndexA, v.IndexB, v.A, v.W)...)
			}
		}
		out = append(out, flat(cache.Metric, int(cache.Count))...)
		input.Transform = next
	}
	return out
}

func flatCastSteps(c CastOutput) []float32 { return flat(c, c.Iterations, c.TriangleIndex) }

func traceShapeCast(a *traceArgs) []float32 {
	return flatCastSteps(ShapeCast(&ShapeCastPairInput{
		ProxyA:       a.proxy(),
		ProxyB:       a.proxy(),
		Transform:    a.transform(),
		TranslationB: a.v3(),
		MaxFraction:  a.f(),
		CanEncroach:  a.f() != 0,
	}))
}

func traceTimeOfImpact(a *traceArgs) []float32 {
	input := TOIInput{ProxyA: a.proxy(), ProxyB: a.proxy(), SweepA: a.sweep(), SweepB: a.sweep(), MaxFraction: a.f()}
	r := TimeOfImpact(&input)
	return flat(int(r.State), r.Point, r.Normal, r.Fraction, r.Distance,
		r.DistanceIterations, r.PushBackIterations, r.RootIterations, GetSweepTransform(&input.SweepB, 0.3))
}

func traceShapeQueries(a *traceArgs) []float32 {
	proxy, xf, capsule := a.proxy(), a.transform(), a.capsule()
	sphere := &Sphere{Center: capsule.Center1, Radius: capsule.Radius}
	box := MakeBoxHull(a.f(), a.f(), a.f())
	input := &ShapeCastInput{Proxy: proxy, Translation: a.v3(), MaxFraction: 1, CanEncroach: a.f() != 0}

	out := flat(OverlapSphere(sphere, xf, &proxy), OverlapCapsule(capsule, xf, &proxy), OverlapHull(box, xf, &proxy))
	out = append(out, flatCastSteps(ShapeCastSphere(sphere, input))...)
	out = append(out, flatCastSteps(ShapeCastCapsule(capsule, input))...)
	out = append(out, flatCastSteps(ShapeCastHull(box, input))...)
	plane, hit := collideMoverAndHull(box, capsule)
	return append(out, flat(plane, hit)...)
}

func traceSolveSimplex(a *traceArgs) []float32 {
	simplex := Simplex{Count: int(a.f())}
	for i := range simplex.Count {
		simplex.Vertices[i] = SimplexVertex{IndexA: i, W: a.v3()}
	}
	metric := simplex.metric()
	if !simplex.solve() {
		return flat(metric, false)
	}
	out := flat(metric, true)
	for _, v := range simplex.Vertices[:simplex.Count] {
		out = append(out, flat(v.IndexA, v.A)...)
	}
	return out
}

func traceSeparation(a *traceArgs) []float32 {
	proxyA, proxyB, sweepA, sweepB := a.proxy(), a.proxy(), a.sweep(), a.sweep()
	cache := SimplexCache{Count: uint16(a.f())}
	for i := range 3 {
		cache.IndexA[i] = uint8(a.f())
	}
	for i := range 3 {
		cache.IndexB[i] = uint8(a.f())
	}
	normal, t := a.v3(), a.f()

	f := separationFunction{proxyA: &proxyA, proxyB: &proxyB, sweepA: &sweepA, sweepB: &sweepB}
	f.choose(&cache, normal, t)

	var out []float32
	for range 2 {
		separation, indexA, indexB := f.findMin(t)
		out = append(out, flat(int(f.kind), f.witness1, separation, indexA, indexB, f.evaluate(indexA, indexB, 0.7))...)
		if f.kind == separationEdges {
			f.forceFixedAxis(0.4)
		}
	}
	return out
}

// The zero ShapeProxy has no points, so it must fail with a clear message.
func TestShapeDistanceRejectsAnInvalidProxy(t *testing.T) {
	point := ShapeProxy{Points: []Vec3{{}}}
	for name, proxy := range map[string]ShapeProxy{
		"no points":         {},
		"too many points":   {Points: make([]Vec3, MaxHullVertices+1)},
		"a negative radius": {Points: point.Points, Radius: -1},
	} {
		func() {
			defer func() {
				if recover() == nil {
					t.Errorf("a proxy with %s does not panic", name)
				}
			}()
			ShapeDistance(&DistanceInput{ProxyA: point, ProxyB: proxy, Transform: TransformIdentity()}, nil, nil)
		}()
	}
}
