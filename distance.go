package b3

import "math"

const (
	maxSimplexVertices = 4
	maxGJKIterations   = 32
)

// pointSupport returns the index of the point farthest along axis.
func pointSupport(points []Vec3, axis Vec3) int {
	// A cloud far from its origin keeps more precision relative to one of its
	// points.
	origin := points[0]
	maxIndex := 0
	var maxProjection float32
	for i := 1; i < len(points); i++ {
		if projection := axis.Dot(points[i].Sub(origin)); projection > maxProjection {
			maxIndex = i
			maxProjection = projection
		}
	}
	return maxIndex
}

// mustBeValid panics when the distance functions cannot use the proxy.
func (p *ShapeProxy) mustBeValid() {
	if len(p.Points) == 0 || len(p.Points) > MaxHullVertices {
		panic("box3d: a ShapeProxy needs 1 to MaxHullVertices points")
	}
	if !isValidNonNegative(p.Radius) {
		panic("box3d: a ShapeProxy needs a radius that is not negative")
	}
}

// The barycentric functions return the coordinates of the point closest to
// the origin. The last element is the divisor of the others.

func barycentricEdge(a, b Vec3) [3]float32 {
	ab := b.Sub(a)
	return [3]float32{b.Dot(ab), -a.Dot(ab), ab.Dot(ab)}
}

func barycentricTriangle(a, b, c Vec3) [4]float32 {
	normal := Cross(b.Sub(a), c.Sub(a))
	return [4]float32{Cross(b, c).Dot(normal), Cross(c, a).Dot(normal), Cross(a, b).Dot(normal), normal.Dot(normal)}
}

func barycentricTetrahedron(a, b, c, d Vec3) [5]float32 {
	out := [5]float32{
		scalarTripleProduct(b, c, d),
		scalarTripleProduct(a, d, c),
		scalarTripleProduct(a, b, d),
		scalarTripleProduct(a, c, b),
		scalarTripleProduct(b.Sub(a), c.Sub(a), d.Sub(a)),
	}
	if out[4] < 0 {
		for i := range out {
			out[i] = -out[i]
		}
	}
	return out
}

// metric returns the length, the area or the volume of the simplex.
func (s *Simplex) metric() float32 {
	a := s.Vertices[0].W
	b := s.Vertices[1].W
	c := s.Vertices[2].W
	switch s.Count {
	case 2:
		return a.Distance(b)
	case 3:
		return Cross(b.Sub(a), c.Sub(a)).Len() / 2
	case 4:
		return scalarTripleProduct(b.Sub(a), c.Sub(a), s.Vertices[3].W.Sub(a)) / 6
	}
	return 0
}

func (s *Simplex) writeCache(cache *SimplexCache) {
	cache.Metric = s.metric()
	cache.Count = uint16(s.Count)
	for i := range s.Count {
		cache.IndexA[i] = uint8(s.Vertices[i].IndexA)
		cache.IndexB[i] = uint8(s.Vertices[i].IndexB)
	}
}

// readCache rebuilds the simplex of an earlier query, or starts a new one when
// the shapes moved too much since then.
func (s *Simplex) readCache(cache *SimplexCache, input *DistanceInput, m *Mat3) {
	s.Count = int(cache.Count)
	for i := range s.Count {
		s.setVertex(i, input, m, int(cache.IndexA[i]), int(cache.IndexB[i]))
	}

	if s.Count > 0 {
		metric := s.metric()
		if 2*cache.Metric < metric || metric < 0.5*cache.Metric || metric < scalarEpsilon {
			s.Count = 0
		}
	}
	if s.Count == 0 {
		s.Count = 1
		s.setVertex(0, input, m, 0, 0)
	}
}

// setVertex fills a vertex from the indices of its support points. The matrix
// m is the rotation of the transform of proxy B.
func (s *Simplex) setVertex(i int, input *DistanceInput, m *Mat3, indexA, indexB int) {
	v := &s.Vertices[i]
	v.IndexA = indexA
	v.IndexB = indexB
	v.WA = input.ProxyA.Points[indexA]
	v.WB = MulMV(*m, input.ProxyB.Points[indexB]).Add(input.Transform.P)
	v.W = v.WB.Sub(v.WA)
}

// hasSupport reports whether the simplex already has a pair of support points.
func (s *Simplex) hasSupport(indexA, indexB int) bool {
	for i := range s.Count {
		if s.Vertices[i].IndexA == indexA && s.Vertices[i].IndexB == indexB {
			return true
		}
	}
	return false
}

// The reduce functions keep only the vertices of the region that holds the
// closest point. The arguments must not point into the simplex. A region
// without a size returns false.

// The reduce methods keep some vertices, by index, with their new weights.

func (s *Simplex) reduceToVertex(a int) bool {
	s.Count = 1
	s.Vertices[0] = s.Vertices[a]
	s.Vertices[0].A = 1
	return true
}

func (s *Simplex) reduceToEdge(a, b int, w *[3]float32) bool {
	if w[2] <= 0 {
		return false
	}
	s.Count = 2
	s.Vertices[0], s.Vertices[1] = s.Vertices[a], s.Vertices[b]
	s.Vertices[0].A = w[0] / w[2]
	s.Vertices[1].A = w[1] / w[2]
	return true
}

func (s *Simplex) reduceToTriangle(a, b, c int, w *[4]float32) bool {
	if w[3] <= 0 {
		return false
	}
	s.Count = 3
	if a != 0 || b != 1 || c != 2 {
		s.Vertices[0], s.Vertices[1], s.Vertices[2] = s.Vertices[a], s.Vertices[b], s.Vertices[c]
	}
	s.Vertices[0].A = w[0] / w[3]
	s.Vertices[1].A = w[1] / w[3]
	s.Vertices[2].A = w[2] / w[3]
	return true
}

// solve finds the point of the simplex closest to the origin. It tests the
// regions from the vertices to the inside. It returns false when the simplex
// has no size.
func (s *Simplex) solve() bool {
	switch s.Count {
	case 2:
		return s.solve2()
	case 3:
		return s.solve3()
	case 4:
		return s.solve4()
	}
	s.Vertices[0].A = 1
	return true
}

func (s *Simplex) solve2() bool {
	a, b := s.Vertices[0].W, s.Vertices[1].W
	w := barycentricEdge(a, b)
	switch {
	case w[1] <= 0:
		return s.reduceToVertex(0)
	case w[0] <= 0:
		return s.reduceToVertex(1)
	case w[2] <= 0:
		return false
	}

	// The reference multiplies by the inverse here, and divides elsewhere.
	inv := 1 / w[2]
	s.Vertices[0].A = float32(inv * w[0])
	s.Vertices[1].A = float32(inv * w[1])
	return true
}

func (s *Simplex) solve3() bool {
	a, b, c := s.Vertices[0].W, s.Vertices[1].W, s.Vertices[2].W

	wAB := barycentricEdge(a, b)
	wBC := barycentricEdge(b, c)
	wCA := barycentricEdge(c, a)
	switch {
	case wAB[1] <= 0 && wCA[0] <= 0:
		return s.reduceToVertex(0)
	case wBC[1] <= 0 && wAB[0] <= 0:
		return s.reduceToVertex(1)
	case wCA[1] <= 0 && wBC[0] <= 0:
		return s.reduceToVertex(2)
	}

	wABC := barycentricTriangle(a, b, c)
	switch {
	case wABC[2] <= 0 && wAB[0] > 0 && wAB[1] > 0:
		return s.reduceToEdge(0, 1, &wAB)
	case wABC[0] <= 0 && wBC[0] > 0 && wBC[1] > 0:
		return s.reduceToEdge(1, 2, &wBC)
	case wABC[1] <= 0 && wCA[0] > 0 && wCA[1] > 0:
		return s.reduceToEdge(2, 0, &wCA)
	}
	return s.reduceToTriangle(0, 1, 2, &wABC)
}

func (s *Simplex) solve4() bool {
	a, b, c, d := s.Vertices[0].W, s.Vertices[1].W, s.Vertices[2].W, s.Vertices[3].W

	wAB := barycentricEdge(a, b)
	wAC := barycentricEdge(a, c)
	wAD := barycentricEdge(a, d)
	wBC := barycentricEdge(b, c)
	wCD := barycentricEdge(c, d)
	wDB := barycentricEdge(d, b)
	switch {
	case wAB[1] <= 0 && wAC[1] <= 0 && wAD[1] <= 0:
		return s.reduceToVertex(0)
	case wAB[0] <= 0 && wDB[0] <= 0 && wBC[1] <= 0:
		return s.reduceToVertex(1)
	case wAC[0] <= 0 && wBC[0] <= 0 && wCD[1] <= 0:
		return s.reduceToVertex(2)
	case wAD[0] <= 0 && wCD[0] <= 0 && wDB[1] <= 0:
		return s.reduceToVertex(3)
	}

	wACB := barycentricTriangle(a, c, b)
	wABD := barycentricTriangle(a, b, d)
	wADC := barycentricTriangle(a, d, c)
	wBCD := barycentricTriangle(b, c, d)
	switch {
	case wABD[2] <= 0 && wACB[1] <= 0 && wAB[0] > 0 && wAB[1] > 0:
		return s.reduceToEdge(0, 1, &wAB)
	case wACB[2] <= 0 && wADC[1] <= 0 && wAC[0] > 0 && wAC[1] > 0:
		return s.reduceToEdge(0, 2, &wAC)
	case wADC[2] <= 0 && wABD[1] <= 0 && wAD[0] > 0 && wAD[1] > 0:
		return s.reduceToEdge(0, 3, &wAD)
	case wACB[0] <= 0 && wBCD[2] <= 0 && wBC[0] > 0 && wBC[1] > 0:
		return s.reduceToEdge(1, 2, &wBC)
	case wADC[0] <= 0 && wBCD[0] <= 0 && wCD[0] > 0 && wCD[1] > 0:
		return s.reduceToEdge(2, 3, &wCD)
	case wABD[0] <= 0 && wBCD[1] <= 0 && wDB[0] > 0 && wDB[1] > 0:
		return s.reduceToEdge(3, 1, &wDB)
	}

	wABCD := barycentricTetrahedron(a, b, c, d)
	switch {
	case wABCD[3] < 0 && wACB[0] > 0 && wACB[1] > 0 && wACB[2] > 0:
		return s.reduceToTriangle(0, 2, 1, &wACB)
	case wABCD[2] < 0 && wABD[0] > 0 && wABD[1] > 0 && wABD[2] > 0:
		return s.reduceToTriangle(0, 1, 3, &wABD)
	case wABCD[1] < 0 && wADC[0] > 0 && wADC[1] > 0 && wADC[2] > 0:
		return s.reduceToTriangle(0, 3, 2, &wADC)
	case wABCD[0] < 0 && wBCD[0] > 0 && wBCD[1] > 0 && wBCD[2] > 0:
		return s.reduceToTriangle(1, 2, 3, &wBCD)
	case wABCD[4] <= 0:
		return false
	}

	// The origin is inside the tetrahedron.
	for i := range s.Vertices {
		s.Vertices[i].A = wABCD[i] / wABCD[4]
	}
	return true
}

// closestPoint returns the point of a solved simplex closest to the origin.
// The simplex must have fewer than 4 vertices.
func (s *Simplex) closestPoint() Vec3 {
	a, b, c := &s.Vertices[0], &s.Vertices[1], &s.Vertices[2]
	switch s.Count {
	case 1:
		return a.W
	case 2:
		return Blend2(a.A, a.W, b.A, b.W)
	}
	return blend3(a.A, a.W, b.A, b.W, c.A, c.W)
}

// searchDirection returns the direction from the simplex to the origin. The
// simplex must have fewer than 4 vertices.
func (s *Simplex) searchDirection() Vec3 {
	a := s.Vertices[0].W
	if s.Count == 1 {
		return Neg(a)
	}

	ab := s.Vertices[1].W.Sub(a)
	if s.Count == 2 {
		return Cross(Cross(ab, Neg(a)), ab)
	}

	n := Cross(ab, s.Vertices[2].W.Sub(a))
	if n.Dot(a) < 0 {
		return n
	}
	return Neg(n)
}

// witnessPoints returns the closest points on the two proxies.
func (s *Simplex) witnessPoints() (pointA, pointB Vec3) {
	a, b, c, d := &s.Vertices[0], &s.Vertices[1], &s.Vertices[2], &s.Vertices[3]
	switch s.Count {
	case 1:
		return a.WA, a.WB
	case 2:
		return Blend2(a.A, a.WA, b.A, b.WA), Blend2(a.A, a.WB, b.A, b.WB)
	case 3:
		return blend3(a.A, a.WA, b.A, b.WA, c.A, c.WA), blend3(a.A, a.WB, b.A, b.WB, c.A, c.WB)
	}

	// The shapes overlap, so both points are the same.
	point := Blend2(a.A, a.WA, b.A, b.WA).Add(Blend2(c.A, c.WA, d.A, d.WA))
	return point, point
}

// ShapeDistance returns the closest points of two convex shapes, with the GJK
// algorithm. The result is in the frame of shape A.
//
// The cache makes the next query of the same two shapes faster. It can be nil.
// The slice simplexes gets the steps of the algorithm, for debugging. It is
// usually nil.
func ShapeDistance(input *DistanceInput, cache *SimplexCache, simplexes []Simplex) DistanceOutput {
	input.ProxyA.mustBeValid()
	input.ProxyB.mustBeValid()
	if cache == nil {
		cache = &SimplexCache{}
	}

	m := MakeMatrixFromQuat(input.Transform.Q)
	mt := Transpose(m)

	var simplex, backup Simplex
	simplex.readCache(cache, input, &m)

	var output DistanceOutput
	record := func() {
		if output.SimplexCount < len(simplexes) {
			simplexes[output.SimplexCount] = simplex
			output.SimplexCount++
		}
	}
	record()

	distanceSq := float32(math.MaxFloat32)
	var normal Vec3

	for ; output.Iterations < maxGJKIterations; output.Iterations++ {
		if !simplex.solve() {
			simplex = backup
			break
		}
		record()

		if simplex.Count == maxSimplexVertices {
			output.PointA, output.PointB = simplex.witnessPoints()
			return output
		}

		// Stop when the simplex does not come closer to the origin.
		oldDistanceSq := distanceSq
		distanceSq = simplex.closestPoint().LenSq()
		if distanceSq >= oldDistanceSq {
			simplex = backup
			break
		}

		direction := simplex.searchDirection()
		if direction.LenSq() < scalarTiny {
			// The origin is on the edge or on the triangle.
			output.PointA, output.PointB = simplex.witnessPoints()
			return output
		}
		normal = Neg(direction)

		indexA := pointSupport(input.ProxyA.Points, normal)
		indexB := pointSupport(input.ProxyB.Points, MulMV(mt, direction))

		// A pair that comes back means that there is no closer point.
		backup = simplex
		if simplex.hasSupport(indexA, indexB) {
			break
		}
		simplex.setVertex(simplex.Count, input, &m, indexA, indexB)
		simplex.Count++
	}

	output.PointA, output.PointB = simplex.witnessPoints()

	normal = normal.Normalize()
	if !IsNormalized(normal) {
		// The shapes are too close to have a direction, so they overlap.
		return output
	}
	output.Normal = normal
	output.Distance = output.PointA.Distance(output.PointB)

	if input.UseRadii {
		rA := input.ProxyA.Radius
		rB := input.ProxyB.Radius
		output.Distance = MaxFloat(0, output.Distance-rA-rB)

		// The points stay on the surfaces when the radii overlap, so they move
		// smoothly.
		output.PointA = output.PointA.Add(normal.Mul(rA))
		output.PointB = output.PointB.Sub(normal.Mul(rB))
	}

	simplex.writeCache(cache)
	return output
}

// ShapeCast moves shape B along a line until it touches shape A, which does not
// move. The hit point and the normal are in the frame of shape A.
//
// Shapes that touch at the start hit at a fraction of zero, with a zero normal.
func ShapeCast(input *ShapeCastPairInput) CastOutput {
	const tolerance = 0.25 * LinearSlop
	const maxIterations = 20

	radiusA := input.ProxyA.Radius
	radiusB := input.ProxyB.Radius
	target := MaxFloat(LinearSlop, radiusA+radiusB-LinearSlop)

	var cache SimplexCache
	query := DistanceInput{ProxyA: input.ProxyA, ProxyB: input.ProxyB, Transform: input.Transform}

	output := CastOutput{TriangleIndex: nullIndex}
	var fraction float32

	// Each iteration moves shape B by the distance along the normal, which
	// never goes past the contact.
	for i := range maxIterations {
		output.Iterations++
		closest := ShapeDistance(&query, &cache, nil)
		touching := closest.Distance < target+tolerance

		if touching && i == 0 {
			switch {
			case input.CanEncroach && closest.Distance > 2*LinearSlop:
				target = closest.Distance - LinearSlop
				touching = false

			case input.CanEncroach && closest.Distance > 0:
				// Use the free gap, except for a small rest. A motion that does
				// not use the gap is a miss.
				const rest = 0.5 * LinearSlop
				needed := closest.Distance - rest
				approach := -input.TranslationB.Dot(closest.Normal)
				if approach <= MaxFloat(needed, 0) {
					return output
				}
				if needed > 0 {
					fraction = needed / approach
				}
				if fraction >= input.MaxFraction {
					return output
				}

			default:
				pointA := MulAdd(closest.PointA, radiusA, closest.Normal)
				pointB := MulAdd(closest.PointB, -radiusB, closest.Normal)
				output.Point = Lerp(pointA, pointB, 0.5)
				output.Hit = true
				return output
			}
		}

		if touching {
			output.Fraction = fraction
			output.Point = MulAdd(closest.PointA, radiusA, closest.Normal)
			output.Normal = closest.Normal
			output.Hit = true
			return output
		}

		speed := input.TranslationB.Dot(closest.Normal)
		if speed >= 0 {
			// The shapes move apart.
			return output
		}

		fraction += (target - closest.Distance) / speed
		if fraction >= input.MaxFraction {
			return output
		}
		query.Transform.P = MulAdd(input.Transform.P, fraction, input.TranslationB)
	}
	return output
}

// GetSweepTransform returns the body transform at a time between 0 and 1.
func GetSweepTransform(sweep *Sweep, time float32) Transform {
	q := NLerp(sweep.Q1, sweep.Q2, time)
	return Transform{P: Lerp(sweep.C1, sweep.C2, time).Sub(RotateVector(q, sweep.LocalCenter)), Q: q}
}

type separationType int

const (
	// separationVertices uses a fixed axis in the world.
	separationVertices separationType = iota

	// separationEdges uses the cross product of one edge of each shape.
	separationEdges

	// separationFaceA uses a face normal of shape A.
	separationFaceA

	// separationFaceB uses a face normal of shape B.
	separationFaceB
)

// separationFunction measures the distance between two moving shapes along one
// axis, as a function of time.
type separationFunction struct {
	proxyA *ShapeProxy
	proxyB *ShapeProxy
	sweepA *Sweep
	sweepB *Sweep

	// witness1 is the axis, the local edge of A, or the local normal of the
	// face.
	witness1 Vec3

	// witness2 is the local edge of B, or a local point of the face.
	witness2 Vec3

	kind separationType
}

// choose picks the axis from the features of the closest points at time t.
func (f *separationFunction) choose(cache *SimplexCache, worldNormal Vec3, t float32) {
	f.kind = separationVertices
	f.witness1 = worldNormal

	indexA := cache.IndexA
	indexB := cache.IndexB
	xfA := GetSweepTransform(f.sweepA, t)
	xfB := GetSweepTransform(f.sweepB, t)

	switch cache.Count {
	case 2:
		if indexA[0] != indexA[1] && indexB[0] != indexB[1] {
			f.chooseEdges(indexA, indexB, xfA, xfB, 0.05)
		}

	case 3:
		switch {
		case isTriangle(indexA):
			normal, center := facePlane(f.proxyA, indexA)
			if faceSeparation(xfA, xfB, normal, center, f.proxyB.Points[indexB[0]]) < 0 {
				normal = Neg(normal)
			}
			f.kind, f.witness1, f.witness2 = separationFaceA, normal, center

		case isTriangle(indexB):
			normal, center := facePlane(f.proxyB, indexB)
			if faceSeparation(xfB, xfA, normal, center, f.proxyA.Points[indexA[0]]) < 0 {
				normal = Neg(normal)
			}
			f.kind, f.witness1, f.witness2 = separationFaceB, normal, center

		default:
			// Each shape has an edge. Put its two vertices first.
			if indexA[0] == indexA[1] {
				indexA[1] = indexA[2]
			}
			if indexB[0] == indexB[1] {
				indexB[1] = indexB[2]
			}
			f.chooseEdges(indexA, indexB, xfA, xfB, 0.005)
		}
	}
}

// isTriangle reports whether the first three indices are different.
func isTriangle(index [4]uint8) bool {
	return index[0] != index[1] && index[0] != index[2] && index[1] != index[2]
}

// facePlane returns the normal and the center of a triangle of a proxy.
func facePlane(proxy *ShapeProxy, index [4]uint8) (normal, center Vec3) {
	const oneThird float32 = 1.0 / 3.0
	v1 := proxy.Points[index[0]]
	v2 := proxy.Points[index[1]]
	v3 := proxy.Points[index[2]]
	normal = Cross(v2.Sub(v1), v3.Sub(v1)).Normalize()
	return normal, v1.Add(v2).Add(v3).Mul(oneThird)
}

// faceSeparation returns the distance from the plane of a face to a point of
// the other shape.
func faceSeparation(xfFace, xfOther Transform, normal, center, point Vec3) float32 {
	delta := RotateVector(xfOther.Q, point).Sub(RotateVector(xfFace.Q, center)).Add(xfOther.P.Sub(xfFace.P))
	return delta.Dot(RotateVector(xfFace.Q, normal))
}

// chooseEdges uses the edges between the first two indices. It keeps a fixed
// axis when the edges are almost parallel, or when their cross product can
// change its direction during the sweep.
func (f *separationFunction) chooseEdges(indexA, indexB [4]uint8, xfA, xfB Transform, tolerance float32) {
	pointA := f.proxyA.Points[indexA[0]]
	pointB := f.proxyB.Points[indexB[0]]
	edgeA := f.proxyA.Points[indexA[1]].Sub(pointA).Normalize()
	edgeB := f.proxyB.Points[indexB[1]].Sub(pointB).Normalize()

	axis := Cross(RotateVector(xfA.Q, edgeA), RotateVector(xfB.Q, edgeB))
	if axis.LenSq() < tolerance*tolerance {
		return
	}

	// The axis points from A to B.
	delta := RotateVector(xfB.Q, pointB).Sub(RotateVector(xfA.Q, pointA)).Add(xfB.P.Sub(xfA.P))
	if delta.Dot(axis) < 0 {
		axis = Neg(axis)
		edgeB = Neg(edgeB)
	}

	lastAxis := Cross(RotateVector(f.sweepA.Q2, edgeA), RotateVector(f.sweepB.Q2, edgeB))
	if lastAxis.Dot(axis) < 0 {
		f.witness1 = axis.Normalize()
		return
	}
	f.kind, f.witness1, f.witness2 = separationEdges, edgeA, edgeB
}

// axis returns the world axis, for the vertices and the edges.
func (f *separationFunction) axis(qA, qB Quat) Vec3 {
	if f.kind == separationEdges {
		return Cross(RotateVector(qA, f.witness1), RotateVector(qB, f.witness2)).Normalize()
	}
	return f.witness1
}

// findMin returns the lowest separation at time t, and the point of each shape
// that has it.
func (f *separationFunction) findMin(t float32) (separation float32, indexA, indexB int) {
	xfA := GetSweepTransform(f.sweepA, t)
	xfB := GetSweepTransform(f.sweepB, t)

	switch f.kind {
	case separationFaceA:
		normal := RotateVector(xfA.Q, f.witness1)
		indexB = pointSupport(f.proxyB.Points, Neg(InvRotateVector(xfB.Q, normal)))
		return f.separation(xfA, xfB, 0, indexB), 0, indexB

	case separationFaceB:
		normal := RotateVector(xfB.Q, f.witness1)
		indexA = pointSupport(f.proxyA.Points, Neg(InvRotateVector(xfA.Q, normal)))
		return f.separation(xfA, xfB, indexA, 0), indexA, 0
	}

	axis := f.axis(xfA.Q, xfB.Q)
	indexA = pointSupport(f.proxyA.Points, InvRotateVector(xfA.Q, axis))
	indexB = pointSupport(f.proxyB.Points, Neg(InvRotateVector(xfB.Q, axis)))

	pointA := RotateVector(xfA.Q, f.proxyA.Points[indexA])
	pointB := RotateVector(xfB.Q, f.proxyB.Points[indexB])
	return pointB.Sub(pointA).Add(xfB.P.Sub(xfA.P)).Dot(axis), indexA, indexB
}

// separation returns the distance between two points along the axis. A face
// uses its own point and ignores the index.
func (f *separationFunction) separation(xfA, xfB Transform, indexA, indexB int) float32 {
	switch f.kind {
	case separationFaceA:
		pointA := TransformPoint(xfA, f.witness2)
		pointB := TransformPoint(xfB, f.proxyB.Points[indexB])
		return pointB.Sub(pointA).Dot(RotateVector(xfA.Q, f.witness1))

	case separationFaceB:
		pointA := TransformPoint(xfA, f.proxyA.Points[indexA])
		pointB := TransformPoint(xfB, f.witness2)
		return pointA.Sub(pointB).Dot(RotateVector(xfB.Q, f.witness1))
	}

	pointA := TransformPoint(xfA, f.proxyA.Points[indexA])
	pointB := TransformPoint(xfB, f.proxyB.Points[indexB])
	return pointB.Sub(pointA).Dot(f.axis(xfA.Q, xfB.Q))
}

func (f *separationFunction) evaluate(indexA, indexB int, t float32) float32 {
	return f.separation(GetSweepTransform(f.sweepA, t), GetSweepTransform(f.sweepB, t), indexA, indexB)
}

// forceFixedAxis replaces the edges by their axis at time t.
func (f *separationFunction) forceFixedAxis(t float32) {
	f.witness1 = f.axis(GetSweepTransform(f.sweepA, t).Q, GetSweepTransform(f.sweepB, t).Q)
	f.kind = separationVertices
}

// advance returns the time after t1 where the shapes touch along the axis of
// f. The state is TOIStateUnknown when the caller must look for a new axis at
// that time.
func (o *TOIOutput) advance(f *separationFunction, t1, maxFraction, target, tolerance float32) (float32, TOIState) {
	const maxRootIterations = 50

	// Each iteration resolves the deepest point at t2, so t2 moves back.
	t2 := maxFraction
	for range len(f.proxyA.Points) + len(f.proxyB.Points) {
		s2, indexA, indexB := f.findMin(t2)
		if s2-target > tolerance {
			return maxFraction, TOIStateSeparated
		}
		if s2 >= target-tolerance {
			return t2, TOIStateUnknown
		}

		s1 := f.evaluate(indexA, indexB, t1)
		if s1 < target-tolerance {
			return t1, TOIStateFailed
		}
		if s1 <= target+tolerance {
			return t1, TOIStateHit
		}

		// Find the time between t1 and t2 where the separation is the target.
		a1, a2 := t1, t2
		rootIterations := 0
		for rootIterations < maxRootIterations {
			// The false position converges fast, and the bisection always makes
			// progress.
			var t float32
			if rootIterations&1 != 0 {
				t = a1 + (target-s1)*(a2-a1)/(s2-s1)
			} else {
				t = float32(0.5 * (a1 + a2))
			}
			rootIterations++

			s := f.evaluate(indexA, indexB, t)
			if AbsFloat(s-target) <= tolerance {
				t2 = t
				break
			}
			if s > target {
				a1, s1 = t, s
			} else {
				a2, s2 = t, s
			}
		}
		o.RootIterations += rootIterations
		o.PushBackIterations++

		if rootIterations == maxRootIterations-1 && f.kind == separationEdges {
			// The edges converge too slowly. Start again with a fixed axis.
			t2 = maxFraction
			f.forceFixedAxis(t1)
		}
	}
	return t1, TOIStateUnknown
}

// TimeOfImpact returns the first time when two moving shapes touch. It can miss
// a short contact during a fast rotation, but the shapes do not pass through
// each other.
//
// It takes the axis between the closest points, moves the time forward until
// the shapes touch along that axis, and repeats from there.
func TimeOfImpact(input *TOIInput) TOIOutput {
	const tolerance = 0.25 * LinearSlop
	const maxIterations = 25

	sweepA := input.SweepA
	sweepB := input.SweepB

	// Move the origin to the first center, to keep the precision of a far
	// position.
	origin := sweepA.C1
	sweepA.C1 = Vec3{}
	sweepA.C2 = sweepA.C2.Sub(origin)
	sweepB.C1 = sweepB.C1.Sub(origin)
	sweepB.C2 = sweepB.C2.Sub(origin)

	radiusA := input.ProxyA.Radius
	radiusB := input.ProxyB.Radius
	target := MaxFloat(LinearSlop, radiusA+radiusB)

	var cache SimplexCache
	query := DistanceInput{ProxyA: input.ProxyA, ProxyB: input.ProxyB}
	f := separationFunction{proxyA: &input.ProxyA, proxyB: &input.ProxyB, sweepA: &sweepA, sweepB: &sweepB}

	var output TOIOutput
	for {
		xfA := GetSweepTransform(&sweepA, output.Fraction)
		xfB := GetSweepTransform(&sweepB, output.Fraction)
		query.Transform = InvMulTransforms(xfA, xfB)
		closest := ShapeDistance(&query, &cache, nil)
		normal := RotateVector(xfA.Q, closest.Normal)
		output.Distance = closest.Distance
		output.DistanceIterations++

		switch {
		case closest.Distance <= 0:
			output.State = TOIStateOverlapped
			output.Fraction = 0
		case closest.Distance <= target+tolerance:
			output.State = TOIStateHit
		case output.DistanceIterations == maxIterations:
			output.State = TOIStateFailed
		default:
			f.choose(&cache, normal, output.Fraction)
			output.Fraction, output.State = output.advance(&f, output.Fraction, input.MaxFraction, target, tolerance)
		}

		if output.State != TOIStateUnknown {
			pointA := MulAdd(TransformPoint(xfA, closest.PointA), radiusA, normal)
			pointB := MulAdd(TransformPoint(xfA, closest.PointB), -radiusB, normal)
			output.Point = Lerp(pointA, pointB, 0.5).Add(origin)
			output.Normal = normal
			return output
		}
	}
}

// overlaps reports whether the proxy p, moved by transform, overlaps another
// proxy.
func (p ShapeProxy) overlaps(transform Transform, proxy *ShapeProxy) bool {
	input := DistanceInput{
		ProxyA:    p,
		ProxyB:    *proxy,
		Transform: InvMulTransforms(transform, TransformIdentity()),
		UseRadii:  true,
	}
	return ShapeDistance(&input, nil, nil).Distance < OverlapSlop
}

// cast moves the proxy of input against the proxy p.
func (p ShapeProxy) cast(input *ShapeCastInput) CastOutput {
	return ShapeCast(&ShapeCastPairInput{
		ProxyA:       p,
		ProxyB:       input.Proxy,
		Transform:    TransformIdentity(),
		TranslationB: input.Translation,
		MaxFraction:  input.MaxFraction,
		CanEncroach:  input.CanEncroach,
	})
}

// TriangleFeature is the part of a triangle that holds a point.
type TriangleFeature uint8

const (
	FeatureNone TriangleFeature = iota
	FeatureTriangleFace

	// FeatureHullFace is the face of the hull that touches the triangle.
	FeatureHullFace

	// FeatureEdge1 goes from vertex 1 to vertex 2.
	FeatureEdge1

	// FeatureEdge2 goes from vertex 2 to vertex 3.
	FeatureEdge2

	// FeatureEdge3 goes from vertex 3 to vertex 1.
	FeatureEdge3

	FeatureVertex1
	FeatureVertex2
	FeatureVertex3
)

// closestPointOnTriangle returns the point of the triangle a, b, c closest to
// p, and the feature that holds it.
func closestPointOnTriangle(a, b, c, p Vec3) (Vec3, TriangleFeature) {
	ab := b.Sub(a)
	ac := c.Sub(a)

	ap := p.Sub(a)
	d1 := ab.Dot(ap)
	d2 := ac.Dot(ap)
	if d1 <= 0 && d2 <= 0 {
		return a, FeatureVertex1
	}

	bp := p.Sub(b)
	d3 := ab.Dot(bp)
	d4 := ac.Dot(bp)
	if d3 >= 0 && d4 <= d3 {
		return b, FeatureVertex2
	}

	vc := float32(d1*d4) - float32(d3*d2)
	if vc <= 0 && d1 >= 0 && d3 <= 0 {
		return MulAdd(a, d1/(d1-d3), ab), FeatureEdge1
	}

	cp := p.Sub(c)
	d5 := ab.Dot(cp)
	d6 := ac.Dot(cp)
	if d6 >= 0 && d5 <= d6 {
		return c, FeatureVertex3
	}

	vb := float32(d5*d2) - float32(d1*d6)
	if vb <= 0 && d2 >= 0 && d6 <= 0 {
		return MulAdd(a, d2/(d2-d6), ac), FeatureEdge3
	}

	va := float32(d3*d6) - float32(d5*d4)
	if va <= 0 && d4 >= d3 && d5 >= d6 {
		t := (d4 - d3) / ((d4 - d3) + (d5 - d6))
		return MulAdd(b, t, c.Sub(b)), FeatureEdge2
	}

	sum := va + vb + vc
	return MulAdd(MulAdd(a, vb/sum, ab), vc/sum, ac), FeatureTriangleFace
}
