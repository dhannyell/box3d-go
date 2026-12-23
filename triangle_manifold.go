package b3

import "math"

// The collide functions of this file work in the frame of shape B, because a
// mesh has many triangles and only one other shape. A triangle has one side:
// its normal is the cross product of its first two edges, and a shape with its
// center behind the triangle gets no contact.

// add appends a point to the manifold.
func (m *TriangleManifold) add(point Vec3, separation float32, pair FeaturePair) {
	m.Points = append(m.Points, LocalManifoldPoint{Point: point, Separation: separation, Pair: pair})
}

// triangleEdgeFeature returns the feature of an edge from 0 to 2.
func triangleEdgeFeature(edge int) TriangleFeature { return FeatureEdge1 + TriangleFeature(edge) }

// simplexFeature returns the part of the triangle that holds the simplex. The
// triangle is proxy A of the query.
func simplexFeature(cache *SimplexCache) TriangleFeature {
	var used [3]bool
	for _, i := range cache.IndexA[:cache.Count] {
		used[i] = true
	}
	switch used {
	case [3]bool{true, false, false}:
		return FeatureVertex1
	case [3]bool{false, true, false}:
		return FeatureVertex2
	case [3]bool{false, false, true}:
		return FeatureVertex3
	case [3]bool{true, true, false}:
		return FeatureEdge1
	case [3]bool{false, true, true}:
		return FeatureEdge2
	case [3]bool{true, false, true}:
		return FeatureEdge3
	}
	return FeatureTriangleFace
}

// CollideTriangleAndSphere computes the contact of a triangle and a sphere.
// The triangle is in the frame of the sphere.
//
// The slice points gives memory for the result, so that a loop over a mesh
// does not allocate. It can be nil.
func CollideTriangleAndSphere(
	triangleA *[3]Vec3, sphereB *Sphere, points []LocalManifoldPoint,
) TriangleManifold {
	m := TriangleManifold{Points: points[:0]}
	v1, v2, v3 := triangleA[0], triangleA[1], triangleA[2]
	center := sphereB.Center
	radius := sphereB.Radius
	if planeSeparation(makePlaneFromPoints(v1, v2, v3), center) < 0 {
		return m
	}

	closest, feature := closestPointOnTriangle(v1, v2, v3, center)
	distanceSq := closest.DistanceSq(center)
	maxDistance := radius + SpeculativeDistance
	if distanceSq > maxDistance*maxDistance {
		return m
	}

	distance := sqrt(distanceSq)
	if distance*distance > scalarTiny {
		m.Normal = center.Sub(closest).Mul(1 / distance)
	} else {
		m.Normal = Cross(v2.Sub(v1), v3.Sub(v1)).Normalize()
	}
	m.Feature = feature
	m.add(MulSub(center, radius, m.Normal).Add(closest).Mul(0.5), distance-radius, FeaturePair{})
	return m
}

// clipSegmentToTriangle clips a segment against the sides of a triangle. It
// returns false when the segment is not over the triangle.
func clipSegmentToTriangle(segment *[2]clipVertex, triangle *[3]Vec3, normal Vec3) bool {
	vertex1 := triangle[2]
	for _, vertex2 := range triangle {
		tangent := vertex2.Sub(vertex1).Normalize()
		side := makePlaneFromNormalAndPoint(Cross(tangent, normal), vertex1)

		// Here a segment that only touches the side stays, with no length.
		distance1 := planeSeparation(side, segment[0].position)
		distance2 := planeSeparation(side, segment[1].position)
		if distance1 > 0 && distance2 > 0 {
			return false
		}
		if distance1 > 0 || distance2 > 0 {
			cutSegment(segment, distance1, distance2)
		}
		vertex1 = vertex2
	}
	return true
}

// collideTriangleFaceAndCapsule clips the capsule against the triangle. It
// returns false when a part of the capsule is not over the triangle, or when
// both points are above the limit.
func (m *TriangleManifold) collideTriangleFaceAndCapsule(
	triangle *[3]Vec3, plane Plane, capsule *Capsule, limit float32,
) bool {
	segment := capsuleSegment(capsule.Center1, capsule.Center2)
	if !clipSegmentToTriangle(&segment, triangle, plane.Normal) {
		return false
	}
	distance1 := planeSeparation(plane, segment[0].position)
	distance2 := planeSeparation(plane, segment[1].position)
	if distance1 > limit && distance2 > limit {
		return false
	}

	m.Normal = plane.Normal
	m.Feature = FeatureTriangleFace
	point1 := MulSub(segment[0].position, float32(0.5*(distance1+capsule.Radius)), plane.Normal)
	point2 := MulSub(segment[1].position, float32(0.5*(distance2+capsule.Radius)), plane.Normal)
	m.add(point1, distance1-capsule.Radius, segment[0].pair)
	m.add(point2, distance2-capsule.Radius, segment[1].pair)
	return true
}

// triangleCapsuleEdgeAxis returns the best axis between an edge of the
// triangle and the capsule. The normal points away from the triangle.
func triangleCapsuleEdgeAxis(triangle *[3]Vec3, plane Plane, capsule *Capsule) separatingAxis {
	const squaredTolerance = parallelEdgeTolerance * parallelEdgeTolerance

	best := separatingAxis{separation: -math.MaxFloat32, indexA: nullIndex, indexB: nullIndex}
	capsuleEdge := capsule.Center2.Sub(capsule.Center1)
	a := capsuleEdge.Dot(plane.Normal)

	edge := 2
	for next, vertex2 := range triangle {
		vertex1 := triangle[edge]

		// The edge acts as a face with no area that looks to the side. The
		// axis is then between the normals of two faces, as in two hulls.
		sideNormal := Cross(vertex2.Sub(vertex1), plane.Normal).Normalize()
		b := capsuleEdge.Dot(sideNormal)

		if !(float32(a*a)+float32(b*b) < squaredTolerance*capsuleEdge.LenSq()) {
			var axis Vec3
			if a*b <= 0 {
				axis = Lerp(sideNormal, plane.Normal, b/(b-a))
			} else {
				axis = Lerp(sideNormal, Neg(plane.Normal), b/(a+b))
			}
			axis = axis.Normalize()
			if separation := axis.Dot(capsule.Center1.Sub(vertex1)); separation > best.separation {
				best = separatingAxis{normal: axis, separation: separation, indexA: edge, indexB: 0}
			}
		}
		edge = next
	}
	return best
}

// CollideTriangleAndCapsule computes the contact of a triangle and a capsule.
// The triangle is in the frame of the capsule. Keep the cache between two
// calls for the same shapes to make the second one faster. It can be nil.
//
// The slice points gives memory for the result, so that a loop over a mesh
// does not allocate. It can be nil.
func CollideTriangleAndCapsule(
	triangleA *[3]Vec3, capsuleB *Capsule, cache *SimplexCache, points []LocalManifoldPoint,
) TriangleManifold {
	if cache == nil {
		cache = &SimplexCache{}
	}
	m := TriangleManifold{Points: points[:0]}
	radius := capsuleB.Radius
	plane := makePlaneFromPoints(triangleA[0], triangleA[1], triangleA[2])
	if planeSeparation(plane, Lerp(capsuleB.Center1, capsuleB.Center2, 0.5)) < 0 {
		return m
	}

	closest := ShapeDistance(&DistanceInput{
		ProxyA:    ShapeProxy{Points: triangleA[:]},
		ProxyB:    ShapeProxy{Points: []Vec3{capsuleB.Center1, capsuleB.Center2}},
		Transform: TransformIdentity(),
	}, cache, nil)
	if closest.Distance > radius+SpeculativeDistance {
		return m
	}

	if closest.Distance > 100*scalarEpsilon {
		// Two points are more stable than one. They need a capsule that is not
		// beside the triangle.
		const faceTolerance = 0.2
		normal := closest.PointB.Sub(closest.PointA).Normalize()
		if AbsFloat(plane.Normal.Dot(normal)) > faceTolerance &&
			m.collideTriangleFaceAndCapsule(triangleA, plane, capsuleB, math.MaxFloat32) {
			return m
		}

		m.Normal = normal
		m.Feature = simplexFeature(cache)
		point := Lerp(closest.PointA, MulSub(closest.PointB, radius, normal), 0.5)
		m.add(point, closest.Distance-radius, FeaturePair{})
		return m
	}

	// The segment goes through the triangle.
	faceSeparation := MinFloat(planeSeparation(plane, capsuleB.Center1), planeSeparation(plane, capsuleB.Center2))
	if faceSeparation > radius {
		return m
	}
	edgeAxis := triangleCapsuleEdgeAxis(triangleA, plane, capsuleB)
	if edgeAxis.separation > radius {
		return m
	}

	faceSeparation -= radius
	ok := m.collideTriangleFaceAndCapsule(triangleA, plane, capsuleB, SpeculativeDistance+radius)
	if ok {
		faceSeparation = MinFloat(m.Points[0].Separation, m.Points[1].Separation)
	}
	if edgeAxis.indexA == nullIndex || (ok && edgeAxis.separation-radius <= faceSeparation+LinearSlop) {
		return m
	}

	// The edge is clearly better than the face, or the face has no points.
	start := triangleA[edgeAxis.indexA]
	direction := triangleA[(edgeAxis.indexA+1)%3].Sub(start)
	line := LineDistance(start, direction, capsuleB.Center1, capsuleB.Center2.Sub(capsuleB.Center1))
	if !line.isWithinSegments() {
		return m
	}
	m.Points = m.Points[:0]
	m.Normal = edgeAxis.normal
	m.Feature = triangleEdgeFeature(edgeAxis.indexA)
	point := Lerp(line.Point1, MulSub(line.Point2, radius, m.Normal), 0.5)
	separation := m.Normal.Dot(capsuleB.Center1.Sub(start))
	m.add(point, separation-radius, makeFeaturePair(featureShapeA, edgeAxis.indexA, featureShapeB, 0))
	return m
}

// triangleHull is a triangle and a hull in the same frame.
type triangleHull struct {
	points [3]Vec3
	edges  [3]Vec3
	plane  Plane
	hull   *HullData

	// limit is the distance from which the shapes do not touch.
	limit float32

	// speculative keeps the points above the limit too.
	speculative bool

	// buffer is the memory for the points of the result.
	buffer []LocalManifoldPoint
}

// support returns the vertex of the triangle that is the farthest in a
// direction.
func (t *triangleHull) support(direction Vec3) int {
	index := 0
	distance := t.points[0].Dot(direction)
	if d := t.points[1].Dot(direction); d > distance {
		distance = d
		index = 1
	}
	if t.points[2].Dot(direction) > distance {
		index = 2
	}
	return index
}

// triangleFaceAxis returns the axis of the triangle face.
func (t *triangleHull) triangleFaceAxis() separatingAxis {
	vertex := findHullSupportVertex(t.hull, Neg(t.plane.Normal))
	return separatingAxis{
		normal:     t.plane.Normal,
		separation: planeSeparation(t.plane, t.hull.points[vertex]),
		indexA:     0,
		indexB:     vertex,
	}
}

// hullFaceAxis returns the axis of one face of the hull.
func (t *triangleHull) hullFaceAxis(face int) separatingAxis {
	plane := t.hull.planes[face]
	normal := Neg(plane.Normal)
	vertex := t.support(normal)
	return separatingAxis{
		normal:     normal,
		separation: planeSeparation(plane, t.points[vertex]),
		indexA:     vertex,
		indexB:     face,
	}
}

// bestHullFaceAxis returns the best axis of the hull faces.
func (t *triangleHull) bestHullFaceAxis() separatingAxis {
	best := separatingAxis{separation: float32(math.Inf(-1)), indexA: nullIndex, indexB: nullIndex}
	for i := range t.hull.planes {
		if axis := t.hullFaceAxis(i); axis.separation > best.separation {
			best = axis
		}
	}
	return best
}

// edgeAxis returns the axis of an edge of the triangle and an edge of the hull.
// It returns false when the two edges do not make a face of the Minkowski
// difference, or when they are almost parallel.
func (t *triangleHull) edgeAxis(triangleEdge, hullEdge int) (separatingAxis, bool) {
	edge, twin := t.hull.edges[hullEdge], t.hull.edges[hullEdge+1]
	start := t.hull.points[edge.Origin]
	normal1 := t.hull.planes[edge.Face].Normal
	normal2 := t.hull.planes[twin.Face].Normal
	direction := t.edges[triangleEdge]

	cab := normal1.Dot(direction)
	dab := normal2.Dot(direction)
	if !(cab*dab < 0) {
		return separatingAxis{}, false
	}
	bcd := t.plane.Normal.Dot(t.hull.points[twin.Origin].Sub(start))
	if !(cab*bcd > 0) {
		return separatingAxis{}, false
	}
	axis, ok := edgePairAxis(normal1, normal2, direction, cab, dab)
	if !ok {
		return separatingAxis{}, false
	}
	return separatingAxis{
		normal:     Neg(axis),
		separation: axis.Dot(t.points[triangleEdge].Sub(start)),
		indexA:     triangleEdge,
		indexB:     hullEdge,
	}, true
}

// bestEdgeAxis returns the best axis of the edge pairs.
func (t *triangleHull) bestEdgeAxis() separatingAxis {
	best := separatingAxis{separation: float32(math.Inf(-1)), indexA: nullIndex, indexB: nullIndex}

	// Most pairs do not make a face, so this finds the others first.
	pairs := t.hull.facingEdges(&t.edges, t.plane.Normal)
	edges := featureSet{pairs[0][0] | pairs[1][0] | pairs[2][0], pairs[0][1] | pairs[1][1] | pairs[2][1]}
	for i := edges.next(0); i != nullIndex; i = edges.next(i + 1) {
		for j := range pairs {
			if !pairs[j].has(i) {
				continue
			}
			if axis, ok := t.edgeAxis(j, 2*i); ok && axis.separation > best.separation {
				best = axis
			}
		}
	}
	return best
}

// none is the result without a contact.
func (t *triangleHull) none() (TriangleManifold, SATCache) {
	return TriangleManifold{Points: t.buffer[:0]}, SATCache{}
}

// collideHullFace clips the triangle against a face of the hull. The type of
// the returned cache is InvalidAxis when the shapes do not touch.
func (t *triangleHull) collideHullFace(axis separatingAxis) (TriangleManifold, SATCache) {
	refPlane := t.hull.planes[axis.indexB]

	var buffer1, buffer2 [maxClipPoints]clipVertex
	polygon := buffer1[:0]
	for i, p := range t.points {
		polygon = append(polygon, clipVertex{
			position:   p,
			separation: planeSeparation(refPlane, p),
			pair:       makeFeaturePair(featureShapeB, (i+2)%3, featureShapeB, i),
		})
	}
	polygon = t.hull.clipToFace(polygon, buffer2[:0], axis.indexB)
	if len(polygon) < 3 {
		return t.none()
	}

	m, _ := t.none()
	minSeparation := float32(math.MaxFloat32)
	for _, p := range polygon {
		minSeparation = MinFloat(minSeparation, p.separation)
		if t.speculative || p.separation <= t.limit {
			m.add(MulSub(p.position, p.separation, refPlane.Normal), p.separation, p.pair.flip())
		}
	}
	if minSeparation > t.limit {
		return t.none()
	}

	m.Normal = Neg(refPlane.Normal)
	m.Feature = FeatureHullFace
	return m, axis.cache(minSeparation, FaceAxisB)
}

// collideTriangleFace clips a face of the hull against the triangle.
func (t *triangleHull) collideTriangleFace(axis separatingAxis) (TriangleManifold, SATCache) {
	var buffer1, buffer2 [maxClipPoints]clipVertex
	polygon, spare := buffer1[:0], buffer2[:0]

	first := t.hull.faces[findIncidentFace(t.hull, t.plane.Normal, axis.indexB)].Edge
	for index := first; ; {
		next := t.hull.edges[index].Next
		position := t.hull.points[t.hull.edges[next].Origin]
		polygon = append(polygon, clipVertex{
			position:   position,
			separation: planeSeparation(t.plane, position),
			pair:       makeFeaturePair(featureShapeB, int(index), featureShapeB, int(next)),
		})
		index = next
		if index == first {
			break
		}
	}

	for i, edge := range t.edges {
		side := makePlaneFromNormalAndPoint(Cross(edge, t.plane.Normal).Normalize(), t.points[i])
		clipped := clipPolygon(spare[:0], polygon, side, i, t.plane)
		polygon, spare = clipped, polygon
		if len(polygon) == 0 {
			return t.none()
		}
	}

	m, _ := t.none()
	minSeparation := float32(math.MaxFloat32)
	for _, p := range polygon {
		minSeparation = MinFloat(minSeparation, p.separation)
		if t.speculative || p.separation <= t.limit {
			m.add(p.position, p.separation, p.pair)
		}
	}
	if minSeparation >= t.limit {
		return t.none()
	}

	m.Normal = t.plane.Normal
	m.Feature = FeatureTriangleFace
	return m, axis.cache(minSeparation, FaceAxisA)
}

// collideEdges returns the point where an edge of the triangle crosses an edge
// of the hull.
func (t *triangleHull) collideEdges(axis separatingAxis) (TriangleManifold, SATCache) {
	edge := t.hull.edges[axis.indexB]
	startA := t.points[axis.indexA]
	startB := t.hull.points[edge.Origin]
	directionB := t.hull.points[t.hull.edges[edge.Twin].Origin].Sub(startB)
	line := LineDistance(startA, t.edges[axis.indexA], startB, directionB)
	if !line.isWithinSegments() {
		return t.none()
	}

	m, _ := t.none()
	m.Normal = axis.normal
	m.Feature = triangleEdgeFeature(axis.indexA)
	separation := axis.normal.Dot(startB.Sub(startA))
	pair := makeFeaturePair(featureShapeA, axis.indexA, featureShapeB, axis.indexB)
	m.add(line.Point1.Add(line.Point2).Mul(0.5), separation, pair)
	return m, axis.cache(separation, EdgePairAxis)
}

// collideCached tests the axis of the last call again. It returns false when
// the axis no longer describes the contact.
func (t *triangleHull) collideCached(cache *SATCache) (TriangleManifold, bool) {
	m, found := t.none()
	switch cache.Type {
	case FaceAxisA:
		axis := t.triangleFaceAxis()
		if axis.separation > t.limit {
			return m, true
		}
		m, found = t.collideTriangleFace(axis)

	case FaceAxisB:
		axis := t.hullFaceAxis(int(cache.IndexB))
		if axis.separation > t.limit {
			return m, true
		}
		// Another axis can be better when the overlap is deep.
		if axis.separation < -2*LinearSlop {
			return m, false
		}
		m, found = t.collideHullFace(axis)

	case EdgePairAxis:
		axis, ok := t.edgeAxis(int(cache.IndexA), int(cache.IndexB))
		if !ok {
			return m, false
		}
		if axis.separation > t.limit {
			return m, true
		}
		if !(AbsFloat(cache.Separation-axis.separation) < LinearSlop) {
			return m, false
		}
		m, _ = t.collideEdges(axis)
		return m, len(m.Points) > 0

	default:
		panic("box3d: the SATCache holds an axis that is not for a triangle and a hull")
	}
	return m, found.Type != InvalidAxis && AbsFloat(cache.Separation-found.Separation) < LinearSlop
}

// collideManual makes the contact of the best axis of one kind.
func (t *triangleHull) collideManual(kind SeparatingFeature) (TriangleManifold, SATCache) {
	switch kind {
	case ManualFaceAxisA:
		return t.collideTriangleFace(t.triangleFaceAxis())
	case ManualFaceAxisB:
		return t.collideHullFace(t.bestHullFaceAxis())
	}
	axis := t.bestEdgeAxis()
	if axis.indexA == nullIndex {
		m, _ := t.none()
		return m, SATCache{Type: kind}
	}
	return t.collideEdges(axis)
}

// CollideTriangleAndHull computes the contact of a triangle and a hull. The
// triangle is in the frame of the hull. The contact can have more than four
// points. Keep the cache between two calls for the same shapes to make the
// second one faster. It can be nil.
//
// With enableSpeculative, shapes a little apart get points too: see
// [SpeculativeDistance]. Without it, the limit is [MeshRestOffset].
//
// The slice points gives memory for the result, so that a loop over a mesh
// does not allocate. It can be nil.
func CollideTriangleAndHull(
	triangleA *[3]Vec3, hullB *HullData, cache *SATCache, enableSpeculative bool, points []LocalManifoldPoint,
) TriangleManifold {
	if cache == nil {
		cache = &SATCache{}
	}
	v1, v2, v3 := triangleA[0], triangleA[1], triangleA[2]
	t := triangleHull{
		points:      *triangleA,
		edges:       [3]Vec3{v2.Sub(v1), v3.Sub(v2), v1.Sub(v3)},
		plane:       makePlaneFromPoints(v1, v2, v3),
		hull:        hullB,
		limit:       MeshRestOffset,
		speculative: enableSpeculative,
		buffer:      points,
	}
	if enableSpeculative {
		t.limit = SpeculativeDistance
	}
	m, _ := t.none()

	// A hull that was behind the triangle must move a little before it can
	// collide. This avoids jitter on a mesh with waves.
	offset := planeSeparation(t.plane, hullB.center)
	if cache.Type == BacksideAxis {
		if AbsFloat(cache.Separation-offset) < LinearSlop {
			return m
		}
		cache.Type = InvalidAxis
	}
	if offset < -LinearSlop {
		cache.Type = BacksideAxis
		cache.Separation = offset
		return m
	}

	switch cache.Type {
	case InvalidAxis:
	case ManualFaceAxisA, ManualFaceAxisB, ManualEdgePairAxis:
		m, *cache = t.collideManual(cache.Type)
		return m
	default:
		if m, ok := t.collideCached(cache); ok {
			cache.Hit = true
			return m
		}
	}

	faceA := t.triangleFaceAxis()
	if faceA.separation > t.limit {
		*cache = faceA.cache(faceA.separation, FaceAxisA)
		return m
	}
	faceB := t.bestHullFaceAxis()
	if faceB.separation > t.limit {
		*cache = faceB.cache(faceB.separation, FaceAxisB)
		return m
	}
	edge := t.bestEdgeAxis()
	if edge.separation > t.limit {
		*cache = edge.cache(edge.separation, EdgePairAxis)
		return m
	}

	// A hull face that looks the same way as the triangle would push the hull
	// through it.
	const oppositeTolerance = -0.25
	isOpposite := faceB.normal.Dot(t.plane.Normal) < oppositeTolerance
	if faceB.separation >= faceA.separation && !isOpposite {
		m, *cache = t.collideHullFace(faceB)
	} else {
		m, *cache = t.collideTriangleFace(faceA)
	}

	if edge.indexA != nullIndex {
		// The normal of a hull face that points along the edge would catch on
		// the edge, so the edge pair is better.
		const crossingTolerance = 0.1
		crossesEdge := len(m.Points) > 0 && m.Feature == FeatureHullFace &&
			edge.separation > cache.Separation &&
			AbsFloat(faceB.normal.Dot(t.edges[edge.indexA].Normalize())) > crossingTolerance

		maxFaceSeparation := MaxFloat(faceA.separation, faceB.separation)
		if crossesEdge || (len(m.Points) == 0 && edge.separation > maxFaceSeparation) ||
			(len(m.Points) == 1 && edge.separation > cache.Separation+LinearSlop) {
			m, *cache = t.collideEdges(edge)
			if crossesEdge && len(m.Points) == 0 {
				m, *cache = t.collideHullFace(faceB)
			}
		}
	}

	// Shapes that are a little apart can have no point on any axis. The closest
	// points keep a fast hull from going through the triangle.
	if len(m.Points) == 0 {
		var simplex SimplexCache
		closest := ShapeDistance(&DistanceInput{
			ProxyA:    ShapeProxy{Points: t.points[:]},
			ProxyB:    hullB.proxy(),
			Transform: TransformIdentity(),
		}, &simplex, nil)
		if 0 < closest.Distance && closest.Distance <= t.limit {
			m.Normal = closest.Normal
			m.Feature = simplexFeature(&simplex)
			m.add(closest.PointB, closest.Distance, FeaturePair{})
		}
	}
	return m
}
