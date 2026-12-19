package b3

import "math"

// maxClipPoints is the room for the polygon of a face that is being clipped.
const maxClipPoints = 64

// add appends a point to the manifold.
func (m *LocalManifold) add(point Vec3, separation float32, pair FeaturePair) {
	m.Points[m.PointCount] = LocalManifoldPoint{Point: point, Separation: separation, Pair: pair}
	m.PointCount++
}

// singlePoint returns a manifold with one point.
func singlePoint(normal, point Vec3, separation float32, pair FeaturePair) LocalManifold {
	m := LocalManifold{Normal: normal}
	m.add(point, separation, pair)
	return m
}

// contactNormal returns the direction and the length of the vector between two
// centers. Centers at the same place give the y axis.
func contactNormal(offset Vec3) (Vec3, float32) {
	distance := offset.Len()
	if distance*distance > scalarTiny {
		return offset.Mul(1 / distance), distance
	}
	return Vec3AxisY(), distance
}

// CollideSpheres computes the contact of two spheres. The transform takes B to
// the frame of A.
func CollideSpheres(sphereA, sphereB *Sphere, transformBtoA Transform) LocalManifold {
	centerA := sphereA.Center
	centerB := TransformPoint(transformBtoA, sphereB.Center)

	totalRadius := sphereA.Radius + sphereB.Radius
	maxDistance := totalRadius + SpeculativeDistance
	offset := centerB.Sub(centerA)
	if offset.LenSq() > maxDistance*maxDistance {
		return LocalManifold{}
	}

	// The point is halfway between the two surfaces.
	normal, distance := contactNormal(offset)
	point := MulSub(MulAdd(centerA, sphereA.Radius, normal).Add(centerB), sphereB.Radius, normal).Mul(0.5)
	return singlePoint(normal, point, distance-totalRadius, FeaturePair{})
}

// CollideCapsuleAndSphere computes the contact of a capsule and a sphere. The
// transform takes B to the frame of A.
func CollideCapsuleAndSphere(capsuleA *Capsule, sphereB *Sphere, transformBtoA Transform) LocalManifold {
	center := TransformPoint(transformBtoA, sphereB.Center)

	totalRadius := sphereB.Radius + capsuleA.Radius
	maxDistance := totalRadius + SpeculativeDistance
	closest := PointToSegmentDistance(capsuleA.Center1, capsuleA.Center2, center)
	offset := center.Sub(closest)
	if offset.LenSq() > maxDistance*maxDistance {
		return LocalManifold{}
	}

	normal, distance := contactNormal(offset)
	point := MulAdd(MulSub(center, sphereB.Radius, normal).Add(closest), capsuleA.Radius, normal).Mul(0.5)
	return singlePoint(normal, point, distance-totalRadius, FeaturePair{})
}

// CollideHullAndSphere computes the contact of a hull and a sphere. The
// transform takes B to the frame of A. Keep the cache between two calls for
// the same shapes to make the second one faster. It can be nil.
func CollideHullAndSphere(
	hullA *HullData, sphereB *Sphere, transformBtoA Transform, cache *SimplexCache,
) LocalManifold {
	if cache == nil {
		cache = &SimplexCache{}
	}
	center := TransformPoint(transformBtoA, sphereB.Center)
	radius := sphereB.Radius

	closest := ShapeDistance(&DistanceInput{
		ProxyA:    hullA.proxy(),
		ProxyB:    ShapeProxy{Points: []Vec3{center}},
		Transform: TransformIdentity(),
	}, cache, nil)
	if closest.Distance > radius+SpeculativeDistance {
		*cache = SimplexCache{}
		return LocalManifold{}
	}

	var normal Vec3
	distance := closest.Distance
	if distance > 100*scalarEpsilon {
		normal = closest.PointB.Sub(closest.PointA).Normalize()
	} else {
		// The center is inside the hull. Push it out of the nearest face.
		distance = -math.MaxFloat32
		for _, plane := range hullA.planes {
			if d := planeSeparation(plane, center); d > distance {
				distance = d
				normal = plane.Normal
			}
		}
	}

	onHull := MulAdd(center, 0-center.Sub(closest.PointA).Dot(normal), normal)
	onSphere := MulSub(center, radius, normal)
	return singlePoint(normal, Lerp(onHull, onSphere, 0.5), distance-radius, FeaturePair{})
}

// capsuleSegment returns the two ends of a capsule as vertices to clip.
func capsuleSegment(p, q Vec3) [2]clipVertex {
	return [2]clipVertex{
		{position: p, pair: makeFeaturePair(featureShapeA, 0, featureShapeA, 0)},
		{position: q, pair: makeFeaturePair(featureShapeA, 1, featureShapeA, 1)},
	}
}

// clipSegment keeps the part of a segment behind a plane. It returns false
// when the part has no length.
func clipSegment(segment *[2]clipVertex, plane Plane) bool {
	distance1 := planeSeparation(plane, segment[0].position)
	distance2 := planeSeparation(plane, segment[1].position)
	if distance1 <= 0 && distance2 <= 0 {
		return true
	}
	if !(distance1*distance2 < 0) {
		return false
	}

	cutSegment(segment, distance1, distance2)
	return true
}

// cutSegment cuts a segment at a plane. The distances of its ends to the plane
// have different signs. The end that is behind comes first in the result, so
// the segment can turn around.
func cutSegment(segment *[2]clipVertex, distance1, distance2 float32) {
	vertex1, vertex2 := segment[0], segment[1]
	t := distance1 / (distance1 - distance2)
	cut := clipVertex{position: Lerp(vertex1.position, vertex2.position, t)}
	if distance1 > 0 {
		cut.pair = vertex1.pair
		segment[0] = vertex2
	} else {
		cut.pair = vertex2.pair
	}
	segment[1] = cut
}

// sidePlane returns the plane through an edge of a face that looks away from
// the face, and the next edge.
func (h *HullData) sidePlane(edgeIndex uint8, faceNormal Vec3) (Plane, uint8) {
	edge := h.edges[edgeIndex]
	vertex1 := h.points[edge.Origin]
	vertex2 := h.points[h.edges[edge.Next].Origin]
	tangent := vertex2.Sub(vertex1).Normalize()
	return makePlaneFromNormalAndPoint(Cross(tangent, faceNormal), vertex1), edge.Next
}

// clipSegmentToFace clips a segment against the sides of a face.
func (h *HullData) clipSegmentToFace(segment *[2]clipVertex, face int) bool {
	first := h.faces[face].Edge
	for edge := first; ; {
		var side Plane
		side, edge = h.sidePlane(edge, h.planes[face].Normal)
		if !clipSegment(segment, side) {
			return false
		}
		if edge == first {
			return true
		}
	}
}

// CollideCapsules computes the contact of two capsules. Capsules that are
// almost parallel get two points. The transform takes B to the frame of A.
func CollideCapsules(capsuleA, capsuleB *Capsule, transformBtoA Transform) LocalManifold {
	a1, a2 := capsuleA.Center1, capsuleA.Center2
	b1 := TransformPoint(transformBtoA, capsuleB.Center1)
	b2 := TransformPoint(transformBtoA, capsuleB.Center2)
	radiusA, radiusB := capsuleA.Radius, capsuleB.Radius

	const minDistance = 0.01 * LinearSlop
	radius := radiusA + radiusB
	maxDistance := radius + SpeculativeDistance

	closest := SegmentDistance(a1, a2, b1, b2)
	offset := closest.Point2.Sub(closest.Point1)
	distanceSq := offset.LenSq()
	if distanceSq > maxDistance*maxDistance || distanceSq < minDistance*minDistance {
		return LocalManifold{}
	}

	lengthA, axisA := GetLengthAndNormalize(a2.Sub(a1))
	lengthB, axisB := GetLengthAndNormalize(b2.Sub(b1))
	if lengthA < MinCapsuleLength || lengthB < MinCapsuleLength {
		return LocalManifold{}
	}

	// The cross product of two unit vectors is the sine of their angle.
	const parallelTolerance float32 = 0.05
	if Cross(axisA, axisB).LenSq() < parallelTolerance*parallelTolerance {
		segment := capsuleSegment(b1, b2)
		if clipSegment(&segment, Plane{Normal: Neg(axisA), Offset: -axisA.Dot(a1)}) &&
			clipSegment(&segment, Plane{Normal: axisA, Offset: axisA.Dot(a2)}) {
			p1, p2 := segment[0].position, segment[1].position
			closest1 := PointToSegmentDistance(a1, a2, p1)
			closest2 := PointToSegmentDistance(a1, a2, p2)
			distance1 := closest1.Distance(p1)
			distance2 := closest2.Distance(p2)
			if distance1 <= radius && distance2 <= radius {
				if distance1 < minDistance || distance2 < minDistance {
					return LocalManifold{}
				}

				normal1 := p1.Sub(closest1).Mul(1 / distance1)
				normal2 := p2.Sub(closest2).Mul(1 / distance2)
				m := LocalManifold{Normal: normal1.Add(normal2).Normalize()}
				point1 := MulSub(MulAdd(p1, radiusA, normal1).Add(closest1), radiusB, m.Normal).Mul(0.5)
				point2 := MulSub(MulAdd(p2, radiusA, normal2).Add(closest2), radiusB, m.Normal).Mul(0.5)
				m.add(point1, distance1-radius, segment[0].pair)
				m.add(point2, distance2-radius, segment[1].pair)
				return m
			}
		}
	}

	distance, normal := GetLengthAndNormalize(offset)
	point := MulSub(MulAdd(closest.Point1, radiusA, normal).Add(closest.Point2), radiusB, normal).Mul(0.5)
	return singlePoint(normal, point, distance-radius, FeaturePair{})
}

// capsuleFaceAxis returns the face of the hull that is the farthest from the
// segment.
func capsuleFaceAxis(hull *HullData, segment *[2]Vec3) separatingAxis {
	best := separatingAxis{separation: -math.MaxFloat32, indexA: nullIndex, indexB: nullIndex}
	for i, plane := range hull.planes {
		vertex := pointSupport(segment[:], Neg(plane.Normal))
		if separation := planeSeparation(plane, segment[vertex]); separation > best.separation {
			best = separatingAxis{normal: plane.Normal, separation: separation, indexA: i, indexB: vertex}
		}
	}
	return best
}

// edgePairAxis returns the unit axis that is perpendicular to an edge of A and
// to an edge of B. It is between the two face normals of the edge of B, so it
// points from B to A. The values cba and dba are the dot products of these
// normals with the edge of A, and they have different signs. It returns false
// when the edges are almost parallel.
func edgePairAxis(normalC, normalD, edgeA Vec3, cba, dba float32) (Vec3, bool) {
	const squaredTolerance = parallelEdgeTolerance * parallelEdgeTolerance
	if MaxFloat(float32(cba*cba), float32(dba*dba)) < squaredTolerance*edgeA.LenSq() {
		return Vec3{}, false
	}
	return Lerp(normalC, normalD, cba/(cba-dba)).Normalize(), true
}

// capsuleEdgeAxis returns the best axis between an edge of the hull and the
// segment. The normal points from the hull to the segment, indexB is the edge,
// and indexA is null when no edge makes an axis.
func capsuleEdgeAxis(hull *HullData, segment *[2]Vec3) separatingAxis {
	best := separatingAxis{separation: -math.MaxFloat32, indexA: nullIndex, indexB: nullIndex}
	end := segment[1]
	direction := end.Sub(segment[0])
	for i := 0; i < len(hull.edges); i += 2 {
		edge, twin := hull.edges[i], hull.edges[i+1]
		normalC := hull.planes[edge.Face].Normal
		normalD := hull.planes[twin.Face].Normal

		// The normals of a segment are a circle on the Gauss map, so the arc
		// of the edge crosses it when its ends are on different sides.
		cba := normalC.Dot(direction)
		dba := normalD.Dot(direction)
		if !(cba*dba < 0) {
			continue
		}
		axis, ok := edgePairAxis(normalC, normalD, direction, cba, dba)
		if !ok {
			continue
		}
		if separation := axis.Dot(end.Sub(hull.points[twin.Origin])); separation > best.separation {
			best = separatingAxis{normal: axis, separation: separation, indexA: 0, indexB: i}
		}
	}
	return best
}

// collideFaceAndCapsule clips the segment against a face. It returns false
// when a part of the segment is not over the face, or is above the limit.
func collideFaceAndCapsule(
	hull *HullData, face int, segment *[2]Vec3, radius, limit float32,
) (LocalManifold, bool) {
	clipped := capsuleSegment(segment[0], segment[1])
	if !hull.clipSegmentToFace(&clipped, face) {
		return LocalManifold{}, false
	}

	plane := hull.planes[face]
	distance1 := planeSeparation(plane, clipped[0].position)
	distance2 := planeSeparation(plane, clipped[1].position)
	if distance1 > limit && distance2 > limit {
		return LocalManifold{}, false
	}

	m := LocalManifold{Normal: plane.Normal}
	point1 := MulSub(clipped[0].position, float32(0.5*(distance1+radius)), plane.Normal)
	point2 := MulSub(clipped[1].position, float32(0.5*(distance2+radius)), plane.Normal)
	m.add(point1, distance1-radius, clipped[0].pair)
	m.add(point2, distance2-radius, clipped[1].pair)
	return m, true
}

// CollideHullAndCapsule computes the contact of a hull and a capsule. The
// transform takes B to the frame of A. Keep the cache between two calls for
// the same shapes to make the second one faster. It can be nil.
func CollideHullAndCapsule(
	hullA *HullData, capsuleB *Capsule, transformBtoA Transform, cache *SimplexCache,
) LocalManifold {
	if cache == nil {
		cache = &SimplexCache{}
	}
	radius := capsuleB.Radius

	closest := ShapeDistance(&DistanceInput{
		ProxyA:    hullA.proxy(),
		ProxyB:    ShapeProxy{Points: []Vec3{capsuleB.Center1, capsuleB.Center2}},
		Transform: transformBtoA,
	}, cache, nil)
	if closest.Distance > radius+SpeculativeDistance {
		*cache = SimplexCache{}
		return LocalManifold{}
	}

	segment := [2]Vec3{
		TransformPoint(transformBtoA, capsuleB.Center1),
		TransformPoint(transformBtoA, capsuleB.Center2),
	}

	if closest.Distance > 100*scalarEpsilon {
		// Two points are more stable than one. They need a capsule that lies on
		// a face.
		const faceTolerance = 0.998
		normal := closest.Normal
		face := findHullSupportFace(hullA, normal)
		if AbsFloat(hullA.planes[face].Normal.Dot(normal)) > faceTolerance {
			m, ok := collideFaceAndCapsule(hullA, face, &segment, radius, radius+SpeculativeDistance)
			if ok {
				return m
			}
		}

		point := MulSub(closest.PointA, radius, normal).Add(closest.PointB).Mul(0.5)
		return singlePoint(normal, point, closest.Distance-radius, FeaturePair{})
	}

	// The segment goes through the hull.
	faceAxis := capsuleFaceAxis(hullA, &segment)
	if faceAxis.separation > radius {
		return LocalManifold{}
	}
	edgeAxis := capsuleEdgeAxis(hullA, &segment)
	if edgeAxis.separation > radius {
		return LocalManifold{}
	}

	faceSeparation := faceAxis.separation - radius
	m, ok := collideFaceAndCapsule(hullA, faceAxis.indexA, &segment, radius, SpeculativeDistance)
	if ok {
		faceSeparation = MinFloat(m.Points[0].Separation, m.Points[1].Separation)
	}
	if edgeAxis.indexA == nullIndex || (ok && edgeAxis.separation-radius <= faceSeparation+LinearSlop) {
		return m
	}

	// The edge is clearly better than the face, or the face has no points.
	edge := hullA.edges[edgeAxis.indexB]
	start := hullA.points[edge.Origin]
	direction := hullA.points[hullA.edges[edge.Twin].Origin].Sub(start)
	line := LineDistance(start, direction, segment[0], segment[1].Sub(segment[0]))
	if !line.isWithinSegments() {
		return m
	}
	normal := edgeAxis.normal
	point := MulSub(line.Point1, radius, normal).Add(line.Point2).Mul(0.5)
	separation := normal.Dot(line.Point2.Sub(line.Point1))
	pair := makeFeaturePair(featureShapeA, edgeAxis.indexA, featureShapeB, edgeAxis.indexB)
	return singlePoint(normal, point, separation-radius, pair)
}

// reduceManifoldPoints moves at most four of the points to the manifold. It
// keeps a deep point and the points that make a large area. It changes the
// order of the slice.
func reduceManifoldPoints(m *LocalManifold, points []clipVertex) {
	take := func(index int) Vec3 {
		p := points[index]
		m.add(p.position, p.separation, p.pair)
		points[index] = points[len(points)-1]
		points = points[:len(points)-1]
		return p.position
	}

	if len(points) <= MaxManifoldPoints {
		for _, p := range points {
			m.add(p.position, p.separation, p.pair)
		}
		return
	}

	// A point must be clearly better than one before it. This keeps the choice
	// the same from step to step.
	const bias float32 = 0.95
	const minArea = SpeculativeDistance * SpeculativeDistance
	normal := m.Normal

	// Find a deep point that is far in an arbitrary direction.
	bestIndex := nullIndex
	bestScore := float32(-math.MaxFloat32)
	direction := arbitraryPerp(normal)
	for i := range points {
		p := &points[i]
		if p.separation > SpeculativeDistance {
			continue
		}
		if score := -p.separation + direction.Dot(p.position); bias*score > bestScore {
			bestIndex = i
			bestScore = score
		}
	}
	if bestIndex == nullIndex {
		return
	}
	a := take(bestIndex)

	// Find the point that is the farthest from a along the plane.
	bestIndex = nullIndex
	bestScore = 0
	for i := range points {
		d := points[i].position.Sub(a)
		d = MulSub(d, d.Dot(normal), normal)
		depth := MaxFloat(0, -points[i].separation)
		if score := d.LenSq() + float32(4*depth*depth); bias*score > bestScore {
			bestIndex = i
			bestScore = score
		}
	}
	if bestScore < minArea {
		return
	}
	b := take(bestIndex)

	// Find the point that makes the largest triangle.
	bestIndex = nullIndex
	bestScore = minArea
	var bestArea float32
	ab := b.Sub(a)
	for i := range points {
		area := normal.Dot(Cross(ab, points[i].position.Sub(a)))
		if score := AbsFloat(area); bias*score >= bestScore {
			bestIndex = i
			bestScore = score
			bestArea = area
		}
	}
	if bestIndex == nullIndex {
		return
	}
	c := take(bestIndex)

	// Find the point that adds the most area outside the triangle.
	bestIndex = nullIndex
	bestScore = minArea
	sign := float32(1)
	if bestArea < 0 {
		sign = -1
	}
	cb := c.Sub(b)
	ac := a.Sub(c)
	for i := range points {
		p := points[i].position
		u1 := float32(sign * normal.Dot(Cross(p.Sub(a), ab)))
		u2 := float32(sign * normal.Dot(Cross(p.Sub(b), cb)))
		u3 := float32(sign * normal.Dot(Cross(p.Sub(c), ac)))
		if score := MaxFloat(u1, MaxFloat(u2, u3)); bias*score > bestScore {
			bestIndex = i
			bestScore = score
		}
	}
	if bestIndex != nullIndex {
		take(bestIndex)
	}
}

// appendFacePolygon appends the vertices of a face of hull B, in the frame of
// hull A.
func appendFacePolygon(
	polygon []clipVertex, hull *HullData, face int, transformBtoA Transform, refPlane Plane,
) []clipVertex {
	matrix := MakeMatrixFromQuat(transformBtoA.Q)
	first := hull.faces[face].Edge
	for index := first; ; {
		next := hull.edges[index].Next
		position := MulMV(matrix, hull.points[hull.edges[next].Origin]).Add(transformBtoA.P)
		polygon = append(polygon, clipVertex{
			position:   position,
			separation: planeSeparation(refPlane, position),
			pair:       makeFeaturePair(featureShapeB, int(index), featureShapeB, int(next)),
		})

		index = next
		if index == first || len(polygon) == maxClipPoints {
			return polygon
		}
	}
}

// clipToFace clips a polygon against the sides of a face. It stops when less
// than three vertices are left. It uses the memory of both slices.
func (h *HullData) clipToFace(polygon, spare []clipVertex, face int) []clipVertex {
	refPlane := h.planes[face]
	first := h.faces[face].Edge
	for edge := first; ; {
		side, next := h.sidePlane(edge, refPlane.Normal)
		clipped := clipPolygon(spare[:0], polygon, side, int(edge), refPlane)
		polygon, spare = clipped, polygon

		edge = next
		if len(polygon) < 3 || edge == first {
			return polygon
		}
	}
}

// collideFaceA clips a face of hull B against a face of hull A. The vertex is
// the one of hull B that is the closest to the face. The type of the returned
// cache is InvalidAxis when the hulls do not touch.
func collideFaceA(hullA, hullB *HullData, transformBtoA Transform, face, vertex int) (LocalManifold, SATCache) {
	refPlane := hullA.planes[face]
	incident := findIncidentFace(hullB, InvRotateVector(transformBtoA.Q, refPlane.Normal), vertex)

	var buffer1, buffer2 [maxClipPoints]clipVertex
	polygon := appendFacePolygon(buffer1[:0], hullB, incident, transformBtoA, refPlane)
	polygon = hullA.clipToFace(polygon, buffer2[:0], face)
	if len(polygon) < 3 {
		return LocalManifold{}, SATCache{}
	}

	// The point halfway to the face does not move when the other hull gets the
	// reference face.
	minSeparation := float32(math.MaxFloat32)
	for i := range polygon {
		p := &polygon[i]
		p.position = MulSub(p.position, float32(0.5*p.separation), refPlane.Normal)
		minSeparation = MinFloat(minSeparation, p.separation)
	}
	if minSeparation >= SpeculativeDistance {
		return LocalManifold{}, SATCache{}
	}

	m := LocalManifold{Normal: refPlane.Normal}
	reduceManifoldPoints(&m, polygon)
	return m, SATCache{Separation: minSeparation, Type: FaceAxisA, IndexA: uint8(face), IndexB: uint8(vertex)}
}

// collideFaceB clips a face of hull A against a face of hull B.
func collideFaceB(hullA, hullB *HullData, transformBtoA Transform, vertex, face int) (LocalManifold, SATCache) {
	m, cache := collideFaceA(hullB, hullA, InvertTransform(transformBtoA), face, vertex)
	if cache.Type == InvalidAxis {
		return m, cache
	}

	matrix := MakeMatrixFromQuat(transformBtoA.Q)
	m.Normal = Neg(MulMV(matrix, m.Normal))
	for i := range m.PointCount {
		p := &m.Points[i]
		p.Point = MulMV(matrix, p.Point).Add(transformBtoA.P)
		p.Pair = p.Pair.flip()
	}

	cache.Type = FaceAxisB
	cache.IndexA, cache.IndexB = uint8(vertex), uint8(face)
	return m, cache
}

// collideEdges returns the point where two edges cross. The normal points from
// A to B.
func collideEdges(
	hullA, hullB *HullData, transformBtoA Transform, normal Vec3, indexA, indexB int,
) (LocalManifold, SATCache) {
	edgeA := hullA.edges[indexA]
	startA := hullA.points[edgeA.Origin]
	directionA := hullA.points[hullA.edges[edgeA.Twin].Origin].Sub(startA)

	edgeB := hullB.edges[indexB]
	startB := TransformPoint(transformBtoA, hullB.points[edgeB.Origin])
	directionB := TransformPoint(transformBtoA, hullB.points[hullB.edges[edgeB.Twin].Origin]).Sub(startB)

	line := LineDistance(startA, directionA, startB, directionB)
	if !line.isWithinSegments() {
		return LocalManifold{}, SATCache{}
	}

	separation := normal.Dot(line.Point2.Sub(line.Point1))
	point := line.Point1.Add(line.Point2).Mul(0.5)
	pair := makeFeaturePair(featureShapeA, indexA, featureShapeB, indexB)
	return singlePoint(normal, point, separation, pair),
		SATCache{Separation: separation, Type: EdgePairAxis, IndexA: uint8(indexA), IndexB: uint8(indexB)}
}

// collideCachedAxis tests the axis of the last call again. It returns false
// when the axis no longer describes the contact.
func collideCachedAxis(hullA, hullB *HullData, transformBtoA Transform, cache *SATCache) (LocalManifold, bool) {
	var m LocalManifold
	var found SATCache

	switch cache.Type {
	case FaceAxisA:
		face := int(cache.IndexA)
		plane := hullA.planes[face]
		vertex := findHullSupportVertex(hullB, Neg(InvRotateVector(transformBtoA.Q, plane.Normal)))
		support := TransformPoint(transformBtoA, hullB.points[vertex])
		if planeSeparation(plane, support) >= SpeculativeDistance {
			return LocalManifold{}, true
		}
		m, found = collideFaceA(hullA, hullB, transformBtoA, face, vertex)

	case FaceAxisB:
		face := int(cache.IndexB)
		plane := hullB.planes[face]
		vertex := findHullSupportVertex(hullA, Neg(RotateVector(transformBtoA.Q, plane.Normal)))
		support := InvTransformPoint(transformBtoA, hullA.points[vertex])
		if planeSeparation(plane, support) >= SpeculativeDistance {
			return LocalManifold{}, true
		}
		m, found = collideFaceB(hullA, hullB, transformBtoA, vertex, face)

	case EdgePairAxis:
		edgeA, twinA := hullA.edges[cache.IndexA], hullA.edges[cache.IndexA+1]
		endA := hullA.points[twinA.Origin]
		directionA := endA.Sub(hullA.points[edgeA.Origin])
		normalA := hullA.planes[edgeA.Face].Normal
		normalB := hullA.planes[twinA.Face].Normal

		edgeB, twinB := hullB.edges[cache.IndexB], hullB.edges[cache.IndexB+1]
		endB := TransformPoint(transformBtoA, hullB.points[twinB.Origin])
		directionB := endB.Sub(TransformPoint(transformBtoA, hullB.points[edgeB.Origin]))
		normalC := RotateVector(transformBtoA.Q, hullB.planes[edgeB.Face].Normal)
		normalD := RotateVector(transformBtoA.Q, hullB.planes[twinB.Face].Normal)

		// The arcs between the face normals must still cross.
		cba := normalC.Dot(directionA)
		dba := normalD.Dot(directionA)
		adc := -normalA.Dot(directionB)
		bdc := -normalB.Dot(directionB)
		if !(cba*dba < 0 && adc*bdc < 0 && cba*bdc > 0) {
			return LocalManifold{}, false
		}
		axis, ok := edgePairAxis(normalC, normalD, directionA, cba, dba)
		if !ok {
			return LocalManifold{}, false
		}
		if axis.Dot(endA.Sub(endB)) > SpeculativeDistance {
			return LocalManifold{}, true
		}
		m, found = collideEdges(hullA, hullB, transformBtoA, Neg(axis), int(cache.IndexA), int(cache.IndexB))

	default:
		panic("box3d: the SATCache holds an axis that is not for two hulls")
	}

	if found.Type == InvalidAxis || !(AbsFloat(cache.Separation-found.Separation) < LinearSlop) {
		return LocalManifold{}, false
	}
	return m, true
}

// CollideHulls computes the contact of two hulls, with up to four points. The
// transform takes B to the frame of A. Keep the cache between two calls for
// the same shapes to make the second one faster. It can be nil.
func CollideHulls(hullA, hullB *HullData, transformBtoA Transform, cache *SATCache) LocalManifold {
	if cache == nil {
		cache = &SATCache{}
	}
	cache.Hit = false

	switch cache.Type {
	case InvalidAxis:
	case ManualFaceAxisA:
		axis := computeSeparatingAxis(hullA, hullB, transformBtoA, false).faceA
		m, found := collideFaceA(hullA, hullB, transformBtoA, axis.indexA, axis.indexB)
		*cache = found
		return m
	case ManualFaceAxisB:
		axis := computeSeparatingAxis(hullA, hullB, transformBtoA, false).faceB
		m, found := collideFaceB(hullA, hullB, transformBtoA, axis.indexA, axis.indexB)
		*cache = found
		return m
	case ManualEdgePairAxis:
		axis := computeSeparatingAxis(hullA, hullB, transformBtoA, false).edge
		if axis.indexA == nullIndex {
			return LocalManifold{}
		}
		m, found := collideEdges(hullA, hullB, transformBtoA, axis.normal, axis.indexA, axis.indexB)
		*cache = found
		return m
	default:
		if m, ok := collideCachedAxis(hullA, hullB, transformBtoA, cache); ok {
			cache.Hit = true
			return m
		}
	}

	query := computeSeparatingAxis(hullA, hullB, transformBtoA, true)
	if query.separatedFeature != InvalidAxis {
		axis := query.edge
		switch query.separatedFeature {
		case FaceAxisA:
			axis = query.faceA
		case FaceAxisB:
			axis = query.faceB
		}
		*cache = axis.cache(axis.separation, query.separatedFeature)
		return LocalManifold{}
	}

	var m LocalManifold
	if axis := query.faceA; axis.separation > query.faceB.separation {
		m, *cache = collideFaceA(hullA, hullB, transformBtoA, axis.indexA, axis.indexB)
	} else {
		axis = query.faceB
		m, *cache = collideFaceB(hullA, hullB, transformBtoA, axis.indexA, axis.indexB)
	}

	edge := query.edge
	if edge.indexA == nullIndex {
		return m
	}

	// The edges win when the face has no points, or when they are clearly
	// better.
	faceSeparation := MaxFloat(query.faceA.separation, query.faceB.separation)
	if (m.PointCount == 0 && edge.separation > faceSeparation) || edge.separation > cache.Separation+LinearSlop {
		edgeManifold, found := collideEdges(hullA, hullB, transformBtoA, edge.normal, edge.indexA, edge.indexB)
		if found.Type != InvalidAxis {
			m = edgeManifold
			*cache = found
		}
	}
	return m
}
