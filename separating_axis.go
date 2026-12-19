package b3

import "math"

// separatingAxis is a direction with the distance between two shapes along it.
type separatingAxis struct {
	// normal points from shape A to shape B.
	normal Vec3

	// separation is negative when the shapes overlap along the axis.
	separation float32

	// indexA and indexB are the features that make the axis, or nullIndex.
	indexA int
	indexB int
}

// cache returns the axis in the form that the next call reads.
func (a *separatingAxis) cache(separation float32, kind SeparatingFeature) SATCache {
	return SATCache{Separation: separation, Type: kind, IndexA: uint8(a.indexA), IndexB: uint8(a.indexB)}
}

// axisQuery holds the best axis of each kind.
type axisQuery struct {
	faceA separatingAxis
	faceB separatingAxis
	edge  separatingAxis

	// separatedFeature is the kind of an axis that separates the hulls, or
	// InvalidAxis.
	separatedFeature SeparatingFeature
}

// parallelEdgeTolerance is the sine below which two edges are parallel.
const parallelEdgeTolerance float32 = 0.005

// hullSupport returns the distance of a face to another hull, and the vertex
// of that hull that is the closest. The direction points out of the other hull.
//
// The search replaces the low bits of each projection with the index of its
// vertex, so near ties go to the smallest index. The bias keeps the values
// positive, because the bits of a negative number sort the other way.
func hullSupport(hull *HullData, direction Vec3, planeSeparation float32) (float32, int) {
	const indexMask = MaxHullVertices - 1

	bias := direction.Dot(AABBCenter(hull.aabb)) + float32(1.0625*Abs(direction).Dot(AABBExtents(hull.aabb)))
	minValue := float32(math.Inf(1))
	for i, p := range hull.points {
		bits := math.Float32bits(bias-direction.Dot(p))&^indexMask | uint32(i)
		if value := math.Float32frombits(bits); value < minValue {
			minValue = value
		}
	}

	vertex := int(math.Float32bits(minValue) & indexMask)
	return planeSeparation - direction.Dot(hull.points[vertex]), vertex
}

// faceAxes tests the face normals of one hull against the other hull.
type faceAxes struct {
	hull  *HullData
	other *HullData

	// toOther rotates into the frame of the other hull.
	toOther Mat3

	// position is the origin of hull B in the frame of hull A.
	position Vec3

	// isB tells that the faces belong to hull B.
	isB bool
}

// axis returns the axis of one face. The index of the face is indexA and the
// index of the vertex is indexB, for both hulls.
func (f *faceAxes) axis(face int) separatingAxis {
	plane := f.hull.planes[face]
	direction := Neg(MulMV(f.toOther, plane.Normal))
	normal := plane.Normal
	if f.isB {
		normal = direction
	}
	separation, vertex := hullSupport(f.other, direction, normal.Dot(f.position)-plane.Offset)
	return separatingAxis{normal: normal, separation: separation, indexA: face, indexB: vertex}
}

// best returns the face axis with the largest separation, and the vertex that
// supports the face that looks at the other hull.
//
// An axis cannot separate the hulls by more than the distance of their centers
// along it, less the two inner radii. So most faces need no support vertex.
func (f *faceAxes) best(centerDelta Vec3, radiusBound, floor float32, earlyReturn bool) (separatingAxis, int) {
	best := separatingAxis{separation: float32(math.Inf(-1)), indexA: nullIndex, indexB: nullIndex}

	var seed separatingAxis
	seedFace := 0
	if earlyReturn {
		maxDot := f.hull.planes[0].Normal.Dot(centerDelta)
		for i := 1; i < len(f.hull.planes); i++ {
			if dot := f.hull.planes[i].Normal.Dot(centerDelta); dot > maxDot {
				maxDot = dot
				seedFace = i
			}
		}
		seed = f.axis(seedFace)
		floor = MinFloat(MaxFloat(seed.separation, floor), SpeculativeDistance)
	}

	for i := range f.hull.planes {
		if f.hull.planes[i].Normal.Dot(centerDelta)-radiusBound < MaxFloat(floor, best.separation) {
			continue
		}

		axis := seed
		if !earlyReturn || i != seedFace {
			axis = f.axis(i)
		}
		if axis.separation > best.separation {
			best = axis
			if earlyReturn && best.separation > SpeculativeDistance {
				break
			}
		}
	}
	return best, seed.indexB
}

// edgeCanSeparate tells whether an axis between the two face normals of an
// edge can reach a bound. The values a1 and a2 are the distances of a point to
// the two faces, and c is the cosine between the normals.
//
// The largest distance over the arc is at one end, or where its derivative is
// zero. See https://box2d.org/posts/2026/09/inscribed-spheres/.
func edgeCanSeparate(a1, a2, c, bound float32) bool {
	const parallelTolerance float32 = 1e-4

	hi := MaxFloat(a1, a2)
	if hi >= bound {
		return true
	}

	// The maximum is inside the arc only when u is not negative.
	u := MinFloat(a1, a2) - float32(c*hi)
	if !(u >= 0) {
		return false
	}

	// An arc that is almost a point gives a bad quotient, so keep the edge.
	s := 1 - float32(c*c)
	boundTerm := float32((bound - hi) * (bound + hi))
	return u*u >= boundTerm*s || s < parallelTolerance
}

// cullEdges keeps the edges that can separate a point of the other hull by the
// bound. It reuses the memory of the list.
func (h *HullData) cullEdges(edges []uint8, point Vec3, bound float32) []uint8 {
	var distances [MaxHullFaces]float32
	for i, plane := range h.planes {
		distances[i] = planeSeparation(plane, point)
	}

	kept := edges[:0]
	for _, i := range edges {
		a1 := distances[h.edges[i].Face]
		a2 := distances[h.edges[i+1].Face]
		if edgeCanSeparate(a1, a2, h.edgeCosines[i>>1], bound) {
			kept = append(kept, i)
		}
	}
	return kept
}

// computeSeparatingAxis finds the axis along which two hulls are the farthest
// apart. The transform takes hull B to the frame of hull A. With earlyReturn,
// the search stops at the first axis that separates the hulls, and it skips
// the axes that cannot win.
//
// The method is from https://cairnc.github.io/posts/improvements-to-the-separating-axis/.
func computeSeparatingAxis(hullA, hullB *HullData, transformBtoA Transform, earlyReturn bool) axisQuery {
	rotation := MakeMatrixFromQuat(transformBtoA.Q)
	invRotation := Transpose(rotation)
	position := transformBtoA.P

	centerB := MulMV(rotation, hullB.center).Add(position)
	centerDelta := centerB.Sub(hullA.center)
	centerDistance := centerDelta.Len()
	radius := hullA.innerRadius + hullB.innerRadius

	// The margin keeps the best axis in spite of the rounding errors.
	radiusBound := radius - (LinearSlop + float32(0.001*(centerDistance+radius)))

	negInf := float32(math.Inf(-1))
	none := separatingAxis{separation: negInf, indexA: nullIndex, indexB: nullIndex}
	res := axisQuery{faceB: none, edge: none}

	facesA := faceAxes{hull: hullA, other: hullB, toOther: invRotation, position: position}
	faceA, seedVertexB := facesA.best(centerDelta, radiusBound, negInf, earlyReturn)
	res.faceA = faceA
	if earlyReturn && faceA.separation > SpeculativeDistance {
		res.separatedFeature = FaceAxisA
		return res
	}

	floor := negInf
	if earlyReturn {
		floor = faceA.separation
	}
	facesB := faceAxes{hull: hullB, other: hullA, toOther: rotation, position: position, isB: true}
	faceB, seedVertexA := facesB.best(Neg(MulMV(invRotation, centerDelta)), radiusBound, floor, earlyReturn)
	faceB.indexA, faceB.indexB = faceB.indexB, faceB.indexA
	res.faceB = faceB
	if earlyReturn && faceB.separation > SpeculativeDistance {
		res.separatedFeature = FaceAxisB
		return res
	}

	var bufferA, bufferB [MaxHullEdges]uint8
	edgesA := bufferA[:len(hullA.edges)/2]
	for i := range edgesA {
		edgesA[i] = uint8(2 * i)
	}
	edgesB := bufferB[:len(hullB.edges)/2]
	for i := range edgesB {
		edgesB[i] = uint8(2 * i)
	}

	if earlyReturn {
		maxFaceSeparation := MaxFloat(faceA.separation, faceB.separation)
		slack := radius - radiusBound
		edgesA = hullA.cullEdges(edgesA, centerB, maxFaceSeparation+hullB.innerRadius-slack)
		centerA := MulMV(invRotation, hullA.center.Sub(position))
		edgesB = hullB.cullEdges(edgesB, centerA, maxFaceSeparation+hullA.innerRadius-slack)

		// The support vertices of the best faces are points of the other hull,
		// so they cull more edges. Few edges are faster to test than to cull.
		const minTests = 10
		if len(edgesB)*((len(edgesA)+3)>>2) >= minTests {
			bound := maxFaceSeparation - (0.1*LinearSlop + float32(0.001*AbsFloat(centerDistance+radius)))

			vertexB := seedVertexB
			if faceA.indexB != nullIndex {
				vertexB = faceA.indexB
			}
			edgesA = hullA.cullEdges(edgesA, MulMV(rotation, hullB.points[vertexB]).Add(position), bound)

			vertexA := seedVertexA
			if faceB.indexA != nullIndex {
				vertexA = faceB.indexA
			}
			edgesB = hullB.cullEdges(edgesB, MulMV(invRotation, hullA.points[vertexA].Sub(position)), bound)
		}
	}

	res.edge = bestEdgeAxis(hullA, hullB, edgesA, edgesB, rotation, position, earlyReturn)
	if earlyReturn && res.edge.separation > SpeculativeDistance {
		res.separatedFeature = EdgePairAxis
	}
	return res
}

// bestEdgeAxis returns the axis with the largest separation among the cross
// products of the edges. An edge pair makes a face of the Minkowski difference
// only when the arcs between their face normals cross on the Gauss map.
func bestEdgeAxis(
	hullA, hullB *HullData, edgesA, edgesB []uint8, rotation Mat3, position Vec3, earlyReturn bool,
) separatingAxis {
	const (
		crossTolerance   = -LinearSlop * LinearSlop
		squaredTolerance = parallelEdgeTolerance * parallelEdgeTolerance
	)

	best := separatingAxis{separation: float32(math.Inf(-1)), indexA: nullIndex, indexB: nullIndex}
	for _, j := range edgesB {
		// The normals and the points of hull B are negated, in the frame of A.
		edgeB, twinB := hullB.edges[j], hullB.edges[j+1]
		normalC := Neg(MulMV(rotation, hullB.planes[edgeB.Face].Normal))
		normalD := Neg(MulMV(rotation, hullB.planes[twinB.Face].Normal))
		originB := Neg(MulMV(rotation, hullB.points[edgeB.Origin]).Add(position))
		directionB := Neg(MulMV(rotation, hullB.points[twinB.Origin]).Add(position)).Sub(originB)

		for _, i := range edgesA {
			edgeA, twinA := hullA.edges[i], hullA.edges[i+1]
			originA := hullA.points[edgeA.Origin]
			directionA := hullA.points[twinA.Origin].Sub(originA)

			cba := normalC.Dot(directionA)
			dba := normalD.Dot(directionA)
			if cba*dba >= crossTolerance {
				continue
			}

			adc := hullA.planes[edgeA.Face].Normal.Dot(directionB)
			bdc := hullA.planes[twinA.Face].Normal.Dot(directionB)
			if adc*bdc >= crossTolerance || cba*bdc >= crossTolerance {
				continue
			}

			if MaxFloat(float32(cba*cba), float32(dba*dba)) <= squaredTolerance*directionA.LenSq() {
				continue
			}

			normal := MulAdd(normalC, -cba/(dba-cba), normalD.Sub(normalC))
			normal = normal.Mul(1 / normal.Len())
			separation := -originA.Add(originB).Dot(normal)
			if separation > best.separation {
				best = separatingAxis{normal: normal, separation: separation, indexA: int(i), indexB: int(j)}
				if earlyReturn && separation > SpeculativeDistance {
					return best
				}
			}
		}
	}
	return best
}
