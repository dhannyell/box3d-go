//go:build !(box3d_simd && goexperiment.simd && go1.27 && amd64)

package b3

import "math"

// This file searches the vertices, the faces and the edges of a hull. The SIMD
// form in hull_search_simd.go gives the same bits.

// hullColumns is for the vectors of the other form.
type hullColumns struct{}

func (h *HullData) updateColumns() { h.columns = hullColumns{} }

func (s *featureSet) add(i int) { s[i>>6&1] |= 1 << (i & 63) }

// findHullSupportVertex returns the vertex farthest along a direction.
func findHullSupportVertex(h *HullData, direction Vec3) int {
	bestIndex := nullIndex
	bestDot := float32(-math.MaxFloat32)
	for i, point := range h.points {
		if dot := direction.Dot(point); dot > bestDot {
			bestDot = dot
			bestIndex = i
		}
	}
	return bestIndex
}

// findHullSupportFace returns the face whose normal is the closest to a
// direction.
func findHullSupportFace(h *HullData, direction Vec3) int {
	bestIndex := nullIndex
	bestDot := float32(-math.MaxFloat32)
	for i := range h.planes {
		if dot := h.planes[i].Normal.Dot(direction); dot > bestDot {
			bestDot = dot
			bestIndex = i
		}
	}
	return bestIndex
}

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

// facesAbove returns the faces whose normal reaches the floor along a vector.
func (h *HullData) facesAbove(vector Vec3, radiusBound, floor float32) featureSet {
	var faces featureSet
	for i := range h.planes {
		if !(h.planes[i].Normal.Dot(vector)-radiusBound < floor) {
			faces.add(i)
		}
	}
	return faces
}

// edgeCanSeparate tells whether an axis between the two face normals of an
// edge can reach a bound.The values a1 and a2 are the distances of a point to
// the two faces, and c is the cosine between the normals.
//
// The largest distance over the arc is at one end, or where its derivative is
// zero. See https://box2d.org/posts/2026/09/inscribed-spheres/.
func edgeCanSeparate(a1, a2, c, bound float32) bool {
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
	return u*u >= boundTerm*s || s < parallelArcTolerance
}

// cullEdges keeps the edges that can separate a point of the other hull by the
// bound.
func (h *HullData) cullEdges(edges featureSet, point Vec3, bound float32) featureSet {
	var distances [MaxHullFaces]float32
	for i, plane := range h.planes {
		distances[i] = planeSeparation(plane, point)
	}

	var kept featureSet
	for i := edges.next(0); i != nullIndex; i = edges.next(i + 1) {
		a1 := distances[h.edges[2*i].Face]
		a2 := distances[h.edges[2*i+1].Face]
		if edgeCanSeparate(a1, a2, h.edgeCosines[i], bound) {
			kept.add(i)
		}
	}
	return kept
}

// bestEdgeAxis returns the axis with the largest separation among the cross
// products of the edges. An edge pair makes a face of the Minkowski difference
// only when the arcs between their face normals cross on the Gauss map.
func bestEdgeAxis(
	hullA, hullB *HullData, edgesA, edgesB featureSet, rotation Mat3, position Vec3, earlyReturn bool,
) separatingAxis {
	const (
		crossTolerance   = -LinearSlop * LinearSlop
		squaredTolerance = parallelEdgeTolerance * parallelEdgeTolerance
	)

	best := separatingAxis{separation: float32(math.Inf(-1)), indexA: nullIndex, indexB: nullIndex}
	for e := edgesB.next(0); e != nullIndex; e = edgesB.next(e + 1) {
		j := 2 * e
		// The normals and the points of hull B are negated, in the frame of A.
		edgeB, twinB := hullB.edges[j], hullB.edges[j+1]
		normalC := Neg(MulMV(rotation, hullB.planes[edgeB.Face].Normal))
		normalD := Neg(MulMV(rotation, hullB.planes[twinB.Face].Normal))
		originB := Neg(MulMV(rotation, hullB.points[edgeB.Origin]).Add(position))
		directionB := Neg(MulMV(rotation, hullB.points[twinB.Origin]).Add(position)).Sub(originB)

		for e := edgesA.next(0); e != nullIndex; e = edgesA.next(e + 1) {
			i := 2 * e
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
				best = separatingAxis{normal: normal, separation: separation, indexA: i, indexB: j}
				if earlyReturn && separation > SpeculativeDistance {
					return best
				}
			}
		}
	}
	return best
}

// facingEdges returns, for each edge of a triangle, the full edges of the hull
// that make a face of the Minkowski difference with it.
func (h *HullData) facingEdges(triangleEdges *[3]Vec3, normal Vec3) [3]featureSet {
	var pairs [3]featureSet
	for i := 0; i+1 < len(h.edges); i += 2 {
		edge, twin := &h.edges[i], &h.edges[i+1]
		normal1, normal2 := &h.planes[edge.Face].Normal, &h.planes[twin.Face].Normal
		bcd := normal.Dot(h.points[twin.Origin].Sub(h.points[edge.Origin]))
		for j := range triangleEdges {
			cab, dab := normal1.Dot(triangleEdges[j]), normal2.Dot(triangleEdges[j])
			if cab*dab < 0 && cab*bcd > 0 {
				pairs[j].add(i / 2)
			}
		}
	}
	return pairs
}
