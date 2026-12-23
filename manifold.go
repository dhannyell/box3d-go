package b3

import "math"

// The owners of a [FeaturePair].
const (
	featureShapeA uint8 = 0
	featureShapeB uint8 = 1
)

// makeFeaturePair returns the pair of an incoming and an outgoing edge.
func makeFeaturePair(owner1 uint8, index1 int, owner2 uint8, index2 int) FeaturePair {
	return FeaturePair{Owner1: owner1, Index1: uint8(index1), Owner2: owner2, Index2: uint8(index2)}
}

// flip returns the pair with the shapes exchanged. The edges change places
// too, because the polygon then turns the other way. So a contact point keeps
// its pair when the reference face moves to the other shape.
func (p FeaturePair) flip() FeaturePair {
	return FeaturePair{Owner1: 1 - p.Owner2, Index1: p.Index2, Owner2: 1 - p.Owner1, Index2: p.Index1}
}

// id packs the pair in one integer.
func (p FeaturePair) id() uint32 {
	return uint32(p.Owner1)<<24 | uint32(p.Index1)<<16 | uint32(p.Owner2)<<8 | uint32(p.Index2)
}

// clipVertex is a vertex of a polygon that becomes a contact manifold.
type clipVertex struct {
	position Vec3

	// separation is the distance to the reference plane.
	separation float32

	pair FeaturePair
}

// findIncidentFace returns the face of the hull that meets a reference face.
// The vertex is the one closest to the reference face.
//
// The face that is the most opposite to the normal can be the wrong one, for
// example on a wedge. So this takes the edge of the vertex that is the most
// parallel to the reference face, and then the better of its two faces.
func findIncidentFace(hull *HullData, refNormal Vec3, vertexIndex int) int {
	origin := hull.points[vertexIndex]
	first := hull.vertices[vertexIndex].Edge

	var minEdge HullHalfEdge
	minProjection := float32(math.MaxFloat32)
	for index := first; ; {
		edge := hull.edges[index]
		twin := hull.edges[edge.Twin]
		axis := hull.points[twin.Origin].Sub(origin).Normalize()
		if projection := AbsFloat(axis.Dot(refNormal)); projection < minProjection {
			minEdge = edge
			minProjection = projection
		}

		index = twin.Next
		if index == first {
			break
		}
	}

	face1 := int(minEdge.Face)
	face2 := int(hull.edges[minEdge.Twin].Face)
	if hull.planes[face1].Normal.Dot(refNormal) < hull.planes[face2].Normal.Dot(refNormal) {
		return face1
	}
	return face2
}

// clipPolygon appends to out the part of the polygon behind a side plane of
// the reference face. A new vertex gets the index of the reference edge. The
// two slices must not share memory.
//
// This is the Sutherland-Hodgman algorithm.
func clipPolygon(out, polygon []clipVertex, clipPlane Plane, edge int, refPlane Plane) []clipVertex {
	vertex1 := &polygon[len(polygon)-1]
	distance1 := planeSeparation(clipPlane, vertex1.position)

	for i := range polygon {
		vertex2 := &polygon[i]
		distance2 := planeSeparation(clipPlane, vertex2.position)

		leaves := distance1 <= 0 && distance2 > 0
		enters := distance1 > 0 && distance2 <= 0
		if leaves || enters {
			fraction := distance1 / (distance1 - distance2)
			position := MulAdd(vertex1.position, fraction, vertex2.position.Sub(vertex1.position))
			vertex := clipVertex{position: position, separation: planeSeparation(refPlane, position)}
			if leaves {
				vertex.pair = vertex2.pair
				vertex.pair.Owner2 = featureShapeA
				vertex.pair.Index2 = uint8(edge)
			} else {
				vertex.pair = vertex1.pair
				vertex.pair.Owner1 = featureShapeA
				vertex.pair.Index1 = uint8(edge)
			}
			out = append(out, vertex)
		}
		if distance2 <= 0 {
			out = append(out, *vertex2)
		}

		vertex1 = vertex2
		distance1 = distance2
	}
	return out
}
