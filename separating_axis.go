package b3

import (
	"math"
	"math/bits"
)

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

// featureSet is a set of faces or of full edges of a hull, with one bit for each.
type featureSet [2]uint64

// firstFeatures returns the set of the first features.
func firstFeatures(count int) featureSet {
	if count <= 64 {
		return featureSet{1<<count - 1}
	}
	return featureSet{math.MaxUint64, 1<<(count-64) - 1}
}

func (s *featureSet) has(i int) bool { return s[i>>6&1]>>(i&63)&1 != 0 }

func (s *featureSet) count() int { return bits.OnesCount64(s[0]) + bits.OnesCount64(s[1]) }

// next returns the first feature of the set from i on, or nullIndex.
func (s *featureSet) next(i int) int {
	for ; i < 128; i = (i | 63) + 1 {
		if word := s[i>>6&1] >> (i & 63); word != 0 {
			return i + bits.TrailingZeros64(word)
		}
	}
	return nullIndex
}

// parallelEdgeTolerance is the sine below which two edges are parallel.
const parallelEdgeTolerance float32 = 0.005

// parallelArcTolerance is the squared sine below which the two faces of an edge
// are parallel.
const parallelArcTolerance float32 = 1e-4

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
		seedFace = max(findHullSupportFace(f.hull, centerDelta), 0)
		seed = f.axis(seedFace)
		floor = MinFloat(MaxFloat(seed.separation, floor), SpeculativeDistance)
	}

	faces := f.hull.facesAbove(centerDelta, radiusBound, floor)
	for i := faces.next(0); i != nullIndex; i = faces.next(i + 1) {
		if f.hull.planes[i].Normal.Dot(centerDelta)-radiusBound < best.separation {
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

	edgesA, edgesB := firstFeatures(len(hullA.edges)/2), firstFeatures(len(hullB.edges)/2)
	if earlyReturn {
		maxFaceSeparation := MaxFloat(faceA.separation, faceB.separation)
		slack := radius - radiusBound
		edgesA = hullA.cullEdges(edgesA, centerB, maxFaceSeparation+hullB.innerRadius-slack)
		centerA := MulMV(invRotation, hullA.center.Sub(position))
		edgesB = hullB.cullEdges(edgesB, centerA, maxFaceSeparation+hullA.innerRadius-slack)

		// The support vertices of the best faces are points of the other hull,
		// so they cull more edges. Few edges are faster to test than to cull.
		const minTests = 10
		if edgesB.count()*((edgesA.count()+3)>>2) >= minTests {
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
