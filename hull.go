package b3

import (
	"errors"
	"math"
)

// The limits of a hull. Contact features name a vertex, a half-edge or a face
// in 8 bits.
const (
	MaxHullVertices = 128
	MaxHullFaces    = 128

	// MaxHullEdges counts full edges. A hull stores two half-edges for each.
	MaxHullEdges = 128
)

var (
	// ErrDegenerateHull reports points that do not span a volume: fewer than
	// four points, coplanar points, a hull that is too thin to collide, or a
	// coordinate that is not finite.
	ErrDegenerateHull = errors.New("box3d: the points do not span a hull")

	// ErrHullTooComplex reports a hull over the face or edge limit. Ask for
	// fewer vertices.
	ErrHullTooComplex = errors.New("box3d: the hull has too many faces or edges")
)

// HullData is a solid convex hull. It does not change after its creation, so
// any number of shapes can share one.
//
// Make a box with [MakeBoxHull] and its variants, and any other hull with
// [CreateHull].
type HullData struct {
	vertices []HullVertex
	points   []Vec3
	edges    []HullHalfEdge
	faces    []HullFace
	planes   []Plane

	// edgeCosines holds the cosine between the two faces of each full edge.
	edgeCosines []float32

	aabb           AABB
	surfaceArea    float32
	volume         float32
	innerRadius    float32
	center         Vec3
	centralInertia Mat3
}

// HullVertex holds one half-edge that starts at the vertex. The twins and the
// next links lead to all the others.
type HullVertex struct {
	Edge uint8
}

// HullHalfEdge is one direction of an edge. Twins are neighbors in
// [HullData.Edges]: an even index and the odd index after it.
type HullHalfEdge struct {
	// Next is the next half-edge around the face, counter-clockwise.
	Next uint8

	// Twin is the same edge in the other direction.
	Twin uint8

	// Origin is the vertex at the start of the half-edge.
	Origin uint8

	// Face is the face to the left of the half-edge.
	Face uint8
}

// HullFace holds one half-edge of the face. The next links lead to the
// others.
type HullFace struct {
	Edge uint8
}

// Points returns the positions of the vertices. Do not modify the result.
func (h *HullData) Points() []Vec3 { return h.points }

// Vertices returns one entry for each point. Do not modify the result.
func (h *HullData) Vertices() []HullVertex { return h.vertices }

// Edges returns the half-edges. Do not modify the result.
func (h *HullData) Edges() []HullHalfEdge { return h.edges }

// Faces returns the faces, which are convex polygons. Do not modify the
// result.
func (h *HullData) Faces() []HullFace { return h.faces }

// Planes returns the outward plane of each face. Do not modify the result.
func (h *HullData) Planes() []Plane { return h.planes }

// AABB returns the bounding box in local space.
func (h *HullData) AABB() AABB { return h.aabb }

// SurfaceArea returns the total area of the faces.
func (h *HullData) SurfaceArea() float32 { return h.surfaceArea }

// Volume returns the volume of the hull.
func (h *HullData) Volume() float32 { return h.volume }

// InnerRadius returns the radius of the largest sphere at the center.
func (h *HullData) InnerRadius() float32 { return h.innerRadius }

// Center returns the local centroid.
func (h *HullData) Center() Vec3 { return h.center }

// CentralInertia returns the inertia tensor about the centroid, for a density
// of one.
func (h *HullData) CentralInertia() Mat3 { return h.centralInertia }

// nullIndex marks the absence of an index.
const nullIndex = -1

// qhNode links an item into a circular list. The head of a list is a node
// without an item.
type qhNode[T any] struct {
	prev, next *qhNode[T]
	item       *T
}

func (n *qhNode[T]) init() { n.prev, n.next = n, n }

func (n *qhNode[T]) linked() bool { return n.prev != nil }

func (n *qhNode[T]) remove() {
	n.prev.next = n.next
	n.next.prev = n.prev
	n.prev, n.next = nil, nil
}

// push adds a node before the last node of the list that n heads. The
// reference calls this PushBack, and the order of the vertices and the faces
// depends on it.
func (n *qhNode[T]) push(node *qhNode[T]) {
	last := n.prev
	node.prev, node.next = last.prev, last
	last.prev.next = node
	last.prev = node
}

type qhVertex struct {
	link         qhNode[qhVertex]
	conflictFace *qhFace
	position     Vec3
	finalIndex   int
	reachable    bool
}

type qhHalfEdge struct {
	// The ring around the face, counter-clockwise.
	prev, next *qhHalfEdge

	origin     *qhVertex
	face       *qhFace
	twin       *qhHalfEdge
	finalIndex int
}

type qhFace struct {
	link     qhNode[qhFace]
	edge     *qhHalfEdge
	deleted  bool
	flipped  bool
	area     float32
	plane    Plane
	centroid Vec3

	// conflicts heads the list of the points that this face sees.
	conflicts qhNode[qhVertex]

	// maxConflict is the farthest conflict, or nil when none is farther than
	// hullBuilder.minOutside.
	maxConflict         *qhVertex
	maxConflictDistance float32

	finalIndex int
}

// horizonFrame is one face of the depth-first search for the horizon.
type horizonFrame struct {
	startEdge *qhHalfEdge
	edge      *qhHalfEdge
	started   bool
}

// hullBuilder holds the state of the quickhull algorithm.
type hullBuilder struct {
	tolerance  float32
	minRadius  float32
	minOutside float32

	interiorPoint Vec3

	orphans  qhNode[qhVertex]
	vertices qhNode[qhVertex]
	faces    qhNode[qhFace]

	freeEdges []*qhHalfEdge
	freeFaces []*qhFace

	horizon      []*qhHalfEdge
	horizonStack []horizonFrame
	cone         []*qhFace
	mergedFaces  []*qhFace

	vertexCount   int
	halfEdgeCount int
	faceCount     int

	failed bool
}

func newQhVertex(position Vec3) *qhVertex {
	vertex := &qhVertex{position: position, finalIndex: nullIndex}
	vertex.link.item = vertex
	return vertex
}

func (b *hullBuilder) newEdge(origin *qhVertex, face *qhFace) *qhHalfEdge {
	var edge *qhHalfEdge
	if n := len(b.freeEdges); n > 0 {
		edge = b.freeEdges[n-1]
		b.freeEdges = b.freeEdges[:n-1]
	} else {
		edge = &qhHalfEdge{}
	}
	*edge = qhHalfEdge{origin: origin, face: face, finalIndex: nullIndex}
	return edge
}

// retireEdge keeps the links of the edge, because a ring walk can still pass
// through it.
func (b *hullBuilder) retireEdge(edge *qhHalfEdge) {
	b.freeEdges = append(b.freeEdges, edge)
}

func (b *hullBuilder) newFace(v1, v2, v3 *qhVertex) *qhFace {
	var face *qhFace
	if n := len(b.freeFaces); n > 0 {
		face = b.freeFaces[n-1]
		b.freeFaces = b.freeFaces[:n-1]
	} else {
		face = &qhFace{}
	}

	edge1, edge2, edge3 := b.newEdge(v1, face), b.newEdge(v2, face), b.newEdge(v3, face)
	edge1.prev, edge1.next = edge3, edge2
	edge2.prev, edge2.next = edge1, edge3
	edge3.prev, edge3.next = edge2, edge1

	p1, p2, p3 := v1.position, v2.position, v3.position
	length, normal := GetLengthAndNormalize(Cross(p2.Sub(p1), p3.Sub(p1)))
	plane := Plane{Normal: normal, Offset: normal.Dot(p1)}

	const oneThird float32 = 1.0 / 3.0
	*face = qhFace{
		edge:       edge1,
		area:       float32(0.5 * length),
		centroid:   p1.Add(p2.Add(p3)).Mul(oneThird),
		plane:      plane,
		flipped:    planeSeparation(plane, b.interiorPoint) > 0,
		finalIndex: nullIndex,
	}
	face.link.item = face
	face.conflicts.init()
	return face
}

func (b *hullBuilder) retireFace(face *qhFace) {
	// Sometimes a cone face gets merged and never added to the list.
	if face.link.linked() {
		face.link.remove()
	}
	face.edge = nil
	b.freeFaces = append(b.freeFaces, face)
}

// addConflict gives a vertex to the face that sees it from the farthest.
func (f *qhFace) addConflict(vertex *qhVertex, distance float32) {
	f.conflicts.push(&vertex.link)
	vertex.conflictFace = f
	if distance > f.maxConflictDistance {
		f.maxConflictDistance = distance
		f.maxConflict = vertex
	}
}

// farthestPointsAlongAxes returns the two extreme points of the widest axis,
// or false when the points are too close to each other.
func farthestPointsAlongAxes(tolerance float32, points []Vec3) (index1, index2 int, ok bool) {
	v0 := points[0]
	lower, upper := v0, v0
	var minIndex, maxIndex [3]int

	for i, v := range points[1:] {
		i++
		if v.X < lower.X {
			lower.X, minIndex[0] = v.X, i
		} else if v.X > upper.X {
			upper.X, maxIndex[0] = v.X, i
		}

		if v.Y < lower.Y {
			lower.Y, minIndex[1] = v.Y, i
		} else if v.Y > upper.Y {
			upper.Y, maxIndex[1] = v.Y, i
		}

		if v.Z < lower.Z {
			lower.Z, minIndex[2] = v.Z, i
		} else if v.Z > upper.Z {
			upper.Z, maxIndex[2] = v.Z, i
		}
	}

	distance := upper.Sub(lower)
	axis := majorAxis(distance)
	if [3]float32{distance.X, distance.Y, distance.Z}[axis] > 2*tolerance {
		return minIndex[axis], maxIndex[axis], true
	}
	return 0, 0, false
}

func farthestPointFromLine(index1, index2 int, tolerance float32, points []Vec3) int {
	a, b := points[index1], points[index2]

	// |ap x ab|^2 / |ab|^2 is the squared perpendicular distance from p to the line.
	// Compares against (2 * tolerance)^2
	ab := b.Sub(a)
	invLengthSq := 1 / ab.Dot(ab)
	maxDistanceSq := float32(4 * tolerance * tolerance)
	maxIndex := nullIndex

	for i, p := range points {
		if i == index1 || i == index2 {
			continue
		}

		cross := Cross(p.Sub(a), ab)
		distanceSq := float32(cross.Dot(cross) * invLengthSq)
		if distanceSq > maxDistanceSq {
			maxDistanceSq = distanceSq
			maxIndex = i
		}
	}
	return maxIndex
}

func farthestPointFromPlane(index1, index2, index3 int, tolerance float32, points []Vec3) int {
	plane := makePlaneFromPoints(points[index1], points[index2], points[index3])
	maxDistance := float32(2 * tolerance)
	maxIndex := nullIndex

	for i, p := range points {
		if i == index1 || i == index2 || i == index3 {
			continue
		}

		distance := AbsFloat(planeSeparation(plane, p))
		if distance > maxDistance {
			maxDistance = distance
			maxIndex = i
		}
	}
	return maxIndex
}

func (e *qhHalfEdge) isConvex(tolerance float32) bool {
	return planeSeparation(e.face.plane, e.twin.face.centroid) < -tolerance
}

func (e *qhHalfEdge) isConcave(tolerance float32) bool {
	return planeSeparation(e.face.plane, e.twin.face.centroid) > tolerance
}

func (f *qhFace) vertexCount() int {
	count := 1
	for edge := f.edge.next; edge != f.edge; edge = edge.next {
		count++
	}
	return count
}

// edgeAt returns the half-edge that is index steps after the first one.
func (f *qhFace) edgeAt(index int) *qhHalfEdge {
	edge := f.edge
	for range index {
		edge = edge.next
	}
	return edge
}

func linkTwins(edge1, edge2 *qhHalfEdge) {
	edge1.twin = edge2
	edge2.twin = edge1
}

// updatePlane fits the plane of a polygon with the method of Newell. It
// returns false when the polygon has no area.
func (f *qhFace) updatePlane() bool {
	count := 0
	var centroid, normal Vec3

	// Use the first vertex as the origin to reduce round-off
	edge := f.edge
	origin := edge.origin.position

	for {
		v1 := edge.origin.position.Sub(origin)
		v2 := edge.twin.origin.position.Sub(origin)

		count++
		centroid = centroid.Add(v1)
		normal = normal.Add(newellTerm(v1, v2))

		edge = edge.next
		if edge == f.edge {
			break
		}
	}

	length := normal.Len()
	if count < 3 || !(length > 0) {
		return false
	}

	f.centroid = centroid.Mul(1 / float32(count)).Add(origin)
	f.plane = makePlaneFromNormalAndPoint(normal.Mul(1/length), f.centroid)
	f.area = float32(0.5 * length)
	return true
}

// newellTerm is the part of one edge in the area vector of a polygon.
func newellTerm(v1, v2 Vec3) Vec3 {
	return Vec3{
		X: float32((v1.Y - v2.Y) * (v1.Z + v2.Z)),
		Y: float32((v1.Z - v2.Z) * (v1.X + v2.X)),
		Z: float32((v1.X - v2.X) * (v1.Y + v2.Y)),
	}
}

func (f *qhFace) isConsistent() bool {
	if f.deleted || f.vertexCount() < 3 {
		return false
	}

	edge := f.edge
	for {
		twin := edge.twin
		if twin == nil || twin.face == nil || twin.face == f || twin.face.deleted || twin.twin != edge {
			return false
		}
		if edge.next.origin != twin.origin || edge.origin != twin.next.origin {
			return false
		}
		if edge.face != f || edge.prev.next != edge || edge.next.prev != edge {
			return false
		}
		if edge.origin.position.DistanceSq(twin.origin.position) < scalarTiny {
			return false
		}

		edge = edge.next
		if edge == f.edge {
			return true
		}
	}
}

func (b *hullBuilder) computeTolerance(points []Vec3) {
	const sqrt3 float32 = 1.732050808

	bounds := MakeAABB(points, 0)
	maxAbs := Max(Abs(bounds.LowerBound), Abs(bounds.UpperBound))

	maxSum := maxAbs.X + maxAbs.Y + maxAbs.Z
	maxCoord := maxElement(maxAbs)
	maxDistance := MinFloat(float32(sqrt3*maxCoord), maxSum)

	b.tolerance = float32((float32(3*maxDistance*1.01) + maxCoord) * scalarEpsilon)
	b.minRadius = float32(4 * b.tolerance)
	b.minOutside = float32(2 * b.minRadius)
}

// buildInitialHull starts from a tetrahedron and gives every other point to
// the face that it is the farthest from.
func (b *hullBuilder) buildInitialHull(points []Vec3) bool {
	index1, index2, ok := farthestPointsAlongAxes(b.tolerance, points)
	if !ok {
		return false
	}

	index3 := farthestPointFromLine(index1, index2, b.tolerance, points)
	if index3 < 0 {
		return false
	}

	index4 := farthestPointFromPlane(index1, index2, index3, b.tolerance, points)
	if index4 < 0 {
		return false
	}

	v1 := points[index1].Sub(points[index4])
	v2 := points[index2].Sub(points[index4])
	v3 := points[index3].Sub(points[index4])
	if scalarTripleProduct(v1, v2, v3) < 0 {
		index2, index3 = index3, index2
	}

	var sum Vec3
	var corners [4]*qhVertex
	for i, index := range [4]int{index1, index2, index3, index4} {
		sum = sum.Add(points[index])
		corners[i] = newQhVertex(points[index])
		b.vertices.push(&corners[i].link)
	}
	b.interiorPoint = sum.Mul(0.25)

	face1 := b.newFace(corners[0], corners[1], corners[2])
	face2 := b.newFace(corners[3], corners[1], corners[0])
	face3 := b.newFace(corners[3], corners[2], corners[1])
	face4 := b.newFace(corners[3], corners[0], corners[2])
	for _, face := range [4]*qhFace{face1, face2, face3, face4} {
		b.faces.push(&face.link)
	}

	linkTwins(face1.edgeAt(0), face2.edgeAt(1))
	linkTwins(face1.edgeAt(1), face3.edgeAt(1))
	linkTwins(face1.edgeAt(2), face4.edgeAt(1))

	linkTwins(face2.edgeAt(0), face3.edgeAt(2))
	linkTwins(face3.edgeAt(0), face4.edgeAt(2))
	linkTwins(face4.edgeAt(0), face2.edgeAt(2))

	for i, point := range points {
		if i == index1 || i == index2 || i == index3 || i == index4 {
			continue
		}

		maxDistance := b.minOutside
		var maxFace *qhFace
		for node := b.faces.next; node != &b.faces; node = node.next {
			distance := planeSeparation(node.item.plane, point)
			if distance > maxDistance {
				maxDistance = distance
				maxFace = node.item
			}
		}

		if maxFace != nil {
			maxFace.addConflict(newQhVertex(point), maxDistance)
		}
	}
	return true
}

// recacheConflicts finds the farthest conflict again after the plane of a
// face changes.
func (f *qhFace) recacheConflicts(minOutside float32) {
	f.maxConflict = nil
	f.maxConflictDistance = minOutside

	for node := f.conflicts.next; node != &f.conflicts; node = node.next {
		distance := planeSeparation(f.plane, node.item.position)
		if distance > f.maxConflictDistance {
			f.maxConflictDistance = distance
			f.maxConflict = node.item
		}
	}
}

// nextConflictVertex returns the vertex to add next, or nil when no point is
// outside of the hull.
func (b *hullBuilder) nextConflictVertex() *qhVertex {
	var maxVertex *qhVertex
	maxDistance := b.minOutside

	for node := b.faces.next; node != &b.faces; node = node.next {
		face := node.item
		if face.maxConflict != nil && face.maxConflictDistance > maxDistance {
			maxDistance = face.maxConflictDistance
			maxVertex = face.maxConflict
		}
	}
	return maxVertex
}

// enterHorizonFace deletes a face and starts the walk around it. The entry
// edge comes from the parent face, and is nil for the first face.
func (b *hullBuilder) enterHorizonFace(face *qhFace, entryEdge *qhHalfEdge) {
	face.deleted = true
	for node := face.conflicts.next; node != &face.conflicts; node = face.conflicts.next {
		node.item.conflictFace = nil
		node.remove()
		b.orphans.push(node)
	}

	frame := horizonFrame{startEdge: face.edge, edge: face.edge}
	if entryEdge != nil {
		frame = horizonFrame{startEdge: entryEdge, edge: entryEdge.next}
	}
	b.horizonStack = append(b.horizonStack, frame)
}

// buildHorizon deletes the faces that the apex sees and collects the edges
// around them.
func (b *hullBuilder) buildHorizon(apex *qhVertex, seed *qhFace) {
	b.horizon = b.horizon[:0]
	b.horizonStack = b.horizonStack[:0]
	b.enterHorizonFace(seed, nil)

	for len(b.horizonStack) > 0 {
		frame := &b.horizonStack[len(b.horizonStack)-1]
		if frame.started && frame.edge == frame.startEdge {
			b.horizonStack = b.horizonStack[:len(b.horizonStack)-1]
			continue
		}
		frame.started = true

		edge := frame.edge
		twin := edge.twin
		frame.edge = edge.next

		if twin.face.deleted {
			continue
		}

		if planeSeparation(twin.face.plane, apex.position) > b.minRadius {
			b.enterHorizonFace(twin.face, twin)
		} else {
			b.horizon = append(b.horizon, edge)
		}
	}
}

// buildCone connects the apex with the horizon.
func (b *hullBuilder) buildCone(apex *qhVertex) {
	b.cone = b.cone[:0]
	for _, edge := range b.horizon {
		face := b.newFace(apex, edge.origin, edge.twin.origin)
		b.cone = append(b.cone, face)
		linkTwins(face.edgeAt(1), edge.twin)
	}

	face1 := b.cone[len(b.cone)-1]
	for _, face2 := range b.cone {
		linkTwins(face1.edgeAt(2), face2.edgeAt(0))
		face1 = face2
	}
}

// destroyEdges retires the edges from begin up to end, without end.
func (b *hullBuilder) destroyEdges(begin, end *qhHalfEdge) {
	for edge := begin; edge != end; edge = edge.next {
		b.retireEdge(edge)
	}
}

func (b *hullBuilder) connectEdges(prev, next *qhHalfEdge) {
	// If both shared neighbors are the same face, prev and next together would orphan that face.
	if prev.twin.face != next.twin.face {
		prev.next = next
		next.prev = prev
		return
	}

	// next is redundant.
	if next.face.edge == next {
		next.face.edge = prev
	}

	var twin *qhHalfEdge
	if opposing := prev.twin.face; opposing.vertexCount() == 3 {
		// The opposing triangle dies. Its third edge becomes the neighbor.
		dead1, dead2 := prev.twin, next.twin
		dead3 := dead2.prev

		twin = dead3.twin
		if twin.face == prev.face {
			b.failed = true
			return
		}

		opposing.deleted = true
		b.mergedFaces = append(b.mergedFaces, opposing)

		b.retireEdge(dead1)
		b.retireEdge(dead2)
		b.retireEdge(dead3)
	} else {
		twin = next.twin
		if twin.face.edge == prev.twin {
			twin.face.edge = twin
		}

		twin.next = prev.twin.next
		twin.next.prev = twin
		b.retireEdge(prev.twin)
	}

	prev.next = next.next
	prev.next.prev = prev
	linkTwins(prev, twin)

	// Drop the redundant vertex.
	next.origin.link.remove()

	// twin.face changed shape.
	if !twin.face.updatePlane() {
		b.failed = true
		return
	}
	twin.face.recacheConflicts(b.minOutside)
}

// absorbFaces gives the conflicts of the merged faces to the face that took
// their place.
func (b *hullBuilder) absorbFaces(face *qhFace) {
	for _, merged := range b.mergedFaces {
		head := &merged.conflicts
		for node := head.next; node != head; node = head.next {
			vertex := node.item
			node.remove()

			distance := planeSeparation(face.plane, vertex.position)
			if distance > b.minOutside {
				face.addConflict(vertex, distance)
			} else {
				b.orphans.push(node)
				vertex.conflictFace = nil
			}
		}
		b.retireFace(merged)
	}
}

// connectFaces merges the face across an edge into the face of the edge.
func (b *hullBuilder) connectFaces(edge *qhHalfEdge) {
	face := edge.face
	twin := edge.twin

	edgePrev, edgeNext := edge.prev, edge.next
	twinPrev, twinNext := twin.prev, twin.next

	for edgePrev.twin.face == twin.face {
		edgePrev = edgePrev.prev
		twinNext = twinNext.next
		if edgePrev == edge {
			b.failed = true
			return
		}
	}

	for edgeNext.twin.face == twin.face {
		edgeNext = edgeNext.next
		twinPrev = twinPrev.prev
		if edgeNext == edge {
			b.failed = true
			return
		}
	}

	face.edge = edgePrev

	// Discard opposing face.
	b.mergedFaces = append(b.mergedFaces[:0], twin.face)
	twin.face.deleted = true
	twin.face.edge = nil

	for absorbed := twinNext; absorbed != twinPrev.next; absorbed = absorbed.next {
		absorbed.face = face
	}

	b.destroyEdges(edgePrev.next, edgeNext)
	b.destroyEdges(twinPrev.next, twinNext)

	if twinNext == twinPrev && edgePrev.twin.face == twinNext.twin.face {
		b.failed = true
		return
	}

	b.connectEdges(edgePrev, twinNext)
	if b.failed {
		return
	}

	b.connectEdges(twinPrev, edgeNext)
	if b.failed || !face.updatePlane() {
		b.failed = true
		return
	}

	face.recacheConflicts(b.minOutside)
	b.absorbFaces(face)
}

// mergeConcave merges one neighbor across a concave edge. It returns false
// when there is none, or on failure.
func (b *hullBuilder) mergeConcave(face *qhFace) bool {
	edge := face.edge
	for {
		if edge.isConcave(b.minRadius) || edge.twin.isConcave(b.minRadius) {
			b.connectFaces(edge)
			return !b.failed
		}
		edge = edge.next
		if edge == face.edge {
			return false
		}
	}
}

// mergeCoplanar merges one neighbor across an edge that is not clearly
// convex. It returns false when there is none, or on failure.
func (b *hullBuilder) mergeCoplanar(face *qhFace) bool {
	edge := face.edge
	for {
		if !edge.isConvex(b.minRadius) || !edge.twin.isConvex(b.minRadius) {
			b.connectFaces(edge)
			return !b.failed
		}
		edge = edge.next
		if edge == face.edge {
			return false
		}
	}
}

func (b *hullBuilder) mergeFaces() {
	for _, face := range b.cone {
		if face.deleted || !face.flipped {
			continue
		}
		face.flipped = false

		var bestArea float32
		var bestEdge *qhHalfEdge
		edge := face.edge
		for {
			if area := edge.twin.face.area; area > bestArea {
				bestArea = area
				bestEdge = edge
			}
			edge = edge.next
			if edge == face.edge {
				break
			}
		}

		if bestEdge == nil {
			b.failed = true
			return
		}
		b.connectFaces(bestEdge)
		if b.failed {
			return
		}
	}

	for _, face := range b.cone {
		for !face.deleted && b.mergeConcave(face) {
		}
		if b.failed {
			return
		}
	}

	for _, face := range b.cone {
		for !face.deleted && b.mergeCoplanar(face) {
		}
		if b.failed {
			return
		}
	}
}

// resolveVertices gives each orphan to a new face. An orphan that no face
// sees is inside of the hull, and goes.
func (b *hullBuilder) resolveVertices() {
	for node := b.orphans.next; node != &b.orphans; node = b.orphans.next {
		node.remove()

		maxDistance := b.minOutside
		var maxFace *qhFace
		for _, face := range b.cone {
			if face.deleted {
				continue
			}
			distance := planeSeparation(face.plane, node.item.position)
			if distance > maxDistance {
				maxDistance = distance
				maxFace = face
			}
		}

		if maxFace != nil {
			maxFace.addConflict(node.item, maxDistance)
		}
	}
}

// resolveFaces takes the deleted faces off the hull and adds the new ones.
func (b *hullBuilder) resolveFaces() {
	for node := b.faces.next; node != &b.faces; {
		face := node.item
		node = node.next
		if !face.deleted {
			continue
		}

		b.destroyEdges(face.edge.next, face.edge)
		b.retireEdge(face.edge)
		b.retireFace(face)
	}

	for _, face := range b.cone {
		if !face.deleted {
			b.faces.push(&face.link)
		}
	}
}

func (b *hullBuilder) addVertex(vertex *qhVertex) {
	face := vertex.conflictFace
	vertex.conflictFace = nil
	vertex.link.remove()
	b.vertices.push(&vertex.link)

	b.buildHorizon(vertex, face)
	b.buildCone(vertex)

	b.mergeFaces()
	if b.failed {
		return
	}

	b.resolveVertices()
	b.resolveFaces()
}

// cleanHull drops the vertices that no face uses, moves the hull back to its
// origin and counts its parts.
func (b *hullBuilder) cleanHull(origin Vec3) {
	for node := b.faces.next; node != &b.faces; node = node.next {
		face := node.item
		edge := face.edge
		for {
			edge.origin.reachable = true
			edge = edge.next
			b.halfEdgeCount++
			if edge == face.edge {
				break
			}
		}

		face.plane.Offset += face.plane.Normal.Dot(origin)
		face.centroid = face.centroid.Add(origin)
		b.faceCount++
	}

	for node := b.vertices.next; node != &b.vertices; {
		vertex := node.item
		node = node.next
		if !vertex.reachable {
			vertex.link.remove()
			continue
		}
		vertex.position = vertex.position.Add(origin)
		b.vertexCount++
	}

	b.interiorPoint = b.interiorPoint.Add(origin)
}

func (b *hullBuilder) isConsistent() bool {
	// Euler's identity for a convex polyhedron
	if b.vertexCount-b.halfEdgeCount/2+b.faceCount != 2 || b.faceCount < 4 {
		return false
	}

	for node := b.faces.next; node != &b.faces; node = node.next {
		if !node.item.isConsistent() || planeSeparation(node.item.plane, b.interiorPoint) > 0 {
			return false
		}
	}
	return true
}

// isThin reports whether the hull is too thin to be usable as a collision
// shape.
func (b *hullBuilder) isThin() bool {
	lower := b.vertices.next.item.position
	upper := lower
	for node := b.vertices.next; node != &b.vertices; node = node.next {
		lower = Min(lower, node.item.position)
		upper = Max(upper, node.item.position)
	}

	minWidth := MaxFloat(float32(0.001*maxElement(upper.Sub(lower))), LinearSlop)

	for faceNode := b.faces.next; faceNode != &b.faces; faceNode = faceNode.next {
		var width float32
		for node := b.vertices.next; node != &b.vertices; node = node.next {
			width = MaxFloat(width, -planeSeparation(faceNode.item.plane, node.item.position))
			if width >= minWidth {
				break
			}
		}

		if width < minWidth {
			return true
		}
	}
	return false
}

// construct runs quickhull. It returns false when the points do not span a
// usable hull.
func (b *hullBuilder) construct(points []Vec3, maxVertexCount int) bool {
	b.orphans.init()
	b.vertices.init()
	b.faces.init()

	// Work near zero to reduce round-off.
	origin := points[0]
	shifted := make([]Vec3, len(points))
	for i, point := range points {
		shifted[i] = point.Sub(origin)
	}

	b.computeTolerance(shifted)
	if !b.buildInitialHull(shifted) {
		return false
	}

	for range maxVertexCount - 4 {
		vertex := b.nextConflictVertex()
		if vertex == nil {
			break
		}
		b.addVertex(vertex)
		if b.failed {
			return false
		}
	}

	if b.isThin() {
		return false
	}

	b.cleanHull(origin)
	return b.isConsistent()
}

// CreateHull returns the convex hull of a cloud of points. The result has at
// most maxVertexCount vertices, clamped to the range from 4 to
// [MaxHullVertices]. With a lower limit the hull is an approximation that
// leaves some points outside.
//
// The error is [ErrDegenerateHull] or [ErrHullTooComplex]. A hull thinner
// than the larger of [LinearSlop] and 0.1% of its largest extent is
// degenerate.
func CreateHull(points []Vec3, maxVertexCount int) (*HullData, error) {
	if len(points) < 4 {
		return nil, ErrDegenerateHull
	}
	for _, point := range points {
		if !IsValidVec3(point) {
			return nil, ErrDegenerateHull
		}
	}

	var b hullBuilder
	if !b.construct(points, min(max(maxVertexCount, 4), MaxHullVertices)) {
		return nil, ErrDegenerateHull
	}
	if b.faceCount > MaxHullFaces || b.halfEdgeCount > 2*MaxHullEdges {
		return nil, ErrHullTooComplex
	}

	h := b.hullData()
	h.updateBounds()
	if !h.updateBulkProperties() {
		return nil, ErrDegenerateHull
	}
	return h, nil
}

// hullData copies the result of the builder into index form.
func (b *hullBuilder) hullData() *HullData {
	h := &HullData{
		vertices: make([]HullVertex, b.vertexCount),
		points:   make([]Vec3, 0, b.vertexCount),
		edges:    make([]HullHalfEdge, b.halfEdgeCount),
		faces:    make([]HullFace, 0, b.faceCount),
		planes:   make([]Plane, 0, b.faceCount),
	}

	for node := b.vertices.next; node != &b.vertices; node = node.next {
		node.item.finalIndex = len(h.points)
		h.points = append(h.points, node.item.position)
	}

	// Number the half-edges in twin pairs, in the order of the faces.
	edges := make([]*qhHalfEdge, 0, b.halfEdgeCount)
	for node := b.faces.next; node != &b.faces; node = node.next {
		face := node.item
		face.finalIndex = len(h.faces)

		edge := face.edge
		for {
			if edge.finalIndex < 0 {
				edge.finalIndex = len(edges)
				edge.twin.finalIndex = len(edges) + 1
				edges = append(edges, edge, edge.twin)
			}
			edge = edge.next
			if edge == face.edge {
				break
			}
		}

		h.faces = append(h.faces, HullFace{Edge: uint8(face.edge.finalIndex)})
		h.planes = append(h.planes, face.plane)
	}

	for i, edge := range edges {
		h.edges[i] = HullHalfEdge{
			Next:   uint8(edge.next.finalIndex),
			Twin:   uint8(edge.twin.finalIndex),
			Origin: uint8(edge.origin.finalIndex),
			Face:   uint8(edge.face.finalIndex),
		}
		h.vertices[edge.origin.finalIndex].Edge = uint8(i)
	}
	h.updateEdgeCosines()
	return h
}

func (h *HullData) updateEdgeCosines() {
	h.edgeCosines = make([]float32, len(h.edges)/2)
	for i := range h.edgeCosines {
		normal1 := h.planes[h.edges[2*i].Face].Normal
		normal2 := h.planes[h.edges[2*i+1].Face].Normal
		h.edgeCosines[i] = normal1.Dot(normal2)
	}
}

func (h *HullData) updateBounds() {
	bounds := AABB{LowerBound: h.points[0], UpperBound: h.points[0]}
	for _, p := range h.points[1:] {
		bounds.LowerBound = Min(bounds.LowerBound, p)
		bounds.UpperBound = Max(bounds.UpperBound, p)
	}
	h.aabb = bounds
}

// updateBulkProperties computes the area, the volume, the center and the
// inertia. It returns false when one of them is not positive.
//
// M. Kallay - "Computing the Moment of Inertia of a Solid Defined by a Triangle Mesh"
func (h *HullData) updateBulkProperties() bool {
	var area, volume float32
	var center Vec3

	// The sums of x*x, y*y, z*z and of x*y, y*z, z*x.
	var squares, products Vec3

	// Use the first vertex to reduce round-off errors.
	origin := h.points[0]

	for _, face := range h.faces {
		edge1 := h.edges[face.Edge]
		edge2 := h.edges[edge1.Next]
		v1 := h.points[edge1.Origin].Sub(origin)

		for edge2.Next != face.Edge {
			edge3 := h.edges[edge2.Next]
			v2 := h.points[edge2.Origin].Sub(origin)
			v3 := h.points[edge3.Origin].Sub(origin)

			area += Cross(v2.Sub(v1), v3.Sub(v1)).Len()

			det := scalarTripleProduct(v1, v2, v3)
			volume += det

			v4 := v1.Add(v2.Add(v3))
			center = center.Add(v4.Mul(det))

			var s, p Vec3
			for i, v := range [4]Vec3{v1, v2, v3, v4} {
				vv, vw := Mul(v, v), Mul(v, Vec3{X: v.Y, Y: v.Z, Z: v.X})
				if i == 0 {
					s, p = vv, vw
				} else {
					s, p = s.Add(vv), p.Add(vw)
				}
			}
			squares = squares.Add(s.Mul(det))
			products = products.Add(p.Mul(det))

			edge2 = edge3
		}
	}

	var localCenter Vec3
	if volume > 0 {
		localCenter = center.Mul(0.25 / volume)
	}
	h.center = localCenter.Add(origin)

	h.innerRadius = math.MaxFloat32
	for _, plane := range h.planes {
		h.innerRadius = MinFloat(h.innerRadius, -planeSeparation(plane, h.center))
	}

	xy, yz, xz := products.X, products.Y, products.Z
	inertia := Mat3{
		Cx: Vec3{X: squares.Y + squares.Z, Y: -xy, Z: -xz},
		Cy: Vec3{X: -xy, Y: squares.X + squares.Z, Z: -yz},
		Cz: Vec3{X: -xz, Y: -yz, Z: squares.X + squares.Y},
	}

	const inertiaScale float32 = 1.0 / 120.0
	h.volume = volume / 6
	h.centralInertia = SubMM(MulSM(inertiaScale, inertia), Steiner(h.volume, localCenter))
	h.surfaceArea = float32(0.5 * area)

	return !(h.volume <= 0 || volume <= 0 || area <= 0 || h.innerRadius <= 0)
}

// CreateCylinder returns a cylinder along the y-axis. Its base is at yOffset.
// It panics when a size is not positive or sides is not in the range from 3
// to 32.
func CreateCylinder(height, radius, yOffset float32, sides int) (*HullData, error) {
	if !(height > 0 && radius > 0) || sides < 3 || sides > 32 {
		panic("box3d: CreateCylinder needs a positive size and 3 to 32 sides")
	}
	return CreateHull(prismPoints(yOffset, height, radius, radius, sides), 2*sides)
}

// CreateCone returns a cone along the y-axis, with radius1 at zero and
// radius2 at height. It panics when a size is not positive or slices is not
// in the range from 4 to 32. Use a small radius2 for a sharp tip.
func CreateCone(height, radius1, radius2 float32, slices int) (*HullData, error) {
	if !(height > 0 && radius1 > 0 && radius2 > 0) || slices < 4 || slices > 32 {
		panic("box3d: CreateCone needs a positive size and 4 to 32 slices")
	}
	return CreateHull(prismPoints(0, height, radius1, radius2, slices), 2*slices)
}

func prismPoints(y, height, radius1, radius2 float32, sides int) []Vec3 {
	points := make([]Vec3, 0, 2*sides)
	var alpha float32
	deltaAlpha := 2 * Pi / float32(sides)
	for range sides {
		cs := ComputeCosSin(alpha)
		points = append(points,
			Vec3{X: float32(radius1 * cs.Cosine), Y: y, Z: float32(radius1 * cs.Sine)},
			Vec3{X: float32(radius2 * cs.Cosine), Y: y + height, Z: float32(radius2 * cs.Sine)},
		)
		alpha += deltaAlpha
	}
	return points
}

// CreateRock returns a hull of 10 points spread over a sphere.
func CreateRock(radius float32) (*HullData, error) {
	const pointCount = 10

	// Fibonacci lattice
	goldenRatio := (1 + sqrt(5)) / 2
	delta := ComputeCosSin(2 * Pi / goldenRatio)
	cs := CosSin{Cosine: 1}

	points := make([]Vec3, pointCount)
	for i := range points {
		// Z coordinate
		z := 1 - (float32(2*float32(i))+1)/pointCount
		// Radius in xy-plane
		radiusXY := sqrt(1 - float32(z*z))

		points[i] = Vec3{
			X: float32(radius * radiusXY * cs.Cosine),
			Y: float32(radius * radiusXY * cs.Sine),
			Z: float32(radius * z),
		}

		cs = CosSin{
			Cosine: float32(delta.Cosine*cs.Cosine) - float32(delta.Sine*cs.Sine),
			Sine:   float32(delta.Sine*cs.Cosine) + float32(delta.Cosine*cs.Sine),
		}
	}
	return CreateHull(points, pointCount)
}

// CreateComplexHull returns a hull of 32 pseudo random points on a sphere. It
// always returns the same shape, which suits tests and benchmarks.
func CreateComplexHull(radius float32) (*HullData, error) {
	state := uint32(42)
	random := func() float32 {
		state = state*2147001325 + 715136305
		return float32(state&0xffff)/65535 - 0.5
	}

	points := make([]Vec3, 32)
	for i := range points {
		point := Vec3{X: 1}
		for point.LenSq() > 0.25 {
			point = Vec3{X: random(), Y: random(), Z: random()}
		}
		points[i] = point.Normalize().Mul(radius)
	}
	return CreateHull(points, len(points))
}

// CloneAndTransformHull returns a copy of a hull, scaled first and then
// moved. The scale can differ per axis, and a negative scale mirrors the
// hull. The error is [ErrDegenerateHull] when the result has no volume.
func CloneAndTransformHull(original *HullData, transform Transform, scale Vec3) (*HullData, error) {
	safeScale := SafeScale(scale)

	h := &HullData{
		vertices: append([]HullVertex(nil), original.vertices...),
		points:   make([]Vec3, len(original.points)),
		edges:    append([]HullHalfEdge(nil), original.edges...),
		faces:    original.faces,
		planes:   make([]Plane, len(original.planes)),
	}
	if safeScale.X*safeScale.Y*safeScale.Z < 0 {
		h.reverseWinding()
	}

	matrix := MakeMatrixFromQuat(transform.Q)
	for i, p := range original.points {
		h.points[i] = MulMV(matrix, Mul(safeScale, p)).Add(transform.P)
	}

	for i, face := range h.faces {
		count := 0
		var centroid, normal Vec3
		origin := h.points[h.edges[face.Edge].Origin]

		index := face.Edge
		for {
			edge := h.edges[index]
			v1 := h.points[edge.Origin].Sub(origin)
			v2 := h.points[h.edges[edge.Twin].Origin].Sub(origin)

			count++
			centroid = centroid.Add(v1)
			normal = normal.Add(newellTerm(v1, v2))

			index = edge.Next
			if index == face.Edge {
				break
			}
		}

		centroid = centroid.Mul(1 / float32(count)).Add(origin)
		h.planes[i] = makePlaneFromNormalAndPoint(normal.Mul(1/normal.Len()), centroid)
	}

	h.updateEdgeCosines()
	h.updateBounds()
	if !h.updateBulkProperties() {
		return nil, ErrDegenerateHull
	}
	return h, nil
}

// reverseWinding turns every face over. A mirrored hull needs it to keep its
// normals outward.
func (h *HullData) reverseWinding() {
	original := append([]HullHalfEdge(nil), h.edges...)
	for i, edge := range original {
		h.edges[edge.Next].Next = uint8(i)
		h.edges[i].Origin = original[edge.Twin].Origin
	}
	for i := range h.vertices {
		h.vertices[i].Edge = original[h.vertices[i].Edge].Twin
	}
}

// ComputeHullMass returns the mass, the center of mass and the inertia of a
// hull.
func ComputeHullMass(shape *HullData, density float32) MassData {
	return MassData{
		Mass:    float32(density * shape.volume),
		Center:  shape.center,
		Inertia: MulSM(density, shape.centralInertia),
	}
}

// ComputeHullAABB returns the bounding box of a moved hull. It encloses the
// moved local box, so it can be larger than the hull.
func ComputeHullAABB(shape *HullData, transform Transform) AABB {
	return AABBTransform(transform, shape.aabb)
}

// computeSweptHullAABB returns a box around a hull at two transforms.
func computeSweptHullAABB(shape *HullData, xf1, xf2 Transform) AABB {
	return AABBUnion(AABBTransform(xf1, shape.aabb), AABBTransform(xf2, shape.aabb))
}

// RayCastHull casts a ray against a solid hull. A ray that starts inside hits
// at its origin, with a zero normal. It panics when the ray is not valid.
func RayCastHull(shape *HullData, input *RayCastInput) CastOutput {
	if !IsValidRay(input) {
		panic("box3d: RayCastHull needs a valid ray")
	}

	var lower float32
	upper := input.MaxFraction
	bestFace := nullIndex

	// Clip the ray against each plane.
	for i, plane := range shape.planes {
		distance := plane.Offset - plane.Normal.Dot(input.Origin)
		denominator := plane.Normal.Dot(input.Translation)

		if denominator == 0 {
			if distance < 0 {
				return CastOutput{}
			}
			continue
		}

		fraction := distance / denominator
		if denominator < 0 {
			if fraction > lower {
				bestFace = i
				lower = fraction
			}
		} else if fraction < upper {
			upper = fraction
		}

		if upper < lower {
			return CastOutput{}
		}
	}

	if bestFace < 0 {
		// initial overlap
		return CastOutput{Point: input.Origin, Hit: true}
	}
	return CastOutput{
		Point:    input.Origin.Add(input.Translation.Mul(lower)),
		Normal:   shape.planes[bestFace].Normal,
		Fraction: lower,
		Hit:      true,
	}
}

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

// shapeExtent bounds how far the surface of a shape is from a point.
type shapeExtent struct {
	minExtent float32
	maxExtent Vec3
}

func computeHullExtent(h *HullData, origin Vec3) shapeExtent {
	extent := shapeExtent{minExtent: h.innerRadius}
	for _, point := range h.points {
		extent.maxExtent = Max(extent.maxExtent, Abs(point.Sub(origin)))
	}
	return extent
}

// computeHullProjectedArea returns the area of the shadow of a hull along a
// direction.
func computeHullProjectedArea(h *HullData, direction Vec3) float32 {
	var area float32
	for _, face := range h.faces {
		edge := h.edges[face.Edge]
		p1 := h.points[edge.Origin]

		edge = h.edges[edge.Next]
		p2 := h.points[edge.Origin]

		for edge.Next != face.Edge {
			edge = h.edges[edge.Next]
			p3 := h.points[edge.Origin]

			normal := Cross(p2.Sub(p1), p3.Sub(p1))
			area += MaxFloat(normal.Dot(direction), 0)
			p2 = p3
		}
	}
	return float32(0.5 * area)
}

// boxHull keeps a box and its arrays in one allocation.
type boxHull struct {
	hull     HullData
	vertices [8]HullVertex
	points   [8]Vec3
	edges    [24]HullHalfEdge
	faces    [6]HullFace
	planes   [6]Plane

	// The faces of a box are perpendicular, so the cosines stay zero.
	edgeCosines [12]float32
}

// boxTopology is the part that every box shares.
var boxTopology = boxHull{
	vertices: [8]HullVertex{{8}, {1}, {0}, {9}, {13}, {3}, {5}, {11}},
	edges: [24]HullHalfEdge{
		{2, 1, 2, 0}, {17, 0, 1, 5}, {4, 3, 1, 0}, {20, 2, 5, 3},
		{6, 5, 5, 0}, {23, 4, 6, 4}, {0, 7, 6, 0}, {18, 6, 2, 2},
		{10, 9, 0, 1}, {21, 8, 3, 5}, {12, 11, 3, 1}, {16, 10, 7, 2},
		{14, 13, 7, 1}, {19, 12, 4, 4}, {8, 15, 4, 1}, {22, 14, 0, 3},
		{7, 17, 3, 2}, {9, 16, 2, 5}, {11, 19, 6, 2}, {5, 18, 7, 4},
		{15, 21, 1, 3}, {1, 20, 0, 5}, {3, 23, 4, 3}, {13, 22, 5, 4},
	},
	faces: [6]HullFace{{0}, {8}, {16}, {20}, {19}, {21}},
}

// MakeTransformedBoxHull returns a moved box. The half widths are positive,
// and a half width below a fifth of [LinearSlop] grows to that value. It
// panics when the transform is not valid.
func MakeTransformedBoxHull(hx, hy, hz float32, transform Transform) *HullData {
	if !IsValidTransform(transform) {
		panic("box3d: MakeTransformedBoxHull needs a valid transform")
	}

	box := boxTopology
	const minH = 0.2 * LinearSlop
	h := Max(Vec3{X: minH, Y: minH, Z: minH}, Vec3{X: hx, Y: hy, Z: hz})
	lower := Neg(h)

	for i, normal := range [3]Vec3{Vec3AxisX(), Vec3AxisY(), Vec3AxisZ()} {
		box.planes[2*i] = transformPlane(transform, makePlaneFromNormalAndPoint(Neg(normal), lower))
		box.planes[2*i+1] = transformPlane(transform, makePlaneFromNormalAndPoint(normal, h))
	}

	for i, corner := range [8]Vec3{
		{X: h.X, Y: h.Y, Z: h.Z},
		{X: -h.X, Y: h.Y, Z: h.Z},
		{X: -h.X, Y: -h.Y, Z: h.Z},
		{X: h.X, Y: -h.Y, Z: h.Z},
		{X: h.X, Y: h.Y, Z: -h.Z},
		{X: -h.X, Y: h.Y, Z: -h.Z},
		{X: -h.X, Y: -h.Y, Z: -h.Z},
		{X: h.X, Y: -h.Y, Z: -h.Z},
	} {
		box.points[i] = TransformPoint(transform, corner)
	}

	volume := float32(8 * h.X * h.Y * h.Z)
	box.hull = HullData{
		vertices:       box.vertices[:],
		points:         box.points[:],
		edges:          box.edges[:],
		faces:          box.faces[:],
		planes:         box.planes[:],
		edgeCosines:    box.edgeCosines[:],
		aabb:           AABBTransform(transform, AABB{LowerBound: lower, UpperBound: h}),
		surfaceArea:    float32(8 * (float32(h.X*h.Y) + float32(h.X*h.Z) + float32(h.Y*h.Z))),
		volume:         volume,
		innerRadius:    minElement(h),
		center:         transform.P,
		centralInertia: rotateInertia(transform.Q, boxInertia(volume, lower, h)),
	}
	return &box.hull
}

// MakeCubeHull returns a cube at the origin.
func MakeCubeHull(halfWidth float32) *HullData {
	return MakeBoxHull(halfWidth, halfWidth, halfWidth)
}

// MakeBoxHull returns a box at the origin, from its positive half widths.
func MakeBoxHull(hx, hy, hz float32) *HullData {
	return MakeTransformedBoxHull(hx, hy, hz, TransformIdentity())
}

// MakeOffsetBoxHull returns a box with its center at offset.
func MakeOffsetBoxHull(hx, hy, hz float32, offset Vec3) *HullData {
	return MakeTransformedBoxHull(hx, hy, hz, Transform{P: offset, Q: QuatIdentity()})
}

// ScaleBox applies a scale to a box that already has a transform, and returns
// the half widths and the transform of the result. The scale can differ per
// axis and can be negative. A scale that shears the box gives an approximate
// result. It panics when minHalfWidth is not positive.
func ScaleBox(halfWidths Vec3, transform Transform, postScale Vec3, minHalfWidth float32) (Vec3, Transform) {
	if !IsValidFloat(minHalfWidth) || minHalfWidth <= 0 {
		panic("box3d: ScaleBox needs a positive minimum half width")
	}

	q := transform.Q
	if postScale.X < 0 || postScale.Y < 0 || postScale.Z < 0 {
		m := MakeMatrixFromQuat(q)
		m.Cx = Mul(m.Cx, postScale).Normalize()
		m.Cy = Mul(m.Cy, postScale).Normalize()
		m.Cz = Mul(m.Cz, postScale).Normalize()
		if postScale.X < 0 {
			m.Cx = Neg(m.Cx)
		}
		if postScale.Y < 0 {
			m.Cy = Neg(m.Cy)
		}
		if postScale.Z < 0 {
			m.Cz = Neg(m.Cz)
		}
		q = MakeQuatFromMatrix(m)
	}

	absScale := Abs(postScale)
	p1 := InvRotateVector(q, Mul(absScale, RotateVector(q, Neg(halfWidths))))
	p2 := InvRotateVector(q, Mul(absScale, RotateVector(q, halfWidths)))
	scaled := Max(p1, p2).Sub(Min(p1, p2)).Mul(0.5)

	limit := Vec3{X: minHalfWidth, Y: minHalfWidth, Z: minHalfWidth}
	return Max(scaled, limit), Transform{P: Mul(postScale, transform.P), Q: q}
}

// MakeScaledBoxHull returns a box with a scale applied after its transform,
// as a level editor does. See [ScaleBox].
func MakeScaledBoxHull(halfWidths Vec3, transform Transform, postScale Vec3) *HullData {
	h, xf := ScaleBox(halfWidths, transform, postScale, 4*LinearSlop)
	return MakeTransformedBoxHull(h.X, h.Y, h.Z, xf)
}

func (h *HullData) proxy() ShapeProxy {
	return ShapeProxy{Points: h.points}
}

// OverlapHull reports whether a moved hull overlaps a proxy.
func OverlapHull(shape *HullData, shapeTransform Transform, proxy *ShapeProxy) bool {
	return shape.proxy().overlaps(shapeTransform, proxy)
}

// ShapeCastHull casts a shape against a hull. A cast that starts inside hits
// at a fraction of zero, with a zero normal.
func ShapeCastHull(shape *HullData, input *ShapeCastInput) CastOutput {
	return shape.proxy().cast(input)
}

// collideMoverAndHull returns the plane that keeps a mover out of a hull, or
// false when the two are apart. It also returns false when the axis of the
// mover is inside the hull.
func collideMoverAndHull(shape *HullData, mover *Capsule) (PlaneResult, bool) {
	input := DistanceInput{ProxyA: shape.proxy(), ProxyB: mover.proxy(), Transform: TransformIdentity()}
	closest := ShapeDistance(&input, nil, nil)
	if closest.Distance == 0 || closest.Distance > mover.Radius {
		return PlaneResult{}, false
	}
	plane := Plane{Normal: closest.Normal, Offset: mover.Radius - closest.Distance}
	return PlaneResult{Plane: plane, Point: closest.PointA}, true
}
