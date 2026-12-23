//go:build box3d_simd && goexperiment.simd && go1.27 && amd64

package b3

import (
	"math"
	"math/bits"
	"simd/archsimd"
)

// This file searches the vertices, the faces and the edges of a hull, eight at
// a time. It gives the same bits as hull_search_scalar.go.
//
// Go uses legacy instructions for a float32, and one of them between the
// vectors costs more than a whole search. So the functions with vectors take
// their numbers as bits, and they are not inlined into the scalar code.

// vec3Bits holds the bits of a vector.
type vec3Bits struct {
	x, y, z uint32
}

func toBits(a Vec3) vec3Bits {
	return vec3Bits{math.Float32bits(a.X), math.Float32bits(a.Y), math.Float32bits(a.Z)}
}

func (a vec3Bits) vector() Vec3 {
	return Vec3{X: math.Float32frombits(a.x), Y: math.Float32frombits(a.y), Z: math.Float32frombits(a.z)}
}

func splatBits(a uint32) floatW { return floatW{archsimd.BroadcastUint32x8(a).BitsToFloat32()} }

func (a vec3Bits) splat() (x, y, z floatW) { return splatBits(a.x), splatBits(a.y), splatBits(a.z) }

// lanes holds one number for each of eight features.
type lanes = [laneCount]float32

// vec3Lanes holds eight vectors, with one array for each coordinate.
type vec3Lanes struct {
	x, y, z lanes
}

func (b *vec3Lanes) set(lane int, a Vec3) { b.x[lane], b.y[lane], b.z[lane] = a.X, a.Y, a.Z }

// edgeLanes holds eight full edges. The two faces are the ones on the sides of
// the edge.
type edgeLanes struct {
	normal1, normal2 vec3Lanes
	offset1, offset2 lanes
	cosine           lanes

	start, end vec3Lanes
	direction  vec3Lanes

	// tolerance is the squared projection below which another edge is parallel.
	tolerance lanes
}

// hullColumns holds the features of a hull in blocks of eight. The first
// feature fills the end of the last block, so it does not change a search.
type hullColumns struct {
	points  []vec3Lanes
	normals []vec3Lanes
	edges   []edgeLanes
}

func blockCount(count int) int { return (count + laneCount - 1) / laneCount }

func (h *HullData) updateColumns() {
	c := hullColumns{
		points:  make([]vec3Lanes, blockCount(len(h.points))),
		normals: make([]vec3Lanes, blockCount(len(h.planes))),
		edges:   make([]edgeLanes, blockCount(len(h.edges)/2)),
	}
	for i := range len(c.points) * laneCount {
		c.points[i/laneCount].set(i%laneCount, h.points[featureOrFirst(i, len(h.points))])
	}
	for i := range len(c.normals) * laneCount {
		c.normals[i/laneCount].set(i%laneCount, h.planes[featureOrFirst(i, len(h.planes))].Normal)
	}
	for i := range len(c.edges) * laneCount {
		e, lane := featureOrFirst(i, len(h.edges)/2), i%laneCount
		edge, twin := h.edges[2*e], h.edges[2*e+1]
		plane1, plane2 := h.planes[edge.Face], h.planes[twin.Face]
		start, end := h.points[edge.Origin], h.points[twin.Origin]
		direction := end.Sub(start)

		b := &c.edges[i/laneCount]
		b.normal1.set(lane, plane1.Normal)
		b.normal2.set(lane, plane2.Normal)
		b.offset1[lane], b.offset2[lane] = plane1.Offset, plane2.Offset
		b.cosine[lane] = h.edgeCosines[e]
		b.start.set(lane, start)
		b.end.set(lane, end)
		b.direction.set(lane, direction)
		b.tolerance[lane] = parallelEdgeTolerance * parallelEdgeTolerance * direction.LenSq()
	}
	h.columns = c
}

func featureOrFirst(i, count int) int {
	if i < count {
		return i
	}
	return 0
}

func loadW(a *lanes) floatW { return floatW{archsimd.LoadFloat32x8Array(a)} }

// dot returns the dot product of each vector with x, y, z.
func (b *vec3Lanes) dot(x, y, z floatW) floatW {
	return loadW(&b.x).mul(x).add(loadW(&b.y).mul(y)).add(loadW(&b.z).mul(z))
}

// block returns the eight features of the set that share a block.
func (s *featureSet) block(i int) uint8 { return uint8(s[i>>3&1] >> (8 * (i & 7))) }

func (s *featureSet) setBlock(i int, features uint8) {
	s[i>>3&1] |= uint64(features) << (8 * (i & 7))
}

// farthest returns the first vector with the largest projection, or nullIndex.
//
//go:noinline
func farthest(blocks []vec3Lanes, direction vec3Bits) int {
	x, y, z := direction.splat()
	lowest := splatW(-math.MaxFloat32)
	best := lowest
	for i := range blocks {
		best.v = blocks[i].dot(x, y, z).v.Max(best.v)
	}
	best = best.largest()

	index := nullIndex
	if best.v.Equal(lowest.v).ToBits() == 0 {
		for i := range blocks {
			if equal := blocks[i].dot(x, y, z).v.Equal(best.v).ToBits(); equal != 0 {
				index = i*laneCount + bits.TrailingZeros8(equal)
				break
			}
		}
	}
	clearUpper()
	return index
}

// largest puts the largest lane in every lane.
func (a floatW) largest() floatW {
	b := a.v.ToBits()
	v := a.v.Max(b.SetLo(b.GetHi()).SetHi(b.GetLo()).BitsToFloat32())
	v = v.Max(v.ToBits().PermuteScalarsGrouped(2, 3, 0, 1).BitsToFloat32())
	return floatW{v.Max(v.ToBits().PermuteScalarsGrouped(1, 0, 3, 2).BitsToFloat32())}
}

// findHullSupportVertex returns the vertex that is the farthest along a
// direction.
func findHullSupportVertex(h *HullData, direction Vec3) int {
	return farthest(h.columns.points, toBits(direction))
}

// findHullSupportFace returns the face whose normal is the closest to a
// direction.
func findHullSupportFace(h *HullData, direction Vec3) int {
	return farthest(h.columns.normals, toBits(direction))
}

// laneIndices holds the index of each lane in a block.
var laneIndices = [laneCount]uint32{0, 1, 2, 3, 4, 5, 6, 7}

// laneBits holds the bit of each lane in a set.
var laneBits = [laneCount]uint32{1, 2, 4, 8, 16, 32, 64, 128}

// laneMask returns the lanes that a set of bits holds.
func laneMask(set uint8) archsimd.Mask32x8 {
	bit := archsimd.LoadUint32x8Array(&laneBits)
	return archsimd.BroadcastUint32x8(uint32(set)).And(bit).Equal(bit)
}

// hullSupport returns the distance of a face to another hull, and the vertex
// of that hull that is the closest. The direction points out of the other hull.
//
// The search replaces the low bits of each projection with the index of its
// vertex. See the scalar form.
func hullSupport(hull *HullData, direction Vec3, planeSeparation float32) (float32, int) {
	bias := direction.Dot(AABBCenter(hull.aabb)) + float32(1.0625*Abs(direction).Dot(AABBExtents(hull.aabb)))
	vertex := nearest(hull.columns.points, toBits(direction), math.Float32bits(bias))
	return planeSeparation - direction.Dot(hull.points[vertex]), vertex
}

// nearest returns the vertex with the smallest bias less projection.
//
//go:noinline
func nearest(points []vec3Lanes, direction vec3Bits, bias uint32) int {
	const indexMask = MaxHullVertices - 1

	x, y, z := direction.splat()
	biasW := splatBits(bias)
	index := archsimd.LoadUint32x8Array(&laneIndices)
	step := archsimd.BroadcastUint32x8(laneCount)
	valueMask := archsimd.BroadcastUint32x8(^uint32(indexMask))
	least := splatW(float32(math.Inf(1))).v
	for i := range points {
		value := biasW.sub(points[i].dot(x, y, z)).v.ToBits()
		least = value.And(valueMask).Or(index).BitsToFloat32().Min(least)
		index = index.Add(step)
	}

	half := least.GetLo().Min(least.GetHi())
	half = half.Min(half.ToBits().PermuteScalars(2, 3, 0, 1).BitsToFloat32())
	half = half.Min(half.ToBits().PermuteScalars(1, 0, 3, 2).BitsToFloat32())
	vertex := int(half.ToBits().GetElem(0) & indexMask)
	clearUpper()
	return vertex
}

// facesAbove returns the faces whose normal reaches the floor along a vector.
func (h *HullData) facesAbove(vector Vec3, radiusBound, floor float32) featureSet {
	faces := normalsAbove(h.columns.normals, toBits(vector), math.Float32bits(radiusBound), math.Float32bits(floor))

	// The end of the last block repeats a face.
	valid := firstFeatures(len(h.planes))
	return featureSet{faces[0] & valid[0], faces[1] & valid[1]}
}

//go:noinline
func normalsAbove(normals []vec3Lanes, vector vec3Bits, radiusBound, floor uint32) featureSet {
	var faces featureSet
	x, y, z := vector.splat()
	radiusW, floorW := splatBits(radiusBound), splatBits(floor)
	for i := range normals {
		faces.setBlock(i, ^normals[i].dot(x, y, z).sub(radiusW).less(floorW).m.ToBits())
	}
	clearUpper()
	return faces
}

// cullEdges keeps the edges that can separate a point of the other hull by the
// bound. See edgeCanSeparate in the scalar form.
func (h *HullData) cullEdges(edges featureSet, point Vec3, bound float32) featureSet {
	return cullEdgeLanes(h.columns.edges, edges, toBits(point), math.Float32bits(bound))
}

//go:noinline
func cullEdgeLanes(blocks []edgeLanes, edges featureSet, point vec3Bits, bound uint32) featureSet {
	var kept featureSet
	x, y, z := point.splat()
	boundW, one, parallel := splatBits(bound), splatW(1), splatW(parallelArcTolerance)
	for i := range blocks {
		candidates := edges.block(i)
		if candidates == 0 {
			continue
		}
		b := &blocks[i]
		a1 := b.normal1.dot(x, y, z).sub(loadW(&b.offset1))
		a2 := b.normal2.dot(x, y, z).sub(loadW(&b.offset2))
		c := loadW(&b.cosine)

		hi, lo := floatW{a1.v.Max(a2.v)}, floatW{a1.v.Min(a2.v)}
		u := lo.sub(c.mul(hi))
		s := one.sub(c.mul(c))
		rest := boundW.sub(hi).mul(boundW.add(hi)).mul(s)
		inside := u.v.GreaterEqual(archsimd.Float32x8{})
		reaches := u.mul(u).v.GreaterEqual(rest.v).Or(s.v.Less(parallel.v))
		kept.setBlock(i, candidates&hi.v.GreaterEqual(boundW.v).Or(inside.And(reaches)).ToBits())
	}
	clearUpper()
	return kept
}

// facingEdges returns, for each edge of a triangle, the full edges of the hull
// that make a face of the Minkowski difference with it.
func (h *HullData) facingEdges(triangleEdges *[3]Vec3, normal Vec3) [3]featureSet {
	var pairs [3]featureSet
	directions := [3]vec3Bits{toBits(triangleEdges[0]), toBits(triangleEdges[1]), toBits(triangleEdges[2])}
	facingEdgeLanes(h.columns.edges, &directions, toBits(normal), &pairs)

	// The end of the last block repeats an edge.
	valid := firstFeatures(len(h.edges) / 2)
	for j := range pairs {
		pairs[j][0] &= valid[0]
		pairs[j][1] &= valid[1]
	}
	return pairs
}

//go:noinline
func facingEdgeLanes(blocks []edgeLanes, directions *[3]vec3Bits, normal vec3Bits, pairs *[3]featureSet) {
	var zero archsimd.Float32x8
	nx, ny, nz := normal.splat()
	for i := range blocks {
		b := &blocks[i]
		bcd := b.direction.dot(nx, ny, nz)
		for j := range directions {
			x, y, z := directions[j].splat()
			cab, dab := b.normal1.dot(x, y, z), b.normal2.dot(x, y, z)
			crosses := cab.mul(dab).v.Less(zero)
			pairs[j].setBlock(i, crosses.And(cab.mul(bcd).v.Greater(zero)).ToBits())
		}
	}
	clearUpper()
}

// vec3LaneBits holds the bits of eight vectors.
type vec3LaneBits struct {
	x, y, z [laneCount]uint32
}

func (b *vec3LaneBits) store(x, y, z floatW) {
	x.v.ToBits().StoreArray(&b.x)
	y.v.ToBits().StoreArray(&b.y)
	z.v.ToBits().StoreArray(&b.z)
}

func (b *vec3LaneBits) lane(i int) vec3Bits {
	i &= laneCount - 1
	return vec3Bits{b.x[i], b.y[i], b.z[i]}
}

// matrixW holds a rotation in each lane, by columns.
type matrixW struct {
	xx, xy, xz, yx, yy, yz, zx, zy, zz floatW
}

// rotate returns the eight rotated vectors.
func (m *matrixW) rotate(b *vec3Lanes) (x, y, z floatW) {
	return b.dot(m.xx, m.yx, m.zx), b.dot(m.xy, m.yy, m.zy), b.dot(m.xz, m.yz, m.zz)
}

// edgeSearch holds the state of bestEdgeAxis.
type edgeSearch struct {
	hullA          *HullData
	edgesA, edgesB featureSet
	earlyReturn    bool

	rotation [3]vec3Bits
	position vec3Bits

	// These are eight edges of hull B: the two normals, the first point and the
	// direction. They are negated, in the frame of hull A.
	normalC, normalD, start, direction vec3LaneBits

	// These describe the best axis.
	normal         vec3Bits
	separation     uint32
	indexA, indexB int
}

// bestEdgeAxis returns the axis with the largest separation among the cross
// products of the edges. An edge pair makes a face of the Minkowski difference
// only when the arcs between their face normals cross on the Gauss map.
func bestEdgeAxis(
	hullA, hullB *HullData, edgesA, edgesB featureSet, rotation Mat3, position Vec3, earlyReturn bool,
) separatingAxis {
	none := float32(math.Inf(-1))
	if edgesA == (featureSet{}) || edgesB == (featureSet{}) {
		return separatingAxis{separation: none, indexA: nullIndex, indexB: nullIndex}
	}
	s := edgeSearch{
		hullA: hullA, edgesA: edgesA, edgesB: edgesB, earlyReturn: earlyReturn,
		rotation:   [3]vec3Bits{toBits(rotation.Cx), toBits(rotation.Cy), toBits(rotation.Cz)},
		position:   toBits(position),
		separation: math.Float32bits(none), indexA: nullIndex, indexB: nullIndex,
	}
	s.run(hullB.columns.edges)
	return separatingAxis{
		normal: s.normal.vector(), separation: math.Float32frombits(s.separation), indexA: s.indexA, indexB: s.indexB,
	}
}

//go:noinline
func (s *edgeSearch) run(blocks []edgeLanes) {
	var m matrixW
	m.xx, m.xy, m.xz = s.rotation[0].splat()
	m.yx, m.yy, m.yz = s.rotation[1].splat()
	m.zx, m.zy, m.zz = s.rotation[2].splat()
	px, py, pz := s.position.splat()
search:
	for i := range blocks {
		edges := s.edgesB.block(i)
		if edges == 0 {
			continue
		}
		b := &blocks[i]
		x, y, z := m.rotate(&b.normal1)
		s.normalC.store(x.neg(), y.neg(), z.neg())
		x, y, z = m.rotate(&b.normal2)
		s.normalD.store(x.neg(), y.neg(), z.neg())
		x, y, z = m.rotate(&b.start)
		startX, startY, startZ := x.add(px).neg(), y.add(py).neg(), z.add(pz).neg()
		s.start.store(startX, startY, startZ)
		x, y, z = m.rotate(&b.end)
		s.direction.store(x.add(px).neg().sub(startX), y.add(py).neg().sub(startY), z.add(pz).neg().sub(startZ))

		for ; edges != 0; edges &= edges - 1 {
			lane := bits.TrailingZeros8(edges)
			if s.testEdge(lane, 2*(i*laneCount+lane)) {
				break search
			}
		}
	}
	clearUpper()
}

// testEdge tests one edge of hull B against the edges of hull A. The edge is
// one lane of the block. It returns true when an axis ends the search.
func (s *edgeSearch) testEdge(lane, indexB int) bool {
	cx, cy, cz := s.normalC.lane(lane).splat()
	dx, dy, dz := s.normalD.lane(lane).splat()
	ex, ey, ez := s.direction.lane(lane).splat()
	crossTolerance := splatW(-LinearSlop * LinearSlop)
	speculativeDistance, lowest := splatW(SpeculativeDistance), splatW(-math.MaxFloat32)
	for i := range s.hullA.columns.edges {
		candidates := s.edgesA.block(i)
		if candidates == 0 {
			continue
		}
		a := &s.hullA.columns.edges[i]
		cba, dba := a.direction.dot(cx, cy, cz), a.direction.dot(dx, dy, dz)
		adc, bdc := a.normal1.dot(ex, ey, ez), a.normal2.dot(ex, ey, ez)
		cross := cba.mul(dba).less(crossTolerance).
			and(adc.mul(bdc).less(crossTolerance)).
			and(cba.mul(bdc).less(crossTolerance))
		steep := floatW{cba.mul(cba).v.Max(dba.mul(dba).v)}.greater(loadW(&a.tolerance))
		candidates &= cross.and(steep).m.ToBits()
		if candidates == 0 {
			continue
		}

		t := cba.neg().div(dba.sub(cba))
		nx, ny, nz := cx.add(t.mul(dx.sub(cx))), cy.add(t.mul(dy.sub(cy))), cz.add(t.mul(dz.sub(cz)))
		scale := splatW(1).div(nx.mul(nx).add(ny.mul(ny)).add(nz.mul(nz)).sqrt())
		nx, ny, nz = nx.mul(scale), ny.mul(scale), nz.mul(scale)
		px, py, pz := s.start.lane(lane).splat()
		px, py, pz = loadW(&a.start.x).add(px), loadW(&a.start.y).add(py), loadW(&a.start.z).add(pz)
		separation := px.mul(nx).add(py.mul(ny)).add(pz.mul(nz)).neg()
		candidates &= separation.greater(splatBits(s.separation)).m.ToBits()
		if candidates == 0 {
			continue
		}

		// The first edge that separates the hulls ends the search. Without one,
		// the first edge wins a tie.
		done := false
		if s.earlyReturn {
			if apart := candidates & separation.greater(speculativeDistance).m.ToBits(); apart != 0 {
				candidates, done = apart, true
			}
		}
		if !done && candidates&(candidates-1) != 0 {
			valid := separation.v.IfElse(laneMask(candidates), lowest.v)
			candidates &= valid.Equal(floatW{valid}.largest().v).ToBits()
		}

		k := bits.TrailingZeros8(candidates)
		var normals vec3LaneBits
		var separations [laneCount]uint32
		normals.store(nx, ny, nz)
		separation.v.ToBits().StoreArray(&separations)
		s.normal = normals.lane(k)
		s.separation = separations[k&(laneCount-1)]
		s.indexA, s.indexB = 2*(i*laneCount+k), indexB
		if done {
			return true
		}
	}
	return false
}
