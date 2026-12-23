package b3

import (
	"errors"
	"fmt"
	"math"
)

// ErrInvalidMesh reports a [MeshDef] that cannot become a mesh: an index or an
// array length that does not fit, a vertex that is not finite or too far from
// the origin, or no triangle with an area.
var ErrInvalidMesh = errors.New("box3d: the mesh is not valid")

// MeshDef describes a triangle mesh for [CreateMesh], which copies what it
// needs.
type MeshDef struct {
	Vertices []Vec3

	// Indices has three vertex indices for each triangle, in counter-clockwise
	// order when you look at the front. Shapes collide only with the front.
	Indices []int32

	// MaterialIndices has one index into ShapeDef.Materials for each triangle.
	// Leave it empty to use the first material.
	MaterialIndices []uint8

	// WeldTolerance merges the vertices that are closer than this on every
	// axis, in meters. Zero merges nothing. Triangles that share an edge need
	// the same vertices, or a shape can trip over the edge.
	WeldTolerance float32

	// UseMedianSplit builds the mesh faster. It is good for a regular grid,
	// but queries on another mesh can be slower.
	UseMedianSplit bool

	// IdentifyEdges finds the triangles that share an edge, so that a shape
	// slides over a flat edge and does not trip.
	IdentifyEdges bool

	// ClockwiseWinding is for indices in clockwise order.
	ClockwiseWinding bool
}

// MeshTriangle holds three vertex indices, in counter-clockwise order.
type MeshTriangle [3]int32

// MeshData is an immutable triangle mesh. Many shapes can share one, each with
// its own scale: see [Mesh].
type MeshData struct {
	nodes           []meshNode
	vertices        []Vec3
	triangles       []MeshTriangle
	materialIndices []uint8

	// edgeAngles has three angles for each triangle. It is empty, like the
	// next fields, for a mesh that does not identify its edges.
	edgeAngles  []int8
	vertexFlags []meshVertexFlags

	// ringStarts holds where the ring of each vertex starts in rings, and the
	// end of the last one. A ring holds the number of cliffs and then the
	// directions of the edges, with the cliffs last. A flat vertex has no ring.
	ringStarts []int32
	rings      []uint16

	bounds              AABB
	surfaceArea         float32
	height              int
	materialCount       int
	degenerateTriangles []int
}

// Vertices returns the vertices. Do not modify the result.
func (m *MeshData) Vertices() []Vec3 { return m.vertices }

// Triangles returns the triangles. Their order can differ from the definition.
// Do not modify the result.
func (m *MeshData) Triangles() []MeshTriangle { return m.triangles }

// MaterialIndices returns the material of each triangle. Do not modify the
// result.
func (m *MeshData) MaterialIndices() []uint8 { return m.materialIndices }

// MaterialCount returns the number of materials that a shape needs.
func (m *MeshData) MaterialCount() int { return m.materialCount }

// AABB returns the local bounding box.
func (m *MeshData) AABB() AABB { return m.bounds }

// SurfaceArea returns the area of the front of the triangles.
func (m *MeshData) SurfaceArea() float32 { return m.surfaceArea }

// Height returns the height of the tree of boxes. It is zero for a few
// triangles. A query on a higher tree is slower.
func (m *MeshData) Height() int { return m.height }

// DegenerateTriangles returns the triangles of the definition that the mesh
// leaves out because they have almost no area. It skips the ones that use a
// vertex twice. Do not modify the result.
func (m *MeshData) DegenerateTriangles() []int { return m.degenerateTriangles }

// meshNode is a node of the tree of boxes. The first child follows its parent.
type meshNode struct {
	lowerBound Vec3

	// packed holds the split axis in the low bits, or leafAxis. The other bits
	// hold the number of triangles of a leaf, or the distance to the second
	// child.
	packed         uint32
	upperBound     Vec3
	triangleOffset uint32
}

const (
	leafAxis = 3

	// A leaf has more than the desired triangles only when no split is good.
	desiredTrianglesPerLeaf = 4
	maxTrianglesPerLeaf     = 8

	// meshStackSize is enough for every usual mesh. A longer stack moves to
	// the heap.
	meshStackSize = 64
)

func (n *meshNode) axis() int { return int(n.packed & 3) }

func (n *meshNode) isLeaf() bool { return n.axis() == leafAxis }

// count is the number of triangles of a leaf, or the distance to the second
// child.
func (n *meshNode) count() int { return int(n.packed >> 2) }

// overlaps is boxesOverlap without a copy of the box.
func (n *meshNode) overlaps(box *AABB) bool {
	return n.lowerBound.X <= box.UpperBound.X && box.LowerBound.X <= n.upperBound.X &&
		n.lowerBound.Y <= box.UpperBound.Y && box.LowerBound.Y <= n.upperBound.Y &&
		n.lowerBound.Z <= box.UpperBound.Z && box.LowerBound.Z <= n.upperBound.Z
}

func (n *meshNode) aabb() AABB { return AABB{LowerBound: n.lowerBound, UpperBound: n.upperBound} }

// meshPrimitive is a triangle while the tree is under construction.
type meshPrimitive struct {
	aabb          AABB
	center        Vec3
	triangleIndex int
	bins          [3]int8
}

func emptyAABB() AABB {
	const far = math.MaxFloat32
	return AABB{LowerBound: Vec3{X: far, Y: far, Z: far}, UpperBound: Vec3{X: -far, Y: -far, Z: -far}}
}

func primitiveBounds(primitives []meshPrimitive) AABB {
	bounds := emptyAABB()
	for i := range primitives {
		bounds = AABBUnion(bounds, primitives[i].aabb)
	}
	return bounds
}

func primitiveCenterBounds(primitives []meshPrimitive) AABB {
	bounds := AABB{LowerBound: primitives[0].center, UpperBound: primitives[0].center}
	for i := range primitives {
		bounds = aabbAddPoint(bounds, primitives[i].center)
	}
	return bounds
}

// meshSplit divides the primitives in two groups at an index.
type meshSplit struct {
	leftBounds, rightBounds AABB
	axis, index             int
}

// splitSAH looks for the split with the smallest surface area heuristic. It
// returns false when every center is in the same place.
func splitSAH(primitives []meshPrimitive) (meshSplit, bool) {
	const binCount = 8
	type bucket struct {
		bounds AABB
		count  int
	}
	var buckets [3][binCount]bucket
	var factors Vec3
	var canSplit [3]bool

	bounds := primitiveCenterBounds(primitives)
	extent := AABBExtents(bounds)
	width := bounds.UpperBound.Sub(bounds.LowerBound)
	for axis := range buckets {
		for i := range buckets[axis] {
			buckets[axis][i].bounds = emptyAABB()
		}
		canSplit[axis] = component(extent, axis) >= LinearSlop
	}
	const factor = float32(binCount * (1 - scalarEpsilon))
	if canSplit[0] {
		factors.X = factor / width.X
	}
	if canSplit[1] {
		factors.Y = factor / width.Y
	}
	if canSplit[2] {
		factors.Z = factor / width.Z
	}

	for i := range primitives {
		p := &primitives[i]
		place := MulComponents(factors, p.center.Sub(bounds.LowerBound))
		p.bins = [3]int8{int8(place.X), int8(place.Y), int8(place.Z)}
		for axis, bin := range p.bins {
			b := &buckets[axis][bin]
			b.bounds = AABBUnion(b.bounds, p.aabb)
			b.count++
		}
	}

	var best meshSplit
	bestBin := nullIndex
	bestCost := float32(math.MaxFloat32)
	for axis := range buckets {
		if !canSplit[axis] {
			continue
		}
		for i := range binCount - 1 {
			left, right := bucket{bounds: emptyAABB()}, bucket{bounds: emptyAABB()}
			for k, b := range buckets[axis] {
				side := &left
				if k > i {
					side = &right
				}
				side.bounds = AABBUnion(side.bounds, b.bounds)
				side.count += b.count
			}
			if left.count == 0 || right.count == 0 {
				continue
			}
			cost := float32(float32(left.count)*AABBArea(left.bounds)) + float32(float32(right.count)*AABBArea(right.bounds))
			if cost < bestCost {
				bestBin = i
				bestCost = cost
				best = meshSplit{axis: axis, index: left.count, leftBounds: left.bounds, rightBounds: right.bounds}
			}
		}
	}
	if bestBin == nullIndex {
		return meshSplit{}, false
	}

	end := 0
	for i := range primitives {
		if int(primitives[i].bins[best.axis]) <= bestBin {
			primitives[i], primitives[end] = primitives[end], primitives[i]
			end++
		}
	}
	return best, true
}

// splitAt divides the primitives at an index without moving them.
func splitAt(primitives []meshPrimitive, axis, index int) meshSplit {
	return meshSplit{
		axis: axis, index: index,
		leftBounds:  primitiveBounds(primitives[:index]),
		rightBounds: primitiveBounds(primitives[index:]),
	}
}

// splitMedian divides the longest axis in the middle, with a Hoare partition.
//
// https://en.wikipedia.org/wiki/Quicksort
func splitMedian(primitives []meshPrimitive) meshSplit {
	bounds := primitiveCenterBounds(primitives)
	d := bounds.UpperBound.Sub(bounds.LowerBound)
	axis := 2
	if d.X >= d.Y && d.X >= d.Z {
		axis = 0
	} else if d.Y >= d.Z {
		axis = 1
	}
	pivot := component(bounds.LowerBound.Add(bounds.UpperBound).Mul(0.5), axis)

	i1, i2 := 0, len(primitives)
	for i1 < i2 {
		for i1 < i2 && component(primitives[i1].center, axis) < pivot {
			i1++
		}
		for i1 < i2 && component(primitives[i2-1].center, axis) >= pivot {
			i2--
		}
		if i1 < i2 {
			primitives[i1], primitives[i2-1] = primitives[i2-1], primitives[i1]
			i1++
			i2--
		}
	}
	if i1 == 0 || i1 == len(primitives)-1 {
		i1 = len(primitives) / 2
	}
	return splitAt(primitives, axis, i1)
}

// buildTree adds the nodes of the primitives from start to end, and returns
// their height. It sorts the primitives in the order of the leaves.
func (m *MeshData) buildTree(primitives []meshPrimitive, start, end int, useMedianSplit bool) int {
	group := primitives[start:end]
	nodeIndex := len(m.nodes)

	var split meshSplit
	ok := false
	if len(group) > desiredTrianglesPerLeaf {
		if useMedianSplit {
			split, ok = splitMedian(group), true
		} else if split, ok = splitSAH(group); !ok && len(group) > maxTrianglesPerLeaf {
			// Any split is better than a large leaf.
			split, ok = splitAt(group, 0, len(group)/2), true
			split.axis = majorAxis(AABBExtents(AABBUnion(split.leftBounds, split.rightBounds)))
		}
	}
	if !ok {
		bounds := primitiveBounds(group)
		m.nodes = append(m.nodes, meshNode{
			lowerBound: bounds.LowerBound, upperBound: bounds.UpperBound,
			packed:         leafAxis | uint32(len(group))<<2,
			triangleOffset: uint32(start),
		})
		return 0
	}

	bounds := AABBUnion(split.leftBounds, split.rightBounds)
	m.nodes = append(m.nodes, meshNode{lowerBound: bounds.LowerBound, upperBound: bounds.UpperBound})
	leftHeight := m.buildTree(primitives, start, start+split.index, useMedianSplit)
	m.nodes[nodeIndex].packed = uint32(split.axis) | uint32(len(m.nodes)-nodeIndex)<<2
	rightHeight := m.buildTree(primitives, start+split.index, end, useMedianSplit)
	return 1 + max(leftHeight, rightHeight)
}

// vertexWelder finds a vertex close to another one. It keeps the vertices of
// each cell of a grid in a list.
type vertexWelder struct {
	vertices  []Vec3
	tolerance float32

	// heads holds the last vertex of each cell, and next the one before it.
	heads map[uint64]int
	next  []int
}

func (w *vertexWelder) findDuplicate(index int) int {
	vertex := w.vertices[index]
	cellSize := float32(2 * w.tolerance)
	cell := func(x float32) int64 { return int64(math.Floor(float64(x / cellSize))) }
	baseX, baseY, baseZ := cell(vertex.X), cell(vertex.Y), cell(vertex.Z)

	// Two cells can share a key. The order of the search selects the vertex
	// when several are close enough.
	cellKey := func(x, y, z int64) uint64 {
		var key uint64
		for _, value := range [3]int64{x, y, z} {
			key ^= uint64(value) + 0x9e3779b9 + key<<6 + key>>2
		}
		return key
	}
	for dx := int64(-1); dx <= 1; dx++ {
		for dy := int64(-1); dy <= 1; dy++ {
			for dz := int64(-1); dz <= 1; dz++ {
				other, ok := w.heads[cellKey(baseX+dx, baseY+dy, baseZ+dz)]
				for ; ok && other != nullIndex; other = w.next[other] {
					d := Abs(vertex.Sub(w.vertices[other]))
					if d.X <= w.tolerance && d.Y <= w.tolerance && d.Z <= w.tolerance {
						return other
					}
				}
			}
		}
	}

	key := cellKey(baseX, baseY, baseZ)
	w.next[index] = nullIndex
	if head, ok := w.heads[key]; ok {
		w.next[index] = head
	}
	w.heads[key] = index
	return nullIndex
}

// weldVertices merges the vertices that are close, and returns new arrays.
func weldVertices(vertices []Vec3, indices []int32, tolerance float32) ([]Vec3, []int32) {
	welder := vertexWelder{
		vertices:  vertices,
		tolerance: tolerance,
		heads:     make(map[uint64]int, len(vertices)),
		next:      make([]int, len(vertices)),
	}
	var unique []Vec3
	mapping := make([]int32, len(vertices))
	for i, vertex := range vertices {
		if duplicate := welder.findDuplicate(i); duplicate != nullIndex {
			mapping[i] = mapping[duplicate]
			continue
		}
		mapping[i] = int32(len(unique))
		unique = append(unique, vertex)
	}
	welded := make([]int32, len(indices))
	for i, index := range indices {
		welded[i] = mapping[index]
	}
	return unique, welded
}

func (def *MeshDef) check() error {
	triangleCount := len(def.Indices) / 3
	switch {
	case len(def.Indices) == 0 || len(def.Indices)%3 != 0:
		return fmt.Errorf("%w: it has %d indices, want 3 for each triangle", ErrInvalidMesh, len(def.Indices))
	case len(def.MaterialIndices) != 0 && len(def.MaterialIndices) != triangleCount:
		return fmt.Errorf("%w: it has %d material indices for %d triangles", ErrInvalidMesh, len(def.MaterialIndices), triangleCount)
	case !isValidNonNegative(def.WeldTolerance):
		return fmt.Errorf("%w: the weld tolerance is negative or not finite", ErrInvalidMesh)
	}
	for i, vertex := range def.Vertices {
		if !IsValidVec3(vertex) {
			return fmt.Errorf("%w: vertex %d is not finite", ErrInvalidMesh, i)
		}
	}
	for i, index := range def.Indices {
		if index < 0 || len(def.Vertices) <= int(index) {
			return fmt.Errorf("%w: triangle %d uses vertex %d, but there are %d vertices", ErrInvalidMesh, i/3, index, len(def.Vertices))
		}
	}
	return nil
}

// CreateMesh returns a mesh that shapes can share. It can be slow for a large
// mesh, so do it when the game loads. The error is [ErrInvalidMesh].
func CreateMesh(def *MeshDef) (*MeshData, error) {
	if err := def.check(); err != nil {
		return nil, err
	}
	vertices, indices := def.Vertices, def.Indices
	if def.WeldTolerance > 0 {
		vertices, indices = weldVertices(vertices, indices, def.WeldTolerance)
	} else {
		vertices = append([]Vec3(nil), vertices...)
	}

	const minArea = float32(float32(0.01*LinearSlop) * LinearSlop)
	m := &MeshData{vertices: vertices, bounds: emptyAABB(), materialCount: 1}
	var primitives []meshPrimitive
	for i := range len(indices) / 3 {
		index1, index2, index3 := indices[3*i], indices[3*i+1], indices[3*i+2]
		v1, v2, v3 := vertices[index1], vertices[index2], vertices[index3]
		area := float32(0.5 * Cross(v2.Sub(v1), v3.Sub(v1)).Len())
		if area < minArea {
			if index1 != index2 && index1 != index3 && index2 != index3 {
				m.degenerateTriangles = append(m.degenerateTriangles, i)
			}
			continue
		}
		m.surfaceArea += area

		box := AABB{LowerBound: Min(v1, Min(v2, v3)), UpperBound: Max(v1, Max(v2, v3))}
		primitives = append(primitives, meshPrimitive{aabb: box, center: AABBCenter(box), triangleIndex: i})
		m.bounds = AABBUnion(m.bounds, box)
		if len(def.MaterialIndices) > 0 {
			m.materialCount = max(m.materialCount, int(def.MaterialIndices[i])+1)
		}
	}
	if len(primitives) == 0 {
		return nil, fmt.Errorf("%w: no triangle has an area", ErrInvalidMesh)
	}
	if !IsSaneAABB(m.bounds) {
		return nil, fmt.Errorf("%w: a vertex is too far from the origin, see Huge", ErrInvalidMesh)
	}

	m.height = m.buildTree(primitives, 0, len(primitives), def.UseMedianSplit)
	m.triangles = make([]MeshTriangle, len(primitives))
	m.materialIndices = make([]uint8, len(primitives))
	for i := range primitives {
		index := primitives[i].triangleIndex
		triangle := MeshTriangle(indices[3*index : 3*index+3])
		if def.ClockwiseWinding {
			triangle[1], triangle[2] = triangle[2], triangle[1]
		}
		m.triangles[i] = triangle
		if len(def.MaterialIndices) > 0 {
			m.materialIndices[i] = def.MaterialIndices[index]
		}
	}
	if def.IdentifyEdges {
		normals := m.identifyEdges()
		m.buildVertexRings(normals)
	}
	return m, nil
}

// gridIndices returns two triangles for each cell of a grid.
func gridIndices(xCount, zCount int) []int32 {
	indices := make([]int32, 0, 6*xCount*zCount)
	for ix := range xCount {
		for iz := range zCount {
			index1 := int32(iz + (zCount+1)*ix)
			index2 := index1 + 1
			index3 := index2 + int32(zCount+1)
			index4 := index3 - 1
			indices = append(indices, index1, index2, index3, index3, index4, index1)
		}
	}
	return indices
}

func checkGrid(xCount, zCount int) error {
	if xCount < 1 || zCount < 1 {
		return fmt.Errorf("%w: a grid needs at least one cell on each axis", ErrInvalidMesh)
	}
	return nil
}

// CreateGridMesh returns a flat floor at a height of zero, centered at the
// origin. It has xCount times zCount square cells. Cells in a row cycle through
// materialCount materials, from 1 to 255. The error is [ErrInvalidMesh].
func CreateGridMesh(xCount, zCount int, cellWidth float32, materialCount int, identifyEdges bool) (*MeshData, error) {
	if err := checkGrid(xCount, zCount); err != nil {
		return nil, err
	}
	if materialCount < 1 || math.MaxUint8 < materialCount {
		return nil, fmt.Errorf("%w: a grid needs 1 to 255 materials", ErrInvalidMesh)
	}

	vertices := make([]Vec3, 0, (xCount+1)*(zCount+1))
	x := float32(-0.5 * cellWidth * float32(xCount))
	for range xCount + 1 {
		z := float32(-0.5 * cellWidth * float32(zCount))
		for range zCount + 1 {
			vertices = append(vertices, Vec3{X: x, Z: z})
			z += cellWidth
		}
		x += cellWidth
	}
	materialIndices := make([]uint8, 2*xCount*zCount)
	for i := range materialIndices {
		materialIndices[i] = uint8(i / 2 % materialCount)
	}
	return CreateMesh(&MeshDef{
		Vertices:        vertices,
		Indices:         gridIndices(xCount, zCount),
		MaterialIndices: materialIndices,
		UseMedianSplit:  true,
		IdentifyEdges:   identifyEdges,
	})
}

// CreateWaveMesh returns a floor with hills, centered at the origin. The
// frequencies are the waves per meter along z and along x. The error is
// [ErrInvalidMesh].
func CreateWaveMesh(xCount, zCount int, cellWidth, amplitude, rowFrequency, columnFrequency float32) (*MeshData, error) {
	if err := checkGrid(xCount, zCount); err != nil {
		return nil, err
	}
	omegaZ := float32(tau * rowFrequency * cellWidth)
	omegaX := float32(tau * columnFrequency * cellWidth)

	vertices := make([]Vec3, 0, (xCount+1)*(zCount+1))
	x := float32(-0.5 * cellWidth * float32(xCount))
	for ix := range xCount + 1 {
		rowHeight := ComputeCosSin(float32(omegaX * float32(ix))).Sine
		z := float32(-0.5 * cellWidth * float32(zCount))
		for iz := range zCount + 1 {
			columnHeight := ComputeCosSin(float32(omegaZ * float32(iz))).Sine
			vertices = append(vertices, Vec3{X: x, Y: float32(amplitude * rowHeight * columnHeight), Z: z})
			z += cellWidth
		}
		x += cellWidth
	}
	return CreateMesh(&MeshDef{
		Vertices:       vertices,
		Indices:        gridIndices(xCount, zCount),
		UseMedianSplit: true,
		IdentifyEdges:  true,
	})
}

// CreateTorusMesh returns a ring around the z axis. The radius is the one of
// the ring, and thickness is the radius of its tube. Both resolutions count
// segments, and must be 3 or more. The error is [ErrInvalidMesh].
func CreateTorusMesh(radialResolution, tubularResolution int, radius, thickness float32) (*MeshData, error) {
	if radialResolution < 3 || tubularResolution < 3 {
		return nil, fmt.Errorf("%w: a torus needs 3 segments or more", ErrInvalidMesh)
	}
	count := radialResolution * tubularResolution
	vertices := make([]Vec3, 0, count)
	indices := make([]int32, 0, 6*count)
	for i := range radialResolution {
		for j := range tubularResolution {
			u := ComputeCosSin(float32(float32(j) / float32(tubularResolution) * tau))
			v := ComputeCosSin(float32(float32(i) / float32(radialResolution) * tau))
			distance := radius + float32(thickness*v.Cosine)
			vertices = append(vertices, Vec3{
				X: float32(distance * u.Cosine),
				Y: float32(distance * u.Sine),
				Z: float32(thickness * v.Sine),
			})

			i2, j2 := (i+1)%radialResolution, (j+1)%tubularResolution
			index1, index2 := int32(i*tubularResolution+j), int32(i*tubularResolution+j2)
			index3, index4 := int32(i2*tubularResolution+j2), int32(i2*tubularResolution+j)
			indices = append(indices, index1, index2, index3, index3, index4, index1)
		}
	}
	return CreateMesh(&MeshDef{Vertices: vertices, Indices: indices, IdentifyEdges: true})
}

// boxVertices returns the corners of a box whose top and bottom can differ.
func boxVertices(center, top, bottom Vec3) []Vec3 {
	vertices := []Vec3{
		{X: top.X, Y: top.Y, Z: top.Z}, {X: -top.X, Y: top.Y, Z: top.Z},
		{X: -bottom.X, Y: -bottom.Y, Z: bottom.Z}, {X: bottom.X, Y: -bottom.Y, Z: bottom.Z},
		{X: top.X, Y: top.Y, Z: -top.Z}, {X: -top.X, Y: top.Y, Z: -top.Z},
		{X: -bottom.X, Y: -bottom.Y, Z: -bottom.Z}, {X: bottom.X, Y: -bottom.Y, Z: -bottom.Z},
	}
	for i := range vertices {
		vertices[i] = vertices[i].Add(center)
	}
	return vertices
}

func boxIndices() []int32 {
	return []int32{
		0, 1, 3, 1, 2, 3, // front
		0, 4, 1, 1, 4, 5, // top
		0, 3, 7, 4, 0, 7, // right
		4, 7, 5, 6, 5, 7, // back
		1, 5, 2, 6, 2, 5, // left
		3, 2, 7, 6, 7, 2, // bottom
	}
}

// CreateBoxMesh returns a box from its center and its half widths. Shapes
// collide with it from the outside. The error is [ErrInvalidMesh].
func CreateBoxMesh(center, halfWidths Vec3, identifyEdges bool) (*MeshData, error) {
	return CreateMesh(&MeshDef{
		Vertices:      boxVertices(center, halfWidths, halfWidths),
		Indices:       boxIndices(),
		IdentifyEdges: identifyEdges,
	})
}

// CreateHollowBoxMesh returns a room: a box that shapes collide with from the
// inside. The error is [ErrInvalidMesh].
func CreateHollowBoxMesh(center, halfWidths Vec3) (*MeshData, error) {
	return CreateMesh(&MeshDef{
		Vertices: boxVertices(center, halfWidths, halfWidths),
		Indices: []int32{
			3, 1, 0, 3, 2, 1, // front
			1, 4, 0, 5, 4, 1, // top
			7, 3, 0, 7, 0, 4, // right
			5, 7, 4, 7, 5, 6, // back
			2, 5, 1, 5, 2, 6, // left
			7, 2, 3, 2, 7, 6, // bottom
		},
		IdentifyEdges: true,
	})
}

// CreatePlatformMesh returns a square platform whose top and bottom can have
// different widths. The error is [ErrInvalidMesh].
func CreatePlatformMesh(center Vec3, height, topWidth, bottomWidth float32) (*MeshData, error) {
	y, top, bottom := float32(0.5*height), float32(0.5*topWidth), float32(0.5*bottomWidth)
	return CreateMesh(&MeshDef{
		Vertices:       boxVertices(center, Vec3{X: top, Y: y, Z: top}, Vec3{X: bottom, Y: y, Z: bottom}),
		Indices:        boxIndices(),
		UseMedianSplit: true,
		IdentifyEdges:  true,
	})
}
