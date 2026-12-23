package b3

import (
	"errors"
	"fmt"
	"math"
)

// ErrInvalidHeightField reports a [HeightFieldDef] that cannot become a height
// field: an array length that does not fit, a scale that is not above zero, or a
// height that is not finite.
var ErrInvalidHeightField = errors.New("box3d: the height field is not valid")

// HeightFieldHole is the material index of a cell without triangles, for the
// entrance of a cave for example.
const HeightFieldHole uint8 = 0xFF

// HeightFieldDef describes a terrain for [CreateHeightField], which copies what
// it needs.
//
// The points are on a grid. The first one is at the origin, the columns go along
// x and the rows go along z. Four points around a cell make two triangles.
type HeightFieldDef struct {
	// Heights has CountX times CountZ heights, one row after the other. The
	// height in a column x and a row z is at the index z*CountX + x.
	Heights []float32

	// MaterialIndices has one index into ShapeDef.Materials for each of the
	// (CountX-1) times (CountZ-1) cells. [HeightFieldHole] makes a hole. Leave
	// it empty to use the first material.
	MaterialIndices []uint8

	// Scale is the size of a cell along x and z, and the unit of the heights
	// along y, in meters. Every component is above zero.
	Scale Vec3

	// CountX and CountZ are the numbers of points along each axis, at least 2.
	CountX, CountZ int

	// MinHeight and MaxHeight are the limits of the heights, before the scale. A
	// height is stored in 65535 steps between them. Leave both at zero to take
	// them from Heights. Two height fields side by side need the same limits, so
	// that their borders meet.
	MinHeight, MaxHeight float32

	// ClockwiseWinding turns the triangles around, so that shapes collide with
	// them from below.
	ClockwiseWinding bool
}

// HeightFieldData is an immutable terrain. Many shapes can share one.
type HeightFieldData struct {
	heights         []uint16
	materialIndices []uint8

	// convexVertices holds the points that stick out of the terrain.
	convexVertices bitSet

	bounds      AABB
	minHeight   float32
	heightScale float32
	scale       Vec3
	columnCount int
	rowCount    int
	clockwise   bool
}

// AABB returns the box around the height field.
func (h *HeightFieldData) AABB() AABB { return h.bounds }

// CountX returns the number of points along x.
func (h *HeightFieldData) CountX() int { return h.columnCount }

// CountZ returns the number of points along z.
func (h *HeightFieldData) CountZ() int { return h.rowCount }

// Point returns a point of the grid, with the scale. Its height is close to the
// one of the definition, because the height field stores 16 bits for each.
func (h *HeightFieldData) Point(x, z int) Vec3 { return h.point(z, x) }

func (h *HeightFieldData) point(row, column int) Vec3 {
	height := h.minHeight + float32(h.heightScale*float32(h.heights[row*h.columnCount+column]))
	return MulComponents(h.scale, Vec3{X: float32(column), Y: height, Z: float32(row)})
}

// cellCount returns the number of cells of a row and of a column.
func (h *HeightFieldData) cellCount() (columns, rows int) { return h.columnCount - 1, h.rowCount - 1 }

// cellMaterial returns the material of a cell, or false outside of the terrain
// and for a hole.
func (h *HeightFieldData) cellMaterial(row, column int) (uint8, bool) {
	columns, rows := h.cellCount()
	if row < 0 || rows <= row || column < 0 || columns <= column {
		return 0, false
	}
	if len(h.materialIndices) == 0 {
		return 0, true
	}
	material := h.materialIndices[row*columns+column]
	return material, material != HeightFieldHole
}

// triangleMaterialIndex returns the material of the cell of a triangle.
func (h *HeightFieldData) triangleMaterialIndex(triangleIndex int) int {
	if len(h.materialIndices) == 0 {
		return 0
	}
	return int(h.materialIndices[triangleIndex>>1])
}

func (def *HeightFieldDef) check() error {
	if def.CountX < 2 || def.CountZ < 2 || int64(def.CountX) > math.MaxInt32/2/int64(def.CountZ) {
		return fmt.Errorf("%w: it has %d by %d points, want at least 2 by 2 and at most 2^30", ErrInvalidHeightField, def.CountX, def.CountZ)
	}
	cellCount := (def.CountX - 1) * (def.CountZ - 1)
	switch {
	case len(def.Heights) != def.CountX*def.CountZ:
		return fmt.Errorf("%w: it has %d heights for %d points", ErrInvalidHeightField, len(def.Heights), def.CountX*def.CountZ)
	case len(def.MaterialIndices) != 0 && len(def.MaterialIndices) != cellCount:
		return fmt.Errorf("%w: it has %d material indices for %d cells", ErrInvalidHeightField, len(def.MaterialIndices), cellCount)
	case !IsValidVec3(def.Scale) || !(def.Scale.X > 0 && def.Scale.Y > 0 && def.Scale.Z > 0):
		return fmt.Errorf("%w: the scale is not above zero on every axis", ErrInvalidHeightField)
	case !IsValidFloat(def.MinHeight) || !IsValidFloat(def.MaxHeight) || def.MinHeight > def.MaxHeight:
		return fmt.Errorf("%w: MinHeight is above MaxHeight, or one is not finite", ErrInvalidHeightField)
	}
	for i, height := range def.Heights {
		if !IsValidFloat(height) {
			return fmt.Errorf("%w: height %d is not finite", ErrInvalidHeightField, i)
		}
	}
	return nil
}

// CreateHeightField returns a terrain that shapes can share. The error is
// [ErrInvalidHeightField].
func CreateHeightField(def *HeightFieldDef) (*HeightFieldData, error) {
	if err := def.check(); err != nil {
		return nil, err
	}
	minHeight, maxHeight := def.MinHeight, def.MaxHeight
	if minHeight == 0 && maxHeight == 0 {
		minHeight, maxHeight = def.Heights[0], def.Heights[0]
		for _, height := range def.Heights {
			minHeight, maxHeight = MinFloat(minHeight, height), MaxFloat(maxHeight, height)
		}
	}

	h := &HeightFieldData{
		heights:         make([]uint16, len(def.Heights)),
		materialIndices: append([]uint8(nil), def.MaterialIndices...),
		minHeight:       minHeight,
		heightScale:     MaxFloat(maxHeight-minHeight, LinearSlop) / math.MaxUint16,
		scale:           def.Scale,
		columnCount:     def.CountX,
		rowCount:        def.CountZ,
		clockwise:       def.ClockwiseWinding,
	}
	lower, upper := maxHeight, minHeight
	invHeightScale := 1 / h.heightScale
	for i, height := range def.Heights {
		height = ClampFloat(height, minHeight, maxHeight)
		h.heights[i] = uint16(MinFloat(float32((height-minHeight)*invHeightScale), math.MaxUint16))
		lower, upper = MinFloat(lower, height), MaxFloat(upper, height)
	}
	columns, rows := h.cellCount()
	h.bounds = AABB{
		LowerBound: Vec3{Y: float32(h.scale.Y * lower)},
		UpperBound: Vec3{X: float32(h.scale.X * float32(columns)), Y: float32(h.scale.Y * upper), Z: float32(h.scale.Z * float32(rows))},
	}
	h.findConvexVertices()
	return h, nil
}

// pointEdges tells what the edges around a point are like.
type pointEdges uint8

const (
	hasAngle pointEdges = 1 << iota
	hasConcave
)

// findConvexVertices selects the points with an edge that is not flat, and
// without a concave one.
func (h *HeightFieldData) findConvexVertices() {
	points := make([]pointEdges, len(h.heights))
	normal := func(row, column int, odd bool) Vec3 {
		t := cellTriangle(h.corners(row, column), odd)
		return makeNormalFromPoints(t[0], t[1], t[2])
	}
	mark := func(row1, column1, row2, column2 int, edge pointEdges) {
		points[row1*h.columnCount+column1] |= edge
		points[row2*h.columnCount+column2] |= edge
	}
	measure := func(row1, column1, row2, column2 int, normal1, normal2 Vec3) {
		outward := Cross(h.point(row2, column2).Sub(h.point(row1, column1)).Normalize(), normal1)
		angle := Atan2(normal2.Dot(outward), normal2.Dot(normal1))
		if h.clockwise {
			angle = -angle
		}
		// A mesh rounds its angles in the same way.
		if quantized := quantizeEdgeAngle(angle); quantized < 0 {
			mark(row1, column1, row2, column2, hasAngle|hasConcave)
		} else if quantized > 0 {
			mark(row1, column1, row2, column2, hasAngle)
		}
	}

	for row := range h.rowCount {
		for column := range h.columnCount {
			_, here := h.cellMaterial(row, column)
			_, above := h.cellMaterial(row-1, column)
			_, left := h.cellMaterial(row, column-1)
			if here && above {
				measure(row, column+1, row, column, normal(row, column, false), normal(row-1, column, true))
			} else if here || above {
				mark(row, column, row, column+1, hasAngle)
			}
			if here && left {
				measure(row, column, row+1, column, normal(row, column, false), normal(row, column-1, true))
			} else if here || left {
				mark(row, column, row+1, column, hasAngle)
			}
			if here {
				measure(row+1, column, row, column+1, normal(row, column, false), normal(row, column, true))
			}
		}
	}

	h.convexVertices.reset(len(points))
	for i, edges := range points {
		if edges == hasAngle {
			h.convexVertices.set(i)
		}
	}
}

// corners returns the four points of a cell: two of its row, and then two of the
// next one.
func (h *HeightFieldData) corners(row, column int) [4]Vec3 {
	return [4]Vec3{
		h.point(row, column), h.point(row, column+1),
		h.point(row+1, column), h.point(row+1, column+1),
	}
}

// windingCorners returns the same points. With the clockwise winding, the two
// points of the diagonal change places, which turns both triangles around.
func (h *HeightFieldData) windingCorners(row, column int) [4]Vec3 {
	corners := h.corners(row, column)
	if h.clockwise {
		corners[1], corners[2] = corners[2], corners[1]
	}
	return corners
}

// cellTriangle returns one of the two triangles of a cell. The diagonal between
// the corners 1 and 2 divides them.
func cellTriangle(corners [4]Vec3, odd bool) [3]Vec3 {
	if odd {
		return [3]Vec3{corners[3], corners[1], corners[2]}
	}
	return [3]Vec3{corners[0], corners[2], corners[1]}
}

// cell returns where a triangle is. Each cell has two triangles, and the second
// one has an odd index.
func (h *HeightFieldData) cell(triangleIndex int) (row, column int, odd bool) {
	columns, _ := h.cellCount()
	cell := triangleIndex >> 1
	return cell / columns, cell % columns, triangleIndex&1 != 0
}

// triangle returns the corners of a triangle. The front is counter-clockwise.
func (h *HeightFieldData) triangle(triangleIndex int) [3]Vec3 {
	row, column, odd := h.cell(triangleIndex)
	return cellTriangle(h.windingCorners(row, column), odd)
}

func (h *HeightFieldData) triangleCorners(triangleIndex int) (a, b, c Vec3) {
	t := h.triangle(triangleIndex)
	return t[0], t[1], t[2]
}

// vertexIndices returns the points of a triangle, in the order of its corners.
func (h *HeightFieldData) vertexIndices(triangleIndex int) [3]int {
	row, column, odd := h.cell(triangleIndex)
	index := row*h.columnCount + column
	right, below := index+1, index+h.columnCount
	if h.clockwise {
		right, below = below, right
	}
	if odd {
		return [3]int{index + h.columnCount + 1, right, below}
	}
	return [3]int{index, below, right}
}

// neighborNormal returns the normal of the triangle across an edge, or false at
// the border of the terrain or of a hole.
func (h *HeightFieldData) neighborNormal(triangleIndex, edgeIndex int) (Vec3, bool) {
	row, column, odd := h.cell(triangleIndex)
	if h.clockwise {
		edgeIndex = 2 - edgeIndex
	}
	// The edge 1 is the diagonal of the cell.
	step := -1
	if odd {
		step = 1
	}
	switch edgeIndex {
	case 0:
		column += step
	case 2:
		row += step
	}
	if _, ok := h.cellMaterial(row, column); !ok {
		return Vec3{}, false
	}
	t := cellTriangle(h.windingCorners(row, column), !odd)
	return makeNormalFromPoints(t[0], t[1], t[2]), true
}

// isConvexVertex reports whether a corner of a triangle sticks out of the
// terrain.
func (h *HeightFieldData) isConvexVertex(triangleIndex, corner int) bool {
	return h.convexVertices.get(h.vertexIndices(triangleIndex)[corner])
}

// pointFan holds the triangles that can touch a point: the offset of the row and
// the column of the cell, and the triangle in the cell.
var pointFan = [6][3]int{{0, 0, 0}, {0, -1, 0}, {0, -1, 1}, {-1, 0, 0}, {-1, 0, 1}, {-1, -1, 1}}

// isInVertexRing reports whether a contact normal at a corner of a triangle
// stays between the triangles around it. The tolerance is the sine of an angle.
func (h *HeightFieldData) isInVertexRing(triangleIndex, corner int, normal Vec3, tolerance float32) bool {
	vertex := h.vertexIndices(triangleIndex)[corner]
	columns, _ := h.cellCount()
	for _, fan := range pointFan {
		row, column := vertex/h.columnCount+fan[0], vertex%h.columnCount+fan[1]
		if _, ok := h.cellMaterial(row, column); !ok {
			continue
		}
		fanIndex := 2*(row*columns+column) + fan[2]
		indices, t := h.vertexIndices(fanIndex), h.triangle(fanIndex)
		k := 0
		for indices[k] != vertex {
			k++
		}

		// The two edges of the triangle at the point: the corner at the other
		// end, and the index of the edge.
		next, previous := (k+1)%3, (k+2)%3
		for _, edge := range [2][2]int{{next, k}, {previous, previous}} {
			direction := t[edge[0]].Sub(t[k])
			lean := normal.Dot(direction)
			if lean > 0 && lean*lean > float32(tolerance*tolerance)*direction.LenSq() {
				return false
			}
			if _, ok := h.neighborNormal(fanIndex, edge[1]); !ok &&
				normal.Dot(makeNormalFromPoints(t[0], t[1], t[2])) < -tolerance {
				return false
			}
		}
	}
	return true
}

// createReadyHeightField uses the same limits for each ready height field, so
// that they fit next to each other. Every sixteenth cell can be a hole.
func createReadyHeightField(countX, countZ int, scale Vec3, makeHoles bool, height func(column, row int) float32) (*HeightFieldData, error) {
	def := HeightFieldDef{Scale: scale, CountX: countX, CountZ: countZ, MinHeight: -256, MaxHeight: 256}
	for row := range countZ {
		for column := range countX {
			def.Heights = append(def.Heights, height(column, row))
		}
	}
	if makeHoles && countX > 1 && countZ > 1 {
		def.MaterialIndices = make([]uint8, (countX-1)*(countZ-1))
		for i := 16; i < len(def.MaterialIndices); i += 16 {
			def.MaterialIndices[i] = HeightFieldHole
		}
	}
	return CreateHeightField(&def)
}

// CreateGridHeightField returns a flat terrain with countX by countZ points. With
// makeHoles, some cells are holes. The error is [ErrInvalidHeightField].
func CreateGridHeightField(countX, countZ int, scale Vec3, makeHoles bool) (*HeightFieldData, error) {
	return createReadyHeightField(countX, countZ, scale, makeHoles, func(int, int) float32 { return 0 })
}

// CreateWaveHeightField returns a terrain with hills, with countX by countZ
// points. The frequencies are the waves per cell along z and along x. The
// heights are from -1 to 1, times scale.Y. With makeHoles, some cells are holes.
// The error is [ErrInvalidHeightField].
func CreateWaveHeightField(countX, countZ int, scale Vec3, rowFrequency, columnFrequency float32, makeHoles bool) (*HeightFieldData, error) {
	omegaZ, omegaX := float32(tau*rowFrequency), float32(tau*columnFrequency)
	return createReadyHeightField(countX, countZ, scale, makeHoles, func(column, row int) float32 {
		rowHeight := ComputeCosSin(float32(omegaZ * float32(row))).Sine
		return float32(rowHeight * ComputeCosSin(float32(omegaX*float32(column))).Sine)
	})
}
