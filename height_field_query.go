package b3

import "math"

// gridCell returns the column or the row at a distance from the origin.
func gridCell(distance, width float32) int {
	return int(math.Floor(float64(distance / width)))
}

// visit calls a function with the row and the column of each cell that is above
// or below a box, until the function returns false. It skips the holes, and
// reports whether it came to the end. The triangle indices go up.
func (h *HeightFieldData) visit(bounds *AABB, callback func(row, column int) bool) bool {
	columns, rows := h.cellCount()
	// A box can be very large, so cut it before the numbers become integers.
	cells := func(lower, upper, width float32, count int) (first, last int) {
		end := float32(width * float32(count+1))
		return max(gridCell(ClampFloat(lower, -width, end), width), 0),
			min(gridCell(ClampFloat(upper, -width, end), width), count-1)
	}
	minRow, maxRow := cells(bounds.LowerBound.Z, bounds.UpperBound.Z, h.scale.Z, rows)
	minColumn, maxColumn := cells(bounds.LowerBound.X, bounds.UpperBound.X, h.scale.X, columns)
	for row := minRow; row <= maxRow; row++ {
		for column := minColumn; column <= maxColumn; column++ {
			if _, ok := h.cellMaterial(row, column); ok && !callback(row, column) {
				return false
			}
		}
	}
	return true
}

// cellBounds returns the box around the corners of a cell.
func cellBounds(corners *[4]Vec3) AABB {
	return AABB{
		LowerBound: Min(Min(corners[0], corners[1]), Min(corners[2], corners[3])),
		UpperBound: Max(Max(corners[0], corners[1]), Max(corners[2], corners[3])),
	}
}

// turnedTriangle returns the second triangle of a cell from another corner. The
// rounding depends on the first corner, and the reference mixes the two orders.
func turnedTriangle(corners *[4]Vec3) [3]Vec3 { return [3]Vec3{corners[2], corners[3], corners[1]} }

// QueryHeightField calls a function with the corners of each triangle near a
// box, in the frame of the height field. The function returns false to stop. A
// triangle can be close to the box without touching it.
func QueryHeightField(heightField *HeightFieldData, bounds AABB, callback func(triangleIndex int, triangle [3]Vec3) bool) {
	columns, _ := heightField.cellCount()
	heightField.visit(&bounds, func(row, column int) bool {
		corners := heightField.windingCorners(row, column)
		box := cellBounds(&corners)
		if !boxesOverlap(&bounds, &box) {
			return true
		}
		index := 2 * (row*columns + column)
		return callback(index, cellTriangle(corners, false)) && callback(index+1, cellTriangle(corners, true))
	})
}

// ComputeHeightFieldAABB returns a box around a height field that is moved by a
// transform.
func ComputeHeightFieldAABB(heightField *HeightFieldData, transform Transform) AABB {
	return AABBTransform(transform, heightField.bounds)
}

// OverlapHeightField reports whether a moved height field overlaps a proxy. The
// terrain is a surface, so a proxy below it does not overlap.
func OverlapHeightField(heightField *HeightFieldData, transform Transform, proxy *ShapeProxy) bool {
	proxy.mustBeValid()
	var buffer [MaxHullVertices]Vec3
	local := proxy.inverseTransform(transform, &buffer)
	bounds := MakeAABB(local.Points, local.Radius)
	center := bounds.LowerBound.Add(bounds.UpperBound).Mul(0.5)
	extent := bounds.UpperBound.Sub(center)
	return !heightField.visit(&bounds, func(row, column int) bool {
		corners := heightField.corners(row, column)
		first, second, turned := cellTriangle(corners, false), cellTriangle(corners, true), turnedTriangle(&corners)
		return !(boxOverlapsTriangle(&center, &extent, &first[0], &first[1], &first[2]) && triangleOverlapsProxy(&first, &local)) &&
			!(boxOverlapsTriangle(&center, &extent, &turned[0], &turned[1], &turned[2]) && triangleOverlapsProxy(&second, &local))
	})
}

// collideMoverAndHeightField calls a function with the plane of each triangle
// that a mover touches from the front, until the function returns false.
func collideMoverAndHeightField(h *HeightFieldData, mover *Capsule, callback func(PlaneResult) bool) bool {
	bounds := mover.aabb()
	center := bounds.LowerBound.Add(bounds.UpperBound).Mul(0.5)
	extent := bounds.UpperBound.Sub(center)
	columns, _ := h.cellCount()
	return h.visit(&bounds, func(row, column int) bool {
		corners := h.windingCorners(row, column)
		for i := range 2 {
			t := cellTriangle(corners, i != 0)
			tested := t
			if i != 0 {
				tested = turnedTriangle(&corners)
			}
			if !boxOverlapsTriangle(&center, &extent, &tested[0], &tested[1], &tested[2]) {
				continue
			}
			plane, ok := collideMoverAndTriangle(&t, mover)
			plane.TriangleIndex = 2*(row*columns+column) + i
			plane.MaterialIndex = h.triangleMaterialIndex(plane.TriangleIndex)
			if ok && !callback(plane) {
				return false
			}
		}
		return true
	})
}

// RayCastHeightField casts a ray against the front of the triangles.
func RayCastHeightField(heightField *HeightFieldData, input *RayCastInput) CastOutput {
	origin := [1]Vec3{input.Origin}
	return ShapeCastHeightField(heightField, &ShapeCastInput{
		Proxy: ShapeProxy{Points: origin[:]}, Translation: input.Translation, MaxFraction: input.MaxFraction,
	})
}

// gridAxis walks over the columns or the rows below a box that moves. The head
// is the side of the box that comes first, and the tail is the other one.
type gridAxis struct {
	start, delta float32
	width        float32
	cellSize     float32

	head, tail, end, step int

	// nextFraction is where the head reaches the next cell.
	nextFraction, fractionStep float32
}

func newGridAxis(center, delta, translation, extent, cellSize float32) gridAxis {
	sign := float32(1)
	if !(translation >= 0) {
		sign = -1
	}
	a := gridAxis{
		start:        center + float32(sign*extent),
		delta:        delta,
		width:        float32(2 * sign * extent),
		cellSize:     cellSize,
		nextFraction: math.MaxFloat32,
	}
	a.head, a.end = gridCell(a.start, cellSize), gridCell(a.start+delta, cellSize)
	a.tail = gridCell(a.start-a.width, cellSize)

	length := AbsFloat(delta)
	switch {
	case a.head < a.end:
		a.step = 1
		a.fractionStep = cellSize / length
		a.nextFraction = (float32(cellSize*float32(a.head+1)) - a.start) / length
	case a.end < a.head:
		a.step = -1
		a.fractionStep = cellSize / length
		a.nextFraction = (a.start - float32(cellSize*float32(a.head))) / length
	}
	return a
}

// cells returns the first and the last cell below the box, on a grid with count
// cells.
func (a *gridAxis) cells(count int) (first, last int) {
	return max(min(a.head, a.tail), 0), min(max(a.head, a.tail), count-1)
}

// advance moves the head to its next cell, and finds the cells of the other axis
// that the box covers there. It returns false at the end.
func (a *gridAxis) advance(other *gridAxis) bool {
	if a.head == a.end {
		return false
	}
	a.head += a.step
	a.tail = a.head
	other.tail = other.head
	if other.width != 0 {
		position := other.start + float32(a.nextFraction*other.delta)
		other.tail = gridCell(position-other.width, other.cellSize)
	}
	a.nextFraction += a.fractionStep
	return true
}

// heightFieldCast is a cast with its closest hit so far.
type heightFieldCast struct {
	input       *ShapeCastInput
	center      Vec3
	isRay       bool
	best        CastOutput
	maxFraction float32
}

// testTriangle keeps the hit with a triangle when it is the closest one.
func (c *heightFieldCast) testTriangle(corners *[4]Vec3, odd bool) bool {
	t := cellTriangle(*corners, odd)
	first := t
	if odd {
		first = turnedTriangle(corners)
	}
	if !c.isRay {
		output := shapeCastTriangle(&first, c.input, c.center, c.maxFraction)
		if output.Hit {
			c.best, c.maxFraction = output, output.Fraction
		}
		return output.Hit
	}

	fraction := intersectRayTriangle(c.center, c.input.Translation, &t)
	if !(fraction < c.maxFraction) {
		return false
	}
	c.best = CastOutput{
		Normal:   makeNormalFromPoints(first[0], first[1], first[2]),
		Point:    MulAdd(c.center, fraction, c.input.Translation),
		Fraction: fraction,
		Hit:      true,
	}
	c.maxFraction = fraction
	return true
}

// ShapeCastHeightField casts a shape against the triangles whose front is
// towards the center of the shape.
func ShapeCastHeightField(heightField *HeightFieldData, input *ShapeCastInput) CastOutput {
	input.Proxy.mustBeValid()
	h := heightField
	bounds := MakeAABB(input.Proxy.Points, input.Proxy.Radius)
	center, extent := AABBCenter(bounds), AABBExtents(bounds)
	delta := input.Translation.Mul(input.MaxFraction)

	margin := Vec3{X: MaxAABBMargin, Y: MaxAABBMargin, Z: MaxAABBMargin}
	reach := AABB{
		LowerBound: h.bounds.LowerBound.Sub(extent).Sub(margin),
		UpperBound: h.bounds.UpperBound.Add(extent).Add(margin),
	}
	minFraction, maxFraction, hit := rayCastAABB(reach, center, center.Add(delta))
	if !hit {
		return CastOutput{}
	}

	// The walk over the grid uses only the part of the line close to the terrain.
	// The cast against a triangle uses the whole line.
	start := MulAdd(center, minFraction, delta)
	walk := delta.Mul(maxFraction - minFraction)
	end := start.Add(walk)
	swept := AABB{LowerBound: Min(start, end).Sub(extent), UpperBound: Max(start, end).Add(extent)}
	axisX := newGridAxis(start.X, walk.X, input.Translation.X, extent.X, h.scale.X)
	axisZ := newGridAxis(start.Z, walk.Z, input.Translation.Z, extent.Z, h.scale.Z)

	// onLine turns a fraction of the walk into one of the line.
	fractionScale := float32(input.MaxFraction * (maxFraction - minFraction))
	fractionOffset := float32(input.MaxFraction * minFraction)
	onLine := func(fraction float32) float32 {
		if fraction == math.MaxFloat32 {
			return fraction
		}
		return fractionOffset + float32(fraction*fractionScale)
	}

	cast := heightFieldCast{
		input:       input,
		center:      center,
		isRay:       len(input.Proxy.Points) == 1 && input.Proxy.Radius == 0,
		maxFraction: input.MaxFraction,
	}
	columns, rows := h.cellCount()
	for {
		minRow, maxRow := axisZ.cells(rows)
		minColumn, maxColumn := axisX.cells(columns)
		for row := minRow; row <= maxRow; row++ {
			for column := minColumn; column <= maxColumn; column++ {
				material, ok := h.cellMaterial(row, column)
				if !ok {
					continue
				}
				corners := h.windingCorners(row, column)
				if box := cellBounds(&corners); !boxesOverlap(&swept, &box) {
					continue
				}
				for i := range 2 {
					if cast.testTriangle(&corners, i != 0) {
						cast.best.TriangleIndex = 2*(row*columns+column) + i
						cast.best.MaterialIndex = int(material)
					}
				}
			}
		}

		if onLine(axisX.nextFraction) > cast.maxFraction && onLine(axisZ.nextFraction) > cast.maxFraction {
			return cast.best
		}
		axis, other := &axisX, &axisZ
		if !(axisX.nextFraction <= axisZ.nextFraction) {
			axis, other = other, axis
		}
		if !axis.advance(other) {
			return cast.best
		}
	}
}
