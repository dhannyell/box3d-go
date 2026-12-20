package b3

// Mesh is a mesh with a scale. The scale can differ for each axis, and a
// negative one mirrors the mesh. No component can be close to zero: see
// [MinScale].
type Mesh struct {
	Data  *MeshData
	Scale Vec3
}

func (m *Mesh) inverseScale() Vec3 {
	return Vec3{X: 1 / m.Scale.X, Y: 1 / m.Scale.Y, Z: 1 / m.Scale.Z}
}

// isReflected reports whether the scale mirrors the mesh, which turns the
// triangles around.
func (m *Mesh) isReflected() bool { return !(m.Scale.X*m.Scale.Y*m.Scale.Z > 0) }

// vertices returns the corners of a triangle without the scale.
func (m *Mesh) vertices(triangleIndex int) [3]Vec3 {
	t := m.Data.triangles[triangleIndex]
	return [3]Vec3{m.Data.vertices[t[0]], m.Data.vertices[t[1]], m.Data.vertices[t[2]]}
}

// scaled applies the scale to the corners of a triangle.
func (m *Mesh) scaled(t [3]Vec3) [3]Vec3 {
	return [3]Vec3{Mul(m.Scale, t[0]), Mul(m.Scale, t[1]), Mul(m.Scale, t[2])}
}

// triangle returns the corners of a triangle with the scale, in
// counter-clockwise order.
func (m *Mesh) triangle(triangleIndex int) [3]Vec3 {
	t := m.scaled(m.vertices(triangleIndex))
	if m.isReflected() {
		t[1], t[2] = t[2], t[1]
	}
	return t
}

func anyPositive(a Vec3) bool { return a.X > 0 || a.Y > 0 || a.Z > 0 }

// isEdgeSeparating tests a triangle edge against the axes of a box. The sum is
// the one of two corners, and other is another edge.
func isEdgeSeparating(edge, sum, other, extent Vec3) bool {
	distance := Abs(Cross(edge, sum)).Sub(Abs(Cross(edge, other)))
	return anyPositive(distance.Sub(modifiedCross(Abs(edge), extent).Mul(2)))
}

// boxOverlapsTriangle uses the separating axis test.
func boxOverlapsTriangle(center, extent Vec3, t *[3]Vec3) bool {
	v1, v2, v3 := t[0].Sub(center), t[1].Sub(center), t[2].Sub(center)
	lower, upper := Min(v1, Min(v2, v3)), Max(v1, Max(v2, v3))
	if anyPositive(lower.Sub(extent)) || anyPositive(Neg(upper.Add(extent))) {
		return false
	}

	edge1, edge2, edge3 := v2.Sub(v1), v3.Sub(v2), v1.Sub(v3)
	normal := Cross(edge1, edge2)
	if AbsFloat(normal.Dot(v1))-Abs(normal).Dot(extent) > 0 {
		return false
	}
	return !isEdgeSeparating(edge1, v1.Add(v3), edge3, extent) &&
		!isEdgeSeparating(edge2, v1.Add(v2), edge1, extent) &&
		!isEdgeSeparating(edge3, v2.Add(v3), edge2, extent)
}

// intersectRayTriangle returns the fraction where a ray enters the front of a
// triangle, or 1.
func intersectRayTriangle(origin, translation Vec3, t *[3]Vec3) float32 {
	v1, v2, v3 := t[0], t[1], t[2]
	passes := func(a, b Vec3) bool {
		middle := a.Add(b).Mul(0.5)
		return !(Cross(b.Sub(a), middle.Sub(origin)).Dot(translation) < 0)
	}
	if !passes(v2, v3) || !passes(v3, v1) || !passes(v1, v2) {
		return 1
	}

	normal := Cross(v2.Sub(v1), v3.Sub(v1))
	denominator := normal.Dot(translation)
	if denominator >= 0 {
		return 1
	}
	fraction := normal.Dot(v1.Sub(origin)) / denominator
	if fraction <= 0 {
		return 1
	}
	return MinFloat(fraction, 1)
}

// meshBox is a box without the scale of a mesh, to test its triangles.
type meshBox struct {
	bounds         AABB
	center, extent Vec3
}

func (m *Mesh) unscale(bounds AABB) meshBox {
	// A negative scale swaps the two bounds.
	invScale := m.inverseScale()
	a, b := Mul(invScale, bounds.LowerBound), Mul(invScale, bounds.UpperBound)
	box := meshBox{bounds: AABB{LowerBound: Min(a, b), UpperBound: Max(a, b)}}
	box.center = box.bounds.LowerBound.Add(box.bounds.UpperBound).Mul(0.5)
	box.extent = box.bounds.UpperBound.Sub(box.center)
	return box
}

// visit calls a function with the triangles of each leaf that overlaps the
// box, until the function returns false. It reports whether it came to the
// end.
func (m *MeshData) visit(box *meshBox, callback func(triangleIndex int) bool) bool {
	var buffer [meshStackSize]int
	stack := append(buffer[:0], 0)
	for len(stack) > 0 {
		index := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		node := &m.nodes[index]
		bounds := node.aabb()
		if !boxesOverlap(&bounds, &box.bounds) {
			continue
		}
		if !node.isLeaf() {
			stack = append(stack, index+node.count(), index+1)
			continue
		}
		for i := range node.count() {
			if !callback(int(node.triangleOffset) + i) {
				return false
			}
		}
	}
	return true
}

// QueryMesh calls a function with the corners of each triangle that overlaps a
// box, in the frame of the mesh. The function returns false to stop. Some
// triangles can be close to the box without touching it.
func QueryMesh(mesh *Mesh, bounds AABB, callback func(triangleIndex int, triangle [3]Vec3) bool) {
	box := mesh.unscale(bounds)
	mesh.Data.visit(&box, func(index int) bool {
		vertices := mesh.vertices(index)
		return !boxOverlapsTriangle(box.center, box.extent, &vertices) || callback(index, mesh.triangle(index))
	})
}

// ComputeMeshAABB returns a box around a mesh that is moved by a transform.
func ComputeMeshAABB(mesh *Mesh, transform Transform) AABB {
	lower, upper := Mul(mesh.Scale, mesh.Data.bounds.LowerBound), Mul(mesh.Scale, mesh.Data.bounds.UpperBound)
	return AABBTransform(transform, AABB{LowerBound: Min(lower, upper), UpperBound: Max(lower, upper)})
}

// OverlapMesh reports whether a moved mesh overlaps a proxy. A mesh is a
// surface, so a proxy inside it does not overlap.
func OverlapMesh(mesh *Mesh, transform Transform, proxy *ShapeProxy) bool {
	proxy.mustBeValid()
	var buffer [MaxHullVertices]Vec3
	inverse := InvertTransform(transform)
	matrix := MakeMatrixFromQuat(inverse.Q)
	for i, point := range proxy.Points {
		buffer[i] = MulMV(matrix, point).Add(inverse.P)
	}
	local := ShapeProxy{Points: buffer[:len(proxy.Points)], Radius: proxy.Radius}

	box := mesh.unscale(MakeAABB(local.Points, local.Radius))
	return !mesh.Data.visit(&box, func(index int) bool {
		vertices := mesh.vertices(index)
		if !boxOverlapsTriangle(box.center, box.extent, &vertices) {
			return true
		}
		corners := mesh.scaled(vertices)
		input := DistanceInput{
			ProxyA:    ShapeProxy{Points: corners[:]},
			ProxyB:    local,
			Transform: TransformIdentity(),
			UseRadii:  true,
		}
		return !(ShapeDistance(&input, nil, nil).Distance < OverlapSlop)
	})
}

// collideMoverAndMesh calls a function with the plane of each triangle that a
// mover touches from the front, until the function returns false.
func collideMoverAndMesh(mesh *Mesh, mover *Capsule, callback func(PlaneResult) bool) bool {
	r := Vec3{X: mover.Radius, Y: mover.Radius, Z: mover.Radius}
	box := mesh.unscale(AABB{
		LowerBound: Min(mover.Center1, mover.Center2).Sub(r),
		UpperBound: Max(mover.Center1, mover.Center2).Add(r),
	})
	center := Lerp(mover.Center1, mover.Center2, 0.5)
	reflected := mesh.isReflected()
	return mesh.Data.visit(&box, func(index int) bool {
		vertices := mesh.vertices(index)
		if reflected {
			vertices[1], vertices[2] = vertices[2], vertices[1]
		}
		if !boxOverlapsTriangle(box.center, box.extent, &vertices) {
			return true
		}
		corners := mesh.scaled(vertices)
		if signedVolume(corners[0], corners[1], corners[2], center) < 0 {
			return true
		}

		input := DistanceInput{
			ProxyA:    ShapeProxy{Points: corners[:]},
			ProxyB:    mover.proxy(),
			Transform: TransformIdentity(),
		}
		closest := ShapeDistance(&input, nil, nil)
		if closest.Distance == 0 || closest.Distance > mover.Radius {
			return true
		}
		return callback(PlaneResult{
			Plane:         Plane{Normal: closest.Normal, Offset: mover.Radius - closest.Distance},
			Point:         closest.PointA,
			TriangleIndex: index,
			MaterialIndex: int(mesh.Data.materialIndices[index]),
		})
	})
}

// cast moves a box along a line, and calls a function with the triangles that
// are close to it. The function returns the fraction where the cast ends now.
func (m *Mesh) cast(center, extent, translation Vec3, maxFraction float32, callback func(triangleIndex int, maxFraction float32) float32) {
	invScale := m.inverseScale()
	sweep := treeSweep{
		center:      Mul(invScale, center),
		extent:      Mul(Abs(invScale), extent),
		translation: Mul(invScale, translation),
	}

	var buffer [meshStackSize]int
	stack := append(buffer[:0], 0)
	for len(stack) > 0 {
		index := stack[len(stack)-1]
		stack = stack[:len(stack)-1]
		node := &m.Data.nodes[index]

		bounds := node.aabb()
		end := sweep.center.Add(sweep.translation.Mul(maxFraction))
		line := AABB{LowerBound: Min(sweep.center, end), UpperBound: Max(sweep.center, end)}
		box := AABB{LowerBound: bounds.LowerBound.Sub(sweep.extent), UpperBound: bounds.UpperBound.Add(sweep.extent)}
		if !boxesOverlap(&box, &line) || !sweep.hits(&bounds) {
			continue
		}

		if node.isLeaf() {
			for i := range node.count() {
				maxFraction = callback(int(node.triangleOffset)+i, maxFraction)
			}
			continue
		}
		// Look at the closest child first.
		near, far := index+1, index+node.count()
		if !(component(sweep.translation, node.axis()) > 0) {
			near, far = far, near
		}
		stack = append(stack, far, near)
	}
}

// RayCastMesh casts a ray against the front of the triangles.
func RayCastMesh(mesh *Mesh, input *RayCastInput) CastOutput {
	best := CastOutput{Fraction: input.MaxFraction, TriangleIndex: nullIndex}
	mesh.cast(input.Origin, Vec3{}, input.Translation, input.MaxFraction, func(index int, maxFraction float32) float32 {
		t := mesh.triangle(index)
		fraction := intersectRayTriangle(input.Origin, input.Translation, &t)
		if !(fraction < maxFraction) {
			return maxFraction
		}
		best = CastOutput{
			Normal:        makeNormalFromPoints(t[0], t[1], t[2]),
			Point:         MulAdd(input.Origin, fraction, input.Translation),
			Fraction:      fraction,
			TriangleIndex: index,
			MaterialIndex: int(mesh.Data.materialIndices[index]),
			Hit:           true,
		}
		return fraction
	})
	return best
}

// ShapeCastMesh casts a shape against the triangles whose front is towards the
// center of the shape.
func ShapeCastMesh(mesh *Mesh, input *ShapeCastInput) CastOutput {
	input.Proxy.mustBeValid()
	best := CastOutput{Fraction: input.MaxFraction, TriangleIndex: nullIndex}
	bounds := MakeAABB(input.Proxy.Points, input.Proxy.Radius)
	center, extent := AABBCenter(bounds), AABBExtents(bounds)

	mesh.cast(center, extent, input.Translation, input.MaxFraction, func(index int, maxFraction float32) float32 {
		t := mesh.triangle(index)
		end := center.Add(input.Translation.Mul(maxFraction))
		line := AABB{LowerBound: Min(center, end), UpperBound: Max(center, end)}
		box := AABB{
			LowerBound: Min(t[0], Min(t[1], t[2])).Sub(extent),
			UpperBound: Max(t[0], Max(t[1], t[2])).Add(extent),
		}
		if !boxesOverlap(&box, &line) || signedVolume(t[0], t[1], t[2], center) < 0 {
			return maxFraction
		}

		// The cast has more precision when the triangle is at the origin.
		origin := t[0]
		corners := [3]Vec3{{}, t[1].Sub(origin), t[2].Sub(origin)}
		output := ShapeCast(&ShapeCastPairInput{
			ProxyA:       ShapeProxy{Points: corners[:]},
			ProxyB:       input.Proxy,
			Transform:    Transform{P: Neg(origin), Q: QuatIdentity()},
			TranslationB: input.Translation,
			MaxFraction:  maxFraction,
			CanEncroach:  input.CanEncroach,
		})
		if !output.Hit {
			return maxFraction
		}
		best = output
		best.Point = output.Point.Add(origin)
		best.TriangleIndex = index
		best.MaterialIndex = int(mesh.Data.materialIndices[index])
		return output.Fraction
	})
	return best
}
