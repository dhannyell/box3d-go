//go:build !(box3d_simd && goexperiment.simd && go1.27 && amd64)

package b3

func anyPositive(a Vec3) bool { return a.X > 0 || a.Y > 0 || a.Z > 0 }

// isEdgeSeparating tests a triangle edge against the axes of a box. The sum is
// the one of two corners, and other is another edge.
func isEdgeSeparating(edge, sum, other, extent Vec3) bool {
	distance := Abs(Cross(edge, sum)).Sub(Abs(Cross(edge, other)))
	return anyPositive(distance.Sub(modifiedCross(Abs(edge), extent).Mul(2)))
}

// isAxisSeparating tests the coordinates of three corners against one axis of a
// box. The builtin min and max are slower, because they check for NaN.
func isAxisSeparating(a, b, c, extent float32) bool {
	return (a > extent && b > extent && c > extent) || (a < -extent && b < -extent && c < -extent)
}

// boxOverlapsTriangle uses the separating axis test.
func boxOverlapsTriangle(boxCenter, boxExtent, a, b, c *Vec3) bool {
	center, extent := *boxCenter, *boxExtent
	v1, v2, v3 := a.Sub(center), b.Sub(center), c.Sub(center)
	if isAxisSeparating(v1.X, v2.X, v3.X, extent.X) || isAxisSeparating(v1.Y, v2.Y, v3.Y, extent.Y) ||
		isAxisSeparating(v1.Z, v2.Z, v3.Z, extent.Z) {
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
