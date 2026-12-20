package b3

// inverseTransform takes a proxy to the frame of a transform. The points go to
// the buffer.
func (proxy *ShapeProxy) inverseTransform(transform Transform, buffer *[MaxHullVertices]Vec3) ShapeProxy {
	inverse := InvertTransform(transform)
	matrix := MakeMatrixFromQuat(inverse.Q)
	for i, point := range proxy.Points {
		buffer[i] = MulMV(matrix, point).Add(inverse.P)
	}
	return ShapeProxy{Points: buffer[:len(proxy.Points)], Radius: proxy.Radius}
}

func (c *Capsule) aabb() AABB {
	r := Vec3{X: c.Radius, Y: c.Radius, Z: c.Radius}
	return AABB{LowerBound: Min(c.Center1, c.Center2).Sub(r), UpperBound: Max(c.Center1, c.Center2).Add(r)}
}

func triangleOverlapsProxy(t *[3]Vec3, proxy *ShapeProxy) bool {
	input := DistanceInput{
		ProxyA:    ShapeProxy{Points: t[:]},
		ProxyB:    *proxy,
		Transform: TransformIdentity(),
		UseRadii:  true,
	}
	return ShapeDistance(&input, nil, nil).Distance < OverlapSlop
}

// collideMoverAndTriangle returns the plane of a triangle that a mover touches
// from the front, or false.
func collideMoverAndTriangle(t *[3]Vec3, mover *Capsule) (PlaneResult, bool) {
	center := Lerp(mover.Center1, mover.Center2, 0.5)
	if signedVolume(t[0], t[1], t[2], center) < 0 {
		return PlaneResult{}, false
	}
	input := DistanceInput{
		ProxyA:    ShapeProxy{Points: t[:]},
		ProxyB:    mover.proxy(),
		Transform: TransformIdentity(),
	}
	closest := ShapeDistance(&input, nil, nil)
	if closest.Distance == 0 || closest.Distance > mover.Radius {
		return PlaneResult{}, false
	}
	return PlaneResult{
		Plane: Plane{Normal: closest.Normal, Offset: mover.Radius - closest.Distance},
		Point: closest.PointA,
	}, true
}

// shapeCastTriangle casts a shape against the front of a triangle. The center is
// the one of the box around the shape.
func shapeCastTriangle(t *[3]Vec3, input *ShapeCastInput, center Vec3, maxFraction float32) CastOutput {
	if signedVolume(t[0], t[1], t[2], center) < 0 {
		return CastOutput{}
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
	output.Point = output.Point.Add(origin)
	return output
}
