//go:build !(box3d_simd && goexperiment.simd && amd64)

package b3

// floatW holds one number for each of four contacts. The named fields let the
// compiler keep it in registers, which it does not do for an array.
//
// A comparison returns a mask, with 1 for true and 0 for false.
type floatW struct {
	x, y, z, w float32
}

func makeW(a, b, c, d float32) floatW { return floatW{a, b, c, d} }

func splatW(a float32) floatW { return floatW{a, a, a, a} }

func (a floatW) lanes() [laneCount]float32 { return [laneCount]float32{a.x, a.y, a.z, a.w} }

func (a floatW) neg() floatW { return floatW{-a.x, -a.y, -a.z, -a.w} }

func (a floatW) add(b floatW) floatW { return floatW{a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w} }

func (a floatW) sub(b floatW) floatW { return floatW{a.x - b.x, a.y - b.y, a.z - b.z, a.w - b.w} }

func (a floatW) mul(b floatW) floatW {
	return floatW{float32(a.x * b.x), float32(a.y * b.y), float32(a.z * b.z), float32(a.w * b.w)}
}

func (a floatW) div(b floatW) floatW { return floatW{a.x / b.x, a.y / b.y, a.z / b.z, a.w / b.w} }

func (a floatW) sqrt() floatW { return floatW{sqrt(a.x), sqrt(a.y), sqrt(a.z), sqrt(a.w)} }

func (a floatW) abs() floatW {
	return floatW{AbsFloat(a.x), AbsFloat(a.y), AbsFloat(a.z), AbsFloat(a.w)}
}

// min returns the smaller number of each lane, and a on a tie.
func (a floatW) min(b floatW) floatW { return a.blend(b, b.less(a)) }

// max returns the larger number of each lane, and a on a tie.
func (a floatW) max(b floatW) floatW { return a.blend(b, a.less(b)) }

func (a floatW) less(b floatW) floatW {
	return floatW{maskLane(a.x < b.x), maskLane(a.y < b.y), maskLane(a.z < b.z), maskLane(a.w < b.w)}
}

func (a floatW) greater(b floatW) floatW { return b.less(a) }

// and combines two masks.
func (a floatW) and(b floatW) floatW { return a.mul(b) }

// blend returns b where the mask is true, and a elsewhere.
func (a floatW) blend(b, mask floatW) floatW {
	if mask.x != 0 {
		a.x = b.x
	}
	if mask.y != 0 {
		a.y = b.y
	}
	if mask.z != 0 {
		a.z = b.z
	}
	if mask.w != 0 {
		a.w = b.w
	}
	return a
}

// where returns a where the mask is true, and zero elsewhere.
func (a floatW) where(mask floatW) floatW { return floatW{}.blend(a, mask) }

// isZero reports whether every lane is zero.
func (a floatW) isZero() bool { return a == floatW{} }

func (a vec3W) lanes() [laneCount]Vec3 {
	return [laneCount]Vec3{
		{X: a.x.x, Y: a.y.x, Z: a.z.x},
		{X: a.x.y, Y: a.y.y, Z: a.z.y},
		{X: a.x.z, Y: a.y.z, Z: a.z.z},
		{X: a.x.w, Y: a.y.w, Z: a.z.w},
	}
}

// scatter writes the vector of each lane.
func (r *vec3W) scatter(a, b, c, d *Vec3) {
	a.X, b.X, c.X, d.X = r.x.x, r.x.y, r.x.z, r.x.w
	a.Y, b.Y, c.Y, d.Y = r.y.x, r.y.y, r.y.z, r.y.w
	a.Z, b.Z, c.Z, d.Z = r.z.x, r.z.y, r.z.z, r.z.w
}
