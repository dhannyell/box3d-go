//go:build !(box3d_simd && goexperiment.simd && go1.27 && amd64)

package b3

const laneCount = 4

// floatW holds one number for each of four contacts. The named fields let the
// compiler keep it in registers, which it does not do for an array.
type floatW struct {
	x, y, z, w float32
}

// maskW holds true or false for each lane, as 1 or 0.
type maskW = floatW

func splatW(a float32) floatW { return floatW{a, a, a, a} }

// splatAt returns the number in every lane.
func splatAt(a *float32) floatW { return splatW(*a) }

func fromLanes(a *[laneCount]float32) floatW { return floatW{a[0], a[1], a[2], a[3]} }

func (a floatW) store(out *[laneCount]float32) { out[0], out[1], out[2], out[3] = a.x, a.y, a.z, a.w }

// clearUpper is for the vector registers of the other form.
func clearUpper() {}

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

func (a floatW) less(b floatW) maskW {
	return floatW{maskLane(a.x < b.x), maskLane(a.y < b.y), maskLane(a.z < b.z), maskLane(a.w < b.w)}
}

func (a floatW) greater(b floatW) maskW { return b.less(a) }

// and combines two masks.
func (a maskW) and(b maskW) maskW { return a.mul(b) }

// blend returns b where the mask is true, and a elsewhere.
func (a floatW) blend(b floatW, mask maskW) floatW {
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
func (a floatW) where(mask maskW) floatW { return floatW{}.blend(a, mask) }

// isZero reports whether every lane is zero.
func (a floatW) isZero() bool { return a == floatW{} }

// gather puts one vector in each lane. It stores one axis at a time, because a
// literal of a vec3W goes through the stack.
func (r *vec3W) gather(a, b, c, d *Vec3) {
	r.x = floatW{a.X, b.X, c.X, d.X}
	r.y = floatW{a.Y, b.Y, c.Y, d.Y}
	r.z = floatW{a.Z, b.Z, c.Z, d.Z}
}

func (r *vec3W) scatter(a, b, c, d *Vec3) {
	a.X, b.X, c.X, d.X = r.x.x, r.x.y, r.x.z, r.x.w
	a.Y, b.Y, c.Y, d.Y = r.y.x, r.y.y, r.y.z, r.y.w
	a.Z, b.Z, c.Z, d.Z = r.z.x, r.z.y, r.z.z, r.z.w
}

// The constants of the solver. The compiler folds them.

func oneW() floatW { return splatW(1) }

func twoW() floatW { return splatW(2) }

func halfW() floatW { return splatW(0.5) }

func tinyW() floatW { return splatW(scalarTiny) }

func epsilonW() floatW { return splatW(scalarEpsilon) }

func speculativeW() floatW { return splatW(1 / SpeculativeDistance) }

func minFrictionW() floatW { return splatW(minFrictionWeight) }

func toiW() floatW { return splatW(toiRigidSeparationLimit) }

func indexW(i int) floatW { return splatW(float32(i)) }
