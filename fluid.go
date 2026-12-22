package b3

import "math"

// airDensity is in kilograms per cubic meter.
const airDensity float32 = 1.225

// The reference rounds each step of these constants.
const (
	twoThirds = float32(2.0 / 3)
	thirdPi   = float32(Pi / 3)
	sixthPi   = float32(Pi / 6)
)

// fluidBody returns the body of a shape that a fluid can push, or nil. A mesh has
// no volume.
func (w *world) fluidBody(s *shape, wake bool) *body {
	b := &w.bodies[s.bodyId]
	if !s.isConvex() || w.invDt == 0 || b.bodyType != DynamicBody || b.setIndex == disabledSet || b.setIndex != awakeSet && !wake {
		return nil
	}
	return b
}

// ApplyWind pushes the body with the air that flows around this shape. The wind
// is a velocity, in meters per second. A large drag pushes harder, and a large
// lift pushes more to the side. Call it before each step. Both coefficients are
// usually near 1.
//
// It does nothing before the first step, or after a step with a time of zero. A
// sleeping body ignores it unless wake is true.
func (id ShapeId) ApplyWind(wind Vec3, drag, lift float32, wake bool) {
	if !IsValidVec3(wind) || !IsValidFloat(drag) || !IsValidFloat(lift) {
		panic("box3d: ApplyWind needs a valid wind, drag and lift")
	}
	w, s := changeShape(id)
	w.record(opShapeApplyWind, &id, &wind, &drag, &lift, &wake)
	b := w.fluidBody(s, wake)
	if b == nil {
		return
	}
	w.wakeBody(b)
	sim, state := w.bodySim(b), w.bodyState(b)

	var force, torque Vec3
	if s.shapeType == HullShape {
		force, torque = s.hull.windForce(sim, state, wind, drag, lift)
	} else {
		lever := RotateVector(sim.transform.Q, s.localCentroid.Sub(sim.localCenter))
		speed, direction := GetLengthAndNormalize(MulSub(wind, drag, state.pointVelocity(lever)))
		if s.shapeType == SphereShape {
			area := float32(Pi * s.sphere.Radius * s.sphere.Radius)
			force = direction.Mul(float32(0.5 * airDensity * area * speed * speed))
		} else {
			radius := s.capsule.Radius
			axis := RotateVector(sim.transform.Q, s.capsule.Center2.Sub(s.capsule.Center1))
			area := float32(Pi*radius*radius) + float32(2*radius*Cross(axis, direction).Len())

			// This normal opposes the wind.
			axis = axis.Normalize()
			normal := axis.Mul(direction.Dot(axis)).Sub(direction)
			force = windForce(area, speed, direction, normal, lift)
			lever = MulAdd(lever, radius, normal)
		}
		torque = Cross(lever, force)
	}

	// The wind must not stop the body in one step, because it would shake.
	if drag > 0 {
		relativeVelocity := MulSub(wind, drag, state.linearVelocity)
		work := force.Dot(relativeVelocity) - float32(drag*torque.Dot(state.angularVelocity))
		energyRate := float32(drag * (float32(sim.invMass*force.LenSq()) + torque.Dot(MulMV(sim.invInertiaWorld, torque))))
		limit := float32(work * w.invDt)
		if work > 0 && energyRate > limit {
			scale := limit / energyRate
			force = force.Mul(scale)
			torque = torque.Mul(scale)
		}
	}
	sim.force = sim.force.Add(force)
	sim.torque = sim.torque.Add(torque)
}

// windForce returns the force of the wind on a surface.
func windForce(area, speed float32, direction, normal Vec3, lift float32) Vec3 {
	liftDirection := Cross(Cross(normal, direction), direction)
	return MulAdd(direction, lift, liftDirection).Mul(float32(0.5 * airDensity * area * speed * speed))
}

// windForce adds the force on each triangle that faces the wind.
func (h *HullData) windForce(sim *bodySim, state *bodyState, wind Vec3, drag, lift float32) (force, torque Vec3) {
	matrix := MakeMatrixFromQuat(sim.transform.Q)
	for i, face := range h.faces {
		normal := MulMV(matrix, h.planes[i].Normal)
		edge1 := &h.edges[face.Edge]
		edge2 := &h.edges[edge1.Next]
		p1, p2 := h.points[edge1.Origin], h.points[edge2.Origin]
		v1, v2 := MulMV(matrix, p1), MulMV(matrix, p2)
		for edge3 := &h.edges[edge2.Next]; edge3 != edge1; edge3 = &h.edges[edge3.Next] {
			p3 := h.points[edge3.Origin]
			v3 := MulMV(matrix, p3)

			center := p1.Add(p2.Add(p3)).Mul(0.333333)
			lever := MulMV(matrix, center.Sub(sim.localCenter))
			speed, direction := GetLengthAndNormalize(MulSub(wind, drag, state.pointVelocity(lever)))
			if normal.Dot(direction) < -scalarEpsilon {
				area := float32(-0.5 * Cross(v2.Sub(v1), v3.Sub(v1)).Dot(direction))
				push := windForce(area, speed, direction, normal, lift)
				force = force.Add(push)
				torque = torque.Add(Cross(lever, push))
			}
			p2, v2 = p3, v3
		}
	}
	return force, torque
}

// Water describes a calm or a moving fluid, for [ShapeId.ApplyBuoyancy]. Many
// shapes can share one.
type Water struct {
	// Normal is a unit vector that points out of the water.
	Normal Vec3

	// Position is any point on the surface.
	Position Pos

	// Density is usually 1000 kilograms per cubic meter. A body with a lower
	// density floats.
	Density float32

	// Velocity is the current, in meters per second.
	Velocity Vec3

	// LinearDrag and AngularDrag slow the body down, in 1 / seconds. With zero,
	// a body that floats never comes to rest.
	LinearDrag  float32
	AngularDrag float32
}

func (water *Water) check() {
	if !IsValidVec3(water.Normal) || !IsNormalized(water.Normal) {
		panic("box3d: Water.Normal is not a unit vector")
	}
	if !IsValidVec3(water.Position) || !IsValidVec3(water.Velocity) {
		panic("box3d: Water.Position or Water.Velocity is not valid")
	}
	if !isValidNonNegative(water.Density) || !isValidNonNegative(water.LinearDrag) || !isValidNonNegative(water.AngularDrag) {
		panic("box3d: Water has a density or a drag that is negative or not valid")
	}
}

// ApplyBuoyancy pushes the body up with the weight of the water that this shape
// displaces. Call it before each step, for each shape that can be in the water.
//
// It does nothing before the first step, or after a step with a time of zero. A
// sleeping body ignores it unless wake is true.
func (id ShapeId) ApplyBuoyancy(water *Water, wake bool) {
	water.check()
	w, s := changeShape(id)
	w.record(opShapeApplyBuoyancy, &id, water, &wake)
	b := w.fluidBody(s, wake)
	if b == nil {
		return
	}
	transform := w.bodySim(b).transform
	volume, center := s.submerged(Plane{
		Normal: InvRotateVector(transform.Q, water.Normal),
		Offset: water.Normal.Dot(water.Position.Sub(transform.P)),
	})
	if volume <= 0 {
		return
	}
	w.wakeBody(b)
	sim, state := w.bodySim(b), w.bodyState(b)

	displacedMass := float32(water.Density * volume)
	lever := RotateVector(transform.Q, center.Sub(sim.localCenter))

	// The drag must not stop the body in one step, because it would shake.
	linearDrag := float32(water.LinearDrag * displacedMass)
	leverSq := lever.LenSq()
	invInertiaBound := maxAbsRowSum(sim.invInertiaWorld)
	if k := sim.invMass + float32(invInertiaBound*leverSq); k > 0 {
		linearDrag = MinFloat(linearDrag, w.invDt/k)
	}
	force := w.gravity.Mul(-displacedMass).Add(water.Velocity.Sub(state.pointVelocity(lever)).Mul(linearDrag))
	torque := Cross(lever, force)

	if water.AngularDrag > 0 {
		shapeVolume, inertia := s.unitMass()
		if shapeVolume > 0 {
			// The inertia of the displaced water is a good measure of the drag.
			waterInertia := MulSM(displacedMass/shapeVolume, rotateInertia(transform.Q, inertia))
			angularDrag := water.AngularDrag
			inertiaBound := maxAbsRowSum(waterInertia)
			if invInertiaBound > 0 && inertiaBound > 0 {
				limit := w.invDt/invInertiaBound - float32(linearDrag*leverSq)
				angularDrag = MinFloat(angularDrag, MaxFloat(0, limit)/inertiaBound)
			}
			torque = MulSub(torque, angularDrag, MulMV(waterInertia, state.angularVelocity))
		}
	}
	sim.force = sim.force.Add(force)
	sim.torque = sim.torque.Add(torque)
}

// unitMass returns the volume and the central inertia at a density of 1.
func (s *shape) unitMass() (volume float32, inertia Mat3) {
	var massData MassData
	switch s.shapeType {
	case SphereShape:
		massData = ComputeSphereMass(&s.sphere, 1)
	case CapsuleShape:
		massData = ComputeCapsuleMass(&s.capsule, 1)
	default:
		return s.hull.volume, s.hull.centralInertia
	}
	return massData.Mass, massData.Inertia
}

// submerged returns the volume below a plane and its centroid, in the frame of
// the body.
func (s *shape) submerged(surface Plane) (volume float32, center Vec3) {
	switch s.shapeType {
	case SphereShape:
		return submergedSphere(&s.sphere, surface)
	case CapsuleShape:
		return submergedCapsule(&s.capsule, surface)
	default:
		return submergedHull(s.hull, surface)
	}
}

// submergedSphere measures a spherical cap.
func submergedSphere(sphere *Sphere, surface Plane) (volume float32, center Vec3) {
	radius := sphere.Radius
	separation := surface.Normal.Dot(sphere.Center) - surface.Offset
	if separation >= radius || radius <= 0 {
		return 0, Vec3{}
	}
	if separation <= -radius {
		return float32(fourThirds * Pi * radius * radius * radius), sphere.Center
	}
	depth := radius - separation
	a := float32(2*radius) - depth
	b := float32(3*radius) - depth
	return float32(thirdPi * depth * depth * b), MulSub(sphere.Center, 0.75*a*a/b, surface.Normal)
}

// submergedHull adds the tetrahedra between a point on the surface and the
// triangles below it. The point is above the deepest vertex.
func submergedHull(hull *HullData, surface Plane) (volume float32, center Vec3) {
	var depths [MaxHullVertices]float32
	deepest := 0
	minDepth, maxDepth := float32(math.MaxFloat32), float32(-math.MaxFloat32)
	for i, p := range hull.points {
		depth := surface.Normal.Dot(p) - surface.Offset
		depths[i] = depth
		if depth < minDepth {
			minDepth = depth
			deepest = i
		}
		maxDepth = MaxFloat(maxDepth, depth)
	}
	if minDepth >= 0 {
		return 0, Vec3{}
	}
	if maxDepth <= 0 {
		return hull.volume, hull.center
	}
	origin := MulSub(hull.points[deepest], minDepth, surface.Normal)

	var moment Vec3
	for _, face := range hull.faces {
		var first, previous Vec3
		count := 0
		addPoint := func(p Vec3) {
			if count == 0 {
				first = p
			} else if count >= 2 {
				tetrahedron := first.Dot(Cross(previous, p)) / 6
				volume += tetrahedron
				moment = MulAdd(moment, float32(0.25*tetrahedron), first.Add(previous.Add(p)))
			}
			previous = p
			count++
		}
		for index := face.Edge; ; {
			edge := &hull.edges[index]
			index = edge.Next
			i1, i2 := edge.Origin, hull.edges[index].Origin
			p1, depth1, depth2 := hull.points[i1].Sub(origin), depths[i1], depths[i2]
			if depth1 < 0 {
				addPoint(p1)
			}
			if (depth1 < 0) != (depth2 < 0) {
				addPoint(Lerp(p1, hull.points[i2].Sub(origin), depth1/(depth1-depth2)))
			}
			if index == face.Edge {
				break
			}
		}
	}
	if volume <= scalarEpsilon*hull.volume {
		return 0, Vec3{}
	}
	return volume, MulAdd(origin, 1/volume, moment)
}

// capsuleSlicer adds the discs across the axis of a capsule that are below the
// water. The position t along the axis is zero at the center.
type capsuleSlicer struct {
	radius float32

	// The height of the axis over the water is height + axialSlope * t. A disc
	// of radius r reaches lateralSlope * r above and below it.
	height       float32
	axialSlope   float32
	lateralSlope float32

	volume        float32
	axialMoment   float32
	lateralMoment float32
}

// addSlice adds a disc, which the water can cut.
func (c *capsuleSlicer) addSlice(t, radius, weight float32) {
	height := c.height + float32(c.axialSlope*t)
	extent := float32(c.lateralSlope * radius)
	if height >= extent {
		return
	}
	if height <= -extent {
		area := float32(Pi * radius * radius)
		c.volume += float32(weight * area)
		c.axialMoment += float32(weight * t * area)
		return
	}

	y := height / extent
	q2 := MaxFloat(0, float32((1-y)*(1+y)))
	q := sqrt(q2)
	var segment float32
	if y > 0.99 {
		// The exact formula loses its precision for a thin segment.
		series := twoThirds + float32(q2*(0.2+float32(q2*(3.0/28))))
		segment = float32(q * q2 * series)
	} else {
		segment = MaxFloat(0, Atan2(q, y)-float32(y*q))
	}
	area := float32(radius * radius * segment)
	c.volume += float32(weight * area)
	c.axialMoment += float32(weight * t * area)
	c.lateralMoment -= float32(weight * twoThirds * radius * radius * radius * q * q2)
}

// sliceRadiusSq returns the square of the radius of a hemisphere at a distance
// from its center.
func (c *capsuleSlicer) sliceRadiusSq(distance float32) float32 {
	return MaxFloat(0, float32((c.radius-distance)*(c.radius+distance)))
}

// addPiece adds the cylinder, or a hemisphere, from lower to upper. The breaks
// are where the water starts to cut the discs.
func (c *capsuleSlicer) addPiece(lower, upper, capCenter float32, isCap bool, breaks [2]float32, breakCount int) {
	points := [4]float32{lower}
	count := 1
	for _, b := range breaks[:breakCount] {
		if b <= lower || upper <= b {
			continue
		}
		j := count
		for ; j > 1 && points[j-1] > b; j-- {
			points[j] = points[j-1]
		}
		points[j] = b
		count++
	}
	points[count] = upper

	radiusAt := func(t float32) float32 {
		if isCap {
			return sqrt(c.sliceRadiusSq(t - capCenter))
		}
		return c.radius
	}
	for i := range count {
		a, b := points[i], points[i+1]
		if b <= a {
			continue
		}
		mid, half := float32(0.5*(a+b)), float32(0.5*(b-a))
		midRadius := radiusAt(mid)
		height := c.height + float32(c.axialSlope*mid)
		extent := float32(c.lateralSlope * midRadius)
		switch {
		case height >= extent:
		case height <= -extent && isCap:
			ta, tb, tm := a-capCenter, b-capCenter, mid-capCenter
			ra2, rm2, rb2 := c.sliceRadiusSq(ta), c.sliceRadiusSq(tm), c.sliceRadiusSq(tb)
			scale := float32(sixthPi * (tb - ta))
			volume := float32(scale * (ra2 + float32(4*rm2) + rb2))
			moment := float32(scale * (float32(ta*ra2) + float32(4*tm*rm2) + float32(tb*rb2)))
			c.volume += volume
			c.axialMoment += float32(capCenter*volume) + moment
		case height <= -extent:
			volume := float32(Pi * c.radius * c.radius * (b - a))
			c.volume += volume
			c.axialMoment += float32(mid * volume)
		default:
			// Three samples of a Gauss-Legendre quadrature.
			offset := float32(0.774596669 * half)
			t1, t3 := mid-offset, mid+offset
			c.addSlice(t1, radiusAt(t1), float32(half*(5.0/9)))
			c.addSlice(mid, midRadius, float32(half*(8.0/9)))
			c.addSlice(t3, radiusAt(t3), float32(half*(5.0/9)))
		}
	}
}

// capBreaks returns where the water starts to cut a hemisphere.
func (c *capsuleSlicer) capBreaks(capCenter float32) (breaks [2]float32, count int) {
	height := c.height + float32(c.axialSlope*capCenter)
	discriminant := float32((c.radius - height) * (c.radius + height))
	if discriminant <= 0 {
		return breaks, 0
	}
	root := float32(c.lateralSlope * sqrt(discriminant))
	middle := capCenter + float32(-height*c.axialSlope)
	return [2]float32{middle - root, middle + root}, 2
}

// submergedCapsule integrates the discs across the axis.
func submergedCapsule(capsule *Capsule, surface Plane) (volume float32, center Vec3) {
	radius := capsule.Radius
	height1 := surface.Normal.Dot(capsule.Center1) - surface.Offset
	height2 := surface.Normal.Dot(capsule.Center2) - surface.Offset
	if MinFloat(height1, height2) >= radius || radius <= 0 {
		return 0, Vec3{}
	}

	center = Lerp(capsule.Center1, capsule.Center2, 0.5)
	length, axis := GetLengthAndNormalize(capsule.Center2.Sub(capsule.Center1))
	if length == 0 {
		return submergedSphere(&Sphere{Center: center, Radius: radius}, surface)
	}
	if MaxFloat(height1, height2) <= -radius {
		return float32(Pi * radius * radius * (length + float32(fourThirds*radius))), center
	}

	cosine := surface.Normal.Dot(axis)
	sine, lateral := GetLengthAndNormalize(MulSub(surface.Normal, cosine, axis))
	slicer := capsuleSlicer{radius: radius, height: float32(0.5 * (height1 + height2)), axialSlope: cosine, lateralSlope: sine}
	halfLength := float32(0.5 * length)

	breaks, count := slicer.capBreaks(-halfLength)
	slicer.addPiece(-halfLength-radius, -halfLength, -halfLength, true, breaks, count)

	count = 0
	if cosine != 0 {
		extent := float32(sine * radius)
		breaks[0] = (-extent - slicer.height) / cosine
		breaks[1] = (extent - slicer.height) / cosine
		count = 2
	}
	slicer.addPiece(-halfLength, halfLength, 0, false, breaks, count)

	breaks, count = slicer.capBreaks(halfLength)
	slicer.addPiece(halfLength, halfLength+radius, halfLength, true, breaks, count)

	if slicer.volume <= scalarTiny {
		return 0, Vec3{}
	}
	invVolume := 1 / slicer.volume
	center = MulAdd(center, float32(slicer.axialMoment*invVolume), axis)
	return slicer.volume, MulAdd(center, float32(slicer.lateralMoment*invVolume), lateral)
}
