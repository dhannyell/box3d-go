package b3

import "fmt"

// arcSegments is the number of segments of an arc or of a circle.
const arcSegments = 16

func (d *drawer) joint(j *joint) {
	w := d.w
	bodyA, bodyB := &w.bodies[j.edges[0].bodyId], &w.bodies[j.edges[1].bodyId]
	if bodyA.setIndex == disabledSet || bodyB.setIndex == disabledSet {
		return
	}
	frameA := MulTransforms(w.bodySim(bodyA).transform, j.localFrameA)
	frameB := MulTransforms(w.bodySim(bodyB).transform, j.localFrameB)
	j.solver.draw(d, j, frameA, frameB, MaxFloat(0.0001, float32(d.JointScale*j.drawScale)))

	middle := Lerp(frameA.P, frameB.P, 0.5)
	if d.DrawGraphColors && j.colorIndex != nullIndex {
		d.DrawPoint(middle, 5, graphColors[j.colorIndex])
	}
	if !d.DrawJointExtras {
		return
	}
	switch j.solver.jointType() {
	case MoverJoint, PogoJoint, TireJoint:
		// These show their forces in another way.
		return
	}
	force, torque := w.constraintForce(j), w.constraintTorque(j)
	d.ray(middle, force.Mul(d.ForceScale), ColorAzure)
	d.DrawString(middle, fmt.Sprintf("f = %.6g, t = %.6g", force.Len(), torque.Len()), ColorAzure)
}

// ray draws a segment that starts at a point.
func (d *drawer) ray(p Pos, translation Vec3, color HexColor) {
	d.DrawSegment(p, p.Add(translation), color)
}

// span draws a segment with the point in the middle.
func (d *drawer) span(p Pos, half Vec3, color HexColor) {
	d.DrawSegment(p.Add(Neg(half)), p.Add(half), color)
}

// axes draws the axes of a frame: x is red, y is green and z is blue.
func (d *drawer) axes(frame Transform, length float32) {
	d.ray(frame.P, RotateVector(frame.Q, Vec3AxisX()).Mul(length), ColorRed)
	d.ray(frame.P, RotateVector(frame.Q, Vec3AxisY()).Mul(length), ColorGreen)
	d.ray(frame.P, RotateVector(frame.Q, Vec3AxisZ()).Mul(length), ColorBlue)
}

// circlePoint returns a point of a circle around the z axis.
func circlePoint(radius, angle float32) Vec3 {
	cs := ComputeCosSin(angle)
	return Vec3{X: float32(radius * cs.Cosine), Y: float32(radius * cs.Sine)}
}

// wedge draws the range of the angle around the z axis of frame A, and the angle
// itself.
func (d *drawer) wedge(frameA, frameB Transform, radius, lower, upper float32) {
	quatB := frameB.Q
	if DotQuat(frameA.Q, quatB) < 0 {
		// This keeps the angle in the range [-pi, pi].
		quatB = NegateQuat(quatB)
	}

	last := TransformPoint(frameA, circlePoint(radius, LerpFloat(lower, upper, 0)))
	d.DrawSegment(frameA.P, last, ColorCyan)
	for i := 1; i <= arcSegments; i++ {
		p := TransformPoint(frameA, circlePoint(radius, LerpFloat(lower, upper, float32(float32(i)/arcSegments))))
		if i == arcSegments {
			d.DrawSegment(p, frameA.P, ColorCyan)
		}
		d.DrawSegment(last, p, ColorCyan)
		last = p
	}

	angle := GetTwistAngle(InvMulQuat(frameA.Q, quatB))
	d.DrawSegment(frameA.P, TransformPoint(frameA, circlePoint(radius, angle)), ColorYellow)
}

func (filterJoint) draw(d *drawer, _ *joint, frameA, frameB Transform, _ float32) {
	d.DrawSegment(frameA.P, frameB.P, ColorGold)
}

func (*motorJoint) draw(d *drawer, _ *joint, frameA, frameB Transform, _ float32) {
	d.DrawSegment(frameA.P, frameB.P, ColorPlum)
	d.DrawPoint(frameA.P, 8, ColorYellowGreen)
	d.DrawPoint(frameB.P, 8, ColorPlum)
}

func (*parallelJoint) draw(d *drawer, _ *joint, frameA, frameB Transform, scale float32) {
	length := float32(0.1 * scale)
	d.ray(frameA.P, RotateVector(frameA.Q, Vec3AxisZ()).Mul(length), ColorGreen)
	d.ray(frameB.P, RotateVector(frameB.Q, Vec3AxisZ()).Mul(length), ColorBlue)
}

func (*weldJoint) draw(d *drawer, _ *joint, frameA, frameB Transform, scale float32) {
	extents := Vec3{X: float32(0.1 * scale), Y: float32(0.05 * scale), Z: float32(0.025 * scale)}
	d.DrawBox(extents, frameA, ColorDarkOrange)
	d.DrawBox(extents, frameB, ColorDarkCyan)
}

func (s *distanceJoint) draw(d *drawer, _ *joint, frameA, frameB Transform, _ float32) {
	axis := frameB.P.Sub(frameA.P).Normalize()
	if s.minLength < s.maxLength && s.enableLimit {
		pMin, pMax := frameA.P.Add(axis.Mul(s.minLength)), frameA.P.Add(axis.Mul(s.maxLength))
		hasMin, hasMax := s.minLength > LinearSlop, s.maxLength < Huge
		if hasMin {
			d.DrawPoint(pMin, 6, ColorLightGreen)
		}
		if hasMax {
			d.DrawPoint(pMax, 6, ColorRed)
		}
		if hasMin && hasMax {
			d.DrawSegment(pMin, pMax, ColorGray)
		}
	}
	d.DrawSegment(frameA.P, frameB.P, ColorWhite)
	d.DrawPoint(frameA.P, 4, ColorWhite)
	d.DrawPoint(frameB.P, 4, ColorWhite)
	if s.hertz > 0 && s.enableSpring {
		d.DrawPoint(frameA.P.Add(axis.Mul(s.length)), 4, ColorBlue)
	}
}

func (s *prismaticJoint) draw(d *drawer, _ *joint, frameA, frameB Transform, scale float32) {
	axes := MakeMatrixFromQuat(frameA.Q)
	length := float32(0.2 * scale)
	d.ray(frameA.P, axes.Cy.Mul(length), ColorGreen)
	d.ray(frameA.P, axes.Cz.Mul(length), ColorBlue)
	if s.enableLimit {
		lower := frameA.P.Add(axes.Cx.Mul(s.lowerTranslation))
		upper := frameA.P.Add(axes.Cx.Mul(s.upperTranslation))
		d.DrawSegment(lower, upper, ColorOrange)
		d.DrawPoint(lower, 10, ColorGreen)
		d.DrawPoint(upper, 10, ColorRed)
	} else {
		d.span(frameA.P, axes.Cx.Mul(float32(0.5*scale)), ColorOrange)
	}
	d.DrawPoint(frameB.P, 8, ColorViolet)
}

func (s *revoluteJoint) draw(d *drawer, _ *joint, frameA, frameB Transform, scale float32) {
	d.axes(frameA, float32(0.1*scale))
	if s.enableLimit {
		d.wedge(frameA, frameB, float32(0.2*scale), s.lowerAngle, s.upperAngle)
	}
}

func (s *sphericalJoint) draw(d *drawer, _ *joint, frameA, frameB Transform, scale float32) {
	radius := float32(0.1 * scale)
	d.axes(frameA, radius)
	d.ray(frameB.P, RotateVector(frameB.Q, Vec3AxisZ()).Mul(float32(0.2*scale)), ColorOrange)
	if s.enableTwistLimit {
		d.wedge(frameA, frameB, radius, s.lowerTwistAngle, s.upperTwistAngle)
	}
	if !s.enableConeLimit {
		return
	}
	cone := circlePoint(radius, s.coneAngle)
	rim := func(i int) Pos {
		p := circlePoint(cone.Y, float32(2*float32(i)/arcSegments*Pi))
		return TransformPoint(frameA, Vec3{X: p.X, Y: p.Y, Z: cone.X})
	}
	for i := range arcSegments {
		d.DrawSegment(frameA.P, rim(i), ColorCyan)
		d.DrawSegment(rim(i), rim(i+1), ColorCyan)
	}
}

func (s *wheelJoint) draw(d *drawer, _ *joint, frameA, frameB Transform, scale float32) {
	axesA, axesB := MakeMatrixFromQuat(frameA.Q), MakeMatrixFromQuat(frameB.Q)
	d.DrawSegment(frameA.P, frameB.P, ColorBlue)
	if s.enableSuspensionLimit {
		lower := frameA.P.Add(axesA.Cx.Mul(s.lowerSuspensionLimit))
		upper := frameA.P.Add(axesA.Cx.Mul(s.upperSuspensionLimit))
		across := axesA.Cy.Mul(float32(0.1 * scale))
		d.DrawSegment(lower, upper, ColorGray)
		d.span(lower, across, ColorGreen)
		d.span(upper, across, ColorRed)
	} else {
		d.span(frameA.P, axesA.Cx.Mul(scale), ColorGray)
	}
	if s.enableSteering && s.enableSteeringLimit {
		s.drawSteering(d, Transform{P: frameB.P, Q: frameA.Q}, float32(0.5*scale))
	}

	d.span(frameB.P, axesB.Cz.Mul(float32(0.5*scale)), ColorMagenta)
	d.DrawPoint(frameA.P, 5, ColorGray)
	d.DrawPoint(frameB.P, 5, ColorDimGray)
}

// drawSteering draws the range of the steering around the x axis.
func (s *wheelJoint) drawSteering(d *drawer, frame Transform, radius float32) {
	cs := ComputeCosSin(s.lowerSteeringLimit)
	step := ComputeCosSin((s.upperSteeringLimit - s.lowerSteeringLimit) / arcSegments)
	point := func() Pos {
		return TransformPoint(frame, Vec3{Y: float32(-radius * cs.Sine), Z: float32(radius * cs.Cosine)})
	}
	last := point()
	d.DrawSegment(frame.P, last, ColorCyan)
	for i := range arcSegments {
		cs = CosSin{
			Cosine: float32(step.Cosine*cs.Cosine) - float32(step.Sine*cs.Sine),
			Sine:   float32(step.Sine*cs.Cosine) + float32(step.Cosine*cs.Sine),
		}
		p := point()
		if i == arcSegments-1 {
			d.DrawSegment(p, frame.P, ColorCyan)
		}
		d.DrawSegment(last, p, ColorCyan)
		last = p
	}
}

// draw shows the line or the plane on which the body can move.
func (s *motionLockJoint) draw(d *drawer, _ *joint, frameA, frameB Transform, scale float32) {
	matrix := MakeMatrixFromQuat(frameA.Q)
	axes := [3]Vec3{matrix.Cx, matrix.Cy, matrix.Cz}
	delta := frameB.P.Sub(frameA.P)
	margin := float32(0.25 * scale)

	var freeAxes [3]Vec3
	var lower, upper [3]float32
	var freeDelta Vec3
	freeCount := 0
	for i, axis := range axes {
		if s.lockLinear[i] {
			continue
		}
		distance := delta.Dot(axis)
		freeAxes[freeCount] = axis
		lower[freeCount] = MinFloat(distance, 0) - margin
		upper[freeCount] = MaxFloat(distance, 0) + margin
		freeDelta = MulAdd(freeDelta, distance, axis)
		freeCount++
	}

	switch freeCount {
	case 1:
		d.DrawSegment(frameA.P.Add(freeAxes[0].Mul(lower[0])), frameA.P.Add(freeAxes[0].Mul(upper[0])), ColorOrange)
	case 2:
		corner := func(x, y float32) Pos { return frameA.P.Add(Blend2(x, freeAxes[0], y, freeAxes[1])) }
		corners := [4]Pos{
			corner(lower[0], lower[1]), corner(upper[0], lower[1]),
			corner(upper[0], upper[1]), corner(lower[0], upper[1]),
		}
		for i, p := range corners {
			d.DrawSegment(p, corners[(i+1)%4], ColorOrange)
		}
	}
	if freeCount < 3 {
		d.DrawPoint(frameA.P, 6, ColorOrange)
		d.DrawSegment(frameA.P.Add(freeDelta), frameB.P, ColorRed)
	}

	if s.lockAngularXY {
		length := float32(0.2 * scale)
		d.ray(frameA.P, axes[2].Mul(length), ColorYellow)
		radius := float32(0.5 * length)
		last := TransformPoint(frameA, Vec3{X: radius})
		for i := 1; i <= arcSegments; i++ {
			p := TransformPoint(frameA, circlePoint(radius, 2*Pi*float32(i)/arcSegments))
			d.DrawSegment(last, p, ColorYellow)
			last = p
		}
		d.ray(frameB.P, RotateVector(frameB.Q, Vec3AxisZ()).Mul(length), ColorViolet)
	}
	d.DrawPoint(frameB.P, 8, ColorViolet)
}

// lerpColor mixes the red, the green and the blue of two colors.
func lerpColor(a, b HexColor, t float32) HexColor {
	result := HexColor(0)
	for shift := 0; shift < 24; shift += 8 {
		part := LerpFloat(float32(a>>shift&0xFF), float32(b>>shift&0xFF), t)
		result |= HexColor(part+0.5) << shift
	}
	return result
}

// draw shows a ring around the character. It gets blue while the character does
// not have the velocity of the joint. The arrow is the force, and it has the
// length of the radius when the force is at its largest.
func (s *moverJoint) draw(d *drawer, j *joint, _, frameB Transform, _ float32) {
	w := d.w
	axes := MakeMatrixFromQuat(frameB.Q)
	var velocities [2]Vec3
	for i := range velocities {
		if state := w.bodyState(&w.bodies[j.edges[i].bodyId]); state != nil {
			velocities[i] = state.linearVelocity
		}
	}
	velocityError := velocities[1].Sub(velocities[0]).Sub(s.linearVelocity)
	color := ColorWhite
	if speed := length2(Vec2{X: s.linearVelocity.Dot(axes.Cx), Y: s.linearVelocity.Dot(axes.Cz)}); speed > 0 {
		errorSpeed := length2(Vec2{X: velocityError.Dot(axes.Cx), Y: velocityError.Dot(axes.Cz)})
		color = lerpColor(ColorWhite, ColorBlue, ClampFloat(errorSpeed/speed, 0, 1))
	}

	radius := d.JointScale
	rx, rz := axes.Cx.Mul(radius), axes.Cz.Mul(radius)
	const segmentCount = 32
	step := ComputeCosSin(2 * Pi / segmentCount)
	x, y := float32(1), float32(0)
	last := frameB.P.Add(rx)
	for range segmentCount {
		x, y = float32(step.Cosine*x)-float32(step.Sine*y), float32(step.Sine*x)+float32(step.Cosine*y)
		p := frameB.P.Add(Blend2(x, rx, y, rz))
		d.DrawSegment(last, p, color)
		last = p
	}

	if s.maxForce > 0 {
		force := Blend2(s.impulse.X, rx, s.impulse.Y, rz)
		origin := frameB.P.Add(force.Normalize().Mul(-radius))
		tip := origin.Add(force.Mul(w.invH / s.maxForce))
		d.arrow(origin, tip, axes.Cy, float32(0.1*d.JointScale), ColorWhite)
	}
}

// arrow draws an arrow in a plane. The size is the length of its head.
func (d *drawer) arrow(a, b Pos, planeNormal Vec3, size float32, color HexColor) {
	d.DrawSegment(a, b, color)
	shaft := b.Sub(a)
	length := shaft.Len()
	if length < 1e-6 {
		return
	}
	direction := Vec3{X: shaft.X / length, Y: shaft.Y / length, Z: shaft.Z / length}
	back := direction.Mul(-size)
	side := Cross(planeNormal, direction).Normalize().Mul(float32(size * 0.5))
	d.ray(b, back.Add(side), color)
	d.ray(b, back.Sub(side), color)
}

// draw shows a spring. It is green when it pushes, light blue when it pulls and
// red when it reaches its largest force.
func (s *pogoJoint) draw(d *drawer, _ *joint, frameA, frameB Transform, scale float32) {
	pA, pB := frameA.P, frameB.P
	axis := RotateVector(frameB.Q, Vec3AxisY())
	perp1 := Perp(axis)
	perp2 := Cross(axis, perp1)
	length := pB.Sub(pA).Dot(axis)
	foot := pB.Add(axis.Mul(-length))
	force := float32(d.w.invH * s.impulse)

	const saturation float32 = 0.99
	color := ColorLightGray
	switch {
	case s.hertz == 0:
		color = ColorGray
	case force > 0 && force >= saturation*s.maxCompressionForce,
		force < 0 && -force >= saturation*s.maxTensionForce:
		color = ColorRed
	case force > 0:
		color = ColorLimeGreen
	case force < 0:
		color = ColorDeepSkyBlue
	}

	const segmentCount = 12
	width := float32(0.1 * scale)
	last := pB
	for i := 1; i <= segmentCount; i++ {
		side := width
		if i == segmentCount {
			side = 0
		} else if i%2 == 0 {
			side = -width
		}
		t := float32(i) / segmentCount
		p := pB.Add(MulAdd(axis.Mul(float32(-t*length)), side, perp2))
		d.DrawSegment(last, p, color)
		last = p
	}

	// A cross marks the length at rest.
	rest, tick := pB.Add(axis.Mul(-s.restLength)), float32(1.5*width)
	d.span(rest, perp1.Mul(tick), ColorWhite)
	d.span(rest, perp2.Mul(tick), ColorWhite)
	if pA.Sub(foot).Len() > LinearSlop {
		d.DrawSegment(foot, pA, ColorDimGray)
	}
	d.DrawPoint(pA, 6, color)
	d.ray(pA, s.normal.Mul(float32(0.5*scale)), ColorOrange)
	if d.DrawJointExtras {
		d.DrawString(pB, fmt.Sprintf("length = %.3f, rest = %.3f, f = %.1f, v = %.3f",
			length, s.restLength, force, s.velocity), color)
	}
}

// draw shows the suspension and the tire. The tire is green with grip, orange at
// the end of the suspension, red when it slides and gray without a load.
func (s *tireJoint) draw(d *drawer, j *joint, frameA, frameB Transform, _ float32) {
	w := d.w
	axis, axle := RotateVector(frameB.Q, Vec3AxisX()), RotateVector(frameB.Q, Vec3AxisZ())
	normal := RotateVector(w.bodySim(&w.bodies[j.edges[0].bodyId]).transform.Q, s.localNormal)
	length := s.suspensionLength(j, w)
	hub := frameB.P.Add(axis.Mul(-ClampFloat(length, 0, s.maxLength)))
	normalForce := float32(w.invH * s.normalImpulse())

	color := ColorLimeGreen
	switch {
	case normalForce == 0:
		color = ColorGray
	case s.saturated:
		color = ColorRed
	case s.stopImpulse > 0:
		color = ColorOrange
	}

	d.DrawSegment(frameB.P, hub, ColorWhite)
	d.DrawPoint(frameB.P, 5, ColorWhite)
	u := Cross(axle, axis).Normalize()
	v := Cross(axle, u)
	last := hub.Add(u.Mul(s.radius))
	for i := 1; i <= arcSegments; i++ {
		rim := circlePoint(s.radius, 2*Pi*float32(i)/arcSegments)
		p := hub.Add(MulAdd(u.Mul(rim.X), rim.Y, v))
		d.DrawSegment(last, p, color)
		last = p
	}
	d.DrawPoint(frameA.P, 6, color)
	d.ray(frameA.P, normal.Mul(float32(0.25*s.radius)), ColorOrange)
	if d.DrawJointExtras {
		d.DrawString(hub, fmt.Sprintf("L = %.3f, N = %.0f, lat = %.0f, roll = %.0f",
			length, normalForce, float32(w.invH*s.lateralImpulse), float32(w.invH*s.rollingImpulse)), color)
	}
}
