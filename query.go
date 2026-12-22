package b3

import "math"

// OverlapCallback gets each shape that an overlap query finds, in any order.
// Return true to go on. The query looks at the static, the kinematic and the
// dynamic shapes in turn, and false only ends the current kind. The callback
// must not change the world.
type OverlapCallback func(shapeId ShapeId) bool

// CastHit is where a ray or a moving shape hits a shape of the world.
type CastHit struct {
	ShapeId ShapeId

	// Point is the hit point, in the world.
	Point Pos

	// Normal points out of the shape. It is zero when the cast starts inside.
	Normal Vec3

	// Fraction is where on the path the hit is: zero at the start and one at
	// the end.
	Fraction float32

	// UserMaterialId is the id of the material at the hit point.
	UserMaterialId uint64

	// TriangleIndex is the triangle hit, for a mesh or a height field.
	TriangleIndex int

	// ChildIndex is the child shape hit, for a compound.
	ChildIndex int
}

// CastCallback gets each shape that a cast hits, in any order. The result
// controls the rest of the cast:
//
//   - hit.Fraction, to look only for closer shapes;
//   - 1, to find every shape;
//   - -1, to ignore this shape;
//   - 0, to stop.
//
// Do not mix hit.Fraction and 1 in one cast, because 1 can bring the farther
// shapes back. The callback must not change the world.
type CastCallback func(hit CastHit) float32

// RayResult is the result of [WorldId.CastRayClosest].
type RayResult struct {
	// CastHit is the closest hit. It is empty when Hit is false.
	CastHit
	Hit bool

	Stats TreeStats
}

// PlaneCallback gets each plane that touches a character mover, for
// [SolvePlanes]. The plane is relative to the origin of the query. Return true
// to go on. As with [OverlapCallback], false only ends the current kind of
// body. The callback must not change the world.
type PlaneCallback func(shapeId ShapeId, result PlaneResult) bool

// MoverFilterCallback decides whether a shape can stop a character mover. It
// must not change the world.
type MoverFilterCallback func(shapeId ShapeId) bool

// BodyCastResult is the result of a cast against one body.
type BodyCastResult struct {
	// CastHit is the closest hit. It is empty when Hit is false.
	CastHit
	Hit bool

	// Iterations is the number of iterations that the hit used.
	Iterations int
}

// BodyTOIResult is the result of [BodyId.TimeOfImpactMover].
type BodyTOIResult struct {
	// ShapeId is null when there is no hit.
	ShapeId ShapeId

	// Point is the hit point, in the world.
	Point Pos

	// Normal points from the body to the mover.
	Normal Vec3

	// Fraction is the time of the hit. It is one when there is no hit.
	Fraction float32
}

func (w *world) mustAllowQueries() *world {
	if w.locked {
		panic("box3d: a callback cannot query the world during a step")
	}
	return w
}

func mustBePath(origin Pos, translation Vec3) {
	if !IsValidVec3(origin) || !IsValidVec3(translation) {
		panic("box3d: a cast needs a valid origin and translation")
	}
}

func mustBeMover(origin Pos, mover *Capsule) {
	if !IsValidVec3(origin) || !IsValidVec3(mover.Center1) || !IsValidVec3(mover.Center2) ||
		!isValidNonNegative(mover.Radius) {
		panic("box3d: a character mover needs a valid origin and capsule")
	}
}

func (s *shape) acceptsQuery(filter *QueryFilter) bool {
	return s.filter.CategoryBits&filter.MaskBits != 0 && s.filter.MaskBits&filter.CategoryBits != 0
}

// relativeTransform moves the origin of the world to origin.
func relativeTransform(t WorldTransform, origin Pos) Transform {
	return Transform{P: t.P.Sub(origin), Q: t.Q}
}

// shapeTransform returns the pose of a shape, relative to origin.
func (w *world) shapeTransform(s *shape, origin Pos) Transform {
	return relativeTransform(w.bodySim(&w.bodies[s.bodyId]).transform, origin)
}

func (s *TreeStats) add(o TreeStats) {
	s.NodeVisits += o.NodeVisits
	s.LeafVisits += o.LeafVisits
}

// queryShapes visits the shapes whose box overlaps aabb.
func (w *world) queryShapes(aabb AABB, filter *QueryFilter, visit func(s *shape) bool) TreeStats {
	var stats TreeStats
	callback := func(_ int, shapeId uint64) bool {
		s := &w.shapes[shapeId]
		return !s.acceptsQuery(filter) || visit(s)
	}
	for i := range w.broadPhase.trees {
		stats.add(w.broadPhase.trees[i].Query(aabb, filter.MaskBits, false, callback))
	}
	return stats
}

// worldCast is a cast through the three trees.
type worldCast struct {
	world  *world
	filter *QueryFilter

	// fraction limits the trees that follow.
	fraction float32
}

// visit casts against one shape. It returns the new limit of the tree.
func (c *worldCast) visit(shapeId uint64, maxFraction float32, cast func(s *shape, maxFraction float32) CastOutput, origin Pos, callback CastCallback) float32 {
	s := &c.world.shapes[shapeId]
	if !s.acceptsQuery(c.filter) {
		return maxFraction
	}
	output := cast(s, maxFraction)
	if !output.Hit {
		return maxFraction
	}
	fraction := callback(c.world.makeCastHit(s, origin, &output))
	if 0 <= fraction && fraction <= 1 {
		c.fraction = fraction
	}
	return fraction
}

func (w *world) makeCastHit(s *shape, origin Pos, output *CastOutput) CastHit {
	return CastHit{
		ShapeId:        w.makeShapeId(s),
		Point:          origin.Add(output.Point),
		Normal:         output.Normal,
		Fraction:       output.Fraction,
		UserMaterialId: s.meshMaterial(max(output.MaterialIndex, 0)).UserMaterialId,
		TriangleIndex:  output.TriangleIndex,
		ChildIndex:     output.ChildIndex,
	}
}

// OverlapAABB finds the shapes that can overlap a box. It tests the boxes of the
// shapes and not the shapes, so it is fast but also finds shapes that are only
// near. Use [WorldId.OverlapShape] for an exact test.
func (id WorldId) OverlapAABB(aabb AABB, filter QueryFilter, callback OverlapCallback) TreeStats {
	if !IsValidAABB(aabb) {
		panic("box3d: OverlapAABB needs a valid box")
	}
	w := getWorldFromId(id).mustAllowQueries()
	record := w.recordQuery(opQueryOverlapAABB, &filter, &aabb).results()
	stats := w.queryShapes(aabb, &filter, func(s *shape) bool {
		return record.overlap(w.makeShapeId(s), callback)
	})
	record.finish(&stats)
	return stats
}

// OverlapShape finds the shapes that overlap a proxy, for example the area of a
// spell. The points of the proxy are relative to origin.
func (id WorldId) OverlapShape(origin Pos, proxy *ShapeProxy, filter QueryFilter, callback OverlapCallback) TreeStats {
	if !IsValidVec3(origin) {
		panic("box3d: OverlapShape needs a valid origin")
	}
	proxy.mustBeValid()
	w := getWorldFromId(id).mustAllowQueries()
	aabb := OffsetAABB(MakeAABB(proxy.Points, proxy.Radius), origin)
	record := w.recordQuery(opQueryOverlapShape, &filter, &origin, proxy).results()
	stats := w.queryShapes(aabb, &filter, func(s *shape) bool {
		return !s.overlaps(w.shapeTransform(s, origin), proxy) || record.overlap(w.makeShapeId(s), callback)
	})
	record.finish(&stats)
	return stats
}

// CastRay finds the shapes on the way of a ray from origin to origin +
// translation. The callback decides which hits count. A ray that starts inside
// a shape hits it at a fraction of zero. For only the closest hit, use
// [WorldId.CastRayClosest].
func (id WorldId) CastRay(origin Pos, translation Vec3, filter QueryFilter, callback CastCallback) TreeStats {
	mustBePath(origin, translation)
	w := getWorldFromId(id).mustAllowQueries()
	record := w.recordQuery(opQueryCastRay, &filter, &origin, &translation).results()
	stats := w.castRay(origin, translation, &filter, record.cast(callback))
	record.finish(&stats)
	return stats
}

func (w *world) castRay(origin Pos, translation Vec3, filter *QueryFilter, callback CastCallback) TreeStats {
	var stats TreeStats
	input := RayCastInput{Origin: origin, Translation: translation, MaxFraction: 1}
	c := worldCast{world: w, filter: filter, fraction: 1}
	cast := func(s *shape, maxFraction float32) CastOutput {
		ray := RayCastInput{Translation: translation, MaxFraction: maxFraction}
		return s.rayCast(w.shapeTransform(s, origin), &ray)
	}
	visit := func(input RayCastInput, _ int, shapeId uint64) float32 {
		return c.visit(shapeId, input.MaxFraction, cast, origin, callback)
	}
	for i := range w.broadPhase.trees {
		stats.add(w.broadPhase.trees[i].RayCast(&input, filter.MaskBits, false, visit))
		if c.fraction == 0 {
			break
		}
		input.MaxFraction = c.fraction
	}
	return stats
}

// CastRayClosest finds the first shape on the way of a ray from origin to
// origin + translation. It ignores a shape that contains the origin.
func (id WorldId) CastRayClosest(origin Pos, translation Vec3, filter QueryFilter) RayResult {
	mustBePath(origin, translation)
	w := getWorldFromId(id).mustAllowQueries()
	var result RayResult
	result.Stats = w.castRay(origin, translation, &filter, func(hit CastHit) float32 {
		if hit.Fraction == 0 {
			return -1
		}
		result.CastHit = hit
		result.Hit = true
		return hit.Fraction
	})
	record := w.recordQuery(opQueryCastRayClosest, &filter, &origin, &translation)
	record.finish(&result.ShapeId, &result.Point, &result.Normal, &result.UserMaterialId, &result.Fraction,
		&result.TriangleIndex, &result.ChildIndex, &result.Hit)
	return result
}

// castBox runs a cast against the shapes in the way of a moving box.
func (w *world) castBox(box AABB, translation Vec3, filter *QueryFilter, fraction *float32, visit func(input BoxCastInput, proxyId int, shapeId uint64) float32) TreeStats {
	var stats TreeStats
	input := BoxCastInput{Box: box, Translation: translation, MaxFraction: 1}
	for i := range w.broadPhase.trees {
		stats.add(w.broadPhase.trees[i].BoxCast(&input, filter.MaskBits, false, visit))
		if *fraction == 0 {
			break
		}
		input.MaxFraction = *fraction
	}
	return stats
}

// CastShape works as [WorldId.CastRay], but it moves a whole shape. The points
// of the proxy are relative to origin.
func (id WorldId) CastShape(origin Pos, proxy *ShapeProxy, translation Vec3, filter QueryFilter, callback CastCallback) TreeStats {
	mustBePath(origin, translation)
	proxy.mustBeValid()
	w := getWorldFromId(id).mustAllowQueries()

	c := worldCast{world: w, filter: &filter, fraction: 1}
	cast := func(s *shape, maxFraction float32) CastOutput {
		input := ShapeCastInput{Proxy: *proxy, Translation: translation, MaxFraction: maxFraction}
		return s.shapeCast(w.shapeTransform(s, origin), &input)
	}
	box := OffsetAABB(MakeAABB(proxy.Points, proxy.Radius), origin)
	record := w.recordQuery(opQueryCastShape, &filter, &origin, proxy, &translation).results()
	callback = record.cast(callback)
	stats := w.castBox(box, translation, &filter, &c.fraction, func(input BoxCastInput, _ int, shapeId uint64) float32 {
		return c.visit(shapeId, input.MaxFraction, cast, origin, callback)
	})
	record.finish(&stats)
	return stats
}

// CastMover moves the capsule of a character until it hits a shape, and returns
// the fraction of the translation that is free. The capsule is relative to
// origin. The cast lets the mover slide along a shape that it touches, so it
// does not tell what the mover touches: use [WorldId.CollideMover] for that.
//
// The callback can ignore some shapes. A nil callback accepts every shape.
func (id WorldId) CastMover(origin Pos, mover *Capsule, translation Vec3, filter QueryFilter, callback MoverFilterCallback) float32 {
	mustBePath(origin, translation)
	mustBeMover(origin, mover)
	w := getWorldFromId(id).mustAllowQueries()

	points := [2]Vec3{mover.Center1, mover.Center2}
	proxy := ShapeProxy{Points: points[:], Radius: mover.Radius}
	fraction := float32(1)
	box := OffsetAABB(MakeAABB(proxy.Points, proxy.Radius), origin)
	record := w.recordQuery(opQueryCastMover, &filter, &origin, mover, &translation).results()
	w.castBox(box, translation, &filter, &fraction, func(input BoxCastInput, _ int, shapeId uint64) float32 {
		s := &w.shapes[shapeId]
		if !s.acceptsQuery(&filter) || !record.overlap(w.makeShapeId(s), callback) {
			return fraction
		}
		output := s.shapeCast(w.shapeTransform(s, origin), &ShapeCastInput{
			Proxy:       proxy,
			Translation: translation,
			MaxFraction: input.MaxFraction,
			CanEncroach: mover.Radius > 0,
		})
		// A miss and an overlap at the start have a fraction of zero.
		if output.Fraction != 0 {
			fraction = output.Fraction
		}
		return fraction
	})
	record.finish(&fraction)
	return fraction
}

// CollideMover finds the planes around the capsule of a character. Give them to
// [SolvePlanes] to move the character out of the shapes. The capsule and the
// planes are relative to origin.
func (id WorldId) CollideMover(origin Pos, mover *Capsule, filter QueryFilter, callback PlaneCallback) {
	mustBeMover(origin, mover)
	w := getWorldFromId(id).mustAllowQueries()

	r := Vec3{X: mover.Radius, Y: mover.Radius, Z: mover.Radius}
	box := AABB{
		LowerBound: Min(mover.Center1, mover.Center2).Sub(r),
		UpperBound: Max(mover.Center1, mover.Center2).Add(r),
	}
	record := w.recordQuery(opQueryCollideMover, &filter, &origin, mover).results()
	w.queryShapes(OffsetAABB(box, origin), &filter, func(s *shape) bool {
		shapeId := w.makeShapeId(s)
		var planes []PlaneResult
		answer := s.collideMover(w.shapeTransform(s, origin), mover, func(plane PlaneResult) bool {
			if record != nil {
				planes = append(planes, plane)
			}
			return callback(shapeId, plane)
		})
		record.planes(shapeId, planes, answer)
		return answer
	})
	record.finish()
}

// queryBody returns a body for a query.
func queryBody(id BodyId) (*world, *body) {
	w := getWorld(id.world0).mustAllowQueries()
	return w, w.bodyFromId(id)
}

// queryShapesOfBody visits the shapes of a body that the filter accepts.
func (w *world) queryShapesOfBody(b *body, filter *QueryFilter, visit func(s *shape) bool) {
	for shapeId := b.headShapeId; shapeId != nullIndex; {
		s := &w.shapes[shapeId]
		shapeId = s.nextShapeId
		if s.acceptsQuery(filter) && !visit(s) {
			return
		}
	}
}

// castClosest keeps the closest hit of a cast against the shapes of a body.
func (w *world) castClosest(b *body, origin Pos, filter *QueryFilter, maxFraction float32, cast func(s *shape, maxFraction float32) CastOutput) BodyCastResult {
	var result BodyCastResult
	w.queryShapesOfBody(b, filter, func(s *shape) bool {
		output := cast(s, maxFraction)
		if output.Hit && output.Fraction <= maxFraction {
			result = BodyCastResult{CastHit: w.makeCastHit(s, origin, &output), Iterations: output.Iterations, Hit: true}
			maxFraction = output.Fraction
		}
		return true
	})
	return result
}

func mustBeFraction(maxFraction float32) {
	if !isValidNonNegative(maxFraction) {
		panic("box3d: a cast needs a valid maximum fraction")
	}
}

func mustBeBodyTransform(t WorldTransform) {
	if !IsValidTransform(t) {
		panic("box3d: a query of a body needs a valid transform")
	}
}

// CastRay casts a ray against one body as if it had the pose bodyTransform, and
// returns the closest hit. Use [BodyId.GetTransform] for the current pose. The
// ray ends at maxFraction of the translation, typically 1.
func (id BodyId) CastRay(origin Pos, translation Vec3, filter QueryFilter, maxFraction float32, bodyTransform WorldTransform) BodyCastResult {
	mustBePath(origin, translation)
	mustBeFraction(maxFraction)
	mustBeBodyTransform(bodyTransform)
	w, b := queryBody(id)
	transform := relativeTransform(bodyTransform, origin)
	return w.castClosest(b, origin, &filter, maxFraction, func(s *shape, maxFraction float32) CastOutput {
		return s.rayCast(transform, &RayCastInput{Translation: translation, MaxFraction: maxFraction})
	})
}

// CastShape works as [BodyId.CastRay], but it moves a whole shape. The points of
// the proxy are relative to origin. See [ShapeCastInput] for canEncroach.
func (id BodyId) CastShape(origin Pos, proxy *ShapeProxy, translation Vec3, filter QueryFilter, maxFraction float32, canEncroach bool, bodyTransform WorldTransform) BodyCastResult {
	mustBePath(origin, translation)
	mustBeFraction(maxFraction)
	mustBeBodyTransform(bodyTransform)
	proxy.mustBeValid()
	w, b := queryBody(id)
	transform := relativeTransform(bodyTransform, origin)
	return w.castClosest(b, origin, &filter, maxFraction, func(s *shape, maxFraction float32) CastOutput {
		return s.shapeCast(transform, &ShapeCastInput{
			Proxy:       *proxy,
			Translation: translation,
			MaxFraction: maxFraction,
			CanEncroach: canEncroach,
		})
	})
}

// OverlapShape reports whether a proxy overlaps the body, as if the body had
// the pose bodyTransform. The points of the proxy are relative to origin.
func (id BodyId) OverlapShape(origin Pos, proxy *ShapeProxy, filter QueryFilter, bodyTransform WorldTransform) bool {
	mustBePath(origin, Vec3{})
	mustBeBodyTransform(bodyTransform)
	proxy.mustBeValid()
	w, b := queryBody(id)
	transform := relativeTransform(bodyTransform, origin)
	found := false
	w.queryShapesOfBody(b, &filter, func(s *shape) bool {
		found = s.overlaps(transform, proxy)
		return !found
	})
	return found
}

// CollideMover finds the planes between the capsule of a character and the body,
// as if the body had the pose bodyTransform. See [WorldId.CollideMover]. It
// skips the meshes of the body.
func (id BodyId) CollideMover(origin Pos, mover *Capsule, filter QueryFilter, bodyTransform WorldTransform, callback PlaneCallback) {
	mustBeMover(origin, mover)
	mustBeBodyTransform(bodyTransform)
	w, b := queryBody(id)
	transform := relativeTransform(bodyTransform, origin)
	w.queryShapesOfBody(b, &filter, func(s *shape) bool {
		return !s.isConvex() || s.collideMover(transform, mover, func(plane PlaneResult) bool {
			return callback(w.makeShapeId(s), plane)
		})
	})
}

// TimeOfImpactMover finds when the capsule of a character hits a body that also
// moves, from bodyTransform1 to bodyTransform2. The capsule is relative to
// origin. It ignores a shape that overlaps the capsule at the start, and a
// mesh.
func (id BodyId) TimeOfImpactMover(origin Pos, mover *Capsule, moverTranslation Vec3, filter QueryFilter, bodyTransform1, bodyTransform2 WorldTransform) BodyTOIResult {
	mustBePath(origin, moverTranslation)
	mustBeMover(origin, mover)
	mustBeBodyTransform(bodyTransform1)
	mustBeBodyTransform(bodyTransform2)
	w, b := queryBody(id)

	localCenter := w.bodySim(b).localCenter
	points := [2]Vec3{mover.Center1, mover.Center2}
	var buffer [2]Vec3
	input := TOIInput{
		ProxyB: ShapeProxy{Points: points[:], Radius: mover.Radius},
		SweepA: Sweep{
			LocalCenter: localCenter,
			C1:          TransformPoint(relativeTransform(bodyTransform1, origin), localCenter),
			C2:          TransformPoint(relativeTransform(bodyTransform2, origin), localCenter),
			Q1:          bodyTransform1.Q,
			Q2:          bodyTransform2.Q,
		},
		SweepB:      Sweep{C2: moverTranslation, Q1: QuatIdentity(), Q2: QuatIdentity()},
		MaxFraction: 1,
	}
	result := BodyTOIResult{Fraction: 1}
	w.queryShapesOfBody(b, &filter, func(s *shape) bool {
		if !s.isConvex() {
			return true
		}
		input.ProxyA = s.proxy(&buffer)
		output := TimeOfImpact(&input)
		if 0 < output.Fraction && output.Fraction < result.Fraction {
			input.MaxFraction = output.Fraction
			result = BodyTOIResult{
				ShapeId:  w.makeShapeId(s),
				Point:    origin.Add(output.Point),
				Normal:   output.Normal,
				Fraction: output.Fraction,
			}
		}
		return true
	})
	return result
}

// GetClosestPoint returns the point of the body that is closest to target, and
// the distance between them. It ignores the radius of a sphere and of a capsule,
// and it skips a mesh. A body without other shapes returns its position and the
// largest float32.
func (id BodyId) GetClosestPoint(target Pos) (point Pos, distance float32) {
	if !IsValidVec3(target) {
		panic("box3d: GetClosestPoint needs a valid target")
	}
	w, b := queryBody(id)
	transform := w.bodySim(b).transform
	point, distance = transform.P, math.MaxFloat32

	targets := [1]Vec3{target}
	var buffer [2]Vec3
	input := DistanceInput{ProxyA: ShapeProxy{Points: targets[:]}, Transform: transform}
	for shapeId := b.headShapeId; shapeId != nullIndex; shapeId = w.shapes[shapeId].nextShapeId {
		if !w.shapes[shapeId].isConvex() {
			continue
		}
		input.ProxyB = w.shapes[shapeId].proxy(&buffer)
		if output := ShapeDistance(&input, nil, nil); output.Distance < distance {
			point, distance = output.PointB, output.Distance
		}
	}
	return point, distance
}

// RayCast casts a ray against one shape, from origin to origin + translation.
// The point of the result is in the world.
func (id ShapeId) RayCast(origin Pos, translation Vec3) CastOutput {
	mustBePath(origin, translation)
	w, s := readShape(id)
	output := s.rayCast(w.shapeTransform(s, origin), &RayCastInput{Translation: translation, MaxFraction: 1})
	output.Point = origin.Add(output.Point)
	return output
}

// GetClosestPoint returns the point of the shape that is closest to target. The
// shape must be a sphere, a capsule or a hull.
func (id ShapeId) GetClosestPoint(target Pos) Pos {
	if !IsValidVec3(target) {
		panic("box3d: GetClosestPoint needs a valid target")
	}
	w, s := readShape(id)
	if !s.isConvex() {
		panic("box3d: GetClosestPoint needs a sphere, a capsule or a hull")
	}
	transform := w.bodySim(&w.bodies[s.bodyId]).transform
	targets := [1]Vec3{target}
	var buffer [2]Vec3
	output := ShapeDistance(&DistanceInput{
		ProxyA:    s.proxy(&buffer),
		ProxyB:    ShapeProxy{Points: targets[:]},
		Transform: InvMulTransforms(transform, TransformIdentity()),
		UseRadii:  true,
	}, nil, nil)
	return TransformPoint(transform, output.PointA)
}
