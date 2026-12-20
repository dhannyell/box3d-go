package b3

import "math"

// A cluster of triangles can have hundreds of points. This file keeps the four
// that hold the shape best: the two with the largest distance, the one that
// makes the largest triangle with them, and the one that adds the most to it.

const (
	cullTolerance   = 0.25 * LinearSlop
	cullToleranceSq = cullTolerance * cullTolerance

	// cullFilterThreshold is the number of points from which it is faster to
	// remove the inner ones first.
	cullFilterThreshold = 64

	// cullSweepThreshold is the number of points from which the search of the
	// two farthest ones only approximates.
	cullSweepThreshold = 256
)

// cullPoint is a contact point in the plane of the contact.
type cullPoint struct {
	p          Vec2
	separation float32

	// index is the place of the point in the cluster.
	index int
}

// cullCandidate is the best point of a search so far.
type cullCandidate struct {
	index      int
	score      float32
	separation float32
}

func newCullCandidate() cullCandidate {
	return cullCandidate{index: nullIndex, separation: math.MaxFloat32}
}

// offer takes a point with a higher score. The deeper point wins a tie, which
// keeps the choice stable from one step to the next.
func (c *cullCandidate) offer(index int, score, separation, tolerance float32) bool {
	if score < c.score-tolerance ||
		(!(score > c.score+tolerance) && !(separation < c.separation-LinearSlop)) {
		return false
	}
	*c = cullCandidate{index: index, score: score, separation: separation}
	return true
}

// findFarthest returns the point that is the farthest from another one.
func findFarthest(points []cullPoint, from int) int {
	best := newCullCandidate()
	for i := range points {
		if i != from {
			best.offer(i, distanceSquared2(points[from].p, points[i].p), points[i].separation, cullToleranceSq)
		}
	}
	return best.index
}

// findFarthestPair returns the two points with the largest distance and that
// distance, squared. With sweep, the pair is only almost the best one.
func findFarthestPair(points []cullPoint, sweep bool) (first, second int, score float32) {
	if sweep {
		// The direction is arbitrary.
		axis := Vec2{X: 0.92106099, Y: 0.38941834}
		start := cullCandidate{score: dot2(axis, points[0].p), separation: points[0].separation}
		for i := range points[1:] {
			p := &points[i+1]
			start.offer(i+1, dot2(axis, p.p), p.separation, cullTolerance)
		}
		first = findFarthest(points, start.index)
		second = findFarthest(points, first)
		return first, second, distanceSquared2(points[first].p, points[second].p)
	}

	best := newCullCandidate()
	for i := range points {
		for j := i + 1; j < len(points); j++ {
			distanceSq := distanceSquared2(points[i].p, points[j].p)
			if best.offer(j, distanceSq, points[i].separation+points[j].separation, cullToleranceSq) {
				first = i
			}
		}
	}
	return first, best.index, best.score
}

// cullPoints moves the best points to the front, and returns how many there
// are.
func cullPoints(points []cullPoint, sweep bool) int {
	if len(points) <= 1 {
		return len(points)
	}

	index1, index2, distanceSq := findFarthestPair(points, sweep)
	if distanceSq < cullToleranceSq {
		// The points are all in one place, so keep the deepest.
		deepest := 0
		for i := range points {
			if points[i].separation < points[deepest].separation {
				deepest = i
			}
		}
		points[0] = points[deepest]
		return 1
	}
	a, b := points[index1].p, points[index2].p
	kept := [MaxManifoldPoints]cullPoint{points[index1], points[index2]}

	// The area is zero when all the points are on one line.
	third := newCullCandidate()
	var signedArea float32
	for i := range points {
		if i == index1 || i == index2 {
			continue
		}
		area := cross2(sub2(b, a), sub2(points[i].p, a))
		if third.offer(i, AbsFloat(area), points[i].separation, cullToleranceSq) {
			signedArea = area
		}
	}
	if third.index == nullIndex {
		return copy(points, kept[:2])
	}
	kept[2] = points[third.index]

	// A counter-clockwise triangle has a positive area outside of each side.
	c := kept[2].p
	if signedArea < 0 {
		b, c = c, b
	}
	fourth := newCullCandidate()
	for i := range points {
		if i == index1 || i == index2 || i == third.index {
			continue
		}
		p := points[i].p
		area1 := cross2(sub2(p, a), sub2(b, a))
		area2 := cross2(sub2(p, b), sub2(c, b))
		area3 := cross2(sub2(p, c), sub2(a, c))
		fourth.offer(i, MaxFloat(area1, MaxFloat(area2, area3)), points[i].separation, cullToleranceSq)
	}
	if fourth.index == nullIndex {
		return copy(points, kept[:3])
	}
	kept[3] = points[fourth.index]
	return copy(points, kept[:])
}

// dropInteriorPoints removes the points inside an octagon of the outer ones. It
// keeps the order of the others.
func dropInteriorPoints(points []cullPoint) []cullPoint {
	const margin = cullTolerance
	offsets := func(p Vec2) [8]float32 {
		return [8]float32{p.X, p.X + p.Y, p.Y, p.Y - p.X, -p.X, -p.X - p.Y, -p.Y, p.X - p.Y}
	}
	var extremes [8]int
	best := offsets(points[0].p)
	for i := range points {
		for k, offset := range offsets(points[i].p) {
			if offset > best[k] {
				best[k] = offset
				extremes[k] = i
			}
		}
	}

	type side struct {
		normal Vec2
		offset float32
	}
	var buffer [8]side
	sides := buffer[:0]
	for k, index := range extremes {
		a, b := points[index].p, points[extremes[(k+1)&7]].p
		normal := Vec2{X: a.Y - b.Y, Y: b.X - a.X}
		if length := length2(normal); length != 0 {
			sides = append(sides, side{normal: normal, offset: dot2(normal, a) + float32(margin*length)})
		}
	}
	if len(sides) < 3 {
		return points
	}

	kept := points[:0]
	for _, p := range points {
		for _, s := range sides {
			if dot2(s.normal, p.p) <= s.offset {
				kept = append(kept, p)
				break
			}
		}
	}
	return kept
}

// keepDeepest puts the deepest point in the place of another one, when none of
// the kept points is close to the surface.
func keepDeepest(kept []cullPoint, all []cullPoint) {
	deepest := all[0]
	for _, p := range all {
		if p.separation < deepest.separation {
			deepest = p
		}
	}
	separation := float32(math.MaxFloat32)
	for _, p := range kept {
		if p.index == deepest.index {
			return
		}
		separation = MinFloat(separation, p.separation)
	}
	if deepest.separation <= 0 || deepest.separation >= separation-LinearSlop {
		return
	}

	// Keep the largest triangle that is possible with the new point.
	bestIndex, bestArea := 0, float32(-1)
	for candidate := range kept {
		var ring [MaxManifoldPoints]Vec2
		for i, p := range kept {
			ring[i] = p.p
		}
		ring[candidate] = deepest.p

		var area float32
		for i := range kept {
			for j := i + 1; j < len(kept); j++ {
				for k := j + 1; k < len(kept); k++ {
					area = MaxFloat(area, AbsFloat(cross2(sub2(ring[j], ring[i]), sub2(ring[k], ring[i]))))
				}
			}
		}
		if area > bestArea {
			bestIndex, bestArea = candidate, area
		}
	}
	kept[bestIndex] = deepest
}

// reducePoints moves the best points of a cluster to the front, and returns
// them.
func (s *meshScratch) reducePoints(points []meshPoint, normal Vec3) []meshPoint {
	if len(points) <= 1 {
		return points
	}

	u := Perp(normal)
	v := Cross(normal, u)
	s.cull = s.cull[:0]
	for i := range points {
		d := points[i].Point.Sub(points[0].Point)
		s.cull = append(s.cull, cullPoint{p: Vec2{X: d.Dot(u), Y: d.Dot(v)}, separation: points[i].Separation, index: i})
	}

	// The search changes the points, and keepDeepest needs all of them.
	count := len(s.cull)
	s.cull = append(s.cull, s.cull...)
	all, candidates := s.cull[:count], s.cull[count:]
	if count > cullFilterThreshold {
		candidates = dropInteriorPoints(candidates)
	}
	kept := candidates[:cullPoints(candidates, len(candidates) > cullSweepThreshold)]
	keepDeepest(kept, all)

	var result [MaxManifoldPoints]meshPoint
	for i, p := range kept {
		result[i] = points[p.index]
	}
	return points[:copy(points, result[:len(kept)])]
}
