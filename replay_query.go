package b3

// queryAnswers holds the recorded results of a query. The replay makes the query
// again. Each hit must be the recorded one, and gets the recorded answer.
type queryAnswers[Hit comparable, Answer any] struct {
	player  *Player
	hits    []Hit
	answers []Answer
	next    int

	// stop ends a query that already differs.
	stop Answer
}

func (q *queryAnswers[Hit, Answer]) add(hit Hit, answer Answer) {
	q.hits = append(q.hits, hit)
	q.answers = append(q.answers, answer)
}

func (q *queryAnswers[Hit, Answer]) answer(hit Hit) Answer {
	if q.next == len(q.hits) || q.hits[q.next] != hit {
		q.player.divergeQuery()
		return q.stop
	}
	q.next++
	return q.answers[q.next-1]
}

// finish finds the hits that the replay does not have.
func (q *queryAnswers[Hit, Answer]) finish() {
	if q.next != len(q.hits) {
		q.player.divergeQuery()
	}
}

// The smallest size of a hit with its answer.
const (
	overlapSize = 8 + 1
	castHitSize = 8 + 12 + 12 + 4 + 8 + 4 + 4 + 4
	planeSize   = 12 + 4 + 12 + 4 + 4 + 4
	planesSize  = 8 + 4 + 1
)

// readAnswers reads the hits and what follows them. Both the hits and the answers
// have one record type.
func readAnswers[Hit comparable, Answer any](p *Player, size int, end ...any) *queryAnswers[Hit, Answer] {
	q := &queryAnswers[Hit, Answer]{player: p}
	for range p.values.count(0, size) {
		var hit Hit
		var answer Answer
		p.values.values(&hit, &answer)
		q.add(hit, answer)
	}
	p.read(end...)
	return q
}

// The search order of the trees is part of the state, so the hits come in the
// recorded order. The work of the search is only information.

func (p *Player) queryOverlapAABB() {
	var aabb AABB
	var filter QueryFilter
	var stats TreeStats
	p.values.values(&p.worldId, &aabb, &filter)
	q := readAnswers[ShapeId, bool](p, overlapSize, &stats)
	p.worldId.OverlapAABB(aabb, filter, q.answer)
	q.finish()
	p.keepQuery(RecordedQuery{Kind: QueryOverlapAABB, Filter: filter, Bounds: aabb, Hits: overlapHits(q.hits)})
}

func (p *Player) queryOverlapShape() {
	var origin Pos
	var proxy ShapeProxy
	var filter QueryFilter
	var stats TreeStats
	p.values.values(&p.worldId, &origin, &proxy, &filter)
	q := readAnswers[ShapeId, bool](p, overlapSize, &stats)
	p.worldId.OverlapShape(origin, &proxy, filter, q.answer)
	q.finish()
	p.keepQuery(RecordedQuery{Kind: QueryOverlapShape, Filter: filter, Origin: origin, Proxy: proxy, Hits: overlapHits(q.hits)})
}

func (p *Player) queryCastRay() {
	var origin Pos
	var translation Vec3
	var filter QueryFilter
	var stats TreeStats
	p.values.values(&p.worldId, &origin, &translation, &filter)
	q := readAnswers[CastHit, float32](p, castHitSize, &stats)
	p.worldId.CastRay(origin, translation, filter, q.answer)
	q.finish()
	p.keepQuery(RecordedQuery{Kind: QueryCastRay, Filter: filter, Origin: origin, Translation: translation, Hits: q.hits})
}

func (p *Player) queryCastRayClosest() {
	var origin Pos
	var translation Vec3
	var filter QueryFilter
	var want RayResult
	p.read(&p.worldId, &origin, &translation, &filter,
		&want.ShapeId, &want.Point, &want.Normal, &want.UserMaterialId, &want.Fraction,
		&want.TriangleIndex, &want.ChildIndex, &want.Hit)
	got := p.worldId.CastRayClosest(origin, translation, filter)
	if got.Hit != want.Hit || got.CastHit != want.CastHit {
		p.divergeQuery()
	}
	var hits []CastHit
	if want.Hit {
		hits = []CastHit{want.CastHit}
	}
	p.keepQuery(RecordedQuery{Kind: QueryCastRayClosest, Filter: filter, Origin: origin, Translation: translation, Hits: hits})
}

func (p *Player) queryCastShape() {
	var origin Pos
	var proxy ShapeProxy
	var translation Vec3
	var filter QueryFilter
	var stats TreeStats
	p.values.values(&p.worldId, &origin, &proxy, &translation, &filter)
	q := readAnswers[CastHit, float32](p, castHitSize, &stats)
	p.worldId.CastShape(origin, &proxy, translation, filter, q.answer)
	q.finish()
	p.keepQuery(RecordedQuery{Kind: QueryCastShape, Filter: filter, Origin: origin, Proxy: proxy, Translation: translation, Hits: q.hits})
}

func (p *Player) queryCastMover() {
	var origin Pos
	var mover Capsule
	var translation Vec3
	var filter QueryFilter
	var want float32
	p.values.values(&p.worldId, &origin, &mover, &translation, &filter)
	q := readAnswers[ShapeId, bool](p, overlapSize, &want)
	if p.worldId.CastMover(origin, &mover, translation, filter, q.answer) != want {
		p.divergeQuery()
	}
	q.finish()
	p.keepQuery(RecordedQuery{Kind: QueryCastMover, Filter: filter, Origin: origin, Mover: mover, Translation: translation, Fraction: want})
}

type shapePlane struct {
	shapeId ShapeId
	plane   PlaneResult
}

func (p *Player) queryCollideMover() {
	var origin Pos
	var mover Capsule
	var filter QueryFilter
	p.values.values(&p.worldId, &origin, &mover, &filter)
	q := &queryAnswers[shapePlane, bool]{player: p}
	for range p.values.count(0, planesSize) {
		var hit shapePlane
		p.values.values(&hit.shapeId)
		planeCount := p.values.count(0, planeSize)
		for range planeCount {
			p.values.values(&hit.plane)
			q.add(hit, true)
		}
		var answer bool
		p.values.values(&answer)
		// Only the last plane of a shape can end the search.
		if planeCount > 0 {
			q.answers[len(q.answers)-1] = answer
		}
	}
	p.read()
	p.worldId.CollideMover(origin, &mover, filter, func(shapeId ShapeId, plane PlaneResult) bool {
		return q.answer(shapePlane{shapeId, plane})
	})
	q.finish()
	hits := make([]CastHit, len(q.hits))
	for i, hit := range q.hits {
		hits[i] = CastHit{
			ShapeId:       hit.shapeId,
			Point:         origin.Add(hit.plane.Point),
			Normal:        hit.plane.Plane.Normal,
			TriangleIndex: hit.plane.TriangleIndex,
			ChildIndex:    hit.plane.ChildIndex,
		}
	}
	p.keepQuery(RecordedQuery{Kind: QueryCollideMover, Filter: filter, Origin: origin, Mover: mover, Hits: hits})
}
