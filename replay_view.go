package b3

import "fmt"

// RecordingInfo describes a recording, for a viewer.
type RecordingInfo struct {
	// TimeStep and SubStepCount are the arguments of the first step.
	TimeStep     float32
	SubStepCount int

	// Bounds contains the shapes in all the frames. It is empty for a recording
	// without a step.
	Bounds AABB
}

// Info describes the recording.
func (p *Player) Info() RecordingInfo { return p.info }

// Bodies returns the bodies in the order of their creation. A destroyed body
// leaves a null id, so an index always means the same body. The slice is valid
// until the player moves.
func (p *Player) Bodies() []BodyId { return p.bodies }

// findBodies lists the bodies of the snapshot.
func (p *Player) findBodies() {
	w := getWorldFromId(p.worldId)
	p.bodies = p.bodies[:0]
	for i := range w.bodies {
		if w.bodies[i].id != nullIndex {
			p.bodies = append(p.bodies, w.makeBodyId(&w.bodies[i]))
		}
	}
}

// SetDebugShapeCallbacks sets the callbacks of the world of the player, see
// [WorldDef]. The debug shapes that exist go to the old callback.
func (p *Player) SetDebugShapeCallbacks(create func(shapeId ShapeId) any, destroy func(userShape any)) {
	w := getWorldFromId(p.worldId)
	for i := range w.shapes {
		w.destroyUserShape(&w.shapes[i])
	}
	w.createDebugShape, w.destroyDebugShape = create, destroy
}

// QueryKind is the function that made a [RecordedQuery].
type QueryKind int

const (
	QueryOverlapAABB QueryKind = iota
	QueryOverlapShape
	QueryCastRay
	QueryCastShape
	QueryCastRayClosest
	QueryCastMover
	QueryCollideMover
)

// RecordedQuery is a query of the recorded application, with its results.
type RecordedQuery struct {
	Kind QueryKind

	// Filter has the id and the name of the query, if the application set them.
	Filter QueryFilter

	// Bounds contains the whole query. For a cast, this includes the path.
	Bounds AABB

	// Origin is zero for [QueryOverlapAABB].
	Origin Pos

	// Translation is the path of a cast.
	Translation Vec3

	// Proxy is the shape of [QueryOverlapShape] and [QueryCastShape].
	Proxy ShapeProxy

	// Mover is the capsule of [QueryCastMover] and [QueryCollideMover].
	Mover Capsule

	// Fraction is the result of [QueryCastMover]. This query has no hits.
	Fraction float32

	// Hits has the results in the order of the search. A hit of an overlap has
	// only the shape. A hit of [QueryCollideMover] is one plane, without a
	// fraction.
	Hits []CastHit
}

// Queries returns the queries that the application made before the step of this
// frame. At the end of the recording, it returns the ones after the last step.
// The slice is valid until the player moves.
func (p *Player) Queries() []RecordedQuery { return p.queries }

// keepQuery adds a query to the current frame.
func (p *Player) keepQuery(q RecordedQuery) {
	if tag, found := p.tags[p.queryKey]; found {
		q.Filter.Id, q.Filter.Name = tag.id, tag.name
	}
	p.queryKey = 0
	if q.Kind != QueryOverlapAABB {
		q.Bounds = q.sweptBounds()
	}
	p.queries = append(p.queries, q)
}

func (q *RecordedQuery) sweptBounds() AABB {
	// A ray is one point.
	points, radius := []Vec3{{}}, float32(0)
	switch q.Kind {
	case QueryOverlapShape, QueryCastShape:
		if len(q.Proxy.Points) > 0 {
			points, radius = q.Proxy.Points, q.Proxy.Radius
		}
	case QueryCastMover, QueryCollideMover:
		points, radius = []Vec3{q.Mover.Center1, q.Mover.Center2}, q.Mover.Radius
	default:
	}
	end := q.Origin.Add(q.Translation)
	swept := make([]Vec3, 0, 2*len(points))
	for _, point := range points {
		swept = append(swept, q.Origin.Add(point), end.Add(point))
	}
	return MakeAABB(swept, radius)
}

// overlapHits is for the queries that find only shapes.
func overlapHits(shapeIds []ShapeId) []CastHit {
	hits := make([]CastHit, len(shapeIds))
	for i, shapeId := range shapeIds {
		hits[i].ShapeId = shapeId
	}
	return hits
}

// DrawQueries draws the queries of this frame. Call it after [WorldId.Draw].
// The query at the selected index gets its own color and a label. Use -1 to
// select none.
func (p *Player) DrawQueries(draw *DebugDraw, selected int) {
	for i := range p.queries {
		p.queries[i].Draw(draw, i == selected)
	}
}

// The sizes of the points are in pixels, and the length of a normal in meters.
const (
	hitPointSize    = 4
	proxyPointSize  = 6
	singlePointSize = 10
	hitNormalLength = 0.2
)

// Draw draws the query with its hits. A selected query gets its own color and
// a label.
func (q *RecordedQuery) Draw(draw *DebugDraw, selected bool) {
	d := drawer{DebugDraw: *draw}
	d.fill()
	color := func(normal HexColor) HexColor {
		if selected {
			return ColorPlum
		}
		return normal
	}

	switch q.Kind {
	case QueryOverlapAABB:
		d.DrawAABB(q.Bounds, color(ColorLimeGreen))
		d.hitBounds(q.Hits, color(ColorMagenta))
	case QueryOverlapShape:
		d.proxy(q.Origin, &q.Proxy, color(ColorLimeGreen))
		d.hitBounds(q.Hits, color(ColorMagenta))
	case QueryCastRay, QueryCastRayClosest:
		d.DrawSegment(q.Origin, q.Origin.Add(q.Translation), color(ColorYellow))
		for i := range q.Hits {
			d.DrawPoint(q.Hits[i].Point, hitPointSize, color(ColorYellow))
			d.hitNormal(&q.Hits[i], color(ColorYellowGreen))
		}
	case QueryCastShape:
		d.DrawSegment(q.Origin, q.Origin.Add(q.Translation), color(ColorSkyBlue))
		d.proxy(q.Origin, &q.Proxy, color(ColorLightGreen))
		for i := range q.Hits {
			hit := &q.Hits[i]
			d.DrawPoint(hit.Point, hitPointSize, color(ColorSkyBlue))
			d.hitNormal(hit, color(ColorLightSkyBlue))
			d.proxy(q.Origin.Add(q.Translation.Mul(hit.Fraction)), &q.Proxy, color(ColorSkyBlue))
		}
	case QueryCastMover:
		d.mover(q.Origin, &q.Mover, color(ColorLightSkyBlue), 0.6)
		if q.Fraction > 0.01 {
			d.mover(q.Origin.Add(q.Translation.Mul(q.Fraction)), &q.Mover, ColorLightSkyBlue, 0.3)
		}
	case QueryCollideMover:
		d.mover(q.Origin, &q.Mover, color(ColorTan), 0.6)
		for i := range q.Hits {
			d.hitNormal(&q.Hits[i], color(ColorOrange))
		}
	default:
	}

	if selected && (q.Filter.Id != 0 || q.Filter.Name != "") {
		d.DrawString(q.labelPosition(), q.label(), ColorWhite)
	}
}

func (q *RecordedQuery) label() string {
	switch {
	case q.Filter.Name == "":
		return fmt.Sprintf("#%d", q.Filter.Id)
	case q.Filter.Id == 0:
		return q.Filter.Name
	default:
		return fmt.Sprintf("%s (%d)", q.Filter.Name, q.Filter.Id)
	}
}

func (q *RecordedQuery) labelPosition() Pos {
	switch q.Kind {
	case QueryOverlapAABB:
		return AABBCenter(q.Bounds)
	case QueryCastMover, QueryCollideMover:
		// This is above the end of a mover that stands.
		up := q.Mover.Center2.Sub(q.Mover.Center1).Normalize()
		return q.Origin.Add(q.Mover.Center2).Add(up.Mul(float32(1.25 * q.Mover.Radius)))
	default:
		return q.Origin
	}
}

func (d *drawer) hitNormal(hit *CastHit, color HexColor) {
	d.DrawSegment(hit.Point, hit.Point.Add(hit.Normal.Mul(hitNormalLength)), color)
}

// hitBounds skips a shape that does not exist any more.
func (d *drawer) hitBounds(hits []CastHit, color HexColor) {
	for i := range hits {
		if hits[i].ShapeId.IsValid() {
			d.DrawAABB(hits[i].ShapeId.GetAABB(), color)
		}
	}
}

func (d *drawer) mover(origin Pos, mover *Capsule, color HexColor, alpha float32) {
	d.DrawCapsule(origin.Add(mover.Center1), origin.Add(mover.Center2), mover.Radius, color, alpha)
}

// proxy shows only the points of a shape that is not a sphere or a capsule.
func (d *drawer) proxy(origin Pos, proxy *ShapeProxy, color HexColor) {
	points := proxy.Points
	switch {
	case len(points) == 1 && proxy.Radius > 0:
		d.DrawSphere(origin.Add(points[0]), proxy.Radius, color, 0.5)
	case len(points) == 1:
		d.DrawPoint(origin.Add(points[0]), singlePointSize, color)
	case len(points) == 2 && proxy.Radius > 0:
		d.DrawCapsule(origin.Add(points[0]), origin.Add(points[1]), proxy.Radius, color, 0.5)
	default:
		for _, point := range points {
			d.DrawPoint(origin.Add(point), proxyPointSize, color)
		}
	}
}
