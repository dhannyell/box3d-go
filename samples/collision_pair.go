package samples

import (
	"math"
	"strconv"

	b3 "github.com/dhannyell/box3d-go"
)

// distanceKindNames are the shapes of the Shape Distance sample.
var distanceKindNames = [...]string{"point", "segment", "triangle", "box"}

func makeDistanceShape(kind int, radius float32) queryShape {
	switch distanceKindNames[kind] {
	case "point":
		return pointShape(radius)
	case "segment":
		return segmentShape(b3.Vec3{X: -0.5}, b3.Vec3{X: 0.5}, radius)
	case "triangle":
		return triangleShape(b3.Vec3{X: -1.5}, b3.Vec3{X: 1.5}, b3.Vec3{Z: 2})
	default:
		return hullShape(b3.MakeBoxHull(0.125, 0.25, 0.5))
	}
}

const mostSimplexes = 20

type shapeDistance struct {
	Base
	kindA, kindB     int
	radiusA, radiusB float32
	position         b3.Pos
	turn             b3.Vec3 // in degrees, around each axis

	cache     b3.SimplexCache
	simplexes [mostSimplexes]b3.Simplex
	simplex   int

	useCache, showIndices, showSimplex bool

	isDragged    bool
	dragDistance float32
	dragOffset   b3.Vec3
}

// newShapeDistance finds the closest points of two shapes. It can also show the
// steps of the search.
func newShapeDistance(ctx *Context) Sample {
	return &shapeDistance{
		Base:  NewBase(ctx, View{Yaw: -45, Pitch: 20, Radius: 6, Pivot: b3.Vec3{Y: 0.5, Z: 0.5}}),
		kindA: 2, kindB: 3,
		position: b3.Vec3{Y: 1},
	}
}

func (s *shapeDistance) Panel(c Controls) {
	const mostRadius, mostTurn = 0.5, 180
	last := len(distanceKindNames) - 1
	c.IntSlider("A: "+distanceKindNames[s.kindA], &s.kindA, 0, last)
	c.Slider("Radius A", &s.radiusA, 0, mostRadius)
	c.IntSlider("B: "+distanceKindNames[s.kindB], &s.kindB, 0, last)
	c.Slider("Radius B", &s.radiusB, 0, mostRadius)
	c.Slider("Turn X", &s.turn.X, -mostTurn, mostTurn)
	c.Slider("Turn Y", &s.turn.Y, -mostTurn, mostTurn)
	c.Slider("Turn Z", &s.turn.Z, -mostTurn, mostTurn)
	c.Checkbox("Show indices", &s.showIndices)
	c.Checkbox("Use cache", &s.useCache)
	c.Checkbox("Show simplex", &s.showSimplex)
	if s.showSimplex {
		c.IntSlider("Simplex", &s.simplex, 0, mostSimplexes-1)
	}
}

func (s *shapeDistance) poseB() b3.WorldTransform {
	x := b3.MakeQuatFromAxisAngle(b3.Vec3AxisX(), s.turn.X*degToRad)
	y := b3.MakeQuatFromAxisAngle(b3.Vec3AxisY(), s.turn.Y*degToRad)
	z := b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), s.turn.Z*degToRad)
	return b3.WorldTransform{P: s.position, Q: b3.MulQuat(z, b3.MulQuat(y, x))}
}

// Grab takes shape B when the cursor is near it. The distance from the pick ray
// to the shape is one more use of the same function.
func (s *shapeDistance) Grab(x, y float32) bool {
	const reach, near = 20, 0.1
	origin, translation := s.Context.Camera.PickRay(x, y)
	direction := translation.Normalize()
	pose, shape := s.poseB(), makeDistanceShape(s.kindB, s.radiusB)
	pose.P = pose.P.Sub(origin)
	output := b3.ShapeDistance(&b3.DistanceInput{
		ProxyA:    b3.ShapeProxy{Points: []b3.Vec3{{}, direction.Mul(reach)}},
		ProxyB:    shape.ShapeProxy,
		Transform: pose,
		UseRadii:  true,
	}, &b3.SimplexCache{}, nil)
	if output.Distance > near {
		return s.Base.Grab(x, y)
	}
	s.isDragged, s.dragDistance = true, output.PointA.Len()
	s.dragOffset = pose.P.Sub(direction.Mul(s.dragDistance))
	return true
}

func (s *shapeDistance) Drag(x, y float32) {
	if !s.isDragged {
		s.Base.Drag(x, y)
		return
	}
	origin, translation := s.Context.Camera.PickRay(x, y)
	s.position = origin.Add(translation.Normalize().Mul(s.dragDistance)).Add(s.dragOffset)
}

func (s *shapeDistance) Release() {
	s.isDragged = false
	s.Base.Release()
}

func (s *shapeDistance) Render() {
	s.Base.Render()
	shapeA, shapeB := makeDistanceShape(s.kindA, s.radiusA), makeDistanceShape(s.kindB, s.radiusB)
	pose := s.poseB()
	if !s.useCache {
		s.cache = b3.SimplexCache{}
	}
	// Shape A is at the origin, so the results are already in world space.
	output := b3.ShapeDistance(&b3.DistanceInput{
		ProxyA: shapeA.ShapeProxy, ProxyB: shapeB.ShapeProxy, Transform: pose, UseRadii: true,
	}, &s.cache, s.simplexes[:])
	s.drawShape(&shapeA, poseAt(b3.Vec3{}), b3.ColorCyan)
	s.drawShape(&shapeB, pose, b3.ColorBisque)
	s.Print("drag shape B to move it")
	s.Print("distance: %.3f, iterations: %d", output.Distance, output.Iterations)
	if s.showSimplex && output.SimplexCount > 0 {
		s.simplex = min(s.simplex, output.SimplexCount-1)
		s.Print("simplex %d of %d", s.simplex+1, output.SimplexCount)
		s.drawSimplex(&s.simplexes[s.simplex])
	} else {
		s.DrawLine(output.PointA, output.PointB, b3.ColorWhite)
		s.DrawPoint(output.PointA, b3.ColorLightGreen)
		s.DrawPoint(output.PointB, b3.ColorLightBlue)
	}
	if s.showIndices {
		s.drawIndices(&shapeA, poseAt(b3.Vec3{}))
		s.drawIndices(&shapeB, pose)
	}
}

// drawSimplex draws the points of both shapes that one step of the search uses.
func (s *shapeDistance) drawSimplex(simplex *b3.Simplex) {
	colors := [...]b3.HexColor{b3.ColorRed, b3.ColorGreen, b3.ColorBlue, b3.ColorYellow}
	for i, vertex := range simplex.Vertices[:simplex.Count] {
		s.DrawPoint(vertex.WA, colors[i])
		s.DrawPoint(vertex.WB, colors[i])
		s.DrawLine(vertex.WA, vertex.WB, colors[i])
	}
}

func (s *shapeDistance) drawIndices(shape *queryShape, pose b3.WorldTransform) {
	for i, point := range shape.Points {
		s.DrawText(b3.TransformPoint(pose, point), strconv.Itoa(i), b3.ColorWhite)
	}
}

type timeOfImpact struct {
	Base
	triangle queryShape
	sweep    b3.Sweep
	isBox    bool
	time     float32
}

// newTimeOfImpact moves a thin shape through a triangle. The function finds the
// first time when they touch, and continuous collision uses it.
func newTimeOfImpact(ctx *Context) Sample {
	s := &timeOfImpact{
		Base:     NewBase(ctx, View{Yaw: -60, Pitch: 10, Radius: 1.5, Pivot: b3.Vec3{X: -4.1, Y: 0.05, Z: -7.8}}),
		triangle: triangleShape(b3.Vec3{X: -4, Z: -4}, b3.Vec3{X: -4, Z: -8}, b3.Vec3{X: -8, Z: -8}),
		sweep: b3.Sweep{
			C1: b3.Vec3{X: -4.06512070, Y: 0.4, Z: -7.87591267},
			C2: b3.Vec3{X: -4.15895557, Y: 0.0356027633, Z: -7.69682646},
			Q1: b3.Quat{V: b3.Vec3{X: -0.860495985, Y: -0.272824734, Z: 0.0724888667}, S: 0.424097389},
			Q2: b3.Quat{V: b3.Vec3{X: -0.604184389, Y: -0.424355596, Z: 0.0457959622}, S: 0.672894001},
		},
		time: 0.5,
	}
	// The function needs no world. This body only shows the triangle.
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	mesh := mustMesh(b3.CreateMesh(&b3.MeshDef{Vertices: s.triangle.Points, Indices: []int32{0, 1, 2}}))
	b3.CreateMeshShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, mesh, b3.Vec3{X: 1, Y: 1, Z: 1})
	return s
}

func (s *timeOfImpact) Panel(c Controls) {
	c.Checkbox("Box", &s.isBox)
	c.Slider("Time", &s.time, 0, 1)
}

func (s *timeOfImpact) Render() {
	s.Base.Render()
	shape := segmentShape(b3.Vec3{Y: -0.2}, b3.Vec3{Y: 0.2}, 0.02)
	if s.isBox {
		shape = hullShape(b3.MakeBoxHull(0.02, 0.2, 0.04))
	}
	output := b3.TimeOfImpact(&b3.TOIInput{
		ProxyA: s.triangle.ShapeProxy, ProxyB: shape.ShapeProxy,
		SweepA: b3.Sweep{Q1: b3.QuatIdentity(), Q2: b3.QuatIdentity()}, SweepB: s.sweep,
		MaxFraction: 1,
	})
	start, end := b3.GetSweepTransform(&s.sweep, 0), b3.GetSweepTransform(&s.sweep, 1)
	_, angle := b3.GetAxisAngle(b3.InvMulQuat(start.Q, end.Q))
	s.drawShape(&s.triangle, poseAt(b3.Vec3{}), b3.ColorCyan)
	s.drawShape(&shape, start, b3.ColorGreen)
	s.drawShape(&shape, end, b3.ColorGray)
	s.drawShape(&shape, b3.GetSweepTransform(&s.sweep, s.time), b3.ColorWhite)
	s.Print("green: start, gray: end, red: first touch, white: the Time slider")
	s.Print("the shape turns %.0f degrees", angle*180/math.Pi)
	switch output.State {
	case b3.TOIStateHit:
		s.Print("hit at time %.3f", output.Fraction)
		s.drawShape(&shape, b3.GetSweepTransform(&s.sweep, output.Fraction), b3.ColorRed)
		s.DrawPoint(output.Point, b3.ColorYellow)
	case b3.TOIStateOverlapped:
		s.Print("the shapes overlap at the start")
	case b3.TOIStateSeparated:
		s.Print("the shapes do not touch")
	default:
		s.Print("the search found no answer")
	}
}
