package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

type rayCurtain struct {
	Base
	z, speed float32
}

// newRayCurtain moves a row of rays over four turning shapes.
func newRayCurtain(ctx *Context) Sample {
	const speed = 0.015
	s := &rayCurtain{
		Base: NewBase(ctx, View{Yaw: 45, Pitch: 30, Radius: 20, Pivot: b3.Vec3{Y: 3}}),
		z:    2, speed: -speed,
	}
	bodyDef := b3.DefaultBodyDef()
	bodyDef.Type, bodyDef.Position = b3.KinematicBody, b3.Vec3{Y: 3}
	bodyDef.AngularVelocity = b3.Vec3{X: 0.8, Y: 0.4, Z: 0.8}
	s.addTargets(bodyDef, 4, b3.Vec3{X: 1, Y: 1, Z: 1})
	return s
}

func (s *rayCurtain) Step() {
	const farthest = 2
	s.Base.Step()
	if s.z > farthest && s.speed > 0 || s.z < -farthest && s.speed < 0 {
		s.speed = -s.speed
	}
	s.z += s.speed
}

func (s *rayCurtain) Render() {
	const (
		rays    = 161
		spacing = 0.1
		top     = 8
	)
	s.Base.Render()
	for i := range rays {
		origin := b3.Vec3{X: spacing * float32(i-rays/2), Y: top, Z: s.z}
		translation := b3.Vec3{Y: -top}
		result := s.World.CastRayClosest(origin, translation, b3.DefaultQueryFilter())
		end := origin.Add(translation)
		if result.Hit {
			const normalLength = 0.5
			end = result.Point
			s.DrawLine(end, end.Add(result.Normal.Mul(normalLength)), b3.ColorGreen)
		}
		s.DrawLine(origin, end, b3.ColorYellow)
	}
	s.Print("a yellow ray stops at the first shape, and a green line shows the normal")
}

type meshScaleCast struct {
	Base
	mesh         *b3.MeshData
	shape        b3.ShapeId
	scale        b3.Vec3
	start        b3.Pos
	isSphereCast bool
}

// newMeshScaleCast casts against a box mesh with a scale for each axis. A
// negative scale mirrors the mesh, and the queries still hit its front.
func newMeshScaleCast(ctx *Context) Sample {
	const halfWidth = 0.5
	s := &meshScaleCast{
		Base:  NewBase(ctx, View{Yaw: 45, Pitch: 30, Radius: 8}),
		mesh:  mustMesh(b3.CreateBoxMesh(b3.Vec3{}, b3.Vec3{X: halfWidth, Y: halfWidth, Z: halfWidth}, true)),
		scale: b3.Vec3{X: 1, Y: 1, Z: 1},
		start: b3.Vec3{X: -2}, isSphereCast: true,
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	s.shape = b3.CreateMeshShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, s.mesh, s.scale)
	return s
}

func (s *meshScaleCast) Panel(c Controls) {
	const limit = 2
	x := c.Slider("Scale X", &s.scale.X, -limit, limit)
	y := c.Slider("Scale Y", &s.scale.Y, -limit, limit)
	z := c.Slider("Scale Z", &s.scale.Z, -limit, limit)
	if x || y || z {
		s.shape.SetMesh(s.mesh, b3.Vec3{X: awayFromZero(s.scale.X), Y: awayFromZero(s.scale.Y), Z: awayFromZero(s.scale.Z)})
	}
	c.Slider("Start Y", &s.start.Y, -limit, limit)
	c.Slider("Start Z", &s.start.Z, -limit, limit)
	c.Checkbox("Sphere cast", &s.isSphereCast)
}

func (s *meshScaleCast) Render() {
	s.Base.Render()
	translation := b3.Vec3{X: 4}
	s.DrawLine(s.start, s.start.Add(translation), b3.ColorWhite)
	if s.isSphereCast {
		sphere := pointShape(0.25)
		s.castAndDraw(&sphere, s.start, translation, false)
		return
	}
	s.DrawPoint(s.start, b3.ColorGreen)
	s.DrawPoint(s.start.Add(translation), b3.ColorGray)
	if result := s.World.CastRayClosest(s.start, translation, b3.DefaultQueryFilter()); result.Hit {
		s.drawHit(result.Point, result.Normal)
	}
}

type shapeCastRows struct {
	Base
	start          b3.Vec3
	initialOverlap bool
}

const (
	targetRows       = 3
	firstTargetRowY  = 3
	targetRowSpacing = 2
)

// queryRows are the shapes that go against each row of targets.
func queryRows() [targetRows]queryShape {
	const boxHalfWidth = 0.3
	quarter := func(axis b3.Vec3) b3.Quat { return b3.MakeQuatFromAxisAngle(axis, math.Pi/4) }
	turned := b3.MulQuat(quarter(b3.Vec3AxisX()), b3.MulQuat(quarter(b3.Vec3AxisY()), quarter(b3.Vec3AxisZ())))
	return [targetRows]queryShape{
		pointShape(0.3),
		segmentShape(b3.Vec3{X: -0.2, Y: -0.2, Z: -0.2}, b3.Vec3{X: 0.2, Y: 0.2, Z: 0.2}, 0.2),
		hullShape(b3.MakeTransformedBoxHull(boxHalfWidth, boxHalfWidth, boxHalfWidth, b3.Transform{Q: turned})),
	}
}

// newShapeCastRows moves spheres, capsules and boxes against four shapes.
func newShapeCastRows(ctx *Context) Sample {
	s := &shapeCastRows{
		Base:  NewBase(ctx, View{Yaw: 120, Pitch: 30, Radius: 20, Pivot: b3.Vec3{Y: 4}}),
		start: b3.Vec3{Z: -5},
	}
	for row := range targetRows {
		bodyDef := b3.DefaultBodyDef()
		bodyDef.Position.Y = firstTargetRowY + targetRowSpacing*float32(row)
		s.addTargets(bodyDef, 4, b3.Vec3{X: 1, Y: 1, Z: 1})
	}
	return s
}

func (s *shapeCastRows) Panel(c Controls) {
	c.Slider("Start Y", &s.start.Y, -2, 2)
	c.Slider("Start Z", &s.start.Z, -8, 2)
	c.Checkbox("Initial overlap", &s.initialOverlap)
}

func (s *shapeCastRows) Render() {
	const columns, spacing = 4, 4
	s.Base.Render()
	for row, shape := range queryRows() {
		for column := range columns {
			origin := s.start.Add(b3.Vec3{
				X: firstTargetX + spacing*float32(column),
				Y: firstTargetRowY + targetRowSpacing*float32(row),
			})
			s.castAndDraw(&shape, origin, b3.Vec3{Z: 10}, s.initialOverlap)
		}
	}
	s.Print("green: start, red: first hit, gray: no hit")
	s.Print("without Initial overlap, a cast ignores a shape that it touches at the start")
}

type initialOverlap struct {
	capsuleQuery
	isReported bool
}

// newInitialOverlap casts a capsule over no distance. It can only hit a shape
// that it touches at the start.
func newInitialOverlap(ctx *Context) Sample {
	s := &initialOverlap{
		capsuleQuery: capsuleQuery{
			Base: NewBase(ctx, View{Yaw: -140, Pitch: 10, Radius: 10}),
			capsule: queryCapsule{
				Capsule:  b3.Capsule{Center2: b3.Vec3{Y: 1}, Radius: 0.25},
				position: b3.Vec3{X: -2.1, Y: -0.8, Z: 0.95},
			},
		},
		isReported: true,
	}
	wall := mustMesh(b3.CreateMesh(&b3.MeshDef{
		Vertices: []b3.Vec3{{X: -2, Y: 2, Z: 2}, {X: -2, Y: 2, Z: -2}, {X: -2, Y: -2, Z: -2}, {X: -2, Y: -2, Z: 2}},
		Indices:  []int32{0, 1, 2, 2, 3, 0},
	}))
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), 10*degToRad)
	b3.CreateMeshShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, wall, b3.Vec3{X: 1, Y: 1, Z: 1})
	return s
}

func (s *initialOverlap) Panel(c Controls) { c.Checkbox("Initial overlap", &s.isReported) }

func (s *initialOverlap) Render() {
	s.Base.Render()
	proxy := b3.ShapeProxy{Points: []b3.Vec3{s.capsule.Center1, s.capsule.Center2}, Radius: s.capsule.Radius}
	var hit b3.CastHit
	var isHit bool
	s.World.CastShape(s.capsule.position, &proxy, b3.Vec3{}, b3.DefaultQueryFilter(), closestTo(&hit, &isHit, s.isReported))
	s.Print("drag the capsule: it is red while it touches the wall")
	color := b3.ColorGreen
	if isHit {
		color = b3.ColorRed
		s.drawHit(hit.Point, hit.Normal)
		s.Print("triangle: %d", hit.TriangleIndex)
	}
	s.capsule.draw(s.Context, s.capsule.position, color)
}

type encroachCast struct {
	Base
	ground, box          queryShape
	gap, angle, distance float32
	canEncroach          bool
}

// newEncroachCast slides a box a few millimeters above the ground. Without
// CanEncroach, the small gap already counts as a hit and the box cannot move.
func newEncroachCast(ctx *Context) Sample {
	const groundHalfHeight = 0.25
	ground := b3.MakeOffsetBoxHull(3, groundHalfHeight, 3, b3.Vec3{Y: -groundHalfHeight})
	s := &encroachCast{
		Base:   NewBase(ctx, View{Yaw: 20, Pitch: 20, Radius: 8, Pivot: b3.Vec3{X: 1, Y: 0.5}}),
		ground: hullShape(ground),
		box:    hullShape(b3.MakeCubeHull(encroachBoxHalfWidth)),
		gap:    4, angle: 0.5, distance: 2, canEncroach: true,
	}
	// The cast below needs no world. This body only shows the ground.
	s.addStaticHull(b3.TransformIdentity(), ground)
	return s
}

const encroachBoxHalfWidth = 0.5

func (s *encroachCast) Panel(c Controls) {
	c.Checkbox("Can encroach", &s.canEncroach)
	c.Slider("Gap in mm", &s.gap, 0, 20)
	c.Slider("Angle", &s.angle, -5, 5)
	c.Slider("Distance", &s.distance, 0, 4)
}

func (s *encroachCast) Render() {
	const metersPerMillimeter = 0.001
	s.Base.Render()
	start := poseAt(b3.Vec3{Y: encroachBoxHalfWidth + metersPerMillimeter*s.gap})
	translation := b3.Vec3{X: cos(s.angle * degToRad), Y: sin(s.angle * degToRad)}.Mul(s.distance)
	output := b3.ShapeCast(&b3.ShapeCastPairInput{
		ProxyA: s.ground.ShapeProxy, ProxyB: s.box.ShapeProxy,
		Transform: start, TranslationB: translation,
		MaxFraction: 1, CanEncroach: s.canEncroach,
	})
	s.drawShape(&s.box, start, b3.ColorGreen)
	s.DrawLine(start.P, start.P.Add(translation), b3.ColorWhite)
	if output.Hit {
		s.drawShape(&s.box, poseAt(start.P.Add(translation.Mul(output.Fraction))), b3.ColorRed)
		s.drawHit(output.Point, output.Normal)
		s.Print("hit at fraction %.3f, after %d iterations", output.Fraction, output.Iterations)
	} else {
		s.drawShape(&s.box, poseAt(start.P.Add(translation)), b3.ColorGray)
		s.Print("no hit, after %d iterations", output.Iterations)
	}
	s.Print("Can encroach lets the box start closer than the usual margin of the cast")
}
