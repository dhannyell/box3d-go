package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Stacking", "Arch", newArch)
	register("Stacking", "Card House", newCardHouse)
	register("Stacking", "Dominoes", newDominoes)
	register("Stacking", "Jenga", newJenga)
	register("Stacking", "Pyramid", newPyramid)
}

type cardHouse struct{ Base }

// newCardHouse leans thin cards on each other. Only friction holds them.
func newCardHouse(ctx *Context) Sample {
	s := &cardHouse{NewBase(ctx, View{Yaw: 30, Pitch: 10, Radius: 3, Pivot: b3.Vec3{X: 0.75, Y: 1, Z: 0.4}})}
	s.AddGround(10)

	const (
		height  = 0.2
		lean    = 25 * degToRad
		spacing = 0.175
	)
	card := b3.MakeBoxHull(0.001, height, 0.1)
	shapeDef := b3.DefaultShapeDef()
	shapeDef.BaseMaterial.RollingResistance = 0.05
	shapeDef.BaseMaterial.Friction = 0.7
	bodyDef := b3.DefaultBodyDef()
	bodyDef.Type = b3.DynamicBody
	add := func(x, y, angle float32) {
		bodyDef.Position = b3.Vec3{X: x, Y: y}
		bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), angle)
		b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, card)
	}

	left, y := float32(0), float32(height-0.02)
	for pairs := 5; pairs > 0; pairs-- {
		x := left
		for i := range pairs {
			if i < pairs-1 {
				// A flat card is the floor of the next row.
				add(x+0.25, y+height-0.015, math.Pi/2)
			}
			add(x, y, -lean)
			add(x+spacing, y, lean)
			x += 2 * spacing
		}
		y += 2*height - 0.03
		left += spacing
	}
	return s
}

type jenga struct {
	Base
	capsules bool
}

// newJenga builds a tower from two sticks in each layer.
func newJenga(ctx *Context) Sample {
	s := &jenga{}
	s.build(ctx)
	return s
}

func (s *jenga) build(ctx *Context) {
	s.Base = NewBase(ctx, View{Yaw: 35, Pitch: 15, Radius: 12, Pivot: b3.Vec3{Y: 2}})
	s.AddGround(20)

	const halfLength, radius = 1, 0.1
	box := b3.MakeBoxHull(halfLength, radius, radius)
	capsule := b3.Capsule{Center1: b3.Vec3{X: -halfLength}, Center2: b3.Vec3{X: halfLength}, Radius: radius}
	shapeDef := b3.DefaultShapeDef()
	shapeDef.BaseMaterial.RollingResistance = 0.05
	if s.capsules {
		shapeDef.BaseMaterial.RollingResistance = 0.1
	}
	bodyDef := b3.DefaultBodyDef()
	bodyDef.Type = b3.DynamicBody
	for layer := range 30 {
		offset, angle := b3.Vec3{Z: halfLength - 2*radius}, float32(0)
		if layer%2 == 0 {
			offset, angle = b3.Vec3{X: halfLength - 2*radius}, math.Pi/2
		}
		bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisY(), angle)
		for _, side := range []float32{1, -1} {
			bodyDef.Position = offset.Mul(side)
			bodyDef.Position.Y = (2.1*float32(layer) + 0.5) * radius
			body := b3.CreateBody(s.World, &bodyDef)
			if s.capsules {
				b3.CreateCapsuleShape(body, &shapeDef, &capsule)
			} else {
				b3.CreateHullShape(body, &shapeDef, box)
			}
		}
	}
}

func (s *jenga) Panel(c Controls) {
	if c.Checkbox("Capsules", &s.capsules) {
		ctx := s.Context
		s.Destroy()
		ctx.KeepCamera = true
		s.build(ctx)
		ctx.KeepCamera = false
	}
}

type dominoes struct{ Base }

// newDominoes starts a chain that goes from ring to ring.
func newDominoes(ctx *Context) Sample {
	s := &dominoes{NewBase(ctx, View{Pitch: 25, Radius: 32})}
	s.AddGround(40)

	const ringCount, degreesApart = 5, 2
	domino := b3.MakeBoxHull(0.2, 0.8, 0.05)
	shapeDef, bodyDef := b3.DefaultShapeDef(), b3.DefaultBodyDef()
	bodyDef.Type = b3.DynamicBody
	for ring := range ringCount {
		for degrees := 0; degrees <= 360; degrees += degreesApart {
			angle := float32(degrees) * degToRad
			// The ring gets smaller, so that its end passes its start.
			radius := 7 + 1.1*float32(ring) - float32(degrees)/630
			cs := b3.ComputeCosSin(angle)
			bodyDef.Position = b3.Vec3{X: radius * cs.Cosine, Y: 0.8, Z: radius * cs.Sine}
			bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisY(), -angle)
			body := b3.CreateBody(s.World, &bodyDef)
			b3.CreateHullShape(body, &shapeDef, domino)
			if degrees == 0 {
				top := bodyDef.Position.Add(b3.Vec3{Y: 0.8})
				body.ApplyLinearImpulse(b3.Vec3{Z: 25}, top, true)
			}
		}
	}
	return s
}

type arch struct{ Base }

// newArch stands on its stones, with no joint and no glue.
func newArch(ctx *Context) Sample {
	s := &arch{NewBase(ctx, View{Yaw: 25, Pitch: 10, Radius: 30, Pivot: b3.Vec3{Y: 5}})}
	s.AddGround(40)

	// These are the corners of the right half, from the ground to the top.
	inner := [9]b3.Vec2{
		{X: 16, Y: 0}, {X: 14.938037, Y: 5.133601}, {X: 13.798717, Y: 10.249281},
		{X: 12.56253, Y: 15.34107}, {X: 11.20041, Y: 20.398565}, {X: 9.665212, Y: 25.403699},
		{X: 7.871799, Y: 30.317934}, {X: 5.6352, Y: 35.038207}, {X: 2.405938, Y: 39.095541},
	}
	outer := [9]b3.Vec2{
		{X: 24, Y: 0}, {X: 22.336195, Y: 6.022998}, {X: 20.549369, Y: 12.009644},
		{X: 18.608546, Y: 17.947032}, {X: 16.467693, Y: 23.813679}, {X: 14.05325, Y: 29.570794},
		{X: 11.23551, Y: 35.137758}, {X: 7.752568, Y: 40.304507}, {X: 3.016932, Y: 44.288916},
	}
	const scale, halfDepth = 0.25, 0.5

	shapeDef, bodyDef := b3.DefaultShapeDef(), b3.DefaultBodyDef()
	shapeDef.Density = 200
	bodyDef.Type = b3.DynamicBody
	stone := func(corners ...b3.Vec2) {
		var points []b3.Vec3
		for _, c := range corners {
			for _, z := range []float32{-halfDepth, halfDepth} {
				points = append(points, b3.Vec3{X: scale * c.X, Y: scale * c.Y, Z: z})
			}
		}
		b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, mustHull(points))
	}
	mirror := func(c b3.Vec2) b3.Vec2 { return b3.Vec2{X: -c.X, Y: c.Y} }
	for i := range 8 {
		stone(inner[i], outer[i], outer[i+1], inner[i+1])
		stone(mirror(inner[i]), mirror(outer[i]), mirror(outer[i+1]), mirror(inner[i+1]))
	}
	stone(inner[8], outer[8], mirror(outer[8]), mirror(inner[8]))

	slab := b3.MakeBoxHull(2, 0.5, halfDepth)
	for i := range 4 {
		bodyDef.Position = b3.Vec3{Y: 0.5 + scale*outer[8].Y + float32(i)}
		b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, slab)
	}
	return s
}

// mustHull makes a hull from points that the sample knows to be good.
func mustHull(points []b3.Vec3) *b3.HullData {
	hull, err := b3.CreateHull(points, b3.MaxHullVertices)
	if err != nil {
		panic(err)
	}
	return hull
}

type pyramid struct{ Base }

// newPyramid keeps its boxes in a plane with a motion lock joint for each one.
func newPyramid(ctx *Context) Sample {
	s := &pyramid{NewBase(ctx, View{Yaw: 40, Pitch: 15, Radius: 14, Pivot: b3.Vec3{Y: 2}})}
	s.AddGround(40)

	const rowCount, half = 12, 0.25
	box := b3.MakeCubeHull(half)
	shapeDef, bodyDef := b3.DefaultShapeDef(), b3.DefaultBodyDef()
	bodyDef.Type = b3.DynamicBody
	for row := range rowCount {
		for column := range rowCount - row {
			bodyDef.Position = b3.Vec3{
				X: float32(1+2*column+row-rowCount) * half,
				Y: (1.5 + 2.5*float32(row)) * half,
			}
			body := b3.CreateBody(s.World, &bodyDef)
			b3.CreateHullShape(body, &shapeDef, box)
			s.LockToPlane(body)
		}
	}
	return s
}
