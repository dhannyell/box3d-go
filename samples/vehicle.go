package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

// drawWheel draws a wheel with lines. Its axle is the Z axis of the pose.
func (b *Base) drawWheel(pose b3.Transform, radius, halfWidth float32, color b3.HexColor) {
	const sides = 12
	at := func(i int, r, z float32) b3.Vec3 {
		angle := 2 * math.Pi / sides * float32(i)
		return b3.TransformPoint(pose, b3.Vec3{X: r * cos(angle), Y: r * sin(angle), Z: z})
	}
	for i := range sides {
		for _, z := range []float32{-halfWidth, halfWidth} {
			b.DrawLine(at(i, radius, z), at(i+1, radius, z), color)
		}
		b.DrawLine(at(i, radius, -halfWidth), at(i, radius, halfWidth), color)
		if i%2 == 0 {
			b.DrawLine(at(i, 0, 0), at(i, radius, 0), color)
		}
	}
}

// addStaticHull puts a shape that does not move into the world.
func (b *Base) addStaticHull(at b3.Transform, hull *b3.HullData) {
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position, bodyDef.Rotation = at.P, at.Q
	b3.CreateHullShape(b3.CreateBody(b.World, &bodyDef), &shapeDef, hull)
}
