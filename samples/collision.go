package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Collision", "Ray Curtain", newRayCurtain)
	register("Collision", "Cast World", newCastWorld)
	register("Collision", "Mesh Scale", newMeshScaleCast)
	register("Collision", "Shape Cast", newShapeCastRows)
	register("Collision", "Overlap World", newOverlapWorld)
	register("Collision", "Long Ray Cast", newLongRayCast)
	register("Collision", "Initial Overlap", newInitialOverlap)
	register("Collision", "Encroach Cast", newEncroachCast)
	register("Collision", "Shape Distance", newShapeDistance)
	register("Collision", "Time of Impact", newTimeOfImpact)
}

// queryShape is a shape that a sample gives to a query. It is not in the world,
// so the sample also draws it.
type queryShape struct {
	b3.ShapeProxy

	// edges has two point indices for each line of the drawing.
	edges []int
}

func pointShape(radius float32) queryShape {
	return queryShape{ShapeProxy: b3.ShapeProxy{Points: []b3.Vec3{{}}, Radius: radius}}
}

func segmentShape(p1, p2 b3.Vec3, radius float32) queryShape {
	return queryShape{b3.ShapeProxy{Points: []b3.Vec3{p1, p2}, Radius: radius}, []int{0, 1}}
}

func triangleShape(p1, p2, p3 b3.Vec3) queryShape {
	return queryShape{b3.ShapeProxy{Points: []b3.Vec3{p1, p2, p3}}, []int{0, 1, 1, 2, 2, 0}}
}

func hullShape(hull *b3.HullData) queryShape {
	shape := queryShape{ShapeProxy: b3.ShapeProxy{Points: hull.Points()}}
	for _, edge := range hull.Edges() {
		shape.edges = append(shape.edges, int(edge.Origin))
	}
	return shape
}

// drawShape draws a sphere or a capsule as a solid, and other shapes as lines.
func (b *Base) drawShape(shape *queryShape, pose b3.WorldTransform, color b3.HexColor) {
	const alpha = 0.6
	draw, points := &b.Context.Draw, shape.Points
	switch {
	case len(points) == 1 && shape.Radius > 0:
		if draw.DrawSphere != nil {
			draw.DrawSphere(b3.TransformPoint(pose, points[0]), shape.Radius, color, alpha)
		}
	case len(points) == 2 && shape.Radius > 0:
		if draw.DrawCapsule != nil {
			draw.DrawCapsule(b3.TransformPoint(pose, points[0]), b3.TransformPoint(pose, points[1]), shape.Radius, color, alpha)
		}
	case len(points) == 1:
		b.DrawPoint(b3.TransformPoint(pose, points[0]), color)
	default:
		for i := 0; i < len(shape.edges); i += 2 {
			start, end := points[shape.edges[i]], points[shape.edges[i+1]]
			b.DrawLine(b3.TransformPoint(pose, start), b3.TransformPoint(pose, end), color)
		}
	}
}

func poseAt(position b3.Pos) b3.WorldTransform {
	return b3.WorldTransform{P: position, Q: b3.QuatIdentity()}
}

func (b *Base) drawHit(point b3.Pos, normal b3.Vec3) {
	const normalLength = 0.5
	b.DrawPoint(point, b3.ColorRed)
	b.DrawLine(point, point.Add(normal.Mul(normalLength)), b3.ColorYellow)
}

// These are the results of a [b3.CastCallback], next to the fraction of the hit.
const (
	stopCast    = 0
	keepCasting = 1
	ignoreHit   = -1
)

// closestTo returns a callback that keeps the nearest hit. The world gives the
// hits in any order, and the fraction as the result cuts off the farther ones.
func closestTo(closest *b3.CastHit, isHit *bool, initialOverlap bool) b3.CastCallback {
	return func(hit b3.CastHit) float32 {
		if hit.Fraction == 0 && !initialOverlap {
			return ignoreHit
		}
		*closest, *isHit = hit, true
		return hit.Fraction
	}
}

// castAndDraw moves a shape through the world. It draws the start in green and
// the end in red, or in gray without a hit.
func (b *Base) castAndDraw(shape *queryShape, origin b3.Pos, translation b3.Vec3, initialOverlap bool) {
	var hit b3.CastHit
	var isHit bool
	b.World.CastShape(origin, &shape.ShapeProxy, translation, b3.DefaultQueryFilter(), closestTo(&hit, &isHit, initialOverlap))
	b.drawShape(shape, poseAt(origin), b3.ColorGreen)
	if !isHit {
		b.drawShape(shape, poseAt(origin.Add(translation)), b3.ColorGray)
		return
	}
	b.drawShape(shape, poseAt(origin.Add(translation.Mul(hit.Fraction))), b3.ColorRed)
	b.drawHit(hit.Point, hit.Normal)
}

// firstTargetX is the x of the first shape in a row of targets.
const firstTargetX = -6

// addTargets adds a sphere, a capsule, a box and a ring along x.
func (b *Base) addTargets(bodyDef b3.BodyDef, spacing float32, ringScale b3.Vec3) {
	shapeDef := b3.DefaultShapeDef()
	bodyDef.Position.X = firstTargetX
	next := func(rotation b3.Quat) b3.BodyId {
		bodyDef.Rotation = rotation
		body := b3.CreateBody(b.World, &bodyDef)
		bodyDef.Position.X += spacing
		return body
	}
	tilted := b3.MakeQuatFromAxisAngle(b3.Vec3AxisZ(), math.Pi/4)
	upright := b3.MakeQuatFromAxisAngle(b3.Vec3AxisX(), math.Pi/2)
	b3.CreateSphereShape(next(b3.QuatIdentity()), &shapeDef, &b3.Sphere{Radius: 0.9})
	b3.CreateCapsuleShape(next(tilted), &shapeDef, &b3.Capsule{
		Center1: b3.Vec3{X: -0.5}, Center2: b3.Vec3{X: 0.5}, Radius: 0.7,
	})
	b3.CreateHullShape(next(tilted), &shapeDef, b3.MakeCubeHull(0.6))
	b3.CreateMeshShape(next(upright), &shapeDef, makeRing(), ringScale)
}

func makeRing() *b3.MeshData {
	return mustMesh(b3.CreateTorusMesh(10, 12, 0.65, 0.35))
}

func makeWaveField(cell, rowFrequency, columnFrequency float32) *b3.HeightFieldData {
	const samples = 10
	field, err := b3.CreateWaveHeightField(samples, samples, b3.Vec3{X: cell, Y: cell, Z: cell}, rowFrequency, columnFrequency, false)
	if err != nil {
		panic(err)
	}
	return field
}
