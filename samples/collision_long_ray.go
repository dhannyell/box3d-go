package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

const (
	longRayTargets = 5
	longRayTrail   = 180
)

type longRayCast struct {
	Base
	targets [longRayTargets]longRayTarget

	// lengthPower is the ray length as a power of ten, in kilometers.
	lengthPower float32
	coneAngle   float32
	phase       float32
}

type longRayTarget struct {
	aim      b3.Pos
	trail    []b3.Pos
	failRate float32
}

// newLongRayCast casts rays from many kilometers away. A short ray on the same
// line shows the correct hit, so the sample can measure the lost accuracy.
func newLongRayCast(ctx *Context) Sample {
	const spacing, aimHeight = 5, 2.5
	s := &longRayCast{
		Base:      NewBase(ctx, View{Yaw: -35, Pitch: 22, Radius: 34, Pivot: b3.Vec3{Y: 1}}),
		coneAngle: 5,
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodies := [longRayTargets]b3.BodyId{}
	for i := range s.targets {
		bodyDef.Position = b3.Vec3{X: spacing * float32(i-longRayTargets/2)}
		s.targets[i].aim = bodyDef.Position.Add(b3.Vec3{Y: aimHeight})
		if i == longRayTargets-1 {
			// The origin of a height field is a corner. This centers it.
			const cell, samples = 0.5, 10
			bodyDef.Position = bodyDef.Position.Sub(b3.Vec3{X: cell * (samples - 1) / 2, Z: cell * (samples - 1) / 2})
		}
		bodies[i] = b3.CreateBody(s.World, &bodyDef)
	}
	rock, err := b3.CreateRock(1)
	if err != nil {
		panic(err)
	}
	b3.CreateSphereShape(bodies[0], &shapeDef, &b3.Sphere{Radius: 1})
	b3.CreateCapsuleShape(bodies[1], &shapeDef, &b3.Capsule{Center1: b3.Vec3{X: -1}, Center2: b3.Vec3{X: 1}, Radius: 0.7})
	b3.CreateHullShape(bodies[2], &shapeDef, rock)
	b3.CreateMeshShape(bodies[3], &shapeDef, mustMesh(b3.CreateWaveMesh(8, 8, 0.5, 0.25, 0.2, 0.2)), b3.Vec3{X: 1, Y: 1, Z: 1})
	b3.CreateHeightFieldShape(bodies[4], &shapeDef, makeWaveField(0.5, 0.08, 0.16))
	return s
}

func (s *longRayCast) Panel(c Controls) {
	c.Slider("Length 10^x km", &s.lengthPower, 0, 4)
	c.Slider("Cone angle", &s.coneAngle, 0, 12)
}

func (s *longRayCast) kilometers() float32 { return float32(math.Pow(10, float64(s.lengthPower))) }

// direction points up along a small cone, and turns once for each full trail.
func (s *longRayCast) direction() b3.Vec3 {
	tilted := b3.RotateVector(b3.MakeQuatFromAxisAngle(b3.Vec3AxisX(), s.coneAngle*degToRad), b3.Vec3AxisY())
	return b3.RotateVector(b3.MakeQuatFromAxisAngle(b3.Vec3AxisY(), s.phase), tilted)
}

// castFrom casts down to the aim point from a distance, and a bit farther.
func (s *longRayCast) castFrom(aim b3.Pos, distance float32) b3.RayResult {
	const reach = 5
	direction := s.direction()
	return s.World.CastRayClosest(aim.Add(direction.Mul(distance)), direction.Mul(-distance-reach), b3.DefaultQueryFilter())
}

const (
	metersPerKilometer = 1000
	shortRayLength     = 50
)

func (s *longRayCast) Step() {
	const smoothing = 0.05
	s.Base.Step()
	s.phase += 2 * math.Pi / longRayTrail
	if s.phase > math.Pi {
		s.phase -= 2 * math.Pi
	}
	for i := range s.targets {
		t := &s.targets[i]
		var failure float32
		if hit := s.castFrom(t.aim, metersPerKilometer*s.kilometers()); hit.Hit {
			t.trail = append(t.trail, hit.Point)
			t.trail = t.trail[max(0, len(t.trail)-longRayTrail):]
		} else if s.castFrom(t.aim, shortRayLength).Hit {
			failure = 1
		}
		t.failRate += smoothing * (failure - t.failRate)
	}
}

func (s *longRayCast) Render() {
	s.Base.Render()
	for i := range s.targets {
		s.drawTarget(&s.targets[i])
	}
	const percent = 100
	s.Print("rays from %.0f km. green: accurate, orange: drifting, red: miss", s.kilometers())
	s.Print("misses: sphere %.0f%%, capsule %.0f%%, hull %.0f%%, mesh %.0f%%, height field %.0f%%",
		percent*s.targets[0].failRate, percent*s.targets[1].failRate, percent*s.targets[2].failRate,
		percent*s.targets[3].failRate, percent*s.targets[4].failRate)
	s.Print("a float32 is exact to 6 cm at 1000 km, and to 1 m at 10000 km")
}

func (s *longRayCast) drawTarget(t *longRayTarget) {
	const (
		rayLength    = 3
		normalLength = 1.5
		smallDrift   = 0.05
	)
	direction := s.direction()
	truth, cast := s.castFrom(t.aim, shortRayLength), s.castFrom(t.aim, metersPerKilometer*s.kilometers())
	switch {
	case cast.Hit:
		color := b3.ColorGreen
		if truth.Hit && cast.Point.Distance(truth.Point) > smallDrift {
			color = b3.ColorOrange
		}
		s.DrawLine(cast.Point.Add(direction.Mul(rayLength)), cast.Point, b3.ColorAqua)
		s.DrawLine(cast.Point, cast.Point.Add(cast.Normal.Mul(normalLength)), b3.ColorYellow)
		s.DrawPoint(cast.Point, color)
	case truth.Hit:
		s.DrawPoint(truth.Point, b3.ColorRed)
		s.DrawLine(truth.Point.Add(direction.Mul(rayLength)), truth.Point, b3.ColorRed)
	default:
		// The cone moved the ray off the shape, so this is not an error.
		s.DrawLine(t.aim.Add(direction.Mul(rayLength)), t.aim.Sub(direction.Mul(rayLength)), b3.ColorGray)
	}
	if draw := s.Context.Draw.DrawPoint; draw != nil {
		const pixels = 4
		for _, point := range t.trail {
			draw(point, pixels, b3.ColorGreen)
		}
	}
}
