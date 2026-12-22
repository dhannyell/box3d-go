package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

func init() { register("Mesh", "Wedged Sphere", newWedgedSphere) }

type wedgedSphere struct {
	Base
	room, ball b3.BodyId

	subdivisions int
	fit          float32 // millimeters. Above zero, the ball is too large

	triangleCount           int
	roomRadius, ballRadius  float32
	builtAt, asleepAt       int
	mostManifolds           int
	largestOffset, topSpeed float32
}

// newWedgedSphere puts a ball in a round room of the same size. The ball touches
// many triangles at once, and it must still come to rest.
func newWedgedSphere(ctx *Context) Sample {
	s := &wedgedSphere{
		Base:         NewBase(ctx, View{Yaw: 45, Pitch: 20, Radius: 4}),
		subdivisions: 3,
		fit:          5,
	}
	s.build()
	return s
}

// icosahedron returns the 20 triangles of a round shape with a radius of one.
func icosahedron() [][3]b3.Vec3 {
	t := float32(0.5 * (1 + math.Sqrt(5)))
	corners := []b3.Vec3{
		{X: -1, Y: t}, {X: 1, Y: t}, {X: -1, Y: -t}, {X: 1, Y: -t},
		{Y: -1, Z: t}, {Y: 1, Z: t}, {Y: -1, Z: -t}, {Y: 1, Z: -t},
		{X: t, Z: -1}, {X: t, Z: 1}, {X: -t, Z: -1}, {X: -t, Z: 1},
	}
	faces := [][3]int{
		{0, 11, 5}, {0, 5, 1}, {0, 1, 7}, {0, 7, 10}, {0, 10, 11},
		{1, 5, 9}, {5, 11, 4}, {11, 10, 2}, {10, 7, 6}, {7, 1, 8},
		{3, 9, 4}, {3, 4, 2}, {3, 2, 6}, {3, 6, 8}, {3, 8, 9},
		{4, 9, 5}, {2, 4, 11}, {6, 2, 10}, {8, 6, 7}, {9, 8, 1},
	}
	triangles := make([][3]b3.Vec3, len(faces))
	for i, face := range faces {
		for j, corner := range face {
			triangles[i][j] = corners[corner].Normalize()
		}
	}
	return triangles
}

// subdivide cuts each triangle into four and moves the new corners to the
// sphere.
func subdivide(triangles [][3]b3.Vec3) [][3]b3.Vec3 {
	smaller := make([][3]b3.Vec3, 0, 4*len(triangles))
	for _, triangle := range triangles {
		a, b, c := triangle[0], triangle[1], triangle[2]
		ab, bc, ca := a.Add(b).Normalize(), b.Add(c).Normalize(), c.Add(a).Normalize()
		smaller = append(smaller, [3]b3.Vec3{a, ab, ca}, [3]b3.Vec3{ab, b, bc}, [3]b3.Vec3{ca, bc, c}, [3]b3.Vec3{ab, bc, ca})
	}
	return smaller
}

func (s *wedgedSphere) build() {
	if s.ball.IsValid() {
		b3.DestroyBody(s.ball)
		b3.DestroyBody(s.room)
	}
	triangles := icosahedron()
	for range s.subdivisions {
		triangles = subdivide(triangles)
	}
	s.triangleCount = len(triangles)

	// The triangles are flat, so the nearest one limits the size of the ball.
	s.roomRadius = 1
	meshDef := b3.MeshDef{WeldTolerance: 1e-4, IdentifyEdges: true}
	for i, triangle := range triangles {
		a, b, c := triangle[0], triangle[1], triangle[2]
		normal := b3.Cross(b.Sub(a), c.Sub(a)).Normalize()
		s.roomRadius = min(s.roomRadius, normal.Dot(a))

		// The order a, c, b makes the triangle look at the center.
		first := int32(3 * i)
		meshDef.Vertices = append(meshDef.Vertices, a, b, c)
		meshDef.Indices = append(meshDef.Indices, first, first+2, first+1)
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	s.room = b3.CreateBody(s.World, &bodyDef)
	b3.CreateMeshShape(s.room, &shapeDef, mustMesh(b3.CreateMesh(&meshDef)), b3.Vec3{X: 1, Y: 1, Z: 1})

	const metersPerMillimeter = 0.001
	s.ballRadius = s.roomRadius + metersPerMillimeter*s.fit
	bodyDef.Type = b3.DynamicBody
	s.ball = b3.CreateBody(s.World, &bodyDef)
	b3.CreateSphereShape(s.ball, &shapeDef, &b3.Sphere{Radius: s.ballRadius})

	s.builtAt, s.asleepAt = s.StepCount, 0
	s.mostManifolds, s.largestOffset, s.topSpeed = 0, 0, 0
}

func (s *wedgedSphere) Panel(c Controls) {
	const fewest, most, largestFit = 2, 4, 20
	changed := c.IntSlider("Subdivisions", &s.subdivisions, fewest, most)
	changed = c.Slider("Fit (mm)", &s.fit, -largestFit, largestFit) || changed
	if c.Button("Reset") || changed {
		s.build()
	}
	if c.Button("Kick") {
		s.ball.SetLinearVelocity(b3.Vec3{X: 6, Y: 7, Z: 3.9})
		s.ball.SetAwake(true)
	}
}

func (s *wedgedSphere) manifoldCount() int {
	count := 0
	for _, contact := range s.ball.GetContactData() {
		count += len(contact.Manifolds)
	}
	return count
}

// speed is the speed of the surface, so a ball that only turns is not still.
func (s *wedgedSphere) speed() float32 {
	return s.ball.GetLinearVelocity().Len() + s.ballRadius*s.ball.GetAngularVelocity().Len()
}

func (s *wedgedSphere) Step() {
	s.Base.Step()
	s.mostManifolds = max(s.mostManifolds, s.manifoldCount())
	s.largestOffset = max(s.largestOffset, s.ball.GetPosition().Len())
	s.topSpeed = max(s.topSpeed, s.speed())
	if s.ball.IsAwake() {
		s.asleepAt = 0
	} else if s.asleepAt == 0 {
		s.asleepAt = s.StepCount
	}
}

func (s *wedgedSphere) Render() {
	s.Base.Render()
	const millimeters = 1000
	s.Print("triangles: %d, radius of the ball: %.4f m, of the room: %.4f m", s.triangleCount, s.ballRadius, s.roomRadius)
	s.Print("manifolds: %d, most: %d", s.manifoldCount(), s.mostManifolds)
	s.Print("speed: %.3f m/s, highest: %.3f m/s", s.speed(), s.topSpeed)
	s.Print("distance from the center: %.1f mm, largest: %.1f mm", millimeters*s.ball.GetPosition().Len(), millimeters*s.largestOffset)
	if s.asleepAt > 0 {
		s.Print("asleep after %d steps", s.asleepAt-s.builtAt)
	} else {
		s.Print("awake for %d steps", s.StepCount-s.builtAt)
	}
	if s.largestOffset > s.roomRadius {
		s.Print("the ball left the room")
	}
}
