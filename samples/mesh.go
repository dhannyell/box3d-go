package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

func init() {
	register("Mesh", "Grid", newMeshGrid)
	register("Mesh", "Big Box", newMeshBigBox)
	register("Mesh", "Box", newMeshBox)
	register("Mesh", "Reflection", newMeshReflection)
	register("Mesh", "Hollow Box", newHollowBox)
}

func mustMesh(mesh *b3.MeshData, err error) *b3.MeshData {
	if err != nil {
		panic(err)
	}
	return mesh
}

// meshContact drops one body on a mesh. The panel changes the shape of the body
// and the scale of the mesh.
type meshContact struct {
	Base
	mesh      *b3.MeshData
	meshShape b3.ShapeId
	scale     b3.Vec3

	body              b3.BodyId
	start             b3.Pos
	rollingResistance float32
	capsule           b3.Capsule
	box, cylinder     *b3.HullData
	kind              bodyKind
}

type bodyKind int

const (
	sphereKind bodyKind = iota
	capsuleKind
	boxKind
	cylinderKind
)

var bodyKindNames = []string{"Sphere", "Capsule", "Box", "Cylinder"}

func (s *meshContact) addMesh(mesh *b3.MeshData, bodyDef b3.BodyDef, scale float32) {
	shapeDef := b3.DefaultShapeDef()
	s.mesh, s.scale = mesh, b3.Vec3{X: 1, Y: 1, Z: 1}.Mul(scale)
	s.meshShape = b3.CreateMeshShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, mesh, s.scale)
}

func (s *meshContact) drop(kind bodyKind) {
	if s.body.IsValid() {
		b3.DestroyBody(s.body)
	}
	s.kind = kind
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position, bodyDef.AngularDamping = b3.DynamicBody, s.start, 0.1
	shapeDef.BaseMaterial.RollingResistance = s.rollingResistance
	s.body = b3.CreateBody(s.World, &bodyDef)
	switch kind {
	case sphereKind:
		b3.CreateSphereShape(s.body, &shapeDef, &b3.Sphere{Radius: 0.5})
	case capsuleKind:
		b3.CreateCapsuleShape(s.body, &shapeDef, &s.capsule)
	case boxKind:
		b3.CreateHullShape(s.body, &shapeDef, s.box)
	case cylinderKind:
		b3.CreateHullShape(s.body, &shapeDef, s.cylinder)
	}
}

func (s *meshContact) Panel(c Controls) {
	for kind, name := range bodyKindNames {
		if c.Button(name) {
			s.drop(bodyKind(kind))
		}
	}
	const most = 2
	changedX := c.Slider("Scale X", &s.scale.X, -most, most)
	changedZ := c.Slider("Scale Z", &s.scale.Z, -most, most)
	if changedX || changedZ {
		s.scale.X, s.scale.Z = awayFromZero(s.scale.X), awayFromZero(s.scale.Z)
		s.meshShape.SetMesh(s.mesh, s.scale)
		s.body.SetAwake(true)
	}
}

// awayFromZero keeps a scale from making the mesh flat.
func awayFromZero(scale float32) float32 {
	const least = 0.1
	if scale < 0 {
		return min(scale, -least)
	}
	return max(scale, least)
}

func (s *meshContact) Render() {
	s.Base.Render()
	s.Print("%s on %d triangles, awake: %t", bodyKindNames[s.kind], len(s.mesh.Triangles()), s.body.IsAwake())
	s.Print("drag the body over the edges. A negative scale mirrors the mesh")
	const impulseLength = 0.2
	for _, contact := range s.body.GetContactData() {
		origin := contact.ShapeIdA.GetBody().GetWorldCenter()
		for _, manifold := range contact.Manifolds {
			for _, point := range manifold.Points[:manifold.PointCount] {
				s.DrawArrow(origin.Add(point.AnchorA), manifold.Normal.Mul(impulseLength), b3.ColorYellow)
			}
		}
	}
}

// newMeshGrid puts a body on a flat grid. The body must slide over the inner
// edges as if the floor was one piece.
func newMeshGrid(ctx *Context) Sample {
	s := &meshContact{
		Base:              NewBase(ctx, View{Yaw: 45, Pitch: 30, Radius: 6}),
		start:             b3.Vec3{X: 0.1, Y: 1, Z: -0.1},
		rollingResistance: 0.02,
		capsule:           b3.Capsule{Center1: b3.Vec3{X: -0.5}, Center2: b3.Vec3{X: 0.5}, Radius: 0.25},
		box:               b3.MakeCubeHull(0.5),
		cylinder:          mustCylinder(1, 0.25, 0, 15),
	}
	const cellCount, cellWidth, scale = 20, 1, 2
	s.addMesh(mustMesh(b3.CreateGridMesh(cellCount, cellCount, cellWidth, 1, true)), b3.DefaultBodyDef(), scale)
	s.drop(sphereKind)
	return s
}

// newMeshBigBox puts a small body on triangles that are much larger.
func newMeshBigBox(ctx *Context) Sample {
	s := &meshContact{
		Base:              NewBase(ctx, View{Yaw: 45, Pitch: 30, Radius: 6}),
		start:             b3.Vec3{X: 0.5, Y: 1},
		rollingResistance: 0.05,
		capsule:           b3.Capsule{Center1: b3.Vec3{X: -0.5}, Center2: b3.Vec3{X: 0.5}, Radius: 0.25},
		box:               b3.MakeCubeHull(0.5),
		cylinder:          mustCylinder(0.3, 0.15, 0, 32),
	}
	bodyDef := b3.DefaultBodyDef()
	bodyDef.Position.Y = -1
	halfWidths := b3.Vec3{X: 50, Y: 1, Z: 50}
	s.addMesh(mustMesh(b3.CreateBoxMesh(b3.Vec3{}, halfWidths, true)), bodyDef, 1)
	s.drop(boxKind)
	return s
}

// newMeshBox puts a body on a small box mesh, where the corners matter.
func newMeshBox(ctx *Context) Sample {
	s := &meshContact{
		Base:              NewBase(ctx, View{Yaw: 45, Pitch: 30, Radius: 8, Pivot: b3.Vec3{Y: 1}}),
		start:             b3.Vec3{Y: 3},
		rollingResistance: 0.05,
		capsule:           b3.Capsule{Center1: b3.Vec3{X: -0.5}, Center2: b3.Vec3{X: 0.5}, Radius: 0.1},
		box:               b3.MakeCubeHull(0.5),
		cylinder:          mustCylinder(1, 0.75, 0, 8),
	}
	s.AddGround(20)
	bodyDef := b3.DefaultBodyDef()
	bodyDef.Position.Y = 1
	bodyDef.Rotation = b3.MakeQuatFromAxisAngle(b3.Vec3AxisY(), 0.25*math.Pi)
	s.addMesh(mustMesh(b3.CreateBoxMesh(b3.Vec3{}, b3.Vec3{X: 1, Y: 1, Z: 1}, true)), bodyDef, 1)
	s.drop(boxKind)
	return s
}

type meshReflection struct {
	Base
	house       *b3.MeshData
	mirror      b3.ShapeId
	mirrorScale b3.Vec3
}

// newMeshReflection makes two houses from one mesh. The scale of the second one
// is negative, so it is a mirror image.
func newMeshReflection(ctx *Context) Sample {
	s := &meshReflection{
		Base:        NewBase(ctx, View{Yaw: 30, Pitch: 25, Radius: 35, Pivot: b3.Vec3{Y: 2}}),
		house:       newHouseMesh(),
		mirrorScale: b3.Vec3{X: -1, Y: 1, Z: 1},
	}
	s.AddGround(40)
	const houseX = 10
	addHouse := func(x float32, scale b3.Vec3) b3.ShapeId {
		bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
		bodyDef.Position.X = x
		return b3.CreateMeshShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, s.house, scale)
	}
	addHouse(-houseX, b3.Vec3{X: 1, Y: 1, Z: 1})
	s.mirror = addHouse(houseX, s.mirrorScale)

	const humanCount, distance, height = 20, 1.5, 8
	for i := range humanCount {
		newHuman(s.World, humanDef{
			position:       b3.Vec3{X: distance * (float32(i) - 0.5*(humanCount-1)), Y: height, Z: 0.5},
			frictionTorque: 10, hertz: 0.5, dampingRatio: 0.7, group: i + 1,
		})
	}
	s.dropShapes()
	return s
}

// dropShapes drops the same three shapes on each house.
func (s *meshReflection) dropShapes() {
	const height, distance = 10, 2
	for _, x := range []float32{-10, 10} {
		bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
		bodyDef.Type = b3.DynamicBody
		add := func(place float32) b3.BodyId {
			bodyDef.Position = b3.Vec3{X: x + distance*place, Y: height, Z: 1}
			return b3.CreateBody(s.World, &bodyDef)
		}
		b3.CreateSphereShape(add(-1), &shapeDef, &b3.Sphere{Radius: 0.5})
		b3.CreateCapsuleShape(add(0), &shapeDef, &b3.Capsule{Center1: b3.Vec3{X: -0.5}, Center2: b3.Vec3{X: 0.5}, Radius: 0.25})
		b3.CreateHullShape(add(1), &shapeDef, b3.MakeCubeHull(0.5))
	}
}

func (s *meshReflection) Panel(c Controls) {
	flip := func(label string, scale *float32) {
		if c.Button(label) {
			*scale = -*scale
			s.mirror.SetMesh(s.house, s.mirrorScale)
		}
	}
	flip("Mirror X", &s.mirrorScale.X)
	flip("Mirror Y", &s.mirrorScale.Y)
	flip("Mirror Z", &s.mirrorScale.Z)
	if c.Button("Drop shapes") {
		s.dropShapes()
	}
}

func (s *meshReflection) Render() {
	s.Base.Render()
	s.Print("scale of the right house: %g, %g, %g", s.mirrorScale.X, s.mirrorScale.Y, s.mirrorScale.Z)
}

type hollowBox struct{ Base }

// newHollowBox starts bodies inside the walls of a room. The walls push them
// back into the room. There is no gravity.
func newHollowBox(ctx *Context) Sample {
	// The camera is in a corner of the room, because the walls hide the inside.
	view := View{Yaw: 45, Pitch: 22, Radius: 18, Pivot: b3.Vec3{X: -4, Y: -2, Z: -4}}
	s := &hollowBox{NewBase(ctx, view)}
	const halfWidth = 10
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	room := mustMesh(b3.CreateHollowBoxMesh(b3.Vec3{}, b3.Vec3{X: 1, Y: 1, Z: 1}.Mul(halfWidth)))
	b3.CreateMeshShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, room, b3.Vec3{X: 1, Y: 1, Z: 1})

	bodyDef.Type, bodyDef.GravityScale, bodyDef.EnableSleep = b3.DynamicBody, 0, false
	cylinder := mustCylinder(1, 0.25, 0, 8)
	for _, position := range []b3.Vec3{
		{Y: -10.2}, {Y: 9.2}, {X: -9.8}, {X: 9.8}, {Z: -9.8}, {Z: 9.8},
	} {
		bodyDef.Position = position
		b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, cylinder)
	}
	capsule := b3.Capsule{Center2: b3.Vec3{Y: 1}, Radius: 0.25}
	for _, position := range []b3.Vec3{
		{Y: -10.2, Z: 2}, {Y: 9.2, Z: 2}, {Y: -9.9, Z: 4}, {Y: 8.9, Z: 4},
		{X: -9.8, Y: 2}, {X: 9.8, Y: 2}, {Y: 2, Z: -9.8}, {Y: 2, Z: 9.8},
	} {
		bodyDef.Position = position
		b3.CreateCapsuleShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, &capsule)
	}
	return s
}

func (s *hollowBox) Render() {
	s.Base.Render()
	s.Print("the walls push the bodies back into the room")
}
