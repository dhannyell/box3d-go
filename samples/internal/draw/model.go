package draw

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

// Vertex is a corner of a triangle.
type Vertex struct{ Position, Normal b3.Vec3 }

// Model is the triangles of a shape. Shapes with the same geometry share one.
type Model struct {
	Vertices []Vertex
	Indices  []uint32

	// edges is empty until the first outline of the model.
	edges []edge

	// GPU belongs to the renderer.
	GPU any

	key   any
	users int
}

func (m *Model) triangle(a, b, c uint32) { m.Indices = append(m.Indices, a, b, c) }

// flat adds a convex polygon with its own corners, so its edges stay sharp.
func (m *Model) flat(normal b3.Vec3, points ...b3.Vec3) {
	first := uint32(len(m.Vertices))
	for _, p := range points {
		m.Vertices = append(m.Vertices, Vertex{p, normal})
	}
	for i := 2; i < len(points); i++ {
		m.triangle(first, first+uint32(i)-1, first+uint32(i))
	}
}

// solid is the debug shape of a shape: a model with its place in the body.
type solid struct {
	model *Model
	local b3.Transform
	scale float32
}

// These are the keys of the models that do not come from shared data.
type (
	sphereKey  struct{}
	capsuleKey struct{ halfLength, radius float32 }
	meshKey    struct {
		data  *b3.MeshData
		scale b3.Vec3
	}
)

// models keeps one model for each geometry.
type models struct{ byKey map[any]*Model }

func (m *models) get(key any, build func(*Model)) *Model {
	model := m.byKey[key]
	if model == nil {
		model = &Model{key: key}
		build(model)
		m.byKey[key] = model
	}
	model.users++
	return model
}

// release returns true when the last user of the model is gone.
func (m *models) release(model *Model) bool {
	model.users--
	if model.users > 0 {
		return false
	}
	delete(m.byKey, model.key)
	return true
}

func (m *models) solidOf(id b3.ShapeId) *solid {
	s := &solid{local: b3.Transform{Q: b3.QuatIdentity()}, scale: 1}
	switch id.GetType() {
	case b3.SphereShape:
		sphere := id.GetSphere()
		s.local.P, s.scale = sphere.Center, sphere.Radius
		s.model = m.get(sphereKey{}, func(model *Model) { model.addCapsule(0, 1) })
	case b3.CapsuleShape:
		capsule := id.GetCapsule()
		axis := capsule.Center2.Sub(capsule.Center1)
		key := capsuleKey{halfLength: axis.Len() / 2, radius: capsule.Radius}
		s.local.P = b3.Lerp(capsule.Center1, capsule.Center2, 0.5)
		if key.halfLength > 0 {
			s.local.Q = b3.ComputeQuatBetweenUnitVectors(b3.Vec3AxisY(), axis.Normalize())
		}
		s.model = m.get(key, func(model *Model) { model.addCapsule(key.halfLength, key.radius) })
	case b3.HullShape:
		hull := id.GetHull()
		s.model = m.get(hull, func(model *Model) { model.addHull(hull, s.local) })
	case b3.MeshShape:
		mesh := id.GetMesh()
		s.model = m.get(meshKey{mesh.Data, mesh.Scale}, func(model *Model) { model.addMesh(mesh, s.local) })
	case b3.HeightShape:
		field := id.GetHeightField()
		s.model = m.get(field, func(model *Model) { model.addHeightField(field) })
	case b3.CompoundShape:
		compound := id.GetCompound()
		s.model = m.get(compound, func(model *Model) { model.addCompound(compound) })
	}
	return s
}

// addCapsule adds a capsule on the y axis. Without a length it is a sphere.
func (m *Model) addCapsule(halfLength, radius float32) {
	const slices, stacks = 24, 12
	first := uint32(len(m.Vertices))
	ring := func(stack int, offset float32) {
		polar := b3.ComputeCosSin(math.Pi * float32(stack) / stacks)
		for slice := range slices + 1 {
			around := b3.ComputeCosSin(2 * math.Pi * float32(slice) / slices)
			normal := b3.Vec3{X: polar.Sine * around.Sine, Y: polar.Cosine, Z: polar.Sine * around.Cosine}
			position := normal.Mul(radius)
			position.Y += offset
			m.Vertices = append(m.Vertices, Vertex{position, normal})
		}
	}
	// The middle ring appears twice, and the cylinder is between the two.
	for stack := 0; stack <= stacks/2; stack++ {
		ring(stack, halfLength)
	}
	for stack := stacks / 2; stack <= stacks; stack++ {
		ring(stack, -halfLength)
	}
	for row := range uint32(stacks + 1) {
		for slice := range uint32(slices) {
			a := first + row*(slices+1) + slice
			b := a + slices + 1
			m.triangle(a, b, a+1)
			m.triangle(a+1, b, b+1)
		}
	}
}

func (m *Model) addHull(hull *b3.HullData, local b3.Transform) {
	points, edges, planes := hull.Points(), hull.Edges(), hull.Planes()
	var corners []b3.Vec3
	for i, face := range hull.Faces() {
		corners = corners[:0]
		for edge := int(face.Edge); ; {
			corners = append(corners, b3.TransformPoint(local, points[edges[edge].Origin]))
			edge = int(edges[edge].Next)
			if edge == int(face.Edge) {
				break
			}
		}
		m.flat(b3.RotateVector(local.Q, planes[i].Normal), corners...)
	}
}

func (m *Model) addMesh(mesh b3.Mesh, local b3.Transform) {
	vertices := mesh.Data.Vertices()
	for _, t := range mesh.Data.Triangles() {
		var p [3]b3.Vec3
		for i := range p {
			v := vertices[t[i]]
			scaled := b3.Vec3{X: mesh.Scale.X * v.X, Y: mesh.Scale.Y * v.Y, Z: mesh.Scale.Z * v.Z}
			p[i] = b3.TransformPoint(local, scaled)
		}
		if mesh.Scale.X*mesh.Scale.Y*mesh.Scale.Z < 0 {
			// A mirror turns the triangle around.
			p[1], p[2] = p[2], p[1]
		}
		m.flat(b3.Cross(p[1].Sub(p[0]), p[2].Sub(p[0])).Normalize(), p[:]...)
	}
}

func (m *Model) addHeightField(field *b3.HeightFieldData) {
	countX, countZ := field.CountX(), field.CountZ()
	for z := range countZ {
		for x := range countX {
			alongX := field.Point(min(x+1, countX-1), z).Sub(field.Point(max(x-1, 0), z))
			alongZ := field.Point(x, min(z+1, countZ-1)).Sub(field.Point(x, max(z-1, 0)))
			m.Vertices = append(m.Vertices, Vertex{field.Point(x, z), b3.Cross(alongZ, alongX).Normalize()})
		}
	}
	// The query gives only the triangles that exist, so a hole stays open.
	b3.QueryHeightField(field, field.AABB(), func(_ int, triangle [3]b3.Vec3) bool {
		corner := func(p b3.Vec3) uint32 {
			origin, opposite := field.Point(0, 0), field.Point(1, 1)
			x := math.Round(float64((p.X - origin.X) / (opposite.X - origin.X)))
			z := math.Round(float64((p.Z - origin.Z) / (opposite.Z - origin.Z)))
			return uint32(int(z)*countX + int(x))
		}
		m.triangle(corner(triangle[0]), corner(triangle[1]), corner(triangle[2]))
		return true
	})
}

func (m *Model) addCompound(compound *b3.CompoundData) {
	for i := range compound.ChildCount() {
		child := compound.Child(i)
		switch child.Type {
		case b3.SphereShape:
			m.addMoved(child.Transform, func() { m.addCapsule(0, child.Sphere.Radius) }, child.Sphere.Center)
		case b3.CapsuleShape:
			axis := child.Capsule.Center2.Sub(child.Capsule.Center1)
			turn := b3.Transform{P: b3.Lerp(child.Capsule.Center1, child.Capsule.Center2, 0.5),
				Q: b3.ComputeQuatBetweenUnitVectors(b3.Vec3AxisY(), axis.Normalize())}
			m.addMoved(b3.MulTransforms(child.Transform, turn), func() { m.addCapsule(axis.Len()/2, child.Capsule.Radius) }, b3.Vec3{})
		case b3.HullShape:
			m.addHull(child.Hull, child.Transform)
		case b3.MeshShape:
			m.addMesh(child.Mesh, child.Transform)
		}
	}
}

// addMoved moves what add makes.
func (m *Model) addMoved(t b3.Transform, add func(), center b3.Vec3) {
	first := len(m.Vertices)
	add()
	for i := first; i < len(m.Vertices); i++ {
		v := &m.Vertices[i]
		v.Position = b3.TransformPoint(t, v.Position.Add(center))
		v.Normal = b3.RotateVector(t.Q, v.Normal)
	}
}
