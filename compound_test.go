package b3

import (
	"errors"
	"hash/fnv"
	"math"
	"testing"
)

// pickCompound returns a group of spheres, capsules, boxes and meshes.
func pickCompound(pick, count int, spacing float32) *CompoundData {
	var def CompoundDef
	for i := range count {
		part := (pick + 7919*i) % 1000000
		transform := Transform{P: pickPlace(part/8, spacing), Q: pickRotation(part / 11)}
		size := pickNumber(part, 3, 4, 0.3, 0.3)
		materials := pickMaterials(part)
		if part%8 < 3 {
			// The reference turns the velocity of a belt around here: see D-025.
			materials[0].TangentVelocity = Vec3{}
		}
		switch {
		case part%8 == 0:
			def.Spheres = append(def.Spheres, CompoundSphereDef{
				Sphere: Sphere{Center: transform.P, Radius: size}, Material: materials[0],
			})
		case part%8 < 3:
			end := transform.P.Add(RotateVector(transform.Q, Vec3{X: 2 * size}))
			def.Capsules = append(def.Capsules, CompoundCapsuleDef{
				Capsule: Capsule{Center1: transform.P, Center2: end, Radius: size}, Material: materials[0],
			})
		case part%8 < 6:
			def.Hulls = append(def.Hulls, CompoundHullDef{
				Hull: MakeBoxHull(size, 0.4, 1.5*size), Transform: transform, Material: materials[0],
			})
		default:
			mesh, scale := pickMesh(part / 16)
			def.Meshes = append(def.Meshes, CompoundMeshDef{
				Mesh: mesh, Transform: transform, Scale: scale, Materials: materials,
			})
		}
	}
	compound, err := CreateCompound(&def)
	if err != nil {
		panic(err)
	}
	return compound
}

func flatCompoundCast(c *CompoundData, o CastOutput) []float32 {
	material := 0
	if o.Hit {
		material = int(c.materials[o.MaterialIndex].UserMaterialId)
	}
	return flat(o.Hit, o.Fraction, o.TriangleIndex, material, o.Point, o.Normal, o.ChildIndex)
}

// traceQueryCompound asks one compound every query.
func traceQueryCompound(a *traceArgs) []float32 {
	pick, p1, p2, transform, radius := int(a.f()), a.v3(), a.v3(), a.transform(), a.f()
	c := pickCompound(pick, 1+pick%40, 0.8)
	points := []Vec3{p1, Lerp(p1, p2, 0.1), {X: p1.X + 0.3, Y: p1.Y, Z: p1.Z - 0.4}, {X: p1.X, Y: p1.Y - 0.5, Z: p1.Z}}
	translation, maxFraction := p2.Sub(p1), float32(1)
	if pick%7 == 0 {
		maxFraction = 0.4
	}

	out := flat(c.AABB(), ComputeCompoundAABB(c, transform))
	out = append(out, flatCompoundCast(c, RayCastCompound(c, &RayCastInput{Origin: p1, Translation: translation, MaxFraction: maxFraction}))...)
	proxy := ShapeProxy{Points: points[:1+pick%4], Radius: radius}
	out = append(out, flatCompoundCast(c, ShapeCastCompound(c, &ShapeCastInput{
		Proxy: proxy, Translation: translation, MaxFraction: maxFraction, CanEncroach: pick/4%2 != 0,
	}))...)
	out = append(out, flat(OverlapCompound(c, transform, &proxy), OverlapCompound(c, TransformIdentity(), &proxy))...)

	planeCount, planes := 0, fnv.New64a()
	collideMoverAndCompound(c, &Capsule{Center1: p1, Center2: points[1], Radius: radius}, func(result PlaneResult) bool {
		planeCount++
		hashValues(planes, result.Plane, result.Point)
		hashInts(planes, result.TriangleIndex, result.ChildIndex, int(c.materials[result.MaterialIndex].UserMaterialId))
		return true
	})
	out = append(out, flat(planeCount, planes.Sum64())...)

	children := fnv.New64a()
	QueryCompound(c, AABB{LowerBound: Min(p1, p2), UpperBound: Max(p1, p2)}, func(childIndex int) bool {
		hashInts(children, childIndex)
		return true
	})
	return append(out, flat(children.Sum64())...)
}

func TestCreateCompoundReportsInvalidDefinitions(t *testing.T) {
	material, box, mesh := DefaultSurfaceMaterial(), MakeCubeHull(1), &MeshData{}
	nan := float32(math.NaN())
	hull := CompoundHullDef{Hull: box, Transform: TransformIdentity(), Material: material}
	for name, change := range map[string]func(def *CompoundDef){
		"no child":    func(def *CompoundDef) { def.Hulls = nil },
		"no hull":     func(def *CompoundDef) { def.Hulls[0].Hull = nil },
		"no rotation": func(def *CompoundDef) { def.Hulls[0].Transform = Transform{} },
		"too large": func(def *CompoundDef) {
			def.Spheres = []CompoundSphereDef{{Sphere: Sphere{Center: Vec3{X: math.MaxFloat32}, Radius: math.MaxFloat32}}}
		},
		"bad material": func(def *CompoundDef) { def.Hulls[0].Material.Friction = -1 },
		"bad sphere":   func(def *CompoundDef) { def.Spheres = []CompoundSphereDef{{Sphere: Sphere{Radius: nan}}} },
		"bad capsule":  func(def *CompoundDef) { def.Capsules = []CompoundCapsuleDef{{Capsule: Capsule{Radius: -1}}} },
		"empty mesh":   func(def *CompoundDef) { def.Meshes = []CompoundMeshDef{{Mesh: mesh}} },
	} {
		def := CompoundDef{Hulls: []CompoundHullDef{hull}}
		change(&def)
		if c, err := CreateCompound(&def); !errors.Is(err, ErrInvalidCompound) || c != nil {
			t.Errorf("%s: got %v and %v, want ErrInvalidCompound", name, c, err)
		}
	}

	grid, err := CreateGridMesh(1, 1, 1, 1, true)
	if err != nil {
		t.Fatal(err)
	}
	def := CompoundDef{Meshes: []CompoundMeshDef{{Mesh: grid, Transform: TransformIdentity(), Scale: Vec3{X: 1, Y: 1, Z: 1}}}}
	if _, err := CreateCompound(&def); !errors.Is(err, ErrInvalidCompound) {
		t.Errorf("a mesh without a material: got %v, want ErrInvalidCompound", err)
	}
}

// makeFloor returns a floor of capsules, spheres or boxes with the top at zero.
func makeFloor(t *testing.T, kind ShapeType, material SurfaceMaterial) *CompoundData {
	t.Helper()
	var def CompoundDef
	for i := range 10 {
		for j := range 3 {
			p := Vec3{X: float32(i-3) / 2, Y: -0.5, Z: float32(j-1) / 2}
			switch kind {
			case SphereShape:
				def.Spheres = append(def.Spheres, CompoundSphereDef{Sphere: Sphere{Center: p, Radius: 0.5}, Material: material})
			case CapsuleShape:
				capsule := Capsule{Center1: p, Center2: Vec3{X: float32(i-1) / 2, Y: p.Y, Z: p.Z}, Radius: 0.5}
				def.Capsules = append(def.Capsules, CompoundCapsuleDef{Capsule: capsule, Material: material})
			default:
				// Each box is the whole floor, because a box can hit the side of a small one.
				hull := CompoundHullDef{
					Hull: MakeBoxHull(5, 0.5, 5), Transform: Transform{P: Vec3{Y: -0.5}, Q: QuatIdentity()}, Material: material,
				}
				def.Hulls = append(def.Hulls, hull)
			}
		}
	}
	c, err := CreateCompound(&def)
	if err != nil {
		t.Fatal(err)
	}
	return c
}

// A belt moves a box the same way for every kind of child. The reference moves
// it back on capsules and spheres.
func TestCompoundBeltsMoveForward(t *testing.T) {
	material := DefaultSurfaceMaterial()
	material.TangentVelocity = Vec3{X: 1}
	for _, kind := range []ShapeType{SphereShape, CapsuleShape, HullShape} {
		worldId := createTestWorld(t)
		bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
		ground := CreateBody(worldId, &bodyDef)
		CreateBakedCompoundShape(ground, &shapeDef, makeFloor(t, kind, material))
		bodyDef.Type = DynamicBody
		bodyDef.Position.Y = 0.5
		body := CreateBody(worldId, &bodyDef)
		shapeDef.EnablePreSolveEvents = true
		box := CreateHullShape(body, &shapeDef, MakeBoxHull(0.5, 0.5, 0.9))

		calls := 0
		worldId.SetPreSolveCallback(func(_, shapeIdB ShapeId, point Pos, normal Vec3) bool {
			calls++
			if shapeIdB != box || Abs(point).Y > 0.1 || normal.Y < 0.9 {
				t.Errorf("type %v: the callback gets %v, %v and %v, want the box, a point on the floor and a normal up",
					kind, shapeIdB, point, normal)
			}
			return true
		})
		for range 60 {
			worldId.Step(1.0/60, 4)
		}
		if x := body.GetPosition().X; x < 0.5 || calls == 0 {
			t.Errorf("type %v: the box moves by %v m in %d contacts, want about 1 m", kind, x, calls)
		}
	}
}

func TestInvalidCompoundShapesPanic(t *testing.T) {
	c := makeFloor(t, HullShape, DefaultSurfaceMaterial())
	worldId := createTestWorld(t)
	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	body := CreateBody(worldId, &bodyDef)
	shapeId := CreateBakedCompoundShape(body, &shapeDef, c)
	if got := shapeId.GetCompound(); got != c {
		t.Errorf("the shape has the compound %p, want %p", got, c)
	}
	bodyDef.Type = KinematicBody
	moving := CreateBody(worldId, &bodyDef)
	sensorDef := DefaultShapeDef()
	sensorDef.IsSensor = true
	expectPanic(t, "a shape without a compound", func() { CreateBakedCompoundShape(body, &shapeDef, nil) })
	expectPanic(t, "a compound as a sensor", func() { CreateBakedCompoundShape(body, &sensorDef, c) })
	expectPanic(t, "a compound that moves", func() { CreateBakedCompoundShape(moving, &shapeDef, c) })
	expectPanic(t, "a body with a compound that starts to move", func() { body.SetType(DynamicBody) })
	expectPanic(t, "a new material for a compound", func() { shapeId.SetFriction(1) })
	expectPanic(t, "a child that does not exist", func() { c.Child(c.ChildCount()) })
}

func TestCompoundsDoNotAllocate(t *testing.T) {
	c := pickCompound(1, 60, 1)
	worldId := createTestWorld(t)
	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	ground := CreateBody(worldId, &bodyDef)
	CreateBakedCompoundShape(ground, &shapeDef, c)
	bodyDef.Type = DynamicBody
	bodyDef.EnableSleep = false
	bodyDef.IsBullet = true
	for i := range 5 {
		bodyDef.Position = Vec3{X: float32(i) - 2, Y: 4}
		CreateHullShape(CreateBody(worldId, &bodyDef), &shapeDef, MakeCubeHull(0.3))
	}
	for range 240 {
		worldId.Step(1.0/60, 4)
	}
	if len(ground.GetContactData()) == 0 {
		t.Fatal("no box touches the compound")
	}

	proxy := ShapeProxy{Points: []Vec3{{Y: 5}, {Y: 5.5}}, Radius: 0.5}
	mover := &Capsule{Center1: Vec3{Y: 0.3}, Center2: Vec3{Y: 1.3}, Radius: 1}
	down := Vec3{X: 0.1, Y: -10}
	filter := DefaultQueryFilter()
	hits := 0
	onPlane := func(ShapeId, PlaneResult) bool { hits++; return true }
	frame := func() {
		worldId.Step(1.0/60, 4)
		if worldId.CastRayClosest(Vec3{Y: 5}, down, filter).Hit {
			hits++
		}
		if ShapeCastCompound(c, &ShapeCastInput{Proxy: proxy, Translation: down, MaxFraction: 1}).Hit {
			hits++
		}
		if OverlapCompound(c, TransformIdentity(), &proxy) {
			hits++
		}
		worldId.CollideMover(Vec3{}, mover, filter, onPlane)
	}
	if n := testing.AllocsPerRun(60, frame); n > 0 || hits < 3*61 {
		t.Errorf("a frame with a compound allocates %v times and hits %d times, want 0 and at least 183", n, hits)
	}
}

// A mesh with too few materials takes its last one, and not one of the next
// child.
func TestCompoundMeshTakesItsLastMaterial(t *testing.T) {
	mesh, err := CreateMesh(&MeshDef{
		Vertices:        []Vec3{{}, {Z: 1}, {X: 1}},
		Indices:         []int32{0, 1, 2},
		MaterialIndices: []uint8{3},
	})
	if err != nil {
		t.Fatal(err)
	}
	var materials [3]SurfaceMaterial
	for i := range materials {
		materials[i] = DefaultSurfaceMaterial()
		materials[i].UserMaterialId = uint64(i)
	}
	one := Vec3{X: 1, Y: 1, Z: 1}
	c, err := CreateCompound(&CompoundDef{
		Meshes:  []CompoundMeshDef{{Mesh: mesh, Transform: TransformIdentity(), Scale: one, Materials: materials[:2]}},
		Spheres: []CompoundSphereDef{{Sphere: Sphere{Center: Vec3{X: 0.5}, Radius: 0.1}, Material: materials[2]}},
	})
	if err != nil {
		t.Fatal(err)
	}
	hit := RayCastCompound(c, &RayCastInput{Origin: Vec3{X: 0.2, Y: 1, Z: 0.2}, Translation: Vec3{Y: -2}, MaxFraction: 1})
	if !hit.Hit || hit.ChildIndex != 0 || hit.MaterialIndex != 1 {
		t.Errorf("got child %d and material %d (hit %t), want child 0 and material 1", hit.ChildIndex, hit.MaterialIndex, hit.Hit)
	}

}

func TestCompoundQueriesStop(t *testing.T) {
	c := makeFloor(t, SphereShape, DefaultSurfaceMaterial())
	boxes, planes := 0, 0
	QueryCompound(c, c.AABB(), func(int) bool { boxes++; return false })
	collideMoverAndCompound(c, &Capsule{Center2: Vec3{Y: 1}, Radius: 1}, func(PlaneResult) bool { planes++; return false })
	if boxes != 1 || planes != 1 {
		t.Errorf("the queries call back %d and %d times after a stop, want 1 and 1", boxes, planes)
	}
}

func TestPairKeyKeepsEveryChild(t *testing.T) {
	a, b, child := splitPairKey(shapePairKey(maxShapes-1, 5, maxChildShapes-1))
	if a != 5 || b != maxShapes-1 || child != maxChildShapes-1 {
		t.Errorf("got %d, %d and %d, want 5, %d and %d", a, b, child, maxShapes-1, maxChildShapes-1)
	}
}
