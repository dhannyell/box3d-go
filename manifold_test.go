package b3

import "testing"

func traceFindIncidentFace(a *traceArgs) []float32 {
	normal := a.v3()
	hull := a.hull()
	if hull == nil {
		return []float32{0}
	}
	var out []float32
	for i := range hull.Points() {
		out = append(out, flat(findIncidentFace(hull, normal, i))...)
	}
	return out
}

func traceClipPolygon(a *traceArgs) []float32 {
	refPlane := a.plane()
	var planes [3]Plane
	for i := range planes {
		planes[i] = a.plane()
	}
	count := int(a.f())
	polygon := make([]clipVertex, count)
	for i := range polygon {
		position := a.v3()
		polygon[i] = clipVertex{
			position:   position,
			separation: planeSeparation(refPlane, position),
			pair:       makeFeaturePair(featureShapeB, 2*i, featureShapeB, 2*((i+1)%count)),
		}
	}

	var out []float32
	for i, plane := range planes {
		polygon = clipPolygon(nil, polygon, plane, 200+i, refPlane)
		out = append(out, flat(len(polygon))...)
		for _, v := range polygon {
			ids := uint64(v.pair.id())<<32 | uint64(v.pair.flip().id())
			out = append(out, flat(v.position, v.separation, ids)...)
		}
		if len(polygon) < 3 {
			break
		}
	}
	return out
}

// convex reads a box or a cloud.
func (a *traceArgs) convex() *HullData {
	count := int(a.f())
	if count == 0 {
		return MakeTransformedBoxHull(a.f(), a.f(), a.f(), a.transform())
	}
	points := make([]Vec3, count)
	for i := range points {
		points[i] = a.v3()
	}
	hull, err := CreateHull(points, MaxHullVertices)
	if err != nil {
		panic(err)
	}
	return hull
}

func flatManifold(m LocalManifold) []float32 {
	out := flat(m.PointCount)
	if m.PointCount > 0 {
		out = append(out, flat(m.Normal)...)
	}
	for _, p := range m.Points[:m.PointCount] {
		out = append(out, flat(p.Point, p.Separation, uint64(p.Pair.id()))...)
	}
	return out
}

func traceCollideSpheres(a *traceArgs) []float32 {
	return flatManifold(CollideSpheres(a.sphere(), a.sphere(), a.transform()))
}

func traceCollideCapsuleAndSphere(a *traceArgs) []float32 {
	return flatManifold(CollideCapsuleAndSphere(a.capsule(), a.sphere(), a.transform()))
}

func traceCollideCapsules(a *traceArgs) []float32 {
	return flatManifold(CollideCapsules(a.capsule(), a.capsule(), a.transform()))
}

func traceCollideHullAndSphere(a *traceArgs) []float32 {
	hull, sphere := a.convex(), a.sphere()
	var cache SimplexCache
	var out []float32
	for range 3 {
		out = append(out, flatManifold(CollideHullAndSphere(hull, sphere, a.transform(), &cache))...)
		out = append(out, float32(cache.Count))
	}
	return out
}

func traceCollideHullAndCapsule(a *traceArgs) []float32 {
	hull, capsule := a.convex(), a.capsule()
	var cache SimplexCache
	var out []float32
	for range 3 {
		out = append(out, flatManifold(CollideHullAndCapsule(hull, capsule, a.transform(), &cache))...)
		out = append(out, float32(cache.Count))
	}
	return out
}

func traceSeparatingAxis(a *traceArgs) []float32 {
	hullA, hullB := a.convex(), a.convex()
	transform := a.transform()
	var out []float32
	for _, earlyReturn := range []bool{false, true} {
		q := computeSeparatingAxis(hullA, hullB, transform, earlyReturn)
		for _, axis := range []separatingAxis{q.faceA, q.faceB, q.edge} {
			out = append(out, flat(axis.normal, axis.separation, axis.indexA, axis.indexB)...)
		}
		out = append(out, float32(q.separatedFeature))
	}
	return out
}

func traceCollideHulls(a *traceArgs) []float32 {
	hullA, hullB := a.convex(), a.convex()
	manual := SeparatingFeature(a.f())
	var cache SATCache
	var out []float32
	for range 4 {
		if manual != InvalidAxis {
			cache = SATCache{Type: manual}
		}
		out = append(out, flatManifold(CollideHulls(hullA, hullB, a.transform(), &cache))...)
		out = append(out, flat(cache.Separation, int(cache.Type), int(cache.IndexA), int(cache.IndexB), cache.Hit)...)
	}
	return out
}

func (a *traceArgs) triangle() *[3]Vec3 { return &[3]Vec3{a.v3(), a.v3(), a.v3()} }

func flatTriangleManifold(m TriangleManifold) []float32 {
	out := flat(len(m.Points))
	if len(m.Points) == 0 {
		return out
	}
	out = append(out, flat(m.Normal)...)
	for _, p := range m.Points {
		out = append(out, flat(p.Point, p.Separation, uint64(p.Pair.id()))...)
	}
	return append(out, float32(m.Feature))
}

func traceCollideTriangleAndSphere(a *traceArgs) []float32 {
	sphere := a.sphere()
	return flatTriangleManifold(CollideTriangleAndSphere(a.triangle(), sphere, nil))
}

func traceCollideTriangleAndCapsule(a *traceArgs) []float32 {
	capsule := a.capsule()
	var cache SimplexCache
	var out []float32
	for range 3 {
		out = append(out, flatTriangleManifold(CollideTriangleAndCapsule(a.triangle(), capsule, &cache, nil))...)
		out = append(out, float32(cache.Count))
	}
	return out
}

func traceCollideTriangleAndHull(a *traceArgs) []float32 {
	hull := a.convex()
	manual := SeparatingFeature(a.f())
	speculative := a.f() != 0
	var cache SATCache
	var out []float32
	for range 4 {
		if manual != InvalidAxis {
			cache = SATCache{Type: manual}
		}
		m := CollideTriangleAndHull(a.triangle(), hull, &cache, speculative, nil)
		out = append(out, flatTriangleManifold(m)...)
		out = append(out, flat(cache.Separation, int(cache.Type), int(cache.IndexA), int(cache.IndexB), cache.Hit)...)
	}
	return out
}

// createGeometry adds a sphere, a capsule or a hull to a body.
func (a *traceArgs) createGeometry(body BodyId, options int) {
	var g geometry
	switch a.f() {
	case 0:
		g = geometry{shapeType: SphereShape, sphere: *a.sphere()}
	case 1:
		g = geometry{shapeType: CapsuleShape, capsule: *a.capsule()}
	default:
		g = geometry{shapeType: HullShape, hull: a.convex()}
	}
	def := DefaultShapeDef()
	def.BaseMaterial.Friction = a.f()
	def.BaseMaterial.Restitution = a.f()
	def.BaseMaterial.RollingResistance = a.f()
	def.BaseMaterial.TangentVelocity = a.v3()
	def.EnableHitEvents = options&4 != 0
	def.EnablePreSolveEvents = options&8 == 0
	if options&16 != 0 {
		// A convex shape uses the first one.
		def.Materials = []SurfaceMaterial{def.BaseMaterial, DefaultSurfaceMaterial()}
		def.BaseMaterial.Friction = 9
	}
	switch g.shapeType {
	case SphereShape:
		CreateSphereShape(body, &def, &g.sphere)
	case CapsuleShape:
		CreateCapsuleShape(body, &def, &g.capsule)
	default:
		CreateHullShape(body, &def, g.hull)
	}
}

func flatContact(c *contact) []float32 {
	out := flat(
		uint64(c.flags), c.friction, c.restitution, c.rollingResistance, c.tangentVelocity, len(c.manifolds),
	)
	for i := range c.manifolds {
		m := &c.manifolds[i]
		out = append(out, flat(m.Normal, m.TwistImpulse, m.FrictionImpulse, m.RollingImpulse, m.PointCount)...)
		for _, p := range m.Points[:m.PointCount] {
			out = append(out, flat(
				p.AnchorA, p.AnchorB, p.Separation, p.NormalImpulse, p.TotalNormalImpulse, p.NormalVelocity,
				uint64(p.FeatureId), p.Persisted,
			)...)
		}
	}
	return out
}

func traceUpdateContact(a *traceArgs) []float32 {
	worldDef := DefaultWorldDef()
	worldId := CreateWorld(&worldDef)
	defer DestroyWorld(worldId)
	w := getWorldFromId(worldId)

	options := int(a.f())
	var preSolve []float32
	if options&1 != 0 {
		worldId.SetPreSolveCallback(func(_, _ ShapeId, point Pos, normal Vec3) bool {
			preSolve = flat(point, normal)
			return point.X < 0.25
		})
	}
	var sims [2]*bodySim
	for i := range sims {
		def := DefaultBodyDef()
		if i == 1 || options&2 == 0 {
			def.Type = DynamicBody
		}
		a.createGeometry(CreateBody(worldId, &def), options)
	}
	for i := range sims {
		sims[i] = w.bodySim(&w.bodies[i])
	}
	w.createContact(&w.shapes[1], &w.shapes[0], 0)
	c := &w.contacts[0]
	simA, simB := sims[c.edges[0].bodyId], sims[c.edges[1].bodyId]

	move := func(sim *bodySim, transform Transform) {
		sim.transform = transform
		sim.center = TransformPoint(transform, sim.localCenter)
	}
	poseA := a.transform()
	var poses [4]Transform
	for i := range poses {
		poses[i] = a.transform()
	}
	smallMove := a.transform()

	var out []float32
	for i, pose := range poses {
		move(sims[0], poseA)
		move(sims[1], MulTransforms(poseA, pose))
		if i == 2 {
			for j := range w.shapes {
				w.shapes[j].flags &^= enableHitEvents
				w.shapes[j].firstMaterial().RollingResistance = 0
			}
		}
		c.flags |= relativeTransformValid
		c.cachedRotationA, c.cachedRotationB = simA.transform.Q, simB.transform.Q
		preSolve = make([]float32, 6)
		out = append(out, flat(w.updateContact(c, simA, simB, &w.workerContexts[0].meshScratch))...)
		out = append(out, preSolve...)
		out = append(out, flatContact(c)...)

		for j := range c.manifolds {
			m := &c.manifolds[j]
			m.TwistImpulse = 0.5 + float32(i)
			m.FrictionImpulse = Vec3{X: 1, Y: 2, Z: float32(i)}
			m.RollingImpulse = Vec3{X: 3, Y: float32(i), Z: 4}
			for k := range m.PointCount {
				p := &m.Points[k]
				p.baseSeparation = p.Separation
				p.NormalImpulse = float32(10*i + k + 1)
				p.TotalNormalImpulse = 7
				p.NormalVelocity = -2
			}
		}
		moved := sims[1].transform
		move(sims[1], Transform{P: moved.P.Add(smallMove.P), Q: MulQuat(smallMove.Q, moved.Q)})
		awakeSims, staticSims := w.fixedSets[awakeSet].bodySims, w.fixedSets[staticSet].bodySims

		// The first call does nothing, because the flag is not set.
		c.prepareRecycledContact(awakeSims, staticSims)
		if len(c.manifolds) > 0 {
			out = append(out, c.manifolds[0].Points[0].Separation)
		}
		c.flags |= simRecycled
		c.prepareRecycledContact(awakeSims, staticSims)
		out = append(out, flatContact(c)...)
		for j := range c.manifolds {
			for k := range c.manifolds[j].Points {
				c.manifolds[j].Points[k].NormalVelocity = -2
			}
		}
	}
	return out
}

// A step runs these for every pair of shapes that are close.
func TestCollideDoesNotAllocate(t *testing.T) {
	box := MakeCubeHull(0.5)
	sphere := &Sphere{Radius: 0.5}
	capsule := &Capsule{Center1: Vec3{X: -0.3}, Center2: Vec3{X: 0.3}, Radius: 0.5}
	touching := Transform{P: Vec3{Y: 0.99}, Q: QuatIdentity()}
	triangle := &[3]Vec3{{X: -1, Y: -0.49, Z: -1}, {X: -1, Y: -0.49, Z: 1}, {X: 1, Y: -0.49, Z: -1}}
	points := make([]LocalManifoldPoint, 16)
	single := func(m TriangleManifold) LocalManifold { return LocalManifold{PointCount: len(m.Points)} }
	for name, collide := range map[string]func() LocalManifold{
		"hulls":           func() LocalManifold { return CollideHulls(box, box, touching, nil) },
		"hull, sphere":    func() LocalManifold { return CollideHullAndSphere(box, sphere, touching, nil) },
		"hull, capsule":   func() LocalManifold { return CollideHullAndCapsule(box, capsule, touching, nil) },
		"capsules":        func() LocalManifold { return CollideCapsules(capsule, capsule, touching) },
		"capsule, sphere": func() LocalManifold { return CollideCapsuleAndSphere(capsule, sphere, touching) },
		"triangle, sphere": func() LocalManifold {
			return single(CollideTriangleAndSphere(triangle, sphere, points))
		},
		"triangle, capsule": func() LocalManifold {
			return single(CollideTriangleAndCapsule(triangle, capsule, nil, points))
		},
		"triangle, hull": func() LocalManifold {
			return single(CollideTriangleAndHull(triangle, box, nil, true, points))
		},
	} {
		if collide().PointCount == 0 {
			t.Errorf("%s: no contact", name)
		}
		if n := testing.AllocsPerRun(10, func() { collide() }); n != 0 {
			t.Errorf("%s: %v allocations", name, n)
		}
	}
}

// A contact that starts and stops touching uses its memory again.
func TestUpdateContactDoesNotAllocate(t *testing.T) {
	worldId := createTestWorld(t)
	w := getWorldFromId(worldId)
	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	bodyDef.Type = DynamicBody
	for range 2 {
		CreateHullShape(CreateBody(worldId, &bodyDef), &shapeDef, MakeCubeHull(0.5))
	}
	w.createContact(&w.shapes[0], &w.shapes[1], 0)
	a, b := w.bodySim(&w.bodies[0]), w.bodySim(&w.bodies[1])
	if n := testing.AllocsPerRun(10, func() {
		for _, height := range []float32{0.99, 2} {
			b.transform.P.Y = height
			if touching := w.updateContact(&w.contacts[0], a, b, &w.workerContexts[0].meshScratch); touching != (height < 1) {
				t.Errorf("at height %v: touching is %v", height, touching)
			}
		}
	}); n != 0 {
		t.Errorf("an update allocates %v times, want 0", n)
	}
}

func TestCollideHullsRejectsAnotherCache(t *testing.T) {
	defer func() {
		if recover() == nil {
			t.Error("a cache with ClosestPointsAxis must panic")
		}
	}()
	box := MakeCubeHull(0.5)
	CollideHulls(box, box, TransformIdentity(), &SATCache{Type: ClosestPointsAxis})
}
