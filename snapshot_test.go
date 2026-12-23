package b3

import (
	"bytes"
	"fmt"
	"reflect"
	"testing"
	"unsafe"
)

// createSnapshotScene adds to the worker scene every type of joint, a height
// field, bodies that sleep early and slots that are free.
func createSnapshotScene(t *testing.T, workerCount int) WorldId {
	t.Helper()
	worldId := createWorkerScene(workerCount)
	t.Cleanup(func() { DestroyWorld(worldId) })

	groundDef := DefaultBodyDef()
	groundDef.Name = "far ground"
	groundDef.Position = Vec3{X: 100}
	ground := CreateBody(worldId, &groundDef)
	shapeDef := DefaultShapeDef()
	shapeDef.Name = "plate"
	CreateHullShape(ground, &shapeDef, MakeOffsetBoxHull(40, 1, 40, Vec3{Y: -1}))
	fieldDef := HeightFieldDef{Heights: make([]float32, 16), Scale: Vec3{X: 1, Y: 1, Z: 1}, CountX: 4, CountZ: 4, MaxHeight: 1}
	field, err := CreateHeightField(&fieldDef)
	if err != nil {
		t.Fatal(err)
	}
	CreateHeightFieldShape(ground, &shapeDef, field)

	bodyDef := DefaultBodyDef()
	bodyDef.Type = DynamicBody
	for i := range 26 {
		bodyDef.Position = Vec3{X: 80 + float32(i), Y: 5}
		bodyA := CreateBody(worldId, &bodyDef)
		createSolverShape(bodyA, i, 0.3, false)
		bodyDef.Position.Z = 1
		bodyB := CreateBody(worldId, &bodyDef)
		createSolverShape(bodyB, i+1, 0.3, false)
		bodyDef.Position.Z = 0
		createTraceJoint(worldId, bodyA, bodyB, i, i)
	}
	for i := range 6 {
		bodyDef.Position = Vec3{X: 90 + float32(3*i), Y: 0.5, Z: 20}
		body := CreateBody(worldId, &bodyDef)
		CreateHullShape(body, &shapeDef, MakeBoxHull(0.5, 0.5, 0.5))
		if i == 2 {
			DestroyBody(body)
		}
	}
	return worldId
}

func stepAndHash(worldId WorldId, count int) []uint64 {
	var hashes []uint64
	for range count {
		worldId.Step(1.0/60, 4)
		hashes = append(hashes, worldId.Checksum())
	}
	return hashes
}

func TestRestoredWorldTakesTheSameSteps(t *testing.T) {
	defer func(threshold int) { serialBodyThreshold = threshold }(serialBodyThreshold)
	serialBodyThreshold = 0

	worldId := createSnapshotScene(t, 1)
	slept := false
	for _, stepCount := range []int{0, 40, 100} {
		stepAndHash(worldId, stepCount)
		w := getWorldFromId(worldId)
		slept = slept || len(w.sleepingSets) > 0
		var table geometryTable
		image := w.snapshot(&table)

		// The target has another content and another worker count.
		copyId := createWorkerScene(4)
		stepAndHash(copyId, 3)
		copied := getWorldFromId(copyId)
		decoded, err := decodeGeometryTable(table.encode())
		if err != nil {
			t.Fatal(err)
		}
		if err := copied.restore(image, decoded); err != nil {
			t.Fatal(err)
		}
		validateWorld(copied)
		if !bytes.Equal(copied.snapshot(decoded), image) {
			t.Fatal("the restored world gives another snapshot")
		}
		if events := copyId.GetContactEvents(); len(events.BeginEvents)+len(events.EndEvents)+len(events.HitEvents) != 0 {
			t.Error("the events of the old steps are still there")
		}

		if want, got := stepAndHash(worldId, 60), stepAndHash(copyId, 60); !reflect.DeepEqual(want, got) {
			t.Fatalf("after %d steps, the restored world takes other steps", stepCount)
		}
		if !bytes.Equal(copied.snapshot(decoded), w.snapshot(&table)) {
			t.Error("the hidden state differs after the steps")
		}
		DestroyWorld(copyId)
	}
	if !slept {
		t.Error("the scene has no sleeping bodies")
	}
}

// A step back in time in one world, as a rollback does it.
func TestRestoreInTheSameWorld(t *testing.T) {
	worldId := createSnapshotScene(t, 1)
	stepAndHash(worldId, 30)
	w := getWorldFromId(worldId)
	var table geometryTable
	image := w.snapshot(&table)
	hull := w.shapes[1].hull
	want := stepAndHash(worldId, 30)

	bodyDef := DefaultBodyDef()
	extra := CreateBody(worldId, &bodyDef)
	if err := w.restore(image, &table); err != nil {
		t.Fatal(err)
	}
	if extra.IsValid() {
		t.Error("a body from after the snapshot is still there")
	}
	if w.shapes[1].hull != hull {
		t.Error("the restored shape does not share the hull of the table")
	}
	if got := stepAndHash(worldId, 30); !reflect.DeepEqual(want, got) {
		t.Error("the second run takes other steps")
	}
}

func TestRestoreKeepsTheDebugShapes(t *testing.T) {
	live := map[ShapeId]bool{}
	worldDef := DefaultWorldDef()
	worldDef.CreateDebugShape = func(shapeId ShapeId) any {
		live[shapeId] = true
		return shapeId
	}
	worldDef.DestroyDebugShape = func(userShape any) { delete(live, userShape.(ShapeId)) }
	worldId := CreateWorld(&worldDef)
	defer DestroyWorld(worldId)

	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	body := CreateBody(worldId, &bodyDef)
	kept := CreateSphereShape(body, &shapeDef, &Sphere{Radius: 1})
	w := getWorldFromId(worldId)
	var table geometryTable
	changed := CreateSphereShape(body, &shapeDef, &Sphere{Radius: 3})
	image := w.snapshot(&table)
	changed.SetSphere(&Sphere{Radius: 4})
	CreateSphereShape(body, &shapeDef, &Sphere{Radius: 2})

	draw := DefaultDebugDraw()
	draw.DrawShapes = true
	worldId.Draw(&draw)
	if len(live) != 3 {
		t.Fatalf("got %d debug shapes, want 3", len(live))
	}
	if err := w.restore(image, &table); err != nil {
		t.Fatal(err)
	}
	if len(live) != 1 || !live[kept] || w.shapes[0].userShape != any(kept) {
		t.Errorf("got the debug shapes %v, want only %v", live, kept)
	}
}

// Damaged data gives an error, not a panic.
func TestDamagedSnapshot(t *testing.T) {
	source := createSnapshotScene(t, 1)
	stepAndHash(source, 20)
	var table geometryTable
	image := getWorldFromId(source).snapshot(&table)
	tableData := table.encode()

	target := createTestWorld(t)
	w := getWorldFromId(target)
	for size := 0; size < len(image); size += 1 + len(image)/500 {
		if w.restore(image[:size], &table) == nil {
			t.Fatalf("a snapshot with %d of %d bytes gives no error", size, len(image))
		}
	}
	if w.restore(append(bytes.Clone(image), 0), &table) == nil {
		t.Error("a snapshot with one more byte gives no error")
	}
	if w.restore(image, &geometryTable{}) == nil {
		t.Error("a snapshot without its geometry gives no error")
	}
	for size := 0; size < len(tableData); size += 1 + len(tableData)/500 {
		if _, err := decodeGeometryTable(tableData[:size]); err == nil {
			t.Fatalf("a table with %d of %d bytes gives no error", size, len(tableData))
		}
	}
	// A wrong byte can give a wrong value, but never a panic.
	for i := 0; i < len(image); i += 1 + len(image)/500 {
		damaged := bytes.Clone(image)
		damaged[i] ^= 0xff
		_ = w.restore(damaged, &table)
	}
	for i := 0; i < len(tableData); i += 1 + len(tableData)/500 {
		damaged := bytes.Clone(tableData)
		damaged[i] ^= 0xff
		_, _ = decodeGeometryTable(damaged)
	}

	// An edge that names a missing face or point is an error.
	for _, damage := range []func(*HullData){
		func(h *HullData) { h.edges[1].Face = uint8(len(h.planes)) },
		func(h *HullData) { h.edges[1].Origin = uint8(len(h.points)) },
	} {
		hull := MakeCubeHull(1)
		damage(hull)
		var table geometryTable
		table.add(hull)
		if _, err := decodeGeometryTable(table.encode()); err == nil {
			t.Error("a hull with a wrong edge gives no error")
		}
	}

	// The world is good again after a restore that works.
	if err := w.restore(image, &table); err != nil {
		t.Fatal(err)
	}
	if !reflect.DeepEqual(stepAndHash(target, 10), stepAndHash(source, 10)) {
		t.Error("the restored world takes other steps")
	}
}

// notInSnapshot lists the fields that a snapshot leaves out on purpose. The
// test below fails for a new field that is neither here nor in the codec.
var notInSnapshot = map[string]bool{
	"world.recording": true,
	// The columns are a copy that the snapshot builds again.
	"HullData.columns": true,
	// These belong to the application.
	"world.userData": true, "body.userData": true, "shape.userData": true, "joint.userData": true,
	"world.frictionCallback": true, "world.restitutionCallback": true, "world.customFilterCallback": true,
	"world.preSolveCallback": true, "world.createDebugShape": true, "world.destroyDebugShape": true,
	"shape.userShape": true, "world.drawnBodies": true, "world.drawnJoints": true, "world.drawnContacts": true,
	"world.drawnIslands": true,

	// These belong to the slot of the world.
	"world.generation": true, "world.worldId": true, "world.inUse": true, "world.locked": true,

	// The events and the counters of the last step.
	"world.bodyMoveEvents": true, "body.bodyMoveIndex": true, "world.sensorBeginEvents": true,
	"world.contactBeginEvents": true, "world.contactHitEvents": true, "world.jointEvents": true,
	"world.contactEndEvents": true, "world.sensorEndEvents": true, "world.endEventIndex": true,
	"world.recycledContactCount": true, "world.satCallCount": true, "world.satCacheHitCount": true,
	"world.manifoldCounts": true, "world.toiIterations": true, "world.profile": true,

	// The memory that a step uses.
	"world.collideContacts": true, "world.splitParents": true, "world.bullets": true, "world.executor": true,
	"world.solver": true, "world.stepContext": true, "world.workerContexts": true, "world.wideConstraints": true,
	"world.wideManifolds": true, "world.overflowConstraints": true, "world.overflowManifolds": true,
	"world.hitContacts": true, "world.hitVelocities": true, "world.loadedJoints": true,
	"graphColor.meshOrder": true, "graphColor.constraints": true,
	"broadPhase.pairKeys": true, "broadPhase.crossSeeds": true, "broadPhase.staticSeeds": true,
	"broadPhase.movedSiblings": true, "broadPhase.rebuildPending": true,
	"DynamicTree.swapNodes": true, "DynamicTree.leafNodes": true, "DynamicTree.leafIndices": true,
	"DynamicTree.leafCenters": true,

	// The codec makes these from the type of the joint. The solvers and the
	// geometry have cases of their own.
	"joint.solver": true, "joint.flat": true, "joint.copied": true, "shape.geometry": true,
	"compoundChild.geometry": true,
}

// fillFields gives another value to each field that a snapshot must hold.
func fillFields(t *testing.T, v reflect.Value, next *int) {
	*next++
	switch v.Kind() {
	case reflect.Bool:
		v.SetBool(true)
	case reflect.Int, reflect.Int8, reflect.Int32:
		v.SetInt(int64(*next%100 + 1))
	case reflect.Uint8, reflect.Uint16, reflect.Uint32, reflect.Uint64:
		v.SetUint(uint64(*next%100 + 1))
	case reflect.Float32:
		v.SetFloat(float64(*next) + 0.5)
	case reflect.String:
		v.SetString("name")
	case reflect.Slice:
		v.Set(reflect.MakeSlice(v.Type(), 2, 2))
		fallthrough
	case reflect.Array:
		for i := range v.Len() {
			fillFields(t, v.Index(i), next)
		}
	case reflect.Struct:
		for i := range v.NumField() {
			field := v.Type().Field(i)
			if field.Name == "_" || notInSnapshot[v.Type().Name()+"."+field.Name] {
				continue
			}
			// reflect does not set a field that is not exported.
			settable := reflect.NewAt(field.Type, unsafe.Pointer(v.Field(i).UnsafeAddr())).Elem()
			fillFields(t, settable, next)
		}
	default:
		t.Errorf("the snapshot test cannot fill a %v: add the field to the codec or to notInSnapshot", v.Type())
	}
}

func checkFields[T any](t *testing.T, code func(*codec, *T), want *T) {
	t.Helper()
	got, next := new(T), 0
	fillFields(t, reflect.ValueOf(want).Elem(), &next)
	writer := codec{geometries: &geometryTable{}}
	code(&writer, want)
	reader := codec{data: writer.data, decoding: true, geometries: writer.geometries}
	code(&reader, got)
	if reader.failed || len(reader.data) != 0 {
		t.Errorf("%T does not read what it wrote", *want)
	}
	if !reflect.DeepEqual(got, want) {
		t.Errorf("%T loses a field:\n got %+v\nwant %+v", *want, got, want)
	}
}

func TestSnapshotHoldsEveryField(t *testing.T) {
	bodies := func(w *world) {
		for i := range w.bodies {
			w.bodies[i].bodyMoveIndex = nullIndex
		}
	}
	// A filled world has shapes without a type, so its shapes get one.
	checkFields(t, func(c *codec, w *world) {
		if !c.decoding {
			bodies(w)
			for i := range w.shapes {
				w.shapes[i].geometry = geometry{shapeType: SphereShape, sphere: Sphere{Radius: 1}}
			}
		}
		c.world(w)
	}, &world{})
	checkFields(t, (*codec).hullData, &HullData{})
	checkFields(t, (*codec).meshData, &MeshData{})
	checkFields(t, (*codec).heightFieldData, &HeightFieldData{})
	checkFields(t, func(c *codec, d *CompoundData) {
		if !c.decoding {
			for i := range d.children {
				d.children[i].geometry = geometry{shapeType: CapsuleShape, capsule: Capsule{Center1: Vec3{X: 1}, Center2: Vec3{Y: 2}, Radius: 3}}
			}
		}
		c.compoundData(d)
	}, &CompoundData{})

	for jointType := JointType(0); ; jointType++ {
		solver := newJointSolver(jointType)
		if solver == nil {
			if jointType != 13 {
				t.Errorf("got %d types of joint, want 13", jointType)
			}
			break
		}
		if solver.jointType() != jointType {
			t.Errorf("the solver of type %d has the type %d", jointType, solver.jointType())
		}
		if jointType == FilterJoint {
			continue
		}
		next := 0
		fillFields(t, reflect.ValueOf(solver).Elem(), &next)
		var writer codec
		solver.code(&writer)
		got, reader := newJointSolver(jointType), codec{data: writer.data, decoding: true}
		got.code(&reader)
		if reader.failed || len(reader.data) != 0 || !reflect.DeepEqual(got, solver) {
			t.Errorf("%T loses a field:\n got %+v\nwant %+v", solver, got, solver)
		}
	}
}

func TestSnapshotAPI(t *testing.T) {
	worldId := createSnapshotScene(t, 1)
	stepAndHash(worldId, 30)
	snapshot := worldId.GetSnapshot()
	want := stepAndHash(worldId, 30)

	decoded, err := DecodeSnapshot(snapshot.Encode())
	if err != nil {
		t.Fatal(err)
	}
	for name, s := range map[string]*Snapshot{"memory": snapshot, "decoded": decoded} {
		created, err := CreateWorldFromSnapshot(s, 2)
		if err != nil {
			t.Fatal(err)
		}
		if got := stepAndHash(created, 30); !reflect.DeepEqual(want, got) {
			t.Errorf("%s: the created world takes other steps", name)
		}
		DestroyWorld(created)

		// The steps after a restore must not change the snapshot.
		for range 2 {
			if err := worldId.RestoreFromSnapshot(s); err != nil {
				t.Fatal(err)
			}
			if got := stepAndHash(worldId, 30); !reflect.DeepEqual(want, got) {
				t.Errorf("%s: the restored world takes other steps", name)
			}
		}
	}
}

func TestSnapshotSharesTheGeometry(t *testing.T) {
	worldId := createTestWorld(t)
	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	body := CreateBody(worldId, &bodyDef)
	mesh, err := CreateBoxMesh(Vec3{}, Vec3{X: 1, Y: 1, Z: 1}, false)
	if err != nil {
		t.Fatal(err)
	}
	shape := CreateMeshShape(body, &shapeDef, mesh, Vec3{X: 1, Y: 1, Z: 1})

	// The hull of the compound is in no other shape.
	compound, err := CreateCompound(&CompoundDef{Hulls: []CompoundHullDef{
		{Hull: MakeCubeHull(2), Transform: TransformIdentity(), Material: DefaultSurfaceMaterial()},
	}})
	if err != nil {
		t.Fatal(err)
	}
	CreateBakedCompoundShape(body, &shapeDef, compound)
	// Two hulls with the same content.
	first := CreateHullShape(body, &shapeDef, MakeCubeHull(1))
	second := CreateHullShape(body, &shapeDef, MakeCubeHull(1))

	snapshot := worldId.GetSnapshot()
	if err := worldId.RestoreFromSnapshot(snapshot); err != nil {
		t.Fatal(err)
	}
	if shape.GetMesh().Data != mesh {
		t.Error("the restored shape has a copy of the mesh")
	}

	decoded, err := DecodeSnapshot(snapshot.Encode())
	if err != nil {
		t.Fatal(err)
	}
	if err := worldId.RestoreFromSnapshot(decoded); err != nil {
		t.Fatal(err)
	}
	if shape.GetMesh().Data == mesh {
		t.Error("the decoded snapshot depends on the old mesh")
	}
	if first.GetHull() != second.GetHull() {
		t.Error("the bytes hold two equal hulls")
	}
}

func TestDecodeDamagedSnapshot(t *testing.T) {
	worldId := createSnapshotScene(t, 1)
	stepAndHash(worldId, 5)
	image := worldId.GetSnapshot().Encode()

	damaged := map[string][]byte{"empty": nil, "cut": image[:len(image)-1], "header only": image[:snapshotHeaderSize]}
	for _, offset := range []int{0, snapshotChecksumOffset, snapshotVersionOffset, snapshotSizeOffset, snapshotHeaderSize, len(image) - 1} {
		data := bytes.Clone(image)
		data[offset] ^= 1
		damaged[fmt.Sprintf("byte %d", offset)] = data
	}
	for name, data := range damaged {
		if _, err := DecodeSnapshot(data); err == nil {
			t.Errorf("%s: no error from DecodeSnapshot", name)
		}
	}

	// An empty snapshot changes no world and makes none.
	before, worldCount := worldId.Checksum(), GetWorldCount()
	for _, empty := range []*Snapshot{nil, {}} {
		if worldId.RestoreFromSnapshot(empty) == nil {
			t.Error("no error from RestoreFromSnapshot")
		}
		if _, err := CreateWorldFromSnapshot(empty, 1); err == nil {
			t.Error("no error from CreateWorldFromSnapshot")
		}
	}
	if worldId.Checksum() != before || GetWorldCount() != worldCount {
		t.Error("the empty snapshot changed a world")
	}
}
