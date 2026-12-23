# Known differences from Box3D

`box3d-go` follows the formulation of Box3D at commit `804557eb`. This ledger
lists the places where the Go language or deterministic execution requires a
different implementation. If the Go code differs from the reference and there
is no entry here, treat it as a bug.

An entry is required for every line marked T2 in [PORTING.md](PORTING.md).
Entries are append-only. Numbering is sequential and never reused. A resolved
divergence keeps its number and gains a `Resolved` line.

## Entries

### D-001 A tolerance is a typed constant

- File: constants.go (upstream include/box3d/constants.h)
- Tier: T2
- Reason: the reference spells a tolerance as a macro over a run-time scale.
- Behaviour: each tolerance is a `float32` constant, rounded at each step as in
  C.
- Test: TestConstantsMatchTheReference in math_test.go

### D-002 A length is a meter

- File: constants.go (upstream `b3SetLengthUnitsPerMeter`)
- Tier: T2
- Reason: the setter rescales every tolerance from a mutable global. Two peers
  that set it differently compute different worlds from the same input, and
  nothing reports the mismatch.
- Behaviour: the setter and the getter do not cross. A length is a meter.
- Test: TestConstantsMatchTheReference in math_test.go

### D-003 An assertion of the public math becomes a panic, or goes

- File: math.go, sphere.go, capsule.go, hull.go, distance.go (upstream
  `B3_ASSERT` and `B3_VALIDATE`)
- Tier: T2
- Reason: a release build of the reference compiles its assertions out and
  returns a wrong result. Go has no such switch.
- Behaviour: `MakeQuatFromAxisAngle` and `ComputeQuatBetweenUnitVectors` panic
  on a vector that is not a unit vector. The interpolations and the twist and
  swing angles run inside the solver and check nothing, as in a release build
  of the reference.
  The ray casts panic on a ray that is not valid, and the hull constructors on
  a size, a side count or a transform that is not valid. The distance functions
  panic on a proxy without points, with more than `MaxHullVertices` points, or
  with a negative radius.
- Test: TestRotationConstructorsRejectLongVectors and
  TestRayCastsRejectInvalidRays in math_test.go,
  TestHullConstructorsRejectInvalidArguments in hull_test.go,
  TestShapeDistanceRejectsAnInvalidProxy in distance_test.go

### D-004 The world position has one precision

- File: math.go (upstream `b3Pos` and `b3WorldTransform`)
- Tier: T2
- Reason: the large world mode of the reference does not cross.
- Behaviour: `Pos` and `WorldTransform` are aliases of `Vec3` and `Transform`.
  The functions that cross between the two precisions, such as `b3SubPos` and
  `b3InvMulWorldTransforms`, do not cross. Without the large world mode they
  compute the same bits as `Sub` and `InvMulTransforms`, which take their
  place.
- Test: none. The aliases are checked by the compiler.

### D-005 A hull keeps its arrays in slices

- File: hull.go (upstream `b3HullData` and `b3BoxHull`)
- Tier: T2
- Reason: the reference keeps a hull in one block of bytes and finds each array
  with an offset. In Go that takes `unsafe` at every access, and a measurement
  of the support query and of an edge walk found no gain.
- Behaviour: `HullData` holds one slice for each array, and a box is a
  `HullData` too. A hull does not change after its creation, so
  `b3CloneHull` and `b3DestroyHull` do not cross: share the pointer instead.
  The version and the hash land with their first readers. The copies of the
  vertices and the normals by component do not cross: only a vector
  implementation needs them.
- Test: TestMathConformance in conformance_test.go

### D-006 CreateHull says why it fails

- File: hull.go (upstream `b3CreateHull`)
- Tier: T2
- Reason: the reference returns NULL, and writes to a log when the hull has too
  many faces or edges.
- Behaviour: `CreateHull` returns `ErrDegenerateHull` or `ErrHullTooComplex`. A
  coordinate that is not finite is an error. So is a cone face whose neighbors
  have no area, where the reference asserts.
- Test: TestCreateHullExplainsItsFailures in hull_test.go

### D-007 The definitions leave out the callbacks of a host

- File: types.go (upstream `b3WorldDef`)
- Tier: T2
- Reason: the port owns its workers, and a callback that a Go closure can carry
  needs no context pointer.
- Behaviour: `WorldDef` has no task callbacks. A callback takes no context. The
  worker count lands with the executor.
  The padding of `b3SurfaceMaterial` does not cross.
- Test: TestMathConformance in conformance_test.go

### D-008 An invalid call on a world panics

- File: world.go, body.go, shape.go (upstream `B3_CHECK_INPUT_RETURN`)
- Tier: T2
- Reason: the reference asserts in a debug build. In a release build it returns
  a null id, or reads the memory of an object that is gone.
- Behaviour: a definition that does not come from its Default function, a value
  that is not valid, a stale id and a change during a step panic, and the world
  does not change. `Step` also panics when a velocity overflows, or when a body
  still waits for `ApplyMassFromShapes`. That world cannot be used again. `CreateTransformedHullShape` returns an error instead of a
  null id. `CreateWorld` returns a null id when the registry is full, as in the
  reference. `WorldId.IsValid` is false for a slot that never held a world.
- Test: TestInvalidCallsPanic, TestOldIdsStopWorking and
  TestFlatHullShapeLeavesTheBody in world_test.go

### D-009 A shape shares its hull and keeps its name

- File: shape.go, body.go (upstream `b3AddHullToDatabase` and `b3AddName`)
- Tier: T2
- Reason: the reference copies each hull into a counted map of the world, so
  that the caller can free it, and each name into a cache that recording uses.
  In Go the garbage collector frees both, and a hull does not change.
- Behaviour: a shape holds the pointer of the caller. Two equal hulls stay two
  hulls. A body and a shape hold their name as a string.
- Test: TestMathConformance in conformance_test.go

### D-010 The state hash is public

- File: checksum.go (upstream `b3HashWorldState`)
- Tier: T1
- Reason: the reference keeps the hash for its recordings. A replay or a network
  game needs it to find the step where two worlds differ.
- Behaviour: `Checksum` returns the same value as the reference. It covers the
  pose and the velocity of each body, not the shapes.
- Test: TestMathConformance in conformance_test.go

### D-011 The collide functions return the manifold

- File: convex_manifold.go, triangle_manifold.go (upstream `b3CollideSpheres`
  and the others)
- Tier: T2
- Reason: the reference writes to a manifold and a point buffer of the caller,
  and returns nothing when the capacity is too small. Two convex shapes never
  have more than four points.
- Behaviour: each function returns a `LocalManifold` with room for four points,
  and does not allocate. The caches can be nil. A `SATCache` with a type that
  is not for these shapes panics, where the reference asserts. A contact with
  a triangle can have more points, so it is a `TriangleManifold` with a slice.
  The caller can give the memory. A small buffer grows, where the reference
  drops points. A manual axis does not count as a cache hit.
- Test: TestCollideDoesNotAllocate and TestCollideHullsRejectsAnotherCache in
  manifold_test.go

### D-012 A contact owns its manifolds

- File: contact.go (upstream `b3ResizeContactManifolds` and `b3AddType`)
- Tier: T2
- Reason: the reference takes manifolds from shared pools behind a lock. In Go
  a slice does the same, and no worker waits. It also fills a table with the
  pairs of shape types at the start.
- Behaviour: a contact slot keeps its memory for its next contact. An order of
  the shape types replaces the table. The pre-solve callback takes no context.
  `ContactId.GetData` panics for a stale id, as in D-008.
- Test: TestUpdateContactDoesNotAllocate in manifold_test.go

### D-013 The tree callbacks are closures

- File: dynamic_tree.go (upstream `b3DynamicTree_Query` and the others)
- Tier: T2
- Reason: a closure holds the context of the caller. The reference stops to
  look when its stack of 512 nodes is full.
- Behaviour: a callback receives its input by value, so that a cast does not
  allocate. `QueryClosest` returns the distance, where the reference writes to
  a pointer. The stack grows when a tree is deep, and a rebuild recurses. A box
  that is not valid and a proxy id that is not in use panic, as in D-008.
- Test: TestDynamicTreeDoesNotAllocate in dynamic_tree_test.go

### D-014 One worker finds the pairs in one pass

- File: broad_phase.go (upstream `b3GatherCrossSeeds`, `b3SelfPairsTask` and
  `b3FlushCandidatePairs`)
- Tier: T2
- Reason: the reference splits the search into seeds and lists for its workers,
  and tests the pairs in groups of 32 so that it can prefetch them. The port has
  one worker yet, and Go has no prefetch.
- Behaviour: the same pairs, because the keys are sorted before the contacts
  appear. The custom filter sees them in another order, and takes no context.
  The split comes back with the executor.
- Test: TestMathConformance in conformance_test.go
- Resolved: the workers split the search with the seeds and the moved siblings
  of the reference. The groups of 32 and the prefetch stay out. Test:
  TestStepIsWorkerCountIndependent in world_test.go

### D-015 A split keeps the first body as the root

- File: island.go, solver_set.go (upstream `b3SplitIsland` and
  `b3DestroySolverSet`)
- Tier: T2
- Reason: the reference balances its union-find by rank, and counts the
  contacts of each new island to reserve their memory. The port does not need
  either: a slot of an island or of a sleeping set keeps its memory.
- Behaviour: the same islands in the same order. Bodies that sleep and wake
  again do not allocate.
- Test: TestMathConformance in conformance_test.go and TestSleepDoesNotAllocate
  in world_test.go

### D-016 The contact solver shares more code

- File: contact_solver.go, contact_solver_wide.go, solver.go (upstream
  `b3PrepareConstraintW`, `b3StoreImpulsesW` and `b3BeginSolve`)
- Tier: T2
- Reason: the reference repeats the update of a recycled contact in its wide
  form, stores constraints and manifolds in one stream of bytes, and gathers
  with a transpose. The port calls the scalar update, keeps two slices, and
  gathers lane by lane. The velocities for the hit events are saved only when a
  shape asks for them.
- Behaviour: the same impulses and velocities, bit for bit.
- Test: TestMathConformance in conformance_test.go

### D-017 The continuous stage has its own file

- File: continuous.go (upstream `b3SolveContinuous`)
- Tier: T2
- Reason: the reference marks a bullet with `b3_enlargeBulletBounds` and gives
  its new boxes to the tree later. The port tests the boxes of every fast
  bullet, so it needs no flag. The reference also counts the iterations for its
  profile, which the port does not have yet.
- Behaviour: the same poses, velocities and trees, bit for bit.
- Test: TestMathConformance in conformance_test.go

### D-018 A joint keeps its slot, and each type has its own id

- File: joint.go and the files of the joint types (upstream `b3Joint`, `b3JointSim` and
  `b3GetJointSimCheckType`)
- Tier: T2
- Reason: the reference moves the solver data of a joint between the sets and
  the colors, and keeps every type in one union. Go has no union. The port keeps
  the data in one place, and the sets and the colors hold joint ids, as they do
  for the contacts. The part of one type is behind an interface. A
  `RevoluteJointId` is a `JointId` with the functions of a hinge, so the
  compiler finds a call for another type. The port also refuses a negative
  stiffness, damping or motor limit, which the reference accepts in some
  definitions.
- Behaviour: the same impulses, islands, sets and events, bit for bit. These
  parts look wrong in the reference, and the port keeps them: a joint in the
  overflow color never makes a joint event; the linear separations of a
  prismatic joint and of a wheel joint ignore the local frames, and so do the
  angular separations, except for a motion lock joint; the spring of a prismatic
  joint does not count for its events. The angular separation of a wheel joint
  is an assertion in the reference, and zero here.
  A wheel that is far from its axis can make the velocities diverge, because the
  mass of the suspension is the one of the start of the step. The reference has
  a note about it.
- Test: TestMathConformance in conformance_test.go and the tests in
  joint_test.go

### D-019 A query gives its callback one plain value

- File: query.go and explosion.go (upstream the queries of `physics_world.c`,
  `body.c` and `shape.c`)
- Tier: T2
- Reason: a cast callback of the reference has seven arguments and a context
  pointer. Go has closures, so the port passes one `CastHit`. A mover callback
  receives one plane at a time, so that no buffer is on the heap, and the mover
  query of a body uses the same callback instead of an array with a capacity.
  A query with an argument that is not valid panics, as does a query during a
  step. The reference logs the first and returns nothing.
- Behaviour: the same hits, in the same order, with the same numbers, bit for
  bit. These parts look wrong in the reference, and the port keeps them: a false
  result of an overlap or of a mover callback ends only the tree of one body
  type; a cast callback that returns 1 after a fraction lets the next tree look
  past that fraction; and the closest point of a body ignores the radius of a
  sphere and of a capsule, but the closest point of a shape does not.
- Test: TestMathConformance in conformance_test.go and the tests in
  query_test.go

### D-020 A sensor reports its events as soon as it finds them

- File: sensor.go and continuous.go (upstream `sensor.c`, and the sensor hits of
  `solver.c`)
- Tier: T2
- Reason: the reference finds the overlaps on several workers, marks the sensors
  that changed, and writes the events later on one thread. The port has one
  worker for the sensors, so it writes the events of each sensor at once. A fast
  body keeps its hits in the context of its worker, as in the reference, and the
  step gives them to the sensors after the bullets.
  `GetSensorOverlaps` returns a slice. The reference calls it `GetSensorData`,
  with a capacity.
- Behaviour: the same events, in the same order. As in the reference, a fast body
  finds at most eight sensors in one step, and a sensor that moves fast can miss
  a shape.
- Test: TestMathConformance in conformance_test.go
- Resolved: the workers find the overlaps and mark the sensors that changed.
  The step writes the events on one thread, in the order of the sensors, as in
  the reference. `GetSensorOverlaps` still returns a slice. Test:
  TestStepIsWorkerCountIndependent in world_test.go

### D-021 The settings and the counters have the shape of Go

- File: world_settings.go, body_access.go, body_type.go, shape_access.go and
  fluid.go (upstream the accessors of `physics_world.c`, `body.c` and `shape.c`)
- Tier: T2
- Reason: `ApplyBuoyancy` takes a `Water` struct. The reference has eight
  arguments, and three of them are vectors. `GetContactData` returns a slice, so
  the functions that return a capacity do not cross. `Counters` leaves out the
  counts of bytes, of the stack, of the arena and of tasks, which the port does
  not have. On Windows, the profile reads the performance counter, because
  `time.Now` moves in steps of half a millisecond there. `SetHull` compares the points and the edges of two
  hulls, because the port has no hull map; see D-009. `EnableSpeculative` does
  not cross, because no step of the reference reads the setting. A setter with a
  value that is not valid panics.
- Behaviour: the same numbers, bit for bit. After a step without an awake
  contact, `RecycledContactCount` is zero and the counts of the narrow phase stay
  from the step before, as in the reference. A time of the profile never changes
  a result. These parts look wrong in the reference, and the port keeps them: a sleeping
  set whose last body is disabled stays empty until a joint wakes it or the world
  ends; `SetFilter` without `updateContacts` leaves the contacts that the new
  filter rejects; and `BodyId.EnableHitEvents` does not make the next step
  compute the contacts again, but `ShapeId.EnableHitEvents` does.
- Test: TestMathConformance in conformance_test.go

### D-022 A mesh is a struct with slices, and a bad definition is an error

- File: mesh.go, mesh_edges.go and mesh_query.go (upstream `mesh.c`)
- Tier: T2
- Reason: the reference packs a mesh in one block of bytes, with offsets, a
  version and a hash, so that it can go to a file. The port has slices. The
  vertices of a definition have no stride. `CreateMesh` returns an error where
  the reference returns NULL or asserts, and it checks the indices. The mesh
  itself holds the list of degenerate triangles. A `WeldTolerance` above zero
  turns on the welding, so there is no second setting. Two parts of the reference
  do not cross: the edge flags, which no function of the engine reads, and the
  sort of the triangles after the build, because the build already writes them
  in the order of the leaves. `Height` counts the levels of the tree. The
  `treeHeight` of the reference counts in another way. The half of the angle
  table that follows from the symmetry does not cross.
- Behaviour: the same nodes, triangles, angles and rings, bit for bit, and the
  same results of the queries.
- Test: TestMathConformance in conformance_test.go

### D-023 The mesh contacts use memory that grows

- File: mesh_contact.go, mesh_cull.go, contact.go, shape.go and query.go
  (upstream `mesh_contact.c`)
- Tier: T2
- Reason: the reference takes its buffers from an arena and from the stack. The
  port has one set of slices in the world, so a step does not
  allocate after the first ones. The executor will need one set for each worker.
  `CollideMeshAndHull` and `CollideMeshAndSphere` return a slice in place of a
  buffer with a capacity. `WorldId.CollideMover` calls back once for each plane,
  and not once for each shape with a list of planes. `ShapeId.GetClosestPoint`
  panics for a mesh, where the reference asserts.
- Behaviour: the same manifolds and worlds, bit for bit. One part looks wrong in
  the reference, and the port keeps it: a fast body begins to touch a mesh
  sensor when the box of its path overlaps the box of the mesh, also without a
  triangle on the path.
- Test: TestMathConformance in conformance_test.go

### D-024 A height field is a struct with slices, and a wrong use panics

- File: height_field.go, height_field_query.go, shape.go and body_type.go
  (upstream `height_field.c`)
- Tier: T2
- Reason: as for a mesh in D-022, the port has slices and not one block of bytes,
  and `CreateHeightField` returns an error where the reference asserts. The
  limits of the heights come from the heights when the definition has none. The
  materials are optional. The flags of the edges do not cross, because no
  function of the engine reads them. The functions for files do not cross.
  `CreateGridHeightField` and `CreateWaveHeightField` take the points along x
  first, as the definition does. `CreateHeightFieldShape` panics for a body that
  is not static, where the reference returns a null id. `BodyId.SetType` panics
  for a body with a height field that would move. The reference ignores the call
  there, and leaves the world locked. `QueryHeightField` stops when its function
  returns false. The reference goes on.
- Behaviour: the same grids, queries and worlds, bit for bit.
- Test: TestMathConformance and TestQueryHeightFieldStops

### D-025 A compound is a struct with slices, and a belt moves forward

- File: compound.go, contact.go, broad_phase.go and shape.go (upstream
  `compound.c` and `contact.c`)
- Tier: T2
- Reason: the port has slices and not one block of bytes, so the conversion to
  bytes does not cross. A compound keeps the hulls and the meshes of its
  definition, and does not copy them. Equal materials are not shared, so a
  `MaterialIndex` is not the one of the reference, but it selects the same
  material. `CreateCompound` returns an error where the reference asserts, and a
  capsule that is too short becomes a sphere. `CreateBakedCompoundShape` panics
  for a sensor and for a body that is not static, and `BodyId.SetType` panics for
  a body with a compound that would move. The materials of a compound cannot
  change: these calls panic.

  The reference turns the two shapes around when the other shape has more
  features than the child, for example a box on a capsule. It then does not turn
  everything back. The tangent velocity has the wrong sign, so a belt moves a box
  backward. The pre-solve callback gets the two shapes in the other order, the
  normal of that order and a point that is not on the contact. The port always
  gives the compound first, with the correct point, normal and tangent velocity.
- Behaviour: the same compounds, queries and worlds, bit for bit, except for the
  belts of capsules and spheres and for what the pre-solve callback receives.
- Test: TestMathConformance and TestCompoundBeltsMoveForward

### D-026 Debug draw takes closures, and any of them can be nil

- File: debug_draw.go, joint_draw.go and color.go (upstream `b3World_Draw` in
  `physics_world.c`, `b3DrawJoint` in `joint.c` and the joint files)
- Tier: T2
- Reason: a Go closure carries its own state, so there is no context pointer. A
  function that is nil draws nothing, where the reference needs all of them.
  `DrawShape` also gets the id of the shape, and it works without
  `CreateDebugShape`. The reference draws no shape then. `MaskBits` is a field
  and not an argument. `DrawAABB` is `DrawBoundsFcn`, because `DrawBounds` is the
  name of an option.

  These parts do not cross. `DrawSphereFcn` and `DrawCapsuleFcn` wait for the
  recording, which is their only caller. `b3GetGraphColor` has other colors than
  the ones that the drawing uses. The lines of the wind exist only in a debug
  build. In a text, the contact feature zero is `0X0` and an infinite force is
  `+Inf`, where the reference has `0` and `inf`.
- Behaviour: the same calls in the same order with the same values, bit for bit.
- Test: TestMathConformance, TestDrawSkipsMissingFunctions and
  TestDebugShapesAreDestroyed

### D-027 No query runs beside a step

- File: query.go (upstream `b3World_OverlapAABB_Static`,
  `b3World_OverlapShape_Static`, `b3World_CastRay_Static` and
  `b3World_CastShape_Static`, and the relaxed queries of `dynamic_tree.c`)
- Tier: T2
- Reason: the reference marks these four queries as a workaround for one game,
  which it can remove later. In Go, a query beside a step needs an atomic load
  of every node flag of the static tree, and a test of the lock that is not a
  data race. The race detector rejects a query without them.
- Behaviour: a query during a step panics, as in D-008.
- Test: TestInvalidQueriesPanic in query_test.go

### D-028 A snapshot writes each field, not the memory of the structs

- File: snapshot.go, snapshot_joints.go, snapshot_geometry.go and codec.go
  (upstream `world_snapshot.c` and the geometry registry of `recording.c`)
- Tier: T2
- Reason: the reference copies its structs as blocks of bytes, with a hash of
  their sizes to find another layout. The structs of the port differ, and some
  hold slices and pointers. One function for each struct writes and reads its
  fields, without `unsafe`. An integer has a variable length. So one format works
  on machines with 32 and 64 bits.
- Behaviour: a restored world takes the same next steps, bit for bit. The port
  does not read a snapshot of the reference, nor the other way around. Data that
  is cut gives an error. A wrong byte can pass, so a file needs a checksum. As
  in the reference, the user data and the events do not come back.
- Test: TestRestoredWorldTakesTheSameSteps, TestDamagedSnapshot and
  TestSnapshotHoldsEveryField in snapshot_test.go

### D-029 A recording has its own file, and it holds more calls

- File: recording.go, recording_ops.go, recording_wire.go and recording_query.go
  (upstream `recording.h`, `recording.c` and `recording_ops.inl`)
- Tier: T2
- Reason: the file holds a snapshot, and D-028 gives it another format. So the
  header differs too. It has a checksum, because a wrong byte in a snapshot can
  pass. The records of the calls keep the bytes of the reference.
- Behaviour: the port does not read a recording of the reference, nor the other
  way around. The state hash in the records is the checksum of the port. A call
  that sets the value that is already there is also recorded, where the reference
  skips some of them. This changes nothing in a replay. There is no record for
  `b3World_RebuildStaticTree` and `b3World_EnableSpeculative`, which the port does
  not have. `StartRecording` panics when the world or the recording is in use. As
  in the reference, the callbacks of the application are not recorded.
- Test: TestRecordingMatchesTheReference and TestRecordingHoldsTheStart in
  recording_test.go

### D-030 The player reports errors, and it seeks from the start

- File: replay.go, replay_ops.go and replay_query.go (upstream `replay.h` and
  `replay.c`)
- Tier: T2
- Reason: the codec of the records works in both directions, so a record has one
  description. A Go caller expects an error, and not only a false result.
- Behaviour: `NewPlayer` and `Player.Err` give an error for damaged data and for
  a new id that is not the recorded one. The calls check their arguments and
  panic, and the player turns this into the error. A panic in a worker goroutine
  still ends the program. A query that differs marks the frame of the next step,
  also when no step follows. `SeekFrame` goes back by a restart, because there are
  no keyframes yet.
- Test: TestReplayOfEveryCall, TestReplayFindsTheFirstDifference and
  TestDamagedRecording in replay_test.go

### D-031 The keyframes stay in the budget, and a stop is not a frame

- File: replay.go, replay_keyframe.go, replay_view.go and debug_draw.go (upstream
  `replay.c`)
- Tier: T2
- Reason: D-030 left out the keyframes and the data for a viewer. This entry adds
  them, and it replaces the last sentence of the behaviour of D-030. It also adds
  `DebugDraw.DrawSphere` and `DebugDraw.DrawCapsule`, which D-026 left out.
- Behaviour: the keyframes never use more than the budget. The reference can go
  over it, because it keeps a frame that the longer interval leaves out. When
  `SubStepFrame` stops before a step, the queries of that frame stay, and a seek
  to the current frame goes back to its end. The reference drops the queries and
  keeps the new bodies. A plane of `CollideMover` is a hit with a point in the
  world. `ValidateReplay` keeps no keyframes. There is no length scale and no
  getter for the two settings. `SetDebugShapeCallbacks` does not restart the
  replay, because the port makes a debug shape when it draws it.
- Test: TestSeekUsesTheKeyframes, TestKeyframesStayInTheBudget,
  TestSubStepShowsTheNewBodies, TestPlayerShowsTheQueries and TestDrawQueries in
  replay_test.go

### D-032 The snapshot is public

- File: snapshot_api.go (upstream `world_snapshot.c`), checksum.go, math.go and
  types.go
- Tier: T2
- Reason: the reference keeps the snapshot internal, for its recording. An
  application needs it to save a game or to go back in time. The other changes
  make the names clear before the API is stable.
- Behaviour: `GetSnapshot`, `RestoreFromSnapshot` and `CreateWorldFromSnapshot`
  are an extension. A `Snapshot` refers to the shared geometry, which does not
  change, so its size does not depend on the size of a mesh. `Encode` gives
  bytes, and this format is experimental. The bytes hold the geometry, a version
  and a checksum, so `DecodeSnapshot` finds damaged data before a world changes.
  `Checksum` is a method of `WorldId`. The component-wise product is
  `MulComponents`, because `Vec3.Mul` scales. The arrays of `Counters` are
  slices, and `JointEvents.Events` holds the joint events.
- Test: TestSnapshotAPI, TestSnapshotSharesTheGeometry and
  TestDecodeDamagedSnapshot in snapshot_test.go
