# Porting map

This file maps every upstream source file to its Go counterpart and records how
faithful that port is. It is the plan of record for the port and it grows as the
work lands. It never shrinks: a file that turns out to need a different tier
keeps its row and gains a note.

## Provenance

- Upstream: <https://github.com/erincatto/box3d>, `v0.1.0-56-g804557e`
- Commit: `804557eb957ae77454c33f09b34a23bd4ffb0708`, 2026-12-15
- Local branch: `reference/box3d-804557e`, with the upstream history. It is
  local to the clone and is not pushed.
- Earlier: the plan was first written against `47d7f7c`, 2026-08-29. Nothing
  had landed, so the move changed this file only.

Read the reference with `git show`, `git log` and `git blame` against that
branch. Blame is part of the method: when an upstream line looks strange, the
commit that introduced it usually names the bug it answers.

The reference is a pre-1.0 library and it still moves. The port follows one
pinned commit at a time. A rebase onto a newer reference is its own task, with
its own diff review, never a silent drift.

## Layout

The reference keeps its 105 entries flat in `src/`. The port mirrors that: one
upstream file becomes one Go file at the module root, and the whole solver is
one package. Go binds a package to a directory, so a subdirectory would split
the solver into several packages and force its internals to become public. The
flat layout keeps the internals internal and keeps each file beside the
upstream file it answers to.

A name is exported when the reference exports it from `include/box3d/`, plus
the tolerances of `constants.h`, which content authoring needs. Everything
else that the reference keeps under `src/` stays unexported here.

The port computes in `float32`, with the operators of Go. There is no scalar
type: an expression reads like the one of the reference.

A struct around the scalar was tried first. Each call of a method counts
against the inlining budget of its caller, so `Cross` and the functions above
it stopped being inlined. `RotateVector` and `Solve3` took almost twice the
time of the plain form.

A sizing constant lands with the file that reads it, not before. A constant
with no consumer is dead weight that the compiler cannot check.

## The arithmetic rules

The port must give the bits of the reference, on every target. Go has three
traps on the way.

**A product sits inside `float32(...)`.** A compiler can fuse a product with
the sum that takes it, which rounds once and not twice. It does so on arm64
and not on amd64, and it sees through assignments and inlined calls. Only an
explicit conversion stops it. A product that is the operand of a product, of a
quotient or of a comparison needs none. `TestProductsAreRounded` fails on a
product without its conversion.

```go
X: float32(a.Y*b.Z) - float32(a.Z*b.Y)
```

**A constant has a type.** Go computes an untyped constant expression exactly
and rounds once, where C rounds each step. Declare the operands as `float32`
constants, and the compiler rounds each step too.

**`MinFloat` and `MaxFloat`, not `min` and `max`.** The built-in functions
order the two zeros and return NaN for a NaN. The functions of the reference
return the second operand in both cases.

A negation keeps its place: `-s * x` negates the operand, in Go as in C. A
reciprocal that the reference computes once is computed once here.

## Tiers

| Tier | Rule |
|---|---|
| **T0** | Mirror. Same decomposition, same names without the `b3` prefix, same order of operations. |
| **T1** | Same lines, with the conversions of the arithmetic rules. |
| **T2** | Divergence. The scalar type or the Go language forbids the original line. Requires an entry in [DIVERGENCES.md](DIVERGENCES.md). |
| **T3** | Out of the current scope. Ports later, without changing its shape. Every T3 row names the condition that brings it back. |

## The fixed mode is a fork

The port ships in float. A fixed-point version is a possible later project, not
a commitment, and it would be a fork. Go has no operators on a struct, so one
source cannot serve both scalars without the cost that the layout section
names.

A fork starts best from a finished and stable float port. It owes:

- every arithmetic expression, rewritten over a fixed-point scalar;
- an audit of each sentinel, epsilon and intermediate that has no meaning or
  overflows in Q32.32;
- the normalized `Solve3` of finding 1;
- an absolute conformance budget per site, and its own bit witness.

Each later fix of this port has to be carried over by hand.

## Stages

| Stage | Content |
|---|---|
| `foundation` | Constants, transforms, quaternions, inertia tensors, geometry, mass, world state, integration only. |
| `manifolds` | Narrowphase and contact bookkeeping. |
| `solver` | Soft Step, warm starting, relax, restitution, islands, coloring. |
| `broadphase` | Dynamic tree, pair finding, and the executor. |
| `joints` | The twelve joint solvers plus the filter joint, their solver stages, islands and colors. |
| `continuous` | The simplex solver, shape casts and time of impact. |
| `surface` | The rest of the public surface: accessors, sensors, the mover, and the closure-based callbacks. |
| `shapes2` | Mesh, height field and compound shapes, and the mesh narrowphase. |
| `recording` | Deterministic recording, replay and world snapshots. |

## What the inventory found

**1. The 3-by-3 solve is the arithmetic risk of a fixed-point fork.** `b3Solve3`,
`b3InvertMatrix` and `b3InvertT` in `math_functions.h` reach eight source
files: `body.c`, `contact_solver.c`, `solver.c`, `motion_lock_joint.c`,
`motor_joint.c`, `prismatic_joint.c`, `spherical_joint.c` and `weld_joint.c`.
`contact_solver_wide.inl` carries its own version, `b3InvertSymW`. Most of them
invert a sum of world inverse inertias. `solver.c` is the exception: it solves
the Jacobian of the gyroscopic term.

The float mode ports the upstream form as it is.

A Q32.32 mode could not. The determinant is the product of three entries. A
1000 kg box of 10 m side has an inverse inertia near 6e-5 and a determinant
near 2.2e-13, below the resolution of 2⁻³². It floors to zero, the upstream
guard returns the zero vector, and the constraint dies without a signal. A
fixed `Solve3` has to normalize the matrix by its largest entry, solve, and
rescale.

**2. The contact solver has a scalar family and a wide family.**
`contact_solver.c` holds the `_Overflow` functions, written in plain scalar
code over `b3ContactConstraint`. `contact_solver_wide.inl` holds the `_Convex`
and `_MeshWide` functions, written against `b3FloatW`. Both cover the same six
functions: prepare, warm start, push, solve, restitution and store impulses.

The reference compiles the wide file twice, at width 4 in `wide4.c` and at
width 8 in `wide8.c`, and picks one at run time. Its test `SIMDWidthTest`
requires bitwise identical simulations at both widths. The port needs one:
width 4.

`simd_scalar.h` defines `b3FloatW4` as a plain struct of four named floats. The
port takes that as the meaning of the type: `lane.go` declares a struct of four
named `float32` fields, and the wide family ports through it. The width is
notation here, not an optimization. A vector implementation is a later,
separate concern.

The three-component `b3V32` of `simd.h` needs no type of its own. Its scalar
form computes the same bits as `Vec3`, down to the operand that its minimum and
maximum return on a tie. `hull.c`, `dynamic_tree.c`, `mesh.c` and
`height_field.c` use it, and their ports use `Vec3`.

**3. The determinism witness is upstream.** `b3HashWorldState` in `recording.c`
is an FNV-1a 64-bit hash of the world state, and mixes each position at full width so that
the gate validates past float precision far from the origin. The port does not
have to invent a witness. `checksum.go` takes that hash at foundation order 21,
ahead of the recording subsystem that consumes it, so every later stage lands
against a bit-level gate.

**4. No hash table iteration reaches a result.** `verstable.h` reaches
`hull.c`, `hull.h`, `mesh.c`, `compound.c`, `name_cache.c`, `recording.c` and
`replay.c`, and `physics_world.c` uses the hull map. Every call site is a point
lookup, an insert or an erase, with one exception: the memory report of
`physics_world.c` iterates the hull map to sum byte counts, and a sum does not
depend on the order. A Go map is therefore a faithful replacement.

`rapidhash.h` has one consumer, `core.c`. `qsort.h` has three: `broad_phase.c`,
`hull.c` and `sensor.c`. It is not a stable sort, and neither is `slices.Sort`,
so each comparison must be a total order or its ties must not show.

**5. The solver runs eleven stages, two more than the two-dimensional case.**
`solver.h` lists prepare joints, prepare wide contacts, prepare contacts,
integrate velocities, warm start, solve, integrate positions, relax,
restitution, store wide impulses, store impulses. The two extra stages are the
split between convex and mesh contacts, not new physics.

Two names mislead. The solve stage calls the contact functions named `Push`,
and the relax stage calls the ones named `Solve`. The restitution stage runs a
configurable number of iterations, and only when a contact asks for it.

**6. Rotation travels as a quaternion, and its integration is closed form.**
`math_internal.h` holds `b3IntegrateRotation` and `b3DeltaQuatToRotation`.
Neither calls a trigonometric function.

The joints do. The twist and swing angles of the revolute and spherical joints
and the steering angle of the wheel joint call `b3Atan2` inside the step. The
reference does not trust the C library there: `b3Atan2` and `b3ComputeCosSin`
are its own approximations. The port mirrors them, and never calls the `math`
package for an angle.

**7. Collision is where the third dimension charges.** The solver files stay
near the size of their two-dimensional counterparts. The narrowphase and the
shape primitives are several times larger, and `hull.c` alone is 3405 lines,
because quickhull in three dimensions is a different algorithm and not a wider
one. The port's volume risk sits there.

**8. Six shape types, thirteen joint types.** The shapes are sphere, capsule,
hull, mesh, height field and compound. The joints are parallel, distance,
filter, motor, prismatic, revolute, spherical, weld, wheel, mover, pogo, motion
lock and tire; the filter joint has no solver. The motion lock joint replaces
the motion locks that used to be a property of the body. Sphere, capsule and
hull carry a useful library on their own, so mesh, height field and compound
land in `shapes2`. They depend on a stable broadphase, which is the reason for
the order, and they are the second phase for any consumer, not only for this
one.

**9. The step also has a pull form.** `b3World_BeginStep` and
`b3World_ContinueStep` hand the caller batches of tasks to run, instead of
calling the caller back. The port owns its workers, so it starts with
`b3World_Step` only. Whether the pull form crosses is decided with the public
surface, at order 39.

**10. Large worlds are a build option, and it does not cross.**
`BOX3D_DOUBLE_PRECISION` turns `b3Pos` into a double precision position. It is
off by default. `Pos` and `WorldTransform` are aliases of `Vec3` and `Transform`, as in
the default build of the reference. The functions that cross between the two
precisions are left out; see D-004.

## Progress

Orders 3 to 7, 9 to 17, 20 to 27, 29 to 41 have landed, with these gaps:

- Order 1: each sizing constant waits for the file that reads it.
- Order 2: the version has no reader yet. The definition cookie is in
  `types.go`.
- Order 4: `lane.go` has the operations that the contact solver uses. A minimum
  and a maximum give another operand than the reference for a number that is not
  valid, which the solver never sees.
- Order 8: `collision.go` holds the sphere, the capsule, the mass data, the
  casts, the mover plane and the structs of the distance functions. The other
  structs land with their readers.
- Order 9: the planar hull, `b3Hull2D`, does not cross. The reference uses it
  only when a build asks for more than four points in a manifold. The hull map
  does not cross either; see D-009.
- Order 12: `types.go` holds the world, body and shape definitions, the filters
  and the material. The colors and debug draw are in other files; see the note
  on debug draw.
- Orders 13 to 16: a world creates and destroys its bodies and its shapes, and
  keeps their mass, their extents and their boxes. A body and a shape keep their
  names. The cache of names does not cross: a snapshot holds the names itself.
- Order 20: a step integrates the awake bodies, caps their speed, and updates
  their inertia and their boxes. `stepIndex` waits for its first reader.
- Orders 18 and 19: the step needs no arena yet.
- Order 24: `b3GetBestAxis` has no reader in the reference, so it does not
  cross.
- Order 25: `b3BuildTriangleAndCapsuleFaceContact` and
  `b3BuildTriangleAndHullFaceContact` snap a normal to the triangle. The `snap`
  method of `mesh_contact.go` does it with the methods that clip against the
  triangle.
- Order 26: the collide stage of `physics_world.c` is in `collide.go`. Each
  worker counts its hull tests and its manifolds, and the stage adds them up.
- Order 28: `solver.go` runs the stages on the workers, with sync indices on the
  blocks as in the reference. The prepare and store stages use the blocks of
  the colors, so one block type serves the convex and the mesh contacts. The
  island split and the rebuild of the trees are the first items of the solver
  loop, so they run beside the stages. The bullets sweep on the workers.
- Order 29: one family of wide functions serves the convex contacts and the mesh
  contacts, with a list of manifolds; see D-016.
- Orders 30 and 31: a color has one list for the convex contacts and one for the
  mesh contacts. The validation is a test helper.
- Order 32: the union of two sets is in `bitset.go`.
- Order 33: the byte count, the files and the validation of a tree do not
  cross. The validation is a test helper. `b3DynamicTree_GatherMovedProxies`
  and the refit of a tree without order are for the tests of the reference. The
  view of a tree does not cross, because a compound keeps its tree. The relaxed
  queries serve only the static queries of order 39, so they do not cross. The
  marks above a proxy are atomic, because many workers finalize bodies.
- Order 34: the cross seeds and the moved siblings split the pairs between the
  workers, as in the reference. The trees rebuild beside the solver, not from
  the collide stage on.
- Order 39: the settings of a world are in `world_settings.go`, the accessors of
  a body and of a shape in `body_access.go` and `shape_access.go`, and the type
  change with enable and disable in `body_type.go`. The wind and the buoyancy
  are in `fluid.go`, with the submerged volumes of orders 10 and 11. The queries
  are in `query.go`, and the explosion is in `explosion.go`. The worker count
  and the counters are in `world_settings.go`, and the profile of a step is in
  `step.go`. The four queries of only the static tree do not cross; see D-027.
  The functions that write a world or a shape to a file wait.
- Order 40: the workers find the overlaps of the sensors, and the events go out
  in the order of the sensors.
- `shapes2`: the mesh data and its queries are in `mesh.go`, `mesh_edges.go` and
  `mesh_query.go`. The mesh contacts are in `mesh_contact.go` and
  `mesh_cull.go`; see D-023. The height field is in `height_field.go` and
  `height_field_query.go`, and `triangle_query.go` holds what its queries share
  with the mesh; see D-024. The compound shape is in `compound.go`; see D-025.
  `b3IsValidMesh` does not cross: it checks a mesh that comes from a file.
- Debug draw: `b3World_Draw` is in `debug_draw.go`, the drawing of each joint
  type is in `joint_draw.go`, and the colors are in `color.go`; see D-026.

Every function of these files that computes a value matches the C reference bit
for bit on the trace in `testdata/conformance/math.txt`. The budget is zero.

The whole of `distance.c` landed at order 22, with the shape cast and the time
of impact of order 38. The contact manifolds need its simplex solver, and the
file has no other dependency. The rest of order 38, the continuous stage, is in
`continuous.go`. `usedFallback` of `b3TOIOutput` does not cross: the engine only
counts it for its profile.

The broad phase, the islands and the graph landed before the solver, because no
contact touches without them. Orders 36 and 37, the joints, have landed.
The queries of order 39 came next, because the characters and the vehicles need
a ray to find the ground. The sensors and the rest of the public surface followed.

## The map

`Order` is the port sequence. A dash means the file does not cross, or waits
for a stage that has no order yet.

| Upstream | Go | Tier | Stage | Order | Notes |
|---|---|---|---|---|---|
| `include/box3d/constants.h` | `constants.go` | T1 | foundation | 1 | Each constant keeps the upstream value in a comment. |
| `include/box3d/base.h`, `include/box3d/config.h`, `src/core.h`, `src/core.c` | `core.go` | T1/T2 | foundation | 2 | Platform, SIMD and profiler macros do not cross. Allocation hooks become Go allocation. `rapidhash` has its single consumer here. |
| `include/box3d/math_functions.h`, `src/math_functions.c`, `src/math_internal.h` | `math.go`, `math_internal.go` | T1/T2 | foundation | 3 | Vectors, quaternions, matrices and inertia tensors. `math_internal.go` holds `math_internal.h`, and stays unexported. The triangle query lands with `distance.go`, and the few helpers still missing land with their first reader. `Atan2` and `ComputeCosSin` mirror the reference approximations; see finding 6. |
| `src/simd.h`, `src/simd_scalar.h` | `lane.go` | T2 | foundation | 4 | `b3FloatW4` becomes a struct of four named `float32` fields, and `b3V32` is `Vec3`. The vector paths do not cross; see finding 2. |
| `src/aabb.h`, `src/aabb.c` | `aabb.go` | T0 | foundation | 5 | Union, overlap, contains and the AABB ray cast. The box functions of `math_functions.h` land here too. |
| `include/box3d/id.h` | `id.go` | T0 | foundation | 6 | Index plus generation handles. |
| `src/id_pool.h`, `src/id_pool.c` | `id_pool.go` | T0 | foundation | 7 | Free list over a monotonic index. |
| `include/box3d/collision.h` | `collision.go` | T0 | foundation | 8 | Shape structs, manifold structs, cast input and output. |
| `src/hull.h`, `src/hull.c` | `hull.go` | T0/T2 | foundation | 9 | Quickhull in three dimensions, 3405 lines. The largest single file of the foundation and the first real test of the geometry tolerances. |
| `src/sphere.c` | `sphere.go` | T0 | foundation | 10 | Mass, AABB, point test, ray cast. |
| `src/capsule.c` | `capsule.go` | T0 | foundation | 11 | Its inertia is a cylinder plus a sphere; see `b3CylinderInertia`. |
| `include/box3d/types.h`, `src/types.c` | `types.go` | T1 | foundation | 12 | Definition structs and their defaults. 3420 lines upstream, the largest public header. |
| `src/body.h`, `src/body.c` | `body.go` | T0/T2 | foundation | 13 | `body`, `bodySim`, `bodyState`, unexported. Layout preserved. Holds the world inverse inertia update, `R·I·Rᵀ`, and the Steiner term. The motion locks left the body; see finding 8. |
| `src/shape.h`, `src/shape.c` | `shape.go` | T0/T2 | foundation | 14 | Shape storage and the mass, AABB, centroid and extent dispatchers. The `geometry` struct is the part that a shape shares with the child of a compound. The buoyancy force for convex shapes lands with the public surface. |
| `src/solver_set.h`, `src/solver_set.c` | `solver_set.go` | T0 | foundation | 15 | Static, awake, disabled and sleeping sets; body transfer, wake, sleep and set merge. |
| `src/physics_world.h`, `src/physics_world.c` | `world.go` | T0/T2 | foundation | 16 | 4737 lines, split across stages. The foundation takes the registry, creation, destruction and the validity checks. |
| `src/container.h` | `array.go` | T2 | foundation | 17 | The macro-generated array template becomes a Go slice; `removeSwap` keeps the swap-remove contract. Capacity follows the Go runtime and never enters a result. |
| `src/arena_allocator.h`, `src/arena_allocator.c` | `arena.go` | T1 | foundation | 18 | Per-step scratch. It is how the step allocates nothing. |
| `src/block_allocator.h`, `src/block_allocator.c` | `arena.go` | T2 | foundation | 19 | A free list of fixed-size elements. Go allocation replaces it; the row records that the decision was made, not skipped. |
| `src/physics_world.c` (`b3World_Step`), `src/solver.h` (`b3StepContext`) | `step.go` | T1/T2 | foundation | 20 | The step surface: validation, the context, the sub-step split, the locked flag. Assertions become panics. The pull form does not land here; see finding 9. |
| `src/recording.h`, `src/recording.c` (`b3HashWorldState`) | `checksum.go` | T0/T2 | foundation | 21 | The determinism witness, taken ahead of the recording subsystem that consumes it. See finding 3. |
| `src/distance.c` | `distance.go` | T0/T2 | manifolds | 22 | Simplex solver, shape cast, time of impact, and `b3ClosestPointOnTriangle` from `math_functions.c`. The only iterative geometry in the library. Each stopping criterion keeps its form, and the trace compares the iteration counts. |
| `src/manifold.h`, `src/manifold.c` | `manifold.go` | T0/T1 | manifolds | 23 | The shared narrowphase primitives: incident face search, polygon clipping, feature pairs. |
| `src/convex_manifold.c`, `src/convex_manifold_wide.inl` | `convex_manifold.go`, `separating_axis.go` | T0/T1 | manifolds | 24 | 1602 and 825 lines. Sphere, capsule and hull against each other. The wide file holds the separating axis test between hulls. |
| `src/triangle_manifold.c` | `triangle_manifold.go` | T0/T1 | manifolds | 25 | Convex shapes against a single triangle. Ports here because `shapes2` builds on it. |
| `src/contact.h`, `src/contact.c` | `contact.go` | T0 | manifolds | 26 | Contact bookkeeping and the collide dispatch table. |
| `src/table.h`, `src/table.c` | `table.go` | T0 | manifolds | 27 | Open-addressing set of contact pairs. |
| `src/solver.h`, `src/solver.c` | `solver.go` | T0/T1/T2 | solver | 28 | Eleven ordered stages, from prepare joints to store impulses. |
| `src/contact_solver.h`, `src/contact_solver.c`, `src/contact_solver_wide.inl` | `contact_solver.go`, `contact_solver_wide.go` | T0/T1/T2 | solver | 29 | 1058 and 1836 lines. The scalar `_Overflow` family first, because it is the simplest form of the algorithm; then `_Convex` and `_MeshWide` over `lane.go`. See finding 2. |
| `src/island.h`, `src/island.c` | `island.go` | T0 | solver | 30 | Island linking, merging and splitting. |
| `src/constraint_graph.h`, `src/constraint_graph.c` | `constraint_graph.go` | T0 | solver | 31 | The graph colors plus the overflow color. The color schedule is the parallel contract. |
| `src/bitset.h`, `src/bitset.c` | `bitset.go` | T0 | broadphase | 32 | Set, clear, test, grow and union. Backs the constraint graph and the contact state of the step. |
| `src/dynamic_tree.h`, `src/dynamic_tree.c` | `dynamic_tree.go` | T0/T2 | broadphase | 33 | Fattened AABBs, surface-area heuristic, rotation rebalance, box query, ray cast, shape cast, partial rebuild. |
| `src/broad_phase.h`, `src/broad_phase.c` | `broad_phase.go` | T0/T2 | broadphase | 34 | The trees, the move buffer, the pair query and the pair set. The pair keys of all workers are sorted together, so the contact order does not depend on the tree. |
| `src/ctz.h` | `math/bits` | T2 | broadphase | 35 | The standard library replaces the compiler intrinsics. |
| `src/joint.h`, `src/joint.c` | `joint.go` | T0/T2 | joints | 36 | Types, definitions, storage, creation, destruction, the island and graph hooks, the set transfers and the prepare, warm start and solve dispatch. |
| `src/distance_joint.c`, `src/motion_lock_joint.c`, `src/motor_joint.c`, `src/mover_joint.c`, `src/parallel_joint.c`, `src/pogo_joint.c`, `src/prismatic_joint.c`, `src/revolute_joint.c`, `src/spherical_joint.c`, `src/tire_joint.c`, `src/weld_joint.c`, `src/wheel_joint.c` | one file each | T0/T2 | joints | 37 | Force and torque reports, prepare, warm start and solve of each type. The filter joint has no solver. Five of the twelve use a 3-by-3 solve or inverse; see finding 1. The mover, pogo and tire joints serve characters and vehicles, and land last. |
| `src/solver.c` (continuous stage) | `continuous.go` | T0/T2 | continuous | 38 | The sweep of a fast body against the trees, with the time of impact of order 22. |
| `include/box3d/box3d.h` | public API | T0/T2 | surface | 39 | 2048 lines. Free functions that take an id become methods on that id type. Decides whether the pull form of the step crosses; see finding 9. |
| `src/sensor.h`, `src/sensor.c` | `sensor.go` | T0/T2 | surface | 40 | Double-buffered overlap sets, begin and end touch events. |
| `src/mover.c` | `mover.go` | T0/T2 | surface | 41 | `SolvePlanes`, `ClipVector` and the mover collision functions. |
| `src/name_cache.h`, `src/name_cache.c` | — | — | surface | 42 | An id-to-name map for debugging. It does not cross: a snapshot and a record hold the names themselves. |
| `src/mesh.c` | `mesh.go`, `mesh_edges.go`, `mesh_query.go` | T3 | shapes2 | — | 3455 lines. The tree of boxes, the welding, the angles of the edges, the vertex rings and the queries. See D-022. |
| `src/mesh_contact.c` | `mesh_contact.go`, `mesh_cull.go` | T3 | shapes2 | — | 2133 lines. The mesh narrowphase, with point culling and cluster reduction. Depends on `mesh.go` and `triangle_manifold.go`. See D-023. |
| `src/height_field.c` | `height_field.go`, `height_field_query.go` | T3 | shapes2 | — | 1836 lines. The grid, the points that stick out and the queries. The contacts are in `mesh_contact.go`. See D-024. |
| `src/compound.h`, `src/compound.c` | `compound.go` | T3 | shapes2 | — | 1215 lines. The children, their tree, the queries and the contacts of a child. Depends on every other shape type. See D-025. |
| `src/recording.h`, `src/recording.c`, `src/recording_ops.inl` | `recording.go`, `recording_ops.go`, `recording_wire.go`, `recording_query.go` | T2 | recording | — | 1932 lines. The records have the bytes of the reference; the file around them is of the port. See D-029. |
| `src/replay.h`, `src/replay.c` | `replay.go`, `replay_ops.go`, `replay_query.go`, `replay_keyframe.go`, `replay_view.go` | T2 | recording | — | 4082 lines. Steps, seeks with keyframes, compares the states and the query hits, and shows the recorded queries. See D-030 and D-031. |
| `src/world_snapshot.h`, `src/world_snapshot.c` | `snapshot.go`, `snapshot_api.go`, `snapshot_joints.go`, `snapshot_geometry.go`, `codec.go` | T2 | recording | — | 1426 lines. Writes and reads every solver set, tree and pool. The public functions are an extension of the port. See D-028 and D-032. |
| `src/verstable.h` | Go map | T2 | — | — | No iteration reaches a result; see finding 4. |
| `src/rapidhash.h` | `core.go` | T2 | — | — | One consumer. The port keeps the hash it needs and drops the header. |
| `src/qsort.h` | `slices` package | T2 | — | — | Three consumers: `broad_phase.c`, `hull.c` and `sensor.c`. See finding 4. |
| `src/algorithm.h` | none | — | — | — | `B3_SWAP` exists because C has no typed swap. Go assignment replaces it. |
| `src/platform.h` | none | — | — | — | Compiler and platform detection. |
| `src/timer.c` | `time`, `sync` packages | T2 | — | — | Clocks, mutexes, semaphores and threads. Timing never enters a deterministic result. |
| `src/scheduler.h`, `src/scheduler.c`, `src/parallel_for.h`, `src/parallel_for.c` | `executor.go` | T2 | — | — | The port owns its workers: a pool of goroutines, with the blocks of a loop taken by an atomic counter. The reference task callbacks do not cross as an API. See finding 9 for the pull form. |
| `src/simd.c`, `src/simd_wide.h`, `src/simd_sse2.h`, `src/simd_avx2.h`, `src/simd_neon.h`, `src/wide4.c`, `src/wide8.c` | none | — | — | — | Vector paths, width selection and run-time dispatch. Only the scalar types cross, at order 4. |
| `src/CMakeLists.txt`, `src/box3d.natvis`, `src/box3d.pc.in` | none | — | — | — | The build system, the package description and the debugger visualizers do not apply. |

## Conformance

The conformance harness lives in `tools/conformance/` and its frozen traces in
`testdata/conformance/`. They cover the math and the geometry so far. Collision
functions and benchmark scenes follow.

A trace is read with a budget in units in the last place, because the port runs
the same algorithm on the same format as the reference. The budget is zero
unless a site documents why it cannot be.

The reference builds with one worker, without SIMD and with `-ffp-contract=off`.
Those three settings are what makes a C run reproducible, and the trace is
worthless without them.

The upstream `test/` tree holds 24 612 lines. It is the second oracle: the port
reads it for the cases the reference itself considers load-bearing.

## Coverage

Every file under `src/` and `include/box3d/` of the reference has a row. The
105 entries of `src/` and the 8 headers of `include/box3d/` are accounted for.
