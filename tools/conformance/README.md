# Conformance traces

`math.c` calls the math and geometry functions of the Box3D reference and
writes each input and output. `TestMathConformance` runs the port on the same
inputs and compares every bit.

Regenerate the trace only when the reference or the list of functions changes.

## Regenerate

Export the pinned reference, then build and run the generator from the root of
the repository:

```sh
mkdir -p build/box3d
git archive reference/box3d-804557e src include | tar -x -C build/box3d
gcc -O2 -DNDEBUG -std=gnu17 -ffp-contract=off -fno-fast-math \
  -D__USE_MINGW_ANSI_STDIO=1 \
  -I build/box3d/include -I build/box3d/src \
  tools/conformance/math.c build/box3d/src/*.c -lm -o build/math_trace
./build/math_trace > testdata/conformance/math.txt
```

`-ffp-contract=off` matters. A fused multiply-add rounds once where the port
rounds twice.

`__USE_MINGW_ANSI_STDIO` matters only on Windows. Without it, the C library
rounds a text such as `0.25` up to `0.3`, and Go writes `0.2`.

## Format

```text
# box3d-go conformance trace v1 name=math ref=804557e cc=<compiler>
fn <name> <count>
<inputs> | <outputs>
```

A value is the bit pattern of a float32, as eight hexadecimal digits. A vector
is `x y z`, a quaternion is `x y z s`, a transform is its position and its
quaternion, a matrix is its three columns, and a box is its two corners.

The first case of each function is degenerate: zero vectors, singular matrices
and the identity rotation. The others come from a fixed random seed.

`bodyLifetime`, `worldLinks`, `bodySteps` and `worldSteps` compare a whole
world. They write the internal state of the bodies, the shapes and the solver
sets after a list of calls.

`pairSet`, `contactLinks` and `updateContact` compare the contacts.
`dynamicTree` changes and queries one tree. `broadPhase` steps a world whose
shapes come close and never touch: a pre-solve callback of the reference keeps
them apart, so that its solver does nothing. Both write a hash of each tree.
`islands` steps bodies that touch, sleep and wake. They have no mass, so that
the solver of the reference cannot move them. `contactSteps` is the same test
for bodies with a mass, which fall, push each other, slide, roll and bounce.
`continuousSteps` makes them faster and the ground thinner, with bullets.

`jointSteps` connects the bodies with joints of every type, and changes the
joints between the steps. It also writes a hash of the links, the forces and
the events of the joints.

`worldQueries` asks a world every kind of query, between steps, moves and
explosions. It writes a hash of what each callback receives.

`sensorSteps` moves bodies through sensors, and changes the shapes between the
steps. It writes a hash of the events and of the overlaps of each sensor.

`submerged` measures the part of a sphere, of a capsule and of a box below a
surface.

`surfaceSteps` changes the settings of a world, its bodies and its shapes between
the steps, with joints, sensors, wind and water. It writes a hash of what the
accessors return after each change.

`createMesh` builds ready shapes, and random triangles that share vertices, sides
and edges. It writes a hash of the tree, the triangles, the angles and the rings.
`queryMesh` asks such a mesh every query, with a scale that can mirror it.

`collideMesh` puts a sphere or a hull close to a triangle of a mesh, and writes
the manifolds. `meshSteps` is `surfaceSteps` with meshes on the static and the
kinematic bodies, and with queries between the steps.

`queryHeightField` asks a ready or a random height field every query, and writes
a hash of its triangles and of their neighbors. `heightFieldSteps` is `meshSteps`
with height fields on the static bodies.

`queryCompound` makes a compound of spheres, capsules, boxes and meshes, and asks
it every query. It writes the id of a material, because the port has other
indices. `compoundSteps` is `meshSteps` with compounds on the static bodies. The
spheres and the capsules have no tangent velocity there, and the pre-solve
callback reads no point and no normal: see D-025.

`drawSteps` is `meshSteps`, and `drawJoints` is `jointSteps`. Both also draw the
world after each change, with options that change. They write the number of calls
and a hash of what the functions receive, with each color and each text.

`solveSimplex` and `separation` call static functions of `distance.c`. `math.c`
includes a second copy of that file to reach them.
