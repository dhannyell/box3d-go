// Package b3 is a deterministic 3D rigid body solver, ported from Box3D.
//
// A world holds bodies, and a body holds shapes. Start each definition from its
// Default function, change what you need, and create the world, the bodies and
// the shapes in that order. A body gets its mass from its shapes. Then call
// WorldId.Step once for each frame.
//
// A joint connects two bodies. [CreateRevoluteJoint] makes a hinge, for example.
//
// A query asks what is in the world. [WorldId.CastRayClosest] finds the first
// shape on a line, and [WorldId.OverlapShape] finds the shapes in an area. A
// sensor is a shape that watches an area: see [WorldId.GetSensorEvents].
//
// A world, a body and a shape can change between two steps. [BodyId.SetType]
// turns a static body into a dynamic one, for example, and [BodyId.Disable]
// takes a body out of the simulation. [ShapeId.ApplyWind] and
// [ShapeId.ApplyBuoyancy] push a body with air and water.
//
// [CreateMesh] makes a level from triangles, and [CreateMeshShape] puts it on a
// static body. Each triangle can have its own material. For a terrain,
// [CreateHeightField] needs only the heights of a grid, and
// [CreateHeightFieldShape] puts it on a static body. [CreateCompound] joins many
// parts in one shape, and [CreateBakedCompoundShape] puts it on a static body.
//
// To see a world, fill a [DebugDraw] with functions that draw a shape, a segment
// or a text, and give it to [WorldId.Draw] after each step.
//
// [WorldId.GetSnapshot] saves the state of a world, and
// [WorldId.RestoreFromSnapshot] goes back to it. [Snapshot.Encode] gives the
// bytes for a file. A [Recording] holds the calls that change a world, and a
// [Player] repeats them.
//
// # Scalars
//
// Every quantity is a float32. The package rounds after each operation, so a
// compiler cannot fuse a product with an addition, and the same inputs give
// the same bits on every architecture.
//
// # Units
//
// A length is in meters, a mass is in kilograms, a time is in seconds and an
// angle is in radians.
package b3
