# box3d-go

[![CI](https://github.com/dhannyell/box3d-go/actions/workflows/test.yml/badge.svg)](https://github.com/dhannyell/box3d-go/actions/workflows/test.yml)
[![Go Reference](https://pkg.go.dev/badge/github.com/dhannyell/box3d-go.svg)](https://pkg.go.dev/github.com/dhannyell/box3d-go)
[![License](https://img.shields.io/github/license/dhannyell/box3d-go)](LICENSE)

A port of [Box3D](https://github.com/erincatto/box3d), the 3D physics engine,
to pure Go. It needs no cgo and has no dependencies.

> **This port is at its start.** Convex bodies collide with each other, with
> triangle meshes, height fields and compounds, stack and sleep. Joints connect
> them, and queries and sensors find them. The API can change until the first
> release.

## What works

| Part | State |
| --- | --- |
| Math, bounding boxes, spheres, capsules and convex hulls | Done |
| Ray casts against one shape | Done |
| Worlds, bodies and shapes, with mass and inertia | Done |
| Time step: gravity, forces, damping and rotation | Done |
| Distance, shape casts and contact points between two shapes | Done |
| Dynamic tree and broad phase | Done |
| Contact events, islands and sleep | Done |
| Contact solver: friction, restitution, rolling resistance and stacks | Done |
| Continuous collision of fast bodies and bullets | Done |
| Joints: distance, revolute, spherical, prismatic, weld, wheel, motor, parallel, motion lock, mover, pogo, tire and filter | Done |
| Sensors | Done |
| World queries: ray casts, shape casts and overlaps | Done |
| Character mover without a body | Done |
| Explosions | Done |
| Wind and buoyancy | Done |
| Settings of a world, a body and a shape that can change at any time | Done |
| Triangle meshes: build, contacts, queries and a material for each triangle | Done |
| Height fields for terrain, with holes and a material for each cell | Done |
| Compound shapes: one static shape with thousands of parts | Done |
| Debug draw: shapes, joints, contacts, forces and islands | Done |
| Recording and replay, with a check of each step | Done |

[PORTING.md](PORTING.md) has the order of the work and the state of each file.

## Record and replay

A recording holds the state of a world and the calls that change it. A player
repeats them and finds the first frame that differs:

```go
var recording b3.Recording
worldId.StartRecording(&recording)
// Step the world as usual.
worldId.StopRecording()

player, err := b3.NewPlayer(recording.Bytes(), 1)
if err != nil {
	return err
}
defer player.Close()
player.SeekFrame(120) // Draw player.WorldId() here.
```

For a viewer, the player also goes back in time, lists the bodies and draws the
queries of each frame. The recording does not hold the callbacks of the
application.

## Samples

The [samples](samples) show the library at work in a window or in a browser. Pull
the bodies with the mouse and change the settings while the world runs:

```sh
cd samples
go run ./cmd/serve
```

## Why another port

- **The same bits as the C code.** The tests run the port on inputs that the
  reference recorded, and compare every bit of the results.
- **The same bits on every machine.** The tests run on amd64, arm64, 386 and
  WebAssembly. A replay or a network game can send the inputs only.
- **Written by hand in Go style.** Types have methods, errors are Go errors,
  and a wrong call panics with a message.

## Install

Requires Go 1.26.8 or newer.

```sh
go get github.com/dhannyell/box3d-go
```

### Faster contacts on amd64

The `box3d_simd` tag solves eight contacts with one vector instruction. It needs
Go 1.27 or newer, amd64, a CPU with AVX2, and the experiment of Go for vector
types:

```sh
GOEXPERIMENT=simd go build -tags box3d_simd ./...
```

The results are the same bits as without the tag. On one worker, a pyramid of
820 boxes steps about 3.5 times as fast. On other architectures, the tag changes
nothing.

### Many workers

A world steps on one goroutine by default. Set `WorkerCount` to use more:

```go
worldDef := b3.DefaultWorldDef()
worldDef.WorkerCount = 0 // every core, up to b3.MaxWorkers
```

Every worker count gives the same bits. A pyramid of 820 boxes steps about
4 times faster with 8 workers. WebAssembly always uses one worker.

## First world

The package is named `b3`, so a call reads like the reference:
`b3Body_GetPosition(bodyId)` becomes `bodyId.GetPosition()`.

```go
package main

import (
	"fmt"

	b3 "github.com/dhannyell/box3d-go"
)

func main() {
	worldDef := b3.DefaultWorldDef()
	world := b3.CreateWorld(&worldDef)
	defer b3.DestroyWorld(world)

	shapeDef := b3.DefaultShapeDef()

	// The top of the ground is at a height of zero.
	groundDef := b3.DefaultBodyDef()
	groundDef.Position = b3.Pos{Y: -1}
	ground := b3.CreateBody(world, &groundDef)
	b3.CreateHullShape(ground, &shapeDef, b3.MakeBoxHull(10, 1, 10))

	// The ball gets its mass from its shape.
	ballDef := b3.DefaultBodyDef()
	ballDef.Type = b3.DynamicBody
	ballDef.Position = b3.Pos{Y: 10}
	ball := b3.CreateBody(world, &ballDef)
	b3.CreateSphereShape(ball, &shapeDef, &b3.Sphere{Radius: 0.5})

	// Two seconds, in steps of the same length.
	for range 120 {
		world.Step(1.0/60, 4)
	}
	fmt.Printf("height %.1f m\n", ball.GetPosition().Y) // height 0.5 m
}
```

A length is in meters, a mass is in kilograms and a time is in seconds.

## Differences from Box3D

The port follows one pinned commit of Box3D. [DIVERGENCES.md](DIVERGENCES.md)
lists each place where the port does something else, and why.

## License

MIT. This is a derivative work of Box3D, which is also MIT. See
[LICENSE](LICENSE).
