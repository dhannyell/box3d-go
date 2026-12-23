# Box3D Physics Engine for Go

[![CI](https://github.com/dhannyell/box3d-go/actions/workflows/test.yml/badge.svg)](https://github.com/dhannyell/box3d-go/actions/workflows/test.yml)
[![Go Reference](https://pkg.go.dev/badge/github.com/dhannyell/box3d-go.svg)](https://pkg.go.dev/github.com/dhannyell/box3d-go)
[![License](https://img.shields.io/github/license/dhannyell/box3d-go)](LICENSE)
[![Go version](https://img.shields.io/github/go-mod/go-version/dhannyell/box3d-go)](go.mod)

**box3d-go** is a 3D physics engine for Go (Golang). It is a pure Go port of
**[Box3D](https://github.com/erincatto/box3d)**, the 3D engine from the author of
Box2D. It simulates rigid bodies for games and other real-time programs. It needs
no cgo, has no dependencies, and gives the same bits as the C code.

**[![Gophers, dominoes and an explosion in the box3d-go samples](samples/demo.gif)](https://dhannyell.github.io/box3d-go/)**

**[Open the live demo](https://dhannyell.github.io/box3d-go/)**: 148 samples that
run in your browser. The demo needs WebGPU. It uses one worker, because
[Go has no threads in WebAssembly](#why-the-browser-uses-one-worker). The
[native samples](samples/README.md) use many.

## Highlights

- **Deterministic.** The same input gives the same bits on amd64, arm64, 386 and
  WebAssembly, with any number of workers.
- **Bit-for-bit equal to Box3D.** The tests compare the port with results that
  the C code recorded.
- **Fast.** With SIMD, the port takes 1.24 times the time of the C code, on
  average. See [Performance](#performance).
- **Multithreaded.** One setting spreads the time step over the cores.
- **Record and replay.** A recording repeats a world step by step and finds the
  first frame that differs.
- **Pure Go.** It builds for every target with `go build`, without a C compiler.

## Install

Requires Go 1.26.8 or newer.

```sh
go get github.com/dhannyell/box3d-go
```

## First world

A ball falls on the ground:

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

The package is named `b3`, so a call reads like the reference:
`b3Body_GetPosition(bodyId)` becomes `bodyId.GetPosition()`. The
[API reference](https://pkg.go.dev/github.com/dhannyell/box3d-go) has every type
and function.

## Features

| Part | What it has |
| --- | --- |
| Shapes | Spheres, capsules, convex hulls, triangle meshes, height fields with holes, and compounds with thousands of parts |
| Bodies | Static, kinematic and dynamic bodies, forces, damping, motion locks, sleep |
| Contacts | Friction, restitution, rolling resistance, conveyor belts, stable stacks |
| Fast bodies | Continuous collision and bullets, so that a body does not pass through a wall |
| Joints | Distance, revolute, spherical, prismatic, weld, wheel, motor, parallel, motion lock, mover, pogo, tire and filter |
| Queries | Ray casts, shape casts, overlaps, distance and time of impact |
| Events | Contacts, hits, sensors, joints and body moves |
| Characters | A mover without a body |
| Effects | Explosions, wind and buoyancy |
| Tools | Debug draw, a profile of each step, a checksum and a snapshot of the world, record and replay |

## Samples

Drive a car, throw ragdolls, pull bodies with the mouse and change the settings
while the world runs. The [live demo](https://dhannyell.github.io/box3d-go/) needs
no install. To run the samples on your machine:

```sh
git clone https://github.com/dhannyell/box3d-go
cd box3d-go/samples
go run ./cmd/native # a window, needs a C compiler
go run ./cmd/serve  # a browser, at http://localhost:8080
```

[samples/README.md](samples/README.md) has the controls.

## Do you need 2D physics?

**[box2d-go](https://github.com/dhannyell/box2d-go)** is a pure Go port of
Box2D v3.2, the 2D physics engine. It is also deterministic, has the same style of
API, and runs in the browser too.
[Open its live demo](https://dhannyell.github.io/box2d-go/).

```sh
go get github.com/dhannyell/box2d-go
```

## Determinism

A replay or a lockstep network game can send the inputs only, because every
machine gets the same world:

- The tests run on amd64, arm64, 386 and WebAssembly, and compare every bit.
- The number of workers and the SIMD build do not change the result.
- `worldId.Checksum()` returns one number for the state of all bodies, to
  compare two machines.

The steps must have the same length and the calls must have the same order.

## Performance

### Against Box3D

The seven benchmark scenes of Box3D run on both sides, with the same sizes and
step counts. Both sides use AVX2 and end with the same checksum. Each number is
a geometric mean over the seven scenes.

| Workers | Port over reference | Reference speedup | Port speedup | Reference efficiency | Port efficiency |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | 1.24x | 1.00x | 1.00x | 100% | 100% |
| 2 | 1.24x | 1.87x | 1.87x | 93% | 93% |
| 4 | 1.25x | 3.35x | 3.31x | 84% | 83% |
| 8 | 1.31x | 5.26x | 4.96x | 66% | 62% |

A ratio of 1.24x means that the port takes 24 percent more time. The scenes run
from 1.15x to 1.30x with one worker, and from 1.16x to 1.44x with eight.

The port has the `box3d_simd` tag in this table. The default build uses no vector
instructions and takes 2.80 times the time of the C code with one worker.

Measured on 2026-12-23 with an AMD Ryzen 7 5800X3D, Windows, GCC and Go 1.27.
[tools/cbench](tools/cbench/README.md) has the time of each scene and the commands
to run the comparison.

### Turn on SIMD

The `box3d_simd` tag works on eight contacts at a time. It needs Go 1.27 or newer,
amd64, a CPU with AVX2, and the experiment of Go for vector types:

```sh
GOEXPERIMENT=simd go build -tags box3d_simd ./...
```

The benchmark scenes run about 2.3 times as fast on average, and a large pyramid
about 5 times. The results keep the same bits. On other architectures, the tag
changes nothing.

### Use many workers

A world steps on one goroutine by default. Set `WorkerCount` to use more:

```go
worldDef := b3.DefaultWorldDef()
worldDef.WorkerCount = 0 // every core, up to b3.MaxWorkers
```

#### Why the browser uses one worker

This is a limit of Go, not of box3d-go or of the browser. The Go compiler makes
WebAssembly programs with a single thread. Goroutines still work there, but they
take turns on that thread and never run at the same time. More workers would add
work and save no time, so a world always uses one worker on WebAssembly and
ignores a larger `WorkerCount`. The results are the same bits as in a native
program with many workers.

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

## Save and restore a world

A snapshot holds the whole state of a world. Use it to go back in time, for
example for a rollback. It shares the meshes and the hulls with the world, so it
stays small:

```go
snapshot := worldId.GetSnapshot()
// Step the world, then go back.
if err := worldId.RestoreFromSnapshot(snapshot); err != nil {
	return err
}
```

To save a game, encode the snapshot. The bytes hold the geometry too:

```go
data := snapshot.Encode()
// Write the data to a file and read it later.
snapshot, err := b3.DecodeSnapshot(data)
```

`b3.CreateWorldFromSnapshot` makes a new world from a snapshot. A snapshot does
not hold the callbacks and the user data, so set the user data again after a
restore. The encoded format is experimental: a new version can change it.

## Differences from Box3D

The port follows one pinned commit of Box3D. [DIVERGENCES.md](DIVERGENCES.md)
lists each place where the port does something else, and why.
[PORTING.md](PORTING.md) has the state of each file.

## License

MIT. This is a derivative work of Box3D, which is also MIT. See
[LICENSE](LICENSE).

The Go gopher in the samples was designed by Renée French and is licensed under
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
