# Samples

These scenes show what box3d-go can do. They run in a window and in a browser,
and they are a separate module, so the library itself has no dependency.

[Open them in your browser](https://dhannyell.github.io/box3d-go/). The address
holds the sample, for example
[`#joints/bridge`](https://dhannyell.github.io/box3d-go/#joints/bridge), so you
can share a link to it.

In a window (needs a C compiler):

```sh
cd samples
go run ./cmd/native
```

In a browser with WebGPU:

```sh
cd samples
go run ./cmd/serve
```

Then open <http://localhost:8080>.

## Controls

| Input | Function |
| --- | --- |
| Drag a body | Pull it |
| Drag an empty place | Turn the camera |
| Drag with the right button | Move the camera |
| Wheel | Zoom |
| Click a body | Select it. A click on an empty place selects nothing |
| Shift and click | Throw a ball |
| Ctrl, Shift and click | Throw a cylinder |
| Alt, Shift and click | Throw a ragdoll |
| Left and right arrows | Previous and next sample |
| P, O | Pause, one step |
| R, Home | Restart, go to the first view |
| W, A, S, D | Drive in "Driving", "Raycast Vehicle" and "Wagon", roll the ball in "Contact", walk in "Village", "Geometric Mover" and "Rigid Body" |
| Space | Brake in "Raycast Vehicle" and "Wagon", jump in the walking samples |
| Shift | Run in the walking samples |
| Q | Walk slowly in "Village" and "Geometric Mover". In the native program, Control works too |
| T | Follow the vehicle or the character, or not |
| V | Show the casts in "Rigid Body", or not |
| B | Launch the ball in "Sensor Hits" |
| L | Push the boxes in the two samples about motion locks, launch the bullet in "Bullet vs Stack" |
| C | Record, stop and replay, go back to the sample |
| I, M | Show the time of each stage, show the counters |
| Tab | Hide the panel |

## Record and replay

`C` records the current sample, with all that you do to it. Press it again to see
the recording: move the frame slider to go back in time, or change the speed. The
replay also draws the ray of each click, because a click is a query of the world.
A recording stops after 3600 steps.

[`replay.go`](replay.go) shows how to use `b3.Player` in your own program.

## Add a scene

A scene is a function that makes a world. Put it in a file of this folder:

```go
func init() { register("Stacking", "Two Boxes", newTwoBoxes) }

type twoBoxes struct{ Base }

func newTwoBoxes(ctx *Context) Sample {
	s := &twoBoxes{NewBase(ctx, View{Yaw: 30, Pitch: 15, Radius: 10})}
	s.AddGround(10)

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type = b3.DynamicBody
	box := b3.MakeCubeHull(0.5)
	for i := range 2 {
		bodyDef.Position.Y = 0.5 + float32(i)
		b3.CreateHullShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, box)
	}
	return s
}
```

`Base` steps the world, draws it and lets the mouse pull the bodies. Replace
`Step`, `Render` or `Panel` when the scene needs more. The tests run every scene
without a window.

The scenes come from the samples of [Box3D](https://github.com/erincatto/box3d),
by Erin Catto, under the MIT license.

"Gophers" in [`gopher.go`](gopher.go) is not in the C samples. The Go gopher was
designed by Renée French and is licensed under
[CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
