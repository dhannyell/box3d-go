package samples

import (
	"testing"

	b3 "github.com/dhannyell/box3d-go"
)

// panelClicker uses every control once.
type panelClicker struct{}

func (panelClicker) Button(string) bool { return true }

func (panelClicker) Checkbox(_ string, value *bool) bool {
	*value = !*value
	return true
}

func (panelClicker) Slider(_ string, value *float32, low, high float32) bool {
	*value = (low + high) / 2
	return true
}

// Every sample runs without a window, also after the user changes it.
func TestSamplesRun(t *testing.T) {
	for _, entry := range Entries() {
		t.Run(entry.Category+"/"+entry.Name, func(t *testing.T) {
			ctx := &Context{Settings: DefaultSettings(), Draw: b3.DefaultDebugDraw()}
			ctx.Camera.Width, ctx.Camera.Height = 800, 600
			s := entry.Create(ctx)
			defer s.Destroy()
			for step := range 60 {
				switch step {
				case 20:
					s.Panel(panelClicker{})
				case 30:
					s.Throw(400, 300)
				}
				s.Step()
			}
			s.Render()
		})
	}
}

// A grab lifts a body to the pixel of the mouse.
func TestGrabMovesABody(t *testing.T) {
	ctx := &Context{Settings: DefaultSettings(), Draw: b3.DefaultDebugDraw()}
	ctx.Camera.Width, ctx.Camera.Height = 800, 600
	base := NewBase(ctx, View{Radius: 10, Pivot: b3.Vec3{Y: 1}})
	defer base.Destroy()
	base.AddGround(10)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position.Y = b3.DynamicBody, 0.5
	body := b3.CreateBody(base.World, &bodyDef)
	b3.CreateHullShape(body, &shapeDef, b3.MakeCubeHull(0.5))

	if base.Grab(10, 10) {
		t.Error("got a body from the sky")
	}
	x, y, visible := ctx.Camera.Project(body.GetPosition())
	if !visible || !base.Grab(x, y) {
		t.Fatalf("got no body at the pixel (%v, %v)", x, y)
	}
	base.Drag(x, y-100)
	for range 120 {
		base.Step()
	}
	if height := body.GetPosition().Y; height < 1.5 {
		t.Errorf("got a height of %v, want more than 1.5", height)
	}
	base.Release()
	for range 180 {
		base.Step()
	}
	if height := body.GetPosition().Y; height > 0.8 {
		t.Errorf("got a height of %v after the release, want the ground", height)
	}
}
