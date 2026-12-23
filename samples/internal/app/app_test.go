package app

import (
	"testing"

	b3 "github.com/dhannyell/box3d-go"
	"github.com/dhannyell/box3d-go/samples"
	"github.com/dhannyell/box3d-go/samples/internal/draw"
)

const frameSeconds = 1.0 / 60

func newApp(t *testing.T) *App {
	t.Helper()
	atlas, err := draw.NewAtlas(1)
	if err != nil {
		t.Fatal(err)
	}
	a := New(atlas, Host{})
	a.Resize(1280, 800)
	return a
}

// Every sample shows something, and its models go away with it.
func TestEverySampleDraws(t *testing.T) {
	a := newApp(t)
	models, checked := map[*draw.Model]bool{}, map[*draw.Model]bool{}
	dead := 0
	for range a.entries {
		a.KeyDown(KeyNext)
		for range 5 {
			frame := a.Frame(frameSeconds)
			visible := 0
			for _, batch := range frame.Batches {
				models[batch.Model] = true
				visible += len(batch.Instances)
				if len(batch.Instances) > 0 && len(batch.Model.Indices) == 0 {
					t.Errorf("%s has a model without triangles", a.entries[a.index].Name)
				}
				if !checked[batch.Model] && !looksOutside(batch.Model) {
					t.Errorf("%s has a triangle that looks away from its normal", a.entries[a.index].Name)
				}
				checked[batch.Model] = true
			}
			switch a.entries[a.index].Name {
			case "Shape Distance": // it has no body, only lines for its query
				visible = len(frame.Lines)
			case "Query Spawn": // its first body comes after some frames
				continue
			}
			if visible == 0 {
				t.Errorf("%s shows no shape", a.entries[a.index].Name)
			}
		}
	}
	a.sample.Destroy()
	for _, model := range a.frame.Dead {
		delete(models, model)
		dead++
	}
	if len(models) != 0 || dead == 0 {
		t.Errorf("%d models stay alive without a sample", len(models))
	}
}

// looksOutside tells if the front of each triangle is on the side of its
// normals. The renderer hides the other side.
func looksOutside(model *draw.Model) bool {
	for i := 0; i < len(model.Indices); i += 3 {
		a, b, c := model.Vertices[model.Indices[i]], model.Vertices[model.Indices[i+1]], model.Vertices[model.Indices[i+2]]
		front := b3.Cross(b.Position.Sub(a.Position), c.Position.Sub(a.Position))
		if front.Dot(a.Normal.Add(b.Normal).Add(c.Normal)) < 0 {
			return false
		}
	}
	return true
}

// oneButton is a panel where the user clicks one button.
type oneButton string

func (b oneButton) Button(label string) bool                     { return label == string(b) }
func (oneButton) Checkbox(string, *bool) bool                    { return false }
func (oneButton) Slider(_ string, _ *float32, _, _ float32) bool { return false }
func (oneButton) IntSlider(_ string, _ *int, _, _ int) bool      { return false }

// The view follows a scene that moves far from the origin.
func TestFarSceneDraws(t *testing.T) {
	a := newApp(t)
	a.Open("world/far-stack")
	a.sample.Panel(oneButton("50 km"))
	const boxesAndFloor = 7
	visible := 0
	for _, batch := range a.Frame(frameSeconds).Batches {
		visible += len(batch.Instances)
	}
	if visible != boxesAndFloor {
		t.Errorf("the view shows %d shapes, want %d", visible, boxesAndFloor)
	}
}

// A link opens each sample, and a wrong link keeps the current one.
func TestOpen(t *testing.T) {
	a := newApp(t)
	for i, entry := range a.entries {
		a.Open(entry.Slug())
		if a.index != i || a.Slug() != entry.Slug() {
			t.Errorf("%s opened %s", entry.Slug(), a.Slug())
		}
	}
	a.Open("joints/ball-and-chain")
	a.Open("joints/nothing")
	if name := a.entries[a.index].Name; name != "Ball and Chain" {
		t.Errorf("got the sample %s", name)
	}
}

// One key records a sample, shows the recording and goes back.
func TestRecordAndReplay(t *testing.T) {
	a := newApp(t)
	a.KeyDown(KeyRecord)
	a.KeyDown(KeyRecord)
	if a.replay != nil {
		t.Fatal("got a replay without a step")
	}
	a.KeyDown(KeyRecord)
	for range 30 {
		a.Frame(frameSeconds)
	}
	a.ctx.Camera.Yaw++
	camera := a.ctx.Camera
	a.KeyDown(KeyRecord)
	if a.replay == nil {
		t.Fatalf("got no replay: %s", a.problem)
	}
	isGroundVisible := false
	for _, batch := range a.Frame(frameSeconds).Batches {
		for _, instance := range batch.Instances {
			isGroundVisible = isGroundVisible || instance.Color[3] == 0
		}
	}
	if !isGroundVisible {
		t.Error("the ground of the replay has no grid")
	}
	a.KeyDown(KeyRestart)
	if a.replay == nil {
		t.Error("the restart closed the replay")
	}
	a.KeyDown(KeyRecord)
	if a.replay != nil || a.ctx.Camera != camera {
		t.Error("the sample did not come back with the same camera")
	}
}

// The shapes of recorded queries are lines at the radius of the shape.
func TestQueryShapesAreLines(t *testing.T) {
	a := newApp(t)
	const radius = 2
	before := len(a.frame.Lines)
	a.ctx.Draw.DrawSphere(b3.Pos{}, radius, b3.ColorRed, 1)
	sphere := a.frame.Lines[before:]
	if len(sphere) == 0 {
		t.Fatal("the sphere has no lines")
	}
	for _, vertex := range sphere {
		if length := vertex.Position.Len(); length < 0.999*radius || length > 1.001*radius {
			t.Errorf("a line end is at %v from the center, want %v", length, radius)
		}
	}
	middle := len(a.frame.Lines)
	a.ctx.Draw.DrawCapsule(b3.Pos{}, b3.Pos{Y: 1}, radius, b3.ColorRed, 1)
	if got := len(a.frame.Lines) - middle; got <= 2*len(sphere) {
		t.Errorf("the capsule has %d line ends, want two spheres and an axis", got)
	}
}

// A long recording ends by itself.
func TestRecordingHasALimit(t *testing.T) {
	a := newApp(t)
	a.KeyDown(KeyRecord)
	for range maxRecordedSteps + 1 {
		a.sample.Step()
	}
	a.Frame(frameSeconds)
	if a.replay == nil {
		t.Error("the recording did not end")
	}
}

type stepCounter struct {
	samples.Sample
	steps *int
}

func (s stepCounter) Step() { *s.steps++ }

// A fast screen must not make the world fast.
func TestTimeDoesNotDependOnTheScreen(t *testing.T) {
	for _, screenHertz := range []float64{30, 60, 144, 240} {
		for _, worldHertz := range []int{15, 60, 240} {
			steps := 0
			a := newApp(t)
			a.ctx.Settings.Hertz = float32(worldHertz)
			a.sample = stepCounter{a.sample, &steps}
			for range int(screenHertz) {
				a.Frame(1 / screenHertz)
			}
			if steps < worldHertz-1 || steps > worldHertz+1 {
				t.Errorf("with a screen of %v hertz got %d steps in a second, want %d", screenHertz, steps, worldHertz)
			}
		}
	}
}

// click presses and releases the left button on the controls at a height.
func click(a *App, y float32) {
	a.Frame(frameSeconds)
	a.MouseDown(a.panel.left()+4*margin, y, ButtonLeft, Modifiers{})
	a.Frame(frameSeconds)
	a.MouseUp()
}

// A click selects a body and draws its outline. A drag turns the camera and
// keeps the selection.
func TestClickSelects(t *testing.T) {
	a := newApp(t)
	a.Open("stacking/box-stack")
	a.Frame(frameSeconds)
	linesBefore := len(a.frame.Lines)
	x, y := float32(a.ctx.Camera.Width)/2, float32(a.ctx.Camera.Height)/2
	a.MouseDown(x, y, ButtonLeft, Modifiers{})
	a.MouseUp()
	selected := a.ctx.Selected
	if !selected.IsValid() {
		t.Fatal("the click selected no body")
	}
	a.Frame(frameSeconds)
	if len(a.frame.Lines) <= linesBefore {
		t.Error("the selected body has no outline")
	}
	a.MouseDown(1, 1, ButtonLeft, Modifiers{})
	a.MouseMove(50, 1)
	a.MouseUp()
	if a.ctx.Selected != selected {
		t.Error("the turn of the camera changed the selection")
	}
	a.MouseDown(1, 1, ButtonLeft, Modifiers{})
	a.MouseUp()
	if a.ctx.Selected.IsValid() {
		t.Error("a click on the sky kept the selection")
	}
}

// The panel changes the settings, and a click on it does not reach the world.
func TestPanelClick(t *testing.T) {
	a := newApp(t)
	const infoLines = 6
	click(a, margin+infoLines*lineHeight+margin+rowHeight/2)
	if !a.ctx.Settings.Paused {
		t.Error("the pause button did not pause")
	}
	a.Frame(frameSeconds)
	if !a.ctx.Settings.Paused {
		t.Error("one click paused and then continued")
	}
}

// lastRow returns the height of the last row of the controls.
func lastRow(a *App) float32 {
	a.Frame(frameSeconds)
	c := &a.panel.controls
	return c.offset + c.height - margin - rowGap - rowHeight/2
}

// A click opens a category, and a click on a sample in it shows the sample.
func TestCategoryOpens(t *testing.T) {
	a := newApp(t)
	last := a.entries[len(a.entries)-1]
	if a.panel.open[last.Category] {
		t.Fatalf("%s is open at the start", last.Category)
	}
	click(a, lastRow(a))
	if !a.panel.open[last.Category] {
		t.Fatalf("the click did not open %s", last.Category)
	}
	click(a, lastRow(a))
	if a.Slug() != last.Slug() {
		t.Errorf("got the sample %s, want %s", a.Slug(), last.Slug())
	}
	a.KeyDown(KeyNext) // the first sample comes after the last one
	if category := a.entries[a.index].Category; !a.panel.open[category] {
		t.Errorf("%s is closed, but its sample is on the screen", category)
	}
}

// The numbers appear beside the text of the sample, and a click on them does
// not reach the world.
func TestStats(t *testing.T) {
	a := newApp(t)
	a.KeyDown(KeyProfile)
	a.KeyDown(KeyCounters)
	for range historyLength + 10 {
		a.step()
	}
	if got := len(a.history.profiles); got != historyLength {
		t.Errorf("the history has %d steps, want %d", got, historyLength)
	}
	a.Frame(frameSeconds)
	if a.panel.textLeft() < statsWidth {
		t.Error("the numbers hide the text of the sample")
	}
	a.MouseDown(statsWidth/2, 100, ButtonLeft, Modifiers{})
	if a.drag != dragPanel {
		t.Error("a click on the numbers reached the world")
	}
	a.MouseUp()
	a.KeyDown(KeyRestart)
	if len(a.history.profiles) != 0 {
		t.Error("the history of the old world stayed")
	}
}
