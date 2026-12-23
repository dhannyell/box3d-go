// Package app runs the samples. A host gives it the time and the input, and it
// returns what to show.
package app

import (
	"fmt"
	"slices"

	b3 "github.com/dhannyell/box3d-go"
	"github.com/dhannyell/box3d-go/samples"
	"github.com/dhannyell/box3d-go/samples/internal/draw"
)

// Button is a button of the mouse.
type Button int

// The buttons with a function.
const (
	ButtonLeft Button = iota
	ButtonRight
)

// Key is a key with a function.
type Key int

// The keys of the samples.
const (
	KeyPause Key = iota
	KeyStep
	KeyRestart
	KeyPrevious
	KeyNext
	KeyPanel
	KeyResetView
	KeyRecord
	KeyProfile
	KeyCounters
)

// Modifiers are the keys that change what a click does.
type Modifiers struct{ Shift, Control, Alt bool }

// projectile returns what a click throws. Shift must be down.
func (m Modifiers) projectile() samples.Projectile {
	switch {
	case m.Control:
		return samples.Cylinder
	case m.Alt:
		return samples.Ragdoll
	}
	return samples.Ball
}

// drag is what a movement of the mouse does.
type drag int

const (
	dragNothing drag = iota
	dragOrbit
	dragPan
	dragBody
	dragPanel
)

// clickReach is how far the mouse can move in a click, in pixels.
const clickReach = 4

// maxLate lets a slow computer run in slow motion, in seconds. Without it, each
// late frame would make the next one later.
const maxLate = 1.0 / 30

// maxRecordedSteps limits the memory of a recording. It is one minute at the
// default speed.
const maxRecordedSteps = 60 * 60

// App is the state of the program.
type App struct {
	host    Host
	ctx     *samples.Context
	frame   *draw.Frame
	panel   panel
	history history
	entries []samples.Entry
	index   int
	sample  samples.Sample

	// replay is also the sample while it shows a recording. If not, it is nil.
	replay *samples.Replay

	// problem tells why there is no replay.
	problem string

	// late is the time that the world still has to simulate, in seconds.
	late       float64
	singleStep bool
	frameTime  float64

	drag   drag
	mouseX float32
	mouseY float32

	// A press that does not move far is a click.
	pressX, pressY float32
	isClick        bool

	lines int
}

// Host tells what the program that shows the samples can do.
type Host struct {
	// FullSize starts the large scenes with the sizes of the C samples.
	FullSize bool

	// WorkerCount is the number of workers at the start, and MaxWorkers is the
	// end of the slider. There is no slider when MaxWorkers is less than 2.
	WorkerCount, MaxWorkers int
}

// New starts the first sample to show.
func New(atlas *draw.Atlas, host Host) *App {
	ctx := &samples.Context{Settings: samples.DefaultSettings(), FullSize: host.FullSize}
	ctx.Settings.WorkerCount = max(host.WorkerCount, 1)
	a := &App{ctx: ctx, host: host, frame: draw.NewFrame(&ctx.Camera, atlas), entries: samples.Entries()}
	a.panel = newPanel(a)
	a.frame.Connect(ctx)
	ctx.Print = func(line string) {
		a.frame.AddText(a.panel.textLeft(), 10+float32(a.lines)*atlas.LineHeight, line, textColor)
		a.lines++
	}
	for i, entry := range a.entries {
		if entry.Name == "Jenga" {
			a.index = i
		}
	}
	a.panel.open[a.entries[a.index].Category] = true
	a.sample = a.entries[a.index].Create(ctx)
	return a
}

// Resize sets the size of the view in logical pixels.
func (a *App) Resize(width, height int) {
	a.frame.Width, a.frame.Height = width, height
}

// show starts another sample, or the same one again with the same camera.
func (a *App) show(index int) {
	a.ctx.KeepCamera = index == a.index
	if index != a.index {
		a.panel.open[a.entries[index].Category] = true
	}
	a.index = index
	a.history.reset()
	a.drag = dragNothing
	a.sample.Destroy()
	a.replay, a.problem = nil, ""
	a.sample = a.entries[index].Create(a.ctx)
	a.ctx.KeepCamera = false
	a.late = 0
}

// toggleRecording starts a recording, or ends it and shows it. From a replay, it
// goes back to the sample.
func (a *App) toggleRecording() {
	steps, isRecording := a.sample.RecordedSteps()
	switch {
	case a.replay != nil:
		a.show(a.index)
	case !isRecording:
		a.sample.StartRecording()
		a.ctx.Settings.Paused = false
	case steps == 0:
		a.sample.StopRecording()
	default:
		a.showReplay(a.sample.StopRecording())
	}
}

func (a *App) showReplay(data []byte) {
	a.drag = dragNothing
	a.sample.Destroy()
	replay, err := samples.NewReplay(a.ctx, data)
	if err != nil {
		a.sample = a.entries[a.index].Create(a.ctx)
		a.problem = fmt.Sprintf("no replay: %v", err)
		return
	}
	a.replay, a.sample = replay, replay
	a.history.reset()
	a.ctx.Settings.Paused = false
	a.late = 0
}

// Slug returns the name of the current sample in a link.
func (a *App) Slug() string { return a.entries[a.index].Slug() }

// Open shows the sample with this slug. An unknown slug changes nothing.
func (a *App) Open(slug string) {
	index := slices.IndexFunc(a.entries, func(e samples.Entry) bool { return e.Slug() == slug })
	if index >= 0 && index != a.index {
		a.show(index)
	}
}

// Frame simulates the time since the last frame and returns what to show.
func (a *App) Frame(seconds float64) *draw.Frame {
	a.frame.Reset()
	a.lines = 0
	a.ctx.Camera.Width, a.ctx.Camera.Height = int(a.panel.left()), a.frame.Height
	// The frame time is an average, so that the number is easy to read.
	a.frameTime += 0.05 * (seconds - a.frameTime)

	if !a.panel.visible {
		entry := a.entries[a.index]
		_, steps := a.sample.State()
		a.ctx.Print(fmt.Sprintf("%s: %s", entry.Category, entry.Name))
		a.ctx.Print(fmt.Sprintf("%.1f ms per frame, step %d", 1000*a.frameTime, steps))
	}
	if a.problem != "" {
		a.ctx.Print(a.problem)
	}
	a.simulate(seconds)
	if steps, isRecording := a.sample.RecordedSteps(); steps >= maxRecordedSteps {
		a.toggleRecording()
	} else if isRecording {
		a.ctx.Print(fmt.Sprintf("recording: %d steps", steps))
	}
	draw.Follow(a.ctx)
	a.sample.Render()
	a.panel.show()
	return a.frame
}

func (a *App) simulate(seconds float64) {
	settings := &a.ctx.Settings
	if settings.Paused {
		a.late = 0
		if a.singleStep {
			a.step()
		}
		a.singleStep = false
		a.ctx.Print("paused")
		return
	}
	step := 1 / float64(settings.Hertz)
	if a.replay != nil {
		step = float64(a.replay.TimeStep())
	}
	a.late = min(a.late+seconds, max(maxLate, step))
	// The margin hides the noise of the clock of the screen.
	for a.late > 0.9*step {
		a.step()
		a.late -= step
	}
}

func (a *App) step() {
	a.sample.Step()
	world, _ := a.sample.State()
	a.history.add(world.GetProfile())
}

// MouseDown starts a drag or uses the panel.
func (a *App) MouseDown(x, y float32, button Button, held Modifiers) {
	a.mouseX, a.mouseY = x, y
	a.pressX, a.pressY, a.isClick = x, y, true
	switch {
	case a.panel.contains(x):
		if button == ButtonLeft {
			a.panel.pressed, a.panel.held = true, true
		}
		a.drag = dragPanel
	case button == ButtonRight:
		a.drag = dragPan
	case held.Shift:
		a.sample.Throw(x, y, held.projectile())
	case a.sample.Grab(x, y):
		a.drag = dragBody
	default:
		a.drag = dragOrbit
	}
}

// MouseMove continues a drag.
func (a *App) MouseMove(x, y float32) {
	dx, dy := x-a.mouseX, y-a.mouseY
	a.mouseX, a.mouseY = x, y
	if max(b3.AbsFloat(x-a.pressX), b3.AbsFloat(y-a.pressY)) > clickReach {
		a.isClick = false
	}
	switch a.drag {
	case dragOrbit:
		a.ctx.Camera.Orbit(dx, dy)
	case dragPan:
		a.ctx.Camera.Pan(dx, dy)
	case dragBody:
		a.sample.Drag(x, y)
	}
}

// MouseUp ends a drag. After a click, it selects the body at the mouse.
func (a *App) MouseUp() {
	if a.drag == dragBody {
		a.sample.Release()
	}
	if a.isClick && (a.drag == dragBody || a.drag == dragOrbit) {
		a.sample.Select(a.mouseX, a.mouseY)
	}
	a.drag, a.panel.held = dragNothing, false
}

// Wheel moves the camera to the pivot for a positive number of notches.
func (a *App) Wheel(notches float32) {
	if a.panel.contains(a.mouseX) {
		a.panel.scroll(a.mouseX, notches)
		return
	}
	a.ctx.Camera.Zoom(1 - min(max(0.1*notches, -0.5), 0.5))
}

// HoldKey tells the sample that one of its keys goes down or up.
func (a *App) HoldKey(key samples.Key, down bool) { a.ctx.SetKey(key, down) }

// ReleaseKeys lets all keys of the sample go. Call it when the focus goes away.
func (a *App) ReleaseKeys() { a.ctx.ReleaseKeys() }

// KeyDown runs the function of a key.
func (a *App) KeyDown(key Key) {
	switch key {
	case KeyPause:
		a.ctx.Settings.Paused = !a.ctx.Settings.Paused
	case KeyStep:
		a.ctx.Settings.Paused, a.singleStep = true, true
	case KeyRestart:
		if a.replay != nil {
			a.replay.Restart()
		} else {
			a.show(a.index)
		}
	case KeyPrevious:
		a.show((a.index + len(a.entries) - 1) % len(a.entries))
	case KeyNext:
		a.show((a.index + 1) % len(a.entries))
	case KeyPanel:
		a.panel.visible = !a.panel.visible
	case KeyResetView:
		a.ctx.Camera.SetView(a.ctx.Home)
	case KeyRecord:
		a.toggleRecording()
	case KeyProfile:
		a.ctx.Settings.Profile = !a.ctx.Settings.Profile
	case KeyCounters:
		a.ctx.Settings.Counters = !a.ctx.Settings.Counters
	}
}
