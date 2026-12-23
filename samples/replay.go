package samples

import (
	b3 "github.com/dhannyell/box3d-go"
)

// replayBudget is the memory for the states that make a seek fast. The default
// of the player is too much for a page in a browser.
const replayBudget = 64 << 20

// Replay is a sample that shows a recording of another one.
type Replay struct {
	Base

	player *b3.Player

	speed       float32
	loop        bool
	showQueries bool
}

// NewReplay opens a recording that has at least one step. It keeps the camera.
//
// Destroy the recorded sample first. The new world then takes its place, so the
// ids of its shapes are the same, and the ground keeps its grid.
func NewReplay(ctx *Context, data []byte) (*Replay, error) {
	player, err := b3.NewPlayer(data, ctx.Settings.WorkerCount)
	if err != nil {
		return nil, err
	}
	player.SetKeyframePolicy(replayBudget, 0)
	player.SetDebugShapeCallbacks(ctx.CreateDebugShape, ctx.DestroyDebugShape)
	base := Base{Context: ctx, World: player.WorldId()}
	return &Replay{Base: base, player: player, speed: 1, loop: true, showQueries: true}, nil
}

// TimeStep returns the time to show each frame, in seconds.
func (r *Replay) TimeStep() float32 { return r.player.Info().TimeStep / r.speed }

// Step shows the next frame. After the last one, it can start again.
func (r *Replay) Step() {
	if r.player.AtEnd() && r.loop {
		r.player.Restart()
		return
	}
	r.player.StepFrame()
}

// State returns the world and the frame that it shows.
func (r *Replay) State() (world b3.WorldId, steps int) { return r.World, r.player.Frame() }

// Restart goes back to the first frame.
func (r *Replay) Restart() { r.player.Restart() }

// Destroy closes the player, and this destroys its world.
func (r *Replay) Destroy() { r.player.Close() }

// Grab takes no body, because a change makes the replay differ.
func (r *Replay) Grab(_, _ float32) bool { return false }

// Throw does nothing, for the same reason.
func (r *Replay) Throw(_, _ float32, _ Projectile) {}

// Panel shows the time line.
func (r *Replay) Panel(c Controls) {
	frame := r.player.Frame()
	if c.IntSlider("Frame", &frame, 0, r.player.FrameCount()) {
		r.pauseAt(frame)
	}
	if c.Button("One frame back") {
		r.pauseAt(max(r.player.Frame()-1, 0))
	}
	c.Slider("Speed", &r.speed, 0.1, 4)
	c.Checkbox("Loop", &r.loop)
	c.Checkbox("Queries", &r.showQueries)
}

func (r *Replay) pauseAt(frame int) {
	r.Context.Settings.Paused = true
	r.player.SeekFrame(frame)
}

// Render draws the world, and the queries that the recorded sample made in this
// frame.
func (r *Replay) Render() {
	r.Print("replay: frame %d of %d", r.player.Frame(), r.player.FrameCount())
	if frame := r.player.DivergeFrame(); frame >= 0 {
		r.Print("the replay differs from the recording at frame %d", frame)
	}
	if err := r.player.Err(); err != nil {
		r.Print("the replay stopped: %v", err)
	}
	r.Base.Render()
	if r.showQueries {
		const noSelection = -1
		r.player.DrawQueries(&r.Context.Draw, noSelection)
	}
}
