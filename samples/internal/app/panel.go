package app

import (
	"fmt"
	"math"

	"github.com/dhannyell/box3d-go/samples/internal/draw"
)

var (
	textColor   = draw.Color{235, 235, 240, 255}
	dimColor    = draw.Color{160, 165, 175, 255}
	panelColor  = draw.Color{24, 27, 33, 225}
	buttonColor = draw.Color{52, 58, 70, 255}
	hoverColor  = draw.Color{72, 80, 97, 255}
	accentColor = draw.Color{86, 140, 210, 255}
	nameColor   = draw.Color{230, 180, 60, 255}
	alertColor  = draw.Color{240, 90, 90, 255}
)

const (
	panelWidth = 240
	statsWidth = 270
	rowHeight  = 22
	lineHeight = 18
	rowGap     = 3
	margin     = 8
	textTop    = 3

	radToDeg = 180 / math.Pi
)

// column is a part of the window with controls or numbers. The wheel scrolls it.
type column struct {
	x, width, offset, height float32
}

// panel is the column of controls on the right side, and the column of numbers
// on the left side. Each control is a call that draws it and tells if the user
// changed it, so the panel keeps no list of controls.
type panel struct {
	app     *App
	visible bool

	// pressed is true in the frame after a click, and held during a drag.
	pressed, held bool

	// open holds the sections that show their content.
	open map[string]bool

	// active is the slider that the mouse drags. The section is a part of it,
	// because two sections can have a slider with the same label.
	active, section string

	controls, stats column

	// at is the column that the next control goes in, at the height y.
	at *column
	y  float32
}

func newPanel(a *App) panel {
	return panel{app: a, visible: true, open: map[string]bool{}, controls: column{width: panelWidth}, stats: column{width: statsWidth}}
}

// left is the left edge of the controls. The scene ends there.
func (p *panel) left() float32 {
	if !p.visible {
		return float32(p.app.frame.Width)
	}
	return float32(max(p.app.frame.Width-panelWidth, 1))
}

func (p *panel) hasStats() bool {
	s := &p.app.ctx.Settings
	return p.visible && (s.Profile || s.Counters)
}

// textLeft is where the text of the sample starts.
func (p *panel) textLeft() float32 {
	const gap = 10
	if p.hasStats() {
		return statsWidth + gap
	}
	return gap
}

func (p *panel) contains(x float32) bool {
	return p.visible && x >= p.left() || p.hasStats() && x < statsWidth
}

func (p *panel) scroll(x, notches float32) {
	c := &p.controls
	if x < p.left() {
		c = &p.stats
	}
	c.offset += 60 * notches
}

func (p *panel) show() {
	if p.hasStats() {
		p.buildStats()
	}
	if p.visible {
		p.build()
	}
	p.pressed = false
	if !p.held {
		p.active = ""
	}
}

// begin starts a column. The next controls go in it, until end.
func (p *panel) begin(c *column, x float32) {
	viewHeight := float32(p.app.frame.Height)
	c.x, c.offset = x, min(max(c.offset, viewHeight-c.height), 0)
	p.app.frame.AddRect(x, 0, c.width, viewHeight, panelColor)
	p.at, p.y, p.section = c, margin+c.offset, ""
}

func (p *panel) end() { p.at.height = p.y - p.at.offset + margin }

func (p *panel) build() {
	a, s := p.app, &p.app.ctx.Settings
	p.begin(&p.controls, p.left())
	p.info()
	if p.Button(choose(s.Paused, "Continue (P)", "Pause (P)")) {
		a.KeyDown(KeyPause)
	}
	if p.Button("One step (O)") {
		a.KeyDown(KeyStep)
	}
	restart := p.Button("Restart (R)")
	if p.Button("Reset the view (Home)") {
		a.KeyDown(KeyResetView)
	}
	record := p.Button(a.recordLabel())
	p.Checkbox("Profile (I)", &s.Profile)
	p.Checkbox("Counters (M)", &s.Counters)

	top := p.y
	p.y += margin + rowHeight
	first := p.y
	a.sample.Panel(p)
	if p.y == first {
		p.y = top
	} else {
		a.frame.AddText(p.at.x+margin, top+margin+textTop, "Sample", dimColor)
	}

	p.title("Settings")
	// A replay uses the solver settings of the recording.
	if a.replay == nil && p.header("Solver") {
		p.solverSettings()
	}
	if p.header("Show") {
		p.drawSettings()
	}
	p.title("Samples")
	next := p.sampleList()
	p.end()

	// The sample changes last, because the controls above belong to the old one.
	switch {
	case next != a.index:
		a.show(next)
	case restart:
		a.KeyDown(KeyRestart)
	case record:
		a.KeyDown(KeyRecord)
	}
}

// info shows the name of the sample, the time and the camera.
func (p *panel) info() {
	a := p.app
	entry, camera := a.entries[a.index], &a.ctx.Camera
	_, steps := a.sample.State()
	p.line(entry.Name, nameColor)
	p.line(entry.Category, dimColor)
	p.line(fmt.Sprintf("%.1f ms per frame", 1000*a.frameTime), textColor)
	// The pause has no line of its own, because it would move the buttons.
	if a.ctx.Settings.Paused {
		p.line(fmt.Sprintf("step %d, paused", steps), alertColor)
	} else {
		p.line(fmt.Sprintf("step %d", steps), textColor)
	}
	p.line(fmt.Sprintf("pivot (%.1f, %.1f, %.1f) m", camera.Pivot.X, camera.Pivot.Y, camera.Pivot.Z), textColor)
	p.line(fmt.Sprintf("yaw %.0f, pitch %.0f, radius %.1f m", radToDeg*camera.Yaw, radToDeg*camera.Pitch, camera.Radius), textColor)
	p.y += margin
}

func (p *panel) solverSettings() {
	const centimeters = 100
	s := &p.app.ctx.Settings
	p.IntSlider("Sub-steps", &s.SubStepCount, 1, 50)
	p.IntSlider("Bounce iterations", &s.BounceIterations, 0, 8)
	p.Slider("Hertz", &s.Hertz, 5, 240)
	if maxWorkers := p.app.host.MaxWorkers; maxWorkers > 1 {
		p.IntSlider("Workers", &s.WorkerCount, 1, maxWorkers)
	}
	recycle := centimeters * s.RecycleDistance
	if p.Slider("Recycle distance (cm)", &recycle, 0, 10) {
		s.RecycleDistance = recycle / centimeters
	}
	p.Checkbox("Sleep", &s.Sleep)
	p.Checkbox("Warm starting", &s.WarmStarting)
	p.Checkbox("Continuous", &s.Continuous)
	p.Checkbox("Bounce propagation", &s.BouncePropagation)
}

func (p *panel) drawSettings() {
	s := &p.app.ctx.Settings
	p.Checkbox("Shapes", &s.Shapes)
	p.Checkbox("Joints", &s.Joints)
	p.Checkbox("Joint forces", &s.JointExtras)
	p.Checkbox("Bounds", &s.Bounds)
	p.Checkbox("Mass", &s.Mass)
	p.Checkbox("Sleep speeds", &s.SleepSpeeds)
	p.Checkbox("Body names", &s.BodyNames)
	p.Checkbox("Graph colors", &s.GraphColors)
	p.Checkbox("Islands", &s.Islands)
	p.Checkbox("Contact points", &s.Contacts)
	p.Checkbox("Contact normals", &s.ContactNormals)
	p.Checkbox("Contact forces", &s.ContactForces)
	p.Checkbox("Contact features", &s.ContactFeatures)
	p.Checkbox("Contacts on body A", &s.ContactsOnA)
}

// sampleList shows a section for each category. It returns the sample that the
// user wants to see.
func (p *panel) sampleList() int {
	a := p.app
	next := a.index
	category, isOpen := "", false
	for i, entry := range a.entries {
		if entry.Category != category {
			category = entry.Category
			isOpen = p.header(category)
		}
		if isOpen && p.row(entry.Name, 2*margin, i == a.index) {
			next = i
		}
	}
	return next
}

func (a *App) recordLabel() string {
	_, isRecording := a.sample.RecordedSteps()
	switch {
	case a.replay != nil:
		return "Back to the sample (C)"
	case isRecording:
		return "Stop and replay (C)"
	default:
		return "Record (C)"
	}
}

func choose(condition bool, yes, no string) string {
	if condition {
		return yes
	}
	return no
}

func (p *panel) title(text string) {
	p.y += margin
	p.app.frame.AddText(p.at.x+margin, p.y+textTop, text, dimColor)
	p.y += rowHeight
}

// line writes a line of text.
func (p *panel) line(text string, color draw.Color) {
	p.app.frame.AddText(p.at.x+margin, p.y, text, color)
	p.y += lineHeight
}

// header shows a section that a click opens or closes. It returns true when the
// content must appear below it.
func (p *panel) header(text string) bool {
	p.section = text
	if p.row(choose(p.open[text], "-  ", "+  ")+text, 0, false) {
		p.open[text] = !p.open[text]
	}
	return p.open[text]
}

// isOver tells if the mouse is on the current row.
func (p *panel) isOver() bool {
	a := p.app
	left := p.at.x + margin
	return a.mouseX >= left && a.mouseX < left+p.innerWidth() && a.mouseY >= p.y && a.mouseY < p.y+rowHeight
}

// innerWidth is the width of a control.
func (p *panel) innerWidth() float32 { return p.at.width - 2*margin }

// row shows a text that the user can click. The indent moves it to the right.
func (p *panel) row(text string, indent float32, selected bool) bool {
	color := buttonColor
	if selected {
		color = accentColor
	} else if p.isOver() {
		color = hoverColor
	}
	left := p.at.x + margin + indent
	p.app.frame.AddRect(left, p.y, p.innerWidth()-indent, rowHeight, color)
	p.app.frame.AddText(left+margin, p.y+textTop, text, textColor)
	clicked := p.pressed && p.isOver()
	p.y += rowHeight + rowGap
	return clicked
}

// Button shows a button.
func (p *panel) Button(label string) bool { return p.row(label, 0, false) }

// Checkbox shows a box that the user can mark.
func (p *panel) Checkbox(label string, value *bool) bool {
	const size = 14
	left, top := p.at.x+margin, p.y+(rowHeight-size)/2
	p.app.frame.AddRect(left, top, size, size, hoverColor)
	if *value {
		p.app.frame.AddRect(left+3, top+3, size-6, size-6, accentColor)
	}
	p.app.frame.AddText(left+size+margin, p.y+textTop, label, textColor)
	clicked := p.pressed && p.isOver()
	if clicked {
		*value = !*value
	}
	p.y += rowHeight
	return clicked
}

// Slider shows a value that the user can drag.
func (p *panel) Slider(label string, value *float32, low, high float32) bool {
	old := *value
	if part, isActive := p.dragged(label); isActive {
		*value = low + (high-low)*part
	}
	p.bar(fmt.Sprintf("%s: %.3g", label, *value), (*value-low)/(high-low))
	return *value != old
}

// IntSlider is a [panel.Slider] for whole numbers.
func (p *panel) IntSlider(label string, value *int, low, high int) bool {
	old, length := *value, float32(high-low)
	if part, isActive := p.dragged(label); isActive {
		*value = low + int(length*part+0.5)
	}
	p.bar(fmt.Sprintf("%s: %d", label, *value), float32(*value-low)/length)
	return *value != old
}

// dragged returns the place of the mouse on a slider, from 0 to 1.
func (p *panel) dragged(label string) (part float32, isActive bool) {
	if p.pressed && p.isOver() {
		p.active = p.section + "/" + label
	}
	left, width := p.at.x+margin, p.innerWidth()
	return min(max((p.app.mouseX-left)/width, 0), 1), p.active == p.section+"/"+label
}

func (p *panel) bar(text string, part float32) {
	left, width := p.at.x+margin, p.innerWidth()
	p.app.frame.AddRect(left, p.y, width, rowHeight, buttonColor)
	p.app.frame.AddRect(left, p.y, width*part, rowHeight, accentColor)
	p.app.frame.AddText(left+margin, p.y+textTop, text, textColor)
	p.y += rowHeight + rowGap
}
