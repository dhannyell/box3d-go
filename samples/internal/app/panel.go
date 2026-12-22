package app

import (
	"fmt"

	"github.com/dhannyell/box3d-go/samples/internal/draw"
)

var (
	textColor   = draw.Color{235, 235, 240, 255}
	dimColor    = draw.Color{160, 165, 175, 255}
	panelColor  = draw.Color{24, 27, 33, 225}
	buttonColor = draw.Color{52, 58, 70, 255}
	hoverColor  = draw.Color{72, 80, 97, 255}
	accentColor = draw.Color{86, 140, 210, 255}
)

const (
	panelWidth = 210
	rowHeight  = 22
	rowGap     = 3
	margin     = 8
	textTop    = 3
)

// panel is the column of controls on the right side. Each control is a call that
// draws it and tells if the user changed it, so it keeps no list of controls.
type panel struct {
	app     *App
	visible bool

	// pressed is true in the frame after a click, and held during a drag.
	pressed, held bool

	// active is the slider that the mouse drags.
	active string

	offset, height, y float32
}

// left is the left edge of the panel. The scene ends there.
func (p *panel) left() float32 {
	if !p.visible {
		return float32(p.app.frame.Width)
	}
	return float32(max(p.app.frame.Width-panelWidth, 1))
}

func (p *panel) contains(x float32) bool { return p.visible && x >= p.left() }

func (p *panel) scroll(notches float32) { p.offset += 60 * notches }

func (p *panel) show() {
	if p.visible {
		p.build()
	}
	p.pressed = false
	if !p.held {
		p.active = ""
	}
}

func (p *panel) build() {
	a, s := p.app, &p.app.ctx.Settings
	viewHeight := float32(a.frame.Height)
	p.offset = min(max(p.offset, viewHeight-p.height), 0)
	a.frame.AddRect(p.left(), 0, panelWidth, viewHeight, panelColor)
	p.y = margin + p.offset
	start := p.y

	p.label(fmt.Sprintf("%.1f ms per frame", 1000*a.frameTime))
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

	top := p.y
	p.y += margin + rowHeight
	first := p.y
	a.sample.Panel(p)
	if p.y == first {
		p.y = top
	} else {
		a.frame.AddText(p.left()+margin, top+margin+textTop, "Sample", dimColor)
	}
	p.title("Show")
	p.Checkbox("Shapes", &s.Shapes)
	p.Checkbox("Joints", &s.Joints)
	p.Checkbox("Joint forces", &s.JointExtras)
	p.Checkbox("Contact points", &s.Contacts)
	p.Checkbox("Contact normals", &s.ContactNormals)
	p.Checkbox("Contact forces", &s.ContactForces)
	p.Checkbox("Bounds", &s.Bounds)
	p.Checkbox("Mass", &s.Mass)
	p.Checkbox("Islands", &s.Islands)
	p.Checkbox("Counters", &s.Counters)
	// A replay uses the solver settings of the recording.
	if a.replay == nil {
		p.title("Solver")
		p.Checkbox("Sleep", &s.Sleep)
		p.Checkbox("Warm starting", &s.WarmStarting)
		p.Checkbox("Continuous", &s.Continuous)
		p.Slider("Hertz", &s.Hertz, 15, 240)
		p.IntSlider("Sub-steps", &s.SubStepCount, 1, 16)
	}

	next := a.index
	category := ""
	for i, entry := range a.entries {
		if entry.Category != category {
			category = entry.Category
			p.title(category)
		}
		if p.row(entry.Name, i == a.index) {
			next = i
		}
	}
	p.height = p.y - start + 2*margin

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
	p.app.frame.AddText(p.left()+margin, p.y+textTop, text, dimColor)
	p.y += rowHeight
}

func (p *panel) label(text string) {
	p.app.frame.AddText(p.left()+margin, p.y+textTop, text, textColor)
	p.y += rowHeight
}

// isOver tells if the mouse is on the current row.
func (p *panel) isOver() bool {
	a := p.app
	return a.mouseX >= p.left()+margin && a.mouseY >= p.y && a.mouseY < p.y+rowHeight
}

func (p *panel) row(text string, selected bool) bool {
	color := buttonColor
	if selected {
		color = accentColor
	} else if p.isOver() {
		color = hoverColor
	}
	p.app.frame.AddRect(p.left()+margin, p.y, panelWidth-2*margin, rowHeight, color)
	p.app.frame.AddText(p.left()+2*margin, p.y+textTop, text, textColor)
	clicked := p.pressed && p.isOver()
	p.y += rowHeight + rowGap
	return clicked
}

// Button shows a button.
func (p *panel) Button(label string) bool { return p.row(label, false) }

// Checkbox shows a box that the user can mark.
func (p *panel) Checkbox(label string, value *bool) bool {
	const size = 14
	left, top := p.left()+margin, p.y+(rowHeight-size)/2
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
		p.active = label
	}
	left, width := p.left()+margin, float32(panelWidth-2*margin)
	return min(max((p.app.mouseX-left)/width, 0), 1), p.active == label
}

func (p *panel) bar(text string, part float32) {
	left, width := p.left()+margin, float32(panelWidth-2*margin)
	p.app.frame.AddRect(left, p.y, width, rowHeight, buttonColor)
	p.app.frame.AddRect(left, p.y, width*part, rowHeight, accentColor)
	p.app.frame.AddText(left+margin, p.y+textTop, text, textColor)
	p.y += rowHeight + rowGap
}
