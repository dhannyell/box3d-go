package app

import (
	"fmt"
	"slices"

	b3 "github.com/dhannyell/box3d-go"
	"github.com/dhannyell/box3d-go/samples/internal/draw"
)

// historyLength is the number of steps in the chart and in the averages. It is
// about four seconds.
const historyLength = 256

// history keeps the times of the last steps, from the oldest to the newest.
type history struct {
	profiles []b3.Profile
}

func (h *history) reset() { h.profiles = h.profiles[:0] }

func (h *history) add(profile b3.Profile) {
	if len(h.profiles) == historyLength {
		h.profiles = slices.Delete(h.profiles, 0, 1)
	}
	h.profiles = append(h.profiles, profile)
}

// summary returns the time of a stage now, on average, and at most. The time now
// is the average of a few steps, so that the number is easy to read.
func (h *history) summary(stage func(*b3.Profile) float32) (now, average, highest float32) {
	const nowSteps = 10
	count := len(h.profiles)
	if count == 0 {
		return 0, 0, 0
	}
	recent := min(count, nowSteps)
	for i := range h.profiles {
		value := stage(&h.profiles[i])
		average += value / float32(count)
		highest = max(highest, value)
		if i >= count-recent {
			now += value / float32(recent)
		}
	}
	return now, average, highest
}

var (
	pairsColor   = draw.Color{102, 153, 255, 255}
	collideColor = draw.Color{255, 140, 51, 255}
	solveColor   = draw.Color{102, 204, 102, 255}
	sensorsColor = draw.Color{200, 120, 220, 255}
)

// stage is a row of the profile. The indent shows which stage it is a part of.
type stage struct {
	name   string
	indent int
	color  draw.Color
	time   func(p *b3.Profile) float32
}

var stages = []stage{
	{"step", 0, textColor, func(p *b3.Profile) float32 { return p.Step }},
	{"pairs", 0, pairsColor, func(p *b3.Profile) float32 { return p.Pairs }},
	{"collide", 0, collideColor, func(p *b3.Profile) float32 { return p.Collide }},
	{"solve", 0, solveColor, func(p *b3.Profile) float32 { return p.Solve }},
	{"setup", 1, textColor, func(p *b3.Profile) float32 { return p.SolverSetup }},
	{"constraints", 1, textColor, func(p *b3.Profile) float32 { return p.Constraints }},
	{"prepare", 2, textColor, func(p *b3.Profile) float32 { return p.PrepareConstraints }},
	{"velocities", 2, textColor, func(p *b3.Profile) float32 { return p.IntegrateVelocities }},
	{"warm start", 2, textColor, func(p *b3.Profile) float32 { return p.WarmStart }},
	{"impulses", 2, textColor, func(p *b3.Profile) float32 { return p.SolveImpulses }},
	{"positions", 2, textColor, func(p *b3.Profile) float32 { return p.IntegratePositions }},
	{"relax", 2, textColor, func(p *b3.Profile) float32 { return p.RelaxImpulses }},
	{"restitution", 2, textColor, func(p *b3.Profile) float32 { return p.Restitution }},
	{"store", 2, textColor, func(p *b3.Profile) float32 { return p.StoreImpulses }},
	{"split islands", 2, textColor, func(p *b3.Profile) float32 { return p.SplitIslands }},
	{"transforms", 1, textColor, func(p *b3.Profile) float32 { return p.Transforms }},
	{"joint events", 1, textColor, func(p *b3.Profile) float32 { return p.JointEvents }},
	{"hit events", 1, textColor, func(p *b3.Profile) float32 { return p.HitEvents }},
	{"refit", 1, textColor, func(p *b3.Profile) float32 { return p.Refit }},
	{"bullets", 1, textColor, func(p *b3.Profile) float32 { return p.Bullets }},
	{"sensor hits", 1, textColor, func(p *b3.Profile) float32 { return p.SensorHits }},
	{"sleep", 1, textColor, func(p *b3.Profile) float32 { return p.SleepIslands }},
	{"sensors", 0, sensorsColor, func(p *b3.Profile) float32 { return p.Sensors }},
}

// buildStats shows the numbers of the last step on the left side.
func (p *panel) buildStats() {
	s := &p.app.ctx.Settings
	p.begin(&p.stats, 0)
	if s.Profile {
		p.profile()
	}
	if s.Counters {
		p.counters()
	}
	p.end()
}

func (p *panel) profile() {
	const indentWidth = 10
	h := &p.app.history
	p.cells("Profile, ms", 0, dimColor, dimColor, "now", "avg", "max")
	for _, stage := range stages {
		now, average, highest := h.summary(stage.time)
		numberColor := textColor
		if average < 0.005 { // it shows as zero
			numberColor = dimColor
		}
		p.cells(stage.name, float32(stage.indent)*indentWidth, stage.color, numberColor,
			fmt.Sprintf("%.2f", now), fmt.Sprintf("%.2f", average), fmt.Sprintf("%.2f", highest))
	}
	p.y += margin
	p.timeChart()
}

// cells writes a name and numbers in columns.
func (p *panel) cells(name string, indent float32, nameColor, numberColor draw.Color, numbers ...string) {
	const cellWidth = 48
	frame := p.app.frame
	frame.AddText(p.at.x+margin+indent, p.y, name, nameColor)
	right := p.at.x + p.at.width - margin
	for i, number := range numbers {
		cellRight := right - float32(len(numbers)-1-i)*cellWidth
		frame.AddText(cellRight-frame.TextWidth(number), p.y, number, numberColor)
	}
	p.y += lineHeight
}

// timeChart shows the main stages of the last steps, one bar for each step.
func (p *panel) timeChart() {
	const height = 60
	h, frame := &p.app.history, p.app.frame
	_, _, highest := h.summary(func(profile *b3.Profile) float32 { return profile.Step })
	left, width := p.at.x+margin, p.innerWidth()/historyLength
	frame.AddRect(left, p.y, p.innerWidth(), height, buttonColor)
	for i := range h.profiles {
		profile := &h.profiles[i]
		bottom := p.y + height
		for _, part := range []struct {
			time  float32
			color draw.Color
		}{
			{profile.Pairs, pairsColor},
			{profile.Collide, collideColor},
			{profile.Solve, solveColor},
			{profile.Sensors, sensorsColor},
		} {
			if part.time <= 0 || highest <= 0 {
				continue
			}
			// The stages can overlap a little, so the bar stops at the top.
			size := min(height*part.time/highest, bottom-p.y)
			bottom -= size
			frame.AddRect(left+float32(i)*width, bottom, width, size, part.color)
		}
	}
	p.y += height + margin
}

func (p *panel) counters() {
	world, _ := p.app.sample.State()
	c, most := world.GetCounters(), world.GetMaxCapacity()
	p.cells("Counters", 0, dimColor, dimColor, "now", "max")
	number := func(name string, now, highest int) {
		p.cells(name, 0, textColor, textColor, fmt.Sprint(now), fmt.Sprint(highest))
	}
	number("bodies", c.BodyCount, most.StaticBodyCount+most.DynamicBodyCount)
	number("shapes", c.ShapeCount, most.StaticShapeCount+most.DynamicShapeCount)
	number("contacts", c.ContactCount, most.ContactCount)
	p.line(fmt.Sprintf("awake bodies %d, contacts %d", world.GetAwakeBodyCount(), c.AwakeContactCount), textColor)
	p.line(fmt.Sprintf("recycled contacts %d", c.RecycledContactCount), textColor)
	p.line(fmt.Sprintf("joints %d, islands %d", c.JointCount, c.IslandCount), textColor)
	p.line(fmt.Sprintf("tree height: static %d, moving %d", c.StaticTreeHeight, c.TreeHeight), textColor)
	p.line(fmt.Sprintf("hull tests %d, from cache %d", c.SATCallCount, c.SATCacheHitCount), textColor)
	p.line(fmt.Sprintf("impact iterations %d / %d / %d", c.DistanceIterations, c.PushBackIterations, c.RootIterations), textColor)

	p.y += margin
	p.line("contacts with 1, 2, ... manifolds", dimColor)
	p.barChart(c.ManifoldCounts[:], pairsColor)

	// The last count is not a color. It holds the rest.
	colors, rest := c.ColorCounts[:len(c.ColorCounts)-1], c.ColorCounts[len(c.ColorCounts)-1]
	p.line(fmt.Sprintf("constraints in %d colors, %d without", len(colors), rest), dimColor)
	p.barChart(colors, solveColor)

	frame := p.app.frame
	instances := 0
	for _, batch := range frame.Batches {
		instances += len(batch.Instances)
	}
	p.line(fmt.Sprintf("drawn: %d shapes, %d models", instances, len(frame.Batches)), textColor)
	p.line(fmt.Sprintf("%d lines, %d points", len(frame.Lines)/2, len(frame.Points)), textColor)
}

// barChart shows a bar for each count.
func (p *panel) barChart(counts []int, color draw.Color) {
	const height, gap = 40, 1
	left, width := p.at.x+margin, p.innerWidth()/float32(len(counts))
	p.app.frame.AddRect(left, p.y, p.innerWidth(), height, buttonColor)
	if highest := slices.Max(counts); highest > 0 {
		for i, count := range counts {
			size := height * float32(count) / float32(highest)
			p.app.frame.AddRect(left+float32(i)*width, p.y+height-size, width-gap, size, color)
		}
	}
	p.y += height + margin
}
