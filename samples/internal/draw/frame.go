// Package draw collects what a frame shows. It does not need a GPU: package
// render puts the result on the screen.
package draw

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
	"github.com/dhannyell/box3d-go/samples"
)

// Color is red, green, blue and alpha, as the GPU reads them.
type Color [4]uint8

func colorOf(c b3.HexColor) Color {
	r, g, b := c.RGB()
	return Color{r, g, b, 255}
}

// gridAlpha marks an instance that gets the pattern of the ground. No solid
// uses alpha for anything else.
const gridAlpha = 0

// Instance is one solid. The rows hold the rotation with the scale, and the
// position in the last column.
type Instance struct {
	Rows  [3][4]float32
	Color Color
}

// LineVertex is one end of a segment.
type LineVertex struct {
	Position b3.Vec3
	Color    Color
}

// Point is a disk that has the same size at every distance.
type Point struct {
	Position b3.Vec3
	Size     float32
	Color    Color
}

// Batch is every instance of one model.
type Batch struct {
	Model     *Model
	Instances []Instance
}

// Frame is everything to show. Draw the overlay last, on top of the rest.
type Frame struct {
	// Camera has the size of the scene. The overlay covers the whole window, of
	// Width by Height logical pixels.
	Camera        *samples.Camera
	Width, Height int

	Batches []*Batch
	Lines   []LineVertex
	Points  []Point
	Overlay []OverlayVertex

	// Dead are the models that no shape uses any more. The renderer frees them
	// and empties the list.
	Dead []*Model

	atlas   *Atlas
	byModel map[*Model]*Batch
	models  models
}

// NewFrame returns an empty frame. The atlas holds the letters of its texts.
func NewFrame(camera *samples.Camera, atlas *Atlas) *Frame {
	return &Frame{Camera: camera, atlas: atlas, byModel: map[*Model]*Batch{}, models: models{byKey: map[any]*Model{}}}
}

// Reset removes everything, and keeps the memory for the next frame.
func (f *Frame) Reset() {
	live := f.Batches[:0]
	for _, batch := range f.Batches {
		if batch.Model.users == 0 {
			delete(f.byModel, batch.Model)
			continue
		}
		batch.Instances = batch.Instances[:0]
		live = append(live, batch)
	}
	f.Batches = live
	f.Lines, f.Points, f.Overlay = f.Lines[:0], f.Points[:0], f.Overlay[:0]
}

// Follow makes a context draw what is near its camera.
func Follow(ctx *samples.Context) {
	const reach = 1000
	extent := b3.Vec3{X: reach, Y: reach, Z: reach}
	pivot := ctx.Camera.Pivot
	ctx.Draw.DrawingBounds = b3.AABB{LowerBound: pivot.Sub(extent), UpperBound: pivot.Add(extent)}
}

// Connect makes a context draw into the frame.
func (f *Frame) Connect(ctx *samples.Context) {
	ctx.CreateDebugShape = func(shapeId b3.ShapeId) any { return f.models.solidOf(shapeId) }
	ctx.DestroyDebugShape = func(userShape any) {
		if model := userShape.(*solid).model; f.models.release(model) {
			f.Dead = append(f.Dead, model)
		}
	}

	ctx.Draw = b3.DefaultDebugDraw()
	ctx.Draw.DrawShape = func(shapeId b3.ShapeId, userShape any, transform b3.WorldTransform, color b3.HexColor) {
		f.addSolid(userShape.(*solid), transform, color, shapeId == ctx.Ground)
		if shapeId.GetBody() == ctx.Selected {
			f.addOutline(userShape.(*solid), transform)
		}
	}
	ctx.Draw.DrawSegment = f.AddSegment
	ctx.Draw.DrawTransform = func(t b3.WorldTransform) {
		const length = 0.2
		f.AddSegment(t.P, b3.TransformPoint(t, b3.Vec3{X: length}), b3.ColorRed)
		f.AddSegment(t.P, b3.TransformPoint(t, b3.Vec3{Y: length}), b3.ColorGreen)
		f.AddSegment(t.P, b3.TransformPoint(t, b3.Vec3{Z: length}), b3.ColorBlue)
	}
	ctx.Draw.DrawPoint = func(p b3.Pos, size float32, color b3.HexColor) {
		f.Points = append(f.Points, Point{Position: p, Size: size, Color: colorOf(color)})
	}
	ctx.Draw.DrawAABB = func(box b3.AABB, color b3.HexColor) {
		half := box.UpperBound.Sub(box.LowerBound).Mul(0.5)
		f.addBox(half, b3.WorldTransform{P: box.LowerBound.Add(half), Q: b3.QuatIdentity()}, color)
	}
	ctx.Draw.DrawBox = f.addBox
	ctx.Draw.DrawSphere = func(p b3.Pos, radius float32, color b3.HexColor, _ float32) {
		f.addSphere(p, radius, color)
	}
	ctx.Draw.DrawCapsule = func(p1, p2 b3.Pos, radius float32, color b3.HexColor, _ float32) {
		f.addSphere(p1, radius, color)
		f.addSphere(p2, radius, color)
		f.AddSegment(p1, p2, color)
	}
	ctx.Draw.DrawString = func(p b3.Pos, text string, color b3.HexColor) {
		if x, y, visible := f.Camera.Project(p); visible {
			f.AddText(x, y, text, colorOf(color))
		}
	}
}

func (f *Frame) addSolid(s *solid, transform b3.WorldTransform, color b3.HexColor, isGround bool) {
	batch := f.byModel[s.model]
	if batch == nil {
		batch = &Batch{Model: s.model}
		f.byModel[s.model] = batch
		f.Batches = append(f.Batches, batch)
	}
	t := b3.MulTransforms(transform, s.local)
	m := b3.MakeMatrixFromQuat(t.Q)
	instance := Instance{Color: colorOf(color), Rows: [3][4]float32{
		{s.scale * m.Cx.X, s.scale * m.Cy.X, s.scale * m.Cz.X, t.P.X},
		{s.scale * m.Cx.Y, s.scale * m.Cy.Y, s.scale * m.Cz.Y, t.P.Y},
		{s.scale * m.Cx.Z, s.scale * m.Cy.Z, s.scale * m.Cz.Z, t.P.Z},
	}}
	if isGround {
		instance.Color[3] = gridAlpha
	}
	batch.Instances = append(batch.Instances, instance)
}

// addSphere adds one circle around each axis.
func (f *Frame) addSphere(center b3.Pos, radius float32, color b3.HexColor) {
	const segmentCount = 24
	x, y, z := b3.Vec3{X: radius}, b3.Vec3{Y: radius}, b3.Vec3{Z: radius}
	for _, axes := range [][2]b3.Vec3{{x, y}, {y, z}, {z, x}} {
		from := center.Add(axes[0])
		for i := range segmentCount {
			sin, cos := math.Sincos(2 * math.Pi * float64(i+1) / segmentCount)
			to := center.Add(axes[0].Mul(float32(cos))).Add(axes[1].Mul(float32(sin)))
			f.AddSegment(from, to, color)
			from = to
		}
	}
}

// AddSegment adds a line between two world points.
func (f *Frame) AddSegment(p1, p2 b3.Pos, color b3.HexColor) {
	c := colorOf(color)
	f.Lines = append(f.Lines, LineVertex{p1, c}, LineVertex{p2, c})
}

func (f *Frame) addBox(half b3.Vec3, transform b3.WorldTransform, color b3.HexColor) {
	// Bit n of the index chooses the side on axis n.
	var corners [8]b3.Pos
	for i := range corners {
		p := half
		if i&1 == 0 {
			p.X = -p.X
		}
		if i&2 == 0 {
			p.Y = -p.Y
		}
		if i&4 == 0 {
			p.Z = -p.Z
		}
		corners[i] = b3.TransformPoint(transform, p)
	}
	for i := range corners {
		for _, axis := range []int{1, 2, 4} {
			if i&axis == 0 {
				f.AddSegment(corners[i], corners[i|axis], color)
			}
		}
	}
}
