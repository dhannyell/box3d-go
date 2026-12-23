package draw

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
	"github.com/dhannyell/box3d-go/samples"
)

// outlineColor marks the selected body.
const outlineColor b3.HexColor = 0xFFC733

// edge is a side of one or two triangles, with their normals.
type edge struct {
	from, to b3.Vec3
	normals  [2]b3.Vec3
	isShared bool
}

// isOutline reports whether the eye sees the end of the model at the edge: it
// sees one triangle from the front and the other from the back.
func (e *edge) isOutline(eye b3.Vec3) bool {
	view := eye.Sub(e.from)
	return !e.isShared || (e.normals[0].Dot(view) > 0) != (e.normals[1].Dot(view) > 0)
}

// findEdges pairs the triangles that touch. The corners of a face have their own
// vertices, so it compares positions.
func (m *Model) findEdges() {
	type corner [3]int32
	type side [2]corner
	const cellsPerMeter = 10000
	cornerOf := func(p b3.Vec3) corner {
		cell := func(v float32) int32 { return int32(math.Round(float64(v) * cellsPerMeter)) }
		return corner{cell(p.X), cell(p.Y), cell(p.Z)}
	}

	// open holds the sides that still have one triangle.
	open := map[side]int{}
	for i := 0; i < len(m.Indices); i += 3 {
		var p [3]b3.Vec3
		var c [3]corner
		for k := range p {
			p[k] = m.Vertices[m.Indices[i+k]].Position
			c[k] = cornerOf(p[k])
		}
		if c[0] == c[1] || c[1] == c[2] || c[2] == c[0] {
			continue // at the poles of a sphere
		}
		normal := b3.Cross(p[1].Sub(p[0]), p[2].Sub(p[0]))
		for k := range p {
			next := (k + 1) % 3
			// The neighbor has the same side in the other direction.
			opposite := side{c[next], c[k]}
			if index, ok := open[opposite]; ok {
				m.edges[index].normals[1], m.edges[index].isShared = normal, true
				delete(open, opposite)
				continue
			}
			open[side{c[k], c[next]}] = len(m.edges)
			m.edges = append(m.edges, edge{from: p[k], to: p[next], normals: [2]b3.Vec3{normal}})
		}
	}
}

// addOutline draws the border of a solid as the camera sees it.
func (f *Frame) addOutline(s *solid, transform b3.WorldTransform) {
	if s.model.edges == nil {
		s.model.findEdges()
	}
	t := b3.MulTransforms(transform, s.local)
	eye := f.Camera.Eye()
	localEye := b3.InvTransformPoint(t, eye).Mul(1 / s.scale)

	// A line is one pixel wide, so a few lines side by side make a thick one.
	right, up, _ := f.Camera.Basis()
	pixel := 2 * float32(math.Tan(samples.FieldOfView/2)) / float32(max(f.Camera.Height, 1))
	offsets := [...]b3.Vec3{{}, right, right.Mul(-1), up, up.Mul(-1)}
	for i := range s.model.edges {
		e := &s.model.edges[i]
		if !e.isOutline(localEye) {
			continue
		}
		from, to := b3.TransformPoint(t, e.from.Mul(s.scale)), b3.TransformPoint(t, e.to.Mul(s.scale))
		fromPixel, toPixel := pixel*from.Sub(eye).Len(), pixel*to.Sub(eye).Len()
		for _, offset := range offsets {
			f.AddSegment(from.Add(offset.Mul(fromPixel)), to.Add(offset.Mul(toPixel)), outlineColor)
		}
	}
}
