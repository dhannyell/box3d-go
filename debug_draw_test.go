package b3

import (
	"fmt"
	"hash"
	"hash/fnv"
	"math"
	"slices"
	"strings"
	"testing"
)

// traceDrawing logs what the callbacks of debug draw receive. It is nil in a
// trace that does not draw.
type traceDrawing struct {
	digest         hash.Hash64
	count          int
	userShapeCount int
}

// traceDrawSteps also draws the world after each change.
func traceDrawSteps(a *traceArgs) []float32 {
	a.drawing = &traceDrawing{digest: fnv.New64a()}
	return a.surfaceSteps(meshGround)
}

// traceDrawJoints also draws the world after each step.
func traceDrawJoints(a *traceArgs) []float32 {
	a.drawing = &traceDrawing{digest: fnv.New64a()}
	return traceJointSteps(a)
}

func (d *traceDrawing) addCallbacks(def *WorldDef) {
	if d == nil {
		return
	}
	def.CreateDebugShape = func(shapeId ShapeId) any {
		d.userShapeCount++
		hashInts(d.digest, int(shapeId.index1), int(shapeId.GetType()))
		return d.userShapeCount
	}
	def.DestroyDebugShape = func(userShape any) { hashInts(d.digest, -userShape.(int)) }
}

func (d *traceDrawing) log(tag int, color HexColor, values ...any) {
	d.count++
	hashInts(d.digest, tag, int(int32(color)))
	hashValues(d.digest, values...)
}

// flat draws the world and returns what the callbacks got since the last time.
func (d *traceDrawing) flat(worldId WorldId, pick int) []float32 {
	if d == nil {
		return nil
	}
	w := getWorldFromId(worldId)
	for i := range w.bodies {
		if w.bodies[i].id != nullIndex && i%3 != 0 {
			w.makeBodyId(&w.bodies[i]).SetName(fmt.Sprintf("body %d", i))
		}
	}

	draw := DefaultDebugDraw()
	draw.DrawShape = func(_ ShapeId, userShape any, transform WorldTransform, color HexColor) {
		d.log(1, color, int32(userShape.(int)), transform)
	}
	draw.DrawSegment = func(p1, p2 Pos, color HexColor) { d.log(2, color, p1, p2) }
	draw.DrawTransform = func(transform WorldTransform) { d.log(3, 0, transform) }
	draw.DrawPoint = func(p Pos, size float32, color HexColor) { d.log(4, color, p, size) }
	draw.DrawAABB = func(box AABB, color HexColor) { d.log(5, color, box) }
	draw.DrawBox = func(extents Vec3, transform WorldTransform, color HexColor) { d.log(6, color, extents, transform) }
	draw.DrawString = func(p Pos, text string, color HexColor) {
		// C writes a zero without the prefix, and an infinity in another way.
		if text == "   0X0" {
			text = "   0"
		}
		text = strings.ReplaceAll(text, "+Inf", "inf")
		d.log(7, color, p, []byte(text))
	}
	draw.DrawShapes = pick&1 != 0
	draw.DrawJoints = pick&6 != 0
	draw.DrawJointExtras = pick&8 != 0
	draw.DrawBounds = pick&16 != 0
	draw.DrawMass = pick&32 != 0
	draw.DrawSleep = pick&64 != 0
	draw.DrawBodyNames = pick&128 != 0
	draw.DrawContacts = pick&0x300 != 0
	draw.DrawAnchorA = pick&0x400 != 0
	draw.DrawGraphColors = pick&0x1800 == 0
	draw.DrawIslands = pick&0x2000 != 0
	draw.DrawContactNormals = pick>>14%5 == 0
	draw.DrawContactForces = pick>>14%5 < 3
	draw.DrawContactFeatures = pick>>14%5 == 3
	draw.ForceScale = pickNumber(pick, 7, 3, 0.001, 0.1)
	draw.JointScale = pickNumber(pick, 11, 4, 0, 0.7)
	if pick%13 == 0 {
		draw.DrawingBounds = AABB{LowerBound: Vec3{X: -1, Y: -2, Z: -1}, UpperBound: Vec3{X: 2, Y: 1, Z: 1.5}}
	}
	if pick%17 == 0 {
		draw.MaskBits = 2
	}
	d.count = 0
	worldId.Draw(&draw)
	out := flat(d.count, d.digest.Sum64())
	d.digest.Reset()
	return out
}

// drawAll turns every option on.
func drawAll(draw *DebugDraw) {
	draw.DrawShapes, draw.DrawJoints, draw.DrawJointExtras, draw.DrawBounds = true, true, true, true
	draw.DrawMass, draw.DrawSleep, draw.DrawBodyNames, draw.DrawIslands = true, true, true, true
	draw.DrawContacts, draw.DrawContactForces = true, true
}

func TestDrawSkipsMissingFunctions(t *testing.T) {
	worldId := createTestWorld(t)
	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	ground := CreateBody(worldId, &bodyDef)
	CreateHullShape(ground, &shapeDef, MakeBoxHull(5, 1, 5))
	bodyDef.Type, bodyDef.Position.Y, bodyDef.Name = DynamicBody, 1.5, "box"
	shapeDef.BaseMaterial.CustomColor = MakeDebugColor(ColorPink, DebugMaterialMetallic)
	box := CreateBody(worldId, &bodyDef)
	CreateHullShape(box, &shapeDef, MakeCubeHull(0.5))
	weldDef := DefaultWeldJointDef()
	weldDef.BodyIdA, weldDef.BodyIdB = ground, box
	weldDef.CollideConnected = true
	CreateWeldJoint(worldId, &weldDef)
	worldId.Step(1.0/60, 4)

	draw := DefaultDebugDraw()
	drawAll(&draw)
	worldId.Draw(&draw)

	// A shape without a debug shape still appears, and it has its own color.
	var colors []HexColor
	var texts []string
	draw.DrawShape = func(_ ShapeId, userShape any, _ WorldTransform, color HexColor) {
		if userShape != nil {
			t.Errorf("got the debug shape %v, want nil", userShape)
		}
		colors = append(colors, color)
	}
	draw.DrawString = func(_ Pos, text string, _ HexColor) { texts = append(texts, text) }
	worldId.Draw(&draw)
	want := MakeDebugColor(ColorPink, DebugMaterialMetallic)
	if len(colors) != 2 || !slices.Contains(colors, want) {
		t.Errorf("got the colors %x, want two and one of them %x", colors, want)
	}
	if want.Material() != DebugMaterialMetallic {
		t.Errorf("got the material %v, want metallic", want.Material())
	}
	if r, g, b := want.RGB(); r != 0xFF || g != 0xC0 || b != 0xCB {
		t.Errorf("got the color %x %x %x, want ff c0 cb", r, g, b)
	}
	if !slices.Contains(texts, "box") {
		t.Errorf("got the texts %q, want the name of the body", strings.Join(texts, ", "))
	}

	draw.DrawingBounds.LowerBound.X = 200
	expectPanic(t, "bounds that are not valid", func() { worldId.Draw(&draw) })
	weldDef.DrawScale = float32(math.Inf(1))
	expectPanic(t, "a scale that is not valid", func() { CreateWeldJoint(worldId, &weldDef) })
}

// Each debug shape is destroyed once, at the latest with the world.
func TestDebugShapesAreDestroyed(t *testing.T) {
	live := map[ShapeId]bool{}
	worldDef := DefaultWorldDef()
	worldDef.CreateDebugShape = func(shapeId ShapeId) any {
		live[shapeId] = true
		return shapeId
	}
	worldDef.DestroyDebugShape = func(userShape any) {
		if !live[userShape.(ShapeId)] {
			t.Errorf("%v is destroyed, but it does not exist", userShape)
		}
		delete(live, userShape.(ShapeId))
	}
	worldId := CreateWorld(&worldDef)
	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	var bodies []BodyId
	var shapes []ShapeId
	for range 4 {
		body := CreateBody(worldId, &bodyDef)
		bodies = append(bodies, body)
		shapes = append(shapes, CreateSphereShape(body, &shapeDef, &Sphere{Radius: 1}))
	}
	draw := DefaultDebugDraw()
	draw.DrawShapes = true
	worldId.Draw(&draw)

	check := func(when string, want int) {
		t.Helper()
		if len(live) != want {
			t.Errorf("%s: got %d debug shapes, want %d", when, len(live), want)
		}
	}
	check("after the first drawing", 4)
	shapes[0].SetSphere(&Sphere{Radius: 2})
	check("after a new radius", 3)
	DestroyShape(shapes[1], true)
	check("without a shape", 2)
	DestroyBody(bodies[2])
	check("without a body", 1)
	worldId.Draw(&draw)
	check("after the second drawing", 2)
	DestroyWorld(worldId)
	check("without the world", 0)
}

// A distance joint without an upper limit has no mark for it.
func TestDrawDistanceLimits(t *testing.T) {
	worldId := createTestWorld(t)
	bodyDef := DefaultBodyDef()
	ground := CreateBody(worldId, &bodyDef)
	bodyDef.Type, bodyDef.Position.X = DynamicBody, 2
	ball := CreateBody(worldId, &bodyDef)
	shapeDef := DefaultShapeDef()
	CreateSphereShape(ball, &shapeDef, &Sphere{Radius: 0.5})
	def := DefaultDistanceJointDef()
	def.BodyIdA, def.BodyIdB = ground, ball
	def.Length, def.MinLength, def.EnableLimit = 2, 1, true
	jointId := CreateDistanceJoint(worldId, &def)

	var colors []HexColor
	draw := DefaultDebugDraw()
	draw.DrawJoints = true
	draw.DrawPoint = func(_ Pos, _ float32, color HexColor) { colors = append(colors, color) }
	worldId.Draw(&draw)
	if !slices.Contains(colors, ColorLightGreen) || slices.Contains(colors, ColorRed) {
		t.Errorf("got the colors %x, want only the mark of the lower limit", colors)
	}

	colors = nil
	jointId.SetLengthRange(1, 3)
	worldId.Draw(&draw)
	if !slices.Contains(colors, ColorRed) {
		t.Errorf("got the colors %x, want the mark of the upper limit", colors)
	}
}
