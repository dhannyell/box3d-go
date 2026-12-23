// Package samples holds the visual samples of box3d-go. Each sample is a small
// scene: it makes a world, and it can change it between the steps.
//
// The scenes come from the samples of Box3D, by Erin Catto (MIT license).
//
// The package draws nothing itself, so a test can run every scene without a
// window. See cmd/native and cmd/web for the programs.
package samples

import (
	"cmp"
	"fmt"
	"math"
	"slices"
	"strings"

	b3 "github.com/dhannyell/box3d-go"
)

// Settings are the choices that the user makes in the panel.
type Settings struct {
	Hertz        float32
	SubStepCount int
	WorkerCount  int // goroutines that step the world
	Paused       bool

	Sleep, WarmStarting, Continuous bool

	// BounceIterations and BouncePropagation belong to the restitution solver.
	BounceIterations  int
	BouncePropagation bool

	// RecycleDistance is how far a body moves before a step computes its
	// contacts again, in meters.
	RecycleDistance float32

	Shapes, Joints, JointExtras, Bounds, Mass, Islands bool

	SleepSpeeds, BodyNames, GraphColors bool

	Contacts, ContactNormals, ContactForces, ContactFeatures bool

	// ContactsOnA puts the contact points on the first body of each pair.
	ContactsOnA bool

	// Profile and Counters show the numbers of the last step.
	Profile, Counters bool
}

// DefaultSettings returns the settings at the start of the program.
func DefaultSettings() Settings {
	return Settings{
		Hertz:        60,
		SubStepCount: 4,
		WorkerCount:  1,
		Sleep:        true,
		WarmStarting: true,
		Continuous:   true,
		Shapes:       true,

		BounceIterations: 2,
		RecycleDistance:  b3.ContactRecycleDistance,
	}
}

// Context is what a program gives to its samples.
type Context struct {
	Camera   Camera
	Settings Settings

	// Draw receives the marks of the world. Its functions can be nil.
	Draw b3.DebugDraw

	// CreateDebugShape and DestroyDebugShape go into the definition of each
	// world. They can be nil.
	CreateDebugShape  func(shapeId b3.ShapeId) any
	DestroyDebugShape func(userShape any)

	// Print writes a line of text on the screen. It can be nil.
	Print func(line string)

	// Ground is the shape to draw with a grid.
	Ground b3.ShapeId

	// Selected is the body to draw with an outline. It can be a body that the
	// scene destroyed.
	Selected b3.BodyId

	// Home is the first view of the sample.
	Home View

	// KeepCamera is true while a sample starts again.
	KeepCamera bool

	// FullSize starts the large scenes with the sizes of the C samples. Without
	// it they start smaller, for a browser.
	FullSize bool

	keys [keyCount]keyState
}

// pick returns the first value for a browser and the second for a full size.
func pick[T any](ctx *Context, browser, full T) T {
	if ctx.FullSize {
		return full
	}
	return browser
}

// Controls is the part of the panel that belongs to the sample. Each function
// shows a control and returns true when the user changes it.
type Controls interface {
	Button(label string) bool
	Checkbox(label string, value *bool) bool
	Slider(label string, value *float32, low, high float32) bool
	IntSlider(label string, value *int, low, high int) bool
}

// Sample is a scene. Embed [Base] and replace the functions that you need.
type Sample interface {
	// Step moves the world forward by one time step.
	Step()

	// Render draws the world.
	Render()

	// Panel shows the controls of the sample.
	Panel(c Controls)

	// Grab takes the body at a pixel, if there is a dynamic one. Drag moves it
	// and Release lets it go.
	Grab(x, y float32) bool
	Drag(x, y float32)
	Release()

	// Select marks the body at a pixel. Without a body there, it marks nothing.
	Select(x, y float32)

	// Throw shoots something from the camera to a pixel.
	Throw(x, y float32, what Projectile)

	// StartRecording records the world from now on. StopRecording returns the
	// recording, for [NewReplay].
	StartRecording()
	StopRecording() []byte

	// RecordedSteps returns the length of the active recording.
	RecordedSteps() (steps int, isRecording bool)

	// State returns the world, for its numbers, and how many steps it made.
	State() (world b3.WorldId, steps int)

	Destroy()
}

// Entry is a sample in the list.
type Entry struct {
	Category, Name string
	Create         func(ctx *Context) Sample
}

// Slug is the name of the sample in a link, for example "joints/ball-and-chain".
func (e Entry) Slug() string {
	return strings.ReplaceAll(strings.ToLower(e.Category+"/"+e.Name), " ", "-")
}

var entries []Entry

// register adds a sample to the list.
func register(category, name string, create func(ctx *Context) Sample) {
	entries = append(entries, Entry{Category: category, Name: name, Create: create})
}

// Entries returns all the samples, by category and then by name.
func Entries() []Entry {
	sorted := slices.Clone(entries)
	slices.SortFunc(sorted, func(a, b Entry) int {
		return cmp.Or(cmp.Compare(a.Category, b.Category), cmp.Compare(a.Name, b.Name))
	})
	return sorted
}

// Base is the part that all the samples share.
type Base struct {
	Context   *Context
	World     b3.WorldId
	StepCount int

	// A grab joins the body to an invisible body that follows the mouse.
	grabJoint    b3.MotorJointId
	mouseBody    b3.BodyId
	mousePoint   b3.Pos
	grabFraction float32

	lockGround b3.BodyId

	// recycleDistance is the last value that came from the panel.
	recycleDistance float32

	recording     *b3.Recording
	recordingFrom int
}

// NewBase makes an empty world and points the camera at it.
func NewBase(ctx *Context, view View) Base {
	ctx.Home = view
	if !ctx.KeepCamera {
		ctx.Camera.SetView(view)
	}
	ctx.Ground, ctx.Selected = b3.ShapeId{}, b3.BodyId{}
	ctx.endKeyPresses()
	def := b3.DefaultWorldDef()
	def.WorkerCount = ctx.Settings.WorkerCount
	def.CreateDebugShape = ctx.CreateDebugShape
	def.DestroyDebugShape = ctx.DestroyDebugShape
	b := Base{Context: ctx, World: b3.CreateWorld(&def)}
	b.applyRecycleDistance()
	return b
}

// applyRecycleDistance passes a change of the panel to the world. A sample can
// set its own distance, so it does nothing without a change.
func (b *Base) applyRecycleDistance() {
	if distance := b.Context.Settings.RecycleDistance; distance != b.recycleDistance {
		b.World.SetContactRecycleDistance(distance)
		b.recycleDistance = distance
	}
}

// State returns the world and how many steps it made.
func (b *Base) State() (world b3.WorldId, steps int) { return b.World, b.StepCount }

// Destroy destroys the world with everything in it.
func (b *Base) Destroy() { b3.DestroyWorld(b.World) }

// Panel shows no control.
func (b *Base) Panel(Controls) {}

// Step moves the world forward by one time step.
func (b *Base) Step() {
	s := &b.Context.Settings
	b.World.EnableSleeping(s.Sleep)
	b.World.EnableWarmStarting(s.WarmStarting)
	b.World.EnableContinuous(s.Continuous)
	b.World.SetWorkerCount(s.WorkerCount)
	// A recording keeps each of these calls, so make them only for a change.
	if s.BounceIterations != b.World.GetRestitutionIterations() {
		b.World.SetRestitutionIterations(s.BounceIterations)
	}
	if s.BouncePropagation != b.World.IsRestitutionPropagationEnabled() {
		b.World.EnableRestitutionPropagation(s.BouncePropagation)
	}
	b.applyRecycleDistance()

	timeStep := 1 / s.Hertz
	if b.mouseBody.IsValid() {
		target := b3.WorldTransform{P: b.mousePoint, Q: b3.QuatIdentity()}
		b.mouseBody.SetTargetTransform(target, timeStep, true)
	}
	b.World.Step(timeStep, s.SubStepCount)
	b.StepCount++
	b.Context.endKeyPresses()
}

// Render draws the world with the options of the panel.
func (b *Base) Render() {
	s, draw := &b.Context.Settings, b.Context.Draw
	draw.DrawShapes, draw.DrawBounds, draw.DrawMass = s.Shapes, s.Bounds, s.Mass
	draw.DrawJoints, draw.DrawJointExtras, draw.DrawIslands = s.Joints, s.JointExtras, s.Islands
	draw.DrawSleep, draw.DrawBodyNames, draw.DrawGraphColors = s.SleepSpeeds, s.BodyNames, s.GraphColors
	draw.DrawContacts = s.Contacts || s.ContactNormals || s.ContactForces || s.ContactFeatures
	draw.DrawContactNormals, draw.DrawContactForces = s.ContactNormals, s.ContactForces
	draw.DrawContactFeatures, draw.DrawAnchorA = s.ContactFeatures, s.ContactsOnA
	b.World.Draw(&draw)
}

// StartRecording records the world from now on, with the calls of the sample.
func (b *Base) StartRecording() {
	b.recording, b.recordingFrom = &b3.Recording{}, b.StepCount
	b.World.StartRecording(b.recording)
}

// StopRecording ends the recording and returns it.
func (b *Base) StopRecording() []byte {
	b.World.StopRecording()
	data := b.recording.Bytes()
	b.recording = nil
	return data
}

// RecordedSteps returns the length of the active recording.
func (b *Base) RecordedSteps() (steps int, isRecording bool) {
	if b.recording == nil {
		return 0, false
	}
	return b.StepCount - b.recordingFrom, true
}

// Print writes a line of text on the screen.
func (b *Base) Print(format string, args ...any) {
	if b.Context.Print != nil {
		b.Context.Print(fmt.Sprintf(format, args...))
	}
}

// DrawLine draws a line over the world. Call it from Render.
func (b *Base) DrawLine(p1, p2 b3.Pos, color b3.HexColor) {
	if b.Context.Draw.DrawSegment != nil {
		b.Context.Draw.DrawSegment(p1, p2, color)
	}
}

// DrawArrow draws an arrow over the world. Call it from Render.
func (b *Base) DrawArrow(start b3.Pos, along b3.Vec3, color b3.HexColor) {
	const headLength, headWidth = 0.2, 0.1
	end := start.Add(along)
	b.DrawLine(start, end, color)
	side := b3.Perp(along).Normalize().Mul(headWidth * along.Len())
	back := end.Sub(along.Mul(headLength))
	b.DrawLine(end, back.Add(side), color)
	b.DrawLine(end, back.Sub(side), color)
}

// DrawPoint draws a dot over the world. Call it from Render.
func (b *Base) DrawPoint(p b3.Pos, color b3.HexColor) {
	const pixels = 10
	if b.Context.Draw.DrawPoint != nil {
		b.Context.Draw.DrawPoint(p, pixels, color)
	}
}

// DrawSphere draws the outline of a sphere over the world. Call it from Render.
func (b *Base) DrawSphere(center b3.Pos, radius float32, color b3.HexColor) {
	if b.Context.Draw.DrawSphere != nil {
		b.Context.Draw.DrawSphere(center, radius, color, 1)
	}
}

// DrawText writes a text at a place in the world. Call it from Render.
func (b *Base) DrawText(p b3.Pos, text string, color b3.HexColor) {
	if b.Context.Draw.DrawString != nil {
		b.Context.Draw.DrawString(p, text, color)
	}
}

// AddGround makes a flat ground around the origin, with its top at zero.
func (b *Base) AddGround(extent float32) b3.BodyId {
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Position.Y = -1
	ground := b3.CreateBody(b.World, &bodyDef)
	b.Context.Ground = b3.CreateHullShape(ground, &shapeDef, b3.MakeBoxHull(extent, 1, extent))
	return ground
}

// LockToPlane keeps a body in its xy plane. The body can still turn around the
// z axis. Call it after the body has its shapes.
func (b *Base) LockToPlane(body b3.BodyId) {
	if !b.lockGround.IsValid() {
		bodyDef := b3.DefaultBodyDef()
		b.lockGround = b3.CreateBody(b.World, &bodyDef)
	}
	def := b3.DefaultMotionLockJointDef()
	def.BodyIdA, def.BodyIdB = b.lockGround, body
	def.LockLinearZ, def.LockAngularXY = true, true
	def.LocalFrameA.P = b.lockGround.GetLocalPoint(body.GetWorldCenter())
	def.LocalFrameB.P = body.GetLocalCenter()
	def.LocalFrameB.Q = b3.Conjugate(body.GetRotation())
	b3.CreateMotionLockJoint(b.World, &def)
}

// Select marks the body at a pixel, of any type.
func (b *Base) Select(x, y float32) {
	origin, translation := b.Context.Camera.PickRay(x, y)
	b.Context.Selected = b3.BodyId{}
	if hit := b.World.CastRayClosest(origin, translation, b3.DefaultQueryFilter()); hit.Hit {
		b.Context.Selected = hit.ShapeId.GetBody()
	}
}

// Grab joins the dynamic body at a pixel to the mouse.
func (b *Base) Grab(x, y float32) bool {
	origin, translation := b.Context.Camera.PickRay(x, y)
	hit := b.World.CastRayClosest(origin, translation, b3.DefaultQueryFilter())
	if !hit.Hit || hit.ShapeId.GetBody().GetType() != b3.DynamicBody {
		return false
	}
	b.Release()
	body := hit.ShapeId.GetBody()
	b.Context.Selected = body
	b.mousePoint, b.grabFraction = hit.Point, hit.Fraction

	bodyDef := b3.DefaultBodyDef()
	bodyDef.Type, bodyDef.Position, bodyDef.EnableSleep = b3.KinematicBody, hit.Point, false
	b.mouseBody = b3.CreateBody(b.World, &bodyDef)

	def := b3.DefaultMotorJointDef()
	def.BodyIdA, def.BodyIdB = b.mouseBody, body
	def.LocalFrameB.P = body.GetLocalPoint(hit.Point)
	def.LinearHertz, def.LinearDampingRatio = 7.5, 1
	mass := body.GetMassData()
	weight := mass.Mass * b.World.GetGravity().Len()
	def.MaxSpringForce = 100 * weight
	if mass.Mass > 0 {
		// This slows the rotation down, as a hand does.
		trace := mass.Inertia.Cx.X + mass.Inertia.Cy.Y + mass.Inertia.Cz.Z
		def.MaxVelocityTorque = 0.5 * float32(math.Sqrt(float64(trace/(3*mass.Mass)))) * weight
	}
	b.grabJoint = b3.CreateMotorJoint(b.World, &def)
	body.SetAwake(true)
	return true
}

// Drag moves the grabbed body to a pixel, at the same distance.
func (b *Base) Drag(x, y float32) {
	origin, translation := b.Context.Camera.PickRay(x, y)
	b.mousePoint = origin.Add(translation.Mul(b.grabFraction))
}

// Release lets the grabbed body go.
func (b *Base) Release() {
	// A scene can destroy the grabbed body, and the joint goes with it.
	if b.mouseBody.IsValid() {
		b3.DestroyBody(b.mouseBody)
	}
	b.mouseBody, b.grabJoint = b3.BodyId{}, b3.MotorJointId{}
}
