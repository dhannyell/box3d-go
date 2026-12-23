package samples

import (
	"testing"

	b3 "github.com/dhannyell/box3d-go"
)

// panelClicker uses every control once.
type panelClicker struct{}

func (panelClicker) Button(string) bool { return true }

func (panelClicker) Checkbox(_ string, value *bool) bool {
	*value = !*value
	return true
}

func (panelClicker) Slider(_ string, value *float32, low, high float32) bool {
	*value = (low + high) / 2
	return true
}

// Every sample runs without a window, also after the user changes it.
func TestSamplesRun(t *testing.T) {
	for _, entry := range Entries() {
		t.Run(entry.Category+"/"+entry.Name, func(t *testing.T) {
			ctx := &Context{Settings: DefaultSettings(), Draw: b3.DefaultDebugDraw()}
			ctx.Camera.Width, ctx.Camera.Height = 800, 600
			s := entry.Create(ctx)
			defer s.Destroy()
			for step := range 60 {
				switch step {
				case 20:
					s.Panel(panelClicker{})
				case 30:
					s.Throw(400, 300, Ball)
				}
				s.Step()
			}
			s.Render()
		})
	}
}

func (panelClicker) IntSlider(_ string, value *int, low, high int) bool {
	*value = (low + high) / 2
	return true
}

// A replay of each sample, with a ball and a pull, gives the same world.
func TestReplayOfEverySample(t *testing.T) {
	const steps = 60
	for _, entry := range Entries() {
		t.Run(entry.Slug(), func(t *testing.T) {
			ctx := &Context{Settings: DefaultSettings(), Draw: b3.DefaultDebugDraw()}
			ctx.Camera.Width, ctx.Camera.Height = 800, 600
			s := entry.Create(ctx)
			s.Step()
			s.StartRecording()
			for step := range steps {
				switch step {
				case 10:
					// The panel of this sample makes a new world, and this ends
					// the recording.
					if entry.Name != "Jenga" {
						s.Panel(panelClicker{})
					}
				case 20:
					s.Throw(400, 300, Ball)
				case 30:
					s.Grab(400, 300)
				case 40:
					s.Drag(400, 200)
				case 50:
					s.Release()
				}
				s.Step()
			}
			// A sample can take more than one world step at a time.
			frames, _ := s.RecordedSteps()
			want := steps
			if entry.Name == "Query Spawn" {
				want = steps / 10 // it waits between two steps, to show the queries
			}
			if frames < want {
				t.Errorf("recorded %d steps, want at least %d", frames, want)
			}
			data := s.StopRecording()
			s.Destroy()

			r, err := NewReplay(ctx, data)
			if err != nil {
				t.Fatal(err)
			}
			defer r.Destroy()
			if ctx.Ground != (b3.ShapeId{}) && !ctx.Ground.IsValid() {
				t.Error("the replay lost the ground")
			}
			for !r.player.AtEnd() {
				r.Step()
				r.Render()
			}
			if r.player.Frame() != frames || r.player.DivergeFrame() >= 0 || r.player.Err() != nil {
				t.Errorf("stopped at frame %d, differs at %d, error %v", r.player.Frame(), r.player.DivergeFrame(), r.player.Err())
			}
			r.Step()
			if r.player.Frame() != 0 {
				t.Errorf("got frame %d after the end, want 0", r.player.Frame())
			}
			r.Panel(panelClicker{})
			if want := frames/2 - 1; r.player.Frame() != want {
				t.Errorf("the panel went to frame %d, want %d", r.player.Frame(), want)
			}
		})
	}
}

// Each projectile flies away from the camera with all its bodies.
func TestThrow(t *testing.T) {
	for what, wantBodies := range map[Projectile]int{Ball: 1, Cylinder: 1, Ragdoll: int(boneCount)} {
		ctx := &Context{Settings: DefaultSettings(), Draw: b3.DefaultDebugDraw()}
		ctx.Camera.Width, ctx.Camera.Height = 800, 600
		base := NewBase(ctx, View{Radius: 10})
		base.Throw(400, 300, what)
		for range 30 {
			base.Step()
		}
		moved := base.World.GetBodyEvents().MoveEvents
		if len(moved) != wantBodies {
			t.Errorf("projectile %d: %d bodies moved, want %d", what, len(moved), wantBodies)
		}
		for _, event := range moved {
			if event.Transform.P.Z > 5 {
				t.Errorf("projectile %d: a body is still near the camera, at %v", what, event.Transform.P)
			}
		}
		base.Destroy()
	}
}

// A grab lifts a body to the pixel of the mouse.
func TestGrabMovesABody(t *testing.T) {
	ctx := &Context{Settings: DefaultSettings(), Draw: b3.DefaultDebugDraw()}
	ctx.Camera.Width, ctx.Camera.Height = 800, 600
	base := NewBase(ctx, View{Radius: 10, Pivot: b3.Vec3{Y: 1}})
	defer base.Destroy()
	base.AddGround(10)
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.Position.Y = b3.DynamicBody, 0.5
	body := b3.CreateBody(base.World, &bodyDef)
	b3.CreateHullShape(body, &shapeDef, b3.MakeCubeHull(0.5))

	if base.Grab(10, 10) {
		t.Error("got a body from the sky")
	}
	x, y, visible := ctx.Camera.Project(body.GetPosition())
	if !visible || !base.Grab(x, y) {
		t.Fatalf("got no body at the pixel (%v, %v)", x, y)
	}
	if ctx.Selected != body {
		t.Error("the grab did not select the body")
	}
	if base.Select(10, 10); ctx.Selected != (b3.BodyId{}) {
		t.Error("a click on the sky kept the selection")
	}
	base.Drag(x, y-100)
	for range 120 {
		base.Step()
	}
	if height := body.GetPosition().Y; height < 1.5 {
		t.Errorf("got a height of %v, want more than 1.5", height)
	}
	base.Release()
	for range 180 {
		base.Step()
	}
	if height := body.GetPosition().Y; height > 0.8 {
		t.Errorf("got a height of %v after the release, want the ground", height)
	}
}

// The keys drive the car: W goes forward, D turns to the right, and T changes
// the camera once, also when the user holds it.
func TestKeysDriveTheCar(t *testing.T) {
	ctx := &Context{Settings: DefaultSettings()}
	car := newDriving(ctx).(*driving)
	defer car.Destroy()
	run := func(steps int) {
		for range steps {
			car.Step()
		}
	}
	run(60)

	ctx.SetKey(KeyW, true)
	run(60)
	forward := car.chassis.GetWorldVector(b3.Vec3AxisX())
	if speed := car.chassis.GetLinearVelocity().Dot(forward); speed < 1 {
		t.Errorf("W gives a speed of %v", speed)
	}

	ctx.SetKey(KeyD, true)
	ctx.SetKey(KeyT, true)
	run(60)
	// The car looks along +X, so its right side is +Z.
	if turned := car.chassis.GetWorldVector(b3.Vec3AxisX()); turned.Z <= forward.Z {
		t.Errorf("D turns the car from %v to %v", forward, turned)
	}
	if car.follow {
		t.Error("T does not stop the camera")
	}

	// A press between two steps counts too.
	ctx.SetKey(KeyT, false)
	ctx.SetKey(KeyT, true)
	ctx.SetKey(KeyT, false)
	run(2)
	if !car.follow {
		t.Error("a short press of T does nothing")
	}

	ctx.ReleaseKeys()
	run(60)
	if angle := car.front[0].GetSteeringAngle(); angle < -0.1 || angle > 0.1 {
		t.Errorf("the wheels stay at %v without a key", angle)
	}
}

func TestKeysDriveTheRaycastVehicle(t *testing.T) {
	ctx := &Context{Settings: DefaultSettings()}
	car := newRaycastVehicle(ctx).(*raycastVehicle)
	defer car.Destroy()
	run := func(steps int) {
		for range steps {
			car.Step()
		}
	}
	run(60)
	ctx.SetKey(KeyW, true)
	run(60)
	if speed := car.speed(); speed < 3 {
		t.Errorf("W gives a speed of %v", speed)
	}
	ctx.SetKey(KeyA, true)
	run(30)
	// The car looks along +X, so its left side is -Z.
	if forward := car.chassis.GetWorldVector(b3.Vec3AxisX()); forward.Z >= 0 {
		t.Errorf("A turns the car to %v", forward)
	}
	ctx.ReleaseKeys()
	ctx.SetKey(KeySpace, true)
	run(120)
	if speed := car.chassis.GetLinearVelocity().Len(); speed > 0.1 {
		t.Errorf("Space leaves a speed of %v", speed)
	}
}

func TestKeysDriveTheWagon(t *testing.T) {
	ctx := &Context{Settings: DefaultSettings()}
	scene := newWagonScene(ctx).(*wagonScene)
	defer scene.Destroy()
	run := func(steps int) {
		for range steps {
			scene.Step()
		}
	}
	press := func(key Key) {
		ctx.SetKey(key, true)
		ctx.SetKey(key, false)
		run(1)
	}
	run(120)
	for i := range scene.wagon.wheels {
		if !scene.wagon.wheels[i].grounded {
			t.Errorf("wheel %d has no ground", i)
		}
	}

	press(KeyW)
	ctx.SetKey(KeyA, true)
	run(240)
	if scene.wagon.gait != gaitWalk || scene.wagon.speed < 0.8*gaitSpeed[gaitWalk] {
		t.Errorf("W gives the gait %v and a speed of %v", scene.wagon.gait, scene.wagon.speed)
	}
	if forward := scene.wagon.chassis.GetWorldVector(b3.Vec3AxisX()); forward.Z >= 0 {
		t.Errorf("A turns the wagon to %v", forward)
	}
	ctx.ReleaseKeys()

	press(KeyS)
	run(180)
	if speed := scene.wagon.chassis.GetLinearVelocity().Len(); speed > 0.1 {
		t.Errorf("the wagon stops with a speed of %v", speed)
	}
	press(KeyS)
	run(180)
	if scene.wagon.speed > -0.5 {
		t.Errorf("the horse goes back with a speed of %v", scene.wagon.speed)
	}
}

// The player takes the debris that it touches, and a wall takes it off again.
func TestContactEventsMoveShapes(t *testing.T) {
	ctx := &Context{Settings: DefaultSettings()}
	s := newContactEvents(ctx).(*contactEvents)
	defer s.Destroy()
	s.torque = 60
	s.addDebris()
	s.debris[0].SetTransform(b3.Vec3{Y: 1, Z: -4}, b3.QuatIdentity())
	s.debris[0].SetLinearVelocity(b3.Vec3{})

	// The camera looks along -Z, so W rolls the player to the debris.
	ctx.SetKey(KeyW, true)
	most := 0
	for range 1500 {
		s.Step()
		most = max(most, s.player.GetShapeCount())
	}
	if most < 2 {
		t.Error("the player took no debris")
	}
	if z := s.player.GetPosition().Z; z > -70 {
		t.Errorf("W rolls the player to %v, want the wall", z)
	}
	if count := s.player.GetShapeCount(); count >= most {
		t.Errorf("the player still has %d shapes at the wall", count)
	}
}

func TestKeyLaunchesTheBall(t *testing.T) {
	ctx := &Context{Settings: DefaultSettings()}
	s := newSensorHits(ctx).(*sensorHits)
	defer s.Destroy()
	ball := s.ball
	ctx.SetKey(KeyB, true)
	s.Step()
	if s.ball == ball {
		t.Error("B launches no ball")
	}
	ctx.ReleaseKeys()
	for range 60 {
		s.Step()
	}
	if s.begins < 3 || s.begins != s.ends {
		t.Errorf("got %d begin events and %d end events, want 3 or more of each", s.begins, s.ends)
	}
}

// The keys move the character of the village, and it stays on the ground.
func TestKeysMoveTheCharacter(t *testing.T) {
	ctx := &Context{Settings: DefaultSettings()}
	scene := newVillage(ctx).(*village)
	defer scene.Destroy()
	run := func(steps int) {
		for range steps {
			scene.Step()
		}
	}
	walk := func(keys ...Key) float32 {
		ctx.ReleaseKeys()
		for _, key := range keys {
			ctx.SetKey(key, true)
		}
		run(30)
		velocity := scene.mover.velocity
		velocity.Y = 0
		return velocity.Len()
	}
	run(180)
	if !scene.mover.onGround {
		t.Fatalf("the character is in the air at %v", scene.mover.position)
	}
	// It runs back, because a house stands in front of it.
	slow, normal, fast := walk(KeyW, KeyQ), walk(KeyW), walk(KeyS, KeyShift)
	if slow < 0.5 || normal < 2*slow || fast < 1.2*normal {
		t.Errorf("got the speeds %v, %v and %v", slow, normal, fast)
	}
	walk()
	before := scene.mover.position.Y
	ctx.SetKey(KeySpace, true)
	run(10)
	if after := scene.mover.position.Y; after < before+0.3 {
		t.Errorf("a jump goes from %v to %v", before, after)
	}
}

func TestRigidCharacterStepsUp(t *testing.T) {
	ctx := &Context{Settings: DefaultSettings()}
	scene := newRigidCharacter(ctx).(*rigidCourse)
	defer scene.Destroy()
	run := func(steps int) {
		for range steps {
			scene.Step()
		}
	}
	run(120)
	if !scene.character.onGround {
		t.Fatalf("the character is in the air at %v", scene.character.feetPosition())
	}
	before := scene.character.feetPosition().Y
	ctx.SetKey(KeySpace, true)
	run(10)
	ctx.ReleaseKeys()
	if after := scene.character.feetPosition().Y; after < before+0.3 {
		t.Errorf("a jump goes from %v to %v", before, after)
	}
	run(120)

	// The stairs are in front of the start, in the direction -Z.
	highest := float32(0)
	for range 120 {
		scene.character.beforeStep(1/ctx.Settings.Hertz, b3.Vec3{Z: -rigidWalkSpeed})
		scene.Base.Step()
		scene.character.afterStep()
		highest = max(highest, scene.character.feetPosition().Y)
	}
	if highest < 1.8 {
		t.Errorf("the character climbs the stairs to %v", highest)
	}
}

func TestKeyLaunchesTheBullet(t *testing.T) {
	ctx := &Context{Settings: DefaultSettings()}
	s := newBulletStack(ctx).(*bulletStack)
	defer s.Destroy()
	bullet := s.bullet
	ctx.SetKey(KeyL, true)
	s.Step()
	if s.bullet == bullet {
		t.Error("L launches no bullet")
	}
}

// Every mode of the cast finds the shapes that its text promises.
func TestCastModes(t *testing.T) {
	ctx := &Context{Settings: DefaultSettings()}
	s := newCastWorld(ctx).(*castWorld)
	defer s.Destroy()
	// Four spheres in a row, from the farthest to the nearest.
	for _, body := range s.bodies {
		if body.IsValid() {
			b3.DestroyBody(body)
		}
	}
	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	for x := float32(40); x > 0; x -= 10 {
		bodyDef.Position.X = x
		b3.CreateSphereShape(b3.CreateBody(s.World, &bodyDef), &shapeDef, &b3.Sphere{Radius: 1})
	}
	s.origin, s.translation = b3.Vec3{}, b3.Vec3{X: 50}
	for kind := range castKindNames {
		s.kind = kind
		shape := s.castShape()
		for mode, want := range map[castMode]int{castAny: 1, castClosest: 1, castMultiple: 3, castSorted: 3} {
			s.mode = int(mode)
			hits := s.collect(&shape)
			if len(hits) != want {
				t.Errorf("%s, mode %d: got %d hits, want %d", castKindNames[kind], mode, len(hits), want)
				continue
			}
			if mode != castClosest && mode != castSorted {
				continue
			}
			for i, hit := range hits {
				if x := hit.ShapeId.GetBody().GetPosition().X; x != float32(10*(i+1)) {
					t.Errorf("%s, mode %d: hit %d is at %v", castKindNames[kind], mode, i, x)
				}
			}
		}
	}
}

// The scenes come to rest with the same bits as in the tests of the C engine.
func TestDeterminismMatchesC(t *testing.T) {
	const maxSteps, wantHits, wantQueryHash = 1000, 59, sceneHash(0xE3271F3D)
	check := func(name string, scene *restScene) {
		if !scene.isDone || scene.result != scene.want {
			t.Errorf("%s: got %+v, want %+v", name, scene.result, scene.want)
		}
	}
	for _, entry := range Entries() {
		if entry.Category != "Determinism" {
			continue
		}
		s := entry.Create(&Context{Settings: DefaultSettings(), Draw: b3.DefaultDebugDraw()})
		for range maxSteps {
			s.Step()
		}
		switch s := s.(type) {
		case *restScene:
			check(entry.Name, s)
		case *fallingRagdolls:
			check(entry.Name, &s.restScene)
		case *querySpawn:
			check(entry.Name, &s.restScene)
			if s.hits != wantHits || s.queryHash != wantQueryHash {
				t.Errorf("%s: got %d hits and hash %#x", entry.Name, s.hits, s.queryHash)
			}
		default:
			t.Errorf("%s: the test does not know %T", entry.Name, s)
		}
		s.Destroy()
	}
}

// At full size, the large scenes have as many bodies as the C samples. Each
// count includes the static bodies.
func TestFullSizeMatchesC(t *testing.T) {
	for slug, want := range map[string]int{
		"benchmark/large-pyramid": 100*101/2 + 1,
		"benchmark/many-pyramids": 14*14*55 + 1,
		"benchmark/joint-grid":    100 * 100,
		"benchmark/candy-cups":    16*16*16 + 1,
		"benchmark/convex-pile":   80*8*8 + 1,
		"benchmark/chains":        25*25*4 + 1, // each chain has an anchor
		"stacking/dominoes":       30*181 + 1,
	} {
		for _, entry := range Entries() {
			if entry.Slug() != slug {
				continue
			}
			ctx := &Context{Settings: DefaultSettings(), FullSize: true}
			s := entry.Create(ctx)
			s.Step()
			world, _ := s.State()
			got := world.GetCounters().BodyCount
			s.Destroy()
			if got != want {
				t.Errorf("%s: got %d bodies, want %d", slug, got, want)
			}
		}
	}
}
