package b3

import (
	"bytes"
	"encoding/binary"
	"errors"
	"fmt"
	"slices"
	"testing"
)

// recordScene records the calls of run.
func recordScene(worldId WorldId, run func(WorldId)) []byte {
	var recording Recording
	worldId.StartRecording(&recording)
	run(worldId)
	worldId.StopRecording()
	return recording.Bytes()
}

func stepAndLook(steps int) func(WorldId) {
	return func(worldId WorldId) {
		for range steps {
			worldId.CastRayClosest(Vec3{Y: 50}, Vec3{Y: -100}, DefaultQueryFilter())
			worldId.Step(1.0/60, 4)
		}
	}
}

// seal makes the checksum of changed data right again.
func seal(data []byte) []byte {
	binary.LittleEndian.PutUint64(data[recordingChecksumOffset:], hashBytes(fnvOffsetBasis, data[recordingVersionOffset:]))
	return data
}

// changeRecord returns a copy of the recording. In the copy, change got the
// values of the record number n (from zero) of this type.
func changeRecord(t *testing.T, data []byte, op recordOp, n int, change func(values []byte)) []byte {
	t.Helper()
	data = bytes.Clone(data)
	_, records, _, _ := recordParts(t, data)
	for len(records) > 0 {
		var got recordOp
		var values []byte
		got, values, records = nextRecord(records)
		if got != op {
			continue
		}
		if n == 0 {
			change(values)
			return seal(data)
		}
		n--
	}
	t.Fatalf("there is no record %#x", op)
	return nil
}

// The scene has every call, so this replays each one.
func TestReplayOfEveryCall(t *testing.T) {
	data := recordScene(createTestWorld(t), recordGoldenScene)
	for _, workerCount := range []int{1, 4} {
		if frame, err := ValidateReplay(data, workerCount); frame != -1 || err != nil {
			t.Errorf("with %d workers, frame %d differs, error %v", workerCount, frame, err)
		}
	}
}

func TestPlayerReachesTheRecordedStates(t *testing.T) {
	const frameCount = 40
	source := createSnapshotScene(t, 1)
	source.Step(1.0/60, 4)
	states := []uint64{source.Checksum()}
	data := recordScene(source, func(worldId WorldId) {
		for range frameCount {
			stepAndLook(1)(worldId)
			states = append(states, worldId.Checksum())
		}
	})

	player, err := NewPlayer(data, 4)
	if err != nil {
		t.Fatal(err)
	}
	defer player.Close()
	worldId := player.WorldId()
	check := func(frame int) {
		t.Helper()
		if player.Frame() != frame || worldId.Checksum() != states[frame] || player.DivergeFrame() != -1 || player.Err() != nil {
			t.Fatalf("the player is at frame %d and not %d, frame %d differs, error %v",
				player.Frame(), frame, player.DivergeFrame(), player.Err())
		}
	}
	if player.FrameCount() != frameCount {
		t.Fatalf("the player has %d frames", player.FrameCount())
	}
	check(0)
	for frame := range frameCount {
		if !player.StepFrame() {
			t.Fatal("the replay ended too early")
		}
		check(frame + 1)
	}
	for range 2 {
		if player.StepFrame() {
			t.Fatal("the replay goes on after the end")
		}
	}
	for _, frame := range []int{7, 30, 30, 0, frameCount} {
		player.SeekFrame(frame)
		check(frame)
	}
	player.SeekFrame(frameCount + 5)
	check(frameCount)
	player.SeekFrame(-1)
	check(0)

	player.Close()
	player.Close()
	player.Restart()
	if worldId.IsValid() || player.StepFrame() {
		t.Error("a closed player still has a world")
	}
}

func TestReplayFindsTheFirstDifference(t *testing.T) {
	data := recordScene(createSnapshotScene(t, 1), stepAndLook(10))
	flip := func(offset int) func([]byte) {
		return func(values []byte) { values[offset] ^= 1 }
	}
	tests := []struct {
		name   string
		op     recordOp
		n      int
		change func([]byte)
		frame  int
	}{
		{"start", opStateHash, 0, flip(4), 0},
		{"time step", opStep, 3, flip(4), 4},
		{"state", opStateHash, 7, flip(4), 7},
		{"hit", opQueryCastRayClosest, 5, func(values []byte) { values[len(values)-1] ^= 1 }, 6},
	}
	for _, test := range tests {
		frame, err := ValidateReplay(changeRecord(t, data, test.op, test.n, test.change), 1)
		if frame != test.frame || err != nil {
			t.Errorf("%s: frame %d differs and not %d, error %v", test.name, frame, test.frame, err)
		}
	}
}

// The scene has hits for each of these queries.
func TestReplayChecksTheHits(t *testing.T) {
	data := recordScene(createTestWorld(t), recordGoldenScene)
	queries := []recordOp{
		opQueryOverlapAABB, opQueryOverlapShape, opQueryCastRay, opQueryCastShape, opQueryCastMover, opQueryCollideMover,
	}
	for _, op := range queries {
		// The filter has two masks. The count of the hits and the first hit follow.
		missing := changeRecord(t, data, op, 0, func(values []byte) { clear(values[filterOffset(op, values):][:16]) })
		other := changeRecord(t, data, op, 0, func(values []byte) { values[filterOffset(op, values)+20] ^= 1 })
		for _, changed := range [][]byte{missing, other} {
			if frame, err := ValidateReplay(changed, 1); frame == -1 || err != nil {
				t.Errorf("query %#x differs, but the frame is %d and the error %v", op, frame, err)
			}
		}
	}
}

// filterOffset returns the place of the filter in the values of a query.
func filterOffset(op recordOp, values []byte) int {
	const world, vec3, capsule = 4, 12, 28
	proxy := func(at int) int { return 4 + vec3*int(binary.LittleEndian.Uint32(values[at:])) + 4 }
	switch op {
	case opQueryOverlapAABB, opQueryCastRay:
		return world + 2*vec3
	case opQueryOverlapShape:
		return world + vec3 + proxy(world+vec3)
	case opQueryCastShape:
		return world + 2*vec3 + proxy(world+vec3)
	case opQueryCastMover:
		return world + 2*vec3 + capsule
	default:
		return world + vec3 + capsule
	}
}

func TestDamagedRecording(t *testing.T) {
	data := recordScene(createTestWorld(t), recordGoldenScene)
	expectError := func(name string, data []byte, want error) {
		t.Helper()
		if player, err := NewPlayer(data, 1); player != nil || !errors.Is(err, want) {
			t.Errorf("%s: the error is %v", name, err)
		}
	}
	change := func(offset int) []byte {
		changed := bytes.Clone(data)
		changed[offset] ^= 0xff
		return changed
	}
	expectError("empty", nil, errNotARecording)
	expectError("magic", change(0), errNotARecording)
	expectError("version", change(recordingVersionOffset), errRecordingVersion)
	expectError("cut", data[:len(data)-1], errDamagedData)
	expectError("wrong byte", change(len(data)/2), errDamagedData)
	expectError("sizes", seal(change(recordingSizesOffset+7)), errDamagedData)
	expectError("snapshot size", seal(change(recordingSizesOffset)), errDamagedData)
	expectError("one more byte", seal(append(bytes.Clone(data), 0)), errDamagedData)

	// Another id than the recorded one stops the replay.
	changed := changeRecord(t, data, opCreateBody, 0, func(values []byte) { values[len(values)-1] ^= 1 })
	if _, err := ValidateReplay(changed, 1); !errors.Is(err, errOtherId) {
		t.Errorf("the error of another id is %v", err)
	}

	// Wrong values can give an error or another state, but never a panic. The
	// counts of iterations are left out, because they only take a long time.
	_, records, _, _ := recordParts(t, data)
	offset := len(data)
	for i := len(data) - len(records); i >= 0; i-- {
		if bytes.HasPrefix(data[i:], records) {
			offset = i
			break
		}
	}
	for number := 0; len(records) > 0; number++ {
		op, values, rest := nextRecord(records)
		if len(values) > 0 && op != opStep && op != opWorldSetRestitutionIterations {
			_, _ = ValidateReplay(seal(change(offset+recordHeaderSize+number*7%len(values))), 1)
		}
		offset += recordHeaderSize + len(values)
		records = rest
	}
}

func openPlayer(t *testing.T, data []byte) *Player {
	t.Helper()
	player, err := NewPlayer(data, 1)
	if err != nil {
		t.Fatal(err)
	}
	t.Cleanup(player.Close)
	return player
}

func TestSeekUsesTheKeyframes(t *testing.T) {
	const frameCount = 50
	player := openPlayer(t, recordScene(createSnapshotScene(t, 1), stepAndLook(frameCount)))
	player.SetKeyframePolicy(0, 4)
	states := []uint64{player.WorldId().Checksum()}
	for player.StepFrame() {
		states = append(states, player.WorldId().Checksum())
	}
	if len(states) != frameCount+1 || len(player.keyframes.items) != frameCount/4 {
		t.Fatalf("got %d frames and %d keyframes", len(states)-1, len(player.keyframes.items))
	}

	// The states are right only if each keyframe is.
	for frame := frameCount - 1; frame >= 0; frame-- {
		player.SeekFrame(frame)
		if player.Frame() != frame || player.WorldId().Checksum() != states[frame] || player.DivergeFrame() != -1 {
			t.Fatalf("the seek to frame %d is at frame %d, and frame %d differs", frame, player.Frame(), player.DivergeFrame())
		}
		if want := min(frame, 1); len(player.Queries()) != want {
			t.Fatalf("frame %d has %d queries, want %d", frame, len(player.Queries()), want)
		}
	}
	if len(player.keyframes.items) != frameCount/4 {
		t.Errorf("the seeks changed the keyframes to %d", len(player.keyframes.items))
	}

	// Without the next records, only a keyframe can bring the player forward.
	player.next = nil
	player.SeekFrame(49)
	if player.Frame() != 49 {
		t.Errorf("the seek forward ended at frame %d", player.Frame())
	}
}

func TestKeyframesStayInTheBudget(t *testing.T) {
	player := openPlayer(t, recordScene(createSnapshotScene(t, 1), stepAndLook(64)))
	player.SetKeyframePolicy(0, 4)
	player.SeekFrame(4)
	size := player.KeyframeBytes()

	budget := 4 * size
	player.SetKeyframePolicy(budget, 0)
	player.Restart()
	if player.KeyframeBytes() != 0 || player.KeyframeInterval() != 4 {
		t.Fatalf("the new policy starts with %d bytes and the interval %d", player.KeyframeBytes(), player.KeyframeInterval())
	}
	for player.StepFrame() {
		bytes := 0
		for i, item := range player.keyframes.items {
			bytes += item.size()
			if item.frame != (i+1)*player.KeyframeInterval() {
				t.Fatalf("keyframe %d is of frame %d, but the interval is %d", i, item.frame, player.KeyframeInterval())
			}
		}
		if bytes != player.KeyframeBytes() || bytes > budget {
			t.Fatalf("the keyframes have %d bytes, the player says %d and the budget is %d", bytes, player.KeyframeBytes(), budget)
		}
	}
	if player.KeyframeInterval() < 16 || len(player.keyframes.items) == 0 {
		t.Errorf("the interval is %d with %d keyframes", player.KeyframeInterval(), len(player.keyframes.items))
	}

	player.SetKeyframePolicy(1, 4)
	player.SeekFrame(0)
	player.SeekFrame(20)
	if player.KeyframeBytes() != 0 || player.Frame() != 20 {
		t.Errorf("without a budget, the player has %d bytes at frame %d", player.KeyframeBytes(), player.Frame())
	}
}

// The scene makes a body before the steps 3 and 6, and destroys the first of
// them before step 9.
func recordBodies(worldId WorldId) {
	def := DefaultBodyDef()
	def.Type = DynamicBody
	var made []BodyId
	for step := range 10 {
		worldId.CastRayClosest(Vec3{Y: 50}, Vec3{Y: -100}, DefaultQueryFilter())
		switch step {
		case 2, 5:
			def.Position.Y = float32(step)
			made = append(made, CreateBody(worldId, &def))
		case 8:
			DestroyBody(made[0])
		default:
		}
		worldId.Step(1.0/60, 4)
	}
}

func TestSubStepShowsTheNewBodies(t *testing.T) {
	player := openPlayer(t, recordScene(createTestWorld(t), recordBodies))
	var stops []int
	calls := 0
	for player.SubStepFrame() {
		calls++
		if !player.AtPreStep() {
			continue
		}
		stops = append(stops, player.Frame())
		bodies := player.Bodies()
		if y := bodies[len(bodies)-1].GetPosition().Y; y != float32(player.Frame()) {
			t.Errorf("the new body of frame %d is at %v", player.Frame()+1, y)
		}
	}
	if !slices.Equal(stops, []int{2, 5}) || calls != 12 || !player.AtEnd() || player.DivergeFrame() != -1 {
		t.Errorf("got the stops %v in %d calls, and frame %d differs", stops, calls, player.DivergeFrame())
	}

	// Each way out of the stop gives a complete frame.
	stop := func() {
		player.Restart()
		for !player.AtPreStep() {
			player.SubStepFrame()
		}
	}
	stop()
	player.StepFrame()
	if player.AtPreStep() || player.Frame() != 3 || len(player.Queries()) != 1 {
		t.Errorf("after the stop, the player is at frame %d with %d queries", player.Frame(), len(player.Queries()))
	}
	stop()
	player.SeekFrame(2)
	if player.AtPreStep() || player.Frame() != 2 || len(player.Bodies()) != 0 {
		t.Errorf("the seek is at frame %d with the bodies %v", player.Frame(), player.Bodies())
	}
}

func TestPlayerListsTheBodies(t *testing.T) {
	worldId := createTestWorld(t)
	def := DefaultBodyDef()
	first := CreateBody(worldId, &def)
	DestroyBody(CreateBody(worldId, &def))
	player := openPlayer(t, recordScene(worldId, recordBodies))
	player.SetKeyframePolicy(0, 1)

	// The numbers are how many bodies the list has, and which one is destroyed.
	want := func(frame int) (count, destroyed int) {
		switch {
		case frame < 3:
			return 1, -1
		case frame < 6:
			return 2, -1
		case frame < 9:
			return 3, -1
		default:
			return 3, 1
		}
	}
	player.SeekFrame(10)
	for _, frame := range []int{10, 8, 4, 2, 0, 9, 7} {
		player.SeekFrame(frame)
		count, destroyed := want(frame)
		bodies := player.Bodies()
		if len(bodies) != count || bodies[0].index1 != first.index1 {
			t.Fatalf("frame %d has the bodies %v", frame, bodies)
		}
		for i, bodyId := range bodies {
			if bodyId.IsNull() != (i == destroyed) || !bodyId.IsNull() && !bodyId.IsValid() {
				t.Errorf("frame %d has the body %v at index %d", frame, bodyId, i)
			}
		}
	}
}

func TestPlayerInfo(t *testing.T) {
	source := createSnapshotScene(t, 1)
	bounds := AABB{}
	data := recordScene(source, func(worldId WorldId) {
		for i := range 5 {
			worldId.Step(1.0/30, 3)
			worldBounds, _ := getWorldFromId(worldId).bounds()
			if i == 0 {
				bounds = worldBounds
			}
			bounds = AABBUnion(bounds, worldBounds)
		}
	})
	want := RecordingInfo{TimeStep: 1.0 / 30, SubStepCount: 3, Bounds: bounds}
	if got := openPlayer(t, data).Info(); got != want {
		t.Errorf("got %+v, want %+v", got, want)
	}
}

// queryScene has a box from -1 to 1, and makes each kind of query against it.
func queryScene(worldId WorldId) {
	filter := func(id uint64, name string) QueryFilter {
		f := DefaultQueryFilter()
		f.Id, f.Name = id, name
		return f
	}
	down := Vec3{Y: -8}
	ball := ShapeProxy{Points: []Vec3{{}}, Radius: 0.5}
	mover := Capsule{Center1: Vec3{Y: -0.5}, Center2: Vec3{Y: 0.5}, Radius: 0.5}
	all := func(ShapeId) bool { return true }
	next := func(CastHit) float32 { return 1 }

	worldId.OverlapAABB(AABB{UpperBound: Vec3{X: 2, Y: 2, Z: 2}}, filter(7, "area"), all)
	worldId.OverlapShape(Vec3{Y: 1}, &ball, filter(0, "ball"), all)
	worldId.CastRay(Vec3{Y: 5}, down, filter(9, ""), next)
	worldId.CastShape(Vec3{Y: 5}, &ball, down, DefaultQueryFilter(), next)
	worldId.CastRayClosest(Vec3{Y: 5}, down, filter(7, "area"))
	worldId.CastRayClosest(Vec3{X: 5, Y: 5}, down, DefaultQueryFilter())
	worldId.CastMover(Vec3{Y: 5}, &mover, down, filter(1, "walk"), all)
	worldId.CollideMover(Vec3{Y: 1.75}, &mover, filter(2, "stand"), func(ShapeId, PlaneResult) bool { return true })
	worldId.Step(1.0/60, 4)
}

func openQueryScene(t *testing.T) *Player {
	t.Helper()
	worldId := createTestWorld(t)
	bodyDef, shapeDef := DefaultBodyDef(), DefaultShapeDef()
	box := MakeBoxHull(1, 1, 1)
	CreateHullShape(CreateBody(worldId, &bodyDef), &shapeDef, box)
	player := openPlayer(t, recordScene(worldId, queryScene))
	if !player.StepFrame() || player.DivergeFrame() != -1 {
		t.Fatalf("frame %d differs, error %v", player.DivergeFrame(), player.Err())
	}
	return player
}

func TestPlayerShowsTheQueries(t *testing.T) {
	player := openQueryScene(t)
	box := func(lower, upper Vec3) AABB { return AABB{LowerBound: lower, UpperBound: upper} }
	up := Vec3{Y: 1}
	want := []struct {
		kind   QueryKind
		id     uint64
		name   string
		bounds AABB
		hits   int
		normal Vec3
	}{
		{QueryOverlapAABB, 7, "area", box(Vec3{}, Vec3{X: 2, Y: 2, Z: 2}), 1, Vec3{}},
		{QueryOverlapShape, 0, "ball", box(Vec3{X: -0.5, Y: 0.5, Z: -0.5}, Vec3{X: 0.5, Y: 1.5, Z: 0.5}), 1, Vec3{}},
		{QueryCastRay, 9, "", box(Vec3{Y: -3}, Vec3{Y: 5}), 1, up},
		{QueryCastShape, 0, "", box(Vec3{X: -0.5, Y: -3.5, Z: -0.5}, Vec3{X: 0.5, Y: 5.5, Z: 0.5}), 1, up},
		{QueryCastRayClosest, 7, "area", box(Vec3{Y: -3}, Vec3{Y: 5}), 1, up},
		{QueryCastRayClosest, 0, "", box(Vec3{X: 5, Y: -3}, Vec3{X: 5, Y: 5}), 0, Vec3{}},
		{QueryCastMover, 1, "walk", box(Vec3{X: -0.5, Y: -4, Z: -0.5}, Vec3{X: 0.5, Y: 6, Z: 0.5}), 0, Vec3{}},
		{QueryCollideMover, 2, "stand", box(Vec3{X: -0.5, Y: 0.75, Z: -0.5}, Vec3{X: 0.5, Y: 2.75, Z: 0.5}), 1, up},
	}
	queries := player.Queries()
	if len(queries) != len(want) {
		t.Fatalf("got %d queries, want %d", len(queries), len(want))
	}
	for i, w := range want {
		q := queries[i]
		if q.Kind != w.kind || q.Filter.Id != w.id || q.Filter.Name != w.name || q.Bounds != w.bounds || len(q.Hits) != w.hits {
			t.Errorf("query %d is %+v", i, q)
			continue
		}
		for _, hit := range q.Hits {
			if !hit.ShapeId.IsValid() || hit.Normal.Distance(w.normal) > 1e-5 {
				t.Errorf("query %d has the hit %+v", i, hit)
			}
		}
	}
	if y := queries[7].Hits[0].Point.Y; y < 0.99 || y > 1.01 {
		t.Errorf("the plane of the mover is at %v and not on the box", y)
	}
	if f := queries[6].Fraction; f < 0.35 || f > 0.4 {
		t.Errorf("the mover stops at the fraction %v", f)
	}
}

func TestDrawQueries(t *testing.T) {
	player := openQueryScene(t)
	var got []string
	log := func(name string, color HexColor) { got = append(got, fmt.Sprintf("%s %06x", name, uint32(color))) }
	draw := DefaultDebugDraw()
	draw.DrawAABB = func(_ AABB, color HexColor) { log("box", color) }
	draw.DrawSphere = func(_ Pos, _ float32, color HexColor, _ float32) { log("sphere", color) }
	draw.DrawCapsule = func(_, _ Pos, _ float32, color HexColor, _ float32) { log("capsule", color) }
	draw.DrawSegment = func(_, _ Pos, color HexColor) { log("line", color) }
	draw.DrawPoint = func(_ Pos, _ float32, color HexColor) { log("point", color) }
	draw.DrawString = func(p Pos, text string, _ HexColor) { got = append(got, fmt.Sprintf("%s %.2f", text, p.Y)) }

	want := [][2][]string{
		{{"box 32cd32", "box ff00ff"}, {"box dda0dd", "box dda0dd", "area (7) 1.00"}},
		{{"sphere 32cd32", "box ff00ff"}, {"sphere dda0dd", "box dda0dd", "ball 1.00"}},
		{{"line ffff00", "point ffff00", "line 9acd32"}, {"line dda0dd", "point dda0dd", "line dda0dd", "#9 5.00"}},
		{
			{"line 87ceeb", "sphere 90ee90", "point 87ceeb", "line 87cefa", "sphere 87ceeb"},
			{"line dda0dd", "sphere dda0dd", "point dda0dd", "line dda0dd", "sphere dda0dd"},
		},
		{{"line ffff00", "point ffff00", "line 9acd32"}, {"line dda0dd", "point dda0dd", "line dda0dd", "area (7) 5.00"}},
		{{"line ffff00"}, {"line dda0dd"}},
		{{"capsule 87cefa", "capsule 87cefa"}, {"capsule dda0dd", "capsule 87cefa", "walk (1) 6.12"}},
		{{"capsule d2b48c", "line ffa500"}, {"capsule dda0dd", "line dda0dd", "stand (2) 2.88"}},
	}
	var all []string
	for i, q := range player.Queries() {
		for state, selected := range []bool{false, true} {
			got = nil
			q.Draw(&draw, selected)
			if !slices.Equal(got, want[i][state]) {
				t.Errorf("query %d, selected %v: got %q, want %q", i, selected, got, want[i][state])
			}
		}
		if i == 1 {
			all = append(all, want[i][1]...)
		} else {
			all = append(all, want[i][0]...)
		}
	}
	got = nil
	player.DrawQueries(&draw, 1)
	if !slices.Equal(got, all) {
		t.Errorf("all the queries draw %q, want %q", got, all)
	}

	// The other shapes of a proxy, and functions that are not there.
	for _, test := range []struct {
		proxy ShapeProxy
		want  []string
	}{
		{ShapeProxy{Points: []Vec3{{}}}, []string{"point dda0dd"}},
		{ShapeProxy{Points: []Vec3{{}, {X: 1}}, Radius: 1}, []string{"capsule dda0dd"}},
		{ShapeProxy{Points: []Vec3{{}, {X: 1}, {Y: 1}}}, []string{"point dda0dd", "point dda0dd", "point dda0dd"}},
	} {
		got = nil
		q := RecordedQuery{Kind: QueryOverlapShape, Proxy: test.proxy}
		q.Draw(&draw, true)
		q.Draw(&DebugDraw{}, true)
		if !slices.Equal(got, test.want) {
			t.Errorf("a proxy with %d points draws %q, want %q", len(test.proxy.Points), got, test.want)
		}
	}
}

// A renderer keeps its shapes when the player seeks.
func TestPlayerKeepsTheDebugShapes(t *testing.T) {
	player := openPlayer(t, recordScene(createSnapshotScene(t, 1), stepAndLook(20)))
	player.SetKeyframePolicy(0, 4)
	made, live := 0, 0
	player.SetDebugShapeCallbacks(
		func(ShapeId) any { made++; live++; return made },
		func(any) { live-- },
	)
	draw := DefaultDebugDraw()
	draw.DrawShapes = true
	player.SeekFrame(20)
	player.WorldId().Draw(&draw)
	count := made
	for _, frame := range []int{10, 0, 20} {
		player.SeekFrame(frame)
		player.WorldId().Draw(&draw)
	}
	if count == 0 || live != made || made > count+count/10 {
		t.Errorf("the seeks made %d debug shapes, %d exist, and the first drawing made %d", made, live, count)
	}
	player.SetDebugShapeCallbacks(nil, nil)
	if live != 0 {
		t.Errorf("%d debug shapes are left", live)
	}
}
