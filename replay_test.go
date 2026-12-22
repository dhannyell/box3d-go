package b3

import (
	"bytes"
	"encoding/binary"
	"errors"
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
	states := []uint64{Checksum(source)}
	data := recordScene(source, func(worldId WorldId) {
		for range frameCount {
			stepAndLook(1)(worldId)
			states = append(states, Checksum(worldId))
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
		if player.Frame() != frame || Checksum(worldId) != states[frame] || player.DivergeFrame() != -1 || player.Err() != nil {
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
