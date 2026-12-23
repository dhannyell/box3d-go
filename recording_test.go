package b3

import (
	"bytes"
	"encoding/binary"
	"os"
	"sync"
	"testing"
)

// recordOpCount is the number of constants in recording_ops.go.
const recordOpCount = 184

// recordParts returns the values of a recording that the header describes.
func recordParts(t *testing.T, data []byte) (snapshot, records, geometry, tags []byte) {
	t.Helper()
	parts := data[recordingHeaderSize:]
	next := func(i int) []byte {
		size := binary.LittleEndian.Uint64(data[recordingSizesOffset+8*i:])
		part := parts[:size]
		parts = parts[size:]
		return part
	}
	snapshot, records, geometry, tags = next(0), next(1), next(2), next(3)
	if len(parts) != 0 {
		t.Fatalf("%d bytes follow the last part", len(parts))
	}
	return snapshot, records, geometry, tags
}

// nextRecord splits the first record from the others.
func nextRecord(records []byte) (op recordOp, values, rest []byte) {
	header := binary.LittleEndian.Uint32(records)
	end := recordHeaderSize + int(header>>8)
	return recordOp(header), records[recordHeaderSize:end], records[end:]
}

// The records of every call have the same bytes as in the reference.
func TestRecordingMatchesTheReference(t *testing.T) {
	want, err := os.ReadFile("testdata/recording/records.bin")
	if err != nil {
		t.Fatal(err)
	}

	// The ids in the file belong to the first world of a process.
	if worlds[0].inUse {
		t.Fatal("another test did not destroy its world")
	}
	worlds[0].generation = 0
	def := DefaultWorldDef()
	worldId := CreateWorld(&def)
	var recording Recording
	worldId.StartRecording(&recording)
	recordGoldenScene(worldId)
	worldId.StopRecording()
	DestroyWorld(worldId)

	_, got, _, _ := recordParts(t, recording.Bytes())
	seen := map[recordOp]bool{}
	for i := 0; len(want) > 0 && len(got) > 0; i++ {
		var wantOp, gotOp recordOp
		var wantValues, gotValues []byte
		wantOp, wantValues, want = nextRecord(want)
		gotOp, gotValues, got = nextRecord(got)
		if wantOp == opStateHash {
			// The port has its own hash of the state.
			wantValues, gotValues = wantValues[:4], gotValues[:4]
		}
		if gotOp != wantOp || !bytes.Equal(gotValues, wantValues) {
			t.Fatalf("record %d is %#x % x\nwant %#x % x", i, gotOp, gotValues, wantOp, wantValues)
		}
		seen[gotOp] = true
	}
	if len(want) > 0 || len(got) > 0 {
		t.Fatalf("%d bytes are missing and %d are too many", len(want), len(got))
	}
	if len(seen) != recordOpCount {
		t.Fatalf("the scene makes %d of the %d records", len(seen), recordOpCount)
	}
}

// The recording starts with a snapshot, and its first record is the checksum of
// that state. The recorded world takes the same steps as before.
func TestRecordingHoldsTheStart(t *testing.T) {
	recorded, plain := createSnapshotScene(t, 1), createSnapshotScene(t, 1)
	stepBoth := func() {
		for range 10 {
			recorded.Step(1.0/60, 4)
			plain.Step(1.0/60, 4)
		}
	}
	stepBoth()
	start := recorded.Checksum()
	var recording Recording
	recorded.StartRecording(&recording)
	if recording.Bytes() != nil {
		t.Fatal("a recording gives its bytes before the end")
	}
	stepBoth()
	recorded.StopRecording()
	recorded.StopRecording()
	size := len(recording.Bytes())
	stepBoth()
	if recorded.Checksum() != plain.Checksum() {
		t.Fatal("the recording changed the simulation")
	}

	data := recording.Bytes()
	if len(data) != size {
		t.Fatal("the recording grew after the end")
	}
	checksum := binary.LittleEndian.Uint64(data[recordingChecksumOffset:])
	if string(data[:recordingChecksumOffset]) != recordingMagic || checksum != hashBytes(fnvOffsetBasis, data[recordingVersionOffset:]) {
		t.Fatal("the header is wrong")
	}
	snapshot, records, geometry, _ := recordParts(t, data)
	table, err := decodeGeometryTable(geometry)
	if err != nil {
		t.Fatal(err)
	}
	def := DefaultWorldDef()
	restored := CreateWorld(&def)
	defer DestroyWorld(restored)
	if err := getWorldFromId(restored).restore(snapshot, table); err != nil {
		t.Fatal(err)
	}
	op, values, _ := nextRecord(records)
	if op != opStateHash || binary.LittleEndian.Uint64(values[4:]) != start || restored.Checksum() != start {
		t.Fatal("the recording does not hold the state of the start")
	}

	// The same memory works for a second recording.
	recorded.StartRecording(&recording)
	recorded.StopRecording()
	if got := len(recording.Bytes()); got == 0 || got >= size {
		t.Fatalf("a second recording has %d bytes, the first had %d", got, size)
	}
}

func TestStartRecordingPanics(t *testing.T) {
	def := DefaultWorldDef()
	first, second := CreateWorld(&def), CreateWorld(&def)
	defer DestroyWorld(second)
	var recording, other Recording
	first.StartRecording(&recording)
	expectPanic(t, "no recording", func() { second.StartRecording(nil) })
	expectPanic(t, "two recordings", func() { first.StartRecording(&other) })
	expectPanic(t, "two worlds", func() { second.StartRecording(&recording) })
	DestroyWorld(first)
	if recording.Bytes() == nil {
		t.Fatal("DestroyWorld did not complete the recording")
	}
}

// Queries can run on several goroutines. The records must not mix.
func TestRecordingOfParallelQueries(t *testing.T) {
	worldId := createSnapshotScene(t, 1)
	var recording Recording
	worldId.StartRecording(&recording)
	filter := DefaultQueryFilter()
	filter.Name = "sight"
	const goroutines, queries = 4, 50
	var group sync.WaitGroup
	for range goroutines {
		group.Go(func() {
			for range queries {
				worldId.CastRay(Vec3{Y: 20}, Vec3{Y: -40}, filter, func(hit CastHit) float32 { return 1 })
			}
		})
	}
	group.Wait()
	worldId.StopRecording()

	_, records, _, tags := recordParts(t, recording.Bytes())
	count := 0
	for len(records) > 0 {
		var op, tagged recordOp
		var values []byte
		op, values, records = nextRecord(records)
		if op != opQueryTag {
			continue
		}
		if binary.LittleEndian.Uint64(values) != queryTagKey(0, "sight") {
			t.Fatal("a query has a wrong tag")
		}
		if tagged, _, records = nextRecord(records); tagged != opQueryCastRay {
			t.Fatalf("record %#x follows a tag", tagged)
		}
		count++
	}
	if count != goroutines*queries {
		t.Fatalf("the recording has %d queries", count)
	}
	if binary.LittleEndian.Uint32(tags) != 1 || !bytes.Contains(tags, []byte("sight")) {
		t.Fatal("the recording does not hold the tag once")
	}
}

// Without a recording, a call must not pay for the values of its record.
func TestCallsWithoutRecordingDoNotAllocate(t *testing.T) {
	worldId := createSnapshotScene(t, 1)
	def := DefaultBodyDef()
	def.Type = DynamicBody
	bodyId := CreateBody(worldId, &def)
	shapeDef := DefaultShapeDef()
	shapeId := CreateSphereShape(bodyId, &shapeDef, &Sphere{Radius: 1})
	filter := DefaultQueryFilter()
	cast := func(hit CastHit) float32 { return 1 }
	if n := testing.AllocsPerRun(20, func() {
		bodyId.SetLinearVelocity(Vec3{X: 1})
		bodyId.ApplyForce(Vec3{X: 1}, Vec3{Y: 1}, true)
		shapeId.SetFriction(0.5)
		shapeId.SetSurfaceMaterial(shapeDef.BaseMaterial)
		worldId.SetGravity(Vec3{Y: -9})
		worldId.CastRay(Vec3{Y: 20}, Vec3{Y: -40}, filter, cast)
	}); n != 0 {
		t.Fatalf("the calls allocate %v times", n)
	}
}
