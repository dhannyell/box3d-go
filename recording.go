package b3

import (
	"encoding/binary"
	"sync"
)

// Recording holds the calls that changed a world, and the state that the world
// had at the start. A replay of the recording repeats the simulation.
//
// The zero value is ready to use. Start it with [WorldId.StartRecording].
//
// A recording does not hold the callbacks and the user data of the application.
// A callback that changes the simulation, such as a [PreSolveCallback], can make
// the replay differ.
type Recording struct {
	// The queries can run on many goroutines, and each one writes a record.
	mutex sync.Mutex

	active bool
	writer recordWriter

	snapshotSize int
	geometries   geometryTable
	tags         queryTags

	// The box around everything that moved, for the camera of a viewer.
	bounds    AABB
	hasBounds bool
}

// The header has the magic, a checksum of all that follows it, the version and
// the sizes of the four parts: the snapshot, the records, the geometry and the
// query tags.
const (
	recordingMagic   = "b3go-rec"
	recordingVersion = 1

	recordingChecksumOffset = len(recordingMagic)
	recordingVersionOffset  = recordingChecksumOffset + 8
	recordingSizesOffset    = recordingVersionOffset + 4
	recordingHeaderSize     = recordingSizesOffset + 4*8
)

// A record starts with its recordOp and with the size of its values in 24 bits.
const (
	recordHeaderSize = 4
	maxRecordSize    = 1<<24 - 1
)

// StartRecording records the world until [WorldId.StopRecording]. It panics when
// the world or the recording is already in use. An old content is lost.
func (id WorldId) StartRecording(recording *Recording) {
	w := getWorldFromId(id).mustBeUnlocked()
	if recording == nil {
		panic("box3d: StartRecording needs a recording")
	}
	if w.recording != nil {
		panic("box3d: the world already has a recording")
	}
	recording.start(w)
	w.recording = recording
	w.recordState()
}

// StopRecording completes the recording of the world. Without a recording, it
// does nothing. [DestroyWorld] also completes the recording.
func (id WorldId) StopRecording() {
	getWorldFromId(id).mustBeUnlocked().stopRecording()
}

// Bytes returns the complete recording, ready for a file. It returns nil before
// [WorldId.StopRecording]. The next StartRecording reuses the memory.
func (r *Recording) Bytes() []byte {
	r.mutex.Lock()
	defer r.mutex.Unlock()
	if r.active {
		return nil
	}
	return r.writer.data
}

func (r *Recording) start(w *world) {
	r.mutex.Lock()
	defer r.mutex.Unlock()
	if r.active {
		panic("box3d: the recording belongs to another world")
	}
	r.active = true
	r.geometries = geometryTable{}
	r.tags = queryTags{}
	r.bounds, r.hasBounds = AABB{}, false

	snapshot := w.snapshot(&r.geometries)
	r.snapshotSize = len(snapshot)
	r.writer.data = append(r.writer.data[:0], make([]byte, recordingHeaderSize)...)
	r.writer.data = append(r.writer.data, snapshot...)
}

func (w *world) stopRecording() {
	r := w.recording
	if r == nil {
		return
	}
	id := w.makeWorldId()
	w.record(opRecordingBounds, &r.bounds)
	w.record(opDestroyWorld, &id)
	w.recording = nil
	r.finish()
}

func (r *Recording) finish() {
	r.mutex.Lock()
	defer r.mutex.Unlock()
	r.active = false

	recordsSize := len(r.writer.data) - recordingHeaderSize - r.snapshotSize
	geometry := r.geometries.encode()
	r.writer.data = append(r.writer.data, geometry...)
	tagsStart := len(r.writer.data)
	r.tags.write(&r.writer)

	data := r.writer.data
	copy(data, recordingMagic)
	binary.LittleEndian.PutUint32(data[recordingVersionOffset:], recordingVersion)
	for i, size := range [4]int{r.snapshotSize, recordsSize, len(geometry), len(data) - tagsStart} {
		binary.LittleEndian.PutUint64(data[recordingSizesOffset+8*i:], uint64(size))
	}
	checksum := hashBytes(fnvOffsetBasis, data[recordingVersionOffset:])
	binary.LittleEndian.PutUint64(data[recordingChecksumOffset:], checksum)

	// A stopped recording keeps only its bytes.
	r.geometries = geometryTable{}
	r.tags = queryTags{}
}

// record writes one call. The values are pointers, see [recordWriter.values].
// Without a recording it costs one test.
func (w *world) record(op recordOp, values ...any) {
	if w.recording != nil {
		w.recording.write(op, values...)
	}
}

// recordJoint writes a call that changes a joint.
func recordJoint(id JointId, op recordOp, values ...any) {
	if r := getWorld(id.world0).recording; r != nil {
		r.mutex.Lock()
		defer r.mutex.Unlock()
		start := r.begin(op)
		r.writer.values(&id)
		r.writer.values(values...)
		r.end(start)
	}
}

func (r *Recording) write(op recordOp, values ...any) {
	r.mutex.Lock()
	defer r.mutex.Unlock()
	r.append(op, values...)
}

// append needs the mutex.
func (r *Recording) append(op recordOp, values ...any) {
	start := r.begin(op)
	r.writer.values(values...)
	r.end(start)
}

func (r *Recording) begin(op recordOp) int {
	start := len(r.writer.data)
	r.writer.data = append(r.writer.data, byte(op), 0, 0, 0)
	return start
}

func (r *Recording) end(start int) {
	size := len(r.writer.data) - start - recordHeaderSize
	if size > maxRecordSize {
		panic("box3d: the values of one call are too large for a recording")
	}
	header := uint32(r.writer.data[start]) | uint32(size)<<8
	binary.LittleEndian.PutUint32(r.writer.data[start:], header)
}

// recordState writes a checksum of the world. A replay compares it to find the
// first step that differs.
func (w *world) recordState() {
	id, hash := w.makeWorldId(), w.checksum()
	w.record(opStateHash, &id, &hash)
}

// recordStepEnd writes the result of a step.
func (w *world) recordStepEnd() {
	r := w.recording
	if r == nil {
		return
	}
	w.recordState()
	if bounds, ok := w.bounds(); ok {
		if r.hasBounds {
			bounds = AABBUnion(r.bounds, bounds)
		}
		r.bounds, r.hasBounds = bounds, true
	}
}

// geometryIndex returns the number that the records use for the data. Only a
// call that changes the world can add geometry, so no other goroutine waits.
func (r *Recording) geometryIndex(data any) uint32 {
	return uint32(r.geometries.add(data))
}

func hashBytes[T ~string | ~[]byte](hash uint64, data T) uint64 {
	for i := range len(data) {
		hash = (hash ^ uint64(data[i])) * fnvPrime
	}
	return hash
}
