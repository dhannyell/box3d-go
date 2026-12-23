package b3

import (
	"bytes"
	"encoding/binary"
	"errors"
)

var (
	errEmptySnapshot   = errors.New("box3d: the snapshot is empty")
	errNotASnapshot    = errors.New("box3d: the data is not a snapshot of box3d-go")
	errSnapshotVersion = errors.New("box3d: another version of box3d-go made the snapshot")
)

// The header has the magic, a checksum of all that follows it, the version and
// the size of the state. The state and the geometry follow.
const (
	snapshotMagic   = "b3go-snp"
	snapshotVersion = 1

	snapshotChecksumOffset = len(snapshotMagic)
	snapshotVersionOffset  = snapshotChecksumOffset + 8
	snapshotSizeOffset     = snapshotVersionOffset + 4
	snapshotHeaderSize     = snapshotSizeOffset + 8
)

// Snapshot holds the whole state of a simulation at one moment. Get one from
// [WorldId.GetSnapshot] or [DecodeSnapshot].
//
// A snapshot does not change, so many goroutines can read it, and a world can
// restore it many times. It shares the hulls, the meshes and the other large
// geometry with the world, so many snapshots of one world stay small.
type Snapshot struct {
	state      []byte
	geometries *geometryTable
}

// GetSnapshot returns the whole state of the simulation, for example to go back
// in time. A world that restores it takes the same next steps, bit for bit. To
// save a game in a file, use [Snapshot.Encode].
//
// The snapshot holds the bodies, the shapes with their geometry, the joints and
// the contacts. It does not hold what belongs to the application: the
// callbacks, the user data, the worker count and the events of the last step.
func (id WorldId) GetSnapshot() *Snapshot {
	w := getWorldFromId(id).mustBeUnlocked()
	geometries := &geometryTable{byReference: true}
	return &Snapshot{state: w.snapshot(geometries), geometries: geometries}
}

// Encode returns the snapshot as bytes, for a file or a network. The bytes also
// hold a copy of the geometry, so they can be large.
//
// The format is experimental. A new version of this package can change it, and
// then [DecodeSnapshot] gives an error for the old bytes.
func (s *Snapshot) Encode() []byte {
	if s.isEmpty() {
		return nil
	}
	geometry := s.geometries.encode()
	data := make([]byte, snapshotHeaderSize, snapshotHeaderSize+len(s.state)+len(geometry))
	copy(data, snapshotMagic)
	binary.LittleEndian.PutUint32(data[snapshotVersionOffset:], snapshotVersion)
	binary.LittleEndian.PutUint64(data[snapshotSizeOffset:], uint64(len(s.state)))
	data = append(append(data, s.state...), geometry...)
	checksum := hashBytes(fnvOffsetBasis, data[snapshotVersionOffset:])
	binary.LittleEndian.PutUint64(data[snapshotChecksumOffset:], checksum)
	return data
}

// DecodeSnapshot returns the snapshot of [Snapshot.Encode]. The snapshot does
// not use the data after the call.
//
// Damaged data gives an error. The checksum does not protect from an attacker,
// so do not restore a snapshot from a source that you do not trust.
func DecodeSnapshot(data []byte) (*Snapshot, error) {
	if len(data) < snapshotHeaderSize || string(data[:snapshotChecksumOffset]) != snapshotMagic {
		return nil, errNotASnapshot
	}
	if binary.LittleEndian.Uint32(data[snapshotVersionOffset:]) != snapshotVersion {
		return nil, errSnapshotVersion
	}
	if binary.LittleEndian.Uint64(data[snapshotChecksumOffset:]) != hashBytes(fnvOffsetBasis, data[snapshotVersionOffset:]) {
		return nil, errDamagedData
	}
	size := binary.LittleEndian.Uint64(data[snapshotSizeOffset:])
	parts := bytes.Clone(data[snapshotHeaderSize:])
	if size > uint64(len(parts)) {
		return nil, errDamagedData
	}
	geometries, err := decodeGeometryTable(parts[size:])
	if err != nil {
		return nil, err
	}
	return &Snapshot{state: parts[:size:size], geometries: geometries}, nil
}

// RestoreFromSnapshot replaces the state of the world with the one of the
// snapshot. The world keeps its callbacks and its worker count.
//
// The ids from the time of the snapshot work again in the world that made it.
// The user data of every body, shape and joint is empty, so set it again. The
// world must not have a recording.
//
// An empty snapshot gives an error, and the world does not change. A snapshot
// of [WorldId.GetSnapshot] gives no error.
func (id WorldId) RestoreFromSnapshot(snapshot *Snapshot) error {
	w := getWorldFromId(id).mustBeUnlocked()
	if w.recording != nil {
		panic("box3d: stop the recording before RestoreFromSnapshot")
	}
	if snapshot.isEmpty() {
		return errEmptySnapshot
	}
	return w.restore(snapshot.state, snapshot.geometries)
}

// CreateWorldFromSnapshot creates a world with the state of the snapshot. The
// worker count is the one of [WorldDef]. Set the callbacks again, because the
// new world has none.
//
// An id names its world, so the ids of the old world do not work in the new one.
// Find the bodies with a query such as [WorldId.OverlapAABB].
func CreateWorldFromSnapshot(snapshot *Snapshot, workerCount int) (WorldId, error) {
	if snapshot.isEmpty() {
		return WorldId{}, errEmptySnapshot
	}
	def := DefaultWorldDef()
	def.WorkerCount = workerCount
	id := CreateWorld(&def)
	if !id.IsValid() {
		return WorldId{}, errTooManyWorlds
	}
	if err := getWorldFromId(id).restore(snapshot.state, snapshot.geometries); err != nil {
		DestroyWorld(id)
		return WorldId{}, err
	}
	return id, nil
}

func (s *Snapshot) isEmpty() bool { return s == nil || len(s.state) == 0 }
