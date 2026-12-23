package b3

import (
	"encoding/binary"
	"errors"
)

var (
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

// GetSnapshot returns the whole state of the simulation, for example to save a
// game or to go back in time. A world that restores it takes the same next
// steps, bit for bit.
//
// The snapshot holds the bodies, the shapes with their geometry, the joints and
// the contacts. It does not hold what belongs to the application: the
// callbacks, the user data, the worker count and the events of the last step.
//
// The snapshots are experimental. A new version of this package can change the
// format, and then it gives an error for an old snapshot.
func (id WorldId) GetSnapshot() ([]byte, error) {
	w := getWorldFromId(id).mustBeUnlocked()
	var geometries geometryTable
	state := w.snapshot(&geometries)
	geometry := geometries.encode()

	image := make([]byte, snapshotHeaderSize, snapshotHeaderSize+len(state)+len(geometry))
	copy(image, snapshotMagic)
	binary.LittleEndian.PutUint32(image[snapshotVersionOffset:], snapshotVersion)
	binary.LittleEndian.PutUint64(image[snapshotSizeOffset:], uint64(len(state)))
	image = append(append(image, state...), geometry...)
	checksum := hashBytes(fnvOffsetBasis, image[snapshotVersionOffset:])
	binary.LittleEndian.PutUint64(image[snapshotChecksumOffset:], checksum)
	return image, nil
}

// RestoreFromSnapshot replaces the state of the world with the one of
// [WorldId.GetSnapshot]. The world keeps its callbacks and its worker count.
//
// The ids from the time of the snapshot work again in the world that made it.
// The user data of every body, shape and joint is empty, so set it again. The
// world must not have a recording.
//
// Damaged data gives an error, and the world does not change. The checksum does
// not protect from an attacker, so do not restore a snapshot from a source that
// you do not trust.
func (id WorldId) RestoreFromSnapshot(image []byte) error {
	w := getWorldFromId(id).mustBeUnlocked()
	if w.recording != nil {
		panic("box3d: stop the recording before RestoreFromSnapshot")
	}
	state, geometries, err := openSnapshot(image)
	if err != nil {
		return err
	}
	return w.restore(state, geometries)
}

// CreateWorldFromSnapshot creates a world with the state of
// [WorldId.GetSnapshot]. The worker count is the one of [WorldDef]. Set the
// callbacks again, because the new world has none.
//
// An id names its world, so the ids of the old world do not work in the new one.
// Find the bodies with a query such as [WorldId.OverlapAABB].
func CreateWorldFromSnapshot(image []byte, workerCount int) (WorldId, error) {
	state, geometries, err := openSnapshot(image)
	if err != nil {
		return WorldId{}, err
	}
	def := DefaultWorldDef()
	def.WorkerCount = workerCount
	id := CreateWorld(&def)
	if !id.IsValid() {
		return WorldId{}, errTooManyWorlds
	}
	if err := getWorldFromId(id).restore(state, geometries); err != nil {
		DestroyWorld(id)
		return WorldId{}, err
	}
	return id, nil
}

// openSnapshot checks the image and returns its two parts.
func openSnapshot(image []byte) (state []byte, geometries *geometryTable, err error) {
	if len(image) < snapshotHeaderSize || string(image[:snapshotChecksumOffset]) != snapshotMagic {
		return nil, nil, errNotASnapshot
	}
	if binary.LittleEndian.Uint32(image[snapshotVersionOffset:]) != snapshotVersion {
		return nil, nil, errSnapshotVersion
	}
	if binary.LittleEndian.Uint64(image[snapshotChecksumOffset:]) != hashBytes(fnvOffsetBasis, image[snapshotVersionOffset:]) {
		return nil, nil, errDamagedData
	}
	size := binary.LittleEndian.Uint64(image[snapshotSizeOffset:])
	parts := image[snapshotHeaderSize:]
	if size > uint64(len(parts)) {
		return nil, nil, errDamagedData
	}
	geometries, err = decodeGeometryTable(parts[size:])
	return parts[:size], geometries, err
}
