package b3

import "math"

// The parameters of the 64-bit FNV-1a hash.
const (
	fnvOffsetBasis uint64 = 14695981039346656037
	fnvPrime       uint64 = 1099511628211
)

// Checksum returns a hash of the pose and the velocity of every body. Two
// worlds that got the same calls have the same checksum on every machine, so
// a replay or a network game can compare it to find a difference.
func Checksum(worldId WorldId) uint64 {
	return getWorldFromId(worldId).mustBeUnlocked().checksum()
}

func (w *world) checksum() uint64 {
	hash := fnvOffsetBasis
	mix := func(f float32) { hash = (hash ^ uint64(math.Float32bits(f))) * fnvPrime }
	mix3 := func(v Vec3) {
		mix(v.X)
		mix(v.Y)
		mix(v.Z)
	}

	for i := range w.bodies {
		b := &w.bodies[i]
		if b.id == nullIndex {
			continue
		}
		transform := &w.bodySim(b).transform
		mix3(transform.P)
		mix3(transform.Q.V)
		mix(transform.Q.S)
		if state := w.bodyState(b); state != nil {
			mix3(state.linearVelocity)
			mix3(state.angularVelocity)
		}
	}
	return hash
}
