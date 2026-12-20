package b3

import "math/bits"

// A pair key has shapePower bits for each shape id. The low bits are for the
// child index, when one of the shapes is a compound.
const (
	shapePower = 22
	childPower = 64 - 2*shapePower
)

// shapePairKey returns the same key for both orders of two shape ids.
func shapePairKey(shapeId1, shapeId2, childIndex int) uint64 {
	low, high := min(shapeId1, shapeId2), max(shapeId1, shapeId2)
	return uint64(low)<<(64-shapePower) | uint64(high)<<childPower | uint64(childIndex)
}

// splitPairKey returns the two shape ids of a key, the lower one first, and the
// child index.
func splitPairKey(key uint64) (shapeIdA, shapeIdB, childIndex int) {
	return int(key >> (64 - shapePower)), int(key >> childPower & (maxShapes - 1)), int(key & (maxChildShapes - 1))
}

type pairItem struct {
	key uint64

	// hash is zero in an empty slot.
	hash uint32
}

// pairSet is a hash set with open addressing. The key zero is not valid: two
// different shapes never make it. Make a set with newPairSet.
type pairSet struct {
	items []pairItem
	count int
}

func newPairSet(capacity int) pairSet {
	// The capacity is a power of two, so that a mask replaces the modulo.
	capacity = max(16, 1<<bits.Len(uint(capacity-1)))
	return pairSet{items: make([]pairItem, capacity)}
}

// keyHash mixes the bits, because the keys are pairs of growing numbers.
func keyHash(key uint64) uint32 {
	h := key
	h ^= h >> 33
	h *= 0xff51afd7ed558ccd
	h ^= h >> 33
	h *= 0xc4ceb9fe1a85ec53
	h ^= h >> 33
	return uint32(h)
}

// findSlot returns the slot of the key, or the empty slot where it belongs.
func (s *pairSet) findSlot(key uint64, hash uint32) int {
	mask := len(s.items) - 1
	i := int(hash) & mask
	for s.items[i].hash != 0 && s.items[i].key != key {
		i = (i + 1) & mask
	}
	return i
}

func (s *pairSet) contains(key uint64) bool {
	return s.items[s.findSlot(key, keyHash(key))].hash != 0
}

func (s *pairSet) grow() {
	old := s.items
	s.items = make([]pairItem, 2*len(old))
	for _, item := range old {
		if item.hash != 0 {
			s.items[s.findSlot(item.key, item.hash)] = item
		}
	}
}

// add puts a key in the set. It reports whether the key was there before.
func (s *pairSet) add(key uint64) bool {
	hash := keyHash(key)
	slot := s.findSlot(key, hash)
	if s.items[slot].hash != 0 {
		return true
	}
	if 2*s.count >= len(s.items) {
		s.grow()
		slot = s.findSlot(key, hash)
	}
	s.items[slot] = pairItem{key: key, hash: hash}
	s.count++
	return false
}

// remove reports whether the key was in the set.
func (s *pairSet) remove(key uint64) bool {
	hole := s.findSlot(key, keyHash(key))
	if s.items[hole].hash == 0 {
		return false
	}
	s.items[hole] = pairItem{}
	s.count--

	// A search stops at an empty slot, so move back each key that the hole now
	// hides.
	mask := len(s.items) - 1
	for i := (hole + 1) & mask; s.items[i].hash != 0; i = (i + 1) & mask {
		home := int(s.items[i].hash) & mask
		if (i-home)&mask < (i-hole)&mask {
			continue
		}
		s.items[hole] = s.items[i]
		s.items[i] = pairItem{}
		hole = i
	}
	return true
}
