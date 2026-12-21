package b3

// bitSet is a set of small indices. A loop over it has a fixed order.
type bitSet struct {
	words []uint64
}

// reset empties the set and makes room for the indices below count.
func (s *bitSet) reset(count int) {
	n := (count + 63) / 64
	if cap(s.words) < n {
		s.words = make([]uint64, n, n+n/2)
		return
	}
	s.words = s.words[:n]
	clear(s.words)
}

// set adds an index, and grows the set when it needs to.
func (s *bitSet) set(index int) {
	word := index / 64
	for len(s.words) <= word {
		s.words = append(s.words, 0)
	}
	s.words[word] |= 1 << (index % 64)
}

func (s *bitSet) clear(index int) {
	if word := index / 64; word < len(s.words) {
		s.words[word] &^= 1 << (index % 64)
	}
}

func (s *bitSet) get(index int) bool {
	word := index / 64
	return word < len(s.words) && s.words[word]&(1<<(index%64)) != 0
}

// union adds the indices of other. Both sets must have the same size.
func (s *bitSet) union(other *bitSet) {
	for i, word := range other.words {
		s.words[i] |= word
	}
}
