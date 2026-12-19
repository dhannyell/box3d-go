package b3

// removeSwap moves the last element into the place of a removed one. It
// returns the old index of the moved element, or nullIndex when none moved.
func removeSwap[T any](s []T, index int) ([]T, int) {
	last := len(s) - 1
	movedIndex := nullIndex
	if index != last {
		s[index] = s[last]
		movedIndex = last
	}

	// Drop the references of the free slot.
	var zero T
	s[last] = zero
	return s[:last], movedIndex
}
