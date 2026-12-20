package b3

// idPool hands out small indices and takes them back.
type idPool struct {
	freeIds   []int
	nextIndex int
}

// alloc returns the index that came back last, or a new one.
func (p *idPool) alloc() int {
	if count := len(p.freeIds); count > 0 {
		id := p.freeIds[count-1]
		p.freeIds = p.freeIds[:count-1]
		return id
	}
	id := p.nextIndex
	p.nextIndex++
	return id
}

func (p *idPool) free(id int) {
	if id < 0 || p.nextIndex <= id {
		panic("box3d: the index does not come from the pool")
	}
	p.freeIds = append(p.freeIds, id)
}

// count returns how many indices are in use.
func (p *idPool) count() int { return p.nextIndex - len(p.freeIds) }
