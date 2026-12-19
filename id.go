package b3

// WorldId identifies a world. Its zero value is null.
type WorldId struct {
	index1     uint16
	generation uint16
}

// BodyId identifies a body. Its zero value is null.
type BodyId struct {
	index1     int32
	world0     uint16
	generation uint16
}

// ShapeId identifies a shape. Its zero value is null.
type ShapeId struct {
	index1     int32
	world0     uint16
	generation uint16
}

// JointId identifies a joint. Its zero value is null.
type JointId struct {
	index1     int32
	world0     uint16
	generation uint16
}

// ContactId identifies a contact. Its zero value is null.
type ContactId struct {
	index1     int32
	world0     uint16
	generation uint32
}

// IsNull reports whether the id references nothing.
func (id WorldId) IsNull() bool { return id.index1 == 0 }

// IsNull reports whether the id references nothing.
func (id BodyId) IsNull() bool { return id.index1 == 0 }

// IsNull reports whether the id references nothing.
func (id ShapeId) IsNull() bool { return id.index1 == 0 }

// IsNull reports whether the id references nothing.
func (id JointId) IsNull() bool { return id.index1 == 0 }

// IsNull reports whether the id references nothing.
func (id ContactId) IsNull() bool { return id.index1 == 0 }

// StoreWorldId packs a world id into a uint32.
func StoreWorldId(id WorldId) uint32 {
	return uint32(id.index1)<<16 | uint32(id.generation)
}

// LoadWorldId unpacks a world id from a uint32.
func LoadWorldId(x uint32) WorldId {
	return WorldId{index1: uint16(x >> 16), generation: uint16(x)}
}

// StoreBodyId packs a body id into a uint64.
func StoreBodyId(id BodyId) uint64 { return storeId(id.index1, id.world0, id.generation) }

// LoadBodyId unpacks a body id from a uint64.
func LoadBodyId(x uint64) BodyId {
	return BodyId{index1: int32(x >> 32), world0: uint16(x >> 16), generation: uint16(x)}
}

// StoreShapeId packs a shape id into a uint64.
func StoreShapeId(id ShapeId) uint64 { return storeId(id.index1, id.world0, id.generation) }

// LoadShapeId unpacks a shape id from a uint64.
func LoadShapeId(x uint64) ShapeId {
	return ShapeId{index1: int32(x >> 32), world0: uint16(x >> 16), generation: uint16(x)}
}

// StoreJointId packs a joint id into a uint64.
func StoreJointId(id JointId) uint64 { return storeId(id.index1, id.world0, id.generation) }

// LoadJointId unpacks a joint id from a uint64.
func LoadJointId(x uint64) JointId {
	return JointId{index1: int32(x >> 32), world0: uint16(x >> 16), generation: uint16(x)}
}

// StoreContactId packs a contact id into three uint32 values. Its generation
// is wider than the one of the other ids.
func StoreContactId(id ContactId) [3]uint32 {
	return [3]uint32{uint32(id.index1), uint32(id.world0), id.generation}
}

// LoadContactId unpacks a contact id from three uint32 values.
func LoadContactId(values [3]uint32) ContactId {
	return ContactId{index1: int32(values[0]), world0: uint16(values[1]), generation: values[2]}
}

func storeId(index1 int32, world0, generation uint16) uint64 {
	return uint64(uint32(index1))<<32 | uint64(world0)<<16 | uint64(generation)
}
