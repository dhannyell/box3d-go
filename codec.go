package b3

import (
	"encoding/binary"
	"errors"
	"math"
)

var errDamagedData = errors.New("box3d: the data is cut or damaged")

// codec writes values to bytes, or reads them back. Each struct has one
// function for both directions, so they cannot differ. The format does not
// depend on the size of an int or on the byte order of the machine.
type codec struct {
	// data holds what the codec wrote, or what it still has to read.
	data     []byte
	decoding bool

	// failed is set when the data ends too early or holds an impossible value.
	failed bool

	geometries *geometryTable
}

func (c *codec) fail() {
	c.failed = true
	c.data = nil
}

// take removes the next bytes, or returns nil when there are not enough.
func (c *codec) take(count int) []byte {
	if count < 0 || len(c.data) < count {
		c.fail()
		return nil
	}
	taken := c.data[:count:count]
	c.data = c.data[count:]
	return taken
}

type integerType interface {
	~int | ~int8 | ~int32 | ~uint8 | ~uint16 | ~uint32 | ~uint64
}

func integer[T integerType](c *codec, value *T) {
	if !c.decoding {
		c.data = binary.AppendVarint(c.data, int64(*value))
		return
	}
	read, size := binary.Varint(c.data)
	if size <= 0 || int64(T(read)) != read {
		c.fail()
		return
	}
	c.data = c.data[size:]
	*value = T(read)
}

func integers[T integerType](c *codec, values ...*T) {
	for _, value := range values {
		integer(c, value)
	}
}

func (c *codec) bools(values ...*bool) {
	for _, value := range values {
		var bit uint8
		if *value {
			bit = 1
		}
		integer(c, &bit)
		if c.decoding {
			*value = bit != 0
		}
	}
}

func (c *codec) float(value *float32) {
	if !c.decoding {
		c.data = binary.LittleEndian.AppendUint32(c.data, math.Float32bits(*value))
		return
	}
	if taken := c.take(4); taken != nil {
		*value = math.Float32frombits(binary.LittleEndian.Uint32(taken))
	}
}

func (c *codec) floats(values ...*float32) {
	for _, value := range values {
		c.float(value)
	}
}

func (c *codec) string(value *string) {
	length := len(*value)
	integer(c, &length)
	if !c.decoding {
		c.data = append(c.data, *value...)
		return
	}
	*value = string(c.take(length))
}

// list codes a slice. Each element takes at least one byte, so a damaged
// length cannot ask for much more memory than the data has.
func list[T any](c *codec, values *[]T, code func(*codec, *T)) {
	count := len(*values)
	integer(c, &count)
	if c.decoding {
		*values = nil
		if count < 0 || len(c.data) < count {
			c.fail()
			return
		}
		if count > 0 {
			*values = make([]T, count)
		}
	}
	for i := range *values {
		if c.failed {
			return
		}
		code(c, &(*values)[i])
	}
}

func (c *codec) vec2(v *Vec2) { c.floats(&v.X, &v.Y) }

func (c *codec) vec3(v *Vec3) { c.floats(&v.X, &v.Y, &v.Z) }

func (c *codec) vec3s(values ...*Vec3) {
	for _, v := range values {
		c.vec3(v)
	}
}

func (c *codec) quat(q *Quat) {
	c.vec3(&q.V)
	c.float(&q.S)
}

func (c *codec) mat3(m *Mat3) { c.vec3s(&m.Cx, &m.Cy, &m.Cz) }

func (c *codec) transform(t *Transform) {
	c.vec3(&t.P)
	c.quat(&t.Q)
}

func (c *codec) aabb(a *AABB) { c.vec3s(&a.LowerBound, &a.UpperBound) }

func (c *codec) plane(p *Plane) {
	c.vec3(&p.Normal)
	c.float(&p.Offset)
}

func (c *codec) bitSet(s *bitSet) { list(c, &s.words, integer[uint64]) }
