package b3

// geometryTable holds the hulls, meshes, height fields and compounds that
// snapshots refer to. It keeps equal ones once, so that many snapshots of one
// world stay small. The zero value is an empty table.
type geometryTable struct {
	items []geometryItem

	// These find the index of an item.
	byPointer map[any]int
	byContent map[string]int

	// byReference is for a snapshot that stays in memory. The table then does
	// not encode the data before encode, and so it can hold equal data twice.
	byReference bool
}

type geometryItem struct {
	// data is a pointer to a HullData, a MeshData, a HeightFieldData or a
	// CompoundData.
	data any

	// content is the encoded data. It is nil in a table by reference.
	content []byte
}

func (t *geometryTable) insert(data any, content []byte) int {
	if t.byPointer == nil {
		t.byPointer, t.byContent = map[any]int{}, map[string]int{}
	}
	index, found := t.byContent[string(content)]
	if !found {
		index = len(t.items)
		t.items = append(t.items, geometryItem{data: data, content: content})
		t.byContent[string(content)] = index
	}
	t.byPointer[data] = index
	return index
}

// add returns the index of the data. A compound puts its children in the table
// before itself.
func (t *geometryTable) add(data any) int {
	if index, found := t.byPointer[data]; found {
		return index
	}
	if t.byReference {
		return t.addReference(data)
	}
	return t.insert(data, t.encodeItem(data))
}

func (t *geometryTable) addReference(data any) int {
	if compound, ok := data.(*CompoundData); ok {
		for i := range compound.children {
			t.addChild(&compound.children[i].geometry)
		}
	}
	if t.byPointer == nil {
		t.byPointer = map[any]int{}
	}
	index := len(t.items)
	t.items = append(t.items, geometryItem{data: data})
	t.byPointer[data] = index
	return index
}

func (t *geometryTable) addChild(g *geometry) {
	switch g.shapeType {
	case HullShape:
		t.add(g.hull)
	case MeshShape:
		t.add(g.mesh.Data)
	default:
	}
}

func (t *geometryTable) encodeItem(data any) []byte {
	c := codec{geometries: t}
	c.geometryData(&data)
	return c.data
}

// encode writes equal data once. A length of zero comes before the index of the
// first equal item.
func (t *geometryTable) encode() []byte {
	var c codec
	first := map[string]int{}
	count := len(t.items)
	integer(&c, &count)
	for i := range t.items {
		content := t.items[i].content
		if content == nil {
			content = t.encodeItem(t.items[i].data)
		}
		text := string(content)
		if index, found := first[text]; found {
			var length int
			integers(&c, &length, &index)
			continue
		}
		first[text] = i
		c.string(&text)
	}
	return c.data
}

func decodeGeometryTable(data []byte) (*geometryTable, error) {
	t := &geometryTable{byPointer: map[any]int{}, byContent: map[string]int{}}
	c := codec{data: data, decoding: true}
	var count int
	integer(&c, &count)
	for range count {
		var length int
		integer(&c, &length)
		content := c.take(length)
		if c.failed {
			return nil, errDamagedData
		}
		if length == 0 {
			var index int
			integer(&c, &index)
			if c.failed || index < 0 || len(t.items) <= index {
				return nil, errDamagedData
			}
			t.items = append(t.items, t.items[index])
			continue
		}
		// The table holds only the items before this one, so a compound cannot
		// hold itself.
		item := codec{data: content, decoding: true, geometries: t}
		var data any
		item.geometryData(&data)
		if item.failed || len(item.data) != 0 {
			return nil, errDamagedData
		}
		t.byPointer[data] = len(t.items)
		t.byContent[string(content)] = len(t.items)
		t.items = append(t.items, geometryItem{data: data, content: content})
	}
	if c.failed || len(c.data) != 0 {
		return nil, errDamagedData
	}
	return t, nil
}

// geometryData codes the type of the data and then the data.
func (c *codec) geometryData(data *any) {
	var shapeType ShapeType
	switch (*data).(type) {
	case *HullData:
		shapeType = HullShape
	case *MeshData:
		shapeType = MeshShape
	case *HeightFieldData:
		shapeType = HeightShape
	case *CompoundData:
		shapeType = CompoundShape
	}
	integer(c, &shapeType)
	if c.decoding {
		switch shapeType {
		case HullShape:
			*data = &HullData{}
		case MeshShape:
			*data = &MeshData{}
		case HeightShape:
			*data = &HeightFieldData{}
		case CompoundShape:
			*data = &CompoundData{}
		default:
			c.fail()
		}
	}
	switch data := (*data).(type) {
	case *HullData:
		c.hullData(data)
		if c.decoding {
			if !data.hasValidEdges() {
				c.fail()
				return
			}
			data.updateColumns()
		}
	case *MeshData:
		c.meshData(data)
	case *HeightFieldData:
		c.heightFieldData(data)
	case *CompoundData:
		c.compoundData(data)
	}
}

// geometryRef codes a pointer as an index in the table.
func geometryRef[T any](c *codec, pointer **T) {
	var index int
	if !c.decoding {
		index = c.geometries.add(*pointer)
	}
	integer(c, &index)
	if !c.decoding {
		return
	}
	if index < 0 || len(c.geometries.items) <= index {
		c.fail()
		return
	}
	data, ok := c.geometries.items[index].data.(*T)
	if !ok {
		c.fail()
		return
	}
	*pointer = data
}

func (c *codec) geometry(g *geometry) {
	integer(c, &g.shapeType)
	switch g.shapeType {
	case CapsuleShape:
		c.vec3s(&g.capsule.Center1, &g.capsule.Center2)
		c.float(&g.capsule.Radius)
	case SphereShape:
		c.vec3(&g.sphere.Center)
		c.float(&g.sphere.Radius)
	case HullShape:
		geometryRef(c, &g.hull)
	case MeshShape:
		geometryRef(c, &g.mesh.Data)
		c.vec3(&g.mesh.Scale)
	case HeightShape:
		geometryRef(c, &g.heightField)
	case CompoundShape:
		geometryRef(c, &g.compound)
	default:
		c.fail()
	}
}

// hasValidEdges reports whether the edges only name features that exist.
func (h *HullData) hasValidEdges() bool {
	for _, e := range h.edges {
		if int(e.Face) >= len(h.planes) || int(e.Origin) >= len(h.points) {
			return false
		}
	}
	return len(h.edgeCosines) == len(h.edges)/2
}

func (c *codec) hullData(h *HullData) {
	list(c, &h.vertices, func(c *codec, v *HullVertex) { integer(c, &v.Edge) })
	list(c, &h.points, (*codec).vec3)
	list(c, &h.edges, func(c *codec, e *HullHalfEdge) { integers(c, &e.Next, &e.Twin, &e.Origin, &e.Face) })
	list(c, &h.faces, func(c *codec, f *HullFace) { integer(c, &f.Edge) })
	list(c, &h.planes, (*codec).plane)
	list(c, &h.edgeCosines, (*codec).float)
	c.aabb(&h.aabb)
	c.floats(&h.surfaceArea, &h.volume, &h.innerRadius)
	c.vec3(&h.center)
	c.mat3(&h.centralInertia)
}

func (c *codec) meshData(m *MeshData) {
	list(c, &m.nodes, func(c *codec, n *meshNode) {
		c.vec3s(&n.lowerBound, &n.upperBound)
		integers(c, &n.packed, &n.triangleOffset)
	})
	list(c, &m.vertices, (*codec).vec3)
	list(c, &m.triangles, func(c *codec, t *MeshTriangle) { integers(c, &t[0], &t[1], &t[2]) })
	list(c, &m.materialIndices, integer[uint8])
	list(c, &m.edgeAngles, integer[int8])
	list(c, &m.vertexFlags, integer[meshVertexFlags])
	list(c, &m.ringStarts, integer[int32])
	list(c, &m.rings, integer[uint16])
	c.aabb(&m.bounds)
	c.float(&m.surfaceArea)
	integers(c, &m.height, &m.materialCount)
	list(c, &m.degenerateTriangles, integer[int])
}

func (c *codec) heightFieldData(h *HeightFieldData) {
	list(c, &h.heights, integer[uint16])
	list(c, &h.materialIndices, integer[uint8])
	c.bitSet(&h.convexVertices)
	c.aabb(&h.bounds)
	c.floats(&h.minHeight, &h.heightScale)
	c.vec3(&h.scale)
	integers(c, &h.columnCount, &h.rowCount)
	c.bools(&h.clockwise)
}

func (c *codec) compoundData(d *CompoundData) {
	c.tree(&d.tree)
	list(c, &d.children, func(c *codec, child *compoundChild) {
		c.geometry(&child.geometry)
		c.transform(&child.transform)
		integers(c, &child.firstMaterial, &child.materialCount)
	})
	list(c, &d.materials, (*codec).material)
}
