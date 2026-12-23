package b3

// boundaryEdgeAngle marks an edge without a neighbor. A shape can roll over it
// as over a cliff.
const boundaryEdgeAngle = -128

// meshVertexFlags tells which normals a contact at a vertex can have.
type meshVertexFlags uint8

const (
	// flatVertex means that every edge of the vertex is flat.
	flatVertex meshVertexFlags = 1 << iota

	// concaveVertex means that an edge of the vertex is concave.
	concaveVertex
)

// edgeCosines holds the cosine of i half turns over 254. The rest of the circle
// follows from the symmetry.
var edgeCosines = [128]float32{
	1.0, 0.9999235, 0.99969405, 0.9993117, 0.99877644, 0.99808836, 0.99724764, 0.9962543,
	0.99510866, 0.9938107, 0.9923608, 0.990759, 0.9890057, 0.9871011, 0.9850455, 0.98283917,
	0.98048246, 0.97797585, 0.97531956, 0.9725141, 0.96955985, 0.9664573, 0.9632069, 0.9598091,
	0.95626456, 0.9525737, 0.9487371, 0.9447554, 0.9406291, 0.936359, 0.9319456, 0.9273896,
	0.9226918, 0.9178528, 0.91287345, 0.9077544, 0.9024965, 0.89710057, 0.89156735, 0.88589776,
	0.8800927, 0.8741529, 0.8680794, 0.8618732, 0.8555351, 0.8490661, 0.8424672, 0.83573943,
	0.8288838, 0.82190144, 0.8147933, 0.8075605, 0.8002042, 0.79272544, 0.78512543, 0.7774054,
	0.7695663, 0.76160955, 0.7535363, 0.74534774, 0.73704517, 0.7286299, 0.7201031, 0.71146613,
	0.70272034, 0.6938671, 0.6849077, 0.6758435, 0.66667587, 0.65740633, 0.6480362, 0.6385669,
	0.62899995, 0.6193367, 0.60957885, 0.59972763, 0.58978474, 0.57975155, 0.5696297, 0.55942076,
	0.5491262, 0.5387476, 0.52828664, 0.51774484, 0.5071239, 0.4964253, 0.48565078, 0.47480196,
	0.4638805, 0.4528881, 0.44182643, 0.43069714, 0.419502, 0.40824264, 0.39692086, 0.38553834,
	0.37409684, 0.36259815, 0.35104394, 0.33943605, 0.32777625, 0.3160663, 0.304308, 0.29250312,
	0.2806535, 0.26876098, 0.25682732, 0.24485438, 0.23284398, 0.22079796, 0.20871817, 0.19660644,
	0.18446463, 0.17229462, 0.16009824, 0.14787737, 0.13563387, 0.12336964, 0.111086525, 0.09878642,
	0.0864712, 0.074142754, 0.061802965, 0.04945372, 0.03709691, 0.024734428, 0.012368159, 0.0,
}

// edgeCosSin returns the cosine and the sine of a code from -254 to 254, which
// is half a turn.
func edgeCosSin(code int) CosSin {
	sign := float32(1)
	if code < 0 {
		code, sign = -code, -1
	}
	if code <= 127 {
		return CosSin{Cosine: edgeCosines[code], Sine: float32(sign * edgeCosines[127-code])}
	}
	return CosSin{Cosine: -edgeCosines[254-code], Sine: float32(sign * edgeCosines[code-127])}
}

// quantizeEdgeAngle stores an angle in steps of half a turn over 127.
func quantizeEdgeAngle(radians float32) int8 {
	scaled := float32(radians * (127 / Pi))
	if scaled >= 0 {
		return int8(min(int(scaled+0.5), 127))
	}
	return int8(max(-int(0.5-scaled), -127))
}

// identifyEdges finds the angle between the triangles of each edge, and the
// flags of each vertex. It returns the normals of the triangles.
func (m *MeshData) identifyEdges() []Vec3 {
	normals := make([]Vec3, len(m.triangles))
	for i, t := range m.triangles {
		normals[i] = makeNormalFromPoints(m.vertices[t[0]], m.vertices[t[1]], m.vertices[t[2]])
	}

	// Group the edges by their lower vertex.
	edgeCount := 3 * len(m.triangles)
	edgeVertices := func(edge int) (int32, int32) {
		t := &m.triangles[edge/3]
		return t[edge%3], t[(edge+1)%3]
	}
	starts := make([]int, len(m.vertices)+1)
	for edge := range edgeCount {
		a, b := edgeVertices(edge)
		starts[min(a, b)+1]++
	}
	for i := range m.vertices {
		starts[i+1] += starts[i]
	}
	sorted := make([]int, edgeCount)
	ends := append([]int(nil), starts...)
	for edge := range edgeCount {
		a, b := edgeVertices(edge)
		sorted[ends[min(a, b)]] = edge
		ends[min(a, b)]++
	}

	// Find the first two edges with the same vertices. More than two have no
	// neighbor.
	type sharedEdge struct{ other, count int }
	shared := make([]sharedEdge, edgeCount)
	stamps := make([]int, len(m.vertices))
	firstEdges := make([]int, len(m.vertices))
	for i := range stamps {
		stamps[i] = nullIndex
	}
	for lower := range m.vertices {
		for _, edge := range sorted[starts[lower]:starts[lower+1]] {
			a, b := edgeVertices(edge)
			upper := max(a, b)
			if stamps[upper] != lower {
				stamps[upper] = lower
				firstEdges[upper] = edge
				shared[edge].count = 1
				continue
			}
			first := &shared[firstEdges[upper]]
			if first.count == 1 {
				first.other = edge
			}
			first.count++
		}
	}

	m.edgeAngles = make([]int8, edgeCount)
	for edge := range m.edgeAngles {
		m.edgeAngles[edge] = boundaryEdgeAngle
	}
	for edge1, s := range shared {
		if s.count != 2 {
			continue
		}
		a, b := edgeVertices(edge1)
		if _, end := edgeVertices(s.other); a != end {
			// The two triangles do not face the same side.
			continue
		}
		n1, n2 := normals[edge1/3], normals[s.other/3]
		edgeVector := m.vertices[b].Sub(m.vertices[a])
		y := n2.Dot(Cross(edgeVector, n1))
		x := float32(n2.Dot(n1) * edgeVector.Len())
		angle := quantizeEdgeAngle(Atan2(y, x))
		m.edgeAngles[edge1] = angle
		m.edgeAngles[s.other] = angle
	}

	m.vertexFlags = make([]meshVertexFlags, len(m.vertices))
	for i := range m.vertexFlags {
		m.vertexFlags[i] = flatVertex
	}
	for edge, angle := range m.edgeAngles {
		a, b := edgeVertices(edge)
		for _, vertex := range [2]int32{a, b} {
			if angle != 0 {
				m.vertexFlags[vertex] &^= flatVertex
			}
			if angle < 0 && angle != boundaryEdgeAngle {
				m.vertexFlags[vertex] |= concaveVertex
			}
		}
	}
	return normals
}

// foldOctahedral maps the lower half of a sphere to the corners of the square.
func foldOctahedral(x, y float32) (float32, float32) {
	signX, signY := float32(1), float32(1)
	if x < 0 {
		signX = -1
	}
	if y < 0 {
		signY = -1
	}
	return float32((1 - AbsFloat(y)) * signX), float32((1 - AbsFloat(x)) * signY)
}

// encodeDirection stores a direction in 16 bits, as a point on an octahedron.
func encodeDirection(v Vec3) uint16 {
	sum := AbsFloat(v.X) + AbsFloat(v.Y) + AbsFloat(v.Z)
	x, y := v.X/sum, v.Y/sum
	if v.Z < 0 {
		x, y = foldOctahedral(x, y)
	}
	quantize := func(a float32) uint16 {
		return uint16(min(max(int(float32(127.5*(a+1))+0.5), 0), 255))
	}
	return quantize(x) | quantize(y)<<8
}

func decodeDirection(code uint16) Vec3 {
	const step = float32(2.0 / 255)
	x := float32(float32(code&0xff)*step) - 1
	y := float32(float32(code>>8)*step) - 1
	z := 1 - AbsFloat(x) - AbsFloat(y)
	if z < 0 {
		x, y = foldOctahedral(x, y)
	}
	return Vec3{X: x, Y: y, Z: z}.Normalize()
}

// buildVertexRings stores the directions of the edges of each vertex. The
// planes across them hold every normal that a contact at the vertex can have.
func (m *MeshData) buildVertexRings(normals []Vec3) {
	// Group the triangles by vertex.
	starts := make([]int, len(m.vertices)+1)
	for _, t := range m.triangles {
		for _, vertex := range t {
			starts[vertex+1]++
		}
	}
	for i := range m.vertices {
		starts[i+1] += starts[i]
	}
	fans := make([]int, 3*len(m.triangles))
	ends := append([]int(nil), starts...)
	for i, t := range m.triangles {
		for _, vertex := range t {
			fans[ends[vertex]] = i
			ends[vertex]++
		}
	}

	stamps := make([]int, len(m.vertices))
	for i := range stamps {
		stamps[i] = nullIndex
	}
	m.ringStarts = make([]int32, len(m.vertices)+1)
	for vertex, position := range m.vertices {
		m.ringStarts[vertex] = int32(len(m.rings))
		if m.vertexFlags[vertex]&flatVertex != 0 {
			continue
		}
		fan := fans[starts[vertex]:starts[vertex+1]]
		corner := func(triangleIndex int) int {
			t := &m.triangles[triangleIndex]
			for k := range 2 {
				if int(t[k]) == vertex {
					return k
				}
			}
			return 2
		}

		m.rings = append(m.rings, 0)
		for _, triangleIndex := range fan {
			k := corner(triangleIndex)
			for _, next := range [2]int{1, 2} {
				other := m.triangles[triangleIndex][(k+next)%3]
				if stamps[other] != vertex {
					stamps[other] = vertex
					m.rings = append(m.rings, encodeDirection(m.vertices[other].Sub(position)))
				}
			}
		}
		// An edge without a neighbor is a cliff of 90 degrees.
		for _, triangleIndex := range fan {
			k := corner(triangleIndex)
			for _, next := range [2]int{0, 2} {
				if m.edgeAngles[3*triangleIndex+(k+next)%3] == boundaryEdgeAngle {
					m.rings = append(m.rings, encodeDirection(Neg(normals[triangleIndex])))
					m.rings[m.ringStarts[vertex]]++
				}
			}
		}
	}
	m.ringStarts[len(m.vertices)] = int32(len(m.rings))
}

// neighborNormal returns the normal of the triangle across an edge, or false
// for an edge without one.
func (m *Mesh) neighborNormal(triangleIndex, edgeIndex int) (Vec3, bool) {
	if len(m.Data.edgeAngles) == 0 {
		return Vec3{}, false
	}
	scale := m.Scale
	if scale.X*scale.Y*scale.Z < 0 {
		edgeIndex = 2 - edgeIndex
	}
	code := m.Data.edgeAngles[3*triangleIndex+edgeIndex]
	if code == boundaryEdgeAngle {
		return Vec3{}, false
	}

	t := m.vertices(triangleIndex)
	a, b, c := t[edgeIndex], t[(edgeIndex+1)%3], t[(edgeIndex+2)%3]
	normal := makeNormalFromPoints(a, b, c)
	outward := Cross(b.Sub(a).Normalize(), normal)
	cs := edgeCosSin(2 * int(code))
	unscaled := normal.Mul(cs.Cosine).Add(outward.Mul(cs.Sine))
	if m.isUniform() {
		// The sign keeps the length, so there is nothing to normalize.
		return MulComponents(Sign(scale), unscaled), true
	}
	return MulComponents(m.inverseScale(), unscaled).Normalize(), true
}

func (m *Mesh) isUniform() bool {
	s := Abs(m.Scale)
	return s.Y == s.X && s.Z == s.X
}

// vertexIndex returns the vertex of a corner, in the order of
// [Mesh.triangle].
func (m *Mesh) vertexIndex(triangleIndex, corner int) int32 {
	if m.Scale.X*m.Scale.Y*m.Scale.Z < 0 {
		corner = (3 - corner) % 3
	}
	return m.Data.triangles[triangleIndex][corner]
}

// isConvexVertex reports whether a corner of a triangle sticks out of the mesh.
// A mesh that does not identify its edges has none.
func (m *Mesh) isConvexVertex(triangleIndex, corner int) bool {
	if len(m.Data.vertexFlags) == 0 {
		return false
	}
	return m.Data.vertexFlags[m.vertexIndex(triangleIndex, corner)] == 0
}

// isInVertexRing reports whether a contact normal at a corner of a triangle
// stays between the triangles around it. The tolerance is the sine of an
// angle.
func (m *Mesh) isInVertexRing(triangleIndex, corner int, normal Vec3, tolerance float32) bool {
	if len(m.Data.ringStarts) == 0 {
		return true
	}

	// A cliff keeps its 90 degrees with the inverse of the scale.
	uniform := m.isUniform()
	edgeScale, cliffScale := m.Scale, m.inverseScale()
	if uniform {
		edgeScale = Sign(m.Scale)
		cliffScale = edgeScale
	}

	vertex := m.vertexIndex(triangleIndex, corner)
	ring := m.Data.rings[m.Data.ringStarts[vertex]:m.Data.ringStarts[vertex+1]]
	if len(ring) == 0 {
		t := m.vertices(triangleIndex)
		faceNormal := MulComponents(cliffScale, makeNormalFromPoints(t[0], t[1], t[2])).Normalize()
		cosAngle := normal.Dot(faceNormal)
		return cosAngle > 0 && cosAngle*cosAngle >= 1-float32(tolerance*tolerance)
	}

	cliffCount, directions := int(ring[0]), ring[1:]
	for i, code := range directions {
		scale := edgeScale
		if i >= len(directions)-cliffCount {
			scale = cliffScale
		}
		direction := decodeDirection(code)
		limit := tolerance
		if !uniform {
			limit = float32(limit * MulComponents(scale, direction).Len())
		}
		if MulComponents(scale, normal).Dot(direction) > limit {
			return false
		}
	}
	return true
}
