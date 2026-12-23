package b3

import "math"

// A contact with a mesh collides the other shape with each triangle near it.
// The triangles share edges, so a shape that slides over a flat mesh can hit an
// edge inside it. The normal of such a ghost collision points into the face of
// a neighbor, and testNeighbors finds it. The points that stay form clusters
// with one normal each, and each cluster becomes one manifold.

// maxManifolds is the largest number of manifolds of a contact.
const maxManifolds = 8

// neighborTolerance is the sine of the angle that counts as zero between two
// normals.
const neighborTolerance float32 = 0.0175

// isParallel reports whether the cosine of an angle is the one of two parallel
// normals.
func isParallel(cosAngle float32) bool {
	return cosAngle > 0 && float32(cosAngle*cosAngle) >= float32(1-float32(neighborTolerance*neighborTolerance))
}

// triangleCache is what a contact keeps for each triangle near the shape.
type triangleCache struct {
	triangleIndex int
	simplexCache  SimplexCache
	satCache      SATCache
}

// meshPoint is a contact point in the frame of the other shape.
type meshPoint struct {
	LocalManifoldPoint
	triangleIndex int
	feature       TriangleFeature
	flags         MeshContactFlags
}

// meshManifold holds the points of one triangle.
type meshManifold struct {
	normal         Vec3
	triangleNormal Vec3
	triangle       [3]Vec3
	feature        TriangleFeature
	points         []meshPoint
	cluster        int
}

// meshCluster holds the points of the triangles with the same normals.
type meshCluster struct {
	normal         Vec3
	triangleNormal Vec3

	// separation is the one of the deepest point.
	separation float32
	kept       bool
	points     []meshPoint
}

// meshScratch is the memory for one contact. Contacts that run at the same time
// need one each.
type meshScratch struct {
	caches        []triangleCache
	clip          []LocalManifoldPoint
	points        []meshPoint
	manifolds     []meshManifold
	clusters      []meshCluster
	clusterPoints []meshPoint
	cull          []cullPoint
	oldManifolds  []Manifold

	// The hull tests of the worker, for Counters.
	satCalls     int
	satCacheHits int

	// child is the child of a compound, as a shape.
	child shape
}

// triangleSurface is a mesh or a height field.
type triangleSurface interface {
	triangleCorners(triangleIndex int) (a, b, c Vec3)
	neighborNormal(triangleIndex, edgeIndex int) (Vec3, bool)
	isConvexVertex(triangleIndex, corner int) bool
	isInVertexRing(triangleIndex, corner int, normal Vec3, tolerance float32) bool
}

// surface returns the triangles of a shape that is not convex.
func (g *geometry) surface() triangleSurface {
	if g.shapeType == HeightShape {
		return g.heightField
	}
	return &g.mesh
}

// queryTriangles calls a function with each triangle near a box, in the frame of
// the shape. It does not use triangleSurface, because the callback would then
// allocate.
func (g *geometry) queryTriangles(bounds AABB, callback func(triangleIndex int, triangle [3]Vec3) bool) {
	if g.shapeType == HeightShape {
		QueryHeightField(g.heightField, bounds, callback)
		return
	}
	QueryMesh(&g.mesh, bounds, callback)
}

// meshCollision is a collision of a mesh or a height field with a sphere, a
// capsule or a hull. It works in the frame of that shape.
type meshCollision struct {
	*meshScratch
	mesh  triangleSurface
	shape *geometry

	// transform and matrix take the mesh to the frame of the shape.
	transform Transform
	matrix    Mat3

	speculative  bool
	handleGhosts bool

	// isFast tells that the hull can turn around an edge and pass through the
	// triangle, so the edge of the last step is not safe.
	isFast bool
}

// neighborResult is what to do with a normal at an edge.
type neighborResult int

const (
	// neighborAdmit keeps the normal.
	neighborAdmit neighborResult = iota

	// neighborSkip leaves the contact to the neighbor, at a convex edge.
	neighborSkip

	// neighborSnap takes the normal of the triangle, at a concave edge.
	neighborSnap

	// neighborDrop removes the contact, at an edge without a neighbor.
	neighborDrop
)

// refreshTriangles finds the triangles near a shape. It does nothing while the
// shape stays in the box of the last query.
func (c *contact) refreshTriangles(shapeA *shape, transform Transform, bounds AABB, s *meshScratch) {
	if AABBContains(c.queryBounds, bounds) {
		return
	}
	c.queryBounds = AABBInflate(bounds, MaxAABBMargin+SpeculativeDistance)

	// Both lists go up by triangle index. A triangle that stays keeps its cache.
	old := c.triangleCaches
	s.caches = s.caches[:0]
	shapeA.queryTriangles(AABBTransform(InvertTransform(transform), c.queryBounds), func(triangleIndex int, _ [3]Vec3) bool {
		for len(old) > 0 && old[0].triangleIndex < triangleIndex {
			old = old[1:]
		}
		cache := triangleCache{triangleIndex: triangleIndex}
		if len(old) > 0 && old[0].triangleIndex == triangleIndex {
			cache = old[0]
		}
		s.caches = append(s.caches, cache)
		return true
	})
	c.triangleCaches = append(c.triangleCaches[:0], s.caches...)
}

// neighborTangent returns a vector in the plane of the triangle across an edge.
// It points from the edge into that triangle. Without a neighbor, it returns
// the direction of a cliff, and false.
func (c *meshCollision) neighborTangent(triangleIndex int, triangle *[3]Vec3, edge int) (Vec3, bool) {
	normal, ok := c.mesh.neighborNormal(triangleIndex, edge)
	if !ok {
		return Neg(makeNormalFromPoints(triangle[0], triangle[1], triangle[2])), false
	}
	direction := triangle[(edge+1)%3].Sub(triangle[edge]).Normalize()
	return Cross(direction, MulMV(c.matrix, normal)), true
}

// isInVertexRegion reports whether a normal points away from both edges of a
// vertex.
func isInVertexRegion(triangle *[3]Vec3, vertex int, normal Vec3) bool {
	p := triangle[vertex]
	return normal.Dot(triangle[(vertex+1)%3].Sub(p)) <= 0 && normal.Dot(triangle[(vertex+2)%3].Sub(p)) <= 0
}

// isInVertexCone tests a normal against all the triangles around a vertex.
func (c *meshCollision) isInVertexCone(triangleIndex, vertex int, normal Vec3) bool {
	return c.mesh.isInVertexRing(triangleIndex, vertex, MulMV(Transpose(c.matrix), normal), neighborTolerance)
}

// featureEdges holds the edges that touch each feature from FeatureEdge1 on.
var featureEdges = [6][]int{{0}, {1}, {2}, {0, 2}, {0, 1}, {1, 2}}

// testNeighbors tests the normal of a contact at an edge or a vertex against
// the triangles around it. It also returns the edge that the normal leans over,
// or nullIndex.
func (c *meshCollision) testNeighbors(
	triangleIndex int, triangle *[3]Vec3, feature TriangleFeature, normal Vec3,
) (neighborResult, int) {
	ownerEdge := nullIndex
	if feature < FeatureEdge1 {
		return neighborAdmit, ownerEdge
	}
	triangleNormal := makeNormalFromPoints(triangle[0], triangle[1], triangle[2])
	admit, convex := true, false
	for _, edge := range featureEdges[feature-FeatureEdge1] {
		tangent, hasNeighbor := c.neighborTangent(triangleIndex, triangle, edge)
		if normal.Dot(tangent) > neighborTolerance {
			admit = false
			if hasNeighbor && ownerEdge == nullIndex {
				ownerEdge = edge
			}
		}
		convex = convex || triangleNormal.Dot(tangent) < -neighborTolerance
	}

	if feature < FeatureVertex1 {
		if admit {
			return neighborAdmit, ownerEdge
		}
	} else {
		vertex := int(feature - FeatureVertex1)
		inRegion := isInVertexRegion(triangle, vertex, normal)

		// A vertex of a saddle can fail the edges and still own the normal.
		if (admit || inRegion) && c.isInVertexCone(triangleIndex, vertex, normal) {
			return neighborAdmit, ownerEdge
		}
		if admit {
			if inRegion {
				return neighborSkip, ownerEdge
			}
			return neighborSnap, ownerEdge
		}
	}

	switch {
	case !convex:
		return neighborSnap, ownerEdge
	case ownerEdge == nullIndex:
		return neighborDrop, ownerEdge
	default:
		return neighborSkip, ownerEdge
	}
}

// featureMask selects the edges and the vertices that some points are close to.
type featureMask struct {
	vertices, edges uint8
}

// add selects the part of the boundary at a clipped point. It returns false for
// a point inside the triangle.
func (m *featureMask) add(triangle *[3]Vec3, triangleNormal, point Vec3, pair FeaturePair) bool {
	var edges [3]int
	count := 0
	if pair.Owner1 == featureShapeA {
		edges[0] = int(pair.Index1)
		count = 1
	}
	if pair.Owner2 == featureShapeA && (count == 0 || int(pair.Index2) != edges[0]) {
		edges[count] = int(pair.Index2)
		count++
	}
	if count == 0 {
		for i, vertex := range triangle {
			direction := triangle[(i+1)%3].Sub(vertex).Normalize()
			if Cross(triangleNormal, direction).Dot(point.Sub(vertex)) <= LinearSlop {
				edges[count] = i
				count++
			}
		}
	}

	edge, next := edges[0], (edges[0]+1)%3
	switch {
	case count == 0 || count == 3:
		// Three edges are close in a very small triangle.
		return false
	case count == 2:
		if next == edges[1] {
			m.vertices |= 1 << next
		} else {
			m.vertices |= 1 << edge
		}
	case point.DistanceSq(triangle[edge]) <= LinearSlop*LinearSlop:
		m.vertices |= 1 << edge
	case point.DistanceSq(triangle[next]) <= LinearSlop*LinearSlop:
		m.vertices |= 1 << next
	default:
		m.edges |= 1 << edge
	}
	return true
}

// single returns the one feature that holds every selected point, or
// FeatureNone.
func (m *featureMask) single() TriangleFeature {
	if m.edges == 0 {
		switch m.vertices {
		case 1:
			return FeatureVertex1
		case 2:
			return FeatureVertex2
		case 4:
			return FeatureVertex3
		}
	}
	for i := range 3 {
		ends := uint8(1<<i | 1<<((i+1)%3))
		if m.edges&^(1<<i) == 0 && m.vertices&^ends == 0 {
			return triangleEdgeFeature(i)
		}
	}
	return FeatureNone
}

// minSeparation returns the separation of the deepest point.
func (m *TriangleManifold) minSeparation() float32 {
	separation := float32(math.MaxFloat32)
	for i := range m.Points {
		separation = MinFloat(separation, m.Points[i].Separation)
	}
	return separation
}

// testHullFaceNeighbors tests the normal of a hull face. The normal can be in
// the region of the triangle and still belong to a neighbor. So the deepest
// points tell which feature the normal belongs to, as if the shapes were a
// little apart. It returns that feature too.
func (c *meshCollision) testHullFaceNeighbors(
	triangleIndex int, triangle *[3]Vec3, m *TriangleManifold,
) (neighborResult, TriangleFeature) {
	normal := m.Normal
	triangleNormal := makeNormalFromPoints(triangle[0], triangle[1], triangle[2])
	if isParallel(normal.Dot(triangleNormal)) {
		return neighborAdmit, FeatureNone
	}

	var mask featureMask
	onFace := false
	minSeparation := m.minSeparation()
	for i := range m.Points {
		p := &m.Points[i]
		if p.Separation > minSeparation+LinearSlop {
			continue
		}
		// The point is on the hull face, so move it back to the triangle.
		if !mask.add(triangle, triangleNormal, MulSub(p.Point, p.Separation, normal), p.Pair) {
			onFace = true
		}
	}

	if minSeparation < 0 {
		for vertex := range 3 {
			if mask.vertices&(1<<vertex) != 0 && isInVertexRegion(triangle, vertex, normal) &&
				c.mesh.isConvexVertex(triangleIndex, vertex) && c.isInVertexCone(triangleIndex, vertex, normal) {
				return neighborAdmit, FeatureVertex1 + TriangleFeature(vertex)
			}
		}
	}

	feature := mask.single()
	if onFace || feature == FeatureNone {
		return neighborSnap, FeatureNone
	}

	// The normal of an edge or a vertex leans out of the triangle. The one of an
	// edge is also perpendicular to it.
	for _, edge := range featureEdges[feature-FeatureEdge1] {
		direction := triangle[(edge+1)%3].Sub(triangle[edge]).Normalize()
		if normal.Dot(Cross(triangleNormal, direction)) > neighborTolerance ||
			(feature < FeatureVertex1 && AbsFloat(normal.Dot(direction)) > neighborTolerance) {
			return neighborSnap, FeatureNone
		}
	}

	// Every triangle at a vertex can skip the same hull face, so none may.
	result, _ := c.testNeighbors(triangleIndex, triangle, feature, normal)
	if result != neighborAdmit {
		result = neighborSnap
	}
	return result, feature
}

// collideBoundaryEdge finds a contact at the border of the mesh, from the
// closest points. It keeps the manifold when there is none.
func (c *meshCollision) collideBoundaryEdge(triangleIndex int, triangle *[3]Vec3, m *TriangleManifold, limit float32) {
	closest := ShapeDistance(&DistanceInput{
		ProxyA:    ShapeProxy{Points: triangle[:]},
		ProxyB:    c.shape.hull.proxy(),
		Transform: TransformIdentity(),
	}, nil, nil)
	if closest.Distance < OverlapSlop || closest.Distance > limit {
		return
	}

	const tolerance float32 = 0.01 * LinearSlop
	const toleranceSq = tolerance * tolerance
	feature := FeatureNone
	onBoundary := false
	for i, a := range triangle {
		next := (i + 1) % 3
		edge := triangle[next].Sub(a)
		t := ClampFloat(closest.PointA.Sub(a).Dot(edge)/edge.LenSq(), 0, 1)
		if MulAdd(a, t, edge).DistanceSq(closest.PointA) >= toleranceSq {
			continue
		}
		if _, hasNeighbor := c.mesh.neighborNormal(triangleIndex, i); !hasNeighbor {
			onBoundary = true
		}
		switch {
		case a.DistanceSq(closest.PointA) < toleranceSq:
			feature = FeatureVertex1 + TriangleFeature(i)
		case a.Add(edge).DistanceSq(closest.PointA) < toleranceSq:
			feature = FeatureVertex1 + TriangleFeature(next)
		case feature == FeatureNone:
			feature = triangleEdgeFeature(i)
		}
	}
	if !onBoundary {
		return
	}
	if result, _ := c.testNeighbors(triangleIndex, triangle, feature, closest.Normal); result != neighborAdmit {
		return
	}

	m.Points = m.Points[:0]
	m.Normal = closest.Normal
	m.Feature = feature
	pair := makeFeaturePair(featureShapeA, int(feature), featureShapeA, int(feature))
	m.add(Lerp(closest.PointA, closest.PointB, 0.5), closest.Distance, pair)
}

// hullLimit is the distance from which a hull does not touch a triangle.
func (c *meshCollision) hullLimit() float32 {
	if c.speculative {
		return SpeculativeDistance
	}
	return MeshRestOffset
}

// isCulled reports whether a triangle is outside the box of a hull.
func (c *meshCollision) isCulled(triangle *[3]Vec3) bool {
	if c.shape.shapeType != HullShape {
		return false
	}
	v1, v2, v3 := &triangle[0], &triangle[1], &triangle[2]
	lower, upper, limit := &c.shape.hull.aabb.LowerBound, &c.shape.hull.aabb.UpperBound, c.hullLimit()
	return areOutside(v1.X, v2.X, v3.X, lower.X, upper.X, limit) ||
		areOutside(v1.Y, v2.Y, v3.Y, lower.Y, upper.Y, limit) ||
		areOutside(v1.Z, v2.Z, v3.Z, lower.Z, upper.Z, limit)
}

// areOutside reports whether three numbers are on the same side of an interval
// and farther from it than the limit.
func areOutside(a, b, c, lower, upper, limit float32) bool {
	return a+limit < lower && b+limit < lower && c+limit < lower ||
		a-limit > upper && b-limit > upper && c-limit > upper
}

// collideTriangle finds the points of one triangle, before the neighbor tests.
func (c *meshCollision) collideTriangle(triangle *[3]Vec3, cache *triangleCache) TriangleManifold {
	switch c.shape.shapeType {
	case SphereShape:
		return CollideTriangleAndSphere(triangle, &c.shape.sphere, c.clip)
	case CapsuleShape:
		return CollideTriangleAndCapsule(triangle, &c.shape.capsule, &cache.simplexCache, c.clip)
	default:
		if c.isFast && cache.satCache.Type == EdgePairAxis {
			cache.satCache = SATCache{}
		}
		manifold := CollideTriangleAndHull(triangle, c.shape.hull, &cache.satCache, c.speculative, c.clip)
		c.countSAT(&cache.satCache)
		return manifold
	}
}

func (s *meshScratch) countSAT(cache *SATCache) {
	s.satCalls++
	if cache.Hit {
		s.satCacheHits++
	}
}

// snap replaces the points with the ones of the triangle face.
func (c *meshCollision) snap(triangle *[3]Vec3, m *TriangleManifold, cache *triangleCache) {
	m.Points = m.Points[:0]
	plane := makePlaneFromPoints(triangle[0], triangle[1], triangle[2])
	switch c.shape.shapeType {
	case CapsuleShape:
		capsule := &c.shape.capsule
		m.collideTriangleFaceAndCapsule(triangle, plane, capsule, SpeculativeDistance+capsule.Radius)
	case HullShape:
		v1, v2, v3 := triangle[0], triangle[1], triangle[2]
		t := triangleHull{
			points:      *triangle,
			edges:       [3]Vec3{v2.Sub(v1), v3.Sub(v2), v1.Sub(v3)},
			plane:       plane,
			hull:        c.shape.hull,
			limit:       c.hullLimit(),
			speculative: c.speculative,
			buffer:      m.Points,
		}
		face, faceCache := t.collideTriangleFace(t.triangleFaceAxis())
		if len(face.Points) > 0 {
			*m = face
			cache.satCache = faceCache
		}
	}
}

// removeGhosts fixes or removes the points with a normal that belongs to a
// neighbor. It returns the feature for the points.
func (c *meshCollision) removeGhosts(
	triangle *[3]Vec3, m *TriangleManifold, cache *triangleCache, flags *MeshContactFlags,
) TriangleFeature {
	if len(m.Points) == 0 || m.Feature == FeatureTriangleFace {
		return m.Feature
	}

	var result neighborResult
	nearFeature, ownerEdge := m.Feature, nullIndex
	if m.Feature == FeatureHullFace {
		result, nearFeature = c.testHullFaceNeighbors(cache.triangleIndex, triangle, m)
	} else {
		result, ownerEdge = c.testNeighbors(cache.triangleIndex, triangle, m.Feature, m.Normal)
	}

	separation := m.minSeparation()
	if result == neighborSkip && separation < -2*LinearSlop {
		// The shape can be behind the neighbor, which then finds no contact.
		*flags |= MeshContactDeep
		if c.shape.shapeType != SphereShape {
			result = neighborSnap
		} else if normal, ok := c.ownerNormal(cache.triangleIndex, ownerEdge); ok &&
			normal.Dot(c.shape.sphere.Center.Sub(triangle[ownerEdge])) < 0 {
			result = neighborAdmit
		}
	}

	switch result {
	case neighborSkip, neighborDrop:
		m.Points = m.Points[:0]
	case neighborSnap:
		*flags |= MeshContactSnapped
		c.snap(triangle, m, cache)
		if c.shape.shapeType == HullShape && separation > 0 {
			c.collideBoundaryEdge(cache.triangleIndex, triangle, m, c.hullLimit())
		}
	}

	if m.Feature == FeatureHullFace {
		if nearFeature == FeatureNone {
			return FeatureTriangleFace
		}
		return nearFeature
	}
	return m.Feature
}

// ownerNormal returns the normal of a neighbor in the frame of the shape.
func (c *meshCollision) ownerNormal(triangleIndex, edge int) (Vec3, bool) {
	if edge == nullIndex {
		return Vec3{}, false
	}
	normal, ok := c.mesh.neighborNormal(triangleIndex, edge)
	return MulMV(c.matrix, normal), ok
}

// collideTriangles fills the manifolds with one entry for each triangle that
// touches the shape.
func (c *meshCollision) collideTriangles(caches []triangleCache) {
	c.manifolds, c.points = c.manifolds[:0], c.points[:0]
	for i := range caches {
		cache := &caches[i]
		v1, v2, v3 := c.mesh.triangleCorners(cache.triangleIndex)
		triangle := [3]Vec3{
			MulMV(c.matrix, v1).Add(c.transform.P),
			MulMV(c.matrix, v2).Add(c.transform.P),
			MulMV(c.matrix, v3).Add(c.transform.P),
		}
		if c.isCulled(&triangle) {
			cache.satCache = SATCache{}
			continue
		}

		m := c.collideTriangle(&triangle, cache)
		var flags MeshContactFlags
		if m.Feature == FeatureHullFace {
			flags = MeshContactHullFace
		}
		feature := m.Feature
		if c.handleGhosts {
			feature = c.removeGhosts(&triangle, &m, cache, &flags)
		}
		c.clip = m.Points[:0]
		if len(m.Points) == 0 {
			continue
		}

		start := len(c.points)
		for _, p := range m.Points {
			c.points = append(c.points, meshPoint{
				LocalManifoldPoint: p, triangleIndex: cache.triangleIndex, feature: feature, flags: flags,
			})
		}
		c.manifolds = append(c.manifolds, meshManifold{
			normal:         m.Normal,
			triangleNormal: makeNormalFromPoints(triangle[0], triangle[1], triangle[2]),
			triangle:       triangle,
			feature:        m.Feature,
			points:         c.points[start:],
		})
	}
}

// removeBuriedTriangles removes the points of the triangles below a hull that
// rests on another triangle. Such a triangle would stop a box that slides.
func (c *meshCollision) removeBuriedTriangles() {
	var resting *meshManifold
	for i := range c.manifolds {
		m := &c.manifolds[i]
		if m.feature == FeatureHullFace && isParallel(m.normal.Dot(m.triangleNormal)) {
			resting = m
			break
		}
	}
	if resting == nil {
		return
	}

	normal := resting.triangleNormal
	bottom := float32(math.MaxFloat32)
	for _, p := range c.shape.hull.points {
		bottom = MinFloat(bottom, normal.Dot(p))
	}
	separation := float32(math.MaxFloat32)
	for i := range resting.points {
		separation = MinFloat(separation, resting.points[i].Separation)
	}
	bottom = MinFloat(bottom, bottom-separation+0.25*LinearSlop)

	for i := range c.manifolds {
		m := &c.manifolds[i]
		height := MaxFloat(normal.Dot(m.triangle[0]), MaxFloat(normal.Dot(m.triangle[1]), normal.Dot(m.triangle[2])))
		if height < bottom && !isParallel(m.normal.Dot(normal)) {
			m.points = nil
		}
	}
}

// buildClusters groups the manifolds by the normal of the contact and of the
// triangle.
func (c *meshCollision) buildClusters() {
	const minCosine = 0.996
	c.clusters = c.clusters[:0]
	for i := range c.manifolds {
		m := &c.manifolds[i]
		m.cluster = nullIndex
		if len(m.points) == 0 {
			continue
		}
		for j := range c.clusters {
			cluster := &c.clusters[j]
			if cluster.normal.Dot(m.normal) > minCosine && cluster.triangleNormal.Dot(m.triangleNormal) > minCosine {
				m.cluster = j
				break
			}
		}
		if m.cluster == nullIndex {
			m.cluster = len(c.clusters)
			c.clusters = append(c.clusters, meshCluster{
				normal: m.normal, triangleNormal: m.triangleNormal, separation: math.MaxFloat32,
			})
		}
		cluster := &c.clusters[m.cluster]
		for j := range m.points {
			cluster.separation = MinFloat(cluster.separation, m.points[j].Separation)
		}
	}
}

// keepBestClusters selects the clusters when there are too many. The best one
// of each direction comes first, so that the shape does not slip through a
// side.
func (c *meshCollision) keepBestClusters(capacity int) {
	if len(c.clusters) <= capacity {
		for i := range c.clusters {
			c.clusters[i].kept = true
		}
		return
	}

	count := 0
	keepDeepest := func(isCandidate func(*meshCluster) bool) {
		var best *meshCluster
		for i := range c.clusters {
			cluster := &c.clusters[i]
			if !cluster.kept && (best == nil || cluster.separation < best.separation) && isCandidate(cluster) {
				best = cluster
			}
		}
		if best != nil {
			best.kept = true
			count++
		}
	}
	if capacity >= 8 {
		for octant := range 8 {
			keepDeepest(func(cluster *meshCluster) bool {
				normal := InvRotateVector(c.transform.Q, cluster.normal)
				return normal.X > 0 == (octant&1 != 0) && normal.Y > 0 == (octant&2 != 0) && normal.Z > 0 == (octant&4 != 0)
			})
		}
	}
	for count < capacity {
		keepDeepest(func(*meshCluster) bool { return true })
	}
}

// collide returns at most capacity clusters, with at most four points each. The
// clusters are valid until the next call.
func (c *meshCollision) collide(caches []triangleCache, capacity int) []meshCluster {
	c.matrix = MakeMatrixFromQuat(c.transform.Q)
	c.collideTriangles(caches)
	if c.handleGhosts && c.shape.shapeType == HullShape {
		c.removeBuriedTriangles()
	}
	c.buildClusters()
	c.keepBestClusters(capacity)

	c.clusterPoints = c.clusterPoints[:0]
	count := 0
	for i := range c.clusters {
		cluster := c.clusters[i]
		if !cluster.kept {
			continue
		}
		start := len(c.clusterPoints)
		for j := range c.manifolds {
			if c.manifolds[j].cluster == i {
				c.clusterPoints = append(c.clusterPoints, c.manifolds[j].points...)
			}
		}
		cluster.points = c.reducePoints(c.clusterPoints[start:], cluster.triangleNormal)
		c.clusters[count] = cluster
		count++
	}
	return c.clusters[:count]
}

// writeManifold moves a cluster to the directions of the world. The offset is the
// position of the shape from the mesh.
func (cluster *meshCluster) writeManifold(m *Manifold, matrix *Mat3, offset Vec3) {
	*m = Manifold{Normal: MulMV(*matrix, cluster.normal), PointCount: len(cluster.points)}
	for i := range cluster.points {
		source := &cluster.points[i]
		anchor := MulMV(*matrix, source.Point)
		m.Points[i] = ManifoldPoint{
			AnchorA:         anchor.Add(offset),
			AnchorB:         anchor,
			Separation:      source.Separation - MeshRestOffset,
			FeatureId:       source.Pair.id(),
			TriangleIndex:   source.triangleIndex,
			TriangleFeature: source.feature,
			MeshFlags:       source.flags,
		}
	}
}

// updateMeshManifolds computes the manifolds of a mesh and a convex shape, and
// keeps the impulses of the points that stay. The anchors start at the origin
// of each body. It reports whether the shapes touch.
func (c *contact) updateMeshManifolds(
	shapeA *shape, xfA WorldTransform, shapeB *shape, xfB WorldTransform, isFast bool, scratch *meshScratch,
) bool {
	c.refreshTriangles(shapeA, xfA, shapeB.aabb, scratch)
	collision := meshCollision{
		meshScratch:  scratch,
		mesh:         shapeA.surface(),
		shape:        &shapeB.geometry,
		transform:    InvMulTransforms(xfB, xfA),
		speculative:  c.flags&enableSpeculativePoints != 0,
		handleGhosts: true,
		isFast:       isFast,
	}
	clusters := collision.collide(c.triangleCaches, maxManifolds)

	scratch.oldManifolds = append(scratch.oldManifolds[:0], c.manifolds...)
	old := scratch.oldManifolds
	c.resizeManifolds(len(clusters))
	matrixB := MakeMatrixFromQuat(xfB.Q)
	for i := range clusters {
		manifold := &c.manifolds[i]
		clusters[i].writeManifold(manifold, &matrixB, xfB.P.Sub(xfA.P))
		old = manifold.keepImpulses(old)
	}
	return len(clusters) > 0
}

// keepImpulses finds the old manifold with the closest normal, and takes its
// impulses. It returns the old manifolds that are left.
func (m *Manifold) keepImpulses(old []Manifold) []Manifold {
	bestIndex, bestCosine := nullIndex, float32(0.995)
	for i := range old {
		if cosine := old[i].Normal.Dot(m.Normal); cosine > bestCosine {
			bestIndex, bestCosine = i, cosine
		}
	}
	if bestIndex == nullIndex {
		return old
	}

	match := &old[bestIndex]
	m.FrictionImpulse = match.FrictionImpulse
	m.RollingImpulse = match.RollingImpulse
	m.TwistImpulse = match.TwistImpulse
	for i := range m.PointCount {
		p := &m.Points[i]
		for j := range match.PointCount {
			oldPoint := &match.Points[j]
			if p.FeatureId == oldPoint.FeatureId && p.TriangleIndex == oldPoint.TriangleIndex {
				p.NormalImpulse = oldPoint.NormalImpulse
				p.Persisted = true
				// Another new point must not match it.
				oldPoint.TriangleIndex = nullIndex
				break
			}
		}
	}
	if bestIndex == 0 {
		return old[1:]
	}
	return append(old[:bestIndex], old[bestIndex+1:]...)
}

// mixMeshMaterials averages the materials of the triangles under the points.
func (w *world) mixMeshMaterials(c *contact, shapeA *shape, xfA WorldTransform, shapeB *shape, xfB WorldTransform) {
	b := shapeB.firstMaterial()
	var friction, restitution, count float32
	var tangentVelocity Vec3
	for i := range c.manifolds {
		manifold := &c.manifolds[i]
		for j := range manifold.PointCount {
			a := shapeA.triangleMaterial(0, manifold.Points[j].TriangleIndex)
			friction += w.frictionCallback(a.Friction, a.UserMaterialId, b.Friction, b.UserMaterialId)
			restitution += w.restitutionCallback(a.Restitution, a.UserMaterialId, b.Restitution, b.UserMaterialId)
			tangentVelocity = tangentVelocity.Add(a.TangentVelocity)
			count++
		}
	}
	scale := 1 / count
	c.friction = float32(scale * friction)
	c.restitution = float32(scale * restitution)
	velocityA := RotateVector(xfA.Q, tangentVelocity.Mul(scale))
	c.tangentVelocity = velocityA.Sub(RotateVector(xfB.Q, b.TangentVelocity))

	// Only the round shape has rolling resistance here.
	radius := shapeB.radius()
	if shapeB.shapeType == HullShape {
		radius = shapeB.hull.innerRadius
	}
	c.rollingResistance = float32(b.RollingResistance * radius)
}

// collideMesh computes the manifolds of a mesh and a shape without a world.
func collideMesh(
	mesh *Mesh, s *geometry, transformBtoA Transform, enableSpeculative, handleGhosts bool, capacity int,
) []Manifold {
	bounds := s.computeFatAABB(transformBtoA, SpeculativeDistance)
	var caches []triangleCache
	QueryMesh(mesh, bounds, func(triangleIndex int, _ [3]Vec3) bool {
		caches = append(caches, triangleCache{triangleIndex: triangleIndex})
		return true
	})
	collision := meshCollision{
		meshScratch:  &meshScratch{},
		mesh:         mesh,
		shape:        s,
		transform:    InvertTransform(transformBtoA),
		speculative:  enableSpeculative,
		handleGhosts: handleGhosts,
	}
	var manifolds []Manifold
	matrixB := MakeMatrixFromQuat(transformBtoA.Q)
	for _, cluster := range collision.collide(caches, capacity) {
		var m Manifold
		cluster.writeManifold(&m, &matrixB, transformBtoA.P)
		manifolds = append(manifolds, m)
	}
	return manifolds
}

// CollideMeshAndHull computes the contact of a mesh and a hull, to test a mesh
// without a world. The transform takes the hull to the frame of the mesh. The
// anchors have the directions of that frame: anchor A starts at the origin of
// the mesh, and anchor B at the one of the hull.
//
// With enableSpeculative, shapes a little apart get points too: see
// [SpeculativeDistance]. With handleGhosts, the hull does not catch on the edges
// between two triangles. The world always does that.
func CollideMeshAndHull(mesh *Mesh, hull *HullData, transformBtoA Transform, enableSpeculative, handleGhosts bool) []Manifold {
	return collideMesh(mesh, &geometry{shapeType: HullShape, hull: hull}, transformBtoA, enableSpeculative, handleGhosts, maxManifolds)
}

// CollideMeshAndSphere works as [CollideMeshAndHull], for a sphere.
func CollideMeshAndSphere(mesh *Mesh, sphere *Sphere, transformBtoA Transform, enableSpeculative, handleGhosts bool) []Manifold {
	return collideMesh(mesh, &geometry{shapeType: SphereShape, sphere: *sphere}, transformBtoA, enableSpeculative, handleGhosts, maxManifolds)
}
