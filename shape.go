package b3

// maxShapes is the largest number of shapes in a world. A pair of shape ids
// must fit in one key.
const maxShapes = 1 << shapePower

// aabbMarginFraction is the padding of a shape box, as a fraction of the size
// of the shape. MaxAABBMargin caps it.
const aabbMarginFraction float32 = 0.125

type shapeFlags uint8

const (
	enableSensorEvents    shapeFlags = 0x01
	enableContactEvents   shapeFlags = 0x02
	enableCustomFiltering shapeFlags = 0x04
	enableHitEvents       shapeFlags = 0x08
	enablePreSolveEvents  shapeFlags = 0x10
	enableSpeculative     shapeFlags = 0x40
)

type shape struct {
	// id is nullIndex in a free slot.
	id          int
	bodyId      int
	prevShapeId int
	nextShapeId int

	// proxyKey is the proxy in the broad phase. It is nullIndex while the body
	// is disabled.
	proxyKey int

	// sensorIndex is nullIndex when the shape is not a sensor.
	sensorIndex int

	density        float32
	explosionScale float32
	aabbMargin     float32

	// aabb holds the shape with the speculative margin. It is empty while the
	// body is disabled.
	aabb          AABB
	localCentroid Vec3

	// material is the only material, unless materials holds one for each kind
	// of triangle.
	material  SurfaceMaterial
	materials []SurfaceMaterial

	filter   Filter
	userData any
	name     string

	// userShape comes from WorldDef.CreateDebugShape.
	userShape any

	// generation grows when the slot is used again, so that an old id stops
	// working.
	generation uint16
	flags      shapeFlags

	geometry
}

// geometry is the part that a shape and the child of a compound share.
type geometry struct {
	// shapeType selects one of the next fields. The data behind the pointers
	// does not change, so many shapes can share it.
	shapeType   ShapeType
	capsule     Capsule
	sphere      Sphere
	hull        *HullData
	mesh        Mesh
	heightField *HeightFieldData
	compound    *CompoundData
}

func (w *world) shapeFromId(id ShapeId) *shape {
	if !id.IsValid() {
		panic("box3d: the ShapeId is null or its shape was destroyed")
	}
	return &w.shapes[id.index1-1]
}

func (s *shape) setFlag(flag shapeFlags, on bool) {
	s.flags &^= flag
	if on {
		s.flags |= flag
	}
}

func (w *world) makeShapeId(s *shape) ShapeId {
	return ShapeId{index1: int32(s.id) + 1, world0: w.worldId, generation: s.generation}
}

func (g *geometry) computeMargin() float32 {
	var margin float32
	switch g.shapeType {
	case MeshShape, HeightShape, CompoundShape:
		return MaxAABBMargin
	case SphereShape:
		margin = g.sphere.Radius
	case CapsuleShape:
		margin = float32(0.5*g.capsule.Center2.Distance(g.capsule.Center1)) + g.capsule.Radius
	case HullShape:
		var maxExtentSqr float32
		for _, p := range g.hull.points {
			maxExtentSqr = MaxFloat(maxExtentSqr, p.DistanceSq(g.hull.center))
		}
		margin = sqrt(maxExtentSqr)
	}
	return MinFloat(MaxAABBMargin, float32(aabbMarginFraction*margin))
}

func (w *world) updateShapeAABBs(s *shape, transform WorldTransform, proxyType BodyType) {
	s.aabb = s.computeFatAABB(transform, SpeculativeDistance)

	// A static body moves rarely. The margin cannot be zero, because the time
	// of impact has a tolerance.
	margin := s.aabbMargin
	if proxyType == StaticBody {
		margin = SpeculativeDistance
	}
	w.fatAABBs[s.id] = AABBInflate(s.aabb, margin)
}

func isValidMaterial(m *SurfaceMaterial) bool {
	return isValidNonNegative(m.Friction) && isValidNonNegative(m.Restitution) &&
		isValidNonNegative(m.RollingResistance) && IsValidVec3(m.TangentVelocity)
}

func isValidSphere(sphere *Sphere) bool {
	return IsValidVec3(sphere.Center) && isValidNonNegative(sphere.Radius)
}

func isValidCapsule(capsule *Capsule) bool {
	return IsValidVec3(capsule.Center1) && IsValidVec3(capsule.Center2) && isValidNonNegative(capsule.Radius)
}

func checkSphere(sphere *Sphere, name string) {
	if !isValidSphere(sphere) {
		panic("box3d: " + name + " needs a valid sphere")
	}
}

func checkCapsule(capsule *Capsule, name string) {
	if !isValidCapsule(capsule) {
		panic("box3d: " + name + " needs a valid capsule")
	}
}

// capsuleGeometry makes a sphere from a capsule that is too short.
func capsuleGeometry(capsule *Capsule) geometry {
	if capsule.Center1.DistanceSq(capsule.Center2) <= LinearSlop*LinearSlop {
		sphere := Sphere{Center: Lerp(capsule.Center1, capsule.Center2, 0.5), Radius: capsule.Radius}
		return geometry{shapeType: SphereShape, sphere: sphere}
	}
	return geometry{shapeType: CapsuleShape, capsule: *capsule}
}

// createShape adds a shape to a body.
func createShape(bodyId BodyId, def *ShapeDef, g geometry) ShapeId {
	checkDef(def.internalValue)
	if !isValidNonNegative(def.Density) {
		panic("box3d: ShapeDef.Density is negative or not valid")
	}
	if !isValidMaterial(&def.BaseMaterial) {
		panic("box3d: ShapeDef.BaseMaterial is not valid")
	}
	w := getWorld(bodyId.world0).mustBeUnlocked()
	b := w.bodyFromId(bodyId)
	if len(w.shapes) == maxShapes && len(w.shapeIdPool.freeIds) == 0 {
		panic("box3d: the world has too many shapes")
	}

	shapeId := w.shapeIdPool.alloc()
	if shapeId == len(w.shapes) {
		w.shapes = append(w.shapes, shape{})
		w.fatAABBs = append(w.fatAABBs, AABB{})
	}
	s := &w.shapes[shapeId]
	*s = shape{geometry: g, generation: s.generation + 1}
	w.fatAABBs[shapeId] = AABB{}

	s.id = shapeId
	s.bodyId = b.id
	s.proxyKey = nullIndex
	s.sensorIndex = nullIndex
	s.density = def.Density
	s.explosionScale = def.ExplosionScale
	s.filter = def.Filter
	s.userData = def.UserData
	s.name = def.Name

	s.setFlag(enableSensorEvents, def.EnableSensorEvents)
	s.setFlag(enableContactEvents, def.EnableContactEvents)
	s.setFlag(enableCustomFiltering, def.EnableCustomFiltering)
	s.setFlag(enableHitEvents, def.EnableHitEvents)
	s.setFlag(enablePreSolveEvents, def.EnablePreSolveEvents)
	s.setFlag(enableSpeculative, def.EnableSpeculativeContact)

	s.localCentroid = s.centroid()
	s.aabbMargin = s.computeMargin()

	switch {
	case g.shapeType == CompoundShape:
		s.materials = append([]SurfaceMaterial(nil), g.compound.materials...)
	case len(def.Materials) == 0:
		s.material = def.BaseMaterial
	case len(def.Materials) == 1:
		s.material = def.Materials[0]
	default:
		s.materials = append([]SurfaceMaterial(nil), def.Materials...)
	}

	if b.setIndex != disabledSet {
		w.createShapeProxy(s, b.bodyType, w.bodySim(b).transform, def.InvokeContactCreation && g.shapeType != CompoundShape)
	}

	// Link the shape at the head of the list of the body.
	if b.headShapeId != nullIndex {
		w.shapes[b.headShapeId].prevShapeId = shapeId
	}
	s.prevShapeId = nullIndex
	s.nextShapeId = b.headShapeId
	b.headShapeId = shapeId
	b.shapeCount++

	if def.IsSensor {
		w.createSensor(s)
	}

	if def.UpdateBodyMass {
		w.updateBodyMassData(b)
	} else {
		b.flags |= dirtyMass
		w.syncBodyFlags(b)
	}
	return w.makeShapeId(s)
}

// CreateSphereShape adds a sphere to a body. Start the definition from
// [DefaultShapeDef]. The package keeps neither the definition nor the sphere.
func CreateSphereShape(bodyId BodyId, def *ShapeDef, sphere *Sphere) ShapeId {
	checkSphere(sphere, "CreateSphereShape")
	id := createShape(bodyId, def, geometry{shapeType: SphereShape, sphere: *sphere})
	getWorld(bodyId.world0).record(opCreateSphereShape, &bodyId, def, sphere, &id)
	return id
}

// CreateCapsuleShape adds a capsule to a body. A capsule shorter than
// [LinearSlop] becomes a sphere. Start the definition from [DefaultShapeDef].
func CreateCapsuleShape(bodyId BodyId, def *ShapeDef, capsule *Capsule) ShapeId {
	checkCapsule(capsule, "CreateCapsuleShape")
	id := createShape(bodyId, def, capsuleGeometry(capsule))
	getWorld(bodyId.world0).record(opCreateCapsuleShape, &bodyId, def, capsule, &id)
	return id
}

// CreateHullShape adds a convex hull to a body, for example one from
// [MakeBoxHull] or [CreateHull]. Many shapes can share one hull. Start the
// definition from [DefaultShapeDef].
func CreateHullShape(bodyId BodyId, def *ShapeDef, hull *HullData) ShapeId {
	if hull == nil || len(hull.points) == 0 {
		panic("box3d: CreateHullShape needs a hull")
	}
	id := createShape(bodyId, def, geometry{shapeType: HullShape, hull: hull})
	if w := getWorld(bodyId.world0); w.recording != nil {
		index := w.recording.geometryIndex(hull)
		w.record(opCreateHullShape, &bodyId, def, &index, &id)
	}
	return id
}

// CreateTransformedHullShape adds a copy of a hull to a body, scaled first and
// then moved. See [CloneAndTransformHull]. The error is [ErrDegenerateHull]
// when the result has no volume, and then the body does not change.
func CreateTransformedHullShape(bodyId BodyId, def *ShapeDef, hull *HullData, transform Transform, scale Vec3) (ShapeId, error) {
	if hull == nil || len(hull.points) == 0 {
		panic("box3d: CreateTransformedHullShape needs a hull")
	}
	if !IsValidTransform(transform) || !IsValidVec3(scale) {
		panic("box3d: CreateTransformedHullShape needs a valid transform and scale")
	}
	baked, err := CloneAndTransformHull(hull, transform, scale)
	if err != nil {
		return ShapeId{}, err
	}
	return CreateHullShape(bodyId, def, baked), nil
}

// freeShape removes the proxy and the sensor and gives the slot back. The slot
// keeps its generation and drops the references of the user.
func (w *world) freeShape(s *shape) {
	w.destroyUserShape(s)
	if s.sensorIndex != nullIndex {
		w.destroySensor(s)
	}
	w.broadPhase.destroyShapeProxy(s)
	w.shapeIdPool.free(s.id)
	*s = shape{id: nullIndex, generation: s.generation}
}

// DestroyShape removes a shape from its body. It wakes the bodies that touch
// the shape. Turn updateBodyMass off to remove several shapes, and then call
// ApplyMassFromShapes once.
func DestroyShape(shapeId ShapeId, updateBodyMass bool) {
	w := getWorld(shapeId.world0).mustBeUnlocked()
	s := w.shapeFromId(shapeId)
	w.record(opDestroyShape, &shapeId, &updateBodyMass)
	b := &w.bodies[s.bodyId]

	if s.prevShapeId != nullIndex {
		w.shapes[s.prevShapeId].nextShapeId = s.nextShapeId
	}
	if s.nextShapeId != nullIndex {
		w.shapes[s.nextShapeId].prevShapeId = s.prevShapeId
	}
	if b.headShapeId == s.id {
		b.headShapeId = s.nextShapeId
	}
	b.shapeCount--
	w.destroyShapeContacts(b, s.id)
	w.freeShape(s)

	if updateBodyMass {
		w.updateBodyMassData(b)
	}
}

// CreateMeshShape adds a triangle mesh to a body, for example the ground of a
// level. See [CreateMesh]. The scale can differ for each axis, and a negative
// one mirrors the mesh. A component close to zero becomes [MinScale]. Many
// shapes can share one mesh. Start the definition from [DefaultShapeDef].
//
// The triangles collide on one side only, and they have no volume. So a mesh
// has no mass, and two meshes do not collide. Use it on a static or a kinematic
// body.
//
// The Materials of the definition are for the material indices of the mesh. An
// index without a material takes the last one.
func CreateMeshShape(bodyId BodyId, def *ShapeDef, mesh *MeshData, scale Vec3) ShapeId {
	checkMesh(mesh, scale, "CreateMeshShape")
	id := createShape(bodyId, def, geometry{shapeType: MeshShape, mesh: Mesh{Data: mesh, Scale: SafeScale(scale)}})
	if w := getWorld(bodyId.world0); w.recording != nil {
		index := w.recording.geometryIndex(mesh)
		w.record(opCreateMeshShape, &bodyId, def, &index, &scale, &id)
	}
	return id
}

// CreateHeightFieldShape adds a terrain to a static body: see
// [CreateHeightField]. The first point of the terrain is at the origin of the
// body. It is a surface without a volume, and shapes collide on one side. Many
// shapes can share one height field. Start the definition from
// [DefaultShapeDef]. Its Materials are for the material indices of the height
// field. An index without a material takes the last one.
func CreateHeightFieldShape(bodyId BodyId, def *ShapeDef, heightField *HeightFieldData) ShapeId {
	if heightField == nil || len(heightField.heights) == 0 {
		panic("box3d: CreateHeightFieldShape needs a height field")
	}
	if _, b, _ := readBody(bodyId); b.bodyType != StaticBody {
		panic("box3d: CreateHeightFieldShape needs a static body")
	}
	id := createShape(bodyId, def, geometry{shapeType: HeightShape, heightField: heightField})
	if w := getWorld(bodyId.world0); w.recording != nil {
		index := w.recording.geometryIndex(heightField)
		w.record(opCreateHeightFieldShape, &bodyId, def, &index, &id)
	}
	return id
}

// CreateBakedCompoundShape adds a group of shapes to a static body as one shape:
// see [CreateCompound]. Many shapes can share one compound. Start the definition
// from [DefaultShapeDef]. The compound has its own materials, so the definition
// does not need any. It cannot be a sensor.
//
// A body that moves takes several shapes, and not a compound.
func CreateBakedCompoundShape(bodyId BodyId, def *ShapeDef, compound *CompoundData) ShapeId {
	if compound == nil || len(compound.children) == 0 {
		panic("box3d: CreateBakedCompoundShape needs a compound")
	}
	if def.IsSensor {
		panic("box3d: a compound cannot be a sensor")
	}
	if _, b, _ := readBody(bodyId); b.bodyType != StaticBody {
		panic("box3d: CreateBakedCompoundShape needs a static body")
	}
	id := createShape(bodyId, def, geometry{shapeType: CompoundShape, compound: compound})
	if w := getWorld(bodyId.world0); w.recording != nil {
		index := w.recording.geometryIndex(compound)
		w.record(opCreateCompoundShape, &bodyId, def, &index, &id)
	}
	return id
}

func checkMesh(mesh *MeshData, scale Vec3, name string) {
	if mesh == nil || len(mesh.triangles) == 0 {
		panic("box3d: " + name + " needs a mesh")
	}
	if !IsValidVec3(scale) {
		panic("box3d: " + name + " needs a valid scale")
	}
}

// triangleMaterialIndex returns the material index of a triangle. It is zero for
// a convex shape.
func (g *geometry) triangleMaterialIndex(triangleIndex int) int {
	switch g.shapeType {
	case MeshShape:
		return int(g.mesh.Data.materialIndices[triangleIndex])
	case HeightShape:
		return g.heightField.triangleMaterialIndex(triangleIndex)
	default:
		return 0
	}
}

// triangleMaterial returns the material of a triangle. The child index is only
// for a compound.
func (s *shape) triangleMaterial(childIndex, triangleIndex int) *SurfaceMaterial {
	if s.shapeType == CompoundShape {
		child := &s.compound.children[childIndex]
		return s.meshMaterial(child.materialIndex(child.triangleMaterialIndex(triangleIndex)))
	}
	return s.meshMaterial(s.triangleMaterialIndex(triangleIndex))
}

// hasTriangles reports whether a contact with the shape is one with triangles.
// The child index is only for a compound.
func (s *shape) hasTriangles(childIndex int) bool {
	if s.shapeType == CompoundShape {
		return s.compound.children[childIndex].shapeType == MeshShape
	}
	return !s.isConvex()
}

// meshMaterial returns a material by its index. An index that is too large
// takes the last one.
func (s *shape) meshMaterial(index int) *SurfaceMaterial {
	if len(s.materials) == 0 {
		return &s.material
	}
	return &s.materials[min(index, len(s.materials)-1)]
}

// firstMaterial is the only material of a convex shape.
func (s *shape) firstMaterial() *SurfaceMaterial {
	if len(s.materials) > 0 {
		return &s.materials[0]
	}
	return &s.material
}

// radius is zero for a hull.
func (g *geometry) radius() float32 {
	switch g.shapeType {
	case SphereShape:
		return g.sphere.Radius
	case CapsuleShape:
		return g.capsule.Radius
	default:
		return 0
	}
}

// rollingRadius is how round the shape is for the rolling resistance.
func (g *geometry) rollingRadius() float32 {
	if g.shapeType == HullShape {
		return float32(0.25 * g.hull.innerRadius)
	}
	return g.radius()
}

func (g *geometry) computeAABB(transform Transform) AABB {
	switch g.shapeType {
	case CapsuleShape:
		return ComputeCapsuleAABB(&g.capsule, transform)
	case HullShape:
		return ComputeHullAABB(g.hull, transform)
	case SphereShape:
		return ComputeSphereAABB(&g.sphere, transform)
	case MeshShape:
		return ComputeMeshAABB(&g.mesh, transform)
	case HeightShape:
		return ComputeHeightFieldAABB(g.heightField, transform)
	case CompoundShape:
		return ComputeCompoundAABB(g.compound, transform)
	default:
		return AABB{LowerBound: transform.P, UpperBound: transform.P}
	}
}

// computeSweptAABB returns a box around a convex shape at two poses.
func (g *geometry) computeSweptAABB(start, end Transform) AABB {
	switch g.shapeType {
	case CapsuleShape:
		return computeSweptCapsuleAABB(&g.capsule, start, end)
	case SphereShape:
		return computeSweptSphereAABB(&g.sphere, start, end)
	default:
		return computeSweptHullAABB(g.hull, start, end)
	}
}

// isConvex reports whether the distance functions can use the shape.
func (g *geometry) isConvex() bool {
	return g.shapeType == SphereShape || g.shapeType == CapsuleShape || g.shapeType == HullShape
}

func (g *geometry) computeFatAABB(transform WorldTransform, extra float32) AABB {
	return AABBInflate(g.computeAABB(transform), extra)
}

func (g *geometry) centroid() Vec3 {
	switch g.shapeType {
	case CapsuleShape:
		return Lerp(g.capsule.Center1, g.capsule.Center2, 0.5)
	case SphereShape:
		return g.sphere.Center
	case HullShape:
		return g.hull.center
	case MeshShape, HeightShape, CompoundShape:
		return AABBCenter(g.computeAABB(TransformIdentity()))
	default:
		return Vec3{}
	}
}

// proxy returns a convex shape for the distance functions. A sphere and a
// capsule keep their points in the buffer.
func (g *geometry) proxy(buffer *[2]Vec3) ShapeProxy {
	switch g.shapeType {
	case CapsuleShape:
		buffer[0], buffer[1] = g.capsule.Center1, g.capsule.Center2
		return ShapeProxy{Points: buffer[:], Radius: g.capsule.Radius}
	case SphereShape:
		buffer[0] = g.sphere.Center
		return ShapeProxy{Points: buffer[:1], Radius: g.sphere.Radius}
	default:
		return ShapeProxy{Points: g.hull.points}
	}
}

// localRay takes a ray to the frame of a transform.
func localRay(transform Transform, input *RayCastInput) RayCastInput {
	return RayCastInput{
		Origin:      InvTransformPoint(transform, input.Origin),
		Translation: InvRotateVector(transform.Q, input.Translation),
		MaxFraction: input.MaxFraction,
	}
}

// localMover takes a mover to the frame of a transform.
func localMover(transform Transform, mover *Capsule) Capsule {
	return Capsule{
		Center1: InvTransformPoint(transform, mover.Center1),
		Center2: InvTransformPoint(transform, mover.Center2),
		Radius:  mover.Radius,
	}
}

func (o *CastOutput) transform(transform Transform) {
	o.Point = TransformPoint(transform, o.Point)
	o.Normal = RotateVector(transform.Q, o.Normal)
}

func (r *PlaneResult) transform(transform Transform) {
	r.Plane.Normal = RotateVector(transform.Q, r.Plane.Normal)
	r.Point = TransformPoint(transform, r.Point)
}

// The queries of a geometry work in its own frame. They do not know compounds,
// because the child of a compound is never a compound.

func (g *geometry) rayCast(input *RayCastInput) CastOutput {
	switch g.shapeType {
	case CapsuleShape:
		return RayCastCapsule(&g.capsule, input)
	case SphereShape:
		return RayCastSphere(&g.sphere, input)
	case MeshShape:
		return RayCastMesh(&g.mesh, input)
	case HeightShape:
		return RayCastHeightField(g.heightField, input)
	default:
		return RayCastHull(g.hull, input)
	}
}

func (g *geometry) shapeCast(input *ShapeCastInput) CastOutput {
	switch g.shapeType {
	case MeshShape:
		return ShapeCastMesh(&g.mesh, input)
	case HeightShape:
		return ShapeCastHeightField(g.heightField, input)
	}
	var buffer [2]Vec3
	return g.proxy(&buffer).cast(input)
}

// overlaps reports whether the geometry at a pose overlaps a proxy.
func (g *geometry) overlaps(transform Transform, proxy *ShapeProxy) bool {
	switch g.shapeType {
	case MeshShape:
		return OverlapMesh(&g.mesh, transform, proxy)
	case HeightShape:
		return OverlapHeightField(g.heightField, transform, proxy)
	}
	var buffer [2]Vec3
	return g.proxy(&buffer).overlaps(transform, proxy)
}

// collideMover calls a function with each plane that keeps a mover out, until
// the function returns false. It returns that false, or true at the end. Only a
// mesh and a height field have more than one plane.
func (g *geometry) collideMover(mover *Capsule, callback func(PlaneResult) bool) bool {
	var result PlaneResult
	var ok bool
	switch g.shapeType {
	case MeshShape:
		return collideMoverAndMesh(&g.mesh, mover, callback)
	case HeightShape:
		return collideMoverAndHeightField(g.heightField, mover, callback)
	case CapsuleShape:
		result, ok = collideMoverAndCapsule(&g.capsule, mover)
	case SphereShape:
		result, ok = collideMoverAndSphere(&g.sphere, mover)
	default:
		result, ok = collideMoverAndHull(g.hull, mover)
	}
	return !ok || callback(result)
}

// rayCast casts a ray against the shape at a pose.
func (s *shape) rayCast(transform Transform, input *RayCastInput) CastOutput {
	local := localRay(transform, input)
	var output CastOutput
	if s.shapeType == CompoundShape {
		output = RayCastCompound(s.compound, &local)
	} else {
		output = s.geometry.rayCast(&local)
	}
	output.transform(transform)
	return output
}

// shapeCast casts a proxy against the shape at a pose.
func (s *shape) shapeCast(transform Transform, input *ShapeCastInput) CastOutput {
	var points [MaxHullVertices]Vec3
	for i, p := range input.Proxy.Points {
		points[i] = InvTransformPoint(transform, p)
	}
	local := *input
	local.Proxy.Points = points[:len(input.Proxy.Points)]
	local.Translation = InvRotateVector(transform.Q, input.Translation)

	var output CastOutput
	if s.shapeType == CompoundShape {
		output = ShapeCastCompound(s.compound, &local)
	} else {
		output = s.geometry.shapeCast(&local)
	}
	output.transform(transform)
	return output
}

// overlaps reports whether the shape at a pose overlaps a proxy.
func (s *shape) overlaps(transform Transform, proxy *ShapeProxy) bool {
	if s.shapeType == CompoundShape {
		return OverlapCompound(s.compound, transform, proxy)
	}
	return s.geometry.overlaps(transform, proxy)
}

// collideMover does the same as the one of geometry, for the shape at a pose.
// It limits the material index to the materials of the shape.
func (s *shape) collideMover(transform Transform, mover *Capsule, callback func(PlaneResult) bool) bool {
	local := localMover(transform, mover)
	last := max(len(s.materials), 1) - 1
	report := func(result PlaneResult) bool {
		result.transform(transform)
		result.MaterialIndex = min(result.MaterialIndex, last)
		return callback(result)
	}
	if s.shapeType == CompoundShape {
		return collideMoverAndCompound(s.compound, &local, report)
	}
	return s.geometry.collideMover(&local, report)
}

// projectedArea returns the area of the shadow of the shape along a local
// direction.
func (g *geometry) projectedArea(direction Vec3) float32 {
	switch g.shapeType {
	case CapsuleShape:
		radius := g.capsule.Radius
		axis := g.capsule.Center2.Sub(g.capsule.Center1)
		cylinder := float32(2 * radius * Cross(axis, direction).Len())
		return float32(Pi*radius*radius) + cylinder
	case SphereShape:
		return float32(Pi * g.sphere.Radius * g.sphere.Radius)
	case HullShape:
		return computeHullProjectedArea(g.hull, direction)
	default:
		return 0
	}
}

func (s *shape) computeMass() MassData {
	switch s.shapeType {
	case CapsuleShape:
		return ComputeCapsuleMass(&s.capsule, s.density)
	case HullShape:
		return ComputeHullMass(s.hull, s.density)
	case SphereShape:
		return ComputeSphereMass(&s.sphere, s.density)
	default:
		return MassData{}
	}
}

func (g *geometry) computeExtent(localCenter Vec3) shapeExtent {
	switch g.shapeType {
	case CapsuleShape:
		radius := g.capsule.Radius
		c1 := Abs(g.capsule.Center1.Sub(localCenter))
		c2 := Abs(g.capsule.Center2.Sub(localCenter))
		r := Vec3{X: radius, Y: radius, Z: radius}
		return shapeExtent{minExtent: radius, maxExtent: Max(c1, c2).Add(r)}
	case SphereShape:
		radius := g.sphere.Radius
		r := Vec3{X: radius, Y: radius, Z: radius}
		return shapeExtent{minExtent: radius, maxExtent: Abs(g.sphere.Center.Sub(localCenter)).Add(r)}
	case HullShape:
		return computeHullExtent(g.hull, localCenter)
	case MeshShape:
		// A kinematic mesh needs it to sleep.
		bounds := ComputeMeshAABB(&g.mesh, TransformIdentity())
		return shapeExtent{
			minExtent: MinFloat(bounds.LowerBound.Sub(localCenter).Len(), bounds.UpperBound.Sub(localCenter).Len()),
			maxExtent: Abs(farthestPointOnAABB(bounds, localCenter).Sub(localCenter)),
		}
	default:
		return shapeExtent{}
	}
}

// readShape returns the world and the shape of an id.
func readShape(id ShapeId) (*world, *shape) {
	w := getWorld(id.world0)
	return w, w.shapeFromId(id)
}

// GetType returns the kind of geometry of the shape.
func (id ShapeId) GetType() ShapeType {
	_, s := readShape(id)
	return s.shapeType
}

// GetBody returns the body of the shape.
func (id ShapeId) GetBody() BodyId {
	w, s := readShape(id)
	return w.makeBodyId(&w.bodies[s.bodyId])
}

// GetName returns the name of the shape. It is empty when there is none.
func (id ShapeId) GetName() string {
	_, s := readShape(id)
	return s.name
}

// GetUserData returns the user data of the shape.
func (id ShapeId) GetUserData() any {
	_, s := readShape(id)
	return s.userData
}

// GetAABB returns a world box around the shape, with a small margin. It is
// empty while the body is disabled.
func (id ShapeId) GetAABB() AABB {
	_, s := readShape(id)
	return s.aabb
}
