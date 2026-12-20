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

	shapeType      ShapeType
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

	// generation grows when the slot is used again, so that an old id stops
	// working.
	generation uint16
	flags      shapeFlags

	// shapeType selects one of these. A hull, the data of a mesh and a
	// height field do not change, so many shapes can share them.
	capsule     Capsule
	sphere      Sphere
	hull        *HullData
	mesh        Mesh
	heightField *HeightFieldData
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

func (s *shape) computeMargin() float32 {
	var margin float32
	switch s.shapeType {
	case MeshShape, HeightShape:
		return MaxAABBMargin
	case SphereShape:
		margin = s.sphere.Radius
	case CapsuleShape:
		margin = float32(0.5*s.capsule.Center2.Distance(s.capsule.Center1)) + s.capsule.Radius
	case HullShape:
		var maxExtentSqr float32
		for _, p := range s.hull.points {
			maxExtentSqr = MaxFloat(maxExtentSqr, p.DistanceSq(s.hull.center))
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

func checkSphere(sphere *Sphere, name string) {
	if !IsValidVec3(sphere.Center) || !isValidNonNegative(sphere.Radius) {
		panic("box3d: " + name + " needs a valid sphere")
	}
}

func checkCapsule(capsule *Capsule, name string) {
	if !IsValidVec3(capsule.Center1) || !IsValidVec3(capsule.Center2) || !isValidNonNegative(capsule.Radius) {
		panic("box3d: " + name + " needs a valid capsule")
	}
}

// createShape adds a shape to a body. The argument geometry holds only the
// type and the geometry.
func createShape(bodyId BodyId, def *ShapeDef, geometry shape) ShapeId {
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
	geometry.generation = s.generation + 1
	*s = geometry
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

	switch len(def.Materials) {
	case 0:
		s.material = def.BaseMaterial
	case 1:
		s.material = def.Materials[0]
	default:
		s.materials = append([]SurfaceMaterial(nil), def.Materials...)
	}

	if b.setIndex != disabledSet {
		w.createShapeProxy(s, b.bodyType, w.bodySim(b).transform, def.InvokeContactCreation)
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
	return createShape(bodyId, def, shape{shapeType: SphereShape, sphere: *sphere})
}

// CreateCapsuleShape adds a capsule to a body. A capsule shorter than
// [LinearSlop] becomes a sphere. Start the definition from [DefaultShapeDef].
func CreateCapsuleShape(bodyId BodyId, def *ShapeDef, capsule *Capsule) ShapeId {
	checkCapsule(capsule, "CreateCapsuleShape")
	if capsule.Center1.DistanceSq(capsule.Center2) <= LinearSlop*LinearSlop {
		sphere := Sphere{Center: Lerp(capsule.Center1, capsule.Center2, 0.5), Radius: capsule.Radius}
		return createShape(bodyId, def, shape{shapeType: SphereShape, sphere: sphere})
	}
	return createShape(bodyId, def, shape{shapeType: CapsuleShape, capsule: *capsule})
}

// CreateHullShape adds a convex hull to a body, for example one from
// [MakeBoxHull] or [CreateHull]. Many shapes can share one hull. Start the
// definition from [DefaultShapeDef].
func CreateHullShape(bodyId BodyId, def *ShapeDef, hull *HullData) ShapeId {
	if hull == nil || len(hull.points) == 0 {
		panic("box3d: CreateHullShape needs a hull")
	}
	return createShape(bodyId, def, shape{shapeType: HullShape, hull: hull})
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
	return createShape(bodyId, def, shape{shapeType: MeshShape, mesh: Mesh{Data: mesh, Scale: SafeScale(scale)}})
}

// CreateHeightFieldShape adds a terrain to a static body: see
// [CreateHeightField]. The first point of the terrain is at the origin of the
// body. It is a surface without a volume, and shapes collide on one side. Many shapes can share one height field. Start the definition from
// [DefaultShapeDef]. Its Materials are for the material indices of the height
// field. An index without a material takes the last one.
func CreateHeightFieldShape(bodyId BodyId, def *ShapeDef, heightField *HeightFieldData) ShapeId {
	if heightField == nil || len(heightField.heights) == 0 {
		panic("box3d: CreateHeightFieldShape needs a height field")
	}
	if _, b, _ := readBody(bodyId); b.bodyType != StaticBody {
		panic("box3d: CreateHeightFieldShape needs a static body")
	}
	return createShape(bodyId, def, shape{shapeType: HeightShape, heightField: heightField})
}

func checkMesh(mesh *MeshData, scale Vec3, name string) {
	if mesh == nil || len(mesh.triangles) == 0 {
		panic("box3d: " + name + " needs a mesh")
	}
	if !IsValidVec3(scale) {
		panic("box3d: " + name + " needs a valid scale")
	}
}

// triangleMaterial returns the material of a triangle of a mesh or a height
// field. A convex shape has no triangle and uses its first material.
func (s *shape) triangleMaterial(triangleIndex int) *SurfaceMaterial {
	switch s.shapeType {
	case MeshShape:
		if len(s.mesh.Data.materialIndices) > 0 {
			return s.meshMaterial(int(s.mesh.Data.materialIndices[triangleIndex]))
		}
	case HeightShape:
		return s.meshMaterial(s.heightField.triangleMaterialIndex(triangleIndex))
	}
	return s.firstMaterial()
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
func (s *shape) radius() float32 {
	switch s.shapeType {
	case SphereShape:
		return s.sphere.Radius
	case CapsuleShape:
		return s.capsule.Radius
	default:
		return 0
	}
}

// rollingRadius is how round the shape is for the rolling resistance.
func (s *shape) rollingRadius() float32 {
	if s.shapeType == HullShape {
		return float32(0.25 * s.hull.innerRadius)
	}
	return s.radius()
}

func (s *shape) computeAABB(transform Transform) AABB {
	switch s.shapeType {
	case CapsuleShape:
		return ComputeCapsuleAABB(&s.capsule, transform)
	case HullShape:
		return ComputeHullAABB(s.hull, transform)
	case SphereShape:
		return ComputeSphereAABB(&s.sphere, transform)
	case MeshShape:
		return ComputeMeshAABB(&s.mesh, transform)
	case HeightShape:
		return ComputeHeightFieldAABB(s.heightField, transform)
	default:
		return AABB{LowerBound: transform.P, UpperBound: transform.P}
	}
}

// computeSweptAABB returns a box around a convex shape at two poses.
func (s *shape) computeSweptAABB(start, end Transform) AABB {
	switch s.shapeType {
	case CapsuleShape:
		return computeSweptCapsuleAABB(&s.capsule, start, end)
	case SphereShape:
		return computeSweptSphereAABB(&s.sphere, start, end)
	default:
		return computeSweptHullAABB(s.hull, start, end)
	}
}

// isConvex reports whether the distance functions can use the shape.
func (s *shape) isConvex() bool {
	return s.shapeType == SphereShape || s.shapeType == CapsuleShape || s.shapeType == HullShape
}

func (s *shape) computeFatAABB(transform WorldTransform, extra float32) AABB {
	return AABBInflate(s.computeAABB(transform), extra)
}

func (s *shape) centroid() Vec3 {
	switch s.shapeType {
	case CapsuleShape:
		return Lerp(s.capsule.Center1, s.capsule.Center2, 0.5)
	case SphereShape:
		return s.sphere.Center
	case HullShape:
		return s.hull.center
	case MeshShape:
		return AABBCenter(ComputeMeshAABB(&s.mesh, TransformIdentity()))
	case HeightShape:
		return AABBCenter(ComputeHeightFieldAABB(s.heightField, TransformIdentity()))
	default:
		return Vec3{}
	}
}

// proxy returns a convex shape for the distance functions. A sphere and a
// capsule keep their points in the buffer.
func (s *shape) proxy(buffer *[2]Vec3) ShapeProxy {
	switch s.shapeType {
	case CapsuleShape:
		buffer[0], buffer[1] = s.capsule.Center1, s.capsule.Center2
		return ShapeProxy{Points: buffer[:], Radius: s.capsule.Radius}
	case SphereShape:
		buffer[0] = s.sphere.Center
		return ShapeProxy{Points: buffer[:1], Radius: s.sphere.Radius}
	default:
		return ShapeProxy{Points: s.hull.points}
	}
}

// rayCast casts a ray against the shape at a pose.
func (s *shape) rayCast(transform Transform, input *RayCastInput) CastOutput {
	local := RayCastInput{
		Origin:      InvTransformPoint(transform, input.Origin),
		Translation: InvRotateVector(transform.Q, input.Translation),
		MaxFraction: input.MaxFraction,
	}
	var output CastOutput
	switch s.shapeType {
	case CapsuleShape:
		output = RayCastCapsule(&s.capsule, &local)
	case SphereShape:
		output = RayCastSphere(&s.sphere, &local)
	case MeshShape:
		output = RayCastMesh(&s.mesh, &local)
	case HeightShape:
		output = RayCastHeightField(s.heightField, &local)
	default:
		output = RayCastHull(s.hull, &local)
	}
	output.Point = TransformPoint(transform, output.Point)
	output.Normal = RotateVector(transform.Q, output.Normal)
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
	switch s.shapeType {
	case MeshShape:
		output = ShapeCastMesh(&s.mesh, &local)
	case HeightShape:
		output = ShapeCastHeightField(s.heightField, &local)
	default:
		var buffer [2]Vec3
		output = s.proxy(&buffer).cast(&local)
	}
	output.Point = TransformPoint(transform, output.Point)
	output.Normal = RotateVector(transform.Q, output.Normal)
	return output
}

// overlaps reports whether the shape at a pose overlaps a proxy.
func (s *shape) overlaps(transform Transform, proxy *ShapeProxy) bool {
	switch s.shapeType {
	case MeshShape:
		return OverlapMesh(&s.mesh, transform, proxy)
	case HeightShape:
		return OverlapHeightField(s.heightField, transform, proxy)
	}
	var buffer [2]Vec3
	return s.proxy(&buffer).overlaps(transform, proxy)
}

// collideMover calls a function with each plane that keeps a mover out of the
// shape at a pose, until the function returns false. It returns that false, or
// true at the end. Only a mesh and a height field have more than one plane.
func (s *shape) collideMover(transform Transform, mover *Capsule, callback func(PlaneResult) bool) bool {
	local := Capsule{
		Center1: InvTransformPoint(transform, mover.Center1),
		Center2: InvTransformPoint(transform, mover.Center2),
		Radius:  mover.Radius,
	}
	report := func(result PlaneResult) bool {
		result.Plane.Normal = RotateVector(transform.Q, result.Plane.Normal)
		result.Point = TransformPoint(transform, result.Point)
		return callback(result)
	}
	reportTriangle := func(result PlaneResult) bool {
		result.MaterialIndex = min(result.MaterialIndex, max(len(s.materials), 1)-1)
		return report(result)
	}
	var result PlaneResult
	var ok bool
	switch s.shapeType {
	case MeshShape:
		return collideMoverAndMesh(&s.mesh, &local, reportTriangle)
	case HeightShape:
		return collideMoverAndHeightField(s.heightField, &local, reportTriangle)
	case CapsuleShape:
		result, ok = collideMoverAndCapsule(&s.capsule, &local)
	case SphereShape:
		result, ok = collideMoverAndSphere(&s.sphere, &local)
	default:
		result, ok = collideMoverAndHull(s.hull, &local)
	}
	return !ok || report(result)
}

// projectedArea returns the area of the shadow of the shape along a local
// direction.
func (s *shape) projectedArea(direction Vec3) float32 {
	switch s.shapeType {
	case CapsuleShape:
		radius := s.capsule.Radius
		axis := s.capsule.Center2.Sub(s.capsule.Center1)
		cylinder := float32(2 * radius * Cross(axis, direction).Len())
		return float32(Pi*radius*radius) + cylinder
	case SphereShape:
		return float32(Pi * s.sphere.Radius * s.sphere.Radius)
	case HullShape:
		return computeHullProjectedArea(s.hull, direction)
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

func (s *shape) computeExtent(localCenter Vec3) shapeExtent {
	switch s.shapeType {
	case CapsuleShape:
		radius := s.capsule.Radius
		c1 := Abs(s.capsule.Center1.Sub(localCenter))
		c2 := Abs(s.capsule.Center2.Sub(localCenter))
		r := Vec3{X: radius, Y: radius, Z: radius}
		return shapeExtent{minExtent: radius, maxExtent: Max(c1, c2).Add(r)}
	case SphereShape:
		radius := s.sphere.Radius
		r := Vec3{X: radius, Y: radius, Z: radius}
		return shapeExtent{minExtent: radius, maxExtent: Abs(s.sphere.Center.Sub(localCenter)).Add(r)}
	case HullShape:
		return computeHullExtent(s.hull, localCenter)
	case MeshShape:
		// A kinematic mesh needs it to sleep.
		bounds := ComputeMeshAABB(&s.mesh, TransformIdentity())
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
