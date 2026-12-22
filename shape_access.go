package b3

import "slices"

// GetWorld returns the world of the shape.
func (id ShapeId) GetWorld() WorldId {
	w, _ := readShape(id)
	return w.makeWorldId()
}

// SetName replaces the name of the shape.
func (id ShapeId) SetName(name string) {
	w, s := readShape(id)
	w.record(opShapeSetName, &id, &name)
	s.name = name
}

// SetUserData replaces the user data of the shape.
func (id ShapeId) SetUserData(userData any) {
	_, s := readShape(id)
	s.userData = userData
}

// changeShape returns the world and the shape of an id, for a call that changes
// the shape.
func changeShape(id ShapeId) (*world, *shape) {
	w, s := readShape(id)
	return w.mustBeUnlocked(), s
}

func changeMaterials(id ShapeId) (*world, *shape) {
	w, s := changeShape(id)
	if s.shapeType == CompoundShape {
		panic("box3d: the materials of a compound cannot change")
	}
	return w, s
}

// SetDensity sets the density, in kilograms per cubic meter. Turn
// updateBodyMass off to change several shapes, and then call
// ApplyMassFromShapes once.
func (id ShapeId) SetDensity(density float32, updateBodyMass bool) {
	if !isValidNonNegative(density) {
		panic("box3d: SetDensity needs a density that is not negative")
	}
	w, s := changeShape(id)
	w.record(opShapeSetDensity, &id, &density, &updateBodyMass)
	if density == s.density {
		return
	}
	s.density = density
	if updateBodyMass {
		w.updateBodyMassData(&w.bodies[s.bodyId])
	}
}

// GetDensity returns the density of the shape.
func (id ShapeId) GetDensity() float32 {
	_, s := readShape(id)
	return s.density
}

// SetFriction sets the friction of the shape. The next step uses it, also for
// the contacts that exist.
func (id ShapeId) SetFriction(friction float32) {
	material := id.GetSurfaceMaterial()
	material.Friction = friction
	id.setSurfaceMaterial(&material).record(opShapeSetFriction, &id, &friction)
}

// GetFriction returns the friction of the shape.
func (id ShapeId) GetFriction() float32 { return id.GetSurfaceMaterial().Friction }

// SetRestitution sets how much the shape bounces. The next step uses it, also
// for the contacts that exist.
func (id ShapeId) SetRestitution(restitution float32) {
	material := id.GetSurfaceMaterial()
	material.Restitution = restitution
	id.setSurfaceMaterial(&material).record(opShapeSetRestitution, &id, &restitution)
}

// GetRestitution returns how much the shape bounces.
func (id ShapeId) GetRestitution() float32 { return id.GetSurfaceMaterial().Restitution }

// SetSurfaceMaterial replaces the material of the shape. The next step uses it,
// also for the contacts that exist. The materials of a compound do not change.
func (id ShapeId) SetSurfaceMaterial(material SurfaceMaterial) {
	id.setSurfaceMaterial(&material).record(opShapeSetSurfaceMaterial, &id, &material)
}

func (id ShapeId) setSurfaceMaterial(material *SurfaceMaterial) *world {
	if !isValidMaterial(material) {
		panic("box3d: the surface material has a value that is negative or not valid")
	}
	w, s := changeMaterials(id)
	*s.firstMaterial() = *material
	w.invalidateRecycling(s)
	return w
}

// GetSurfaceMaterial returns the material of the shape.
func (id ShapeId) GetSurfaceMaterial() SurfaceMaterial {
	_, s := readShape(id)
	return *s.firstMaterial()
}

// GetMeshMaterialCount returns the number of materials of the shape. It is one
// unless the [ShapeDef] had more, or the shape is a compound.
func (id ShapeId) GetMeshMaterialCount() int {
	_, s := readShape(id)
	return max(len(s.materials), 1)
}

// SetMeshMaterial replaces one of the materials of a mesh. The index is the one
// in [ShapeDef].Materials. The next step uses the material, also for the
// contacts that exist.
func (id ShapeId) SetMeshMaterial(material SurfaceMaterial, index int) {
	if !isValidMaterial(&material) {
		panic("box3d: the surface material has a value that is negative or not valid")
	}
	w, s := changeMaterials(id)
	*s.mustHaveMaterial(index) = material
	w.record(opShapeSetMeshMaterial, &id, &material, &index)
	w.invalidateRecycling(s)
}

// GetMeshSurfaceMaterial returns one of the materials of a mesh or a compound.
func (id ShapeId) GetMeshSurfaceMaterial(index int) SurfaceMaterial {
	_, s := readShape(id)
	return *s.mustHaveMaterial(index)
}

func (s *shape) mustHaveMaterial(index int) *SurfaceMaterial {
	if index < 0 || index >= max(len(s.materials), 1) {
		panic("box3d: the shape has no material with that index, see GetMeshMaterialCount")
	}
	return s.meshMaterial(index)
}

// resetProxy destroys the contacts of a shape, and puts it in its tree again.
func (w *world) resetProxy(s *shape) {
	b := &w.bodies[s.bodyId]
	w.destroyShapeContacts(b, s.id)
	transform := w.bodySim(b).transform
	if s.proxyKey == nullIndex {
		w.updateShapeAABBs(s, transform, b.bodyType)
		return
	}
	w.broadPhase.destroyShapeProxy(s)
	w.createShapeProxy(s, b.bodyType, transform, true)
}

// SetFilter changes which shapes this one collides with. With updateContacts,
// the next step finds its contacts again, which costs almost as much as a new
// shape. Without it, the contacts that exist stay. A sensor uses the new filter
// in the next step.
func (id ShapeId) SetFilter(filter Filter, updateContacts bool) {
	w, s := changeShape(id)
	w.record(opShapeSetFilter, &id, &filter, &updateContacts)
	if filter == s.filter {
		return
	}
	s.filter = filter
	if updateContacts {
		w.resetProxy(s)
	}
}

// GetFilter returns the filter of the shape.
func (id ShapeId) GetFilter() Filter {
	_, s := readShape(id)
	return s.filter
}

// EnableContactEvents turns the contact events of the shape on or off. Only the
// contacts that begin after this call use it. See
// [ShapeDef].EnableContactEvents.
func (id ShapeId) EnableContactEvents(enable bool) {
	w, s := changeShape(id)
	w.record(opShapeEnableContactEvents, &id, &enable)
	s.setFlag(enableContactEvents, enable)
}

// AreContactEventsEnabled reports whether the shape has contact events.
func (id ShapeId) AreContactEventsEnabled() bool {
	_, s := readShape(id)
	return s.flags&enableContactEvents != 0
}

// EnablePreSolveEvents turns the calls of the pre-solve callback on or off for
// this shape. See [WorldId.SetPreSolveCallback].
func (id ShapeId) EnablePreSolveEvents(enable bool) {
	w, s := changeShape(id)
	w.record(opShapeEnablePreSolveEvents, &id, &enable)
	s.setFlag(enablePreSolveEvents, enable)
}

// ArePreSolveEventsEnabled reports whether the shape calls the pre-solve
// callback.
func (id ShapeId) ArePreSolveEventsEnabled() bool {
	_, s := readShape(id)
	return s.flags&enablePreSolveEvents != 0
}

// EnableHitEvents turns the hit events of the shape on or off. See
// [ContactHitEvent].
func (id ShapeId) EnableHitEvents(enable bool) {
	w, s := changeShape(id)
	w.record(opShapeEnableHitEvents, &id, &enable)
	s.setFlag(enableHitEvents, enable)
	w.invalidateRecycling(s)
}

// AreHitEventsEnabled reports whether the shape has hit events.
func (id ShapeId) AreHitEventsEnabled() bool {
	_, s := readShape(id)
	return s.flags&enableHitEvents != 0
}

func (id ShapeId) mustHaveType(shapeType ShapeType, name string) *shape {
	_, s := readShape(id)
	if s.shapeType != shapeType {
		panic("box3d: " + name + " does not match the type of the shape, see GetType")
	}
	return s
}

// GetSphere returns the sphere of the shape. It panics for another type.
func (id ShapeId) GetSphere() Sphere { return id.mustHaveType(SphereShape, "GetSphere").sphere }

// GetCapsule returns the capsule of the shape. It panics for another type.
func (id ShapeId) GetCapsule() Capsule { return id.mustHaveType(CapsuleShape, "GetCapsule").capsule }

// GetHull returns the hull of the shape. It panics for another type.
func (id ShapeId) GetHull() *HullData { return id.mustHaveType(HullShape, "GetHull").hull }

// GetMesh returns the mesh of the shape, with its scale. It panics for another
// type.
func (id ShapeId) GetMesh() Mesh { return id.mustHaveType(MeshShape, "GetMesh").mesh }

// GetHeightField returns the height field of the shape. It panics for another
// type.
func (id ShapeId) GetHeightField() *HeightFieldData {
	return id.mustHaveType(HeightShape, "GetHeightField").heightField
}

// GetCompound returns the compound of the shape. It panics for another type.
func (id ShapeId) GetCompound() *CompoundData {
	return id.mustHaveType(CompoundShape, "GetCompound").compound
}

// setGeometry replaces the geometry of a shape.
func (w *world) setGeometry(s *shape, g geometry) {
	w.destroyUserShape(s)
	s.geometry = g
	s.localCentroid = s.centroid()
	s.aabbMargin = s.computeMargin()
	w.resetProxy(s)
}

// SetSphere turns the shape into a sphere. The bodies that touch it wake up. It
// does not change the mass of the body: call ApplyMassFromShapes for that.
func (id ShapeId) SetSphere(sphere *Sphere) {
	checkSphere(sphere, "SetSphere")
	w, s := changeShape(id)
	w.record(opShapeSetSphere, &id, sphere)
	w.setGeometry(s, geometry{shapeType: SphereShape, sphere: *sphere})
}

// SetCapsule turns the shape into a capsule. Its centers must be apart: use
// SetSphere for a capsule without a length. The bodies that touch it wake up. It
// does not change the mass of the body: call ApplyMassFromShapes for that.
func (id ShapeId) SetCapsule(capsule *Capsule) {
	checkCapsule(capsule, "SetCapsule")
	w, s := changeShape(id)
	w.record(opShapeSetCapsule, &id, capsule)
	w.setGeometry(s, geometry{shapeType: CapsuleShape, capsule: *capsule})
}

// SetHull turns the shape into a convex hull. An equal hull changes nothing. The
// bodies that touch it wake up. It does not change the mass of the body: call
// ApplyMassFromShapes for that.
func (id ShapeId) SetHull(hull *HullData) {
	if hull == nil || len(hull.points) == 0 {
		panic("box3d: SetHull needs a hull")
	}
	w, s := changeShape(id)
	if s.shapeType == HullShape && equalHulls(s.hull, hull) {
		return
	}
	if w.recording != nil {
		index := w.recording.geometryIndex(hull)
		w.record(opShapeSetHull, &id, &index)
	}
	w.setGeometry(s, geometry{shapeType: HullShape, hull: hull})
}

// SetMesh turns the shape into a mesh. See [CreateMeshShape]. The bodies that
// touch it wake up. It does not change the mass of the body: call
// ApplyMassFromShapes for that.
func (id ShapeId) SetMesh(mesh *MeshData, scale Vec3) {
	checkMesh(mesh, scale, "SetMesh")
	w, s := changeShape(id)
	if w.recording != nil {
		index := w.recording.geometryIndex(mesh)
		w.record(opShapeSetMesh, &id, &index, &scale)
	}
	w.setGeometry(s, geometry{shapeType: MeshShape, mesh: Mesh{Data: mesh, Scale: SafeScale(scale)}})
}

// equalHulls skips the faces and the planes, which follow from the rest.
func equalHulls(a, b *HullData) bool {
	return a == b || slices.Equal(a.points, b.points) && slices.Equal(a.edges, b.edges)
}

// GetContactData returns the contacts of the shape that touch. The shape can be
// the first or the second one of a contact. A sensor has none.
func (id ShapeId) GetContactData() []ContactData {
	w, s := readShape(id)
	return w.mustBeUnlocked().touchingContacts(&w.bodies[s.bodyId], s.id)
}

// ComputeMassData returns the mass of the shape, from its density.
func (id ShapeId) ComputeMassData() MassData {
	_, s := readShape(id)
	return s.computeMass()
}
