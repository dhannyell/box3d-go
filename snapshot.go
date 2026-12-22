package b3

// snapshot returns the whole state of the simulation. A world that restores it
// takes the same next steps, bit for bit. The hulls, the meshes and the other
// shared geometry go to the table.
//
// The snapshot does not hold what belongs to the application: the callbacks,
// the user data, the worker count and the events of the last step.
func (w *world) snapshot(geometries *geometryTable) []byte {
	c := codec{geometries: geometries}
	c.world(w)
	return c.data
}

// restore replaces the simulation state. The ids of the snapshot work again,
// and the user data is empty. After an error, the world can only be destroyed.
//
// The function finds data that is cut, but not every wrong index. A file needs
// a checksum of its own.
func (w *world) restore(image []byte, geometries *geometryTable) error {
	oldShapes := w.shapes
	w.clearEvents()
	c := codec{data: image, decoding: true, geometries: geometries}
	c.world(w)
	w.keepUserShapes(oldShapes)
	if c.failed || len(c.data) != 0 || !w.pairs.isValid() {
		return errDamagedData
	}
	return nil
}

func (w *world) clearEvents() {
	w.bodyMoveEvents = w.bodyMoveEvents[:0]
	w.sensorBeginEvents = w.sensorBeginEvents[:0]
	w.contactBeginEvents = w.contactBeginEvents[:0]
	w.contactHitEvents = w.contactHitEvents[:0]
	w.jointEvents = w.jointEvents[:0]
	for i := range w.contactEndEvents {
		w.contactEndEvents[i] = w.contactEndEvents[i][:0]
		w.sensorEndEvents[i] = w.sensorEndEvents[i][:0]
	}
}

// keepUserShapes gives the user shapes to the restored shapes, and destroys the
// others. A seek in a replay then keeps the meshes of the renderer. In a replay,
// the same slot with the same generation is the same shape, but a call can give
// it another geometry.
func (w *world) keepUserShapes(oldShapes []shape) {
	for i := range oldShapes {
		old := &oldShapes[i]
		if old.userShape == nil {
			continue
		}
		if i < len(w.shapes) && w.shapes[i].id == i && w.shapes[i].generation == old.generation &&
			w.shapes[i].geometry == old.geometry {
			w.shapes[i].userShape = old.userShape
		} else {
			w.destroyUserShape(old)
		}
	}
}

// isValid tells whether a search in the set ends.
func (s *pairSet) isValid() bool {
	size := len(s.items)
	used := 0
	for i := range s.items {
		if s.items[i].hash != 0 {
			used++
		}
	}
	return size >= 2 && size&(size-1) == 0 && used == s.count && 2*used <= size
}

func (c *codec) world(w *world) {
	c.vec3(&w.gravity)
	c.floats(
		&w.hitEventThreshold, &w.restitutionThreshold, &w.maxLinearSpeed, &w.isotropicInertiaTolerance,
		&w.contactSpeed, &w.contactHertz, &w.contactDampingRatio, &w.contactRecycleDistance, &w.invH, &w.invDt,
	)
	integers(c, &w.restitutionIterations, &w.splitIslandId)
	c.bools(&w.enableRestitutionPropagation, &w.enableSleep, &w.enableContinuous, &w.enableWarmStarting)
	integers(c,
		&w.maxCapacity.StaticShapeCount, &w.maxCapacity.DynamicShapeCount,
		&w.maxCapacity.StaticBodyCount, &w.maxCapacity.DynamicBodyCount, &w.maxCapacity.ContactCount,
	)

	for _, pool := range []*idPool{
		&w.bodyIdPool, &w.solverSetIdPool, &w.islandIdPool, &w.shapeIdPool, &w.contactIdPool, &w.jointIdPool,
	} {
		list(c, &pool.freeIds, integer[int])
		integer(c, &pool.nextIndex)
	}
	for i := range w.fixedSets {
		c.solverSet(&w.fixedSets[i])
	}
	list(c, &w.sleepingSets, (*codec).solverSet)
	list(c, &w.bodies, (*codec).body)
	list(c, &w.shapes, (*codec).shape)
	list(c, &w.fatAABBs, (*codec).aabb)
	list(c, &w.contacts, (*codec).contact)
	list(c, &w.joints, (*codec).joint)
	list(c, &w.sensors, (*codec).sensor)
	list(c, &w.islands, (*codec).island)
	for i := range w.broadPhase.trees {
		c.tree(&w.broadPhase.trees[i])
	}

	// The places in the set stay the same, though no result depends on them.
	list(c, &w.pairs.items, func(c *codec, item *pairItem) {
		integer(c, &item.key)
		integer(c, &item.hash)
	})
	integer(c, &w.pairs.count)

	for i := range w.constraintGraph {
		color := &w.constraintGraph[i]
		c.bitSet(&color.bodies)
		list(c, &color.contacts, integer[int])
		list(c, &color.meshContacts, integer[int])
		list(c, &color.joints, integer[int])
	}
}

func (c *codec) solverSet(s *solverSet) {
	list(c, &s.bodySims, (*codec).bodySim)
	list(c, &s.bodyStates, (*codec).bodyState)
	list(c, &s.contactIndices, integer[int])
	list(c, &s.joints, integer[int])
	list(c, &s.islandIds, integer[int])
	integer(c, &s.setIndex)
}

func (c *codec) body(b *body) {
	c.string(&b.name)
	integers(c,
		&b.setIndex, &b.localIndex, &b.headShapeId, &b.shapeCount, &b.headContactKey, &b.contactCount,
		&b.headJointKey, &b.jointCount, &b.islandId, &b.islandIndex, &b.id,
	)
	c.floats(&b.sleepThreshold, &b.sleepTime, &b.sleepVelocity, &b.safetyFactor, &b.mass)
	integer(c, &b.flags)
	integer(c, &b.bodyType)
	integer(c, &b.generation)
	if c.decoding {
		// The move events are gone.
		b.bodyMoveIndex = nullIndex
	}
}

func (c *codec) bodySim(s *bodySim) {
	c.transform(&s.transform)
	c.vec3s(&s.center, &s.maxExtent, &s.center0, &s.localCenter, &s.force, &s.torque)
	c.quat(&s.rotation0)
	c.floats(&s.minExtent, &s.invMass, &s.linearDamping, &s.angularDamping, &s.gravityScale)
	c.mat3(&s.inertia)
	c.mat3(&s.invInertiaLocal)
	c.mat3(&s.invInertiaWorld)
	integer(c, &s.flags)
	integer(c, &s.bodyId)
}

func (c *codec) bodyState(s *bodyState) {
	c.vec3s(&s.linearVelocity, &s.angularVelocity, &s.deltaPosition)
	c.quat(&s.deltaRotation)
	integer(c, &s.flags)
}

func (c *codec) shape(s *shape) {
	integers(c, &s.id, &s.bodyId, &s.prevShapeId, &s.nextShapeId, &s.proxyKey, &s.sensorIndex)
	c.floats(&s.density, &s.explosionScale, &s.aabbMargin)
	c.aabb(&s.aabb)
	c.vec3(&s.localCentroid)
	c.material(&s.material)
	list(c, &s.materials, (*codec).material)
	integers(c, &s.filter.CategoryBits, &s.filter.MaskBits)
	integer(c, &s.filter.GroupIndex)
	c.string(&s.name)
	integer(c, &s.generation)
	integer(c, &s.flags)
	c.geometry(&s.geometry)
}

func (c *codec) material(m *SurfaceMaterial) {
	c.floats(&m.Friction, &m.Restitution, &m.RollingResistance)
	c.vec3(&m.TangentVelocity)
	integer(c, &m.UserMaterialId)
	integer(c, &m.CustomColor)
}

func (c *codec) contact(v *contact) {
	integers(c, &v.setIndex, &v.colorIndex, &v.localIndex, &v.contactId, &v.islandId, &v.islandIndex)
	for i := range v.edges {
		integers(c, &v.edges[i].bodyId, &v.edges[i].prevKey, &v.edges[i].nextKey)
	}
	integers(c, &v.shapeIdA, &v.shapeIdB, &v.childIndex, &v.encodedBodySimA, &v.encodedBodySimB)
	integer(c, &v.flags)
	list(c, &v.manifolds, (*codec).manifold)
	c.quat(&v.cachedRotationA)
	c.quat(&v.cachedRotationB)
	c.transform(&v.cachedRelativePose)
	c.floats(&v.friction, &v.restitution, &v.rollingResistance)
	c.vec3(&v.tangentVelocity)
	c.simplexCache(&v.simplexCache)
	c.satCache(&v.satCache)
	list(c, &v.triangleCaches, func(c *codec, cache *triangleCache) {
		integer(c, &cache.triangleIndex)
		c.simplexCache(&cache.simplexCache)
		c.satCache(&cache.satCache)
	})
	c.aabb(&v.queryBounds)
	integer(c, &v.generation)
}

func (c *codec) manifold(m *Manifold) {
	for i := range m.Points {
		p := &m.Points[i]
		c.vec3s(&p.AnchorA, &p.AnchorB)
		c.floats(&p.Separation, &p.NormalImpulse, &p.TotalNormalImpulse, &p.NormalVelocity, &p.baseSeparation)
		integer(c, &p.FeatureId)
		integer(c, &p.TriangleIndex)
		c.bools(&p.Persisted)
		integer(c, &p.TriangleFeature)
		integer(c, &p.MeshFlags)
	}
	c.vec3s(&m.Normal, &m.FrictionImpulse, &m.RollingImpulse)
	c.float(&m.TwistImpulse)
	integer(c, &m.PointCount)
}

func (c *codec) simplexCache(s *SimplexCache) {
	c.float(&s.Metric)
	integer(c, &s.Count)
	for i := range s.IndexA {
		integers(c, &s.IndexA[i], &s.IndexB[i])
	}
}

func (c *codec) satCache(s *SATCache) {
	c.float(&s.Separation)
	integer(c, &s.Type)
	integers(c, &s.IndexA, &s.IndexB)
	c.bools(&s.Hit)
}

func (c *codec) sensor(s *sensor) {
	integer(c, &s.shapeId)
	for _, visitors := range []*[]visitor{&s.hits, &s.previous, &s.current} {
		list(c, visitors, func(c *codec, v *visitor) {
			integer(c, &v.shapeId)
			integer(c, &v.generation)
		})
	}
}

func (c *codec) island(v *island) {
	integers(c, &v.setIndex, &v.localIndex, &v.constraintRemoveCount)
	list(c, &v.bodies, integer[int])
	list(c, &v.contacts, func(c *codec, link *contactLink) { integers(c, &link.contactId, &link.bodyIdA, &link.bodyIdB) })
	list(c, &v.joints, func(c *codec, link *jointLink) { integers(c, &link.jointId, &link.bodyIdA, &link.bodyIdB) })
}

func (c *codec) tree(t *DynamicTree) {
	list(c, &t.nodes, func(c *codec, n *treeNode) {
		c.aabb(&n.aabb)
		integer(c, &n.flagIndex)
		integer(c, &n.heightOrShape)
	})
	list(c, &t.parents, integer[int32])
	list(c, &t.proxies, func(c *codec, p *treeProxy) {
		integers(c, &p.userData, &p.categoryBits)
		integers(c, &p.node, &p.next)
	})
	integers(c, &t.pairFreeList, &t.proxyFreeList)
	integer(c, &t.proxyCount)
	c.bools(&t.ordered)
}
