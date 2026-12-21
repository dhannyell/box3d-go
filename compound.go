package b3

import (
	"errors"
	"fmt"
)

// maxChildShapes is the limit of a compound. A child index must fit in the low
// bits of a pair key.
const maxChildShapes = 1 << childPower

// ErrInvalidCompound reports a [CompoundDef] that cannot become a compound: no
// child at all, or a child with a shape, a transform or a material that is not
// valid.
var ErrInvalidCompound = errors.New("box3d: the compound is not valid")

// CompoundSphereDef is a sphere of a [CompoundDef].
type CompoundSphereDef struct {
	Sphere   Sphere
	Material SurfaceMaterial
}

// CompoundCapsuleDef is a capsule of a [CompoundDef].
type CompoundCapsuleDef struct {
	Capsule  Capsule
	Material SurfaceMaterial
}

// CompoundHullDef is a convex hull of a [CompoundDef]. Many of them can share
// one hull.
type CompoundHullDef struct {
	Hull *HullData

	// Transform takes the hull to the frame of the compound. Start from
	// [TransformIdentity], because a zero rotation is not valid.
	Transform Transform

	Material SurfaceMaterial
}

// CompoundMeshDef is a triangle mesh of a [CompoundDef]. Many of them can share
// one mesh.
type CompoundMeshDef struct {
	Mesh *MeshData

	// Transform takes the mesh to the frame of the compound, after the scale.
	// Start from [TransformIdentity], because a zero rotation is not valid.
	Transform Transform

	// Scale works as the one of [CreateMeshShape].
	Scale Vec3

	// Materials has at least one material. They are for the material indices of
	// the mesh. An index without a material takes the last one.
	Materials []SurfaceMaterial
}

// CompoundDef describes a group of shapes for [CreateCompound]. Start each
// material from [DefaultSurfaceMaterial]. The children get their indices in the
// order of these fields: first the capsules, then the hulls, the meshes and the
// spheres.
type CompoundDef struct {
	Capsules []CompoundCapsuleDef
	Hulls    []CompoundHullDef
	Meshes   []CompoundMeshDef
	Spheres  []CompoundSphereDef
}

// CompoundData is an immutable group of shapes with its own search tree. Many
// shapes can share one.
type CompoundData struct {
	// tree holds the box of each child. The user data is the child index.
	tree      DynamicTree
	children  []compoundChild
	materials []SurfaceMaterial
}

type compoundChild struct {
	geometry
	transform Transform

	// The materials of the child are a part of the ones of the compound.
	firstMaterial int
	materialCount int
}

// materialIndex returns the place in the materials of the compound.
func (c *compoundChild) materialIndex(index int) int {
	return c.firstMaterial + max(min(index, c.materialCount-1), 0)
}

// ChildShape is one of the shapes of a [CompoundData].
type ChildShape struct {
	// Type selects one of the next fields.
	Type    ShapeType
	Capsule Capsule
	Hull    *HullData
	Mesh    Mesh
	Sphere  Sphere

	// Transform takes the child to the frame of the compound.
	Transform Transform

	// Materials is a copy. It has one material, unless the child is a mesh.
	Materials []SurfaceMaterial
}

// CreateCompound makes one shape of many, for example a level with thousands of
// parts. For the world it is a single static shape, so it costs less than one
// shape for each part. See [CreateBakedCompoundShape].
//
// A body that moves does not need it: call [CreateSphereShape] and the others
// several times with one body.
//
// The compound copies the definition, but it keeps the hulls and the meshes,
// which do not change. The error is [ErrInvalidCompound].
func CreateCompound(def *CompoundDef) (*CompoundData, error) {
	count := len(def.Capsules) + len(def.Hulls) + len(def.Meshes) + len(def.Spheres)
	if count == 0 || count >= maxChildShapes {
		return nil, fmt.Errorf("%w: it has %d children, and the limit is %d", ErrInvalidCompound, count, maxChildShapes-1)
	}
	c := &CompoundData{tree: makeDynamicTree(count), children: make([]compoundChild, 0, count)}
	for i := range def.Capsules {
		child := &def.Capsules[i]
		if !isValidCapsule(&child.Capsule) {
			return nil, fmt.Errorf("%w: capsule %d", ErrInvalidCompound, i)
		}
		if err := c.add(capsuleGeometry(&child.Capsule), TransformIdentity(), child.Material); err != nil {
			return nil, err
		}
	}
	for i := range def.Hulls {
		child := &def.Hulls[i]
		if child.Hull == nil || len(child.Hull.points) == 0 {
			return nil, fmt.Errorf("%w: hull %d is empty", ErrInvalidCompound, i)
		}
		if err := c.add(geometry{shapeType: HullShape, hull: child.Hull}, child.Transform, child.Material); err != nil {
			return nil, err
		}
	}
	for i := range def.Meshes {
		child := &def.Meshes[i]
		if child.Mesh == nil || len(child.Mesh.triangles) == 0 || !IsValidVec3(child.Scale) {
			return nil, fmt.Errorf("%w: mesh %d is empty or has a scale that is not valid", ErrInvalidCompound, i)
		}
		mesh := Mesh{Data: child.Mesh, Scale: SafeScale(child.Scale)}
		if err := c.add(geometry{shapeType: MeshShape, mesh: mesh}, child.Transform, child.Materials...); err != nil {
			return nil, err
		}
	}
	for i := range def.Spheres {
		child := &def.Spheres[i]
		if !isValidSphere(&child.Sphere) {
			return nil, fmt.Errorf("%w: sphere %d", ErrInvalidCompound, i)
		}
		if err := c.add(geometry{shapeType: SphereShape, sphere: child.Sphere}, TransformIdentity(), child.Material); err != nil {
			return nil, err
		}
	}
	c.tree.Rebuild(true)
	return c, nil
}

// add appends a child whose geometry is valid.
func (c *CompoundData) add(g geometry, transform Transform, materials ...SurfaceMaterial) error {
	index := len(c.children)
	if !IsValidTransform(transform) {
		return fmt.Errorf("%w: the transform of child %d, see TransformIdentity", ErrInvalidCompound, index)
	}
	if len(materials) == 0 {
		return fmt.Errorf("%w: child %d has no material", ErrInvalidCompound, index)
	}
	for i := range materials {
		if !isValidMaterial(&materials[i]) {
			return fmt.Errorf("%w: material %d of child %d", ErrInvalidCompound, i, index)
		}
	}
	box := g.computeAABB(transform)
	if !IsValidAABB(box) {
		return fmt.Errorf("%w: child %d is too large", ErrInvalidCompound, index)
	}
	c.tree.CreateProxy(box, DefaultCategoryBits, uint64(index))
	c.children = append(c.children, compoundChild{
		geometry:      g,
		transform:     transform,
		firstMaterial: len(c.materials),
		materialCount: len(materials),
	})
	c.materials = append(c.materials, materials...)
	return nil
}

// AABB returns the box around the compound.
func (c *CompoundData) AABB() AABB { return c.tree.GetRootBounds() }

// ChildCount returns the number of children.
func (c *CompoundData) ChildCount() int { return len(c.children) }

// Child returns a child by its index, for example the ChildIndex of a
// [CastHit].
func (c *CompoundData) Child(index int) ChildShape {
	if index < 0 || len(c.children) <= index {
		panic("box3d: the compound has no child with that index, see ChildCount")
	}
	child := &c.children[index]
	first := child.firstMaterial
	return ChildShape{
		Type:      child.shapeType,
		Capsule:   child.capsule,
		Hull:      child.hull,
		Mesh:      child.mesh,
		Sphere:    child.sphere,
		Transform: child.transform,
		Materials: append([]SurfaceMaterial(nil), c.materials[first:first+child.materialCount]...),
	}
}

// ComputeCompoundAABB returns the box around a compound at a pose.
func ComputeCompoundAABB(compound *CompoundData, transform Transform) AABB {
	return AABBTransform(transform, compound.AABB())
}

// QueryCompound calls a function with the index of each child whose box
// overlaps a box, in the frame of the compound. The function returns false to
// stop. See [CompoundData.Child].
func QueryCompound(compound *CompoundData, bounds AABB, callback func(childIndex int) bool) {
	compound.tree.Query(bounds, DefaultMaskBits, false, func(_ int, childIndex uint64) bool {
		return callback(int(childIndex))
	})
}

// OverlapCompound reports whether a compound at a pose overlaps a proxy.
func OverlapCompound(compound *CompoundData, transform Transform, proxy *ShapeProxy) bool {
	proxy.mustBeValid()
	var buffer [MaxHullVertices]Vec3
	local := proxy.inverseTransform(transform, &buffer)
	found := false
	compound.tree.Query(MakeAABB(local.Points, local.Radius), DefaultMaskBits, false, func(_ int, childIndex uint64) bool {
		child := &compound.children[childIndex]
		found = child.overlaps(child.transform, &local)
		return !found
	})
	return found
}

// keepHit stores the hit of a child, and returns the new end of the cast.
func (c *compoundChild) keepHit(best *CastOutput, output *CastOutput, childIndex uint64, maxFraction float32) float32 {
	if !output.Hit {
		return maxFraction
	}
	*best = *output
	best.transform(c.transform)
	best.ChildIndex = int(childIndex)
	best.MaterialIndex = c.materialIndex(output.MaterialIndex)
	return output.Fraction
}

// RayCastCompound casts a ray against the children, in the frame of the
// compound.
func RayCastCompound(compound *CompoundData, input *RayCastInput) CastOutput {
	var best CastOutput
	compound.tree.RayCast(input, DefaultMaskBits, false, func(input RayCastInput, _ int, childIndex uint64) float32 {
		child := &compound.children[childIndex]
		local := localRay(child.transform, &input)
		output := child.rayCast(&local)
		return child.keepHit(&best, &output, childIndex, input.MaxFraction)
	})
	return best
}

// ShapeCastCompound casts a shape against the children, in the frame of the
// compound.
func ShapeCastCompound(compound *CompoundData, input *ShapeCastInput) CastOutput {
	input.Proxy.mustBeValid()
	var best CastOutput
	box := BoxCastInput{
		Box:         MakeAABB(input.Proxy.Points, input.Proxy.Radius),
		Translation: input.Translation,
		MaxFraction: input.MaxFraction,
	}
	compound.tree.BoxCast(&box, DefaultMaskBits, false, func(box BoxCastInput, _ int, childIndex uint64) float32 {
		child := &compound.children[childIndex]
		var buffer [MaxHullVertices]Vec3
		local := ShapeCastInput{
			Proxy:       input.Proxy.inverseTransform(child.transform, &buffer),
			Translation: InvRotateVector(child.transform.Q, input.Translation),
			MaxFraction: box.MaxFraction,
			CanEncroach: input.CanEncroach,
		}
		output := child.shapeCast(&local)
		return child.keepHit(&best, &output, childIndex, box.MaxFraction)
	})
	return best
}

// collideMoverAndCompound works as collideMover of one shape.
func collideMoverAndCompound(compound *CompoundData, mover *Capsule, callback func(PlaneResult) bool) bool {
	complete := true
	compound.tree.Query(mover.aabb(), DefaultMaskBits, false, func(_ int, childIndex uint64) bool {
		child := &compound.children[childIndex]
		local := localMover(child.transform, mover)
		complete = child.collideMover(&local, func(result PlaneResult) bool {
			result.transform(child.transform)
			result.ChildIndex = int(childIndex)
			result.MaterialIndex = child.materialIndex(result.MaterialIndex)
			return callback(result)
		})
		return complete
	})
	return complete
}

// timeOfImpact finds when a fast convex shape first hits a child. The compound
// does not move. Without a hit, the fraction is zero.
func (c *CompoundData) timeOfImpact(input *TOIInput, fast *shape, swept AABB) TOIOutput {
	pose := Transform{P: input.SweepA.C1, Q: input.SweepA.Q1}
	bounds := AABBTransform(InvertTransform(pose), swept)
	coreRadius := MaxFloat(float32(0.75*fast.minExtent()), SpeculativeDistance)

	var best TOIOutput
	fraction := input.MaxFraction
	c.tree.Query(bounds, DefaultMaskBits, false, func(_ int, childIndex uint64) bool {
		child := &c.children[childIndex]
		childPose := MulTransforms(pose, child.transform)
		childInput := *input
		childInput.SweepA = Sweep{C1: childPose.P, C2: childPose.P, Q1: childPose.Q, Q2: childPose.Q}
		childInput.MaxFraction = fraction

		var output TOIOutput
		if child.shapeType == MeshShape {
			childBounds := AABBTransform(InvertTransform(child.transform), bounds)
			output = child.trianglesTimeOfImpact(childInput, fast, childPose, childBounds, coreRadius, false)
		} else {
			var points [2]Vec3
			childInput.ProxyA = child.proxy(&points)
			output = TimeOfImpact(&childInput)
		}
		if 0 < output.Fraction && output.Fraction < fraction {
			best, fraction = output, output.Fraction
		}
		return true
	})
	return best
}

// updateCompoundContact does the part of updateContact for the child of a
// compound. The anchors end up relative to the origin of each body.
func (w *world) updateCompoundContact(c *contact, shapeA *shape, xfA WorldTransform, shapeB *shape, xfB WorldTransform, fast bool, scratch *meshScratch) bool {
	source := &shapeA.compound.children[c.childIndex]

	// The child looks like a shape with the flags and the id of the compound.
	child := &scratch.child
	*child = *shapeA
	child.geometry = source.geometry
	child.materials = shapeA.materials[source.firstMaterial : source.firstMaterial+source.materialCount]
	xfChild := xfA
	if source.shapeType == HullShape || source.shapeType == MeshShape {
		xfChild = MulTransforms(xfA, source.transform)
	}

	touching := false
	if source.shapeType == MeshShape {
		touching = w.updateMeshContact(c, child, xfChild, shapeB, xfB, fast, scratch)
	} else {
		touching = w.updateConvexContact(c, child, xfChild, shapeB, xfB, scratch)
	}

	offset := RotateVector(xfA.Q, source.transform.P)
	for i := range c.manifolds {
		manifold := &c.manifolds[i]
		for j := range manifold.PointCount {
			manifold.Points[j].AnchorA = manifold.Points[j].AnchorA.Add(offset)
		}
	}
	return touching
}
