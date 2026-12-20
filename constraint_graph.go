package b3

// The constraint graph gives a color to each contact and to each joint. Two of
// them with one color never share a dynamic body, so workers can solve a color
// at the same time.
// See "High-Performance Physical Simulations on Next-Generation Architecture
// with Many Cores", http://web.eecs.umich.edu/~msmelyan/papers/physsim_onmanycore_itj.pdf
const (
	graphColorCount = 24

	// overflowIndex is the last color. It takes the constraints that fit in no
	// other one, because a body has very many of them.
	overflowIndex = graphColorCount - 1

	// dynamicColorCount leaves the last colors to the static bodies. The solver
	// handles them last, so fewer bodies get pushed through the ground.
	dynamicColorCount = graphColorCount - 4
)

type graphColor struct {
	// bodies holds the dynamic bodies of the color, by body id. The overflow
	// color does not use it.
	bodies bitSet

	// contacts holds the ids of the contacts that touch. The contacts of a mesh
	// are in meshContacts, because their number of manifolds differs. The
	// overflow color keeps both in contacts.
	contacts     []int
	meshContacts []int

	// meshOrder holds the same ids as meshContacts for one step. The contacts
	// with more manifolds come first.
	meshOrder []int

	// joints holds the ids of the awake joints.
	joints []int

	// constraints holds the contacts as the solver needs them, for one step.
	// The overflow color has world.overflowConstraints instead.
	constraints []contactConstraintW
}

// assignColor returns the color of a new constraint, and marks its bodies. A
// kinematic body shares a color as a static one does, because the solver never
// writes to it.
func (w *world) assignColor(bodyA, bodyB *body) int {
	if bodyA.bodyType == DynamicBody && bodyB.bodyType == DynamicBody {
		for i := range dynamicColorCount {
			bodies := &w.constraintGraph[i].bodies
			if !bodies.get(bodyA.id) && !bodies.get(bodyB.id) {
				bodies.set(bodyA.id)
				bodies.set(bodyB.id)
				return i
			}
		}
		return overflowIndex
	}

	bodyId := bodyA.id
	if bodyB.bodyType == DynamicBody {
		bodyId = bodyB.id
	}
	for i := overflowIndex - 1; i >= 1; i-- {
		bodies := &w.constraintGraph[i].bodies
		if !bodies.get(bodyId) {
			bodies.set(bodyId)
			return i
		}
	}
	return overflowIndex
}

// addContactToGraph adds an awake contact that touches. The contact must not be
// in the list of a set.
func (w *world) addContactToGraph(c *contact) {
	bodyA, bodyB := &w.bodies[c.edges[0].bodyId], &w.bodies[c.edges[1].bodyId]
	c.setIndex = awakeSet
	c.colorIndex = w.assignColor(bodyA, bodyB)
	contacts := w.constraintGraph[c.colorIndex].contactList(c)
	c.localIndex = len(*contacts)
	*contacts = append(*contacts, c.contactId)
}

// contactList returns the list that holds a contact of the color.
func (color *graphColor) contactList(c *contact) *[]int {
	if c.flags&simMeshContact != 0 && c.colorIndex != overflowIndex {
		return &color.meshContacts
	}
	return &color.contacts
}

func (w *world) removeContactFromGraph(c *contact) {
	color := w.leaveColor(c.colorIndex, c.edges[0].bodyId, c.edges[1].bodyId)
	contacts := color.contactList(c)
	var movedIndex int
	*contacts, movedIndex = removeSwap(*contacts, c.localIndex)
	if movedIndex != nullIndex {
		w.contacts[(*contacts)[c.localIndex]].localIndex = c.localIndex
	}
	c.colorIndex = nullIndex
}

// leaveColor frees the bodies of a constraint in a color.
func (w *world) leaveColor(colorIndex, bodyIdA, bodyIdB int) *graphColor {
	color := &w.constraintGraph[colorIndex]
	if colorIndex != overflowIndex {
		// A static body has no bit to clear.
		color.bodies.clear(bodyIdA)
		color.bodies.clear(bodyIdB)
	}
	return color
}

// addJointToGraph adds an awake joint. The joint must not be in the list of a
// set.
func (w *world) addJointToGraph(j *joint) {
	bodyA, bodyB := &w.bodies[j.edges[0].bodyId], &w.bodies[j.edges[1].bodyId]
	j.setIndex = awakeSet
	j.colorIndex = w.assignColor(bodyA, bodyB)
	color := &w.constraintGraph[j.colorIndex]
	j.localIndex = len(color.joints)
	color.joints = append(color.joints, j.jointId)
}

func (w *world) removeJointFromGraph(j *joint) {
	color := w.leaveColor(j.colorIndex, j.edges[0].bodyId, j.edges[1].bodyId)
	var movedIndex int
	color.joints, movedIndex = removeSwap(color.joints, j.localIndex)
	if movedIndex != nullIndex {
		w.joints[color.joints[j.localIndex]].localIndex = j.localIndex
	}
	j.colorIndex = nullIndex
}
