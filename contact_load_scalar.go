//go:build !(box3d_simd && goexperiment.simd && go1.27 && amd64)

package b3

// This file moves the data between the structs of the world and the lanes. The
// SIMD form in contact_load_simd.go loads whole vectors.

func gatherBodies(states []bodyState, indices *[laneCount]int, out *bodyStateW) {
	var lanes [laneCount]*bodyState
	selectStates(states, indices, &lanes)
	out.gatherVelocities(&lanes)
	out.gatherMotion(&lanes)
}

// gatherVelocities loads only the velocities, for the stages that do not need
// the motion of the sub-step.
func gatherVelocities(states []bodyState, indices *[laneCount]int, out *bodyStateW) {
	var lanes [laneCount]*bodyState
	selectStates(states, indices, &lanes)
	out.gatherVelocities(&lanes)
}

func selectStates(states []bodyState, indices *[laneCount]int, lanes *[laneCount]*bodyState) {
	for i, index := range indices {
		lanes[i] = &identityState
		if index != nullIndex {
			lanes[i] = &states[index]
		}
	}
}

func (r *bodyStateW) gatherVelocities(s *[laneCount]*bodyState) {
	a, b, c, d := s[0], s[1], s[2], s[3]
	r.v.gather(&a.linearVelocity, &b.linearVelocity, &c.linearVelocity, &d.linearVelocity)
	r.w.gather(&a.angularVelocity, &b.angularVelocity, &c.angularVelocity, &d.angularVelocity)
}

func (r *bodyStateW) gatherMotion(s *[laneCount]*bodyState) {
	a, b, c, d := s[0], s[1], s[2], s[3]
	r.dp.gather(&a.deltaPosition, &b.deltaPosition, &c.deltaPosition, &d.deltaPosition)
	r.dq.v.gather(&a.deltaRotation.V, &b.deltaRotation.V, &c.deltaRotation.V, &d.deltaRotation.V)
	r.dq.s = floatW{a.deltaRotation.S, b.deltaRotation.S, c.deltaRotation.S, d.deltaRotation.S}
}

// scatterBodies writes the velocities. It skips a body that is not dynamic,
// because workers can share it.
func scatterBodies(states []bodyState, indices *[laneCount]int, body *bodyStateW) {
	var skipped bodyState
	var lanes [laneCount]*bodyState
	for i, index := range indices {
		lanes[i] = &skipped
		if index != nullIndex && states[index].flags&dynamicFlag != 0 {
			lanes[i] = &states[index]
		}
	}
	body.scatter(&lanes)
}

// scatter writes the velocities of each lane.
func (r *bodyStateW) scatter(s *[laneCount]*bodyState) {
	a, b, c, d := s[0], s[1], s[2], s[3]
	r.v.scatter(&a.linearVelocity, &b.linearVelocity, &c.linearVelocity, &d.linearVelocity)
	r.w.scatter(&a.angularVelocity, &b.angularVelocity, &c.angularVelocity, &d.angularVelocity)
}

// gatherMass loads the inverse mass and the inverse inertia.
func gatherMass(s *[laneCount]*bodySim, invMass *floatW, invI *symMat3W) {
	*invMass = floatW{s[0].invMass, s[1].invMass, s[2].invMass, s[3].invMass}
	a, b, c, d := &s[0].invInertiaWorld, &s[1].invInertiaWorld, &s[2].invInertiaWorld, &s[3].invInertiaWorld
	*invI = symMat3W{
		xx: floatW{a.Cx.X, b.Cx.X, c.Cx.X, d.Cx.X},
		xy: floatW{a.Cx.Y, b.Cx.Y, c.Cx.Y, d.Cx.Y},
		xz: floatW{a.Cx.Z, b.Cx.Z, c.Cx.Z, d.Cx.Z},
		yy: floatW{a.Cy.Y, b.Cy.Y, c.Cy.Y, d.Cy.Y},
		yz: floatW{a.Cy.Z, b.Cy.Z, c.Cy.Z, d.Cy.Z},
		zz: floatW{a.Cz.Z, b.Cz.Z, c.Cz.Z, d.Cz.Z},
	}
}

func (r *surfaceW) gatherSurface(s *[laneCount]*contact) {
	a, b, c, d := s[0], s[1], s[2], s[3]
	r.friction = floatW{a.friction, b.friction, c.friction, d.friction}
	r.restitution = floatW{a.restitution, b.restitution, c.restitution, d.restitution}
	r.rollingResistance = floatW{a.rollingResistance, b.rollingResistance, c.rollingResistance, d.rollingResistance}
	r.tangentVelocity.gather(&a.tangentVelocity, &b.tangentVelocity, &c.tangentVelocity, &d.tangentVelocity)
}

func (r *manifoldW) gather(s *[laneCount]*Manifold) {
	a, b, c, d := s[0], s[1], s[2], s[3]
	r.normal.gather(&a.Normal, &b.Normal, &c.Normal, &d.Normal)
	r.friction.gather(&a.FrictionImpulse, &b.FrictionImpulse, &c.FrictionImpulse, &d.FrictionImpulse)
	r.rolling.gather(&a.RollingImpulse, &b.RollingImpulse, &c.RollingImpulse, &d.RollingImpulse)
	r.twist = floatW{a.TwistImpulse, b.TwistImpulse, c.TwistImpulse, d.TwistImpulse}
	r.pointCounts = floatW{float32(a.PointCount), float32(b.PointCount), float32(c.PointCount), float32(d.PointCount)}
}

// gather loads point i of each manifold.
func (r *manifoldPointW) gather(s *[laneCount]*Manifold, i int) {
	a, b, c, d := &s[0].Points[i], &s[1].Points[i], &s[2].Points[i], &s[3].Points[i]
	r.anchorA.gather(&a.AnchorA, &b.AnchorA, &c.AnchorA, &d.AnchorA)
	r.anchorB.gather(&a.AnchorB, &b.AnchorB, &c.AnchorB, &d.AnchorB)
	r.separation = floatW{a.Separation, b.Separation, c.Separation, d.Separation}
	r.normalImpulse = floatW{a.NormalImpulse, b.NormalImpulse, c.NormalImpulse, d.NormalImpulse}
}

// recycleW updates the recycled contacts of the lanes. This form does all the
// work in load.
type recycleW struct{ any bool }

func (*recycleW) load(context *stepContext, contacts *[laneCount]*contact) {
	for _, c := range contacts {
		c.prepareRecycledContact(context)
	}
}

func (*recycleW) update(*manifoldPointW, *vec3W, *[laneCount]*Manifold, int) {}
