package samples

import b3 "github.com/dhannyell/box3d-go"

// Projectile is a thing that the user can throw into a scene.
type Projectile int

const (
	Ball Projectile = iota
	Cylinder
	Ragdoll
)

// Throw shoots a projectile from the camera. It is a bullet, so it does not go
// through a thin wall.
func (b *Base) Throw(x, y float32, what Projectile) {
	const (
		startDistance = 2  // from the camera, in meters
		ballSpeed     = 40 // meters per second
		slowSpeed     = 20
	)
	origin, translation := b.Context.Camera.PickRay(x, y)
	direction := translation.Normalize()
	position := origin.Add(direction.Mul(startDistance))

	if what == Ragdoll {
		h := newHuman(b.World, humanDef{position: position, frictionTorque: 1, hertz: 1, dampingRatio: 1})
		for _, body := range h.bodies {
			body.SetBullet(true)
			body.SetLinearVelocity(direction.Mul(slowSpeed))
		}
		return
	}

	bodyDef, shapeDef := b3.DefaultBodyDef(), b3.DefaultShapeDef()
	bodyDef.Type, bodyDef.IsBullet, bodyDef.Position = b3.DynamicBody, true, position
	if what == Cylinder {
		const height, radius, sides = 2, 0.15, 6
		bodyDef.LinearVelocity = direction.Mul(slowSpeed)
		b3.CreateHullShape(b3.CreateBody(b.World, &bodyDef), &shapeDef, mustCylinder(height, radius, 0, sides))
		return
	}
	bodyDef.LinearVelocity = direction.Mul(ballSpeed)
	shapeDef.Density *= 4
	b3.CreateSphereShape(b3.CreateBody(b.World, &bodyDef), &shapeDef, &b3.Sphere{Radius: 0.25})
}
