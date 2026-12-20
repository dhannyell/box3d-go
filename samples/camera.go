package samples

import (
	"math"

	b3 "github.com/dhannyell/box3d-go"
)

const (
	degToRad = math.Pi / 180

	// FieldOfView is the vertical angle that the camera sees, in radians.
	FieldOfView = 60 * degToRad
	nearPlane   = 0.1

	// pickDistance is how far a click reaches, in meters.
	pickDistance = 1000

	orbitPerPixel = 0.005
	// Below the horizon, the ground would hide the scene.
	minPitch = 0
	maxPitch = math.Pi/2 - 0.01

	minRadius = 0.5
	maxRadius = 500
)

// Camera turns around a pivot and looks at it.
type Camera struct {
	Pivot b3.Pos

	// Yaw and Pitch are in radians. At zero, the camera is on the +z side of
	// the pivot. A positive pitch moves it up.
	Yaw, Pitch float32

	// Radius is the distance to the pivot.
	Radius float32

	// Width and Height are the size of the view in logical pixels.
	Width, Height int
}

// View is a place to look from, with the angles in degrees.
type View struct {
	Yaw, Pitch, Radius float32
	Pivot              b3.Pos
}

// SetView moves the camera to a view.
func (c *Camera) SetView(v View) {
	c.Pivot, c.Radius = v.Pivot, v.Radius
	c.Yaw, c.Pitch = v.Yaw*degToRad, v.Pitch*degToRad
}

// Basis returns the directions of the camera. The back vector goes from the
// pivot to the eye.
func (c *Camera) Basis() (right, up, back b3.Vec3) {
	yaw, pitch := b3.ComputeCosSin(c.Yaw), b3.ComputeCosSin(c.Pitch)
	back = b3.Vec3{X: yaw.Sine * pitch.Cosine, Y: pitch.Sine, Z: yaw.Cosine * pitch.Cosine}.Normalize()
	right = b3.Cross(b3.Vec3AxisY(), back).Normalize()
	return right, b3.Cross(back, right), back
}

// Eye returns the position of the camera.
func (c *Camera) Eye() b3.Pos {
	_, _, back := c.Basis()
	return c.Pivot.Add(back.Mul(c.Radius))
}

func (c *Camera) aspect() float32 {
	return float32(max(c.Width, 1)) / float32(max(c.Height, 1))
}

// ViewProjection returns the matrix from world space to clip space, column by
// column. The depth is 1 at the near plane and goes to 0 far away.
func (c *Camera) ViewProjection() [16]float32 {
	right, up, back := c.Basis()
	eye := c.Eye()
	scaleY := float32(1 / math.Tan(FieldOfView/2))
	scaleX := scaleY / c.aspect()
	return [16]float32{
		scaleX * right.X, scaleY * up.X, 0, -back.X,
		scaleX * right.Y, scaleY * up.Y, 0, -back.Y,
		scaleX * right.Z, scaleY * up.Z, 0, -back.Z,
		-scaleX * right.Dot(eye), -scaleY * up.Dot(eye), nearPlane, back.Dot(eye),
	}
}

// PickRay returns the ray that starts at the eye and goes through a pixel.
func (c *Camera) PickRay(x, y float32) (origin b3.Pos, translation b3.Vec3) {
	right, up, back := c.Basis()
	tangent := float32(math.Tan(FieldOfView / 2))
	dx := (2*x/float32(max(c.Width, 1)) - 1) * tangent * c.aspect()
	dy := (1 - 2*y/float32(max(c.Height, 1))) * tangent
	direction := right.Mul(dx).Add(up.Mul(dy)).Sub(back).Normalize()
	return c.Eye(), direction.Mul(pickDistance)
}

// Project returns the pixel of a world point. It is false behind the camera.
func (c *Camera) Project(p b3.Pos) (x, y float32, visible bool) {
	right, up, back := c.Basis()
	d := p.Sub(c.Eye())
	depth := -d.Dot(back)
	if depth < nearPlane {
		return 0, 0, false
	}
	tangent := float32(math.Tan(FieldOfView / 2))
	x = (d.Dot(right)/(depth*tangent*c.aspect()) + 1) * float32(c.Width) / 2
	y = (1 - d.Dot(up)/(depth*tangent)) * float32(c.Height) / 2
	return x, y, true
}

// Orbit turns the camera around the pivot for a drag in pixels.
func (c *Camera) Orbit(dx, dy float32) {
	c.Yaw -= orbitPerPixel * dx
	c.Pitch = b3.ClampFloat(c.Pitch+orbitPerPixel*dy, minPitch, maxPitch)
}

// Pan moves the pivot so that it follows a drag in pixels.
func (c *Camera) Pan(dx, dy float32) {
	right, up, _ := c.Basis()
	metersPerPixel := 2 * c.Radius * float32(math.Tan(FieldOfView/2)) / float32(max(c.Height, 1))
	c.Pivot = c.Pivot.Add(right.Mul(-dx * metersPerPixel)).Add(up.Mul(dy * metersPerPixel))
}

// Zoom multiplies the distance to the pivot.
func (c *Camera) Zoom(factor float32) {
	c.Radius = b3.ClampFloat(c.Radius*factor, minRadius, maxRadius)
}
