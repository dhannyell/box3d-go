package samples

// Key is a key that a sample can read while the user holds it. The place on the
// keyboard counts, not the letter, so W, A, S and D are always together.
type Key int

// The keys of the samples.
const (
	KeyW Key = iota
	KeyA
	KeyS
	KeyD
	KeyB
	KeyL
	KeyQ
	KeyT
	KeySpace
	KeyShift
	keyCount
)

// keyState holds a short press until the next step. Without it, a key that goes
// down and up between two steps does nothing.
type keyState struct{ down, pressed bool }

// IsKeyDown tells whether the user holds a key.
func (c *Context) IsKeyDown(key Key) bool { return c.keys[key].down || c.keys[key].pressed }

// IsKeyPressed is true for one step each time a key goes down.
func (c *Context) IsKeyPressed(key Key) bool { return c.keys[key].pressed }

// SetKey tells the samples that a key goes down or up.
func (c *Context) SetKey(key Key, down bool) {
	state := &c.keys[key]
	state.pressed = state.pressed || down && !state.down
	state.down = down
}

// ReleaseKeys lets all keys go. A window without focus does not see them go up.
func (c *Context) ReleaseKeys() { c.keys = [keyCount]keyState{} }

// endKeyPresses makes the presses old. The step of the world calls it.
func (c *Context) endKeyPresses() {
	for i := range c.keys {
		c.keys[i].pressed = false
	}
}

// keyAxis turns two keys into a value from -1 to 1.
func (c *Context) keyAxis(negative, positive Key) float32 {
	var value float32
	if c.IsKeyDown(negative) {
		value--
	}
	if c.IsKeyDown(positive) {
		value++
	}
	return value
}
