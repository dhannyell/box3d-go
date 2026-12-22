package b3

import "slices"

const (
	defaultKeyframeBudget   = 512 << 20
	defaultKeyframeInterval = 16
)

// keyframe is a frame that the player can go back to.
type keyframe struct {
	image        []byte
	next         []byte
	frame        int
	divergeFrame int
	bodies       []BodyId
}

func (k *keyframe) size() int { return cap(k.image) + 8*cap(k.bodies) }

// keyframes keeps a keyframe for each multiple of the interval, up to lastFrame.
type keyframes struct {
	items       []keyframe
	bytes       int
	budget      int
	minInterval int
	interval    int
	lastFrame   int
}

// SetKeyframePolicy changes how the player keeps states to go back to. More
// states make [Player.SeekFrame] faster, but use more memory.
//
// The budget is the most memory to use, in bytes. The interval is the smallest
// number of frames between two states, and the player doubles it to stay in the
// budget. A value of zero does not change the setting. The default is 512 MB
// and 16 frames.
//
// The call drops the states that the player has. The next frames make new ones.
func (p *Player) SetKeyframePolicy(budget, minInterval int) {
	k := &p.keyframes
	if budget > 0 {
		k.budget = budget
	}
	if minInterval > 0 {
		k.minInterval = minInterval
	}
	*k = keyframes{budget: k.budget, minInterval: k.minInterval, interval: k.minInterval}
}

// KeyframeInterval returns the number of frames between two states that the
// player keeps now.
func (p *Player) KeyframeInterval() int { return p.keyframes.interval }

// KeyframeBytes returns the memory of the states that the player keeps now.
func (p *Player) KeyframeBytes() int { return p.keyframes.bytes }

// captureKeyframe runs at the end of a frame.
func (p *Player) captureKeyframe() {
	k := &p.keyframes
	if k.interval == 0 || p.frame <= k.lastFrame || p.frame%k.interval != 0 {
		return
	}
	k.lastFrame = p.frame
	k.add(keyframe{
		image:        getWorldFromId(p.worldId).snapshot(p.geometries),
		next:         p.next,
		frame:        p.frame,
		divergeFrame: p.divergeFrame,
		bodies:       slices.Clone(p.bodies),
	})
}

func (k *keyframes) add(item keyframe) {
	for k.bytes+item.size() > k.budget {
		k.interval *= 2
		if len(k.items) == 0 {
			return
		}
		k.items = slices.DeleteFunc(k.items, func(old keyframe) bool {
			remove := old.frame%k.interval != 0
			if remove {
				k.bytes -= old.size()
			}
			return remove
		})
	}
	// The interval can be longer now, and then this frame has no place.
	if item.frame%k.interval == 0 {
		k.items = append(k.items, item)
		k.bytes += item.size()
	}
}

// before returns the last keyframe before the frame, or nil.
func (k *keyframes) before(frame int) *keyframe {
	for i := len(k.items) - 1; i >= 0; i-- {
		if k.items[i].frame < frame {
			return &k.items[i]
		}
	}
	return nil
}
