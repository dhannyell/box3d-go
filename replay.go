package b3

import (
	"encoding/binary"
	"errors"
	"fmt"
)

var (
	errNotARecording    = errors.New("box3d: the data is not a recording")
	errRecordingVersion = errors.New("box3d: another version of the package made the recording")
	errTooManyWorlds    = errors.New("box3d: there is no place for the world of the player")
	errOtherId          = errors.New("box3d: the replay made another id than the recording")
)

// Player repeats a [Recording] in a world of its own. It makes the recorded
// calls again and compares the state after each step.
//
// A frame is one step with the calls before it. Frame zero is the state at the
// start of the recording. Close the player when you do not need it any more.
type Player struct {
	worldId    WorldId
	snapshot   []byte
	records    []byte
	geometries *geometryTable

	// next holds the records that the player did not reach yet, and values the
	// rest of the current one.
	next   []byte
	values recordCodec

	frame        int
	frameCount   int
	divergeFrame int
	atEnd        bool
	stepped      bool
	err          error
}

// NewPlayer opens a recording at frame zero. The worker count works as in
// [WorldDef], and can differ from the one of the recorded world. The player
// reads from data until [Player.Close], so do not change it.
//
// Bad data gives an error. Even so, open only recordings that you trust: a
// recording that someone made with intent can hold a state that breaks a step.
func NewPlayer(data []byte, workerCount int) (*Player, error) {
	p := &Player{divergeFrame: -1}
	if err := p.open(data); err != nil {
		return nil, err
	}

	def := DefaultWorldDef()
	def.WorkerCount = workerCount
	p.worldId = CreateWorld(&def)
	if !p.worldId.IsValid() {
		return nil, errTooManyWorlds
	}
	p.Restart()
	if p.err != nil {
		p.Close()
		return nil, p.err
	}
	return p, nil
}

// open reads all but the snapshot.
func (p *Player) open(data []byte) error {
	if len(data) < recordingHeaderSize || string(data[:recordingChecksumOffset]) != recordingMagic {
		return errNotARecording
	}
	if binary.LittleEndian.Uint32(data[recordingVersionOffset:]) != recordingVersion {
		return errRecordingVersion
	}
	if binary.LittleEndian.Uint64(data[recordingChecksumOffset:]) != hashBytes(fnvOffsetBasis, data[recordingVersionOffset:]) {
		return errDamagedData
	}

	var parts [4][]byte
	rest := data[recordingHeaderSize:]
	for i := range parts {
		size := binary.LittleEndian.Uint64(data[recordingSizesOffset+8*i:])
		if size > uint64(len(rest)) {
			return errDamagedData
		}
		parts[i], rest = rest[:size], rest[size:]
	}
	if len(rest) != 0 {
		return errDamagedData
	}
	p.snapshot, p.records = parts[0], parts[1]

	var err error
	if p.geometries, err = decodeGeometryTable(parts[2]); err != nil {
		return err
	}
	p.next = p.records
	for len(p.next) > 0 {
		op, ok := p.nextRecord()
		if !ok {
			return errDamagedData
		}
		if op == opStep {
			p.frameCount++
		}
	}
	return nil
}

// nextRecord moves to the next record. The values of a complete record are in
// p.values.
func (p *Player) nextRecord() (op recordOp, ok bool) {
	if len(p.next) < recordHeaderSize {
		return 0, false
	}
	header := binary.LittleEndian.Uint32(p.next)
	size := int(header >> 8)
	rest := p.next[recordHeaderSize:]
	if len(rest) < size {
		return 0, false
	}
	p.values = recordCodec{codec: codec{data: rest[:size], decoding: true}, target: p.worldId}
	p.next = rest[size:]
	return recordOp(header), true
}

// read reads the last values of a record. The calls of a replay report a bad
// record with a panic, which StepFrame turns into an error.
func (p *Player) read(values ...any) {
	p.values.values(values...)
	if p.values.failed || len(p.values.data) != 0 {
		panic(errDamagedData)
	}
}

// Close destroys the world of the player. A second call does nothing.
func (p *Player) Close() {
	if p.worldId.IsValid() {
		// A call that failed can leave the lock.
		getWorldFromId(p.worldId).locked = false
		DestroyWorld(p.worldId)
	}
	p.atEnd = true
}

// WorldId returns the world of the player, to draw it or to look at it. A call
// that changes this world makes the replay differ.
func (p *Player) WorldId() WorldId { return p.worldId }

// Frame returns the number of steps since the start.
func (p *Player) Frame() int { return p.frame }

// FrameCount returns the number of steps in the recording.
func (p *Player) FrameCount() int { return p.frameCount }

// DivergeFrame returns the first frame that differs from the recording, or -1.
// It knows only the frames that the player reached since the last restart.
func (p *Player) DivergeFrame() int { return p.divergeFrame }

// Err returns the error that stopped the replay. It is nil at a normal end.
func (p *Player) Err() error { return p.err }

// StepFrame moves one frame forward. It returns false when there are no more
// steps, or after an error: see [Player.Err].
func (p *Player) StepFrame() bool {
	if p.atEnd {
		return false
	}
	p.stepped = false
	for !p.atEnd && len(p.next) > 0 {
		op, _ := p.nextRecord()
		if err := p.tryCall(op); err != nil {
			p.err = fmt.Errorf("box3d: the replay stopped after frame %d: %w", p.frame, err)
			p.atEnd = true
			return false
		}
		// The checksum after the step completes the frame.
		if p.stepped && op == opStateHash {
			return true
		}
	}
	p.atEnd = true
	return p.stepped
}

// tryCall returns the panic of a call as an error.
func (p *Player) tryCall(op recordOp) (err error) {
	defer func() {
		switch cause := recover().(type) {
		case nil:
		case error:
			err = cause
		default:
			err = fmt.Errorf("%v", cause)
		}
	}()
	p.call(op)
	return nil
}

func (p *Player) replayStep() {
	call3(p, WorldId.Step)
	p.frame++
	p.stepped = true
}

func (p *Player) replayStateHash() {
	var want uint64
	p.read(&p.worldId, &want)
	if getWorldFromId(p.worldId).checksum() != want {
		p.diverge(p.frame)
	}
}

// diverge keeps the first frame that differs.
func (p *Player) diverge(frame int) {
	if p.divergeFrame < 0 {
		p.divergeFrame = frame
	}
}

// divergeQuery is for a query, which belongs to the frame of the next step.
func (p *Player) divergeQuery() { p.diverge(min(p.frame+1, p.frameCount)) }

// Restart goes back to frame zero. The id of the world stays the same.
func (p *Player) Restart() {
	if !p.worldId.IsValid() {
		return
	}
	w := getWorldFromId(p.worldId)
	w.locked = false
	p.next = p.records
	p.frame = 0
	p.divergeFrame = -1
	p.err = w.restore(p.snapshot, p.geometries)
	p.atEnd = p.err != nil
}

// SeekFrame moves to a frame from zero to [Player.FrameCount]. To go back, it
// starts again from frame zero.
func (p *Player) SeekFrame(frame int) {
	if frame < p.frame {
		p.Restart()
	}
	for p.frame < frame && p.StepFrame() {
	}
}

// ValidateReplay replays a whole recording. It returns the first frame that
// differs, or -1 when the simulation is the same, bit for bit.
func ValidateReplay(data []byte, workerCount int) (divergeFrame int, err error) {
	p, err := NewPlayer(data, workerCount)
	if err != nil {
		return -1, err
	}
	defer p.Close()
	for p.StepFrame() {
	}
	return p.DivergeFrame(), p.Err()
}
