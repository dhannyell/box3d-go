package b3

import (
	"fmt"
	"runtime"
	"runtime/debug"
	"sync"
	"sync/atomic"
)

// taskFunc is one parallel loop: the items [startIndex, endIndex) on one
// worker. A worker can get many blocks of one loop.
type taskFunc func(startIndex, endIndex, workerIndex int, context *stepContext)

// blocksPerWorker is the number of blocks that a loop gives to each worker.
// A worker that finishes early takes the next block.
const blocksPerWorker = 32

// idleSpinLimit is the number of paused loads that a worker spends waiting
// for the next loop before it sleeps: tens of microseconds.
const idleSpinLimit = 1 << 12

// serialBodyThreshold is the awake body count under which a step runs on one
// worker, because the workers cost more than they save. Tests lower it.
var serialBodyThreshold = 64

// WorkerPanic is the value that Step panics with when a worker panicked. A
// step on one worker panics with the original value instead.
type WorkerPanic struct {
	// WorkerIndex 0 is the goroutine that called Step.
	WorkerIndex int
	Value       any
	Stack       []byte
}

func (p *WorkerPanic) Error() string {
	return fmt.Sprintf("box3d: worker %d panicked: %v\n%s", p.WorkerIndex, p.Value, p.Stack)
}

func (p *WorkerPanic) Unwrap() error {
	err, _ := p.Value.(error)
	return err
}

// executor runs the parallel loops of one world on a pool of goroutines.
// Worker 0 is the goroutine that called Step. With one worker, nothing here
// touches a goroutine or an atomic.
type executor struct {
	workerCount int
	started     bool

	// serial runs the current step on the caller. The bits do not change.
	serial bool

	// The current loop. The workers read it after they see a new generation.
	fn         taskFunc
	context    *stepContext
	blockSize  int
	blockCount int
	itemCount  int
	nextBlock  atomic.Int32

	// generation counts the loops, and a worker acts when it changes. pending
	// counts the workers that did not finish the loop.
	generation atomic.Uint32
	pending    atomic.Int32
	wake       [MaxWorkers]chan struct{}
	workers    sync.WaitGroup

	// failure holds the first panic of a loop.
	failure atomic.Pointer[WorkerPanic]
}

// effectiveWorkerCount resolves a requested count. Zero or less is every core.
func effectiveWorkerCount(requested int) int {
	if requested <= 0 {
		requested = runtime.GOMAXPROCS(0)
	}
	return min(requested, platformMaxWorkers)
}

func (e *executor) activeWorkerCount() int {
	if e.serial {
		return 1
	}
	return e.workerCount
}

// start makes the workers 1 to workerCount-1.
func (e *executor) start() {
	e.started = true
	seen := e.generation.Load()
	for workerIndex := 1; workerIndex < e.workerCount; workerIndex++ {
		e.wake[workerIndex] = make(chan struct{}, 1)
		e.workers.Add(1)
		go e.worker(workerIndex, seen)
	}
}

// stop ends the workers and waits for them. The executor can start again.
func (e *executor) stop() {
	if !e.started {
		return
	}
	e.fn = nil
	e.publish()
	e.workers.Wait()
	e.started = false
}

// publish gives the current loop to the workers. The wake token has a buffer,
// so a worker that still spins keeps it for its next sleep.
func (e *executor) publish() {
	e.pending.Store(int32(e.workerCount - 1))
	e.generation.Add(1)
	for workerIndex := 1; workerIndex < e.workerCount; workerIndex++ {
		select {
		case e.wake[workerIndex] <- struct{}{}:
		default:
		}
	}
}

func (e *executor) worker(workerIndex int, seen uint32) {
	defer e.workers.Done()
	for {
		for spins := 0; e.generation.Load() == seen; spins++ {
			if spins == idleSpinLimit {
				<-e.wake[workerIndex]
				spins = 0
			}
			cpuPause()
		}
		seen = e.generation.Load()
		if e.fn == nil {
			return
		}
		e.runBlocks(workerIndex)
		e.pending.Add(-1)
	}
}

// runBlocks takes blocks of the current loop until none is left. It catches
// a panic, so that the other workers still finish the loop.
func (e *executor) runBlocks(workerIndex int) {
	defer func() {
		if value := recover(); value != nil {
			e.failure.CompareAndSwap(nil, &WorkerPanic{WorkerIndex: workerIndex, Value: value, Stack: debug.Stack()})
			e.nextBlock.Store(int32(e.blockCount))
		}
	}()
	for {
		block := int(e.nextBlock.Add(1)) - 1
		if block >= e.blockCount {
			return
		}
		startIndex := block * e.blockSize
		e.fn(startIndex, min(startIndex+e.blockSize, e.itemCount), workerIndex, e.context)
	}
}

// parallelFor runs fn on [0, itemCount), in blocks of at least minRange items.
func (e *executor) parallelFor(itemCount, minRange int, fn taskFunc, context *stepContext) {
	if itemCount <= 0 {
		return
	}
	workerCount := e.activeWorkerCount()
	if workerCount == 1 || itemCount <= minRange {
		fn(0, itemCount, 0, context)
		return
	}
	if !e.started {
		e.start()
	}

	// The block size grows when the items are many, so that the count of
	// blocks stays small.
	maxBlockCount := blocksPerWorker * workerCount
	e.blockSize = max(minRange, (itemCount+maxBlockCount-1)/maxBlockCount)
	e.blockCount = (itemCount + e.blockSize - 1) / e.blockSize
	e.itemCount = itemCount
	e.fn = fn
	e.context = context
	e.nextBlock.Store(0)
	e.publish()

	e.runBlocks(0)
	for spins := 0; e.pending.Load() != 0; spins++ {
		if spins == idleSpinLimit {
			runtime.Gosched()
			spins = 0
		}
		cpuPause()
	}
	e.fn = nil
	e.context = nil
	if failure := e.failure.Swap(nil); failure != nil {
		panic(failure)
	}
}

// workerContext is the memory that one worker writes in a step. The step
// joins the contexts in a fixed way, so the worker count does not change the
// bits.
type workerContext struct {
	meshScratch meshScratch

	// The search for pairs.
	pairs pairScratch

	// The sensors.
	changedSensors bitSet

	// The collision of the contacts.
	changedContacts      bitSet
	recycledContactCount int
	manifoldCounts       [maxManifolds]int

	// The finalization of the bodies.
	awakeIslands  bitSet
	bullets       []int
	sensorHits    []continuousSensorHit
	splitIslandId int
	splitTime     float32

	toiIterations toiIterations

	// The solver.
	loadedJoints   bitSet
	hitContacts    bitSet
	anyHitEvents   bool
	anyRestitution bool
}

// toiIterations holds the largest iteration counts of the hits of a time of
// impact.
type toiIterations struct {
	distance, pushBack, root int
}

func (t *toiIterations) join(other toiIterations) {
	t.distance = max(t.distance, other.distance)
	t.pushBack = max(t.pushBack, other.pushBack)
	t.root = max(t.root, other.root)
}

// continuousSensorHit is a sensor that a fast body reached in its sweep.
type continuousSensorHit struct {
	sensorIndex int
	visitor     visitor
}
