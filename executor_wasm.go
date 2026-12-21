//go:build js || wasip1

package b3

// WebAssembly has no threads for goroutines, so a step uses one worker.
const platformMaxWorkers = 1
