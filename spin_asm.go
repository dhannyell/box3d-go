//go:build amd64 || arm64

package b3

// cpuPause is one idle turn of a spin loop. It tells the core that the loop
// waits, so that the other thread of the core runs faster.
func cpuPause()
