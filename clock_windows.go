package b3

import (
	"syscall"
	"unsafe"
)

// On Windows, time.Now moves in steps of half a millisecond, which is longer
// than most stages. The performance counter moves in steps of 100 ns.
var (
	kernel32         = syscall.NewLazyDLL("kernel32.dll")
	performanceCount = kernel32.NewProc("QueryPerformanceCounter")
	msPerTick        = performanceMsPerTick()
)

// stamp is a reading of the clock of the profile.
type stamp int64

func now() stamp {
	var ticks int64
	// The counter cannot fail since Windows XP.
	_, _, _ = syscall.SyscallN(performanceCount.Addr(), uintptr(unsafe.Pointer(&ticks)))
	return stamp(ticks)
}

func performanceMsPerTick() float64 {
	var frequency int64
	_, _, _ = syscall.SyscallN(kernel32.NewProc("QueryPerformanceFrequency").Addr(), uintptr(unsafe.Pointer(&frequency)))
	return 1000 / float64(frequency)
}
