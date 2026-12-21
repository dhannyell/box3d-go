//go:build !windows

package b3

import "time"

var clockStart = time.Now()

// msPerTick converts the nanoseconds of a stamp.
const msPerTick = 1e-6

// stamp is a reading of the clock of the profile.
type stamp int64

func now() stamp { return stamp(time.Since(clockStart)) }
