package sensors

import (
	"fmt"
	"math"
	"time"
)

// Fault describes why a sensor's data should not be used.
type Fault string

const (
	FaultNone   Fault = ""
	FaultStuck  Fault = "stuck"  // at least one axis gives the same number, over and over
	FaultPegged Fault = "pegged" // accelerometer at full scale on 2+ axes
	FaultStale  Fault = "stale"  // no new data
)

const (
	accelFullScale = 4.0 // G; must match the range set in the IMU drivers
	pegFraction    = 0.98
	stuckReads     = 40 // 2 s at 20 Hz. A working axis has enough noise that 4 equal readings are rare
	badReads       = 10 // 0.5 s at 20 Hz
	provenChanges  = 10 // after a fault, how often each axis must change before it is trusted again
	staleAfter     = time.Second
	firstRetry     = 2 * time.Second
	maxRetry       = 60 * time.Second
	healthyFor     = 30 * time.Second // good data needed before the retry delay starts over
)

// SensorHealth watches one 3-axis sensor. Use one for the gyro, one for the
// accelerometer and one for the magnetometer.
//
// It must see the readings before any correction that mixes the axes, because
// after that a stuck axis is no longer constant.
type SensorHealth struct {
	isBad func(x, y, z float64) Fault // sensor-specific test; may be nil

	last      [3]float64
	started   bool
	same      [3]int // how many times in a row each axis repeated itself
	changes   [3]int // how many times each axis has changed since the fault or restart
	bad       int
	stuckAxis int
	lastFresh time.Time
	okSince   time.Time
	nextRetry time.Time
	delay     time.Duration
	fault     Fault
}

func NewGyroHealth() *SensorHealth { return &SensorHealth{} }

// NewAccelHealth reports full scale on two or more axes. One axis alone can be a real maneuver.
func NewAccelHealth() *SensorHealth {
	return &SensorHealth{isBad: func(x, y, z float64) Fault {
		n := 0
		for _, v := range [3]float64{x, y, z} {
			if math.Abs(v) >= accelFullScale*pegFraction {
				n++
			}
		}
		if n >= 2 {
			return FaultPegged
		}
		return FaultNone
	}}
}

// NewMagHealth has no test for zero. Zero is a normal value on any axis, and for some
// combinations of hard iron and direction, on all three at once. A dead sensor or axis is
// found because its numbers stop changing, whatever they are.
func NewMagHealth() *SensorHealth { return &SensorHealth{} }

// Check takes one reading and returns the current fault, if any. fresh is false
// when the driver reported an error or had no new data.
func (h *SensorHealth) Check(now time.Time, x, y, z float64, fresh bool) Fault {
	if !h.started {
		h.Reinitialized(now)
		h.started = true
	}
	if !fresh {
		if now.Sub(h.lastFresh) > staleAfter {
			h.setFault(FaultStale)
		}
		return h.fault
	}
	h.lastFresh = now

	v := [3]float64{x, y, z}
	stuck, proven := false, true
	for i := range v {
		if v[i] == h.last[i] {
			h.same[i]++
		} else {
			h.same[i] = 0
			h.changes[i]++
		}
		if h.same[i] >= stuckReads {
			stuck, h.stuckAxis = true, i
		}
		proven = proven && h.changes[i] > provenChanges
	}
	h.last = v

	f := FaultNone
	if h.isBad != nil {
		f = h.isBad(x, y, z)
	}
	if f != FaultNone {
		h.bad++
	} else {
		h.bad = 0
	}

	switch {
	case h.bad >= badReads:
		h.setFault(f)
	case stuck:
		h.setFault(FaultStuck)
	case h.bad > 0:
	case h.fault == FaultNone || proven:
		if h.okSince.IsZero() {
			h.okSince = now
		}
		h.fault = FaultNone
		if now.Sub(h.okSince) > healthyFor {
			h.delay = 0
		}
	}
	return h.fault
}

func (h *SensorHealth) setFault(f Fault) {
	h.fault = f
	h.okSince = time.Time{}
	h.changes = [3]int{}
}

// Describe says what is wrong, for the log.
func (h *SensorHealth) Describe() string {
	if h.fault == FaultStuck {
		return fmt.Sprintf("axis %d is stuck at %.3f", h.stuckAxis+1, h.last[h.stuckAxis])
	}
	return string(h.fault)
}

// ShouldReinit returns true when it is time to run the sensor's setup again.
// It never gives up, but waits longer each time: 2, 4, 8 ... 60 seconds.
func (h *SensorHealth) ShouldReinit(now time.Time) bool {
	if h.fault == FaultNone || now.Before(h.nextRetry) {
		return false
	}
	if h.delay == 0 {
		h.delay = firstRetry
	} else if h.delay *= 2; h.delay > maxRetry {
		h.delay = maxRetry
	}
	h.nextRetry = now.Add(h.delay)
	return true
}

// Reinitialized must be called after setup has run again. A fault stays set
// until every axis has been seen to change.
func (h *SensorHealth) Reinitialized(now time.Time) {
	h.same, h.changes, h.bad = [3]int{}, [3]int{}, 0
	h.last = [3]float64{math.NaN(), math.NaN(), math.NaN()} // never equal to a reading
	h.lastFresh = now
}
