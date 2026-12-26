package sensors

import (
	"errors"
	"fmt"
	"math"
	"time"
)

// MagStatus says how far the magnetometer can be trusted right now.
type MagStatus int

const (
	MagOffline  MagStatus = iota // no usable readings
	MagDoubtful                  // running, but the offset may be wrong
	MagGood                      // calibrated, and the strength matches the earth's field
)

func (s MagStatus) String() string {
	return [...]string{"off-line", "doubtful", "good"}[s]
}

const (
	magFieldLimit  = 0.10             // doubtful when the field strength is off by more than this fraction
	magFieldOK     = 0.07             // and good again when it is this close
	magSmoothing   = 2 * time.Second  // so that fan noise and short bumps don't count
	magTrustAfter  = 10 * time.Second // quick to doubt, slow to trust again
	magReadingsGap = 1 * time.Second  // one missed reading is not a failure; a longer gap is
)

// MagCalibrator is an IMUReader with a magnetometer that can be calibrated.
type MagCalibrator interface {
	// SetMagCal makes Read return corrected magnetometer values. It refuses a calibration that
	// belongs to another chip; then, and with nil, the values stay uncorrected.
	//
	// It returns ErrMagNotReady if the magnetometer hasn't started yet. Then try again later.
	SetMagCal(cal *MagCal) error
}

var ErrMagNotReady = errors.New("the magnetometer hasn't started")

// MagInput is what MagJudge needs to know for each reading.
type MagInput struct {
	Mag        [3]float64 // uT
	Err        error      // from the sensor
	Calibrated bool
	FanSteady  bool    // a fan that stops or changes speed moves the offset by up to 8 uT
	Field      float64 // strength of the earth's field here, uT; 0 if not known
}

// MagJudge turns magnetometer readings into a MagStatus.
type MagJudge struct {
	ratio    float64 // smoothed strength, as a fraction of the earth's field
	last     time.Time
	badField bool
	okSince  time.Time
	status   MagStatus
	why      string
}

// Judge returns the status, and the reason if it isn't good. A reading with an error must never be used,
// but the status only changes if the errors go on for a second.
func (j *MagJudge) Judge(now time.Time, in MagInput) (MagStatus, string) {
	if in.Err == nil {
		j.status, j.why = j.judge(now, in)
		j.last = now
	} else if j.last.IsZero() || now.Sub(j.last) > magReadingsGap {
		j.status, j.why = MagOffline, in.Err.Error()
	}
	return j.status, j.why
}

func (j *MagJudge) judge(now time.Time, in MagInput) (MagStatus, string) {
	if !in.Calibrated {
		return MagDoubtful, "not calibrated"
	}
	if in.Field <= 0 {
		return MagDoubtful, "waiting for a GPS position"
	}

	m := in.Mag
	ratio := math.Sqrt(m[0]*m[0]+m[1]*m[1]+m[2]*m[2]) / in.Field
	dt := now.Sub(j.last)
	if j.last.IsZero() || dt < 0 || dt > magReadingsGap {
		*j = MagJudge{ratio: ratio, okSince: now.Add(-magTrustAfter)}
	} else {
		j.ratio += (ratio - j.ratio) * math.Min(1, dt.Seconds()/magSmoothing.Seconds())
	}

	off := math.Abs(j.ratio - 1)
	if off > magFieldLimit {
		j.badField = true
	}
	if off > magFieldOK {
		j.okSince = now
	} else if now.Sub(j.okSince) >= magTrustAfter {
		j.badField = false
	}

	switch {
	case j.badField:
		return MagDoubtful, fmt.Sprintf("field strength is %.0f%% of the earth's", 100*j.ratio)
	case !in.FanSteady:
		return MagDoubtful, "the fan isn't set to 100%"
	}
	return MagGood, ""
}
