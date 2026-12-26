package sensors

import (
	"encoding/json"
	"errors"
	"math"
	"strings"
	"testing"
	"time"

	"github.com/stratux/goflying/mpu9250"
)

var chip = [3]byte{0xAB, 0xAC, 0xA0}

func testIMU(restarts *int) *MPU9250 {
	return &MPU9250{imuCore: newIMUCore("MPU9250",
		func() error { *restarts++; return nil },
		func() [3]byte { return chip }, mpu9250Gain)}
}

func reading(mag [3]float64) *mpu9250.MPUData {
	return &mpu9250.MPUData{N: 1, NM: 1,
		G1: noise(.1), G2: noise(.1), G3: noise(.1),
		A1: noise(.002), A2: noise(.002), A3: -1 + noise(.002),
		M1: mag[0] + noise(.4), M2: mag[1] + noise(.4), M3: mag[2] + noise(.4)}
}

// One axis is stuck while the unit turns. After correction, all three axes keep changing, so this
// only works if the check comes first.
func TestStuckAxisIsFoundBeforeCorrection(t *testing.T) {
	var restarts int
	m, now := testIMU(&restarts), time.Unix(1000, 0)
	if err := m.SetMagCal(&MagCal{Offset: trueOffset, Matrix: trueMatrix, Factory: chip}); err != nil {
		t.Fatal(err)
	}
	var d *mpu9250.MPUData
	for i := 0; i < 200; i++ {
		s, c := math.Sincos(float64(i) / 60)
		d = reading(rawField([3]float64{20 * s, 20 * c, 47.8}))
		d.M1 = 33
		m.check(now, d)
		now = now.Add(tick)
	}
	if d.MagError == nil || !strings.Contains(d.MagError.Error(), "axis 1 is stuck at 33") {
		t.Error("stuck axis not reported:", d.MagError)
	}
	if d.GAError != nil {
		t.Error(d.GAError)
	}
	if restarts == 0 {
		t.Error("the magnetometer wasn't restarted")
	}
	// It works again after a while.
	for i := 0; i < 100; i++ {
		d = reading(rawField([3]float64{20, 0, 47.8}))
		m.check(now, d)
		now = now.Add(tick)
	}
	if d.MagError != nil {
		t.Error("no recovery:", d.MagError)
	}
	if math.Abs(d.M1-20) > 3 || math.Abs(d.M2) > 3 || math.Abs(d.M3-47.8) > 3 {
		t.Error("not corrected:", d.M1, d.M2, d.M3)
	}
}

func TestStuckGyroIsAnError(t *testing.T) {
	var n int
	m, now := testIMU(&n), time.Unix(1000, 0)
	var d *mpu9250.MPUData
	for i := 0; i < 100; i++ {
		d = reading([3]float64{20, 0, 45})
		d.G2 = 0
		m.check(now, d)
		now = now.Add(tick)
	}
	if d.GAError == nil || d.MagError != nil {
		t.Error("want only a gyro error, got", d.GAError, d.MagError)
	}
}

func TestCalibrationOfAnotherChip(t *testing.T) {
	var n int
	m := testIMU(&n)
	if err := m.SetMagCal(&MagCal{Matrix: trueMatrix, Factory: [3]byte{1, 2, 3}}); err == nil || m.magCal != nil {
		t.Error("accepted")
	}
	m.magFactory = func() [3]byte { return [3]byte{} }
	if err := m.SetMagCal(&MagCal{Matrix: trueMatrix, Factory: chip}); err != ErrMagNotReady {
		t.Error("magnetometer hasn't started:", err)
	}
	m.magFactory = func() [3]byte { return chip }
	if err := m.SetMagCal(&MagCal{Matrix: trueMatrix, Factory: chip}); err != nil || m.magCal == nil {
		t.Error("refused:", err)
	}
	if err := m.SetMagCal(nil); err != nil {
		t.Error("no calibration is not an error:", err)
	}
	if err := m.SetMagCal(&MagCal{}); err != nil || m.magCal != nil {
		t.Error("an empty calibration is the same as none")
	}
}

// The old calibration with plain readings, and the converted one with factory values, must agree.
func TestAddFactory(t *testing.T) {
	var n int
	factory, gain := testIMU(&n).MagFactory()
	old := MagCal{Offset: trueOffset, Matrix: trueMatrix}
	converted := old
	converted.AddFactory(gain, factory)
	converted.Round()
	raw := [3]float64{51, -0.5, -14}
	a, b := old.Apply(raw), converted.Apply([3]float64{raw[0] * gain[0], raw[1] * gain[1], raw[2] * gain[2]})
	for i := range a {
		if math.Abs(a[i]-b[i]) > 0.01 {
			t.Error(a, b)
		}
	}
	text, err := json.Marshal(converted)
	if err != nil || !strings.Contains(string(text), `"Factory":[171,172,160]`) {
		t.Error(string(text), err)
	}
	var back MagCal
	if err := json.Unmarshal(text, &back); err != nil || back != converted {
		t.Error("didn't survive JSON:", back, err)
	}
}

func TestJudge(t *testing.T) {
	now := time.Unix(1000, 0)
	var j MagJudge
	in := MagInput{Mag: [3]float64{19, 5, 48}, Calibrated: true, FanSteady: true, Field: 51.877}
	feed := func(seconds float64) (s MagStatus, why string) {
		for end := now.Add(time.Duration(seconds * float64(time.Second))); now.Before(end); now = now.Add(tick) {
			s, why = j.Judge(now, in)
		}
		return
	}
	want := func(name string, seconds float64, want MagStatus) {
		t.Helper()
		if s, why := feed(seconds); s != want {
			t.Errorf("%s: %v (%s), want %v", name, s, why, want)
		} else {
			t.Logf("%s: %v %s", name, s, why)
		}
	}
	want("normal", 0.1, MagGood)
	in.FanSteady = false
	want("fan not at 100%", 0.1, MagDoubtful)
	in.FanSteady = true
	in.Mag[2] = 40 // what the fan-off calibrations gave with the fan on was 12% low
	want("a short bump", 0.5, MagGood)
	in.Mag[2] = 40
	want("wrong strength", 8, MagDoubtful)
	in.Mag[2] = 48
	want("back, but not trusted yet", 5, MagDoubtful)
	want("trusted again", 10, MagGood)
	in.Field = 0
	want("no position", 0.1, MagDoubtful)
	in.Field = 51.877
	in.Calibrated = false
	want("not calibrated", 0.1, MagDoubtful)
	in.Calibrated = true
	want("calibrated again", 15, MagGood)
	in.Err = errors.New("stuck")
	want("one missed reading", 0.05, MagGood)
	want("fault", 1.1, MagOffline)
}

// An ICM-20948 has no factory values. A calibration from an MPU9250 must not be used on it, and the other
// way round.
func TestICM20948Calibration(t *testing.T) {
	ready := false
	c := newIMUCore("ICM20948", func() error { return nil },
		func() [3]byte {
			if ready {
				return NoFactoryValues
			}
			return [3]byte{}
		},
		func([3]byte) [3]float64 { return [3]float64{1, 1, 1} })
	if err := c.SetMagCal(&MagCal{Matrix: trueMatrix, Factory: NoFactoryValues}); err != ErrMagNotReady {
		t.Error("before the magnetometer starts:", err)
	}
	ready = true
	if err := c.SetMagCal(&MagCal{Matrix: trueMatrix, Factory: chip}); err == nil {
		t.Error("accepted an MPU9250 calibration")
	}
	if err := c.SetMagCal(&MagCal{Matrix: trueMatrix, Factory: NoFactoryValues}); err != nil || c.magCal == nil {
		t.Error("refused its own calibration:", err)
	}
	if f, g := c.MagFactory(); f != NoFactoryValues || g != [3]float64{1, 1, 1} {
		t.Error(f, g)
	}
	var n int
	if testIMU(&n).SetMagCal(&MagCal{Matrix: trueMatrix, Factory: NoFactoryValues}) == nil {
		t.Error("an MPU9250 accepted an ICM20948 calibration")
	}
}
