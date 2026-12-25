package sensors

import (
	"fmt"
	"math"
	"math/rand"
	"testing"
	"time"
)

const tick = 50 * time.Millisecond

func run(h *SensorHealth, t0 time.Time, n int, f func(i int) (x, y, z float64, fresh bool)) (Fault, time.Time) {
	var r Fault
	for i := 0; i < n; i++ {
		x, y, z, ok := f(i)
		r = h.Check(t0, x, y, z, ok)
		t0 = t0.Add(tick)
	}
	return r, t0
}

func noise(s float64) float64 { return math.Round(rand.NormFloat64()*s*8192) / 8192 }

func expect(t *testing.T, name string, got, want Fault) {
	t.Helper()
	if got != want {
		t.Errorf("%s: got %q want %q", name, got, want)
	}
}

func TestHealth(t *testing.T) {
	t0 := time.Unix(1000, 0)
	good := func(int) (float64, float64, float64, bool) { return noise(.002), noise(.002), 1 + noise(.002), true }
	r, _ := run(NewAccelHealth(), t0, 5000, good)
	expect(t, "normal", r, FaultNone)
	r, _ = run(NewAccelHealth(), t0, 100, func(int) (float64, float64, float64, bool) { return 4, 4, 4, true })
	expect(t, "4G all axes", r, FaultPegged)
	r, _ = run(NewAccelHealth(), t0, 100, func(int) (float64, float64, float64, bool) { return noise(.01), noise(.01), 3.99 + noise(.001), true })
	expect(t, "one axis high is a maneuver", r, FaultNone)
	r, _ = run(NewMagHealth(), t0, 100, func(int) (float64, float64, float64, bool) { return 0, 0, 0, true })
	expect(t, "mag dead", r, FaultStuck)
	for axis := 0; axis < 3; axis++ {
		h := NewMagHealth()
		one := func(i int) (float64, float64, float64, bool) {
			v := [3]float64{30 * math.Sin(float64(i)/50), 30 * math.Cos(float64(i)/50), 45}
			for j := range v {
				v[j] += noise(.5)
			}
			v[axis] = 12.3
			return v[0], v[1], v[2], true
		}
		r, _ = run(h, t0, 30, one)
		expect(t, "too early to say", r, FaultNone)
		r, _ = run(h, t0, 100, one)
		expect(t, "one axis stuck while turning", r, FaultStuck)
		if want := fmt.Sprintf("axis %d is stuck at 12.300", axis+1); h.Describe() != want {
			t.Errorf("got %q, want %q", h.Describe(), want)
		}
	}
	r, _ = run(NewGyroHealth(), t0, 100, func(int) (float64, float64, float64, bool) { return .1, .2, .3, true })
	expect(t, "frozen", r, FaultStuck)
	r, _ = run(NewGyroHealth(), t0, 100, func(int) (float64, float64, float64, bool) { return 0, 0, 0, false })
	expect(t, "no data", r, FaultStale)
}

func TestRetryAndRecover(t *testing.T) {
	h := NewMagHealth()
	now := time.Unix(1000, 0)
	start, tries := now, []int{}
	for now.Sub(start) < 4*time.Minute {
		h.Check(now, 0, 0, 0, true)
		if h.ShouldReinit(now) {
			tries = append(tries, int(now.Sub(start).Seconds()))
			h.Reinitialized(now)
			if h.fault == FaultNone {
				t.Fatal("fault must stay set until good data arrives")
			}
		}
		now = now.Add(tick)
	}
	t.Log("retries at seconds:", tries)
	if len(tries) < 6 || len(tries) > 10 {
		t.Error("unexpected retry count")
	}
	r, _ := run(h, now, 700, func(int) (float64, float64, float64, bool) { return 20 + noise(.5), noise(.5), 45 + noise(.5), true })
	expect(t, "recovered", r, FaultNone)
	if h.delay != 0 {
		t.Error("retry delay should start over after 30 s of good data")
	}
}

// Zero must never count as a fault by itself.
func TestZeroIsNormal(t *testing.T) {
	t0 := time.Unix(1000, 0)
	count := func(v float64) float64 { return math.Round(v/0.15) * 0.15 } // magnetometer step, uT
	// Every axis swings through zero again and again, and all of them cross together.
	r, _ := run(NewMagHealth(), t0, 5000, func(i int) (float64, float64, float64, bool) {
		v := 30 * math.Sin(float64(i)/50)
		return count(v + noise(.5)), count(v + noise(.5)), count(v + noise(.5)), true
	})
	expect(t, "magnetometer crossing zero", r, FaultNone)
	// The worst case: held exactly where all three axes are zero, with only sensor noise.
	for i := 0; i < 20; i++ {
		h, now, f := NewMagHealth(), t0, FaultNone
		for j := 0; j < 6000; j++ { // 5 minutes
			if f = h.Check(now, count(noise(.5)), count(noise(.5)), count(noise(.5)), true); f != FaultNone {
				t.Fatal("false alarm at zero:", f)
			}
			now = now.Add(tick)
		}
	}
	// Level flight: two accelerometer axes near zero.
	r, _ = run(NewAccelHealth(), t0, 5000, func(int) (float64, float64, float64, bool) {
		return noise(.002), noise(.002), 1 + noise(.002), true
	})
	expect(t, "level flight", r, FaultNone)
}

// A restart that doesn't help must not make the sensor look healthy for a while.
func TestStuckAxisStaysFaulty(t *testing.T) {
	h, now := NewMagHealth(), time.Unix(1000, 0)
	for i := 0; i < 5000; i++ {
		f := h.Check(now, noise(.5), 7, noise(.5), true)
		if i > 60 && f != FaultStuck {
			t.Fatalf("fault cleared at reading %d", i)
		}
		if h.ShouldReinit(now) {
			h.Reinitialized(now)
		}
		now = now.Add(tick)
	}
}
