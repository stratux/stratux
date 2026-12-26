package sensors

import (
	"math"
	"math/rand"
	"strings"
	"testing"
)

// still makes samples of a unit that sits flat, with gyro bias (0.3, -0.5, 0.2) deg/s, turning at rate deg/s
// about axis (0 = roll, 2 = yaw) and with the gyro noise given.
func still(n int, axis int, rate, gyroNoise float64, magOK bool) []StillSample {
	s := make([]StillSample, n)
	for k := range s {
		ang := rate * float64(k) * 0.05 * math.Pi / 180
		sn, c := math.Sincos(ang)
		var a, m [3]float64
		up, field := [3]float64{0, 0, -1}, [3]float64{20, 0, 47.4}
		// turn both vectors about the axis
		rot := func(v [3]float64) (r [3]float64) {
			i, j := (axis+1)%3, (axis+2)%3
			r = v
			r[i], r[j] = c*v[i]-sn*v[j], sn*v[i]+c*v[j]
			return
		}
		a, m = rot(up), rot(field)
		var g [3]float64
		g[axis] = rate
		bias := [3]float64{0.3, -0.5, 0.2}
		for i := range g {
			g[i] += bias[i] + rand.NormFloat64()*gyroNoise
			a[i] += rand.NormFloat64() * 0.002
			m[i] += rand.NormFloat64() * 0.3
		}
		s[k] = StillSample{G: g, A: a, M: m, MagOK: magOK}
	}
	return s
}

func TestStillAverage(t *testing.T) {
	g, a, err := StillAverage(still(100, 0, 0, 0.05, true))
	if err != nil {
		t.Fatal(err)
	}
	if math.Abs(g[0]-0.3) > 0.03 || math.Abs(g[1]+0.5) > 0.03 || math.Abs(g[2]-0.2) > 0.03 {
		t.Error("bias", g)
	}
	if math.Abs(a[2]+1) > 0.01 {
		t.Error("accel", a)
	}
}

func TestStillAverageSeesMotion(t *testing.T) {
	for _, c := range []struct {
		name  string
		s     []StillSample
		error string
	}{
		{"too few", still(30, 0, 0, 0.05, true), "only 30"},
		{"shaking", still(100, 0, 0, 1, true), "gyro is changing"},
		{"slow roll", still(100, 0, 0.5, 0.05, true), "gravity turned"},
		{"slow yaw", still(100, 2, 1.5, 0.05, true), "magnetic field turned"},
	} {
		_, _, err := StillAverage(c.s)
		if err == nil || !strings.Contains(err.Error(), c.error) {
			t.Errorf("%s: %v", c.name, err)
		}
	}
	// Without the magnetometer, a slow yaw can't be seen. That is a known limit.
	if _, _, err := StillAverage(still(100, 2, 0.5, 0.05, false)); err != nil {
		t.Error("yaw without magnetometer:", err)
	}
	s := still(100, 0, 0, 0.05, true)
	for i := range s {
		s[i].A[2] = -0.7
	}
	if _, _, err := StillAverage(s); err == nil || !strings.Contains(err.Error(), "not 1 g") {
		t.Error("weak gravity:", err)
	}
}

func TestCheckGyroBias(t *testing.T) {
	if CheckGyroBias([3]float64{0.3, -2, 1}) != nil {
		t.Error("a normal bias was refused")
	}
	if CheckGyroBias([3]float64{0.27, -5.55, -1.47}) != nil { // the first ICM20948 board, Dec 22
		t.Error("the ICM20948's real bias was refused")
	}
	if CheckGyroBias([3]float64{250, 0.1, 0.2}) == nil {
		t.Error("a pegged gyro was accepted")
	}
}
