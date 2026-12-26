package sensors

import (
	"math"
	"math/rand"
	"testing"
)

const field = 51.877 // uT

var (
	trueOffset = [3]float64{31, -12.5, 48}
	trueMatrix = [3][3]float64{{1.26, 0.045, -0.04}, {0.045, 1.28, 0.035}, {-0.04, 0.035, 1.18}} // like a real unit
	trueGain   = [3]float64{1.26, 1.28, 1.18}
)

// rawField returns what the sensor reads in a given field.
func rawField(v [3]float64) (m [3]float64) {
	x, _ := solveLinear([][]float64{
		{trueMatrix[0][0], trueMatrix[0][1], trueMatrix[0][2], v[0]},
		{trueMatrix[1][0], trueMatrix[1][1], trueMatrix[1][2], v[1]},
		{trueMatrix[2][0], trueMatrix[2][1], trueMatrix[2][2], v[2]},
	})
	for i := range m {
		m[i] = x[i] + trueOffset[i]
	}
	return
}

// bench imitates a person: each side down in turn, one full turn on each, with wobble.
// With jerky set, the speed changes constantly and the unit often stops.
func bench(seed int64, sides int, jerky bool, noise float64) *MagCollector {
	r := rand.New(rand.NewSource(seed))
	c := &MagCollector{}
	world := [3]float64{19.411, 5.165, -47.831} // X north, Y east, Z up (left-handed; only dot products matter)
	for side := 0; side < sides; side++ {
		angle, speed := 0.0, 25.0
		for angle < 360 {
			if jerky && r.Float64() < 0.05 {
				speed = [5]float64{0, 1, 5, 40, 120}[r.Intn(5)]
			}
			angle += speed * 0.05
			wob := 8 * math.Pi / 180
			// up, and one level direction, in unit axes
			k := side / 2
			sg := 1 - 2*float64(side%2)
			var up, n, e [3]float64
			up[k] = sg
			up[(k+1)%3] = wob * math.Sin(angle/40)
			up[(k+2)%3] = wob * math.Cos(angle/23)
			up = unit(up)
			s, co := math.Sincos(angle * math.Pi / 180)
			n[(k+1)%3], n[(k+2)%3] = co, s
			d := n[0]*up[0] + n[1]*up[1] + n[2]*up[2]
			for i := range n {
				n[i] -= d * up[i]
			}
			n = unit(n)
			e = [3]float64{up[1]*n[2] - up[2]*n[1], up[2]*n[0] - up[0]*n[2], up[0]*n[1] - up[1]*n[0]}
			var m MagSample
			var v [3]float64
			for i := range n {
				v[i] = n[i]*world[0] + e[i]*world[1] + up[i]*world[2]
			}
			m.Mag = rawField(v)
			for i := range n {
				m.Mag[i] += r.NormFloat64() * noise
				m.Accel[i] = up[i] + r.NormFloat64()*0.003
			}
			c.Add(m)
		}
	}
	return c
}

func unit(v [3]float64) [3]float64 {
	m := math.Sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2])
	return [3]float64{v[0] / m, v[1] / m, v[2] / m}
}

func worst(cal MagCal) (off, gain float64) {
	for i := range trueOffset {
		off = math.Max(off, math.Abs(cal.Offset[i]-trueOffset[i]))
		gain = math.Max(gain, math.Abs(cal.Matrix[i][i]/trueGain[i]-1))
		for j := range trueOffset {
			gain = math.Max(gain, math.Abs(cal.Matrix[i][j]-trueMatrix[i][j]))
		}
	}
	return
}

func TestMagCal(t *testing.T) {
	for _, jerky := range []bool{false, true} {
		var off, gain float64
		for seed := int64(0); seed < 50; seed++ {
			c := bench(seed, 6, jerky, 0.6)
			cal, err := c.Solve(field)
			if err != nil {
				t.Fatal(err)
			}
			o, g := worst(cal)
			off, gain = math.Max(off, o), math.Max(gain, g)
			mean, spread, _ := c.Dip(cal)
			if math.Abs(mean-67.22) > 1 || spread > 2 {
				t.Errorf("inclination %.1f, spread %.1f", mean, spread)
			}
			if best, _, _ := c.BestAxes(cal, 67); best != "X=+X Y=+Y Z=+Z" {
				t.Error("axes", best)
			}
		}
		t.Logf("jerky=%v, worst of 50 runs: offset off by %.2f uT, gain by %.2f%%", jerky, off, 100*gain)
		if off > 0.5 || gain > 0.015 {
			t.Error("not accurate enough")
		}
	}
}

func TestMagCalRefuses(t *testing.T) {
	for _, x := range []struct {
		name string
		c    *MagCollector
	}{
		{"only 5 sides", bench(1, 5, false, 0.6)},
		{"one flat turn", bench(1, 1, false, 0.6)},
		{"noisy place", bench(1, 6, false, 4)},
	} {
		_, err := x.c.Solve(field)
		t.Log(x.name, "->", err)
		if err == nil {
			t.Error(x.name, "should be refused")
		}
	}
}

// A wrong axis still gives a perfect sphere. Only the accelerometer can reveal it.
func TestWrongAxes(t *testing.T) {
	c := bench(1, 6, false, 0.6)
	for i, p := range c.pts {
		c.pts[i].Mag = [3]float64{p.Mag[1], p.Mag[0], -p.Mag[2]}
	}
	cal, err := c.Solve(field)
	if err != nil {
		t.Fatal(err)
	}
	mean, spread, _ := c.Dip(cal)
	best, _, bs := c.BestAxes(cal, 67)
	t.Logf("fit error %.1f%%, inclination %.1f +/- %.1f; best axes %s (+/- %.1f)", 100*cal.RMS, mean, spread, best, bs)
	if spread < 10 || best != "X=+Y Y=+X Z=-Z" {
		t.Error("wrong axes not detected")
	}
}

func TestInclination(t *testing.T) {
	// X north, Y east, Z down; level, so the accelerometer reads -1 on Z.
	if d := Inclination([3]float64{19411, 5165, 47831}, [3]float64{0, 0, -1}); math.Abs(d-67.2202) > .001 {
		t.Error("inclination", d)
	}
}

// Something magnetic near the unit during one turn must be blamed on that turn.
func TestCheckSides(t *testing.T) {
	worst := 0.0
	if r := bench(1, 5, true, 0.6).CheckSides(field, 67.22); r != nil {
		t.Error("five sides can't be judged, got", r)
	}
	for seed := int64(0); seed < 30; seed++ {
		c := bench(seed, 6, true, 0.6)
		r := c.CheckSides(field, 67.22)
		if len(r) != 6 {
			t.Fatal("sides checked:", r)
		}
		for _, x := range r {
			worst = math.Max(worst, x.Center)
		}
		// The same data with 6 uT of disturbance while -Z was up.
		for i, p := range c.pts {
			if p.Accel[2] < -0.9 {
				c.pts[i].Mag[1] += 6 / trueGain[1]
			}
		}
		big, second := SideResult{}, 0.0
		for _, x := range c.CheckSides(field, 67.22) {
			if x.Center > big.Center {
				big, second = x, big.Center
			} else if x.Center > second {
				second = x.Center
			}
		}
		if big.Up != "-Z" || big.Center < 3 || big.Center < 1.5*second {
			t.Error("disturbed turn not found:", big, second)
		}
	}
	t.Logf("clean turns: off center by at most %.2f uT", worst)
	if worst > 1.5 {
		t.Error("too sensitive")
	}
}

// New offsets from one flat turn, after something was plugged in.
func TestSolveOffset(t *testing.T) {
	worst := 0.0
	for seed := int64(0); seed < 30; seed++ {
		cal, err := bench(seed, 6, true, 0.6).Solve(field)
		if err != nil {
			t.Fatal(err)
		}
		shift := [3]float64{-5, 3, -4}
		turn := &MagCollector{}
		for _, p := range bench(seed+100, 6, true, 0.6).pts {
			if p.sideUp() == 5 {
				for i := range shift {
					p.Mag[i] += shift[i]
				}
				turn.Add(p)
			}
		}
		got, err := turn.SolveOffset(cal, field, 67.22)
		if err != nil {
			t.Fatal(err)
		}
		for i := range shift {
			worst = math.Max(worst, math.Abs(got.Offset[i]-trueOffset[i]-shift[i]))
		}
		half := &MagCollector{}
		for _, p := range turn.pts {
			if q := got.Apply(p.Mag); q[0] > -5 { // a bit more than half a turn
				half.Add(p)
			}
		}
		if res, err := half.SolveOffset(cal, field, 67.22); err == nil || res != cal {
			t.Error("part of a turn must be refused and must keep the old calibration")
		}
	}
	t.Logf("worst offset error after one turn: %.2f uT", worst)
	if worst > 0.8 {
		t.Error("not accurate enough")
	}
}

// Readings as noisy as the ICM20948's on the first board (Dec 21) average out in the fit, but they used to
// make the fit error too large. With the noise measured, it is judged without it.
func TestMagCalNoisyReadings(t *testing.T) {
	const noise = 2.0 // uT on each axis, as magcal sees it after averaging
	var off, gain float64
	for seed := int64(0); seed < 20; seed++ {
		c := bench(seed, 6, false, noise)
		if _, err := c.Solve(field); err == nil {
			t.Fatal("without the noise measured, this should be refused")
		}
		c.SetNoise(noise)
		cal, err := c.Solve(field)
		if err != nil {
			t.Fatal(err)
		}
		if e := c.FitError(cal, field); e > 0.02 { // a little noise is left in the fit itself
			t.Errorf("fit error without noise %.1f%%", 100*e)
		}
		o, g := worst(cal)
		off, gain = math.Max(off, o), math.Max(gain, g)
	}
	t.Logf("worst of 20 runs: offset off by %.2f uT, gain by %.2f%%", off, 100*gain)
	if off > 1 || gain > 0.03 {
		t.Error("not accurate enough")
	}
	c := bench(1, 6, false, 4)
	c.SetNoise(4)
	if _, err := c.Solve(field); err == nil {
		t.Error("much noisier readings should still be refused")
	} else {
		t.Log(err)
	}
}

// An accelerometer with offsets like the first ICM20948's spoils the inclination check until corrected.
func TestFitAccel(t *testing.T) {
	c := bench(3, 6, false, 0.6)
	want := [3]float64{-0.114, -0.060, -0.042}
	wantScale := [3]float64{0.984, 0.991, 0.994}
	for n := range c.pts {
		for k := range want {
			c.pts[n].Accel[k] = c.pts[n].Accel[k]*wantScale[k] + want[k]
		}
	}
	cal, err := c.Solve(field)
	if err != nil {
		t.Fatal(err)
	}
	_, before, _ := c.Dip(cal)
	off, measured := c.FitAccel()
	for k := range want {
		if math.Abs(off[k]-want[k]) > 0.005 || !measured[k] {
			t.Errorf("axis %d: offset %.4f measured %v, want %.4f", k+1, off[k], measured[k], want[k])
		}
	}
	c.CorrectAccel(off)
	mean, after, _ := c.Dip(cal)
	t.Logf("inclination spread %.1f before, %.1f after; mean %.1f", before, after, mean)
	if after > 1 || before < 2 || math.Abs(mean-67.22) > 1 {
		t.Error("the correction didn't help")
	}
	// Only one side: nothing can be measured, so nothing changes.
	one := bench(3, 1, false, 0.6)
	if o, m := one.FitAccel(); o != [3]float64{} || m != [3]bool{} {
		t.Error("one side:", o, m)
	}
}
