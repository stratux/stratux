package sensors

import (
	"errors"
	"fmt"
	"math"
)

// MagCal corrects a raw magnetometer reading: corrected = Matrix * (raw - Offset).
//
// Offset is the hard iron. It depends on everything attached to the box, such as antennas and
// cables. Matrix holds the gain of each axis (the diagonal) and the soft iron (the rest). It belongs
// to the box itself, and stays the same when cables change.
type MagCal struct {
	Offset [3]float64
	Matrix [3][3]float64
	RMS    float64 // spread of the corrected field strength, as a fraction of the field

	// Factory holds the sensitivity values stored in the magnetometer that was calibrated. The driver has
	// applied them before Offset and Matrix. They also identify the chip: a calibration is of no use
	// after the IMU has been replaced.
	Factory  [3]byte
	Lat, Lon float64 // where it was done, to 0.1 degree; used until the GPS knows better
	Date     string
}

func (c MagCal) Apply(m [3]float64) (r [3]float64) {
	for i := range r {
		for j := range m {
			r[i] += c.Matrix[i][j] * (m[j] - c.Offset[j])
		}
	}
	return
}

// AddFactory converts a calibration made from readings without factory values to one for readings that
// include them. gain holds the factory gain of each axis, in the order of the readings.
func (c *MagCal) AddFactory(gain [3]float64, factory [3]byte) {
	for j, g := range gain {
		c.Offset[j] *= g
		for i := range c.Matrix {
			c.Matrix[i][j] /= g
		}
	}
	c.Factory = factory
}

// Round drops digits that mean nothing, to keep stratux.conf short.
func (c *MagCal) Round() {
	to := func(v *float64, n float64) { *v = math.Round(*v*n) / n }
	for i := range c.Offset {
		to(&c.Offset[i], 1e3)
		for j := range c.Matrix[i] {
			to(&c.Matrix[i][j], 1e5)
		}
	}
	to(&c.RMS, 1e4)
	to(&c.Lat, 10)
	to(&c.Lon, 10)
}

// Solved reports whether there is a result at all, good or bad.
func (c MagCal) Solved() bool { return c.Matrix[0][0] != 0 }

const (
	magMinSamples  = 300
	magMaxRMS      = 0.03 // 3% of field strength
	magMaxTurnRMS  = 0.04 // the same, for a single turn with older gains
	magMaxGainDiff = 1.25 // largest gain / smallest gain
	magMinPerFace  = 10   // readings needed near each of the six directions
	magMaxNoise    = 0.06 // readings that jitter more than this, as a fraction of the field, are too noisy
	magMaxSoft     = 0.15 // largest soft iron term compared with the gains
)

// MagSample is one reading taken at the same moment from both sensors, in the same axes.
type MagSample struct {
	Mag   [3]float64 // before any hard iron correction
	Accel [3]float64 // G
}

// MagCollector gathers readings while the user turns the unit on the bench.
type MagCollector struct {
	pts   []MagSample
	noise float64 // jitter of one reading on each axis while still, uT; 0 if not measured
}

// SetNoise tells the fit how much each reading jitters by itself, measured while the unit is still. The
// fit error is then judged without it: noisy readings average out in the fit, but they would make the
// error look large.
func (c *MagCollector) SetNoise(sd float64) { c.noise = sd }

// Noise returns the reading noise as a fraction of the field, after the gains of cal.
func (c *MagCollector) Noise(cal MagCal, field float64) float64 {
	g := (cal.Matrix[0][0] + cal.Matrix[1][1] + cal.Matrix[2][2]) / 3
	return c.noise * g / field
}

// FitError returns the fit error without the reading noise: the two add as squares.
func (c *MagCollector) FitError(cal MagCal, field float64) float64 {
	n := c.Noise(cal, field)
	return math.Sqrt(math.Max(0, cal.RMS*cal.RMS-n*n))
}

func (c *MagCollector) Add(s MagSample) { c.pts = append(c.pts, s) }
func (c *MagCollector) Len() int        { return len(c.pts) }

// AccelCal is the accelerometer's offset on each axis, measured by magcal from the same six sides as the
// magnetometer calibration. It is mostly the chip's own offset from manufacture and mounting, which stays
// put; what changes with temperature and between power ups is for the AHRS to learn in flight, around it.
// Stratux doesn't use it yet.
type AccelCal struct {
	Offset  [3]float64 // g, to be subtracted from the readings
	Chip    string     // "MPU9250" or "ICM20948"
	Factory [3]byte    // the magnetometer's factory values, as in MagCal: they identify the board
	Date    string
}

// FitAccel measures the accelerometer's offset on each axis from the six sides of a calibration: with a
// side up the axis reads +1 g, with it down -1 g, so their average is the offset. Scale isn't measured:
// the unit always wobbles a little while it turns, which makes the scale look about 1% low but cancels out
// of the offset. measured is false for an axis without enough readings on both sides; its offset is 0.
//
// The ICM20948 on the first real board (Dec 21) had offsets of -0.11 to -0.13, -0.06 and -0.04 g.
// Uncorrected, they tilt the accelerometer's idea of down by up to 7 degrees, which the magnetometer checks
// would blame on the magnetometer.
func (c *MagCollector) FitAccel() (offset [3]float64, measured [3]bool) {
	for k := range offset {
		var up, down float64
		var nu, nd int
		for _, p := range c.pts {
			g := math.Sqrt(p.Accel[0]*p.Accel[0] + p.Accel[1]*p.Accel[1] + p.Accel[2]*p.Accel[2])
			switch a := p.Accel[k]; {
			case a > 0.97*g:
				up, nu = up+a, nu+1
			case a < -0.97*g:
				down, nd = down+a, nd+1
			}
		}
		if nu < magMinPerFace || nd < magMinPerFace {
			continue
		}
		up, down = up/float64(nu), down/float64(nd)
		o, s := (up+down)/2, (up-down)/2
		if math.Abs(o) > 0.3 || s < 0.8 || s > 1.2 { // not believable: leave this axis alone
			continue
		}
		offset[k], measured[k] = o, true
	}
	return
}

// CorrectAccel removes an accelerometer offset from all readings.
func (c *MagCollector) CorrectAccel(offset [3]float64) {
	for n := range c.pts {
		for k := range offset {
			c.pts[n].Accel[k] -= offset[k]
		}
	}
}

// Solve finds the offset, gains and soft iron that put every reading on a sphere
// whose radius is the local field strength (from the WMM, in the unit of the readings).
//
// It fits twice. The unit never turns at a steady speed, so some directions have far more
// readings than others. The second fit gives every direction the same say.
func (c *MagCollector) Solve(field float64) (cal MagCal, err error) {
	if field <= 0 {
		return cal, errors.New("field strength must be positive")
	}
	if len(c.pts) < magMinSamples {
		return cal, fmt.Errorf("only %d readings, need %d: keep turning the unit", len(c.pts), magMinSamples)
	}
	w := make([]float64, len(c.pts))
	for i := range w {
		w[i] = 1
	}
	if cal, err = c.fit(field, w); err != nil {
		return cal, err
	}
	c.balance(cal, w)
	if cal, err = c.fit(field, w); err != nil {
		return cal, err
	}
	return cal, c.check(&cal, field, w)
}

// balance divides the sphere into 150 patches and gives each patch the same total weight.
func (c *MagCollector) balance(cal MagCal, w []float64) {
	const n = 5 // patches along each edge of each cube face
	cell := make([]int, len(c.pts))
	var count [6 * n * n]int
	for i, p := range c.pts {
		q := cal.Apply(p.Mag)
		k := 0
		for j := range q {
			if math.Abs(q[j]) > math.Abs(q[k]) {
				k = j
			}
		}
		big := math.Abs(q[k])
		at := func(v float64) int { return int(math.Min(n-1, (v/big+1)/2*n)) }
		face := 2 * k
		if q[k] < 0 {
			face++
		}
		cell[i] = (face*n+at(q[(k+1)%3]))*n + at(q[(k+2)%3])
		count[cell[i]]++
	}
	for i := range w {
		w[i] = 1 / math.Max(3, float64(count[cell[i]])) // a patch with 1 or 2 readings counts for less
	}
}

func (c *MagCollector) fit(field float64, w []float64) (cal MagCal, err error) {
	// Work in centered, scaled numbers so the arithmetic stays accurate.
	var mid [3]float64
	lo, hi := c.pts[0].Mag, c.pts[0].Mag
	for _, s := range c.pts {
		for i, v := range s.Mag {
			lo[i] = math.Min(lo[i], v)
			hi[i] = math.Max(hi[i], v)
		}
	}
	scale := 0.0
	for i := range mid {
		mid[i] = (lo[i] + hi[i]) / 2
		scale = math.Max(scale, (hi[i]-lo[i])/2)
	}
	if scale == 0 {
		return cal, errors.New("readings never changed: the magnetometer may not be running")
	}
	noSphere := errors.New("readings don't form a sphere: turn the unit through more directions")

	// Weighted least squares fit of an ellipsoid:
	// ax² + by² + cz² + 2dxy + 2exz + 2fyz + 2gx + 2hy + 2iz = 1.
	a := make([][]float64, 9)
	for i := range a {
		a[i] = make([]float64, 10)
	}
	for n, s := range c.pts {
		x, y, z := (s.Mag[0]-mid[0])/scale, (s.Mag[1]-mid[1])/scale, (s.Mag[2]-mid[2])/scale
		r := [10]float64{x * x, y * y, z * z, 2 * x * y, 2 * x * z, 2 * y * z, 2 * x, 2 * y, 2 * z, 1}
		for i := range a {
			for j := range a[i] {
				a[i][j] += w[n] * r[i] * r[j]
			}
		}
	}
	s, ok := solveLinear(a)
	if !ok {
		return cal, noSphere
	}
	shape := [3][3]float64{{s[0], s[3], s[4]}, {s[3], s[1], s[5]}, {s[4], s[5], s[2]}}
	linear := [3]float64{s[6], s[7], s[8]}

	// The center is where the slope is zero.
	center, ok := solveLinear([][]float64{
		{shape[0][0], shape[0][1], shape[0][2], -linear[0]},
		{shape[1][0], shape[1][1], shape[1][2], -linear[1]},
		{shape[2][0], shape[2][1], shape[2][2], -linear[2]},
	})
	if !ok {
		return cal, noSphere
	}
	k := 1.0
	for i := range linear {
		k -= linear[i] * center[i]
	}

	// The matrix that turns the ellipsoid into a sphere is the square root of its shape.
	val, vec := eigen(shape)
	for e := range val {
		if val[e] <= 0 || k <= 0 {
			return MagCal{}, noSphere
		}
		for i := 0; i < 3; i++ {
			for j := 0; j < 3; j++ {
				cal.Matrix[i][j] += vec[i][e] * vec[j][e] * math.Sqrt(val[e]/k) * field / scale
			}
		}
	}
	for i := range center {
		cal.Offset[i] = mid[i] + scale*center[i]
	}
	return cal, nil
}

// check fills in cal.RMS and refuses a result that should not be used.
func (c *MagCollector) check(cal *MagCal, field float64, w []float64) error {
	var sum, total float64
	var faces [6]int
	for n, p := range c.pts {
		q := cal.Apply(p.Mag)
		m := math.Sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2])
		sum += w[n] * (m/field - 1) * (m/field - 1)
		total += w[n]
		for i := range q {
			if q[i] > 0.8*m {
				faces[2*i]++
			} else if q[i] < -0.8*m {
				faces[2*i+1]++
			}
		}
	}
	cal.RMS = math.Sqrt(sum / total)
	for i, n := range faces {
		if n < magMinPerFace {
			return fmt.Errorf("not enough readings in direction %s", [6]string{"+X", "-X", "+Y", "-Y", "+Z", "-Z"}[i])
		}
	}
	m := cal.Matrix
	gmin := math.Min(m[0][0], math.Min(m[1][1], m[2][2]))
	gmax := math.Max(m[0][0], math.Max(m[1][1], m[2][2]))
	if gmax/gmin > magMaxGainDiff {
		return fmt.Errorf("axis gains differ by %.0f%%: look for metal or magnets nearby", 100*(gmax/gmin-1))
	}
	if soft := math.Max(math.Abs(m[0][1]), math.Max(math.Abs(m[0][2]), math.Abs(m[1][2]))) / gmin; soft > magMaxSoft {
		return fmt.Errorf("soft iron of %.0f%% is too large: look for metal close to the unit", 100*soft)
	}
	if n := c.Noise(*cal, field); n > magMaxNoise {
		return fmt.Errorf("the readings jitter by %.1f%% while still: too noisy; look for a motor or power supply nearby", 100*n)
	}
	if e := c.FitError(*cal, field); e > magMaxRMS {
		return fmt.Errorf("fit error %.1f%% is too large: move away from metal, magnets and the fan", 100*e)
	}
	return nil
}

// Inclination returns the dip angle in degrees (positive = field points down), from the
// corrected magnetometer and the accelerometer, with the unit at rest. Both must use the
// same axes. The accelerometer reads +1 G on the axis that points UP.
// It doesn't need to know which way is north, so it's a check that is independent of the fit.
func Inclination(mag, accel [3]float64) float64 {
	var dot, mm, aa float64
	for i := range mag {
		dot += mag[i] * accel[i]
		mm += mag[i] * mag[i]
		aa += accel[i] * accel[i]
	}
	return -math.Asin(dot/math.Sqrt(mm*aa)) * 180 / math.Pi
}

// Dip measures the inclination at every reading taken with the unit steady or turning slowly.
// The true value is the same in every position, so a large spread means that the
// magnetometer's axes don't match the accelerometer's.
func (c *MagCollector) Dip(cal MagCal) (mean, spread float64, n int) {
	return c.dip(cal, axisMap{{0, 1}, {1, 1}, {2, 1}})
}

// SideResult is the check of one full turn with the same side of the unit up.
type SideResult struct {
	Up     string  // "+X", "-X" ... the axis that pointed up
	Center float64 // how far this turn's own circle is from where it should be, in the unit of the field
}

// sideUp returns which of the six sides points up (+X, -X, +Y, -Y, +Z, -Z), or -1 if none
// does clearly or the unit is being moved too quickly to tell.
func (s MagSample) sideUp() int {
	g := math.Sqrt(s.Accel[0]*s.Accel[0] + s.Accel[1]*s.Accel[1] + s.Accel[2]*s.Accel[2])
	if math.Abs(g-1) > 0.05 {
		return -1
	}
	for i, a := range s.Accel {
		if a > 0.95*g {
			return 2 * i
		} else if a < -0.95*g {
			return 2*i + 1
		}
	}
	return -1
}

// SideUp returns the side that pointed up for most of the time ("+X" ... "-Z"), or "" if none did.
func (c *MagCollector) SideUp() string {
	var count [6]int
	for _, s := range c.pts {
		if i := s.sideUp(); i >= 0 {
			count[i]++
		}
	}
	for i, n := range count {
		if 2*n > len(c.pts) {
			return [6]string{"+X", "-X", "+Y", "-Y", "+Z", "-Z"}[i]
		}
	}
	return ""
}

// CheckSides looks at each side that was turned through a full circle. After correction, the level
// part of the field must circle around zero. If it doesn't for one side, something magnetic moved
// or was close during that turn, and only that turn has to be repeated.
//
// Each side is judged by a fit made without it, so that a bad turn can't hide by pulling the
// result toward itself. That needs all six sides; with fewer, it returns nothing.
func (c *MagCollector) CheckSides(field, dip float64) (res []SideResult) {
	for side := 0; side < 6; side++ {
		var rest, turn MagCollector
		for _, s := range c.pts {
			if s.sideUp() == side {
				turn.Add(s)
			} else {
				rest.Add(s)
			}
		}
		cal, err := rest.Solve(field)
		if err != nil && !cal.Solved() {
			return nil
		}
		center, ok := turn.circleCenter(cal, side/2, field*math.Sin(dip*math.Pi/180))
		if !ok {
			return nil
		}
		res = append(res, SideResult{[]string{"+", "-"}[side%2] + "XYZ"[side/2:side/2+1], center})
	}
	return
}

// circleCenter returns how far the level field's circle is from zero, for readings with axis k
// vertical. It reports false if the readings don't go all the way around.
func (c *MagCollector) circleCenter(cal MagCal, k int, down float64) (d float64, ok bool) {
	if len(c.pts) == 0 {
		return 0, false
	}
	pts := make([][2]float64, len(c.pts))
	lo, hi := [2]float64{math.Inf(1), math.Inf(1)}, [2]float64{math.Inf(-1), math.Inf(-1)}
	for n, s := range c.pts {
		g := math.Sqrt(s.Accel[0]*s.Accel[0] + s.Accel[1]*s.Accel[1] + s.Accel[2]*s.Accel[2])
		q := cal.Apply(s.Mag)
		for i := range q {
			q[i] += down * s.Accel[i] / g // take out the vertical field
		}
		pts[n] = [2]float64{q[(k+1)%3], q[(k+2)%3]}
		for i, v := range pts[n] {
			lo[i], hi[i] = math.Min(lo[i], v), math.Max(hi[i], v)
		}
	}

	// Give each 30 degrees of turn the same weight, so that time spent standing still doesn't count.
	mid := [2]float64{(lo[0] + hi[0]) / 2, (lo[1] + hi[1]) / 2}
	sector := func(p [2]float64) int {
		return int((math.Atan2(p[1]-mid[1], p[0]-mid[0])+math.Pi)/(2*math.Pi)*12) % 12
	}
	var count [12]float64
	for _, p := range pts {
		count[sector(p)]++
	}
	for _, n := range count {
		if n == 0 {
			return 0, false
		}
	}

	// Least squares circle: x² + y² = 2ax + 2by + c, with its center at (a, b).
	var sx, sy, sz, sxx, sxy, syy, sxz, syz float64
	for _, p := range pts {
		w := 1 / (12 * count[sector(p)]) // all weights together are 1
		x, y := p[0]-mid[0], p[1]-mid[1]
		z := x*x + y*y
		sx, sy, sz = sx+w*x, sy+w*y, sz+w*z
		sxx, sxy, syy = sxx+w*x*x, sxy+w*x*y, syy+w*y*y
		sxz, syz = sxz+w*x*z, syz+w*y*z
	}
	sxx, sxy, syy = sxx-sx*sx, sxy-sx*sy, syy-sy*sy
	sxz, syz = (sxz-sx*sz)/2, (syz-sy*sz)/2
	det := sxx*syy - sxy*sxy
	if det < 1e-9 {
		return 0, false
	}
	return math.Hypot(mid[0]+(sxz*syy-syz*sxy)/det, mid[1]+(syz*sxx-sxz*sxy)/det), true
}

// axisMap says which magnetometer axis, and which sign, belongs to each accelerometer axis.
type axisMap [3]struct {
	axis int
	sign float64
}

func (m axisMap) String() (s string) {
	for i, a := range m {
		sign := "+"
		if a.sign < 0 {
			sign = "-"
		}
		s += fmt.Sprintf("%c=%s%c ", "XYZ"[i], sign, "XYZ"[a.axis])
	}
	return s[:len(s)-1]
}

func (c *MagCollector) dip(cal MagCal, am axisMap) (mean, spread float64, n int) {
	var sum, sq float64
	for _, s := range c.pts {
		g := math.Sqrt(s.Accel[0]*s.Accel[0] + s.Accel[1]*s.Accel[1] + s.Accel[2]*s.Accel[2])
		if math.Abs(g-1) > 0.05 {
			continue // being moved too quickly to know which way is down
		}
		q := cal.Apply(s.Mag)
		var m [3]float64
		for i := range m {
			m[i] = am[i].sign * q[am[i].axis]
		}
		d := Inclination(m, s.Accel)
		sum += d
		sq += d * d
		n++
	}
	if n == 0 {
		return 0, 180, 0
	}
	mean = sum / float64(n)
	return mean, math.Sqrt(math.Max(0, sq/float64(n)-mean*mean)), n
}

// BestAxes tries all 48 ways the magnetometer could be mounted and returns the one with the
// steadiest inclination. If the driver is right, the answer is "X=+X Y=+Y Z=+Z".
func (c *MagCollector) BestAxes(cal MagCal, wantDip float64) (best string, mean, spread float64) {
	spread = math.Inf(1)
	for _, p := range [][3]int{{0, 1, 2}, {0, 2, 1}, {1, 0, 2}, {1, 2, 0}, {2, 0, 1}, {2, 1, 0}} {
		for bits := 0; bits < 8; bits++ {
			var am axisMap
			for i := range am {
				am[i].axis = p[i]
				am[i].sign = 1 - 2*float64(bits>>i&1)
			}
			m, sp, n := c.dip(cal, am)
			if n > 0 && m*wantDip > 0 && sp < spread {
				best, mean, spread = am.String(), m, sp
			}
		}
	}
	return
}

// SolveOffset finds new offsets from one full turn with the unit in its normal position, and keeps the
// gains and soft iron of an earlier calibration. Use it after anything attached to the unit has changed,
// and in the airplane. field and dip are the local strength and inclination from the WMM.
func (c *MagCollector) SolveOffset(old MagCal, field, dip float64) (cal MagCal, err error) {
	cal = old
	down := field * math.Sin(dip*math.Pi/180)
	var pts, ups [][3]float64
	for _, s := range c.pts {
		g := math.Sqrt(s.Accel[0]*s.Accel[0] + s.Accel[1]*s.Accel[1] + s.Accel[2]*s.Accel[2])
		if math.Abs(g-1) > 0.05 {
			continue
		}
		pts = append(pts, s.Mag)
		ups = append(ups, [3]float64{s.Accel[0] / g, s.Accel[1] / g, s.Accel[2] / g})
	}
	if len(pts) < magMinSamples/3 {
		return old, fmt.Errorf("only %d steady readings, need %d: turn more slowly", len(pts), magMinSamples/3)
	}

	// The most vertical axis; the other two show how far the unit has turned.
	var mean [3]float64
	for _, u := range ups {
		for i := range mean {
			mean[i] += math.Abs(u[i])
		}
	}
	k := 0
	for i := range mean {
		if mean[i] > mean[k] {
			k = i
		}
	}

	var sum float64
	for try := 0; try < 20; try++ {
		// Give each 30 degrees of turn the same weight.
		var lo, hi [2]float64
		level := make([][2]float64, len(pts))
		for n, p := range pts {
			q := cal.Apply(p)
			for i := range q {
				q[i] += down * ups[n][i]
			}
			level[n] = [2]float64{q[(k+1)%3], q[(k+2)%3]}
			for i, v := range level[n] {
				if n == 0 {
					lo[i], hi[i] = v, v
				}
				lo[i], hi[i] = math.Min(lo[i], v), math.Max(hi[i], v)
			}
		}
		var count [12]float64
		sector := make([]int, len(pts))
		for n, p := range level {
			angle := math.Atan2(p[1]-(lo[1]+hi[1])/2, p[0]-(lo[0]+hi[0])/2)
			sector[n] = int((angle+math.Pi)/(2*math.Pi)*12) % 12
			count[sector[n]]++
		}
		for _, n := range count {
			if n == 0 {
				return old, errors.New("that wasn't a full circle: keep turning")
			}
		}

		// One Gauss-Newton step. The strength and the vertical part of the field must both be right.
		a := [][]float64{make([]float64, 4), make([]float64, 4), make([]float64, 4)}
		sum = 0
		for n, p := range pts {
			w := 1 / (12 * count[sector[n]])
			q := cal.Apply(p)
			size := math.Sqrt(q[0]*q[0] + q[1]*q[1] + q[2]*q[2])
			var strength, vertical [3]float64 // how much each offset changes them
			v := down
			for i := range q {
				v += q[i] * ups[n][i]
				for j := range q {
					strength[j] -= q[i] / size * cal.Matrix[i][j]
					vertical[j] -= ups[n][i] * cal.Matrix[i][j]
				}
			}
			sum += w * (size - field) * (size - field)
			for i := range a {
				for j := range a {
					a[i][j] += w * (strength[i]*strength[j] + vertical[i]*vertical[j])
				}
				a[i][3] -= w * (strength[i]*(size-field) + vertical[i]*v)
			}
		}
		step, ok := solveLinear(a)
		if !ok {
			return old, errors.New("that wasn't a full circle: keep turning")
		}
		for i := range step {
			cal.Offset[i] += step[i]
		}
		if math.Abs(step[0])+math.Abs(step[1])+math.Abs(step[2]) < 1e-6*field {
			break
		}
	}
	// With the offset known, check again that the readings really go all the way around.
	var seen [12]bool
	for n, p := range pts {
		q := cal.Apply(p)
		for i := range q {
			q[i] += down * ups[n][i]
		}
		seen[int((math.Atan2(q[(k+2)%3], q[(k+1)%3])+math.Pi)/(2*math.Pi)*12)%12] = true
	}
	for _, ok := range seen {
		if !ok {
			return old, errors.New("that wasn't a full circle: keep turning")
		}
	}
	cal.RMS = math.Sqrt(sum) / field
	if !(c.FitError(cal, field) < magMaxTurnRMS) { // also catches NaN
		return old, fmt.Errorf("fit error %.1f%% is too large: something magnetic is close, or moved", 100*c.FitError(cal, field))
	}
	return cal, nil
}

// solveLinear solves n equations, one per row with the answer in the last column, by Gaussian
// elimination with pivoting. It changes a.
func solveLinear(a [][]float64) (x []float64, ok bool) {
	n := len(a)
	for c := 0; c < n; c++ {
		p := c
		for r := c + 1; r < n; r++ {
			if math.Abs(a[r][c]) > math.Abs(a[p][c]) {
				p = r
			}
		}
		if !(math.Abs(a[p][c]) > 1e-9) {
			return nil, false
		}
		a[c], a[p] = a[p], a[c]
		for r := c + 1; r < n; r++ {
			f := a[r][c] / a[c][c]
			for j := c; j <= n; j++ {
				a[r][j] -= f * a[c][j]
			}
		}
	}
	x = make([]float64, n)
	for i := n - 1; i >= 0; i-- {
		x[i] = a[i][n]
		for j := i + 1; j < n; j++ {
			x[i] -= a[i][j] * x[j]
		}
		x[i] /= a[i][i]
	}
	return x, true
}

// eigen returns the eigenvalues of a symmetric matrix, and the eigenvectors as columns (Jacobi's method).
func eigen(a [3][3]float64) (val [3]float64, vec [3][3]float64) {
	vec = [3][3]float64{{1, 0, 0}, {0, 1, 0}, {0, 0, 1}}
	for sweep := 0; sweep < 30; sweep++ {
		for p := 0; p < 2; p++ {
			for q := p + 1; q < 3; q++ {
				if math.Abs(a[p][q]) < 1e-15 {
					continue
				}
				s, c := math.Sincos(0.5 * math.Atan2(2*a[p][q], a[q][q]-a[p][p]))
				for k := 0; k < 3; k++ {
					a[k][p], a[k][q] = c*a[k][p]-s*a[k][q], s*a[k][p]+c*a[k][q]
				}
				for k := 0; k < 3; k++ {
					a[p][k], a[q][k] = c*a[p][k]-s*a[q][k], s*a[p][k]+c*a[q][k]
				}
				for k := 0; k < 3; k++ {
					vec[k][p], vec[k][q] = c*vec[k][p]-s*vec[k][q], s*vec[k][p]+c*vec[k][q]
				}
			}
		}
	}
	return [3]float64{a[0][0], a[1][1], a[2][2]}, vec
}
