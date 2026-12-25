package sensors

import (
	"fmt"
	"math"
)

// StillSample is one IMU reading taken while the unit should be standing still.
type StillSample struct {
	G, A, M [3]float64 // gyro deg/s, accel g, magnetometer uT
	MagOK   bool
}

const (
	stillMinSamples = 60   // 3 s at 20 Hz
	stillGyroSD     = 0.3  // deg/s, each axis
	stillAccelSD    = 0.01 // g, of the strength
	stillGravity    = 0.15 // g; the strength must be this close to 1
	stillTurn       = 0.3  // degrees that gravity may turn during the samples
	stillMagTurn    = 1.0  // the same for the magnetic field, which is noisier; the readings may be uncorrected
	MaxGyroBias     = 10.0 // deg/s; the ICM20948 on the first board had 5 to 5.75 (Dec 22); pegged is 250
)

// StillAverage returns the average gyro and accelerometer readings, or an error if they show that the unit
// moved. A slow, steady turn can't be seen in the gyro's own noise, so this also checks that gravity and,
// if the magnetometer works, the magnetic field kept their direction. Gravity can't see a turn about the
// vertical; the magnetometer can.
func StillAverage(s []StillSample) (g, a [3]float64, err error) {
	if len(s) < stillMinSamples {
		return g, a, fmt.Errorf("only %d readings", len(s))
	}
	n := float64(len(s))
	var g2 [3]float64
	var strength, strength2 float64
	magOK := true
	for _, x := range s {
		for i := range g {
			g[i] += x.G[i] / n
			g2[i] += x.G[i] * x.G[i] / n
			a[i] += x.A[i] / n
		}
		l := norm(x.A)
		strength += l / n
		strength2 += l * l / n
		magOK = magOK && x.MagOK
	}
	for i := range g {
		if sd := math.Sqrt(math.Max(0, g2[i]-g[i]*g[i])); sd > stillGyroSD {
			return g, a, fmt.Errorf("the gyro is changing (axis %d varies by %.2f deg/s): the unit is moving", i+1, sd)
		}
	}
	if math.Abs(strength-1) > stillGravity {
		return g, a, fmt.Errorf("the accelerometer shows %.2f g, not 1 g", strength)
	}
	if sd := math.Sqrt(math.Max(0, strength2-strength*strength)); sd > stillAccelSD {
		return g, a, fmt.Errorf("the accelerometer is changing by %.3f g: the unit is moving", sd)
	}
	first, last := s[:len(s)/3], s[len(s)-len(s)/3:]
	if t := turned(first, last, func(x StillSample) [3]float64 { return x.A }); t > stillTurn {
		return g, a, fmt.Errorf("gravity turned by %.1f degrees: the unit is moving", t)
	}
	if magOK {
		if t := turned(first, last, func(x StillSample) [3]float64 { return x.M }); t > stillMagTurn {
			return g, a, fmt.Errorf("the magnetic field turned by %.1f degrees: the unit is moving", t)
		}
	}
	return g, a, nil
}

// turned returns the angle in degrees between the average of one vector in two groups of samples.
func turned(p, q []StillSample, v func(StillSample) [3]float64) float64 {
	avg := func(s []StillSample) (m [3]float64) {
		for _, x := range s {
			w := v(x)
			for i := range m {
				m[i] += w[i]
			}
		}
		return
	}
	x, y := avg(p), avg(q)
	c := (x[0]*y[0] + x[1]*y[1] + x[2]*y[2]) / (norm(x) * norm(y))
	return math.Acos(math.Max(-1, math.Min(1, c))) * 180 / math.Pi
}

func norm(v [3]float64) float64 { return math.Sqrt(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]) }

// CheckGyroBias returns an error if a gyro bias is too large to be a real one.
func CheckGyroBias(g [3]float64) error {
	if l := norm(g); l > MaxGyroBias {
		return fmt.Errorf("the gyro drift of %.1f deg/s is too large to be real; the gyro may be faulty", l)
	}
	return nil
}
