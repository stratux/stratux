package sensors

import (
	"errors"
	"fmt"
	"log"
	"strings"
	"time"
)

// NoFactoryValues stands in MagCal.Factory for a magnetometer without factory sensitivity values, such as
// the AK09916 in the ICM-20948. 0x80 is the value that means a gain of exactly 1 in the AK8963's formula,
// so the arithmetic is the same either way. Unlike real factory values, it doesn't tell two chips apart.
var NoFactoryValues = [3]byte{0x80, 0x80, 0x80}

// imuReading is one reading of an IMU that has a magnetometer, as the drivers deliver it.
type imuReading struct {
	g, a, m       [3]float64
	gaErr, magErr error
}

// imuCore does what the MPU9250 and ICM20948 have in common: the stuck sensor checks, restarting the
// magnetometer, and the hard and soft iron correction.
//
// The magnetometer is corrected in this order: units, axes and factory values in the driver, then here the
// stuck reading check, then hard and soft iron. The check has to come before the hard and soft iron
// correction, which mixes the axes and would hide an axis that is stuck.
type imuCore struct {
	name       string
	restartMag func() error
	magFactory func() [3]byte             // zero until the magnetometer has started
	magGain    func(f [3]byte) [3]float64 // the factory gain of each axis, in the order the driver reads them

	magCal            *MagCal // nil: not calibrated
	gyro, accel, mag  *SensorHealth
	gaFault, magFault Fault // as last written to the log
	restartError      string
}

func newIMUCore(name string, restartMag func() error, magFactory func() [3]byte, magGain func([3]byte) [3]float64) imuCore {
	return imuCore{name: name, restartMag: restartMag, magFactory: magFactory, magGain: magGain,
		gyro: NewGyroHealth(), accel: NewAccelHealth(), mag: NewMagHealth()}
}

// SetMagCal sets the hard and soft iron correction. Call it from the goroutine that calls Read.
func (c *imuCore) SetMagCal(cal *MagCal) error {
	c.magCal = nil
	if cal == nil || !cal.Solved() {
		return nil
	}
	f := c.magFactory()
	if f == [3]byte{} {
		return ErrMagNotReady
	}
	if f != cal.Factory {
		return fmt.Errorf("the magnetometer calibration is for another chip (factory values % X, this one has % X)",
			cal.Factory[:], f[:])
	}
	cc := *cal
	c.magCal = &cc
	return nil
}

// MagFactory returns the factory sensitivity values of the magnetometer, for MagCal.Factory, and the gain
// that they stand for on each axis, in the order in which Read returns the axes.
func (c *imuCore) MagFactory() (factory [3]byte, gain [3]float64) {
	f := c.magFactory()
	return f, c.magGain(f)
}

// check looks for stuck sensors and then corrects the magnetometer.
func (c *imuCore) check(now time.Time, r *imuReading) {
	ok := r.gaErr == nil
	fault, what := c.gyro.Check(now, r.g[0], r.g[1], r.g[2], ok), "gyro: "+c.gyro.Describe()
	if f := c.accel.Check(now, r.a[0], r.a[1], r.a[2], ok); f != FaultNone {
		fault, what = f, "accelerometer: "+c.accel.Describe()
	}
	if fault != FaultNone && r.gaErr == nil {
		r.gaErr = errors.New(c.name + " " + what)
	}
	c.logFault(&c.gaFault, fault, what)

	fault = c.mag.Check(now, r.m[0], r.m[1], r.m[2], r.magErr == nil)
	what = "magnetometer: " + c.mag.Describe()
	if fault != FaultNone && r.magErr == nil {
		r.magErr = errors.New(c.name + " " + what)
	}
	c.logFault(&c.magFault, fault, what)
	if c.mag.ShouldReinit(now) {
		text := ""
		if err := c.restartMag(); err != nil {
			text = err.Error()
		}
		if text != "" && text != c.restartError { // an IMU without a magnetometer says the same every minute
			log.Printf("%s magnetometer restart: %s\n", c.name, text)
		}
		c.restartError = text
		c.mag.Reinitialized(now)
	}

	c.correctMag(r)
}

func (c *imuCore) correctMag(r *imuReading) {
	if c.magCal != nil && r.magErr == nil {
		r.m = c.magCal.Apply(r.m)
	}
}

// logFault writes to the log only when something changes.
func (c *imuCore) logFault(last *Fault, fault Fault, what string) {
	if fault == *last {
		return
	}
	if fault == FaultNone {
		log.Printf("%s %s is working again\n", c.name, what[:strings.Index(what, ":")])
	} else {
		log.Printf("%s fault: %s\n", c.name, what)
	}
	*last = fault
}
