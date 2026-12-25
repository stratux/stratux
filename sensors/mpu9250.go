// Package sensors provides a stratux interface to sensors used for AHRS calculations.
package sensors

import (
	"errors"
	"time"

	"github.com/kidoman/embd"
	"github.com/stratux/goflying/mpu9250"
)

const (
	mpu9250GyroRange  = 250 // mpu9250GyroRange is the default range to use for the Gyro.
	mpu9250AccelRange = 4   // mpu9250AccelRange is the default range to use for the Accel.
	mpu9250UpdateFreq = 50  // mpu9250UpdateFreq is the rate at which to update the sensor values.
)

// MPU9250 represents an InvenSense MPU9250 attached to the I2C bus and satisfies
// the IMUReader and MagCalibrator interfaces.
type MPU9250 struct {
	mpu *mpu9250.MPU9250
	imuCore
}

// NewMPU9250 returns an instance of the MPU9250 IMUReader, connected to an
// MPU9250 attached on the I2C bus with either valid address.
func NewMPU9250(i2cbus *embd.I2CBus) (*MPU9250, error) {
	mpu, err := mpu9250.NewMPU9250(i2cbus, mpu9250GyroRange, mpu9250AccelRange, mpu9250UpdateFreq, true, false)
	if err != nil {
		return nil, err
	}

	// Set Gyro (Accel) LPFs to 20 (21) Hz to filter out prop/glareshield vibrations above 1200 (1260) RPM
	mpu.SetGyroLPF(21)
	mpu.SetAccelLPF(21)

	return &MPU9250{mpu: mpu, imuCore: newIMUCore("MPU9250", mpu.RestartMag, mpu.MagFactory, mpu9250Gain)}, nil
}

// mpu9250Gain: the chip's magnetometer has X and Y swapped compared with the accelerometer.
func mpu9250Gain(f [3]byte) [3]float64 {
	return [3]float64{mpu9250.MagFactoryGain(f[1]), mpu9250.MagFactoryGain(f[0]), mpu9250.MagFactoryGain(f[2])}
}

// Read returns the average (since last reading) time, Gyro X-Y-Z, Accel X-Y-Z, Mag X-Y-Z,
// error reading Gyro/Accel, and error reading Mag.
//
// A sensor that is stuck counts as an error. The magnetometer is then restarted here; for the gyro and
// accelerometer, the caller should close the MPU9250 and open it again.
func (m *MPU9250) Read() (T int64, G1, G2, G3, A1, A2, A3, M1, M2, M3 float64, GAError, MAGError error) {
	data := next(m.mpu.CAvg)
	for i := 0; data.N == 0 && i < 4; i++ {
		data = next(m.mpu.CAvg)
	}
	m.check(time.Now(), data)
	return data.T.UnixNano(), data.G1, data.G2, data.G3, data.A1, data.A2, data.A3,
		data.M1, data.M2, data.M3, data.GAError, data.MagError
}

// ReadOne returns the most recent time, Gyro X-Y-Z, Accel X-Y-Z, Mag X-Y-Z,
// error reading Gyro/Accel, and error reading Mag.
func (m *MPU9250) ReadOne() (T int64, G1, G2, G3, A1, A2, A3, M1, M2, M3 float64, GAError, MAGError error) {
	data := *next(m.mpu.C) // a copy, because the driver may send the same one again
	r := toReading(&data)
	m.correctMag(&r)
	fromReading(&data, r)
	return data.T.UnixNano(), data.G1, data.G2, data.G3, data.A1, data.A2, data.A3,
		data.M1, data.M2, data.M3, data.GAError, data.MagError
}

func next(c <-chan *mpu9250.MPUData) *mpu9250.MPUData {
	if d, ok := <-c; ok {
		return d
	}
	err := errors.New("MPU9250 is closed")
	return &mpu9250.MPUData{GAError: err, MagError: err}
}

// check looks for stuck sensors and then corrects the magnetometer.
func (m *MPU9250) check(now time.Time, d *mpu9250.MPUData) {
	r := toReading(d)
	m.imuCore.check(now, &r)
	fromReading(d, r)
}

func toReading(d *mpu9250.MPUData) imuReading {
	return imuReading{g: [3]float64{d.G1, d.G2, d.G3}, a: [3]float64{d.A1, d.A2, d.A3},
		m: [3]float64{d.M1, d.M2, d.M3}, gaErr: d.GAError, magErr: d.MagError}
}

func fromReading(d *mpu9250.MPUData, r imuReading) {
	d.M1, d.M2, d.M3, d.GAError, d.MagError = r.m[0], r.m[1], r.m[2], r.gaErr, r.magErr
}

// Close stops reading the MPU.
func (m *MPU9250) Close() {
	m.mpu.CloseMPU()
}
