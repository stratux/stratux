// Package sensors provides a stratux interface to sensors used for AHRS calculations.
package sensors

import (
	"errors"
	"time"

	"github.com/kidoman/embd"
	"github.com/stratux/goflying/icm20948"
)

const (
	gyroRange  = 250 // gyroRange is the default range to use for the Gyro.
	accelRange = 4   // accelRange is the default range to use for the Accel.
	updateFreq = 50  // updateFreq is the rate at which to update the sensor values.
)

// ICM20948 represents an InvenSense ICM-20948 attached to the I2C bus and satisfies
// the IMUReader and MagCalibrator interfaces.
//
// Its magnetometer, an AK09916, has no factory sensitivity values. Its calibration carries
// NoFactoryValues in their place.
type ICM20948 struct {
	mpu *icm20948.ICM20948
	imuCore
}

// NewICM20948 returns an instance of the ICM-20948 IMUReader, connected to an
// ICM-20948 attached on the I2C bus with either valid address.
func NewICM20948(i2cbus *embd.I2CBus) (*ICM20948, error) {
	mpu, err := icm20948.NewICM20948(i2cbus, gyroRange, accelRange, updateFreq, true, false)
	if err != nil {
		return nil, err
	}

	// Set Gyro (Accel) LPFs to 24 Hz to filter out prop/glareshield vibrations above 1200 (1260) RPM
	mpu.SetGyroLPF(25)
	mpu.SetAccelLPF(25)

	factory := func() [3]byte {
		if mpu.MagReady() {
			return NoFactoryValues
		}
		return [3]byte{}
	}
	gain := func([3]byte) [3]float64 { return [3]float64{1, 1, 1} }
	return &ICM20948{mpu: mpu, imuCore: newIMUCore("ICM20948", mpu.RestartMag, factory, gain)}, nil
}

// Read returns the average (since last reading) time, Gyro X-Y-Z, Accel X-Y-Z, Mag X-Y-Z,
// error reading Gyro/Accel, and error reading Mag.
//
// A sensor that is stuck counts as an error. The magnetometer is then restarted here; for the gyro and
// accelerometer, the caller should close the ICM20948 and open it again.
func (m *ICM20948) Read() (T int64, G1, G2, G3, A1, A2, A3, M1, M2, M3 float64, GAError, MAGError error) {
	data := nextICM(m.mpu.CAvg)
	for i := 0; data.N == 0 && i < 4; i++ {
		data = nextICM(m.mpu.CAvg)
	}
	r := icmReading(data)
	m.check(time.Now(), &r)
	return data.T.UnixNano(), data.G1, data.G2, data.G3, data.A1, data.A2, data.A3,
		r.m[0], r.m[1], r.m[2], r.gaErr, r.magErr
}

// ReadOne returns the most recent time, Gyro X-Y-Z, Accel X-Y-Z, Mag X-Y-Z,
// error reading Gyro/Accel, and error reading Mag.
func (m *ICM20948) ReadOne() (T int64, G1, G2, G3, A1, A2, A3, M1, M2, M3 float64, GAError, MAGError error) {
	data := nextICM(m.mpu.C)
	r := icmReading(data)
	m.correctMag(&r)
	return data.T.UnixNano(), data.G1, data.G2, data.G3, data.A1, data.A2, data.A3,
		r.m[0], r.m[1], r.m[2], r.gaErr, r.magErr
}

func nextICM(c <-chan *icm20948.MPUData) *icm20948.MPUData {
	if d, ok := <-c; ok {
		return d
	}
	err := errors.New("ICM20948 is closed")
	return &icm20948.MPUData{GAError: err, MagError: err}
}

func icmReading(d *icm20948.MPUData) imuReading {
	return imuReading{g: [3]float64{d.G1, d.G2, d.G3}, a: [3]float64{d.A1, d.A2, d.A3},
		m: [3]float64{d.M1, d.M2, d.M3}, gaErr: d.GAError, magErr: d.MagError}
}

// Close stops reading the MPU.
func (m *ICM20948) Close() {
	m.mpu.CloseMPU()
}
