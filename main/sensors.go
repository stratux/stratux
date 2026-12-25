package main

import (
	"fmt"
	"log"
	"math"
	"path/filepath"
	"strings"
	"time"

	"github.com/stratux/stratux/sensors/bmp388"

	"github.com/kidoman/embd"
	_ "github.com/kidoman/embd/host/all"
	"github.com/ricochet2200/go-disk-usage/du"
	"github.com/stratux/goflying/ahrs"
	"github.com/stratux/goflying/ahrsweb"
	"github.com/stratux/stratux/common"
	"github.com/stratux/stratux/sensors"
)

const (
	numRetries uint8 = 50

	// WHO_AM_I values to differentiate between the different IMUs.
	MPUREG_WHO_AM_I             = 0x75
	MPUREG_WHO_AM_I_VAL         = 0x71             // Expected value.
	MPUREG_WHO_AM_I_VAL_9255    = 0x73             // Expected value for MPU9255, seems to be compatible to 9250
	MPUREG_WHO_AM_I_VAL_6500    = 0x70             // Expected value for MPU6500, seems to be same as 9250 but without magnetometer
	MPUREG_WHO_AM_I_VAL_60X0    = 0x68             // Expected value for MPU6000 and MPU6050 (and MPU9150)
	MPUREG_WHO_AM_I_VAL_UNKNOWN = 0x75             // Unknown MPU found on recent batch of gy91 boards see discussion 182
	ICMREG_WHO_AM_I             = 0x00             // Shared by the ICM-20948 and BMX160 (chip ID in register 0x00).
	ICMREG_WHO_AM_I_VAL         = 0xEA             // Expected value for ICM-20948.
	BMXREG_WHO_AM_I_VAL         = 0xD8             // Expected value for BMX160.
	PRESSURE_WHO_AM_I           = bmp388.RegChipId // Expected address for bosch pressure sensors bmpXXX.
)

var (
	i2cbus           embd.I2CBus
	myPressureReader sensors.PressureReader
	myIMUReader      sensors.IMUReader
	cal              chan (string)
	analysisLogger   *ahrs.AHRSLogger
	ahrsCalibrating  bool
	logMap           map[string]interface{}
)

func initI2CSensors() {
	defer func() {
		if err := recover(); err != nil {
			// still want to update status in case external GPS delivers pressure data (OGN Tracker, SoftRF with BMP)
			// This usually happens on X86, where there is no embd supported I2C
			fmt.Println("Panic during i2c initialization!")
			go updateAHRSStatus()
		}
	}()
	embd.SetHost(embd.HostRPi, 3)
	i2cbus = embd.NewI2CBus(1)
	go pollSensors()
	go sensorAttitudeSender()
	go updateAHRSStatus()
}

func pollSensors() {
	timer := time.NewTicker(4 * time.Second)
	for {
		<-timer.C

		// If it's not currently connected, try connecting to pressure sensor
		if globalSettings.BMP_Sensor_Enabled && !globalStatus.BMPConnected {
			globalStatus.BMPConnected = initPressureSensor() // I2C temperature and pressure altitude.
			go tempAndPressureSender()
		}

		// If it's not currently connected, try connecting to IMU
		if globalSettings.IMU_Sensor_Enabled && !globalStatus.IMUConnected {
			globalStatus.IMUConnected = initIMU() // I2C accel/gyro/mag.
		}
	}
}

func initPressureSensor() (ok bool) {

	v, err := i2cbus.ReadByteFromReg(0x76, PRESSURE_WHO_AM_I)

	if err != nil {
		v, err = i2cbus.ReadByteFromReg(0x77, PRESSURE_WHO_AM_I)
	}
	if err == nil && (v == bmp388.ChipId || v == bmp388.ChipId390) {
		log.Printf("BMP-388 detected")
		bmp, err := sensors.NewBMP388(&i2cbus)
		if err == nil {
			myPressureReader = bmp
			return true
		}
	} else if err == nil {
		log.Printf("using BMP-280")
		bmp, err := sensors.NewBMP280(&i2cbus, 100*time.Millisecond)
		if err == nil {
			myPressureReader = bmp
			return true
		}
	} else {
		log.Printf("Error identifying BMP: %s\n", err.Error())
	}

	// Try BMP58x sensors after the existing BMP388/BMP280 paths so current
	// Stratux hardware keeps its previous detection precedence.
	bmp58x, err := sensors.NewBMP5XX(&i2cbus)
	if err == nil {
		log.Printf("BMP-58x detected")
		myPressureReader = bmp58x
		return true
	}

	return false
}

func tempAndPressureSender() {
	var (
		temp     float64
		press    float64
		altLast  = -9999.9
		altitude float64
		err      error
		dt       = 0.1
		failNum  uint8
	)

	// Initialize variables for rate of climb calc
	u := 5 / (5 + float32(dt)) // Use 5 sec decay time for rate of climb, slightly faster than typical VSI

	timer := time.NewTicker(time.Duration(1000*dt) * time.Millisecond)
	for globalSettings.BMP_Sensor_Enabled && globalStatus.BMPConnected {
		<-timer.C

		// Read temperature and pressure altitude.
		temp, err = myPressureReader.Temperature()
		if err != nil {
			addSingleSystemErrorf("pressure-sensor-temp-read", "AHRS Error: Couldn't read temperature from sensor: %s", err)
		}
		press, err = myPressureReader.Pressure()
		if press == 0 || err != nil {
			if err != nil {
				addSingleSystemErrorf("pressure-sensor-pressure-read", "AHRS Error: Couldn't read pressure from sensor: %s", err)
			}
			failNum++
			if failNum > numRetries {
				//				log.Printf("AHRS Error: Couldn't read pressure from sensor %d times, closing BMP: %s", failNum, err)
				myPressureReader.Close()
				globalStatus.BMPConnected = false // Try reconnecting a little later
				errStr := "Pressure is 0"
				if err != nil {
					errStr = err.Error()
				}
				addSingleSystemErrorf("pressure-sensor-pressure-read", "AHRS Error: Couldn't read pressure from sensor: %s", errStr)
				break
			}
			continue
		}

		altitude = common.CalcAltitude(press, globalSettings.AltitudeOffset)
		if altitude > 70000 || (isGPSValid() && mySituation.GPSAltitudeMSL != 0 && math.Abs(float64(mySituation.GPSAltitudeMSL)-altitude) > 5000) {
			addSingleSystemErrorf("BaroBroken", "Barometric altitude %d' out of expected range. Ignoring. Pressure sensor potentially broken.", int32(altitude))
			continue
		}

		// Update the Situation data.
		mySituation.muBaro.Lock()
		mySituation.BaroLastMeasurementTime = stratuxClock.Time
		mySituation.BaroTemperature = float32(temp)
		mySituation.BaroPressureAltitude = float32(altitude)
		if altLast < -2000 {
			altLast = altitude // Initialize
		}
		// Assuming timer is reasonably accurate, use a regular ewma
		mySituation.BaroVerticalSpeed = u*mySituation.BaroVerticalSpeed + (1-u)*float32(altitude-altLast)/(float32(dt)/60)
		mySituation.BaroSourceType = BARO_TYPE_BMP280
		mySituation.muBaro.Unlock()
		altLast = altitude
	}
	//mySituation.BaroPressureAltitude = 99999
	//mySituation.BaroVerticalSpeed = 99999
}

func initIMU() (ok bool) {
	// The ICM-20948 and BMX160 both report their chip ID in register 0x00 (at
	// I2C address 0x68), distinguished by value; the MPU-9250 family reports
	// its ID in a different register (0x75). Check register 0x00 first, then
	// fall back to the MPU register.
	icmBmxID, err := i2cbus.ReadByteFromReg(0x68, ICMREG_WHO_AM_I) // 0x00, shared by ICM-20948 and BMX160
	if err != nil {
		log.Printf("Error identifying IMU: %s\n", err.Error())
		return false
	}

	switch icmBmxID {
	case BMXREG_WHO_AM_I_VAL:
		log.Println("BMX160 detected.")
		imu, err := sensors.NewBMX160(&i2cbus)
		if err != nil {
			log.Printf("Error initializing BMX160: %s\n", err.Error())
			return false
		}
		myIMUReader = imu
		return true
	case ICMREG_WHO_AM_I_VAL:
		log.Println("ICM-20948 detected.")
		imu, err := sensors.NewICM20948(&i2cbus)
		if err != nil {
			log.Printf("Error initializing ICM-20948: %s\n", err.Error())
			return false
		}
		myIMUReader = imu
		return true
	}

	// Fall back to the MPU-9250 family, which uses a different WHO_AM_I register.
	mpuID, err := i2cbus.ReadByteFromReg(0x68, MPUREG_WHO_AM_I) // 0x75
	if err != nil {
		log.Printf("Error identifying IMU: %s\n", err.Error())
		return false
	}

	switch mpuID {
	case MPUREG_WHO_AM_I_VAL, MPUREG_WHO_AM_I_VAL_9255, MPUREG_WHO_AM_I_VAL_6500,
		MPUREG_WHO_AM_I_VAL_60X0, MPUREG_WHO_AM_I_VAL_UNKNOWN:
		log.Printf("MPU detected (%02x).\n", mpuID)
		imu, err := sensors.NewMPU9250(&i2cbus)
		if err != nil {
			log.Printf("Error initializing MPU: %s\n", err.Error())
			return false
		}
		myIMUReader = imu
		return true
	}

	log.Printf("Could not identify IMU. reg0x00=%02x, reg0x75=%02x.\n", icmBmxID, mpuID)
	return false
}

//FIXME: Shoud be moved to managementinterface.go and standardized on management interface port.

func sensorAttitudeSender() {
	var (
		t                    time.Time
		roll, pitch, heading float64
		mpuError, magError   error
		failNum              uint8
	)

	s := ahrs.NewSimpleAHRS()
	m := ahrs.NewMeasurement()
	var mag magnetometer
	cal = make(chan (string), 1)

	// Set up loggers for analysis
	ahrswebListener, err := ahrsweb.NewKalmanListener()
	if err != nil {
		// addSingleSystemErrorf("ahrs-web-start", "AHRS Info: couldn't start ahrswebListener: %s\n", err.Error())
	} else {
		defer ahrswebListener.Close()
	}

	// Need a sampling freq faster than 10Hz
	timer := time.NewTicker(50 * time.Millisecond) // ~20Hz update.
	for {
		// Set sensor gyro calibrations. A MEMS gyro's drift is different at every power up, so the saved one is
		// only a first guess: measure it again now. If the unit isn't standing still, the saved one stays.
		if c, d := &globalSettings.C, &globalSettings.D; d[0]*d[0]+d[1]*d[1]+d[2]*d[2] > 0 {
			s.SetCalibrations(c, d)
		}
		select { // Don't block if cal isn't receiving: only need one calibration in the queue at a time.
		case cal <- "cal":
		default:
		}

		// Set sensor quaternion
		if f := &globalSettings.SensorQuaternion; f[0]*f[0]+f[1]*f[1]+f[2]*f[2]+f[3]*f[3] > 0 {
			s.SetSensorQuaternion(f)
		} else {
			select { // Don't block if cal isn't receiving: only need one calibration in the queue at a time.
			case cal <- "level":
			default:
			}
		}

		failNum = 0
		mag.offline()
		<-timer.C
		time.Sleep(950 * time.Millisecond)
		for globalSettings.IMU_Sensor_Enabled && globalStatus.IMUConnected {
			<-timer.C
			mag.useIMU(myIMUReader)

			// Process calibration and level requests
			select {
			case action := <-cal:
				log.Printf("AHRS Info: cal received action %s\n", action)
				ahrsCalibrating = true
				calibrateIMU(action, s)
				ahrsCalibrating = false
				<-timer.C // Make sure we get data for the actual algorithm
			default:
			}

			// Make the IMU sensor measurements.
			t = stratuxClock.Time
			m.T = float64(t.UnixNano()/1000) / 1e6
			_, m.B1, m.B2, m.B3, m.A1, m.A2, m.A3, m.M1, m.M2, m.M3, mpuError, magError = myIMUReader.Read()
			m.SValid = mpuError == nil
			mag.update(t, m, magError)
			if mpuError != nil {
				log.Printf("AHRS Gyro/Accel Error: %s\n", mpuError)
				failNum++
				if failNum > numRetries {
					log.Printf("AHRS Gyro/Accel Error: failed to read %d times, restarting: %s\n",
						failNum-1, mpuError)
					myIMUReader.Close()
					globalStatus.IMUConnected = false
				}
				continue
			}
			failNum = 0
			if magError != nil {
				if globalSettings.DEBUG {
					log.Printf("AHRS Magnetometer Error, not using for this run: %s\n", magError)
				}
			}

			// Make the GPS measurements.
			m.TW = float64(mySituation.GPSLastGroundTrackTime.UnixNano()/1000) / 1e6
			m.WValid = isGPSGroundTrackValid()
			if m.WValid {
				m.W1 = mySituation.GPSGroundSpeed * math.Sin(float64(mySituation.GPSTrueCourse)*ahrs.Deg)
				m.W2 = mySituation.GPSGroundSpeed * math.Cos(float64(mySituation.GPSTrueCourse)*ahrs.Deg)
				if globalSettings.BMP_Sensor_Enabled && globalStatus.BMPConnected {
					m.W3 = float64(mySituation.BaroVerticalSpeed * 60 / 6076.12)
				} else {
					m.W3 = float64(mySituation.GPSVerticalSpeed) * 3600 / 6076.12
				}
			}

			// Run the AHRS calculations.
			s.Compute(m)

			// If we have valid AHRS info, then update mySituation.
			mySituation.muAttitude.Lock()
			if s.Valid() {
				roll, pitch, heading = s.RollPitchHeading()
				mySituation.AHRSRoll = roll / ahrs.Deg
				mySituation.AHRSPitch = pitch / ahrs.Deg
				mySituation.AHRSGyroHeading = heading
				if !isAHRSInvalidValue(heading) {
					mySituation.AHRSGyroHeading /= ahrs.Deg
				}

				//TODO westphae: until magnetometer calibration is performed, no mag heading
				mySituation.AHRSMagHeading = ahrs.Invalid
				mySituation.AHRSSlipSkid = s.SlipSkid()
				mySituation.AHRSTurnRate = s.RateOfTurn()
				mySituation.AHRSGLoad = s.GLoad()
				if mySituation.AHRSGLoad < mySituation.AHRSGLoadMin || mySituation.AHRSGLoadMin == 0 {
					mySituation.AHRSGLoadMin = mySituation.AHRSGLoad
				}
				if mySituation.AHRSGLoad > mySituation.AHRSGLoadMax {
					mySituation.AHRSGLoadMax = mySituation.AHRSGLoad
				}

				mySituation.AHRSLastAttitudeTime = t
			} else {
				mySituation.AHRSRoll = ahrs.Invalid
				mySituation.AHRSPitch = ahrs.Invalid
				mySituation.AHRSGyroHeading = ahrs.Invalid
				mySituation.AHRSMagHeading = ahrs.Invalid
				mySituation.AHRSSlipSkid = ahrs.Invalid
				mySituation.AHRSTurnRate = ahrs.Invalid
				mySituation.AHRSGLoad = ahrs.Invalid
				mySituation.AHRSGLoadMin = ahrs.Invalid
				mySituation.AHRSGLoadMax = 0
				mySituation.AHRSLastAttitudeTime = time.Time{}
				s.Reset()
			}
			mySituation.muAttitude.Unlock()

			makeAHRSGDL90Report() // Send whether or not valid - the function will invalidate the values as appropriate
			makeAHRSSimReport()
			makeAHRSLevilReport()

			// Send to AHRS debugging server.
			if ahrswebListener != nil {
				if err = ahrswebListener.Send(s.GetState(), m); err != nil {
					log.Printf("AHRS Error: couldn't write to ahrsweb: %s\n", err)
					ahrswebListener = nil
				}
			}

			// Log it to csv for later analysis.
			if globalSettings.AHRSLog && du.NewDiskUsage("/").Usage() < 0.95 {
				if analysisLogger == nil {
					analysisFilename := fmt.Sprintf("sensors_%s.csv", time.Now().Format("20060102_150405"))
					logMap = s.GetLogMap()
					mag.addToLog(logMap)
					updateExtraLogging()
					analysisLogger = ahrs.NewAHRSLogger(filepath.Join(logDirf, analysisFilename), logMap)
				}

				if analysisLogger != nil {
					mag.addToLog(logMap)
					updateExtraLogging()
					analysisLogger.Log()
				}
			} else {
				analysisLogger = nil
			}
		}
	}
}

func updateExtraLogging() {
	logMap["GPSNACp"] = float64(mySituation.GPSNACp)
	logMap["GPSTrueCourse"] = mySituation.GPSTrueCourse
	logMap["GPSVerticalAccuracy"] = mySituation.GPSVerticalAccuracy
	logMap["GPSHorizontalAccuracy"] = mySituation.GPSHorizontalAccuracy
	logMap["GPSLatitude"] = mySituation.GPSLatitude
	logMap["GPSLongitude"] = mySituation.GPSLongitude
	if !mySituation.GPSTime.IsZero() {
		logMap["GPSTime"] = float64(mySituation.GPSTime.UTC().Unix())
	} else {
		logMap["GPSTime"] = 0.0
	}
	logMap["GPSLastFixTimeSinceMidnight"] = float64(mySituation.GPSLastFixSinceMidnightUTC)
	logMap["GPSAltitudeMSL"] = mySituation.GPSAltitudeMSL
	logMap["GPSFixQuality"] = float64(mySituation.GPSFixQuality)
	logMap["BaroPressureAltitude"] = float64(mySituation.BaroPressureAltitude)
	logMap["BaroVerticalSpeed"] = float64(mySituation.BaroVerticalSpeed)
}

func makeOrientationQuaternion(g [3]float64) (f *[4]float64) {
	if globalSettings.IMUMapping[0] == 0 { // if unset, default to some standard orientation
		globalSettings.IMUMapping[0] = -1 // +2 for RY836AI
	}

	// This is the "forward direction" chosen during the orientation process.
	var x *[3]float64 = new([3]float64)
	if globalSettings.IMUMapping[0] < 0 {
		x[-globalSettings.IMUMapping[0]-1] = -1
	} else {
		x[+globalSettings.IMUMapping[0]-1] = +1
	}

	// Normalize the gravity vector to be 1 G.
	z, _ := ahrs.MakeUnitVector(g)

	rotmat, _ := ahrs.MakeHardSoftRotationMatrix(*z, *x, [3]float64{0, 0, 1}, [3]float64{1, 0, 0})
	f = new([4]float64)
	f[0], f[1], f[2], f[3] = ahrs.RotationMatrixToQuaternion(*rotmat)
	return
}

// This is used in the orientation process where the user specifies the forward and up directions.
func getMinAccelDirection() (i int, err error) {
	_, _, _, _, a1, a2, a3, _, _, _, err, _ := myIMUReader.ReadOne()
	if err != nil {
		return
	}
	log.Printf("AHRS Info: sensor orientation accels %1.3f %1.3f %1.3f\n", a1, a2, a3)
	switch {
	case math.Abs(a1) > math.Abs(a2) && math.Abs(a1) > math.Abs(a3):
		if a1 > 0 {
			i = 1
		} else {
			i = -1
		}
	case math.Abs(a2) > math.Abs(a3) && math.Abs(a2) > math.Abs(a1):
		if a2 > 0 {
			i = 2
		} else {
			i = -2
		}
	case math.Abs(a3) > math.Abs(a1) && math.Abs(a3) > math.Abs(a2):
		if a3 > 0 {
			i = 3
		} else {
			i = -3
		}
	default:
		err = fmt.Errorf("couldn't determine biggest accel from %1.3f %1.3f %1.3f", a1, a2, a3)
	}

	return
}

// CageAHRS sends a signal to the AHRSProvider that it should recalibrate and reset its level orientation.
func CageAHRS() {
	cal <- "level"
}

// CageAHRS sends a signal to the AHRSProvider that it should recalibrate and reset its level orientation.
func CalibrateAHRS() {
	cal <- "cal"
}

// ResetAHRSGLoad resets the min and max to the current G load value.
func ResetAHRSGLoad() {
	mySituation.AHRSGLoadMax = mySituation.AHRSGLoad
	mySituation.AHRSGLoadMin = mySituation.AHRSGLoad
}

func updateAHRSStatus() {
	var (
		msg    uint8
		imu    bool
		ticker *time.Ticker
	)

	ticker = time.NewTicker(250 * time.Millisecond)

	for {
		<-ticker.C
		msg = 0

		// GPS ground track valid?
		if isGPSGroundTrackValid() {
			msg++
		}
		// IMU is being used
		imu = globalSettings.IMU_Sensor_Enabled && globalStatus.IMUConnected
		if imu {
			msg += 1 << 1
		}
		// BMP is being used
		if (globalSettings.BMP_Sensor_Enabled && globalStatus.BMPConnected) || isTempPressValid() {
			msg += 1 << 2
		}
		// IMU is doing a calibration
		if ahrsCalibrating {
			msg += 1 << 3
		}
		// Logging to csv
		if imu && analysisLogger != nil {
			msg += 1 << 4
		}
		mySituation.AHRSStatus = msg
	}
}

func isAHRSInvalidValue(val float64) bool {
	return math.Abs(val-ahrs.Invalid) < 0.01
}

// calibrateIMU measures the gyro drift ("cal") or the level attitude ("level") while the unit stands still.
// It waits up to 30 seconds for 5 still seconds. If there are none, or the result can't be right, nothing
// changes: a bad value saved in the settings would spoil every flight after this one.
func calibrateIMU(action string, s *ahrs.SimpleState) {
	const (
		window = 100 // readings, 5 s
		giveUp = 30 * time.Second
	)
	myIMUReader.Read() // Clear out the averages
	tick := time.NewTicker(50 * time.Millisecond)
	defer tick.Stop()
	samples := make([]sensors.StillSample, 0, window)
	var why error = fmt.Errorf("no readings")
	for end := time.Now().Add(giveUp); time.Now().Before(end); {
		<-tick.C
		_, g1, g2, g3, a1, a2, a3, m1, m2, m3, gaErr, magErr := myIMUReader.Read()
		if gaErr != nil {
			samples, why = samples[:0], fmt.Errorf("reading the IMU: %v", gaErr)
			continue
		}
		samples = append(samples, sensors.StillSample{G: [3]float64{g1, g2, g3}, A: [3]float64{a1, a2, a3},
			M: [3]float64{m1, m2, m3}, MagOK: magErr == nil})
		if len(samples) < window {
			continue
		}
		d, c, err := sensors.StillAverage(samples)
		samples = samples[:0]
		if err != nil {
			why = err
			continue
		}
		if strings.Contains(action, "cal") { // Calibrate gyros
			if err := sensors.CheckGyroBias(d); err != nil {
				log.Printf("AHRS Info: IMU gyro calibration refused: %s\n", err)
				return // waiting won't change it
			}
			globalSettings.D = d
			s.SetCalibrations(nil, &globalSettings.D)
			log.Printf("AHRS Info: IMU gyro calibration: %.3f %.3f %.3f\n", d[0], d[1], d[2])
		}
		if strings.Contains(action, "level") { // Calibrate accel / level
			globalSettings.C = c
			s.SetCalibrations(&globalSettings.C, nil)
			globalSettings.SensorQuaternion = *makeOrientationQuaternion(globalSettings.C)
			s.SetSensorQuaternion(&globalSettings.SensorQuaternion)
			s.Reset()
			log.Printf("AHRS Info: IMU accel calibration: %.3f %.3f %.3f\n", c[0], c[1], c[2])
			log.Printf("AHRS Info: Caged to quaternion %v\n", globalSettings.SensorQuaternion)
		}
		saveSettings()
		return
	}
	log.Printf("AHRS Info: IMU %s not done, the old values stay: %s\n", action, why)
}
