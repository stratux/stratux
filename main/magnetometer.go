/*
	Copyright (c) 2026 Stratux Development Team
	Distributable under the terms of The "BSD New" License
	that can be found in the LICENSE file, herein included
	as part of this header.

	magnetometer.go: Decides how far the magnetometer can be trusted, and tells the AHRS.
*/

package main

import (
	"log"
	"time"

	"github.com/stratux/goflying/ahrs"
	"github.com/stratux/stratux/earthfield"
	"github.com/stratux/stratux/sensors"
)

const feetToKm = 0.0003048

// magnetometer is used only by sensorAttitudeSender.
type magnetometer struct {
	imu        sensors.IMUReader // the one that has been given the calibration
	calibrated bool
	judge      sensors.MagJudge
	status     sensors.MagStatus
	why        string
	logged     string

	field      earthfield.Field
	fieldKnown bool
	fieldTime  time.Time // when it was calculated
	fromGPS    bool
}

// update fills in what the AHRS needs to know about the magnetometer, besides the readings.
func (mag *magnetometer) update(now time.Time, m *ahrs.Measurement, magErr error) {
	mag.updateField(now)
	m.NValid = mag.fieldKnown
	m.N1, m.N2, m.N3 = mag.field.East, mag.field.North, -mag.field.Down

	mag.status, mag.why = mag.judge.Judge(now, sensors.MagInput{
		Mag:        [3]float64{m.M1, m.M2, m.M3},
		Err:        magErr,
		Calibrated: mag.calibrated,
		FanSteady:  globalSettings.PWMDutyMin >= 100,
		Field:      mag.field.Total(),
	})
	m.MValid = magErr == nil && mag.status != sensors.MagOffline
	m.MDoubtful = mag.status == sensors.MagDoubtful

	text := mag.status.String()
	if mag.why != "" {
		text += ": " + mag.why
	}
	globalStatus.Magnetometer = text
	if key := mag.status.String(); key != mag.logged { // not the reason, which can contain numbers that change
		log.Printf("AHRS Info: magnetometer is %s\n", text)
		mag.logged = key
	}
}

// offline is for when there is no IMU at all.
func (mag *magnetometer) offline() {
	mag.status, mag.logged = sensors.MagOffline, ""
	globalStatus.Magnetometer = "off-line: no IMU"
}

// useIMU gives the calibration from stratux.conf to a newly connected IMU.
func (mag *magnetometer) useIMU(imu sensors.IMUReader) {
	if imu == mag.imu {
		return
	}
	mag.imu, mag.calibrated, mag.judge = imu, false, sensors.MagJudge{}
	c, ok := imu.(sensors.MagCalibrator)
	if cal := globalSettings.MagCal; !ok || cal == nil || !cal.Solved() {
		return
	}
	err := c.SetMagCal(globalSettings.MagCal)
	if err == sensors.ErrMagNotReady {
		mag.imu = nil // try again at the next reading
		return
	}
	if err != nil {
		log.Printf("AHRS Info: not using the magnetometer calibration: %s\n", err)
		return
	}
	mag.calibrated = true
}

// updateField looks up the earth's magnetic field once a minute, and at the first GPS fix. Before that, it
// uses the place where the magnetometer was calibrated.
func (mag *magnetometer) updateField(now time.Time) {
	gps := isGPSValid()
	if mag.fieldKnown && (now.Sub(mag.fieldTime) < time.Minute && (mag.fromGPS || !gps) || mag.fromGPS && !gps) {
		return
	}
	var lat, lon, height float64
	date := time.Now()
	if gps {
		lat, lon = float64(mySituation.GPSLatitude), float64(mySituation.GPSLongitude)
		height = float64(mySituation.GPSAltitudeMSL) * feetToKm
		if !mySituation.GPSTime.IsZero() {
			date = mySituation.GPSTime
		}
	} else if c := globalSettings.MagCal; c != nil && (c.Lat != 0 || c.Lon != 0) {
		lat, lon = c.Lat, c.Lon
	} else {
		return
	}
	f, err := earthfield.Default.Near(lat, lon, height, date)
	if err != nil {
		return
	}
	mag.field, mag.fieldKnown, mag.fieldTime, mag.fromGPS = f, true, now, gps
}

// addToLog adds to the AHRS log. MagStatus is 0 for off-line, 1 for doubtful and 2 for good.
func (mag *magnetometer) addToLog(l map[string]interface{}) {
	l["MagStatus"] = float64(mag.status)
	l["EarthFieldN"] = mag.field.North
	l["EarthFieldE"] = mag.field.East
	l["EarthFieldD"] = mag.field.Down
}
