package main

import (
	"encoding/json"
	"errors"
	"fmt"
	"math"
	"net/http"
	"os"
	"os/exec"
	"path/filepath"
	"time"

	"github.com/stratux/stratux/earthfield"
	"github.com/stratux/stratux/sensors"
)

// Variables, so that tests can replace them.
var (
	stratuxURL = "http://localhost"
	fanURL     = "http://localhost:9977"
	systemctl  = func(verb string) error { return exec.Command("systemctl", verb, "stratux").Run() }
	gpsRetry   = 2 * time.Second
)

var errCancelled = errors.New("cancelled")

var stopped bool // we stopped Stratux, so we must start it again

func stopStratux() error {
	if stratuxRunning() {
		fmt.Println("Stopping Stratux. It will start again when this is done.")
		stopped = true
		if err := systemctl("stop"); err != nil {
			return fmt.Errorf("couldn't stop Stratux: %v", err)
		}
	}
	if exec.Command("pgrep", "-x", "stratuxrun").Run() == nil { // two programs can't share the sensor
		return errors.New("Stratux is still running; run systemctl stop stratux and try again")
	}
	return nil
}

func startStratux() {
	if !stopped {
		return
	}
	stopped = false
	if err := systemctl("start"); err != nil {
		fmt.Println("Couldn't start Stratux again. Please reboot.", err)
		return
	}
	fmt.Println("Stratux is starting again.")
}

var client = http.Client{Timeout: 3 * time.Second}

func get(url string, v interface{}) error {
	resp, err := client.Get(url)
	if err != nil {
		return err
	}
	defer resp.Body.Close()
	return json.NewDecoder(resp.Body).Decode(v)
}

func stratuxRunning() bool {
	var s struct{}
	return get(stratuxURL+"/getStatus", &s) == nil
}

// place is where we are and what the earth's magnetic field is there.
type place struct {
	lat, lon, field, dip, declination float64
}

func newPlace(lat, lon, km float64) (place, error) {
	f, err := earthfield.Default.Near(lat, lon, km, time.Now())
	if err != nil {
		return place{}, err
	}
	return place{lat, lon, f.Total(), f.Inclination(), f.Declination()}, nil
}

// findPlace uses -lat and -lon, or else waits for Stratux's GPS, or else uses the place of the last calibration.
func findPlace(old sensors.MagCal, stop <-chan os.Signal) (place, error) {
	if *latFlag != 0 || *lonFlag != 0 {
		return newPlace(*latFlag, *lonFlag, 0)
	}
	if *replay == "" && stratuxRunning() {
		for waiting := false; ; waiting = true {
			var s struct {
				GPSLatitude, GPSLongitude, GPSAltitudeMSL float64
				GPSFixQuality                             int
			}
			err := get(stratuxURL+"/getSituation", &s)
			if err == nil && s.GPSFixQuality > 0 && (s.GPSLatitude != 0 || s.GPSLongitude != 0) {
				if waiting {
					fmt.Println("Got it. You don't have to stay near the window.")
				}
				fmt.Printf("GPS position: %.2f, %.2f\n", s.GPSLatitude, s.GPSLongitude)
				return newPlace(s.GPSLatitude, s.GPSLongitude, s.GPSAltitudeMSL*0.0003048)
			}
			if !waiting {
				fmt.Println("Waiting for a GPS position. Put the unit near a window or outside. Ctrl-C to give up.")
			}
			select {
			case <-stop:
				return place{}, errCancelled
			case <-time.After(gpsRetry):
			}
		}
	}
	if old.Lat != 0 || old.Lon != 0 {
		fmt.Printf("No GPS. Using the place of the last calibration: %.1f, %.1f\n", old.Lat, old.Lon)
		return newPlace(old.Lat, old.Lon, 0)
	}
	return place{}, errors.New("the position isn't known. Start Stratux (systemctl start stratux) and try again, or use -lat and -lon")
}

// checkFan makes sure that the fan runs all the time. When it stops, its magnets add an unknown amount to the offset.
func checkFan() error {
	var f struct{ PWMDutyMin, PWMDutyCurrent float64 }
	if err := get(fanURL, &f); err != nil {
		fmt.Println("Warning: can't ask the fan control whether the fan is on. It must run at full speed the whole time.")
		return nil
	}
	if math.Min(f.PWMDutyMin, f.PWMDutyCurrent) < 100 {
		return fmt.Errorf("the fan must run at full speed all the time, during calibration and in flight.\n"+
			"Set the minimum fan speed to 100%% on the settings page, wait a few seconds and try again (it is %.0f%% now)", f.PWMDutyMin)
	}
	return nil
}

// readCal returns the saved calibration.
func readCal() (cal sensors.MagCal, err error) {
	if *calFile != "" {
		return loadCal(*calFile)
	}
	all, err := readConf()
	if err != nil {
		return cal, err
	}
	if b := all["MagCal"]; b == nil || json.Unmarshal(b, &cal) != nil || !cal.Solved() {
		return cal, fmt.Errorf("no calibration in %s", *conf)
	}
	return cal, nil
}

func loadCal(name string) (cal sensors.MagCal, err error) {
	b, err := os.ReadFile(name)
	if err == nil {
		err = json.Unmarshal(b, &cal)
	}
	if err == nil && !cal.Solved() {
		err = fmt.Errorf("%s has no calibration in it", name)
	}
	return cal, err
}

func saveCal(cal sensors.MagCal) error {
	if *calFile != "" {
		return writeJSON(*calFile, cal)
	}
	// Read it again now that Stratux has stopped, and change nothing else in it.
	all, err := readConf()
	if err != nil {
		return err
	}
	if all["MagCal"], err = json.Marshal(cal); err != nil {
		return err
	}
	return writeJSON(*conf, all)
}

// saveAccel puts the accelerometer offsets into the settings file, next to the magnetometer calibration.
func saveAccel(a sensors.AccelCal) error {
	all, err := readConf()
	if err != nil {
		return err
	}
	if all["AccelCal"], err = json.Marshal(a); err != nil {
		return err
	}
	return writeJSON(*conf, all)
}

func readConf() (map[string]json.RawMessage, error) {
	b, err := os.ReadFile(*conf)
	if os.IsNotExist(err) {
		return nil, fmt.Errorf("%s doesn't exist yet; save any setting on the settings page first", *conf)
	}
	if err != nil {
		return nil, err
	}
	all := map[string]json.RawMessage{}
	if err := json.Unmarshal(b, &all); err != nil {
		return nil, fmt.Errorf("%s: %v", *conf, err)
	}
	return all, nil
}

// writeJSON writes a new file and then renames it, so that losing power can't leave half a file.
func writeJSON(name string, v interface{}) error {
	b, err := json.MarshalIndent(v, "", "  ")
	if err != nil {
		return err
	}
	tmp := filepath.Join(filepath.Dir(name), "magcal.new")
	f, err := os.Create(tmp)
	if err != nil {
		return err
	}
	_, err = f.Write(append(b, '\n'))
	if err == nil {
		err = f.Sync()
	}
	if err2 := f.Close(); err == nil {
		err = err2
	}
	if err == nil {
		err = os.Rename(tmp, name)
	}
	if err != nil {
		os.Remove(tmp)
	}
	return err
}
