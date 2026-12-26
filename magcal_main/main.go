// magcal calibrates the magnetometer and writes the result to stratux.conf.
//
//	./magcal           full calibration: one slow turn on each of the six sides
//	./magcal -offset   one turn, after something attached to the unit has changed
//
// Start it with Stratux running and a GPS fix. It takes the position from Stratux, stops Stratux while it uses
// the sensor, and starts it again at the end.
package main

import (
	"bufio"
	"encoding/csv"
	"errors"
	"flag"
	"fmt"
	"io"
	"log"
	"math"
	"os"
	"os/signal"
	"strconv"
	"strings"
	"syscall"
	"time"

	"github.com/kidoman/embd"
	_ "github.com/kidoman/embd/host/all"
	_ "github.com/kidoman/embd/host/rpi"
	"github.com/stratux/stratux/sensors"
)

// Variables, so that tests can use a simulated sensor and keyboard.
var (
	openBus            = func() embd.I2CBus { embd.SetHost(embd.HostRPi, 3); return embd.NewI2CBus(1) }
	keyboard io.Reader = os.Stdin
)

const maxSideError = 3 // uT; about 8 degrees of heading in the northern US

const fullTurn = 345 // degrees; a little less than a turn, because nobody stops at exactly 360

var (
	offset  = flag.Bool("offset", false, "find new offsets from one turn; keep the rest of the last calibration")
	conf    = flag.String("conf", "/boot/firmware/stratux.conf", "Stratux settings file")
	calFile = flag.String("cal", "", "use this file for the calibration, and leave stratux.conf alone")
	install = flag.String("install", "", "put the calibration from this file into stratux.conf")
	replay  = flag.String("replay", "", "solve a saved CSV file instead of reading the sensor; saves nothing")
	out     = flag.String("out", "magcal_"+time.Now().Format("20060102_150405")+".csv", "where to save the readings")
	latFlag = flag.Float64("lat", 0, "latitude, if there is no GPS")
	lonFlag = flag.Float64("lon", 0, "longitude, if there is no GPS; west is negative")
)

func main() {
	flag.Parse()
	err := run()
	startStratux()
	if err != nil {
		fmt.Println("\nNOT USABLE:", err)
		fmt.Println("The saved calibration was not changed.")
		os.Exit(1)
	}
}

func run() error {
	// Ctrl-C or a lost connection must not leave Stratux stopped.
	stop := make(chan os.Signal, 1)
	signal.Notify(stop, syscall.SIGINT, syscall.SIGTERM, syscall.SIGHUP)

	// Find every reason to refuse before anybody starts turning.
	old, err := readCal()
	if *offset && err != nil {
		return fmt.Errorf("-offset needs an earlier calibration; run ./magcal first (%v)", err)
	}
	if *calFile == "" && *replay == "" {
		if _, err := readConf(); err != nil {
			return err
		}
	}
	here, err := findPlace(old, stop)
	if err != nil {
		return err
	}
	fmt.Printf("Earth's field here: %.1f uT, %.1f degrees down, declination %.1f degrees\n", here.field, here.dip, here.declination)

	var c sensors.MagCollector
	if *replay != "" {
		hasAccel, err := load(*replay, &c)
		if err != nil {
			return err
		}
		if _, err = solve(&c, old, here, hasAccel); err == nil {
			fmt.Println("GOOD. A replay is never saved.")
		}
		return err
	}

	if *install == "" {
		if err := checkFan(); err != nil {
			return err
		}
	}
	if err := stopStratux(); err != nil {
		return err
	}
	bus := openBus()
	defer bus.Close()
	// The ICM-20948 has its ID in register 0x00, the MPU9250 in 0x75. Stratux looks only at address 0x68 too.
	id, _ := bus.ReadByteFromReg(0x68, 0x00)
	isICM := id == 0xEA
	log.SetOutput(io.Discard) // the driver's messages are meant for Stratux's log
	defer log.SetOutput(os.Stderr)
	var imu magIMU
	if isICM {
		imu, err = sensors.NewICM20948(&bus)
	} else {
		imu, err = sensors.NewMPU9250(&bus)
	}
	if err != nil {
		return err
	}
	defer imu.Close()
	factory, gain := imu.MagFactory()
	if factory == [3]byte{} {
		return errors.New("the magnetometer doesn't answer")
	}
	chip := "MPU9250"
	if isICM {
		chip = "ICM20948"
		fmt.Println("Magnetometer: AK09916 in an ICM20948. It has no factory values.")
	} else {
		fmt.Printf("Magnetometer factory values: % X\n", factory[:])
	}

	var cal sensors.MagCal
	if *install != "" {
		if cal, err = loadCal(*install); err != nil {
			return err
		}
		if cal.Factory == [3]byte{} && isICM {
			return errors.New("that file is from the older magcal, which only worked with the MPU9250. Calibrate this IMU with ./magcal")
		} else if cal.Factory == [3]byte{} {
			fmt.Println("This file is from an older magcal. Converting it to use the factory values.")
			cal.AddFactory(gain, factory)
		} else if cal.Factory != factory {
			return errors.New("that calibration is for another magnetometer")
		}
		printCal(cal)
	} else {
		if *offset && old.Factory != factory {
			return errors.New("the saved calibration is for another magnetometer, or from an older magcal (then use -install first)")
		}
		if err := collect(imu, *out, &c, *offset, stop); err != nil {
			return err
		}
		fmt.Printf("\n%d readings\n", c.Len())
		if cal, err = solve(&c, old, here, true); err != nil {
			return err
		}
		cal.Factory = factory
	}
	cal.Lat, cal.Lon, cal.Date = here.lat, here.lon, time.Now().Format("2006-01-02")
	cal.Round()
	if err := saveCal(cal); err != nil {
		return err
	}
	fmt.Println("GOOD. The calibration is saved.")
	if *install == "" && !*offset && *calFile == "" {
		if accelFit == nil {
			fmt.Println("The accelerometer offsets weren't saved: hold each side still for a few seconds to measure them.")
		} else {
			accelFit.Chip, accelFit.Factory, accelFit.Date = chip, factory, cal.Date
			for i := range accelFit.Offset {
				accelFit.Offset[i] = math.Round(accelFit.Offset[i]*10000) / 10000
			}
			if err := saveAccel(*accelFit); err != nil {
				return err
			}
			fmt.Println("The accelerometer offsets are saved too, for later use.")
		}
	}
	return nil
}

// accelFit is the accelerometer offset measured by the last six-side solve, if every axis was measured.
var accelFit *sensors.AccelCal

// magIMU is what magcal needs from an IMU: sensors.MPU9250 or sensors.ICM20948.
type magIMU interface {
	Read() (T int64, G1, G2, G3, A1, A2, A3, M1, M2, M3 float64, GAError, MagError error)
	MagFactory() (factory [3]byte, gain [3]float64)
	Close()
}

// solve prints the result, and returns an error if it should not be used.
func solve(c *sensors.MagCollector, old sensors.MagCal, here place, hasAccel bool) (cal sensors.MagCal, err error) {
	if !*offset {
		// The accelerometer's own offsets would spoil the checks against it.
		off, measured := c.FitAccel()
		if off != [3]float64{} {
			fmt.Printf("Accelerometer offsets: %.3f, %.3f, %.3f g. Corrected for the checks below.\n", off[0], off[1], off[2])
			c.CorrectAccel(off)
		}
		accelFit = nil
		if measured == [3]bool{true, true, true} {
			accelFit = &sensors.AccelCal{Offset: off}
		}
		cal, err = c.Solve(here.field)
		if cal.Solved() {
			printCal(cal)
			printFit(c, cal, here.field)
		}
		if err == nil && !hasAccel {
			err = errors.New("no accelerometer data, so the axes can't be checked")
		}
		if err == nil {
			err = check(c, cal, here.field, here.dip)
		}
		return cal, err
	}
	if cal, err = c.SolveOffset(old, here.field, here.dip); err != nil {
		return cal, err
	}
	printCal(cal)
	printFit(c, cal, here.field)
	fmt.Printf("The offsets moved by %.1f, %.1f, %.1f uT.\n",
		cal.Offset[0]-old.Offset[0], cal.Offset[1]-old.Offset[1], cal.Offset[2]-old.Offset[2])
	if side := c.SideUp(); side == "" {
		fmt.Println("No side was clearly up. The unit should be in its position for level flight.")
	} else {
		fmt.Printf("The %s side was up. That should be the side that is up in flight.\n", side)
	}
	return cal, nil
}

func printCal(cal sensors.MagCal) {
	fmt.Println("       offset uT       gain and soft iron")
	for i, n := range "XYZ" {
		fmt.Printf("  %c  %10.2f   %8.4f %8.4f %8.4f\n", n, cal.Offset[i], cal.Matrix[i][0], cal.Matrix[i][1], cal.Matrix[i][2])
	}
	fmt.Printf("Fit error: %.1f%% of field strength\n", 100*cal.RMS)
}

// printFit says how much of the fit error is reading noise.
func printFit(c *sensors.MagCollector, cal sensors.MagCal, field float64) {
	if n := c.Noise(cal, field); n > 0 {
		fmt.Printf("The readings jitter by %.1f%% while still. Without that, the fit error is %.1f%%.\n",
			100*n, 100*c.FitError(cal, field))
	}
}

// check compares the result with the accelerometer, and the six turns with each other.
func check(c *sensors.MagCollector, cal sensors.MagCal, field, dip float64) error {
	moved := printSides(c, field, dip)
	mean, spread, n := c.Dip(cal)
	fmt.Printf("Inclination: %.1f degrees, +/- %.1f (expected %.1f), from %d steady readings\n", mean, spread, dip, n)
	best, _, bestSpread := c.BestAxes(cal, dip)
	fmt.Printf("Axes that fit best: %s (+/- %.1f)\n", best, bestSpread)
	switch {
	case best != "X=+X Y=+Y Z=+Z":
		return errors.New("the magnetometer's axes don't match the accelerometer's")
	case math.Abs(mean-dip) > 4 || spread > 4:
		return errors.New("the inclination is off; look for metal nearby and try again")
	case moved:
		return errors.New("not all sides agree")
	}
	return nil
}

// printSides reports each full turn, and whether any of them disagrees with the rest.
func printSides(c *sensors.MagCollector, field, dip float64) (moved bool) {
	for _, r := range c.CheckSides(field, dip) {
		note := "ok"
		if r.Center > maxSideError {
			note, moved = "SOMETHING NEARBY MOVED OR IS TOO CLOSE: repeat this side", true
		}
		fmt.Printf("Turn with %s up: off center by %.1f uT, %s\n", r.Up, r.Center, note)
	}
	return moved
}

// collect guides the user through one full turn on each of the six sides, or only one turn if single is set.
func collect(imu magIMU, out string, c *sensors.MagCollector, single bool, stop <-chan os.Signal) error {
	f, err := os.Create(out)
	if err != nil {
		return err
	}
	defer f.Close()
	buf := bufio.NewWriter(f)
	defer buf.Flush()
	fmt.Fprintln(buf, "M1,M2,M3,A1,A2,A3,G1,G2,G3,T")

	keys := make(chan struct{})
	go func() {
		in := bufio.NewReader(keyboard)
		for {
			if _, err := in.ReadString('\n'); err != nil {
				return
			}
			keys <- struct{}{}
		}
	}()

	fmt.Println("Put the unit on a wooden table, away from metal and magnets, with its fan running.")
	fmt.Println("Leave it still and press Enter.")
	select {
	case <-keys:
	case <-stop:
		return errCancelled
	}

	tick := time.NewTicker(50 * time.Millisecond)
	defer tick.Stop()
	start := time.Now()
	failed := 0
	read := func() (s sensors.MagSample, g [3]float64, ok bool, err error) {
		<-tick.C
		_, g1, g2, g3, a1, a2, a3, m1, m2, m3, gaErr, magErr := imu.Read()
		if gaErr != nil || magErr != nil {
			if failed++; failed > 40 {
				return s, g, false, fmt.Errorf("the sensor stopped answering (gyro/accel: %v; magnetometer: %v)", gaErr, magErr)
			}
			return s, g, false, nil
		}
		failed = 0
		s = sensors.MagSample{Mag: [3]float64{m1, m2, m3}, Accel: [3]float64{a1, a2, a3}}
		return s, [3]float64{g1, g2, g3}, true, nil
	}

	// The gyro's own error and the magnetometer's jitter, measured while the unit is still.
	var bias, msum, msq [3]float64
	for n := 0; n < 40; {
		s, g, ok, err := read()
		if err != nil {
			return err
		}
		if ok {
			for i := range bias {
				bias[i] += g[i] / 40
				msum[i] += s.Mag[i] / 40
				msq[i] += s.Mag[i] * s.Mag[i] / 40
			}
			n++
		}
	}
	var noise float64
	for i := range msum {
		noise += math.Max(0, msq[i]-msum[i]*msum[i]) / 3
	}
	c.SetNoise(math.Sqrt(noise))

	sides := 6
	if single {
		sides = 1
		fmt.Println("Now turn it slowly through one full circle, in its position for level flight, with everything attached as in flight.")
	} else {
		fmt.Println("Now turn it slowly through one full circle, like a record on a turntable.")
		fmt.Println("Then tip it onto another side and do the same, until all six sides are done.")
		fmt.Println("Any order, any speed, and you may stop and start.")
	}
	fmt.Println("Press Enter to finish early.")
	fmt.Println()

	// angle is where the unit has turned to on each side. most is the farthest it got in either
	// direction, so turning back again doesn't undo the progress.
	var angle, most [6]float64
	last := time.Now()
	var lastPrint time.Time
	for {
		select {
		case <-keys:
			fmt.Println()
			return nil
		case <-stop:
			fmt.Println()
			return errCancelled
		default:
		}
		s, g, ok, err := read()
		if err != nil {
			return err
		}
		now := time.Now()
		dt := now.Sub(last).Seconds()
		last = now
		if !ok {
			continue
		}
		c.Add(s)
		fmt.Fprintf(buf, "%.4f,%.4f,%.4f,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f,%.3f\n", s.Mag[0], s.Mag[1], s.Mag[2],
			s.Accel[0], s.Accel[1], s.Accel[2], g[0], g[1], g[2], now.Sub(start).Seconds())

		// Which side is up, and how far has the unit turned around that direction?
		side, done := -1, 0
		for i, a := range s.Accel {
			if math.Abs(a) > 0.85 {
				side = 2 * i
				if a < 0 {
					side++
				}
				angle[side] += (g[i] - bias[i]) * dt
				most[side] = math.Max(most[side], math.Abs(angle[side]))
			}
		}
		show := now.Sub(lastPrint) > 250*time.Millisecond
		if show {
			lastPrint = now
			fmt.Print("\r")
		}
		for i, v := range most {
			name := [6]string{"+X", "-X", "+Y", "-Y", "+Z", "-Z"}[i]
			text := fmt.Sprintf("%3.0f%%", math.Min(100, 100*v/fullTurn))
			if v >= fullTurn {
				text, done = "done", done+1
			}
			mark := " "
			if i == side {
				mark = ">"
			}
			if show {
				fmt.Printf("%s%s up %s  ", mark, name, text)
			}
		}
		if done >= sides {
			fmt.Println("\n\nDone. Readings saved to", out)
			return nil
		}
	}
}

// load reads M1,M2,M3 and, if present, A1,A2,A3 from a CSV file. With no header line, the first
// three columns are the magnetometer and the next three, if any, the accelerometer.
func load(name string, c *sensors.MagCollector) (hasAccel bool, err error) {
	f, err := os.Open(name)
	if err != nil {
		return false, err
	}
	defer f.Close()
	r := csv.NewReader(f)
	r.FieldsPerRecord = -1
	r.TrimLeadingSpace = true
	col := []int{0, 1, 2, 3, 4, 5}
	for line := 1; ; line++ {
		rec, err := r.Read()
		if err == io.EOF {
			return hasAccel, nil
		}
		if err != nil {
			return false, err
		}
		if line == 1 {
			if _, err := strconv.ParseFloat(strings.TrimSpace(rec[0]), 64); err != nil {
				for i, want := range []string{"M1", "M2", "M3", "A1", "A2", "A3"} {
					col[i] = -1
					for j, h := range rec {
						if strings.EqualFold(strings.TrimSpace(h), want) {
							col[i] = j
						}
					}
				}
				if col[0] < 0 || col[1] < 0 || col[2] < 0 {
					return false, fmt.Errorf("no M1, M2, M3 columns in %s", name)
				}
				hasAccel = col[3] >= 0 && col[4] >= 0 && col[5] >= 0
				continue
			}
			hasAccel = len(rec) >= 6
		}
		var v [6]float64
		for i := range v {
			if i > 2 && !hasAccel {
				break
			}
			if col[i] >= len(rec) {
				return false, fmt.Errorf("line %d has too few columns", line)
			}
			if v[i], err = strconv.ParseFloat(strings.TrimSpace(rec[col[i]]), 64); err != nil {
				return false, fmt.Errorf("line %d: %v", line, err)
			}
		}
		c.Add(sensors.MagSample{Mag: [3]float64{v[0], v[1], v[2]}, Accel: [3]float64{v[3], v[4], v[5]}})
	}
}
