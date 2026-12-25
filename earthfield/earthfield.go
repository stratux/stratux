// Package earthfield gives the earth's magnetic field at any position and date, from the World
// Magnetic Model (WMM) of NOAA and the British Geological Survey.
//
// To update it every five years, replace WMM.COF with the new official file. Nothing else changes.
package earthfield

import (
	"bufio"
	_ "embed"
	"fmt"
	"math"
	"strings"
	"time"
)

//go:embed WMM.COF
var cofFile string

const (
	maxDegree = 12
	validity  = 5.0 // years

	earthRadius = 6371.2 // km, the model's reference radius
	wgs84A      = 6378.137
	wgs84F      = 1 / 298.257223563
)

// Field is the earth's magnetic field in uT: true north, east and down.
type Field struct{ North, East, Down float64 }

// Horizontal is the part of the field that a compass uses, in uT.
func (f Field) Horizontal() float64 { return math.Hypot(f.North, f.East) }

// Total is the field strength in uT.
func (f Field) Total() float64 { return math.Hypot(f.Horizontal(), f.Down) }

// Declination is the angle from true to magnetic north in degrees, positive east.
func (f Field) Declination() float64 { return math.Atan2(f.East, f.North) * 180 / math.Pi }

// Inclination is the dip below the horizon in degrees, positive down.
func (f Field) Inclination() float64 { return math.Atan2(f.Down, f.Horizontal()) * 180 / math.Pi }

type coefficient struct {
	n, m         int
	g, h, dg, dh float64 // nT and nT per year
}

// Model is one release of the WMM.
type Model struct {
	Name  string
	Epoch float64 // first year that it covers
	coefs []coefficient
}

// Default is the model in WMM.COF.
var Default = mustParse(cofFile)

func mustParse(s string) *Model {
	m, err := Parse(s)
	if err != nil {
		panic(err) // WMM.COF is built in, so any test run catches this
	}
	return m
}

// Parse reads an official .COF file.
func Parse(s string) (*Model, error) {
	sc := bufio.NewScanner(strings.NewReader(s))
	if !sc.Scan() {
		return nil, fmt.Errorf("earthfield: empty coefficient file")
	}
	model := new(Model)
	if _, err := fmt.Sscan(sc.Text(), &model.Epoch, &model.Name); err != nil {
		return nil, fmt.Errorf("earthfield: bad first line: %v", err)
	}
	for sc.Scan() {
		if line := strings.TrimSpace(sc.Text()); line == "" || strings.HasPrefix(line, "9999") {
			continue
		}
		var c coefficient
		if _, err := fmt.Sscan(sc.Text(), &c.n, &c.m, &c.g, &c.h, &c.dg, &c.dh); err != nil {
			return nil, fmt.Errorf("earthfield: bad line %q: %v", sc.Text(), err)
		}
		if c.n < 1 || c.n > maxDegree || c.m < 0 || c.m > c.n {
			return nil, fmt.Errorf("earthfield: unexpected term %d,%d", c.n, c.m)
		}
		model.coefs = append(model.coefs, c)
	}
	if want := maxDegree * (maxDegree + 3) / 2; len(model.coefs) != want {
		return nil, fmt.Errorf("earthfield: %d terms, want %d", len(model.coefs), want)
	}
	return model, nil
}

// Valid reports whether the model covers the date. Outside its years the model still gives an
// answer, which slowly gets worse.
func (model *Model) Valid(t time.Time) bool {
	y := decimalYear(t)
	return y >= model.Epoch && y < model.Epoch+validity
}

func decimalYear(t time.Time) float64 {
	t = t.UTC()
	start := time.Date(t.Year(), 1, 1, 0, 0, 0, 0, time.UTC)
	end := start.AddDate(1, 0, 0)
	return float64(t.Year()) + t.Sub(start).Hours()/end.Sub(start).Hours()
}

// At returns the field at a latitude and longitude in degrees (north and east positive) and a
// height above the WGS84 ellipsoid in km.
func (model *Model) At(lat, lon, height float64, t time.Time) (Field, error) {
	return model.at(lat, lon, height, decimalYear(t))
}

// Near is like At, for a computer whose clock may be wrong: a date outside the model's years, plus five more
// years in case nobody has updated WMM.COF, is replaced by the nearest date inside.
func (model *Model) Near(lat, lon, height float64, t time.Time) (Field, error) {
	y := math.Max(model.Epoch, math.Min(model.Epoch+2*validity, decimalYear(t)))
	return model.at(lat, lon, height, y)
}

func (model *Model) at(lat, lon, height, year float64) (Field, error) {
	// Written so that NaN fails too.
	if !(lat >= -90 && lat <= 90 && lon >= -360 && lon <= 360 && height > -10 && height < 1000) {
		return Field{}, fmt.Errorf("earthfield: bad position %v, %v, %v km", lat, lon, height)
	}
	lat = math.Max(-89.999, math.Min(89.999, lat)) // east and north mean nothing at the poles
	phi, lambda := lat*math.Pi/180, lon*math.Pi/180

	// From the position on the ellipsoid to distance and angle from the earth's center.
	e2 := wgs84F * (2 - wgs84F)
	rc := wgs84A / math.Sqrt(1-e2*math.Sin(phi)*math.Sin(phi))
	p := (rc + height) * math.Cos(phi)
	z := (rc*(1-e2) + height) * math.Sin(phi)
	r := math.Hypot(p, z)
	sin, cos := z/r, p/r // of the geocentric latitude

	// Schmidt semi-normalized Legendre functions, and their slopes with respect to colatitude.
	var P, dP [maxDegree + 1][maxDegree + 1]float64
	P[0][0] = 1
	for n := 1; n <= maxDegree; n++ {
		for m := 0; m < n; m++ {
			q := math.Sqrt(float64(n*n - m*m))
			a := float64(2*n-1) / q
			P[n][m] = a * sin * P[n-1][m]
			dP[n][m] = a * (sin*dP[n-1][m] - cos*P[n-1][m])
			if n-1 > m {
				b := math.Sqrt(float64((n-1)*(n-1)-m*m)) / q
				P[n][m] -= b * P[n-2][m]
				dP[n][m] -= b * dP[n-2][m]
			}
		}
		k := 1.0
		if n > 1 {
			k = math.Sqrt(float64(2*n-1) / float64(2*n))
		}
		P[n][n] = k * cos * P[n-1][n-1]
		dP[n][n] = k * (cos*dP[n-1][n-1] + sin*P[n-1][n-1])
	}

	var north, east, down float64 // geocentric, nT
	dt := year - model.Epoch
	for _, c := range model.coefs {
		g, h := c.g+dt*c.dg, c.h+dt*c.dh
		s, co := math.Sincos(float64(c.m) * lambda)
		f := math.Pow(earthRadius/r, float64(c.n+2))
		north += f * (g*co + h*s) * dP[c.n][c.m]
		east += f * float64(c.m) * (g*s - h*co) * P[c.n][c.m] / cos
		down -= f * float64(c.n+1) * (g*co + h*s) * P[c.n][c.m]
	}

	// Tilt from "toward the earth's center" to true local down.
	s, co := math.Sincos(math.Asin(sin) - phi)
	return Field{
		North: (north*co - down*s) / 1000,
		East:  east / 1000,
		Down:  (north*s + down*co) / 1000,
	}, nil
}
