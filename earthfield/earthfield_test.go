package earthfield

import (
	"bufio"
	"fmt"
	"math"
	"os"
	"strings"
	"testing"
	"time"
)

// The official test values: date, height, latitude, longitude, D, I, H, then north, east, down.
func TestOfficialValues(t *testing.T) {
	f, err := os.Open("testdata/WMM2025_TEST_VALUES.txt")
	if err != nil {
		t.Fatal(err)
	}
	defer f.Close()
	n, worst := 0, 0.0
	for sc := bufio.NewScanner(f); sc.Scan(); {
		if s := strings.TrimSpace(sc.Text()); s == "" || s[0] < '0' || s[0] > '9' {
			continue
		}
		var v [10]float64
		if err := scan(sc.Text(), v[:]); err != nil {
			t.Fatal(err)
		}
		b, err := Default.at(v[2], v[3], v[1], v[0])
		if err != nil {
			t.Fatal(err)
		}
		for _, d := range []float64{b.North*1000 - v[7], b.East*1000 - v[8], b.Down*1000 - v[9]} {
			worst = math.Max(worst, math.Abs(d))
		}
		n++
	}
	t.Logf("%d official positions, worst difference %.2f nT", n, worst)
	if n < 10 || worst > 0.11 {
		t.Error("doesn't match the official values")
	}
}

func scan(s string, v []float64) error {
	f := strings.Fields(s)
	if len(f) < len(v) {
		return fmt.Errorf("short line %q", s)
	}
	for i := range v {
		if _, err := fmt.Sscan(f[i], &v[i]); err != nil {
			return err
		}
	}
	return nil
}

func TestLimits(t *testing.T) {
	now := time.Date(2026, 12, 15, 0, 0, 0, 0, time.UTC)
	if !Default.Valid(now) || Default.Valid(now.AddDate(4, 0, 0)) {
		t.Error("wrong validity dates")
	}
	for _, p := range [][2]float64{{91, 0}, {0, 361}, {math.NaN(), 0}, {0, math.Inf(1)}} {
		if _, err := Default.At(p[0], p[1], 0, now); err == nil {
			t.Error("accepted", p)
		}
	}
	// Everywhere, with no gaps at the poles, the equator or the date line.
	for lat := -90.0; lat <= 90; lat += 2.5 {
		for lon := -180.0; lon <= 180; lon += 2.5 {
			b, err := Default.At(lat, lon, 0, now)
			if err != nil || !(b.Total() > 20 && b.Total() < 70) {
				t.Fatal(lat, lon, b, err)
			}
		}
		a, _ := Default.At(lat, -180, 0, now)
		b, _ := Default.At(lat, 180, 0, now)
		if math.Abs(a.East-b.East) > 1e-6 {
			t.Error("jump at the date line, latitude", lat)
		}
	}
	for _, bad := range []string{"", "x", "2025 WMM\n1 0 1 2 3 4\n"} {
		if _, err := Parse(bad); err == nil {
			t.Errorf("accepted file %q", bad)
		}
	}
}

func BenchmarkAt(b *testing.B) {
	for i := 0; i < b.N; i++ {
		Default.at(36.13, -95.93, 1, 2026.95)
	}
}

// A clock that was never set must not spoil the answer.
func TestNear(t *testing.T) {
	at := func(year int) Field {
		f, err := Default.Near(45.5, -122.7, 0, time.Date(year, 6, 1, 0, 0, 0, 0, time.UTC))
		if err != nil {
			t.Fatal(err)
		}
		return f
	}
	if math.Abs(at(1970).Total()-at(2026).Total()) > 0.5 || math.Abs(at(1970).Declination()-at(2026).Declination()) > 0.5 {
		t.Error("1970:", at(1970), "2026:", at(2026))
	}
	want, _ := Default.At(45.5, -122.7, 0, time.Date(2026, 6, 1, 0, 0, 0, 0, time.UTC))
	if at(2026) != want {
		t.Error("a good date was changed")
	}
}
