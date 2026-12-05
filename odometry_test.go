package main

import (
	"encoding/json"
	"fmt"
	"math"
	"os"
	"path/filepath"
	"testing"
)

// ---------- synthetic road ----------

// testRoad is a winding road: straight, a left curve (R 80 m), straight, a right
// hairpin-ish curve (R 50 m, 150 degrees), straight.
type testRoad struct {
	base *RoadPath // for local metres <-> lat/lon
	path *RoadPath
}

func newTestRoad() testRoad {
	base := &RoadPath{lat0: 37.0, lon0: -122.0, cos0: math.Cos(37.0 * TO_RADIANS)}
	xs, ys := []float64{0}, []float64{0}
	heading := 0.0 // radians, 0 = north, clockwise positive
	add := func(length, radius float64, left bool) {
		step := 2.0
		for d := step; d <= length+1e-9; d += step {
			if radius > 0 {
				dh := step / radius
				if left {
					heading -= dh
				} else {
					heading += dh
				}
			}
			xs = append(xs, xs[len(xs)-1]+step*math.Sin(heading))
			ys = append(ys, ys[len(ys)-1]+step*math.Cos(heading))
		}
	}
	add(300, 0, false)
	add(150, 80, true)
	add(200, 0, false)
	add(50*150*math.Pi/180, 50, false)
	add(1500, 0, false)
	lats, lons := make([]float64, len(xs)), make([]float64, len(xs))
	for i := range xs {
		lats[i], lons[i] = base.ToLatLon(xs[i], ys[i])
	}
	return testRoad{base: base, path: NewRoadPath(lats, lons)}
}

// offsetPoint returns the point at s, moved `side` metres to the right of the road
// and `along` metres along it.
func (r testRoad) offsetPoint(s, side, along float64) (float64, float64) {
	x, y := r.path.xyAt(s + along)
	h := r.path.HeadingAt(s+along) * TO_RADIANS
	x += side * math.Cos(h)
	y -= side * math.Sin(h)
	return r.path.ToLatLon(x, y)
}

func distM(lat1, lon1, lat2, lon2 float64) float64 {
	return DistanceToPoint(lat1*TO_RADIANS, lon1*TO_RADIANS, lat2*TO_RADIANS, lon2*TO_RADIANS)
}

// noise is a small deterministic pseudo-random sequence in [-1, 1].
func noise(i int) float64 {
	return math.Sin(float64(i)*12.9898+0.5) * math.Cos(float64(i)*4.1414)
}

type simOpts struct {
	speed      float64                            // m/s
	seconds    int                                //
	wheelScale float64                            // wheel distance / true distance
	gps        func(t int, s float64) *[3]float64 // lat, lon, accuracy; nil = no fix
	bearing    func(t int, s float64) float64     // car heading; default: the road's
}

type simStep struct {
	t       int
	trueS   float64
	trueLat float64
	trueLon float64
	in      PositionInput
}

func simulate(r testRoad, o simOpts) []simStep {
	if o.wheelScale == 0 {
		o.wheelScale = 1
	}
	steps := []simStep{}
	for t := 0; t <= o.seconds; t++ {
		s := o.speed * float64(t)
		lat, lon := r.path.PointAt(s)
		odo := s * o.wheelScale
		brg := r.path.HeadingAt(s)
		if o.bearing != nil {
			brg = o.bearing(t, s)
		}
		in := PositionInput{Latitude: lat, Longitude: lon, Bearing: brg, Odometer: &odo,
			VEgo: o.speed * o.wheelScale, MonoTime: int64(t) * 1e9}
		if g := o.gps(t, s); g != nil {
			in.Gps = &GpsFix{Latitude: g[0], Longitude: g[1], Accuracy: g[2], Speed: o.speed, SpeedAccuracy: 0.3, MonoTime: in.MonoTime}
		}
		steps = append(steps, simStep{t: t, trueS: s, trueLat: lat, trueLon: lon, in: in})
	}
	return steps
}

func cleanGps(r testRoad) func(int, float64) *[3]float64 {
	return func(t int, s float64) *[3]float64 {
		lat, lon := r.offsetPoint(s, 1.5*noise(t), 1.5*noise(t+1000))
		return &[3]float64{lat, lon, 3.0}
	}
}

// ---------- tests ----------

func TestOdoTracksCleanGps(t *testing.T) {
	r := newTestRoad()
	f := NewOdoFilter()
	for _, st := range simulate(r, simOpts{speed: 15, seconds: 120, gps: cleanGps(r)}) {
		f.Step(st.in, r.path, nil)
		if e := distM(f.Lat, f.Lon, st.trueLat, st.trueLon); e > 3 {
			t.Fatalf("t=%d: %.1f m from the true position with clean GPS", st.t, e)
		}
		if st.t > 2 && (f.GpsStatus != GPS_STATUS_OK || f.PositionStatus() != POS_STATUS_OK) {
			t.Fatalf("t=%d: status %s/%s with clean GPS", st.t, f.GpsStatus, f.PositionStatus())
		}
	}
}

// GPS drifts 30 m off the road (and 5 m along it) for a minute while still reporting
// 4 m accuracy, as on Empire Grade.
func TestOdoHoldsRoadThroughDrift(t *testing.T) {
	r := newTestRoad()
	drift := func(t int, s float64) *[3]float64 {
		if t >= 40 && t < 100 {
			lat, lon := r.offsetPoint(s, 30+3*noise(t), 5)
			return &[3]float64{lat, lon, 4.0}
		}
		return cleanGps(r)(t, s)
	}
	f := NewOdoFilter()
	degradedAt, okAgainAt := -1, -1
	for _, st := range simulate(r, simOpts{speed: 15, seconds: 130, gps: drift}) {
		f.Step(st.in, r.path, nil)
		if e := distM(f.Lat, f.Lon, st.trueLat, st.trueLon); e > 8 {
			t.Fatalf("t=%d: %.1f m from the true position during drift", st.t, e)
		}
		if degradedAt < 0 && f.GpsStatus == GPS_STATUS_DEGRADED {
			degradedAt = st.t
		}
		if degradedAt >= 0 && okAgainAt < 0 && st.t >= 100 && f.GpsStatus == GPS_STATUS_OK {
			okAgainAt = st.t
		}
	}
	if degradedAt < 40 || degradedAt > 43 {
		t.Errorf("GPS warning at t=%d, want within 3 s of the drift starting at 40", degradedAt)
	}
	if okAgainAt < 100 || okAgainAt > 103 {
		t.Errorf("GPS warning cleared at t=%d, want within 3 s of the drift ending at 100", okAgainAt)
	}
	if f.Resets != 0 {
		t.Errorf("filter restarted %d times; drift alone must not restart it", f.Resets)
	}
}

func TestOdoOutage(t *testing.T) {
	r := newTestRoad()
	for _, c := range []struct {
		seconds    int
		wantStatus string
	}{{30, POS_STATUS_OK}, {60, POS_STATUS_UNCERTAIN}, {120, POS_STATUS_UNTRUSTED}} {
		gps := func(t int, s float64) *[3]float64 {
			if t >= 20 && t < 20+c.seconds {
				return nil
			}
			return cleanGps(r)(t, s)
		}
		f := NewOdoFilter()
		for _, st := range simulate(r, simOpts{speed: 15, seconds: 20 + c.seconds + 5, wheelScale: 1.01, gps: gps}) {
			f.Step(st.in, r.path, nil)
			if st.t == 20+c.seconds-1 {
				e := distM(f.Lat, f.Lon, st.trueLat, st.trueLon)
				if e > 2*f.Sigma() {
					t.Errorf("%d s outage: %.1f m off, more than 2 sigma (%.1f m)", c.seconds, e, f.Sigma())
				}
				if f.PositionStatus() != c.wantStatus {
					t.Errorf("%d s outage: position %s (sigma %.1f m), want %s", c.seconds, f.PositionStatus(), f.Sigma(), c.wantStatus)
				}
				if f.GpsStatus != GPS_STATUS_DEGRADED {
					t.Errorf("%d s outage: GPS status %s, want degraded", c.seconds, f.GpsStatus)
				}
			}
			if st.t == 20+c.seconds+3 && (f.GpsStatus != GPS_STATUS_OK || f.PositionStatus() != POS_STATUS_OK) {
				t.Errorf("%d s outage: 3 s after GPS returned, status %s/%s", c.seconds, f.GpsStatus, f.PositionStatus())
			}
		}
	}
}

func TestOdoLearnsWheelScale(t *testing.T) {
	r := newTestRoad()
	f := NewOdoFilter()
	for _, st := range simulate(r, simOpts{speed: 2.5, seconds: 900, wheelScale: 0.97, gps: cleanGps(r)}) {
		st.in.VEgo = 15 * 0.97 // above the learning threshold; scale learning only looks at speeds
		st.in.Gps.Speed = 15
		f.Step(st.in, r.path, nil)
	}
	if want := 1 / 0.97; math.Abs(f.K-want) > 0.01 {
		t.Errorf("wheel scale %.4f after 900 fixes, want about %.4f", f.K, want)
	}
}

// ---------- turning off vs drifting next to a side road ----------

// branch builds a road leaving the test road at distance `at` (which must be a road point),
// angled `angle` degrees to the right, for `diverge` metres, then running parallel for
// `parallel` metres. Its first node is the junction, shared with the test road.
func branch(r testRoad, at, angle, diverge, parallel float64) *RoadPath {
	x, y := r.path.xyAt(at)
	h := r.path.HeadingAt(at)
	lats, lons := []float64{}, []float64{}
	add := func() {
		la, lo := r.path.ToLatLon(x, y)
		lats, lons = append(lats, la), append(lons, lo)
	}
	add()
	for d := 5.0; d <= diverge; d += 5 {
		x += 5 * math.Sin((h+angle)*TO_RADIANS)
		y += 5 * math.Cos((h+angle)*TO_RADIANS)
		add()
	}
	for d := 5.0; d <= parallel; d += 5 {
		x += 5 * math.Sin(h*TO_RADIANS)
		y += 5 * math.Cos(h*TO_RADIANS)
		add()
	}
	return NewRoadPath(lats, lons)
}

// candidatesFrom acts like mapd's otherRoadsAt over a set of roads: those within 8 m of
// the point that run along the bearing (either way).
func candidatesFrom(roads ...*RoadPath) OtherRoadFunc {
	return func(lat, lon, bearing float64) []RoadCandidate {
		out := []RoadCandidate{}
		for _, rd := range roads {
			p := rd.Project(lat, lon, 0, -1, 0, 0)
			if !p.Found || p.Lateral > ODO_LANE_HALF+4 {
				continue
			}
			d := angleDiff(rd.HeadingAt(p.S), bearing)
			if math.Min(d, 180-d) >= 45 {
				continue
			}
			c := RoadCandidate{}
			for i := range rd.X {
				la, lo := rd.ToLatLon(rd.X[i], rd.Y[i])
				c.Nodes = append(c.Nodes, [2]float64{la, lo})
			}
			out = append(out, c)
		}
		return out
	}
}

// turnScenario: the car really drives onto road b at distance `at`. Returns the first
// second the estimate is on the side road, more than 10 m from the main road (-1 if never).
// (A sharp turn is caught as soon as the car's heading no longer matches the road; a
// shallow one by the junction check.)
func turnScenario(t *testing.T, r testRoad, b *RoadPath, at, speed float64, seconds int) int {
	truth := func(s float64) (float64, float64, float64) {
		if s <= at {
			la, lo := r.path.PointAt(s)
			return la, lo, r.path.HeadingAt(s)
		}
		la, lo := b.PointAt(s - at)
		return la, lo, b.HeadingAt(s - at)
	}
	opts := simOpts{speed: speed, seconds: seconds,
		gps: func(t int, s float64) *[3]float64 {
			la, lo, h := truth(s)
			x, y := r.path.ToXY(la, lo)
			x += 1.5 * noise(t) * math.Cos(h*TO_RADIANS)
			y -= 1.5 * noise(t) * math.Sin(h*TO_RADIANS)
			la, lo = r.path.ToLatLon(x, y)
			return &[3]float64{la, lo, 3}
		},
		bearing: func(t int, s float64) float64 { _, _, h := truth(s); return h },
	}
	f := NewOdoFilter()
	for _, st := range simulate(r, opts) {
		f.Step(st.in, r.path, candidatesFrom(b))
		la, lo, _ := truth(st.trueS)
		off := r.path.Project(la, lo, 0, -1, 0, 0).Lateral
		if off > 10 && distM(f.Lat, f.Lon, la, lo) < 6 {
			return st.t
		}
	}
	return -1
}

func TestOdoLeavesRoadAtJunction(t *testing.T) {
	r := newTestRoad()
	b := branch(r, 200, 90, 300, 0) // right turn onto a side street at t=20
	if at := turnScenario(t, r, b, 200, 10, 40); at < 0 || at > 23 {
		t.Errorf("estimate on the side street at t=%d, want by t=23 after turning at t=20", at)
	}
}

func TestOdoLeavesRoadOnShallowRamp(t *testing.T) {
	r := newTestRoad()
	b := branch(r, 900, 8, 300, 300) // exit ramp off the long straight, 8 degrees right, at 25 m/s
	// gore at t=36; 10 m off about 72 m (3 s) later; then three fixes showing the turn
	if at := turnScenario(t, r, b, 900, 25, 60); at < 0 || at > 42 {
		t.Errorf("estimate on the ramp at t=%d, want within 6 s of the gore at t=36", at)
	}
}

// The car stays on the road; GPS drifts 25 m to the right, right onto a side road that
// branches off just behind and then runs parallel. Only the car's heading tells them apart.
func TestOdoIgnoresDriftOntoSideRoad(t *testing.T) {
	r := newTestRoad()
	b := branch(r, 900, 15, 100, 900)
	drift := func(t int, s float64) *[3]float64 {
		if s > 900 && s < 900+60*15 {
			off := math.Min(25, (s-900)*0.26) + 1.5*noise(t) // drifts out over about 6 s, then stays
			la, lo := r.offsetPoint(s, off, 0)
			return &[3]float64{la, lo, 4}
		}
		return cleanGps(r)(t, s)
	}
	f := NewOdoFilter()
	for _, st := range simulate(r, simOpts{speed: 15, seconds: 125, gps: drift}) {
		f.Step(st.in, r.path, candidatesFrom(b))
		if e := distM(f.Lat, f.Lon, st.trueLat, st.trueLon); e > 8 {
			t.Fatalf("t=%d: %.1f m from the true position", st.t, e)
		}
	}
	if f.Resets != 0 {
		t.Errorf("filter jumped to the side road %d times while only GPS drifted", f.Resets)
	}
}

// Forks and ramps of 8 degrees or more at normal speeds, and 12 degrees or more at
// 10 m/s, must be recognised within 8 s.
func TestOdoForkSweep(t *testing.T) {
	r := newTestRoad()
	for _, c := range []struct{ angle, speed float64 }{
		{8, 15}, {8, 20}, {8, 30}, {12, 10}, {12, 20}, {20, 10}, {20, 30}, {35, 15}, {50, 20}, {50, 30},
	} {
		b := branch(r, 900, c.angle, 700, 0)
		at := turnScenario(t, r, b, 900, c.speed, int(900/c.speed)+40)
		if after := float64(at) - 900/c.speed; at < 0 || after > 8 {
			t.Errorf("%.0f degree fork at %.0f m/s: recognised %.0f s after the fork (at=%d), want within 8 s", c.angle, c.speed, after, at)
		}
	}
}

func TestLeftViaJunction(t *testing.T) {
	r := newTestRoad()
	b := branch(r, 200, 90, 300, 0)
	cand := candidatesFrom(b)
	at := func(d float64) (float64, float64) { return b.PointAt(d) }
	brg := b.HeadingAt(50)
	own := RoadCandidate{}
	for i := range r.path.X {
		la, lo := r.path.ToLatLon(r.path.X[i], r.path.Y[i])
		own.Nodes = append(own.Nodes, [2]float64{la, lo})
	}
	la, lo := at(30)
	if !leftViaJunction(r.path, cand(la, lo, brg), 230, 30, la, lo, brg) {
		t.Errorf("30 m down a side street that branched 30 m back should count")
	}
	if leftViaJunction(r.path, []RoadCandidate{own}, 230, 30, la, lo, brg) {
		t.Errorf("the road itself (another leg of it) must not count")
	}
	if leftViaJunction(r.path, cand(la, lo, brg), 600, 30, la, lo, brg) {
		t.Errorf("a junction 400 m back must not count")
	}
	la, lo = at(120)
	if leftViaJunction(r.path, cand(la, lo, brg), 240, 120, la, lo, brg) {
		t.Errorf("120 m from a junction passed only 40 m ago must not count")
	}
}

func TestOdoFarOffRestarts(t *testing.T) {
	r := newTestRoad()
	gps := func(t int, s float64) *[3]float64 {
		if t >= 10 {
			la, lo := r.offsetPoint(s, 60, 0)
			return &[3]float64{la, lo, 3}
		}
		return cleanGps(r)(t, s)
	}
	f := NewOdoFilter()
	resetAt := -1
	for _, st := range simulate(r, simOpts{speed: 15, seconds: 30, gps: gps}) {
		f.Step(st.in, r.path, nil)
		if resetAt < 0 && f.Resets > 0 {
			resetAt = st.t
		}
	}
	if resetAt != 20 {
		t.Errorf("restarted at t=%d, want t=20 (10 s more than 50 m off)", resetAt)
	}
}

func TestOdoRestartAndNoOdometry(t *testing.T) {
	r := newTestRoad()
	f := NewOdoFilter()
	steps := simulate(r, simOpts{speed: 15, seconds: 20, gps: cleanGps(r)})
	for _, st := range steps {
		f.Step(st.in, r.path, nil)
	}
	// sunnypilot restarted: odometer back to zero
	zero := 0.0
	in := steps[len(steps)-1].in
	in.Odometer = &zero
	in.MonoTime += 1e9
	f.Step(in, r.path, nil)
	if !f.Valid || f.D != 0 || f.Odo != 0 {
		t.Errorf("odometer reset was not treated as a restart")
	}
	in.Odometer = nil
	f.Step(in, r.path, nil)
	if f.Valid || f.GpsStatus != GPS_STATUS_UNAVAILABLE {
		t.Errorf("without odometry the filter must be off and say so")
	}
	if out := f.Output(in); out.Valid {
		t.Errorf("output must be invalid without odometry")
	}
}

func TestProjectKeepsHairpinLeg(t *testing.T) {
	base := &RoadPath{lat0: 37.0, lon0: -122.0, cos0: math.Cos(37.0 * TO_RADIANS)}
	// up 200 m, tight U-turn, back down 200 m, 20 m to the east
	xs, ys := []float64{}, []float64{}
	for y := 0.0; y <= 200; y += 5 {
		xs, ys = append(xs, 0), append(ys, y)
	}
	for a := 0.0; a <= 180; a += 15 {
		xs, ys = append(xs, 10-10*math.Cos(a*TO_RADIANS)), append(ys, 200+10*math.Sin(a*TO_RADIANS))
	}
	for y := 200.0; y >= 0; y -= 5 {
		xs, ys = append(xs, 20), append(ys, y)
	}
	lats, lons := make([]float64, len(xs)), make([]float64, len(xs))
	for i := range xs {
		lats[i], lons[i] = base.ToLatLon(xs[i], ys[i])
	}
	p := NewRoadPath(lats, lons)
	// a fix 14 m east of the up leg: closer to the down leg (6 m), but heading north
	lat, lon := base.ToLatLon(14, 100)
	any := p.Project(lat, lon, 0, -1, 0, 0)
	north := p.Project(lat, lon, 0, ODO_HEADING_LIMIT, 0, 0)
	if any.S < 300 {
		t.Fatalf("test setup: unrestricted projection should pick the down leg, got s=%.0f", any.S)
	}
	if math.Abs(north.S-100) > 1 || math.Abs(north.Lateral-14) > 0.5 {
		t.Errorf("heading-restricted projection gave s=%.1f lateral=%.1f, want s=100 lateral=14", north.S, north.Lateral)
	}
}

// ---------- replay of real drives (fixtures are not in the repo) ----------

type replayFixture struct {
	Name   string          `json:"name"`
	Path   [][2]float64    `json:"path"`
	Inputs []PositionInput `json:"inputs"`
}

type traceRow struct {
	T, Lat, Lon, Sigma, Lateral float64
	Gps, Pos                    string
	OnRoad                      bool
	GpsLat, GpsLon              float64
}

// Set ODO_FIXTURES to a directory of odo_*.json files built by gen_fixture.py to
// replay real drives. ODO_TRACE_DIR, if set, receives a per-second trace of each.
func TestOdoReplayDrives(t *testing.T) {
	dir := os.Getenv("ODO_FIXTURES")
	if dir == "" {
		t.Skip("ODO_FIXTURES not set")
	}
	files, _ := filepath.Glob(filepath.Join(dir, "odo_*.json"))
	for _, file := range files {
		data, err := os.ReadFile(file)
		if err != nil {
			t.Fatal(err)
		}
		var fx replayFixture
		if err := json.Unmarshal(data, &fx); err != nil {
			t.Fatal(err)
		}
		lats, lons := make([]float64, len(fx.Path)), make([]float64, len(fx.Path))
		for i, p := range fx.Path {
			lats[i], lons[i] = p[0], p[1]
		}
		path := NewRoadPath(lats, lons)
		f := NewOdoFilter()
		trace := []traceRow{}
		offRoad := 0
		for i, in := range fx.Inputs {
			f.Step(in, path, nil)
			row := traceRow{T: float64(in.MonoTime) / 1e9, Lat: f.Lat, Lon: f.Lon, Sigma: f.Sigma(), Lateral: f.Lateral,
				Gps: f.GpsStatus, Pos: f.PositionStatus(), OnRoad: f.OnPath}
			if in.Gps != nil {
				row.GpsLat, row.GpsLon = in.Gps.Latitude, in.Gps.Longitude
			}
			trace = append(trace, row)
			if i > 5 && !f.OnPath {
				offRoad++
			}
		}
		t.Logf("%s: %d s, accepted %d, rejected %d, re-anchored %d, restarted %d, off road %d s, wheel scale %.4f",
			fx.Name, len(fx.Inputs), f.Accepted, f.Rejected, f.Reanchors, f.Resets, offRoad, f.K)
		if offRoad > 0 {
			t.Errorf("%s: estimate left the road for %d s", fx.Name, offRoad)
		}

		// Worst case for the turn check: a mapped side road running exactly where the
		// drifted GPS went, joined to this road where the drift began. The car never left
		// the road, so the filter must not jump onto it.
		if fake := driftRoad(path, fx.Inputs, trace); fake != nil {
			f2 := NewOdoFilter()
			off2 := 0
			for i, in := range fx.Inputs {
				f2.Step(in, path, candidatesFrom(fake))
				if i > 5 && !f2.OnPath {
					off2++
				}
			}
			t.Logf("%s with a side road along the drift (%.0f m): restarted %d, off road %d s, fixes that looked like a turn %d",
				fx.Name, fake.Length(), f2.Resets, off2, f2.TurnFixes)
			if f2.Resets > 0 || off2 > 0 {
				t.Errorf("%s: jumped onto a side road that only the drifted GPS was on", fx.Name)
			}
		}
		if out := os.Getenv("ODO_TRACE_DIR"); out != "" {
			b, _ := json.Marshal(trace)
			_ = os.WriteFile(filepath.Join(out, fmt.Sprintf("trace_%s.json", fx.Name)), b, 0o644)
		}
	}
}

// driftRoad builds a road through the GPS fixes of the longest stretch where GPS was more
// than ODO_LANE_HALF off the road, starting with a junction node on the road where it began.
func driftRoad(path *RoadPath, inputs []PositionInput, trace []traceRow) *RoadPath {
	bestA, bestB, a := -1, -1, -1
	for i := 0; i <= len(trace); i++ {
		off := i < len(trace) && inputs[i].Gps != nil && trace[i].Lateral > ODO_LANE_HALF && trace[i].Lateral < 1e6
		if off && a < 0 {
			a = i
		} else if !off && a >= 0 {
			if i-a > bestB-bestA {
				bestA, bestB = a, i
			}
			a = -1
		}
	}
	if bestA < 0 || bestB-bestA < 5 {
		return nil
	}
	start := path.Project(trace[bestA].Lat, trace[bestA].Lon, 0, -1, 0, 0)
	jx, jy := path.xyAt(start.S)
	j := path.VertexNear(jx, jy, 50)
	if j < 0 {
		return nil
	}
	jl, jo := path.ToLatLon(path.X[j], path.Y[j])
	lats, lons := []float64{jl}, []float64{jo}
	for i := bestA; i < bestB; i++ {
		lats, lons = append(lats, inputs[i].Gps.Latitude), append(lons, inputs[i].Gps.Longitude)
	}
	return NewRoadPath(lats, lons)
}
