package main

// Along-road position filter: wheel odometry + GPS, weighted by confidence.
//
// GPS on mountain roads drifts: on Empire Grade it sat 20-37 m off the road for over
// a minute while reporting 3-5 m accuracy, and mapd lost the road both times. Wheel
// speed does not drift that way: over those stretches it agreed with GPS Doppler
// speed to within 0.7%. So the position is carried along the road by the distance
// the wheels report, and GPS pulls it back only as far as its real error allows.
//
// Motion:      s += k * (odometer change), k = wheel scale learned from GPS Doppler speed.
// Uncertainty: grows with distance since the last GPS fix that was used:
//              sigma_odo = ODO_MAP_FRAC * D. 2% covers the wheel scale plus the
//              difference between map length and driven length (up to about 2%/km
//              on Empire Grade).
// GPS:         used once a second, sigma_gps^2 = max(accuracy, 3)^2 + (lateral - 4 m)^2,
//              so a fix that is off the road counts for less the further off it is.
//              Fixes more than 3 sigma from the estimate are rejected. If GPS keeps
//              disagreeing for 8 s while sitting on the road, the estimate jumps to it.
// Leaving:     a sharp turn (car heading more than 60 degrees off the road) drops the road at
//              once and follows GPS. A shallow one (a fork, a ramp) is recognised from GPS
//              fixes that are all of
//                - more than 10 m off this road, on another mapped road running the car's way,
//                - that branches off this road at a junction the car passed recently
//                  (150 m, or more for a larger GPS offset); a road sharing nodes all along
//                  this one is this road (e.g. the other leg of a hairpin) and doesn't count,
//                - moving away from this road over the last 3 fixes, at least 5 cm per metre,
//                - matched by the car's own heading (the localizer's, which is gyro-based):
//                  over those fixes it points toward that side by more than 2 degrees plus
//                  what a 10 m position error on a curve could explain, and by at least
//                  half the angle the GPS movement implies.
//              GPS drift moves the fix (and the GPS's own course) but not the car's heading,
//              so drift fails the last test even if a public road lies under the drifted fix.
//              Each such fix still raises the position uncertainty to at least the GPS
//              offset (SCC-M brakes earlier; warns past 25 m); three in a row restart the
//              filter from GPS. GPS more than 50 m off for 10 s also restarts it.
// Status:      GPS 'ok' / 'degraded' (no fix, rejected, or >10 m off the road, for 2 s).
//              Position 'ok' (sigma < 10 m) / 'uncertain' (< 25 m) / 'untrusted'.
//
// Checked against two drives on Empire Grade: through a 95 s GPS drift (median 16 m,
// max 37 m off the road) the estimate stayed on the road with sigma under 3 m and was
// within 2 m of GPS once it recovered. In simulated GPS outages of 30/60/120 s the
// median error was 4/7/16 m, inside 2 sigma in 52 of 56 runs.

import (
	"encoding/json"
	"math"
)

const (
	ODO_MAP_FRAC       = 0.02  // sigma growth per metre travelled without a usable fix
	ODO_Q_TIME         = 0.05  // m^2/s, extra growth while stopped or creeping
	ODO_LANE_HALF      = 4.0   // m, GPS this close to the centreline counts as on the road
	ODO_GATE           = 3.0   // sigmas, innovation gate
	ODO_GPS_PERIOD     = 0.9   // s, minimum time between fixes used (10 Hz fixes are not independent)
	ODO_REANCHOR_TIME  = 8.0   // s, on-road GPS disagreeing this long is believed
	ODO_GPS_BAD_LAT    = 10.0  // m, GPS further than this from the road is drifting
	ODO_GPS_BAD_TIME   = 2.0   // s, how long GPS must be bad before the status says so
	ODO_WARN_SIGMA     = 10.0  // m, position 'uncertain' at or above this
	ODO_BAD_SIGMA      = 25.0  // m, position 'untrusted' at or above this
	ODO_FAR_LAT        = 50.0  // m, GPS this far from the road is not used at all
	ODO_FAR_TIME       = 10.0  // s, GPS this far off for this long restarts the filter
	ODO_OTHER_ROAD     = 3     // fixes in a row showing a turn onto another road that restart the filter
	ODO_JUNCTION_TOL   = 1.0   // m, a node of another road this close to a path point is a shared node (OSM junctions share the exact node)
	ODO_SAME_ROAD_SPAN = 30.0  // m, a road sharing 3+ nodes spread over this much of the path is this road
	ODO_JUNCTION_BACK  = 150.0 // m, junctions up to this far behind the estimate count (or 12x the GPS offset + 30 m)
	ODO_DIVERGE_RATE   = 0.05  // m of growth in the GPS offset per m driven, for a turn
	ODO_DIVERGE_MIN    = 1.0   // m, least growth in the GPS offset over the turn window, for a turn
	ODO_TURN_FIXES     = 3     // fixes the car's heading is averaged over
	ODO_TURN_SHARE     = 0.5   // share of the GPS-implied turn angle the car's heading must show
	ODO_TURN_MARGIN    = 2.0   // degrees of heading noise allowed on a straight road
	ODO_MAP_ERROR      = 10.0  // m, along-road error of the estimate plus map drawing error, for the heading allowance on curves
	ODO_HEADING_LIMIT  = 60.0  // degrees, only road segments this close to the car's heading are matched
	ODO_ON_PATH_LAT    = 15.0  // m, estimate further than this from the new path is off it
	ODO_MAX_FIX_AGE    = 1.5   // s, fixes older than this relative to the odometer are ignored
	ODO_MAX_SPEED      = 80.0  // m/s, odometer jumps faster than this mean sunnypilot restarted
	ODO_SCALE_RATE     = 0.002 // per fix, wheel scale learning rate
	ODO_SCALE_MIN_V    = 5.0   // m/s, only learn the wheel scale above this speed
	ODO_SCALE_MAX_SACC = 0.6   // m/s, only learn from Doppler speed this accurate
)

const (
	GPS_STATUS_OK          = "ok"
	GPS_STATUS_DEGRADED    = "degraded"
	GPS_STATUS_UNAVAILABLE = "unavailable" // sunnypilot is not sending odometry
	POS_STATUS_OK          = "ok"
	POS_STATUS_UNCERTAIN   = "uncertain"
	POS_STATUS_UNTRUSTED   = "untrusted"
)

// GpsFix is the raw GPS fix sunnypilot passes along with the localizer position.
type GpsFix struct {
	Latitude      float64 `json:"latitude"`
	Longitude     float64 `json:"longitude"`
	Accuracy      float64 `json:"accuracy"`      // horizontal accuracy the receiver reports (m)
	Speed         float64 `json:"speed"`         // Doppler speed (m/s)
	SpeedAccuracy float64 `json:"speedAccuracy"` // m/s
	MonoTime      int64   `json:"monoTime"`      // ns since boot
}

// PositionInput is LastGPSPosition. latitude/longitude/bearing are the localizer's,
// as before; the other fields are only present when sunnypilot sends odometry.
type PositionInput struct {
	Latitude  float64  `json:"latitude"`
	Longitude float64  `json:"longitude"`
	Bearing   float64  `json:"bearing"`
	Odometer  *float64 `json:"odometer"` // m, wheel distance at MonoTime
	VEgo      float64  `json:"vEgo"`     // m/s, wheel speed at MonoTime
	MonoTime  int64    `json:"monoTime"` // ns since boot
	Gps       *GpsFix  `json:"gps"`      // nil when there is no fix
}

func ParsePositionInput(data []byte) (PositionInput, error) {
	var in PositionInput
	err := json.Unmarshal(data, &in)
	return in, err
}

// PositionOutput is written to MapdPosition for SCC-M and the warnings.
type PositionOutput struct {
	Valid          bool    `json:"valid"`
	Latitude       float64 `json:"latitude"`
	Longitude      float64 `json:"longitude"`
	Bearing        float64 `json:"bearing"`
	Sigma          float64 `json:"sigma"`    // m, 1-sigma along-road position uncertainty
	OnRoad         bool    `json:"onRoad"`   // estimate is being carried along the map's road
	Lateral        float64 `json:"lateral"`  // m, last GPS fix's distance from the road
	MonoTime       int64   `json:"monoTime"` // ns since boot the estimate is for
	GpsStatus      string  `json:"gpsStatus"`
	PositionStatus string  `json:"positionStatus"`
	WheelScale     float64 `json:"wheelScale"`
}

// RoadCandidate is a mapped road near a GPS fix, running along the car's heading.
type RoadCandidate struct {
	Nodes [][2]float64 // latitude, longitude of every node of the road
}

// motionSample is one fix's view of the car's heading against the road's.
type motionSample struct {
	dev    float64 // car heading minus road heading at the estimate (degrees, + right)
	allow  float64 // how much of that the road's curvature alone could explain (degrees)
	offset float64 // GPS fix's distance from the road (m, + right)
	odo    float64 // odometer at the fix (m)
}

// OtherRoadFunc returns the mapped roads that (lat, lon) lies on and that run along bearing.
type OtherRoadFunc func(lat, lon, bearing float64) []RoadCandidate

type OdoFilter struct {
	Valid   bool
	OnPath  bool
	Lat     float64
	Lon     float64
	Bearing float64
	P0      float64 // m^2, variance right after the last GPS fix used
	D       float64 // m, distance travelled since then
	Pt      float64 // m^2, time-based growth since then
	K       float64 // wheel scale
	Odo     float64 // odometer at the estimate (m)
	Mono    float64 // time of the estimate (s)
	Lateral float64

	lastGpsMono    float64
	lastBad        bool
	hasBad         bool
	badSince       float64
	hasDisagree    bool
	disagreeSince  float64
	hasFar         bool
	farSince       float64
	otherRoadFixes int
	GpsStatus      string

	// previous GPS fix, for telling a turn from drift
	prevSide float64        // side of the road the fix was on (+1 right, -1 left), 0 if on it
	motion   []motionSample // the car's heading and the road's, at recent fixes

	Accepted, Rejected, Reanchors, Resets int
	TurnFixes                             int // GPS fixes that looked like a turn onto another road
}

func NewOdoFilter() *OdoFilter {
	return &OdoFilter{K: 1.0, GpsStatus: GPS_STATUS_OK}
}

func (f *OdoFilter) P() float64 {
	return f.P0 + math.Pow(ODO_MAP_FRAC*f.D, 2) + f.Pt
}

func (f *OdoFilter) Sigma() float64 {
	return math.Sqrt(f.P())
}

func (f *OdoFilter) PositionStatus() string {
	s := f.Sigma()
	if s < ODO_WARN_SIGMA {
		return POS_STATUS_OK
	} else if s < ODO_BAD_SIGMA {
		return POS_STATUS_UNCERTAIN
	}
	return POS_STATUS_UNTRUSTED
}

// resetToGps restarts the estimate at a GPS fix, snapped to the road when it is on it.
func (f *OdoFilter) resetToGps(in PositionInput, gps *GpsFix, path *RoadPath, t float64) {
	f.Valid = true
	f.Lat, f.Lon = gps.Latitude, gps.Longitude
	f.OnPath = false
	f.Lateral = 0
	if path != nil {
		proj := path.Project(gps.Latitude, gps.Longitude, in.Bearing, ODO_HEADING_LIMIT, 0, 0)
		if proj.Found && proj.Lateral <= ODO_LANE_HALF+1 {
			f.Lat, f.Lon = path.PointAt(proj.S)
			f.OnPath = true
		}
		f.Lateral = proj.Lateral
	}
	f.Bearing = in.Bearing
	f.P0 = math.Pow(math.Max(gps.Accuracy, 3), 2)
	f.D, f.Pt = 0, 0
	f.Odo = *in.Odometer
	f.Mono = t
	f.lastGpsMono = t
	f.hasDisagree, f.hasFar, f.otherRoadFixes = false, false, 0
	f.prevSide = 0
	f.motion = f.motion[:0]
}

// carTurned reports whether the car's own heading, over the last ODO_TURN_FIXES fixes, has
// turned toward `side` by at least half the angle the GPS fixes' movement away from the road
// implies, beyond what a position error along a curving road could explain. GPS drift moves
// the fix while the car keeps pointing along the road, so it fails this.
func (f *OdoFilter) carTurned(side float64) bool {
	if len(f.motion) < ODO_TURN_FIXES {
		return false
	}
	first, last := f.motion[0], f.motion[len(f.motion)-1]
	driven := last.odo - first.odo
	growth := side * (last.offset - first.offset)
	if driven < 1 || growth < math.Max(ODO_DIVERGE_MIN, ODO_DIVERGE_RATE*driven) {
		return false // not moving away from the road
	}
	implied := math.Asin(math.Min(1, growth/driven)) * TO_DEGREES
	dev, allow := 0.0, 0.0
	for _, m := range f.motion {
		dev += side * m.dev
		allow = math.Max(allow, m.allow)
	}
	dev /= float64(len(f.motion))
	return dev >= ODO_TURN_MARGIN+allow && dev >= ODO_TURN_SHARE*implied
}

func (f *OdoFilter) updateStatus(t float64, bad bool) {
	f.lastBad = bad
	if bad {
		if !f.hasBad {
			f.hasBad, f.badSince = true, t
		}
		if t-f.badSince >= ODO_GPS_BAD_TIME {
			f.GpsStatus = GPS_STATUS_DEGRADED
		}
	} else {
		f.hasBad = false
		f.GpsStatus = GPS_STATUS_OK
	}
}

// advance moves the estimate ds metres forward: along the path when the estimate is
// on it, otherwise straight along the car's heading.
func (f *OdoFilter) advance(ds, bearing float64, path *RoadPath) float64 {
	if path != nil {
		proj := path.Project(f.Lat, f.Lon, bearing, ODO_HEADING_LIMIT, 0, 0)
		if proj.Found && proj.Lateral <= ODO_ON_PATH_LAT {
			s := proj.S + ds
			if s <= path.Length() {
				f.Lat, f.Lon = path.PointAt(s)
				f.OnPath = true
				return s
			}
			// past the end of the known road: go to its end, then straight on
			f.Lat, f.Lon = path.PointAt(path.Length())
			ds = s - path.Length()
		}
	}
	f.OnPath = false
	x := ds * math.Sin(bearing*TO_RADIANS)
	y := ds * math.Cos(bearing*TO_RADIANS)
	f.Lat += y / R * TO_DEGREES
	f.Lon += x / (R * math.Cos(f.Lat*TO_RADIANS)) * TO_DEGREES
	return math.NaN()
}

// Step runs one mapd loop: predict with the odometer, then update with GPS.
// path is the road built on the previous loop; otherRoad may be nil.
func (f *OdoFilter) Step(in PositionInput, path *RoadPath, otherRoad OtherRoadFunc) {
	if in.Odometer == nil {
		f.Valid = false
		f.GpsStatus = GPS_STATUS_UNAVAILABLE
		return
	}
	t := float64(in.MonoTime) / 1e9
	gps := in.Gps
	if gps != nil && math.Abs(float64(in.MonoTime-gps.MonoTime))/1e9 > ODO_MAX_FIX_AGE {
		gps = nil
	}

	dt := t - f.Mono
	dOdo := *in.Odometer - f.Odo
	restarted := dt < 0 || dOdo < -0.01 || dOdo > ODO_MAX_SPEED*math.Max(dt, 0)+5
	if !f.Valid || restarted {
		if gps == nil {
			f.Valid = false
			f.updateStatus(t, true)
			return
		}
		f.resetToGps(in, gps, path, t)
		f.updateStatus(t, false)
		return
	}

	// ---- predict ----
	ds := f.K * math.Max(dOdo, 0)
	s := f.advance(ds, in.Bearing, path)
	f.D += ds
	f.Pt += ODO_Q_TIME * math.Max(dt, 0)
	f.Odo, f.Mono, f.Bearing = *in.Odometer, t, in.Bearing

	// ---- update ----
	if gps == nil {
		f.updateStatus(t, true)
		return
	}
	if in.VEgo > ODO_SCALE_MIN_V && gps.SpeedAccuracy > 0 && gps.SpeedAccuracy < ODO_SCALE_MAX_SACC {
		f.K += ODO_SCALE_RATE * (gps.Speed/in.VEgo - f.K)
	}
	if t-f.lastGpsMono < ODO_GPS_PERIOD {
		f.updateStatus(t, f.lastBad)
		return
	}
	f.lastGpsMono = t

	if !f.OnPath || math.IsNaN(s) {
		// no road to hold on to: GPS is the best there is
		f.resetToGps(in, gps, path, t)
		f.updateStatus(t, false)
		return
	}

	window := math.Max(100, 4*f.Sigma()+50)
	gp := path.Project(gps.Latitude, gps.Longitude, in.Bearing, ODO_HEADING_LIMIT, s-window, s+window)
	lateral := math.MaxFloat64
	if gp.Found {
		lateral = gp.Lateral
	}
	f.Lateral = lateral

	// Has the car turned off this road? See the header for the tests.
	side := 0.0
	if gp.Found && lateral > ODO_LANE_HALF {
		side = gp.Side
	}
	// the car's heading against the road's; on a curve, an along-road error of ODO_MAP_ERROR
	// alone shifts the road's heading by curvature x error, so that much is allowed for
	curv := math.Abs(signedAngle(path.HeadingAt(s-10), path.HeadingAt(s+10))) / 20 // degrees per metre
	signed := 0.0
	if gp.Found {
		signed = gp.Side * lateral
	}
	f.motion = append(f.motion, motionSample{dev: signedAngle(path.HeadingAt(s), in.Bearing),
		allow: curv * (f.Sigma() + ODO_MAP_ERROR), offset: signed, odo: *in.Odometer})
	if len(f.motion) > ODO_TURN_FIXES {
		f.motion = f.motion[1:]
	}
	turning := false
	if lateral > ODO_GPS_BAD_LAT && side != 0 && side == f.prevSide && otherRoad != nil && f.carTurned(side) {
		turning = leftViaJunction(path, otherRoad(gps.Latitude, gps.Longitude, in.Bearing), s, lateral,
			gps.Latitude, gps.Longitude, in.Bearing)
	}
	f.prevSide = side
	if turning {
		f.TurnFixes++
		f.otherRoadFixes++
		f.P0 = math.Max(f.P0, lateral*lateral) // may have left the road: not sure where we are
	} else {
		f.otherRoadFixes = 0
	}
	if lateral > ODO_FAR_LAT {
		if !f.hasFar {
			f.hasFar, f.farSince = true, t
		}
	} else {
		f.hasFar = false
	}
	if f.otherRoadFixes >= ODO_OTHER_ROAD || (f.hasFar && t-f.farSince >= ODO_FAR_TIME) {
		f.Resets++
		f.resetToGps(in, gps, nil, t)
		f.updateStatus(t, false)
		return
	}
	if lateral > ODO_FAR_LAT || turning {
		// far off, or apparently on another road: this fix says nothing about where we are along this one
		f.Rejected++
		f.Lat, f.Lon = path.PointAt(s)
		f.updateStatus(t, true)
		return
	}

	z := gp.S
	r := math.Pow(math.Max(gps.Accuracy, 3), 2) + math.Pow(math.Max(0, lateral-ODO_LANE_HALF), 2)
	P := f.P()
	innov := z - s
	ok := math.Abs(innov) <= ODO_GATE*math.Sqrt(P+r)
	if ok {
		kk := P / (P + r)
		s += kk * innov
		f.P0 = (1 - kk) * P
		f.D, f.Pt = 0, 0
		f.Accepted++
		f.hasDisagree = false
	} else {
		f.Rejected++
		if lateral <= ODO_LANE_HALF+1 {
			if !f.hasDisagree {
				f.hasDisagree, f.disagreeSince = true, t
			}
			if t-f.disagreeSince >= ODO_REANCHOR_TIME {
				s = z
				f.P0 = r
				f.D, f.Pt = 0, 0
				f.Reanchors++
				f.hasDisagree = false
			}
		} else {
			f.hasDisagree = false
		}
	}
	f.Lat, f.Lon = path.PointAt(s)
	f.updateStatus(t, lateral > ODO_GPS_BAD_LAT || !ok)
}

// leftViaJunction reports whether one of the candidate roads branches off the path at a
// junction the car has just passed, in a way that fits having turned there.
func leftViaJunction(path *RoadPath, candidates []RoadCandidate, s, lateral, gpsLat, gpsLon, bearing float64) bool {
	gx, gy := path.ToXY(gpsLat, gpsLon)
	lo := s - math.Max(ODO_JUNCTION_BACK, 12*lateral+30) // further back would mean a fork shallower than about 5 degrees
	hi := s - lateral + 20                               // the car can't be further off than it has driven since
	for _, c := range candidates {
		shared, junction := 0, -1
		sMin, sMax := math.Inf(1), math.Inf(-1)
		for _, n := range c.Nodes {
			x, y := path.ToXY(n[0], n[1])
			if i := path.VertexNear(x, y, ODO_JUNCTION_TOL); i >= 0 {
				shared++
				sMin, sMax = math.Min(sMin, path.S[i]), math.Max(sMax, path.S[i])
				if path.S[i] >= lo && path.S[i] <= hi {
					junction = i
				}
			}
		}
		if shared >= 3 && sMax-sMin > ODO_SAME_ROAD_SPAN {
			continue // this road itself, e.g. the other leg of a hairpin
		}
		if junction < 0 {
			continue // doesn't connect to this road within reach
		}
		jx, jy := path.X[junction], path.Y[junction]
		if math.Hypot(gx-jx, gy-jy) > s-path.S[junction]+15 {
			continue // further from the junction than the car has driven since passing it
		}
		if angleDiff(math.Atan2(gx-jx, gy-jy)*TO_DEGREES, bearing) > 60 {
			continue // the car isn't heading away from the junction
		}
		return true
	}
	return false
}

// Output returns what is written to MapdPosition.
func (f *OdoFilter) Output(in PositionInput) PositionOutput {
	out := PositionOutput{
		Valid:          f.Valid,
		GpsStatus:      f.GpsStatus,
		PositionStatus: POS_STATUS_UNTRUSTED,
		MonoTime:       in.MonoTime,
		WheelScale:     f.K,
	}
	if f.Valid {
		out.Latitude, out.Longitude, out.Bearing = f.Lat, f.Lon, f.Bearing
		out.Sigma = f.Sigma()
		out.OnRoad = f.OnPath
		out.PositionStatus = f.PositionStatus()
		if f.Lateral < math.MaxFloat64 {
			out.Lateral = f.Lateral
		} else {
			out.Lateral = -1
		}
	}
	return out
}
