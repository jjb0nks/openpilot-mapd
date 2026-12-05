package main

import "math"

// RoadPath is the road ahead as a polyline in local metres (east, north), with the
// cumulative distance along it. It is used to move the position estimate along the
// road by the distance the wheels report, and to measure where a GPS fix falls on it.
//
// An equirectangular projection around the first point is accurate to well under a
// metre over the few kilometres mapd looks ahead.
type RoadPath struct {
	lat0, lon0, cos0 float64
	X, Y             []float64 // metres east / north of the first point
	S                []float64 // distance along the path at each point (m)
}

// NewRoadPath builds a path from latitudes and longitudes in degrees. Repeated points
// are dropped. Returns nil when fewer than two distinct points remain.
func NewRoadPath(lats, lons []float64) *RoadPath {
	if len(lats) < 2 || len(lats) != len(lons) {
		return nil
	}
	p := &RoadPath{lat0: lats[0], lon0: lons[0], cos0: math.Cos(lats[0] * TO_RADIANS)}
	for i := range lats {
		x, y := p.ToXY(lats[i], lons[i])
		n := len(p.X)
		if n > 0 && math.Hypot(x-p.X[n-1], y-p.Y[n-1]) < 0.01 {
			continue
		}
		s := 0.0
		if n > 0 {
			s = p.S[n-1] + math.Hypot(x-p.X[n-1], y-p.Y[n-1])
		}
		p.X = append(p.X, x)
		p.Y = append(p.Y, y)
		p.S = append(p.S, s)
	}
	if len(p.X) < 2 {
		return nil
	}
	return p
}

func (p *RoadPath) ToXY(lat, lon float64) (float64, float64) {
	return (lon - p.lon0) * TO_RADIANS * p.cos0 * R, (lat - p.lat0) * TO_RADIANS * R
}

func (p *RoadPath) ToLatLon(x, y float64) (float64, float64) {
	return p.lat0 + y/R*TO_DEGREES, p.lon0 + x/(R*p.cos0)*TO_DEGREES
}

func (p *RoadPath) Length() float64 {
	return p.S[len(p.S)-1]
}

// PointAt returns the point at distance s along the path, clamped to its ends.
func (p *RoadPath) PointAt(s float64) (float64, float64) {
	x, y := p.xyAt(s)
	return p.ToLatLon(x, y)
}

func (p *RoadPath) xyAt(s float64) (float64, float64) {
	if s <= 0 {
		return p.X[0], p.Y[0]
	}
	n := len(p.S)
	if s >= p.S[n-1] {
		return p.X[n-1], p.Y[n-1]
	}
	lo, hi := 0, n-1
	for hi-lo > 1 {
		mid := (lo + hi) / 2
		if p.S[mid] <= s {
			lo = mid
		} else {
			hi = mid
		}
	}
	seg := p.S[hi] - p.S[lo]
	t := 0.0
	if seg > 0 {
		t = (s - p.S[lo]) / seg
	}
	return p.X[lo] + t*(p.X[hi]-p.X[lo]), p.Y[lo] + t*(p.Y[hi]-p.Y[lo])
}

// HeadingAt returns the compass bearing (degrees) of the path at distance s.
func (p *RoadPath) HeadingAt(s float64) float64 {
	ax, ay := p.xyAt(s - 2)
	bx, by := p.xyAt(s + 2)
	return math.Mod(math.Atan2(bx-ax, by-ay)*TO_DEGREES+360, 360)
}

// Projection is where a point falls on the path.
type Projection struct {
	S       float64 // distance along the path (m)
	Lateral float64 // distance from the path (m, unsigned)
	Side    float64 // +1 right of the path (in its direction of travel), -1 left
	Found   bool
}

// Project finds the closest point of the path to (lat, lon).
//
// Only segments whose direction is within maxHeadingDiff degrees of bearing are
// considered (pass a negative maxHeadingDiff to accept any). On switchbacks the two
// legs of a hairpin can be closer to a drifted GPS fix than the leg the car is on,
// but they run in opposite directions, so this keeps the fix on the right leg.
// When sMin < sMax, only segments that overlap [sMin, sMax] are considered.
func (p *RoadPath) Project(lat, lon, bearing, maxHeadingDiff, sMin, sMax float64) Projection {
	x, y := p.ToXY(lat, lon)
	best := Projection{Lateral: math.MaxFloat64}
	windowed := sMin < sMax
	for i := 0; i < len(p.X)-1; i++ {
		if windowed && (p.S[i+1] < sMin || p.S[i] > sMax) {
			continue
		}
		dx, dy := p.X[i+1]-p.X[i], p.Y[i+1]-p.Y[i]
		segLen2 := dx*dx + dy*dy
		if segLen2 <= 0 {
			continue
		}
		if maxHeadingDiff >= 0 {
			segHeading := math.Atan2(dx, dy) * TO_DEGREES
			if angleDiff(segHeading, bearing) > maxHeadingDiff {
				continue
			}
		}
		t := ((x-p.X[i])*dx + (y-p.Y[i])*dy) / segLen2
		t = math.Max(0, math.Min(1, t))
		px, py := p.X[i]+t*dx, p.Y[i]+t*dy
		d := math.Hypot(x-px, y-py)
		if d < best.Lateral {
			side := 1.0
			if dx*(y-py)-dy*(x-px) > 0 {
				side = -1.0
			}
			best = Projection{S: p.S[i] + t*math.Sqrt(segLen2), Lateral: d, Side: side, Found: true}
		}
	}
	return best
}

// VertexNear returns the index of the path point closest to (x, y) within tol metres, or -1.
func (p *RoadPath) VertexNear(x, y, tol float64) int {
	best, bestD := -1, tol
	for i := range p.X {
		if d := math.Hypot(x-p.X[i], y-p.Y[i]); d <= bestD {
			best, bestD = i, d
		}
	}
	return best
}

// signedAngle returns b - a in degrees, wrapped to (-180, 180]. Positive is clockwise (to the right).
func signedAngle(a, b float64) float64 {
	d := math.Mod(b-a, 360)
	if d > 180 {
		d -= 360
	} else if d <= -180 {
		d += 360
	}
	return d
}

// angleDiff returns the absolute difference between two bearings in degrees (0-180).
func angleDiff(a, b float64) float64 {
	d := math.Mod(math.Abs(a-b), 360)
	if d > 180 {
		d = 360 - d
	}
	return d
}
