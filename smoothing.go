package main

// Curvature smoothing for the target velocities (port of sunnypilot's map_smoothing.py).
//
// mapd estimates curvature from every three consecutive OSM nodes. Where nodes are
// only a few metres apart, sub-metre errors in how the road was drawn turn into large
// curvature spikes, and SCC-M slows down for the single worst node. On the CA-1 to
// CA-17 connector in Santa Cruz, nodes 6-8 m apart give a 106 m radius for a curve
// that GPS traces show is about 155-180 m.
//
// Here curvature at each target point is the change in road heading across a window
// around it, divided by the window length. Each heading is the direction of a chord
// between two points interpolated along the polyline, so no single node decides it.
// With a 15 m chord and a 50 m window, half a metre of node noise is worth about
// 0.001 1/m, compared with about 0.03 1/m from three nodes 6 m apart.
//
// Curves shorter than the window (hairpins, tight ramps) would be averaged down by a
// long window, which is the unsafe direction. So a short window is computed as well,
// and its value, minus the curvature that noise alone can produce over it, is used
// when it is higher, but only if the long window turns the same way by at least
// SMOOTH_SHORT_NET_TURN of the short window's turn. A real tight curve keeps turning,
// so the long window contains it; a mis-drawn jog (left then right) mostly cancels.

import "math"

const (
	SMOOTH_WINDOW         = 50.0  // m, heading change is measured across this much road
	SMOOTH_CHORD          = 15.0  // m, length of the chords that give each heading
	SMOOTH_SHORT_WINDOW   = 20.0  // m, window used to catch curves shorter than SMOOTH_WINDOW
	SMOOTH_SHORT_CHORD    = 8.0   // m, chord length for the short window
	SMOOTH_SHORT_NOISE    = 0.01  // 1/m, curvature the short window can show from node noise alone
	SMOOTH_SHORT_NET_TURN = 0.6   // long-window turn needed, as a share of the short-window turn
	SMOOTH_NO_CURVE_V     = 100.0 // m/s, "no limit" velocity SCC-M uses
)

func (p *RoadPath) chordHeading(at, chord float64) float64 {
	ax, ay := p.xyAt(at - chord/2)
	bx, by := p.xyAt(at + chord/2)
	return math.Atan2(by-ay, bx-ax)
}

// WindowCurvature is the mean signed curvature (1/m, positive left) over window metres
// of road centred near distance at. Near the ends the window is shifted inward.
// ok is false when the path is shorter than the window and its chords.
func (p *RoadPath) WindowCurvature(at, window, chord float64) (float64, bool) {
	half := window/2 + chord/2
	if p.Length() < 2*half {
		return 0, false
	}
	at = math.Min(math.Max(at, half), p.Length()-half)
	turn := p.chordHeading(at+window/2, chord) - p.chordHeading(at-window/2, chord)
	turn = math.Mod(turn+math.Pi, 2*math.Pi)
	if turn < 0 {
		turn += 2 * math.Pi
	}
	turn -= math.Pi
	return turn / window, true
}

// SmoothTargetVelocities recomputes each target velocity from smoothed curvature.
// Entries mapd left empty (0, 0) are passed through. Positions are unchanged, so
// SCC-M's point matching works the same. Every entry is marked Smoothed so that
// sunnypilot knows not to smooth again.
func SmoothTargetVelocities(velocities []Velocity, latAccel float64) []Velocity {
	out := make([]Velocity, len(velocities))
	copy(out, velocities)
	if latAccel <= 0 {
		return out
	}
	idx := []int{}
	lats := []float64{}
	lons := []float64{}
	for i, v := range velocities {
		if v.Latitude == 0 && v.Longitude == 0 {
			continue
		}
		if math.IsNaN(v.Latitude) || math.IsNaN(v.Longitude) || math.IsInf(v.Latitude, 0) || math.IsInf(v.Longitude, 0) {
			continue
		}
		idx = append(idx, i)
		lats = append(lats, v.Latitude)
		lons = append(lons, v.Longitude)
	}
	if len(idx) < 3 {
		return out
	}
	// Distances must follow every kept point, including repeats, so build S by hand.
	p := &RoadPath{lat0: lats[0], lon0: lons[0], cos0: math.Cos(lats[0] * TO_RADIANS)}
	for k := range lats {
		x, y := p.ToXY(lats[k], lons[k])
		s := 0.0
		if k > 0 {
			s = p.S[k-1] + math.Hypot(x-p.X[k-1], y-p.Y[k-1])
		}
		p.X, p.Y, p.S = append(p.X, x), append(p.Y, y), append(p.S, s)
	}

	for k, i := range idx {
		out[i].Smoothed = true
		kLong, ok := p.WindowCurvature(p.S[k], SMOOTH_WINDOW, SMOOTH_CHORD)
		if !ok {
			continue // less road than one window: keep mapd's own value
		}
		curvature := math.Abs(kLong)
		kShort, okShort := p.WindowCurvature(p.S[k], SMOOTH_SHORT_WINDOW, SMOOTH_SHORT_CHORD)
		if okShort && math.Abs(kShort)-SMOOTH_SHORT_NOISE > curvature {
			sameWay := kLong*kShort > 0 && math.Abs(kLong)*SMOOTH_WINDOW >= SMOOTH_SHORT_NET_TURN*math.Abs(kShort)*SMOOTH_SHORT_WINDOW
			if sameWay {
				curvature = math.Abs(kShort) - SMOOTH_SHORT_NOISE
			}
		}
		if curvature > 1e-6 {
			out[i].Velocity = math.Sqrt(latAccel / curvature)
		} else {
			out[i].Velocity = SMOOTH_NO_CURVE_V
		}
	}
	return out
}
