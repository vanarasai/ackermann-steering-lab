"""Pure-Python Ackermann kinematics, shared by the Blender add-on.

Same model as the web page (ackermann-steering.html): low-speed rigid-body
motion about one kinematic (bicycle-model) turn centre, no tyre slip.

Units are millimetres and radians internally; angles shown to users are degrees.
Vehicle frame: x = lateral (+ right), y = forward, origin = rear-axle centre.
Steer sign: + = right, - = left.
"""

from datetime import datetime, timezone
from math import atan, cos, sin, tan, hypot, radians, degrees, pi, ceil, inf, isfinite
from string import Template

WHEEL_NAMES = ("FL", "FR", "RL", "RR")
WHEEL_COLORS = {"FL": "#e4572e", "FR": "#2e86ab", "RL": "#3d9a3f", "RR": "#9c27b0"}

PRESETS = {
    "Sedan":         dict(wheelbase=2850, trackFront=1580, trackRear=1600, overhangFront=950,  overhangRear=1050, bodyWidth=1850, bodyHeight=1450, wheelDiameter=680,  wheelWidth=225, maxSteer=38, steerRatio=15, pathLength=14000),
    "Compact hatch": dict(wheelbase=2500, trackFront=1470, trackRear=1450, overhangFront=750,  overhangRear=650,  bodyWidth=1730, bodyHeight=1450, wheelDiameter=600,  wheelWidth=195, maxSteer=38, steerRatio=14, pathLength=12000),
    "SUV":           dict(wheelbase=2950, trackFront=1660, trackRear=1670, overhangFront=950,  overhangRear=1050, bodyWidth=1950, bodyHeight=1750, wheelDiameter=780,  wheelWidth=260, maxSteer=36, steerRatio=16, pathLength=15000),
    "City bus":      dict(wheelbase=6000, trackFront=2100, trackRear=1850, overhangFront=2700, overhangRear=3300, bodyWidth=2550, bodyHeight=3100, wheelDiameter=1050, wheelWidth=300, maxSteer=50, steerRatio=20, pathLength=25000),
    "Small robot":   dict(wheelbase=500,  trackFront=480,  trackRear=480,  overhangFront=50,   overhangRear=50,   bodyWidth=420,  bodyHeight=120,  wheelDiameter=160,  wheelWidth=50,  maxSteer=35, steerRatio=1,  pathLength=3000),
}


def clamp(v, lo, hi):
    return lo if v < lo else hi if v > hi else v


class Wheel:
    __slots__ = ("name", "x", "y", "angle", "ideal", "par", "ax", "ay", "edges", "radius", "edge_r", "role")


class Solution:
    """Result of solve(). Lengths in mm, angles in radians."""


def solve(p, steer_deg=None):
    """p: dict with wheelbase, trackFront, trackRear, overhangFront, overhangRear,
    bodyWidth, wheelWidth, maxSteer, ackermann, rearSteerRatio (and steer)."""
    if steer_deg is None:
        steer_deg = p["steer"]
    L = p["wheelbase"]
    d = radians(clamp(steer_deg, -p["maxSteer"], p["maxSteer"]))
    dr = -p["rearSteerRatio"] * d
    tf, tr = tan(d), tan(dr)
    denom = tf - tr
    straight = abs(denom) < 1e-6
    Xc, yc = inf, 0.0
    if not straight:
        Xc = L / denom
        yc = -Xc * tr
    A = p["ackermann"] / 100.0
    defs = (("FL", -p["trackFront"] / 2, L, d), ("FR", p["trackFront"] / 2, L, d),
            ("RL", -p["trackRear"] / 2, 0.0, dr), ("RR", p["trackRear"] / 2, 0.0, dr))
    right_turn = True if straight else Xc > 0
    wheels = []
    hw = p["wheelWidth"] / 2
    for name, x, y, par in defs:
        w = Wheel()
        w.name, w.x, w.y, w.par = name, x, y, par
        w.ideal = par if straight else atan((y - yc) / (Xc - x))
        w.angle = par + A * (w.ideal - par)
        w.ax, w.ay = cos(w.angle), -sin(w.angle)          # axle direction (points right at 0)
        w.edges = ((x - w.ax * hw, y - w.ay * hw), (x + w.ax * hw, y + w.ay * hw))
        w.radius = inf if straight else hypot(x - Xc, y - yc)
        w.edge_r = (inf, inf) if straight else tuple(hypot(ex - Xc, ey - yc) for ex, ey in w.edges)
        inner = (x > 0) if right_turn else (x < 0)
        w.role = ("Inner" if inner else "Outer") + ("Front" if y > 0 else "Rear")
        wheels.append(w)

    B, y_min, y_max = p["bodyWidth"], -p["overhangRear"], L + p["overhangFront"]
    s = Solution()
    s.straight, s.Xc, s.yc, s.d, s.dr, s.wheels, s.L = straight, Xc, yc, d, dr, wheels, L
    s.corners = ((-B / 2, y_max), (B / 2, y_max), (-B / 2, y_min), (B / 2, y_min))
    if straight:
        h = d if abs(d) > 1e-9 else 0.0
        s.dir = (sin(h), cos(h))
        s.Rref = inf
        s.omegaSign = 0
        s.kerb = s.wall = inf
        s.swept = B
        s.offTrack = 0.0
        s.outerCorner = s.innerPoint = None
    else:
        s.omegaSign = -1 if Xc > 0 else 1
        s.Rref = hypot(Xc, yc)
        cR = [hypot(cx - Xc, cy - yc) for cx, cy in s.corners]
        s.maxCorner = max(cR)
        s.outerCorner = s.corners[cR.index(s.maxCorner)]
        q = (clamp(Xc, -B / 2, B / 2), clamp(yc, y_min, y_max))
        s.innerPoint = q
        s.minBody = hypot(Xc - q[0], yc - q[1])
        s.kerb = 2 * max(r for w in wheels for r in w.edge_r)
        s.wall = 2 * s.maxCorner
        s.swept = s.maxCorner - s.minBody
        s.offTrack = hypot(Xc, L - yc) - hypot(Xc, yc)
    return s


def move_point(s, px, py, dist):
    """Position of body point (px, py) after the vehicle travels `dist` mm (rear-axle centre)."""
    if s.straight:
        return (px + s.dir[0] * dist, py + s.dir[1] * dist)
    a = s.omegaSign * dist / s.Rref
    dx, dy, c, sn = px - s.Xc, py - s.yc, cos(a), sin(a)
    return (s.Xc + dx * c - dy * sn, s.yc + dx * sn + dy * c)


def pose(s, dist):
    """(x, y, heading) of the vehicle origin after travelling `dist` mm. heading is CCW radians."""
    if s.straight:
        return (s.dir[0] * dist, s.dir[1] * dist, 0.0)
    x, y = move_point(s, 0.0, 0.0, dist)
    return (x, y, s.omegaSign * dist / s.Rref)


def path_length(s, p):
    if s.straight:
        return p["pathLength"]
    return 2 * pi * s.Rref if p.get("fullCircle") else p["pathLength"]


def trace(s, p, px, py):
    s_max = path_length(s, p)
    n = 2 if s.straight else int(clamp(ceil(abs(s_max) / s.Rref * 60), 24, 720))
    return [move_point(s, px, py, s_max * i / n) for i in range(n + 1)]


# --------------------------------------------------------------------------- C++ export

def _f(v, d=3):
    return f"{v:.{d}f}"


_CPP = Template(r"""// =====================================================================
//  ackermann_steering.hpp  -  generated by Ackermann Steering Lab (Blender add-on)
//  Generated: ${generated}   (base preset: ${preset})
//
//  Units: millimetres and degrees.  Steer sign: + = right, - = left.
//  Vehicle frame: x = lateral (+ right), y = forward, origin = rear-axle centre.
//  Model: low-speed rigid-body kinematics about one turn centre, no tyre slip.
//
//  Check value - at steer ${steer_chk}° the add-on showed:
//    ${chk}
//    turn radius (rear-axle centre) = ${radius_chk}
//
//  Header-only, C++11. Build the demo with:  g++ -std=c++11 -DACKERMANN_EXAMPLE_MAIN -x c++ ackermann_steering.hpp
// =====================================================================
#pragma once
#include <cmath>

namespace ackermann {

struct VehicleParams {
  double wheelbase_mm;
  double track_front_mm;
  double track_rear_mm;
  double overhang_front_mm;
  double overhang_rear_mm;
  double body_width_mm;
  double wheel_diameter_mm;
  double tyre_width_mm;
  double max_steer_deg;     // steer lock of the centre (bicycle-model) angle
  double ackermann_pct;     // 100 = true Ackermann, 0 = parallel steer
  double rear_steer_ratio;  // rear angle = -ratio * front angle (+ = counter-phase)
  double steering_ratio;    // steering-wheel degrees per road-wheel degree
};

static constexpr VehicleParams kVehicle = {
  ${wheelbase},  // wheelbase_mm
  ${trackFront},  // track_front_mm
  ${trackRear},  // track_rear_mm
  ${overhangFront},  // overhang_front_mm
  ${overhangRear},  // overhang_rear_mm
  ${bodyWidth},  // body_width_mm
  ${wheelDiameter},  // wheel_diameter_mm
  ${wheelWidth},  // tyre_width_mm
  ${maxSteer},  // max_steer_deg
  ${ackermann},  // ackermann_pct
  ${rearSteerRatio},  // rear_steer_ratio
  ${steerRatio},  // steering_ratio
};

enum Wheel { FL = 0, FR = 1, RL = 2, RR = 3 };

struct WheelState {
  double x_mm, y_mm;        // wheel centre in vehicle frame
  double angle_deg;         // steer angle to command (+ right)
  double ideal_deg;         // true-Ackermann angle for this turn centre
  double path_radius_mm;    // radius of the wheel-centre path (INFINITY when straight)
  bool   inner;             // true if this is the inner wheel of the turn
};

struct SteeringState {
  bool   straight;
  double steer_deg;           // clamped centre steer angle
  double rear_steer_deg;      // centre rear steer angle
  double icr_x_mm, icr_y_mm;  // turn centre (INFINITY when straight)
  double turn_radius_mm;      // radius of the rear-axle centre
  double steering_wheel_deg;
  double kerb_to_kerb_mm;     // turning-circle diameter at the outer tyre edge
  double wall_to_wall_mm;     // turning-circle diameter at the outer body corner
  double swept_width_mm;      // width of the swept path
  WheelState wheel[4];        // indexed by Wheel
};

namespace detail {
constexpr double kPi = 3.14159265358979323846;
inline double d2r(double d) { return d * kPi / 180.0; }
inline double r2d(double r) { return r * 180.0 / kPi; }
inline double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }
}  // namespace detail

// Wheel angles and turn geometry for a centre steer angle (deg, + right).
inline SteeringState computeSteering(double steer_deg, const VehicleParams& v = kVehicle) {
  using namespace detail;
  SteeringState s = {};
  const double L  = v.wheelbase_mm;
  const double d  = d2r(clampd(steer_deg, -v.max_steer_deg, v.max_steer_deg));
  const double dr = -v.rear_steer_ratio * d;
  const double denom = std::tan(d) - std::tan(dr);
  s.straight = std::fabs(denom) < 1e-6;
  s.steer_deg = r2d(d);
  s.rear_steer_deg = r2d(dr);
  s.steering_wheel_deg = s.steer_deg * v.steering_ratio;

  double Xc = INFINITY, yc = 0.0;
  if (!s.straight) { Xc = L / denom; yc = -Xc * std::tan(dr); }
  s.icr_x_mm = Xc;
  s.icr_y_mm = yc;
  s.turn_radius_mm = s.straight ? INFINITY : std::hypot(Xc, yc);

  const double A = v.ackermann_pct / 100.0;
  const bool right = s.straight ? true : Xc > 0.0;
  const double pos[4][3] = {
    {-v.track_front_mm / 2.0, L, d}, {v.track_front_mm / 2.0, L, d},
    {-v.track_rear_mm / 2.0, 0.0, dr}, {v.track_rear_mm / 2.0, 0.0, dr}};
  double maxTyre = 0.0;
  for (int i = 0; i < 4; ++i) {
    WheelState& w = s.wheel[i];
    const double x = pos[i][0], y = pos[i][1], par = pos[i][2];
    const double ideal = s.straight ? par : std::atan((y - yc) / (Xc - x));
    const double ang = par + A * (ideal - par);
    w.x_mm = x;
    w.y_mm = y;
    w.angle_deg = r2d(ang);
    w.ideal_deg = r2d(ideal);
    w.inner = right ? x > 0.0 : x < 0.0;
    w.path_radius_mm = s.straight ? INFINITY : std::hypot(x - Xc, y - yc);
    if (!s.straight) {
      const double ax = std::cos(ang) * v.tyre_width_mm / 2.0, ay = -std::sin(ang) * v.tyre_width_mm / 2.0;
      maxTyre = std::fmax(maxTyre, std::fmax(std::hypot(x - ax - Xc, y - ay - yc), std::hypot(x + ax - Xc, y + ay - yc)));
    }
  }
  if (s.straight) {
    s.kerb_to_kerb_mm = s.wall_to_wall_mm = INFINITY;
    s.swept_width_mm = v.body_width_mm;
    return s;
  }
  const double B = v.body_width_mm, yMin = -v.overhang_rear_mm, yMax = L + v.overhang_front_mm;
  const double cx[4] = {-B / 2.0, B / 2.0, -B / 2.0, B / 2.0};
  const double cy[4] = {yMax, yMax, yMin, yMin};
  double maxCorner = 0.0;
  for (int i = 0; i < 4; ++i) maxCorner = std::fmax(maxCorner, std::hypot(cx[i] - Xc, cy[i] - yc));
  const double qx = clampd(Xc, -B / 2.0, B / 2.0), qy = clampd(yc, yMin, yMax);
  s.kerb_to_kerb_mm = 2.0 * maxTyre;
  s.wall_to_wall_mm = 2.0 * maxCorner;
  s.swept_width_mm = maxCorner - std::hypot(Xc - qx, yc - qy);
  return s;
}

// Inverse: centre steer angle (deg) for a wanted rear-axle-centre turn radius.
// radius_mm > 0 turns right, < 0 turns left. Returns full lock if the radius is tighter than the vehicle can turn.
inline double steerForRadius(double radius_mm, const VehicleParams& v = kVehicle) {
  const double target = std::fabs(radius_mm);
  if (target == 0.0 || computeSteering(v.max_steer_deg, v).turn_radius_mm >= target)
    return std::copysign(v.max_steer_deg, radius_mm);
  double lo = 0.0, hi = v.max_steer_deg;
  for (int i = 0; i < 60; ++i) {
    const double mid = 0.5 * (lo + hi);
    if (computeSteering(mid, v).turn_radius_mm > target) lo = mid; else hi = mid;
  }
  return std::copysign(0.5 * (lo + hi), radius_mm);
}

// Pre-computed wheel angles (deg) for whole-degree steer inputs.
// Columns: {steer, FL, FR, RL, RR}. Handy on microcontrollers without trig.
static constexpr int kTableSize = ${table_size};
static constexpr float kWheelAngleTable[kTableSize][5] = {
${rows}
};

}  // namespace ackermann

#ifdef ACKERMANN_EXAMPLE_MAIN
#include <cstdio>
int main() {
  const ackermann::SteeringState s = ackermann::computeSteering(${steer});
  const char* names[4] = {"FL", "FR", "RL", "RR"};
  std::printf("steer %.2f deg  turn radius %.1f mm  ICR (%.1f, %.1f) mm\n", s.steer_deg, s.turn_radius_mm, s.icr_x_mm, s.icr_y_mm);
  for (int i = 0; i < 4; ++i)
    std::printf("  %s  angle %8.3f deg  ideal %8.3f deg  path R %9.1f mm  %s\n", names[i], s.wheel[i].angle_deg,
                s.wheel[i].ideal_deg, s.wheel[i].path_radius_mm, s.wheel[i].inner ? "inner" : "outer");
  std::printf("kerb-to-kerb %.1f mm  wall-to-wall %.1f mm  swept width %.1f mm\n", s.kerb_to_kerb_mm, s.wall_to_wall_mm, s.swept_width_mm);
  std::printf("steer for R = 5000 mm (right): %.3f deg\n", ackermann::steerForRadius(5000.0));
  return 0;
}
#endif
""")


def generate_cpp(p, preset="Custom"):
    """Return the same header-only C++11 file the web page exports."""
    mx = int(p["maxSteer"] // 1)
    rows = []
    for a in range(-mx, mx + 1):
        s = solve(p, a)
        rows.append("    {" + _f(a, 1) + "f, " + ", ".join(_f(degrees(w.angle)) + "f" for w in s.wheels) + "},")
    cur = solve(p)
    vals = {k: _f(p[k], 1) for k in ("wheelbase", "trackFront", "trackRear", "overhangFront", "overhangRear",
                                     "bodyWidth", "wheelDiameter", "wheelWidth")}
    vals.update(maxSteer=_f(p["maxSteer"], 2), ackermann=_f(p["ackermann"], 2),
                rearSteerRatio=_f(p["rearSteerRatio"], 3), steerRatio=_f(p["steerRatio"], 2))
    return _CPP.substitute(
        vals,
        generated=datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        preset=preset,
        steer_chk=_f(degrees(cur.d), 2),
        chk=", ".join(f"{w.name}={_f(degrees(w.angle))}°" for w in cur.wheels),
        radius_chk=(_f(cur.Rref, 1) + " mm") if isfinite(cur.Rref) else "straight",
        table_size=len(rows),
        rows="\n".join(rows),
        steer=_f(p["steer"], 2),
    )
