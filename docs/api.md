# gkcc API Reference

Header-only differential-drive motion library for PROS V5.

Include everything with:

```cpp
#include "gkcc/gkcc.hpp"
```

Or include pieces:

| Header | Contents |
|--------|----------|
| `gkcc/math.hpp` | `Pose`, angle helpers, distance |
| `gkcc/pid.hpp` | `PIDGains`, `PID` |
| `gkcc/odom.hpp` | `ChassisConfig`, `Odometry` |
| `gkcc/chassis.hpp` | `ExitConditions`, `SwingSide`, `Chassis` |

Namespace: **`gkcc`**

---

## Coordinate system

- Units: **inches** and **degrees**
- Field frame: `+x` / `+y` Cartesian, right-handed
- **`theta = 0°` faces `+x`**
- Positive heading is **counter-clockwise**
- Robot body `+x` is forward (direction the nose points), body `+y` is left

Match your autonomous plan to this frame, or rotate/offset with `set_pose`.

---

## Quick start

```cpp
#include "main.h"
#include "gkcc/gkcc.hpp"

pros::MotorGroup left({-1, 2, -3});
pros::MotorGroup right({4, -5, 6});
pros::Imu imu(10);

gkcc::ChassisConfig cfg;
cfg.track_width = 11.5;
cfg.wheel_diameter = 3.25;
cfg.gear_ratio = 0.75; // wheel turns per motor turn (e.g. 36:48 → 0.75)

gkcc::Odometry odom(left, right, &imu, cfg);
gkcc::Chassis chassis(left, right, odom, cfg);

void initialize() {
  imu.reset(true); // block until calibrated
  odom.set_pose(0, 0, 0);
  odom.start_task(); // optional background integration
}

void autonomous() {
  chassis.set_linear_gains({1000, 0, 100, 3, 50, true});
  chassis.set_angular_gains({200, 0, 20, 10, 50, true});

  chassis.move_to_point(24, 0);                 // drive 24" along +x
  chassis.turn_to_heading(90);                  // face +y
  chassis.move_to_pose(24, 24, 90);             // boomerang to pose
  chassis.swing_to_heading(0, gkcc::SwingSide::Left);
  chassis.turn_to_point(0, 0);
}
```

---

## `Pose`

```cpp
struct Pose {
  double x = 0.0;      // inches
  double y = 0.0;      // inches
  double theta = 0.0;  // degrees
};
```

Helpers in `math.hpp`:

| Function | Role |
|----------|------|
| `wrap_deg(deg)` | wrap to `(-180, 180]` |
| `wrap_deg_360(deg)` | wrap to `[0, 360)` |
| `ang_error_deg(to, from)` | shortest signed error `to - from` |
| `dist(a, b)` / `dist(x1,y1,x2,y2)` | Euclidean distance |
| `angle_to_point(from, x, y)` | absolute heading toward a point |
| `deg_to_rad` / `rad_to_deg` | conversions |
| `clamp` / `sgn` | utilities |

---

## `PIDGains` / `PID`

```cpp
struct PIDGains {
  double kP = 0.0;
  double kI = 0.0;
  double kD = 0.0;
  double integral_active_zone = 0.0; // |error| must be ≤ this for I; 0 = always
  double integral_limit = 0.0;       // clamp |integral|; 0 = none
  bool sign_flip_reset = true;       // clear I when error crosses zero
};

class PID {
  void set_gains(const PIDGains&);
  void reset();
  double update(double error, double dt_s);
};
```

Chassis exposes gains via `set_linear_gains` / `set_angular_gains`.  
Outputs of the stock motion controllers are **directly in millivolts** (starter gains assume ≈900 mV/in and ≈180 mV/deg — **tune on-robot**).

---

## `ChassisConfig`

```cpp
struct ChassisConfig {
  double track_width = 10.0;       // in, left↔right tracking centers
  double wheel_diameter = 3.25;    // in, drive wheels (motor odom)
  double gear_ratio = 1.0;         // wheel_turns / motor_turns
  double lateral_diameter = 2.75;  // in, horizontal tracking wheel
  double lateral_offset = 0.0;     // in, + left of center
  double max_voltage = 12000.0;    // mV clamp for motion
  double min_voltage = 0.0;        // mV floor for non-zero commands (static friction)
  double slew_mv = 3000.0;         // max |ΔmV| per cycle; 0 disables
  std::uint32_t odom_period_ms = 10;
};
```

---

## `Odometry`

### Constructors

**1. Motor encoders + optional IMU**

```cpp
Odometry(pros::MotorGroup& left, pros::MotorGroup& right, pros::Imu* imu, const ChassisConfig& cfg = {});
```

Pass `nullptr` for `imu` to integrate heading from wheel difference only (worse under slip).

**2. Rotation tracking wheels + optional lateral + optional IMU**

```cpp
Odometry(pros::Rotation& left, pros::Rotation& right, pros::Rotation* lateral, pros::Imu* imu,
         double left_diameter, double right_diameter, const ChassisConfig& cfg = {});
```

### Methods

| Method | Description |
|--------|-------------|
| `set_pose(Pose)` / `set_pose(x,y,theta)` | seed field pose |
| `get_pose()` | thread-safe pose snapshot |
| `update()` | one integration step (call if no task) |
| `start_task()` | 10 ms (configurable) background task |
| `stop_task()` | stop background task |
| `task_running()` | whether the task is active |
| `reset_sensors_baseline()` | re-zero encoder baselines without moving field pose |
| `config()` / `set_config()` | geometry access |

### Integration model

Each tick:

1. Read left/right (and optional lateral) distances in inches  
2. **Heading Δ** from IMU `get_rotation()` if available, else `(dr - dl) / track_width`  
3. Forward arc length `ds = (dl + dr) / 2`  
4. Lateral `dsy = dlat - dθ · lateral_offset`  
5. Rotate body displacement into the field frame about the mid-angle

Motor path assumes `MotorGroup::get_position()` is in **degrees** (PROS default motor units for many templates). Set units explicitly if needed:

```cpp
left.set_encoder_units_all(pros::MotorUnits::degrees);
right.set_encoder_units_all(pros::MotorUnits::degrees);
```

Rotation sensors use `get_position()` **centidegrees** → converted internally.

---

## `ExitConditions`

Shared settle gate for all blocking moves:

```cpp
struct ExitConditions {
  double lin_exit = 1.0;              // in
  double ang_exit = 2.0;              // deg
  std::uint32_t settle_ms = 250;      // must stay close this long
  std::uint32_t timeout_ms = 5000;    // hard stop
  double lin_vel_exit = 0.0;          // in/s; 0 disables
  double ang_vel_exit = 0.0;          // deg/s; 0 disables
};
```

- Linear moves use `lin_exit` (and optionally `ang_exit` for pose moves).  
- Turns use `ang_exit`.  
- Exit early if still within band for `settle_ms`, or when `timeout_ms` elapses.

---

## `Chassis`

```cpp
Chassis(pros::MotorGroup& left, pros::MotorGroup& right, Odometry& odom, const ChassisConfig& cfg = {});
```

### Setup / IO

| Method | Description |
|--------|-------------|
| `get_pose` / `set_pose` | forwards to odometry |
| `odom()` | reference to bound `Odometry` |
| `set_linear_gains` / `set_angular_gains` | motion PIDs |
| `linear_gains` / `angular_gains` | read current PID gains |
| `set_boomerang_lead(lead)` | default lead ∈ [0, 1] (default **0.6**) |
| `tank(l, r)` | normalized `[-1,1]` open-loop |
| `drive_voltage(l_mv, r_mv)` | open-loop with proportional desat, min floor, slew |
| `stop()` | brake both sides, zero slew state |
| `cancel()` | abort the active blocking move |

`drive_voltage` preserves L/R ratio when saturating (avoids path-curvature warp from hard clamps), then applies `min_voltage` and `slew_mv` from `ChassisConfig`.

### Motion primitives

All motion functions **block** until settled or timed out. They call `odom.update()` each cycle unless the odom background task is already running.

#### `move_to_point`

```cpp
void move_to_point(double x, double y, bool forwards = true, double max_speed = 1.0, ExitConditions exit = {});
```

- Chases the point with simultaneous linear + heading PID  
- Linear output is scaled by `cos(heading_error)` so large heading errors prioritize turning  
- `forwards = false` drives reverse while facing away from the target  
- Settles on **position** proximity (`lin_exit`)

#### `move_to_pose` (boomerang)

```cpp
void move_to_pose(double x, double y, double theta, bool forwards = true, double lead = -1.0,
                  double max_speed = 1.0, ExitConditions exit = {});
```

Boomerang / carrot algorithm:

1. Remaining distance `d` to the target point  
2. Carrot placed **behind** the target along target heading by `lead * d`  
3. Robot steers toward the carrot; as `d → 0` the carrot collapses onto the target  
4. Near the target, pursuit heading **blends** into the final `theta`  
5. Settles when **position and heading** are both inside exit windows  

Pass `lead < 0` (default) to use the chassis default lead (`0.6`).  
Typical leads: **0.4** (tighter) … **0.7** (roomier arc). Too high → wide overshoot; too low → late heading correction.

#### `turn_to_point`

```cpp
void turn_to_point(double x, double y, bool forwards = true, double max_speed = 1.0, ExitConditions exit = {});
```

In-place point turn to face `(x, y)` (or face away if `forwards = false`).

#### `turn_to_heading`

```cpp
void turn_to_heading(double heading, double max_speed = 1.0, ExitConditions exit = {});
```

In-place point turn to an absolute field heading. Uses shortest direction via `ang_error_deg`.

#### `swing_to_heading`

```cpp
void swing_to_heading(double heading, SwingSide side, double max_speed = 1.0, ExitConditions exit = {});
```

| `SwingSide` | Behavior |
|-------------|----------|
| `Left` | Left motors held (`hold` brake); right side drives |
| `Right` | Right motors held; left side drives |

Useful for tight scoring alignments when one wheel should stay planted.

---

## Tuning checklist

1. Measure **track width** (center-to-center of tracking contact points).  
2. Measure **wheel diameter** and **gear ratio** carefully — scale error shows up as distance error.  
3. Prefer an **IMU** for heading; wheel-only heading drifts on defense/slip.  
4. Start with `kI = 0`. Raise `kP` until responsive, then add a little `kD` to damp oscillation.  
5. Lower `max_speed` while measuring accuracy; raise for match pace.  
6. Shrink `lin_exit` / `ang_exit` only after coarse tracking is reliable.  
7. For boomerang, tune **lead** on long approaches before touching PID.

---

## Recommended initialize pattern

```cpp
void initialize() {
  pros::lcd::initialize();
  imu.reset(true);
  left.set_encoder_units_all(pros::MotorUnits::degrees);
  right.set_encoder_units_all(pros::MotorUnits::degrees);
  odom.set_pose(/* match autonomous start */ 0, 0, 0);
  odom.start_task();
}
```

Call `odom.set_pose` again in `autonomous()` if your auto selector changes the start tile.

---

## File layout

```
include/gkcc/
  gkcc.hpp      // umbrella
  math.hpp
  pid.hpp
  odom.hpp
  chassis.hpp
docs/
  api.md        // this file
```

No `.cpp` sources — drop the headers into any PROS project and include.
