# Limo mode: smooth, comfort-bounded acceleration shaping

Limo mode smooths the longitudinal target without arriving late. Lead and model braking stays immediate; the
chauffeur shaping applies to cruise ramps and Limo's own easing.

This work adds three pieces:

- **`LimoSineEasing`** — optional easeInOutSine ramps (half-sine jerk) in place of the asymmetric bump kernel.
- **`LimoJerkCap`** — caps the cruise acceleration ramp at stock cruise's speed-dependent comfort ceiling
  (`1.6 → 0.6 m/s³` over `0 → 40 m/s`) and rounds the jerk in and out with a 0.4 s half-sine window. The curve's
  ease time still bounds how fast a full push builds up, and Limo's committed-speed prediction includes the
  remaining rate-limited ramp so it slows early enough without overshooting.
- **100 Hz target reconstruction** — `LongControl` linearly up-samples Limo's 20 Hz plan target over the five 100 Hz
  control frames, removing the 20 Hz staircase without delaying firm braking or releases (changes faster than any
  Limo curve, >5 m/s³, pass through immediately).

The toggles are exposed in the classic and mici driving settings, and in the sunnylink settings definition.

## Results

Measured with the EV6 harness using the actual `LongitudinalPlanner`, `LongControl`, EV6 car parameters, and a
plant model matching the measured EV6 response (0.1 s delay, 0.25 s first-order lag, 0.92 gain), logged at 100 Hz
with the planner running at its 20 Hz model cadence. Standard personality, body acceleration.

| Maneuver | State | Peak / min speed | Settle | Max jerk (m/s³) | Max snap (m/s⁴) |
|---|---|---:|---:|---:|---:|
| Launch 0→50 km/h | Stock (Limo off) | 50.43 km/h | 11.62 s | 1.53 | 43.27 |
| | Bump | 50.58 km/h | 12.33 s | 1.94 | 6.54 |
| | Sine | 50.67 km/h | 13.28 s | 1.82 | 3.38 |
| | **Jerk cap** | **50.34 km/h** | **10.15 s** | **1.44** | **3.25** |
| Set speed 70→50 km/h | Stock | 49.92 km/h | 12.95 s | 0.81 | 8.55 |
| | Bump | 49.86 km/h | 13.11 s | 0.49 | 1.64 |
| | Sine | 49.84 km/h | 13.42 s | 0.45 | 0.84 |
| | **Jerk cap** | **49.89 km/h** | **13.19 s** | **0.68** | **1.92** |
| Set speed 70→100 km/h | Stock | 102.24 km/h | 10.51 s | 0.91 | 8.55 |
| | Bump | 100.50 km/h | 9.25 s | 1.94 | 6.54 |
| | Sine | 100.59 km/h | 10.21 s | 1.82 | 3.38 |
| | **Jerk cap** | **100.23 km/h** | **8.05 s** | **0.86** | **1.92** |

### Launch 0 → 50 km/h

![Launch 0 to 50 km/h: stock, bump, sine, speed-aware jerk cap](launch_0_to_50.png)

### Launch body jerk and snap

![Body jerk and snap during the launch](launch_derivatives.png)

### Cruise set speed 70 → 50 km/h

![Cruise set speed 70 to 50 km/h](set_speed_70_to_50.png)

### Cruise set speed 70 → 100 km/h

![Cruise set speed 70 to 100 km/h](set_speed_70_to_100.png)

## Tests

- `openpilot/sunnypilot/selfdrive/controls/lib/tests/test_limo_mode.py`
- `openpilot/sunnypilot/selfdrive/controls/lib/tests/test_limo_curve.py`
- `openpilot/selfdrive/controls/tests/test_limo_target_smoothing.py`
- Existing `LongControl` tests, breakaway and soft-stop tests, and settings-UI compiler tests.
