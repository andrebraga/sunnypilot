# Limo mode: smooth, comfort-bounded longitudinal shaping

Limo mode smooths the longitudinal plan for a chauffeur-like ride while preserving stock openpilot's safety
behavior. It is off by default, requires openpilot longitudinal control, and lives under **Settings → Cruise**.
Lead and model braking is never delayed, SCC Vision turns stay out of the smoothing, and Limo's own braking is
capped at stock cruise's `-0.5 m/s²` limit.

The controls are exposed in the classic settings UI, the mici settings UI, and the sunnylink settings definition.

## Driver-facing controls

### Classic settings — Settings → Cruise

![Classic Cruise settings with Limo controls](ui_settings_cruise.png)

The Limo section sits below Smart Cruise Control. In this capture Limo Mode, Limo Sine Easing, and Limo Jerk Cap
are all on, and the Limo Curve button opens the per-personality curve editor. Tapping a row expands its
description:

![Limo Jerk Cap description expanded](ui_settings_jerk_cap.png)

| Control | Parameter | Default | What it does |
|---|---|---:|---|
| **Limo Mode (Alpha)** | `LimoMode` | off | Master switch. Smooths cruise acceleration and braking with the selected curve, keeps lead/model braking immediate, and enables the related early map/speed-limit approach behavior. |
| **Limo Sine Easing** | `LimoSineEasing` | off | Replaces Limo's default asymmetric bump kernel with a half-sine kernel. A step through the window becomes an easeInOutSine ramp; jerk is a half-sine. Sets the shape independently of Limo Jerk Cap. |
| **Limo Jerk Cap** | `LimoJerkCap` | off | Bounds the shaped acceleration ramp at stock cruise's speed-dependent comfort jerk ceiling (`1.6` to `0.6 m/s³`) with smooth jerk entry and exit. It follows the curve when already below the ceiling and keeps the selected shape; it combines with Limo Sine Easing rather than replacing it. |
| **Limo Curve** | `LimoModeCurves` | per personality | Opens the curve editor for Aggressive, Standard, and Relaxed. |

### mici settings (comma four)

![mici driving settings showing the Limo Jerk Cap card](ui_mici_limo.png)

The mici driving page carries the same three toggles as horizontal cards. On this 536×240 display one card is
visible at a time; the capture centers the Limo Jerk Cap control.

### Limo Curve editor

![Limo Curve editor, Standard personality, Sine Easing and Jerk Cap on](ui_limo_curve.png)

The curve editor sets four values per driving personality and redraws the preview immediately for the active
shaping mode. The capture shows Standard with Limo Sine Easing and Limo Jerk Cap both on (`0–50 km/h`, `8.2 s` to
97% of target, `2.00 m/s²` strongest push, `1.6 m/s³` sharpest change).

| Slider | Range | Aggressive | Standard | Relaxed | Meaning |
|---|---:|---:|---:|---:|---|
| Strength | 0.6 – 2.0 m/s² | 2.0 | 2.0 | 1.2 | Maximum acceleration Limo asks for |
| Build-up | 0.2 – 1.5 s | 0.2 | 0.2 | 1.0 | Time until the acceleration builds fastest |
| Ease-off | 0.8 – 4.0 s | 1.0 | 1.4 | 2.4 | Time until a change is all the way through; shaped by the selected kernel |
| Anticipation | 0 – 100% | 0 | 0 | 100% | Slows earlier and more gently for a predictable lead brake; increases lead-planner smoothness and following distance |

Invalid or out-of-range stored curves fall back to the defaults or clamp to the ranges.

### How the toggles change the Limo Curve editor plots

The toggles change the two plots inside the Limo Curve editor itself: the Acceleration plot on the left and the
Speed plot on the right. These are captures of that screen for the same Standard curve, with only the toggles
changed.

**Limo Mode only (bump): Sharpest change 2.6 m/s³, 7.5 s**

![Limo Curve editor with toggles off (bump)](ui_limo_curve_bump_crop.png)

**Limo Sine Easing on: Sharpest change 2.2 m/s³, 7.8 s**

![Limo Curve editor with Limo Sine Easing on](ui_limo_curve_sine_crop.png)

**Limo Jerk Cap on with bump: Sharpest change 1.6 m/s³, 8.2 s**

![Limo Curve editor with Limo Jerk Cap on, bump shape](ui_limo_curve_cap_bump_crop.png)

**Limo Sine Easing and Limo Jerk Cap both on: Sharpest change 1.6 m/s³, 8.2 s**

![Limo Curve editor with Limo Sine Easing and Limo Jerk Cap both on](ui_limo_curve_cap_sine_crop.png)

With both toggles off, the default bump kernel front-loads the acceleration curve. Limo Sine Easing makes the
curve a symmetric ease-in/ease-out ramp, lowering the jerk peak shown under "Sharpest change". Limo Jerk Cap
bounds the acceleration slope of whichever shape is selected: it caps the peak at 1.6 m/s³ at low speed and
rounds the shoulders, while the Acceleration curve still starts as a bump or as a sine ramp depending on Limo
Sine Easing. The four states differ in early acceleration even where both capped states report the same peak:

| Toggles | Sharpest change | Time to 97% | Acceleration at 0.5 s | Acceleration at 1.0 s |
|---|---:|---:|---:|---:|
| Bump | 2.6 m/s³ | 7.5 s | 1.07 m/s² | 1.90 m/s² |
| Sine Easing | 2.2 m/s³ | 7.8 s | 0.42 m/s² | 1.48 m/s² |
| Bump + Jerk Cap | 1.6 m/s³ | 8.2 s | 0.50 m/s² | 1.30 m/s² |
| Sine Easing + Jerk Cap | 1.6 m/s³ | 8.2 s | 0.41 m/s² | 1.21 m/s² |

The both-on state keeps Sine Easing's gentle initial rise (`0.41 m/s²` at 0.5 s) while respecting the comfort
ceiling (`1.6 m/s³`), rather than falling back to the bump shape. "Strongest push" is 2.00 m/s² in every capture.
Full-screen captures are in `ui_limo_curve.png` and the other curve captures.

## What Limo mode does

`LimoMode` in `openpilot/sunnypilot/selfdrive/controls/lib/limo_mode.py` runs in `plannerd` once per model
update (20 Hz). It smooths the planner's acceleration target with unit-area FIR windows:

- **Cruise window** — carries the selected curve shape. Default mode uses a compact-support, infinitely
  differentiable bump whose onset is set by Build-up. `LimoSineEasing` uses a half-sine kernel. The kernel is
  chosen by Sine Easing independently of `LimoJerkCap`.
- **Rise window** — limits how quickly positive lead/model acceleration may build up; it follows the same shape
  selection.
- **Blend window** — a short 0.2 s window so lead/model changes have rounded corners; it also uses the selected
  shape. The lead and model plans are read `blend.delay + 0.1 s` ahead so following a lead responds on time.

Cruise works from a *committed speed*: current speed plus acceleration still pending in the cruise window, blend
window, and actuator delay. The cruise law is
`clip((v_cruise - committed_speed) / 0.5 s, -0.5 m/s², curve.strength)`, with an estimate of the uncommanded
vehicle disturbance to reject hills and drag. Because the pending acceleration is included, the car slows early
enough to arrive at the set speed without overshooting.

The output is still bounded by the lead and model targets. `BLEND_MARGIN` and `LEAD_MARGIN` keep the smoothed
target above their braking request only while a change blends in, and drop to the request itself once real braking
is asked for.

### Jerk cap composition

Stock cruise limits its acceleration ramp with the speed-dependent `J_CRUISE` profile. `LimoJerkCap` uses the same
ceiling:

```
JERK_CAP_BP   = [0, 10, 25, 40] m/s
JERK_CAP_VALS = [1.6, 1.2, 0.8, 0.6] m/s³
```

The cap is a feed-forward, jerk-limited tracker applied *after* the shaped cruise acceleration, not a replacement
for the shape or an input-time rate limiter. Each 20 Hz step:

1. The shaped cruise acceleration `raw` comes from the cruise window selected by Limo Sine Easing and the curve.
2. The tracker computes the shaped curve's slope `(raw - raw_prev) / dt` and adds a feedback correction
   `JERK_TRACK_GAIN * (raw_prev - accel)`, so it follows the curve when the cap is not needed and closes any gap
   while the cap is active. Using `raw_prev` in the error term makes the tracker transparent when the curve is
   already under the ceiling.
3. The requested jerk passes through a soft band below `JERK_SOFT_BAND = 0.8` of the ceiling and blends
   continuously to the ceiling with zero slope in the top 20%, so the ceiling is never exceeded and there is no
   snap corner where the cap engages or releases.
4. Jerk itself changes no faster than `ceiling / JERK_SLEW_TIME` (`JERK_SLEW_TIME = 0.3 s` to build from zero to
   the ceiling), so a front-loaded bump cannot step straight to the cap at onset.
5. The acceleration is integrated from the bounded jerk. `raw` uses the curve's own Ease-off shape; a soft curve
   whose natural jerk is already below the ceiling is passed through effectively unchanged (the relaxed curve's
   `1.2 m/s²` over `2.4 s` sine preview is identical with or without the cap).

The rate ceiling is `jerk_cap(v_ego)`. The shaped curve itself still determines the acceleration profile, so
`LimoSineEasing` and `LimoJerkCap` are independent toggles that compose: Sine Easing changes the shape, and Jerk
Cap bounds its slope.

To keep the cruise law and early approach correct, `_pending_stream()` simulates the future shaped cruise output
through the same tracker, including the tail after the window is empty, for both `committed_speed` and
`approach_distance`. This predicts the remaining capped ramp and decay instead of assuming a linear input ramp.
Without that prediction, a simulated launch overshot the set speed by about 0.85 m/s. When the cap is not active
the original closed-form window pending is used.

### 100 Hz target reconstruction

The driving model and planner run at 20 Hz; `LongControl` and the vehicle loop run at 100 Hz. A plan target held
between planner updates is therefore a staircase, and finite differences of body acceleration show a snap spike
at every 50 ms step even when the intended command is smooth. At 20 Hz the planner is still used for all model and
MPC inputs; `controlsd` now also subscribes to `longitudinalPlanSP` to know whether Limo shaped the frame's target.

When Limo is active and `LongControl` is in its PID state, `LimoTargetSmoother` linearly upsamples each new plan
target over the five 100 Hz control frames. A target change larger than `5 m/s³ × 0.05 s = 0.25 m/s²` in one plan
update is treated as firm braking or a release and applied at once without interpolation. That threshold is above
the fastest planned ramp across all Limo curves and curve ranges (measured maximum about 4.1 m/s³). The smoother
resets outside PID control and whenever Limo did not shape the plan target.

### Pulling away when the lead does

Standing behind a lead, the driving model sometimes keeps asking to stop while the lead drives off slowly, and the
planner stops if any source asks to. In the logs the car sat for up to 11 s with the gap growing at 1-2 m/s until the
driver pressed the gas (7 of 20 departures from a standstill needed the pedal). With Limo active, `LeadDeparture`
(`lead_departure.py`) lets go of the model's stop and target once the radar has seen the lead leave for real, and the
car follows the lead plan:

- only from a standstill, behind a lead the radar and the camera both see (`modelProb > 0.5`);
- the lead has moved 2.5 m past where it last stood still for 0.5 s, moving away at 0.5 m/s or more, for 1 s;
- the lead plan asks to go (at least 0.1 m/s²) and the model is not braking (above -0.1 m/s²);
- the model takes back over as soon as it brakes harder than -0.3 m/s², stops asking to stop, or the car passes
  5 m/s; a pedal or FCW ends it at once. If the lead stops again, the lead plan stops the car behind it, and the next
  departure can be followed the same way.

`longitudinalPlanSP.limo.followingDeparture` logs when it acts. Replayed through the real planner on both bookmarked
stalls, it let go 3.1 s and 4.9 s before the logged car moved, and nowhere else on those routes, including six
departures where the model went on its own.

## Safety and edge behavior

- **Lead departure never removes braking.** It only lets go of a model stop the model isn't braking for, and the
  lead plan still stops the car behind the lead.
- **Lead/model braking is immediate.** The final blend logic and margins keep Limo from asking for less braking than
  the lead or model target beyond the brief blend margin. The existing tests check random lead/model inputs and
  immediate braking responses.
- **Firm braking is not delayed by the 100 Hz smoother.** Abrupt target changes pass through on the next 100 Hz
  frame, and the smoother runs only when `longitudinalPlanSP.limo.active` is true and the controller is in PID.
- **Limo's own braking is bounded.** Cruise deceleration is capped at `CRUISE_DECEL = 0.5 m/s²` regardless of the
  map or set speed, and acceleration is capped by the curve strength and `ACCEL_MAX`.
- **Jerk cap only bounds the slope.** It never changes the lead/model limits, never replaces Sine Easing's kernel,
  and is bypassed when the shaped curve is already below the comfort ceiling. The tracked output is also clamped
  to the curve strength so the cap cannot nudge cruise above the configured acceleration.
- **SCC Vision stays out.** While SCC Vision owns the speed target, and for 4 s after it releases, Limo does not
  smooth the target (`cruise_target()` returns `None`).
- **Hill/disturbance rejection.** A bounded disturbance estimate (`DISTURBANCE_MAX = 0.4 m/s²`) compensates
  uncommanded acceleration without shifting the steady-state speed target.
- **Failure is latched off.** `fail_safe` catches exceptions inside Limo operations, logs the failure, disables
  Limo, and returns the stock/no-op value for that operation; NaN/Inf inputs abort the Limo plan for that frame.
- **Curve changes do not step the output.** Personality or parameter changes move at bounded rates (`strength` 1/s,
  `build` 0.3/s, `ease` 0.6/s, `anticipation` 0.2/s), and curve input validation clamps values and replaces nonsense
  with the defaults.
- **Low-speed stop handling** (`LongControl`): with Limo on and no FCW, the soft stop lets braking fall off as the
  car approaches rest (gain 1.5/s, floor 0.15 m/s², jerk limit 1.0 m/s³, 2 s time cap) and then applies the normal
  hold squeeze once standing. Hyundai breakaway holds a 0.45 m/s² command, eased at 1.5 m/s³ and confirmed for
  0.3 s, from a standstill until rolling at 0.3 m/s; pedals, braking, or a stop request override it.

## Validation

Measurements come from the EV6 simulation harness using the actual `LongitudinalPlanner`, `LongControl`, EV6 car
parameters, and a plant model fitted to the measured EV6 response (0.1 s transport delay, 0.25 s first-order lag,
0.92 gain). The planner runs at its 20 Hz model cadence, the controller at 100 Hz, and body acceleration is logged
at 100 Hz. Standard personality.

- **Settle** is the last time speed differs from the target by more than 0.1 m/s.
- **Max jerk** and **max snap** are the peak absolute first and second time derivatives of body acceleration.
- Values are comparable only inside this harness; it is a model, not a substitute for accelerometer data from road
  drives.

| Maneuver | State | Peak / min speed | Settle | Max jerk (m/s³) | Max snap (m/s⁴) |
|---|---|---:|---:|---:|---:|
| Launch 0→50 km/h | Stock (Limo off) | 50.43 km/h | 11.62 s | 1.53 | 43.27 |
| | Bump | 50.58 km/h | 12.33 s | 1.94 | 6.54 |
| | Sine | 50.67 km/h | 13.28 s | 1.82 | 3.38 |
| | **Bump + Jerk Cap** | **50.29 km/h** | **10.11 s** | **1.42** | **3.30** |
| | **Sine + Jerk Cap** | **50.40 km/h** | **11.90 s** | **1.43** | **2.93** |
| Set speed 70→50 km/h | Stock | 49.92 km/h | 12.95 s | 0.81 | 8.55 |
| | Bump | 49.86 km/h | 13.11 s | 0.49 | 1.64 |
| | Sine | 49.84 km/h | 13.42 s | 0.45 | 0.84 |
| | **Bump + Jerk Cap** | **49.91 km/h** | **13.25 s** | **0.50** | **1.61** |
| | **Sine + Jerk Cap** | **49.89 km/h** | **13.50 s** | **0.45** | **0.84** |
| Set speed 70→100 km/h | Stock | 102.24 km/h | 10.51 s | 0.91 | 8.55 |
| | Bump | 100.50 km/h | 9.25 s | 1.94 | 6.54 |
| | Sine | 100.59 km/h | 10.21 s | 1.82 | 3.38 |
| | **Bump + Jerk Cap** | **100.19 km/h** | **7.98 s** | **0.86** | **1.95** |
| | **Sine + Jerk Cap** | **100.28 km/h** | **7.90 s** | **0.86** | **1.91** |

The combined states are the best of both: both cap states hold the body jerk to 1.42–1.43 m/s³ on launch with
lower snap than the uncapped shapes, and both settle and overshoot less than stock or uncapped Limo on the
acceleration maneuver. On launch, bump + cap is the fastest and sine + cap keeps the gentler sine start (settle
11.90 s against uncapped sine's 13.28 s). At 70→50 km/h the natural shaped jerk is already below the speed's
comfort ceiling (about 0.95 m/s³), so the cap passes both shapes through essentially untouched. At 70→100 km/h the
speed-dependent ceiling binds; both cap states cut jerk to 0.86 m/s³, reduce snap to about 1.9 m/s⁴, and cut the
target overshoot from stock's 102.24 km/h to 100.19–100.28 km/h.

The 100 Hz target reconstruction accounts for the final snap reduction: the earlier cap implementation measured
11.64 m/s⁴ on launch and 6.90 m/s⁴ on both set-speed changes before it; after it, the composable tracker measures
3.30/2.93 m/s⁴ on launch and 1.95/1.91 m/s⁴ on acceleration, with no 20 Hz staircase spikes. Stock's 43.27 m/s⁴
launch peak is an onset step in the harness at about 0.2 s; its steady interior spikes are around 10 m/s⁴.

### Launch 0 → 50 km/h

![Launch 0 to 50 km/h](launch_0_to_50.png)

Stock reaches its 1.6 m/s³ ceiling quickly with a sharp onset. The capped states build to the same ceiling with
smooth shoulders; bump + cap reaches 50 km/h sooner, while sine + cap preserves the sine ramp's gentler start.

### Launch body jerk and snap

![Body jerk and snap during the launch](launch_derivatives.png)

Both cap states stay at or under the stock jerk peak while their snap peaks at 3.30 m/s⁴ (bump + cap) and
2.93 m/s⁴ (sine + cap) against stock's 43.27 m/s⁴ onset spike.

### Cruise set speed 70 → 50 km/h

![Cruise set speed 70 to 50 km/h](set_speed_70_to_50.png)

At 70 km/h the comfort ceiling is about 0.95 m/s³; the shaped deceleration ramps are already gentler than that, so
the cap leaves both shapes untouched, with 0.50 and 0.45 m/s³ body jerk peaks and no speed undershoot beyond the
harness noise.

### Cruise set speed 70 → 100 km/h

![Cruise set speed 70 to 100 km/h](set_speed_70_to_100.png)

The high-speed cap bounds the acceleration ramp at 0.86 m/s³ while the body peaks at 100.19–100.28 km/h rather
than stock's 102.24 km/h overshoot.

## Limitations and notes

- Limo mode is labelled Alpha in the settings UI. The shaping is enabled only with openpilot longitudinal control.
- The numbers above come from the EV6 harness with a fitted plant model. They have not yet been validated against
  accelerometer logs on a physical drive, and other vehicles/platforms need their own validation.
- The jerk tracker has one 50 ms feedback step; when the cap binds, it follows the shaped curve as closely as the
  smooth saturation and slew limits allow. When the curve is already below the ceiling, it is effectively
  transparent. The gain, soft band, and slew time are deliberately conservative comfort limits and may need
  calibration against real accelerometer data.
- Braking requested by a lead vehicle or the driving model is intentionally not smoothed. Crawling speeds and SCC
  Vision turns also stay on the stock behavior.
- `LimoTargetSmoother` assumes the existing 20 Hz model/planner cadence and 100 Hz control cadence and runs only in
  the PID longitudinal state. A larger plan target change than 5 m/s³ is deliberately not smoothed.
- The classic, mici, and sunnylink settings text, `params_keys.h`, and the generated `settings_ui.json` must stay in
  sync. `LimoMode` and the curve parameters are persistent backup params.

## Implementation map

| File | Role |
|---|---|
| `openpilot/sunnypilot/selfdrive/controls/lib/limo_curve.py` | Curve dataclass, ranges/defaults/JSON parsing, bump/sine kernels, speed-dependent `jerk_cap()` profile |
| `openpilot/sunnypilot/selfdrive/controls/lib/limo_mode.py` | `LimoMode`: smoothing windows, committed speed, lead/model limits, composable jerk-cap tracker and pending simulation, `preview()` for the UI |
| `openpilot/sunnypilot/selfdrive/controls/lib/longitudinal_planner.py` | Integrates `LimoMode` in the planner, publishes `limo.active`/`limo.shaping`, early map approach |
| `openpilot/selfdrive/controls/lib/longcontrol.py` | `LimoTargetSmoother` (20→100 Hz target reconstruction), soft stop, Hyundai breakaway |
| `openpilot/selfdrive/controls/controlsd.py`, `.../controlsd_ext.py` | Subscribes to `longitudinalPlanSP`, passes `limo_active` to `LongControl` |
| `openpilot/selfdrive/ui/sunnypilot/layouts/settings/cruise.py` | Classic Cruise toggles and Limo Curve entry |
| `openpilot/selfdrive/ui/sunnypilot/layouts/settings/cruise_sub_layouts/limo_curve_plot.py`, `limo_curve_settings.py` | Curve editor, live preview, plot keyed by both toggles |
| `openpilot/selfdrive/ui/mici/layouts/settings/driving.py` | mici driving cards for the toggles |
| `openpilot/sunnypilot/sunnylink/settings_ui_src/pages/cruise.yaml`, `settings_ui.json` | Sunnylink settings definitions |
| `openpilot/common/params_keys.h` | Persistent backup keys `LimoSineEasing`, `LimoJerkCap` |
| `openpilot/sunnypilot/selfdrive/controls/lib/tests/test_limo_mode.py`, `test_limo_curve.py`, `openpilot/selfdrive/controls/tests/test_limo_target_smoothing.py` | Limo mode, curve, preview and target-smoothing tests |

## Tests

Relevant suites: 313 tests passed (1 skipped) across the Limo mode, Limo curve/preview, target-smoothing,
curve-speed-swap, and settings UI schema/compile tests, plus ruff checks on the touched Limo files and
`compile_settings_ui.py --check`. Covered behavior includes:

- kernel and jerk-ceiling bounds, soft jerk saturation continuity, jerk slew smooth entry/exit, speed-profile
  interpolation, and the cap leaving an already-soft curve transparent;
- all four shaping combinations in the curve preview, including Sine Easing still shaping a capped ramp;
- launches, set-speed changes without overshoot, closed-loop follow, anticipation, creep guard, stop/soft-stop
  behavior, breakaway, hill rejection and failure fallback;
- lead/model braking being applied immediately and never braked less than requested;
- 100 Hz target upsampling, high-speed steps, abrupt braking/release pass-through, and `LongControl` gating;
- settings UI schema/compile synchronization.
