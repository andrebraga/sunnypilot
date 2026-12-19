# Limo mode: smooth, comfort-bounded longitudinal shaping

Limo mode smooths the longitudinal plan for a chauffeur-like ride while preserving stock openpilot's safety
behavior. It is off by default, requires openpilot longitudinal control, and lives under **Settings → Cruise**.
Lead and model braking is never delayed, SCC Vision turns stay out of the smoothing, and Limo's own braking is
capped at stock cruise's `-0.5 m/s²` limit.

The controls are exposed in the classic settings UI, the mici settings UI, and the sunnylink settings definition.

## Driver-facing controls

### Classic settings — Settings → Cruise

![Classic Cruise settings with Limo controls](ui_settings_cruise.png)

The Limo section sits below Smart Cruise Control. In this capture Limo Mode and Limo Jerk Cap are on, Limo Sine
Easing is off, and the Limo Curve button opens the per-personality curve editor. Tapping a row expands its
description:

![Limo Jerk Cap description expanded](ui_settings_jerk_cap.png)

| Control | Parameter | Default | What it does |
|---|---|---:|---|
| **Limo Mode (Alpha)** | `LimoMode` | off | Master switch. Smooths cruise acceleration and braking with the selected curve, keeps lead/model braking immediate, and enables the related early map/speed-limit approach behavior. |
| **Limo Sine Easing** | `LimoSineEasing` | off | Replaces Limo's default asymmetric bump kernel with a half-sine kernel. A step through the window becomes an easeInOutSine ramp; jerk is a half-sine. |
| **Limo Jerk Cap** | `LimoJerkCap` | off | Rate-limits Limo's cruise ramp at stock cruise's speed-dependent comfort ceiling and rounds the corners with a short half-sine window. Takes precedence over Limo Sine Easing when both are on. |
| **Limo Curve** | `LimoModeCurves` | per personality | Opens the curve editor for Aggressive, Standard, and Relaxed. |

### mici settings (comma four)

![mici driving settings showing the Limo Jerk Cap card](ui_mici_limo.png)

The mici driving page carries the same three toggles as horizontal cards. On this 536×240 display one card is
visible at a time; the capture centers the new Limo Jerk Cap control.

### Limo Curve editor

![Limo Curve editor, Standard personality, jerk cap preview](ui_limo_curve.png)

The curve editor sets four values per driving personality and redraws the preview immediately for the active
shaping mode. The capture shows Standard with Limo Jerk Cap on (`0–50 km/h`, `8.3 s` to 97% of target,
`2.00 m/s²` strongest push, `1.6 m/s³` sharpest change).

| Slider | Range | Aggressive | Standard | Relaxed | Meaning |
|---|---:|---:|---:|---:|---|
| Strength | 0.6 – 2.0 m/s² | 2.0 | 2.0 | 1.2 | Maximum acceleration Limo asks for |
| Build-up | 0.2 – 1.5 s | 0.2 | 0.2 | 1.0 | Time until the acceleration builds fastest |
| Ease-off | 0.8 – 4.0 s | 1.0 | 1.4 | 2.4 | Time until a change is all the way through; also bounds ramp rate in jerk-cap mode |
| Anticipation | 0 – 100% | 0 | 0 | 100% | Slows earlier and more gently for a predictable lead brake; increases lead-planner smoothness and following distance |

Invalid or out-of-range stored curves fall back to the defaults or clamp to the ranges.

### How the toggles change the curve

The toggles reshape the same curve; they are not separate curve presets. This is the Standard curve above
(`strength 2.00`, `build-up 0.20 s`, `ease-off 1.4 s`) run through the actual `preview()` function that feeds the
Limo Curve screen:

![Limo toggle effects on the Standard curve](toggle_curves_compare.png)

| Toggle state | Peak jerk (m/s³) | Accel at 0.5 s (m/s²) | Accel at 1.0 s (m/s²) | Speed at 5 s (km/h) | Time to 97% of 50 km/h | Limo Curve "Sharpest change" |
|---|---:|---:|---:|---:|---:|---:|
| Limo only (bump) | 2.62 | 1.07 | 1.90 | 32.57 | 7.45 s | 2.6 m/s³ |
| + Limo Sine Easing | 2.23 | 0.42 | 1.48 | 30.60 | 7.75 s | 2.2 m/s³ |
| + Limo Jerk Cap | 1.60 | 0.40 | 1.20 | 29.87 | 8.35 s | 1.6 m/s³ |
| Sine Easing + Jerk Cap | same as Jerk Cap | | | | | |

What changes:

- **Both toggles off (bump):** the default kernel front-loads the ramp. Jerk peaks at 2.62 m/s³ after about
  0.25 s, and acceleration is already 1.07 m/s² at 0.5 s.
- **Limo Sine Easing on:** the kernel becomes a half-sine, so the acceleration ramp is symmetric ease-in/ease-out.
  Peak jerk falls to 2.23 m/s³ and moves to about 0.75 s; acceleration at 0.5 s is only 0.42 m/s² and target
  arrival moves out by 0.3 s in the preview.
- **Limo Jerk Cap on:** a rate limit caps jerk at 1.60 m/s³ at low speed (stock `J_CRUISE`) and a 0.4 s half-sine
  window rounds the corners. Peak jerk is 1.60 m/s³, acceleration is 1.20 m/s² at 1.0 s, and a full-strength ramp
  takes about 1.65 s; target arrival moves out by another 0.6 s. The Ease-off setting still lowers the rate for
  slower curves.
- **Both on:** Jerk Cap takes precedence, so the curve is identical to Jerk Cap alone.

The Limo Curve screen recomputes its preview for the same combination. Its "Sharpest change" readout matches the
table: [both toggles off](ui_limo_curve_bump.png) shows 2.6 m/s³, [Sine Easing on](ui_limo_curve_sine.png) shows
2.2 m/s³, and [Jerk Cap on](ui_limo_curve.png) shows 1.6 m/s³. "Strongest push" stays 2.00 m/s² in all three.

## What Limo mode does

`LimoMode` in `openpilot/sunnypilot/selfdrive/controls/lib/limo_mode.py` runs in `plannerd` once per model
update (20 Hz). It smooths the planner's acceleration target with unit-area FIR windows:

- **Cruise window** — carries the selected curve shape. Default mode uses a compact-support, infinitely
  differentiable bump whose onset is set by Build-up. `LimoSineEasing` uses a half-sine kernel. `LimoJerkCap`
  uses a rate limiter followed by a short 0.4 s half-sine window.
- **Rise window** — limits how quickly positive lead/model acceleration may build up.
- **Blend window** — a short 0.2 s window so lead/model changes have rounded corners. The lead and model plans are
  read `blend.delay + 0.1 s` ahead so following a lead responds on time.

Cruise works from a *committed speed*: current speed plus acceleration still pending in the cruise window, blend
window, and actuator delay. The cruise law is
`clip((v_cruise - committed_speed) / 0.5 s, -0.5 m/s², curve.strength)`, with an estimate of the uncommanded
vehicle disturbance to reject hills and drag. Because the pending acceleration is included, the car slows early
enough to arrive at the set speed without overshooting.

The output is still bounded by the lead and model targets. `BLEND_MARGIN` and `LEAD_MARGIN` keep the smoothed
target above their braking request only while a change blends in, and drop to the request itself once real braking
is asked for.

### Jerk cap mode

Stock cruise limits its acceleration ramp with the speed-dependent `J_CRUISE` profile. `LimoJerkCap` uses the same
ceiling and new code applies it as a rate limit:

```
JERK_CAP_BP   = [0, 10, 25, 40] m/s
JERK_CAP_VALS = [1.6, 1.2, 0.8, 0.6] m/s³
```

The rate is `min(jerk_cap(v_ego), curve.strength / max(curve.ease_time - 0.4 s, dt))`, so the comfort ceiling sets
the maximum jerk while the curve's Ease-off setting still makes a full push slower when requested (notably the
Relaxed curve, where 1.2 m/s² over 2.4 s gives a 0.6 m/s³ effective cap).

The rate limit runs on the cruise window input; a 0.4 s half-sine window rounds the corners in and out. The
remaining speed in the rate-limited ramp is added to `committed_speed`, so cruise starts backing off early enough
that the limiter does not carry it past the set speed. Without that term, a simulated launch overshot by about
0.85 m/s.

`LimoJerkCap` takes precedence over `LimoSineEasing` when both are enabled: the cap mode defines its own smooth
window and corner rounding.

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

## Safety and edge behavior

- **Lead/model braking is immediate.** The final blend logic and margins keep Limo from asking for less braking than
  the lead or model target beyond the brief blend margin. The existing tests check random lead/model inputs and
  immediate braking responses.
- **Firm braking is not delayed by the 100 Hz smoother.** Abrupt target changes pass through on the next 100 Hz
  frame, and the smoother runs only when `longitudinalPlanSP.limo.active` is true and the controller is in PID.
- **Limo's own braking is bounded.** Cruise deceleration is capped at `CRUISE_DECEL = 0.5 m/s²` regardless of the
  map or set speed, and acceleration is capped by the curve strength and `ACCEL_MAX`.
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
| | **Jerk cap** | **50.34 km/h** | **10.15 s** | **1.44** | **3.25** |
| Set speed 70→50 km/h | Stock | 49.92 km/h | 12.95 s | 0.81 | 8.55 |
| | Bump | 49.86 km/h | 13.11 s | 0.49 | 1.64 |
| | Sine | 49.84 km/h | 13.42 s | 0.45 | 0.84 |
| | **Jerk cap** | **49.89 km/h** | **13.19 s** | **0.68** | **1.92** |
| Set speed 70→100 km/h | Stock | 102.24 km/h | 10.51 s | 0.91 | 8.55 |
| | Bump | 100.50 km/h | 9.25 s | 1.94 | 6.54 |
| | Sine | 100.59 km/h | 10.21 s | 1.82 | 3.38 |
| | **Jerk cap** | **100.23 km/h** | **8.05 s** | **0.86** | **1.92** |

The 100 Hz target reconstruction accounts for the final snap reduction: before it, the jerk-cap run measured
11.64 m/s⁴ on launch and 6.90 m/s⁴ on both set-speed changes; after it, 3.25 and 1.92 m/s⁴. Stock's 43.27 m/s⁴
launch peak is an onset step in the harness at about 0.2 s; its steady interior spikes are around 10 m/s⁴. The
jerk-cap run starts with small ramp-in increments instead of that onset step, and all three Limo shapes lose the
20 Hz staircase spikes.

### Launch 0 → 50 km/h

![Launch 0 to 50 km/h](launch_0_to_50.png)

Stock reaches its 1.6 m/s³ ceiling quickly and then holds full acceleration with a sharp onset; the jerk-cap trace
builds at the same ceiling with rounded shoulders and reaches 50 km/h sooner than the bump and sine modes.

### Launch body jerk and snap

![Body jerk and snap during the launch](launch_derivatives.png)

The jerk-cap curve stays under the stock jerk peak while its snap peaks at about 3.25 m/s⁴ against stock's onset
spike.

### Cruise set speed 70 → 50 km/h

![Cruise set speed 70 to 50 km/h](set_speed_70_to_50.png)

At 70 km/h the comfort ceiling is about 0.95 m/s³, so the cap mode's deceleration ramp is gentler than stock's,
with a 0.68 m/s³ body jerk peak and no speed undershoot beyond the harness noise.

### Cruise set speed 70 → 100 km/h

![Cruise set speed 70 to 100 km/h](set_speed_70_to_100.png)

The high-speed cap keeps the acceleration ramp at a 0.86 m/s³ peak while the body peaks at 100.23 km/h rather than
stock's 102.24 km/h overshoot.

## Limitations and notes

- Limo mode is labelled Alpha in the settings UI. The shaping is enabled only with openpilot longitudinal control.
- The numbers above come from the EV6 harness with a fitted plant model. They have not yet been validated against
  accelerometer logs on a physical drive, and other vehicles/platforms need their own validation.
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
| `openpilot/sunnypilot/selfdrive/controls/lib/limo_mode.py` | `LimoMode`: smoothing windows, committed speed, lead/model limits, jerk-cap rate limiter, `preview()` for the UI |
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

Relevant suites: 291 tests passed, plus ruff checks on the touched Limo files and
`compile_settings_ui.py --check`. Covered behavior includes:

- kernel and jerk-limit bounds, speed-profile interpolation and curve-ease limiting;
- launches, set-speed changes without overshoot, closed-loop follow, anticipation, creep guard, stop/soft-stop
  behavior, breakaway, hill rejection and failure fallback;
- lead/model braking being applied immediately and never braked less than requested;
- all four shaping combinations in the curve preview and all curve ranges;
- 100 Hz target upsampling, high-speed steps, abrupt braking/release pass-through, and `LongControl` gating;
- settings UI schema/compile synchronization.
