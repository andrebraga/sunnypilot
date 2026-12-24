"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
from functools import wraps
from types import SimpleNamespace

import numpy as np

from openpilot.cereal import custom, log
from opendbc.car.interfaces import ACCEL_MAX, ACCEL_MIN
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib.limo_curve import PARAM as CURVES_PARAM, SINE_PARAM, JERK_CAP_PARAM, \
  DEFAULTS, RANGES, LimoCurve, curves_from_param, ease_in_out_sine_kernel, ease_kernel, get_curve, jerk_cap

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource

# Cruise goes through a window with the shape of the curve. So does what the lead and model ask for, as far as that's
# longer than what they do on their own
CURVE_RATES = {"strength": 1.0, "build": 0.3, "ease": 0.6, "anticipation": 0.2}  # 1/s, changes must not step the output
# Everything goes through one that's just long enough to round off the corners
BLEND_TIME = 0.2  # s
BLEND_ONSET = 0.08  # s
LEAD_LOOKAHEAD = 0.1  # s, on top of the window's delay. following a lead responds as quickly as without smoothing
CRUISE_HEADROOM = 1.0  # m/s^2, how far cruise stays above the lead or (boosted) model target that limits it
TARGET_STEP = 2.0  # m/s^2, bounds the jerk of big changes

CRUISE_TAU = 0.5  # s, time constant of the last bit of a speed change
VISION_TIME = 4.0  # s, it comes and goes in a curve, stay out of it for this long after
CRUISE_DECEL = 0.5  # m/s^2, never harder than without Limo mode, the set speed and the map can be wrong
APPROACH_DECEL = 0.45  # m/s^2, what to plan with. slowing for something at a known distance starts earlier instead
APPROACH_DECEL_MIN = 0.2  # m/s^2, the car doesn't slow down as it's told to
ARRIVAL_TAUS = 1.5  # cruise time constants until a slowdown counts as arrived

# Smoothing must never make the car brake less than the lead and model ask for. How far above their targets the output
# can be while a change blends in, none of it is left once they ask for real braking
BLEND_MARGIN_BP = [-0.5, 0.0, 0.5]  # m/s^2, lowest of the lead and model targets
BLEND_MARGIN_V = [0.0, 0.2, 0.5]  # m/s^2
# The lead plan is already jerk limited, stay closer to it
LEAD_MARGIN_V = [0.0, 0.1, 0.2]  # m/s^2
CRAWL_SPEED = (4.0, 2.0)  # m/s, stick to the lead and model targets to pull away and stop exactly like without smoothing
MODEL_LOOKAHEAD_DECEL = 0.5  # m/s^2, how much earlier braking to take from the model's plan

# Don't keep rolling towards a close lead with the brakes barely on
CREEP_DISTANCE = (4.5, 3.5)  # m, closer than where a stop should end, with the stock stop distance
CREEP_ACCEL = (0.1, -0.05)  # m/s^2, when the lead plan doesn't want to go
CREEP_SPEED = (0.02, 0.2)  # m/s
CREEP_DECEL = 0.4  # m/s^2

# The part of the car's response that isn't from the commands. Cars that hold the commanded accel on hills have little
DISTURBANCE_TAU = 1.5  # s
DISTURBANCE_MAX = 0.4  # m/s^2
DISTURBANCE_MIN_SPEED = 2.5  # m/s

# Jerk cap: a feed-forward tracker follows the shaped cruise acceleration, and only saturates when its slope would
# exceed the comfort ceiling. The soft band keeps jerk continuous where it reaches the ceiling, so there is no snap
# corner when the cap engages or lets go.
JERK_TRACK_GAIN = 2.0  # 1/s, how fast the tracker closes the gap to the shaped curve
JERK_SOFT_BAND = 0.8  # fraction of the ceiling below which the jerk command passes through untouched
JERK_SLEW_TIME = 0.3  # s, time to build from no jerk to the ceiling, so jerk itself never steps
JERK_TAIL_TIME = 2.0  # s, longest decay to simulate after the shaped curve has gone to zero


def clip(x: float, low: float, high: float) -> float:
  """np.clip for one value, it is slow at that. NaN stays NaN"""
  return float(min(max(x, low), high))


def smoothstep(x: float, start: float, end: float) -> float:
  t = clip((x - start) / (end - start), 0.0, 1.0)
  return t * t * (3.0 - 2.0 * t)


def fail_safe(default):
  """Limo mode must not take the planner down, or get a second chance to"""
  def decorator(func):
    @wraps(func)
    def wrapper(self, *args, **kwargs):
      if self.failed:
        return default
      try:
        return func(self, *args, **kwargs)
      except Exception:
        cloudlog.exception(f"limo mode failed in {func.__name__}, off until restart")
        self.failed = True
        self.enabled = False
        return default
    return wrapper
  return decorator


class Window:
  """Filter that knows what is still on its way through it"""
  def __init__(self, length_max: float, dt: float):
    self.dt = dt
    self.n = int(round(length_max / dt))
    self.history = np.zeros(self.n)  # newest first

  def set_kernel(self, kernel: np.ndarray) -> None:
    self.kernel = np.zeros(self.n)
    self.kernel[:len(kernel)] = kernel
    self.length = len(kernel) * self.dt
    self.delay = float(self.kernel @ np.arange(self.n)) * self.dt
    # share of each past input that has not come out yet, and the sum of that over time
    remaining = np.cumsum(self.kernel[::-1])[::-1]
    self.pending = np.append(remaining[1:], 0.0)
    self.pending_moment = np.cumsum(self.pending[::-1])[::-1] * self.dt

  def reset(self, value: float) -> None:
    self.history[:] = value

  def update(self, value: float) -> float:
    self.history[1:] = self.history[:-1]
    self.history[0] = value
    return self.value

  @property
  def value(self) -> float:
    return float(self.history @ self.kernel)


class LimoMode:
  """
  Smooths the longitudinal target without arriving late.

  Cruise works with the speed the car is already committed to: what it has now plus all the acceleration still in the
  windows and in the actuators. The sum of the acceleration is the same as without smoothing, so the car still ends up
  at the same speed and place. Lead and model targets only go through the short window, and their plans are read ahead
  by its delay.

  What it can't do:
  - brake less than the lead and model targets, other than by the blend margins
  - brake more than CRUISE_DECEL on its own
  - accelerate past the strength of the curve or the set speed
  """
  def __init__(self, CP, dt: float = DT_MDL):
    self.params = Params()
    self.dt = dt
    self.openpilot_longitudinal = CP.openpilotLongitudinalControl
    self.actuator_delay = CP.longitudinalActuatorDelay
    self.frame = -1
    self.enabled = False
    self.active = False
    self.failed = False

    self.curves = dict(DEFAULTS)
    self.curve = get_curve(self.curves)
    self.sine_easing = False
    self.jerk_cap = False
    self.cruise = Window(RANGES["ease"].max, dt)
    self.rise = Window(2.0 * (RANGES["build"].max - RANGES["build"].min), dt)
    self.cruise_own = np.zeros_like(self.cruise.history)  # the braking cruise wanted for itself, for each of its inputs
    self._cap_raw = 0.0  # last shaped cruise acceleration, the feed-forward slope for the jerk tracker
    self._cap_accel = 0.0  # last jerk-tracked cruise acceleration
    self._cap_jerk = 0.0  # last applied jerk of the tracker
    self._cap_cache_key: tuple | None = None
    self._cap_cache = (0.0, 0.0)
    self.blend = Window(BLEND_TIME, dt)
    self.set_curve_kernels()
    self.lookahead = self.blend.delay + LEAD_LOOKAHEAD  # how much further ahead to read the lead and model plans
    self.n_delay = int(round(self.actuator_delay / dt))
    self.outputs = np.zeros(max(self.n_delay, 1))  # newest first
    self.a_plan = 0.0
    self.output_last = 0.0
    self.v_ego = 0.0
    self.disturbance = 0.0
    self.vision_time = 0.0
    self.stop_distance_shift = 0.0  # m, how much closer than stock stops end (StopDistance)

  @fail_safe(None)
  def update_params(self) -> None:
    self.frame += 1
    if self.frame % int(PARAMS_UPDATE_PERIOD / self.dt) == 0:
      self.enabled = self.openpilot_longitudinal and self.params.get_bool("LimoMode")
      self.curves = curves_from_param(self.params.get(CURVES_PARAM))
      sine_easing = self.params.get_bool(SINE_PARAM)
      jerk_cap = self.params.get_bool(JERK_CAP_PARAM)
      if sine_easing != self.sine_easing or jerk_cap != self.jerk_cap:
        self.sine_easing = sine_easing
        self.jerk_cap = jerk_cap
        self.set_curve_kernels()

  def set_curve_kernels(self) -> None:
    length = 2.0 * (self.curve.build - RANGES["build"].min)
    rise_length = length if length > 2.0 * self.dt else None
    # The shape comes from the curve and Sine Easing, independently of the jerk cap. The cap only bounds the slope.
    self.ease_time = self.curve.ease_time
    if self.sine_easing:
      self.cruise.set_kernel(ease_in_out_sine_kernel(self.ease_time, self.dt))
      self.rise.set_kernel(ease_in_out_sine_kernel(rise_length, self.dt) if rise_length is not None else np.ones(1))
      self.blend.set_kernel(ease_in_out_sine_kernel(BLEND_TIME, self.dt))
    else:
      self.cruise.set_kernel(ease_kernel(self.ease_time, self.curve.build, self.dt))
      self.rise.set_kernel(ease_kernel(rise_length, rise_length / 2.0, self.dt) if rise_length is not None else np.ones(1))
      self.blend.set_kernel(ease_kernel(BLEND_TIME, BLEND_ONSET, self.dt))
    self.lookahead = self.blend.delay + LEAD_LOOKAHEAD

  def limit_rise(self, accel: float) -> float:
    """Limits how much and how quickly the car accelerates. It only ever takes away from positive targets"""
    rise = self.rise.update(clip(accel, 0.0, self.curve.strength))
    return accel if accel <= 0.0 else min(accel, rise)

  @fail_safe(None)
  def reset(self, accel: float, rise: bool = True) -> None:
    if rise:
      self.rise.reset(max(accel, 0.0))
    self.cruise.reset(accel)
    self.cruise_own[:] = min(accel, 0.0)
    self._cap_raw = accel
    self._cap_accel = accel
    self._cap_jerk = 0.0
    self.blend.reset(accel)
    self.outputs[:] = accel
    self.a_plan = accel
    self.disturbance = 0.0

  @fail_safe(None)
  def start_frame(self, v_ego: float, a_ego: float, personality, active: bool) -> None:
    self.v_ego = v_ego
    self.active = active
    curve = get_curve(self.curves, personality)
    if curve != self.curve:
      self.curve = self.curve.towards(curve, CURVE_RATES, self.dt)
      self.set_curve_kernels()
    if active and v_ego > DISTURBANCE_MIN_SPEED:
      disturbance = clip(a_ego - self.outputs[-1], -DISTURBANCE_MAX, DISTURBANCE_MAX)
      self.disturbance += (disturbance - self.disturbance) * self.dt / DISTURBANCE_TAU

  def _pending(self, window: Window) -> float:
    return float((window.history + self.disturbance) @ window.pending) * self.dt

  @property
  def _pending_actuators(self) -> float:
    return float((self.outputs[:self.n_delay] + self.disturbance).sum()) * self.dt

  @property
  def committed_speed(self) -> float:
    """Speed after everything that's already on its way has happened"""
    pending = self._pending_stream(self.cruise)[0]
    return self.v_ego + pending + self._pending(self.blend) + self._pending_actuators

  def _jerk_rate(self) -> float:
    """Comfort ceiling on the acceleration slope: stock's speed-dependent profile"""
    return jerk_cap(self.v_ego)

  @staticmethod
  def _soft_jerk(jerk_cmd: float, rate: float) -> float:
    """Pass small commands, blend smoothly into the ceiling, and reach it with zero slope"""
    x = abs(jerk_cmd) / rate
    if x <= JERK_SOFT_BAND:
      return jerk_cmd
    q = min((x - JERK_SOFT_BAND) / (1.0 - JERK_SOFT_BAND), 1.0)
    return math.copysign(rate * (JERK_SOFT_BAND + (1.0 - JERK_SOFT_BAND) * q * (1.0 - q + q * q)), jerk_cmd)

  def _track_jerk(self, raw: float, raw_prev: float, out: float, jerk_prev: float, rate: float) -> tuple[float, float]:
    """One step of the jerk-limited tracker following the shaped acceleration"""
    raw_dot = (raw - raw_prev) / self.dt
    jerk_cmd = self._soft_jerk(raw_dot + JERK_TRACK_GAIN * (raw_prev - out), rate)
    # Smooth entry and exit: jerk itself changes no faster than it can build to the ceiling
    slew = rate / JERK_SLEW_TIME * self.dt
    jerk = jerk_prev + min(max(jerk_cmd - jerk_prev, -slew), slew)
    return out + jerk * self.dt, jerk

  def _pending_stream(self, window: Window) -> tuple[float, float]:
    """(pending acceleration, its time moment) for this window, through the jerk cap when it applies to cruise"""
    if not self.jerk_cap or window is not self.cruise:
      return self._pending(window), float((window.history + self.disturbance) @ window.pending_moment) * self.dt
    return self._pending_capped()

  def _pending_capped(self) -> tuple[float, float]:
    """
    What is still to come out of the cruise window, run through the jerk tracker. It doesn't depend on the target, so
    it is worked out once per state: the map and speed limit controllers ask for it for every point ahead, and plannerd
    runs on camerad's core at real-time priority, where a slow frame starves the cameras.
    """
    window = self.cruise
    h = window.history + self.disturbance
    rate = self._jerk_rate()
    key = (h.tobytes(), window.kernel.tobytes(), self._cap_accel, self._cap_raw, self._cap_jerk, rate)
    if key == self._cap_cache_key:
      return self._cap_cache

    n = window.n
    # raws[k - 1] = h[:n - k] @ kernel[k:], what the window puts out k frames from now with nothing new going in
    raws = np.correlate(window.kernel, h, mode="full")[n:].tolist()
    out, raw_prev, jerk = self._cap_accel, self._cap_raw, self._cap_jerk
    dt = self.dt
    gain = JERK_TRACK_GAIN
    slew = rate / JERK_SLEW_TIME * dt
    soft = JERK_SOFT_BAND * rate
    last = n + int(round(JERK_TAIL_TIME / dt))
    pending = moment = 0.0
    k = 1
    while k <= n or abs(out) > 1e-5:
      raw = raws[k - 1] if k < n else 0.0
      jerk_cmd = (raw - raw_prev) / dt + gain * (raw_prev - out)
      if abs(jerk_cmd) > soft:
        jerk_cmd = self._soft_jerk(jerk_cmd, rate)
      jerk += min(max(jerk_cmd - jerk, -slew), slew)
      out += jerk * dt
      raw_prev = raw
      pending += out
      moment += k * out
      k += 1
      if k > last:
        break
    self._cap_cache_key = key
    self._cap_cache = (pending * dt, moment * dt * dt)
    return self._cap_cache

  @fail_safe(0.0)
  def approach_distance(self, v_target: float) -> float:
    """Distance to slow down to v_target, given everything the car is already committed to"""
    dv = self.committed_speed - v_target
    if not dv > 0.0:
      return 0.0

    # constant decel followed by an exponential tail
    decel = max(APPROACH_DECEL - max(self.disturbance, 0.0), APPROACH_DECEL_MIN)
    tail = min(dv, decel * CRUISE_TAU)
    t_constant = (dv - tail) / decel
    moment = (dv - tail) * t_constant / 2.0 + tail * (t_constant + CRUISE_TAU)

    t_end = t_constant + ARRIVAL_TAUS * CRUISE_TAU + self.ease_time + BLEND_TIME + self.actuator_delay
    distance = self.v_ego * t_end
    distance -= dv * (t_end - self.cruise.delay - self.blend.delay - self.actuator_delay) - moment
    # the pending changes happen on their own schedule
    for window, delay in ((self.cruise, self.blend.delay + self.actuator_delay), (self.blend, self.actuator_delay)):
      pending, moment = self._pending_stream(window)
      distance += pending * (t_end - delay) - moment
    distance += self._pending_actuators * (t_end - self.actuator_delay / 2.0)
    return max(distance, 0.0)

  @fail_safe(None)
  def stay_out(self, accel: float) -> float | None:
    """Not smoothing, other than how it accelerates"""
    if not np.isfinite(accel):
      return None
    output = self.limit_rise(accel)
    self.reset(output, rise=False)
    return output

  @fail_safe(None)
  def cruise_target(self, v_cruise: float, source) -> float | None:
    """Unsmoothed cruise target, None when Limo mode has to stay out of it"""
    # the vision controller's target speed moves with the speed of the car and is tuned for the planner's own response
    self.vision_time = VISION_TIME if source == LongitudinalPlanSource.sccVision else max(self.vision_time - self.dt, 0.0)
    if self.vision_time > 0.0:
      return None

    accel = (v_cruise - self.committed_speed) / CRUISE_TAU
    target = clip(accel - self.disturbance, -CRUISE_DECEL, self.curve.strength)
    return target if np.isfinite(target) else None

  def anticipate(self, a_lead: float, a_anticipation: float) -> float:
    """The lead target with the smoother lead plan's braking. Only ever adds braking, and none at crawl speeds"""
    if not np.isfinite(a_anticipation):
      return a_lead
    return a_lead + (1.0 - smoothstep(self.v_ego, *CRAWL_SPEED)) * min(a_anticipation - a_lead, 0.0)

  @staticmethod
  def model_accel(a_target: float, a_now: float, a_ahead: float) -> float:
    """The model's target, braking earlier when its own plan brakes more later"""
    return a_target + clip(min(a_ahead, 0.0) - min(a_now, 0.0), -MODEL_LOOKAHEAD_DECEL, 0.0)

  def cruise_accel(self, target: float, a_limit: float) -> float:
    """
    Smoothed cruise target. a_limit is the lowest of the lead and model targets, cruise follows it so that it doesn't
    have to be smoothed all over again when it's not limited anymore.
    """
    # Braking it followed from the lead and model is theirs, it's gone as soon as cruise wouldn't brake that hard for
    # itself. Its own braking eases out like anything else
    np.maximum(self.cruise.history, self.cruise_own, out=self.cruise.history)
    last = self.cruise.value
    own = clip(target, last - TARGET_STEP, last + TARGET_STEP)
    value = clip(min(target, a_limit + CRUISE_HEADROOM), last - TARGET_STEP, last + TARGET_STEP)
    raw = self.cruise.update(value)
    if self.jerk_cap:
      output, self._cap_jerk = self._track_jerk(raw, self._cap_raw, self._cap_accel, self._cap_jerk, self._jerk_rate())
      output = min(output, self.curve.strength)
    else:
      output = raw
      self._cap_jerk = 0.0
    self._cap_raw = raw
    self._cap_accel = output
    self.cruise_own[1:] = self.cruise_own[:-1]
    self.cruise_own[0] = min(own, 0.0)
    return output

  @staticmethod
  def _limit(output: float, a_now: float, margin: list[float], follow: float = 0.0) -> float:
    return min(output, a_now + (1.0 - follow) * float(np.interp(a_now, BLEND_MARGIN_BP, margin)))

  @fail_safe(None)
  def plan(self, cruise_target: float, a_lead: float, a_model: float, a_lead_ahead: float, a_model_ahead: float,
           lead_distance: float, fcw: bool) -> tuple[float, float] | None:
    """
    cruise_target: from cruise_target()
    a_lead, a_model: the targets for right now
    a_lead_ahead, a_model_ahead: the same, read ahead by the lookahead
    lead_distance: to the closest lead, inf without one
    Returns the accel target and the smoothed cruise target, None when smoothing isn't possible.
    """
    if not np.isfinite([cruise_target, a_lead, a_model, a_lead_ahead, a_model_ahead, self.v_ego]).all():
      return None

    self.output_last = float(self.outputs[0])
    a_ahead = self.limit_rise(min(a_lead_ahead, a_model_ahead))
    a_now = min(a_lead, a_model)
    if a_now > 0.0:
      a_now = min(a_now, self.rise.value)
    a_cruise = self.cruise_accel(cruise_target, a_now)
    # it continues from its own targets like without smoothing, and has to know about the smoothed cruise
    self.a_plan = clip(min(a_cruise, a_lead, a_model), ACCEL_MIN, ACCEL_MAX)

    output = self.blend.update(clip(min(a_cruise, a_ahead), ACCEL_MIN, ACCEL_MAX))

    crawling = smoothstep(self.v_ego, *CRAWL_SPEED)
    if output < a_now < a_cruise:
      output += crawling * (a_now - output)

    has_lead = np.isfinite(lead_distance)
    if has_lead:
      close = smoothstep(lead_distance + self.stop_distance_shift, *CREEP_DISTANCE)
      creeping = crawling * close * smoothstep(a_lead, *CREEP_ACCEL) * smoothstep(self.v_ego, *CREEP_SPEED)
      output += creeping * min(-CREEP_DECEL - output, 0.0)

    # last, so that nothing above can get past it
    output = self._limit(output, a_model, BLEND_MARGIN_V, crawling)
    output = self._limit(output, a_lead, LEAD_MARGIN_V if has_lead else BLEND_MARGIN_V, 1.0 if fcw else crawling)
    output = clip(output, ACCEL_MIN, ACCEL_MAX)
    if not np.isfinite(output):
      return None

    self.outputs[1:] = self.outputs[:-1]
    self.outputs[0] = output
    return output, a_cruise


def preview(curve: LimoCurve, v_target: float, duration: float, sine_easing: bool = False,
            jerk_cap: bool = False) -> tuple[np.ndarray, np.ndarray]:
  """Speed and acceleration of an ideal car from a stop to v_target on an open road, every DT_MDL. It runs in the UI, keep it quick"""
  limo = LimoMode(SimpleNamespace(openpilotLongitudinalControl=True, longitudinalActuatorDelay=0.0))
  limo.sine_easing = sine_easing
  limo.jerk_cap = jerk_cap
  limo.curves = dict.fromkeys(limo.curves, curve)
  limo.curve = curve
  limo.set_curve_kernels()
  n = int(round(duration / limo.dt))
  speed, accel = np.zeros(n + 1), np.zeros(n + 1)
  for i in range(n):
    limo.start_frame(speed[i], accel[i], log.LongitudinalPersonality.standard, True)
    target = limo.cruise_target(v_target, LongitudinalPlanSource.cruise)
    plan = limo.plan(target, ACCEL_MAX, ACCEL_MAX, ACCEL_MAX, ACCEL_MAX, np.inf, False) if target is not None else None
    accel[i + 1] = plan[0] if plan is not None else 0.0
    speed[i + 1] = max(speed[i] + accel[i + 1] * limo.dt, 0.0)
    # nothing changes anymore once it's settled
    settled = int(round(1.0 / limo.dt))
    if i > settled and abs(speed[i + 1] - v_target) < 1e-3 * v_target and np.abs(accel[i + 1 - settled:i + 2]).max() < 1e-3:
      speed[i + 2:], accel[i + 2:] = speed[i + 1], accel[i + 1]
      break
  return speed, accel
