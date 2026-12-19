"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
from dataclasses import asdict, dataclass, replace

import numpy as np

from openpilot.cereal import log
from opendbc.car.interfaces import ACCEL_MAX

PARAM = "LimoModeCurves"
SINE_PARAM = "LimoSineEasing"
JERK_CAP_PARAM = "LimoJerkCap"
JERK_CAP_BP = [0., 10.0, 25., 40.]  # m/s
JERK_CAP_VALS = [1.6, 1.2, 0.8, 0.6]  # m/s^3, stock J_CRUISE's comfort ceiling by speed
JERK_SMOOTH = 0.4  # s, window that rounds off the corners of a jerk-capped ramp
Personality = log.LongitudinalPersonality
PERSONALITIES = ("aggressive", "standard", "relaxed")  # as numbered in LongitudinalPersonality


@dataclass(frozen=True)
class Range:
  min: float
  max: float
  step: float

  def clip(self, value: float) -> float:
    return min(max(value, self.min), self.max)


RANGES = {
  "strength": Range(0.6, ACCEL_MAX, 0.05),  # m/s^2, the most it accelerates with
  "build": Range(0.2, 1.5, 0.05),  # s, when the acceleration builds the fastest
  "ease": Range(0.8, 4.0, 0.1),  # s, until a change is all the way through
  "anticipation": Range(0.0, 1.0, 0.05),  # how much earlier and gentler it slows down for the lead, as far as that's predictable
}
ANTICIPATION_JERK_SCALE = (1.0, 5.0)  # lead planner smoothness weight at 0 and 1
ANTICIPATION_FOLLOW = (0.0, 0.5)  # s, and its extra following distance


@dataclass(frozen=True)
class LimoCurve:
  strength: float
  build: float
  ease: float
  anticipation: float = 0.0

  def __post_init__(self):
    for name, r in RANGES.items():
      object.__setattr__(self, name, r.clip(float(getattr(self, name))))

  @property
  def jerk_scale(self) -> float:
    return float(np.interp(self.anticipation, [0.0, 1.0], ANTICIPATION_JERK_SCALE))

  @property
  def extra_follow(self) -> float:
    return float(np.interp(self.anticipation, [0.0, 1.0], ANTICIPATION_FOLLOW))

  @property
  def ease_time(self) -> float:
    """It can't be all the way through before it's halfway there"""
    return max(self.ease, 2.0 * self.build)

  def towards(self, target: "LimoCurve", rates: "dict[str, float]", dt: float) -> "LimoCurve":
    """Changes must not step the output"""
    return replace(self, **{name: min(max(getattr(target, name), getattr(self, name) - rate * dt), getattr(self, name) + rate * dt)
                            for name, rate in rates.items()})


DEFAULTS = {
  "aggressive": LimoCurve(ACCEL_MAX, 0.2, 1.0),
  "standard": LimoCurve(ACCEL_MAX, 0.2, 1.4),
  "relaxed": LimoCurve(1.2, 1.0, 2.4, 1.0),
}


def curves_from_param(value) -> dict[str, LimoCurve]:
  """Anything that doesn't make sense is the default"""
  curves = dict(DEFAULTS)
  if not isinstance(value, dict):
    return curves
  for name, default in DEFAULTS.items():
    stored = value.get(name)
    if not isinstance(stored, dict):
      continue
    values = {}
    for key in RANGES:
      v = stored.get(key)
      ok = isinstance(v, int | float) and not isinstance(v, bool) and math.isfinite(v)
      values[key] = float(v) if ok else getattr(default, key)
    curves[name] = LimoCurve(**values)
  return curves


def curves_to_param(curves: dict[str, LimoCurve]) -> dict:
  return {name: {k: round(v, 3) for k, v in asdict(curve).items()} for name, curve in curves.items()}


def get_curve(curves: dict[str, LimoCurve], personality=Personality.standard) -> LimoCurve:
  if personality == Personality.aggressive:
    return curves["aggressive"]
  elif personality == Personality.standard:
    return curves["standard"]
  elif personality == Personality.relaxed:
    return curves["relaxed"]
  else:
    raise NotImplementedError("Longitudinal personality not supported")


def ease_kernel(length: float, onset: float, dt: float) -> np.ndarray:
  """
  Unit area bump that peaks at onset. It has compact support and is infinitely differentiable, so anything filtered by
  it is too.
  """
  x = (np.arange(int(np.ceil(length / dt - 1e-9))) + 0.5) * dt / length
  x = np.minimum(x, 1.0 - 1e-6) ** (np.log(0.5) / np.log(onset / length))
  kernel = np.exp(-1.0 / (4.0 * x * (1.0 - x)))
  return kernel / kernel.sum()


def ease_in_out_sine_kernel(length: float, dt: float) -> np.ndarray:
  """
  Unit area half-sine bump. A step through a window with this kernel is the easeInOutSine ramp
  (1 - cos(pi t / length)) / 2, symmetric, so its jerk is a half-sine.
  """
  n = max(int(np.ceil(length / dt - 1e-9)), 1)
  x = (np.arange(n) + 0.5) / n
  kernel = np.sin(np.pi * x)
  return kernel / kernel.sum()


def jerk_cap(v_ego: float) -> float:
  """Comfort jerk ceiling at this speed, m/s^3, the same profile stock cruise limits its ramp with"""
  return float(np.interp(v_ego, JERK_CAP_BP, JERK_CAP_VALS))
