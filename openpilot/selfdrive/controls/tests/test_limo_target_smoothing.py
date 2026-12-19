from itertools import pairwise
from types import SimpleNamespace

from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longcontrol import LimoTargetSmoother, LongControl
from openpilot.sunnypilot.selfdrive.controls.lib.limo_curve import jerk_cap

FRAMES = int(round(DT_MDL / DT_CTRL))
LIMITS = (-3.5, 2.0)


def car_params():
  CP = SimpleNamespace(stopAccel=-2.0, longitudinalTuning=SimpleNamespace(kiBP=[0.], kiV=[0.]))
  return CP, SimpleNamespace(enableGasInterceptor=False)


def cs(v=10.0):
  return SimpleNamespace(vEgo=v, aEgo=0.0, gasPressed=False, brakePressed=False, standstill=False,
                         cruiseState=SimpleNamespace(standstill=False))


class TestLimoTargetSmoother(OpenpilotTestCase):
  def test_upsamples_a_limo_ramp_without_a_staircase(self):
    smoother = LimoTargetSmoother()
    smoother.reset(0.0)
    step = jerk_cap(10.0) * DT_MDL
    out = []
    target = 0.0
    for k in range(3 * FRAMES):
      if k and k % FRAMES == 0:
        target += step
      out.append(smoother.update(target))
    self.assertAlmostEqual(out[FRAMES - 1], 0.0, places=12)
    self.assertAlmostEqual(out[FRAMES], step / FRAMES, places=12)
    self.assertAlmostEqual(out[2 * FRAMES - 1], step, places=12)
    self.assertAlmostEqual(out[2 * FRAMES], step + step / FRAMES, places=12)
    diffs = [b - a for a, b in pairwise(out)]
    self.assertGreaterEqual(min(diffs), -1e-12)
    self.assertLessEqual(max(diffs), step / FRAMES + 1e-12)

  def test_abrupt_braking_is_immediate(self):
    smoother = LimoTargetSmoother()
    smoother.reset(0.5)
    self.assertEqual(smoother.update(-1.0), -1.0)

  def test_abrupt_release_is_immediate(self):
    smoother = LimoTargetSmoother()
    smoother.reset(-1.0)
    self.assertEqual(smoother.update(0.5), 0.5)

  def test_planned_change_at_high_speed_is_smoothed(self):
    smoother = LimoTargetSmoother()
    smoother.reset(0.0)
    step = jerk_cap(35.0) * DT_MDL
    self.assertAlmostEqual(smoother.update(-step), -step / FRAMES, places=12)

  def test_fast_planned_ramp_is_still_smoothed(self):
    smoother = LimoTargetSmoother()
    smoother.reset(0.0)
    step = 0.2  # 4 m/s^3, within the fastest Limo curve
    self.assertAlmostEqual(smoother.update(step), step / FRAMES, places=12)

  def test_braking_step_is_immediate(self):
    smoother = LimoTargetSmoother()
    smoother.reset(0.2)
    self.assertEqual(smoother.update(-0.1), -0.1)  # -6 m/s^3, beyond the Limo curves

  def test_long_control_uses_it_only_when_limo_active(self):
    step = jerk_cap(10.0) * DT_MDL
    for limo_active in (False, True):
      lc = LongControl(*car_params())
      out = [lc.update(True, cs(), 0.0 if k < FRAMES else step, False, LIMITS, limo_active=limo_active)
             for k in range(2 * FRAMES)]
      if limo_active:
        self.assertAlmostEqual(out[FRAMES], step / FRAMES, places=12)
        self.assertAlmostEqual(out[-1], step, places=12)
      else:
        self.assertAlmostEqual(out[FRAMES], step, places=12)
