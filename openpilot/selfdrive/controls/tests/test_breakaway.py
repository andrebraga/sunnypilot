from types import SimpleNamespace

from opendbc.car.honda.interface import CarInterface as HondaInterface
from opendbc.car.honda.values import CAR as HONDA
from opendbc.car.hyundai.interface import CarInterface as HyundaiInterface
from opendbc.car.hyundai.values import CAR as HYUNDAI
from openpilot.common.realtime import DT_CTRL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longcontrol import BREAKAWAY_ACCEL, BREAKAWAY_CONFIRM, BREAKAWAY_SPEED, LongControl, LongCtrlState

LIMITS = (-3.5, 2.0)


def make(interface=HyundaiInterface, fingerprint=HYUNDAI.KIA_EV6):
  CP = interface.get_non_essential_params(fingerprint)
  CP_SP = interface.get_non_essential_params_sp(CP, fingerprint)
  lc = LongControl(CP, CP_SP)
  return lc


def cs(v=0.0, gas=False, brake=False):
  return SimpleNamespace(vEgo=v, aEgo=0.0, gasPressed=gas, brakePressed=brake, standstill=v < 0.01,
                         cruiseState=SimpleNamespace(standstill=False))


def run(lc, state, a_target, seconds, should_stop=False):
  out = None
  for _ in range(round(seconds / DT_CTRL)):
    out = lc.update(True, state, a_target, should_stop, LIMITS)
  return out


class TestBreakaway(OpenpilotTestCase):
  def test_reaches_breakaway_quickly_when_the_plan_asks_to_go(self):
    lc = make()
    run(lc, cs(), -0.5, 1.0, should_stop=True)  # held at a stop
    assert lc.long_control_state == LongCtrlState.stopping
    out = run(lc, cs(), 0.2, BREAKAWAY_CONFIRM - 0.05)
    assert out < 0.3  # not before the plan has kept asking for a moment
    out = run(lc, cs(), 0.2, 0.35)
    assert lc.long_control_state == LongCtrlState.pid
    assert abs(out - BREAKAWAY_ACCEL) < 1e-6

  def test_a_start_the_plan_flips_back_on_is_not_amplified(self):
    lc = make()
    run(lc, cs(), -0.5, 1.0, should_stop=True)
    out = run(lc, cs(), 0.3, BREAKAWAY_CONFIRM - 0.1)  # a blip, then stop again
    assert out < 0.35
    out = lc.update(True, cs(), -0.3, True, LIMITS)
    assert out <= 0.0

  def test_never_less_than_the_plan(self):
    lc = make()
    out = run(lc, cs(), 0.8, 0.5)
    assert out > BREAKAWAY_ACCEL

  def test_lets_go_at_once_when_the_plan_hesitates_before_rolling(self):
    lc = make()
    run(lc, cs(), 0.2, 0.5)
    out = lc.update(True, cs(), 0.05, False, LIMITS)
    assert out < 0.1

  def test_braking_and_pedals_win(self):
    for a_target, state in ((-0.3, cs()), (0.3, cs(gas=True)), (0.3, cs(brake=True))):
      lc = make()
      run(lc, cs(), 0.2, 0.5)
      out = lc.update(True, state, a_target, False, LIMITS)
      assert out < BREAKAWAY_ACCEL - 0.1, (a_target, state)

  def test_stop_request_ends_it(self):
    lc = make()
    run(lc, cs(), 0.2, 0.5)
    out = lc.update(True, cs(), 0.2, True, LIMITS)
    assert lc.long_control_state == LongCtrlState.stopping and out <= 0.0

  def test_eases_out_once_rolling(self):
    lc = make()
    run(lc, cs(), 0.2, 0.5)
    outs = [lc.update(True, cs(v=BREAKAWAY_SPEED + 0.1), 0.2, False, LIMITS) for _ in range(50)]
    assert outs[0] > 0.4 and outs[-1] < outs[0]
    assert max(abs(b - a) for a, b in zip(outs, outs[1:], strict=False)) < 0.02  # no step down

  def test_other_brands_untouched(self):
    honda = make(HondaInterface, HONDA.HONDA_CIVIC)
    assert not honda.breakaway_enabled
    assert run(honda, cs(), 0.2, 0.5) < BREAKAWAY_ACCEL - 0.05  # its own PID, not lifted to the breakaway command
