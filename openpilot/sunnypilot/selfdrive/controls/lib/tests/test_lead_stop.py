"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
from types import SimpleNamespace

from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE
from openpilot.sunnypilot.selfdrive.controls.lib.lead_stop import LeadStop, model_rest_distance, MAX_ACCEL, MAX_SPEED, \
  MODEL_BRAKE, MODEL_FIRM, REST_RETREAT, STOP_SLACK

GAP = 3.0


def lead(d=9.0, vlead=0.0, present=True, radar=True, prob=1.0):
  return SimpleNamespace(present=present, dRel=d, vLead=vlead, radar=radar, modelProb=prob)


def step(ls, v=2.0, d=9.0, rest=3.0, a_model=-0.5, gap=GAP, standstill=False, fcw=False, pedal=False, **lead_kw):
  return ls.update(v, standstill, lead(d, **lead_kw), gap, rest, a_model, fcw, pedal)


def approaching():
  ls = LeadStop()
  step(ls, v=MAX_SPEED + 1.0)  # rolling up from traffic speed
  return ls


class TestModelRestDistance(OpenpilotTestCase):
  def test_where_the_plan_comes_to_rest(self):
    assert model_rest_distance([0.0, 1.0, 2.0, 2.5], [2.0, 1.0, 0.2, 0.0]) == 2.0

  def test_inf_when_it_doesnt(self):
    assert model_rest_distance([0.0, 1.0, 2.0], [2.0, 2.0, 2.0]) == math.inf


class TestLeadStop(OpenpilotTestCase):
  def test_hands_over_when_the_model_stops_for_the_car(self):
    # the model would come to rest 6 m behind the car, where people stop
    ls = approaching()
    assert step(ls, d=9.0, rest=3.0)

  def test_not_when_the_model_stops_well_short(self):
    # a crossing, a stop line, someone between the cars
    ls = approaching()
    assert not step(ls, d=5.0 + STOP_DISTANCE + STOP_SLACK + 0.2, rest=5.0)
    assert not step(ls, d=20.0, rest=5.0)

  def test_not_at_the_stock_gap(self):
    for gap in (math.nan, STOP_DISTANCE):
      ls = approaching()
      assert not step(ls, gap=gap)

  def test_not_without_a_still_car_seen_by_both(self):
    for kw in ({'present': False}, {'radar': False}, {'prob': 0.2}, {'vlead': 1.5}):
      ls = approaching()
      assert not step(ls, **kw), kw

  def test_not_moving_off_from_rest(self):
    # closing up from a standstill is Creep Up's, which gives way to the model's braking
    ls = LeadStop()
    step(ls, v=0.0, standstill=True)
    assert not any(step(ls, v=v) for v in (0.2, 0.45, 0.6))

  def test_rolling_up_slowly_counts(self):
    ls = LeadStop()
    step(ls, v=0.0, standstill=True)
    assert step(ls, v=1.5)

  def test_off_above_walking_speeds(self):
    ls = approaching()
    assert not step(ls, v=MAX_SPEED + 0.5)

  def test_model_pulling_its_stop_back_ends_it_for_the_stop(self):
    ls = approaching()
    assert step(ls, d=9.0, rest=3.0)  # leaves 6 m
    assert step(ls, d=8.0, rest=2.6)  # wanders, 5.4 m
    assert not step(ls, d=7.5, rest=7.5 - 5.4 - REST_RETREAT - 0.2)  # something stepped in
    assert not step(ls, d=7.4, rest=1.4)  # and the model keeps the say until the stop is over
    step(ls, v=0.0, standstill=True)
    step(ls, v=MAX_SPEED + 1.0)
    assert step(ls, d=9.0, rest=3.0)  # the next stop

  def test_the_model_not_stopping_keeps_it_as_it_is(self):
    ls = approaching()
    assert not step(ls, rest=math.inf)
    assert step(ls, rest=3.0)
    assert step(ls, rest=math.inf)

  def test_losing_the_car_ends_it(self):
    for kw in ({'present': False}, {'radar': False}, {'prob': 0.2}, {'vlead': 1.5}):
      ls = approaching()
      assert step(ls)
      assert not step(ls, **kw), kw
      assert not step(ls), kw

  def test_emergency_braking_ends_it(self):
    ls = approaching()
    assert step(ls)
    assert not step(ls, a_model=MODEL_BRAKE - 0.1)
    assert not step(ls)

  def test_pedal_and_fcw(self):
    for kw in ({'fcw': True}, {'pedal': True}):
      ls = approaching()
      assert step(ls)
      assert not step(ls, **kw)

  def test_accel_closes_in_gently(self):
    assert LeadStop.accel(-0.5, -0.2) == -0.2
    assert LeadStop.accel(-0.5, 1.0) == MAX_ACCEL
    assert LeadStop.accel(-0.2, -0.5) == -0.2  # never more braking than the model asks

  def test_accel_hands_back_smoothly(self):
    assert LeadStop.accel(MODEL_FIRM, 0.0) == 0.0
    mid = (MODEL_FIRM + MODEL_BRAKE) / 2
    assert abs(LeadStop.accel(mid, 0.0) - mid / 2) < 1e-9
    assert LeadStop.accel(MODEL_BRAKE, 0.0) == MODEL_BRAKE
