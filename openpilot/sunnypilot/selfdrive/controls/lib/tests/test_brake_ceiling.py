"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from types import SimpleNamespace

from opendbc.car.interfaces import ACCEL_MIN
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, STOP_DISTANCE


def mpc(ceiling, v):
  return SimpleNamespace(brake_ceiling=ceiling, stop_distance=STOP_DISTANCE, x0=[0.0, v, 0.0])


def floor(ceiling, v, x_obstacle):
  return LongitudinalMpc.accel_floor(mpc(ceiling, v), x_obstacle)


class TestBrakeCeiling:
  def test_off_is_stock(self):
    assert floor(0.0, 15.0, 100.0) == ACCEL_MIN

  def test_roomy_gap_is_capped(self):
    assert floor(1.2, 11.0, 200.0) == -1.2

  def test_ceiling_gives_way_to_what_the_gap_needs(self):
    # 11 m/s with 40 m to the stop needs about 1.5 m/s^2
    assert -1.7 < floor(1.2, 11.0, STOP_DISTANCE + STOP_DISTANCE + 40.0) < -1.4

  def test_no_room_is_stock(self):
    assert floor(1.2, 11.0, STOP_DISTANCE) == ACCEL_MIN

  def test_never_stronger_than_stock(self):
    assert floor(1.2, 30.0, 2 * STOP_DISTANCE + 5.0) == ACCEL_MIN
