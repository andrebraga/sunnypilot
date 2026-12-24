"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Gap in Stopped Traffic through the whole planner, closed loop: where stops behind a car end.
"""
import time

import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.hyundai.interface import CarInterface
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.modeld.constants import ModelConstants

T = np.array(ModelConstants.T_IDXS)
SERVICES = ('radarState', 'controlsState', 'selfdriveState', 'carState', 'modelV2', 'carStateSP', 'liveMapDataSP',
            'gpsLocation', 'gpsLocationExternal', 'carControl', 'selfdriveStateSP', 'vehicleParameters')


class SM(dict):
  @property
  def recv_time(self):
    return dict.fromkeys(self, time.monotonic())


class Drive:
  """The EV6 planner behind a car standing gap0 ahead, with a model that stops stop_back behind it like people do"""
  def __init__(self, v0, gap0, stop_back, stop_at=None):
    fingerprint = {i: {} for i in range(8)}
    CP = CarInterface.get_params("KIA_EV6", fingerprint, [], True, False, docs=False)
    CP.openpilotLongitudinalControl, CP.pcmCruise = True, False
    CP_SP = CarInterface.get_params_sp(CP, "KIA_EV6", fingerprint, [], True, False, docs=False)
    self.planner = LongitudinalPlanner(CP, CP_SP, init_v=v0)
    self.v, self.x, self.lead_x, self.stop_back, self.stop_at = v0, 0.0, gap0, stop_back, stop_at

  @property
  def gap(self):
    return self.lead_x - self.x

  def model_room(self):
    return (self.stop_at if self.stop_at is not None else self.lead_x - self.stop_back) - self.x

  def model(self, md):
    d = self.model_room()
    if self.v < 0.05:
      a = -0.05
    elif d <= 0.3:
      a = -min(1.5 * self.v + 0.05, 1.0)
    else:
      a = float(np.clip(-self.v ** 2 / (2 * d), -1.0, 0.3))
    b = self.v ** 2 / (2 * d) if d > 0.05 else 3.0
    v = np.maximum(self.v - b * T, 0.0)
    x = np.where(v > 0, np.minimum(self.v * T - 0.5 * b * T ** 2, max(d, 0.0)), max(d, 0.0))
    md.action.desiredAcceleration = a
    md.action.shouldStop = bool(self.v < 0.3 and d < 1.0)
    md.velocity.x, md.velocity.t = v.tolist(), T.tolist()
    md.position.x, md.position.t = x.tolist(), T.tolist()
    md.acceleration.x = [0.0] * len(T)
    md.orientationRate.z = [0.0] * len(T)
    for model_lead in md.init('leadsV3', 3):
      model_lead.a = [0.0] * len(ModelConstants.LEAD_T_IDXS)

  def step(self):
    msgs = {s: messaging.new_message(s) for s in SERVICES}
    lead = msgs['radarState'].radarState.leadOne
    lead.present, lead.radar, lead.modelProb = True, True, 1.0
    lead.dRel, lead.vLead, lead.vLeadK, lead.vRel, lead.aLeadTau = float(self.gap), 0.0, 0.0, float(-self.v), 1.5
    cs = msgs['carState'].carState
    cs.vEgo, cs.standstill, cs.vCruise, cs.vCruiseCluster = float(self.v), self.v < 0.01, 50.0, 50.0
    msgs['selfdriveState'].selfdriveState.enabled = True
    msgs['controlsState'].controlsState.longControlState = LongCtrlState.pid
    msgs['carControl'].carControl.enabled = True
    self.model(msgs['modelV2'].modelV2)
    sm = SM({s: getattr(m, s) for s, m in msgs.items()})
    self.planner.update(sm)
    # the car does what it is asked, and stops when asked to stop at a crawl
    a = float(self.planner.output_a_target)
    if self.planner.output_should_stop and self.v < 0.3:
      a = min(a, -1.0)
    self.v = max(0.0, self.v + a * DT_MDL)
    self.x += self.v * DT_MDL

  def run(self, seconds):
    for _ in range(int(seconds / DT_MDL)):
      self.step()
    return self


class TestStopGapPlanner(OpenpilotTestCase):
  def setUp(self):
    Params().put("StopDistance", 30)

  def test_the_gap_holds_through_the_stop_flag(self):
    drive = Drive(0.0, 6.0, 6.0).run(1.0)
    assert drive.planner.stop_distance == 3.0
    assert drive.planner.mpc.stop_distance == 3.0

  def test_rolls_up_to_the_gap_when_the_model_stops_for_the_car(self):
    for v0, gap0 in ((3.0, 15.0), (6.0, 30.0), (1.5, 10.0)):
      drive = Drive(v0, gap0, 6.0).run(25.0)
      assert drive.v == 0.0 and 2.5 < drive.gap < 3.5, (v0, gap0, drive.gap)

  def test_closes_up_after_a_stop_that_ended_short(self):
    # standing where the model stopped: it says stop, and creep up must get the car rolling anyway
    drive = Drive(0.0, 4.8, 6.0).run(15.0)
    assert 2.5 < drive.gap < 3.5, drive.gap

  def test_the_model_stopping_for_something_else_keeps_the_say(self):
    drive = Drive(6.0, 35.0, 0.0, stop_at=21.0).run(20.0)
    assert drive.v == 0.0 and drive.gap > 13.0, drive.gap

  def test_stock_stays_stock(self):
    Params().put("StopDistance", 0)
    drive = Drive(6.0, 30.0, 6.0).run(20.0)
    assert drive.v == 0.0 and drive.gap > 5.0, drive.gap
