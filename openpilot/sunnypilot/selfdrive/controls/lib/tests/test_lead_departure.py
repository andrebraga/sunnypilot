"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from types import SimpleNamespace

from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.lib.lead_departure import CONFIRM, LEAD_GONE, LeadDeparture

STOP_GAP = 7.4


def lead(d_rel, v_lead, radar=True, prob=1.0, present=True):
  return SimpleNamespace(present=present, radar=radar, modelProb=prob, dRel=d_rel, vLead=v_lead)


class Scene:
  """Standing behind a lead that stood at STOP_GAP, then drives off at v_lead"""
  def __init__(self, v_lead=1.0, a_model=0.0, model_stop=True, a_lead_plan=0.4, lead_plan_stop=False, **lead_kw):
    self.dep = LeadDeparture()
    self.d = STOP_GAP
    self.v_ego = 0.0
    self.kw = {'v_lead': v_lead, 'a_model': a_model, 'model_stop': model_stop, 'a_lead_plan': a_lead_plan, 'lead_plan_stop': lead_plan_stop}
    self.lead_kw = lead_kw
    for _ in range(int(2.0 / DT_MDL)):  # the queue settles
      self.step(v_lead=0.0)

  def step(self, fcw=False, pedal=False, enabled=True, **kw):
    k = {**self.kw, **kw}
    self.d += k['v_lead'] * DT_MDL
    return self.dep.update(enabled, self.v_ego, lead(self.d, k['v_lead'], **self.lead_kw), k['a_lead_plan'], k['lead_plan_stop'],
                           k['a_model'], k['model_stop'], fcw, pedal)

  def run(self, seconds, **kw):
    return [self.step(**kw) for _ in range(int(round(seconds / DT_MDL)))]


def first_release(released):
  return next((i * DT_MDL for i, r in enumerate(released) if r), None)


class TestLeadDeparture(OpenpilotTestCase):
  def test_lets_go_once_the_lead_has_left(self):
    scene = Scene(v_lead=1.0)
    t = first_release(scene.run(10.0))
    # 2.5 m at 1 m/s, then confirmed for a second
    assert t is not None and abs(t - (LEAD_GONE / 1.0 + CONFIRM)) < 0.15

  def test_crawling_lead_with_radar_noise(self):
    scene = Scene(v_lead=0.8)
    released = []
    for i in range(int(12.0 / DT_MDL)):
      released.append(scene.step(v_lead=0.25 if i % 7 == 0 else 0.8))  # speed dips for a frame, it still moves
    assert first_release(released) is not None

  def test_lead_creeping_up_is_not_leaving(self):
    scene = Scene(v_lead=0.6)
    assert not any(scene.run(LEAD_GONE / 0.6 - 0.3))
    scene = Scene(v_lead=0.6)
    scene.run(2.0)
    assert not any(scene.run(5.0, v_lead=0.0))  # it stopped again 1.2 m further on

  def test_never_when_the_model_brakes(self):
    assert not any(Scene(a_model=-0.15).run(10.0))

  def test_never_when_the_lead_plan_stays(self):
    assert not any(Scene(a_lead_plan=0.05).run(10.0))
    assert not any(Scene(lead_plan_stop=True).run(10.0))

  def test_needs_the_radar_and_the_camera(self):
    assert not any(Scene(radar=False).run(10.0))
    assert not any(Scene(prob=0.3).run(10.0))

  def test_nothing_to_let_go_when_the_model_goes(self):
    assert not any(Scene(model_stop=False).run(10.0))

  def test_pedals_fcw_and_off(self):
    for kw in ({'pedal': True}, {'fcw': True}, {'enabled': False}):
      assert not any(Scene().run(10.0, **kw))

  def test_the_model_takes_back_over(self):
    for kw in ({'a_model': -0.35}, {'model_stop': False}):
      scene = Scene()
      assert first_release(scene.run(5.0)) is not None
      assert not scene.step(**kw)
      # and it doesn't come back for this stop
      assert not any(scene.run(5.0))

  def test_mild_model_slowing_while_following(self):
    scene = Scene()
    scene.run(5.0)
    assert all(scene.run(1.0, a_model=-0.2))

  def test_lets_go_at_speed(self):
    scene = Scene()
    scene.run(5.0)
    scene.v_ego = 5.5
    assert not scene.step()

  def test_once_per_stop_then_again_at_the_next(self):
    scene = Scene()
    scene.run(5.0)
    scene.step(model_stop=False)  # the model goes too
    scene.v_ego = 0.05
    assert not any(scene.run(3.0))
    # driving again, then standing behind the lead
    scene.v_ego = 3.0
    scene.run(2.0, v_lead=3.0)
    scene.v_ego = 0.0
    scene.run(2.0, v_lead=0.0)
    assert first_release(scene.run(10.0)) is not None

  def test_follows_the_lead_to_its_next_stop_and_again(self):
    scene = Scene()
    assert first_release(scene.run(5.0)) is not None
    scene.v_ego = 0.5
    scene.run(1.0)
    assert not scene.step(lead_plan_stop=True)  # the lead stopped, the lead plan stops the car behind it
    scene.v_ego = 0.0
    scene.run(2.0, v_lead=0.0, lead_plan_stop=True)
    assert first_release(scene.run(10.0)) is not None  # and pulls away again when it does
