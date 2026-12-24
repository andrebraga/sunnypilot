"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.common.realtime import DT_MDL

# Pulling away when the car ahead does. Standing behind a lead, the driving model sometimes keeps asking to stop while the
# lead drives off slowly: in the user's drives it sat for up to 11 s with the gap growing at 1-2 m/s until the driver
# pressed the gas. The planner stops if anything asks to, so the model's stop alone holds the car.
# Once the radar has seen the lead leave for real, its stop is let go and the car follows the lead plan. Only from a
# standstill behind that lead, only while the model isn't braking, once per stop.
STANDSTILL_SPEED = 0.1  # m/s
LEAD_SPEED = 0.5  # m/s, the lead drives off, above radar speed noise. a crawling lead swings 0.4-1.3
LEAD_STILL = 0.3  # m/s, where the lead stood is where it last went slower than this
STILL_TIME = 0.5  # s, for this long: radar speed noise on a crawling lead doesn't move it
LEAD_GONE = 2.5  # m, further than where it stood
CONFIRM = 1.0  # s, both of the above
MODEL_PROB = 0.5  # the camera sees the car the radar does
MIN_LEAD_ACCEL = 0.1  # m/s^2, the lead plan asks to go
MODEL_BRAKE = -0.1  # m/s^2, the model asking for this or less isn't hesitating, it is braking: never let go then
# Following it, until the model goes too. If the lead stops again, the lead plan stops the car behind it
KEEP_MODEL_BRAKE = -0.3  # m/s^2, the model braking this hard takes back over
MAX_SPEED = 5.0  # m/s, by then the model is going too, or it has a reason
NEW_STOP_SPEED = 1.5  # m/s, driving faster than this before standing again makes it a new stop


class LeadDeparture:
  def __init__(self, dt: float = DT_MDL):
    self.dt = dt
    self.reset()

  def reset(self) -> None:
    self.stop_gap: float | None = None  # m, where the lead stood
    self.leaving = 0.0  # s
    self.still = 0.0  # s, the lead standing
    self.active = False
    self.done = False  # once per stop
    self.moved = False  # since it last stood

  @staticmethod
  def _lead_ok(lead) -> bool:
    return bool(lead.present and lead.radar and lead.modelProb > MODEL_PROB)

  def update(self, enabled: bool, v_ego: float, lead, a_lead_plan: float, lead_plan_stop: bool, a_model: float,
             model_stop: bool, fcw: bool, pedal: bool) -> bool:
    """
    lead: the closest lead from radard
    a_lead_plan, lead_plan_stop: what the lead plan asks for
    a_model, model_stop: what the driving model asks for
    Returns whether to let go of the model's stop and target this frame.
    """
    if not enabled or fcw or pedal:
      self.reset()
      return False

    if self.active:
      if lead_plan_stop:
        # followed the lead to its next stop: that is a new stop, it can let go again when the lead does
        stop_gap = self.stop_gap
        self.reset()
        self.stop_gap = stop_gap
        return False
      keep = self._lead_ok(lead) and a_model > KEEP_MODEL_BRAKE and v_ego < MAX_SPEED and model_stop
      if not keep:
        self.active, self.done = False, True
      return self.active

    if not self._lead_ok(lead):
      self.stop_gap = None
      self.leaving = self.still = 0.0
      return False
    self.still = self.still + self.dt if abs(lead.vLead) < LEAD_STILL else 0.0
    if self.stop_gap is None or self.still >= STILL_TIME:
      self.stop_gap = float(lead.dRel)

    if v_ego > STANDSTILL_SPEED:
      self.moved = self.moved or v_ego > NEW_STOP_SPEED
      self.leaving = 0.0
      return False
    if self.moved:  # a new stop
      stop_gap, still = self.stop_gap, self.still
      self.reset()
      self.stop_gap, self.still = stop_gap, still

    gone = lead.vLead >= LEAD_SPEED and lead.dRel - self.stop_gap >= LEAD_GONE
    # radar speed on a crawling lead dips for a frame now and then: that costs time, it doesn't start over
    self.leaving = self.leaving + self.dt if gone else max(self.leaving - 2.0 * self.dt, 0.0)
    if self.done or self.leaving < CONFIRM or not model_stop:
      return False
    if lead_plan_stop or a_lead_plan < MIN_LEAD_ACCEL or a_model <= MODEL_BRAKE:
      return False
    self.active = True
    return True
