"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math

from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE

# Gap in Stopped Traffic: the last metres up to a car that stops follow the lead plan's gap, not the model's.
# The model learned to stop where people do, 5-7 m back, and its braking sets every stop behind a car. A gap that big
# invites cut-ins. When the model plans to come to rest just behind the car the radar sees, it is stopping for that car,
# and the lead plan (which ends StopDistance behind it) says where. When the model plans to stop well short of the car,
# or pulls its stop back, it is stopping for something else (a crossing, a stop line, someone stepping between the cars)
# and keeps the say for the rest of the stop
MAX_SPEED = 3.0  # m/s, the lead plan only closes in below this (CLOSE_STOP_SPEED), above it nothing would change
# m/s, it is for stops the car rolls up to. Moving off from rest is Creep Up's, which gives way to the model's braking
APPROACH_SPEED = 0.9
LEAD_SPEED = 1.0  # m/s, the car ahead stands or is about to
MODEL_PROB = 0.5  # the camera sees the car the radar does
MODEL_REST_SPEED = 0.3  # m/s, where the model's plan has come to rest
STOP_SLACK = 1.5  # m, the model's stop is for the car up to this much further back than the stock gap
# m, the model pulling where it comes to rest back towards the car by more than this. On the user's drives it wanders
# back by up to 0.9 m while stopping behind a car. Something stepping in pulls it back by metres. The model braking
# harder as the car rolls past where it would have stopped doesn't pull it back
REST_RETREAT = 1.5
# m/s^2, the model braking harder than FIRM is followed more and more, fully at BRAKE, where it keeps the say: the
# hand back is smooth, and at walking pace only an emergency brakes that hard
MODEL_FIRM = -1.0
MODEL_BRAKE = -2.0
MAX_ACCEL = 0.3  # m/s^2, the lead plan closes in no quicker than this


def model_rest_distance(position_x, velocity_x) -> float:
  """How far ahead the model's plan comes to rest, inf when it doesn't"""
  for x, v in zip(position_x, velocity_x, strict=False):
    if v < MODEL_REST_SPEED:
      return float(x)
  return math.inf


class LeadStop:
  def __init__(self):
    self.active = False
    self.done = False
    self.closest_model_gap = math.inf  # m, the least room the model has planned to leave to the car, this stop
    self.approaching = False  # rolled faster than a creep since standing

  def reset(self) -> None:
    self.__init__()

  @staticmethod
  def lead_ok(lead) -> bool:
    return bool(lead.present and lead.radar and lead.modelProb > MODEL_PROB and lead.vLead < LEAD_SPEED)

  def update(self, v_ego: float, standstill: bool, lead, gap: float, model_rest: float, a_model: float, fcw: bool,
             pedal: bool) -> bool:
    """
    lead: the closest lead from radard
    gap: where stops behind a lead end, nan when Gap in Stopped Traffic is stock
    model_rest: how far ahead the model's plan comes to rest
    a_model: the model's acceleration
    Returns whether the lead plan, not the model, brings the car to rest this frame
    """
    if fcw or pedal or not math.isfinite(gap) or not gap < STOP_DISTANCE or standstill:
      self.reset()
      return False
    if v_ego > MAX_SPEED:  # moving like traffic: the next stop starts afresh
      self.reset()
      self.approaching = True
      return False
    self.approaching = self.approaching or v_ego > APPROACH_SPEED
    if self.done or not self.approaching:
      return False

    # a model that doesn't plan to stop at all says nothing about where: the lead plan leads either way
    stopping = math.isfinite(model_rest)
    model_gap = lead.dRel - model_rest if stopping else math.inf
    if self.lead_ok(lead) and stopping:
      self.closest_model_gap = min(self.closest_model_gap, model_gap)
    held_back = stopping and model_gap > min(STOP_DISTANCE + STOP_SLACK, self.closest_model_gap + REST_RETREAT)
    scene_changed = not self.lead_ok(lead) or a_model < MODEL_BRAKE or held_back
    if scene_changed:
      self.done = self.active
      self.active = False
    elif stopping:
      self.active = True
    return self.active

  @staticmethod
  def accel(a_model: float, a_lead_plan: float) -> float:
    """The model's target, eased up to the lead plan's while that brings the car closer"""
    closer = max(a_model, min(a_lead_plan, MAX_ACCEL))
    follow_model = min(max((MODEL_FIRM - a_model) / (MODEL_FIRM - MODEL_BRAKE), 0.0), 1.0)
    return follow_model * a_model + (1.0 - follow_model) * closer
