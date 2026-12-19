import numpy as np
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N
from openpilot.common.pid import PIDController
from openpilot.selfdrive.modeld.constants import ModelConstants

CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

LongCtrlState = car.CarControl.Actuators.LongControlState

# Limo's plan is made at the model rate and held between updates. Reconstruct it linearly over the control period so
# the command isn't a 20 Hz staircase. Changes faster than any Limo curve can make are braking or a release, and are
# applied at once instead of delayed
LIMO_TARGET_JERK = 5.0  # m/s^3, above the fastest planned ramp of all the Limo curves

# Chauffeur stop (Limo mode): let the brakes go as the car comes to rest, like i-PEDAL does, and only tighten them for
# the hold once it stands. Braking that rises into the halt is what makes the body bob back after it
SOFT_STOP_GAIN = 1.5  # 1/s, braking per speed near rest, about what i-PEDAL does
SOFT_STOP_FLOOR = 0.15  # m/s^2, so it does come to rest
SOFT_STOP_JERK = 1.0  # m/s^3, how quickly it follows that, the same as the stock squeeze
SOFT_STOP_TIME = 2.0  # s, still rolling after this: squeeze as without it
SOFT_STOP_SETTLE = 0.5  # s, standstill shows a little before the car really stands
SOFT_STOP_SPEEDUP = 0.05  # m/s, rolling faster than when it started: squeeze as without it

# Breakaway: from a standstill the EV6 doesn't move until the command reaches about 0.35-0.45 m/s^2 (measured on the
# user's drives), so a plan that asks to go with 0.1-0.3 sits still for a second or more. Once the plan itself asks to
# go, command at least this until the car rolls. It never overrides the plan's decision to stay, stop or brake
BREAKAWAY_ACCEL = 0.45  # m/s^2
BREAKAWAY_MIN_TARGET = 0.1  # m/s^2, the plan has to ask for at least this
BREAKAWAY_SPEED = 0.3  # m/s, rolling: let go
BREAKAWAY_JERK = 1.5  # m/s^3, both ways
BREAKAWAY_CONFIRM = 0.3  # s the plan has to keep asking to go first: a start it flips back on is a hesitation


def long_control_state_trans(CP_SP, active, long_control_state,
                             should_stop, brake_pressed, cruise_standstill):
  # Gas Interceptor
  cruise_standstill = cruise_standstill and not CP_SP.enableGasInterceptor

  starting_condition = (not should_stop and
                        not cruise_standstill and
                        not brake_pressed)

  if not active:
    long_control_state = LongCtrlState.off

  else:
    if long_control_state == LongCtrlState.off:
      if not starting_condition:
        long_control_state = LongCtrlState.stopping
      else:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.stopping:
      if starting_condition:
        long_control_state = LongCtrlState.pid

    elif long_control_state == LongCtrlState.pid:
      if should_stop:
        long_control_state = LongCtrlState.stopping

  return long_control_state

class LimoTargetSmoother:
  """Upsamples Limo's 20 Hz plan target to the 100 Hz control period, without delaying firm braking"""
  FRAMES = int(round(DT_MDL / DT_CTRL))

  def __init__(self):
    self.last_target = 0.0
    self.from_target = 0.0
    self.to_target = 0.0
    self.value = 0.0
    self.frame = self.FRAMES

  def reset(self, a_target: float) -> None:
    self.last_target = self.from_target = self.to_target = self.value = a_target
    self.frame = self.FRAMES

  def update(self, a_target: float) -> float:
    if a_target != self.last_target:
      if abs(a_target - self.last_target) > LIMO_TARGET_JERK * DT_MDL:
        self.reset(a_target)
        return a_target
      self.from_target = self.value
      self.to_target = a_target
      self.last_target = a_target
      self.frame = 0

    if self.frame < self.FRAMES:
      self.frame += 1
      self.value = self.from_target + (self.to_target - self.from_target) * (self.frame / self.FRAMES)
    return self.value


class LongControl:
  def __init__(self, CP, CP_SP):
    self.CP = CP
    self.CP_SP = CP_SP
    self.long_control_state = LongCtrlState.off
    self.pid = PIDController(0.0, (CP.longitudinalTuning.kiBP, CP.longitudinalTuning.kiV),
                             rate=1 / DT_CTRL)
    self.last_output_accel = 0.0
    self.limo_target = LimoTargetSmoother()
    self.soft_stop_frames = 0
    self.soft_standstill_frames = 0
    self.soft_stop_v = 0.0
    self.soft_stopping = False
    self.breakaway_enabled = getattr(CP, 'brand', '') == 'hyundai'
    self.breakaway_floor = 0.0  # m/s^2, the command it holds up to while starting, eased in and out
    self.breakaway_asked = 0.0  # s the plan has asked to go without a break

  def reset(self):
    self.pid.reset()

  def update(self, active, CS, a_target, should_stop, accel_limits, soft_stop=False, limo_active=False):
    """Update longitudinal control. This updates the state machine and runs a PID loop

    soft_stop: the chauffeur stop may be used (Limo mode on, no FCW)
    limo_active: the plan target is Limo's smoothed target, which is upsampled from its 20 Hz rate
    """
    self.pid.neg_limit = accel_limits[0]
    self.pid.pos_limit = accel_limits[1]

    self.long_control_state = long_control_state_trans(self.CP_SP, active, self.long_control_state,
                                                       should_stop, CS.brakePressed,
                                                       CS.cruiseState.standstill)
    if self.long_control_state != LongCtrlState.stopping:
      # only for stops that start while rolling, and once per stop: anything that ends it doesn't come back
      self.soft_stopping = soft_stop and not CS.standstill
      self.soft_stop_frames = 0
      self.soft_standstill_frames = 0
      self.soft_stop_v = CS.vEgo
    elif self.soft_stopping:
      self.soft_stop_frames += 1
      self.soft_standstill_frames = self.soft_standstill_frames + 1 if CS.standstill else 0
      self.soft_stopping = soft_stop and self.soft_stop_frames * DT_CTRL < SOFT_STOP_TIME and \
                           self.soft_standstill_frames * DT_CTRL < SOFT_STOP_SETTLE and \
                           CS.vEgo <= self.soft_stop_v + SOFT_STOP_SPEEDUP

    if self.long_control_state != LongCtrlState.pid:
      self.breakaway_floor = self.breakaway_asked = 0.0

    if self.long_control_state == LongCtrlState.pid and limo_active:
      a_target = self.limo_target.update(a_target)
    else:
      self.limo_target.reset(a_target)

    if self.long_control_state == LongCtrlState.off:
      self.reset()
      output_accel = 0.

    elif self.long_control_state == LongCtrlState.stopping and self.soft_stopping:
      # never less than the plan asks, just not the extra squeeze before the car stands
      target = min(-max(SOFT_STOP_FLOOR, SOFT_STOP_GAIN * CS.vEgo), a_target)
      output_accel = min(self.last_output_accel, 0.0)
      step = SOFT_STOP_JERK * DT_CTRL
      output_accel += float(np.clip(target - output_accel, -step, step))
      self.reset()

    elif self.long_control_state == LongCtrlState.stopping:
      output_accel = self.last_output_accel
      if output_accel > self.CP.stopAccel:
        output_accel = min(output_accel, 0.0)
        # TODO: can we just go straight to stopAccel?
        output_accel -= 1.0 * DT_CTRL  # m/s^2/s while trying to stop
      self.reset()

    else:  # LongCtrlState.pid
      error = a_target - CS.aEgo
      output_accel = self.pid.update(error, speed=CS.vEgo,
                                     feedforward=a_target)
      output_accel = self.breakaway(CS, a_target, output_accel)

    self.last_output_accel = np.clip(output_accel, accel_limits[0], accel_limits[1])
    return self.last_output_accel

  def breakaway(self, CS, a_target: float, output_accel: float) -> float:
    """At least BREAKAWAY_ACCEL while the plan asks to go and the car hasn't rolled yet, eased in and back out"""
    step = BREAKAWAY_JERK * DT_CTRL
    if not self.breakaway_enabled or a_target < 0.0 or CS.gasPressed or CS.brakePressed:
      # braking, or a pedal: gone at once
      self.breakaway_floor = self.breakaway_asked = 0.0
      return output_accel
    if CS.vEgo < BREAKAWAY_SPEED:
      if a_target >= BREAKAWAY_MIN_TARGET:
        self.breakaway_asked += DT_CTRL
        if self.breakaway_asked >= BREAKAWAY_CONFIRM:
          self.breakaway_floor = min(max(self.breakaway_floor, output_accel) + step, BREAKAWAY_ACCEL)
      else:
        # not rolling yet and the plan hesitates: let go at once, it may well have a reason
        self.breakaway_floor = self.breakaway_asked = 0.0
    else:
      # rolling: ease back to the plan instead of dropping to it
      self.breakaway_floor = max(self.breakaway_floor - step, 0.0)
    return max(output_accel, min(self.breakaway_floor, BREAKAWAY_ACCEL))
