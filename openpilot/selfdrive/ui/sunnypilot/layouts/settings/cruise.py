"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from enum import IntEnum

from openpilot.selfdrive.ui.sunnypilot.layouts.settings.cruise_sub_layouts.limo_curve_settings import LimoCurveSettingsLayout
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.cruise_sub_layouts.speed_limit_settings import SpeedLimitSettingsLayout
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.system.ui.sunnypilot.widgets.list_view import toggle_item_sp, option_item_sp, simple_button_item_sp
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.scroller_tici import Scroller


class PanelType(IntEnum):
  CRUISE = 0
  SLA = 1
  LIMO = 2


ICBM_DESC = tr_noop("When enabled, sunnypilot will attempt to manage the built-in cruise control buttons " +
                    "by emulating button presses for limited longitudinal control.")
ICMB_UNAVAILABLE = tr_noop("Intelligent Cruise Button Management is currently unavailable on this platform.")
ICMB_UNAVAILABLE_LONG_AVAILABLE = tr_noop("Disable the sunnypilot Longitudinal Control (alpha) toggle to allow Intelligent Cruise Button Management.")
ICMB_UNAVAILABLE_LONG_UNAVAILABLE = tr_noop("sunnypilot Longitudinal Control is the default longitudinal control for this platform.")

STOP_DISTANCE_DESCRIPTION = tr_noop("How far behind the car ahead sunnypilot comes to rest in stopped traffic. " +
                                    "Stock leaves 5-6 m, where people stop, which invites cut-ins. When the driving model stops for " +
                                    "the car ahead, this gap sets where, closing in gently at a crawl. A stop that still ends short " +
                                    "creeps up at walking pace once the car ahead has stood for a moment and radar and camera both " +
                                    "see it. The model stopping for anything else, firm braking, a pedal or something stepping in " +
                                    "stops it.")
STOP_DISTANCE_VALUES = {0: 25, 1: 30, 2: 35, 3: 40, 4: 0}  # dm, 0 is stock


def stop_distance_label(value: int) -> str:
  return tr("Stock") if value == 0 else f"{value / 10:.1f} m"


ACC_ENABLED_DESCRIPTION = tr_noop("Enable custom Short & Long press increments for cruise speed increase/decrease.")
ACC_NOLONG_DESCRIPTION = tr_noop("This feature can only be used with sunnypilot longitudinal control enabled.")
ACC_PCMCRUISE_DISABLED_DESCRIPTION = tr_noop("This feature is not supported on this platform due to vehicle limitations.")
ONROAD_ONLY_DESCRIPTION = tr_noop("Start the vehicle to check vehicle compatibility.")


class CruiseLayout(Widget):
  def __init__(self):
    super().__init__()
    self._current_panel = PanelType.CRUISE
    self._speed_limit_layout = SpeedLimitSettingsLayout(lambda: self._set_current_panel(PanelType.CRUISE))
    self._limo_curve_layout = LimoCurveSettingsLayout(lambda: self._set_current_panel(PanelType.CRUISE))

    items = self._initialize_items()
    self._scroller = Scroller(items, line_separator=True, spacing=0)

  def _initialize_items(self):

    self.icbm_toggle = toggle_item_sp(
      title=tr("Intelligent Cruise Button Management (ICBM) (Alpha)"),
      description="",
      param="IntelligentCruiseButtonManagement")

    self.scc_v_toggle = toggle_item_sp(
      title=tr("Smart Cruise Control - Vision"),
      description=tr("Use vision path predictions to estimate the appropriate speed to drive through turns ahead."),
      param="SmartCruiseControlVision")

    self.scc_m_toggle = toggle_item_sp(
      title=tr("Smart Cruise Control - Map"),
      description=tr("Use map data to estimate the appropriate speed to drive through turns ahead."),
      param="SmartCruiseControlMap")

    self.limo_mode_toggle = toggle_item_sp(
      title=tr("Limo Mode (Alpha)"),
      description=tr("Eases acceleration and braking in and out with a smooth curve, then holds full acceleration until close to the set speed. " +
                     "With Smart Cruise Control Map and Speed Limit Assist, starts slowing down earlier for curves and " +
                     "lower speed limits on the map, not harder. " +
                     "Firm braking for a lead or by the driving model, turns slowed by Smart Cruise Control Vision, and crawling speeds aren't smoothed. " +
                     "Limo Curve sets how it accelerates, for each Driving Personality."),
      param="LimoMode")

    self.limo_sine_toggle = toggle_item_sp(
      title=tr("Limo Sine Easing"),
      description=tr("Ease Limo's acceleration and cruise ramps with an easeInOutSine curve (half-sine jerk), " +
                     "instead of the default ease. Sets the shape independently of Limo Jerk Cap."),
      param="LimoSineEasing")

    self.limo_jerk_cap_toggle = toggle_item_sp(
      title=tr("Limo Jerk Cap"),
      description=tr("Cap Limo's acceleration ramp at stock cruise's speed-dependent comfort jerk ceiling (1.6 to 0.6 m/s³) " +
                     "with smooth jerk transitions, without replacing the curve's shape. Combines with Limo Sine Easing."),
      param="LimoJerkCap")

    self.limo_curve_button = simple_button_item_sp(
      button_text=lambda: tr("Limo Curve"),
      button_width=800,
      callback=lambda: self._set_current_panel(PanelType.LIMO)
    )

    self.stop_distance_item = option_item_sp(
      title=tr("Gap in Stopped Traffic"),
      description=tr(STOP_DISTANCE_DESCRIPTION),
      param="StopDistance",
      value_map=STOP_DISTANCE_VALUES,
      min_value=0, max_value=len(STOP_DISTANCE_VALUES) - 1, value_change_step=1,
      label_callback=stop_distance_label)

    self.custom_acc_toggle = toggle_item_sp(
      title=tr("Custom ACC Speed Increments"),
      description="",
      param="CustomAccIncrementsEnabled",
      callback=self._on_custom_acc_toggle)

    self.custom_acc_short_increment = option_item_sp(
      title=tr("Short Press Increment"),
      param="CustomAccShortPressIncrement",
      min_value=1, max_value=10, value_change_step=1,
      inline=True)

    self.custom_acc_long_increment = option_item_sp(
      title=tr("Long Press Increment"),
      param="CustomAccLongPressIncrement",
      value_map={1: 1, 2: 5, 3: 10},
      min_value=1, max_value=3, value_change_step=1,
      inline=True)

    self.sla_settings_button = simple_button_item_sp(
      button_text=lambda: tr("Speed Limit"),
      button_width=800,
      callback=lambda: self._set_current_panel(PanelType.SLA)
    )

    items = [
      self.icbm_toggle,
      self.scc_v_toggle,
      self.scc_m_toggle,
      self.limo_mode_toggle,
      self.limo_sine_toggle,
      self.limo_jerk_cap_toggle,
      self.limo_curve_button,
      self.stop_distance_item,
      self.custom_acc_toggle,
      self.custom_acc_short_increment,
      self.custom_acc_long_increment,
      self.sla_settings_button,
    ]
    return items

  def _render(self, rect):
    if self._current_panel == PanelType.SLA:
      self._speed_limit_layout.render(rect)
    elif self._current_panel == PanelType.LIMO:
      self._limo_curve_layout.render(rect)
    else:
      self._scroller.render(rect)

  def show_event(self):
    self._set_current_panel(PanelType.CRUISE)
    self._scroller.show_event()
    self.icbm_toggle.show_description(True)
    self.custom_acc_toggle.show_description(True)

  def hide_event(self):
    super().hide_event()
    if self._current_panel == PanelType.LIMO:
      self._limo_curve_layout.hide_event()

  def _set_current_panel(self, panel: PanelType):
    if self._current_panel == PanelType.LIMO and panel != PanelType.LIMO:
      self._limo_curve_layout.hide_event()
    self._current_panel = panel
    if panel == PanelType.LIMO:
      self._limo_curve_layout.show_event()
    if panel == PanelType.SLA:
      self._speed_limit_layout.show_event()

  def _update_state(self):
    super()._update_state()

    if ui_state.CP is not None and ui_state.CP_SP is not None:
      has_icbm = ui_state.has_icbm
      has_long = ui_state.has_longitudinal_control

      if ui_state.CP_SP.intelligentCruiseButtonManagementAvailable and not has_long:
        self.icbm_toggle.action_item.set_enabled(ui_state.is_offroad())
        self.icbm_toggle.set_description(tr(ICBM_DESC))
      else:
        ui_state.params.remove("IntelligentCruiseButtonManagement")
        self.icbm_toggle.action_item.set_enabled(False)

        long_desc = ICMB_UNAVAILABLE
        if has_long:
          if ui_state.CP.alphaLongitudinalAvailable:
            long_desc += " " + ICMB_UNAVAILABLE_LONG_AVAILABLE
          else:
            long_desc += " " + ICMB_UNAVAILABLE_LONG_UNAVAILABLE

        new_desc = "<b>" + tr(long_desc) + "</b>\n\n" + tr(ICBM_DESC)
        if self.icbm_toggle.description != new_desc:
          self.icbm_toggle.set_description(new_desc)
          self.icbm_toggle.show_description(True)

      self.limo_mode_toggle.action_item.set_enabled(has_long)
      self.limo_sine_toggle.action_item.set_enabled(has_long)
      self.limo_jerk_cap_toggle.action_item.set_enabled(has_long)
      self.limo_curve_button.action_item.set_enabled(has_long)
      self.stop_distance_item.action_item.set_enabled(has_long)

      if has_long or has_icbm:
        self.custom_acc_toggle.action_item.set_enabled(((has_long and not ui_state.CP.pcmCruise) or has_icbm) and ui_state.is_offroad())
        self.scc_v_toggle.action_item.set_enabled(True)
        self.scc_m_toggle.action_item.set_enabled(True)
      else:
        ui_state.params.remove("CustomAccIncrementsEnabled")
        ui_state.params.remove("SmartCruiseControlVision")
        ui_state.params.remove("SmartCruiseControlMap")
        self.custom_acc_toggle.action_item.set_enabled(False)
        self.scc_v_toggle.action_item.set_enabled(False)
        self.scc_m_toggle.action_item.set_enabled(False)

    else:
      has_icbm = has_long = False
      self.icbm_toggle.action_item.set_enabled(False)
      self.limo_mode_toggle.action_item.set_enabled(False)
      self.limo_sine_toggle.action_item.set_enabled(False)
      self.limo_jerk_cap_toggle.action_item.set_enabled(False)
      self.limo_curve_button.action_item.set_enabled(False)
      self.stop_distance_item.action_item.set_enabled(False)
      self.icbm_toggle.set_description(tr(ONROAD_ONLY_DESCRIPTION))

    show_custom_acc_desc = False

    if ui_state.is_offroad():
      new_custom_acc_desc = tr(ONROAD_ONLY_DESCRIPTION)
      show_custom_acc_desc = True
    else:
      if has_long or has_icbm:
        if has_long and ui_state.CP is not None and ui_state.CP.pcmCruise:
          new_custom_acc_desc = tr(ACC_PCMCRUISE_DISABLED_DESCRIPTION)
          show_custom_acc_desc = True
        else:
          new_custom_acc_desc = tr(ACC_ENABLED_DESCRIPTION)
      else:
        new_custom_acc_desc = tr(ACC_NOLONG_DESCRIPTION)
        show_custom_acc_desc = True
        self.custom_acc_toggle.action_item.set_state(False)

    if self.custom_acc_toggle.description != new_custom_acc_desc:
      self.custom_acc_toggle.set_description(new_custom_acc_desc)
      if show_custom_acc_desc:
        self.custom_acc_toggle.show_description(True)

    self._on_custom_acc_toggle(self.custom_acc_toggle.action_item.get_state())

  def _on_custom_acc_toggle(self, state):
    self.custom_acc_short_increment.set_visible(state)
    self.custom_acc_long_increment.set_visible(state)
    self.custom_acc_short_increment.action_item.set_enabled(self.custom_acc_toggle.action_item.enabled)
    self.custom_acc_long_increment.action_item.set_enabled(self.custom_acc_toggle.action_item.enabled)
