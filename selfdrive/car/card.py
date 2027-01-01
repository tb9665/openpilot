#!/usr/bin/env python3
import os

import cereal.messaging as messaging

from cereal import car, custom

from panda import ALTERNATIVE_EXPERIENCE

from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper, DT_CTRL

from openpilot.selfdrive.car.car_helpers import get_one_can
from openpilot.selfdrive.car.interfaces import CarInterfaceBase
from openpilot.selfdrive.car.silverado_ev_logging import get_logging_car, require_logging_profile
from openpilot.selfdrive.controls.lib.events import Events

from openpilot.frogpilot.common import frogpilot_variables
from openpilot.frogpilot.controls.frogpilot_card import FrogPilotCard

REPLAY = "REPLAY" in os.environ

EventName = car.CarEvent.EventName


class Car:
  CI: CarInterfaceBase

  def __init__(self, CI=None):
    self.can_sock = messaging.sub_sock('can', timeout=20)
    self.sm = messaging.SubMaster(['pandaStates', 'carControl', 'onroadEvents', 'frogpilotPlan'])
    # Listen-only branch: no sendcan publisher.
    self.pm = messaging.PubMaster(['carState', 'carParams', 'carOutput', 'frogpilotCarParams', 'frogpilotCarState'])

    self.can_rcv_cum_timeout_counter = 0

    self.CC_prev = car.CarControl.new_message()
    self.CS_prev = car.CarState.new_message()

    self.last_actuators_output = car.CarControl.Actuators.new_message()

    self.params = Params()

    # Silverado EV logging: do not fingerprint, query firmware, or identify a controllable car.
    self.frogpilot_toggles = frogpilot_variables.get_frogpilot_toggles()
    if CI is None:
      print("Waiting for CAN messages...")
      get_one_can(self.can_sock)
      self.CI = get_logging_car(self.frogpilot_toggles)
    else:
      self.CI = CI
    self.CP, self.FPCP = self.CI.CP, self.CI.CS.FPCP
    require_logging_profile(self.CP)

    # set alternative experiences from parameters
    self.disengage_on_accelerator = self.params.get_bool("DisengageOnAccelerator")
    self.CP.alternativeExperience = 0
    if not self.disengage_on_accelerator:
      self.CP.alternativeExperience |= ALTERNATIVE_EXPERIENCE.DISABLE_DISENGAGE_ON_GAS

    # This branch never enables openpilot control.
    self.CP.passive = True
    self.CP.dashcamOnly = True
    safety_config = car.CarParams.SafetyConfig.new_message()
    safety_config.safetyModel = car.CarParams.SafetyModel.silent
    self.CP.safetyConfigs = [safety_config]
    require_logging_profile(self.CP)

    # Write previous route's CarParams
    prev_cp = self.params.get("CarParamsPersistent")
    if prev_cp is not None:
      self.params.put("CarParamsPrevRoute", prev_cp)

    # FrogPilot variables
    self.frogpilot_toggles = frogpilot_variables.get_frogpilot_toggles()

    self.frogpilot_card = FrogPilotCard(self)

    fpcp_bytes = self.FPCP.to_bytes()
    self.params.put("FrogPilotCarParams", fpcp_bytes)
    self.params.put_nonblocking("FrogPilotCarParamsPersistent", fpcp_bytes)

    # Write CarParams for controls and radard
    cp_bytes = self.CP.to_bytes()
    self.params.put("CarParams", cp_bytes)
    self.params.put_nonblocking("CarParamsPersistent", cp_bytes)

    self.events = Events()

    # card is driven by can recv, expected at 100Hz
    self.rk = Ratekeeper(100, print_delay_threshold=None)

  def state_update(self) -> car.CarState:
    """carState update loop, driven by can"""

    # Update carState from CAN
    can_strs = messaging.drain_sock_raw(self.can_sock, wait_for_one=True)
    CS, FPCS = self.CI.update(self.CC_prev, can_strs, self.frogpilot_toggles)

    self.sm.update(0)

    can_rcv_valid = len(can_strs) > 0

    # Check for CAN timeout
    if not can_rcv_valid:
      self.can_rcv_cum_timeout_counter += 1

    if can_rcv_valid and REPLAY:
      self.can_log_mono_time = messaging.log_from_bytes(can_strs[0]).logMonoTime

    # FrogPilot variables
    FPCS = self.frogpilot_card.update(CS, FPCS, self.sm)

    return CS, FPCS

  def update_events(self, CS: car.CarState) -> car.CarState:
    self.events.clear()

    self.events.add_from_msg(CS.events)

    # Disable on rising edge of accelerator or brake. Also disable on brake when speed > 0
    if (CS.gasPressed and not self.CS_prev.gasPressed and self.disengage_on_accelerator) or \
      (CS.brakePressed and (not self.CS_prev.brakePressed or not CS.standstill)) or \
      (CS.regenBraking and (not self.CS_prev.regenBraking or not CS.standstill)):
      self.events.add(EventName.pedalPressed)

    CS.events = self.events.to_msg()

  def state_publish(self, CS: car.CarState, FPCS: custom.FrogPilotCarState):
    """carState and carParams publish loop"""

    # carParams - logged every 50 seconds (> 1 per segment)
    if self.sm.frame % int(50. / DT_CTRL) == 0:
      cp_send = messaging.new_message('carParams')
      cp_send.valid = True
      cp_send.carParams = self.CP
      self.pm.send('carParams', cp_send)

      # FrogPilot variables
      fpcp_send = messaging.new_message('frogpilotCarParams')
      fpcp_send.valid = True
      fpcp_send.frogpilotCarParams = self.FPCP
      self.pm.send('frogpilotCarParams', fpcp_send)

    # publish new carOutput
    co_send = messaging.new_message('carOutput')
    co_send.valid = self.sm.all_checks(['carControl'])
    co_send.carOutput.actuatorsOutput = self.last_actuators_output
    self.pm.send('carOutput', co_send)

    # kick off controlsd step while we actuate the latest carControl packet
    cs_send = messaging.new_message('carState')
    cs_send.valid = CS.canValid
    cs_send.carState = CS
    cs_send.carState.canErrorCounter = self.can_rcv_cum_timeout_counter
    cs_send.carState.cumLagMs = -self.rk.remaining * 1000.
    self.pm.send('carState', cs_send)

    # FrogPilot variables
    fpcs_send = messaging.new_message('frogpilotCarState')
    fpcs_send.valid = CS.canValid
    fpcs_send.frogpilotCarState = FPCS
    self.pm.send('frogpilotCarState', fpcs_send)

  def step(self):
    CS, FPCS = self.state_update()

    self.update_events(CS)

    self.state_publish(CS, FPCS)

    # Never publish ControlsReady or CarController frames on this logging branch.
    self.CS_prev = CS.as_reader()

  def card_thread(self):
    while True:
      self.step()
      self.rk.monitor_time()

      # Update FrogPilot variables
      self.frogpilot_toggles = frogpilot_variables.get_frogpilot_toggles(self.sm)


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  car = Car()
  car.card_thread()


if __name__ == "__main__":
  main()
