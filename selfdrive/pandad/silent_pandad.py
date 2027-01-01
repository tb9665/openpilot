#!/usr/bin/env python3
"""Listen-only panda daemon for Silverado EV CAN-FD logging.

Publishes can, pandaStates, and peripheralState. Never sends CAN.
Keeps SAFETY_SILENT, closed intercept relays, and ISO CAN-FD on buses 0-2.
"""

import os
import time

import cereal.messaging as messaging
from cereal import log
from openpilot.common.realtime import Ratekeeper
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.silverado_ev_logging import BUS_MAP, configure_listen_panda
from panda import Panda, unpack_can_buffer

LEC = {
  "No error": log.PandaState.PandaCanState.LecErrorCode.noError,
  "Stuff error": log.PandaState.PandaCanState.LecErrorCode.stuffError,
  "Form error": log.PandaState.PandaCanState.LecErrorCode.formError,
  "AckError": log.PandaState.PandaCanState.LecErrorCode.ackError,
  "Bit1Error": log.PandaState.PandaCanState.LecErrorCode.bit1Error,
  "Bit0Error": log.PandaState.PandaCanState.LecErrorCode.bit0Error,
  "CRCError": log.PandaState.PandaCanState.LecErrorCode.crcError,
  "NoChange": log.PandaState.PandaCanState.LecErrorCode.noChange,
}

FAULT_ORDER = list(log.PandaState.FaultType.schema.enumerants.values())


def recv_can(panda: Panda, timeout_ms: int = 10):
  try:
    dat = panda._handle.bulkRead(1, 16384, timeout=timeout_ms)
  except Exception:
    return []
  if not dat:
    return []
  try:
    msgs, panda.can_rx_overflow_buffer = unpack_can_buffer(panda.can_rx_overflow_buffer + dat)
  except Exception:
    cloudlog.exception("silent pandad CAN unpack failed")
    panda.can_rx_overflow_buffer = b""
    panda.can_reset_communications()
    return []
  return msgs


def publish_can(pm, frames) -> None:
  msg = messaging.new_message("can", len(frames))
  msg.valid = True
  for i, (address, _ts, dat, src) in enumerate(frames):
    msg.can[i].address = address
    msg.can[i].dat = bytes(dat)
    msg.can[i].src = src
  pm.send("can", msg)


def fill_can_state(builder, health: dict) -> None:
  builder.busOff = bool(health["bus_off"])
  builder.busOffCnt = health["bus_off_cnt"]
  builder.errorWarning = bool(health["error_warning"])
  builder.errorPassive = bool(health["error_passive"])
  builder.lastError = LEC.get(health["last_error"], log.PandaState.PandaCanState.LecErrorCode.noChange)
  builder.lastStoredError = LEC.get(health["last_stored_error"], log.PandaState.PandaCanState.LecErrorCode.noChange)
  builder.lastDataError = LEC.get(health["last_data_error"], log.PandaState.PandaCanState.LecErrorCode.noChange)
  builder.lastDataStoredError = LEC.get(health["last_data_stored_error"], log.PandaState.PandaCanState.LecErrorCode.noChange)
  builder.receiveErrorCnt = health["receive_error_cnt"]
  builder.transmitErrorCnt = health["transmit_error_cnt"]
  builder.totalErrorCnt = health["total_error_cnt"]
  builder.totalTxLostCnt = health["total_tx_lost_cnt"]
  builder.totalRxLostCnt = health["total_rx_lost_cnt"]
  builder.totalTxCnt = health["total_tx_cnt"]
  builder.totalRxCnt = health["total_rx_cnt"]
  builder.totalFwdCnt = health["total_fwd_cnt"]
  builder.canSpeed = health["can_speed"]
  builder.canDataSpeed = health["can_data_speed"]
  builder.canfdEnabled = bool(health["canfd_enabled"])
  builder.brsEnabled = bool(health["brs_enabled"])
  builder.canfdNonIso = bool(health["canfd_non_iso"])
  builder.irq0CallRate = health["irq0_call_rate"]
  builder.irq1CallRate = health["irq1_call_rate"]
  builder.irq2CallRate = health["irq2_call_rate"]
  builder.canCoreResetCnt = health["can_core_reset_count"]


def publish_panda_states(pm, panda: Panda) -> bool:
  health = panda.health()
  ignition = bool(health["ignition_line"] or health["ignition_can"])

  # Keep the listen configuration if firmware or a reconnect drops it.
  if health["safety_mode"] != Panda.SAFETY_SILENT:
    cloudlog.warning("silent pandad restoring SAFETY_SILENT")
    configure_listen_panda(panda)
    health = panda.health()

  panda.set_power_save(0 if ignition else 1)

  msg = messaging.new_message("pandaStates", 1)
  msg.valid = True
  ps = msg.pandaStates[0]
  ps.ignitionLine = bool(health["ignition_line"])
  ps.ignitionCan = bool(health["ignition_can"])
  ps.controlsAllowed = bool(health["controls_allowed"])
  ps.safetyTxBlocked = health["safety_tx_blocked"]
  ps.safetyRxInvalid = health["safety_rx_invalid"]
  ps.pandaType = health_panda_type(panda)
  ps.safetyModel = health["safety_mode"]
  ps.safetyParam = health["safety_param"]
  ps.faultStatus = health["fault_status"]
  ps.powerSaveEnabled = bool(health["power_save_enabled"])
  ps.heartbeatLost = bool(health["heartbeat_lost"])
  ps.alternativeExperience = health["alternative_experience"]
  ps.harnessStatus = health["car_harness_status"]
  ps.interruptLoad = health["interrupt_load"]
  ps.fanPower = health["fan_power"]
  ps.fanStallCount = health["fan_stall_count"]
  ps.safetyRxChecksInvalid = bool(health["safety_rx_checks_invalid"])
  ps.spiChecksumErrorCount = health["spi_checksum_error_count"]
  ps.sbu1Voltage = health["sbu1_voltage_mV"] / 1000.0
  ps.sbu2Voltage = health["sbu2_voltage_mV"] / 1000.0
  ps.voltage = health["voltage"]
  ps.current = health["current"]
  ps.uptime = health["uptime"]
  ps.rxBufferOverflow = health["rx_buffer_overflow"]
  ps.txBufferOverflow = health["tx_buffer_overflow"]

  fault_bits = health["faults"]
  faults = [fault for fault in FAULT_ORDER if fault_bits & (1 << int(fault))]
  ps.init("faults", len(faults))
  for i, fault in enumerate(faults):
    ps.faults[i] = fault

  for bus, builder in ((0, ps.canState0), (1, ps.canState1), (2, ps.canState2)):
    fill_can_state(builder, panda.can_health(bus))

  pm.send("pandaStates", msg)
  return ignition


def health_panda_type(panda: Panda):
  hw = panda.get_type()
  mapping = {
    Panda.HW_TYPE_UNO: log.PandaState.PandaType.uno,
    Panda.HW_TYPE_DOS: log.PandaState.PandaType.dos,
    Panda.HW_TYPE_RED_PANDA: log.PandaState.PandaType.redPanda,
    Panda.HW_TYPE_RED_PANDA_V2: log.PandaState.PandaType.redPandaV2,
    Panda.HW_TYPE_TRES: log.PandaState.PandaType.tres,
    Panda.HW_TYPE_CUATRO: log.PandaState.PandaType.cuatro,
  }
  return mapping.get(hw, log.PandaState.PandaType.unknown)


def publish_peripheral(pm, panda: Panda) -> None:
  health = panda.health()
  msg = messaging.new_message("peripheralState")
  msg.valid = True
  msg.peripheralState.pandaType = health_panda_type(panda)
  msg.peripheralState.voltage = health["voltage"]
  msg.peripheralState.current = health["current"]
  msg.peripheralState.fanSpeedRpm = panda.get_fan_rpm()
  pm.send("peripheralState", msg)


def maybe_set_fan(panda: Panda, sm) -> None:
  sm.update(0)
  if sm.updated["deviceState"]:
    panda.set_fan_power(int(sm["deviceState"].fanSpeedPercentDesired))


def run(serials: list[str]) -> None:
  serial = serials[0] if serials else None
  panda = Panda(serial)
  configure_listen_panda(panda)
  cloudlog.warning("silent pandad listening: %s", BUS_MAP)

  pm = messaging.PubMaster(["can", "pandaStates", "peripheralState"])
  sm = messaging.SubMaster(["deviceState"])
  rk = Ratekeeper(100, print_delay_threshold=None)
  frame = 0

  while True:
    frames = recv_can(panda)
    publish_can(pm, frames)

    if frame % 10 == 0:
      publish_panda_states(pm, panda)
      maybe_set_fan(panda, sm)
    if frame % 50 == 0:
      publish_peripheral(pm, panda)

    # Heartbeat keeps the board awake without allowing controls.
    panda.send_heartbeat(False)

    frame += 1
    rk.keepTime()


def main() -> None:
  os.environ["MANAGER_DAEMON"] = "pandad"
  serials = [s for s in os.sys.argv[1:] if s]
  run(serials)


if __name__ == "__main__":
  main()
