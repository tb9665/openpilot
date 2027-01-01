#!/usr/bin/env python3
import unittest

from cereal import car
from openpilot.selfdrive.car.silverado_ev_logging import (
  BUS_MAP, CAN_BUSES, DATA_KBPS, NOMINAL_KBPS, configure_listen_panda, require_logging_profile,
)


class FakePanda:
  SAFETY_SILENT = 0

  def __init__(self):
    self.calls = []

  def set_safety_mode(self, mode, param=0):
    self.calls.append(("safety", mode, param))

  def force_relay_drive(self, intercept, ignition):
    self.calls.append(("relay", intercept, ignition))

  def set_power_save(self, enabled):
    self.calls.append(("power", enabled))

  def set_can_speed_kbps(self, bus, speed):
    self.calls.append(("speed", bus, speed))

  def set_can_data_speed_kbps(self, bus, speed):
    self.calls.append(("data", bus, speed))

  def set_canfd_non_iso(self, bus, non_iso):
    self.calls.append(("iso", bus, non_iso))


def _profile(**overrides):
  cp = car.CarParams.new_message()
  cp.carName = "mock"
  cp.carFingerprint = "MOCK"
  cp.dashcamOnly = True
  cp.passive = True
  cp.openpilotLongitudinalControl = False
  safety = car.CarParams.SafetyConfig.new_message()
  safety.safetyModel = car.CarParams.SafetyModel.silent
  cp.safetyConfigs = [safety]
  for key, value in overrides.items():
    setattr(cp, key, value)
  return cp


class TestSilveradoEvLogging(unittest.TestCase):
  def test_bus_map(self):
    self.assertEqual(set(BUS_MAP), {0, 1, 2})
    self.assertIn("CAN 2", BUS_MAP[0])
    self.assertIn("CAN 8", BUS_MAP[1])
    self.assertIn("CAN 2", BUS_MAP[2])
    self.assertEqual(CAN_BUSES, (0, 1, 2))
    self.assertEqual((NOMINAL_KBPS, DATA_KBPS), (500, 2000))

  def test_logging_profile_is_silent_and_passive(self):
    require_logging_profile(_profile())
    with self.assertRaises(RuntimeError):
      require_logging_profile(_profile(passive=False))
    gm = _profile()
    gm.safetyConfigs[0].safetyModel = car.CarParams.SafetyModel.gm
    with self.assertRaises(RuntimeError):
      require_logging_profile(gm)

  def test_configure_listen_panda_never_enables_tx(self):
    panda = FakePanda()
    configure_listen_panda(panda)
    self.assertIn(("safety", FakePanda.SAFETY_SILENT, 0), panda.calls)
    self.assertIn(("relay", False, False), panda.calls)
    for bus in CAN_BUSES:
      self.assertIn(("speed", bus, NOMINAL_KBPS), panda.calls)
      self.assertIn(("data", bus, DATA_KBPS), panda.calls)
      self.assertIn(("iso", bus, False), panda.calls)
    self.assertFalse(any(call[0] == "safety" and call[1] != FakePanda.SAFETY_SILENT for call in panda.calls))


if __name__ == "__main__":
  unittest.main()
