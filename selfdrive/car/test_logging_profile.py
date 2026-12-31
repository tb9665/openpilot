import unittest
from types import SimpleNamespace
from unittest.mock import patch

from cereal import car
from openpilot.selfdrive.car import card
from openpilot.selfdrive.car.logging_profile import get_logging_car, require_logging_profile


class TestLoggingProfile(unittest.TestCase):
  def test_no_discovery_or_controls(self):
    for force in (False, True):
      with self.subTest(force=force):
        toggles = SimpleNamespace(force_onroad=force, force_fingerprint=True, car_model="CHEVROLET_VOLT")
        with patch.object(card, "Params") as params, patch.object(card, "messaging") as msg, \
             patch.object(card, "FrogPilotCard"), patch.object(card, "Ratekeeper"), \
             patch.object(card.frogpilot_variables, "get_frogpilot_toggles", return_value=toggles), \
             patch("openpilot.selfdrive.car.mock.interface.messaging.SubMaster"):
          params.return_value.get_bool.return_value = True
          params.return_value.get.side_effect = AssertionError("Unexpected saved profile lookup")
          device = card.Car()
          require_logging_profile(device.CP)
          self.assertEqual(device.CP.fingerprintSource, car.CarParams.FingerprintSource.fixed)
          self.assertFalse(device.CP.carFw)
          self.assertNotIn("sendcan", msg.PubMaster.call_args.args[0])
          msg.recv_one_retry.assert_not_called()
          self.assertEqual([c.args[0] for c in params.return_value.put.call_args_list], ["FrogPilotCarParams", "CarParams"])
          params.return_value.put_nonblocking.assert_not_called()
          params.return_value.put_bool_nonblocking.assert_not_called()

  def test_reject_unexpected_profile(self):
    with patch("openpilot.selfdrive.car.mock.interface.messaging.SubMaster"):
      cp = get_logging_car(SimpleNamespace()).CP
    for field, value in (("passive", False), ("dashcamOnly", False), ("carName", "gm"),
                         ("carFingerprint", "CHEVROLET_VOLT"), ("openpilotLongitudinalControl", True),
                         ("safetyConfigs", [])):
      with self.subTest(field=field):
        changed = cp.as_reader().as_builder()
        setattr(changed, field, value)
        with self.assertRaises(RuntimeError):
          require_logging_profile(changed)
    self.assertEqual(cp.safetyConfigs[0].safetyModel, car.CarParams.SafetyModel.silent)
    cp.safetyConfigs[0].safetyModel = car.CarParams.SafetyModel.noOutput
    with self.assertRaises(RuntimeError):
      require_logging_profile(cp)
    cp.safetyConfigs[0].safetyModel = car.CarParams.SafetyModel.gm
    with self.assertRaises(RuntimeError):
      require_logging_profile(cp)
