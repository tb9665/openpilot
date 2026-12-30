import unittest
from itertools import product
from types import SimpleNamespace

from openpilot.system.manager.process_config import allow_logging, managed_processes


class TestRouteLogging(unittest.TestCase):
  def test_force_onroad_respects_both_opt_outs(self):
    toggles = SimpleNamespace(force_onroad=True, no_logging=True)
    for started, not_car, no_logging, disable_logging in product((False, True), repeat=4):
      with self.subTest(started=started, not_car=not_car, no_logging=no_logging, disable_logging=disable_logging):
        flags = {"NoLogging": no_logging, "DisableLogging": disable_logging}
        args = (started, SimpleNamespace(get_bool=flags.__getitem__), SimpleNamespace(notCar=not_car), toggles)
        expected = started and not no_logging and not disable_logging
        self.assertEqual(managed_processes["loggerd"].should_run(*args), expected)
        for name in ("encoderd", "logcatd", "proclogd"):
          self.assertFalse(managed_processes[name].should_run(*args))

  def test_normal_mode_uses_existing_policy(self):
    for started, not_car, no_logging, disable_logging in product((False, True), repeat=4):
      with self.subTest(started=started, not_car=not_car, no_logging=no_logging, disable_logging=disable_logging):
        flags = {"DisableLogging": disable_logging}
        toggles = SimpleNamespace(force_onroad=False, no_logging=no_logging)
        args = (started, SimpleNamespace(get_bool=flags.__getitem__), SimpleNamespace(notCar=not_car), toggles)
        self.assertEqual(managed_processes["loggerd"].should_run(*args), allow_logging(*args))
