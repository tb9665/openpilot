"""Offline checks for the shipped, unstripped ARM logging build. No device access."""

import hashlib
from pathlib import Path
import subprocess
import unittest

ROOT = Path(__file__).resolve().parents[1]
DAEMON = ROOT / "pandad"


class TestLoggingBuild(unittest.TestCase):
  def test_artifact(self):
    self.assertEqual(hashlib.sha256(DAEMON.read_bytes()).hexdigest(),
                     "1aa9be126ec8b05660e6ad8b9e4890b5a788fececbea229fcce96dc72601e993")
    header = subprocess.check_output(["readelf", "-h", DAEMON], text=True)
    self.assertIn("AArch64", header)

  def test_receive_only(self):
    symbols = subprocess.check_output(["nm", "-C", DAEMON], text=True)
    for symbol in ("can_recv_thread(", "Panda::send_heartbeat(", "Panda::set_power_saving(", "Panda::can_receive(",
                   "Panda::set_data_speed_kbps("):
      self.assertIn(symbol, symbols)
    for symbol in ("can_send_thread(", "Panda::can_send(", "safety_setter_thread(", "Panda::set_alternative_experience(",
                   "Panda::set_can_speed_kbps(", "Panda::set_loopback(", "Panda::set_canfd_non_iso("):
      self.assertNotIn(symbol, symbols)

  def test_no_vehicle_or_diagnostic_mode(self):
    source = (ROOT / "pandad.cc").read_text()
    self.assertEqual(source.count("->set_safety_model("), 1)
    self.assertIn("->set_safety_model(cereal::CarParams::SafetyModel::SILENT);", source)
    self.assertIn("pandas_cnt == 1 && panda->hw_type == cereal::PandaState::PandaType::TRES", source)
    self.assertIn("cs[j].setCanDataSpeed(can_health.can_data_speed)", source)
    for token in ('SafetyModel::NO_OUTPUT', 'BOARDD_SKIP_FW_CHECK', '"sendcan"', 'getenv("STARTED")', 'SafetyModel::ELM327', '->can_send(', 'set_alternative_experience('):
      self.assertNotIn(token, source)
    self.assertIn("ps.setPowerSaveEnabled((bool)(health.power_save_enabled_pkt))", source)


if __name__ == "__main__":
  unittest.main()
