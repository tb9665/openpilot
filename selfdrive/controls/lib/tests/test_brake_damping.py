import importlib.util
import pathlib
import sys
import types

try:
  from openpilot.selfdrive.controls.lib import brake_damping as bd
except Exception:
  import numpy as np
  fake = types.ModuleType("openpilot.common.numpy_fast")
  fake.interp = lambda x, xp, fp: float(np.interp(x, xp, fp))
  for name in ("openpilot", "openpilot.common"):
    sys.modules.setdefault(name, types.ModuleType(name))
  sys.modules["openpilot.common.numpy_fast"] = fake
  spec = importlib.util.spec_from_file_location("brake_damping", pathlib.Path(__file__).parents[1] / "brake_damping.py")
  bd = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(bd)


class TestPidDamping:
  def test_no_limit_when_not_braking_or_fast(self):
    assert bd.pid_brake_floor(0.2, 3.0) is None
    assert bd.pid_brake_floor(-1.0, 6.0) is None

  def test_floor_is_below_plan_by_margin(self):
    assert abs(bd.pid_brake_floor(-1.0, 2.0) - (-1.3)) < 1e-9
    assert abs(bd.pid_brake_floor(-1.0, 5.0 - 1e-9) - (-1.6)) < 1e-6

  def test_overshoot_is_clamped_and_flagged(self):
    out, at_floor = bd.damp_pid_output(-2.5, -1.0, 3.0)
    assert at_floor and abs(out - (-1.4)) < 1e-9

  def test_never_adds_braking_or_touches_normal_output(self):
    for v in (0.5, 2.0, 3.5, 4.9, 8.0):
      for a in (-3.0, -1.0, -0.2, 0.5):
        for o in (-3.5, -1.0, 0.0, 1.0):
          out, _ = bd.damp_pid_output(o, a, v)
          assert out >= o
    out, flagged = bd.damp_pid_output(-1.0, -1.0, 3.0)
    assert out == -1.0 and not flagged


class TestRegenHold:
  def call(self, a, lim=-0.9, v=10.0, lead=False, stopping=False):
    return bd.regen_hold_accel(a, lim, v, lead, stopping)

  def test_inside_regen_range_unchanged(self):
    assert self.call(-0.5) == -0.5

  def test_small_excess_held_at_regen_limit(self):
    assert self.call(-1.1) == -0.9
    assert self.call(-1.2) == -0.9

  def test_continuous_and_bounded_shortfall(self):
    prev = None
    for i in range(0, 400):
      a = -0.9 - i * 0.01
      out = self.call(a)
      assert out >= a - 1e-9
      assert out - a <= 0.3 + 1e-9
      if prev is not None:
        assert abs(out - prev) < 0.03
      prev = out

  def test_large_decel_passes_through(self):
    assert abs(self.call(-2.5) - (-2.5)) < 1e-9

  def test_disabled_with_lead_stopping_or_slow(self):
    assert self.call(-1.1, lead=True) == -1.1
    assert self.call(-1.1, stopping=True) == -1.1
    assert self.call(-1.1, v=3.0) == -1.1


class TestKiScale:
  def test_unchanged_unless_adding_brake(self):
    assert bd.brake_ki_scale(3.0, 0.5, -0.2) == 1.0   # accelerating plan
    assert bd.brake_ki_scale(3.0, -1.0, 0.2) == 1.0   # integral releasing brake
    assert bd.brake_ki_scale(13.0, -1.0, -0.2) == 1.0 # fast

  def test_reduced_when_adding_brake_at_low_speed(self):
    assert abs(bd.brake_ki_scale(5.0, -1.0, -0.2) - 0.5) < 1e-9
    assert 0.5 < bd.brake_ki_scale(8.0, -1.0, -0.2) < 1.0
