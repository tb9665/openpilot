import importlib.util
import pathlib
import sys
import types

# standalone import: stopping_landing only needs interp
try:
  from openpilot.selfdrive.controls.lib.stopping_landing import stopping_accel, landing_decel_limit, LANDING_MIN_DECEL
except Exception:
  import numpy as np
  fake = types.ModuleType("openpilot.common.numpy_fast")
  fake.interp = lambda x, xp, fp: float(np.interp(x, xp, fp))
  for name in ("openpilot", "openpilot.common"):
    sys.modules.setdefault(name, types.ModuleType(name))
  sys.modules["openpilot.common.numpy_fast"] = fake
  spec = importlib.util.spec_from_file_location("stopping_landing", pathlib.Path(__file__).parents[1] / "stopping_landing.py")
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  stopping_accel, landing_decel_limit, LANDING_MIN_DECEL = mod.stopping_accel, mod.landing_decel_limit, mod.LANDING_MIN_DECEL

DT = 0.01


def run(v0, last, stop_accel=-0.9, rate=0.8, decel=0.9, secs=3.0):
  """Crude stop simulation: car decelerates at the commanded accel until standstill."""
  v, out, t, hist = v0, last, 0.0, []
  while t < secs and v > 0.0:
    out = stopping_accel(out, v, False, stop_accel, rate, DT)
    v = max(0.0, v + out * DT)
    hist.append((t, v, out))
    t += DT
  return hist


class TestStoppingLanding:
  def test_never_brakes_harder_than_before(self):
    # previous behavior: hold last output unless it is above stop_accel, then ramp down
    for last in (-0.2, -0.6, -0.9, -1.3, -2.0):
      for v in (0.05, 0.2, 0.4, 0.6, 0.9):
        new = stopping_accel(last, v, False, -0.9, 0.8, DT)
        old = last
        if old > -0.9:
          old = min(old, 0.0) - 0.8 * DT
        assert new >= old - 1e-9, (last, v, new, old)

  def test_standstill_unchanged(self):
    for last in (-0.2, -0.9, -1.3):
      new = stopping_accel(last, 0.0, True, -0.9, 0.8, DT)
      old = last
      if old > -0.9:
        old = min(old, 0.0) - 0.8 * DT
      assert new == old

  def test_floor_while_moving(self):
    out = -1.3
    for _ in range(2000):
      out = stopping_accel(out, 0.1, False, -0.9, 0.8, DT)
    assert out >= -LANDING_MIN_DECEL - 1e-6
    assert out <= -LANDING_MIN_DECEL + 0.05  # settles at the floor, never relaxes to zero

  def test_relax_is_rate_limited(self):
    out = -1.3
    nxt = stopping_accel(out, 0.1, False, -0.9, 0.8, DT)
    assert abs(nxt - out) <= 2.5 * DT + 1e-9

  def test_default_stop_accel_has_taper_only_near_standstill(self):
    assert landing_decel_limit(0.6, -1.9) == 1.9
    assert abs(landing_decel_limit(0.1, -1.9) - LANDING_MIN_DECEL) < 1e-9

  def test_stop_completes_and_end_decel_is_softer(self):
    hist = run(0.8, -1.3)
    assert hist[-1][1] == 0.0, "car must still come to a stop"
    assert hist[-1][0] < 1.5
    assert hist[-1][2] >= -LANDING_MIN_DECEL - 0.2  # last command well below the old ~-1.3


def test_pid_landing_only_reduces_braking_near_stop():
  from_mod = globals().get("pid_landing_accel")
  if from_mod is None:
    try:
      from openpilot.selfdrive.controls.lib.stopping_landing import pid_landing_accel as from_mod
    except Exception:
      import sys
      from_mod = sys.modules[stopping_accel.__module__].pid_landing_accel
  f = from_mod
  # not applicable: fast, standstill, accelerating plan
  assert f(-1.4, -1.4, 2.0, False, -1.0, -0.8, DT) == (-1.4, False)
  assert f(-1.4, -1.4, 0.5, True, -1.0, -0.8, DT) == (-1.4, False)
  assert f(-1.4, -1.4, 0.5, False, 0.2, -0.8, DT) == (-1.4, False)
  # gentle commands pass through
  assert f(-0.3, -0.3, 0.5, False, -0.5, -0.8, DT) == (-0.3, False)
  # hard command near stop is eased, never made harder, and eased gradually
  out, lim = f(-1.4, -1.4, 0.3, False, -1.0, -0.8, DT)
  assert lim and -1.4 < out <= -1.37
  out, lim = f(-1.4, -0.5, 0.3, False, -1.0, -0.8, DT)
  assert lim and out >= -0.8 - 1e-9 and out > -1.4


def test_pid_landing_simulated_stop_end_decel_is_soft():
  f = globals().get("pid_landing_accel") or __import__("sys").modules[stopping_accel.__module__].pid_landing_accel
  v, last, hist = 1.1, -1.4, []
  while v > 0.0 and len(hist) < 500:
    out, _ = f(-1.4, last, v, False, -1.0, -0.8, DT)
    v = max(0.0, v + out * DT)
    last = out
    hist.append(out)
  assert v == 0.0 and abs(hist[-1]) <= 0.8
