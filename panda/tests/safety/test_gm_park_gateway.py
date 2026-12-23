#!/usr/bin/env python3
"""
Tests for the GM_PARK_GATEWAY test build. Skipped unless libpanda is built with -DGM_PARK_GATEWAY.

The Car class models all three buses on a 5ms clock and records every 0x337 frame the EPS would receive,
so the tests check what comes out of the gateway and not only what the hooks return.
"""
import ctypes
import os
import random
import unittest

from panda import ALTERNATIVE_EXPERIENCE
from panda.tests.libpanda import libpanda_py
from panda.tests.safety.gm_park_frames import START_FRAMES, park_frame, parse_park_frame

SAFETY_GM_PARK_GATEWAY = 99
TRUNK, MAIN, MODULE = 0, 1, 2
READY, ACTIVE, REFUSED = 1, 2, 0
UNPRESS, RES, SET, CANCEL = 1, 2, 3, 6
GEARS = {"P": 1, "R": 2, "N": 3, "D": 4, "L": 6}
STEP = 5_000

# look for the symbol only. this file gets imported in the middle of other tests, so it can't touch the safety mode
SUPPORTED = hasattr(ctypes.CDLL(libpanda_py.libpanda_fn), "gm_park_gateway_hooks")


def pkt(addr, bus, dat):
  return libpanda_py.make_CANPacket(addr, bus, bytes(dat))


class Car:
  def __init__(self, t0=0):
    self.s = libpanda_py.libpanda
    self.t = t0
    self.s.set_timer(self.t)
    self.s.set_safety_hooks(SAFETY_GM_PARK_GATEWAY, 0)
    self.s.init_tests()
    self.n = 0
    self.angle = 0
    self.wheels = [0, 0, 0, 0]
    self.gear, self.manual = "D", False
    self.torque = 0
    self.lka_status = 0
    self.brake = self.gas = self.regen = False
    self.lka = False
    self.button = UNPRESS
    self.eps = READY
    self.mute: set[str] = set()
    # factory module
    self.counter = 0
    self.factory_request = False
    self.module_on = True
    # host
    self.want = False
    self.target = None       # None: follow the wheel
    self.frames = 0
    self.sent_last_slot = False
    self.host_tx = None      # result of the last host frame
    # everything the EPS gets: (time, data, from host)
    self.eps_rx: list[tuple[int, bytes, bool]] = []

  def rx(self, addr, bus, dat):
    fwd = self.s.safety_fwd_hook(bus, addr)
    self.s.safety_rx_hook(pkt(addr, bus, dat))
    return fwd

  def speed(self, raw):
    self.wheels = [raw] * 4

  def press(self, b):
    self.button = b
    self.send_buttons()
    self.button = UNPRESS
    self.send_buttons()

  def send_buttons(self):
    self.rx(0x1E1, MAIN, [0, 0, 0, 0, 0, self.button << 4, 0])

  def send_angle(self):
    self.rx(0x1E5, MAIN, bytes([0]) + (int(self.angle) & 0xFFFF).to_bytes(2, "big") + bytes(5))

  def send_front(self):
    self.rx(0x348, MAIN, self.wheels[0].to_bytes(2, "big") + self.wheels[1].to_bytes(2, "big") + bytes(1))

  def send_rear(self):
    self.rx(0x34A, MAIN, self.wheels[2].to_bytes(2, "big") + self.wheels[3].to_bytes(2, "big") + bytes(1))

  def send_torque(self):
    tq = int(self.torque * 100) & 0x7FF
    self.rx(0x184, MAIN, [self.lka_status << 3, 0, 0, 0, 0, 0, tq >> 8, tq & 0xFF])

  def send_brake(self):
    self.rx(0xBE, MAIN, [0, 8 if self.brake else 7, 0, 0, 0, 0])

  def send_gas(self):
    self.rx(0x1C4, MAIN, [0, 0, 0, 0, 0, int(self.gas), 0, 0])

  def send_regen(self):
    self.rx(0xBD, MAIN, [0x20 if self.regen else 0, 0, 0, 0, 0, 0, 0])

  def send_gear(self):
    self.rx(0x1F5, MAIN, [0, 0, 0, GEARS[self.gear], 0, 0x2 if self.manual else 0, 0, 0])

  def send_lka(self):
    self.rx(0x180, MAIN, [0x8 if self.lka else 0, 0, 0, 0])

  def send_eps(self):
    self.rx(0x335, TRUNK, [self.eps, 0, 0, 0])

  def factory(self):
    dat = park_frame(int(self.angle), self.counter, self.factory_request, False)
    fwd = self.rx(0x337, MODULE, dat)
    if fwd == TRUNK:
      self.eps_rx.append((self.t, dat, False))
    self.counter = (self.counter + 1) % 4
    return fwd

  def host(self, angle=None, marker=None, counter=None, mangle=None, addr=0x337, bus=TRUNK, extra=b"", request=True):
    """answer the last factory frame"""
    a = int(self.angle if angle is None else angle)
    c = (self.counter - 1) % 4 if counter is None else counter
    if marker is None:
      marker = request and self.frames < START_FRAMES
    dat = bytearray(park_frame(a, c, request, marker))
    if mangle is not None:
      mangle(dat)
    ok = bool(self.s.safety_tx_hook(pkt(addr, bus, bytes(dat) + extra)))
    if ok:
      self.eps_rx.append((self.t, bytes(dat), True))
      self.frames += 1
    self.host_tx = ok
    return ok

  def tick(self, dt=STEP):
    self.t = (self.t + dt) % (1 << 32)
    self.s.set_timer(self.t)
    n, self.n = self.n, self.n + 1
    for name, every, fn in (("angle", 2, self.send_angle), ("brake", 2, self.send_brake), ("eps", 4, self.send_eps), ("gear", 4, self.send_gear),
                            ("buttons", 6, self.send_buttons), ("gas", 5, self.send_gas), ("regen", 20, self.send_regen), ("lka", 4, self.send_lka),
                            ("front", 10, self.send_front), ("rear", 10, self.send_rear), ("torque", 20, self.send_torque)):
      if n % every == 0 and name not in self.mute:
        fn()
    if n % 4 == 1 and self.module_on:
      self.factory()
    if n % 4 == 2 and self.want:
      if not self.host(self.target):
        self.frames = 0

  def run(self, ms):
    for _ in range(ms * 1000 // STEP):
      self.tick()

  def slot(self, **kw):
    """run up to the point where the host would answer, then answer by hand"""
    self.want = False
    while self.n % 4 != 2:
      self.tick()
    self.tick()
    return self.host(**kw)

  def engage(self):
    self.press(CANCEL)
    self.press(RES)

  def start(self):
    self.run(1100)
    self.engage()
    self.want = True
    self.run(1040)
    self.eps = ACTIVE
    self.run(60)
    return self.host_tx

  def out(self, since=0):
    return [x for x in self.eps_rx if x[0] >= since]


@unittest.skipUnless(SUPPORTED, "libpanda not built with GM_PARK_GATEWAY")
class GmParkGatewayTest(unittest.TestCase):
  def car(self, started=True, **kw):
    c = Car(**kw)
    if started:
      self.assertTrue(c.start())
    return c

  def check_stream(self, c, max_lost=1):
    """what the EPS sees: the counter never repeats, and skips only when a factory frame was held back and not answered"""
    fr = c.eps_rx
    lost = 0
    for (t0, a, h0), (t1, b, h1) in zip(fr, fr[1:], strict=False):
      step = (parse_park_frame(b)[1] - parse_park_frame(a)[1]) % 4
      self.assertIn(step, (1, 2), (t0, t1, h0, h1))
      self.assertGreaterEqual((t1 - t0) % (1 << 32), 10_000)
      self.assertLessEqual((t1 - t0) % (1 << 32), 45_000)
      if step == 2:
        self.assertFalse(h1)
        lost += 1
    self.assertLessEqual(lost, max_lost)

  def assert_released(self, c, needs_reengage=True):
    """factory frames are back, and a new session needs the driver to engage again"""
    c.want = True
    t = c.t
    c.run(200)
    self.assertTrue(all(not h for _, _, h in c.out(t + 40_000)))
    self.assertGreaterEqual(len(c.out(t)), 8)
    self.check_stream(c)
    self.assertFalse(c.host_tx)

  def assert_can_restart(self, c, ok=True):
    c.want = False
    c.eps, c.torque, c.lka_status, c.brake, c.gas, c.regen, c.lka, c.gear, c.manual = READY, 0, 0, False, False, False, False, "D", False
    c.speed(0)
    c.mute.clear()
    c.factory_request = False
    c.run(500)
    c.engage()
    c.want = True
    c.frames = 0
    c.run(100)
    self.assertEqual(ok, bool(c.host_tx))

  # *** pass-through ***

  def test_passthrough(self):
    c = self.car(started=False)
    c.run(3000)
    self.assertEqual(150, len(c.eps_rx))
    self.check_stream(c, 0)
    for addr in range(0x800):
      self.assertEqual(MODULE, c.s.safety_fwd_hook(TRUNK, addr))
      self.assertEqual(TRUNK, c.s.safety_fwd_hook(MODULE, addr))
      self.assertEqual(-1, c.s.safety_fwd_hook(MAIN, addr))
      self.assertFalse(c.s.get_relay_malfunction())

  def test_only_one_message_is_held_back(self):
    c = self.car()
    held = [a for a in range(0x800) if c.s.safety_fwd_hook(MODULE, a) == -1]
    self.assertEqual([0x337], held)
    for addr in range(0x800):
      self.assertEqual(MODULE, c.s.safety_fwd_hook(TRUNK, addr))
      self.assertEqual(-1, c.s.safety_fwd_hook(MAIN, addr))

  def test_sends_nothing_else(self):
    c = self.car()
    c.want = False
    while c.n % 4 != 2:
      c.tick()
    c.tick()
    for bus in (0, 1, 2):
      for addr in range(0x800):
        if (addr, bus) != (0x337, 0):
          self.assertFalse(c.s.safety_tx_hook(pkt(addr, bus, bytes(7))))

  def test_whitelist_and_hook_both_block_wrong_bus_and_length(self):
    for kw in ({"bus": MAIN}, {"bus": MODULE}, {"extra": b"\x00"}, {"addr": 0x338}):
      with self.subTest(kw=kw):
        c = self.car()
        self.assertFalse(c.slot(**kw))
        self.assertEqual(TRUNK, c.s.safety_fwd_hook(MODULE, 0x337))
        self.assert_released(c)

  # *** a whole session ***

  def test_session(self):
    c = self.car(started=False)
    c.run(1100)
    c.engage()
    c.want = True
    t = c.t
    c.run(1040)
    c.eps = ACTIVE
    c.run(100)
    host = [d for _, d, h in c.out(t) if h]
    self.assertEqual([True] * START_FRAMES + [False] * (len(host) - START_FRAMES), [parse_park_frame(d)[3] for d in host])
    c.target = 0
    for i in range(1, 60):
      c.target = i * 16
      c.angle = max(0, i * 16 - 100)
      c.run(20)
      self.assertTrue(c.host_tx, i)
    c.want = False
    c.run(500)
    self.check_stream(c, 1)
    # factory frames before, requests during, factory frames after
    src = [h for _, _, h in c.eps_rx]
    self.assertEqual(1, sum(b and not a for a, b in zip(src, src[1:], strict=False)))
    self.assertEqual(1, sum(a and not b for a, b in zip(src, src[1:], strict=False)))

  def test_first_request_is_not_sent(self):
    c = self.car(started=False)
    c.run(1100)
    c.engage()
    self.assertEqual(TRUNK, c.s.safety_fwd_hook(MODULE, 0x337))
    self.assertFalse(c.slot())
    self.assertEqual(-1, c.s.safety_fwd_hook(MODULE, 0x337))
    self.assertTrue(c.slot())
    self.check_stream(c, 0)

  def test_first_request_not_followed_up(self):
    c = self.car(started=False)
    c.run(1100)
    c.engage()
    self.assertFalse(c.slot())
    c.run(200)
    self.check_stream(c, 1)
    self.assertFalse(c.eps_rx[-1][2])

  def test_host_dies(self):
    c = self.car()
    c.want = False
    t = c.t
    c.run(300)
    self.check_stream(c, 1)
    self.assertFalse(any(h for _, _, h in c.out(t + 1)))
    self.assert_released(c)

  def test_module_dies(self):
    c = self.car()
    c.module_on = False
    t = c.t
    c.run(300)
    self.assertFalse(any(h for _, _, h in c.out(t + 20_000)))
    c.module_on = True
    c.counter = 0
    c.eps_rx.clear()
    self.assert_released(c)

  # *** slots ***

  def test_one_answer_per_slot(self):
    c = self.car()
    self.assertTrue(c.slot())
    self.assertFalse(c.host())
    self.assert_released(c)

  def test_counter_must_match(self):
    for d in (1, 2, 3):
      c = self.car()
      self.assertTrue(c.slot())
      self.assertFalse(c.slot(counter=(c.counter + d) % 4))
      self.assert_released(c)

  def slot_after(self, us):
    c = self.car()
    c.want = False
    while c.n % 4 != 1:
      c.tick()
    c.tick()  # factory frame
    c.t += us
    c.s.set_timer(c.t)
    c.send_angle()
    c.send_brake()
    return c.host()

  def test_slot_time(self):
    self.assertTrue(self.slot_after(0))
    self.assertTrue(self.slot_after(15_000))
    self.assertFalse(self.slot_after(15_001))

  def factory_gap(self, us):
    c = self.car()
    self.assertTrue(c.slot())
    last = c.t - STEP
    c.t = last + us
    c.s.set_timer(c.t)
    c.send_all = [f() for f in (c.send_angle, c.send_brake, c.send_eps, c.send_gear, c.send_front, c.send_rear, c.send_torque)]
    c.factory()
    return c.host()

  def test_factory_gap(self):
    self.assertTrue(self.factory_gap(60_000))
    self.assertFalse(self.factory_gap(60_001))

  def test_listen_time(self):
    for us, ok in ((999_999, False), (1_000_000, True)):
      c = self.car(started=False)
      c.want = False
      while not c.eps_rx:
        c.tick()
      first = c.t
      c.run(960)
      c.engage()
      while (c.t - first) < 980_000:
        c.tick()
      # a factory frame just before the limit, then the first request at the limit
      while c.n % 4 != 2:
        c.tick()
      c.t = first + us
      c.s.set_timer(c.t)
      for f in (c.send_angle, c.send_brake, c.send_eps, c.send_gear, c.send_front, c.send_rear, c.send_torque):
        f()
      c.counter = (c.counter - 1) % 4
      c.factory()
      c.host()
      self.assertEqual(-1 if ok else TRUNK, c.s.safety_fwd_hook(MODULE, 0x337), us)

  # *** format ***

  def test_format(self):
    self.assertTrue(self.car().slot())
    for i in range(7 * 8):
      with self.subTest(bit=i):
        c = self.car()

        def flip(dat, i=i):
          dat[i // 8] ^= 1 << (i % 8)
        self.assertFalse(c.slot(mangle=flip))

  def test_idle_is_never_sent(self):
    c = self.car(started=False)
    c.run(1100)
    c.engage()
    self.assertFalse(c.slot(request=False))
    self.assertFalse(c.slot(request=False))
    self.assertFalse(any(h for _, _, h in c.eps_rx))
    c = self.car()
    self.assertFalse(c.slot(request=False))
    self.assert_released(c)

  def test_start_marker(self):
    for frame in range(START_FRAMES + 3):
      with self.subTest(frame=frame):
        c = self.car(started=False)
        c.run(1100)
        c.engage()
        c.slot()
        for _ in range(frame):
          self.assertTrue(c.slot())
        self.assertFalse(c.slot(marker=frame >= START_FRAMES))
    c = self.car(started=False)
    c.run(1100)
    c.engage()
    c.slot(marker=False)
    self.assertEqual(TRUNK, c.s.safety_fwd_hook(MODULE, 0x337))

  # *** angle limits ***

  def moving(self, angle):
    c = self.car()
    sign = 1 if angle >= 0 else -1
    a = 0
    while a != angle:
      a += sign * min(8, abs(angle - a))
      c.angle = a
      self.assertTrue(c.slot(angle=a), a)
    for _ in range(20):
      self.assertTrue(c.slot(angle=a))
    return c

  def test_max_angle(self):
    for sign in (1, -1):
      self.assertTrue(self.moving(sign * 1440).slot(angle=sign * 1440))
      self.assertFalse(self.moving(sign * 1440).slot(angle=sign * 1441))

  def test_frame_delta(self):
    for sign in (1, -1):
      for base in (0, 300):
        self.assertTrue(self.moving(base).slot(angle=base + sign * 16))
        self.assertFalse(self.moving(base).slot(angle=base + sign * 17))

  def test_realtime_delta(self):
    """answers can come faster than 50Hz if the factory frames do, but the angle can't move faster than 216 per 250ms"""
    for sign in (1, -1):
      c = self.car(started=False)
      c.run(1100)
      c.engage()
      c.slot()
      self.assertTrue(c.slot())  # the window starts here
      c.eps = ACTIVE
      c.send_eps()
      c.module_on = False
      moved = []
      a = 0
      for _ in range(60):
        c.tick(2_500)
        c.send_angle()
        c.send_brake()
        c.factory()
        a += sign * 16
        c.angle = a
        c.send_angle()
        if not c.host(angle=a):
          break
        moved.append(a)
      self.assertEqual(216 // 16, len(moved))

  def test_realtime_delta_exact(self):
    """the window starts with the first request, and starts over 250ms later"""
    for us, moved, ok in ((249_999, 216, True), (249_999, 217, False), (250_000, 216, True), (250_001, 216, True)):
      for sign in (1, -1):
        with self.subTest(us=us, moved=moved, sign=sign):
          c = self.car(started=False)
          c.run(1100)
          c.engage()
          c.slot()
          self.assertTrue(c.slot())
          t = c.t
          c.eps = ACTIVE
          c.send_eps()
          c.module_on = False

          def step(a, at, c=c):
            c.t = at
            c.s.set_timer(c.t)
            for n in ("angle", "front", "rear", "gear", "torque", "eps", "brake"):
              getattr(c, "send_" + n)()
            c.factory()
            c.angle = a
            c.send_angle()
            return c.host(angle=a)

          # 208 counts early on, 8 or 9 more right at the end of the window
          for i in range(1, 27):
            self.assertTrue(step(sign * i * 8, t + i * 9_000))
          self.assertEqual(ok, step(sign * moved, t + us))
          if ok:
            # only a frame at or after 250ms starts a new window
            new = step(sign * (moved + 8), t + us + 1)
            self.assertEqual(us >= 250_000, new)

  def test_realtime_delta_window_moves(self):
    c = self.car()
    a = 0
    for _ in range(80):
      a += 16
      c.angle = a
      self.assertTrue(c.slot(angle=a), a)

  def test_hold_until_accepted(self):
    for sign in (1, -1):
      for off, ok in ((16, True), (17, False)):
        c = self.car(started=False)
        c.run(1100)
        c.engage()
        c.slot(angle=sign * off)
        self.assertEqual(-1 if ok else TRUNK, c.s.safety_fwd_hook(MODULE, 0x337))
        c = self.car(started=False)
        c.run(1100)
        c.engage()
        c.slot()
        self.assertTrue(c.slot(angle=sign * 8))
        self.assertTrue(c.slot(angle=sign * 16))
        self.assertEqual(ok, c.slot(angle=sign * off))

  def test_max_error(self):
    for sign in (1, -1):
      for err, ok in ((320, True), (321, False)):
        c = self.car()
        a = 0
        while abs(a) < err:
          a += sign * min(8, err - abs(a))
          last = c.slot(angle=a)
        self.assertEqual(ok, last)

  # *** starting ***

  def test_start_needs(self):
    def eps(c): c.eps = REFUSED
    def active(c): c.eps = ACTIVE
    def torque(c): c.torque = 2.5
    def gear(c): c.gear = "R"
    def fast(c): c.speed(285)
    def lka(c): c.lka = True
    for f in (eps, active, torque, gear, fast, lka):
      with self.subTest(f=f.__name__):
        c = self.car(started=False)
        c.run(1100)
        c.engage()
        f(c)
        c.run(100)
        if f is torque:  # one sample over the limit is enough to block the start
          c = self.car(started=False)
          c.run(1100)
          c.engage()
          c.torque = 2.5
          c.send_torque()
          c.mute.add("torque")
        c.slot()
        self.assertEqual(TRUNK, c.s.safety_fwd_hook(MODULE, 0x337))
        self.assertFalse(c.slot())
        self.assertFalse(any(h for _, _, h in c.eps_rx))

  def test_needs_driver_to_engage(self):
    for buttons in ((), (CANCEL,), (UNPRESS,)):
      c = self.car(started=False)
      c.run(1100)
      for b in buttons:
        c.press(b)
      c.want = True
      c.run(200)
      self.assertFalse(any(h for _, _, h in c.eps_rx))
    for b in (RES, SET):
      c = self.car(started=False)
      c.run(1100)
      c.press(b)
      c.want = True
      c.run(200)
      self.assertTrue(c.host_tx)

  # *** stopping ***

  def test_stops(self):
    def brake(c): c.brake = True
    def gas(c): c.gas = True
    def regen(c): c.regen = True
    def cancel(c): c.press(CANCEL)
    def grab(c): c.torque = 2.5
    def grab_other_way(c): c.torque = -2.5
    def eps_lets_go(c): c.eps = READY
    def eps_off(c): c.eps = REFUSED
    def reverse(c): c.gear = "R"
    def low(c): c.gear = "L"
    def neutral(c): c.gear = "N"
    def park(c): c.gear = "P"
    def manual(c): c.manual = True
    def fast(c): c.speed(285)
    def front_fast(c): c.wheels = [285, 285, 280, 280]
    def rear_fast(c): c.wheels = [280, 280, 280, 285]
    def locked_front(c): c.wheels = [0, 100, 100, 100]
    def locked_rear(c): c.wheels = [100, 100, 100, 0]
    def spin(c): c.wheels = [153, 100, 100, 100]
    def lka(c): c.lka = True
    for f in (brake, gas, regen, cancel, grab, grab_other_way, eps_lets_go, eps_off, reverse, low, neutral, park, manual,
              fast, front_fast, rear_fast, locked_front, locked_rear, spin, lka):
      with self.subTest(f=f.__name__):
        c = self.car()
        f(c)
        t = c.t
        c.run(260)
        # stopped within two driver torque samples and one slot, whatever the reason
        self.assertFalse(any(h for _, _, h in c.out(t + 225_000)))
        self.assert_released(c)
        self.assert_can_restart(c)

  def test_brake_releases_at_once(self):
    c = self.car()
    self.assertTrue(c.slot())
    self.assertEqual(-1, c.s.safety_fwd_hook(MODULE, 0x337))
    c.brake = True
    c.send_brake()
    self.assertEqual(TRUNK, c.s.safety_fwd_hook(MODULE, 0x337))
    self.assertFalse(c.host())

  def test_limits_just_inside(self):
    c = self.car()
    c.speed(284)
    c.run(200)
    self.assertTrue(c.host_tx)
    c.wheels = [152, 100, 100, 100]
    c.run(200)
    self.assertTrue(c.host_tx)
    c.torque = 2.49
    c.run(400)
    self.assertTrue(c.host_tx)

  def test_grab_takes_two_samples(self):
    for torque in (2.5, -2.5, 2.6, -2.6, 5, -5, 10, -10):
      c = self.car()
      c.mute.add("torque")
      c.torque = torque
      c.send_torque()
      self.assertTrue(c.slot())
      self.assertEqual(-1, c.s.safety_fwd_hook(MODULE, 0x337))
      c.send_torque()
      self.assertEqual(TRUNK, c.s.safety_fwd_hook(MODULE, 0x337))
      self.assertFalse(c.host())

  def test_braking_while_rolling_blocks_engaging(self):
    for wheels, allowed in (([0, 0, 0, 0], True), ([10, 10, 10, 10], True), ([11, 11, 0, 0], False), ([0, 0, 11, 11], False)):
      c = self.car(started=False)
      c.wheels = wheels
      c.brake = True
      c.run(1100)
      c.press(RES)
      c.run(50)
      self.assertEqual(allowed, bool(c.s.get_controls_allowed()))
      c.want = True
      c.run(100)
      self.assertFalse(any(h for _, _, h in c.eps_rx))

  def test_torque_spikes(self):
    """single spikes, or spikes in opposite directions, are not a hand on the wheel"""
    c = self.car()
    for i in range(12):
      c.torque = (3, 0, 3, -3)[i % 4]
      c.run(100)
      self.assertTrue(c.host_tx)

  def test_new_session_needs_reengage(self):
    c = self.car()
    c.torque = 3
    c.run(300)
    c.torque = 0
    c.eps = READY
    c.want = True
    c.frames = 0
    c.run(1000)
    self.assertFalse(c.host_tx)
    self.assertTrue(c.s.get_controls_allowed())
    self.assert_can_restart(c)

  def test_stale_messages(self):
    for name, limit in (("angle", 40), ("front", 150), ("rear", 150), ("gear", 80), ("torque", 150), ("eps", 60), ("brake", 50)):
      with self.subTest(name=name):
        c = self.car()
        getattr(c, "send_" + name)()
        t = c.t
        c.mute.add(name)
        ok = True
        while ok:
          c.tick()
          ok = c.host_tx
        self.assertGreater(c.t - t, limit * 1000)
        self.assertLessEqual(c.t - t, limit * 1000 + 25_000)
        self.assert_released(c)

  def test_stale_messages_exact(self):
    for name, limit in (("angle", 40), ("front", 150), ("rear", 150), ("gear", 80), ("torque", 150), ("eps", 60), ("brake", 50)):
      for us, ok in ((0, True), (1, False)):
        with self.subTest(name=name, us=us):
          c = self.car()
          self.assertTrue(c.slot())
          getattr(c, "send_" + name)()
          c.mute.add(name)
          t = c.t + limit * 1000 + us
          # keep the session alive with answered slots, and land exactly on the limit
          while t - c.t > 30_000:
            self.assertTrue(c.slot())
          c.t = t
          c.s.set_timer(c.t)
          for n in ("angle", "front", "rear", "gear", "torque", "eps", "brake"):
            if n != name:
              getattr(c, "send_" + n)()
          c.factory()
          self.assertEqual(ok, c.host())

  def test_lka_quiet_time(self):
    for us, ok in ((200_000, False), (200_001, True)):
      c = self.car(started=False)
      c.run(1100)
      c.lka = True
      c.send_lka()
      c.lka = False
      c.mute.add("lka")
      c.engage()
      t = c.t + us
      c.run(180)
      c.t = t
      c.s.set_timer(c.t)
      for n in ("angle", "front", "rear", "gear", "torque", "eps", "brake"):
        getattr(c, "send_" + n)()
      c.factory()
      c.host()
      self.assertEqual(-1 if ok else TRUNK, c.s.safety_fwd_hook(MODULE, 0x337))

  def test_missing_messages_drop_controls(self):
    for name in ("angle", "front", "rear", "torque", "eps", "brake", "buttons", "gear"):
      with self.subTest(name=name):
        c = self.car()
        self.assertTrue(c.s.get_controls_allowed())
        c.s.safety_tick_current_safety_config()
        self.assertTrue(c.s.get_controls_allowed())
        c.mute.add(name)
        c.run(1100)
        c.s.safety_tick_current_safety_config()
        self.assertFalse(c.s.get_controls_allowed())
    c = self.car()
    c.module_on = False
    c.run(1100)
    c.s.safety_tick_current_safety_config()
    self.assertFalse(c.s.get_controls_allowed())

  # *** locked until the mode is set again ***

  def test_locks(self):
    def refused(c): c.eps = REFUSED
    def lka_fault(c): c.lka_status = 3
    def factory_starts(c): c.factory_request = True
    def angle_jump(c): c.angle += 321
    def angle_jump_other_way(c): c.angle -= 321
    for f in (refused, lka_fault, factory_starts, angle_jump, angle_jump_other_way):
      with self.subTest(f=f.__name__):
        c = self.car(started=False)
        c.run(1100)
        c.engage()
        c.want = True
        c.run(200)
        self.assertTrue(c.host_tx)
        c.mute.add("angle")
        c.mute.discard("angle")
        f(c)
        c.run(200)
        self.assert_released(c)
        self.assert_can_restart(c, ok=False)
        self.assertTrue(self.car().slot())

  def test_angle_jump_limit(self):
    c = self.car()
    c.target = 0
    c.angle = 320
    c.run(60)
    self.assertTrue(c.host_tx)

  def test_factory_request_goes_through(self):
    """the driver starts the factory parking feature: it takes over, whether we were steering or not"""
    for steering in (False, True):
      c = self.car(started=steering)
      if not steering:
        c.run(1100)
        c.want = True
      c.factory_request = True
      t = c.t
      c.run(400)
      out = c.out(t + 45_000)
      self.assertGreaterEqual(len(out), 17)
      self.assertTrue(all(parse_park_frame(d)[2] and not h for _, d, h in out))
      self.check_stream(c)

  def test_accept_timeout(self):
    for us, ok in ((1_500_000, True), (1_500_001, False)):
      c = self.car(started=False)
      c.run(1100)
      c.engage()
      c.slot()
      self.assertTrue(c.slot())
      t = c.t
      while c.t + 40_000 < t + us:
        self.assertTrue(c.slot())
      c.t = t + us
      c.s.set_timer(c.t)
      for n in ("angle", "front", "rear", "gear", "torque", "eps", "brake"):
        getattr(c, "send_" + n)()
      c.factory()
      self.assertEqual(ok, c.host())
      if not ok:
        self.assertEqual(TRUNK, c.s.safety_fwd_hook(MODULE, 0x337))
        self.assert_can_restart(c, ok=False)

  # *** the box did not disconnect the module ***

  def test_not_disconnected(self):
    for addr, bus, n in ((0x337, TRUNK, 7), (0x1E5, MODULE, 8), (0x335, MODULE, 4), (0x348, MODULE, 6), (0x34A, MODULE, 6)):
      with self.subTest(addr=hex(addr)):
        c = self.car()
        c.rx(addr, bus, bytes(n))
        self.assertTrue(c.s.get_relay_malfunction())
        for b in (TRUNK, MAIN, MODULE):
          for a in range(0x800):
            self.assertEqual(-1, c.s.safety_fwd_hook(b, a))
        self.assertFalse(c.slot())
    # without a malfunction flag these still lock
    c = self.car()
    c.rx(0x1E5, MODULE, bytes(8))
    c.s.set_relay_malfunction(False)
    self.assert_can_restart(c, ok=False)
    c = self.car()
    c.rx(0x337, TRUNK, bytes(7))
    c.s.set_relay_malfunction(False)
    self.assert_can_restart(c, ok=False)

  def test_same_ids_are_fine_on_the_right_bus(self):
    c = self.car()
    for addr in (0x1E5, 0x348, 0x34A, 0x184, 0x180, 0xBE, 0x1E1, 0x1F5):
      c.rx(addr, TRUNK, bytes([0xFF] * 6))
    c.run(100)
    self.assertTrue(c.host_tx)
    self.assertFalse(c.s.get_relay_malfunction())

  # *** other ***

  def test_releases_at_once(self):
    """the next factory frame goes through right after these, without waiting for the host"""
    def lka(c):
      c.lka = True
      c.send_lka()

    def lka_fault(c):
      c.lka_status = 3
      c.send_torque()

    def angle_jump(c):
      c.angle += 400
      c.send_angle()

    def eps_lets_go(c):
      c.eps = READY
      c.send_eps()

    def cancel(c):
      c.press(CANCEL)
    for f in (lka, lka_fault, angle_jump, eps_lets_go, cancel):
      with self.subTest(f=f.__name__):
        c = self.car()
        self.assertTrue(c.slot())
        self.assertEqual(-1, c.s.safety_fwd_hook(MODULE, 0x337))
        f(c)
        self.assertEqual(TRUNK, c.s.safety_fwd_hook(MODULE, 0x337))

  def test_start_with_the_wheel_turned(self):
    for angle in (1400, -1400, 500):
      c = self.car(started=False)
      c.angle = angle
      self.assertTrue(c.start())
      self.assertTrue(c.slot())
      self.check_stream(c, 0)

  def test_only_drive(self):
    for raw in range(16):
      c = self.car()
      c.rx(0x1F5, MAIN, [0, 0, 0, raw, 0, 0, 0, 0])
      c.mute.add("gear")
      self.assertEqual(raw == 4, c.slot(), raw)

  def test_realtime_delta_every_window(self):
    """the limit still holds long after the first window"""
    for sign in (1, -1):
      c = self.car()
      for _ in range(100):
        self.assertTrue(c.slot())
      c.module_on = False
      a = 0
      n = 0
      ts = []
      for _ in range(90):
        c.tick(2_500)
        c.send_angle()
        c.send_brake()
        c.factory()
        a += sign * 16
        c.angle = a
        c.send_angle()
        if not c.host(angle=a):
          break
        n += 1
        ts.append(c.t)
      # at worst the burst lands across two windows
      self.assertGreaterEqual(n, 13)
      self.assertLessEqual(n, 27)

  def test_always_on_lateral_changes_nothing(self):
    c = self.car(started=False)
    c.s.set_alternative_experience(ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)
    c.run(1100)
    c.want = True
    c.run(300)
    self.assertFalse(any(h for _, _, h in c.eps_rx))
    c.s.set_alternative_experience(0)

  def test_timer_wrap(self):
    c = Car(t0=(1 << 32) - 1_500_000)
    self.assertTrue(c.start())
    c.run(1000)
    self.assertTrue(c.host_tx)

  def test_mode_reset(self):
    self.car()
    c = self.car(started=False)
    self.assertEqual(TRUNK, c.s.safety_fwd_hook(MODULE, 0x337))
    self.assertFalse(c.slot())

  def test_fuzz(self):
    """random driver, car and host behavior. whatever the EPS gets has to respect every limit"""
    rng = random.Random(337)
    sent = bad = 0
    for _ in range(int(os.environ.get("FUZZ", "800"))):
      c = Car(t0=rng.randrange(1 << 32))
      c.start()
      hist: list[tuple[int, int]] = []
      last = 0
      for _ in range(300):
        r = rng.random
        if r() < .02: c.speed(rng.choice((0, 100, 284, 285, 2000)))
        if r() < .01: c.wheels = [rng.choice((0, 50, 100, 280)) for _ in range(4)]
        if r() < .01: c.gear = rng.choice(list(GEARS))
        if r() < .01: c.brake = not c.brake
        if r() < .01: c.gas = not c.gas
        if r() < .01: c.lka = not c.lka
        if r() < .01: c.eps = rng.choice((0, 1, 2, 2, 2))
        if r() < .02: c.torque = rng.choice((0, 1, 2.6, -4))
        if r() < .02: c.press(rng.choice((CANCEL, RES, SET)))
        if r() < .002: c.factory_request = not c.factory_request
        if r() < .01: c.module_on = not c.module_on
        k = len(c.eps_rx)
        c.tick(rng.choice((3_000, 5_000, 5_000, 5_000, 7_000)))
        if (c.n % 4 == 2 and r() < .98) or r() < .01:
          a = max(-0x8000, min(0x7FFF, last + rng.choice((0, 8, 16, -16, 12, -12, 0, 8, -8, 17, -40, 400, -3000)[:9 if r() < .9 else 13])))
          c.angle += max(-60, min(60, a - c.angle)) if r() < .9 else rng.randint(-200, 200)
          ok = c.host(angle=a, counter=None if r() < .95 else rng.randrange(4))
          if ok:
            last = a
            sent += 1
            self.assertTrue(c.s.get_controls_allowed())
            self.assertFalse(c.s.get_brake_pressed_prev())
            self.assertLessEqual(abs(a), 1440)
            self.assertFalse(c.s.get_relay_malfunction())
            hist = [h for h in hist if (c.t - h[0]) % (1 << 32) <= 250_000]
            if hist:
              self.assertLessEqual(abs(a - hist[-1][1]), 16)
              self.assertLessEqual(max(abs(a - h[1]) for h in hist) / 16, 27)
            hist.append((c.t, a))
          else:
            hist.clear()
            c.frames = 0
            last = int(c.angle)
            bad += 1
        if len(c.eps_rx) > k:
          # never two frames with the same counter in a row unless the module restarted
          x = [parse_park_frame(d)[1] for _, d, _ in c.eps_rx[-2:]]
          self.assertNotEqual(x[0], x[-1] if len(x) == 2 else -1)
        if r() < .05 and not c.brake:
          c.gear, c.torque, c.eps, c.lka, c.gas = "D", 0, READY, False, False
          c.speed(0)
          c.want = False
          c.run(250)
          c.engage()
          c.frames = 0
          c.want = True
          c.run(60)
          c.eps = rng.choice((READY, ACTIVE))
          c.want = False
          last = int(c.angle)
          hist.clear()
    self.assertGreater(sent, 400)
    self.assertGreater(bad, 300)


if __name__ == "__main__":
  unittest.main()
