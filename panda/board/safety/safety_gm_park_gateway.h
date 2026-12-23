// TEST BUILD ONLY. PRIVATE GROUND ONLY. Not for road use.
//
// Safety mode for a second panda, wired between the Volt's parking module (K182) and the chassis bus.
// It is never installed on the panda that openpilot drives with.
//
//   bus 0: chassis bus (EPS, brakes)
//   bus 1: main powertrain bus. listen only, nothing is ever sent or forwarded here. angle, speed, gear, brake,
//          buttons and driver torque are read from here
//   bus 2: the parking module, on its own
//
// Normally every message is passed through in both directions, so the car behaves as if this panda was not there.
// The only message it can replace is the park-assist angle command (PACMParkAssitCmd, 0x337):
//   - a replacement has to answer a factory frame, once, within GM_GW_SLOT_TIME, and carry that frame's counter.
//     so the EPS never sees two frames in a slot, and the counter carries on when the factory frames resume
//   - the first request is not sent. it only asks for the next factory frame to be held back
//   - if a held back frame is not answered, the next factory frame goes through again
//   - only requests can be sent. idle frames always come from the factory module
//
// The chassis bus has to stay connected with a soldered bridge, so that it never depends on this panda.
//
// Angles are in CAN units of 0.0625 deg. Times are in microseconds.

#ifndef ALLOW_DEBUG
  #error "GM_PARK_GATEWAY must never be part of a release build"
#endif

const int GM_GW_ADDR = 0x337;

const int GM_GW_MAX_ANGLE = 1440;           // 90 deg
const int GM_GW_MAX_FRAME_DELTA = 16;       // 1 deg per frame (50 deg/s at 50Hz)
const int GM_GW_MAX_RT_DELTA = 216;         // 13.5 deg per 250ms (50 deg/s plus one frame)
const uint32_t GM_GW_RT_INTERVAL = 250000U;
const int GM_GW_MAX_ERROR = 320;            // 20 deg between target and wheel
const int GM_GW_HOLD_ERROR = 16;            // 1 deg, until the EPS accepts
const int GM_GW_MAX_ANGLE_JUMP = 320;       // 20 deg between two sensor frames. fastest seen in logs is 11.7
const int GM_GW_MAX_WHEEL_SPD = 284;        // 5.5 mph, 0.0311 kph per bit
const int GM_GW_MAX_WHEEL_SPREAD = 52;      // 1 mph between the fastest and slowest wheel. logs reach 0.45 within 90 deg
const int GM_GW_DRIVER_TORQUE = 250;        // 2.5 Nm
const int GM_GW_DRIVER_TORQUE_SAMPLES = 2;  // in a row, same direction (10Hz)
const int GM_GW_START_FRAMES = 6;           // factory start marker length

const uint32_t GM_GW_SLOT_TIME = 15000U;         // to answer a factory frame
const uint32_t GM_GW_MAX_FACTORY_GAP = 60000U;   // longest in logs is 40ms
const uint32_t GM_GW_LISTEN_TIME = 1000000U;     // watch the factory module before replacing anything
const uint32_t GM_GW_ACCEPT_TIMEOUT = 1500000U;  // the EPS takes 1.0s
const uint32_t GM_GW_LKA_QUIET_TIME = 200000U;   // since the last active LKA command

// longest gaps seen in logs: angle 24ms, wheel speed 101ms, gear 50ms, torque 111ms, EPS state 40ms, brake 30ms
const uint32_t GM_GW_ANGLE_AGE = 40000U;
const uint32_t GM_GW_SPEED_AGE = 150000U;
const uint32_t GM_GW_GEAR_AGE = 80000U;
const uint32_t GM_GW_TORQUE_AGE = 150000U;
const uint32_t GM_GW_EPS_AGE = 60000U;
const uint32_t GM_GW_BRAKE_AGE = 50000U;

const CanMsg GM_GW_TX_MSGS[] = {{0x337, 0, 7}};

RxCheck gm_gw_rx_checks[] = {
  {.msg = {{0x1E5, 1, 8, .frequency = 100U}, { 0 }, { 0 }}},
  {.msg = {{0x348, 1, 5, .frequency = 20U}, { 0 }, { 0 }}},
  {.msg = {{0x34A, 1, 5, .frequency = 20U}, { 0 }, { 0 }}},
  {.msg = {{0x184, 1, 8, .frequency = 10U}, { 0 }, { 0 }}},
  {.msg = {{0x335, 0, 4, .frequency = 50U}, { 0 }, { 0 }}},
  {.msg = {{0xBE, 1, 6, .frequency = 80U}, { 0 }, { 0 }}},
  {.msg = {{0x1E1, 1, 7, .frequency = 33U}, { 0 }, { 0 }}},
  {.msg = {{0x1F5, 1, 8, .frequency = 40U}, { 0 }, { 0 }}},
  {.msg = {{0x337, 2, 7, .frequency = 50U}, { 0 }, { 0 }}},
};

enum {
  GM_GW_EPS_READY = 1,
  GM_GW_EPS_ACTIVE = 2,
};

typedef struct {
  bool seen;
  uint32_t ts;
} GmGwRx;

typedef struct {
  bool locked;          // pass-through only, until the safety mode is set again
  bool need_reengage;   // cleared once controls are not allowed, so a new session needs the driver to engage again
  bool takeover;        // factory frames are held back, as long as each one is answered
  bool session;         // requests are being sent
  bool accepted;        // the EPS accepted this session

  GmGwRx angle, speed_front, speed_rear, gear, torque, eps, brake, lka, factory;
  uint32_t factory_first_ts;

  int angle_last;
  int spd_front_max, spd_front_min;
  int spd_rear_max, spd_rear_min;
  bool in_drive;
  int eps_state;
  int torque_count;     // signed count of consecutive samples over the limit

  // the current factory frame
  int slot_counter;
  bool slot_held;       // it was held back
  bool slot_filled;     // the EPS has a frame for this slot

  int sent_angle;
  int session_frames;
  uint32_t session_ts;
  int rt_angle;
  uint32_t rt_ts;
} GmGwState;

GmGwState gm_gw;

static void gm_gw_seen(GmGwRx *rx) {
  rx->seen = true;
  rx->ts = microsecond_timer_get();
}

static bool gm_gw_fresh(const GmGwRx *rx, uint32_t max_age) {
  return rx->seen && (get_ts_elapsed(microsecond_timer_get(), rx->ts) <= max_age);
}

// from here on, factory frames go through again
static void gm_gw_release(void) {
  if (gm_gw.session) {
    gm_gw.need_reengage = true;
  }
  gm_gw.takeover = false;
  gm_gw.session = false;
  gm_gw.accepted = false;
}

static void gm_gw_lock(void) {
  gm_gw.locked = true;
  gm_gw_release();
}

static bool gm_gw_hold_next(void) {
  return gm_gw.takeover && gm_gw.slot_filled;
}

static void gm_gw_chassis_rx(const CANPacket_t *to_push, int addr) {
  if (addr == 0x335) {
    gm_gw.eps_state = GET_BYTE(to_push, 0) & 0x7U;
    gm_gw_seen(&gm_gw.eps);

    if (gm_gw.session) {
      if (gm_gw.accepted) {
        if (gm_gw.eps_state != GM_GW_EPS_ACTIVE) {
          gm_gw_release();  // the EPS let go, for example when the driver grabs the wheel
        }
      } else if (gm_gw.eps_state == GM_GW_EPS_ACTIVE) {
        gm_gw.accepted = true;
      } else if (gm_gw.eps_state != GM_GW_EPS_READY) {
        gm_gw_lock();  // refused. never ask twice, repeated refusals fault the EPS
      } else {
        // still waiting
      }
    }
  }

  // the module's frames are only on this bus if the box did not disconnect it
  if (addr == GM_GW_ADDR) {
    gm_gw_lock();
    relay_malfunction_set();
  }
}

// angle, wheel speed and driver torque have a different layout on the chassis bus, or are missing there
static void gm_gw_main_rx(const CANPacket_t *to_push, int addr) {
  if (addr == 0x1E5) {
    int angle = to_signed((GET_BYTE(to_push, 1) << 8) | GET_BYTE(to_push, 2), 16);
    // a jump no steering motor can make means the sensor can't be trusted
    if (gm_gw_fresh(&gm_gw.angle, GM_GW_ANGLE_AGE) &&
        max_limit_check(angle, gm_gw.angle_last + GM_GW_MAX_ANGLE_JUMP, gm_gw.angle_last - GM_GW_MAX_ANGLE_JUMP)) {
      gm_gw_lock();
    }
    gm_gw.angle_last = angle;
    update_sample(&angle_meas, angle);
    gm_gw_seen(&gm_gw.angle);
  }

  if ((addr == 0x348) || (addr == 0x34A)) {
    int left = (GET_BYTE(to_push, 0) << 8) | GET_BYTE(to_push, 1);
    int right = (GET_BYTE(to_push, 2) << 8) | GET_BYTE(to_push, 3);
    if (addr == 0x348) {
      gm_gw.spd_front_max = MAX(left, right);
      gm_gw.spd_front_min = MIN(left, right);
      gm_gw_seen(&gm_gw.speed_front);
    } else {
      gm_gw.spd_rear_max = MAX(left, right);
      gm_gw.spd_rear_min = MIN(left, right);
      gm_gw_seen(&gm_gw.speed_rear);
    }
    vehicle_moving = (gm_gw.spd_front_max > GM_STANDSTILL_THRSLD) || (gm_gw.spd_rear_max > GM_STANDSTILL_THRSLD);
  }

  if (addr == 0x184) {
    int torque = to_signed(((GET_BYTE(to_push, 6) & 0x7U) << 8) | GET_BYTE(to_push, 7), 11);
    if (torque >= GM_GW_DRIVER_TORQUE) {
      gm_gw.torque_count = MAX(gm_gw.torque_count, 0) + 1;
    } else if (torque <= -GM_GW_DRIVER_TORQUE) {
      gm_gw.torque_count = MIN(gm_gw.torque_count, 0) - 1;
    } else {
      gm_gw.torque_count = 0;
    }
    if (max_limit_check(gm_gw.torque_count, GM_GW_DRIVER_TORQUE_SAMPLES - 1, -(GM_GW_DRIVER_TORQUE_SAMPLES - 1))) {
      gm_gw_release();
    }

    // LKATorqueDeliveredStatus 3: the EPS has failed LKA until the car restarts
    if (((GET_BYTE(to_push, 0) >> 3) & 0x7U) == 3U) {
      gm_gw_lock();
    }
    gm_gw_seen(&gm_gw.torque);
  }

  if (addr == 0xBE) {
    brake_pressed = GET_BYTE(to_push, 1) >= 8U;
    gm_gw_seen(&gm_gw.brake);
  }

  if (addr == 0x1C4) {
    gas_pressed = GET_BYTE(to_push, 5) != 0U;
  }

  if (addr == 0xBD) {
    regen_braking = (GET_BYTE(to_push, 0) >> 4) != 0U;
  }

  if (addr == 0x1E1) {
    handle_gm_wheel_buttons(to_push);
  }

  if (addr == 0x1F5) {
    // D only, not L or manual mode
    gm_gw.in_drive = ((GET_BYTE(to_push, 3) & 0xFU) == 4U) && !GET_BIT(to_push, 41U);
    gm_gw_seen(&gm_gw.gear);
  }

  // openpilot is asking for LKA steering. the EPS must never get both
  if ((addr == 0x180) && GET_BIT(to_push, 3U)) {
    gm_gw_seen(&gm_gw.lka);
    gm_gw_release();
  }
}

static void gm_gw_module_rx(const CANPacket_t *to_push, int addr) {
  if (addr == GM_GW_ADDR) {
    // the forwarding hook already ran for this frame, with the same state
    const bool held = gm_gw_hold_next();
    if (!held || !gm_gw_fresh(&gm_gw.factory, GM_GW_MAX_FACTORY_GAP)) {
      gm_gw_release();
    }
    if (!gm_gw.factory.seen) {
      gm_gw.factory_first_ts = microsecond_timer_get();
    }

    // the driver started the factory parking feature. it always wins
    if (GET_BYTE(to_push, 1) != 0U) {
      gm_gw_lock();
    }

    gm_gw.slot_counter = (GET_BYTE(to_push, 4) >> 2) & 0x3U;
    gm_gw.slot_held = held;
    gm_gw.slot_filled = !held;
    gm_gw_seen(&gm_gw.factory);
  }

  // these come from the chassis bus side. seeing one here means the box did not disconnect the module,
  // and forwarding would send every message around in a loop
  if ((addr == 0x1E5) || (addr == 0x335) || (addr == 0x348) || (addr == 0x34A)) {
    gm_gw_lock();
    relay_malfunction_set();
  }
}

static void gm_gw_rx_hook(const CANPacket_t *to_push) {
  const int bus = GET_BUS(to_push);
  const int addr = GET_ADDR(to_push);

  if (bus == 0) {
    gm_gw_chassis_rx(to_push, addr);
  } else if (bus == 1) {
    gm_gw_main_rx(to_push, addr);
  } else {
    gm_gw_module_rx(to_push, addr);
  }

  generic_rx_checks(false);

  if (!controls_allowed || brake_pressed) {
    gm_gw_release();
  }
  if (!controls_allowed) {
    gm_gw.need_reengage = false;
  }
}

// everything that must be true for as long as requests are being sent
static bool gm_gw_conditions(void) {
  const int spd_max = MAX(gm_gw.spd_front_max, gm_gw.spd_rear_max);
  const int spd_min = MIN(gm_gw.spd_front_min, gm_gw.spd_rear_min);

  return controls_allowed && !brake_pressed && !regen_braking &&
         gm_gw.in_drive &&
         (spd_max <= GM_GW_MAX_WHEEL_SPD) &&
         ((spd_max - spd_min) <= GM_GW_MAX_WHEEL_SPREAD) &&  // a wheel is locked or spinning, so ABS or ESC is likely working
         !gm_gw_fresh(&gm_gw.lka, GM_GW_LKA_QUIET_TIME) &&
         gm_gw_fresh(&gm_gw.angle, GM_GW_ANGLE_AGE) &&
         gm_gw_fresh(&gm_gw.speed_front, GM_GW_SPEED_AGE) &&
         gm_gw_fresh(&gm_gw.speed_rear, GM_GW_SPEED_AGE) &&
         gm_gw_fresh(&gm_gw.gear, GM_GW_GEAR_AGE) &&
         gm_gw_fresh(&gm_gw.torque, GM_GW_TORQUE_AGE) &&
         gm_gw_fresh(&gm_gw.eps, GM_GW_EPS_AGE) &&
         gm_gw_fresh(&gm_gw.brake, GM_GW_BRAKE_AGE);
}

// the frame has to be exactly the request the factory module would send for this angle and counter
static bool gm_gw_format_valid(const CANPacket_t *to_send, bool start_marker) {
  const uint32_t angle_raw = ((uint32_t)GET_BYTE(to_send, 2) << 8) | GET_BYTE(to_send, 3);
  const uint32_t counter = (GET_BYTE(to_send, 4) >> 2) & 0x3U;

  const uint32_t checksum = ((GET_BYTE(to_send, 4) & 0x3U) << 16) | ((uint32_t)GET_BYTE(to_send, 5) << 8) | GET_BYTE(to_send, 6);
  const uint32_t checksum_comp = (0x80000U - ((2U << 16) + angle_raw + counter)) & 0x3FFFFU;

  const uint32_t byte0 = start_marker ? (((3U - counter) << 4) | 0x8U | counter) : ((((4U - counter) & 0x3U) << 4) | counter);

  return (GET_BYTE(to_send, 0) == byte0) && (GET_BYTE(to_send, 1) == 2U) &&
         ((GET_BYTE(to_send, 4) >> 4) == 0U) && (checksum == checksum_comp);
}

static bool gm_gw_near_wheel(int angle, int max_error) {
  return !max_limit_check(angle, angle_meas.max + max_error, angle_meas.min - max_error);
}

static bool gm_gw_start_allowed(int angle) {
  return !gm_gw.need_reengage &&
         (get_ts_elapsed(microsecond_timer_get(), gm_gw.factory_first_ts) >= GM_GW_LISTEN_TIME) &&
         (gm_gw.eps_state == GM_GW_EPS_READY) &&
         (gm_gw.torque_count == 0) &&
         gm_gw_near_wheel(angle, GM_GW_HOLD_ERROR);
}

static bool gm_gw_session_allowed(int angle) {
  const uint32_t ts = microsecond_timer_get();
  bool allowed = !max_limit_check(angle, gm_gw.sent_angle + GM_GW_MAX_FRAME_DELTA, gm_gw.sent_angle - GM_GW_MAX_FRAME_DELTA) &&
                 !max_limit_check(angle, gm_gw.rt_angle + GM_GW_MAX_RT_DELTA, gm_gw.rt_angle - GM_GW_MAX_RT_DELTA) &&
                 gm_gw_near_wheel(angle, gm_gw.accepted ? GM_GW_MAX_ERROR : GM_GW_HOLD_ERROR);

  if (!gm_gw.accepted && (get_ts_elapsed(ts, gm_gw.session_ts) > GM_GW_ACCEPT_TIMEOUT)) {
    gm_gw_lock();
    allowed = false;
  }
  if (get_ts_elapsed(ts, gm_gw.rt_ts) >= GM_GW_RT_INTERVAL) {
    gm_gw.rt_angle = angle;
    gm_gw.rt_ts = ts;
  }
  return allowed;
}

static bool gm_gw_tx_hook(const CANPacket_t *to_send) {
  const uint32_t ts = microsecond_timer_get();
  const int angle = to_signed((GET_BYTE(to_send, 2) << 8) | GET_BYTE(to_send, 3), 16);
  const int counter = (GET_BYTE(to_send, 4) >> 2) & 0x3U;
  const bool start_marker = !gm_gw.session || (gm_gw.session_frames < GM_GW_START_FRAMES);

  bool allowed = (GET_ADDR(to_send) == GM_GW_ADDR) && (GET_BUS(to_send) == 0U) && (GET_LEN(to_send) == 7U) &&
                 !gm_gw.locked && !relay_malfunction && gm_gw_conditions() &&
                 gm_gw_fresh(&gm_gw.factory, GM_GW_SLOT_TIME) && (counter == gm_gw.slot_counter) &&
                 !max_limit_check(angle, GM_GW_MAX_ANGLE, -GM_GW_MAX_ANGLE) &&
                 gm_gw_format_valid(to_send, start_marker);

  if (gm_gw.session) {
    allowed = allowed && gm_gw_session_allowed(angle);
  } else {
    allowed = allowed && gm_gw_start_allowed(angle);
  }

  if (allowed && !gm_gw.takeover) {
    // the EPS already has the factory frame for this slot. hold back the next one
    gm_gw.takeover = true;
    allowed = false;
  } else if (allowed && gm_gw.slot_held && !gm_gw.slot_filled) {
    if (!gm_gw.session) {
      gm_gw.session = true;
      gm_gw.accepted = false;
      gm_gw.session_frames = 0;
      gm_gw.session_ts = ts;
      gm_gw.rt_angle = angle;
      gm_gw.rt_ts = ts;
    }
    gm_gw.sent_angle = angle;
    gm_gw.session_frames += 1;
    gm_gw.slot_filled = true;
  } else {
    // one bad frame ends it
    gm_gw_release();
    allowed = false;
  }
  return allowed;
}

static int gm_gw_fwd_hook(int bus_num, int addr) {
  int bus_fwd = -1;
  if (bus_num == 0) {
    bus_fwd = 2;
  } else if (bus_num == 2) {
    bus_fwd = ((addr == GM_GW_ADDR) && gm_gw_hold_next()) ? -1 : 0;
  } else {
    // nothing goes in or out of the main bus
  }
  return bus_fwd;
}

static safety_config gm_gw_init(uint16_t param) {
  UNUSED(param);
  gm_gw = (GmGwState){0};
  return BUILD_SAFETY_CFG(gm_gw_rx_checks, GM_GW_TX_MSGS);
}

const safety_hooks gm_park_gateway_hooks = {
  .init = gm_gw_init,
  .rx = gm_gw_rx_hook,
  .tx = gm_gw_tx_hook,
  .fwd = gm_gw_fwd_hook,
};
