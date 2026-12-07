from openpilot.common.numpy_fast import interp

# Two small helpers that only ever reduce braking relative to what the planner asked for.
#
# 1) pid_brake_floor: at low speed the PID stacks extra brake on top of the planned decel while the
#    car's response lags, then overshoots. Limit how far below the planned accel the PID may go.
# 2) regen_hold_accel: for mild decel with no lead, keep braking in the regen range instead of
#    adding a small friction-brake touch.
#
# Neither can command more braking than the planner (plus the PID margin below) and neither is
# used while stopping, with a lead visible, or above the speeds listed.

# --- PID brake damping ---
DAMP_SPEED_BP = [2.0, 5.0]       # m/s; margin grows with speed, no limit at/above DAMP_MAX_SPEED
DAMP_MARGIN_V = [0.3, 0.6]       # m/s^2 the PID may go below the planned accel
DAMP_MAX_SPEED = 5.0             # m/s


def pid_brake_floor(a_target, v_ego):
  """Lowest accel the PID may output, or None for no limit."""
  if a_target >= 0.0 or v_ego >= DAMP_MAX_SPEED:
    return None
  return a_target - interp(v_ego, DAMP_SPEED_BP, DAMP_MARGIN_V)


def damp_pid_output(output, a_target, v_ego):
  """Returns (output, at_floor). at_floor means the caller should freeze the integrator."""
  floor = pid_brake_floor(a_target, v_ego)
  if floor is not None and output < floor:
    return floor, True
  return output, False


# --- regen hold ---
REGEN_HOLD_MIN_SPEED = 4.0                  # m/s; below this regen is too weak to matter
REGEN_HOLD_EXCESS_BP = [0.0, 0.3, 0.9, 10.0]   # m/s^2 planned decel beyond the regen limit
REGEN_HOLD_EXCESS_V = [0.0, 0.0, 0.9, 10.0]    # m/s^2 excess actually passed to the friction brake


def regen_hold_accel(brake_accel, regen_limit, v_ego, lead_visible, stopping):
  """brake_accel and regen_limit are in m/s^2 (negative = braking).
  Returns the accel to use for the friction brake lookup. Never lower (more braking) than brake_accel,
  and at most 0.3 m/s^2 higher."""
  if lead_visible or stopping or v_ego < REGEN_HOLD_MIN_SPEED or regen_limit >= 0.0:
    return brake_accel
  excess = regen_limit - brake_accel
  if excess <= 0.0:
    return brake_accel
  return regen_limit - interp(excess, REGEN_HOLD_EXCESS_BP, REGEN_HOLD_EXCESS_V)


# --- integral gain while the PID is asking for more brake ---
# The Volt controller is integral-only (kp 0, ki 2.4). The car's decel lags the command, so the integral keeps
# stacking brake. Scale the integral step down only when it is adding brake, below 12 m/s.
KI_BRAKE_SPEED_BP = [5.0, 12.0]  # m/s
KI_BRAKE_SCALE_V = [0.5, 1.0]


def brake_ki_scale(v_ego, a_target, error):
  """1.0 = unchanged. error = a_target - aEgo; negative means the PID is adding brake."""
  if a_target >= 0.0 or error >= 0.0:
    return 1.0
  return interp(v_ego, KI_BRAKE_SPEED_BP, KI_BRAKE_SCALE_V)
