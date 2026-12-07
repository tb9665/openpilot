from openpilot.common.numpy_fast import interp

# Soft landing for the final moments of a stop.
#
# In the stopping state the commanded accel used to be held at whatever the PID last
# output (it was only ever pushed further down, never relaxed). On a Volt that meant
# the car was still braking at about -1 m/s^2 right up to standstill. Below
# LANDING_SPEED_BP the braking allowed is now tapered down, so the car eases into the stop.
#
# Safety: this can only REDUCE braking compared to the previous behavior, and only
# while the car is moving slowly. The hold brake at standstill is unchanged.
LANDING_SPEED_BP = [0.1, 0.6]    # m/s
LANDING_MIN_DECEL = 0.6          # m/s^2, braking never tapered below this while moving (friction brakes do little under ~0.5)
LANDING_RELAX_RATE = 2.5         # m/s^2 per second (jerk), how fast excess braking is released


def landing_decel_limit(v_ego, stop_accel):
  """Largest braking magnitude (m/s^2, positive) allowed at this speed while landing."""
  hold = max(abs(stop_accel), LANDING_MIN_DECEL)
  return interp(v_ego, LANDING_SPEED_BP, [LANDING_MIN_DECEL, hold])


def stopping_accel(last_output, v_ego, standstill, stop_accel, decel_rate, dt):
  """Accel command for the stopping state. stop_accel is negative."""
  output_accel = last_output
  if output_accel > stop_accel:
    output_accel = min(output_accel, 0.0)
    output_accel -= decel_rate * dt

  if not standstill:
    limit = -landing_decel_limit(v_ego, stop_accel)
    if output_accel < limit:
      output_accel = min(limit, output_accel + LANDING_RELAX_RATE * dt)
  return output_accel


# --- landing while still in the PID state ---
# On new-long cars the controller stays in the PID state until the car is almost stopped, so the taper
# above never runs. This applies the same limit to the PID output at the very end of a planned stop.
PID_LANDING_SPEED_BP = [0.1, 0.6, 1.2]  # m/s


def pid_landing_accel(output, last_output, v_ego, standstill, a_target, stop_accel, dt):
  """Returns (output, limited). Never more braking than `output`; only acts while still rolling slowly in a planned stop."""
  if standstill or a_target >= 0.0 or v_ego >= PID_LANDING_SPEED_BP[-1]:
    return output, False
  hold = max(abs(stop_accel), LANDING_MIN_DECEL)
  limit_val = -interp(v_ego, PID_LANDING_SPEED_BP, [LANDING_MIN_DECEL, hold, hold + 0.6])
  if output >= limit_val:
    return output, False
  eased = min(limit_val, last_output + LANDING_RELAX_RATE * dt)
  return max(output, eased), True
