"""Listen-only CAN-FD profile for the 2024 Silverado EV camera harness.

This truck is not an openpilot-controlled car. The profile stays dashcam/passive
with SAFETY_SILENT so the panda never transmits and the harness-box relays stay
closed.
"""

from cereal import car

# Panda bus -> Front View Camera - Windshield harness role.
# Relays closed join CAN0 and CAN2 onto vehicle CAN 2.
BUS_MAP = {
  0: "CAN 2, car harness plug (cavities 7+8 high, 9+10 low)",
  1: "CAN 8 tap (cavities 13 high, 15 low), always joined",
  2: "CAN 2, camera module plug (cavities 7+8 high, 9+10 low)",
}

# Global B vehicle CAN-FD: 500 kbit/s arbitration, 2 Mbit/s data.
# SI lists CAN 2 and CAN 8 as 2 Mbit/s FD. OBD CAN 6/7 at 5 Mbit/s is not this tap.
NOMINAL_KBPS = 500
DATA_KBPS = 2000
CAN_BUSES = (0, 1, 2)

LOG_LABEL = "UGN-no-UKL-camera18"


def require_logging_profile(cp) -> None:
  if (cp.carName != "mock" or cp.carFingerprint != "MOCK" or not cp.dashcamOnly or not cp.passive
      or cp.openpilotLongitudinalControl or len(cp.safetyConfigs) != 1
      or cp.safetyConfigs[0].safetyModel != car.CarParams.SafetyModel.silent):
    raise RuntimeError("Silverado EV logging requires a passive mock profile with silent safety")


def get_logging_car(toggles):
  from openpilot.selfdrive.car import gen_empty_fingerprint
  from openpilot.selfdrive.car.mock.carcontroller import CarController
  from openpilot.selfdrive.car.mock.carstate import CarState
  from openpilot.selfdrive.car.mock.interface import CarInterface
  from openpilot.selfdrive.car.mock.values import CAR

  fingerprint = gen_empty_fingerprint()
  cp = CarInterface.get_params(CAR.MOCK, fingerprint, [], False, toggles, docs=False)
  cp.passive = True
  cp.dashcamOnly = True
  cp.openpilotLongitudinalControl = False
  safety = car.CarParams.SafetyConfig.new_message()
  safety.safetyModel = car.CarParams.SafetyModel.silent
  cp.safetyConfigs = [safety]
  cp.fingerprintSource = car.CarParams.FingerprintSource.fixed
  require_logging_profile(cp)
  fpcp = CarInterface.get_frogpilot_params(CAR.MOCK, fingerprint, [], cp, toggles)
  return CarInterface(cp, fpcp, CarController, CarState)


SAFETY_SILENT = 0


def configure_listen_panda(panda) -> None:
  """SAFETY_SILENT, relays closed, ISO CAN-FD 500/2000 on the three harness buses."""
  panda.set_safety_mode(SAFETY_SILENT, 0)
  # Debug relay drive off: intercept relay stays closed while safety is silent.
  panda.force_relay_drive(False, False)
  panda.set_power_save(0)
  for bus in CAN_BUSES:
    panda.set_can_speed_kbps(bus, NOMINAL_KBPS)
    panda.set_can_data_speed_kbps(bus, DATA_KBPS)
    panda.set_canfd_non_iso(bus, False)
