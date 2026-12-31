"""Vehicle-independent dashcam profile for the logging branch only."""

from cereal import car
from openpilot.selfdrive.car import gen_empty_fingerprint
from openpilot.selfdrive.car.mock.carcontroller import CarController
from openpilot.selfdrive.car.mock.carstate import CarState
from openpilot.selfdrive.car.mock.interface import CarInterface
from openpilot.selfdrive.car.mock.values import CAR


def require_logging_profile(cp):
  if (cp.carName != "mock" or cp.carFingerprint != CAR.MOCK or not cp.dashcamOnly or not cp.passive
      or cp.openpilotLongitudinalControl or len(cp.safetyConfigs) != 1
      or cp.safetyConfigs[0].safetyModel != car.CarParams.SafetyModel.silent):
    raise RuntimeError("This logging branch requires a passive mock profile with silent safety")


def get_logging_car(toggles):
  fingerprint = gen_empty_fingerprint()
  cp = CarInterface.get_params(CAR.MOCK, fingerprint, [], False, toggles, docs=False)
  cp.passive = True
  cp.fingerprintSource = car.CarParams.FingerprintSource.fixed
  require_logging_profile(cp)
  fpcp = CarInterface.get_frogpilot_params(CAR.MOCK, fingerprint, [], cp, toggles)
  return CarInterface(cp, fpcp, CarController, CarState)
