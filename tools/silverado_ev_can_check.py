#!/usr/bin/env python3
"""On-device check for Silverado EV listen-only CAN-FD logging.

Run while FrogPilot is onroad. Reads pandaStates only. Does not open the panda
and does not transmit.
"""

import sys
import time

import cereal.messaging as messaging
from cereal import car
from openpilot.selfdrive.car.silverado_ev_logging import BUS_MAP, DATA_KBPS, NOMINAL_KBPS


def main() -> int:
  sm = messaging.SubMaster(["pandaStates"])
  deadline = time.monotonic() + 5.0
  while time.monotonic() < deadline and not sm.updated["pandaStates"]:
    sm.update(100)

  if not sm.seen["pandaStates"] or len(sm["pandaStates"]) == 0:
    print("No pandaStates. Start the truck and wait until the comma 3X is onroad.")
    return 1

  ps = sm["pandaStates"][0]
  print(f"safetyModel={ps.safetyModel} controlsAllowed={ps.controlsAllowed} ignitionLine={ps.ignitionLine}")
  print(f"harnessStatus={ps.harnessStatus}")

  ok = True
  if ps.safetyModel != car.CarParams.SafetyModel.silent:
    print("FAIL: safety is not silent")
    ok = False
  if ps.controlsAllowed:
    print("FAIL: controlsAllowed is true")
    ok = False

  states = (ps.canState0, ps.canState1, ps.canState2)
  for bus, st in enumerate(states):
    print(
      f"bus {bus} ({BUS_MAP[bus]}): "
      f"speed={st.canSpeed}/{st.canDataSpeed} fd={st.canfdEnabled} brs={st.brsEnabled} "
      f"nonIso={st.canfdNonIso} rx={st.totalRxCnt} tx={st.totalTxCnt} fwd={st.totalFwdCnt} "
      f"busOff={st.busOff} err={st.totalErrorCnt}"
    )
    if st.canSpeed != NOMINAL_KBPS or st.canDataSpeed != DATA_KBPS or not st.canfdEnabled or st.canfdNonIso:
      print(f"FAIL: bus {bus} is not ISO CAN-FD {NOMINAL_KBPS}/{DATA_KBPS}")
      ok = False
    if st.totalTxCnt or st.totalFwdCnt:
      print(f"FAIL: bus {bus} shows transmit or forward counts")
      ok = False
    if st.totalRxCnt == 0:
      print(f"WARN: bus {bus} has received no frames yet")

  print("OK" if ok else "NOT READY")
  return 0 if ok else 2


if __name__ == "__main__":
  sys.exit(main())
