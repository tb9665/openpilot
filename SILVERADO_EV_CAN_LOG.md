# Silverado EV listen-only CAN-FD log

This branch records CAN-FD on Tyler’s 2024 Silverado EV 3WT. It does not steer, brake, or engage openpilot.

Tap: **Front View Camera - Windshield** 18-way. comma 3X, comma harness box, comma power.

| Panda bus | Vehicle bus | Harness |
| --- | --- | --- |
| CAN0 | CAN 2 | Car harness plug, cavities 7+8 high and 9+10 low |
| CAN2 | CAN 2 | Camera module plug, same cavities. Relays closed = one bus with CAN0 |
| CAN1 | CAN 8 | Cavities 13 high and 15 low. Always joined; listen tap only |

comma power supplies 3X 12 V and ignition from OBD. Do not take 12 V from camera battery +.

Safety is **SAFETY_SILENT**. The panda does not transmit, acknowledge as a normal node, or forward between buses. Relays stay closed. Do not start openpilot control. This branch never loads a GM safety mode, never queries firmware, and never sends CarController frames.

CAN-FD on all three buses: ISO, 500 kbit/s arbitration, 2000 kbit/s data. That is the usual Global B vehicle FD pair for the 2 Mbit/s buses. Diagnostic CAN 6/7 at the OBD port is a different network and is not this log.

## On the device

1. Install this branch. Leave logging enabled. Leave **No Logging** off.
2. Confirm the harness-box relays are closed, Ethernet 3 and camera power stay passed through, and comma power is connected.
3. Turn the truck on so comma power ignition wakes the 3X. The device should go onroad in dashcam mode.
4. Drive the maneuvers you want labeled `UGN-no-UKL-camera18`: LKA-only, ACC-only, both, override, standstill.
5. SSH in and check the live panda state:

```sh
cd /data/openpilot
python3 tools/silverado_ev_can_check.py
```

Expect `safetyModel=silent`, `controlsAllowed=False`, each bus at `500/2000` with FD on, `tx=0`, `fwd=0`, and a rising `rx` count. With relays closed, CAN0 and CAN2 should both see CAN 2.

6. The route is written by loggerd under `/data/media/0/realdata/`. Copy the route and open it in cabana. In cabana, treat the buses as CAN-FD.

If the truck is on and the 3X stays offroad, ignition from comma power is missing. Force Onroad can start a parked capture, then turn Force Onroad off. Do not leave it on.

Stop if the check reports a safety mode other than silent, any transmit or forward count, or a new vehicle warning. Power the 3X down before changing the harness.
