# Passive C3X logging and panda power

This branch is for supervised data collection only. Driver assistance is unavailable on every car. Turn Force Onroad off after collection to avoid unnecessary battery drain. Vehicle data at the connector is not guaranteed.

## What changes

At 10 Hz the host reads ForceOnroad, IsOnroad and ForceOffroad. With neither ignition input asserted, the host requests an awake board only during an active forced session, after the board reports noOutput, healthy communications, no controls permission, no lost heartbeat and no fault bits. It rechecks these conditions on each successful update. If they stop holding, normal ignition-based power saving resumes. With real ignition the normal awake policy applies. Reported power comes from board health, so it may lag the request.

The native logging daemon starts a CAN receiver and no CAN sender. It requests only noOutput, never enters diagnostic mode for fingerprinting and does not substitute a software ignition signal. The existing generic mock profile and upload preferences remain in effect. The firmware heartbeat watchdog remains independent of this host policy.

## Scope of safety review

Against [comma's fork guidance](https://docs.comma.ai/concepts/safety/#forks-of-openpilot), the changes from FrogPilot base 226523d leave driver monitoring, controls and their event checks, opendbc and signed panda firmware unchanged. The manager still runs both driver monitoring processes onroad. No vehicle-specific actuator path is enabled. The older release layout does not contain the current upstream selfdrived helper or the full safety source and test tree. This review cannot certify the inherited fork or the installed firmware against current upstream. No full panda safety suite, hardware-in-the-loop or vehicle test is claimed.

In the [matching public board source](https://github.com/FrogAi/FrogPilot/blob/017648a7b4e24775ee9f99e29c7321e12e93744a/panda/board/safety/safety_defaults.h), noOutput rejects host CAN messages and forwarding. The [controller is still live](https://github.com/FrogAi/FrogPilot/blob/017648a7b4e24775ee9f99e29c7321e12e93744a/panda/board/main.c), so it can acknowledge bus traffic. Do not assume electrical silence.

## Isolated bench check before vehicle use

1. Use a known-good, isolated reference with no vehicle actuators attached. Start with ignition absent and Force Onroad off. Confirm normal power saving and no controls permission.
2. Enable Force Onroad. Confirm IsOnroad, then sustained noOutput, powerSaveEnabled false and both ignition inputs unchanged. Check actual receive counters separately. Verify zero outbound data frames and forwarding with an independent monitor.
3. Clear the toggle and confirm return to power saving with ignition absent. Repeat through Force Offroad and restart. Stop if a diagnostic or vehicle mode appears, controls become allowed, faults appear or the board stays awake after the session.
4. Check the monitoring processes, health validity and recording. If receive counters remain zero, investigate the reference and cable separately. Do not infer an authentication problem from empty batches.

## Build provenance and checks

The release branch launches the ARM64 executable directly. Source for this build is [FrogPilot 017648a7](https://github.com/FrogAi/FrogPilot/tree/017648a7b4e24775ee9f99e29c7321e12e93744a) with the adjacent pandad.cc and force_onroad_power.h overlaid. The original pandad.cc Git blob was 5f68517b958a4f72aaf9f866bb55c4313907b68b. The unmodified source rebuilt with matching public function names and imports, but was not byte-identical to the original release artifact. The modified build reproduced byte for byte from clean objects.

For a cross-build, work in a separate Linux checkout of that exact source. Copy the two source files and build_logging.sh into selfdrive/pandad. The script expects an isolated Ubuntu Focal sysroot under tools with Clang 10, GCC 9 AArch64 cross tools and C++ headers, ARM64 libusb and ZeroMQ development packages and their runtime dependencies. Provide Cap'n Proto 1.0.2 sources in capnproto-c++-1.0.2, native capnp and capnpc-c++ under host, and the matching ARM64 shared libraries under arm/.libs. Run bash selfdrive/pandad/build_logging.sh from that root. It writes a new executable in a separate build directory.

The shipped executable has SHA-256 `1a47a222fcb8b8d9858c6555159804be34d57f03e85383c8614bf275e45a0f5f`. It retains the original library list and search path with no new dynamic imports. QEMU resolved the libraries and ran the standalone power tests. It did not run a live daemon with a connected board.

Run these offline checks from the logging branch root on Linux with a C++17 compiler and GNU binutils.

```sh
g++ -std=c++17 -Wall -Wextra -Werror -I. selfdrive/pandad/tests/test_force_onroad_power.cc -o /tmp/test_logging_power
/tmp/test_logging_power
python3 -B selfdrive/pandad/tests/test_logging_build.py
```

For rollback, the previous logging commit is f9d1899. It retains the old power behavior and startup diagnostic mode.
