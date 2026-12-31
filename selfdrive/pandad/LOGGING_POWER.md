# Silent CAN FD logging on a C3X

This is a parked, passive research build. It cannot steer, brake, or control cruise. Do not use it as a driver assistance build. No manager or SSH configuration is required for the rate test. The existing Force Onroad toggle starts the test on any eligible C3X, regardless of vehicle. The mock profile cannot identify a particular truck.

## Short capture

1. Verify the logging branch and the new build before testing. Leave both logging opt-outs off if you want a recording. Use only a known compatible connection. Keep the vehicle stationary in Park, with the parking brake set. Stop if the vehicle reports an unexpected warning.
2. Turn on Force Onroad for 60–90 seconds. Do not activate cruise or provoke a lane departure. Turn Force Onroad off at the end. Leaving it on can drain the battery.
3. Save the first two full rlog segments, or the entire route if shorter. A qlog is enough to check board status but can miss traffic. Logs can contain location and identifying information.
4. Look for one TRES board, valid pandaStates, safetyModel silent, controlsAllowed false, no faults or heartbeat loss, and powerSaveEnabled false while active. Each of the three channel records should report canSpeed 500 and canDataSpeed 5000 during the test. The values are in kbit/s.
5. Look for increasing totalRxCnt and nonempty CAN batches. The FD and BRS flags can be set by a configuration write alone. Zero frames at a confirmed setting do not establish why reception failed. No active diagnostics are sent to elicit traffic.

Stop on an unexpected safety mode, invalid board status, new bus errors, any outbound or forwarded traffic, controls permission or a failed return to baseline. If status is uncertain, end the session and power down the C3X before using another configuration. A log may end before capturing the final status.

## How the test works

The previous noOutput profile allowed CAN acknowledgments. This build requests only SILENT for all sessions, including startup and shutdown. In the matching [board source](https://github.com/FrogAi/FrogPilot/blob/017648a7b4e24775ee9f99e29c7321e12e93744a/panda/board/main.c#L80-L94), SILENT selects [hardware bus monitoring](https://github.com/FrogAi/FrogPilot/blob/017648a7b4e24775ee9f99e29c7321e12e93744a/panda/board/stm32h7/llfdcan.h#L141-L151). No native CAN send thread is started. The driver monitoring processes, controls code, signed board firmware and opendbc remain unchanged.

On a single TRES the daemon waits for full health packets, confirmed silent mode, healthy communications, an awake board and an active forced session. ForceOnroad and IsOnroad must be true and ForceOffroad false. It checks all three channels for the 500/2000 ISO baseline, no bus-off or warning state, and zero transmit and forwarding counts. It then requests 5000 on the data phase of all three channels because the adapter routing is unknown. There is no nominal speed change, bus scan or automatic rate search. This timing pair is an unverified hypothesis for the diagnostic connection.

The next report must confirm the setting. Failed confirmation, health loss or the end of the forced session triggers a return to 2000 on the changed channels when silent status and communications are confirmed. An unsuccessful restoration marks board status invalid. A native restart checks for leftover test rates. If the link or power is lost, software cannot guarantee an immediate restore. A real ignition indication may cause the existing manager to clear Force Onroad and end the test. No ignition indication is synthesized.

The regular power policy remains ignition-based outside a forced session. Without ignition, the forced wake requires a healthy silent board. The reports contain measured state, so a request can take a sample to appear. The data rate shown is firmware configuration readback, not an electrical measurement.

## Validation limits

The offline tests cover power policy, partial writes, startup recovery, lost communications, readback and an injected restoration failure. The executable contains no linked CAN send method. No connected-board test, external bus measurement or full safety certification was performed. For a controlled bench test use a compatible isolated, already functioning bus with independent evidence of traffic. A monitor alone supplies no acknowledgments.

## Build provenance and checks

The release branch launches the ARM64 executable directly. Source for this build is [FrogPilot 017648a7](https://github.com/FrogAi/FrogPilot/tree/017648a7b4e24775ee9f99e29c7321e12e93744a) with the adjacent pandad.cc, force_onroad_power.h, fd_session.h and health_lengths.patch changes. The original pandad.cc Git blob was 5f68517b958a4f72aaf9f866bb55c4313907b68b. The unmodified source rebuilt with matching public function names and imports, but was not byte-identical to the original release artifact. The modified build reproduced byte for byte from clean objects.

For a cross-build, work in a separate Linux checkout of that exact source. Overlay those four files and build_logging.sh in selfdrive/pandad. The script applies a checked patch to panda.cc in the build tree to reject truncated board reports. The script expects an isolated Ubuntu Focal sysroot under tools with Clang 10, GCC 9 AArch64 cross tools and C++ headers, ARM64 libusb and ZeroMQ development packages and their runtime dependencies. Provide Cap'n Proto 1.0.2 sources in capnproto-c++-1.0.2, native capnp and capnpc-c++ under host, and the matching ARM64 shared libraries under arm/.libs. Run bash selfdrive/pandad/build_logging.sh from that root. It writes a new executable in a separate build directory.

The shipped executable has SHA-256 `1aa9be126ec8b05660e6ad8b9e4890b5a788fececbea229fcce96dc72601e993`. It retains the original library list and search path with no new dynamic imports. QEMU resolved the libraries and ran the standalone power and rate tests. It did not run a live daemon with a connected board.

Run these offline checks from the logging branch root on Linux with a C++17 compiler and GNU binutils.

```sh
g++ -std=c++17 -Wall -Wextra -Werror -I. selfdrive/pandad/tests/test_force_onroad_power.cc -o /tmp/test_logging_power
/tmp/test_logging_power
g++ -std=c++17 -Wall -Wextra -Werror -I. selfdrive/pandad/tests/test_fd_session.cc -o /tmp/test_logging_fd
/tmp/test_logging_fd
python3 -B selfdrive/pandad/tests/test_logging_build.py
```

For rollback, the previous logging commit is bc524cc. Its noOutput mode allows CAN acknowledgments. Power-cycle off the vehicle before switching builds.
