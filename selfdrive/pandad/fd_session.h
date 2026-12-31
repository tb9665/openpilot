#pragma once

#include <cstdint>

namespace logging_power {

// Rates in kbit/s. Preserve nominal timing. The data phase is a test hypothesis.
constexpr uint16_t kNominal = 500;
constexpr uint16_t kDefaultData = 2000;
constexpr uint16_t kTestData = 5000;

enum class Phase { idle, verifying, active, restoring, blocked, failed };

class FdSession {
public:
  Phase phase() const { return state; }

  // Each tick uses the board's most recent report, never the requested values.
  // Changes are limited to one TRES in confirmed silent mode. A failed test
  // cannot retry until Force Onroad has ended and the baseline is confirmed.
  template <typename Board, typename Channels>
  void update(Board &board, const Channels &channels, bool silent, bool healthy, bool forced, bool awake) {
    if (state == Phase::failed) return;
    if (!silent || !board.comms_healthy()) {
      if (state != Phase::idle) state = Phase::blocked;
      return;
    }

    bool baseline = true;
    bool configured = true;
    bool compatible = true;
    for (const auto &bus : channels) {
      baseline &= bus.can_data_speed == kDefaultData;
      configured &= bus.can_data_speed == kTestData && bus.canfd_enabled && bus.brs_enabled;
      compatible &= bus.can_speed == kNominal && !bus.canfd_non_iso &&
                    (bus.can_data_speed == kDefaultData || bus.can_data_speed == kTestData);
      healthy &= !bus.bus_off && !bus.error_warning && !bus.error_passive &&
                 !bus.total_tx_cnt && !bus.total_fwd_cnt;
    }
    if (state == Phase::restoring) {
      state = !baseline ? Phase::failed : (forced ? Phase::blocked : Phase::idle);
      return;
    }

    const bool eligible = forced && healthy && compatible && awake;
    if (eligible && state == Phase::idle && baseline) {
      state = Phase::verifying;
      for (uint16_t bus = 0; bus < channels.size(); ++bus) {
        if (!board.comms_healthy()) break;
        board.set_data_speed_kbps(bus, kTestData);
      }
      return;
    }
    if (eligible && (state == Phase::verifying || state == Phase::active) && configured) {
      state = Phase::active;
      return;
    }
    // Also recover a stale or partial test after a native daemon restart.
    if (!baseline && compatible) {
      state = Phase::restoring;
      for (uint16_t bus = 0; bus < channels.size(); ++bus) {
        if (!board.comms_healthy()) break;
        if (channels[bus].can_data_speed == kTestData) board.set_data_speed_kbps(bus, kDefaultData);
      }
    } else if (!forced && baseline) {
      state = Phase::idle;
    } else if (state != Phase::idle || !healthy || !compatible) {
      state = Phase::blocked;
    }
  }

private:
  Phase state = Phase::idle;
};

}  // namespace logging_power
