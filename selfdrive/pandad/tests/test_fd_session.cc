#include "selfdrive/pandad/fd_session.h"


#include <array>
#include <cassert>
#include <utility>
#include <vector>

using namespace logging_power;
struct Channel {
  uint16_t can_speed, can_data_speed;
  bool canfd_enabled, brs_enabled, canfd_non_iso;
  bool bus_off, error_warning, error_passive;
  uint32_t total_tx_cnt, total_fwd_cnt;
};
using Channels = std::array<Channel, 3>;
using Writes = std::vector<std::pair<uint16_t, uint16_t>>;
const Writes start{{0, 5000}, {1, 5000}, {2, 5000}};
const Writes stop{{0, 2000}, {1, 2000}, {2, 2000}};

struct Board {
  Writes writes;
  bool connected = true;
  int fail_after = -1;
  bool comms_healthy() const { return connected; }
  void set_data_speed_kbps(uint16_t bus, uint16_t rate) {
    assert(connected);
    writes.emplace_back(bus, rate);
    if (int(writes.size()) == fail_after) connected = false;
  }
};

Channels channels(uint16_t rate) {
  Channels result{};
  for (auto &ch : result) {
    ch.can_speed = 500;
    ch.can_data_speed = rate;
    ch.canfd_enabled = ch.brs_enabled = rate == 5000;
  }
  return result;
}

int main() {
  const Channels before = channels(2000), after = channels(5000);
  for (int mask = 0; mask < 32; ++mask) {
    Board b;
    b.connected = mask & 1;
    FdSession s;
    s.update(b, before, mask & 2, mask & 4, mask & 8, mask & 16);
    assert(b.writes == (mask == 31 ? start : Writes{}));
  }
  for (int condition = 0; condition < 8; ++condition) {
    Board b;
    FdSession s;
    auto ch = before;
    switch (condition) {
      case 0: ch[0].can_speed = 250; break;
      case 1: ch[1].canfd_non_iso = true; break;
      case 2: ch[2].bus_off = true; break;
      case 3: ch[2].error_passive = true; break;
      case 4: ch[1].error_warning = true; break;
      case 5: ch[1].total_tx_cnt = 1; break;
      case 6: ch[0].total_fwd_cnt = 1; break;
      case 7: ch[1].can_data_speed = 1000; break;
    }
    s.update(b, ch, true, true, true, true);
    assert(b.writes.empty());
  }
  Board b;
  FdSession s;
  auto tick = [&](const Channels &ch, bool forced, bool silent = true, bool healthy = true) {
    b.writes.clear();
    s.update(b, ch, silent, healthy, forced, true);
    return b.writes;
  };
  assert(tick(before, false).empty());
  assert(tick(before, true) == start);
  assert(s.phase() == Phase::verifying);
  for (int i = 0; i < 1000; ++i) assert(tick(after, true).empty());
  assert(s.phase() == Phase::active);
  assert(tick(after, false) == stop);
  assert(tick(before, false).empty() && s.phase() == Phase::idle);

  // Partial or missing confirmation causes rollback, with no retry during this session.
  assert(tick(before, true) == start);
  auto partial = after;
  partial[1] = before[1];
  const Writes undo_partial{{0, 2000}, {2, 2000}};
  assert(tick(partial, true) == undo_partial);
  assert(tick(before, true).empty() && s.phase() == Phase::blocked);
  assert(tick(before, true).empty());
  assert(tick(before, false).empty());
  assert(tick(before, true) == start);
  auto flags_missing = after;
  flags_missing[2].brs_enabled = false;
  assert(tick(flags_missing, true) == stop);
  assert(tick(after, true).empty() && s.phase() == Phase::failed);
  assert(tick(after, false).empty());

  // A restart at 5 Mbit/s must restore the baseline before starting a fresh test.
  s = FdSession{};
  assert(tick(after, true, false).empty());
  assert(tick(after, true) == stop);
  assert(tick(before, false).empty());
  assert(tick(before, true) == start);
  assert(tick(after, true, true, false) == stop);
  assert(tick(before, false).empty());
  b.fail_after = 1;
  assert(tick(before, true) == Writes({{0, 5000}}));
  auto lost = before;
  lost[0] = after[0];
  assert(tick(lost, true).empty());
  b.connected = true;
  b.fail_after = -1;
  assert(tick(lost, true, false).empty());
  assert(tick(lost, true) == Writes({{0, 2000}}));
  assert(tick(before, true).empty());
}
