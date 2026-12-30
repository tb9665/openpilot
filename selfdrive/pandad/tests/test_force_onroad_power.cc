#include "selfdrive/pandad/force_onroad_power.h"

#include <cassert>
#include <map>
#include <string>

struct TestParams {
  std::map<std::string, bool> values;
  bool getBool(const std::string &key) const { return values.at(key); }
};

struct TestHealth {
  bool controls_allowed_pkt = false;
  bool heartbeat_lost_pkt = false;
  unsigned int faults_pkt = 0;
};

int main() {
  TestHealth health;
  bool no_output = true;
  bool comms_healthy = true;
  TestParams params;
  auto save = [&](bool ignition) {
    return logging_power::power_save_desired(ignition, logging_power::forced_session_active(params),
                                             no_output, comms_healthy, health);
  };

  for (int flags = 0; flags < 512; ++flags) {
    no_output = !(flags & 16);
    comms_healthy = !(flags & 32);
    health = {bool(flags & 64), bool(flags & 128), unsigned(flags & 256)};
    params.values = {{"ForceOnroad", bool(flags & 1)}, {"IsOnroad", bool(flags & 2)}, {"ForceOffroad", bool(flags & 4)}};
    // Without ignition, only flags == 3 should keep the board awake.
    assert(save(bool(flags & 8)) == (!(flags & 8) && flags != 3));
  }

  health = {};
  comms_healthy = true;
  no_output = false;
  params.values = {{"ForceOnroad", true}, {"IsOnroad", false}, {"ForceOffroad", false}};
  assert(save(false));
  params.values["IsOnroad"] = true;
  assert(save(false));  // No confirmation yet.
  no_output = true;
  assert(!save(false));
  health.heartbeat_lost_pkt = true;
  assert(save(false));
  health.heartbeat_lost_pkt = false;
  assert(!save(false));
  params.values["ForceOffroad"] = true;
  assert(save(false));
  params.values["ForceOffroad"] = false;
  assert(!save(false));
  params.values["IsOnroad"] = false;
  assert(save(false));
  params.values["IsOnroad"] = true;
  params.values["ForceOnroad"] = false;
  assert(save(false));
  assert(!save(true));
}
