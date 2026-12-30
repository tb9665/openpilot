#pragma once

namespace logging_power {

// Read live manager state. A pending toggle alone must not keep the board awake.
template <typename ParamStore>
bool forced_session_active(ParamStore &params) {
  return params.getBool("ForceOnroad") && params.getBool("IsOnroad") && !params.getBool("ForceOffroad");
}

// Use the reported mode, never assume that a safety request has taken effect.
// Only the forced wake needs this extra permission. Real ignition keeps its usual behavior.
template <typename Health>
bool power_save_desired(bool ignition, bool forced_session, bool no_output, bool comms_healthy, const Health &health) {
  const bool passive = no_output && comms_healthy && !health.controls_allowed_pkt &&
                       !health.heartbeat_lost_pkt && !health.faults_pkt;
  return !ignition && !(forced_session && passive);
}

}  // namespace logging_power
