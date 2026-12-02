#pragma once
/*
 * ENGINE M0: r14_open's arguments -> R14LinkConfig, the same keys and defaults as the app's control server
 * (src/control_server.cpp, "r14_open"), plus sim_profile (the simulated build-43 profile board). A copy for now so that the
 * app's control_server.cpp stays untouched on this branch; M4 makes the app call this one (docs/ENGINE_ARCHITECTURE.md).
 * Also the compact r14_status JSON (the app's field names; a subset).
 */
#include "r14_link.h"
#include <string>

struct cJSON;

namespace eng {

// False and err on a malformed argument (nothing opened). The port rule is the caller's (EngineCore).
bool r14_config_from_json(cJSON* a, R14LinkConfig& c, std::string& err);
// The link status with the app's r14_status field names (state, why, port, open, simulated, dry, gate, token, homed,
// needs_home, build_line, sent_raw, ... profile_*). The caller owns the object.
cJSON* r14_status_json(const R14LinkStatus& s);

}  // namespace eng
