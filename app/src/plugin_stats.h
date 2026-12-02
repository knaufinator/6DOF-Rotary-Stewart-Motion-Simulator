#pragma once
/*
 * Plugin counters for the control verb plugin_stats.
 *
 * Two sources:
 *   "stream_api"  the plugin exports stewart_plugin_get_stats (plugin_stream.h)
 *   "none"        it does not; only the host counters exist
 *
 * No dependency on App or cJSON, so it is unit tested with the real DLL.
 */
#include "plugin_manager.h"
#include <string>
#include <vector>

struct PluginStatRow {
    std::string name;
    double      value = 0.0;
    bool        has_text = false;
    std::string text;
};

// Fills rows (cleared first) and returns the source name. Call it on the
// thread that calls the plugin's process(), for the ACTIVE plugin only.
const char* CollectPluginStats(const PluginInstance& plugin, std::vector<PluginStatRow>& rows);
