#include "plugin_stats.h"

const char* CollectPluginStats(const PluginInstance& plugin, std::vector<PluginStatRow>& rows) {
    rows.clear();

    if (plugin.fn_get_stats) {
        StewartStatItem items[128];
        for (auto& it : items) { it.name = nullptr; it.value = 0.0; it.text = nullptr; }
        int n = plugin.fn_get_stats(items, 128, (int)sizeof(StewartStatItem));
        if (n > 128) n = 128;
        for (int i = 0; i < n; i++) {
            if (!items[i].name) continue;
            PluginStatRow r;
            r.name = items[i].name;
            r.value = items[i].value;
            if (items[i].text) { r.has_text = true; r.text = items[i].text; }
            rows.push_back(r);
        }
        if (n >= 0) return "stream_api";
        rows.clear();
    }

    return "none";
}
