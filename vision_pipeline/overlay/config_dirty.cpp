#include "overlay/config_dirty.h"

#include "config.h"
#include "imgui/imgui.h"

extern Config config;

namespace
{
    bool cfgDirty = false;
    bool hasBaseline = false;
    Config::SaveBaseline baseline;
    double cfgDirtyAt = 0.0;
    constexpr double kSaveDelaySec = 0.35;

    bool ensureBaseline(const char* filename)
    {
        if (hasBaseline)
            return true;
        hasBaseline = config.captureSaveBaseline(baseline, filename ? filename : "config.ini");
        return hasBaseline;
    }
}

void OverlayConfig_MarkDirty()
{
    cfgDirty = true;
    cfgDirtyAt = ImGui::GetTime();
}

void OverlayConfig_TrySave(const char* filename)
{
    if (!cfgDirty)
        return;

    const double now = ImGui::GetTime();
    if ((now - cfgDirtyAt) < kSaveDelaySec)
        return;

    if (ImGui::IsAnyItemActive())
        return;

    if (ensureBaseline(filename) && config.saveConfigWithBaseline(baseline, filename ? filename : "config.ini"))
        cfgDirty = false;
}

void OverlayConfig_SaveNow(const char* filename)
{
    if (!cfgDirty)
        return;

    if (ensureBaseline(filename) && config.saveConfigWithBaseline(baseline, filename ? filename : "config.ini"))
        cfgDirty = false;
}

bool OverlayConfig_SaveExplicit(const char* filename)
{
    if (!ensureBaseline(filename) ||
        !config.saveConfigWithBackup(baseline, filename ? filename : "config.ini"))
        return false;
    cfgDirty = false;
    hasBaseline = false;
    baseline = {};
    return true;
}

bool OverlayConfig_RestoreBackup(const char* filename)
{
    if (!config.restoreConfigBackup(filename ? filename : "config.ini"))
        return false;
    cfgDirty = false;
    hasBaseline = false;
    baseline = {};
    return true;
}
