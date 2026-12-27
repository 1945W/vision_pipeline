#pragma once

// Call while holding configMutex, on the overlay/ImGui thread.
void OverlayConfig_MarkDirty();
void OverlayConfig_TrySave(const char* filename = "config.ini");
void OverlayConfig_SaveNow(const char* filename = "config.ini");
bool OverlayConfig_SaveExplicit(const char* filename = "config.ini");
bool OverlayConfig_RestoreBackup(const char* filename = "config.ini");
