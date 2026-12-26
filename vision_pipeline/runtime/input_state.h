#pragma once

#include <atomic>
#include <mutex>

class Config;
class MouseThread;
struct DetectionBuffer;

extern Config config;
extern std::mutex configMutex;
extern std::mutex inputDevicesMutex;
extern DetectionBuffer detectionBuffer;
extern MouseThread* globalMouseThread;
extern std::atomic<bool> trackinging;
extern std::atomic<bool> graphtrackingActive;
// The native menu owns operational input while it is the foreground UI.
extern std::atomic<bool> editorInputCaptured;
extern std::atomic<bool> Triggering;
extern std::atomic<bool> zooming;
extern std::atomic<bool> input_method_changed;
extern std::atomic<int> activeConfigProfile;
extern std::atomic<bool> overlayWantTextInput;
