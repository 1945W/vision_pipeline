#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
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

extern std::atomic<double> g_endToEndLatencyMs;
extern std::atomic<double> g_deviceWriteMs;
extern std::atomic<double> g_deviceWriteEmaMs;
extern std::atomic<double> g_deviceDispatchMs;
extern std::atomic<std::int64_t> g_latencySampleTimestampMs;
extern std::atomic<std::size_t> g_mouseQueueDepth;
extern std::atomic<std::uint64_t> g_mouseQueueDropped;
extern std::atomic<std::uint64_t> g_previewFramesReplaced;
extern std::atomic<std::uint64_t> g_dmlPendingFramesReplaced;
extern std::atomic<std::uint64_t> g_esp32QueueDropped;
