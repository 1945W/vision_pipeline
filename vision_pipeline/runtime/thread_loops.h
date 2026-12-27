#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

#include "trackerTarget.h"

class MouseThread;
class Game_overlay;

extern Game_overlay* gameOverlayPtr;
extern std::thread gameOverlayThread;
extern std::atomic<bool> gameOverlayShouldExit;

extern std::mutex g_trackerDebugMutex;
extern std::vector<TrackDebugInfo> g_trackerDebugTracks;
extern int g_trackerLockedId;
extern std::atomic<double> g_inferenceFps;
extern std::atomic<double> g_endToEndLatencyMs;
extern std::atomic<double> g_captureToControlMs;
extern std::atomic<double> g_deviceWriteMs;
extern std::atomic<double> g_deviceWriteEmaMs;
extern std::atomic<double> g_deviceDispatchMs;
extern std::atomic<std::int64_t> g_latencySampleTimestampMs;
extern std::atomic<bool> g_latencyIsStale;
extern std::atomic<std::uint64_t> g_mouseQueueDropped;
extern std::atomic<std::size_t> g_mouseQueueDepth;
extern std::atomic<double> g_captureStageMs;
extern std::atomic<double> g_preprocessStageMs;
extern std::atomic<double> g_inferenceStageMs;
extern std::atomic<double> g_postprocessStageMs;
extern std::atomic<double> g_trackingStageMs;
extern std::atomic<int> g_trackingTelemetryState;

void mouseThreadFunction(MouseThread& mouseThread);
void gameOverlayRenderLoop();
