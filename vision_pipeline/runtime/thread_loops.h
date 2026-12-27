#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

#include "runtime/input_state.h"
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
extern std::atomic<double> g_captureToControlMs;
extern std::atomic<bool> g_latencyIsStale;
extern std::atomic<double> g_captureStageMs;
extern std::atomic<double> g_preprocessStageMs;
extern std::atomic<double> g_inferenceStageMs;
extern std::atomic<double> g_postprocessStageMs;
extern std::atomic<double> g_trackingStageMs;
extern std::atomic<int> g_trackingTelemetryState;

void mouseThreadFunction(MouseThread& mouseThread);
void gameOverlayRenderLoop();
