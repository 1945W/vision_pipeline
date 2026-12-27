#include "runtime/thread_loops.h"
#include "Game_overlay.h"
#include "runtime/input_state.h"

Game_overlay* gameOverlayPtr = nullptr;
std::thread gameOverlayThread;
std::atomic<bool> gameOverlayShouldExit(false);

std::mutex g_trackerDebugMutex;
std::vector<TrackDebugInfo> g_trackerDebugTracks;
int g_trackerLockedId = -1;
std::atomic<double> g_inferenceFps{0.0};
std::atomic<double> g_endToEndLatencyMs{0.0};
std::atomic<double> g_captureToControlMs{0.0};
std::atomic<double> g_deviceWriteMs{0.0};
std::atomic<double> g_deviceWriteEmaMs{0.0};
std::atomic<double> g_deviceDispatchMs{0.0};
std::atomic<std::int64_t> g_latencySampleTimestampMs{0};
std::atomic<bool> g_latencyIsStale{true};
std::atomic<std::uint64_t> g_mouseQueueDropped{0};
std::atomic<std::size_t> g_mouseQueueDepth{0};
std::atomic<double> g_captureStageMs{0.0};
std::atomic<double> g_preprocessStageMs{0.0};
std::atomic<double> g_inferenceStageMs{0.0};
std::atomic<double> g_postprocessStageMs{0.0};
std::atomic<double> g_trackingStageMs{0.0};
std::atomic<int> g_trackingTelemetryState{0};
std::atomic<int> activeConfigProfile{1};
std::atomic<bool> overlayWantTextInput{false};
