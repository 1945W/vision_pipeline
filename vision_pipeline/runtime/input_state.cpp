#include "input_state.h"

std::atomic<double> g_endToEndLatencyMs{0.0};
std::atomic<double> g_deviceWriteMs{0.0};
std::atomic<double> g_deviceWriteEmaMs{0.0};
std::atomic<double> g_deviceDispatchMs{0.0};
std::atomic<std::int64_t> g_latencySampleTimestampMs{0};
std::atomic<std::size_t> g_mouseQueueDepth{0};
std::atomic<std::uint64_t> g_mouseQueueDropped{0};
std::atomic<std::uint64_t> g_previewFramesReplaced{0};
std::atomic<std::uint64_t> g_dmlPendingFramesReplaced{0};
std::atomic<std::uint64_t> g_esp32QueueDropped{0};
