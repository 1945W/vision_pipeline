#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>

#include "imgui/imgui.h"
#include "cv_vision_pipeline.h"
#include "capture.h"
#include "virtual_camera.h"
#include "nodes/node_graph.h"
#include "overlay/config_dirty.h"
#include "overlay/draw_settings.h"
#include "overlay/node_editor.h"
#include "overlay/node_preview.h"
#include "path_utf8.h"
#include "overlay/overlay.h"
#include "runtime/input_state.h"
#include "runtime/thread_loops.h"

#include <algorithm>
#include <cfloat>
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

namespace
{
struct ModelChoice
{
    std::string label;
    std::string value;
};

std::vector<ModelChoice> findModels()
{
    std::vector<ModelChoice> models;
    std::error_code error;
    for (std::filesystem::directory_iterator it("models", error), end;
         !error && it != end; it.increment(error))
    {
        if (!it->is_regular_file(error) || it->path().extension() != ".onnx")
            continue;
        const auto name = vision_pipeline::utf8String(it->path().filename());
        models.push_back({name, name});
    }
    std::sort(models.begin(), models.end(),
        [](const ModelChoice& lhs, const ModelChoice& rhs) { return lhs.label < rhs.label; });
    return models;
}

void drawStatusCard(const char* id, const char* heading, const char* value,
    const char* detail, bool ready, float width)
{
    ImGui::BeginChild(id, ImVec2(width, 112.0f), ImGuiChildFlags_Borders);
    ImGui::TextColored(ready ? ImVec4(0.35f, 0.88f, 0.68f, 1.0f) :
        ImVec4(1.0f, 0.67f, 0.30f, 1.0f), "%s", ready ? "● READY" : "● CHECK");
    ImGui::TextUnformatted(heading);
    ImGui::TextWrapped("%s", value);
    ImGui::TextDisabled("%s", detail);
    ImGui::EndChild();
}

void cardHeading(const char* title, const char* subtitle)
{
    ImGui::TextUnformatted(title);
    ImGui::TextDisabled("%s", subtitle);
    ImGui::Separator();
    ImGui::Spacing();
}

bool combo(const char* label, int* value, const char* const* items, int count)
{
    ImGui::TextUnformatted(label);
    ImGui::SetNextItemWidth(-FLT_MIN);
    return ImGui::Combo((std::string("##") + label).c_str(), value, items, count);
}

template<typename T, typename Widget>
bool setting(T& value, Widget&& widget)
{
    return widget(&value);
}

NodeGraph::Preview currentVisionPreview(int& previewNode)
{
    const auto workspace = NodeGraph::service().workspaceMetadata();
    if (workspace.graphs.size() <= 3)
        return {};

    std::vector<int> requested;
    for (const auto& node : workspace.graphs[3].nodes)
        if (node.kind == NodeGraph::NodeKind::ImagePreview && !node.disabled && !node.bypassed)
            requested.push_back(NodeGraph::previewKey(3, node.id));
    NodeGraph::service().setPreviewNodes(requested);

    const auto telemetry = NodeGraph::service().telemetry();
    for (const auto& node : telemetry.graphs[3])
    {
        if (node.value.preview)
        {
            previewNode = NodeGraph::previewKey(3, node.nodeId);
            return node.value.preview;
        }
    }
    return {};
}

void readObjectDefaults(int& bodyClass, int& headClass, int& ObjectMode)
{
    const auto workspace = NodeGraph::service().workspaceMetadata();
    for (const auto& graph : workspace.graphs)
    {
        if (!graph.active || !graph.enabled)
            continue;
        for (const auto& node : graph.nodes)
        {
            if (node.kind != NodeGraph::NodeKind::Object &&
                node.kind != NodeGraph::NodeKind::ObjectTracker &&
                node.kind != NodeGraph::NodeKind::ObjectNearest &&
                node.kind != NodeGraph::NodeKind::ObjectAnchor &&
                node.kind != NodeGraph::NodeKind::trackingPoint)
                continue;
            const auto body = node.parameters.find("class_player");
            const auto head = node.parameters.find("class_head");
            const auto bodyOnly = node.parameters.find("disable_PrimaryTarget");
            if (body != node.parameters.end())
                bodyClass = static_cast<int>(body->second);
            if (head != node.parameters.end())
                headClass = static_cast<int>(head->second);
            if (bodyOnly != node.parameters.end() && bodyOnly->second != 0)
                ObjectMode = 1;
            else if (body != node.parameters.end() && head != node.parameters.end() &&
                static_cast<int>(body->second) == static_cast<int>(head->second))
                ObjectMode = 2;
            else
                ObjectMode = 0;
            return;
        }
    }
}
}

void draw_ally_panel()
{
    static std::vector<ModelChoice> models = findModels();
    static std::vector<std::string> cameras;
    static int bodyClass = 0;
    static int headClass = 1;
    static int ObjectMode = 0;
    static int previewNode = 0;
    static bool previewEnabled = false;
    static bool ObjectDefaultsRead = false;
    static std::string editError;

    if (!ObjectDefaultsRead)
    {
        ObjectMode = config.disable_PrimaryTarget ? 1 : 0;
        readObjectDefaults(bodyClass, headClass, ObjectMode);
        ObjectDefaultsRead = true;
    }

    bool configChanged = false;
    bool graphChanged = false;
    bool captureChanged = false;
    bool inputChanged = false;
    bool profileChanged = false;
    static int displayedProfile = 0;
    const int selectedProfile = activeConfigProfile.load();
    if (displayedProfile != 0 && displayedProfile != selectedProfile)
    {
        bodyClass = config.class_player;
        headClass = config.class_head;
        ObjectMode = config.disable_PrimaryTarget ? 1 : 0;
        configChanged = graphChanged = profileChanged = true;
    }
    displayedProfile = selectedProfile;

    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, ImVec2(12.0f, 9.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, ImVec2(12.0f, 12.0f));

    for (int i = 1; i <= 3; ++i)
    {
        if (i > 1)
            ImGui::SameLine();
        const bool active = activeConfigProfile.load() == i;
        if (active)
            ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
        if (ImGui::Button(("Profile " + std::to_string(i)).c_str()))
        {
            if (!active)
            {
                bool loaded = false;
                const Config previous = config;
                loaded = config.loadProfile(i);
                if (loaded && !config.sameInputDeviceSettings(previous))
                    inputChanged = true;
                if (loaded && (config.capture_method != previous.capture_method ||
                    config.capture_Object != previous.capture_Object ||
                    config.capture_window_title != previous.capture_window_title ||
                    config.capture_fps != previous.capture_fps ||
                    config.detection_resolution != previous.detection_resolution))
                    captureChanged = true;
                if (loaded && config.ai_model != previous.ai_model)
                    detector_model_changed = true;
                if (loaded)
                {
                    activeConfigProfile = i;
                    displayedProfile = i;
                    bodyClass = config.class_player;
                    headClass = config.class_head;
                    ObjectMode = config.disable_PrimaryTarget ? 1 : 0;
                    configChanged = graphChanged = profileChanged = true;
                }
            }
        }
        if (active)
            ImGui::PopStyleColor();
    }
    ImGui::SameLine();
    if (ImGui::Button("Save Profile"))
    {
        const int profile = activeConfigProfile.load();
        config.saveProfile(profile);
    }
    ImGui::SameLine();
    const char* stateText[] = {"Idle", "Target in FOV", "Locked / Deadzone"};
    const ImVec4 stateColor[] = {
        ImVec4(0.45f, 0.45f, 0.48f, 1.0f),
        ImVec4(0.20f, 0.72f, 0.36f, 1.0f),
        ImVec4(0.90f, 0.62f, 0.18f, 1.0f)
    };
    const int telemetryState = std::clamp(g_trackingTelemetryState.load(), 0, 2);
    ImGui::Text("Capture %.0f FPS  |  Inference %.0f FPS  |  E2E %.1f ms  |",
        static_cast<double>(captureFps.load()), g_inferenceFps.load(), g_endToEndLatencyMs.load());
    ImGui::SameLine();
    ImGui::TextColored(stateColor[telemetryState], "%s", stateText[telemetryState]);
    ImGui::Text("ROG Ally Control Panel");
    ImGui::TextDisabled("Capture, model, tracking tuning and MAKCU status at a glance.");

    if (ImGui::Button("Save Config", ImVec2(190.0f, 44.0f)))
    {
        OverlayConfig_SaveNow();
        NodeEditor_Flush();
    }
    ImGui::SameLine();
    if (ImGui::Button("Refresh model list", ImVec2(220.0f, 44.0f)))
        models = findModels();

    const float gap = ImGui::GetStyle().ItemSpacing.x;
    const float totalWidth = ImGui::GetContentRegionAvail().x;
    const float statusWidth = std::max(1.0f, (totalWidth - gap * 2.0f) / 3.0f);

    char captureValue[160]{};
    std::snprintf(captureValue, sizeof(captureValue), "%s  |  %d FPS",
        config.virtual_camera_name.c_str(), captureFps.load());
    char captureDetail[160]{};
    std::snprintf(captureDetail, sizeof(captureDetail), "%s  |  %d x %d",
        config.capture_method.c_str(), config.virtual_camera_width, config.virtual_camera_heigth);
    drawStatusCard("##capture_status", "Capture Card", captureValue, captureDetail,
        config.capture_method == "virtual_camera", statusWidth);
    ImGui::SameLine();

    std::string modelName = vision_pipeline::utf8String(std::filesystem::path(config.ai_model).filename());
    bool detectorReady = false;
    double inferenceMs = 0.0;
#ifdef USE_CUDA
    detectorReady = trt_detector.isInitialized();
    inferenceMs = trt_detector.lastInferenceTime.count();
#else
    if (dml_detector)
    {
        inferenceMs = dml_detector->lastInferenceTimeDML.count();
        detectorReady = dml_detector->isReady() || inferenceMs > 0.0;
    }
#endif
    char detectorDetail[160]{};
#ifdef USE_CUDA
    std::snprintf(detectorDetail, sizeof(detectorDetail), "TensorRT / GPU: %.2f ms",
        inferenceMs);
#else
    std::snprintf(detectorDetail, sizeof(detectorDetail), "DirectML / GPU: %.2f ms",
        inferenceMs);
#endif
    drawStatusCard("##detector_status", "Detector", modelName.c_str(),
        detectorDetail, detectorReady, statusWidth);
    ImGui::SameLine();

    bool makcuConnected = false;
    bool makcuMoved = false;
    bool makcuMoveOk = false;
    {
        std::lock_guard<std::mutex> lock(inputDevicesMutex);
        if (makcuSerial)
        {
            makcuConnected = makcuSerial->isOpen();
            makcuMoved = makcuSerial->hasSentMove();
            makcuMoveOk = makcuSerial->lastMoveSucceeded();
        }
    }
    char makcuDetail[160]{};
    std::snprintf(makcuDetail, sizeof(makcuDetail), "%s  |  Last move: %s",
        config.makcu_port.c_str(), !makcuMoved ? "not sent" : makcuMoveOk ? "sent" : "failed");
    drawStatusCard("##makcu_status", "MAKCU Serial", config.input_method.c_str(),
        makcuDetail, makcuConnected, statusWidth);

    ImGui::Spacing();
    const float columnWidth = std::max(1.0f, (totalWidth - gap * 2.0f) / 3.0f);
    ImGui::BeginChild("##capture_model_card", ImVec2(columnWidth, 520.0f),
        ImGuiChildFlags_Borders);
    cardHeading("Capture & Model", "Select the capture source and active detection model.");

    const char* captureMethods[] = {"virtual_camera", "duplication_api", "winrt", "udp_capture"};
    int captureMethod = 0;
    for (int i = 0; i < IM_ARRAYSIZE(captureMethods); ++i)
        if (config.capture_method == captureMethods[i])
            captureMethod = i;
    if (combo("Capture method", &captureMethod, captureMethods, IM_ARRAYSIZE(captureMethods)))
    {
        config.capture_method = captureMethods[captureMethod];
        captureChanged = configChanged = graphChanged = true;
    }

    if (cameras.empty())
    {
        cameras = VirtualCameraCapture::GetAvailableVirtualCameras();
        if (cameras.empty())
            cameras.push_back(config.virtual_camera_name.empty() ? "None" : config.virtual_camera_name);
    }
    if (std::find(cameras.begin(), cameras.end(), config.virtual_camera_name) == cameras.end())
        cameras.insert(cameras.begin(), config.virtual_camera_name);
    std::vector<const char*> cameraItems;
    for (const auto& camera : cameras)
        cameraItems.push_back(camera.c_str());
    int cameraIndex = 0;
    for (int i = 0; i < static_cast<int>(cameras.size()); ++i)
        if (cameras[i] == config.virtual_camera_name)
            cameraIndex = i;
    if (combo("Camera", &cameraIndex, cameraItems.data(), static_cast<int>(cameraItems.size())))
    {
        config.virtual_camera_name = cameras[cameraIndex];
        captureChanged = configChanged = graphChanged = true;
    }

    const char* fpsValues[] = {"60 FPS", "120 FPS"};
    int fpsIndex = config.capture_fps >= 100 ? 1 : 0;
    if (combo("Capture FPS", &fpsIndex, fpsValues, IM_ARRAYSIZE(fpsValues)))
    {
        config.capture_fps = fpsIndex == 1 ? 120 : 60;
        captureChanged = configChanged = graphChanged = true;
    }

    const char* resolutionValues[] = {"1280 x 720 (120 FPS)", "1920 x 1080 (60 FPS)"};
    int resolutionIndex = (config.virtual_camera_width == 1280 && config.virtual_camera_heigth == 720) ? 0 : 1;
    if (combo("Resolution", &resolutionIndex, resolutionValues, IM_ARRAYSIZE(resolutionValues)))
    {
        if (resolutionIndex == 0)
        {
            config.virtual_camera_width = 1280;
            config.virtual_camera_heigth = 720;
        }
        else
        {
            config.virtual_camera_width = 1920;
            config.virtual_camera_heigth = 1080;
        }
        captureChanged = configChanged = graphChanged = true;
    }

    std::vector<const char*> modelItems;
    for (const auto& model : models)
        modelItems.push_back(model.label.c_str());
    std::string selectedModel = vision_pipeline::utf8String(std::filesystem::path(config.ai_model).filename());
    int modelIndex = -1;
    for (int i = 0; i < static_cast<int>(models.size()); ++i)
        if (models[i].label == selectedModel)
            modelIndex = i;
    ImGui::TextUnformatted("ONNX model");
    ImGui::SetNextItemWidth(-FLT_MIN);
    const char* modelPreview = modelIndex >= 0 ? models[modelIndex].label.c_str() :
        (selectedModel.empty() ? "Choose model..." : selectedModel.c_str());
    if (ImGui::BeginCombo("##ally_model", modelPreview))
    {
        for (int i = 0; i < static_cast<int>(models.size()); ++i)
        {
            const bool selected = i == modelIndex;
            if (ImGui::Selectable(models[i].label.c_str(), selected))
            {
                config.ai_model = models[i].value;
                configChanged = graphChanged = true;
            }
            if (selected)
                ImGui::SetItemDefaultFocus();
        }
        if (models.empty())
            ImGui::TextDisabled("No .onnx files found in models/.");
        ImGui::EndCombo();
    }

    bool newPreviewEnabled = previewEnabled;
    if (ImGui::Checkbox("Live Preview (Vision graph)", &newPreviewEnabled))
    {
        previewEnabled = newPreviewEnabled;
        if (!previewEnabled)
            NodeGraph::service().setPreviewNodes({});
    }
    if (previewEnabled)
    {
        const auto preview = currentVisionPreview(previewNode);
        const ImVec2 available = ImGui::GetContentRegionAvail();
        if (preview && preview->width > 0 && preview->height > 0)
        {
            const float scale = std::min(available.x / preview->width,
                300.0f / preview->height);
            const ImVec2 imageSize(preview->width * scale, preview->height * scale);
            const ImVec2 imagePosition = ImGui::GetCursorScreenPos();
            ImGui::Image(NodePreview::texture(previewNode, preview, g_pd3dDevice,
                g_pd3dDeviceContext), imageSize);
            ImGui::GetWindowDrawList()->AddCircle(
                ImVec2(imagePosition.x + imageSize.x * 0.5f,
                    imagePosition.y + imageSize.y * 0.5f),
                std::min(imageSize.x, imageSize.y) * 0.22f,
                IM_COL32(84, 210, 255, 220), 48, 2.0f);
        }
        else
            ImGui::TextWrapped("Add an Image Preview node to the Vision graph and connect the desired frame output.");
    }
    ImGui::EndChild();
    ImGui::SameLine();

    ImGui::BeginChild("##tracking_speed_card", ImVec2(columnWidth, 520.0f),
        ImGuiChildFlags_Borders);
    cardHeading("tracking & Speed", "Large controls apply directly to active graph workflows.");

    if (ImGui::Checkbox("Automatic tracking", &config.auto_tracking))
        configChanged = graphChanged = true;
    ImGui::Separator();
    ImGui::TextUnformatted("Sensitivity");
    ImGui::TextUnformatted("Horizontal FOV");
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderInt("##fovX", &config.fovX, 1, 179))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted("Vertical FOV");
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderInt("##fovY", &config.fovY, 1, 179))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted("Minimum speed");
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##minSpeed", &config.minSpeedMultiplier, 0.01f, 20.0f, "%.2f"))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted("Maximum speed");
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##maxSpeed", &config.maxSpeedMultiplier, 0.01f, 20.0f, "%.2f"))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted("Prediction (seconds)");
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##prediction", &config.predictionInterval, 0.0f, 1.5f, "%.3f"))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted("Tracking Smoothing");
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##trackingSmoothing", &config.tracking_smoothing, 0.0f, 20.0f, "%.2f"))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted("Target Center Deadzone (px)");
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##targetDeadzone", &config.target_deadzone, 0.0f, 20.0f, "%.1f"))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted("X/Y Axis Sensitivity Ratio");
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderInt("##xyRatio", &config.xy_ratio, 0, 100))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted("Velocity Prediction Lead");
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderInt("##predictionLead", &config.prediction_lead, 0, 100))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted("Sticky Lock (Confidence Hysteresis)");
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderInt("##stickyLock", &config.sticky_lock, 0, 100))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted("Target Switch Delay (ms)");
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::InputInt("##targetSwitchDelay", &config.target_switch_delay_ms, 1, 10))
    {
        config.target_switch_delay_ms = std::clamp(config.target_switch_delay_ms, 0, 5000);
        configChanged = graphChanged = true;
    }
    ImGui::TextUnformatted("Body offset");
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##bodyOffset", &config.body_y_offset, 0.0f, 1.0f, "%.2f"))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted("Head offset");
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##headOffset", &config.head_y_offset, 0.0f, 1.0f, "%.2f"))
        configChanged = graphChanged = true;

    const char* ObjectModes[] = {"Body + head", "Body only", "Head only"};
    ObjectMode = std::clamp(ObjectMode, 0, 2);
    if (combo("Object bone", &ObjectMode, ObjectModes, IM_ARRAYSIZE(ObjectModes)))
    {
        config.disable_PrimaryTarget = ObjectMode == 1;
        configChanged = graphChanged = true;
    }
    if (ImGui::SliderInt("Body class ID", &bodyClass, 0, 1000))
        configChanged = graphChanged = true;
    if (ImGui::SliderInt("Head class ID", &headClass, 0, 1000))
        configChanged = graphChanged = true;
    ImGui::EndChild();
    ImGui::SameLine();

    ImGui::BeginChild("##makcu_input_card", ImVec2(columnWidth, 520.0f),
        ImGuiChildFlags_Borders);
    cardHeading("MAKCU Input", "Medius/KMBox serial commands and connection controls.");
    const char* inputMethods[] = {
        "WIN32", "GHUB", "RAZER", "ARDUINO", "RP2350",
        "TEENSY41", "TEENSY41_HID", "KMBOX_NET", "KMBOX_A", "MAKCU"
    };
    int inputIndex = 0;
    for (int i = 0; i < IM_ARRAYSIZE(inputMethods); ++i)
        if (config.input_method == inputMethods[i])
            inputIndex = i;
    if (combo("Input method", &inputIndex, inputMethods, IM_ARRAYSIZE(inputMethods)))
    {
        config.input_method = inputMethods[inputIndex];
        inputChanged = configChanged = true;
    }

    std::vector<std::string> ports{"COM0 (Auto)"};
    for (int i = 1; i <= 30; ++i)
        ports.push_back("COM" + std::to_string(i));
    std::vector<const char*> portItems;
    for (const auto& port : ports)
        portItems.push_back(port.c_str());
    int portIndex = config.makcu_port == "COM0" ? 0 : 1;
    for (int i = 1; i < static_cast<int>(ports.size()); ++i)
        if (ports[i] == config.makcu_port)
            portIndex = i;
    if (combo("MAKCU COM port", &portIndex, portItems.data(), static_cast<int>(portItems.size())))
    {
        config.makcu_port = portIndex == 0 ? "COM0" : ports[portIndex];
        inputChanged = configChanged = true;
    }

    if (ImGui::Button("Reconnect MAKCU", ImVec2(-FLT_MIN, 44.0f)))
        inputChanged = true;
    if (ImGui::Button("Test Move  (km.move 150,0)", ImVec2(-FLT_MIN, 44.0f)))
    {
        std::lock_guard<std::mutex> lock(inputDevicesMutex);
        if (makcuSerial && makcuSerial->isOpen())
            makcuSerial->move(150, 0);
    }

    ImGui::TextWrapped("The test sends a horizontal movement of 150 counts.");
    ImGui::EndChild();

    if (configChanged)
        OverlayConfig_MarkDirty();
    if (captureChanged)
        capture_method_changed = true;
    if (inputChanged)
        input_method_changed = true;
    if (graphChanged)
    {
        if (NodeEditor_ApplyAllyPanelSettings(config, bodyClass, headClass,
                ObjectMode, editError))
        {
            editError.clear();
        }
        if (profileChanged)
            OverlayConfig_MarkDirty();
    }

    if (!editError.empty())
    {
        ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.3f, 1.0f), "%s", editError.c_str());
    }

    ImGui::PopStyleVar(2);
}
