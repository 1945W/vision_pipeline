#define WIN32_LEAN_AND_MEAN
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>
#include <commdlg.h>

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
#include "mcp/application_control.h"
#include "runtime/input_state.h"
#include "runtime/thread_loops.h"

#include <algorithm>
#include <cfloat>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <initializer_list>
#include <string>
#include <vector>

namespace
{
bool previewEnabled = false;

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
        auto extension = vision_pipeline::utf8String(it->path().extension());
        std::transform(extension.begin(), extension.end(), extension.begin(),
            [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
        if (!it->is_regular_file(error) || (extension != ".onnx"
#ifdef USE_CUDA
            && extension != ".engine"
#endif
            ))
            continue;
        const auto name = vision_pipeline::utf8String(it->path().filename());
        models.push_back({name, name});
    }
    std::sort(models.begin(), models.end(),
        [](const ModelChoice& lhs, const ModelChoice& rhs) { return lhs.label < rhs.label; });
    return models;
}

bool selectModel(std::string& path)
{
    wchar_t fileName[32768]{};
    OPENFILENAMEW dialog{};
    dialog.lStructSize = sizeof(dialog);
    dialog.lpstrFile = fileName;
    dialog.nMaxFile = static_cast<DWORD>(sizeof(fileName) / sizeof(fileName[0]));
#ifdef USE_CUDA
    dialog.lpstrFilter = L"Models (*.onnx;*.engine)\0*.onnx;*.engine\0\0";
#else
    dialog.lpstrFilter = L"ONNX Models (*.onnx)\0*.onnx\0\0";
#endif
    dialog.nFilterIndex = 1;
    dialog.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
    if (!GetOpenFileNameW(&dialog))
        return false;
    path = vision_pipeline::utf8String(std::filesystem::path(fileName));
    return !path.empty();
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

bool fitsSameLine(const char* label)
{
    const float right = ImGui::GetCursorScreenPos().x + ImGui::GetContentRegionAvail().x;
    return ImGui::GetItemRectMax().x + ImGui::GetStyle().ItemSpacing.x +
        ImGui::CalcTextSize(label).x + 2.0f * ImGui::GetStyle().FramePadding.x <= right;
}

template<typename T, typename Widget>
bool setting(T& value, Widget&& widget)
{
    return widget(&value);
}

bool searchMatches(const std::string& query, std::initializer_list<const char*> terms)
{
    if (query.empty())
        return true;
    for (const char* term : terms)
    {
        std::string normalized(term);
        std::transform(normalized.begin(), normalized.end(), normalized.begin(),
            [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
        if (normalized.find(query) != std::string::npos)
            return true;
    }
    return false;
}

NodeGraph::Preview currentVisionPreview(int& previewNode)
{
    const auto workspace = NodeGraph::service().workspaceMetadata();
    std::vector<int> requested;
    for (std::size_t graph = 0; graph < workspace.graphs.size(); ++graph)
        if (workspace.graphs[graph].active && workspace.graphs[graph].enabled &&
            workspace.graphs[graph].kind == NodeGraph::GraphKind::Vision)
            for (const auto& node : workspace.graphs[graph].nodes)
                if (node.kind == NodeGraph::NodeKind::ImagePreview && !node.disabled && !node.bypassed)
                    requested.push_back(NodeGraph::previewKey(static_cast<int>(graph), node.id));
    NodeGraph::service().setPreviewNodes(requested);

    const auto telemetry = NodeGraph::service().telemetry();
    for (std::size_t graph = 0; graph < telemetry.graphs.size(); ++graph)
        for (const auto& node : telemetry.graphs[graph])
        {
            const int key = NodeGraph::previewKey(static_cast<int>(graph), node.nodeId);
            if (node.value.preview && std::find(requested.begin(), requested.end(), key) != requested.end())
            {
                previewNode = key;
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

void AllyPanel_LeavePreview()
{
    if (previewEnabled)
        NodeGraph::service().setPreviewNodes({});
}

void draw_ally_panel()
{
    draw_ally_page(AllyPage::All);
}

void draw_ally_page(AllyPage page)
{
    const bool russian = config.language == "Русский";
    const auto tr = [russian](const char* english, const char* russianText)
    {
        return russian ? russianText : english;
    };
    static std::vector<ModelChoice> models = findModels();
    static std::vector<std::string> cameras;
    static int bodyClass = 0;
    static int headClass = 1;
    static int ObjectMode = 0;
    static int previewNode = 0;
    static bool ObjectDefaultsRead = false;
    static std::string editError;
    static char settingsSearch[128]{};
    const auto show = [page](AllyPage section) { return page == AllyPage::All || page == section; };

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

    const bool compact = page == AllyPage::Graph;
    ImGui::PushStyleVar(ImGuiStyleVar_FramePadding, compact ? ImVec2(8.0f, 4.0f) : ImVec2(12.0f, 9.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_ItemSpacing, compact ? ImVec2(8.0f, 4.0f) : ImVec2(12.0f, 12.0f));

    for (int i = 1; i <= 3; ++i)
    {
        const std::string profileLabel = std::string(tr("Config Slot ", "Слот конфигурации ")) + std::to_string(i);
        if (i > 1 && fitsSameLine(profileLabel.c_str()))
            ImGui::SameLine();
        const bool active = activeConfigProfile.load() == i;
        if (active)
            ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
        if (ImGui::Button(profileLabel.c_str()))
        {
            if (!active)
            {
                bool loaded = false;
                const Config previous = config;
                loaded = config.loadProfile(i);
                if (loaded && !config.sameInputDeviceSettings(previous))
                    inputChanged = true;
                if (loaded)
                    captureChanged = true;
                if (loaded && config.capture_fps != previous.capture_fps)
                    capture_fps_changed = true;
                if (loaded && config.detection_resolution != previous.detection_resolution)
                    detection_resolution_changed = true;
                if (loaded && (config.ai_model != previous.ai_model || config.backend != previous.backend))
                    detector_model_changed = true;
                if (loaded)
                {
                    Overlay_ApplicationSettingsChanged(previous);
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
    if (fitsSameLine(tr("Save Config Slot", "Сохранить слот")))
        ImGui::SameLine();
    if (ImGui::Button(tr("Save Config Slot", "Сохранить слот")))
    {
        const int profile = activeConfigProfile.load();
        config.saveProfile(profile);
        NodeEditor_Flush();
    }
    ImGui::Spacing();
    ImGui::TextDisabled("%s", tr("Config Slots (1-3) are separate from Graph Calibration Profiles.",
        "Слоты конфигурации (1–3) отделены от калибровочных профилей графа."));
    const bool focusSearch = ImGui::GetIO().KeyCtrl && ImGui::IsKeyPressed(ImGuiKey_K, false);
    if (focusSearch)
        ImGui::SetKeyboardFocusHere();
    ImGui::SetNextItemWidth(-FLT_MIN);
    ImGui::InputTextWithHint("##settingsSearch",
        tr("Search settings (Ctrl+K)...", "Поиск настроек (Ctrl+K)..."),
        settingsSearch, sizeof(settingsSearch));
    std::string searchQuery(settingsSearch);
    std::transform(searchQuery.begin(), searchQuery.end(), searchQuery.begin(),
        [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
    const char* stateText[] = {
        tr("Idle", "Ожидание"), tr("Target in FOV", "Цель в зоне"), tr("Locked / Deadzone", "Заблокировано")
    };
    const ImVec4 stateColor[] = {
        ImVec4(0.45f, 0.45f, 0.48f, 1.0f),
        ImVec4(0.20f, 0.72f, 0.36f, 1.0f),
        ImVec4(0.90f, 0.62f, 0.18f, 1.0f)
    };
    const int telemetryState = std::clamp(g_trackingTelemetryState.load(), 0, 2);
    const int liveCaptureFps = captureFps.load();
    if (!compact)
    {
    if(g_latencyIsStale.load())
        ImGui::TextWrapped(tr("Capture %d FPS  |  Inference %.0f FPS  |  E2E --",
            "Захват %d FPS  |  Инференс %.0f FPS  |  Задержка --"),
            liveCaptureFps,g_inferenceFps.load());
    else
        ImGui::TextWrapped(tr("Capture %d FPS  |  Inference %.0f FPS  |  E2E %.1f ms",
            "Захват %d FPS  |  Инференс %.0f FPS  |  Задержка %.1f мс"),
            liveCaptureFps,g_inferenceFps.load(),g_endToEndLatencyMs.load());
    if (liveCaptureFps <= 0)
    {
        ImGui::TextColored(ImVec4(1.0f, 0.3f, 0.25f, 1.0f), "%s", tr("STALLED", "НЕТ КАДРОВ"));
    }
    ImGui::TextColored(stateColor[telemetryState], "%s",
        stateText[telemetryState]);
    }
    const char* inputStatus = tr("connection status unknown", "состояние подключения неизвестно");
    if (config.input_method == "WIN32")
        inputStatus = tr("connection status not applicable", "состояние подключения неприменимо");
    else if (config.input_method == "MAKCU")
    {
        std::lock_guard<std::mutex> lock(inputDevicesMutex);
        inputStatus = input_method_changed.load()
            ? tr("reconfiguration pending", "ожидается переподключение")
            : makcuSerial && makcuSerial->isOpen()
                ? tr("serial port open", "последовательный порт открыт")
                : tr("serial port closed", "последовательный порт закрыт");
    }
    ImGui::TextWrapped(tr("Input %s: %s", "Ввод %s: %s"), config.input_method.c_str(), inputStatus);
    if (compact)
    {
        if (g_latencyIsStale.load())
            ImGui::TextDisabled(tr("Cap %d | Inf %.0f | E2E --",
                "Захват %d | Инференс %.0f | Задержка --"),
                liveCaptureFps,g_inferenceFps.load());
        else
            ImGui::TextDisabled(tr("Cap %d | Inf %.0f | E2E %.1f ms",
                "Захват %d | Инференс %.0f | Задержка %.1f мс"),
                liveCaptureFps,g_inferenceFps.load(),g_endToEndLatencyMs.load());
    }
    static std::string explicitConfigStatus;
    if (ImGui::Button(tr("Save Config", "Сохранить конфигурацию"), ImVec2(0.0f, compact ? 0.0f : 44.0f)))
    {
        const bool saved = OverlayConfig_SaveExplicit();
        explicitConfigStatus = saved ? tr("Configuration saved.", "Конфигурация сохранена.") :
            tr("Could not save configuration.", "Не удалось сохранить конфигурацию.");
        if (saved) NodeEditor_Flush();
    }
    if (fitsSameLine(tr("Restore Backup", "Восстановить резервную копию")))
        ImGui::SameLine();
    if (ImGui::Button(tr("Restore Backup", "Восстановить резервную копию"), ImVec2(0.0f, compact ? 0.0f : 44.0f)))
    {
        const Config previous = config;
        const bool restored = OverlayConfig_RestoreBackup();
        explicitConfigStatus = restored ? tr("Backup restored.", "Резервная копия восстановлена.") :
            tr("Could not restore backup.", "Не удалось восстановить резервную копию.");
        if (restored)
        {
            configChanged = graphChanged = profileChanged = true;
            bodyClass = config.class_player;
            headClass = config.class_head;
            ObjectMode = config.disable_PrimaryTarget ? 1 : 0;
            Overlay_ApplicationSettingsChanged(previous);
            captureChanged = true;
            if (config.capture_fps != previous.capture_fps)
                capture_fps_changed = true;
            if (config.detection_resolution != previous.detection_resolution)
                detection_resolution_changed = true;
            detector_model_changed = true;
        }
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("%s", tr("Restoring also applies the restored quick settings to active workflows, replacing their corresponding custom values.",
            "Восстановление также применяет настройки к активным графам, заменяя соответствующие пользовательские значения."));
    if (!explicitConfigStatus.empty()) ImGui::TextDisabled("%s", explicitConfigStatus.c_str());
    if (show(AllyPage::NeuralNetwork) && ImGui::Button(tr("Refresh model list", "Обновить список моделей"), ImVec2(0.0f, 44.0f)))
        models = findModels();
    const float totalWidth = ImGui::GetContentRegionAvail().x;

    const double preprocessMs = g_preprocessStageMs.load();
    const double inferenceMs = g_inferenceStageMs.load();
    const double postprocessMs = g_postprocessStageMs.load();

    ImGui::Spacing();
    const float columnWidth = std::max(1.0f, totalWidth);
    if (previewEnabled && show(AllyPage::Visuals) &&
        !searchMatches(searchQuery, {"preview", "visual", "zone", "предпросмотр", "визуализация", "зона"}))
        NodeGraph::service().setPreviewNodes({});
    if (show(AllyPage::Capture) && searchMatches(searchQuery, {"capture", "camera", "fps", "resolution", "захват", "камера", "разрешение"}))
    {
    ImGui::BeginChild("##capture_card", ImVec2(columnWidth, 0.0f),
        ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    cardHeading(tr("Capture", "Захват"),
        tr("Select the capture source.", "Выберите источник захвата."));

    const char* captureMethods[] = {"virtual_camera", "duplication_api", "winrt", "udp_capture"};
    int captureMethod = 0;
    for (int i = 0; i < IM_ARRAYSIZE(captureMethods); ++i)
        if (config.capture_method == captureMethods[i])
            captureMethod = i;
    if (combo(tr("Capture method", "Метод захвата"), &captureMethod, captureMethods, IM_ARRAYSIZE(captureMethods)))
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
    if (combo(tr("Camera", "Камера"), &cameraIndex, cameraItems.data(), static_cast<int>(cameraItems.size())))
    {
        config.virtual_camera_name = cameras[cameraIndex];
        captureChanged = configChanged = graphChanged = true;
    }

    const char* fpsValues[] = {"60 FPS", "120 FPS"};
    int fpsIndex = config.capture_fps >= 100 ? 1 : 0;
    if (combo(tr("Capture FPS", "Частота захвата"), &fpsIndex, fpsValues, IM_ARRAYSIZE(fpsValues)))
    {
        config.capture_fps = fpsIndex == 1 ? 120 : 60;
        capture_fps_changed = true;
        captureChanged = configChanged = graphChanged = true;
    }

    const char* resolutionValues[] = {"1280 x 720", "1920 x 1080"};
    int resolutionIndex = (config.virtual_camera_width == 1280 && config.virtual_camera_heigth == 720) ? 0 : 1;
    if (combo(tr("Resolution", "Разрешение"), &resolutionIndex, resolutionValues, IM_ARRAYSIZE(resolutionValues)))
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

    ImGui::EndChild();
    }

    if (show(AllyPage::NeuralNetwork) && searchMatches(searchQuery, {"model", "neural", "onnx", "backend", "confidence", "scan", "fixed", "модель", "нейросеть", "уверенность", "сканирование"}))
    {
    ImGui::BeginChild("##model_card", ImVec2(columnWidth, 0.0f),
        ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    cardHeading(tr("Neural Network", "Нейросеть"),
        tr("Select the model and inference settings.", "Выберите модель и параметры инференса."));
    std::string selectedModel = vision_pipeline::utf8String(vision_pipeline::utf8Path(config.ai_model).filename());
    int modelIndex = -1;
    for (int i = 0; i < static_cast<int>(models.size()); ++i)
        if (models[i].label == selectedModel)
            modelIndex = i;
    ImGui::TextUnformatted(tr("Model", "Модель"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    const char* modelPreview = modelIndex >= 0 ? models[modelIndex].label.c_str() :
        (selectedModel.empty() ? tr("Choose model...", "Выберите модель...") : selectedModel.c_str());
    if (ImGui::BeginCombo("##ally_model", modelPreview))
    {
        for (int i = 0; i < static_cast<int>(models.size()); ++i)
        {
            const bool selected = i == modelIndex;
            if (ImGui::Selectable(models[i].label.c_str(), selected))
            {
                config.ai_model = models[i].value;
                detector_model_changed = true;
                configChanged = graphChanged = true;
            }
            if (selected)
                ImGui::SetItemDefaultFocus();
        }
        if (models.empty())
            ImGui::TextDisabled("%s", tr("No supported models found in models/.", "Поддерживаемые модели в models/ не найдены."));
        ImGui::EndCombo();
    }
    if (ImGui::Button(tr("Select Model...", "Выбрать модель...")))
    {
        std::string selectedPath;
        if (selectModel(selectedPath))
        {
            config.ai_model = std::move(selectedPath);
            detector_model_changed = true;
            configChanged = graphChanged = true;
            models = findModels();
        }
    }
    if (ImGui::Checkbox(tr("Fixed model input size", "Фиксированный размер входа"), &config.fixed_input_size))
        configChanged = graphChanged = true;
#ifdef USE_CUDA
    ImGui::Text("%s: TRT", tr("Backend", "Бэкенд"));
#else
    const char* backends[] = {"DML", "CPU"};
    int backendIndex = config.backend == "CPU" ? 1 : 0;
    if (combo(tr("Backend", "Бэкенд"), &backendIndex, backends, IM_ARRAYSIZE(backends)))
    {
        config.backend = backends[backendIndex];
        detector_model_changed = true;
        configChanged = graphChanged = true;
    }
#endif
    ImGui::TextUnformatted(tr("Confidence threshold", "Порог уверенности"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##confidenceThreshold", &config.confidence_threshold, 0.0f, 1.0f, "%.2f"))
        configChanged = graphChanged = true;
    const char* scanWindowValues[] = {"320 px", "384 px", "416 px", "512 px", "640 px"};
    int scanWindowIndex = config.detection_resolution == 384 ? 1 :
        config.detection_resolution == 416 ? 2 : config.detection_resolution == 512 ? 3 :
        config.detection_resolution == 640 ? 4 : 0;
    if (combo(tr("Scan Window", "Область сканирования"), &scanWindowIndex, scanWindowValues, IM_ARRAYSIZE(scanWindowValues)))
    {
        const int scanWidths[] = {320, 384, 416, 512, 640};
        config.detection_resolution = scanWidths[scanWindowIndex];
        detection_resolution_changed = true;
        config.action_zone_width = std::min(config.action_zone_width, config.detection_resolution);
        config.action_zone_height = std::min(config.action_zone_height, config.detection_resolution);
        configChanged = graphChanged = true;
    }

    ImGui::EndChild();
    }

    if (show(AllyPage::Visuals) && searchMatches(searchQuery, {"preview", "visual", "zone", "предпросмотр", "визуализация", "зона"}))
    {
    ImGui::BeginChild("##preview_card", ImVec2(columnWidth, 0.0f),
        ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    cardHeading(tr("Zone preview", "Предпросмотр зон"),
        tr("Drag inside the preview to resize the action zone.", "Перетащите внутри области, чтобы изменить зону действия."));
    const float previewSide = std::max(1.0f, std::min(300.0f, ImGui::GetContentRegionAvail().x));
    const ImVec2 previewPos = ImGui::GetCursorScreenPos();
    ImGui::InvisibleButton("##zone_preview", ImVec2(previewSide, previewSide));
    const ImVec2 previewCenter(previewPos.x + previewSide * 0.5f, previewPos.y + previewSide * 0.5f);
    const float previewScale = previewSide / static_cast<float>(std::max(1, config.detection_resolution));
    if (ImGui::IsItemActive() && ImGui::IsMouseDown(ImGuiMouseButton_Left))
    {
        const ImVec2 mouse = ImGui::GetIO().MousePos;
        const int limit = std::max(1, config.detection_resolution);
        const int width = std::clamp(static_cast<int>(2.0f * std::abs(mouse.x - previewCenter.x) / previewScale), 1, limit);
        const int height = std::clamp(static_cast<int>(2.0f * std::abs(mouse.y - previewCenter.y) / previewScale), 1, limit);
        if (width != config.action_zone_width || height != config.action_zone_height)
        {
            config.action_zone_width = width;
            config.action_zone_height = height;
            configChanged = graphChanged = true;
        }
    }
    auto* zoneDraw = ImGui::GetWindowDrawList();
    zoneDraw->AddRectFilled(previewPos, ImVec2(previewPos.x + previewSide, previewPos.y + previewSide), IM_COL32(24, 27, 33, 255));
    zoneDraw->AddRect(previewPos, ImVec2(previewPos.x + previewSide, previewPos.y + previewSide), IM_COL32(84, 210, 255, 220));
    const float halfWidth = std::clamp(config.action_zone_width * previewScale * 0.5f, 0.0f, previewSide * 0.5f);
    const float halfHeight = std::clamp(config.action_zone_height * previewScale * 0.5f, 0.0f, previewSide * 0.5f);
    zoneDraw->AddRect(ImVec2(previewCenter.x - halfWidth, previewCenter.y - halfHeight),
        ImVec2(previewCenter.x + halfWidth, previewCenter.y + halfHeight), IM_COL32(255, 194, 84, 235), 0.0f, 0, 2.0f);
    const auto circle = [&](float radius, ImU32 color) {
        if (radius > 0.0f)
            zoneDraw->AddCircle(previewCenter, std::min(previewSide * 0.5f, radius * previewScale), color, 0, 2.0f);
    };
    circle(config.deceleration_radius_px, IM_COL32(255, 194, 84, 220));
    circle(config.outer_deadzone_px, IM_COL32(255, 110, 110, 230));
    circle(config.inner_deadzone_px, IM_COL32(255, 255, 255, 230));
    ImGui::TextWrapped("%s", tr("Blue: scan  |  Amber: action / deceleration  |  Red / white: outer / inner deadzone",
        "Синий: сканирование  |  Жёлтый: действие / замедление  |  Красный / белый: внешняя / внутренняя мёртвая зона"));
    if (ImGui::Checkbox(tr("Live Preview (Vision graph)", "Предпросмотр (граф Vision)"), &previewEnabled))
    {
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
            const float zoneSide = std::min(imageSize.x, imageSize.y);
            const ImVec2 zoneMin(imagePosition.x + (imageSize.x - zoneSide) * 0.5f,
                imagePosition.y + (imageSize.y - zoneSide) * 0.5f);
            const ImVec2 zoneMax(zoneMin.x + zoneSide, zoneMin.y + zoneSide);
            const float scanScale = zoneSide /
                static_cast<float>(std::max(1, config.detection_resolution));
            const float actionWidth = std::clamp(config.action_zone_width * scanScale, 0.0f, zoneSide);
            const float actionHeight = std::clamp(config.action_zone_height * scanScale, 0.0f, zoneSide);
            const ImVec2 actionMin(zoneMin.x + (zoneSide - actionWidth) * 0.5f,
                zoneMin.y + (zoneSide - actionHeight) * 0.5f);
            const ImVec2 actionMax(actionMin.x + actionWidth, actionMin.y + actionHeight);
            auto* draw = ImGui::GetWindowDrawList();
            draw->AddRect(zoneMin, zoneMax, IM_COL32(84, 210, 255, 220), 0.0f, 0, 2.0f);
            draw->AddRect(actionMin, actionMax, IM_COL32(255, 194, 84, 235), 0.0f, 0, 2.0f);
            const ImVec2 center(zoneMin.x + zoneSide * 0.5f, zoneMin.y + zoneSide * 0.5f);
            draw->AddCircle(center, std::min(zoneSide * 0.5f, config.deceleration_radius_px * scanScale), IM_COL32(255, 194, 84, 220), 0, 2.0f);
            draw->AddCircle(center, std::min(zoneSide * 0.5f, config.outer_deadzone_px * scanScale), IM_COL32(255, 110, 110, 230), 0, 2.0f);
            draw->AddCircle(center, std::min(zoneSide * 0.5f, config.inner_deadzone_px * scanScale), IM_COL32(255, 255, 255, 230), 0, 2.0f);
        }
        else
            ImGui::TextWrapped("%s", tr("Add an Image Preview node to an active Vision graph and connect a frame output.", "Добавьте узел предпросмотра в активный граф Vision и подключите кадр."));
    }
    ImGui::EndChild();
    }
    if ((show(AllyPage::Capture) || show(AllyPage::NeuralNetwork)) &&
        searchMatches(searchQuery, {"latency", "timing", "capture", "inference", "задержка", "захват", "инференс"}))
    {
    ImGui::BeginChild("##latency_card", ImVec2(columnWidth, 0.0f),
        ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    ImGui::Separator();
    ImGui::TextUnformatted(tr("Latency Breakdown", "Задержка по этапам"));
    ImGui::Text(tr("Capture: %.2f ms", "Захват: %.2f мс"), g_captureStageMs.load());
    ImGui::Text(tr("Preprocess: %.2f ms", "Предобработка: %.2f мс"), preprocessMs);
    ImGui::Text(tr("Inference: %.2f ms", "Инференс: %.2f мс"), inferenceMs);
    ImGui::Text(tr("Postprocess: %.2f ms", "Постобработка: %.2f мс"), postprocessMs);
    ImGui::Text(tr("Tracking graph: %.2f ms", "Граф наведения: %.2f мс"), g_trackingStageMs.load());
    ImGui::Text(tr("Capture to control: %.2f ms", "Захват до управления: %.2f мс"), g_captureToControlMs.load());
    ImGui::Text(tr("Device write: %.2f ms (EMA %.2f ms)", "Запись устройства: %.2f мс (EMA %.2f мс)"),
        g_deviceWriteMs.load(),g_deviceWriteEmaMs.load());
    ImGui::Text(tr("Dispatch to completion: %.2f ms", "Отправка до завершения: %.2f мс"),
        g_deviceDispatchMs.load());
    if(g_latencyIsStale.load())
        ImGui::TextDisabled("%s",tr("Total E2E: -- (stale)","Полная задержка: -- (устарело)"));
    else
        ImGui::Text(tr("Total E2E: %.2f ms", "Полная задержка: %.2f мс"), g_endToEndLatencyMs.load());
    ImGui::EndChild();
    }

    if (show(AllyPage::Tracking) && searchMatches(searchQuery, {"tracking", "speed", "action", "deceleration", "lock", "deadzone", "prediction", "smoothing", "fov", "sensitivity", "target", "anchor", "stickiness", "smart", "smart control", "profile", "makcu", "esp32", "feedforward", "delay", "kalman", "умный режим", "наведение", "скорость", "зона", "прогноз", "сглаживание", "чувствительность", "цель"}))
    {
    ImGui::BeginChild("##tracking_speed_card", ImVec2(columnWidth, 0.0f),
        ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    cardHeading(tr("Tracking & Speed", "Наведение и скорость"),
        tr("Large controls apply directly to active graph workflows.", "Параметры применяются к активному графу."));

    if (ImGui::Checkbox(tr("Automatic tracking", "Автоматическое наведение"), &config.auto_tracking))
        configChanged = graphChanged = true;
    ImGui::Separator();
    ImGui::TextUnformatted(tr("Sensitivity", "Чувствительность"));
    if (ImGui::Checkbox(tr("Smart Control Mode", "Умное управление"), &config.smart_control_mode))
    {
        configChanged = true;
        Overlay_UpdateEsp32Settings();
    }
    ImGui::BeginDisabled(!config.smart_control_mode);
    const char* smartProfiles[] = {tr("Auto", "Авто"), "MAKCU (Mouse)", "ESP32-S3 (Controller)"};
    if (combo(tr("Smart device profile", "Профиль устройства"), &config.smart_profile_mode, smartProfiles, IM_ARRAYSIZE(smartProfiles)))
        configChanged = true;
    if (ImGui::Checkbox(tr("PD + Velocity Feedforward", "ПД + упреждение по скорости"), &config.smart_pd_ff_enabled))
        configChanged = true;
    if (ImGui::Checkbox(tr("Delay-Aligned Ego-Motion Compensation", "Компенсация движения камеры с задержкой"), &config.smart_ego_motion_enabled))
        configChanged = true;
    if (ImGui::Checkbox(tr("Auto Hardware Latency Calibration", "Автокалибровка задержки устройства"), &config.smart_auto_delay_enabled))
        configChanged = true;
    if (ImGui::Checkbox(tr("Per-Axis Adaptive NIS Kalman Tuning", "Адаптивный фильтр Калмана по осям"), &config.smart_adaptive_kalman_enabled))
        configChanged = true;
    if (ImGui::Checkbox(tr("Velocity-Adaptive Micro-Deadzone", "Адаптивная мёртвая зона"), &config.smart_dynamic_deadzone_enabled))
        configChanged = true;
    if (ImGui::Checkbox(tr("ESP32 Stick Curve & EMA Pre-Inverse", "Обратная кривая стика и EMA ESP32"), &config.smart_esp32_inverse_enabled))
    {
        configChanged = true;
        Overlay_UpdateEsp32Settings();
    }
    const auto smartProfileEditor = [&](const char* label, SmartDeviceProfile& profile) {
        if (!ImGui::TreeNode(label))
            return;
        const auto slider = [&](const char* text, const char* id, float& value, float min, float max, const char* format) {
            ImGui::TextUnformatted(text);
            ImGui::SetNextItemWidth(-FLT_MIN);
            if (ImGui::SliderFloat(id, &value, min, max, format))
                configChanged = true;
        };
        slider(tr("Base Actuator/Render Delay (ms)", "Базовая задержка (мс)"), "##delay", profile.actuator_delay_ms, 0.0f, 150.0f, "%.1f");
        slider(tr("Velocity Feedforward (K_ff_x)", "Упреждение по скорости (K_ff_x)"), "##ff", profile.velocity_feedforward, 0.0f, 2.0f, "%.2f");
        slider(tr("Vertical FF Ratio (K_ff_y / K_ff_x)", "Вертикальный коэффициент FF"), "##vertical", profile.vertical_ff_scale, 0.0f, 1.5f, "%.2f");
        slider(tr("Camera-Compensated Damping (K_d)", "Демпфирование движения камеры (K_d)"), "##damping", profile.error_damping, 0.0f, 1.0f, "%.2f");
        slider(tr("Adaptive Kalman NIS Gain", "Усиление адаптивного фильтра Калмана"), "##nis", profile.kalman_nis_gain, 0.0f, 2.0f, "%.2f");
        slider(tr("Moving Target Deadzone Scale", "Масштаб мёртвой зоны движущейся цели"), "##deadzone", profile.moving_deadzone_scale, 0.1f, 1.0f, "%.2f");
        ImGui::TreePop();
    };
    smartProfileEditor("MAKCU (Mouse)##smart_makcu", config.smart_profile_makcu);
    smartProfileEditor("ESP32-S3 (Controller)##smart_esp32", config.smart_profile_esp32);
    ImGui::EndDisabled();
    ImGui::TextUnformatted(tr("Horizontal FOV", "Горизонтальный FOV"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderInt("##fovX", &config.fovX, 1, 179))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted(tr("Vertical FOV", "Вертикальный FOV"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderInt("##fovY", &config.fovY, 1, 179))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted(tr("Minimum speed", "Минимальная скорость"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##minSpeed", &config.minSpeedMultiplier, 0.01f, 20.0f, "%.2f"))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted(tr("Maximum speed", "Максимальная скорость"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##maxSpeed", &config.maxSpeedMultiplier, 0.01f, 20.0f, "%.2f"))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted(tr("Prediction (seconds)", "Прогнозирование (сек.)"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##prediction", &config.predictionInterval, 0.0f, 1.5f, "%.3f"))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted(tr("Tracking Smoothing", "Сглаживание наведения"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##trackingSmoothing", &config.tracking_smoothing, 0.0f, 20.0f, "%.2f"))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted(tr("Action Zone Width (px)", "Ширина зоны действия (пкс)"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderInt("##actionZoneWidth", &config.action_zone_width, 1, config.detection_resolution))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted(tr("Action Zone Height (px)", "Высота зоны действия (пкс)"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderInt("##actionZoneHeight", &config.action_zone_height, 1, config.detection_resolution))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted(tr("Deceleration Radius (px)", "Радиус замедления (пкс)"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##decelerationRadius", &config.deceleration_radius_px, 40.0f, 150.0f, "%.0f"))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted(tr("Deceleration Curve", "Кривая замедления"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##decelerationCurve", &config.deceleration_curve, 1.2f, 2.5f, "%.2f"))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted(tr("Lock Deadzone Inner / Outer (px)", "Внутренняя / внешняя мёртвая зона (пкс)"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##innerDeadzone", &config.inner_deadzone_px, 0.0f, 20.0f, "%.1f"))
    {
        config.outer_deadzone_px = std::max(config.outer_deadzone_px, config.inner_deadzone_px);
        configChanged = graphChanged = true;
    }
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##outerDeadzone", &config.outer_deadzone_px, config.inner_deadzone_px, 40.0f, "%.1f"))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted(tr("Target Center Deadzone (px)", "Мёртвая зона центра цели (пкс)"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##targetDeadzone", &config.target_deadzone, 0.0f, 20.0f, "%.1f"))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted(tr("Target vertical anchor", "Вертикальная точка цели"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##targetYAnchor", &config.target_y_anchor, 0.0f, 1.0f, "%.2f"))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted(tr("Target stickiness (px)", "Удержание цели (пкс)"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##targetStickiness", &config.target_stickiness, 0.0f, 2048.0f, "%.0f"))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted(tr("X/Y Axis Sensitivity Ratio", "Соотношение чувствительности X/Y"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderInt("##xyRatio", &config.xy_ratio, 0, 100))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted(tr("Velocity Prediction Lead", "Опережение по скорости"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderInt("##predictionLead", &config.prediction_lead, 0, 100))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted(tr("Sticky Lock (Confidence Hysteresis)", "Фиксация цели (гистерезис уверенности)"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderInt("##stickyLock", &config.sticky_lock, 0, 100))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted(tr("Target Switch Delay (ms)", "Задержка смены цели (мс)"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::InputInt("##targetSwitchDelay", &config.target_switch_delay_ms, 1, 10))
    {
        config.target_switch_delay_ms = std::clamp(config.target_switch_delay_ms, 0, 5000);
        configChanged = graphChanged = true;
    }
    ImGui::TextUnformatted(tr("Body offset", "Смещение тела"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##bodyOffset", &config.body_y_offset, 0.0f, 1.0f, "%.2f"))
        configChanged = graphChanged = true;
    ImGui::TextUnformatted(tr("Head offset", "Смещение головы"));
    ImGui::SetNextItemWidth(-FLT_MIN);
    if (ImGui::SliderFloat("##headOffset", &config.head_y_offset, 0.0f, 1.0f, "%.2f"))
        configChanged = graphChanged = true;

    const char* ObjectModes[] = {tr("Body + head", "Тело + голова"), tr("Body only", "Только тело"), tr("Head only", "Только голова")};
    ObjectMode = std::clamp(ObjectMode, 0, 2);
    if (combo(tr("Object bone", "Часть цели"), &ObjectMode, ObjectModes, IM_ARRAYSIZE(ObjectModes)))
    {
        config.disable_PrimaryTarget = ObjectMode == 1;
        configChanged = graphChanged = true;
    }
    if (ImGui::SliderInt(tr("Body class ID", "ID класса тела"), &bodyClass, 0, 1000))
        configChanged = graphChanged = true;
    if (ImGui::SliderInt(tr("Head class ID", "ID класса головы"), &headClass, 0, 1000))
        configChanged = graphChanged = true;
    ImGui::EndChild();
    }

    if (show(AllyPage::InputDevice) && searchMatches(searchQuery, {"input", "device", "makcu", "com", "port", "reconnect", "ввод", "устройство", "порт"}))
    {
    ImGui::BeginChild("##makcu_input_card", ImVec2(columnWidth, 0.0f),
        ImGuiChildFlags_Borders | ImGuiChildFlags_AutoResizeY);
    cardHeading(tr("MAKCU Input", "Ввод MAKCU"),
        tr("Medius/KMBox serial commands and connection controls.", "Управление подключением Medius/KMBox."));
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
    }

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
        {
            OverlayConfig_MarkDirty();
            NodeEditor_Flush();
        }
    }

    if (!editError.empty())
    {
        ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.3f, 1.0f), "%s", editError.c_str());
    }

    ImGui::PopStyleVar(2);
}
