#ifndef NOMINMAX
#define NOMINMAX
#endif
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <Windows.h>
#include "imgui/imgui.h"
#include "overlay/draw_settings.h"
#include "overlay/overlay.h"
#include "overlay/config_dirty.h"
#include "overlay/ui_sections.h"
#include "nodes/node_graph.h"
#include "runtime/thread_loops.h"
#include "capture/capture.h"
#include "cv_vision_pipeline.h"
#include "input/esp32_hid_input.h"
#include "scr/data_collector.h"
#include <opencv2/core.hpp>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <mutex>
#include <string>
#include <vector>

void draw_debug()
{
    const bool russian=config.language=="Русский";
    const auto tr=[russian](const char* english,const char* russianText){return russian?russianText:english;};
    static NodeGraph::Workspace workspace;static NodeGraph::Telemetry telemetry;
    static std::vector<TrackDebugInfo> tracks;static int locked=-1;static double sampled=-1;
    if(ImGui::GetTime()-sampled>=0.15||sampled<0)
    {
        workspace=NodeGraph::service().workspace();telemetry=NodeGraph::service().telemetry();
        {std::lock_guard<std::mutex> lock(g_trackerDebugMutex);tracks=g_trackerDebugTracks;locked=g_trackerLockedId;}
        sampled=ImGui::GetTime();
    }
    if(OverlayUI::BeginSection(tr("Diagnostics","Диагностика"),"diagnostic_options"))
    {
        const char* languages[]={"English","Русский"};
        int language=config.language=="Русский"?1:0;
        if(ImGui::Combo("Language",&language,languages,IM_ARRAYSIZE(languages)))
        {
            config.language=languages[language];
            OverlayConfig_MarkDirty();
        }
        float uiScalePercent = config.overlay_ui_scale * 100.0f;
        if(ImGui::SliderFloat(tr("UI scale","Масштаб интерфейса"),&uiScalePercent,80.0f,150.0f,"%.0f%%"))
        {
            config.overlay_ui_scale=uiScalePercent/100.0f;
            OverlayConfig_MarkDirty();
        }
        if(OverlayUI::CheckboxRow(tr("Verbose console output","Подробный вывод в консоль"),&config.verbose))OverlayConfig_MarkDirty();
        if(ImGui::Button("OpenCV build information"))std::cout<<cv::getBuildInformation()<<std::endl;
        ImGui::PushTextWrapPos(0);ImGui::TextDisabled("Capture, recording and screenshot settings are edited in their workflow nodes.");ImGui::PopTextWrapPos();
        OverlayUI::EndSection();
    }
    if(OverlayUI::BeginSection("Active workflow nodes","diagnostic_nodes"))
    {
        bool any=false;
        for(std::size_t graph=0;graph<workspace.graphs.size();++graph)
        {
            const auto& page=workspace.graphs[graph];if(!page.active||!page.enabled)continue;
            for(const auto& node:page.nodes)
            {
                using K=NodeGraph::NodeKind;
                if(node.kind!=K::CaptureSource&&node.kind!=K::Inference&&node.kind!=K::DepthInference&&node.kind!=K::DatasetOutput&&node.kind!=K::CollectDataset&&node.kind!=K::ScreenshotOutput&&node.kind!=K::OverlayOutput)continue;
                any=true;ImGui::PushID(static_cast<int>(graph));ImGui::PushID(node.id);
                ImGui::Separator();ImGui::Text("%s / %s",NodeGraph::workflowTitle(page).c_str(),NodeGraph::pageTitle(page).c_str());
                ImGui::Text("%s #%d",NodeGraph::definition(node.kind).title,node.id);
                const NodeGraph::NodeValue* value=nullptr;
                if(telemetry.graphRevisions[graph]==NodeGraph::service().revision())
                    for(const auto& item:telemetry.graphs[graph])if(item.nodeId==node.id){value=&item;break;}
                if(node.disabled)ImGui::TextDisabled("Disabled");else if(node.bypassed)ImGui::TextDisabled("Bypassed");
                else if(value&&!value->value.error.empty()){ImGui::PushTextWrapPos(0);ImGui::TextColored(ImVec4(1,0.4f,0.4f,1),"%s",value->value.error.c_str());ImGui::PopTextWrapPos();}
                else ImGui::TextDisabled("%s",value&&value->active?"Active":"Waiting");
                if(node.kind==K::DatasetOutput||node.kind==K::CollectDataset)
                {
                    const auto state=cvm::GetDataCollectionNodeUiState(static_cast<int>(graph)*NodeGraph::NodeKeyStride+node.id);
                    ImGui::Text("Images: %llu   Labels: %llu",static_cast<unsigned long long>(state.saved_image_count),static_cast<unsigned long long>(state.saved_label_count));
                    if(!state.resolved_output_dir.empty()){ImGui::PushTextWrapPos(0);ImGui::TextUnformatted(state.resolved_output_dir.c_str());ImGui::PopTextWrapPos();}
                    if(!state.status.empty()){ImGui::PushTextWrapPos(0);ImGui::TextUnformatted(state.status.c_str());ImGui::PopTextWrapPos();}
                }
                if(ImGui::Button("Open node"))Overlay_OpenGraphNode(static_cast<int>(graph),node.id);
                ImGui::PopID();ImGui::PopID();
            }
        }
        if(!any)ImGui::TextDisabled("No source or output nodes in active pages.");
        OverlayUI::EndSection();
    }
    if(OverlayUI::BeginSection("Tracker","diagnostic_tracker"))
    {
        ImGui::Text("Latest tracker: %zu tracks / locked ID %d",tracks.size(),locked);
        if(ImGui::BeginTable("##tracks",11,ImGuiTableFlags_Borders|ImGuiTableFlags_RowBg|ImGuiTableFlags_ScrollY,ImVec2(0,240)))
        {
            for(const char* name:{"ID","Class","Locked","Observed","Missed","Confidence","Obs Age (ms)","Prediction Ready","Effective Lookahead (ms)","Position","Speed"})ImGui::TableSetupColumn(name);
            ImGui::TableHeadersRow();ImGuiListClipper clipper;clipper.Begin(static_cast<int>(tracks.size()));
            while(clipper.Step())for(int i=clipper.DisplayStart;i<clipper.DisplayEnd;++i)
            {
                const auto& track=tracks[i];ImGui::TableNextRow();ImGui::TableNextColumn();ImGui::Text("%d",track.trackId);
                ImGui::TableNextColumn();ImGui::Text("%d",track.classId);ImGui::TableNextColumn();ImGui::TextUnformatted(track.isLocked?"Yes":"No");
                ImGui::TableNextColumn();ImGui::TextUnformatted(track.observedThisFrame?"Yes":"No");ImGui::TableNextColumn();ImGui::Text("%d",track.missedFrames);
                ImGui::TableNextColumn();ImGui::Text("%.2f",track.confidence);
                ImGui::TableNextColumn();ImGui::Text("%.1f",track.lastUpdate.time_since_epoch().count()
                    ? std::max(0.0, std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - track.lastUpdate).count()) : 0.0);
                ImGui::TableNextColumn();ImGui::TextUnformatted(track.predictionReady?"Yes":"No");
                ImGui::TableNextColumn();ImGui::Text("%.1f",track.effectiveLookaheadMs);
                ImGui::TableNextColumn();ImGui::Text("%.0f, %.0f",track.pivotX,track.pivotY);ImGui::TableNextColumn();ImGui::Text("%.0f",std::hypot(track.velocityX,track.velocityY));
            }
            ImGui::EndTable();
        }
        OverlayUI::EndSection();
    }
    if(OverlayUI::BeginSection("Pipeline health & hardware","diagnostic_pipeline_health"))
    {
        std::string backend;
        std::string captureError;
        {
            std::lock_guard<std::mutex> lock(captureDiagnosticsMutex);
            backend=activeCaptureBackend;
            captureError=lastCaptureError;
        }
        ImGui::Text("Capture backend: %s",backend.empty()?"--":backend.c_str());
        ImGui::Text("Capture retries: %llu  |  Backoff: %d ms",
            static_cast<unsigned long long>(captureRetryCount.load()),currentBackoffMs.load());
        if(!captureError.empty())ImGui::TextWrapped("Last capture error: %s",captureError.c_str());
        ImGui::Text("Replaced/dropped: Preview %llu  |  DML pending %llu",
            static_cast<unsigned long long>(g_previewFramesReplaced.load()),
            static_cast<unsigned long long>(g_dmlPendingFramesReplaced.load()));
        ImGui::Text("Mouse queue: %llu dropped / %zu queued",
            static_cast<unsigned long long>(g_mouseQueueDropped.load()),g_mouseQueueDepth.load());
        ImGui::Text("ESP32 queue drops: %llu",
            static_cast<unsigned long long>(g_esp32QueueDropped.load()));
        MouseDeviceStatus device;
        const char* deviceName="--";
        {
            std::lock_guard<std::mutex> lock(inputDevicesMutex);
            if(activeMouseInputOwner)
            {
                device=activeMouseInputOwner->status();
                deviceName=activeMouseInputOwner->name();
            }
        }
        device.lastWriteMs=std::max(device.lastWriteMs,g_deviceWriteMs.load());
        ImGui::Text("Output %s: %s  |  Reconnects %llu  |  Write failures %llu",
            deviceName,device.connected?"Connected":"Disconnected",
            static_cast<unsigned long long>(device.reconnectCount),
            static_cast<unsigned long long>(device.writeFailures));
        ImGui::Text("Last write: %.2f ms (EMA %.2f)  |  Queue: %zu  |  Dropped: %llu",
            device.lastWriteMs,g_deviceWriteEmaMs.load(),device.queueDepth,
            static_cast<unsigned long long>(device.droppedCommands));
        ImGui::Text("Control-to-dispatch completion: %.2f ms",g_deviceDispatchMs.load());
        if(!device.lastError.empty())ImGui::TextWrapped("Last output error: %s",device.lastError.c_str());
        OverlayUI::EndSection();
    }
}
