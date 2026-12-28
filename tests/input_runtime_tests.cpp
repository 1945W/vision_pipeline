#include "mouse.h"
#include "capture.h"
#include "config.h"
#include "detection_buffer.h"
#include "runtime/input_state.h"
#include "runtime/thread_loops.h"
#include "nodes/node_graph.h"
#include "nodes/node_config_bridge.h"
#include "nodes/vision_outputs.h"
#include "keyboard/graph_key_state.h"
#include "trackerTarget.h"
#include "config_backup_tests.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <future>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>

// Link the production mouse loop/worker without opening capture or real input.
Config config{};
std::mutex configMutex;
std::mutex inputDevicesMutex;
MouseThread* globalMouseThread = nullptr;
std::unique_ptr<IMouseInput> activeMouseInputOwner;
std::atomic<bool> shouldExit{ false };
std::atomic<bool> trackinging{ false };
std::atomic<bool> graphtrackingActive{ false };
std::atomic<bool> editorInputCaptured{ false };
std::atomic<bool> Triggering{ false };
std::atomic<bool> zooming{ false };
std::atomic<bool> input_method_changed{ false };
std::atomic<bool> detection_resolution_changed{ false };
std::atomic<int> captureFps{ 60 };
std::atomic<double> g_inferenceFps{ 0.0 };
std::atomic<double> g_captureToControlMs{ 0.0 };
std::atomic<bool> g_latencyIsStale{ true };
std::atomic<double> g_captureStageMs{ 0.0 };
std::atomic<double> g_trackingStageMs{ 0.0 };
std::atomic<int> g_trackingTelemetryState{ 0 };
std::mutex g_trackerDebugMutex;
std::vector<TrackDebugInfo> g_trackerDebugTracks;
int g_trackerLockedId = -1;

void createInputDevices() { throw std::runtime_error("Unexpected real device creation"); }
void assignInputDevices() { throw std::runtime_error("Unexpected real device assignment"); }

// Drawing publication is covered by vision_outputs_tests; keep this worker
// fixture independent of native rendering and image/data-collection services.
namespace NodeVision
{
std::mutex drawingMutex;
std::condition_variable drawingChanged;
NodeGraph::Drawing testDrawing;
int drawingCalls=0;
bool publishDrawingAtRevision(int,const NodeGraph::Drawing& drawing,NodeGraph::Point,const NodeGraph::Node&,std::uint64_t,std::uint64_t,bool)
{std::lock_guard<std::mutex> lock(drawingMutex);testDrawing=drawing;++drawingCalls;drawingChanged.notify_all();return true;}
void retainControlDrawings(const std::vector<int>& keys)
{if(keys.empty()){std::lock_guard<std::mutex> lock(drawingMutex);testDrawing.reset();}}
std::string nodeError(int){return {};}
}

namespace
{
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

void require(bool condition, const char* message)
{
    if (!condition)
        throw std::runtime_error(message);
}

struct FakeState
{
    std::mutex mutex;
    std::condition_variable cv;
    int moves = 0;
    int lastDx = 0;
    int lastDy = 0;
    std::vector<std::pair<int, int>> movements;
    int downs = 0;
    int ups = 0;
    bool blockMoves = false;
    int blockAtMove = 1;
    int moveDelayMs = 0;
    bool unblock = false;
};

class FakeInput final : public IMouseInput
{
public:
    explicit FakeInput(std::shared_ptr<FakeState> state) : state_(std::move(state)) {}
    const char* name() const override { return "TEST"; }
    bool isOpen() const override { return true; }
    bool move(int dx, int dy) override
    {
        std::unique_lock<std::mutex> lock(state_->mutex);
        ++state_->moves;
        state_->lastDx = dx;
        state_->lastDy = dy;
        state_->movements.emplace_back(dx, dy);
        state_->cv.notify_all();
        state_->cv.wait(lock, [&] {
            return !state_->blockMoves || state_->moves < state_->blockAtMove || state_->unblock;
        });
        const int delayMs = state_->moveDelayMs;
        lock.unlock();
        if (delayMs > 0)
            std::this_thread::sleep_for(std::chrono::milliseconds(delayMs));
        return true;
    }
    bool leftDown() override
    {
        std::lock_guard<std::mutex> lock(state_->mutex);
        ++state_->downs;
        state_->cv.notify_all();
        return true;
    }
    bool leftUp() override
    {
        std::lock_guard<std::mutex> lock(state_->mutex);
        ++state_->ups;
        state_->cv.notify_all();
        return true;
    }

private:
    std::shared_ptr<FakeState> state_;
};

template <typename Predicate>
void waitFor(const std::shared_ptr<FakeState>& state, Predicate predicate, const char* message)
{
    std::unique_lock<std::mutex> lock(state->mutex);
    require(state->cv.wait_for(lock, 2s, predicate), message);
}

void unblock(const std::shared_ptr<FakeState>& state)
{
    std::lock_guard<std::mutex> lock(state->mutex);
    state->unblock = true;
    state->cv.notify_all();
}

struct UnblockOnExit
{
    std::shared_ptr<FakeState> state;
    ~UnblockOnExit() { unblock(state); }
};

struct MouseLoop
{
    std::thread thread;
    explicit MouseLoop(MouseThread& mouse)
        : thread([&mouse] { mouseThreadFunction(mouse); }) {}
    ~MouseLoop()
    {
        shouldExit = true;
        detectionBuffer.cv.notify_all();
        thread.join();
    }
};

void resetFixture()
{
    {std::lock_guard<std::mutex> lock(NodeVision::drawingMutex);NodeVision::drawingCalls=0;NodeVision::testDrawing.reset();}
    shouldExit = false;
    g_captureToControlMs = 0.0;
    g_deviceWriteMs = 0.0;
    g_deviceWriteEmaMs = 0.0;
    g_deviceDispatchMs = 0.0;
    g_endToEndLatencyMs = 0.0;
    g_latencySampleTimestampMs = 0;
    g_latencyIsStale = true;
    g_mouseQueueDropped = 0;
    g_mouseQueueDepth = 0;
    trackinging = true;
    graphtrackingActive = false;
    editorInputCaptured = false;
    Triggering = false;
    zooming = false;
    input_method_changed = false;
    detection_resolution_changed = false;
    if (detectionBuffer.isPaused())
        detectionBuffer.togglePaused();
    detectionBuffer.clear();

    config = Config{};
    config.detection_resolution = 320;
    config.fovX = 90;
    config.fovY = 90;
    config.minSpeedMultiplier = 1.0;
    config.maxSpeedMultiplier = 1.0;
    config.auto_Trigger = true;
    config.bScope_multiplier = 1.0f;
    config.wind_mouse_enabled = false;
    config.kalman_enabled = false;
    config.kalman_reset_timeout_sec = 0.5f;
    config.speedCurveExponent = 1.0f;
    config.body_y_offset = 0.5f;
    config.head_y_offset = 0.5f;
    config.class_player = 0;
    config.class_head = 1;
    config.active_game = "TEST";
    config.game_profiles.emplace("TEST", Config::GameProfile{ "TEST", 1.0, 1.0, 1.0, false, 90.0 });
    auto workspace=NodeGraph::defaults();
    NodeGraph::migrateLegacySettings(workspace,config,true);
    std::string graphError;
    if(!NodeGraph::service().publish(workspace,graphError))
        throw std::runtime_error("Could not reset graph fixture: "+graphError);
}

void setNodeParameter(NodeGraph::NodeKind kind,const char* key,double value)
{
    auto workspace=NodeGraph::service().workspace();
    for(auto& graph:workspace.graphs)for(auto& node:graph.nodes)if(node.kind==kind)node.parameters[key]=value;
    std::string error;
    require(NodeGraph::service().publish(workspace,error),"Could not publish node parameter");
}

std::unique_ptr<MouseThread> makeMouse(IMouseInput* input)
{
    return std::make_unique<MouseThread>(320,input);
}

void publishObject()
{
    require(detectionBuffer.setForGeneration(
        detectionBuffer.currentGeneration(), { cv::Rect(140, 120, 40, 80) }, { 0 }, { 0.9f }, Clock::now()),
        "Fresh detection must be accepted");
}

void idleStopAndDeviceLifetime()
{
    resetFixture();
    auto state = std::make_shared<FakeState>();
    auto device = std::make_unique<FakeInput>(state);
    // Repeatedly exercise the stop/wait boundary. CTest also bounds hangs.
    for (int i = 0; i < 200; ++i)
    {
        auto mouse = makeMouse(device.get());
        mouse->stop();
        mouse->stop();
    }
    auto mouse = makeMouse(device.get());
    mouse->pressMouse();
    mouse->stop();
    device.reset();
    mouse->dispatchGraphMovement(NodeGraph::Movement{{{1,1}}});
    require(state->downs == 1 && state->ups == 1 && state->moves == 0,
        "Stop must release and detach input before its owner is destroyed");
}

void stopDiscardsBacklog()
{
    resetFixture();
    auto state = std::make_shared<FakeState>();
    state->blockMoves = true;
    FakeInput device(state);
    auto mouse = makeMouse(&device);
    UnblockOnExit cleanup{ state };
    mouse->dispatchGraphMovement(NodeGraph::Movement{ { { 12, 0 } } });
    waitFor(state, [&] { return state->moves == 1; }, "Worker did not start the first move");
    for (int i = 0; i < 4; ++i)
        mouse->dispatchGraphMovement(NodeGraph::Movement{ { { 12, 0 } } });
    mouse->requestStop();
    unblock(state);
    mouse->stop();
    require(state->moves == 1, "Stop must discard the backlog, not drain it");
}

void boundedMouseQueueCountsDropsOnOverflow()
{
    resetFixture();
    auto state = std::make_shared<FakeState>();
    state->blockMoves = true;
    FakeInput device(state);
    auto mouse = makeMouse(&device);
    UnblockOnExit cleanup{ state };
    mouse->dispatchGraphMovement(NodeGraph::Movement{ { { 1, 0 } } });
    waitFor(state, [&] { return state->moves == 1; }, "Worker did not start the first move");
    for (int i = 0; i < 10; ++i)
        mouse->dispatchGraphMovement(NodeGraph::Movement{ { { 1, 0 } } });
    require(g_mouseQueueDepth.load() == 5 && g_mouseQueueDropped.load() == 5,
        "Mouse queue overflow did not count each evicted command");
    unblock(state);
    mouse->stop();
}

void latencyTelemetryMarksStaleWhenDetectionsPause()
{
    resetFixture();
    auto state = std::make_shared<FakeState>();
    state->moveDelayMs = 15;
    FakeInput device(state);
    auto mouse = makeMouse(&device);
    MouseLoop loop(*mouse);
    publishObject();
    const auto freshDeadline = Clock::now() + 2s;
    while (g_latencyIsStale.load() && Clock::now() < freshDeadline)
        std::this_thread::sleep_for(2ms);
    require(!g_latencyIsStale.load(), "A processed detection did not publish fresh latency");
    mouse->dispatchGraphMovement(NodeGraph::Movement{ { { 1, 0 } } });
    waitFor(state, [&] { return state->moves > 0; }, "Delayed movement was not dispatched");
    const auto writeDeadline = Clock::now() + 2s;
    while (g_deviceWriteMs.load() < 10.0 && Clock::now() < writeDeadline)
        std::this_thread::sleep_for(2ms);
    require(g_deviceWriteMs.load() >= 10.0 &&
        g_endToEndLatencyMs.load() >= g_captureToControlMs.load() + g_deviceDispatchMs.load() - 0.1,
        "E2E latency did not include measured device dispatch duration");
    const auto staleDeadline = Clock::now() + 2s;
    while (!g_latencyIsStale.load() && Clock::now() < staleDeadline)
        std::this_thread::sleep_for(2ms);
    require(g_latencyIsStale.load(), "Latency remained fresh after detections paused");
}

void deviceSwitchReleasesOldButton()
{
    resetFixture();
    auto oldState = std::make_shared<FakeState>();
    auto newState = std::make_shared<FakeState>();
    FakeInput oldDevice(oldState);
    FakeInput newDevice(newState);
    auto mouse = makeMouse(&oldDevice);
    mouse->pressMouse();
    mouse->setMouseInput(&newDevice);
    require(oldState->ups == 1, "Switch must release the old device");
    mouse->pressMouse();
    mouse->stop();
    require(newState->downs == 1 && newState->ups == 1, "Press ownership must reset for the new device");
}

void splitMouseConversionMatchesCombined()
{
    resetFixture();auto mouse=makeMouse(nullptr);
    for(int size:{160,320,640})for(double sensitivity:{0.0,0.12,1.75})for(double speed:{-1.0,0.0,0.05,1.7,20.0})for(bool scaled:{false,true})for(int fps:{20,60,144})
    {
        auto node=NodeGraph::defaultNode(NodeGraph::NodeKind::MouseDelta,1);
        node.parameters["fov_x"]=110;node.parameters["fov_y"]=75;node.parameters["sens"]=sensitivity;
        node.parameters["yaw"]=0.031;node.parameters["pitch"]=0.027;node.parameters["fov_scaled"]=scaled;node.parameters["base_fov"]=100;node.parameters["legacy_fps"]=1;
        node.parameters["deceleration_radius_px"]=0;
        mouse->setCaptureResolution(size);captureFps=fps;
        const NodeGraph::Point center{size*0.5,size*0.5},point{center.x+0.173*size,center.y-0.119*size};
        const auto original=mouse->graphMouseDelta(point.x,point.y,speed,center,node);
        auto split=NodeGraph::applyMouseSpeed(NodeGraph::pixelsToCounts({point.x-center.x,point.y-center.y},NodeGraph::mouseCalibration(node,{static_cast<double>(size),static_cast<double>(size)})),speed);
        if(fps>30)split=NodeGraph::applyMouseSpeed(split,30.0/fps);
        require(split.hasPreciseCounts==original.hasPreciseCounts&&split.steps.size()==original.steps.size(),"Split conversion changed zero sensitivity or quantization");
        require(split.preciseCounts.x==original.preciseCounts.x&&split.preciseCounts.y==original.preciseCounts.y&&split.pixelScaleX==original.pixelScaleX&&split.pixelScaleY==original.pixelScaleY,"Split conversion changed precise counts or calibration metadata");
        for(std::size_t i=0;i<split.steps.size();++i)require(split.steps[i].dx==original.steps[i].dx&&split.steps[i].dy==original.steps[i].dy,"Split conversion rounded counts before applying speed");
    }
    captureFps=60;
}
void xyRatioScalesOnlyVerticalMovement()
{
    resetFixture();
    auto mouse=makeMouse(nullptr);
    mouse->setCaptureResolution(320);
    auto node=NodeGraph::defaultNode(NodeGraph::NodeKind::MouseDelta,1);
    node.parameters["fov_x"]=node.parameters["fov_y"]=90;
    node.parameters["sens"]=node.parameters["yaw"]=node.parameters["pitch"]=1;
    node.parameters["deceleration_radius_px"]=0;
    for(const NodeGraph::Point calibration: {NodeGraph::Point{}, NodeGraph::Point{2,3}})
    for(double pointX: {160.0,200.0})
    {
        node.parameters["xy_ratio"]=50;
        const auto balanced=mouse->graphMouseDelta(pointX,240,1,{160,160},node,-1,calibration);
        node.parameters["xy_ratio"]=0;
        const auto lower=mouse->graphMouseDelta(pointX,240,1,{160,160},node,-1,calibration);
        node.parameters["xy_ratio"]=100;
        const auto upper=mouse->graphMouseDelta(pointX,240,1,{160,160},node,-1,calibration);
        require(balanced.hasPreciseCounts&&lower.hasPreciseCounts&&upper.hasPreciseCounts,
            "Mouse conversion did not preserve precise count values");
        require((pointX==160||balanced.preciseCounts.x!=0)&&
            std::abs(lower.preciseCounts.y-balanced.preciseCounts.y*0.2)<1e-9&&
            std::abs(upper.preciseCounts.y-balanced.preciseCounts.y*1.8)<1e-9&&
            balanced.preciseCounts.x==lower.preciseCounts.x&&balanced.preciseCounts.x==upper.preciseCounts.x,
            "X/Y ratio did not scale vertical movement around the balanced midpoint");
    }

    node.parameters["xy_ratio"]=50;
    const auto balanced=NodeGraph::pixelsToCounts({40,80},NodeGraph::mouseCalibration(node,{320,320}));
    node.parameters["xy_ratio"]=0;
    const auto lower=NodeGraph::pixelsToCounts({40,80},NodeGraph::mouseCalibration(node,{320,320}));
    node.parameters["xy_ratio"]=100;
    const auto upper=NodeGraph::pixelsToCounts({40,80},NodeGraph::mouseCalibration(node,{320,320}));
    require(balanced.hasPreciseCounts&&lower.hasPreciseCounts&&upper.hasPreciseCounts&&balanced.preciseCounts.x!=0&&
        std::abs(lower.preciseCounts.y-balanced.preciseCounts.y*0.2)<1e-9&&
        std::abs(upper.preciseCounts.y-balanced.preciseCounts.y*1.8)<1e-9&&
        balanced.preciseCounts.x==lower.preciseCounts.x&&balanced.preciseCounts.x==upper.preciseCounts.x,
        "Split mouse conversion did not apply the X/Y ratio only to vertical movement");
}
void configProfilesPersistIndependently()
{
    const auto directory=std::filesystem::temp_directory_path()/
        ("vp_profiles_"+std::to_string(Clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(directory);
    struct Cleanup
    {
        std::filesystem::path path;
        ~Cleanup(){std::error_code error;std::filesystem::remove_all(path,error);}
    } cleanup{directory};
    const auto configPath=directory/"config.ini";
    {std::ofstream file(configPath);file<<"xy_ratio = 50\n";}
    Config profiles{};
    require(profiles.loadConfig(configPath.string()),"Could not load profile test config");
    profiles.xy_ratio=12;profiles.prediction_lead=25;profiles.sticky_lock=40;
    profiles.action_zone_width=280;profiles.deceleration_curve=2.1f;profiles.fixed_input_size=true;
    require(profiles.saveProfile(1),"Could not save the first tuning profile");
    profiles.xy_ratio=88;profiles.prediction_lead=75;profiles.sticky_lock=90;
    profiles.action_zone_width=320;profiles.deceleration_curve=1.2f;profiles.fixed_input_size=false;
    require(profiles.saveProfile(2),"Could not save the second tuning profile");
    require(profiles.loadProfile(1)&&profiles.xy_ratio==12&&profiles.prediction_lead==25&&profiles.sticky_lock==40&&
        profiles.action_zone_width==280&&profiles.deceleration_curve==2.1f&&profiles.fixed_input_size,
        "Loading profile 1 did not restore its independent tuning values");
    require(profiles.loadProfile(2)&&profiles.xy_ratio==88&&profiles.prediction_lead==75&&profiles.sticky_lock==90&&
        profiles.action_zone_width==320&&profiles.deceleration_curve==1.2f&&!profiles.fixed_input_size,
        "Loading profile 2 did not restore its independent tuning values");
    require(!profiles.saveProfile(0)&&!profiles.loadProfile(4),"An invalid profile index was accepted");
}
void profileOneStartsWithBaselineDefaults()
{
    const auto directory=std::filesystem::temp_directory_path()/
        ("vp_profile_one_defaults_"+std::to_string(Clock::now().time_since_epoch().count()));
    std::filesystem::create_directories(directory);
    struct Cleanup
    {
        std::filesystem::path path;
        ~Cleanup(){std::error_code error;std::filesystem::remove_all(path.parent_path(),error);}
    } cleanup{directory/"config.ini"};
    const auto path=directory/"config.ini";
    Config baseline{};
    require(baseline.loadConfig(path.string()),"Could not create baseline configuration");
    require(baseline.detection_resolution==512&&baseline.capture_fps==120&&
        baseline.virtual_camera_width==1280&&baseline.virtual_camera_heigth==720&&
        baseline.virtual_camera_name=="NVision 2.0 [DSHOW #0]",
        "Baseline capture defaults did not request 1280x720 at 120 FPS with DirectShow");
    require(baseline.confidence_threshold==0.5f&&baseline.action_zone_width==280&&
        baseline.action_zone_height==280&&baseline.target_y_anchor==0.35f&&
        baseline.target_stickiness==40.0f&&baseline.tracking_smoothing==0.35f&&
        baseline.minSpeedMultiplier==0.5f&&baseline.maxSpeedMultiplier==0.5f&&
        baseline.deceleration_radius_px==85.0f&&baseline.deceleration_curve==1.8f&&
        baseline.inner_deadzone_px==6.0f&&baseline.outer_deadzone_px==12.0f&&
        baseline.predictionInterval==0.010f&&baseline.fixed_input_size&&!baseline.verbose,
        "Baseline tracking, DirectML, or logging defaults were not initialized");
    require(baseline.loadProfile(1)&&baseline.detection_resolution==512&&baseline.capture_fps==120&&
        baseline.action_zone_width==280&&baseline.target_y_anchor==0.35f,
        "A new Profile 1 did not persist the baseline preset");
}
void captureGeometryUsesOnlyNodeTuning()
{
    resetFixture();auto mouse=makeMouse(nullptr);auto node=NodeGraph::defaultNode(NodeGraph::NodeKind::MouseDelta,1);
    node.parameters["sens"]=1;node.parameters["yaw"]=node.parameters["pitch"]=1;
    const auto before=mouse->graphMouseDelta(240,160,1,{160,160},node);
    config.fovX=1;config.game_profiles.at("TEST").sens=100;
    mouse->setCaptureResolution(640);
    const auto after=mouse->graphMouseDelta(240,160,1,{160,160},node);
    require(before.hasPreciseCounts&&after.hasPreciseCounts&&std::abs(after.preciseCounts.x*2-before.preciseCounts.x)<1e-9,
        "Capture geometry did not scale the explicit node conversion");
    require(after.pixelScaleX==before.pixelScaleX*2,"Movement calibration did not follow capture geometry");
}
void motionFeedbackUsesOnlyGraphCalibration()
{
    resetFixture();auto state=std::make_shared<FakeState>();FakeInput input(state);auto mouse=makeMouse(&input);
    auto profile=NodeGraph::defaultNode(NodeGraph::NodeKind::MouseCalibration,1);
    profile.parameters["fov_x"]=110;profile.parameters["fov_y"]=75;profile.parameters["sens"]=1.75;
    profile.parameters["yaw"]=0.031;profile.parameters["pitch"]=0.027;
    profile.parameters["fov_scaled"]=1;profile.parameters["base_fov"]=100;
    const auto calibration=NodeGraph::mousePixelCalibration(profile,{320,320});
    const auto since=Clock::now();mouse->dispatchGraphStabilization(5,calibration.y);
    require(std::abs(mouse->getMotionCompensationSince(since).second-5*1.75*0.027*1.1*320/75)<1e-9,
        "Stabilization motion feedback no longer matches the legacy profile conversion");
    NodeGraph::Movement calibrated;calibrated.steps={{4,2}};calibrated.pixelScaleX=2;calibrated.pixelScaleY=3;
    config.game_profiles.at("TEST").sens=1000;mouse->dispatchGraphMovement(calibrated);
    waitFor(state,[&]{return state->moves==2;},"Graph movement did not dispatch");
    mouse->stop();const auto motion=mouse->getMotionCompensationSince(since);
    require(motion.first==8&&std::abs(motion.second-(6+5*calibration.y))<1e-9,"Motion feedback ignored graph calibration or read global tuning");
}

void nearestSelectionPreservesDetectionGeometry()
{
    ObjectSelectionSettings settings;
    settings.filterClasses=false;
    settings.preferHead=false;
    const std::vector<cv::Rect> boxes{cv::Rect(140,120,40,80)};
    for (const int classId : {0, 1})
    {
        for (const double anchor : {0.0, 0.35, 1.0})
        {
            settings.targetYAnchor=anchor;
            const std::unique_ptr<vision_pipelineObject> selected(
                sortObjects(boxes,{classId},320,320,false,settings));
            require(selected&&selected->x==140&&selected->y==120&&
                selected->w==40&&selected->h==80&&
                selected->pivotX==160&&std::abs(selected->pivotY-(120+80*anchor))<1e-9,
                "Nearest selection changed the detection box or lost its tracking anchor");
        }
    }
}

void autoTriggerScopeUsesDetectionGeometry()
{
    resetFixture();
    NodeGraph::Context context;
    context.trackingHeld = true;
    context.center = {160, 160};
    auto frame = std::make_shared<NodeGraph::DetectionFrame>();
    frame->width = frame->height = 320;
    frame->objects = {{140, 120, 40, 80, 0, 0.9}};
    context.detections = frame;
    bool observed = true;
    context.selectObject = [&](int, const NodeGraph::DetectionStream& stream, bool, const NodeGraph::Node& node) {
        std::vector<cv::Rect> boxes;
        std::vector<int> classes;
        for (const auto& detection : stream->objects)
        {
            boxes.emplace_back(static_cast<int>(detection.x), static_cast<int>(detection.y),
                static_cast<int>(detection.width), static_cast<int>(detection.height));
            classes.push_back(detection.classId);
        }
        ObjectSelectionSettings settings;
        settings.targetYAnchor = NodeGraph::parameter(node, "target_y_anchor");
        const std::unique_ptr<vision_pipelineObject> object(sortObjects(boxes, classes, 320, 320, false, settings));
        NodeGraph::ObjectData result;
        if (object)
        {
            result.x = object->x; result.y = object->y;
            result.width = object->w; result.height = object->h;
            result.point = {object->pivotX, object->pivotY};
            result.classId = object->classId;
            result.valid = true; result.observed = observed;
        }
        return result;
    };

    for (double anchor : {0.0, 0.35, 1.0})
    {
        setNodeParameter(NodeGraph::NodeKind::ChooseObject, "target_y_anchor", anchor);
        require(NodeGraph::service().evaluate(context).autoTrigger,
            "Centered detection must be in scope regardless of its tracking anchor");
    }
    frame = std::make_shared<NodeGraph::DetectionFrame>(*frame);
    frame->objects[0].x = 200;
    context.detections = frame;
    require(!NodeGraph::service().evaluate(context).autoTrigger, "Outside detection must not trigger");
    frame = std::make_shared<NodeGraph::DetectionFrame>(*frame);
    frame->objects[0].x = 140;
    context.detections = frame;
    observed = false;
    require(!NodeGraph::service().evaluate(context).autoTrigger, "Unobserved detection must not trigger");
    observed = true;
    setNodeParameter(NodeGraph::NodeKind::AutoTriggerEnabled, "enabled", 0);
    require(!NodeGraph::service().evaluate(context).autoTrigger, "Disabled Auto-Trigger must not trigger");
}

void autoTriggerHoldsThenReleasesWhenDisabled()
{
    resetFixture();
    auto state = std::make_shared<FakeState>();
    FakeInput device(state);
    auto mouse = makeMouse(&device);
    MouseLoop loop(*mouse);
    publishObject();
    waitFor(state, [&] { return state->downs == 1; }, "Auto-Trigger did not press");
    {
        std::unique_lock<std::mutex> lock(state->mutex);
        require(!state->cv.wait_for(lock, 10ms, [&] { return state->ups != 0; }),
            "Polling timeout must not release a still-current Object");
    }
    {
        setNodeParameter(NodeGraph::NodeKind::AutoTriggerEnabled,"enabled",0);
    }
    waitFor(state, [&] { return state->ups == 1; }, "Disabling auto-Trigger must release its press");
}

void loopExitReleasesButton()
{
    resetFixture();
    auto state = std::make_shared<FakeState>();
    FakeInput device(state);
    auto mouse = makeMouse(&device);
    {
        MouseLoop loop(*mouse);
        publishObject();
        waitFor(state, [&] { return state->downs == 1; }, "Auto-Trigger did not press before exit");
    }
    require(state->ups == 1, "Leaving the mouse loop must release its press");
    mouse->dispatchGraphMovement(NodeGraph::Movement{{{1,1}}});
    require(state->moves == 0, "Stopped mouse loop must not dispatch more input");
}

void pauseRejectsLateResultsAndReleasesButton()
{
    resetFixture();
    auto state = std::make_shared<FakeState>();
    FakeInput device(state);
    auto mouse = makeMouse(&device);
    MouseLoop loop(*mouse);
    publishObject();
    waitFor(state, [&] { return state->downs == 1; }, "Auto-Trigger did not press before pause");
    const auto oldGeneration = detectionBuffer.currentGeneration();
    const auto oldFrameTime = Clock::now();
    detectionBuffer.togglePaused();
    waitFor(state, [&] { return state->ups == 1; }, "Pause must release our press");
    require(!detectionBuffer.setForGeneration(oldGeneration, { cv::Rect(140, 120, 40, 80) }, { 0 }, {}, Clock::now()),
        "In-flight result must be rejected during pause");
    detectionBuffer.togglePaused();
    require(!detectionBuffer.setForGeneration(oldGeneration, { cv::Rect(140, 120, 40, 80) }, { 0 }, {}, Clock::now()),
        "In-flight result must remain invalid after resume");
    require(!detectionBuffer.setForGeneration(detectionBuffer.currentGeneration(),
        { cv::Rect(140, 120, 40, 80) }, { 0 }, {}, oldFrameTime),
        "A frame captured before pause must not be relabeled as fresh");
    {
        std::unique_lock<std::mutex> lock(state->mutex);
        require(!state->cv.wait_for(lock, 10ms, [&] { return state->downs > 1; }),
            "Resume must not resurrect the previous Object");
    }
    publishObject();
    waitFor(state, [&] { return state->downs == 2; }, "Fresh detection must work after resume");
}

void explicitPauseIsIdempotent()
{
    DetectionBuffer buffer;const auto generation=buffer.currentGeneration();
    buffer.setPaused(false);require(buffer.currentGeneration()==generation,"Setting the existing pause state invalidated frames");
    buffer.setPaused(true);require(buffer.isPaused()&&buffer.currentGeneration()==generation+1,"Explicit pause did not invalidate the generation");
    buffer.setPaused(true);require(buffer.currentGeneration()==generation+1,"Repeated MCP pause toggled or invalidated frames again");
    buffer.setPaused(false);require(!buffer.isPaused()&&buffer.currentGeneration()==generation+2,"Explicit resume did not invalidate the paused generation");
}

void pauseResumeInvalidatesQueuedMoves()
{
    resetFixture();
    auto state = std::make_shared<FakeState>();
    state->blockMoves = true;
    FakeInput device(state);
    auto mouse = makeMouse(&device);
    UnblockOnExit cleanup{ state };
    mouse->dispatchGraphMovement(NodeGraph::Movement{ { { 12, 0 } } });
    waitFor(state, [&] { return state->moves == 1; }, "Worker did not start a move");
    for (int i = 0; i < 4; ++i)
        mouse->dispatchGraphMovement(NodeGraph::Movement{ { { 12, 0 } } });
    unblock(state);
    detectionBuffer.togglePaused();
    int movesAtPause=0;
    {std::lock_guard<std::mutex> lock(state->mutex);movesAtPause=state->moves;}
    // Commands still carry the previous observation generation, including
    // commands submitted while paused. They must remain invalid after resume.
    for(int i=0;i<4;++i)mouse->dispatchGraphMovement(NodeGraph::Movement{{{12,0}}});
    detectionBuffer.togglePaused();
    {
        std::unique_lock<std::mutex> lock(state->mutex);
        require(!state->cv.wait_for(lock, 10ms, [&] { return state->moves > movesAtPause; }),
            "Queued moves from before pause must not execute after resume");
    }
    mouse->stop();
}

void publicationDoesNotWaitForSlowInput()
{
    resetFixture();
    auto state = std::make_shared<FakeState>();
    state->blockMoves = true;
    FakeInput device(state);
    auto mouse = makeMouse(&device);
    UnblockOnExit cleanup{ state };
    const auto generation = detectionBuffer.currentGeneration();
    mouse->dispatchGraphMovement(NodeGraph::Movement{ { { 12, 0 } } });
    waitFor(state, [&] { return state->moves == 1; }, "Worker did not start a move");

    std::promise<bool> published;
    auto completion = published.get_future();
    std::thread inference([&] {
        published.set_value(detectionBuffer.setForGeneration(generation, {}, {}, {}, Clock::now()));
    });
    const bool ready = completion.wait_for(2s) == std::future_status::ready;
    // Always unblock and join before checking, including on a regression.
    unblock(state);
    inference.join();
    require(ready && completion.get(), "Slow input must not block inference publication");
    mouse->stop();
}

void verifyGraphEditReleasesButton(const std::function<void(NodeGraph::Graph&, int)>& edit)
{
    resetFixture();
    auto state = std::make_shared<FakeState>();
    FakeInput device(state);
    auto mouse = makeMouse(&device);
    MouseLoop loop(*mouse);
    publishObject();
    waitFor(state, [&] { return state->downs == 1; }, "Starter graph did not press");

    auto workspace = NodeGraph::service().workspace();
    auto& graph = workspace.graphs[static_cast<std::size_t>(NodeGraph::GraphKind::AutoTrigger)];
    int sinkId = 0;
    for (const auto& node : graph.nodes)
    {
        if (node.kind == NodeGraph::NodeKind::AutoTriggerOutput)
            sinkId = node.id;
    }
    require(sinkId != 0, "Starter graph needs auto-Trigger output");
    edit(graph, sinkId);
    std::string error;
    require(NodeGraph::service().publish(workspace, error), "Disabled auto-Trigger graph must compile");
    bool released = false;
    for (int i = 0; i < 30 && !released; ++i)
    {
        // Keep the Object current so a stale-Object timeout cannot pass this test.
        publishObject();
        std::unique_lock<std::mutex> lock(state->mutex);
        released = state->cv.wait_for(lock, 2ms, [&] { return state->ups == 1; });
    }
    require(released, "Changing output graph must release its press with a current Object");
    for (int i = 0; i < 10; ++i)
    {
        publishObject();
        std::unique_lock<std::mutex> lock(state->mutex);
        require(!state->cv.wait_for(lock, 2ms, [&] { return state->downs > 1; }),
            "Disabled graph must stay released while fresh Objects continue");
    }
}

void graphOutputReleasesButton()
{
    verifyGraphEditReleasesButton([](NodeGraph::Graph& graph, int sinkId) {
        int constantId = 1;
        for (const auto& node : graph.nodes)
            constantId = std::max(constantId, node.id + 1);
        graph.nodes.push_back({ constantId, NodeGraph::NodeKind::Boolean, 0.0f, 0.0f, 0.0 });
        for (auto& link : graph.links)
            if (link.toNode == sinkId && link.toPort == 0)
                link.fromNode = constantId;
    });
}

void disconnectingOutputReleasesButton()
{
    for (const int port : { 0, 1 })
        verifyGraphEditReleasesButton([port](NodeGraph::Graph& graph, int sinkId) {
            graph.links.erase(std::remove_if(graph.links.begin(), graph.links.end(),
                [sinkId, port](const NodeGraph::Link& link) {
                    return link.toNode == sinkId && link.toPort == port;
                }), graph.links.end());
        });
}

void deletingOutputReleasesButton()
{
    verifyGraphEditReleasesButton([](NodeGraph::Graph& graph, int sinkId) {
        graph.nodes.erase(std::remove_if(graph.nodes.begin(), graph.nodes.end(),
            [sinkId](const NodeGraph::Node& node) { return node.id == sinkId; }), graph.nodes.end());
        graph.links.erase(std::remove_if(graph.links.begin(), graph.links.end(),
            [sinkId](const NodeGraph::Link& link) {
                return link.fromNode == sinkId || link.toNode == sinkId;
            }), graph.links.end());
        for (auto& group : graph.groups)
            group.nodes.erase(std::remove(group.nodes.begin(), group.nodes.end(), sinkId), group.nodes.end());
    });
}

void bypassingOutputReleasesButton()
{
    verifyGraphEditReleasesButton([](NodeGraph::Graph& graph, int sinkId) {
        for (auto& node : graph.nodes)
            if (node.id == sinkId)
                node.bypassed = true;
    });
}

void layoutOnlyEditKeepsHeldButton()
{
    resetFixture();
    auto state = std::make_shared<FakeState>();
    FakeInput device(state);
    auto mouse = makeMouse(&device);
    MouseLoop loop(*mouse);
    publishObject();
    waitFor(state, [&] { return state->downs == 1; }, "Starter graph did not press before layout edit");
    auto workspace = NodeGraph::service().workspace();
    const auto revision = NodeGraph::service().revision();
    workspace.graphs[1].nodes.front().x += 64.0f;
    workspace.graphs[1].nodes.front().collapsed = true;
    workspace.graphs[1].panX += 32.0f;
    workspace.graphs[1].groups.front().title = "Moved controls";
    std::string error;
    require(NodeGraph::service().publish(workspace, error), "Layout-only graph edit must compile");
    require(NodeGraph::service().revision() == revision, "Layout-only edit must preserve execution revision");
    for (int i = 0; i < 15; ++i)
    {
        publishObject();
        std::unique_lock<std::mutex> lock(state->mutex);
        require(!state->cv.wait_for(lock, 2ms, [&] { return state->ups != 0 || state->downs != 1; }),
            "Moving or collapsing nodes must not interrupt the held output");
    }
}

void graphCoordinatesDriveMovement()
{
    resetFixture();
    auto workspace = NodeGraph::service().workspace();
    auto& graph = workspace.graphs[static_cast<std::size_t>(NodeGraph::GraphKind::tracking)];
    graph.groups.clear();
    graph.nodes = {
        { 1, NodeGraph::NodeKind::Boolean, 0.0f, 0.0f, 1.0 },
        { 2, NodeGraph::NodeKind::Number, 0.0f, 0.0f, 100.0 },
        { 3, NodeGraph::NodeKind::Number, 0.0f, 0.0f, 160.0 },
        { 4, NodeGraph::NodeKind::MakePoint },
        { 5, NodeGraph::NodeKind::trackingOutput },
        { 6, NodeGraph::NodeKind::Number, 0.0f, 0.0f, 1.0 },
        { 7, NodeGraph::NodeKind::MouseDelta },
        { 8, NodeGraph::NodeKind::Center }
    };
    graph.links = {
        { 1, 0, 5, 0 }, { 2, 0, 4, 0 }, { 3, 0, 4, 1 },
        { 4, 0, 7, 0 }, { 6, 0, 7, 1 }, { 8, 0, 7, 2 }, { 7, 0, 5, 1 }
    };
    // Disable the other output directly, so no Object selection is evaluated
    // anywhere in this workspace despite a detection being available.
    auto& TriggerGraph = workspace.graphs[static_cast<std::size_t>(NodeGraph::GraphKind::AutoTrigger)];
    int disabledSource = 0, TriggerSink = 0;
    for (auto& node : TriggerGraph.nodes)
    {
        if (node.kind == NodeGraph::NodeKind::AutoTriggerEnabled)
        {
            node.kind = NodeGraph::NodeKind::Boolean;
            node.value = 0.0;
            node.parameters.clear();node.textParameters.clear();
            disabledSource = node.id;
        }
        if (node.kind == NodeGraph::NodeKind::AutoTriggerOutput)
            TriggerSink = node.id;
    }
    for (auto& link : TriggerGraph.links)
        if (link.toNode == TriggerSink && link.toPort == 0)
            link.fromNode = disabledSource;
    std::string error;
    require(NodeGraph::service().publish(workspace, error), "Custom coordinates graph must compile");

    // No trackinging hotkey or Object source: this graph intentionally enables a
    // point assembled by the user and drives its own movement conversion.
    trackinging = false;
    config.tracker_enabled = true;
    auto state = std::make_shared<FakeState>();
    FakeInput device(state);
    auto mouse = makeMouse(&device);
    MouseLoop loop(*mouse);
    require(detectionBuffer.setForGeneration(detectionBuffer.currentGeneration(),
        { cv::Rect(220, 120, 40, 80) }, { 0 }, { 0.9f }, Clock::now()),
        "Custom graph Object must be accepted");
    waitFor(state, [&] { return state->moves > 0; }, "Graph gate did not activate movement");
    std::lock_guard<std::mutex> lock(state->mutex);
    require(state->lastDx < 0 && state->lastDy == 0,
        "Graph coordinates must drive movement rather than the detected pivot");
    {
        std::lock_guard<std::mutex> trackerLock(g_trackerDebugMutex);
        require(g_trackerDebugTracks.empty(), "Disconnected selection nodes must not run a hidden tracker");
    }
}

void StabilizationGraphWorksWithoutObject()
{
    resetFixture();
    trackinging = false;
    Triggering = true;
    zooming = true;
    config.easynoStabilization = true;
    config.easynoStabilizationstrength = 3.0f;
    setNodeParameter(NodeGraph::NodeKind::StabilizationEnabled,"enabled",1);
    setNodeParameter(NodeGraph::NodeKind::StabilizationStrength,"strength",3);
    setNodeParameter(NodeGraph::NodeKind::MouseProfile,"sens",2);
    setNodeParameter(NodeGraph::NodeKind::MouseProfile,"pitch",0.03);
    setNodeParameter(NodeGraph::NodeKind::MouseProfile,"fov_y",80);
    config.game_profiles.at("TEST").sens=1000;
    auto state = std::make_shared<FakeState>();
    state->blockMoves=true;
    FakeInput device(state);
    auto mouse = makeMouse(&device);
    const auto since=Clock::now();bool moved=false;
    {
        MouseLoop loop(*mouse);
        {std::unique_lock<std::mutex> lock(state->mutex);moved=state->cv.wait_for(lock,2s,[&]{return state->moves>0;});}
        shouldExit=true;unblock(state);
    }
    require(moved,"Stabilization graph must run without an tracking Object");
    require(state->lastDx == 0 && state->lastDy == 3,
        "Stabilization graph must use configured strength independently of inactive tracking");
    require(std::abs(mouse->getMotionCompensationSince(since).second-3*2*0.03*320/80)<1e-9,
        "The control loop failed to send node calibration to Stabilization feedback");
}

void fractionalStabilizationPreservesMovementAndFeedback()
{
    for (double strength : {0.4, 0.1, 0.99, 1.0, 1.25, 3.0})
    {
        resetFixture();
        trackinging = false;
        Triggering = zooming = true;
        setNodeParameter(NodeGraph::NodeKind::StabilizationEnabled, "enabled", 1);
        setNodeParameter(NodeGraph::NodeKind::StabilizationStrength, "strength", strength);
        setNodeParameter(NodeGraph::NodeKind::MouseProfile, "sens", 2);
        setNodeParameter(NodeGraph::NodeKind::MouseProfile, "pitch", 0.03);
        setNodeParameter(NodeGraph::NodeKind::MouseProfile, "fov_y", 80);
        auto state = std::make_shared<FakeState>();
        state->blockMoves = true;
        state->blockAtMove = 8;
        FakeInput device(state);
        auto mouse = makeMouse(&device);
        const auto since = Clock::now();
        bool moved = false;
        {
            MouseLoop loop(*mouse);
            {
                std::unique_lock<std::mutex> lock(state->mutex);
                moved = state->cv.wait_for(lock, 2s, [&] { return state->moves == state->blockAtMove; });
            }
            shouldExit = true;
            unblock(state);
        }
        const auto label = "Stabilization strength " + std::to_string(strength);
        require(moved, (label + " produced no sustained movement").c_str());
        int total = 0;
        bool sentFraction = false;
        for (const auto& [dx, dy] : state->movements)
        {
            require(dx == 0 && (dy == static_cast<int>(std::floor(strength)) ||
                dy == static_cast<int>(std::ceil(strength))),
                (label + " produced an unexpected device step").c_str());
            sentFraction = sentFraction || dy > strength;
            total += dy;
        }
        if (strength != std::floor(strength))
            require(sentFraction, (label + " lost its fractional counts").c_str());
        require(std::abs(mouse->getMotionCompensationSince(since).second - total * 2 * 0.03 * 320 / 80) < 1e-9,
            (label + " recorded feedback for unsent fractional movement").c_str());
    }
}

void editorCaptureReleasesAndBlocksInput()
{
    resetFixture();
    auto state=std::make_shared<FakeState>();FakeInput device(state);auto mouse=makeMouse(&device);
    MouseLoop loop(*mouse);publishObject();
    waitFor(state,[&]{return state->downs==1;},"Input capture fixture did not press");
    editorInputCaptured=true;detectionBuffer.cv.notify_all();
    waitFor(state,[&]{return state->ups==1;},"Opening the editor must release the held button");
    Triggering=true;zooming=true;setNodeParameter(NodeGraph::NodeKind::StabilizationEnabled,"enabled",1);
    setNodeParameter(NodeGraph::NodeKind::StabilizationStrength,"strength",3);
    publishObject();mouse->dispatchGraphMovement(NodeGraph::Movement{{{7,0}}});mouse->pressMouse();
    std::unique_lock<std::mutex> lock(state->mutex);const int moves=state->moves;
    require(!state->cv.wait_for(lock,25ms,[&]{return state->moves>moves||state->downs>1;}),
        "Editor gestures must not trigger tracking, Stabilization, queued movement or button presses");
    require(!graphtrackingActive.load(),"The editor must clear active control state");
    lock.unlock();Triggering=false;zooming=false;editorInputCaptured=false;publishObject();
    waitFor(state,[&]{return state->downs==2;},"Control must resume after the editor releases input");
}
void drawingSamplesLatestMotionWhileEditorOwnsInput()
{
    resetFixture();using namespace NodeGraph;
    auto workspace=service().workspace();for(auto& graph:workspace.graphs){graph.nodes.clear();graph.links.clear();graph.groups.clear();graph.ties.clear();}
    auto& graph=workspace.graphs[0];graph.nodes={defaultNode(NodeKind::Detections,1),defaultNode(NodeKind::ChooseObject,2),defaultNode(NodeKind::ObjectPosition,3),
        defaultNode(NodeKind::MotionEstimate,4),defaultNode(NodeKind::MotionVelocity,5),defaultNode(NodeKind::DrawPoint,6),defaultNode(NodeKind::RenderDrawing,7)};
    graph.nodes[3].parameters["kalman_enabled"]=1;graph.nodes[3].parameters["kalman_warmup_frames"]=0;graph.nodes[6].parameters["game_overlay_max_fps"]=30;
    graph.links={{1,0,2,0},{2,0,3,0},{3,0,4,0},{4,0,5,0},{5,0,6,1},{6,0,7,1}};
    std::string error;require(service().publish(workspace,error),error.c_str());editorInputCaptured=true;
    auto state=std::make_shared<FakeState>();FakeInput device(state);auto mouse=makeMouse(&device);MouseLoop loop(*mouse);publishObject();
    {
        std::unique_lock<std::mutex> lock(NodeVision::drawingMutex);
        require(NodeVision::drawingChanged.wait_for(lock,2s,[]{return NodeVision::drawingCalls>=1;}),"Opening the editor stopped the graph drawing worker");
    }
    require(detectionBuffer.setForGeneration(detectionBuffer.currentGeneration(),{cv::Rect(180,120,40,80)},{0},{0.9f},Clock::now()),"Drawing observation was rejected");
    {
        std::unique_lock<std::mutex> lock(NodeVision::drawingMutex);
        require(NodeVision::drawingChanged.wait_for(lock,2s,[]{return NodeVision::drawingCalls>=2;}),"Throttled drawing did not refresh");
        require(NodeVision::testDrawing&&NodeVision::testDrawing->commands[0].from.x>0,"A drawing sampled after frame arrival failed to update estimated velocity");
    }
    std::lock_guard<std::mutex> lock(state->mutex);require(state->moves==0&&state->downs==0,"Visual drawing injected physical controls while editing");
}

void explicitScopeNodeControlsTriggering()
{
    resetFixture();
    auto workspace = NodeGraph::service().workspace();
    auto& graph = workspace.graphs[static_cast<std::size_t>(NodeGraph::GraphKind::AutoTrigger)];
    int scopeId = 0;
    for (auto& node : graph.nodes)
    {
        if (node.kind == NodeGraph::NodeKind::BoxContainsPoint)
        {
            scopeId = node.id;
            node.kind = NodeGraph::NodeKind::Boolean;
            node.value = 1.0;
            node.parameters.clear();node.textParameters.clear();
        }
    }
    require(scopeId != 0, "Starter graph needs explicit scope check");
    graph.links.erase(std::remove_if(graph.links.begin(), graph.links.end(),
        [scopeId](const NodeGraph::Link& link) { return link.toNode == scopeId; }), graph.links.end());
    std::string error;
    require(NodeGraph::service().publish(workspace, error), "Explicit scope bypass graph must compile");
    auto state = std::make_shared<FakeState>();
    FakeInput device(state);
    auto mouse = makeMouse(&device);
    MouseLoop loop(*mouse);
    require(detectionBuffer.setForGeneration(detectionBuffer.currentGeneration(),
        { cv::Rect(220, 120, 40, 80) }, { 0 }, { 0.9f }, Clock::now()),
        "Scope graph Object must be accepted");
    waitFor(state, [&] { return state->downs == 1; },
        "Replacing ScopeCheck must remove the scope condition instead of retaining a hidden gate");
}

void graphApplyDoesNotResurrectExpiredObject()
{
    resetFixture();
    auto state = std::make_shared<FakeState>();
    FakeInput device(state);
    auto mouse = makeMouse(&device);
    MouseLoop loop(*mouse);
    publishObject();
    waitFor(state, [&] { return state->downs == 1; }, "Starter graph did not press before expiry");
    waitFor(state, [&] { return state->ups == 1; }, "Stale Object must release Triggering");
    std::string error;
    require(NodeGraph::service().publish(NodeGraph::service().workspace(), error), "Reapplying graph must compile");
    std::unique_lock<std::mutex> lock(state->mutex);
    require(!state->cv.wait_for(lock, 15ms, [&] { return state->downs > 1; }),
        "Reapplying graph must not relabel old detections as current Objects");
}

void smartKalmanNisAdaptsOnManeuverAndMatchesNominal()
{
    using namespace tracking;
    trackingKalmanSettings settings;
    settings.warmup_frames = 0;
    settings.velocity_damping = 0.0;
    settings.adaptive_nis_enabled = true;
    const double dt = 0.1;

    // Each axis adapts independently, affecting its next observation's gain.
    for (double hint : { 0.0, 1.0, 100.0 })
    for (double gain : { 0.0, 0.35, 1000.0 })
    for (double alpha : { 0.0, 0.25, 1.0 })
    {
        settings.tracker_smoothing_hint = hint;
        settings.adaptive_nis_gain = gain;
        settings.adaptive_nis_ema_alpha = alpha;
        trackingKalman2D filter;
        filter.setSettings(settings);
        filter.update(0, 0, dt, 0);
        filter.update(1, 80, dt, 0);
        const auto actual = filter.update(3, 70, dt, 0);

        const double r = settings.measurement_noise;
        const double qv = settings.process_noise_velocity;
        const double a = r + dt * dt * qv + settings.process_noise_position * dt;
        const double b = dt * qv;
        const double s = a + r;
        const auto expected = [&](double observation, double next) {
            const double nis = observation * observation / s;
            const double clampedAlpha = std::clamp(alpha, 0.05, 1.0);
            const double ema = (1.0 - clampedAlpha) + clampedAlpha * nis;
            const double threshold = 1.35 / (1.0 + 0.5 * std::clamp(hint, 0.0, 20.0));
            const double multiplier = std::clamp(1.0 + std::clamp(gain, 0.0, 2.0) *
                std::max(0.0, ema - threshold), 1.0, 50000.0 / qv);
            const double p00 = (1.0 - a / s) * a;
            const double p01 = (1.0 - a / s) * b;
            const double p10 = b - b / s * a;
            const double p11 = qv + qv * multiplier * dt - b / s * b;
            const double nextP00 = p00 + dt * (p01 + p10 + dt * p11) + settings.process_noise_position * dt;
            const double nextGain = nextP00 / (nextP00 + r);
            const double predicted = observation * (a / s + b / s * dt);
            return predicted + nextGain * (next - predicted);
        };
        require(std::abs(actual.estimate_x - expected(1.0, 3.0)) < 1e-10 &&
            std::abs(actual.estimate_y - expected(80.0, 70.0)) < 1e-10,
            "Adaptive Kalman must use per-axis NIS, EMA, smoothing threshold, and capped velocity noise");
    }

    // Below threshold, adaptive and legacy paths must remain nominal.
    settings.adaptive_nis_gain = 0.35;
    settings.adaptive_nis_ema_alpha = 0.25;
    settings.tracker_smoothing_hint = 0.0;
    trackingKalman2D adaptive, legacy;
    adaptive.setSettings(settings);
    settings.adaptive_nis_enabled = false;
    legacy.setSettings(settings);
    for (int i = 0; i < 30; ++i)
    {
        const auto a = adaptive.update(i * 0.01, -i * 0.02, dt, 0.2);
        const auto b = legacy.update(i * 0.01, -i * 0.02, dt, 0.2);
        require(a.estimate_x == b.estimate_x && a.estimate_y == b.estimate_y &&
            a.velocity_x == b.velocity_x && a.velocity_y == b.velocity_y &&
            a.predicted_x == b.predicted_x && a.predicted_y == b.predicted_y,
            "Below-threshold NIS must preserve nominal Kalman output");
    }

    settings.adaptive_nis_enabled = true;
    settings.measurement_noise = 1e-4;
    settings.process_noise_position = 1e-4;
    settings.process_noise_velocity = 50000.0;
    adaptive.setSettings(settings);
    adaptive.reset();
    for (int i = 0; i < 2000; ++i)
    {
        const auto result = adaptive.update(i % 2 ? 20000 : -20000, i % 3 ? 10000 : -10000,
            i % 2 ? 0.0001 : 0.25, 0.2);
        require(std::isfinite(result.estimate_x) && std::isfinite(result.estimate_y) &&
            std::isfinite(result.velocity_x) && std::isfinite(result.velocity_y) &&
            std::abs(result.velocity_x) <= settings.max_velocity && std::abs(result.velocity_y) <= settings.max_velocity,
            "Adaptive covariance must remain finite and respect velocity limits");
    }
}

void smartControlModeTogglePreservesLegacyBehavior()
{
    using namespace tracking;
    trackingKalmanSettings settings;
    settings.warmup_frames = 0;
    trackingKalman2D toggled, fresh;
    settings.adaptive_nis_enabled = true;
    toggled.setSettings(settings);
    toggled.update(0, 0, 0.1, 0);
    toggled.update(100, 200, 0.1, 0);
    toggled.reset();
    fresh.setSettings(settings);
    for (int i = 0; i < 5; ++i)
    {
        const auto a = toggled.update(i * 3, i * -5, 0.1, 0.2);
        const auto b = fresh.update(i * 3, i * -5, 0.1, 0.2);
        require(a.estimate_x == b.estimate_x && a.velocity_y == b.velocity_y,
            "Reset must clear adaptive NIS history");
    }
    settings.adaptive_nis_enabled = false;
    toggled.setSettings(settings);
    fresh.setSettings(settings);
    for (int i = 0; i < 5; ++i)
    {
        const auto a = toggled.update(300 - i * 2, i * 10, 0.1, 0.2);
        const auto b = fresh.update(300 - i * 2, i * 10, 0.1, 0.2);
        require(a.estimate_x == b.estimate_x && a.velocity_y == b.velocity_y,
            "Disabling adaptive NIS must resume legacy updates");
    }
    // Both filters retain identical covariance with zero adaptation, while
    // only one has accumulated large NIS history.
    trackingKalman2D history, noHistory;
    settings.adaptive_nis_enabled = true;
    settings.adaptive_nis_gain = 0.0;
    history.setSettings(settings);
    settings.adaptive_nis_enabled = false;
    noHistory.setSettings(settings);
    for (int i = 0; i < 4; ++i)
    {
        history.update(i % 2 ? 300 : -300, 0, 0.1, 0);
        noHistory.update(i % 2 ? 300 : -300, 0, 0.1, 0);
    }
    history.setSettings(settings);
    settings.adaptive_nis_enabled = true;
    settings.adaptive_nis_gain = 0.35;
    history.setSettings(settings);
    noHistory.setSettings(settings);
    for (int i = 0; i < 3; ++i)
    {
        const auto a = history.update(0, 0, 0.1, 0);
        const auto b = noHistory.update(0, 0, 0.1, 0);
        require(a.estimate_x == b.estimate_x && a.velocity_x == b.velocity_x,
            "Re-enabling adaptive NIS must start with nominal history");
    }
}

void modularPredictionMatchesOriginalFilter()
{
    using namespace NodeGraph;
    for(bool enabled:{false,true})for(int warmup:{0,2,20})for(double damping:{0.0,0.08,3.0})
    {
        resetFixture();captureFps=60;auto mouse=makeMouse(nullptr);
        Workspace original;for(std::size_t g=0;g<GraphCount;++g)original.graphs[g].kind=static_cast<GraphKind>(g);
        auto& graph=original.graphs[0];
        for(auto entry:std::vector<std::pair<int,NodeKind>>{{1,NodeKind::Boolean},{2,NodeKind::Center},{3,NodeKind::Prediction},{4,NodeKind::PointX},{5,NodeKind::StabilizationOutput},{6,NodeKind::ZoomHeld}})
            graph.nodes.push_back(defaultNode(entry.second,entry.first));
        auto& prediction=graph.nodes[2];prediction.parameters["lookahead"]=0.1;prediction.parameters["kalman_enabled"]=enabled;
        prediction.parameters["kalman_velocity_damping"]=damping;prediction.parameters["kalman_warmup_frames"]=warmup;
        prediction.parameters["kalman_additional_prediction_ms"]=-80;prediction.parameters["draw_futurePositions"]=1;
        graph.links={{2,0,3,0},{6,0,3,2},{3,0,4,0},{1,0,5,0},{4,0,5,1}};
        const auto pin=[](const char* key){const auto& inputs=definition(NodeKind::Prediction).inputs;for(std::size_t i=0;i<inputs.size();++i)if(inputs[i].defaultParameter&&std::string(inputs[i].defaultParameter)==key)return static_cast<int>(i);throw std::runtime_error("Missing prediction binding");};
        auto lead=defaultNode(NodeKind::Number,7);lead.value=0.1;auto decay=defaultNode(NodeKind::Number,8);decay.value=damping;
        graph.nodes.push_back(lead);graph.nodes.push_back(decay);
        graph.links.push_back({7,0,3,1});graph.links.push_back({8,0,3,pin("kalman_velocity_damping")});graph.links.push_back({1,0,3,pin("draw_futurePositions")});
        std::string text,error;require(serialize(original,text,error),"Cannot serialize the combined prediction fixture");
        text.replace(0,text.find('\n'),"VP_NODE_GRAPH 17");Workspace expanded;
        require(deserialize(text,expanded,error),"An old prediction graph did not expand");
        auto& split=expanded.graphs[0];int estimator=0,position=0;
        for(const auto& node:split.nodes){if(node.kind==NodeKind::MotionEstimate)estimator=node.id;if(node.kind==NodeKind::MotionPosition)position=node.id;}
        split.nodes.push_back(defaultNode(NodeKind::SetMotion,90));split.nodes.push_back(defaultNode(NodeKind::GetMotion,91));split.nodes.push_back(defaultNode(NodeKind::RerouteMotion,92));
        for(auto& link:split.links)if(link.toNode==position&&link.toPort==0)link.fromNode=92;
        split.links.push_back({estimator,0,90,0});split.links.push_back({91,0,92,0});
        Service service;require(service.publish(expanded,error),"Expanded prediction graph did not compile");
        Context context;context.captureFps=60;context.observationDelaySeconds=0.035;
        auto observed=Clock::now();int updates=0;std::vector<Point> trail;
        context.estimateMotion=[&](int key,Point point,const Node& node,bool reset){++updates;return mouse->graphEstimateMotion(key,point,observed,node,reset);};
        context.futureTrail=[&](const MotionData& motion,double seconds,const Node& node){trail.clear();for(int i=1;i<=parameter(node,"prediction_futurePositions");++i)trail.push_back(projectPoint(motion.position,motion.velocity,seconds+i/60.0,motion.damping,motion.futureReady));};
        tracking::trackingKalman2D reference;tracking::trackingKalmanSettings settings;
        settings.enabled=enabled;settings.velocity_damping=damping;settings.warmup_frames=warmup;
        for(int frame=0;frame<24;++frame)
        {
            const double gap=frame==0?0:frame==14?0.7:frame==19?-0.016:0.016;
            observed+=std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(gap));
            context.center={120+frame*1.7,140+std::sin(frame*0.3)*8};context.zoomHeld=frame==8;updates=0;
            reference.setSettings(settings);if(context.zoomHeld||gap<0||gap>0.5)reference.reset();
            const double seconds=0.1+0.035-0.08;
            const auto expected=reference.update(context.center.x,context.center.y,gap>0?std::clamp(gap,1.0/500,0.25):1.0/60,seconds);
            const auto actual=service.evaluate(context);
            require(actual.Stabilization&&updates==1,"Position, velocity and trail advanced the filter more than once per observation");
            require(std::abs(actual.StabilizationStrength-expected.predicted_x)<1e-8,"Modular projection changed Kalman, damping, warmup, delay or reset behavior");
            require(trail.size()==20,"Modular prediction lost future positions");
            for(std::size_t i=0;i<trail.size();++i)
            {const auto point=reference.predict(seconds+(i+1)/60.0);require(std::abs(point.first-trail[i].x)<1e-8&&std::abs(point.second-trail[i].y)<1e-8,"Modular prediction changed the future trail");}
        }
    }
}
void predictionNodesKeepIndependentState()
{
    resetFixture();
    config.kalman_enabled = true;
    config.kalman_process_noise_position = 40.0f;
    config.kalman_process_noise_velocity = 1800.0f;
    config.kalman_measurement_noise = 35.0f;
    config.kalman_velocity_damping = 0.08f;
    config.kalman_max_velocity = 20000.0f;
    config.kalman_warmup_frames = 0;
    config.predictionInterval = 0.1f;
    auto interleaved = makeMouse(nullptr);
    auto isolated = makeMouse(nullptr);
    const auto time = Clock::now();
    auto prediction=NodeGraph::defaultNode(NodeGraph::NodeKind::Prediction,1);
    prediction.parameters["kalman_warmup_frames"]=0;
    prediction.parameters["kalman_velocity_damping"]=0.08;
    prediction.parameters["kalman_compensate_detection_delay"]=0;
    interleaved->graphPredict(1, 100, 160, time,prediction,0.1,false);
    interleaved->graphPredict(2, 700, 160, time,prediction,0.1,false);
    isolated->graphPredict(1, 100, 160, time,prediction,0.1,false);
    isolated->graphPredict(3, 100, 160, time,prediction,0.0,false);
    const auto actual = interleaved->graphPredict(1, 115, 160, time + 16ms,prediction,0.1,false);
    const auto expected = isolated->graphPredict(1, 115, 160, time + 16ms,prediction,0.1,false);
    const auto unprojected = isolated->graphPredict(3, 115, 160, time + 16ms,prediction,0.0,false);
    require(std::abs(actual.first - expected.first) < 0.000001 &&
        std::abs(actual.second - expected.second) < 0.000001,
        "Prediction node filters must not consume another node's observations");
    tracking::trackingKalman2D reference;
    tracking::trackingKalmanSettings settings;
    settings.warmup_frames=0;
    reference.setSettings(settings);
    reference.update(100,160,0.016,0.0);
    const auto projection=reference.update(115,160,0.016,0.1);
    require(projection.predicted_x>projection.estimate_x &&
        std::abs(actual.first-projection.predicted_x)<0.000001 &&
        std::abs(unprojected.first-projection.estimate_x)<0.000001,
        "Configured lookahead must project motion when the optional prediction lead is zero");
}

void smartKalmanPerAxisNisAdaptsIndependently()
{
    tracking::trackingKalmanSettings legacySettings;
    legacySettings.warmup_frames = 0;
    legacySettings.velocity_damping = 0.0;

    tracking::trackingKalmanSettings adaptiveSettings = legacySettings;
    adaptiveSettings.adaptive_nis_enabled = true;
    adaptiveSettings.adaptive_nis_gain = 2.0;
    adaptiveSettings.adaptive_nis_ema_alpha = 1.0;

    tracking::trackingKalman2D legacy;
    tracking::trackingKalman2D adaptive;
    legacy.setSettings(legacySettings);
    adaptive.setSettings(adaptiveSettings);
    legacy.update(0.0, 0.0, 0.016, 0.0);
    adaptive.update(0.0, 0.0, 0.016, 0.0);

    bool xAdapted = false;
    for (int frame = 1; frame <= 20; ++frame)
    {
        const double x = frame <= 10 ? frame * 15.0 : (20 - frame) * 15.0;
        const auto legacyTelemetry = legacy.update(x, 0.0, 0.016, 0.0);
        const auto adaptiveTelemetry = adaptive.update(x, 0.0, 0.016, 0.0);
        require(adaptiveTelemetry.estimate_y == legacyTelemetry.estimate_y &&
            adaptiveTelemetry.velocity_y == legacyTelemetry.velocity_y,
            "X-axis maneuver detection must not adapt the Y-axis filter");
        xAdapted = xAdapted ||
            std::abs(adaptiveTelemetry.estimate_x - legacyTelemetry.estimate_x) > 1e-6 ||
            std::abs(adaptiveTelemetry.velocity_x - legacyTelemetry.velocity_x) > 1e-6;
    }
    require(xAdapted, "Adaptive NIS must increase process noise for an active X-axis maneuver");

    adaptive.reset();
    tracking::trackingKalman2D freshAdaptive;
    freshAdaptive.setSettings(adaptiveSettings);
    adaptive.update(5.0, 0.0, 0.016, 0.0);
    freshAdaptive.update(5.0, 0.0, 0.016, 0.0);
    const auto afterReset = adaptive.update(35.0, 0.0, 0.016, 0.0);
    const auto fresh = freshAdaptive.update(35.0, 0.0, 0.016, 0.0);
    require(afterReset.estimate_x == fresh.estimate_x &&
        afterReset.velocity_x == fresh.velocity_x,
        "Reset must restore the adaptive NIS EMA to its initial value");

    adaptiveSettings.adaptive_nis_gain = 3.0;
    adaptiveSettings.adaptive_nis_ema_alpha = 0.0;
    adaptiveSettings.tracker_smoothing_hint = 21.0;
    adaptive.setSettings(adaptiveSettings);
    require(adaptive.settings().adaptive_nis_gain == 2.0 &&
        adaptive.settings().adaptive_nis_ema_alpha == 0.05 &&
        adaptive.settings().tracker_smoothing_hint == 20.0,
        "Adaptive NIS tuning settings must be clamped to their supported ranges");
}

void nodeProfilesIgnoreGlobalTuning()
{
    resetFixture();
    auto mouse=makeMouse(nullptr);
    auto a=NodeGraph::defaultNode(NodeGraph::NodeKind::MouseDelta,1),b=a;
    a.parameters["sens"]=b.parameters["sens"]=1;
    a.parameters["yaw"]=a.parameters["pitch"]=1;
    b.parameters["yaw"]=b.parameters["pitch"]=0.5;
    const auto first=mouse->graphMouseDelta(240,160,1,{160,160},a);
    const auto second=mouse->graphMouseDelta(240,160,1,{160,160},b);
    require(!first.steps.empty()&&!second.steps.empty()&&second.steps[0].dx>first.steps[0].dx*1.9,
        "Mouse Delta instances must have independent sensitivity");
    config.game_profiles.at("TEST").sens=100;
    config.fovX=1;
    const auto after=mouse->graphMouseDelta(240,160,1,{160,160},a);
    require(after.steps[0].dx==first.steps[0].dx&&after.pixelScaleX==first.pixelScaleX,
        "Node-owned profile must not read later global settings");
}

void cancelingtrackingQueueKeepsOtherWindState()
{
    resetFixture();
    auto mouse=makeMouse(nullptr);
    auto wind=NodeGraph::defaultNode(NodeGraph::NodeKind::WindMotion,1);
    wind.parameters["wind_G"]=0.05;wind.parameters["wind_W"]=0;
    wind.parameters["wind_M"]=10;wind.parameters["wind_D"]=100;
    NodeGraph::Movement input;input.steps.push_back({1,0});
    int moved=0;
    for(int i=0;i<40;++i)
    {
        const auto output=mouse->graphWindMotion(1000002,input,wind);
        for(const auto& step:output.steps)moved+=step.dx;
        // This cancellation happens for an inactive tracking output even while a
        // different graph continues using its own Wind node.
        mouse->clearQueuedMoves();
    }
    require(moved>0,"Canceling the tracking queue must not erase another active Wind node's residual state");
}

void predictionInTriggerBranchSurvivesInactivetracking()
{
    resetFixture();
    using K=NodeGraph::NodeKind;
    auto workspace=NodeGraph::service().workspace();
    workspace.graphs[0].nodes.clear();workspace.graphs[0].links.clear();workspace.graphs[0].groups.clear();
    auto& graph=workspace.graphs[1];graph.nodes.clear();graph.links.clear();graph.groups.clear();
    for(const auto& entry:std::vector<std::pair<int,K>>{{1,K::Detections},{2,K::ObjectNearest},{3,K::ObjectObserved},
        {4,K::trackingPoint},{5,K::Prediction},{6,K::PointX},{7,K::Greater},{8,K::Number},{9,K::AutoTriggerOutput}})
        graph.nodes.push_back(NodeGraph::defaultNode(entry.second,entry.first));
    graph.nodes[4].parameters["kalman_warmup_frames"]=0;
    graph.nodes[4].parameters["kalman_compensate_detection_delay"]=0;
    graph.nodes[4].parameters["lookahead"]=0.2;
    graph.nodes[7].value=1;
    graph.links={{1,0,2,0},{2,0,3,0},{2,0,4,0},{4,0,5,0},{5,0,6,0},{6,0,7,0},{8,0,7,1},{7,0,9,0},{2,0,9,1}};
    std::string error;require(NodeGraph::service().publish(workspace,error),"Trigger prediction graph must compile");
    auto state=std::make_shared<FakeState>();FakeInput input(state);auto mouse=makeMouse(&input);MouseLoop loop(*mouse);
    bool advanced=false;
    for(int frame=0;frame<20&&!advanced;++frame)
    {
        const int x=80+frame*5;
        require(detectionBuffer.setForGeneration(detectionBuffer.currentGeneration(),{cv::Rect(x,120,40,80)},{0},{0.9f},Clock::now()),"Moving observation must publish");
        std::this_thread::sleep_for(20ms);
        const auto telemetry=NodeGraph::service().telemetry();
        double raw=0,predicted=0;bool hasRaw=false,hasPrediction=false;
        for(const auto& sample:telemetry.graphs[1])
        {
            if(sample.nodeId==4&&sample.value.valid){raw=sample.value.point.x;hasRaw=true;}
            if(sample.nodeId==5&&sample.value.valid){predicted=sample.value.point.x;hasPrediction=true;}
        }
        advanced=hasRaw&&hasPrediction&&predicted>raw+1;
    }
    require(advanced,"Prediction used only by Auto Trigger must accumulate state while tracking output is inactive");
    require(!graphtrackingActive.load(),"Trigger-only prediction must not implicitly activate trackinging");
}

void selectionNodesUseTheirOwnFilteredStreams()
{
    resetFixture();
    using K=NodeGraph::NodeKind;
    auto workspace=NodeGraph::service().workspace();
    for(int index=0;index<2;++index)
    {
        auto& graph=workspace.graphs[index];graph.nodes.clear();graph.links.clear();graph.groups.clear();
        for(const auto& entry:std::vector<std::pair<int,K>>{{1,K::Detections},{2,K::FilterClasses},{3,K::ObjectTracker},
            {4,K::Boolean},{5,K::ObjectObserved}}) graph.nodes.push_back(NodeGraph::defaultNode(entry.second,entry.first));
        graph.nodes[1].parameters["class_a"]=index;graph.nodes[1].parameters["class_b_enabled"]=0;
        graph.nodes[2].parameters["confidence_threshold"]=0.15;
        graph.nodes[2].parameters["target_y_anchor"]=index==0?0.1:0.9;
        graph.nodes[3].value=1;
        graph.links={{1,0,2,0},{2,0,3,0},{4,0,3,1},{3,0,5,0}};
        if(index==0)
        {
            for(const auto& entry:std::vector<std::pair<int,K>>{{6,K::trackingPoint},{7,K::MouseDelta},{8,K::Number},{9,K::Center},{10,K::trackingOutput}})
                graph.nodes.push_back(NodeGraph::defaultNode(entry.second,entry.first));
            graph.nodes[7].value=1;
            graph.links.insert(graph.links.end(),{{3,0,6,0},{6,0,7,0},{8,0,7,1},{9,0,7,2},{5,0,10,0},{7,0,10,1}});
        }
        else
        {
            graph.nodes.push_back(NodeGraph::defaultNode(K::AutoTriggerOutput,10));
            graph.links.insert(graph.links.end(),{{5,0,10,0},{3,0,10,1}});
        }
    }
    std::string error;require(NodeGraph::service().publish(workspace,error),"Independent selection graphs must compile");
    auto state=std::make_shared<FakeState>();FakeInput input(state);auto mouse=makeMouse(&input);MouseLoop loop(*mouse);
    bool matched=false;
    for(int frame=0;frame<20&&!matched;++frame)
    {
        require(detectionBuffer.setForGeneration(detectionBuffer.currentGeneration(),
            {cv::Rect(140,120,40,80),cv::Rect(200,120,20,30)},{0,1},{0.25f,0.95f},Clock::now()),"Class-separated detections must publish");
        std::this_thread::sleep_for(10ms);
        const auto telemetry=NodeGraph::service().telemetry();bool first=false,second=false;
        for(const auto& sample:telemetry.graphs[0])if(sample.nodeId==3&&sample.value.valid)
            first=sample.value.Object.valid&&sample.value.Object.classId==0&&std::abs(sample.value.Object.confidence-0.25)<0.001&&
                std::abs(sample.value.Object.point.y-128.0)<0.001;
        for(const auto& sample:telemetry.graphs[1])if(sample.nodeId==3&&sample.value.valid)
            second=sample.value.Object.valid&&sample.value.Object.classId==1&&std::abs(sample.value.Object.confidence-0.95)<0.001&&
                std::abs(sample.value.Object.point.y-147.0)<0.001;
        matched=first&&second;
    }
    require(matched,"Each selection node must consume its own filtered list, class and confidence");

    require(detectionBuffer.setForGeneration(detectionBuffer.currentGeneration(),
        {cv::Rect(200,120,20,30)},{1},{0.8f},Clock::now()),"Remaining detection must publish");
    bool retainedIndependently=false;
    for(int attempt=0;attempt<20&&!retainedIndependently;++attempt)
    {
        std::this_thread::sleep_for(5ms);
        const auto telemetry=NodeGraph::service().telemetry();bool missingFirst=false,observedSecond=false;
        for(const auto& sample:telemetry.graphs[0])if(sample.nodeId==3&&sample.value.valid)
            missingFirst=sample.value.Object.valid&&!sample.value.Object.observed&&sample.value.Object.missedFrames==1&&
                sample.value.Object.classId==0&&std::abs(sample.value.Object.confidence-0.25)<0.001;
        for(const auto& sample:telemetry.graphs[1])if(sample.nodeId==3&&sample.value.valid)
            observedSecond=sample.value.Object.valid&&sample.value.Object.observed&&sample.value.Object.missedFrames==0&&
                sample.value.Object.classId==1&&std::abs(sample.value.Object.confidence-0.8)<0.001;
        retainedIndependently=missingFirst&&observedSecond;
    }
    require(retainedIndependently,"Each selection node must retain its own tracker state when the other stream changes");
}
void trackingSmoothingAndDeadzoneApplyToSelectedPoints()
{
    resetFixture();
    using K=NodeGraph::NodeKind;
    auto workspace=NodeGraph::service().workspace();
    auto& graph=workspace.graphs[1];graph.nodes.clear();graph.links.clear();graph.groups.clear();
    for(const auto& entry:std::vector<std::pair<int,K>>{{1,K::Detections},{2,K::ObjectTracker},
        {3,K::Boolean},{4,K::ObjectObserved},{5,K::AutoTriggerOutput}})
        graph.nodes.push_back(NodeGraph::defaultNode(entry.second,entry.first));
    graph.nodes[2].value=1;
    graph.nodes[1].parameters["tracking_smoothing"]=3.0;
    graph.nodes[1].parameters["target_deadzone"]=20.0;
    graph.links={{1,0,2,0},{3,0,2,1},{2,0,4,0},{4,0,5,0},{2,0,5,1}};
    std::string error;require(NodeGraph::service().publish(workspace,error),error.c_str());

    auto state=std::make_shared<FakeState>();FakeInput input(state);auto mouse=makeMouse(&input);
    auto readPoint=[&](int boxX) {
        require(detectionBuffer.setForGeneration(detectionBuffer.currentGeneration(),
            {cv::Rect(boxX,140,20,40)},{0},{0.9f},Clock::now()),"Tracking test detection must publish");
        int version;
        {std::lock_guard<std::mutex> lock(detectionBuffer.mutex);version=detectionBuffer.version;}
        const auto deadline=Clock::now()+2s;
        while(Clock::now()<deadline)
        {
            const auto telemetry=NodeGraph::service().telemetry();
            bool received=false;
            for(const auto& sample:telemetry.graphs[1])
                if(sample.nodeId==1&&sample.value.valid&&sample.value.detections&&
                    sample.value.detections->version==version)received=true;
            if(received)
                for(const auto& sample:telemetry.graphs[1])
                    if(sample.nodeId==2&&sample.value.valid&&sample.value.Object.valid&&sample.value.Object.observed)
                        return sample.value.Object.point;
            std::this_thread::sleep_for(5ms);
        }
        throw std::runtime_error("Tracking test selection did not update");
    };
    {
        MouseLoop loop(*mouse);
        const auto initial=readPoint(100);
        require(std::abs(initial.x-110.0)<0.01,"Initial target point was changed unexpectedly");
        const auto smoothed=readPoint(120);
        require(std::abs(smoothed.x-115.0)<1.0,"Tracking smoothing did not damp the frame-to-frame target delta");
        const auto deadzoned=readPoint(150);
        require(std::abs(deadzoned.x-160.0)<0.01&&std::abs(deadzoned.y-160.0)<0.01,
            "Target deadzone did not suppress correction at the capture center");
    }
}
void trackingControllerGatesAndDecelerates()
{
    auto mouse=makeMouse(nullptr);
    auto node=NodeGraph::defaultNode(NodeGraph::NodeKind::MouseDelta,1);
    node.parameters["fov_x"]=90;node.parameters["fov_y"]=90;
    node.parameters["sens"]=1;node.parameters["yaw"]=1;node.parameters["pitch"]=1;
    node.parameters["action_zone_width"]=300;node.parameters["action_zone_height"]=300;
    node.parameters["deceleration_radius_px"]=80;node.parameters["deceleration_curve"]=1.8;
    node.parameters["inner_deadzone_px"]=5;node.parameters["outer_deadzone_px"]=10;
    const NodeGraph::Point center{160,160};
    require(mouse->graphMouseDelta(311,160,1,center,node).steps.empty(),
        "Targets outside the action zone generated movement");
    const auto nearMovement=mouse->graphMouseDelta(210,160,1,center,node);
    require(!nearMovement.steps.empty(),"Targets inside the action zone did not generate movement");
    require(std::hypot(nearMovement.preciseCounts.x*nearMovement.pixelScaleX,
        nearMovement.preciseCounts.y*nearMovement.pixelScaleY)<=50.001,
        "Near-target deceleration exceeded the remaining error distance");
    require(mouse->graphMouseDelta(164,160,1,center,node).steps.empty(),
        "Inner lock deadzone did not stop movement");
    require(mouse->graphMouseDelta(168,160,1,center,node).steps.empty(),
        "Deadzone lock was released before the outer threshold");
    require(!mouse->graphMouseDelta(171,160,1,center,node).steps.empty(),
        "Deadzone lock was not released beyond the outer threshold");
}
void smartDynamicDeadzonePreservesHysteresis()
{
    auto mouse=makeMouse(nullptr);
    auto node=NodeGraph::defaultNode(NodeGraph::NodeKind::MouseDelta,1);
    node.parameters["inner_deadzone_px"]=5;node.parameters["outer_deadzone_px"]=10;
    const NodeGraph::Point center{160,160}, calibration{1,1};
    require(mouse->graphMouseDelta(164,160,1,center,node,1,calibration).steps.empty(),
        "Stationary target did not lock");
    require(mouse->graphMouseDelta(164,160,1,center,node,1,calibration).steps.empty(),
        "Stationary target escaped hysteresis");
    require(!mouse->graphMouseDelta(164,160,1,center,node,1,calibration,0.35).steps.empty(),
        "Moving target did not escape the scaled outer deadzone");
    require(mouse->graphMouseDelta(161,160,1,center,node,1,calibration,0.35).steps.empty(),
        "Scaled inner deadzone did not lock");
    require(mouse->graphMouseDelta(162,160,1,center,node,1,calibration,0.35).steps.empty(),
        "Scaled hysteresis did not remain locked");
}
void applicationReloadPreservesGraphSettings()
{
    resetFixture();Config current=config;current.capture_method="duplication_api";current.ai_model="graph.onnx";current.capture_fps=91;current.arduino_port="COM4";
    const auto path=std::filesystem::temp_directory_path()/("vp_app_reload_"+std::to_string(Clock::now().time_since_epoch().count())+".ini");
    struct Cleanup{std::filesystem::path path;~Cleanup(){std::error_code error;std::filesystem::remove(path,error);}} cleanup{path};
    {std::ofstream file(path);file<<"capture_method = udp_capture\ndetection_resolution = 640\ncapture_fps = 30\nai_model = unrelated.onnx\nfovX = 120\ntracking_smoothing = 3.5\ntarget_deadzone = 4.5\ntarget_switch_delay_ms = 350\naction_zone_width = 275\naction_zone_height = 260\ndeceleration_radius_px = 125\ndeceleration_curve = 2.2\ninner_deadzone_px = 6\nouter_deadzone_px = 12\nfixed_input_size = false\narduino_port = COM99\ninput_method = ARDUINO\nbutton_exit = F10\nlocal_mcp_enabled = false\n[Games]\nOTHER = 10,0.05,0.05\n";}
    const auto previous=current;require(current.reloadApplicationSettings(path.string()),"Application reload failed");
    require(current.capture_method=="duplication_api"&&current.detection_resolution==320&&current.capture_fps==91&&current.ai_model=="graph.onnx"&&current.fovX==previous.fovX,"Reload imported old INI values into graph-owned runtime settings");
    require(current.arduino_port=="COM99"&&current.button_exit==std::vector<std::string>{"F10"}&&!current.sameInputDeviceSettings(previous),"Application reload lost device/hotkey changes");
    require(current.tracking_smoothing==3.5f&&current.target_deadzone==4.5f&&current.target_switch_delay_ms==350,
        "Tracking control values were not reloaded from config.ini");
    require(current.action_zone_width==275&&current.action_zone_height==260&&
        current.deceleration_radius_px==125&&current.deceleration_curve==2.2f&&
        current.inner_deadzone_px==6&&current.outer_deadzone_px==12&&!current.fixed_input_size,
        "Tracking controller and fixed-input settings were not reloaded");
    require(!current.local_mcp_enabled,"Application reload re-enabled disabled MCP access");
    auto uiOnly=current;uiOnly.overlay_opacity=252;require(uiOnly.sameInputDeviceSettings(current),"An appearance change requires a device reconnect");
    current.makcu_firmware="Medius";
    {std::ofstream file(path);file<<"makcu_firmware = standard\n";}
    auto firmwareOnly=current;
    require(firmwareOnly.reloadApplicationSettings(path.string()),"Firmware settings reload failed");
    require(firmwareOnly.makcu_firmware=="standard","Firmware setting was not reloaded");
    auto firmwareChanged=current;firmwareChanged.makcu_firmware="standard";
    require(!firmwareChanged.sameInputDeviceSettings(current),"Firmware change must trigger a device reconnect");
}
void trackerSwitchDelayUsesElapsedTime()
{
    ObjectSelectionSettings settings;
    settings.filterClasses=false;settings.preferHead=false;settings.mergeHeadBody=false;settings.applyOffsets=false;
    settings.targetSwitchDelayMs=100;
    settings.actionZoneWidth=100;settings.actionZoneHeight=100;settings.maxMissedFrames=2;
    MultiObjectTracker tracker;
    const auto start=Clock::now();
    const std::vector<cv::Rect> firstTarget{cv::Rect(20,140,20,40)};
    const std::vector<int> firstClass{0};
    tracker.update(firstTarget,firstClass,320,320,false,true,settings,{},start);
    const int original=tracker.getLockedTrackId();
    require(original>0,"Tracker did not acquire its initial target");

    const std::vector<cv::Rect> bothTargets{cv::Rect(20,140,20,40),cv::Rect(140,140,20,40)};
    const std::vector<int> bothClasses{0,0};
    tracker.update(bothTargets,bothClasses,320,320,false,true,settings,{},start+10ms);
    require(tracker.getLockedTrackId()==original,"Closer candidate bypassed switch delay");
    tracker.update(bothTargets,bothClasses,320,320,false,true,settings,{},start+50ms);
    require(tracker.getLockedTrackId()==original,"Closer candidate switched before its delay elapsed");
    tracker.update(bothTargets,bothClasses,320,320,false,true,settings,{},start+111ms);
    require(tracker.getLockedTrackId()!=original,"Closer candidate did not switch after its delay elapsed");

    tracker.reset();
    tracker.update(firstTarget,firstClass,320,320,false,true,settings,{},start);
    const int disappearing=tracker.getLockedTrackId();
    tracker.update({}, {},320,320,false,true,settings,{},start+50ms);
    require(tracker.getLockedTrackId()==disappearing,"Missing target was released before the delay");
    tracker.update({}, {},320,320,false,true,settings,{},start+151ms);
    require(tracker.getLockedTrackId()==-1,"Target was not released after the configured missed-frame limit");

    tracker.reset();
    tracker.update(firstTarget,firstClass,320,320,false,true,settings,{},start);
    const int returning=tracker.getLockedTrackId();
    tracker.update({}, {},320,320,false,true,settings,{},start+50ms);
    tracker.update(firstTarget,firstClass,320,320,false,true,settings,{},start+100ms);
    tracker.update({}, {},320,320,false,true,settings,{},start+149ms);
    require(tracker.getLockedTrackId()==returning,"Returning target did not reset the loss timer");
    tracker.update({}, {},320,320,false,true,settings,{},start+251ms);
    require(tracker.getLockedTrackId()==-1,"Returning target did not expire after the configured missed-frame limit");
}
void trackerAnchorFilterAndActionZoneStickiness()
{
    ObjectSelectionSettings settings;
    settings.filterClasses=false;settings.preferHead=false;settings.mergeHeadBody=false;
    settings.targetYAnchor=0.35;settings.trackingSmoothing=1.0;
    settings.actionZoneWidth=280;settings.actionZoneHeight=280;
    MultiObjectTracker tracker;
    const auto start=Clock::now();
    tracker.update({cv::Rect(140,100,20,40)},{0},320,320,false,true,settings,{},start);
    const int track=tracker.getLockedTrackId();
    tracker.update({cv::Rect(150,100,20,40)},{0},320,320,false,true,settings,{},start+16ms);
    LockedObjectInfo info;
    require(tracker.getLockedObject(info)&&info.trackId==track&&
        std::abs(info.Object.pivotX-155.0)<0.1&&std::abs(info.Object.pivotY-114.0)<0.1,
        "Tracker did not filter the proportional Y anchor before velocity estimation");
    require(info.observedThisFrame&&std::abs(info.observedPivotX-160.0)<0.01&&
        std::abs(info.observedPivotY-114.0)<0.01,
        "Tracker did not preserve the unsmoothed observation");
    require(info.observedWithinDeadzone(160,114,1)&&!info.observedWithinDeadzone(160,114,0),
        "Tracker did not apply the observation deadzone correctly");
    tracker.update({}, {},320,320,false,true,settings,{},start+32ms);
    require(tracker.getLockedObject(info)&&!info.observedWithinDeadzone(160,114,1),
        "A stale observation suppressed predicted movement");

    tracker.reset();settings.mergeHeadBody=true;
    tracker.update({cv::Rect(120,120,80,80),cv::Rect(150,140,20,20)},{0,1},
        320,320,false,true,settings,{},start);
    require(tracker.getLockedObject(info)&&std::abs(info.observedPivotX-160.0)<0.01&&
        std::abs(info.observedPivotY-147.0)<0.01&&info.observedWithinDeadzone(160,160,20),
        "Merged head observation did not retain its target anchor");

    settings.mergeHeadBody=false;
    settings.trackingSmoothing=0;settings.targetSwitchDelayMs=0;
    tracker.reset();
    tracker.update({cv::Rect(20,140,20,40)},{0},320,320,false,true,settings,{},start);
    const int insideZone=tracker.getLockedTrackId();
    tracker.update({cv::Rect(20,140,20,40),cv::Rect(140,140,20,40)},{0,0},
        320,320,false,true,settings,{},start+16ms);
    require(tracker.getLockedTrackId()==insideZone,
        "Tracker switched away from a locked target that remained inside the action zone");

    settings.actionZoneWidth=100;settings.actionZoneHeight=100;
    tracker.reset();
    tracker.update({cv::Rect(20,140,20,40)},{0},320,320,false,true,settings,{},start);
    tracker.update({cv::Rect(20,140,20,40),cv::Rect(140,140,20,40)},{0,0},
        320,320,false,true,settings,{},start+16ms);
    require(tracker.getLockedTrackId()!=-1&&tracker.getLockedTrackId()!=insideZone,
        "Tracker did not allow a target switch after the locked target left the action zone");
}
void trackerConfidenceHysteresisRetainsOnlyTheLockedTrack()
{
    ObjectSelectionSettings settings;
    settings.filterClasses=false;settings.preferHead=false;settings.mergeHeadBody=false;settings.applyOffsets=false;
    settings.confidenceThreshold=0.6;settings.stickyLock=100;
    MultiObjectTracker tracker;
    const auto now=Clock::now();
    const std::vector<cv::Rect> initial{cv::Rect(20,140,20,40)};
    const std::vector<int> classes{0};
    tracker.update(initial,classes,320,320,false,true,settings,{0.8f},now);
    const int locked=tracker.getLockedTrackId();
    require(locked>0,"High-confidence target was not acquired");
    const std::vector<cv::Rect> candidates{cv::Rect(20,140,20,40),cv::Rect(180,140,20,40)};
    tracker.update(candidates,{0,0},320,320,false,true,settings,{0.4f,0.4f},now+16ms);
    LockedObjectInfo info;
    require(tracker.getLockedObject(info)&&info.trackId==locked&&info.observedThisFrame&&
        tracker.getDebugTracks().size()==1,
        "Sticky retention did not preserve the low-confidence lock while rejecting a new target");
    settings.stickyLock=0;
    tracker.update(candidates,{0,0},320,320,false,true,settings,{0.4f,0.4f},now+32ms);
    require(tracker.getLockedObject(info)&&info.trackId==locked&&!info.observedThisFrame,
        "Zero sticky lock incorrectly retained a below-threshold observation");
}
void physicalKeyNodesRejectInjectedMouseButtons()
{
    struct Physical final:IMouseInput
    {
        bool left=false,f6=false;const char* name()const override{return "FAKE";}bool isOpen()const override{return true;}
        bool move(int,int)override{return true;}bool leftDown()override{return true;}bool leftUp()override{return true;}
        bool hasPhysicalButtonState()const override{return true;}
        bool keyPressed(const std::string& name)override{return name=="LeftMouseButton"?left:name=="F6"&&f6;}
    } input;
    require(!GraphInput::resolveKey(VK_LBUTTON,&input,true),"An injected mouse press feeds back into a physical key node");
    input.left=true;require(GraphInput::resolveKey(VK_LBUTTON,&input,false),"Key nodes do not read physical device buttons");
    input.f6=true;require(GraphInput::resolveKey(VK_F6,&input,false)&&GraphInput::resolveKey(VK_F7,&input,true),"Device keyboard input or Win32 fallback was lost");
    require(!GraphInput::resolveKey(0,&input,true)&&!GraphInput::resolveKey(256,&input,true),"Invalid virtual keys were accepted");
    editorInputCaptured=true;require(!GraphInput::keyDown(VK_LBUTTON),"Key nodes bypass menu input capture");editorInputCaptured=false;
}

}

int main()
{
    const std::pair<const char*, std::function<void()>> tests[] = {
        { "tracker switch delay uses elapsed time", trackerSwitchDelayUsesElapsedTime },
        { "tracker anchor filter and action-zone stickiness", trackerAnchorFilterAndActionZoneStickiness },
        { "tracker confidence hysteresis", trackerConfidenceHysteresisRetainsOnlyTheLockedTrack },
        { "tracking smoothing and deadzone", trackingSmoothingAndDeadzoneApplyToSelectedPoints },
        { "action zone and progressive deceleration", trackingControllerGatesAndDecelerates },
        { "smart dynamic deadzone hysteresis", smartDynamicDeadzonePreservesHysteresis },
        { "application reload preserves graph settings", applicationReloadPreservesGraphSettings },
        { "physical key nodes reject synthetic feedback", physicalKeyNodesRejectInjectedMouseButtons },
        { "idle stop and device lifetime", idleStopAndDeviceLifetime },
        { "stop discards backlog", stopDiscardsBacklog },
        { "bounded mouse queue counts overflow drops", boundedMouseQueueCountsDropsOnOverflow },
        { "latency telemetry goes stale on detection pause", latencyTelemetryMarksStaleWhenDetectionsPause },
        { "device switch releases button", deviceSwitchReleasesOldButton },
        { "capture geometry uses node tuning", captureGeometryUsesOnlyNodeTuning },
        { "split mouse conversion preserves precision", splitMouseConversionMatchesCombined },
        { "X/Y ratio scales vertical movement", xyRatioScalesOnlyVerticalMovement },
        { "configuration profiles persist independently", configProfilesPersistIndependently },
        { "smart config persistence", smartConfigPersistence },
        { "ESP32 configuration persists and restores", esp32SettingsPersistAndRestore },
        { "configuration backup and restore", configBackupAndRestore },
        { "smart control configuration persists", configSmartControlPersists },
        { "configuration backend persists", configBackendPersists },
        { "configuration baseline survives autosaves", configBaselineSurvivesAutosaves },
        { "failed configuration save preserves backup", configFailedSavePreservesBackup },
        { "Profile 1 starts with baseline defaults", profileOneStartsWithBaselineDefaults },
        { "motion feedback uses graph calibration", motionFeedbackUsesOnlyGraphCalibration },
        { "nearest selection preserves detection geometry", nearestSelectionPreservesDetectionGeometry },
        { "auto-Trigger scope uses detection geometry", autoTriggerScopeUsesDetectionGeometry },
        { "auto-Trigger hold and disable", autoTriggerHoldsThenReleasesWhenDisabled },
        { "loop exit releases button", loopExitReleasesButton },
        { "pause rejects late inference", pauseRejectsLateResultsAndReleasesButton },
        { "explicit pause is idempotent", explicitPauseIsIdempotent },
        { "pause/resume cancels queued moves", pauseResumeInvalidatesQueuedMoves },
        { "publication independent of slow input", publicationDoesNotWaitForSlowInput },
        { "graph output releases button", graphOutputReleasesButton },
        { "disconnecting output releases button", disconnectingOutputReleasesButton },
        { "deleting output releases button", deletingOutputReleasesButton },
        { "bypassing output releases button", bypassingOutputReleasesButton },
        { "layout-only graph edit keeps held output", layoutOnlyEditKeepsHeldButton },
        { "graph coordinates drive movement", graphCoordinatesDriveMovement },
        { "Stabilization graph without Object", StabilizationGraphWorksWithoutObject },
        { "fractional Stabilization movement and feedback", fractionalStabilizationPreservesMovementAndFeedback },
        { "editor capture releases and blocks input", editorCaptureReleasesAndBlocksInput },
        { "drawing samples latest motion while editing", drawingSamplesLatestMotionWhileEditorOwnsInput },
        { "explicit scope node controls Triggering", explicitScopeNodeControlsTriggering },
        { "graph apply keeps expired Object invalid", graphApplyDoesNotResurrectExpiredObject },
        { "prediction nodes keep independent state", predictionNodesKeepIndependentState }
        ,{ "smart Kalman NIS adapts on maneuver and matches nominal", smartKalmanNisAdaptsOnManeuverAndMatchesNominal }
        ,{ "smart control toggle preserves legacy behavior", smartControlModeTogglePreservesLegacyBehavior }
        ,{ "modular prediction preserves original filter", modularPredictionMatchesOriginalFilter }
        ,{ "adaptive Kalman NIS adapts per axis", smartKalmanPerAxisNisAdaptsIndependently }
        ,{ "node profiles ignore global tuning", nodeProfilesIgnoreGlobalTuning }
        ,{ "queue cancel keeps other wind state", cancelingtrackingQueueKeepsOtherWindState }
        ,{ "Trigger prediction survives inactive tracking", predictionInTriggerBranchSurvivesInactivetracking }
        ,{ "selection nodes use filtered streams", selectionNodesUseTheirOwnFilteredStreams }
    };
    try
    {
        for (const auto& test : tests)
        {
            test.second();
            std::cout << "PASS: " << test.first << '\n';
        }
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "FAIL: " << error.what() << '\n';
        return 1;
    }
}
