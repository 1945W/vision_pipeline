# Motion and Control Math Review

> **External Control Theory / DSP review prompt**
>
> Treat the source excerpts below as the behavioral specification; do not assume an idealized detector, continuous-time controller, or device response. Derive candidate latency-compensated PD plus velocity-feedforward equations, ego-motion delay compensation, adaptive process-noise Kalman tuning, and inverse gamepad-stick response curves directly from these implementations. State assumptions, units, stability limits, and any compatibility consequences. Do not propose changing behavior protected by the test invariants without identifying the affected invariant.

This is a code-grounded reference for the motion path in this repository. Paths and line ranges are relative to the repository root and refer to the source at the time this document was prepared. Every C++ block below is a verbatim, unmodified source excerpt. The named ranges identify the complete implementation of the function or logic subsection shown, not whole unrelated files.

## End-to-end flow

1. **Detection stream and target selection.** Graph selection nodes consume detection boxes/classes/confidences. The tracker filters invalid dimensions/classes and low-confidence detections, with a lower confidence threshold for a detection overlapping the current lock. The candidate pivot is `x + width/2, y + height * clamp(target_y_anchor, 0, 1)`. When head/body merging is enabled, an associated head box may supply the pivot while the player box remains the track geometry.
2. **Association, tracking, lock.** Tracks are assigned to detections using a Hungarian minimum-cost assignment. The cost combines predicted box/pivot distance, IoU, class compatibility, misses, hits, and a locked-track bonus. Matched pivots are EMA-smoothed before velocity estimation. Unmatched tracks are projected by their velocity and velocity-decayed. `keepCurrentLock` retains the lock; a closer observed candidate can replace it only after `target_switch_delay_ms`, subject to action-zone rules. `sticky_lock` changes lock-retention confidence threshold; `target_stickiness` contributes a distance-scaled association bonus.
3. **Anchor and optional prediction.** The selected Object point is passed to the tracking-point stage (prepared tracker pivot, otherwise the box midpoint in X and class-specific vertical offset). Prediction either feeds the Kalman node or the split motion estimator. The estimator is keyed per graph node, uses observation-time `dt`, resets on explicit reset, negative time, or excessive gap, and reports filtered position, velocity, damping, and readiness. Lookahead includes configured prediction time, optionally up to 350 ms measured observation delay, and signed extra prediction in milliseconds; total lookahead is clamped to 0–1.5 s. Optional `prediction_lead` replaces configured lookahead with `lead * 1.5 ms` and fades smoothly near the target deadzone.
4. **Movement gates and shaping.** Movement is suppressed outside the rectangular action zone when the corresponding width/height is positive (zero disables that axis gate). An inner/outer radial deadzone is a stateful lock: enter at or inside the inner radius, leave only beyond the outer radius. Pixel error is converted to counts from FOV, sensitivity, yaw/pitch, and capture geometry (or explicit graph calibration); vertical counts get an X/Y ratio of 0.2–1.8. The optional legacy FPS factor scales down only when capture FPS exceeds 30. Within the deceleration radius, count gain is `(distance / radius)^curve`; an additional pixel-space cap prevents a shaped step from exceeding the current distance. Values are rounded, clamped, and nonzero fractional counts are forced to at least one device count.
5. **Graph movement stages and dispatch.** Graph nodes may apply speed, wind-motion path synthesis, and FPS normalization before their movement output. FPS normalization applies `base_fps / measured_fps` only above the base. The output movement is sent through the input worker to the selected device. Successful integer dispatches, rather than unsent fractional intent, are recorded for motion/camera compensation and movement trails.
6. **Hardware.** The `MAKCU` adapter forwards integer relative movement to the configured Standard or Medius protocol. The ESP32-S3 HID path (`firmware/esp32_s3/esp32_s3_bridge.ino`, Bridge v2.1) receives 16-byte serial control frames at 921600 baud, accumulates deltas for a 1 kHz DSP tick, optionally mixes a physical right-stick input, applies deadzone/gain/response shaping/minimum boost/max-step/EMA, and emits USB mouse or gamepad HID. It also supports rapid-fire trigger timing, telemetry acknowledgements, and a 150 ms input failsafe.

### Motion-related Config and node parameters

Config values are copied to graph node parameters by `node_config_bridge.cpp`; at runtime the graph node owns the active values. Thus a manually edited graph can have different values from global Config. Node-spec bounds are shown below; where Config applies an additional runtime clamp it is noted. “—” means the corresponding `Config` member has no explicit min/max validation in the inspected configuration parser; the receiving node may still clamp it.

| Config / node parameter | Type | Config default | Node default | Node range (inclusive) | Units / notes |
|---|---|---:|---:|---:|---|
| `target_y_anchor` | float | 0.35 | 0.35 | 0–1 | Fraction of box height from top |
| `body_y_offset` / `head_y_offset` | float | 0.15 / 0.05 | 0.15 / 0.05 | 0–1 | Fraction of box height |
| `class_player` / `class_head` | int | 0 / 1 | 0 / 1 | 0–100000 | Class IDs |
| `disable_PrimaryTarget` | bool | false | false | 0–1 | Body-only selection |
| `tracker_enabled` | bool | true | Tracker mode is node selection | — | Selects persistent tracker vs nearest-target legacy selection |
| `tracking_smoothing` | float | 0.35 | 0.35 | 0–20 | Dimensionless smoothing input; tracker EMA alpha is `1/(1+smoothing)` |
| `target_deadzone` | float | 0 | 0 | 0–20 | Pixels from capture center; suppresses center corrections / fades prediction lead |
| `target_stickiness` | float | 40 | 40 | 0–2048 | Pixel-valued input to locked-track association bonus |
| `sticky_lock` | int | 30 | 30 | 0–100 | Confidence hysteresis scale; lowers retention threshold by up to 50% |
| `confidence_threshold` | float | 0.50 | 0.50 | 0–1 | Detection confidence |
| `max_missed_frames` | int | 6 | 6 | 0–120 | Frames |
| `target_switch_delay_ms` | int | 150 | 150 | 0–5000 | Milliseconds |
| `action_zone_width` / `action_zone_height` | int | 280 / 280 | 280 / 280 | 0–2048 | Pixels; Config clamps each to 1..`detection_resolution`; graph movement treats zero as no bound |
| `fov_x` / `fov_y` (Config `fovX` / `fovY`) | int | 106 / 74 | 90 / 90 | 1–179 | Degrees |
| `sens` | float | Profile value (UNIFIED default 1) | 1 | 0–100000 | Game sensitivity |
| `yaw` / `pitch` | float | Profile value (0.022 / 0.022) | 0.022 / 0.022 | 0–1000 | Counts-per-degree scale |
| `fov_scaled` | bool | Profile value (false) | false | 0–1 | Scale sensitivity by `fov_x / base_fov` when base FOV > 1 |
| `base_fov` | float | Profile value (90) | 90 | 0–179 | Degrees |
| `min_speed` / `max_speed` | float | 0.5 / 0.5 | 0.5 / 0.5 | 0.01–20 | Speed multiplier |
| `snap_radius` / `near_radius` | float | `snapRadius` 1.5 / `nearRadius` 25 | 0 / 0 | 0–1000 / 0–2000 | Pixels |
| `exponent` / `snap_boost` | float | `speedCurveExponent` 3 / `snapBoostFactor` 1.15 | 1 / 1 | 0.1–10 / 0–20 | Dimensionless |
| `xy_ratio` | int | 50 | 50 | 0–100 | Maps linearly to vertical ratio 0.2–1.8; 50 means 1.0 |
| `deceleration_radius_px` | float | 85 | 85 | 0–2048 | Pixels |
| `deceleration_curve` | float | 1.8 | 1.8 | 1–3 | Power exponent |
| `damping_factor` | float | 0.08 | 0.08 | 0–1 | Mouse Delta node parameter; subtracts filtered velocity fraction in the legacy/combined movement path |
| `inner_deadzone_px` / `outer_deadzone_px` | float | 6 / 12 | 6 / 12 | 0–128 / 0–256 | Pixels; Config additionally forces outer ≥ inner |
| `legacy_center` / `legacy_fps` | bool | false / false | false / false | 0–1 | Compatibility switches |
| `predictionInterval` / `lookahead` | float | 0.01 | 0 | Node: 0–1.5 | Seconds |
| `prediction_lead` | int | 0 | 0 | 0–100 | Code interprets one unit as 1.5 ms; maximum 150 ms |
| `prediction_futurePositions` | int | 20 | 20 | 0–300 | Frames |
| `draw_futurePositions` | bool | true | false | 0–1 | Display option |
| `kalman_enabled` | bool | true | true | 0–1 | Enable position/velocity filter |
| `kalman_process_noise_position` | float | 40 | 40 | 0.0001–5000 | Filter process-noise parameter |
| `kalman_process_noise_velocity` | float | 1800 | 1800 | 0.0001–50000 | Filter process-noise parameter |
| `kalman_measurement_noise` | float | 35 | 35 | 0.0001–5000 | Filter measurement-noise parameter |
| `kalman_velocity_damping` | float | 0.08 | **0.5** | 0–3 | Per-second exponential velocity damping; Config default and fresh-node default differ |
| `kalman_max_velocity` | float | 20000 | 20000 | 100–60000 | Pixels/second |
| `kalman_warmup_frames` | int | 2 | 2 | 0–100 in node spec; Kalman clamps to 0–20 | Frames |
| `kalman_compensate_detection_delay` | bool | true | true | 0–1 | Add observed frame age, capped at 350 ms |
| `kalman_additional_prediction_ms` | float | 0 | 0 | Node: -80..150; Config: -80..120 | Milliseconds |
| `kalman_reset_timeout_sec` | float | 0.5 | 0.5 | 0.05–3 | Seconds |
| `base_fps` / `enabled` / `preserve_fraction` | float / bool / bool | — | 30 / true / false | 1–1000 / 0–1 / 0–1 | FPS normalization |
| `capture_fps` | int | 120 | 120 | 0–1000 | Frames/second |
| `wind_G` / `wind_W` / `wind_M` / `wind_D` | float | 18 / 15 / 10 / 8 | 9 / 3 / 10 / 12 | 0.05–50 / 0–80 / 1–100 / 1–100 | Wind profile inputs; parameter names are kept as source |
| `auto_Trigger` / Auto-Trigger node `enabled` | bool | false | 0 | 0–1 | Automatic trigger gate |
| `easynoStabilization` / Stabilization node `enabled` | bool | false | 0 | 0–1 | Legacy Config gate / graph gate |
| `easynoStabilizationstrength` / node `strength` | float | 0 | 5 | 0–1000 | Legacy Config value / stabilization output counts |
| `bScope_multiplier` / node `multiplier` | float | 1 | 1 | 0.01–5 | Detection-box scope multiplier |
| `input_method` | string | `MAKCU` | — | Supported input methods | Selects output device |
| `esp32_com_port` / `esp32_baud_rate` | string / int | `Auto` / 921600 | `Auto` / 921600 | Port selection / — | Serial bridge connection |
| `esp32_mouse_mode` / `esp32_rapid_fire` / `esp32_auto_reconnect` | bool | false / false / true | false / false / true | 0–1 | HID mode, trigger burst mode, reconnection |
| `esp32_stick_deadzone` | int | 4 | 4 | 0–30 | Stick units |
| `esp32_stick_gain` | int | 100 | 100 | 10–250 | Percent gain |
| `esp32_ema_smoothing` | int | 25 | 25 | 0–90 | Percent; alpha is `1 - smoothing/100` |
| `esp32_response_curve` | int | 0 | 0 | 0–2 | 0 linear, 1 square-root, 2 smoothstep |
| `esp32_min_output_boost` | int | 0 | 0 | 0–32 | Stick units |
| `esp32_max_step_clamp` | int | 127 | 127 | 10–127 | Stick units |
| `esp32_burst_ms` | int | 40 | 40 | 10–250 | Rapid-fire half-period in milliseconds |
| `esp32_activation_button` | int | 1 | 1 | Config 0–8; active-state query accepts 1–8 | Physical button index |
| `makcu_port` | string | `COM3` | — | No parser clamp (`COM0` selects discovery) | Serial port |
| `makcu_baudrate` | int | 115200 | — | No parser clamp | Baud |
| `makcu_firmware` | string | `Medius` | — | `Standard` or `Medius` | Device protocol |
| `makcu_enable_keys` | bool | false | — | Boolean | Physical button-state support where available |

The node defaults/ranges above are from `vision_pipeline/nodes/node_graph.cpp:775-888`; Config defaults are from `vision_pipeline/config/config.cpp:193-253,560-655,680-695,824-839` and `vision_pipeline/config/config.h:30-106`. The ESP32 bounds are enforced by both host frame encoding and firmware parsing. `bScope_multiplier` has a legacy missing-key fallback of 1.2 when loading an older config, although its constructor/default graph value is 1.0.

## Source excerpts

### Detection pivot, tracking, association, and lock

#### Runtime selection integration

Source: `vision_pipeline/runtime/mouse_thread_loop.cpp:253-394`.

```cpp
        context.selectObject = [&](int nodeKey,const NodeGraph::DetectionStream& stream,bool lockObject,const NodeGraph::Node& node) {
            NodeGraph::ObjectData selected;
            if(!stream || stream->generation!=controlGeneration) return selected;
            auto& state=selectionStates[nodeKey];
            const int mode=node.kind==NodeGraph::NodeKind::TrackDetections?2:node.kind==NodeGraph::NodeKind::ChooseObject?1:static_cast<int>(NodeGraph::parameter(node,"mode"));
            ObjectSelectionSettings settings;
            settings.classPlayer=static_cast<int>(NodeGraph::parameter(node,"class_player"));
            settings.classHead=static_cast<int>(NodeGraph::parameter(node,"class_head"));
            settings.applyOffsets=NodeGraph::parameter(node,"legacy_offsets")!=0;
            settings.bodyOffset=NodeGraph::parameter(node,"body_y_offset");
            settings.headOffset=NodeGraph::parameter(node,"head_y_offset");
            settings.filterClasses=NodeGraph::parameter(node,"filter_classes")!=0;
            settings.preferHead=NodeGraph::parameter(node,"prefer_head")!=0;
            settings.mergeHeadBody=NodeGraph::parameter(node,"merge_head_body")!=0;
            settings.maxMissedFrames=static_cast<int>(NodeGraph::parameter(node,"max_missed_frames"));
            settings.trackingSmoothing=std::clamp(NodeGraph::parameter(node,"tracking_smoothing"),0.0,20.0);
            settings.targetDeadzone=std::clamp(NodeGraph::parameter(node,"target_deadzone"),0.0,20.0);
            settings.targetSwitchDelayMs=static_cast<int>(std::clamp(NodeGraph::parameter(node,"target_switch_delay_ms"),0.0,5000.0));
            settings.confidenceThreshold=std::clamp(NodeGraph::parameter(node,"confidence_threshold"),0.0,1.0);
            settings.stickyLock=static_cast<int>(std::clamp(NodeGraph::parameter(node,"sticky_lock"),0.0,100.0));
            settings.targetYAnchor=std::clamp(NodeGraph::parameter(node,"target_y_anchor"),0.0,1.0);
            settings.targetStickiness=std::clamp(NodeGraph::parameter(node,"target_stickiness"),0.0,2048.0);
            settings.actionZoneWidth=static_cast<int>(std::clamp(
                NodeGraph::parameter(node,"action_zone_width"),0.0,stream->width));
            settings.actionZoneHeight=static_cast<int>(std::clamp(
                NodeGraph::parameter(node,"action_zone_height"),0.0,stream->height));
            const bool disablePrimaryTarget=NodeGraph::parameter(node,"disable_PrimaryTarget")!=0;
            const auto now=std::chrono::steady_clock::now();
            if(state.version!=stream->version)
            {
                std::vector<cv::Rect> boxes;
                std::vector<int> classes;
                std::vector<float> confidences;
                boxes.reserve(stream->objects.size());classes.reserve(stream->objects.size());confidences.reserve(stream->objects.size());
                for(const auto& detection:stream->objects)
                {
                    if(mode!=2&&detection.confidence<
                        std::clamp(NodeGraph::parameter(node,"confidence_threshold"),0.0,1.0))
                        continue;
                    boxes.emplace_back(static_cast<int>(std::lround(detection.x)),static_cast<int>(std::lround(detection.y)),
                        static_cast<int>(std::lround(detection.width)),static_cast<int>(std::lround(detection.height)));
                    classes.push_back(detection.classId);confidences.push_back(static_cast<float>(detection.confidence));
                }
                state.version=stream->version;state.updatedAt=lastDetectionArrival;
                const int previousTrackId=state.trackId;const bool hadObject=state.Object.has_value();
                const auto observedAt=std::chrono::steady_clock::time_point(
                    std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(stream->timestampSeconds)));
                bool observedInsideDeadzone=false;
                if(mode==2)
                {
                    state.tracker.update(boxes,classes,static_cast<int>(stream->width),static_cast<int>(stream->height),
                        disablePrimaryTarget,lockObject,settings,confidences,observedAt);
                    {
                        std::lock_guard<std::mutex> lock(g_trackerDebugMutex);
                        g_trackerDebugTracks=state.tracker.getDebugTracks();g_trackerLockedId=state.tracker.getLockedTrackId();
                    }
                    LockedObjectInfo info;
                    if(state.tracker.getLockedObject(info))
                    {
                        state.Object=info.Object;state.trackId=info.trackId;state.observed=info.observedThisFrame;
                        state.confidence=info.confidence;state.velocityX=info.velocityX;state.velocityY=info.velocityY;state.missedFrames=info.missedFrames;
                        state.moveEligible=state.observed||allowPredictedOnlyMove(previousTrackId,hadObject,info,captureFps.load());
                        observedInsideDeadzone=info.observedWithinDeadzone(
                            stream->width*0.5,stream->height*0.5,settings.targetDeadzone);
                    }
                    else {state.Object.reset();state.trackId=-1;state.observed=state.moveEligible=false;}
                }
                else
                {
                    std::unique_ptr<vision_pipelineObject> nearest(sortObjects(boxes,classes,static_cast<int>(stream->width),static_cast<int>(stream->height),disablePrimaryTarget,settings));
                    state.Object=nearest?std::optional<vision_pipelineObject>(*nearest):std::nullopt;
                    state.trackId=-1;state.observed=state.moveEligible=nearest!=nullptr;
                    state.velocityX=state.velocityY=0;state.missedFrames=0;state.confidence=0;
                    if(nearest)
                    {
                        double closest=std::numeric_limits<double>::max();
                        for(const auto& detection:stream->objects) if(detection.classId==nearest->classId)
                        {
                            const double offset=settings.applyOffsets?(detection.classId==settings.classHead?settings.headOffset:settings.bodyOffset):0.5;
                            const double distance=std::hypot(detection.x+detection.width*0.5-nearest->pivotX,detection.y+detection.height*offset-nearest->pivotY);
                            if(distance<closest){closest=distance;state.confidence=detection.confidence;}
                        }
                    }
                }
                if(state.Object)
                {
                    const NodeGraph::Point target{state.Object->pivotX,state.Object->pivotY};
                    const NodeGraph::Point center{stream->width*0.5,stream->height*0.5};
                    if(observedInsideDeadzone||(settings.targetDeadzone>0.0&&
                        std::hypot(target.x-center.x,target.y-center.y)<=settings.targetDeadzone))
                    {
                        state.smoothedPoint=center;
                        state.smoothingTrackId=state.trackId;
                        state.smoothingInitialized=true;
                    }
                    else if(!state.smoothingInitialized||state.smoothingTrackId!=state.trackId)
                    {
                        state.smoothedPoint=target;
                        state.smoothingTrackId=state.trackId;
                        state.smoothingInitialized=true;
                    }
                    else if(mode==2)
                    {
                        state.smoothedPoint=target;
                    }
                    else if(mode!=2)
                    {
                        const double response=1.0/(1.0+settings.trackingSmoothing);
                        state.smoothedPoint.x+=(target.x-state.smoothedPoint.x)*response;
                        state.smoothedPoint.y+=(target.y-state.smoothedPoint.y)*response;
                    }
                    state.Object->pivotX=state.smoothedPoint.x;
                    state.Object->pivotY=state.smoothedPoint.y;
                }
                else
                    state.smoothingInitialized=false;
            }
            if(state.Object&&now-state.updatedAt<=std::chrono::milliseconds(trackerStaleTimeoutMs(captureFps.load())))
            {
                const auto& Object=*state.Object;
                selected.point={Object.pivotX,Object.pivotY};
                selected.x=Object.x;selected.y=Object.y;selected.width=Object.w;selected.height=Object.h;
                selected.valid=state.observed||state.moveEligible;selected.observed=state.observed;
                selected.fresh=hasNewDetection&&state.moveEligible;selected.classId=Object.classId;
                selected.confidence=state.confidence;selected.trackId=state.trackId;
                selected.velocityX=state.velocityX;selected.velocityY=state.velocityY;
                selected.missedFrames=state.missedFrames;
                selected.ageSeconds=std::max(0.0,std::chrono::duration<double>(now-state.updatedAt).count());
                selected.pointPrepared=settings.applyOffsets;
                if(node.kind==NodeGraph::NodeKind::Object&&NodeGraph::parameter(node,"legacy_camera_compensation")!=0)
                {
                    const auto delta=mouseThread.getMotionCompensationSince(detectionTimestamp);
                    selected.point.x-=delta.first;selected.point.y-=delta.second;
                }
                const NodeGraph::Point center{stream->width*0.5,stream->height*0.5};
                if(settings.targetDeadzone>0.0&&
                    std::hypot(selected.point.x-center.x,selected.point.y-center.y)<=settings.targetDeadzone)
                    selected.point=center;
            }
            else if(state.Object){state.Object.reset();state.trackId=-1;state.observed=state.moveEligible=false;}
            return selected;
        };
```

#### Public tracker settings and state

Source: `vision_pipeline/input_devices/trackerTarget.h:21-41,52-65,82-140`.

```cpp
struct ObjectSelectionSettings
{
    int classPlayer = 0;
    int classHead = 1;
    bool filterClasses = true;
    bool preferHead = true;
    bool mergeHeadBody = true;
    bool applyOffsets = true;
    double bodyOffset = 0.15;
    double headOffset = 0.05;
    int maxMissedFrames = 6;
    double trackingSmoothing = 0.0;
    double targetDeadzone = 0.0;
    double targetYAnchor = 0.35;
    double targetStickiness = 40.0;
    int actionZoneWidth = 280;
    int actionZoneHeight = 280;
    int targetSwitchDelayMs = 150;
    double confidenceThreshold = 0.0;
    int stickyLock = 0;
};

struct LockedObjectInfo
{
    int trackId = -1;
    bool observedThisFrame = false;
    int missedFrames = 0;
    double confidence = 0.0;
    double velocityX = 0.0;
    double velocityY = 0.0;
    double observedPivotX = 0.0;
    double observedPivotY = 0.0;
    vision_pipelineObject Object;

    bool observedWithinDeadzone(double centerX, double centerY, double radius) const;
};

class MultiObjectTracker
{
public:
    void reset();
    void update(
        const std::vector<cv::Rect>& boxes,
        const std::vector<int>& classes,
        int screenWidth,
        int screenHeight,
        bool disablePrimaryTarget,
        bool keepCurrentLock,
        const ObjectSelectionSettings& settings,
        const std::vector<float>& confidences = {},
        std::chrono::steady_clock::time_point observationTime = {}
    );
    bool getLockedObject(LockedObjectInfo& out) const;
    int getLockedTrackId() const { return lockedTrackId_; }
    std::vector<TrackDebugInfo> getDebugTracks() const;

private:
    struct TrackState
    {
        int id = -1;
        cv::Rect2f box;
        cv::Point2f velocity = { 0.0f, 0.0f };
        int classId = -1;
        double confidence = 0.0;
        int hits = 0;
        int missed = 0;
        bool observedThisFrame = false;
        double pivotX = 0.0;
        double pivotY = 0.0;
        double observedPivotX = 0.0;
        double observedPivotY = 0.0;
        std::chrono::steady_clock::time_point lastUpdate;
    };

    struct DetectionCandidate
    {
        cv::Rect2f box;
        int classId = -1;
        double confidence = 0.0;
        double pivotX = 0.0;
        double pivotY = 0.0;
    };
```

#### Nearest-target fallback

Source: `vision_pipeline/input_devices/trackerTarget.cpp:34-112`.

```cpp
vision_pipelineObject* sortObjects(
    const std::vector<cv::Rect>& boxes,
    const std::vector<int>& classes,
    int screenWidth,
    int screenHeight,
    bool disablePrimaryTarget,
    const ObjectSelectionSettings& settings)
{
    const size_t inputCount = std::min(boxes.size(), classes.size());
    if (inputCount == 0)
    {
        return nullptr;
    }

    cv::Point center(screenWidth / 2, screenHeight / 2);
    const int classHead = settings.classHead;
    const int classPlayer = settings.classPlayer;
    const double targetYAnchor = std::clamp(settings.targetYAnchor, 0.0, 1.0);

    double minDistance = std::numeric_limits<double>::max();
    int nearestIdx = -1;

    if (!disablePrimaryTarget && settings.preferHead)
    {
        for (size_t i = 0; i < inputCount; i++)
        {
            if (boxes[i].width <= 0 || boxes[i].height <= 0)
                continue;

            if (classes[i] == classHead)
            {
                int headOffsetY = static_cast<int>(boxes[i].height * targetYAnchor);
                cv::Point ObjectPoint(boxes[i].x + boxes[i].width / 2, boxes[i].y + headOffsetY);
                double distance = std::pow(ObjectPoint.x - center.x, 2) + std::pow(ObjectPoint.y - center.y, 2);
                if (distance < minDistance)
                {
                    minDistance = distance;
                    nearestIdx = static_cast<int>(i);
                }
            }
        }
    }

    if (disablePrimaryTarget || !settings.preferHead || nearestIdx == -1)
    {
        minDistance = std::numeric_limits<double>::max();
        for (size_t i = 0; i < inputCount; i++)
        {
            if (boxes[i].width <= 0 || boxes[i].height <= 0)
                continue;

            if (disablePrimaryTarget && classes[i] == classHead)
                continue;

            if (!settings.filterClasses || classes[i] == classPlayer)
            {
                int offsetY = static_cast<int>(boxes[i].height * targetYAnchor);
                cv::Point ObjectPoint(boxes[i].x + boxes[i].width / 2, boxes[i].y + offsetY);
                double distance = std::pow(ObjectPoint.x - center.x, 2) + std::pow(ObjectPoint.y - center.y, 2);
                if (distance < minDistance)
                {
                    minDistance = distance;
                    nearestIdx = static_cast<int>(i);
                }
            }
        }
    }

    if (nearestIdx == -1)
    {
        return nullptr;
    }

    const auto& box = boxes[nearestIdx];
    const double pivotX = box.x + box.width * 0.5;
    const double pivotY = box.y + box.height * targetYAnchor;
    return new vision_pipelineObject(box.x, box.y, box.width, box.height,
        classes[nearestIdx], pivotX, pivotY);
}
```

#### Initial best-target scoring and candidate creation

Source: `vision_pipeline/input_devices/trackerTarget.cpp:235-269,319-365`.

```cpp
int MultiObjectTracker::chooseBestTrack(int screenWidth, int screenHeight) const
{
    if (tracks_.empty())
        return -1;

    const double cx = screenWidth * 0.5;
    const double cy = screenHeight * 0.5;

    int bestIdx = -1;
    double bestScore = std::numeric_limits<double>::max();

    for (size_t i = 0; i < tracks_.size(); ++i)
    {
        const auto& t = tracks_[i];
        if (!t.observedThisFrame || t.missed > allowedMissedFrames(t) ||
            t.pivotX < 0.0 || t.pivotX > screenWidth ||
            t.pivotY < 0.0 || t.pivotY > screenHeight)
            continue;

        const double dx = t.pivotX - cx;
        const double dy = t.pivotY - cy;
        const double dist = std::hypot(dx, dy);
        const double hitBonus = std::min(5, t.hits) * 4.0;
        const double missPenalty = t.missed * 50.0;
        const double score = dist + missPenalty - hitBonus;

        if (score < bestScore)
        {
            bestScore = score;
            bestIdx = static_cast<int>(i);
        }
    }

    return bestIdx;
}

    const size_t inputCount = std::min(boxes.size(), classes.size());
    const double threshold = std::isfinite(settings.confidenceThreshold) ?
        std::clamp(settings.confidenceThreshold, 0.0, 1.0) : 0.0;
    const int lockedIndex = findTrackIndexById(lockedTrackId_);
    const double retentionThreshold = threshold *
        (1.0 - 0.5 * std::clamp(settings.stickyLock, 0, 100) / 100.0);

    std::vector<DetectionCandidate> dets;
    dets.reserve(inputCount);
    for (size_t i = 0; i < inputCount; ++i)
    {
        const int cls = classes[i];
        if (disablePrimaryTarget)
        {
            if (cls == classHead || (settings.filterClasses && cls != classPlayer))
                continue;
        }
        else
        {
            if (settings.filterClasses && cls != classPlayer && cls != classHead)
            {
                continue;
            }
        }

        const cv::Rect& b = boxes[i];
        if (b.width <= 0 || b.height <= 0)
            continue;

        const double rawConfidence = i < confidences.size() ? confidences[i] : 0.0;
        const double confidence = std::isfinite(rawConfidence) ?
            std::clamp(rawConfidence, 0.0, 1.0) : 0.0;
        const bool retainsLock = lockedIndex >= 0 &&
            iou(tracks_[lockedIndex].box, cv::Rect2f(
                static_cast<float>(b.x), static_cast<float>(b.y),
                static_cast<float>(b.width), static_cast<float>(b.height))) >= 0.15f;
        if (confidence < (retainsLock ? retentionThreshold : threshold))
            continue;

        DetectionCandidate d;
        d.box = cv::Rect2f(static_cast<float>(b.x), static_cast<float>(b.y), static_cast<float>(b.width), static_cast<float>(b.height));
        d.classId = cls;
        d.confidence = confidence;
        d.pivotX = b.x + b.width * 0.5;
        d.pivotY = b.y + b.height * std::clamp(settings.targetYAnchor, 0.0, 1.0);
        dets.push_back(d);
    }
```

The preceding range begins within `MultiObjectTracker::update`; the complete function, including head/body merge, Hungarian assignment, track updates, and lock hysteresis, is in `trackerTarget.cpp:282-721`.

#### Head/body merge and pivot transfer

Source: `vision_pipeline/input_devices/trackerTarget.cpp:367-453`.

```cpp
    if (!disablePrimaryTarget && settings.mergeHeadBody && !dets.empty())
    {
        // If head and player detections refer to the same entity, keep one track candidate
        // (player box for stable identity) but move its pivot to the head point.
        std::vector<size_t> playerIdx;
        playerIdx.reserve(dets.size());
        for (size_t i = 0; i < dets.size(); ++i)
        {
            if (dets[i].classId == classPlayer)
                playerIdx.push_back(i);
        }

        if (!playerIdx.empty())
        {
            std::vector<char> dropHead(dets.size(), 0);
            std::vector<char> playerHasHeadPivot(dets.size(), 0);
            std::vector<double> playerHeadPivotX(dets.size(), 0.0);
            std::vector<double> playerHeadPivotY(dets.size(), 0.0);
            std::vector<double> playerHeadPivotDist(dets.size(), std::numeric_limits<double>::max());

            for (size_t hi = 0; hi < dets.size(); ++hi)
            {
                const auto& h = dets[hi];
                if (h.classId != classHead)
                    continue;

                const double headCx = h.box.x + h.box.width * 0.5;
                const double headCy = h.box.y + h.box.height * 0.5;

                size_t bestPlayer = static_cast<size_t>(-1);
                double bestDist = std::numeric_limits<double>::max();

                for (size_t pi : playerIdx)
                {
                    const auto& p = dets[pi].box;
                    const double px1 = p.x - p.width * 0.15;
                    const double px2 = p.x + p.width * 1.15;
                    const double py1 = p.y - p.height * 0.20;
                    const double py2 = p.y + p.height * 0.65;

                    if (!(headCx >= px1 && headCx <= px2 && headCy >= py1 && headCy <= py2))
                        continue;

                    const double pCx = p.x + p.width * 0.5;
                    const double pCy = p.y + p.height * 0.5;
                    const double d = std::hypot(headCx - pCx, headCy - pCy);
                    if (d < bestDist)
                    {
                        bestDist = d;
                        bestPlayer = pi;
                    }
                }

                if (bestPlayer != static_cast<size_t>(-1))
                {
                    dropHead[hi] = 1;
                    if (!playerHasHeadPivot[bestPlayer] || bestDist < playerHeadPivotDist[bestPlayer])
                    {
                        playerHasHeadPivot[bestPlayer] = 1;
                        playerHeadPivotDist[bestPlayer] = bestDist;
                        playerHeadPivotX[bestPlayer] = h.box.x + h.box.width * 0.5;
                        playerHeadPivotY[bestPlayer] = h.box.y +
                            h.box.height * std::clamp(settings.targetYAnchor, 0.0, 1.0);
                    }
                }
            }

            std::vector<DetectionCandidate> filtered;
            filtered.reserve(dets.size());

            for (size_t i = 0; i < dets.size(); ++i)
            {
                if (dropHead[i])
                    continue;

                DetectionCandidate d = dets[i];
                if (d.classId == classPlayer && playerHasHeadPivot[i])
                {
                    d.pivotX = playerHeadPivotX[i];
                    d.pivotY = playerHeadPivotY[i];
                }
                filtered.push_back(d);
            }

            dets.swap(filtered);
        }
    }
```

#### Association score, smoothing, and velocity

Source: `vision_pipeline/input_devices/trackerTarget.cpp:460-513,556-618`.

```cpp
    auto computeMatchScore = [&](const TrackState& t, const DetectionCandidate& d, bool relaxedForLocked) -> double
        {
            const bool sameClass = (d.classId == t.classId);
            bool classSwappedWithinObject = false;
            double classPenalty = 0.0;
            if (!sameClass)
            {
                const bool allowHeadBodySwap =
                    !disablePrimaryTarget && settings.mergeHeadBody &&
                    ((t.classId == classPlayer && d.classId == classHead) ||
                     (t.classId == classHead && d.classId == classPlayer));
                if (!allowHeadBodySwap)
                    return std::numeric_limits<double>::infinity();

                classSwappedWithinObject = true;
                classPenalty = 0.18;
            }

            const double dt = std::clamp(
                std::chrono::duration<double>(now - t.lastUpdate).count(),
                1e-4, 0.25
            );

            const float predCx = t.box.x + t.box.width * 0.5f + t.velocity.x * static_cast<float>(dt);
            const float predCy = t.box.y + t.box.height * 0.5f + t.velocity.y * static_cast<float>(dt);
            cv::Rect2f predBox(predCx - t.box.width * 0.5f, predCy - t.box.height * 0.5f, t.box.width, t.box.height);

            const double detCx = d.box.x + d.box.width * 0.5;
            const double detCy = d.box.y + d.box.height * 0.5;
            const double boxDist = std::hypot(detCx - predCx, detCy - predCy);
            const double predPivotX = t.pivotX + t.velocity.x * dt;
            const double predPivotY = t.pivotY + t.velocity.y * dt;
            const double pivotDist = std::hypot(d.pivotX - predPivotX, d.pivotY - predPivotY);
            const double dist = classSwappedWithinObject ? pivotDist : std::min(boxDist, pivotDist);

            const double diag = std::hypot(static_cast<double>(t.box.width), static_cast<double>(t.box.height));
            const double speed = std::hypot(t.velocity.x, t.velocity.y);
            const double baseGate = std::max(24.0, diag * 1.15 + 10.0);
            const double speedGate = speed * dt * (1.8 + t.missed * 0.35);
            const double missGate = t.missed * std::max(14.0, diag * 0.18);
            double maxDist = baseGate + speedGate + missGate;
            if (relaxedForLocked)
                maxDist *= 1.6;

            if (dist > maxDist)
                return std::numeric_limits<double>::infinity();

            const double overlap = iou(predBox, d.box);
            const double missPenalty = t.missed * 0.025;
            const double hitBonus = std::min(6, t.hits) * 0.01;
            const double lockedBonus = (t.id == lockedTrackId_)
                ? 0.10 + std::clamp(settings.targetStickiness / maxDist, 0.0, 0.5) : 0.0;
            return (dist / maxDist) + (1.0 - overlap) * 0.30 + classPenalty + missPenalty - hitBonus - lockedBonus;
        };
```

```cpp
        if (di >= 0)
        {
            const auto& d = dets[di];
            const double dt = std::clamp(
                std::chrono::duration<double>(now - t.lastUpdate).count(),
                1e-4, 0.2
            );

            const float oldX = static_cast<float>(t.pivotX);
            const float oldY = static_cast<float>(t.pivotY);
            const float filterAlpha = static_cast<float>(1.0 /
                (1.0 + std::clamp(settings.trackingSmoothing, 0.0, 20.0)));
            const float newX = oldX + (static_cast<float>(d.pivotX) - oldX) * filterAlpha;
            const float newY = oldY + (static_cast<float>(d.pivotY) - oldY) * filterAlpha;
            const cv::Point2f rawVel(
                static_cast<float>((newX - oldX) / dt),
                static_cast<float>((newY - oldY) / dt)
            );

            cv::Point2f clampedRawVel = rawVel;
            const double rawSpeed = std::hypot(clampedRawVel.x, clampedRawVel.y);
            const double maxReasonableSpeed = std::max(screenWidth, screenHeight) * 3.5;
            if (rawSpeed > maxReasonableSpeed && rawSpeed > 1e-4)
            {
                const float scale = static_cast<float>(maxReasonableSpeed / rawSpeed);
                clampedRawVel *= scale;
            }

            const float blend = (t.id == lockedTrackId_) ? 0.45f : 0.35f;
            t.velocity = t.velocity * (1.0f - blend) + clampedRawVel * blend;
            t.box = d.box;
            t.pivotX = newX;
            t.pivotY = newY;
            t.observedPivotX = d.pivotX;
            t.observedPivotY = d.pivotY;
            t.classId = d.classId;
            t.confidence = d.confidence;
            t.hits += 1;
            t.missed = 0;
            t.observedThisFrame = true;
            t.lastUpdate = now;
        }
        else
        {
            const double dt = std::clamp(
                std::chrono::duration<double>(now - t.lastUpdate).count(),
                0.0, 0.2
            );
            t.box.x += t.velocity.x * static_cast<float>(dt);
            t.box.y += t.velocity.y * static_cast<float>(dt);
            t.pivotX += t.velocity.x * dt;
            t.pivotY += t.velocity.y * dt;
            const float decay = (t.id == lockedTrackId_) ? 0.90f : 0.84f;
            t.velocity *= decay;
            t.missed += 1;
            t.observedThisFrame = false;
            t.lastUpdate = now;
        }
```

#### Lock retention and delayed switching

Source: `vision_pipeline/input_devices/trackerTarget.cpp:645-721`.

```cpp
    if (!keepCurrentLock)
    {
        const int bestIdx = chooseBestTrack(screenWidth, screenHeight);
        lockedTrackId_ = (bestIdx >= 0) ? tracks_[bestIdx].id : -1;
        pendingSwitchSince_ = {};
        pendingSwitchTrackId_ = -1;
        return;
    }

    int lockedIdx = findTrackIndexById(lockedTrackId_);
    if (lockedTrackId_ != -1 && lockedIdx < 0)
    {
        lockedTrackId_ = -1;
        pendingSwitchSince_ = {};
        pendingSwitchTrackId_ = -1;
    }
    if (lockedIdx >= 0)
    {
        const auto& locked = tracks_[lockedIdx];
        const double lockedDistance = std::hypot(
            locked.pivotX - screenWidth * 0.5, locked.pivotY - screenHeight * 0.5);
        const bool lockedInsideActionZone =
            std::abs(locked.pivotX - screenWidth * 0.5) <=
                std::max(1, settings.actionZoneWidth) * 0.5 &&
            std::abs(locked.pivotY - screenHeight * 0.5) <=
                std::max(1, settings.actionZoneHeight) * 0.5;
        int closerTrackId = -1;
        double closerDistance = lockedDistance;
        if (!lockedInsideActionZone)
        {
            for (const auto& candidate : tracks_)
            {
                if (candidate.id == lockedTrackId_ || !candidate.observedThisFrame ||
                    candidate.pivotX < 0.0 || candidate.pivotX > screenWidth ||
                    candidate.pivotY < 0.0 || candidate.pivotY > screenHeight)
                    continue;
                const double distance = std::hypot(
                    candidate.pivotX - screenWidth * 0.5, candidate.pivotY - screenHeight * 0.5);
                if (distance < closerDistance)
                {
                    closerDistance = distance;
                    closerTrackId = candidate.id;
                }
            }
        }

        if (closerTrackId < 0)
        {
            pendingSwitchSince_ = {};
            pendingSwitchTrackId_ = -1;
        }
        else if (pendingSwitchTrackId_ != closerTrackId)
        {
            pendingSwitchTrackId_ = closerTrackId;
            pendingSwitchSince_ = now;
            if (targetSwitchDelayMs_ == 0)
            {
                lockedTrackId_ = closerTrackId;
                pendingSwitchSince_ = {};
                pendingSwitchTrackId_ = -1;
            }
        }
        else if (now - pendingSwitchSince_ >= std::chrono::milliseconds(targetSwitchDelayMs_))
        {
            lockedTrackId_ = closerTrackId;
            pendingSwitchSince_ = {};
            pendingSwitchTrackId_ = -1;
        }

    }

    if (lockedTrackId_ == -1)
    {
        const int bestIdx = chooseBestTrack(screenWidth, screenHeight);
        lockedTrackId_ = (bestIdx >= 0) ? tracks_[bestIdx].id : -1;
    }
}
```

#### Locked-object output

Source: `vision_pipeline/input_devices/trackerTarget.cpp:723-751`.

```cpp
bool MultiObjectTracker::getLockedObject(LockedObjectInfo& out) const
{
    const int idx = findTrackIndexById(lockedTrackId_);
    if (idx < 0)
        return false;

    const auto& t = tracks_[idx];
    if (t.missed > 0 && t.missed >= allowedMissedFrames(t))
        return false;

    out.trackId = t.id;
    out.observedThisFrame = t.observedThisFrame;
    out.missedFrames = t.missed;
    out.confidence = t.confidence;
    out.velocityX = t.velocity.x;
    out.velocityY = t.velocity.y;
    out.observedPivotX = t.observedPivotX;
    out.observedPivotY = t.observedPivotY;
    out.Object = vision_pipelineObject(
        static_cast<int>(std::lround(t.box.x)),
        static_cast<int>(std::lround(t.box.y)),
        static_cast<int>(std::lround(t.box.width)),
        static_cast<int>(std::lround(t.box.height)),
        t.classId,
        t.pivotX,
        t.pivotY
    );
    return true;
}
```

### Kalman filter and damped prediction

Source: `vision_pipeline/include/tracking_kalman.h:9-18,80-148,161-245,267-280`.

```cpp
struct trackingKalmanSettings
{
    bool enabled = true;
    double process_noise_position = 40.0;
    double process_noise_velocity = 1800.0;
    double measurement_noise = 35.0;
    double velocity_damping = 0.08;
    double max_velocity = 20000.0;
    int warmup_frames = 2;
};

    std::pair<double, double> predict(double lookaheadSec) const
    {
        if (!initialized_)
            return {};

        const double lookahead = std::clamp(lookaheadSec, 0.0, 1.5);
        if (lookahead <= 0.0 || warmupRemaining_ > 0)
            return position();

        return {
            predictAxis(xAxis_, settings_.velocity_damping, lookahead),
            predictAxis(yAxis_, settings_.velocity_damping, lookahead)
        };
    }

    trackingKalmanTelemetry update(double measurementX, double measurementY, double dt, double lookaheadSec)
    {
        trackingKalmanTelemetry telemetry;
        telemetry.enabled = settings_.enabled;
        telemetry.measurement_x = measurementX;
        telemetry.measurement_y = measurementY;

        const double clampedDt = std::clamp(dt, 1e-4, 0.25);
        const double lookahead = std::clamp(lookaheadSec, 0.0, 1.5);
        telemetry.dt = clampedDt;

        if (!initialized_)
        {
            initialize(measurementX, measurementY);
            telemetry = buildTelemetry(measurementX, measurementY, 0.0, 0.0, lookahead);
            telemetry.dt = clampedDt;
            telemetry.innovation_x = 0.0;
            telemetry.innovation_y = 0.0;
            return telemetry;
        }

        if (!settings_.enabled)
        {
            const double prevX = xAxis_.position;
            const double prevY = yAxis_.position;

            const double velocityX = clampAbs((measurementX - lastMeasurementX_) / clampedDt, settings_.max_velocity);
            const double velocityY = clampAbs((measurementY - lastMeasurementY_) / clampedDt, settings_.max_velocity);

            xAxis_.position = measurementX;
            yAxis_.position = measurementY;
            xAxis_.velocity = velocityX;
            yAxis_.velocity = velocityY;

            lastMeasurementX_ = measurementX;
            lastMeasurementY_ = measurementY;
            hasLastMeasurement_ = true;

            telemetry = buildTelemetry(measurementX, measurementY, measurementX - prevX, measurementY - prevY, lookahead);
            telemetry.dt = clampedDt;
            return telemetry;
        }

        const double innovationX = updateAxis(xAxis_, measurementX, clampedDt);
        const double innovationY = updateAxis(yAxis_, measurementY, clampedDt);

        lastMeasurementX_ = measurementX;
        lastMeasurementY_ = measurementY;
        hasLastMeasurement_ = true;

        telemetry = buildTelemetry(measurementX, measurementY, innovationX, innovationY, lookahead);
        telemetry.dt = clampedDt;
        return telemetry;
    }

    static trackingKalmanSettings clampSettings(const trackingKalmanSettings& in)
    {
        trackingKalmanSettings out = in;
        out.process_noise_position = std::clamp(out.process_noise_position, 1e-4, 5000.0);
        out.process_noise_velocity = std::clamp(out.process_noise_velocity, 1e-4, 50000.0);
        out.measurement_noise = std::clamp(out.measurement_noise, 1e-4, 5000.0);
        out.velocity_damping = std::clamp(out.velocity_damping, 0.0, 3.0);
        out.max_velocity = std::clamp(out.max_velocity, 100.0, 60000.0);
        out.warmup_frames = std::clamp(out.warmup_frames, 0, 20);
        return out;
    }

    static double predictAxis(const AxisState& axis, double damping, double lookahead)
    {
        if (lookahead <= 0.0)
            return axis.position;

        if (damping <= 1e-6)
            return axis.position + axis.velocity * lookahead;

        const double decay = std::exp(-damping * lookahead);
        return axis.position + axis.velocity * (1.0 - decay) / damping;
    }

    void initialize(double measurementX, double measurementY)
    {
        xAxis_.position = measurementX;
        yAxis_.position = measurementY;
        xAxis_.velocity = 0.0;
        yAxis_.velocity = 0.0;
        xAxis_.p00 = settings_.measurement_noise;
        yAxis_.p00 = settings_.measurement_noise;
        xAxis_.p11 = settings_.process_noise_velocity;
        yAxis_.p11 = settings_.process_noise_velocity;
        xAxis_.p01 = xAxis_.p10 = 0.0;
        yAxis_.p01 = yAxis_.p10 = 0.0;
        warmupRemaining_ = settings_.warmup_frames;
        initialized_ = true;
        hasLastMeasurement_ = true;
        lastMeasurementX_ = measurementX;
        lastMeasurementY_ = measurementY;
    }

    double updateAxis(AxisState& axis, double measurement, double dt)
    {
        const double dampingFactor = std::exp(-settings_.velocity_damping * dt);
        axis.position += axis.velocity * dt;
        axis.velocity *= dampingFactor;

        const double oldP00 = axis.p00;
        const double oldP01 = axis.p01;
        const double oldP10 = axis.p10;
        const double oldP11 = axis.p11;

        axis.p00 = oldP00 + dt * (oldP01 + oldP10 + dt * oldP11) + settings_.process_noise_position * dt;
        axis.p01 = oldP01 + dt * oldP11;
        axis.p10 = oldP10 + dt * oldP11;
        axis.p11 = oldP11 + settings_.process_noise_velocity * dt;

        const double innovation = measurement - axis.position;
        const double s = std::max(1e-9, axis.p00 + settings_.measurement_noise);
        const double k0 = axis.p00 / s;
        const double k1 = axis.p10 / s;

        axis.position += k0 * innovation;
        axis.velocity += k1 * innovation;
        axis.velocity = clampAbs(axis.velocity, settings_.max_velocity);

        const double p00 = axis.p00;
        const double p01 = axis.p01;
        const double p10 = axis.p10;
        const double p11 = axis.p11;

        axis.p00 = std::max(1e-9, (1.0 - k0) * p00);
        axis.p01 = (1.0 - k0) * p01;
        axis.p10 = p10 - k1 * p00;
        axis.p11 = std::max(1e-9, p11 - k1 * p01);

        return innovation;
    }

        if (warmupRemaining_ > 0)
        {
            --warmupRemaining_;
            telemetry.predicted_x = xAxis_.position;
            telemetry.predicted_y = yAxis_.position;
            telemetry.warmup_remaining = warmupRemaining_;
            return telemetry;
        }

        telemetry.prediction_ready = true;
        auto future = predict(lookaheadSec);
        telemetry.predicted_x = future.first;
        telemetry.predicted_y = future.second;
        return telemetry;
```

### Graph projection, motion conversion, deadzones, and FPS normalization

#### Damped position projection

Source: `vision_pipeline/nodes/node_graph.cpp:1005-1010`.

```cpp
Point projectPoint(Point position,Point velocity,double seconds,double damping,bool ready)
{
    const double t=ready?std::clamp(seconds,0.0,1.5):0;
    const double scale=damping>1e-6?(1-std::exp(-damping*t))/damping:t;
    return {position.x+velocity.x*scale,position.y+velocity.y*scale};
}
```

#### Per-node Kalman state, observation delay, and lead fade

Source: `vision_pipeline/input_devices/mouse.cpp:391-460`.

```cpp
std::pair<double, double> MouseThread::graphPredict(int nodeKey, double pointX, double pointY,
    std::chrono::steady_clock::time_point observationTime, const NodeGraph::Node& node,
    double lookahead, bool reset)
{
    const auto invalid = std::make_pair(std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN());
    if (!std::isfinite(pointX) || !std::isfinite(pointY) || !std::isfinite(lookahead)) return invalid;
    if(observationTime.time_since_epoch().count()==0)observationTime=std::chrono::steady_clock::now();
    const auto motion=graphEstimateMotion(nodeKey,{pointX,pointY},observationTime,node,reset);
    const double predictionLead=NodeGraph::parameter(node,"prediction_lead");
    if(predictionLead>0.0)
    {
        lookahead=std::clamp(predictionLead,0.0,100.0)*0.0015;
        const double distance=std::hypot(pointX-screen_width*0.5,pointY-screen_height*0.5);
        const double deadzone=std::clamp(NodeGraph::parameter(node,"target_deadzone"),0.0,20.0);
        const double fade=std::max(4.0,deadzone*0.5);
        const double amount=std::clamp((distance-deadzone)/fade,0.0,1.0);
        lookahead*=amount*amount*(3.0-2.0*amount);
    }
    if(NodeGraph::parameter(node,"kalman_compensate_detection_delay")!=0)
        lookahead+=std::clamp(std::chrono::duration<double>(
            std::chrono::steady_clock::now()-observationTime).count(),0.0,0.35);
    lookahead+=NodeGraph::parameter(node,"kalman_additional_prediction_ms")*0.001;
    lookahead=std::clamp(lookahead,0.0,1.5);
    const auto state=graphPredictionStates.find(nodeKey);if(state!=graphPredictionStates.end())state->second.lookaheadSec=lookahead;
    const auto result=NodeGraph::projectPoint(motion.position,motion.velocity,lookahead,motion.damping,motion.ready);
    return {result.x,result.y};
}
NodeGraph::MotionData MouseThread::graphEstimateMotion(int nodeKey,NodeGraph::Point point,
    std::chrono::steady_clock::time_point observationTime,const NodeGraph::Node& node,bool reset)
{
    NodeGraph::MotionData invalid;invalid.damping=std::numeric_limits<double>::quiet_NaN();
    if(!std::isfinite(point.x)||!std::isfinite(point.y))return invalid;
    auto found = graphPredictionStates.find(nodeKey);
    if (found == graphPredictionStates.end())
    {
        if (!hasGraphStateCapacity(graphPredictionStates,nodeKey)) return invalid;
        found = graphPredictionStates.emplace(nodeKey,PredictionNodeState{}).first;
    }
    auto& state = found->second;
    const auto now = std::chrono::steady_clock::now();
    if (observationTime.time_since_epoch().count()==0) observationTime=now;
    const double gap = state.time.time_since_epoch().count()==0 ? 0.0 :
        std::chrono::duration<double>(observationTime-state.time).count();
    const double timeout = NodeGraph::parameter(node,"kalman_reset_timeout_sec");
    tracking::trackingKalmanSettings settings;
    settings.enabled = NodeGraph::parameter(node,"kalman_enabled")!=0;
    settings.process_noise_position = NodeGraph::parameter(node,"kalman_process_noise_position");
    settings.process_noise_velocity = NodeGraph::parameter(node,"kalman_process_noise_velocity");
    settings.measurement_noise = NodeGraph::parameter(node,"kalman_measurement_noise");
    settings.velocity_damping = NodeGraph::parameter(node,"kalman_velocity_damping");
    settings.max_velocity = NodeGraph::parameter(node,"kalman_max_velocity");
    settings.warmup_frames = static_cast<int>(NodeGraph::parameter(node,"kalman_warmup_frames"));
    state.kalman.setSettings(settings);
    if (reset || gap<0 || gap>timeout) state.kalman.reset();
    const double dt = gap>0 ? std::clamp(gap,1.0/500.0,0.25) : currentFrameIntervalSec();
    const auto telemetry=state.kalman.update(point.x,point.y,dt,0);
    state.time=observationTime;state.lookaheadSec=0;
    return {{telemetry.estimate_x,telemetry.estimate_y},{telemetry.velocity_x,telemetry.velocity_y},
        state.kalman.settings().velocity_damping,telemetry.prediction_ready,telemetry.warmup_remaining==0};
}

std::vector<std::pair<double,double>> MouseThread::graphFuturePositions(int nodeKey,int frames) const
{
    std::vector<std::pair<double,double>> positions;
    const auto found=graphPredictionStates.find(nodeKey);
    if(found==graphPredictionStates.end()||!found->second.kalman.initialized())return positions;
    frames=std::clamp(frames,0,300);positions.reserve(frames);
    const double dt=currentFrameIntervalSec();
    for(int i=1;i<=frames;++i) positions.push_back(found->second.kalman.predict(found->second.lookaheadSec+i*dt));
    return positions;
}
```

At runtime, the estimator result is cached by graph node and detection version. The position, velocity, and trail reads therefore use one filter update per observation (`vision_pipeline/runtime/mouse_thread_loop.cpp:400-438`).

#### Pixel-to-count conversion, hysteresis lock, and deceleration

Source: `vision_pipeline/input_devices/mouse.cpp:517-584`.

```cpp
NodeGraph::Movement MouseThread::graphMouseDelta(double pointX,double pointY,double speed,
    NodeGraph::Point center,const NodeGraph::Node& node,int nodeKey,NodeGraph::Point calibration)
{
    NodeGraph::Movement movement;
    const double errorX=pointX-center.x,errorY=pointY-center.y;
    const double distance=std::hypot(errorX,errorY);
    const double actionWidth=std::clamp(NodeGraph::parameter(node,"action_zone_width"),0.0,screen_width);
    const double actionHeight=std::clamp(NodeGraph::parameter(node,"action_zone_height"),0.0,screen_height);
    if ((actionWidth>0.0&&std::abs(errorX)>actionWidth*0.5)||
        (actionHeight>0.0&&std::abs(errorY)>actionHeight*0.5))
        return movement;

    const double innerRadius=std::max(0.0,NodeGraph::parameter(node,"inner_deadzone_px"));
    const double outerRadius=std::max(innerRadius,NodeGraph::parameter(node,"outer_deadzone_px"));
    bool& deadzoneLocked=graphDeadzoneLocks[nodeKey>=0?nodeKey:node.id];
    if(deadzoneLocked)
    {
        if(distance>outerRadius)deadzoneLocked=false;
    }
    else if(distance<=innerRadius)
    {
        deadzoneLocked=true;
    }
    if (deadzoneLocked)
        return movement;

    const bool usesCalibration=calibration.x>0.0&&calibration.y>0.0&&
        std::isfinite(calibration.x)&&std::isfinite(calibration.y);
    const double fovX=NodeGraph::parameter(node,"fov_x"),fovY=NodeGraph::parameter(node,"fov_y");
    const double sens=NodeGraph::parameter(node,"sens"),yaw=NodeGraph::parameter(node,"yaw"),pitch=NodeGraph::parameter(node,"pitch");
    const double baseFov=NodeGraph::parameter(node,"base_fov");
    const double scale=NodeGraph::parameter(node,"fov_scaled")!=0&&baseFov>1?fovX/baseFov:1.0;
    if(!std::isfinite(pointX)||!std::isfinite(pointY)||!std::isfinite(speed)||
        !std::isfinite(center.x)||!std::isfinite(center.y)||
        (!usesCalibration&&(sens==0||yaw==0||pitch==0||fovX<=0||fovY<=0)))return movement;
    double dx=usesCalibration?errorX/calibration.x*speed:
        errorX*(fovX/std::max(1.0,screen_width))/(sens*yaw*scale)*speed;
    const double verticalRatio=0.2+1.6*std::clamp(NodeGraph::parameter(node,"xy_ratio"),0.0,100.0)/100.0;
    double dy=usesCalibration?errorY/calibration.y*speed*verticalRatio:
        errorY*(fovY/std::max(1.0,screen_height))/(sens*pitch*scale)*speed*verticalRatio;
    if(NodeGraph::parameter(node,"legacy_fps")!=0 && captureFps.load()>30)
    {const double correction=30.0/captureFps.load();dx*=correction;dy*=correction;}
    if(!std::isfinite(dx)||!std::isfinite(dy))return movement;
    if(!usesCalibration)
        calibration=NodeGraph::mousePixelCalibration(node,{static_cast<double>(screen_width),static_cast<double>(screen_height)});
    const double radius=std::max(0.0,NodeGraph::parameter(node,"deceleration_radius_px"));
    if(radius>0.0&&distance<radius)
    {
        const double t=std::clamp(distance/radius,0.0,1.0);
        const double curve=std::clamp(NodeGraph::parameter(node,"deceleration_curve"),1.0,3.0);
        const double gain=std::pow(t,curve);
        dx*=gain;dy*=gain;
        const double stepPixels=std::hypot(dx*calibration.x,dy*calibration.y);
        if(std::isfinite(stepPixels)&&stepPixels>distance&&stepPixels>0.0)
        {
            const double scaleDown=distance/stepPixels;
            dx*=scaleDown;dy*=scaleDown;
        }
    }
    movement.pixelScaleX=calibration.x;movement.pixelScaleY=calibration.y;
    movement.preciseCounts={dx,dy};movement.hasPreciseCounts=true;
    int x=static_cast<int>(std::clamp(std::round(dx),-32767.0,32767.0));
    int y=static_cast<int>(std::clamp(std::round(dy),-32767.0,32767.0));
    if(dx!=0.0&&x==0)x=dx>0.0?1:-1;
    if(dy!=0.0&&y==0)y=dy>0.0?1:-1;
    if(x||y)movement.steps.push_back({x,y});
    return movement;
}
```

#### FOV calibration and graph output stages

Sources: `vision_pipeline/nodes/node_graph.cpp:1011-1042,2711-2736,2793-2821,2913-2930`.

```cpp
Point mousePixelCalibration(const Node& node,Point frameSize)
{
    const double sens=parameter(node,"sens"),yaw=parameter(node,"yaw"),pitch=parameter(node,"pitch");
    // The legacy conversion used raw counts when any profile axis was zero.
    if(sens==0||yaw==0||pitch==0)return {1,1};
    const double fovX=std::max(1.0,parameter(node,"fov_x")),fovY=std::max(1.0,parameter(node,"fov_y"));
    const double base=parameter(node,"base_fov");
    const double scale=parameter(node,"fov_scaled")!=0&&base>1?fovX/base:1;
    return {sens*yaw*scale*std::max(1.0,frameSize.x)/fovX,sens*pitch*scale*std::max(1.0,frameSize.y)/fovY};
}
CalibrationData mouseCalibration(const Node& node,Point size)
{
    CalibrationData result;const double x=parameter(node,"fov_x"),y=parameter(node,"fov_y"),base=parameter(node,"base_fov");
    const double sensitivity=parameter(node,"sens"),yaw=parameter(node,"yaw"),pitch=parameter(node,"pitch");
    const double scale=parameter(node,"fov_scaled")!=0&&base>1?x/base:1;
    result.degreesPerPixel={x/std::max(1.0,size.x),y/std::max(1.0,size.y)};
    result.countsPerDegree={sensitivity*yaw*scale,sensitivity*pitch*scale};
    result.verticalSensitivityRatio=0.2+1.6*std::clamp(parameter(node,"xy_ratio"),0.0,100.0)/100.0;
    result.pixelsPerCount=mousePixelCalibration(node,size);result.trackingEnabled=sensitivity!=0&&yaw!=0&&pitch!=0&&x>0&&y>0;
    result.profileName=textParameter(node,"profile_name");return result;
}
Movement pixelsToCounts(Point delta,const CalibrationData& calibration)
{
    Movement result;if(!calibration.trackingEnabled)return result;
    const double x=delta.x*calibration.degreesPerPixel.x/calibration.countsPerDegree.x;
    const double y=delta.y*calibration.degreesPerPixel.y/calibration.countsPerDegree.y*
        calibration.verticalSensitivityRatio;
    result.preciseCounts={x,y};result.hasPreciseCounts=true;result.pixelScaleX=calibration.pixelsPerCount.x;result.pixelScaleY=calibration.pixelsPerCount.y;
    if(!std::isfinite(x)||!std::isfinite(y))return result;
    const int dx=static_cast<int>(std::lround(std::clamp(x,-32767.0,32767.0))),dy=static_cast<int>(std::lround(std::clamp(y,-32767.0,32767.0)));
    if(dx||dy)result.steps.push_back({dx,dy});return result;
}
```

```cpp
            case K::PredictionTime:
            {
                const double lead=parameter(settings,"prediction_lead");
                const double delay=parameter(settings,"kalman_compensate_detection_delay")!=0?
                    std::clamp(context.observationDelaySeconds,0.0,0.35):0.0;
                const double extra=parameter(settings,"kalman_additional_prediction_ms")*0.001;
                const double lookahead=lead>0?lead*0.0015:inputs[0].number;
                out=number(std::clamp(lookahead+delay+extra,0.0,1.5));
                break;
            }
            case K::ProjectPoint:
            {
                double seconds=inputs[2].number;
                if(parameter(settings,"prediction_lead")>0)
                {
                    const double distance=std::hypot(inputs[0].point.x-context.center.x,inputs[0].point.y-context.center.y);
                    const double deadzone=std::clamp(parameter(settings,"target_deadzone"),0.0,20.0);
                    const double fade=std::max(4.0,deadzone*0.5);
                    const double amount=std::clamp((distance-deadzone)/fade,0.0,1.0);
                    seconds*=amount*amount*(3.0-2.0*amount);
                }
                out=point(projectPoint(inputs[0].point,inputs[1].point,seconds,inputs[3].number,inputs[4].boolean));break;
            }
            case K::FutureTrail:
                out=point(inputs[0].point);actions.trackingPoint=inputs[0].point;
                if(valid&&parameter(settings,"draw_futurePositions")!=0&&context.futureTrail)context.futureTrail(inputs[1].motion,inputs[2].number,settings);
                break;
```

```cpp
            case K::trackingPoint:
                if(inputs[0].Object.pointPrepared)out=point(inputs[0].Object.point);
                else out=point({inputs[0].Object.x+inputs[0].Object.width*0.5,
                    inputs[0].Object.y+inputs[0].Object.height*(inputs[0].Object.classId==static_cast<int>(parameter(settings,"class_head"))?inputs[2].number:inputs[1].number)});
                out.valid = out.valid && inputs[0].Object.valid;
                break;
            case K::MouseDelta:
                out = movement({});
                out.valid = false;
                if (valid && context.mouseDelta)
                {
                    out = movement(context.mouseDelta(nodeKey,inputs[0].point,inputs[1].number,inputs[2].point,settings,{}));
                    actions.trackingPoint = inputs[0].point;
                }
                break;
            case K::WindMotion:
                out = movement({});
                out.valid = false;
                if (valid && context.windMotion)
                {actions.activeWindKeys.push_back(nodeKey);out=movement(context.windMotion(nodeKey,inputs[0].movement,settings));}
                break;
```

```cpp
            case K::CameraCompensation:
                out=point(inputs[0].point);
                if(parameter(settings,"enabled")!=0){out.valid=false;if(valid&&context.motionCompensation)out=point(context.motionCompensation(inputs[0].point));}
                break;
            case K::NormalizeFps:
            {
                if(parameter(settings,"enabled")==0){out=movement(inputs[0].movement);break;}
                Movement scaled=inputs[0].movement;
                const double base=parameter(settings,"base_fps"),factor=b>base?base/b:1;
                if(scaled.hasPreciseCounts)
                {
                    const int dx=static_cast<int>(std::trunc(std::clamp(scaled.preciseCounts.x*factor,-32767.0,32767.0)));
                    const int dy=static_cast<int>(std::trunc(std::clamp(scaled.preciseCounts.y*factor,-32767.0,32767.0)));
                    scaled.steps.clear();if(dx||dy)scaled.steps.push_back({dx,dy});scaled.hasPreciseCounts=false;
                    if(parameter(settings,"preserve_fraction")!=0){scaled.hasPreciseCounts=true;scaled.preciseCounts.x*=factor;scaled.preciseCounts.y*=factor;}
                }
                else for(auto& step:scaled.steps){step.dx=static_cast<int>(std::trunc(step.dx*factor));step.dy=static_cast<int>(std::trunc(step.dy*factor));}
                out=movement(std::move(scaled));break;
            }
```

#### Velocity damping and camera/motion compensation

Source: `vision_pipeline/runtime/mouse_thread_loop.cpp:439-493`.

```cpp
        context.mouseDelta = [&](int nodeKey,NodeGraph::Point point,double speed,NodeGraph::Point center,const NodeGraph::Node& node,NodeGraph::Point calibration) {
            auto& state=controllerMotion[nodeKey];
            if(hasNewDetection)
            {
                if(state.initialized)
                {
                    const double dx=point.x-state.previous.x,dy=point.y-state.previous.y;
                    if(std::hypot(dx,dy)>detectionResolution*0.5)
                        state.filteredVelocity={};
                    else
                    {
                        state.filteredVelocity.x=state.filteredVelocity.x*0.8+dx*0.2;
                        state.filteredVelocity.y=state.filteredVelocity.y*0.8+dy*0.2;
                    }
                }
                state.previous=point;
                state.initialized=true;
            }
            auto movement=mouseThread.graphMouseDelta(point.x,point.y,speed,center,node,nodeKey,calibration);
            if(!movement.hasPreciseCounts)return movement;
            const double damping=std::clamp(NodeGraph::parameter(node,"damping_factor"),0.0,1.0);
            if(damping<=0.0)return movement;
            double stepX=movement.preciseCounts.x*movement.pixelScaleX-
                state.filteredVelocity.x*damping;
            double stepY=movement.preciseCounts.y*movement.pixelScaleY-
                state.filteredVelocity.y*damping;
            const double errorX=point.x-center.x,errorY=point.y-center.y;
            if(stepX*errorX+stepY*errorY<0.0)
                stepX=stepY=0.0;
            const double stepDistance=std::hypot(stepX,stepY);
            const double errorDistance=std::hypot(errorX,errorY);
            if(stepDistance>errorDistance&&stepDistance>0.0)
            {
                const double scale=errorDistance/stepDistance;
                stepX*=scale;stepY*=scale;
            }
            if(std::abs(movement.pixelScaleX)>1e-9)
                movement.preciseCounts.x=stepX/movement.pixelScaleX;
            if(std::abs(movement.pixelScaleY)>1e-9)
                movement.preciseCounts.y=stepY/movement.pixelScaleY;
            movement.steps.clear();
            const int dx=static_cast<int>(std::clamp(std::round(movement.preciseCounts.x),-32767.0,32767.0));
            const int dy=static_cast<int>(std::clamp(std::round(movement.preciseCounts.y),-32767.0,32767.0));
            if(dx||dy)movement.steps.push_back({dx,dy});
            return movement;
        };
        context.motionCompensation = [&](NodeGraph::Point point) {
            const auto delta=mouseThread.getMotionCompensationSince(detectionTimestamp);
            return NodeGraph::Point{point.x-delta.first,point.y-delta.second};
        };
```

### Dispatch and camera/motion feedback

Source: `vision_pipeline/input_devices/mouse.cpp:471-500`.

```cpp
void MouseThread::sendMovementToDriver(int dx, int dy, std::uint64_t generation,
    double pixelScaleX, double pixelScaleY)
{
    if (dx == 0 && dy == 0)
    {
        return;
    }

    bool sent = false;
    detectionBuffer.withCurrentGeneration(generation, [&] {
        std::lock_guard<std::mutex> lock(inputDevicesMutex);

        if (workerStop || editorInputCaptured.load() || !mouseInput)
            return;

        sent = mouseInput->move(dx, dy);
    });

    if (sent)
    {
        recordMotionCompensationStep(dx, dy, pixelScaleX, pixelScaleY);
        appendWindDebugStep(dx, dy, pixelScaleX, pixelScaleY);
    }
}

void MouseThread::dispatchGraphStabilization(int counts,double pixelsPerCount)
{
    if(!std::isfinite(pixelsPerCount))return;
    sendMovementToDriver(0,counts,detectionGeneration,0,pixelsPerCount);
}
```

### MAKCU motion output

Source: `vision_pipeline/input_devices/MouseInput.cpp:464-490`.

```cpp
    const char* name() const override { return "MAKCU"; }
    bool isOpen() const override { return device_ && device_->isOpen(); }
    bool move(int dx, int dy) override
    {
        if (!isOpen())
            return false;
        device_->move(dx, dy);
        return true;
    }
```

Source: `vision_pipeline/input_devices/Makcu.cpp:281-344`.

```cpp
void MakcuConnection::move(int x, int y)
{
    std::lock_guard<std::mutex> deviceLock(device_mutex_);
    if (!is_open_ || (x == 0 && y == 0))
        return;

    x = std::clamp(x, static_cast<int>(std::numeric_limits<int16_t>::min()),
        static_cast<int>(std::numeric_limits<int16_t>::max()));
    y = std::clamp(y, static_cast<int>(std::numeric_limits<int16_t>::min()),
        static_cast<int>(std::numeric_limits<int16_t>::max()));

    if (firmware_mode_ == FirmwareMode::Medius)
    {
        if (!mediusDev)
            return;
        const MediusStatus status = medius_device_move_rel(mediusDev, static_cast<int16_t>(x), static_cast<int16_t>(y));
        const bool sent = (status == MEDIUS_STATUS_OK);
        has_sent_move_ = true;
        last_move_succeeded_ = sent;
        if (!sent)
            is_open_ = false;
        if (!sent)
            return;

        static std::mutex logMutex;
        static std::chrono::steady_clock::time_point lastMoveLog{};
        static bool hasLoggedMove = false;
        const auto now = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lock(logMutex);
        if (!hasLoggedMove || now - lastMoveLog >= std::chrono::seconds(1))
        {
            if (verbose_logging_)
                std::cout << "[Makcu] Sent move command via Medius: move(" << x << "," << y << ")" << std::endl;
            lastMoveLog = now;
            hasLoggedMove = true;
        }
        return;
    }

    if (!device_)
        return;

    const bool sent = device_->mouseMove(static_cast<int32_t>(x), static_cast<int32_t>(y));
    has_sent_move_ = true;
    last_move_succeeded_ = sent;
    if (!sent && !device_->isConnected())
        is_open_ = false;
    if (!sent)
        return;

    static std::mutex logMutex;
    static std::chrono::steady_clock::time_point lastMoveLog{};
    static bool hasLoggedMove = false;
    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lock(logMutex);
    if (!hasLoggedMove || now - lastMoveLog >= std::chrono::seconds(1))
    {
        if (verbose_logging_)
            std::cout << "[Makcu] Sent move command via makcu::Device to " << serial_port_
                      << ": move(" << x << "," << y << ")" << std::endl;
        lastMoveLog = now;
        hasLoggedMove = true;
    }
}
```

## ESP32-S3 Bridge v2.1 protocol and DSP

The host defaults and setting member names are in `vision_pipeline/input/esp32_hid_input.h:10-25`. The 16-byte control frame is `AA 55`, signed little-endian `dx,dy` (each limited to ±32767), flags, deadzone, gain, smoothing, curve, minimum boost, max step, burst period, sequence, XOR checksum of bytes 0–14. Host values are clamped before encoding.

Source: `vision_pipeline/input/esp32_hid_input.cpp:219-240`.

```cpp
    std::array<std::uint8_t, 16> encode(const Command& command, const Esp32Settings& s)
    {
        std::array<std::uint8_t, 16> frame{};
        frame[0] = 0xaa; frame[1] = 0x55;
        const auto dx = static_cast<std::uint16_t>(static_cast<std::int16_t>(bound(command.dx, -32767, 32767)));
        const auto dy = static_cast<std::uint16_t>(static_cast<std::int16_t>(bound(command.dy, -32767, 32767)));
        frame[2] = static_cast<std::uint8_t>(dx); frame[3] = static_cast<std::uint8_t>(dx >> 8);
        frame[4] = static_cast<std::uint8_t>(dy); frame[5] = static_cast<std::uint8_t>(dy >> 8);
        if (!command.release)
            frame[6] = static_cast<std::uint8_t>((command.down ? 1 : 0) | 2 |
                (s.rapidFire ? 4 : 0) | (s.mouseMode ? 8 : 0));
        frame[7] = static_cast<std::uint8_t>(bound(s.stickDeadzone, 0, 30));
        frame[8] = static_cast<std::uint8_t>(bound(s.stickGain, 10, 250));
        frame[9] = static_cast<std::uint8_t>(bound(s.emaSmoothing, 0, 90));
        frame[10] = static_cast<std::uint8_t>(bound(s.responseCurve, 0, 2));
        frame[11] = static_cast<std::uint8_t>(bound(s.minOutputBoost, 0, 32));
        frame[12] = static_cast<std::uint8_t>(bound(s.maxStepClamp, 10, 127));
        frame[13] = static_cast<std::uint8_t>(bound(s.burstMs, 10, 250));
        frame[14] = sequence++;
        frame[15] = checksum(frame.data(), 15);
        return frame;
    }
```

Firmware constants: `firmware/esp32_s3/esp32_s3_bridge.ino:17-30` defines 921600 baud, 1000 µs tick, 150 ms failsafe, 16-byte control and 12-byte telemetry; flags are trigger `0x01`, telemetry `0x02`, rapid fire `0x04`, mouse mode `0x08`.

#### Frame acceptance, calibration bounds, deadzone, and response curve

Source: `firmware/esp32_s3/esp32_s3_bridge.ino:136-172,228-247`.

```cpp
void acceptControlFrame() {
  if (rxFrame[1] != kControlHeader1 || xorBytes(rxFrame, 15) != rxFrame[15]) {
    discardBadFrameAndResync();
    return;
  }

  control.dx = clampInt16Delta(readInt16LE(rxFrame + 2));
  control.dy = clampInt16Delta(readInt16LE(rxFrame + 4));
  control.flags = rxFrame[6];
  control.deadzone = constrain(rxFrame[7], 0, 30);
  control.gain = constrain(rxFrame[8], 10, 250);
  control.smoothing = constrain(rxFrame[9], 0, 90);
  control.curve = rxFrame[10] <= 2 ? rxFrame[10] : 0;
  control.minBoost = constrain(rxFrame[11], 0, 32);
  control.maxStep = constrain(rxFrame[12], 10, 127);
  control.burstMs = constrain(rxFrame[13], 10, 250);
  control.seq = rxFrame[14];
  pendingDx = constrain(pendingDx + control.dx, -32767L, 32767L);
  pendingDy = constrain(pendingDy + control.dy, -32767L, 32767L);
  if (control.flags & kFlagTelemetry) {
    queueTelemetry(control.seq);
  }
  if (control.flags == 0 && control.dx == 0 && control.dy == 0) {
    pendingDx = 0;
    pendingDy = 0;
    smoothedX = 0.0f;
    smoothedY = 0.0f;
    outRx = 0;
    outRy = 0;
    burstStartedMs = 0;
    immediateRelease = true;
    publishHid(true, false);
  }
  lastValidFrameMs = millis();
  haveValidFrame = true;
  rxUsed = 0;
}

float applyDeadzone(int8_t value) {
  return abs(static_cast<int>(value)) <= control.deadzone ? 0.0f : value;
}

float shapeCorrection(int16_t delta) {
  float value = static_cast<float>(delta) * (static_cast<float>(control.gain) / 100.0f);
  value = constrain(value, -127.0f, 127.0f);
  const float magnitude = fabsf(value) / 127.0f;
  if (control.curve == 1) {
    value = copysignf(sqrtf(magnitude) * 127.0f, value);
  } else if (control.curve == 2) {
    const float shaped = magnitude * magnitude * (3.0f - 2.0f * magnitude);
    value = copysignf(shaped * 127.0f, value);
  }

  if (control.minBoost > 0 && value != 0.0f && fabsf(value) < control.minBoost) {
    value = copysignf(static_cast<float>(control.minBoost), value);
  }
  return value;
}
```

#### Tick, EMA, output clamp, HID mode, and failsafe

Source: `firmware/esp32_s3/esp32_s3_bridge.ino:249-289,319-357`.

```cpp
bool triggerIsOn(uint32_t nowMs) {
  if ((control.flags & kFlagTrigger) == 0) {
    burstStartedMs = nowMs;
    return false;
  }
  if ((control.flags & kFlagRapidFire) == 0) {
    burstStartedMs = nowMs;
    return true;
  }

  if (burstStartedMs == 0) {
    burstStartedMs = nowMs;
  }
  const uint32_t halfPeriodMs = constrain(control.burstMs, 10, 250);
  return ((nowMs - burstStartedMs) / halfPeriodMs) % 2 == 0;
}

void publishHid(bool failsafe, bool trigger) {
  const int8_t x = failsafe ? 0 : outRx;
  const int8_t y = failsafe ? 0 : outRy;
  const uint8_t mask = failsafe ? 0 : buttonsMask;
  const bool mouseMode = !failsafe && (control.flags & kFlagMouseMode) != 0;
  if (mouseMode) {
    mouse.move(x, y);
    mouse.buttons(trigger ? MOUSE_LEFT : 0);
    gamepad.send(0, 0, 0, 0, 0, 0, HAT_CENTER, 0);
  } else {
    mouse.buttons(0);
    uint32_t gamepadButtons = 0;
    if (mask & (1U << 4)) gamepadButtons |= 1UL << BUTTON_A;
    if (mask & (1U << 5)) gamepadButtons |= 1UL << BUTTON_B;
    if (mask & (1U << 6)) gamepadButtons |= 1UL << BUTTON_X;
    if (mask & (1U << 7)) gamepadButtons |= 1UL << BUTTON_Y;
    if (mask & (1U << 2)) gamepadButtons |= 1UL << BUTTON_TL;
    if (mask & (1U << 3)) gamepadButtons |= 1UL << BUTTON_TR;
    gamepad.send(0, 0, x, y,
                 (mask & (1U << 0)) ? 127 : 0,
                 (trigger || (mask & (1U << 1))) ? 127 : 0,
                 HAT_CENTER, gamepadButtons);
  }
}
```

```cpp
void runDspTick() {
  const uint32_t startedUs = micros();
  const uint32_t nowMs = millis();
  const bool failsafe = !haveValidFrame || nowMs - lastValidFrameMs > kFailsafeMs;
  pollVictrix();

  if (immediateRelease || failsafe) {
    smoothedX = 0.0f;
    smoothedY = 0.0f;
    outRx = 0;
    outRy = 0;
    immediateRelease = false;
  } else {
    const int16_t tickDx = static_cast<int16_t>(pendingDx);
    const int16_t tickDy = static_cast<int16_t>(pendingDy);
    pendingDx = 0;
    pendingDy = 0;
    const float correctionX = shapeCorrection(tickDx);
    const float correctionY = shapeCorrection(tickDy);
    float targetX = applyDeadzone(physRx) + correctionX;
    float targetY = applyDeadzone(physRy) + correctionY;
    targetX = constrain(targetX, -static_cast<float>(control.maxStep),
                        static_cast<float>(control.maxStep));
    targetY = constrain(targetY, -static_cast<float>(control.maxStep),
                        static_cast<float>(control.maxStep));

    const float alpha = 1.0f - static_cast<float>(control.smoothing) / 100.0f;
    smoothedX += alpha * (targetX - smoothedX);
    smoothedY += alpha * (targetY - smoothedY);
    outRx = clampStick(smoothedX);
    outRy = clampStick(smoothedY);
  }

  const bool trigger = !failsafe && triggerIsOn(nowMs);
  publishHid(failsafe, trigger);
  const uint16_t loopUs = static_cast<uint16_t>(
      std::min(static_cast<uint32_t>(micros() - startedUs), uint32_t{65535}));
  sendTelemetry(failsafe, loopUs);
}
```

## Existing behavioral invariants and test constraints

The following constraints are asserted in `tests/input_runtime_tests.cpp`. They are compatibility boundaries for any proposed controller change.

| Test / source range | Invariant |
|---|---|
| `captureGeometryUsesOnlyNodeTuning` (394–405) and `splitMouseConversionMatchesCombined` (278–297; test registry lines 1443–1444) | Capture geometry scales node-owned pixel-to-count conversion and pixel feedback; split conversion preserves the combined conversion, precise counts, metadata, and quantization across sensitivity, speed, capture size, FOV scaling, and FPS cases. |
| `xyRatioScalesOnlyVerticalMovement` (registered line 1445) | `xy_ratio` changes only vertical movement, with the expected ratio mapping. |
| `motionFeedbackUsesOnlyGraphCalibration` (406–422) | Feedback uses graph calibration, including profile FOV scaling and movement pixel scales, and ignores later global tuning changes. |
| `trackingSmoothingAndDeadzoneApplyToSelectedPoints` (1202–1249; registered line 1436) | Tracking smoothing damps successive selected-point movement; target deadzone snaps/suppresses correction at capture center. |
| `trackingControllerGatesAndDecelerates` (1250–1273; registered line 1437) | Targets outside the action-zone rectangle produce no movement; near-target deceleration cannot exceed remaining error distance; inner deadzone locks movement until distance passes the outer threshold. |
| `autoTriggerScopeUsesDetectionGeometry` (445–498) | Scope/trigger geometry is based on the detection box, not anchor choice; a centered detection remains in scope across `target_y_anchor` 0, 0.35, and 1. An outside or unobserved detection, or disabled Auto-Trigger, must not trigger. |
| `autoTriggerHoldsThenReleasesWhenDisabled` (500–518) | A current Object keeps the trigger held through polling; disabling Auto-Trigger releases it. |
| `graphOutputReleasesButton`, `disconnectingOutputReleasesButton`, `deletingOutputReleasesButton`, `bypassingOutputReleasesButton`, `layoutOnlyEditKeepsHeldButton` (628–740; registered 1462–1466) | Removing/disabling/bypassing a functional trigger output releases an active press; a layout-only edit does not interrupt it. |
| `StabilizationGraphWorksWithoutObject` and `fractionalStabilizationPreservesMovementAndFeedback` (805–880) | Stabilization can run independently of a tracked Object and uses node calibration. Fractional movement is apportioned over integer device commands; feedback is based only on dispatched integer counts, not untransmitted fractional intent. |
| `modularPredictionMatchesOriginalFilter` (around 970–1021; registered 1475) | Position, velocity, and future trail share exactly one filter update per observation. Kalman damping, warmup, delay, timeout/reset, projection, and future trail must match the existing reference calculations. |
| `predictionNodesKeepIndependentState` (1023–1061; registered 1474) | Each graph node owns independent filter history; configured lookahead projects motion even when optional `prediction_lead` is zero. |
| `nodeProfilesIgnoreGlobalTuning` (1063–1080; registered 1476) | Each Mouse Delta uses its own calibration/profile; subsequent global sensitivity/FOV changes do not alter that node’s output. |
| `cancelingtrackingQueueKeepsOtherWindState` (1082–1100; registered 1477) | Clearing the movement queue cannot discard residual state belonging to a different active Wind node. |
| `predictionInTriggerBranchSurvivesInactivetracking` (1102–1136; registered 1478) | Prediction used only by Auto-Trigger continues to advance while tracking output is inactive; prediction alone must not activate movement. |

Additional auto-trigger and lifecycle tests (520–601) require input release on loop exit/pause, rejection of stale-generation results and queued moves across pause/resume, and no dispatch after stop. These are part of the control-path contract even though they do not define the motion equation.

## Sources indexed

- `vision_pipeline/input_devices/trackerTarget.h` and `trackerTarget.cpp` — selected target pivots, track association, lock retention/switching.
- `vision_pipeline/include/tracking_kalman.h` — 2D constant-velocity filter, damping, warmup, projection.
- `vision_pipeline/input_devices/mouse.h` and `mouse.cpp` — graph-owned filter state, mouse delta/deceleration/deadzone, movement dispatch and feedback.
- `vision_pipeline/nodes/node_graph.cpp` and `node_config_bridge.cpp` — parameter specifications, graph evaluation, calibration, projection, normalization.
- `vision_pipeline/input/esp32_hid_input.h` and `esp32_hid_input.cpp` — host bridge settings and serial control frame.
- `firmware/esp32_s3/esp32_s3_bridge.ino` — firmware framing, DSP tick, HID reports, failsafe, and telemetry.
- `vision_pipeline/input_devices/MouseInput.cpp` and `Makcu.cpp` — MAKCU adapter and integer relative movement dispatch.
- `tests/input_runtime_tests.cpp` — runtime motion and trigger compatibility tests.
