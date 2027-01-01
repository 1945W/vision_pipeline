# UVC low-latency capture (NVision 2.0 and similar)

This guide describes the `uvc` capture helpers under `vision_pipeline/capture/uvc/` and the `uvc_probe` tool.

## Hardware notes (NVision 2.0)

- USB **3.2 Gen 2** is required for high-bandwidth uncompressed modes.
- Marketing materials for NVision 2.0 claim **NV12** at 1080p up to **240 FPS**. Always verify on the host with `uvc_probe --list-modes` because firmware and HDMI input timing affect the negotiated mode.
- Use a direct motherboard USB port when possible; avoid shared hubs.

## Tooling

```text
uvc_probe --list-devices
uvc_probe --list-modes --device NVision
uvc_probe --probe 10 --device NVision --width 1920 --height 1080 --fps 120
```

`--list-modes` enumerates native Media Foundation and DirectShow caps before OpenCV negotiation.

`--probe` opens `uvc::Capture`, drains to the latest frame in a reader thread, and prints negotiated vs measured FPS.

## Integration

- **`uvc::Capture`**: latest-frame reader, `CAP_PROP_BUFFERSIZE = 1`, NV12 without automatic RGB conversion when negotiated.
- **`uvc::listModes` / `rankModes`**: pick 1080p120 NV12 before MJPEG when scoring.
- On Windows, map devices by **symbolic link / device path**, not only by OpenCV index.

For application wiring, prefer `uvc::Capture` over raw `cv::VideoCapture` when capture FPS ≥ 100 at 1080p.

## Troubleshooting

| Symptom | Likely cause | Action |
|--------|----------------|--------|
| 60 FPS instead of 120 | Mode missing in descriptor or USB bandwidth | `uvc_probe --list-modes`; try another port / cable |
| High latency, FPS looks fine | Consumer slower than producer, or MJPEG decode | Ensure latest-frame-only; prefer NV12 |
| OpenCV index mismatch | MSMF vs DSHOW indices differ | Use `resolveOpenCvIndex()` with device path |