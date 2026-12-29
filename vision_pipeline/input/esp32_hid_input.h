#pragma once

#include "MouseInput.h"

#include <cstddef>
#include <cstdint>
#include <atomic>
#include <memory>
#include <string>

struct Esp32Settings
{
    std::string port = "Auto";
    unsigned int baudRate = 921600;
    bool mouseMode = false;
    int stickDeadzone = 4;
    int stickGain = 100;
    int emaSmoothing = 25;
    int responseCurve = 0;
    int minOutputBoost = 0;
    int maxStepClamp = 127;
    bool rapidFire = false;
    int burstMs = 40;
    int activationButton = 1;
    bool autoReconnect = true;
    bool smartControlMode = false;
    bool smartEsp32InverseEnabled = true;
};

struct Esp32Telemetry
{
    bool connected = false;
    std::uint8_t status = 0;
    std::uint8_t buttonsMask = 0;
    std::int8_t physRx = 0, physRy = 0, outRx = 0, outRy = 0;
    std::uint16_t loopUs = 0;
    std::uint8_t ackSeq = 0;
    double rttMs = 0;
    std::uint64_t crcErrors = 0;
    std::uint64_t droppedFrames = 0;
    std::uint64_t reconnectCount = 0;
    std::uint64_t writeFailures = 0;
    std::uint64_t droppedCommands = 0;
    std::size_t queueDepth = 0;
    double lastWriteMs = 0.0;
    std::string lastError;
};

// All transport operations are called by the worker and must have bounded duration.
class Esp32SerialTransport
{
public:
    virtual ~Esp32SerialTransport() = default;
    virtual bool open(const std::string& port, unsigned int baudRate) = 0;
    virtual int read(std::uint8_t* data, std::size_t capacity) = 0;
    virtual bool write(const std::uint8_t* data, std::size_t size) = 0;
    virtual void close() = 0;
};

class Esp32HidInput final : public IMouseInput
{
public:
    explicit Esp32HidInput(const Esp32Settings& settings);
    Esp32HidInput(const Esp32Settings& settings, std::unique_ptr<Esp32SerialTransport> transport);
    ~Esp32HidInput() override;

    const char* name() const override { return "ESP32-S3"; }
    bool isOpen() const override;
    MouseDeviceStatus status() const override;
    bool hasAsynchronousWrites() const override { return true; }
    void setWriteCompletionCallback(WriteCompletionCallback callback) override;
    bool move(int dx, int dy) override;
    bool move(int dx, int dy, double captureToControlMs) override;
    bool move(int dx, int dy, double captureToControlMs,
        std::chrono::steady_clock::time_point dispatchEnqueuedAt) override;
    bool leftDown() override;
    bool leftUp() override;
    bool hasPhysicalButtonState() const override { return false; }
    bool trackingingActive() const override;
    void updateSettings(const Esp32Settings& settings);
    Esp32Telemetry telemetry() const;
    void reconnect();
    void stop();

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
