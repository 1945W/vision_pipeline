#ifndef MOUSE_INPUT_H
#define MOUSE_INPUT_H

#include <memory>
#include <optional>
#include <cstddef>
#include <cstdint>
#include <chrono>
#include <functional>
#include <string>

class Arduino;
class Config;
class GhubMouse;
class KmboxAConnection;
class KmboxNetConnection;
class MakcuConnection;
class RP2350;
class RzctlMouse;
class Teensy41RawHid;

enum class MouseInputMethod
{
    Win32,
    GHub,
    Razer,
    Arduino,
    RP2350,
    Teensy41,
    Teensy41Hid,
    KmboxNet,
    KmboxA,
    Makcu,
    Esp32
};

std::optional<MouseInputMethod> ParseMouseInputMethod(const std::string& method);
std::string MouseInputMethodName(MouseInputMethod method);

struct MouseDeviceStatus
{
    bool connected = false;
    std::uint64_t reconnectCount = 0;
    std::uint64_t writeFailures = 0;
    double lastWriteMs = 0.0;
    std::size_t queueDepth = 0;
    std::uint64_t droppedCommands = 0;
    std::string lastError;
};

class IMouseInput
{
public:
    using WriteCompletionCallback = std::function<void(double, double, double)>;
    virtual ~IMouseInput() = default;

    virtual const char* name() const = 0;
    virtual bool isOpen() const = 0;
    virtual MouseDeviceStatus status() const { return { isOpen() }; }
    virtual bool hasAsynchronousWrites() const { return false; }
    virtual void setWriteCompletionCallback(WriteCompletionCallback callback) { (void)callback; }
    virtual bool move(int dx, int dy) = 0;
    virtual bool move(int dx, int dy, double captureToControlMs)
    {
        (void)captureToControlMs;
        return move(dx, dy);
    }
    virtual bool move(int dx, int dy, double captureToControlMs,
        std::chrono::steady_clock::time_point dispatchEnqueuedAt)
    {
        (void)dispatchEnqueuedAt;
        return move(dx, dy, captureToControlMs);
    }
    virtual bool leftDown() = 0;
    virtual bool leftUp() = 0;
    virtual bool hasPhysicalButtonState() const { return false; }
    virtual bool keyPressed(const std::string& keyName) { (void)keyName; return false; }
    virtual bool trackingingActive() const { return false; }
    virtual bool TriggeringActive() const { return false; }
    virtual bool zoomingActive() const { return false; }

    virtual Arduino* arduino() { return nullptr; }
    virtual RP2350* rp2350() { return nullptr; }
    virtual GhubMouse* ghub() { return nullptr; }
    virtual RzctlMouse* razer() { return nullptr; }
    virtual KmboxNetConnection* kmboxNet() { return nullptr; }
    virtual KmboxAConnection* kmboxA() { return nullptr; }
    virtual MakcuConnection* makcu() { return nullptr; }
    virtual Teensy41RawHid* teensy41RawHid() { return nullptr; }
};

std::unique_ptr<IMouseInput> CreateMouseInputDevice(const Config& config);

#endif // MOUSE_INPUT_H
