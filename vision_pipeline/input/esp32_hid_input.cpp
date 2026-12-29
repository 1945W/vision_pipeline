#include "esp32_hid_input.h"
#include "runtime/input_state.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cctype>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <iterator>
#include <mutex>
#include <thread>
#include <utility>
#include <vector>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <setupapi.h>
#endif

namespace
{
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;

class NativeSerial final : public Esp32SerialTransport
{
public:
    ~NativeSerial() override { close(); }
    bool open(const std::string& port, unsigned int baudRate) override
    {
#ifdef _WIN32
        std::string selected = port;
        if (port == "Auto" || port == "AUTO")
        {
            const auto ports = bridgeCandidates();
            if (ports.empty())
                return false;
            selected = ports[nextCandidate_++ % ports.size()];
        }
        if (selected.empty())
            return false;
        const std::string path = "\\\\.\\" + selected;
        handle_ = CreateFileA(path.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr,
            OPEN_EXISTING, 0, nullptr);
        if (handle_ == INVALID_HANDLE_VALUE)
            return false;
        DCB dcb{};
        dcb.DCBlength = sizeof(dcb);
        COMMTIMEOUTS timeouts{};
        timeouts.ReadIntervalTimeout = MAXDWORD;
        timeouts.WriteTotalTimeoutConstant = 25;
        if (!GetCommState(handle_, &dcb))
        {
            close();
            return false;
        }
        dcb.BaudRate = baudRate;
        dcb.ByteSize = 8;
        dcb.Parity = NOPARITY;
        dcb.StopBits = ONESTOPBIT;
        dcb.fBinary = TRUE;
        dcb.fParity = FALSE;
        dcb.fOutxCtsFlow = FALSE;
        dcb.fOutxDsrFlow = FALSE;
        dcb.fDtrControl = DTR_CONTROL_DISABLE;
        dcb.fDsrSensitivity = FALSE;
        dcb.fOutX = FALSE;
        dcb.fInX = FALSE;
        dcb.fRtsControl = RTS_CONTROL_DISABLE;
        if (!SetCommState(handle_, &dcb) || !SetCommTimeouts(handle_, &timeouts))
        {
            close();
            return false;
        }
        PurgeComm(handle_, PURGE_RXCLEAR | PURGE_TXCLEAR);
        return true;
#else
        (void)port;
        (void)baudRate;
        return false;
#endif
    }
    int read(std::uint8_t* data, std::size_t capacity) override
    {
#ifdef _WIN32
        DWORD count = 0;
        return ReadFile(handle_, data, static_cast<DWORD>(capacity), &count, nullptr)
            ? static_cast<int>(count) : -1;
#else
        (void)data;
        (void)capacity;
        return -1;
#endif
    }
    bool write(const std::uint8_t* data, std::size_t size) override
    {
#ifdef _WIN32
        DWORD count = 0;
        return WriteFile(handle_, data, static_cast<DWORD>(size), &count, nullptr) && count == size;
#else
        (void)data;
        (void)size;
        return false;
#endif
    }
    void close() override
    {
#ifdef _WIN32
        if (handle_ != INVALID_HANDLE_VALUE)
            CloseHandle(handle_);
        handle_ = INVALID_HANDLE_VALUE;
#endif
    }
private:
#ifdef _WIN32
    static std::vector<std::string> bridgeCandidates()
    {
        // Ports class; hardware IDs restrict probing to native Espressif USB devices.
        const GUID portsClass = {0x4d36e978, 0xe325, 0x11ce, {0xbf, 0xc1, 0x08, 0x00, 0x2b, 0xe1, 0x03, 0x18}};
        HDEVINFO devices = SetupDiGetClassDevsA(&portsClass, nullptr, nullptr, DIGCF_PRESENT);
        std::vector<std::string> ports;
        if (devices == INVALID_HANDLE_VALUE)
            return ports;
        for (DWORD i = 0;; ++i)
        {
            SP_DEVINFO_DATA info{};
            info.cbSize = sizeof(info);
            if (!SetupDiEnumDeviceInfo(devices, i, &info))
                break;
            std::array<char, 4096> ids{};
            DWORD type = 0;
            if (!SetupDiGetDeviceRegistryPropertyA(devices, &info, SPDRP_HARDWAREID, &type,
                reinterpret_cast<PBYTE>(ids.data()), static_cast<DWORD>(ids.size() - 2), nullptr))
                continue;
            bool candidate = false;
            for (const char* id = ids.data(); *id; id += std::char_traits<char>::length(id) + 1)
            {
                std::string value(id);
                std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
                    return static_cast<char>(std::toupper(c));
                });
                if (value.find("VID_303A&PID_0002") != std::string::npos ||
                    value.find("VID_303A&PID_1001") != std::string::npos)
                    candidate = true;
            }
            if (!candidate)
                continue;
            HKEY key = SetupDiOpenDevRegKey(devices, &info, DICS_FLAG_GLOBAL, 0, DIREG_DEV, KEY_READ);
            if (key == INVALID_HANDLE_VALUE)
                continue;
            std::array<char, 256> name{};
            DWORD size = static_cast<DWORD>(name.size() - 1);
            if (RegQueryValueExA(key, "PortName", nullptr, &type,
                reinterpret_cast<BYTE*>(name.data()), &size) == ERROR_SUCCESS && type == REG_SZ)
                ports.emplace_back(name.data());
            RegCloseKey(key);
        }
        SetupDiDestroyDeviceInfoList(devices);
        std::sort(ports.begin(), ports.end());
        return ports;
    }
    HANDLE handle_ = INVALID_HANDLE_VALUE;
    std::size_t nextCandidate_ = 0;
#endif
};

std::uint8_t checksum(const std::uint8_t* bytes, std::size_t count)
{
    std::uint8_t sum = 0;
    for (std::size_t i = 0; i < count; ++i)
        sum ^= bytes[i];
    return sum;
}

int bound(int value, int lo, int hi) { return std::max(lo, std::min(value, hi)); }
}

struct Esp32HidInput::Impl
{
    struct Command
    {
        int dx = 0, dy = 0;
        bool down = false, release = false;
        Clock::time_point dispatchEnqueuedAt = Clock::now();
        double captureToControlMs = 0.0;
        bool heartbeat = false;
        bool correction = false;
    };
    explicit Impl(const Esp32Settings& initial, std::unique_ptr<Esp32SerialTransport> serial)
        : settings(initial), transport(std::move(serial)), worker(&Impl::run, this) {}
    ~Impl() { stop(); }

    void stop()
    {
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (!stopping)
            {
                stopping = true;
                down = false;
                state.droppedCommands += commands.size();
                g_esp32QueueDropped.fetch_add(commands.size());
                commands.clear();
                commands.push_back({0, 0, false, true});
            }
        }
        wake.notify_one();
        if (worker.joinable())
            worker.join();
    }

    bool enqueue(int dx, int dy, bool button, bool release, double sampleCaptureToControlMs = 0.0,
        Clock::time_point dispatchEnqueuedAt = Clock::now())
    {
        std::lock_guard<std::mutex> lock(mutex);
        if (stopping || !state.connected)
            return false;
        if (release)
        {
            state.droppedCommands += commands.size();
            g_esp32QueueDropped.fetch_add(commands.size());
            commands.clear();
        }
        else if (commands.size() >= 128)
        {
            ++state.droppedCommands;
            ++g_esp32QueueDropped;
            return false;
        }
        down = button;
        commands.push_back({dx, dy, button, release, dispatchEnqueuedAt, sampleCaptureToControlMs});
        wake.notify_one();
        return true;
    }

    std::array<std::uint8_t, 16> encode(const Command& command, const Esp32Settings& s)
    {
        std::array<std::uint8_t, 16> frame{};
        frame[0] = 0xaa; frame[1] = 0x55;
        int commandDx = command.dx;
        int commandDy = command.dy;
        if (command.release)
        {
            resetPrecompensation();
        }
        else if (command.heartbeat)
        {
            if (lastPrecompensatedAt != Clock::time_point{} &&
                std::chrono::duration<double>(command.dispatchEnqueuedAt - lastPrecompensatedAt).count() > 0.140)
                resetPrecompensation();
        }
        else if (!command.correction)
        {
            // Button and handshake frames do not represent a new stick target.
        }
        else if (s.smartControlMode && s.smartEsp32InverseEnabled && !s.mouseMode)
        {
            const auto previousCommandAt = lastPrecompensatedAt;
            const double intervalSec = previousCommandAt == Clock::time_point{}
                ? 0.001
                : std::max(0.0, std::chrono::duration<double>(
                    command.dispatchEnqueuedAt - previousCommandAt).count());
            if (previousCommandAt != Clock::time_point{} && intervalSec > 0.140)
            {
                emaShadowX = 0.0;
                emaShadowY = 0.0;
            }
            const auto corrected = precompensateGamepadStick(command.dx, command.dy, s, intervalSec);
            commandDx = corrected.first;
            commandDy = corrected.second;
            lastPrecompensatedAt = command.dispatchEnqueuedAt;
        }
        else
        {
            resetPrecompensation();
        }
        const auto dx = static_cast<std::uint16_t>(static_cast<std::int16_t>(bound(commandDx, -32767, 32767)));
        const auto dy = static_cast<std::uint16_t>(static_cast<std::int16_t>(bound(commandDy, -32767, 32767)));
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

    void resetPrecompensation()
    {
        emaShadowX = 0.0;
        emaShadowY = 0.0;
        lastPrecompensatedAt = {};
    }

    std::pair<int, int> precompensateGamepadStick(int desiredDeltaX, int desiredDeltaY,
        const Esp32Settings& s, double controlIntervalSec)
    {
        const double maxStep = static_cast<double>(bound(s.maxStepClamp, 10, 127));
        const double alpha = std::max(0.05, std::min(1.0, 1.0 - s.emaSmoothing / 100.0));
        const double ticks = std::max(1.0, std::round(std::max(0.0, controlIntervalSec) * 1000.0));
        const double decay = std::pow(1.0 - alpha, ticks);
        const double boost = static_cast<double>(bound(s.minOutputBoost, 0, 32));
        const double gain = std::max(0.10, s.stickGain / 100.0);
        const int curve = bound(s.responseCurve, 0, 2);

        const auto compensateAxis = [&](int desired, double& shadow) {
            // Each serial correction is consumed as a one-tick impulse by the firmware.
            const double unclampedInput = (desired - decay * shadow) / alpha;
            const double input = std::max(-maxStep, std::min(maxStep, unclampedInput));
            shadow = std::max(-maxStep, std::min(maxStep, static_cast<double>(desired)));

            double magnitude = std::fabs(input);
            if (magnitude == 0.0)
                return 0;
            if (boost > 0.0)
            {
                if (magnitude < 0.5 * boost)
                    return 0;
                if (magnitude < boost)
                    magnitude = boost;
            }

            const double w = std::max(0.0, std::min(1.0, magnitude / 127.0));
            double inverseMagnitude = w;
            if (curve == 1)
                inverseMagnitude = w * w;
            else if (curve == 2)
            {
                const double regularized = std::max(0.015, std::min(0.985, w));
                inverseMagnitude = 0.5 - std::sin(std::asin(1.0 - 2.0 * regularized) / 3.0);
            }
            const double signedDelta = std::copysign(127.0 * inverseMagnitude / gain, input);
            const long rounded = std::lround(signedDelta);
            return static_cast<int>(std::max(-32767L, std::min(32767L, rounded)));
        };

        return {compensateAxis(desiredDeltaX, emaShadowX),
            compensateAxis(desiredDeltaY, emaShadowY)};
    }

    bool parse(const std::uint8_t* data, std::size_t size)
    {
        bool acknowledged = false;
        received.insert(received.end(), data, data + size);
        while (received.size() >= 2)
        {
            if (received[0] != 0xaa || received[1] != 0x56)
            {
                received.erase(received.begin());
                continue;
            }

            if (received.size() < 12)
                break;
            if (checksum(received.data(), 11) != received[11])
            {
                std::lock_guard<std::mutex> lock(mutex);
                ++state.crcErrors;
                received.erase(received.begin());
                continue;
            }
            const auto now = Clock::now();
            std::lock_guard<std::mutex> lock(mutex);
            const auto ack = received[10];
            const auto match = std::find_if(outstanding.begin(), outstanding.end(),
                [ack](const Pending& pending) { return pending.seq == ack; });
            if (match == outstanding.end())
            {
                received.erase(received.begin(), received.begin() + 12);
                continue;
            }
            state.droppedFrames += static_cast<std::uint64_t>(std::distance(outstanding.begin(), match));
            state.rttMs = std::chrono::duration<double, std::milli>(now - match->sent).count();
            outstanding.erase(outstanding.begin(), std::next(match));
            acknowledged = true;
            state.status = received[2]; state.buttonsMask = received[3];
            state.physRx = static_cast<std::int8_t>(received[4]);
            state.physRy = static_cast<std::int8_t>(received[5]);
            state.outRx = static_cast<std::int8_t>(received[6]);
            state.outRy = static_cast<std::int8_t>(received[7]);
            state.loopUs = static_cast<std::uint16_t>(received[8] | (received[9] << 8));
            state.ackSeq = ack;
            lastTelemetry = now;
            received.erase(received.begin(), received.begin() + 12);
        }
        return acknowledged;
    }

    bool writeFrame(const std::uint8_t* data, std::size_t size, double* writeDurationMs = nullptr)
    {
        const auto started = Clock::now();
        const bool succeeded = transport->write(data, size);
        const double elapsed = std::chrono::duration<double, std::milli>(
            Clock::now() - started).count();
        if (writeDurationMs)
            *writeDurationMs = elapsed;
        std::lock_guard<std::mutex> lock(mutex);
        state.lastWriteMs = elapsed;
        if (!succeeded)
        {
            ++state.writeFailures;
            state.lastError = "ESP32 serial write failed";
        }
        else
            state.lastError.clear();
        return succeeded;
    }

    void reportDispatchCompletion(Clock::time_point dispatchEnqueuedAt,
        double sampleCaptureToControlMs, double writeDurationMs)
    {
        WriteCompletionCallback callback;
        {
            std::lock_guard<std::mutex> lock(mutex);
            callback = writeCompletionCallback;
        }
        if (callback)
            callback(sampleCaptureToControlMs,
                std::chrono::duration<double, std::milli>(Clock::now() - dispatchEnqueuedAt).count(),
                writeDurationMs);
    }

    void disconnect()
    {
        transport->close();
        resetPrecompensation();
        std::lock_guard<std::mutex> lock(mutex);
        state.connected = false;
        state.status = 0;
        state.buttonsMask = 0;
        down = false;
        state.droppedCommands += commands.size();
        g_esp32QueueDropped.fetch_add(commands.size());
        commands.clear();
        received.clear();
        outstanding.clear();
        lastTelemetry = {};
    }

    void run()
    {
        auto nextConnect = Clock::now();
        auto nextHeartbeat = Clock::now();
        bool tried = false;
        bool serialOpen = false;
        auto openedAt = Clock::now();
        while (true)
        {
            Esp32Settings current;
            bool connected, shouldStop, forceReconnect;
            std::uint64_t currentSettingsGeneration;
            {
                std::lock_guard<std::mutex> lock(mutex);
                current = settings;
                currentSettingsGeneration = settingsGeneration;
                connected = state.connected;
                shouldStop = stopping;
                forceReconnect = reconnectRequested;
                reconnectRequested = false;
            }
            if (currentSettingsGeneration != appliedSettingsGeneration)
            {
                resetPrecompensation();
                appliedSettingsGeneration = currentSettingsGeneration;
            }
            if (forceReconnect && serialOpen)
            {
                if (connected)
                {
                    const auto release = encode({0, 0, false, true}, current);
                    writeFrame(release.data(), release.size());
                }
                disconnect();
                serialOpen = false;
                connected = false;
                tried = false;
                nextConnect = Clock::now();
            }
            else if (forceReconnect)
            {
                tried = false;
                nextConnect = Clock::now();
            }
            if (shouldStop && (!serialOpen || !connected))
                break;
            if (!serialOpen && (forceReconnect || !tried || current.autoReconnect) && Clock::now() >= nextConnect)
            {
                tried = true;
                nextConnect = Clock::now() + 1s;
                if (transport->open(current.port, current.baudRate))
                {
                    serialOpen = true;
                    openedAt = Clock::now();
                    nextHeartbeat = openedAt;
                    std::lock_guard<std::mutex> lock(mutex);
                    if (hasConnectedBefore)
                        ++state.reconnectCount;
                }
                else
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    state.lastError = "ESP32 serial open failed";
                }
            }
            if (serialOpen)
            {
                Command command{};
                bool send = false;
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    if (!commands.empty())
                    {
                        command = commands.front();
                        commands.pop_front();
                        send = true;
                    }
                    else if (!stopping && Clock::now() >= nextHeartbeat)
                    {
                        command = {0, 0, down, false, Clock::now()};
                        command.heartbeat = true;
                        send = true;
                    }
                    shouldStop = stopping && !send;
                }
                if (shouldStop)
                    break;
                if (send)
                {
                    if (!connected)
                    {
                        command = {0, 0, false, false};
                        current.rapidFire = false;
                        current.mouseMode = false;
                    }
                    const auto frame = encode(command, current);
                    double writeDurationMs = 0.0;
                    if (!writeFrame(frame.data(), frame.size(), &writeDurationMs))
                    {
                        disconnect();
                        serialOpen = false;
                        nextConnect = Clock::now() + 1s;
                        continue;
                    }
                    if (command.dx != 0 || command.dy != 0)
                        reportDispatchCompletion(command.dispatchEnqueuedAt,
                            command.captureToControlMs, writeDurationMs);
                    if (frame[6] & 2)
                    {
                        const auto reused = std::find_if(outstanding.begin(), outstanding.end(),
                            [&](const Pending& pending) { return pending.seq == frame[14]; });
                        if (reused != outstanding.end())
                        {
                            const auto lost = static_cast<std::uint64_t>(std::distance(outstanding.begin(), reused)) + 1;
                            outstanding.erase(outstanding.begin(), std::next(reused));
                            std::lock_guard<std::mutex> lock(mutex);
                            state.droppedFrames += lost;
                        }
                        if (outstanding.size() == 255)
                        {
                            outstanding.pop_front();
                            std::lock_guard<std::mutex> lock(mutex);
                            ++state.droppedFrames;
                        }
                        outstanding.push_back({frame[14], Clock::now()});
                    }
                    nextHeartbeat = Clock::now() + 50ms;
                }
                std::array<std::uint8_t, 128> buffer{};
                const int count = transport->read(buffer.data(), buffer.size());
                if (count < 0 || static_cast<std::size_t>(count) > buffer.size())
                {
                    {
                        std::lock_guard<std::mutex> lock(mutex);
                        state.lastError = "ESP32 serial read failed";
                    }
                    disconnect();
                    serialOpen = false;
                    nextConnect = Clock::now() + 1s;
                    continue;
                }
                if (count && parse(buffer.data(), static_cast<std::size_t>(count)) && !connected)
                {
                    // Confirm the protocol before sending a release or accepting input.
                    const auto release = encode({0, 0, false, true}, current);
                    if (!writeFrame(release.data(), release.size()))
                    {
                        disconnect();
                        serialOpen = false;
                        nextConnect = Clock::now() + 1s;
                        continue;
                    }
                    std::lock_guard<std::mutex> lock(mutex);
                    state.connected = true;
                    hasConnectedBefore = true;
                    connected = true;
                }
                Clock::time_point last;
                {
                    std::lock_guard<std::mutex> lock(mutex);
                    last = lastTelemetry;
                }
                if (Clock::now() - (last == Clock::time_point{} ? openedAt : last) > 500ms)
                {
                    {
                        std::lock_guard<std::mutex> lock(mutex);
                        state.lastError = "ESP32 telemetry timed out";
                    }
                    if (connected)
                    {
                        const auto release = encode({0, 0, false, true}, current);
                        transport->write(release.data(), release.size());
                    }
                    disconnect();
                    serialOpen = false;
                    nextConnect = Clock::now() + 1s;
                }
            }
            std::unique_lock<std::mutex> lock(mutex);
            wake.wait_for(lock, 5ms, [this] { return stopping || reconnectRequested || !commands.empty(); });
        }
        disconnect();
    }

    mutable std::mutex mutex;
    std::condition_variable wake;
    Esp32Settings settings;
    Esp32Telemetry state;
    std::unique_ptr<Esp32SerialTransport> transport;
    std::deque<Command> commands;
    std::vector<std::uint8_t> received;
    struct Pending { std::uint8_t seq; Clock::time_point sent; };
    std::deque<Pending> outstanding;
    Clock::time_point lastTelemetry{};
    std::uint8_t sequence = 0;
    bool down = false, stopping = false, reconnectRequested = false, hasConnectedBefore = false;
    std::uint64_t settingsGeneration = 0;
    std::uint64_t appliedSettingsGeneration = 0;
    double emaShadowX = 0.0, emaShadowY = 0.0;
    Clock::time_point lastPrecompensatedAt{};
    WriteCompletionCallback writeCompletionCallback;
    std::thread worker;
};

Esp32HidInput::Esp32HidInput(const Esp32Settings& settings)
    : Esp32HidInput(settings, std::make_unique<NativeSerial>()) {}
Esp32HidInput::Esp32HidInput(const Esp32Settings& settings, std::unique_ptr<Esp32SerialTransport> transport)
    : impl_(std::make_unique<Impl>(settings, std::move(transport))) {}
Esp32HidInput::~Esp32HidInput() = default;
bool Esp32HidInput::isOpen() const { return telemetry().connected; }
void Esp32HidInput::setWriteCompletionCallback(WriteCompletionCallback callback)
{
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->writeCompletionCallback = std::move(callback);
}
MouseDeviceStatus Esp32HidInput::status() const
{
    const auto value = telemetry();
    return { value.connected, value.reconnectCount, value.writeFailures, value.lastWriteMs,
        value.queueDepth, value.droppedCommands, value.lastError };
}
bool Esp32HidInput::move(int dx, int dy)
{
    return move(dx, dy, 0.0, Clock::now());
}
bool Esp32HidInput::move(int dx, int dy, double captureToControlMs)
{
    return move(dx, dy, captureToControlMs, Clock::now());
}
bool Esp32HidInput::move(int dx, int dy, double captureToControlMs,
    std::chrono::steady_clock::time_point dispatchEnqueuedAt)
{
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (impl_->stopping || !impl_->state.connected)
        return false;
    if (impl_->commands.size() >= 128)
    {
        ++impl_->state.droppedCommands;
        ++g_esp32QueueDropped;
        return false;
    }
    impl_->commands.push_back({dx, dy, impl_->down, false, dispatchEnqueuedAt,
        std::max(0.0, captureToControlMs), false, true});
    impl_->wake.notify_one();
    return true;
}
bool Esp32HidInput::leftDown() { return impl_->enqueue(0, 0, true, false); }
bool Esp32HidInput::leftUp() { return impl_->enqueue(0, 0, false, true); }
bool Esp32HidInput::trackingingActive() const
{
    std::lock_guard<std::mutex> lock(impl_->mutex);
    const int button = impl_->settings.activationButton;
    return impl_->state.connected && button >= 1 && button <= 8 &&
        (impl_->state.status & 7) == 3 && Clock::now() - impl_->lastTelemetry < 300ms &&
        (impl_->state.buttonsMask & (1u << (button - 1))) != 0;
}
void Esp32HidInput::updateSettings(const Esp32Settings& settings)
{
    std::lock_guard<std::mutex> lock(impl_->mutex);
    if (settings.port != impl_->settings.port || settings.baudRate != impl_->settings.baudRate)
        impl_->reconnectRequested = true;
    impl_->settings = settings;
    ++impl_->settingsGeneration;
    impl_->wake.notify_one();
}
Esp32Telemetry Esp32HidInput::telemetry() const
{
    std::lock_guard<std::mutex> lock(impl_->mutex);
    auto snapshot = impl_->state;
    snapshot.queueDepth = impl_->commands.size();
    return snapshot;
}
void Esp32HidInput::reconnect()
{
    std::lock_guard<std::mutex> lock(impl_->mutex);
    impl_->reconnectRequested = true;
    impl_->wake.notify_one();
}
void Esp32HidInput::stop() { impl_->stop(); }
