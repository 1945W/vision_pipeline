#include "esp32_hid_input.h"
#include "runtime/input_state.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <iostream>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <thread>
#include <vector>

namespace
{
using namespace std::chrono_literals;
using Frame = std::array<std::uint8_t, 16>;
std::array<std::uint8_t, 12> telemetry(std::uint8_t ack);

void require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

struct FakeState
{
    std::mutex mutex;
    std::condition_variable cv;
    std::vector<Frame> writes;
    std::vector<std::chrono::steady_clock::time_point> writeTimes;
    std::deque<std::uint8_t> incoming;
    int opens = 0;
    bool failWrite = false;
    bool blockWrites = false;
    bool writeBlocked = false;
    bool releaseWrites = false;
    bool autoAck = true;
};

class FakeSerial final : public Esp32SerialTransport
{
public:
    explicit FakeSerial(std::shared_ptr<FakeState> state) : state_(std::move(state)) {}
    bool open(const std::string&, unsigned int) override
    {
        std::unique_lock<std::mutex> lock(state_->mutex);
        ++state_->opens;
        state_->cv.notify_all();
        return true;
    }
    int read(std::uint8_t* data, std::size_t capacity) override
    {
        std::lock_guard<std::mutex> lock(state_->mutex);
        const auto count = std::min(capacity, state_->incoming.size());
        for (std::size_t i = 0; i < count; ++i)
        {
            data[i] = state_->incoming.front();
            state_->incoming.pop_front();
        }
        return static_cast<int>(count);
    }
    bool write(const std::uint8_t* data, std::size_t size) override
    {
        std::unique_lock<std::mutex> lock(state_->mutex);
        if (state_->blockWrites)
        {
            state_->writeBlocked = true;
            state_->cv.notify_all();
        }
        state_->cv.wait(lock, [&] { return !state_->blockWrites || state_->releaseWrites; });
        if (state_->failWrite)
        {
            state_->failWrite = false;
            return false;
        }
        require(size == 16, "incorrect frame size");
        Frame frame{};
        std::copy(data, data + size, frame.begin());
        state_->writes.push_back(frame);
        state_->writeTimes.push_back(std::chrono::steady_clock::now());
        if (state_->autoAck && (frame[6] & 2))
        {
            auto reply = telemetry(frame[14]);
            reply[3] = 0;
            reply[11] = 0;
            for (int i = 0; i < 11; ++i) reply[11] ^= reply[i];
            state_->incoming.insert(state_->incoming.end(), reply.begin(), reply.end());
        }
        state_->cv.notify_all();
        return true;
    }
    void close() override {}
private:
    std::shared_ptr<FakeState> state_;
};

template <typename Predicate>
void eventually(Predicate predicate, const char* message)
{
    const auto deadline = std::chrono::steady_clock::now() + 3s;
    while (!predicate())
    {
        if (std::chrono::steady_clock::now() >= deadline) throw std::runtime_error(message);
        std::this_thread::sleep_for(2ms);
    }
}

Frame findFrame(const std::shared_ptr<FakeState>& state, std::uint8_t lo, std::uint8_t hi)
{
    std::lock_guard<std::mutex> lock(state->mutex);
    for (const auto& frame : state->writes)
        if (frame[2] == lo && frame[3] == hi) return frame;
    return {};
}

std::chrono::steady_clock::time_point writeTimeForSequence(
    const std::shared_ptr<FakeState>& state, std::uint8_t sequence)
{
    std::lock_guard<std::mutex> lock(state->mutex);
    for (std::size_t i = 0; i < state->writes.size(); ++i)
        if (state->writes[i][14] == sequence)
            return state->writeTimes[i];
    return {};
}

std::int16_t frameAxis(const Frame& frame, std::size_t offset)
{
    const auto value = static_cast<std::uint16_t>(frame[offset] |
        (static_cast<std::uint16_t>(frame[offset + 1]) << 8));
    return static_cast<std::int16_t>(value);
}

Frame sendMoveAndGetAck(Esp32HidInput& input, const std::shared_ptr<FakeState>& fake,
    int dx, int dy, std::chrono::steady_clock::time_point dispatchAt)
{
    const auto previousAck = input.telemetry().ackSeq;
    require(input.move(dx, dy, 0.0, dispatchAt), "smart move rejected");
    eventually([&] { return input.telemetry().ackSeq != previousAck; }, "smart move was not acknowledged");
    const auto ack = input.telemetry().ackSeq;
    std::lock_guard<std::mutex> lock(fake->mutex);
    for (auto it = fake->writes.rbegin(); it != fake->writes.rend(); ++it)
        if (it->at(14) == ack && (it->at(6) & 2) != 0)
            return *it;
    throw std::runtime_error("acknowledged smart frame not found");
}

double firmwareTarget(int delta, const Esp32Settings& settings)
{
    const auto boundValue = [](int value, int lo, int hi) { return std::max(lo, std::min(value, hi)); };
    double value = std::clamp(delta * (boundValue(settings.stickGain, 10, 250) / 100.0), -127.0, 127.0);
    const double magnitude = std::abs(value) / 127.0;
    const int curve = boundValue(settings.responseCurve, 0, 2);
    if (curve == 1)
        value = std::copysign(std::sqrt(magnitude) * 127.0, value);
    else if (curve == 2)
    {
        const double shaped = magnitude * magnitude * (3.0 - 2.0 * magnitude);
        value = std::copysign(shaped * 127.0, value);
    }
    const int minBoost = boundValue(settings.minOutputBoost, 0, 32);
    if (minBoost > 0 && value != 0.0 && std::abs(value) < minBoost)
        value = std::copysign(static_cast<double>(minBoost), value);
    return std::clamp(value, -static_cast<double>(boundValue(settings.maxStepClamp, 10, 127)),
        static_cast<double>(boundValue(settings.maxStepClamp, 10, 127)));
}

double impulseFirmwareOutput(double target, double previous, const Esp32Settings& settings, int ticks)
{
    const int smoothing = std::max(0, std::min(settings.emaSmoothing, 90));
    const double alpha = std::clamp(1.0 - smoothing / 100.0, 0.05, 1.0);
    const double residual = std::pow(1.0 - alpha, ticks);
    return residual * previous + alpha * target;
}

std::array<std::uint8_t, 12> telemetry(std::uint8_t ack)
{
    std::array<std::uint8_t, 12> frame{0xaa, 0x56, 3, 0x81, 0x80, 127, 0xff, 42, 0x34, 0x12, ack, 0};
    for (int i = 0; i < 11; ++i) frame[11] ^= frame[i];
    return frame;
}

void append(const std::shared_ptr<FakeState>& state, const std::uint8_t* data, std::size_t size)
{
    std::lock_guard<std::mutex> lock(state->mutex);
    state->incoming.insert(state->incoming.end(), data, data + size);
}

void testProtocol()
{
    auto fake = std::make_shared<FakeState>();
    Esp32Settings settings;
    settings.port = "COM4";
    settings.mouseMode = true;
    settings.rapidFire = true;
    settings.stickDeadzone = 31;
    settings.stickGain = 5;
    settings.emaSmoothing = 100;
    settings.responseCurve = 3;
    settings.minOutputBoost = 33;
    settings.maxStepClamp = 5;
    settings.burstMs = 251;
    std::atomic<double> completedDispatchMs{0.0};
    Esp32HidInput input(settings, std::make_unique<FakeSerial>(fake));
    eventually([&] { return input.isOpen(); }, "connection timed out");
    input.setWriteCompletionCallback([&](double, double elapsedMs, double) { completedDispatchMs = elapsedMs; });
    {
        std::lock_guard<std::mutex> lock(fake->mutex);
        fake->autoAck = false;
    }
    require(!input.hasPhysicalButtonState(), "must preserve system mouse keys");
    require(input.move(100000, -100000), "move rejected");
    eventually([&] { return completedDispatchMs.load() > 0.0; }, "dispatch completion was not reported");
    Frame movement{};
    eventually([&] { movement = findFrame(fake, 0xff, 0x7f); return movement[0] == 0xaa; }, "move not transmitted");
    require(movement[4] == 1 && movement[5] == 0x80, "negative delta clamp or endianness");
    require(movement[6] == 14, "control flags");
    require(movement[7] == 30 && movement[8] == 10 && movement[9] == 90 &&
        movement[10] == 2 && movement[11] == 32 && movement[12] == 10 &&
        movement[13] == 250, "DSP bounds");
    std::uint8_t crc = 0;
    for (int i = 0; i < 15; ++i) crc ^= movement[i];
    require(crc == movement[15], "control checksum");
    require(input.leftDown(), "down rejected");
    eventually([&] {
        std::lock_guard<std::mutex> lock(fake->mutex);
        return std::any_of(fake->writes.begin(), fake->writes.end(),
            [&](const Frame& f) { return f[6] == 15 && f[14] == static_cast<std::uint8_t>(movement[14] + 1); });
    }, "down or rolling sequence missing");

    auto report = telemetry(movement[14]);
    auto bad = report;
    bad[11] ^= 1;
    const std::array<std::uint8_t, 3> noise{0x42, 0xaa, 0x42};
    append(fake, noise.data(), noise.size());
    append(fake, bad.data(), bad.size());
    append(fake, report.data(), 5);
    std::this_thread::sleep_for(20ms);
    require(!input.trackingingActive(), "partial/bad telemetry activated tracking");
    append(fake, report.data() + 5, report.size() - 5);
    eventually([&] { return input.trackingingActive(); }, "valid telemetry not parsed");
    const auto t = input.telemetry();
    require(t.crcErrors == 1 && t.status == 3 && t.buttonsMask == 0x81 &&
        t.physRx == -128 && t.physRy == 127 && t.outRx == -1 && t.outRy == 42 &&
        t.loopUs == 0x1234 && t.ackSeq == movement[14] && t.rttMs >= 0, "telemetry fields");
    settings.activationButton = 8;
    input.updateSettings(settings);
    require(input.trackingingActive(), "button mapping");
    settings.activationButton = 2;
    input.updateSettings(settings);
    require(!input.trackingingActive(), "unpressed button activated");
    settings.activationButton = 1;
    input.updateSettings(settings);
    eventually([&] { return !input.trackingingActive(); }, "stale telemetry stayed active");
    require(input.leftUp(), "release rejected");
    eventually([&] {
        std::lock_guard<std::mutex> lock(fake->mutex);
        return std::any_of(fake->writes.begin() + 1, fake->writes.end(), [](const Frame& f) {
            return f[2] == 0 && f[3] == 0 && f[4] == 0 && f[5] == 0 && f[6] == 0;
        });
    }, "release frame missing");
    input.stop();
    {
        std::lock_guard<std::mutex> lock(fake->mutex);
        const auto& last = fake->writes.back();
        require(last[2] == 0 && last[3] == 0 && last[4] == 0 && last[5] == 0 && last[6] == 0,
            "stop must end with release");
    }
}

void testReconnect()
{
    auto fake = std::make_shared<FakeState>();
    Esp32Settings settings;
    Esp32HidInput input(settings, std::make_unique<FakeSerial>(fake));
    eventually([&] { return input.isOpen(); }, "initial connect");
    require(input.leftDown(), "down rejected");
    eventually([&] {
        std::lock_guard<std::mutex> lock(fake->mutex);
        return std::any_of(fake->writes.begin(), fake->writes.end(), [](const Frame& f) { return (f[6] & 1) != 0; });
    }, "down missing");
    {
        std::lock_guard<std::mutex> lock(fake->mutex);
        fake->failWrite = true;
    }
    require(input.move(99, 0), "move rejected");
    eventually([&] { return !input.isOpen(); }, "write failure not detected");
    eventually([&] {
        std::lock_guard<std::mutex> lock(fake->mutex);
        return fake->opens >= 2 && input.isOpen();
    }, "automatic reconnect failed");
    {
        std::lock_guard<std::mutex> lock(fake->mutex);
        require(fake->writes.back()[6] == 0 || fake->writes.back()[6] == 2,
            "trigger replayed after reconnect");
    }
    input.stop();
}

void testAcknowledgementsAndStaleConnection()
{
    auto fake = std::make_shared<FakeState>();
    Esp32Settings settings;
    settings.autoReconnect = false;
    Esp32HidInput input(settings, std::make_unique<FakeSerial>(fake));
    eventually([&] { return input.isOpen(); }, "handshake failed");
    {
        std::lock_guard<std::mutex> lock(fake->mutex);
        fake->autoAck = false;
    }
    require(input.move(1234, 0), "first move rejected");
    eventually([&] { return findFrame(fake, 0xd2, 0x04)[0] == 0xaa; }, "first move missing");
    require(input.leftUp(), "release rejected");
    eventually([&] {
        std::lock_guard<std::mutex> lock(fake->mutex);
        return fake->writes.size() >= 4 && fake->writes.back()[6] == 0;
    }, "release not sent");
    require(input.move(2345, 0), "second move rejected");
    Frame second{};
    eventually([&] { second = findFrame(fake, 0x29, 0x09); return second[0] == 0xaa; }, "second move missing");
    const auto previous = input.telemetry();
    auto unsolicited = telemetry(static_cast<std::uint8_t>(second[14] + 100));
    append(fake, unsolicited.data(), unsolicited.size());
    std::this_thread::sleep_for(15ms);
    require(input.telemetry().ackSeq == previous.ackSeq && input.telemetry().buttonsMask == previous.buttonsMask,
        "unsolicited telemetry accepted");
    std::uint64_t skipped = 0;
    {
        std::lock_guard<std::mutex> lock(fake->mutex);
        bool first = false;
        for (const auto& frame : fake->writes)
        {
            if (frame[2] == 0xd2 && frame[3] == 0x04) first = true;
            if (frame[14] == second[14]) break;
            if (first && (frame[6] & 2)) ++skipped;
        }
    }
    auto reply = telemetry(second[14]);
    append(fake, reply.data(), reply.size());
    eventually([&] { return input.telemetry().ackSeq == second[14]; }, "ack not processed");
    require(input.telemetry().droppedFrames == skipped, "release sequence counted as dropped request");
    require(input.trackingingActive(), "fresh physical button missing");
    eventually([&] { return !input.isOpen(); }, "stale telemetry did not disconnect");
    require(!input.trackingingActive() && input.telemetry().status == 0, "stale state not cleared");
    {
        std::lock_guard<std::mutex> lock(fake->mutex);
        fake->autoAck = true;
    }
    input.reconnect();
    eventually([&] { return input.isOpen(); }, "manual reconnect failed");
    input.stop();
}

void testDeviceSwitchRelease()
{
    auto fake = std::make_shared<FakeState>();
    {
        Esp32Settings settings;
        Esp32HidInput input(settings, std::make_unique<FakeSerial>(fake));
        eventually([&] { return input.isOpen(); }, "connection timed out");
        require(input.leftDown(), "down rejected");
        eventually([&] {
            std::lock_guard<std::mutex> lock(fake->mutex);
            return std::any_of(fake->writes.begin(), fake->writes.end(),
                [](const Frame& frame) { return (frame[6] & 1) != 0; });
        }, "down missing");
    }
    std::lock_guard<std::mutex> lock(fake->mutex);
    const auto& last = fake->writes.back();
    require(last[2] == 0 && last[3] == 0 && last[4] == 0 && last[5] == 0 && last[6] == 0,
        "device destruction must release");
}

void testHandshake()
{
    auto fake = std::make_shared<FakeState>();
    fake->autoAck = false;
    Esp32Settings settings;
    settings.autoReconnect = false;
    Esp32HidInput input(settings, std::make_unique<FakeSerial>(fake));
    eventually([&] {
        std::lock_guard<std::mutex> lock(fake->mutex);
        return !fake->writes.empty();
    }, "probe missing");
    std::this_thread::sleep_for(600ms);
    require(!input.isOpen() && !input.move(1, 1), "unconfirmed port accepted");
    {
        std::lock_guard<std::mutex> lock(fake->mutex);
        require(std::all_of(fake->writes.begin(), fake->writes.end(),
            [](const Frame& frame) { return frame[6] == 2 && frame[2] == 0 && frame[3] == 0 &&
                frame[4] == 0 && frame[5] == 0; }), "unsafe handshake probe");
        fake->autoAck = true;
    }
    input.reconnect();
    eventually([&] { return input.isOpen(); }, "manual handshake retry failed");
    input.stop();
}

void testQueueDropTelemetry()
{
    auto fake = std::make_shared<FakeState>();
    Esp32Settings settings;
    Esp32HidInput input(settings, std::make_unique<FakeSerial>(fake));
    eventually([&] { return input.isOpen(); }, "connection timed out");
    {
        std::lock_guard<std::mutex> lock(fake->mutex);
        fake->blockWrites = true;
    }
    require(input.move(1, 0), "initial move rejected");
    eventually([&] {
        std::lock_guard<std::mutex> lock(fake->mutex);
        return fake->writeBlocked;
    }, "worker did not enter blocked write");
    const auto droppedBefore = g_esp32QueueDropped.load();
    for (int i = 0; i < 130; ++i)
        input.move(i + 2, 0);
    const auto status = input.status();
    require(status.queueDepth == 128 && status.droppedCommands == 2,
        "ESP32 command queue did not expose overflow drops and depth");
    require(g_esp32QueueDropped.load() == droppedBefore + 2,
        "shared ESP32 overflow counter did not match dropped commands");
    {
        std::lock_guard<std::mutex> lock(fake->mutex);
        fake->releaseWrites = true;
        fake->cv.notify_all();
    }
    input.stop();
}

void testSmartInverseCurveRoundTripAndLegacy()
{
    for (int curve = 0; curve <= 2; ++curve)
    {
        auto fake = std::make_shared<FakeState>();
        Esp32Settings settings;
        settings.smartControlMode = true;
        settings.smartEsp32InverseEnabled = true;
        settings.stickGain = 150;
        settings.emaSmoothing = 40;
        settings.responseCurve = curve;
        Esp32HidInput input(settings, std::make_unique<FakeSerial>(fake));
        eventually([&] { return input.isOpen(); }, "smart inverse connection timed out");

        const auto firstAt = std::chrono::steady_clock::now();
        const auto zeroFrame = sendMoveAndGetAck(input, fake, 0, 0, firstAt);
        require(frameAxis(zeroFrame, 2) == 0 && frameAxis(zeroFrame, 4) == 0,
            "zero desired stick output must not become a nonzero inverse S-curve command");
        const auto frame = sendMoveAndGetAck(input, fake, 30, -24, firstAt + 5ms);
        const double outputX = impulseFirmwareOutput(firmwareTarget(frameAxis(frame, 2), settings),
            0.0, settings, 5);
        const double outputY = impulseFirmwareOutput(firmwareTarget(frameAxis(frame, 4), settings),
            0.0, settings, 5);
        if (!(std::abs(outputX - 30.0) <= 1.0 && std::abs(outputY + 24.0) <= 1.0))
            throw std::runtime_error("smart inverse round-trip curve " + std::to_string(curve) +
                " produced " + std::to_string(outputX) + ", " + std::to_string(outputY));
        input.stop();
    }

    auto fake = std::make_shared<FakeState>();
    Esp32Settings legacy;
    legacy.smartControlMode = false;
    legacy.smartEsp32InverseEnabled = true;
    legacy.stickGain = 150;
    legacy.emaSmoothing = 40;
    legacy.responseCurve = 2;
    Esp32HidInput input(legacy, std::make_unique<FakeSerial>(fake));
    eventually([&] { return input.isOpen(); }, "legacy connection timed out");
    const auto frame = sendMoveAndGetAck(input, fake, 30, -24, std::chrono::steady_clock::now());
    require(frameAxis(frame, 2) == 30 && frameAxis(frame, 4) == -24,
        "smart-disabled ESP32 must preserve legacy movement bytes");

    legacy.smartControlMode = true;
    legacy.smartEsp32InverseEnabled = false;
    input.updateSettings(legacy);
    const auto disabledFrame = sendMoveAndGetAck(input, fake, 17, -9,
        std::chrono::steady_clock::now());
    require(frameAxis(disabledFrame, 2) == 17 && frameAxis(disabledFrame, 4) == -9,
        "disabled ESP32 inverse sub-toggle must preserve legacy movement bytes");
    input.stop();
}

void testSmartInverseClampAndIdleReset()
{
    auto fake = std::make_shared<FakeState>();
    Esp32Settings settings;
    settings.smartControlMode = true;
    settings.smartEsp32InverseEnabled = true;
    settings.maxStepClamp = 20;
    settings.stickGain = 100;
    settings.emaSmoothing = 50;
    Esp32HidInput input(settings, std::make_unique<FakeSerial>(fake));
    eventually([&] { return input.isOpen(); }, "smart clamp connection timed out");

    const auto firstAt = std::chrono::steady_clock::now();
    const auto first = sendMoveAndGetAck(input, fake, 80, 0, firstAt);
    require(firmwareTarget(frameAxis(first, 2), settings) == 20.0 &&
        std::abs(impulseFirmwareOutput(firmwareTarget(frameAxis(first, 2), settings),
            0.0, settings, 1) - 10.0) <= 1.0,
        "smart inverse ignored firmware max-step clamp");

    std::this_thread::sleep_for(160ms);
    const auto afterIdle = sendMoveAndGetAck(input, fake, 80, 0, std::chrono::steady_clock::now());
    require(frameAxis(afterIdle, 2) == frameAxis(first, 2),
        "smart inverse shadow was not reset after the idle timeout");
    input.stop();
}

void testSmartInverseReleaseReconnectAndHeartbeatResets()
{
    auto fake = std::make_shared<FakeState>();
    Esp32Settings settings;
    settings.smartControlMode = true;
    settings.smartEsp32InverseEnabled = true;
    settings.stickGain = 125;
    settings.emaSmoothing = 50;
    settings.responseCurve = 1;
    Esp32HidInput input(settings, std::make_unique<FakeSerial>(fake));
    eventually([&] { return input.isOpen(); }, "smart reset connection timed out");

    const auto firstAt = std::chrono::steady_clock::now();
    const auto first = sendMoveAndGetAck(input, fake, 25, 0, firstAt);
    require(input.leftUp(), "smart reset release rejected");
    eventually([&] {
        std::lock_guard<std::mutex> lock(fake->mutex);
        return std::any_of(fake->writes.begin(), fake->writes.end(), [](const Frame& frame) {
            return frame[6] == 0 && frame[2] == 0 && frame[3] == 0 && frame[4] == 0 && frame[5] == 0;
        });
    }, "smart reset release frame missing");
    const auto afterRelease = sendMoveAndGetAck(input, fake, 25, 0, firstAt + 10ms);
    require(frameAxis(afterRelease, 2) == frameAxis(first, 2),
        "release must reset the ESP32 inverse EMA shadow");

    input.reconnect();
    eventually([&] { return input.isOpen() && input.telemetry().reconnectCount > 0; },
        "smart reset reconnect failed");
    const auto afterReconnect = sendMoveAndGetAck(input, fake, 25, 0, std::chrono::steady_clock::now());
    require(frameAxis(afterReconnect, 2) == frameAxis(first, 2),
        "reconnect must reset the ESP32 inverse EMA shadow");

    eventually([&] {
        std::lock_guard<std::mutex> lock(fake->mutex);
        return !fake->writes.empty() && fake->writes.back()[6] == 2 &&
            frameAxis(fake->writes.back(), 2) == 0 && frameAxis(fake->writes.back(), 4) == 0;
    }, "idle heartbeat did not send a zero correction");
    input.stop();
}

void testSmartInverseQuickMoveAfterHeartbeat()
{
    auto fake = std::make_shared<FakeState>();
    Esp32Settings settings;
    settings.smartControlMode = true;
    settings.smartEsp32InverseEnabled = true;
    settings.stickGain = 100;
    settings.emaSmoothing = 90;
    settings.responseCurve = 0;
    Esp32HidInput input(settings, std::make_unique<FakeSerial>(fake));
    eventually([&] { return input.isOpen(); }, "smart heartbeat connection timed out");

    const auto firstAt = std::chrono::steady_clock::now();
    sendMoveAndGetAck(input, fake, 127, 0, firstAt);
    const auto previousAck = input.telemetry().ackSeq;
    eventually([&] {
        const auto ack = input.telemetry().ackSeq;
        if (ack == previousAck)
            return false;
        std::lock_guard<std::mutex> lock(fake->mutex);
        for (const auto& frame : fake->writes)
            if (frame[14] == ack && (frame[6] & 2) != 0)
                return frameAxis(frame, 2) == 0 && frameAxis(frame, 4) == 0;
        return false;
    }, "smart idle heartbeat was not a zero correction");

    const auto heartbeatSequence = input.telemetry().ackSeq;
    const auto heartbeatAt = writeTimeForSequence(fake, heartbeatSequence);
    require(heartbeatAt != std::chrono::steady_clock::time_point{}, "heartbeat write timestamp missing");
    const auto quickAt = heartbeatAt + 5ms;
    const auto quickMove = sendMoveAndGetAck(input, fake, 9, 0, quickAt);
    const int ticks = std::max(1, static_cast<int>(std::lround(
        std::chrono::duration<double>(quickAt - firstAt).count() * 1000.0)));
    const double residual = std::pow(0.9, ticks);
    const int expected = static_cast<int>(std::lround((9.0 - residual * 127.0) / 0.1));
    require(frameAxis(quickMove, 2) == expected,
        "heartbeat must not restart one-tick impulse decay");
    input.stop();
}

void testSmartInverseButtonFrameKeepsShadow()
{
    auto fake = std::make_shared<FakeState>();
    Esp32Settings settings;
    settings.smartControlMode = true;
    settings.emaSmoothing = 90;
    Esp32HidInput input(settings, std::make_unique<FakeSerial>(fake));
    eventually([&] { return input.isOpen(); }, "smart button connection timed out");

    const auto firstAt = std::chrono::steady_clock::now();
    const auto first = sendMoveAndGetAck(input, fake, 5, -5, firstAt);
    require(frameAxis(first, 2) == 50 && frameAxis(first, 4) == -50,
        "first correction must be a one-tick impulse");
    const auto previousAck = input.telemetry().ackSeq;
    require(input.leftDown(), "smart button press rejected");
    eventually([&] { return input.telemetry().ackSeq != previousAck; },
        "smart button press was not acknowledged");
    const auto next = sendMoveAndGetAck(input, fake, -3, 3, firstAt + 5ms);
    const auto expected = static_cast<int>(std::lround((-3.0 - std::pow(0.9, 5) * 5.0) / 0.1));
    require(frameAxis(next, 2) == expected && frameAxis(next, 4) == -expected,
        "button frame must not change the correction shadow");
    input.stop();
}

void testSmartInverseSettingsToggleResetsShadow()
{
    auto fake = std::make_shared<FakeState>();
    Esp32Settings settings;
    settings.smartControlMode = true;
    settings.smartEsp32InverseEnabled = true;
    settings.stickGain = 100;
    settings.emaSmoothing = 50;
    settings.responseCurve = 0;
    Esp32HidInput input(settings, std::make_unique<FakeSerial>(fake));
    eventually([&] { return input.isOpen(); }, "smart settings connection timed out");

    const auto firstAt = std::chrono::steady_clock::now();
    const auto beforeToggle = sendMoveAndGetAck(input, fake, 25, 0, firstAt);
    settings.smartControlMode = false;
    input.updateSettings(settings);
    settings.smartControlMode = true;
    input.updateSettings(settings);
    const auto afterToggle = sendMoveAndGetAck(input, fake, 25, 0, firstAt + 5ms);
    require(frameAxis(beforeToggle, 2) == 50 && frameAxis(afterToggle, 2) == 50,
        "live smart setting changes did not reset the ESP32 inverse shadow");
    input.stop();
}

}

int main()
{
    try { testProtocol(); testReconnect(); testAcknowledgementsAndStaleConnection(); testDeviceSwitchRelease(); testHandshake(); testQueueDropTelemetry(); testSmartInverseCurveRoundTripAndLegacy(); testSmartInverseClampAndIdleReset(); testSmartInverseReleaseReconnectAndHeartbeatResets(); testSmartInverseQuickMoveAfterHeartbeat(); testSmartInverseButtonFrameKeepsShadow(); testSmartInverseSettingsToggleResetsShadow(); }
    catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
    std::cout << "ESP32 backend tests passed\n";
    return 0;
}
