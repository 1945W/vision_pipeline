#include "esp32_hid_input.h"
#include "runtime/input_state.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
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
}

int main()
{
    try { testProtocol(); testReconnect(); testAcknowledgementsAndStaleConnection(); testDeviceSwitchRelease(); testHandshake(); testQueueDropTelemetry(); }
    catch (const std::exception& e) { std::cerr << e.what() << '\n'; return 1; }
    std::cout << "ESP32 backend tests passed\n";
    return 0;
}
