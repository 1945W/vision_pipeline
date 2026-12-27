#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <thread>

#include "Makcu.h"

namespace
{
std::string uppercase(std::string value)
{
    std::transform(value.begin(), value.end(), value.begin(),
        [](unsigned char ch) { return static_cast<char>(std::toupper(ch)); });
    return value;
}

bool isAutomaticPort(const std::string& port)
{
    const std::string normalized = uppercase(port);
    return normalized.empty() || normalized == "COM0" ||
        normalized == "AUTO";
}

MakcuConnection::FirmwareMode firmwareModeFromConfig(
    const std::string& port, unsigned int baudRate, const std::string& firmware)
{
    std::cout << "[Makcu] Config: port=\"" << port << "\", baudrate=" << baudRate
              << ", firmware=\"" << firmware << "\"" << std::endl;
    return uppercase(firmware) == "MEDIUS"
        ? MakcuConnection::FirmwareMode::Medius
        : MakcuConnection::FirmwareMode::Standard;
}

makcu::MouseButton buttonEnum(int button)
{
    switch (button)
    {
    case 0: return makcu::MouseButton::LEFT;
    case 1: return makcu::MouseButton::RIGHT;
    case 2: return makcu::MouseButton::MIDDLE;
    case 3: return makcu::MouseButton::SIDE1;
    case 4: return makcu::MouseButton::SIDE2;
    default: return makcu::MouseButton::LEFT;
    }
}
}

MakcuConnection::MakcuConnection(const std::string& port, unsigned int baud_rate,
    FirmwareMode mode, bool verboseLogging)
    : left_active(false)
    , right_active(false)
    , middle_active(false)
    , side1_active(false)
    , side2_active(false)
    , trackinging_active(false)
    , Triggering_active(false)
    , zooming_active(false)
    , is_open_(false)
    , has_sent_move_(false)
    , last_move_succeeded_(false)
    , firmware_mode_(mode)
    , verbose_logging_(verboseLogging)
    , mediusDev(nullptr)
{
    std::string selectedPort = isAutomaticPort(port) ? "" : port;

    serial_port_ = selectedPort;

    if (firmware_mode_ == FirmwareMode::Medius)
    {
        const uint32_t abiVersion = medius_abi_version();
        if (abiVersion != MEDIUS_ABI_VERSION)
        {
            std::cerr << "[Makcu] Medius ABI mismatch: expected " << MEDIUS_ABI_VERSION
                      << ", library reports " << abiVersion << "." << std::endl;
            return;
        }
        std::cout << "[Makcu] Medius: opening port and performing handshake (configured baudrate "
                  << baud_rate << " is managed by the Medius library)." << std::endl;
        MediusStatus status;
        if (selectedPort.empty())
        {
            status = medius_device_find_mouse_box(&mediusDev);
        }
        else
        {
            std::string formattedPort = selectedPort;
            if (selectedPort.find("\\\\.\\") == std::string::npos) {
                formattedPort = "\\\\.\\" + selectedPort;
            }
            status = medius_device_open(formattedPort.c_str(), &mediusDev);
        }

        is_open_ = (status == MEDIUS_STATUS_OK && mediusDev != nullptr);
        if (!is_open_)
        {
            char errorMessage[2048]{};
            if (status != MEDIUS_STATUS_OK)
                medius_last_error_message(errorMessage, sizeof(errorMessage));
            std::cerr << "[Makcu] Failed to connect to Medius device on port " 
                      << (selectedPort.empty() ? "auto" : selectedPort) << ": Error " << status;
            if (status == MEDIUS_STATUS_ERR_NO_REPLY)
                std::cerr << " (no handshake reply)";
            else if (status == MEDIUS_STATUS_ERR_BAD_PROTO_VER)
                std::cerr << " (unsupported control protocol version "
                          << static_cast<unsigned int>(medius_last_error_proto_ver()) << ")";
            if (errorMessage[0] != '\0')
                std::cerr << " (" << errorMessage << ")";
            else if (status == MEDIUS_STATUS_OK)
                std::cerr << " (library returned no device handle)";
            else
                std::cerr << " (no error detail from Medius library)";
            std::cerr << std::endl;
            last_error_ = "MAKCU Medius connection failed";
            reconnect_thread_ = std::thread(&MakcuConnection::reconnectLoop, this);
            return;
        }

        std::cout << "[Makcu] Connected via Medius device: " << (selectedPort.empty() ? "auto" : selectedPort) << std::endl;
        reconnect_thread_ = std::thread(&MakcuConnection::reconnectLoop, this);
        return;
    }

    device_ = std::make_unique<makcu::Device>();
    if (selectedPort.rfind("\\\\.\\", 0) == 0)
        selectedPort.erase(0, 4);
    configured_baud_rate_ = baud_rate > 0 ? baud_rate : 4000000;
    if (!connectStandard(selectedPort))
        std::cerr << "[Makcu] Unable to connect to MAKCU device; background COM1-COM16 recovery is active." << std::endl;
    reconnect_thread_ = std::thread(&MakcuConnection::reconnectLoop, this);
}

MakcuConnection::MakcuConnection(const std::string& port, unsigned int baud_rate, bool isMedius)
    : MakcuConnection(port, baud_rate, isMedius ? FirmwareMode::Medius : FirmwareMode::Standard)
{
}

MakcuConnection::MakcuConnection(const std::string& port, unsigned int baud_rate,
    const std::string& firmwareStr, bool verboseLogging)
    : MakcuConnection(port, baud_rate, firmwareModeFromConfig(port, baud_rate, firmwareStr),
        verboseLogging)
{
}

MakcuConnection::~MakcuConnection()
{
    stop_reconnect_.store(true, std::memory_order_release);
    if (reconnect_thread_.joinable())
        reconnect_thread_.join();

    std::lock_guard<std::mutex> deviceLock(device_mutex_);
    is_open_ = false;
    if (mediusDev)
    {
        medius_device_free(mediusDev);
        mediusDev = nullptr;
    }
    if (device_)
    {
        device_->disconnect();
        device_.reset();
    }
}

bool MakcuConnection::connectStandard(const std::string& port)
{
    if (!device_ || !device_->connect(port))
        return false;

    if (configured_baud_rate_ != 4000000 &&
        !device_->setBaudRate(configured_baud_rate_))
    {
        device_->disconnect();
        return false;
    }

    device_->setMouseButtonCallback([this](makcu::MouseButton btn, bool pressed) {
        setButtonState(static_cast<uint8_t>(btn), pressed);
    });
    device_->enableButtonMonitoring(true);
    const auto info = device_->getDeviceInfo();
    if (!info.port.empty())
        serial_port_ = info.port;
    is_open_ = true;
    if (has_connected_)
        ++reconnect_count_;
    has_connected_ = true;
    last_error_.clear();
    std::cout << "[Makcu] Connected via makcu::Device: " << serial_port_
              << " (requested baudrate " << configured_baud_rate_ << ")" << std::endl;
    return true;
}

void MakcuConnection::reconnectLoop()
{
    while (!stop_reconnect_.load(std::memory_order_acquire))
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(750));
        if (stop_reconnect_.load(std::memory_order_acquire))
            return;

        std::lock_guard<std::mutex> deviceLock(device_mutex_);
        if (firmware_mode_ == FirmwareMode::Standard)
        {
            if (device_ && device_->isConnected())
            {
                is_open_ = true;
                last_error_.clear();
                continue;
            }

            is_open_ = false;
            last_error_ = "MAKCU disconnected; reconnecting";
            if (device_)
                device_->disconnect();
            for (int port = 1; port <= 16; ++port)
            {
                if (connectStandard("COM" + std::to_string(port)))
                    break;
            }
            if (!is_open_)
                last_error_ = "MAKCU reconnect failed";
            continue;
        }

        if (mediusDev)
        {
            if (is_open_)
            {
                MediusDeviceInfo info{};
                if (medius_device_device_info(mediusDev, &info) == MEDIUS_STATUS_OK)
                    continue;
            }
            is_open_ = false;
            last_error_ = "MAKCU Medius disconnected; reconnecting";
            medius_device_free(mediusDev);
            mediusDev = nullptr;
        }
        for (int port = 1; port <= 16 && !is_open_; ++port)
        {
            const std::string path = std::string("\\\\.\\") + "COM" + std::to_string(port);
            MediusDevice* candidate = nullptr;
            if (medius_device_open(path.c_str(), &candidate) == MEDIUS_STATUS_OK && candidate)
            {
                mediusDev = candidate;
                serial_port_ = "COM" + std::to_string(port);
                is_open_ = true;
                if (has_connected_)
                    ++reconnect_count_;
                has_connected_ = true;
                last_error_.clear();
            }
        }
        if (!is_open_)
            last_error_ = "MAKCU Medius reconnect failed";
    }
}

bool MakcuConnection::isOpen() const
{
    std::lock_guard<std::mutex> deviceLock(device_mutex_);
    if (firmware_mode_ == FirmwareMode::Medius)
    {
        return is_open_ && (mediusDev != nullptr);
    }
    return is_open_ && device_ && device_->isConnected();
}

std::string MakcuConnection::lastError() const
{
    std::lock_guard<std::mutex> deviceLock(device_mutex_);
    return last_error_;
}

bool MakcuConnection::sendCommand(const std::string& command)
{
    if (firmware_mode_ == FirmwareMode::Medius)
        return false;

    std::lock_guard<std::mutex> deviceLock(device_mutex_);
    std::lock_guard<std::mutex> lock(write_mutex_);
    const bool sent = sendCommandLocked(command);
    if (!sent)
    {
        ++write_failure_count_;
        last_error_ = "MAKCU command write failed";
    }
    else
        last_error_.clear();
    return sent;
}

bool MakcuConnection::sendCommandLocked(const std::string& command)
{
    if (firmware_mode_ == FirmwareMode::Medius)
        return false;

    if (!is_open_ || !device_ || command.empty())
        return false;

    return device_->sendRawCommand(command);
}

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
        {
            ++write_failure_count_;
            last_error_ = "MAKCU Medius move failed";
            is_open_ = false;
        }
        else
            last_error_.clear();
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
    if (!sent)
    {
        ++write_failure_count_;
        last_error_ = "MAKCU move failed";
        if (!device_->isConnected())
            is_open_ = false;
    }
    else
        last_error_.clear();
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

void MakcuConnection::click(int button)
{
    std::lock_guard<std::mutex> deviceLock(device_mutex_);
    if (!is_open_)
        return;

    if (firmware_mode_ == FirmwareMode::Medius)
    {
        if (!mediusDev)
            return;
        std::lock_guard<std::mutex> lock(write_mutex_);
        MediusUsage usage = medius_usage_button(static_cast<uint8_t>(button));
        medius_device_press(mediusDev, usage);
        medius_device_soft_release(mediusDev, usage);
        return;
    }

    if (!device_)
        return;

    std::lock_guard<std::mutex> lock(write_mutex_);
    device_->click(buttonEnum(button));
}

void MakcuConnection::press(int button)
{
    std::lock_guard<std::mutex> deviceLock(device_mutex_);
    if (!is_open_)
        return;

    if (firmware_mode_ == FirmwareMode::Medius)
    {
        if (!mediusDev)
            return;
        MediusUsage usage = medius_usage_button(static_cast<uint8_t>(button));
        medius_device_press(mediusDev, usage);
        return;
    }

    if (!device_)
        return;

    device_->mouseDown(buttonEnum(button));
}

void MakcuConnection::release(int button)
{
    std::lock_guard<std::mutex> deviceLock(device_mutex_);
    if (!is_open_)
        return;

    if (firmware_mode_ == FirmwareMode::Medius)
    {
        if (!mediusDev)
            return;
        MediusUsage usage = medius_usage_button(static_cast<uint8_t>(button));
        medius_device_soft_release(mediusDev, usage);
        return;
    }

    if (!device_)
        return;

    device_->mouseUp(buttonEnum(button));
}

void MakcuConnection::testMove()
{
    if (!is_open_)
        return;

    move(50, 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    move(-50, 0);
    std::cout << "[Makcu] Test move command executed" << std::endl;
}

void MakcuConnection::setButtonState(uint8_t button, bool pressed)
{
    switch (button)
    {
    case 0:
        left_active = pressed;
        Triggering_active = pressed;
        break;
    case 1:
        right_active = pressed;
        trackinging_active = pressed;
        zooming_active = pressed;
        break;
    case 2:
        middle_active = pressed;
        break;
    case 3:
        side1_active = pressed;
        break;
    case 4:
        side2_active = pressed;
        break;
    }
}
