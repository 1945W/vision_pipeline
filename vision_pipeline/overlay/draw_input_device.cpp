#define WIN32_LEAN_AND_MEAN
#define _WINSOCKAPI_
#include <winsock2.h>
#include <Windows.h>
#include <shellapi.h>
#include <commdlg.h>
#include <algorithm>
#include <cctype>
#include <cstring>
#include "imgui/imgui.h"
#include "cv_vision_pipeline.h"
#include "overlay/draw_settings.h"
#include "overlay/config_dirty.h"
#include "overlay/ui_sections.h"
#include "include/other_tools.h"
#include "kmbox_net/picture.h"
#include "modules/makcu/include/serialport.h"
#include "input/esp32_hid_input.h"

namespace
{
Esp32Settings esp32SettingsFromConfig()
{
    Esp32Settings settings;
    settings.port = config.esp32_com_port;
    settings.baudRate = static_cast<unsigned int>(config.esp32_baud_rate);
    settings.mouseMode = config.esp32_mouse_mode;
    settings.stickDeadzone = config.esp32_stick_deadzone;
    settings.stickGain = config.esp32_stick_gain;
    settings.emaSmoothing = config.esp32_ema_smoothing;
    settings.responseCurve = config.esp32_response_curve;
    settings.minOutputBoost = config.esp32_min_output_boost;
    settings.maxStepClamp = config.esp32_max_step_clamp;
    settings.rapidFire = config.esp32_rapid_fire;
    settings.burstMs = config.esp32_burst_ms;
    settings.activationButton = config.esp32_activation_button;
    settings.autoReconnect = config.esp32_auto_reconnect;
    return settings;
}

void drawEsp32Radar(const Esp32Telemetry& telemetry)
{
    const float side = std::min(160.0f, ImGui::GetContentRegionAvail().x);
    if (side < 20.0f)
        return;
    const ImVec2 pos = ImGui::GetCursorScreenPos();
    const ImVec2 center(pos.x + side * 0.5f, pos.y + side * 0.5f);
    const float radius = side * 0.46f;
    ImGui::Dummy(ImVec2(side, side));
    ImDrawList* draw = ImGui::GetWindowDrawList();
    draw->AddCircleFilled(center, radius, IM_COL32(23, 25, 29, 255));
    draw->AddCircle(center, radius, IM_COL32(108, 116, 128, 200));
    draw->AddCircle(center, radius * 0.5f, IM_COL32(75, 81, 92, 160));
    draw->AddLine(ImVec2(center.x - radius, center.y), ImVec2(center.x + radius, center.y), IM_COL32(75, 81, 92, 160));
    draw->AddLine(ImVec2(center.x, center.y - radius), ImVec2(center.x, center.y + radius), IM_COL32(75, 81, 92, 160));
    if (telemetry.connected)
    {
        const auto point = [center, radius](int x, int y)
        {
            const float scale = radius * 0.70f / 127.0f;
            return ImVec2(center.x + std::clamp(x, -127, 127) * scale,
                          center.y + std::clamp(y, -127, 127) * scale);
        };
        draw->AddCircleFilled(point(telemetry.physRx, telemetry.physRy), 5.0f, IM_COL32(96, 205, 255, 255));
        draw->AddCircleFilled(point(telemetry.outRx, telemetry.outRy), 3.0f, IM_COL32(255, 190, 85, 255));
    }
}

void drawEsp32ButtonPills(const Esp32Telemetry& telemetry)
{
    const char* names[] = { "LT", "RT", "LB", "RB", "A", "B", "X", "Y" };
    const float spacing = ImGui::GetStyle().ItemSpacing.x;
    float rowWidth = 0.0f;
    const float available = ImGui::GetContentRegionAvail().x;
    for (int i = 0; i < IM_ARRAYSIZE(names); ++i)
    {
        const ImVec2 textSize = ImGui::CalcTextSize(names[i]);
        const float width = textSize.x + 20.0f;
        const float height = textSize.y + 10.0f;
        if (rowWidth > 0.0f && rowWidth + spacing + width <= available)
        {
            ImGui::SameLine();
            rowWidth += spacing;
        }
        else
            rowWidth = 0.0f;
        const ImVec2 pos = ImGui::GetCursorScreenPos();
        ImGui::Dummy(ImVec2(width, height));
        const bool active = telemetry.connected && (telemetry.buttonsMask & (1u << i)) != 0;
        ImDrawList* draw = ImGui::GetWindowDrawList();
        draw->AddRectFilled(pos, ImVec2(pos.x + width, pos.y + height),
            active ? IM_COL32(45, 145, 190, 255) : IM_COL32(48, 51, 56, 255), height * 0.5f);
        draw->AddText(ImVec2(pos.x + 10.0f, pos.y + 5.0f),
            active ? IM_COL32(255, 255, 255, 255) : IM_COL32(155, 159, 166, 255), names[i]);
        rowWidth += width;
    }
}

void drawEsp32Settings()
{
    const bool russian = config.language == "Русский";
    const auto tr = [russian](const char* en, const char* ru) { return russian ? ru : en; };
    bool changed = false;

    std::vector<std::string> ports = { "Auto" };
    for (int i = 1; i <= 16; ++i)
        ports.push_back("COM" + std::to_string(i));
    if (std::find(ports.begin(), ports.end(), config.esp32_com_port) == ports.end())
        ports.push_back(config.esp32_com_port);
    std::vector<const char*> portItems;
    for (const auto& port : ports)
        portItems.push_back(port.c_str());
    int portIndex = static_cast<int>(std::find(ports.begin(), ports.end(), config.esp32_com_port) - ports.begin());
    if (OverlayUI::ComboRow(tr("ESP32 COM port", "COM-порт ESP32"), &portIndex, portItems.data(), static_cast<int>(portItems.size())))
    {
        config.esp32_com_port = ports[portIndex];
        changed = true;
    }
    std::vector<int> baudValues = { 115200, 230400, 460800, 921600, 1000000, 2000000 };
    if (std::find(baudValues.begin(), baudValues.end(), config.esp32_baud_rate) == baudValues.end())
        baudValues.push_back(config.esp32_baud_rate);
    std::vector<std::string> baudText;
    for (int baud : baudValues)
        baudText.push_back(std::to_string(baud));
    std::vector<const char*> baudLabels;
    for (const auto& text : baudText)
        baudLabels.push_back(text.c_str());
    int baudIndex = static_cast<int>(std::find(baudValues.begin(), baudValues.end(), config.esp32_baud_rate) - baudValues.begin());
    if (OverlayUI::ComboRow(tr("ESP32 baud rate", "Скорость ESP32"), &baudIndex, baudLabels.data(), static_cast<int>(baudLabels.size())))
    {
        config.esp32_baud_rate = baudValues[baudIndex];
        changed = true;
    }
    const char* modes[] = { tr("Gamepad", "Геймпад"), tr("Mouse", "Мышь") };
    int mode = config.esp32_mouse_mode ? 1 : 0;
    if (OverlayUI::ComboRow(tr("Output mode", "Режим вывода"), &mode, modes, IM_ARRAYSIZE(modes)))
    {
        config.esp32_mouse_mode = mode == 1;
        changed = true;
    }
    changed |= OverlayUI::SliderIntRow(tr("Stick deadzone", "Мёртвая зона стика"), &config.esp32_stick_deadzone, 0, 30);
    changed |= OverlayUI::SliderIntRow(tr("Stick gain", "Усиление стика"), &config.esp32_stick_gain, 10, 250);
    changed |= OverlayUI::SliderIntRow(tr("EMA smoothing", "Сглаживание EMA"), &config.esp32_ema_smoothing, 0, 90);
    const char* curves[] = { tr("Linear", "Линейная"), tr("Micro boost", "Микроусиление"), tr("S-curve", "S-кривая") };
    changed |= OverlayUI::ComboRow(tr("Response curve", "Кривая отклика"), &config.esp32_response_curve, curves, IM_ARRAYSIZE(curves));
    changed |= OverlayUI::SliderIntRow(tr("Minimum output boost", "Мин. усиление выхода"), &config.esp32_min_output_boost, 0, 32);
    changed |= OverlayUI::SliderIntRow(tr("Maximum step", "Максимальный шаг"), &config.esp32_max_step_clamp, 10, 127);
    changed |= OverlayUI::CheckboxRow(tr("Rapid fire", "Быстрая стрельба"), &config.esp32_rapid_fire);
    changed |= OverlayUI::SliderIntRow(tr("Burst duration (ms)", "Длительность серии (мс)"), &config.esp32_burst_ms, 10, 250);
    const char* buttons[] = { tr("None", "Нет"), "LT", "RT", "LB", "RB", "A", "B", "X", "Y" };
    changed |= OverlayUI::ComboRow(tr("Activation button", "Кнопка активации"), &config.esp32_activation_button, buttons, IM_ARRAYSIZE(buttons));
    changed |= OverlayUI::CheckboxRow(tr("Auto reconnect", "Автоподключение"), &config.esp32_auto_reconnect);

    if (changed)
    {
        OverlayConfig_MarkDirty();
        std::lock_guard<std::mutex> lock(inputDevicesMutex);
        if (auto* device = dynamic_cast<Esp32HidInput*>(activeMouseInputOwner.get()))
            device->updateSettings(esp32SettingsFromConfig());
    }
    Esp32Telemetry telemetry;
    {
        std::lock_guard<std::mutex> lock(inputDevicesMutex);
        if (auto* device = dynamic_cast<Esp32HidInput*>(activeMouseInputOwner.get()))
            telemetry = device->telemetry();
    }
    if (OverlayUI::ButtonRow(tr("ESP32 connection", "Подключение ESP32"), tr("Reconnect", "Переподключить"), "esp32_reconnect"))
    {
        std::lock_guard<std::mutex> lock(inputDevicesMutex);
        if (auto* device = dynamic_cast<Esp32HidInput*>(activeMouseInputOwner.get()))
            device->reconnect();
        else
            input_method_changed.store(true);
    }

    static int testResult = 0;
    if (!telemetry.connected)
        testResult = 0;
    ImGui::BeginDisabled(!telemetry.connected);
    if (OverlayUI::ButtonRow(tr("ESP32 movement", "Движение ESP32"), tr("Test Move", "Проверить движение"), "esp32_test_move"))
    {
        std::lock_guard<std::mutex> lock(inputDevicesMutex);
        auto* device = dynamic_cast<Esp32HidInput*>(activeMouseInputOwner.get());
        testResult = device && device->move(15, 0) ? 1 : -1;
    }
    ImGui::EndDisabled();
    if (testResult == 1)
        ImGui::TextUnformatted(tr("Test move queued.", "Тестовое движение поставлено в очередь."));
    else if (testResult == -1)
        ImGui::TextUnformatted(tr("Test move could not be queued.", "Не удалось поставить движение в очередь."));

    static int exportResult = 0;
    if (OverlayUI::ButtonRow(tr("ESP32 sketch", "Скетч ESP32"), tr("Export sketch", "Экспорт скетча"), "esp32_export"))
    {
        wchar_t source[32768] = {};
        const DWORD length = GetModuleFileNameW(nullptr, source, static_cast<DWORD>(IM_ARRAYSIZE(source)));
        wchar_t destination[32768] = L"esp32_s3_bridge.ino";
        OPENFILENAMEW dialog{};
        dialog.lStructSize = sizeof(dialog);
        dialog.lpstrFilter = L"Arduino sketch (*.ino)\0*.ino\0\0";
        dialog.lpstrFile = destination;
        dialog.nMaxFile = static_cast<DWORD>(IM_ARRAYSIZE(destination));
        dialog.lpstrDefExt = L"ino";
        dialog.Flags = OFN_OVERWRITEPROMPT | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
        if (GetSaveFileNameW(&dialog))
        {
            std::wstring sourcePath;
            if (length > 0 && length < IM_ARRAYSIZE(source))
            {
                sourcePath.assign(source, length);
                const auto slash = sourcePath.find_last_of(L"\\/");
                if (slash != std::wstring::npos)
                    sourcePath.resize(slash + 1);
                else
                    sourcePath.clear();
                sourcePath += L"firmware\\esp32_s3\\esp32_s3_bridge.ino";
            }
            exportResult = !sourcePath.empty() && CopyFileW(sourcePath.c_str(), destination, FALSE) ? 1 : -1;
        }
    }
    if (exportResult == 1)
        ImGui::TextUnformatted(tr("Sketch exported.", "Скетч экспортирован."));
    else if (exportResult == -1)
        ImGui::TextWrapped("%s", tr("Export failed. Check that firmware/esp32_s3/esp32_s3_bridge.ino is next to the executable.", "Ошибка экспорта. Проверьте наличие firmware/esp32_s3/esp32_s3_bridge.ino рядом с программой."));

    ImGui::Separator();
    ImGui::TextUnformatted(tr("Live telemetry", "Мониторинг в реальном времени"));
    ImGui::Text("%s: %s", tr("ESP32", "ESP32"), telemetry.connected ? tr("Connected", "Подключено") : tr("Disconnected", "Отключено"));
    ImGui::Text("%s: %s", tr("Victrix USB", "Victrix USB"), !telemetry.connected ? tr("Unknown", "Неизвестно") :
        (telemetry.status & 2) ? tr("Connected", "Подключено") : tr("Disconnected", "Отключено"));
    ImGui::TextUnformatted(tr("Stick radar", "Радар стика"));
    drawEsp32Radar(telemetry);
    ImGui::TextColored(ImVec4(0.38f, 0.80f, 1.0f, 1.0f), "%s", tr("Physical", "Физический"));
    ImGui::SameLine();
    ImGui::TextColored(ImVec4(1.0f, 0.74f, 0.33f, 1.0f), "%s", tr("Output", "Выход"));
    ImGui::TextUnformatted(tr("Buttons", "Кнопки"));
    drawEsp32ButtonPills(telemetry);
    if (telemetry.connected)
    {
        ImGui::Text("%s: %u", tr("Status", "Состояние"), static_cast<unsigned>(telemetry.status));
        ImGui::Text("%s: 0x%02X", tr("Buttons", "Кнопки"), static_cast<unsigned>(telemetry.buttonsMask));
        ImGui::Text("%s: %d, %d", tr("Physical stick", "Физический стик"), telemetry.physRx, telemetry.physRy);
        ImGui::Text("%s: %d, %d", tr("Output", "Выход"), telemetry.outRx, telemetry.outRy);
        ImGui::Text("%s: %u µs", tr("Loop", "Цикл"), static_cast<unsigned>(telemetry.loopUs));
        ImGui::Text("%s: %u", tr("ACK sequence", "Номер ACK"), static_cast<unsigned>(telemetry.ackSeq));
        ImGui::Text("%s: %.1f ms", tr("Round-trip time", "Время отклика"), telemetry.rttMs);
        ImGui::Text("%s: %llu", tr("CRC errors", "Ошибки CRC"), static_cast<unsigned long long>(telemetry.crcErrors));
        ImGui::Text("%s: %llu", tr("Dropped frames", "Потерянные кадры"), static_cast<unsigned long long>(telemetry.droppedFrames));
    }
}
}

void draw_input_device()
{
    if (OverlayUI::BeginSection("Input Method", "mouse_section_input_method"))
    {
        std::vector<std::string> input_methods = { "WIN32", "GHUB", "RAZER", "ARDUINO", "RP2350", "TEENSY41", "TEENSY41_HID", "ESP32", "KMBOX_NET", "KMBOX_A", "MAKCU" };

        std::vector<const char*> method_items;
        method_items.reserve(input_methods.size());
        for (const auto& item : input_methods)
        {
            method_items.push_back(item == "ESP32" ? "ESP32-S3 Bridge v2.1 (Experimental)" : item.c_str());
        }

        int input_method_index = 0;
        for (size_t i = 0; i < input_methods.size(); ++i)
        {
            if (input_methods[i] == config.input_method)
            {
                input_method_index = static_cast<int>(i);
                break;
            }
        }

        if (OverlayUI::ComboRow("Mouse Input Method", &input_method_index, method_items.data(), static_cast<int>(method_items.size())))
        {
            std::string new_input_method = input_methods[input_method_index];

            if (new_input_method != config.input_method)
            {
                config.input_method = new_input_method;
                OverlayConfig_MarkDirty();
                input_method_changed.store(true);
            }
        }

        if (config.input_method == "ESP32")
        {
            drawEsp32Settings();
        }
        else if (config.input_method == "ARDUINO" || config.input_method == "TEENSY41")
        {
            if (arduinoSerial)
            {
                if (arduinoSerial->isOpen())
                {
                    ImGui::TextColored(ImVec4(0, 255, 0, 255), config.input_method == "TEENSY41" ? "Teensy 4.1 connected" : "Arduino connected");
                }
                else
                {
                    ImGui::TextColored(ImVec4(255, 0, 0, 255), config.input_method == "TEENSY41" ? "Teensy 4.1 not connected" : "Arduino not connected");
                }
            }

            std::vector<std::string> port_list;
            for (int i = 1; i <= 30; ++i)
            {
                port_list.push_back("COM" + std::to_string(i));
            }

            std::vector<const char*> port_items;
            port_items.reserve(port_list.size());
            for (const auto& port : port_list)
            {
                port_items.push_back(port.c_str());
            }

            int port_index = 0;
            for (size_t i = 0; i < port_list.size(); ++i)
            {
                if (port_list[i] == config.arduino_port)
                {
                    port_index = static_cast<int>(i);
                    break;
                }
            }

            if (OverlayUI::ComboRow(config.input_method == "TEENSY41" ? "Teensy Port" : "Arduino Port", &port_index, port_items.data(), static_cast<int>(port_items.size())))
            {
                config.arduino_port = port_list[port_index];
                OverlayConfig_MarkDirty();
                input_method_changed.store(true);
            }

            std::vector<int> baud_rate_list = { 9600, 19200, 38400, 57600, 115200 };
            std::vector<std::string> baud_rate_str_list;
            for (const auto& rate : baud_rate_list)
            {
                baud_rate_str_list.push_back(std::to_string(rate));
            }

            std::vector<const char*> baud_rate_items;
            baud_rate_items.reserve(baud_rate_str_list.size());
            for (const auto& rate_str : baud_rate_str_list)
            {
                baud_rate_items.push_back(rate_str.c_str());
            }

            int baud_rate_index = 0;
            for (size_t i = 0; i < baud_rate_list.size(); ++i)
            {
                if (baud_rate_list[i] == config.arduino_baudrate)
                {
                    baud_rate_index = static_cast<int>(i);
                    break;
                }
            }

            if (OverlayUI::ComboRow(config.input_method == "TEENSY41" ? "Teensy Baudrate" : "Arduino Baudrate", &baud_rate_index, baud_rate_items.data(), static_cast<int>(baud_rate_items.size())))
            {
                config.arduino_baudrate = baud_rate_list[baud_rate_index];
                OverlayConfig_MarkDirty();
                input_method_changed.store(true);
            }

            if (config.input_method == "TEENSY41")
            {
                ImGui::TextDisabled("Uses the Teensy 4.1 serial mouse bridge protocol.");
            }
            else
            {
                if (OverlayUI::CheckboxRow("Arduino 16-bit Mouse", &config.arduino_16_bit_mouse))
                {
                    OverlayConfig_MarkDirty();
                    input_method_changed.store(true);
                }
                if (OverlayUI::CheckboxRow("Arduino Enable Keys", &config.arduino_enable_keys))
                {
                    OverlayConfig_MarkDirty();
                    input_method_changed.store(true);
                }
            }
        }
        else if (config.input_method == "RP2350")
        {
            if (rp2350Serial)
            {
                if (rp2350Serial->isOpen())
                {
                    ImGui::TextColored(ImVec4(0, 255, 0, 255), "RP2350 connected");
                }
                else
                {
                    ImGui::TextColored(ImVec4(255, 0, 0, 255), "RP2350 not connected");
                }
            }

            std::vector<std::string> port_list;
            for (int i = 1; i <= 30; ++i)
            {
                port_list.push_back("COM" + std::to_string(i));
            }

            std::vector<const char*> port_items;
            port_items.reserve(port_list.size());
            for (const auto& port : port_list)
            {
                port_items.push_back(port.c_str());
            }

            int port_index = 0;
            for (size_t i = 0; i < port_list.size(); ++i)
            {
                if (port_list[i] == config.rp2350_port)
                {
                    port_index = static_cast<int>(i);
                    break;
                }
            }

            if (OverlayUI::ComboRow("RP2350 Port", &port_index, port_items.data(), static_cast<int>(port_items.size())))
            {
                config.rp2350_port = port_list[port_index];
                OverlayConfig_MarkDirty();
                input_method_changed.store(true);
            }

            std::vector<int> baud_rate_list = { 9600, 19200, 38400, 57600, 115200, 230400, 460800, 921600 };
            std::vector<std::string> baud_rate_str_list;
            for (const auto& rate : baud_rate_list)
            {
                baud_rate_str_list.push_back(std::to_string(rate));
            }

            std::vector<const char*> baud_rate_items;
            baud_rate_items.reserve(baud_rate_str_list.size());
            for (const auto& rate_str : baud_rate_str_list)
            {
                baud_rate_items.push_back(rate_str.c_str());
            }

            int baud_rate_index = 0;
            for (size_t i = 0; i < baud_rate_list.size(); ++i)
            {
                if (baud_rate_list[i] == config.rp2350_baudrate)
                {
                    baud_rate_index = static_cast<int>(i);
                    break;
                }
            }

            if (OverlayUI::ComboRow("RP2350 Baudrate", &baud_rate_index, baud_rate_items.data(), static_cast<int>(baud_rate_items.size())))
            {
                config.rp2350_baudrate = baud_rate_list[baud_rate_index];
                OverlayConfig_MarkDirty();
                input_method_changed.store(true);
            }

            if (OverlayUI::CheckboxRow("RP2350 16-bit Mouse", &config.rp2350_16_bit_mouse))
            {
                OverlayConfig_MarkDirty();
                input_method_changed.store(true);
            }
            if (OverlayUI::CheckboxRow("RP2350 Enable Keys", &config.rp2350_enable_keys))
            {
                OverlayConfig_MarkDirty();
                input_method_changed.store(true);
            }
        }
        else if (config.input_method == "GHUB")
        {
            static const std::string ghub_version=get_ghub_version();
            if (ghub_version == "13.1.4")
            {
                std::string ghub_version_label = "The correct version of Ghub is installed: " + ghub_version;
                ImGui::Text(ghub_version_label.c_str());
            }
            else
            {
                ImGui::Text("The wrong version of Ghub is installed or the path to Ghub is not set by default.\nDefault system path: C:\\Program Files\\LGHUB");
                if (OverlayUI::ButtonRow("GHub", "Open GHub Docs", "ghub_docs"))
                {
                    ShellExecute(0, 0, L"https://github.com/blob/main/docs/guides.md#g-hub-input-method", 0, 0, SW_SHOW);
                }
            }

            ImGui::TextColored(ImVec4(255, 0, 0, 255), "Use at your own risk, the method is detected in some games.");
        }
        else if (config.input_method == "TEENSY41_HID")
        {
            bool teensy41Connected = false;
            {
                std::lock_guard<std::mutex> lock(inputDevicesMutex);
                teensy41Connected = activeMouseInputOwner && activeMouseInputOwner->isOpen();
            }

            if (teensy41Connected)
            {
                ImGui::TextColored(ImVec4(0, 255, 0, 255), "Teensy 4.1 RawHID connected");
            }
            else
            {
                ImGui::TextColored(ImVec4(255, 0, 0, 255), "Teensy 4.1 RawHID not connected");
            }

            static char serial[64] = "";
            static char vid[16] = "";
            static char pid[16] = "";
            static std::string last_serial;
            static std::string last_vid;
            static std::string last_pid;
            static int usage_page = 0;
            static int usage_id = 0;
            static int open_index = 0;
            static int timeout_ms = 0;
            static int reconnect_ms = 0;

            if (last_serial != config.teensy_hid_serial ||
                last_vid != config.teensy_hid_vid_filter ||
                last_pid != config.teensy_hid_pid_filter ||
                usage_page != config.teensy_hid_usage_page ||
                usage_id != config.teensy_hid_usage_id ||
                open_index != config.teensy_hid_open_index ||
                timeout_ms != config.teensy_hid_packet_timeout_ms ||
                reconnect_ms != config.teensy_hid_reconnect_interval_ms)
            {
                strncpy(serial, config.teensy_hid_serial.c_str(), sizeof(serial));
                strncpy(vid, config.teensy_hid_vid_filter.c_str(), sizeof(vid));
                strncpy(pid, config.teensy_hid_pid_filter.c_str(), sizeof(pid));
                serial[sizeof(serial) - 1] = '\0';
                vid[sizeof(vid) - 1] = '\0';
                pid[sizeof(pid) - 1] = '\0';
                last_serial = config.teensy_hid_serial;
                last_vid = config.teensy_hid_vid_filter;
                last_pid = config.teensy_hid_pid_filter;
                usage_page = config.teensy_hid_usage_page;
                usage_id = config.teensy_hid_usage_id;
                open_index = config.teensy_hid_open_index;
                timeout_ms = config.teensy_hid_packet_timeout_ms;
                reconnect_ms = config.teensy_hid_reconnect_interval_ms;
            }

            OverlayUI::InputTextRow("Serial", serial, sizeof(serial));
            OverlayUI::InputTextRow("VID filter", vid, sizeof(vid));
            OverlayUI::InputTextRow("PID filter", pid, sizeof(pid));
            OverlayUI::InputIntRow("Usage Page", &usage_page);
            OverlayUI::InputIntRow("Usage ID", &usage_id);
            OverlayUI::InputIntRow("Open Index", &open_index);
            OverlayUI::InputIntRow("Packet Timeout ms", &timeout_ms);
            OverlayUI::InputIntRow("Reconnect ms", &reconnect_ms);

            if (OverlayUI::ButtonRow("Teensy HID", "Save & Reconnect", "teensy_hid_save_reconnect"))
            {
                config.teensy_hid_serial = serial;
                config.teensy_hid_vid_filter = vid;
                config.teensy_hid_pid_filter = pid;
                config.teensy_hid_usage_page = usage_page;
                config.teensy_hid_usage_id = usage_id;
                config.teensy_hid_open_index = open_index;
                config.teensy_hid_packet_timeout_ms = timeout_ms;
                config.teensy_hid_reconnect_interval_ms = reconnect_ms;
                last_serial = config.teensy_hid_serial;
                last_vid = config.teensy_hid_vid_filter;
                last_pid = config.teensy_hid_pid_filter;
                OverlayConfig_MarkDirty();
                input_method_changed.store(true);
            }
        }
        else if (config.input_method == "RAZER")
        {
            if (razerControl && razerControl->isOpen())
            {
                ImGui::TextColored(ImVec4(0, 255, 0, 255), "Razer rzctl connected");
            }
            else
            {
                ImGui::TextColored(ImVec4(255, 0, 0, 255), "Razer rzctl not connected");
            }
            ImGui::Text("Requires rzctl.dll next to ai.exe.");
            ImGui::TextColored(ImVec4(255, 0, 0, 255), "Use at your own risk, the method is detected in some games.");
        }
        else if (config.input_method == "WIN32")
        {
            ImGui::TextColored(ImVec4(255, 255, 255, 255), "This is a standard mouse input method, it may not work in most games. Use GHUB, RAZER, ARDUINO, RP2350, TEENSY41, or TEENSY41_HID.");
            ImGui::TextColored(ImVec4(255, 0, 0, 255), "Use at your own risk, the method is detected in some games.");
        }
        else if (config.input_method == "KMBOX_NET")
        {
            static char ip[32] = "";
            static char port[8] = "";
            static char uuid[16] = "";
            static std::string last_ip;
            static std::string last_port;
            static std::string last_uuid;

            if (last_ip != config.kmbox_net_ip || last_port != config.kmbox_net_port || last_uuid != config.kmbox_net_uuid)
            {
                strncpy(ip, config.kmbox_net_ip.c_str(), sizeof(ip));
                strncpy(port, config.kmbox_net_port.c_str(), sizeof(port));
                strncpy(uuid, config.kmbox_net_uuid.c_str(), sizeof(uuid));
                ip[sizeof(ip) - 1] = '\0';
                port[sizeof(port) - 1] = '\0';
                uuid[sizeof(uuid) - 1] = '\0';
                last_ip = config.kmbox_net_ip;
                last_port = config.kmbox_net_port;
                last_uuid = config.kmbox_net_uuid;
            }

            OverlayUI::InputTextRow("IP", ip, sizeof(ip));
            OverlayUI::InputTextRow("Port", port, sizeof(port));
            OverlayUI::InputTextRow("UUID", uuid, sizeof(uuid));

            if (OverlayUI::ButtonRow("kmboxNet", "Save & Reconnect", "kmbox_net_save_reconnect"))
            {
                config.kmbox_net_ip = ip;
                config.kmbox_net_port = port;
                config.kmbox_net_uuid = uuid;
                last_ip = config.kmbox_net_ip;
                last_port = config.kmbox_net_port;
                last_uuid = config.kmbox_net_uuid;
                OverlayConfig_MarkDirty();
                input_method_changed.store(true);
            }

            bool kmboxNetConnected = false;
            {
                std::lock_guard<std::mutex> lock(inputDevicesMutex);
                KmboxNetConnection* device =
                    activeMouseInputOwner && std::string(activeMouseInputOwner->name()) == "KMBOX_NET"
                    ? activeMouseInputOwner->kmboxNet()
                    : nullptr;
                kmboxNetConnected = device && device->isOpen();
            }

            if (kmboxNetConnected)
            {
                ImGui::TextColored(ImVec4(0, 255, 0, 255), "kmboxNet connected");
            }
            else
            {
                ImGui::TextColored(ImVec4(255, 0, 0, 255), "kmboxNet not connected");
            }

            if (!kmboxNetConnected)
                ImGui::BeginDisabled();

            if (OverlayUI::ButtonRow("kmboxNet box", "Reboot box", "kmbox_net_reboot"))
            {
                std::lock_guard<std::mutex> lock(inputDevicesMutex);
                KmboxNetConnection* device =
                    activeMouseInputOwner && std::string(activeMouseInputOwner->name()) == "KMBOX_NET"
                    ? activeMouseInputOwner->kmboxNet()
                    : nullptr;
                if (device && device->isOpen())
                    device->reboot();
            }

            if (OverlayUI::ButtonRow("kmboxNet image", "Change image", "kmbox_net_image"))
            {
                std::lock_guard<std::mutex> lock(inputDevicesMutex);
                KmboxNetConnection* device =
                    activeMouseInputOwner && std::string(activeMouseInputOwner->name()) == "KMBOX_NET"
                    ? activeMouseInputOwner->kmboxNet()
                    : nullptr;
                if (device && device->isOpen())
                {
                    device->lcdColor(0);
                    device->lcdPicture(gImage_128x160);
                }
            }

            if (!kmboxNetConnected)
                ImGui::EndDisabled();
        }
        else if (config.input_method == "KMBOX_A")
        {
            static char pidvid[32] = "";
            static std::string last_pidvid;

            if (last_pidvid != config.kmbox_a_pidvid)
            {
                strncpy(pidvid, config.kmbox_a_pidvid.c_str(), sizeof(pidvid));
                pidvid[sizeof(pidvid) - 1] = '\0';
                last_pidvid = config.kmbox_a_pidvid;
            }

            OverlayUI::InputTextRow("PIDVID", pidvid, sizeof(pidvid));
            ImGui::TextDisabled("Format: PPPPVVVV (one field)");

            if (OverlayUI::ButtonRow("kmboxA", "Save & Reconnect", "kmbox_a_save_reconnect"))
            {
                config.kmbox_a_pidvid = pidvid;
                last_pidvid = config.kmbox_a_pidvid;
                OverlayConfig_MarkDirty();
                input_method_changed.store(true);
            }

            if (kmboxASerial && kmboxASerial->isOpen())
            {
                ImGui::TextColored(ImVec4(0, 255, 0, 255), "kmboxA connected");
            }
            else
            {
                ImGui::TextColored(ImVec4(255, 0, 0, 255), "kmboxA not connected");
            }
        }
        else if (config.input_method == "MAKCU")
        {
            const auto scanPorts = []()
            {
                std::vector<std::string> ports = makcu::SerialPort::getAvailablePorts();
                if (ports.empty())
                {
                    for (int i = 1; i <= 30; ++i)
                        ports.push_back("COM" + std::to_string(i));
                }
                ports.insert(ports.begin(), "COM0 (Auto)");
                return ports;
            };
            static std::vector<std::string> port_list = scanPorts();

            if (OverlayUI::ButtonRow("Makcu", "Scan Ports", "makcu_scan_ports"))
            {
                port_list = scanPorts();
            }


            std::vector<const char*> port_items;
            port_items.reserve(port_list.size());
            for (const auto& port : port_list)
            {
                port_items.push_back(port.c_str());
            }

            int port_index = 0;
            for (size_t i = 0; i < port_list.size(); ++i)
            {
                if (port_list[i] == config.makcu_port)
                {
                    port_index = static_cast<int>(i);
                    break;
                }
            }

            if (OverlayUI::ComboRow("Makcu Port", &port_index, port_items.data(), static_cast<int>(port_items.size())))
            {
                config.makcu_port = port_index == 0 ? "COM0" : port_list[port_index];
                OverlayConfig_MarkDirty();
                input_method_changed.store(true);
            }

            std::vector<int> baud_list = { 9600, 19200, 38400, 57600, 115200, 2000000, 4000000 };
            std::vector<std::string> baud_str_list;
            for (int b : baud_list) baud_str_list.push_back(std::to_string(b));

            std::vector<const char*> baud_items;
            baud_items.reserve(baud_list.size());
            for (const auto& baud : baud_str_list)
            {
                baud_items.push_back(baud.c_str());
            }

            int baud_index = 0;
            for (size_t i = 0; i < baud_list.size(); ++i)
            {
                if (baud_list[i] == config.makcu_baudrate)
                {
                    baud_index = static_cast<int>(i);
                    break;
                }
            }

            if (OverlayUI::ComboRow("Makcu Baudrate", &baud_index, baud_items.data(), static_cast<int>(baud_items.size())))
            {
                config.makcu_baudrate = baud_list[baud_index];
                OverlayConfig_MarkDirty();
                input_method_changed.store(true);
            }

            std::vector<std::string> firmware_list = { "Standard", "Medius" };
            std::vector<const char*> firmware_items;
            firmware_items.reserve(firmware_list.size());
            for (const auto& fw : firmware_list)
            {
                firmware_items.push_back(fw.c_str());
            }

            int firmware_index = 0;
            std::string configuredFirmware = config.makcu_firmware;
            std::transform(configuredFirmware.begin(), configuredFirmware.end(), configuredFirmware.begin(),
                [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
            for (size_t i = 0; i < firmware_list.size(); ++i)
            {
                std::string firmware = firmware_list[i];
                std::transform(firmware.begin(), firmware.end(), firmware.begin(),
                    [](unsigned char ch) { return static_cast<char>(std::tolower(ch)); });
                if (firmware == configuredFirmware)
                {
                    firmware_index = static_cast<int>(i);
                    break;
                }
            }

            if (OverlayUI::ComboRow("Makcu Firmware", &firmware_index, firmware_items.data(), static_cast<int>(firmware_items.size())))
            {
                config.makcu_firmware = firmware_list[firmware_index];
                OverlayConfig_MarkDirty();
                input_method_changed.store(true);
            }

            if (OverlayUI::CheckboxRow("Makcu Enable Keys", &config.makcu_enable_keys))
            {
                OverlayConfig_MarkDirty();
                input_method_changed.store(true);
            }

            bool makcuConnected = false;
            {
                std::lock_guard<std::mutex> lock(inputDevicesMutex);
                makcuConnected = makcuSerial && makcuSerial->isOpen();
            }

            if (makcuConnected)
            {
                if (OverlayUI::ButtonRow("Makcu", "Test Move", "makcu_test_move"))
                {
                    std::lock_guard<std::mutex> lock(inputDevicesMutex);
                    if (makcuSerial && makcuSerial->isOpen())
                        makcuSerial->testMove();
                }
                ImGui::TextColored(ImVec4(0, 255, 0, 255), "Makcu connected");
            }
            else
            {
                ImGui::TextColored(ImVec4(255, 0, 0, 255), "Makcu not connected");
            }
        }

        OverlayUI::EndSection();
    }

}
