#pragma once

#include "config.h"
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>

inline void smartConfigPersistence()
{
    namespace fs = std::filesystem;
    const auto directory = fs::path("smart_config_test_" +
        std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directory(directory);
    struct Cleanup
    {
        fs::path path;
        ~Cleanup() { std::error_code error; fs::remove_all(path, error); }
    } cleanup{directory};
    auto check = [](bool condition, const char* message) {
        if (!condition) throw std::runtime_error(message);
    };
    const auto path = directory / "config.ini";
    Config settings{};
    check(settings.loadConfig(path.string()), "Could not create smart config");
    check(!settings.smart_control_mode && settings.smart_profile_mode == 0 &&
        settings.smart_pd_ff_enabled && settings.smart_ego_motion_enabled &&
        settings.smart_auto_delay_enabled && settings.smart_adaptive_kalman_enabled &&
        settings.smart_dynamic_deadzone_enabled && settings.smart_esp32_inverse_enabled,
        "Incorrect smart control defaults");
    check(settings.smart_profile_makcu.actuator_delay_ms == 18.0f &&
        settings.smart_profile_makcu.velocity_feedforward == 0.85f &&
        settings.smart_profile_makcu.vertical_ff_scale == 0.5f &&
        settings.smart_profile_makcu.error_damping == 0.15f &&
        settings.smart_profile_makcu.kalman_nis_gain == 0.35f &&
        settings.smart_profile_makcu.moving_deadzone_scale == 0.35f &&
        settings.smart_profile_esp32.actuator_delay_ms == 26.0f &&
        settings.smart_profile_esp32.velocity_feedforward == 0.95f &&
        settings.smart_profile_esp32.vertical_ff_scale == 0.6f &&
        settings.smart_profile_esp32.error_damping == 0.2f &&
        settings.smart_profile_esp32.kalman_nis_gain == 0.45f &&
        settings.smart_profile_esp32.moving_deadzone_scale == 0.45f,
        "Incorrect smart profile defaults");

    settings.smart_control_mode = true;
    settings.smart_profile_mode = 1;
    settings.smart_pd_ff_enabled = false;
    settings.smart_ego_motion_enabled = true;
    settings.smart_auto_delay_enabled = false;
    settings.smart_adaptive_kalman_enabled = true;
    settings.smart_dynamic_deadzone_enabled = false;
    settings.smart_esp32_inverse_enabled = true;
    settings.smart_profile_makcu = {11.125f, 0.72f, 0.32f, 0.12f, 0.42f, 0.22f};
    settings.smart_profile_esp32 = {33.25f, 1.12f, 1.22f, 0.62f, 1.42f, 0.82f};
    check(settings.saveConfig(), "Could not save smart config");
    Config loaded{};
    check(loaded.loadConfig(path.string()), "Could not reload smart config");
    check(loaded.smart_control_mode && loaded.smart_profile_mode == 1 &&
        !loaded.smart_pd_ff_enabled && loaded.smart_ego_motion_enabled &&
        !loaded.smart_auto_delay_enabled && loaded.smart_adaptive_kalman_enabled &&
        !loaded.smart_dynamic_deadzone_enabled && loaded.smart_esp32_inverse_enabled,
        "Smart switches did not persist independently");
    const auto same = [](const SmartDeviceProfile& a, const SmartDeviceProfile& b) {
        return a.actuator_delay_ms == b.actuator_delay_ms &&
            a.velocity_feedforward == b.velocity_feedforward &&
            a.vertical_ff_scale == b.vertical_ff_scale && a.error_damping == b.error_damping &&
            a.kalman_nis_gain == b.kalman_nis_gain && a.moving_deadzone_scale == b.moving_deadzone_scale;
    };
    check(same(loaded.smart_profile_makcu, settings.smart_profile_makcu) &&
        same(loaded.smart_profile_esp32, settings.smart_profile_esp32),
        "Smart profiles were overwritten or lost precision");
    Config previous = loaded;
    loaded.smart_esp32_inverse_enabled = false;
    check(!loaded.sameInputDeviceSettings(previous), "Reload did not detect inverse setting change");
    loaded = previous;
    loaded.smart_control_mode = false;
    check(!loaded.sameInputDeviceSettings(previous), "Reload did not detect smart master change");
    loaded = previous;
    loaded.input_method = "ESP32";
    check(&loaded.activeSmartProfile() == &loaded.smart_profile_makcu, "Explicit MAKCU profile ignored");
    loaded.smart_profile_mode = 0;
    check(&loaded.activeSmartProfile() == &loaded.smart_profile_esp32, "Auto ESP32 profile ignored");
    loaded.input_method = "MAKCU";
    check(&loaded.activeSmartProfile() == &loaded.smart_profile_makcu, "Auto MAKCU profile ignored");
    loaded.smart_profile_mode = 2;
    check(&loaded.activeSmartProfile() == &loaded.smart_profile_esp32, "Explicit ESP32 profile ignored");
    loaded.smart_profile_makcu.actuator_delay_ms = 87.0f;
    check(loaded.smart_profile_esp32.actuator_delay_ms == 33.25f, "Profile edits are not isolated");

    { std::ofstream file(path); file << "smart_profile_mode = 9\n"
        << "smart_profile_makcu_actuator_delay_ms = 151\n"
        << "smart_profile_makcu_velocity_feedforward = -1\n"
        << "smart_profile_makcu_vertical_ff_scale = 2\n"
        << "smart_profile_makcu_error_damping = -1\n"
        << "smart_profile_makcu_kalman_nis_gain = 3\n"
        << "smart_profile_makcu_moving_deadzone_scale = 0\n"
        << "smart_profile_esp32_velocity_feedforward = nan\n"; }
    check(loaded.loadConfig(path.string()) && !loaded.smart_control_mode &&
        loaded.smart_profile_mode == 2 && loaded.smart_pd_ff_enabled &&
        loaded.smart_profile_makcu.actuator_delay_ms == 150.0f &&
        loaded.smart_profile_makcu.velocity_feedforward == 0.0f &&
        loaded.smart_profile_makcu.vertical_ff_scale == 1.5f &&
        loaded.smart_profile_makcu.error_damping == 0.0f &&
        loaded.smart_profile_makcu.kalman_nis_gain == 2.0f &&
        loaded.smart_profile_makcu.moving_deadzone_scale == 0.1f &&
        loaded.smart_profile_esp32.velocity_feedforward == 0.95f,
        "Smart config defaults, finite fallback, or ranges are incorrect");
    loaded.smart_control_mode = true;
    loaded.smart_profile_makcu.actuator_delay_ms = 1;
    check(loaded.reloadApplicationSettings(path.string()) && !loaded.smart_control_mode &&
        loaded.smart_profile_makcu.actuator_delay_ms == 150.0f,
        "Application settings reload omitted smart settings");
}

inline void configSmartControlPersists()
{
    namespace fs = std::filesystem;
    const auto directory = fs::path("config_smart_control_test_" +
        std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directory(directory);
    struct Cleanup
    {
        fs::path path;
        ~Cleanup() { std::error_code error; fs::remove_all(path, error); }
    } cleanup{directory};
    const auto check = [](bool condition, const char* message) {
        if (!condition) throw std::runtime_error(message);
    };
    const auto path = directory / "config.ini";
    Config settings{};
    const auto defaults = [&] {
        return !settings.smart_control_mode && settings.smart_esp32_inverse_enabled &&
            settings.smart_profile_makcu.actuator_delay_ms == 18.0f &&
            settings.smart_profile_esp32.actuator_delay_ms == 26.0f;
    };
    check(defaults() && settings.loadConfig(path.string()) && defaults(), "Smart control defaults are incorrect");
    { std::ofstream file(path); file << "capture_fps = 60\n"; }
    settings.smart_control_mode = true;
    settings.smart_esp32_inverse_enabled = false;
    check(settings.loadConfig(path.string()) && defaults(), "Old config did not receive smart control defaults");
    {
        std::ofstream file(path);
        file << "smart_control_mode = true\nsmart_actuator_delay_ms = 57.125\n"
                "smart_velocity_feedforward = 1.375\nsmart_error_damping = 0.625\n"
                "smart_kalman_nis_gain = 1.125\nsmart_esp32_inverse_curve = false\n";
    }
    const auto migrated = [](const SmartDeviceProfile& profile) {
        return profile.actuator_delay_ms == 57.125f && profile.velocity_feedforward == 1.375f &&
            profile.error_damping == 0.625f && profile.kalman_nis_gain == 1.125f;
    };
    check(settings.loadConfig(path.string()) && settings.smart_control_mode &&
        !settings.smart_esp32_inverse_enabled && migrated(settings.smart_profile_makcu) &&
        migrated(settings.smart_profile_esp32) &&
        settings.smart_profile_makcu.vertical_ff_scale == 0.5f &&
        settings.smart_profile_esp32.vertical_ff_scale == 0.6f,
        "Legacy smart control settings did not migrate to both profiles");
    check(settings.saveConfig() && settings.loadConfig(path.string()) &&
        settings.smart_control_mode && !settings.smart_esp32_inverse_enabled &&
        migrated(settings.smart_profile_makcu) && migrated(settings.smart_profile_esp32),
        "Migrated smart control settings did not round-trip");
    {
        std::ofstream file(path);
        file << "smart_actuator_delay_ms = -1\nsmart_velocity_feedforward = 3\n"
                "smart_error_damping = -2\nsmart_kalman_nis_gain = 4\n"
                "smart_esp32_inverse_curve = false\nsmart_esp32_inverse_enabled = true\n"
                "smart_profile_makcu_actuator_delay_ms = 42\n"
                "smart_profile_esp32_velocity_feedforward = 0.75\n";
    }
    check(settings.loadConfig(path.string()) && settings.smart_esp32_inverse_enabled &&
        settings.smart_profile_makcu.actuator_delay_ms == 42.0f &&
        settings.smart_profile_esp32.actuator_delay_ms == 0.0f &&
        settings.smart_profile_makcu.velocity_feedforward == 2.0f &&
        settings.smart_profile_esp32.velocity_feedforward == 0.75f &&
        settings.smart_profile_makcu.error_damping == 0.0f &&
        settings.smart_profile_esp32.error_damping == 0.0f &&
        settings.smart_profile_makcu.kalman_nis_gain == 2.0f &&
        settings.smart_profile_esp32.kalman_nis_gain == 2.0f,
        "Profile precedence or legacy smart control bounds were not enforced");
    { std::ofstream file(path); file << "smart_actuator_delay_ms = nan\n"
        "smart_profile_makcu_actuator_delay_ms = nan\n"
        "smart_esp32_inverse_curve = true\nsmart_esp32_inverse_enabled = false\n"; }
    check(settings.loadConfig(path.string()) && !settings.smart_esp32_inverse_enabled &&
        settings.smart_profile_makcu.actuator_delay_ms == 18.0f &&
        settings.smart_profile_esp32.actuator_delay_ms == 22.0f,
        "Invalid profile or legacy values did not use their respective defaults");
}

inline void configBackupAndRestore()
{
    namespace fs = std::filesystem;
    const auto directory = fs::path("config_backup_test_" +
        std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directory(directory);
    struct Cleanup
    {
        fs::path path;
        ~Cleanup() { std::error_code error; fs::remove_all(path, error); }
    } cleanup{directory};
    auto check = [](bool condition, const char* message) {
        if (!condition) throw std::runtime_error(message);
    };
    auto read = [](const fs::path& path) {
        std::ifstream file(path, std::ios::binary);
        return std::string(std::istreambuf_iterator<char>(file), {});
    };
    const auto path = directory / "custom.ini";
    const auto backup = directory / "custom.bak";
    Config settings{};
    check(settings.loadConfig(path.string()), "Could not create initial config");
    const auto original = read(path);
    const auto fresh = directory / "fresh.ini";
    check(settings.saveConfigWithBackup(fresh.string()) && !fs::exists(directory / "fresh.bak"),
        "First save unexpectedly created a backup");
    settings.capture_fps = 47;
    check(settings.saveConfigWithBackup(), "Explicit save failed");
    check(read(backup) == original, "Backup did not contain previous config");
    settings.capture_fps = 65;
    check(settings.saveConfig(), "Autosave failed");
    check(read(backup) == original, "Autosave changed backup");
    check(settings.restoreConfigBackup(), "Restore failed");
    check(read(path) == original && settings.capture_fps == 120, "Restore did not restore disk and memory");
    check(read(backup) == original, "Restore changed backup");
    settings.capture_fps = 77;
    check(settings.saveConfig() && read(path) != original, "Restore lost the active config path");

    fs::remove(path);
    fs::create_directory(path);
    check(!settings.restoreConfigBackup() && settings.capture_fps == 77 && fs::is_directory(path),
        "Failed restore changed memory or destination");
    fs::remove(path);
    check(settings.saveConfig(), "Could not recreate config after failed restore");
    fs::remove(backup);
    const auto before = read(path);
    check(!settings.restoreConfigBackup() && settings.capture_fps == 77 && read(path) == before,
        "Missing backup changed config");
    check(!fs::exists(backup), "Missing backup was created");
    { std::ofstream file(backup); file << "capture_fps = 55\nthis is not an ini setting\n"; }
    check(!settings.restoreConfigBackup() && settings.capture_fps == 77 && read(path) == before,
        "Malformed backup changed config");
    { std::ofstream file(backup); file << "capture_fps = not-a-number\n"; }
    check(!settings.restoreConfigBackup() && settings.capture_fps == 77 && read(path) == before,
        "Invalid backup value changed config");
    { std::ofstream file(path); file << "not a config line\n"; }
    const auto malformedBackup = read(backup);
    check(!settings.saveConfigWithBackup() && read(backup) == malformedBackup,
        "Invalid existing config overwrote backup");
    fs::remove(backup);
    fs::create_directory(backup);
    { std::ofstream file(path, std::ios::binary); file << original; }
    check(read(path) == original, "Could not restore original config for backup failure test");
    check(!settings.saveConfigWithBackup() && read(path) == original,
        "Backup write failure changed config");
}

inline void configBackendPersists()
{
    namespace fs = std::filesystem;
    const auto directory = fs::path("config_backend_test_" +
        std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directory(directory);
    struct Cleanup
    {
        fs::path path;
        ~Cleanup() { std::error_code error; fs::remove_all(path, error); }
    } cleanup{directory};
    auto check = [](bool condition, const char* message) {
        if (!condition) throw std::runtime_error(message);
    };
    const auto path = directory / "config.ini";
    Config settings{};
    check(settings.loadConfig(path.string()), "Could not create backend test config");
#ifdef USE_CUDA
    settings.backend = "CPU";
    check(settings.saveConfig() && settings.loadConfig(path.string()) && settings.backend == "TRT",
        "CUDA config did not retain the TRT backend");
#else
    settings.backend = "CPU";
    check(settings.saveConfig() && settings.loadConfig(path.string()) && settings.backend == "CPU",
        "CPU backend did not survive a config reload");
    settings.backend = "DML";
    check(settings.saveConfig() && settings.loadConfig(path.string()) && settings.backend == "DML",
        "DML backend did not survive a config reload");
    { std::ofstream file(path); file << "backend = invalid\n"; }
    check(settings.loadConfig(path.string()) && settings.backend == "DML",
        "Invalid backend did not fall back to DML");
    { std::ofstream file(path); file << "capture_fps = 60\n"; }
    check(settings.loadConfig(path.string()) && settings.backend == "DML",
        "Missing backend did not fall back to DML");
#endif
}

inline void configBaselineSurvivesAutosaves()
{
    namespace fs = std::filesystem;
    const auto directory = fs::path("config_baseline_test_" +
        std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directory(directory);
    struct Cleanup
    {
        fs::path path;
        ~Cleanup() { std::error_code error; fs::remove_all(path, error); }
    } cleanup{directory};
    auto check = [](bool condition, const char* message) {
        if (!condition) throw std::runtime_error(message);
    };
    auto read = [](const fs::path& path) {
        std::ifstream file(path, std::ios::binary);
        return std::string(std::istreambuf_iterator<char>(file), {});
    };
    const auto path = directory / "config.ini";
    const auto backup = directory / "config.bak";
    Config settings{};
    check(settings.loadConfig(path.string()), "Could not create baseline test config");
    const auto original = read(path);
    { std::ofstream file(backup); file << "old backup"; }
    Config::SaveBaseline baseline;
    check(settings.captureSaveBaseline(baseline), "Could not capture pre-edit baseline");
    settings.capture_fps = 40;
    check(settings.saveConfigWithBaseline(baseline), "First autosave failed");
    settings.capture_fps = 50;
    check(settings.saveConfigWithBaseline(baseline), "Second autosave failed");
    check(read(backup) == "old backup", "Autosave replaced backup");
    check(!settings.saveConfigWithBaseline(baseline, (directory / "other.ini").string()),
        "Baseline accepted a different config path");
    fs::remove(backup);
    fs::create_directory(backup);
    check(!settings.saveConfigWithBackup(baseline), "Explicit save ignored backup failure");
    fs::remove(backup);
    check(settings.saveConfigWithBackup(baseline), "Explicit save with baseline failed");
    check(read(backup) == original, "Explicit save did not back up the pre-autosave state");
    check(settings.restoreConfigBackup() && settings.capture_fps == 120 && read(path) == original,
        "Rollback did not restore the pre-autosave state");

    fs::remove(path);
    { std::ofstream file(backup); file << "old backup"; }
    Config::SaveBaseline missing;
    check(settings.captureSaveBaseline(missing), "Could not capture a missing baseline");
    check(settings.saveConfigWithBaseline(missing), "Autosave of new config failed");
    check(settings.saveConfigWithBackup(missing) && read(backup) == "old backup",
        "First explicit save replaced an unrelated backup");
}

inline void configFailedSavePreservesBackup()
{
    namespace fs = std::filesystem;
    const auto directory = fs::path("config_transaction_test_" +
        std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directory(directory);
    struct Cleanup
    {
        fs::path path;
        ~Cleanup() { std::error_code error; fs::remove_all(path, error); }
    } cleanup{directory};
    auto check = [](bool condition, const char* message) {
        if (!condition) throw std::runtime_error(message);
    };
    auto read = [](const fs::path& path) {
        std::ifstream file(path, std::ios::binary);
        return std::string(std::istreambuf_iterator<char>(file), {});
    };
    const auto path = directory / "config.ini";
    const auto backup = directory / "config.bak";
    Config settings{};
    check(settings.loadConfig(path.string()), "Could not create transaction test config");
    Config::SaveBaseline baseline;
    check(settings.captureSaveBaseline(baseline), "Could not capture transaction baseline");
    { std::ofstream file(backup); file << "previous checkpoint"; }
    fs::remove(path);
    fs::create_directory(path);
    settings.capture_fps = 33;
    check(!settings.saveConfigWithBackup(baseline), "Save unexpectedly replaced a directory");
    check(read(backup) == "previous checkpoint", "Failed save destroyed the previous checkpoint");
    fs::remove(backup);
    check(!settings.saveConfigWithBackup(baseline) && !fs::exists(backup),
        "Failed save left a backup where none existed");
    fs::remove(path);
    check(settings.saveConfigWithBackup(baseline), "Could not retry after failed save");
    check(settings.restoreConfigBackup() && settings.capture_fps == 120,
        "Retry did not preserve the captured baseline");
}

inline void esp32SettingsPersistAndRestore()
{
    namespace fs = std::filesystem;
    const auto directory = fs::path("config_esp32_test_" +
        std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    fs::create_directory(directory);
    struct Cleanup
    {
        fs::path path;
        ~Cleanup() { std::error_code error; fs::remove_all(path, error); }
    } cleanup{directory};
    auto check = [](bool condition, const char* message) {
        if (!condition) throw std::runtime_error(message);
    };
    Config direct;
    check(direct.esp32_com_port == "Auto" && direct.esp32_baud_rate == 921600 &&
        !direct.esp32_mouse_mode && direct.esp32_stick_deadzone == 4 &&
        direct.esp32_stick_gain == 100 && direct.esp32_ema_smoothing == 25 &&
        direct.esp32_response_curve == 0 && direct.esp32_min_output_boost == 0 &&
        direct.esp32_max_step_clamp == 127 && !direct.esp32_rapid_fire &&
        direct.esp32_burst_ms == 40 && direct.esp32_activation_button == 1 &&
        direct.esp32_auto_reconnect,
        "Direct Config construction left ESP32 settings uninitialized");
    const auto path = directory / "config.ini";
    Config settings{};
    check(settings.loadConfig(path.string()), "Could not create ESP32 settings config");
    check(settings.esp32_com_port == "Auto" && settings.esp32_baud_rate == 921600 &&
        !settings.esp32_mouse_mode && settings.esp32_stick_deadzone == 4 &&
        settings.esp32_stick_gain == 100 && settings.esp32_ema_smoothing == 25 &&
        settings.esp32_response_curve == 0 && settings.esp32_min_output_boost == 0 &&
        settings.esp32_max_step_clamp == 127 && !settings.esp32_rapid_fire &&
        settings.esp32_burst_ms == 40 && settings.esp32_activation_button == 1 &&
        settings.esp32_auto_reconnect, "ESP32 settings defaults differ from the bridge defaults");

    settings.esp32_com_port = "COM7";
    settings.esp32_baud_rate = 460800;
    settings.esp32_mouse_mode = true;
    settings.esp32_stick_deadzone = 12;
    settings.esp32_stick_gain = 180;
    settings.esp32_ema_smoothing = 60;
    settings.esp32_response_curve = 2;
    settings.esp32_min_output_boost = 10;
    settings.esp32_max_step_clamp = 96;
    settings.esp32_rapid_fire = true;
    settings.esp32_burst_ms = 120;
    settings.esp32_activation_button = 5;
    settings.esp32_auto_reconnect = false;
    check(settings.saveConfig(path.string()), "Could not save ESP32 settings");
    Config loaded{};
    check(loaded.loadConfig(path.string()) &&
        loaded.esp32_com_port == "COM7" && loaded.esp32_baud_rate == 460800 &&
        loaded.esp32_mouse_mode && loaded.esp32_stick_deadzone == 12 &&
        loaded.esp32_stick_gain == 180 && loaded.esp32_ema_smoothing == 60 &&
        loaded.esp32_response_curve == 2 && loaded.esp32_min_output_boost == 10 &&
        loaded.esp32_max_step_clamp == 96 && loaded.esp32_rapid_fire &&
        loaded.esp32_burst_ms == 120 && loaded.esp32_activation_button == 5 &&
        !loaded.esp32_auto_reconnect, "ESP32 settings did not survive a config reload");

    Config::SaveBaseline baseline;
    check(loaded.captureSaveBaseline(baseline, path.string()), "Could not capture ESP32 backup baseline");
    loaded.esp32_com_port = "COM9";
    loaded.esp32_stick_gain = 25;
    loaded.esp32_auto_reconnect = true;
    check(loaded.saveConfigWithBackup(baseline, path.string()) &&
        loaded.restoreConfigBackup(path.string()) &&
        loaded.esp32_com_port == "COM7" && loaded.esp32_stick_gain == 180 &&
        !loaded.esp32_auto_reconnect,
        "ESP32 settings were not restored with the config backup");

    { std::ofstream legacy(path); legacy << "capture_fps = 60\n"; }
    check(loaded.loadConfig(path.string()) &&
        loaded.esp32_com_port == "Auto" && loaded.esp32_baud_rate == 921600 &&
        !loaded.esp32_mouse_mode && loaded.esp32_stick_deadzone == 4 &&
        loaded.esp32_stick_gain == 100 && loaded.esp32_ema_smoothing == 25 &&
        loaded.esp32_response_curve == 0 && loaded.esp32_min_output_boost == 0 &&
        loaded.esp32_max_step_clamp == 127 && !loaded.esp32_rapid_fire &&
        loaded.esp32_burst_ms == 40 && loaded.esp32_activation_button == 1 &&
        loaded.esp32_auto_reconnect,
        "A legacy config without ESP32 keys did not load compatible defaults");

    { std::ofstream invalid(path); invalid << "esp32_stick_deadzone = 99\n"
        "esp32_stick_gain = 0\nesp32_activation_button = 9\n"; }
    check(loaded.loadConfig(path.string()) && loaded.esp32_stick_deadzone == 30 &&
        loaded.esp32_stick_gain == 10 && loaded.esp32_activation_button == 8,
        "Out-of-range ESP32 settings were not clamped");
}
