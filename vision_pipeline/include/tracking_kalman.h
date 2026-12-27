#pragma once

#include <algorithm>
#include <cmath>
#include <utility>

namespace tracking
{
struct trackingKalmanSettings
{
    bool enabled = true;
    double process_noise_position = 40.0;
    double process_noise_velocity = 1800.0;
    double measurement_noise = 35.0;
    double velocity_damping = 0.08;
    double max_velocity = 20000.0;
    int warmup_frames = 2;
    bool adaptive_nis_enabled = false;
    double adaptive_nis_gain = 0.35;
    double adaptive_nis_ema_alpha = 0.25;
    double tracker_smoothing_hint = 0.0;
};

struct trackingKalmanTelemetry
{
    bool initialized = false;
    bool enabled = true;
    double dt = 0.0;
    int warmup_remaining = 0;
    bool prediction_ready = false;

    double measurement_x = 0.0;
    double measurement_y = 0.0;
    double estimate_x = 0.0;
    double estimate_y = 0.0;
    double predicted_x = 0.0;
    double predicted_y = 0.0;
    double velocity_x = 0.0;
    double velocity_y = 0.0;
    double innovation_x = 0.0;
    double innovation_y = 0.0;
};

class trackingKalman2D
{
public:
    trackingKalman2D() = default;

    void setSettings(const trackingKalmanSettings& settings)
    {
        if (settings_.adaptive_nis_enabled != settings.adaptive_nis_enabled)
            nisEma_ = 2.0;
        settings_ = clampSettings(settings);
        warmupRemaining_ = std::clamp(warmupRemaining_, 0, settings_.warmup_frames);
    }

    const trackingKalmanSettings& settings() const
    {
        return settings_;
    }

    void reset()
    {
        xAxis_ = AxisState();
        yAxis_ = AxisState();
        initialized_ = false;
        hasLastMeasurement_ = false;
        warmupRemaining_ = settings_.warmup_frames;
        nisEma_ = 2.0;
    }

    bool initialized() const
    {
        return initialized_;
    }

    std::pair<double, double> position() const
    {
        return { xAxis_.position, yAxis_.position };
    }

    std::pair<double, double> velocity() const
    {
        return { xAxis_.velocity, yAxis_.velocity };
    }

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

        double innovationX;
        double innovationY;
        if (settings_.adaptive_nis_enabled)
        {
            predictAxisState(xAxis_, clampedDt, 0.0);
            predictAxisState(yAxis_, clampedDt, 0.0);
            innovationX = measurementX - xAxis_.position;
            innovationY = measurementY - yAxis_.position;
            const double sx = std::max(1e-9, xAxis_.p00 + settings_.measurement_noise);
            const double sy = std::max(1e-9, yAxis_.p00 + settings_.measurement_noise);
            const double nis = innovationX * innovationX / sx + innovationY * innovationY / sy;
            const double alpha = settings_.adaptive_nis_ema_alpha;
            nisEma_ = (1.0 - alpha) * nisEma_ + alpha * nis;
            const double threshold = 2.5 / (1.0 + 0.5 * settings_.tracker_smoothing_hint);
            const double multiplier = std::clamp(
                1.0 + settings_.adaptive_nis_gain * std::max(0.0, nisEma_ - threshold),
                1.0, 50000.0 / settings_.process_noise_velocity);
            const double growth = settings_.process_noise_velocity * multiplier * clampedDt;
            xAxis_.p11 += growth;
            yAxis_.p11 += growth;
            correctAxis(xAxis_, innovationX);
            correctAxis(yAxis_, innovationY);
            stabilizeCovariance(xAxis_);
            stabilizeCovariance(yAxis_);
        }
        else
        {
            innovationX = updateAxis(xAxis_, measurementX, clampedDt);
            innovationY = updateAxis(yAxis_, measurementY, clampedDt);
        }

        lastMeasurementX_ = measurementX;
        lastMeasurementY_ = measurementY;
        hasLastMeasurement_ = true;

        telemetry = buildTelemetry(measurementX, measurementY, innovationX, innovationY, lookahead);
        telemetry.dt = clampedDt;
        return telemetry;
    }

private:
    struct AxisState
    {
        double position = 0.0;
        double velocity = 0.0;
        double p00 = 150.0;
        double p01 = 0.0;
        double p10 = 0.0;
        double p11 = 700.0;
    };

    static trackingKalmanSettings clampSettings(const trackingKalmanSettings& in)
    {
        trackingKalmanSettings out = in;
        out.process_noise_position = std::clamp(out.process_noise_position, 1e-4, 5000.0);
        out.process_noise_velocity = std::clamp(out.process_noise_velocity, 1e-4, 50000.0);
        out.measurement_noise = std::clamp(out.measurement_noise, 1e-4, 5000.0);
        out.velocity_damping = std::clamp(out.velocity_damping, 0.0, 3.0);
        out.max_velocity = std::clamp(out.max_velocity, 100.0, 60000.0);
        out.warmup_frames = std::clamp(out.warmup_frames, 0, 20);
        out.adaptive_nis_gain = std::isfinite(out.adaptive_nis_gain) ? std::max(0.0, out.adaptive_nis_gain) : 0.35;
        out.adaptive_nis_ema_alpha = std::isfinite(out.adaptive_nis_ema_alpha) ? std::clamp(out.adaptive_nis_ema_alpha, 0.0, 1.0) : 0.25;
        out.tracker_smoothing_hint = std::isfinite(out.tracker_smoothing_hint) ? std::max(0.0, out.tracker_smoothing_hint) : 0.0;
        return out;
    }

    static double clampAbs(double value, double maxAbs)
    {
        return std::clamp(value, -maxAbs, maxAbs);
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
        nisEma_ = 2.0;
    }

    double updateAxis(AxisState& axis, double measurement, double dt)
    {
        predictAxisState(axis, dt, settings_.process_noise_velocity);
        const double innovation = measurement - axis.position;
        correctAxis(axis, innovation);
        return innovation;
    }

    void predictAxisState(AxisState& axis, double dt, double velocityNoise)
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
        axis.p11 = oldP11 + velocityNoise * dt;
    }

    void correctAxis(AxisState& axis, double innovation)
    {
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

    }

    static void stabilizeCovariance(AxisState& axis)
    {
        axis.p00 = std::max(1e-9, axis.p00);
        axis.p11 = std::max(1e-9, axis.p11);
        if (axis.p00 * axis.p11 - axis.p01 * axis.p10 < 1e-12)
        {
            axis.p00 += 1e-6;
            axis.p11 += 1e-6;
        }
    }

    trackingKalmanTelemetry buildTelemetry(
        double measurementX,
        double measurementY,
        double innovationX,
        double innovationY,
        double lookaheadSec)
    {
        trackingKalmanTelemetry telemetry;
        telemetry.initialized = initialized_;
        telemetry.enabled = settings_.enabled;
        telemetry.warmup_remaining = warmupRemaining_;
        telemetry.measurement_x = measurementX;
        telemetry.measurement_y = measurementY;
        telemetry.estimate_x = xAxis_.position;
        telemetry.estimate_y = yAxis_.position;
        telemetry.velocity_x = xAxis_.velocity;
        telemetry.velocity_y = yAxis_.velocity;
        telemetry.innovation_x = innovationX;
        telemetry.innovation_y = innovationY;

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
    }

private:
    trackingKalmanSettings settings_{};
    AxisState xAxis_{};
    AxisState yAxis_{};
    bool initialized_ = false;
    bool hasLastMeasurement_ = false;
    int warmupRemaining_ = 0;
    double lastMeasurementX_ = 0.0;
    double lastMeasurementY_ = 0.0;
    double nisEma_ = 2.0;
};
} // namespace tracking
