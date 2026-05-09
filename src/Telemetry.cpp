#include "Telemetry.h"

#include <iomanip>
#include <iostream>
#include <utility>

/// Creates a telemetry logger around a snapshot provider.
/// @param provider Function that returns the latest telemetry snapshot.
/// @param output Stream to receive formatted telemetry lines.
/// @param interval Time between emitted telemetry lines.
TelemetryLogger::TelemetryLogger(std::function<TelemetryStream()> provider,
                                 std::ostream& output,
                                 std::chrono::milliseconds interval)
    : provider_(std::move(provider)),
      output_(output),
      interval_(interval)
{
}

/// Stops the logger thread before destruction.
/// @return Nothing.
TelemetryLogger::~TelemetryLogger()
{
    stop();
}

/// Starts the background telemetry loop.
/// @return Nothing.
void TelemetryLogger::start()
{
    if (running_)
    {
        return;
    }

    running_ = true;
    worker_ = std::thread(&TelemetryLogger::run, this);
}

/// Stops the background telemetry loop.
/// @return Nothing.
void TelemetryLogger::stop()
{
    running_ = false;
    if (worker_.joinable())
    {
        worker_.join();
    }
}

/// Runs the logger loop while the logger is active.
/// @return Nothing.
void TelemetryLogger::run()
{
    while (running_)
    {
        const TelemetryStream telemetry = provider_();
        output_ << std::fixed << std::setprecision(1)
                << "[" << telemetry.timeSeconds << "s] | "
                << "[COORD: " << telemetry.x << "," << telemetry.y << "] | "
                << "[BATT: " << telemetry.batteryPercent << "%] | "
                << "[STATE: " << roverStateToString(telemetry.state) << "] | "
                << "[SENSOR: " << telemetry.lidarMinDistance << "m] | "
                << "[TILT: " << telemetry.tiltDegrees << "deg]"
                << std::endl;

        std::this_thread::sleep_for(interval_);
    }
}
