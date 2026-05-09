#pragma once

#include "Types.h"

#include <atomic>
#include <chrono>
#include <functional>
#include <iosfwd>
#include <thread>

/// Stores one telemetry snapshot emitted by the rover.
struct TelemetryStream
{
    double timeSeconds = 0.0;
    double x = 0.0;
    double y = 0.0;
    double batteryPercent = 100.0;
    RoverState state = RoverState::Idle;
    double lidarMinDistance = 0.0;
    double tiltDegrees = 0.0;
};

/// Streams rover telemetry on a background thread.
class TelemetryLogger
{
public:
    /// Creates a telemetry logger around a snapshot provider.
    /// @param provider Function that returns the latest telemetry snapshot.
    /// @param output Stream to receive formatted telemetry lines.
    /// @param interval Time between emitted telemetry lines.
    TelemetryLogger(std::function<TelemetryStream()> provider,
                    std::ostream& output,
                    std::chrono::milliseconds interval);

    /// Stops the logger thread before destruction.
    /// @return Nothing.
    ~TelemetryLogger();

    /// Starts the background telemetry loop.
    /// @return Nothing.
    void start();

    /// Stops the background telemetry loop.
    /// @return Nothing.
    void stop();

private:
    /// Runs the logger loop while the logger is active.
    /// @return Nothing.
    void run();

    std::function<TelemetryStream()> provider_;
    std::ostream& output_;
    std::chrono::milliseconds interval_;
    std::atomic<bool> running_{false};
    std::thread worker_;
};
