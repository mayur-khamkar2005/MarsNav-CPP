#pragma once

#include "MapManager.h"
#include "Navigation.h"
#include "Sensors.h"
#include "Telemetry.h"
#include "Types.h"

#include <mutex>
#include <optional>
#include <vector>

/// Coordinates rover state, scanning, movement, battery, and replanning behavior.
class Rover
{
public:
    /// Creates a rover at a start coordinate on a shared map.
    /// @param map Map manager used by navigation and sensors.
    /// @param start Initial rover grid coordinate.
    /// @param scanRadius Radius used to update the fog-of-war visibility mask.
    Rover(MapManager& map, Point start, int scanRadius);

    /// Accepts a new mission target and enters the scanning state.
    /// @param target Desired destination coordinate.
    void acceptTarget(Point target);

    /// Advances rover simulation by one time step.
    /// @param deltaTimeSeconds Simulation time step in seconds.
    /// @param currentTimeSeconds Current simulation timestamp.
    void update(double deltaTimeSeconds, double currentTimeSeconds);

    /// Returns the latest telemetry snapshot in a thread-safe way.
    /// @return Copy of the latest telemetry stream.
    TelemetryStream telemetry() const;

    /// Returns the current rover state.
    /// @return Active finite state machine state.
    RoverState state() const;

    /// Returns whether the rover has completed its commanded mission target.
    /// @return True after the target has been reached successfully.
    bool missionComplete() const;

    /// Returns the rover's continuous position for rendering.
    /// @return Current rover position in grid coordinates.
    Vec2 position() const;

    /// Returns the rover's current grid cell for rendering.
    /// @return Current rounded and clamped grid coordinate.
    Point gridPosition() const;

    /// Returns the remaining planned path from the current waypoint onward.
    /// @return Copy of the path points the rover has not yet consumed.
    std::vector<Point> remainingPath() const;

    /// Returns the currently active navigation target.
    /// @return Active target coordinate when a route is in progress.
    std::optional<Point> activeTarget() const;

    /// Returns the original mission target.
    /// @return Mission target coordinate when one has been assigned.
    std::optional<Point> missionTarget() const;

    /// Returns the latest lidar scan for visualization.
    /// @return Copy of the latest lidar scan.
    LidarScan lidarScan() const;

private:
    /// Returns the rover's current rounded grid cell.
    /// @return Current grid cell clamped to map bounds.
    Point currentCell() const;

    /// Performs sensor updates and visibility expansion.
    /// @return Newly visible obstacles reported by the map.
    std::vector<Point> scan();

    /// Plans a route to the active target.
    /// @return True when a non-empty path was found or no target is active.
    bool planToActiveTarget();

    /// Moves the rover toward the next planned waypoint.
    /// @param deltaTimeSeconds Simulation time step in seconds.
    /// @return Nothing.
    void moveAlongPath(double deltaTimeSeconds);

    /// Applies movement-related battery decay.
    /// @param deltaTimeSeconds Simulation time step in seconds.
    /// @param velocityMagnitude Current velocity magnitude in cells per second.
    /// @return Nothing.
    void drainBattery(double deltaTimeSeconds, double velocityMagnitude);

    /// Attempts to redirect the rover toward a visible solar zone when battery is low.
    /// @return True when a recharge route was requested.
    bool maybeRouteToRecharge();

    /// Updates the telemetry snapshot.
    /// @param currentTimeSeconds Current simulation timestamp.
    /// @return Nothing.
    void refreshTelemetry(double currentTimeSeconds);

    /// Forces the rover into the emergency state.
    /// @return Nothing.
    void enterEmergency();

    MapManager& map_;
    Navigation navigation_;
    SensorSuite sensors_;
    Vec2 position_;
    int scanRadius_ = 5;
    double batteryPercent_ = 100.0;
    double nominalSpeed_ = 1.4;
    double baseDrainRate_ = 0.04;
    RoverState state_ = RoverState::Idle;
    std::optional<Point> activeTarget_;
    std::optional<Point> missionTarget_;
    std::optional<Point> interruptedTarget_;
    std::vector<Point> path_;
    std::size_t pathIndex_ = 0;
    LidarScan lastScan_;
    double lastTiltDegrees_ = 0.0;
    bool rechargeRequested_ = false;
    bool missionCompleted_ = false;
    mutable std::mutex telemetryMutex_;
    TelemetryStream telemetry_;
};
