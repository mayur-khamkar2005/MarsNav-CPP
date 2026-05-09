#include "Rover.h"

#include <algorithm>
#include <cmath>
#include <limits>

/// Creates a rover at a start coordinate on a shared map.
/// @param map Map manager used by navigation and sensors.
/// @param start Initial rover grid coordinate.
/// @param scanRadius Radius used to update the fog-of-war visibility mask.
Rover::Rover(MapManager& map, Point start, int scanRadius)
    : map_(map),
      sensors_(16, static_cast<double>(scanRadius + 3), 90210),
      position_{static_cast<double>(start.x), static_cast<double>(start.y)},
      scanRadius_(scanRadius)
{
    map_.updateVisibility(start, scanRadius_);
    lastScan_ = sensors_.scanLidar(map_, position_);
    lastTiltDegrees_ = sensors_.estimateTilt(map_, start);
    refreshTelemetry(0.0);
}

/// Accepts a new mission target and enters the scanning state.
/// @param target Desired destination coordinate.
void Rover::acceptTarget(Point target)
{
    if (!map_.inBounds(target) || state_ == RoverState::Emergency)
    {
        enterEmergency();
        return;
    }

    activeTarget_ = target;
    missionTarget_ = target;
    interruptedTarget_.reset();
    rechargeRequested_ = false;
    missionCompleted_ = false;
    path_.clear();
    pathIndex_ = 0;
    state_ = RoverState::Scanning;
}

/// Advances rover simulation by one time step.
/// @param deltaTimeSeconds Simulation time step in seconds.
/// @param currentTimeSeconds Current simulation timestamp.
void Rover::update(double deltaTimeSeconds, double currentTimeSeconds)
{
    if (batteryPercent_ < 5.0)
    {
        enterEmergency();
    }

    switch (state_)
    {
    case RoverState::Idle:
        refreshTelemetry(currentTimeSeconds);
        return;
    case RoverState::Emergency:
        refreshTelemetry(currentTimeSeconds);
        return;
    case RoverState::Recharging:
        batteryPercent_ = std::min(100.0, batteryPercent_ + 12.0 * deltaTimeSeconds);
        if (batteryPercent_ >= 95.0)
        {
            if (interruptedTarget_)
            {
                activeTarget_ = interruptedTarget_;
                interruptedTarget_.reset();
                rechargeRequested_ = false;
                state_ = RoverState::Scanning;
            }
            else
            {
                state_ = RoverState::Idle;
            }
        }
        refreshTelemetry(currentTimeSeconds);
        return;
    case RoverState::Scanning:
    {
        scan();
        if (!planToActiveTarget())
        {
            enterEmergency();
        }
        else
        {
            state_ = activeTarget_ ? RoverState::Moving : RoverState::Idle;
        }
        refreshTelemetry(currentTimeSeconds);
        return;
    }
    case RoverState::Moving:
        break;
    }

    const std::vector<Point> newlyVisibleObstacles = scan();
    if (navigation_.pathIntersects(path_, newlyVisibleObstacles) && activeTarget_)
    {
        path_ = navigation_.replanPath(map_, currentCell(), *activeTarget_);
        pathIndex_ = path_.size() > 1 ? 1U : 0U;
        if (path_.empty())
        {
            enterEmergency();
            refreshTelemetry(currentTimeSeconds);
            return;
        }
    }

    if (maybeRouteToRecharge())
    {
        refreshTelemetry(currentTimeSeconds);
        return;
    }

    moveAlongPath(deltaTimeSeconds);
    refreshTelemetry(currentTimeSeconds);
}

/// Returns the latest telemetry snapshot in a thread-safe way.
/// @return Copy of the latest telemetry stream.
TelemetryStream Rover::telemetry() const
{
    std::lock_guard<std::mutex> lock(telemetryMutex_);
    return telemetry_;
}

/// Returns the current rover state.
/// @return Active finite state machine state.
RoverState Rover::state() const
{
    return state_;
}

/// Returns whether the rover has completed its commanded mission target.
/// @return True after the target has been reached successfully.
bool Rover::missionComplete() const
{
    return missionCompleted_;
}

/// Returns the rover's continuous position for rendering.
/// @return Current rover position in grid coordinates.
Vec2 Rover::position() const
{
    return position_;
}

/// Returns the rover's current grid cell for rendering.
/// @return Current rounded and clamped grid coordinate.
Point Rover::gridPosition() const
{
    return currentCell();
}

/// Returns the remaining planned path from the current waypoint onward.
/// @return Copy of the path points the rover has not yet consumed.
std::vector<Point> Rover::remainingPath() const
{
    if (pathIndex_ >= path_.size())
    {
        return {};
    }

    return {path_.begin() + static_cast<std::vector<Point>::difference_type>(pathIndex_), path_.end()};
}

/// Returns the currently active navigation target.
/// @return Active target coordinate when a route is in progress.
std::optional<Point> Rover::activeTarget() const
{
    return activeTarget_;
}

/// Returns the original mission target.
/// @return Mission target coordinate when one has been assigned.
std::optional<Point> Rover::missionTarget() const
{
    return missionTarget_;
}

/// Returns the latest lidar scan for visualization.
/// @return Copy of the latest lidar scan.
LidarScan Rover::lidarScan() const
{
    return lastScan_;
}

/// Returns the rover's current rounded grid cell.
/// @return Current grid cell clamped to map bounds.
Point Rover::currentCell() const
{
    const int x = std::clamp(static_cast<int>(std::floor(position_.x + 0.5)), 0, map_.width() - 1);
    const int y = std::clamp(static_cast<int>(std::floor(position_.y + 0.5)), 0, map_.height() - 1);
    return {x, y};
}

/// Performs sensor updates and visibility expansion.
/// @return Newly visible obstacles reported by the map.
std::vector<Point> Rover::scan()
{
    const Point cell = currentCell();
    lastScan_ = sensors_.scanLidar(map_, position_);
    lastTiltDegrees_ = sensors_.estimateTilt(map_, cell);
    return map_.updateVisibility(cell, scanRadius_);
}

/// Plans a route to the active target.
/// @return True when a non-empty path was found or no target is active.
bool Rover::planToActiveTarget()
{
    if (!activeTarget_)
    {
        return true;
    }

    path_ = navigation_.findPath(map_, currentCell(), *activeTarget_);
    pathIndex_ = path_.size() > 1 ? 1U : 0U;
    return !path_.empty();
}

/// Moves the rover toward the next planned waypoint.
/// @param deltaTimeSeconds Simulation time step in seconds.
/// @return Nothing.
void Rover::moveAlongPath(double deltaTimeSeconds)
{
    if (!activeTarget_ || path_.empty())
    {
        state_ = RoverState::Idle;
        return;
    }

    if (pathIndex_ >= path_.size())
    {
        if (rechargeRequested_ && map_.cellAt(currentCell()).terrain == TerrainType::SolarZone)
        {
            state_ = RoverState::Recharging;
            return;
        }

        missionCompleted_ = missionTarget_ && currentCell() == *missionTarget_;
        activeTarget_.reset();
        state_ = RoverState::Idle;
        return;
    }

    const Point nextPoint = path_[pathIndex_];
    if (map_.isObstacle(nextPoint))
    {
        enterEmergency();
        return;
    }

    const Vec2 targetPosition{static_cast<double>(nextPoint.x), static_cast<double>(nextPoint.y)};
    const double dx = targetPosition.x - position_.x;
    const double dy = targetPosition.y - position_.y;
    const double distance = std::sqrt(dx * dx + dy * dy);
    if (distance <= 0.05)
    {
        ++pathIndex_;
        return;
    }

    const TerrainType terrain = map_.cellAt(currentCell()).terrain;
    const double slipEfficiency = terrain == TerrainType::Sand ? 0.70 : 1.0;
    const double velocityMagnitude = nominalSpeed_ * slipEfficiency;
    const double step = velocityMagnitude * deltaTimeSeconds;
    const Vec2 velocity{(dx / distance) * velocityMagnitude, (dy / distance) * velocityMagnitude};

    if (step >= distance)
    {
        position_ = targetPosition;
        ++pathIndex_;
    }
    else
    {
        position_.x += velocity.x * deltaTimeSeconds;
        position_.y += velocity.y * deltaTimeSeconds;
    }

    drainBattery(deltaTimeSeconds, velocityMagnitude);
    if (batteryPercent_ < 5.0)
    {
        enterEmergency();
    }
}

/// Applies movement-related battery decay.
/// @param deltaTimeSeconds Simulation time step in seconds.
/// @param velocityMagnitude Current velocity magnitude in cells per second.
/// @return Nothing.
void Rover::drainBattery(double deltaTimeSeconds, double velocityMagnitude)
{
    const double terrainWeight = map_.cellAt(currentCell()).costWeight;
    const double drain = (baseDrainRate_ * terrainWeight) + (velocityMagnitude * velocityMagnitude);
    batteryPercent_ = std::max(0.0, batteryPercent_ - drain * deltaTimeSeconds);
}

/// Attempts to redirect the rover toward a visible solar zone when battery is low.
/// @return True when a recharge route was requested.
bool Rover::maybeRouteToRecharge()
{
    if (rechargeRequested_ || batteryPercent_ >= 18.0)
    {
        return false;
    }

    const std::optional<Point> solarZone = map_.nearestVisibleSolarZone(currentCell());
    if (!solarZone)
    {
        return false;
    }

    interruptedTarget_ = activeTarget_;
    activeTarget_ = *solarZone;
    rechargeRequested_ = true;
    state_ = RoverState::Scanning;
    return true;
}

/// Updates the telemetry snapshot.
/// @param currentTimeSeconds Current simulation timestamp.
/// @return Nothing.
void Rover::refreshTelemetry(double currentTimeSeconds)
{
    std::lock_guard<std::mutex> lock(telemetryMutex_);
    telemetry_.timeSeconds = currentTimeSeconds;
    telemetry_.x = position_.x;
    telemetry_.y = position_.y;
    telemetry_.batteryPercent = batteryPercent_;
    telemetry_.state = state_;
    telemetry_.lidarMinDistance = lastScan_.minimumDistance();
    telemetry_.tiltDegrees = lastTiltDegrees_;
}

/// Forces the rover into the emergency state.
/// @return Nothing.
void Rover::enterEmergency()
{
    state_ = RoverState::Emergency;
    path_.clear();
    pathIndex_ = 0;
}
