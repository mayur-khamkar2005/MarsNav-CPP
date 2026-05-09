#pragma once

#include "MapManager.h"
#include "Types.h"

#include <random>
#include <vector>

/// Stores a single lidar ray result.
struct LidarReading
{
    double angleRadians = 0.0;
    double distance = 0.0;
    bool hitObstacle = false;
};

/// Stores a complete lidar scan around the rover.
struct LidarScan
{
    std::vector<LidarReading> readings;

    /// Finds the nearest obstacle distance in the scan.
    /// @return Minimum measured distance, or 0.0 when the scan has no readings.
    double minimumDistance() const;
};

/// Simulates rover exteroceptive and inertial sensor readings.
class SensorSuite
{
public:
    /// Creates a sensor suite with lidar ray configuration and deterministic noise.
    /// @param rayCount Number of lidar rays to cast around the rover.
    /// @param maxRange Maximum lidar distance in grid cells.
    /// @param seed Random seed for Gaussian sensor noise.
    SensorSuite(int rayCount, double maxRange, std::uint32_t seed);

    /// Casts lidar rays from the rover position and applies Gaussian noise.
    /// @param map Terrain map containing true obstacle positions.
    /// @param position Continuous rover position in grid coordinates.
    /// @return Noisy lidar scan containing distance and hit information.
    LidarScan scanLidar(const MapManager& map, Vec2 position);

    /// Estimates local tilt from neighboring cell height differences.
    /// @param map Terrain map containing cell heights.
    /// @param cell Rover's current grid cell.
    /// @return Tilt angle in degrees.
    double estimateTilt(const MapManager& map, Point cell) const;

private:
    /// Applies bounded Gaussian noise to a positive sensor measurement.
    /// @param value Original positive measurement.
    /// @return Measurement with approximately plus or minus five percent noise.
    double noisyDistance(double value);

    int rayCount_ = 16;
    double maxRange_ = 8.0;
    std::mt19937 rng_;
    std::normal_distribution<double> noise_;
};
