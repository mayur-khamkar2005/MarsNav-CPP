#include "Sensors.h"

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
constexpr double Pi = 3.14159265358979323846;
}

/// Finds the nearest obstacle distance in the scan.
/// @return Minimum measured distance, or 0.0 when the scan has no readings.
double LidarScan::minimumDistance() const
{
    if (readings.empty())
    {
        return 0.0;
    }

    double minimum = std::numeric_limits<double>::infinity();
    for (const LidarReading& reading : readings)
    {
        minimum = std::min(minimum, reading.distance);
    }

    return minimum;
}

/// Creates a sensor suite with lidar ray configuration and deterministic noise.
/// @param rayCount Number of lidar rays to cast around the rover.
/// @param maxRange Maximum lidar distance in grid cells.
/// @param seed Random seed for Gaussian sensor noise.
SensorSuite::SensorSuite(int rayCount, double maxRange, std::uint32_t seed)
    : rayCount_(std::clamp(rayCount, 8, 16)),
      maxRange_(maxRange),
      rng_(seed),
      noise_(0.0, 0.05)
{
}

/// Casts lidar rays from the rover position and applies Gaussian noise.
/// @param map Terrain map containing true obstacle positions.
/// @param position Continuous rover position in grid coordinates.
/// @return Noisy lidar scan containing distance and hit information.
LidarScan SensorSuite::scanLidar(const MapManager& map, Vec2 position)
{
    LidarScan scan;
    scan.readings.reserve(static_cast<std::size_t>(rayCount_));

    for (int ray = 0; ray < rayCount_; ++ray)
    {
        const double angle = (2.0 * Pi * static_cast<double>(ray)) / static_cast<double>(rayCount_);
        const double dx = std::cos(angle);
        const double dy = std::sin(angle);
        double measuredDistance = maxRange_;
        bool hit = false;

        for (double distance = 0.25; distance <= maxRange_; distance += 0.25)
        {
            const Point cell{
                static_cast<int>(std::floor(position.x + dx * distance + 0.5)),
                static_cast<int>(std::floor(position.y + dy * distance + 0.5))
            };

            if (!map.inBounds(cell))
            {
                measuredDistance = distance;
                hit = true;
                break;
            }

            if (map.isObstacle(cell))
            {
                measuredDistance = distance;
                hit = true;
                break;
            }
        }

        scan.readings.push_back({angle, noisyDistance(measuredDistance), hit});
    }

    return scan;
}

/// Estimates local tilt from neighboring cell height differences.
/// @param map Terrain map containing cell heights.
/// @param cell Rover's current grid cell.
/// @return Tilt angle in degrees.
double SensorSuite::estimateTilt(const MapManager& map, Point cell) const
{
    const Point left{std::max(0, cell.x - 1), cell.y};
    const Point right{std::min(map.width() - 1, cell.x + 1), cell.y};
    const Point up{cell.x, std::max(0, cell.y - 1)};
    const Point down{cell.x, std::min(map.height() - 1, cell.y + 1)};

    const double gradientX = (map.cellAt(right).height - map.cellAt(left).height) * 0.5;
    const double gradientY = (map.cellAt(down).height - map.cellAt(up).height) * 0.5;
    const double grade = std::sqrt(gradientX * gradientX + gradientY * gradientY);

    return std::atan(grade) * 180.0 / Pi;
}

/// Applies bounded Gaussian noise to a positive sensor measurement.
/// @param value Original positive measurement.
/// @return Measurement with approximately plus or minus five percent noise.
double SensorSuite::noisyDistance(double value)
{
    const double multiplier = std::clamp(1.0 + noise_(rng_), 0.95, 1.05);
    return std::max(0.0, value * multiplier);
}
