#include "MapManager.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

/// Creates a procedurally generated map with deterministic seeded terrain.
/// @param width Number of grid columns.
/// @param height Number of grid rows.
/// @param seed Random seed used for terrain cluster placement.
MapManager::MapManager(int width, int height, std::uint32_t seed)
    : width_(width),
      height_(height),
      rng_(seed)
{
    if (width_ <= 0 || height_ <= 0)
    {
        throw std::invalid_argument("Map dimensions must be positive.");
    }

    cells_.resize(static_cast<std::size_t>(width_ * height_));
    visibleMask_.assign(static_cast<std::size_t>(width_ * height_), 0);

    std::uniform_real_distribution<double> heightNoise(-0.25, 0.25);
    for (int y = 0; y < height_; ++y)
    {
        for (int x = 0; x < width_; ++x)
        {
            const double ridge = std::sin(static_cast<double>(x) * 0.31) * 0.6 +
                                 std::cos(static_cast<double>(y) * 0.27) * 0.4;
            Cell& cell = cells_[static_cast<std::size_t>(index({x, y}))];
            cell.terrain = TerrainType::Flat;
            cell.costWeight = terrainCost(TerrainType::Flat);
            cell.height = ridge + heightNoise(rng_);
        }
    }

    placeClusters(TerrainType::Sand, 9, 2, 5);
    placeClusters(TerrainType::Slope, 7, 2, 4);
    placeClusters(TerrainType::Obstacle, 8, 1, 3);
    placeClusters(TerrainType::SolarZone, 3, 1, 2);
}

/// Returns the number of grid columns.
/// @return Width of the map.
int MapManager::width() const
{
    return width_;
}

/// Returns the number of grid rows.
/// @return Height of the map.
int MapManager::height() const
{
    return height_;
}

/// Checks whether a coordinate lies inside the grid.
/// @param point Grid coordinate to test.
/// @return True when the coordinate is inside the map bounds.
bool MapManager::inBounds(Point point) const
{
    return point.x >= 0 && point.y >= 0 && point.x < width_ && point.y < height_;
}

/// Reads a cell from the map.
/// @param point Grid coordinate to inspect.
/// @return Immutable reference to the requested cell.
const Cell& MapManager::cellAt(Point point) const
{
    if (!inBounds(point))
    {
        throw std::out_of_range("Cell coordinate is outside map bounds.");
    }

    return cells_[static_cast<std::size_t>(index(point))];
}

/// Returns true when a cell is an impassable obstacle.
/// @param point Grid coordinate to test.
/// @return True when the cell is inside the map and contains an obstacle.
bool MapManager::isObstacle(Point point) const
{
    return inBounds(point) && cellAt(point).terrain == TerrainType::Obstacle;
}

/// Returns whether a cell has been revealed by rover scanning.
/// @param point Grid coordinate to inspect.
/// @return True when the rover has visible knowledge of this cell.
bool MapManager::isVisible(Point point) const
{
    return inBounds(point) && visibleMask_[static_cast<std::size_t>(index(point))] != 0;
}

/// Returns traversal cost for planning with fog-of-war rules.
/// @param point Grid coordinate to inspect.
/// @return Infinite cost for visible obstacles, known terrain cost for visible cells, flat cost for unknown cells.
double MapManager::knownTraversalCost(Point point) const
{
    if (!inBounds(point))
    {
        return std::numeric_limits<double>::infinity();
    }

    if (!isVisible(point))
    {
        return terrainCost(TerrainType::Flat);
    }

    const Cell& cell = cellAt(point);
    return cell.terrain == TerrainType::Obstacle ? std::numeric_limits<double>::infinity() : cell.costWeight;
}

/// Reveals all cells inside a circular scan radius.
/// @param center Rover grid coordinate at the center of the scan.
/// @param radius Inclusive scan radius in cells.
/// @return Obstacles that became visible during this scan.
std::vector<Point> MapManager::updateVisibility(Point center, int radius)
{
    std::vector<Point> newlyVisibleObstacles;
    const int radiusSquared = radius * radius;

    for (int y = center.y - radius; y <= center.y + radius; ++y)
    {
        for (int x = center.x - radius; x <= center.x + radius; ++x)
        {
            Point point{x, y};
            const int dx = x - center.x;
            const int dy = y - center.y;
            if (!inBounds(point) || dx * dx + dy * dy > radiusSquared)
            {
                continue;
            }

            const int idx = index(point);
            const bool wasVisible = visibleMask_[static_cast<std::size_t>(idx)] != 0;
            visibleMask_[static_cast<std::size_t>(idx)] = 1;
            if (!wasVisible && isObstacle(point))
            {
                newlyVisibleObstacles.push_back(point);
            }
        }
    }

    return newlyVisibleObstacles;
}

/// Clears terrain around a point so start and target cells are reachable.
/// @param center Center coordinate of the clearing operation.
/// @param radius Radius in cells to convert to flat terrain.
void MapManager::clearArea(Point center, int radius)
{
    const int radiusSquared = radius * radius;
    for (int y = center.y - radius; y <= center.y + radius; ++y)
    {
        for (int x = center.x - radius; x <= center.x + radius; ++x)
        {
            Point point{x, y};
            const int dx = x - center.x;
            const int dy = y - center.y;
            if (inBounds(point) && dx * dx + dy * dy <= radiusSquared)
            {
                setTerrain(point, TerrainType::Flat);
                cells_[static_cast<std::size_t>(index(point))].height = 0.0;
            }
        }
    }
}

/// Finds the nearest visible solar zone to a source coordinate.
/// @param source Grid coordinate from which distance is measured.
/// @return Nearest visible solar zone coordinate when one exists.
std::optional<Point> MapManager::nearestVisibleSolarZone(Point source) const
{
    std::optional<Point> bestPoint;
    double bestDistanceSquared = std::numeric_limits<double>::infinity();

    for (int y = 0; y < height_; ++y)
    {
        for (int x = 0; x < width_; ++x)
        {
            Point point{x, y};
            if (!isVisible(point) || cellAt(point).terrain != TerrainType::SolarZone)
            {
                continue;
            }

            const double dx = static_cast<double>(x - source.x);
            const double dy = static_cast<double>(y - source.y);
            const double distanceSquared = dx * dx + dy * dy;
            if (distanceSquared < bestDistanceSquared)
            {
                bestDistanceSquared = distanceSquared;
                bestPoint = point;
            }
        }
    }

    return bestPoint;
}

/// Returns the terrain cost associated with a terrain enum.
/// @param terrain Terrain type to evaluate.
/// @return Numeric traversal cost weight.
double MapManager::terrainCost(TerrainType terrain)
{
    switch (terrain)
    {
    case TerrainType::Flat:
        return 1.0;
    case TerrainType::Sand:
        return 2.5;
    case TerrainType::Slope:
        return 5.0;
    case TerrainType::Obstacle:
        return std::numeric_limits<double>::infinity();
    case TerrainType::SolarZone:
        return 1.0;
    }

    return 1.0;
}

/// Converts a coordinate to the backing vector index.
/// @param point Grid coordinate to convert.
/// @return Linear vector index for the coordinate.
int MapManager::index(Point point) const
{
    return point.y * width_ + point.x;
}

/// Sets a cell's terrain and corresponding cost weight.
/// @param point Grid coordinate to mutate.
/// @param terrain Terrain type to assign.
void MapManager::setTerrain(Point point, TerrainType terrain)
{
    if (!inBounds(point))
    {
        return;
    }

    Cell& cell = cells_[static_cast<std::size_t>(index(point))];
    cell.terrain = terrain;
    cell.costWeight = terrainCost(terrain);
}

/// Generates a cluster of related terrain around a random center.
/// @param terrain Terrain type to paint.
/// @param clusterCount Number of cluster centers to generate.
/// @param minRadius Minimum brush radius for each cluster.
/// @param maxRadius Maximum brush radius for each cluster.
void MapManager::placeClusters(TerrainType terrain, int clusterCount, int minRadius, int maxRadius)
{
    std::uniform_int_distribution<int> xDist(0, width_ - 1);
    std::uniform_int_distribution<int> yDist(0, height_ - 1);
    std::uniform_int_distribution<int> radiusDist(minRadius, maxRadius);
    std::uniform_real_distribution<double> paintChance(0.0, 1.0);

    for (int cluster = 0; cluster < clusterCount; ++cluster)
    {
        const Point center{xDist(rng_), yDist(rng_)};
        const int radius = radiusDist(rng_);
        const int radiusSquared = radius * radius;

        for (int y = center.y - radius; y <= center.y + radius; ++y)
        {
            for (int x = center.x - radius; x <= center.x + radius; ++x)
            {
                Point point{x, y};
                const int dx = x - center.x;
                const int dy = y - center.y;
                if (!inBounds(point) || dx * dx + dy * dy > radiusSquared)
                {
                    continue;
                }

                const double edgeSoftening = 1.0 - (std::sqrt(static_cast<double>(dx * dx + dy * dy)) /
                                                    static_cast<double>(std::max(1, radius)));
                if (paintChance(rng_) <= std::clamp(0.35 + edgeSoftening, 0.0, 1.0))
                {
                    setTerrain(point, terrain);
                    if (terrain == TerrainType::Slope)
                    {
                        cells_[static_cast<std::size_t>(index(point))].height += 1.1 + edgeSoftening;
                    }
                }
            }
        }
    }
}
