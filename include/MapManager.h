#pragma once

#include "Types.h"

#include <cstdint>
#include <optional>
#include <random>
#include <vector>

/// Stores the terrain and traversal metadata for one grid cell.
struct Cell
{
    TerrainType terrain = TerrainType::Flat;
    double costWeight = 1.0;
    double height = 0.0;
};

/// Owns the simulated terrain grid and the rover's fog-of-war visibility mask.
class MapManager
{
public:
    /// Creates a procedurally generated map with deterministic seeded terrain.
    /// @param width Number of grid columns.
    /// @param height Number of grid rows.
    /// @param seed Random seed used for terrain cluster placement.
    MapManager(int width, int height, std::uint32_t seed);

    /// Returns the number of grid columns.
    /// @return Width of the map.
    int width() const;

    /// Returns the number of grid rows.
    /// @return Height of the map.
    int height() const;

    /// Checks whether a coordinate lies inside the grid.
    /// @param point Grid coordinate to test.
    /// @return True when the coordinate is inside the map bounds.
    bool inBounds(Point point) const;

    /// Reads a cell from the map.
    /// @param point Grid coordinate to inspect.
    /// @return Immutable reference to the requested cell.
    const Cell& cellAt(Point point) const;

    /// Returns true when a cell is an impassable obstacle.
    /// @param point Grid coordinate to test.
    /// @return True when the cell is inside the map and contains an obstacle.
    bool isObstacle(Point point) const;

    /// Returns whether a cell has been revealed by rover scanning.
    /// @param point Grid coordinate to inspect.
    /// @return True when the rover has visible knowledge of this cell.
    bool isVisible(Point point) const;

    /// Returns traversal cost for planning with fog-of-war rules.
    /// @param point Grid coordinate to inspect.
    /// @return Infinite cost for visible obstacles, known terrain cost for visible cells, flat cost for unknown cells.
    double knownTraversalCost(Point point) const;

    /// Reveals all cells inside a circular scan radius.
    /// @param center Rover grid coordinate at the center of the scan.
    /// @param radius Inclusive scan radius in cells.
    /// @return Obstacles that became visible during this scan.
    std::vector<Point> updateVisibility(Point center, int radius);

    /// Clears terrain around a point so start and target cells are reachable.
    /// @param center Center coordinate of the clearing operation.
    /// @param radius Radius in cells to convert to flat terrain.
    void clearArea(Point center, int radius);

    /// Finds the nearest visible solar zone to a source coordinate.
    /// @param source Grid coordinate from which distance is measured.
    /// @return Nearest visible solar zone coordinate when one exists.
    std::optional<Point> nearestVisibleSolarZone(Point source) const;

    /// Returns the terrain cost associated with a terrain enum.
    /// @param terrain Terrain type to evaluate.
    /// @return Numeric traversal cost weight.
    static double terrainCost(TerrainType terrain);

private:
    /// Converts a coordinate to the backing vector index.
    /// @param point Grid coordinate to convert.
    /// @return Linear vector index for the coordinate.
    int index(Point point) const;

    /// Sets a cell's terrain and corresponding cost weight.
    /// @param point Grid coordinate to mutate.
    /// @param terrain Terrain type to assign.
    void setTerrain(Point point, TerrainType terrain);

    /// Generates a cluster of related terrain around a random center.
    /// @param terrain Terrain type to paint.
    /// @param clusterCount Number of cluster centers to generate.
    /// @param minRadius Minimum brush radius for each cluster.
    /// @param maxRadius Maximum brush radius for each cluster.
    void placeClusters(TerrainType terrain, int clusterCount, int minRadius, int maxRadius);

    int width_ = 0;
    int height_ = 0;
    std::vector<Cell> cells_;
    std::vector<std::uint8_t> visibleMask_;
    std::mt19937 rng_;
};
