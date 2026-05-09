#pragma once

#include "MapManager.h"
#include "Types.h"

#include <memory>
#include <vector>

/// Stores one A* search node and a parent chain for path reconstruction.
struct Node
{
    int x = 0;
    int y = 0;
    double gCost = 0.0;
    double hCost = 0.0;
    std::shared_ptr<Node> parent;

    /// Computes the A* priority value f(n) = g(n) + h(n).
    /// @return Total estimated path cost through this node.
    double fCost() const;
};

/// Runs A* planning over the rover's currently known terrain map.
class Navigation
{
public:
    /// Finds the lowest-cost path from start to goal using A*.
    /// @param map Map manager used for terrain costs and known obstacles.
    /// @param start Start grid coordinate.
    /// @param goal Goal grid coordinate.
    /// @return Ordered path from start to goal, or an empty vector when no path exists.
    std::vector<Point> findPath(const MapManager& map, Point start, Point goal) const;

    /// Replans a path after newly discovered terrain invalidates the current route.
    /// @param map Map manager used for terrain costs and known obstacles.
    /// @param start Current rover grid coordinate.
    /// @param goal Active goal coordinate.
    /// @return Updated path from current position to goal.
    std::vector<Point> replanPath(const MapManager& map, Point start, Point goal) const;

    /// Tests whether a path contains any points from a list of obstacles.
    /// @param path Current planned path.
    /// @param obstacles Newly revealed obstacle coordinates.
    /// @return True when at least one obstacle lies on the path.
    bool pathIntersects(const std::vector<Point>& path, const std::vector<Point>& obstacles) const;

private:
    /// Computes the additional risk cost for a candidate cell.
    /// @param map Map manager used for visible terrain and obstacle checks.
    /// @param point Candidate coordinate being scored.
    /// @return Extra traversal cost from uncertainty, slopes, and obstacle proximity.
    static double riskCost(const MapManager& map, Point point);

    /// Computes Euclidean distance between two grid coordinates.
    /// @param a First grid coordinate.
    /// @param b Second grid coordinate.
    /// @return Straight-line distance between the points.
    static double heuristic(Point a, Point b);

    /// Returns all grid cells crossed by a straight line segment.
    /// @param start Starting grid coordinate.
    /// @param end Ending grid coordinate.
    /// @return Ordered cells touched by the segment.
    static std::vector<Point> lineCells(Point start, Point end);

    /// Checks whether a straight segment is clear of known obstacles.
    /// @param map Map manager used for known obstacle costs.
    /// @param start Starting grid coordinate.
    /// @param end Ending grid coordinate.
    /// @return True when the segment does not cross a known obstacle.
    static bool hasLineOfSight(const MapManager& map, Point start, Point end);

    /// Smooths a grid path by shortcutting visible straight-line segments.
    /// @param map Map manager used for known obstacle visibility.
    /// @param path Raw A* path.
    /// @return Smoothed path with unnecessary intermediate waypoints removed.
    static std::vector<Point> smoothPath(const MapManager& map, const std::vector<Point>& path);

    /// Reconstructs a path by following parent pointers from a goal node.
    /// @param goalNode Shared pointer to the terminal node.
    /// @return Ordered path from start to goal.
    static std::vector<Point> reconstructPath(std::shared_ptr<Node> goalNode);
};
