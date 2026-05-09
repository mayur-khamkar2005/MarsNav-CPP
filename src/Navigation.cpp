#include "Navigation.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <queue>

/// Computes the A* priority value f(n) = g(n) + h(n).
/// @return Total estimated path cost through this node.
double Node::fCost() const
{
    return gCost + hCost;
}

namespace
{
/// Orders A* nodes by their lowest total estimated cost.
struct NodeCompare
{
    /// Compares two node pointers for priority queue ordering.
    /// @param lhs First node to compare.
    /// @param rhs Second node to compare.
    /// @return True when lhs should come after rhs in the min-priority queue.
    bool operator()(const std::shared_ptr<Node>& lhs, const std::shared_ptr<Node>& rhs) const
    {
        return lhs->fCost() > rhs->fCost();
    }
};
}

/// Finds the lowest-cost path from start to goal using A*.
/// @param map Map manager used for terrain costs and known obstacles.
/// @param start Start grid coordinate.
/// @param goal Goal grid coordinate.
/// @return Ordered path from start to goal, or an empty vector when no path exists.
std::vector<Point> Navigation::findPath(const MapManager& map, Point start, Point goal) const
{
    if (!map.inBounds(start) || !map.inBounds(goal))
    {
        return {};
    }

    const std::array<Point, 8> directions{{
        {-1, -1}, {0, -1}, {1, -1},
        {-1, 0},           {1, 0},
        {-1, 1},  {0, 1},  {1, 1}
    }};

    const auto gridSize = static_cast<std::size_t>(map.width() * map.height());
    std::vector<double> bestG(gridSize, std::numeric_limits<double>::infinity());
    std::priority_queue<std::shared_ptr<Node>, std::vector<std::shared_ptr<Node>>, NodeCompare> openSet;

    const auto toIndex = [&map](Point point) {
        return static_cast<std::size_t>(point.y * map.width() + point.x);
    };

    auto startNode = std::make_shared<Node>();
    startNode->x = start.x;
    startNode->y = start.y;
    startNode->gCost = 0.0;
    startNode->hCost = heuristic(start, goal);
    bestG[toIndex(start)] = 0.0;
    openSet.push(startNode);

    while (!openSet.empty())
    {
        const auto current = openSet.top();
        openSet.pop();

        const Point currentPoint{current->x, current->y};
        if (current->gCost > bestG[toIndex(currentPoint)])
        {
            continue;
        }

        if (currentPoint == goal)
        {
            return smoothPath(map, reconstructPath(current));
        }

        for (Point direction : directions)
        {
            const Point neighbor{currentPoint.x + direction.x, currentPoint.y + direction.y};
            if (!map.inBounds(neighbor))
            {
                continue;
            }

            const double terrainCost = map.knownTraversalCost(neighbor);
            if (!std::isfinite(terrainCost))
            {
                continue;
            }

            const double diagonal = direction.x != 0 && direction.y != 0 ? std::sqrt(2.0) : 1.0;
            const double tentativeG = current->gCost + diagonal * terrainCost + riskCost(map, neighbor);
            const auto neighborIndex = toIndex(neighbor);
            if (tentativeG >= bestG[neighborIndex])
            {
                continue;
            }

            auto neighborNode = std::make_shared<Node>();
            neighborNode->x = neighbor.x;
            neighborNode->y = neighbor.y;
            neighborNode->gCost = tentativeG;
            neighborNode->hCost = heuristic(neighbor, goal);
            neighborNode->parent = current;

            bestG[neighborIndex] = tentativeG;
            openSet.push(neighborNode);
        }
    }

    return {};
}

/// Replans a path after newly discovered terrain invalidates the current route.
/// @param map Map manager used for terrain costs and known obstacles.
/// @param start Current rover grid coordinate.
/// @param goal Active goal coordinate.
/// @return Updated path from current position to goal.
std::vector<Point> Navigation::replanPath(const MapManager& map, Point start, Point goal) const
{
    return findPath(map, start, goal);
}

/// Tests whether a path contains any points from a list of obstacles.
/// @param path Current planned path.
/// @param obstacles Newly revealed obstacle coordinates.
/// @return True when at least one obstacle lies on the path.
bool Navigation::pathIntersects(const std::vector<Point>& path, const std::vector<Point>& obstacles) const
{
    for (const Point& obstacle : obstacles)
    {
        if (std::find(path.begin(), path.end(), obstacle) != path.end())
        {
            return true;
        }

        for (std::size_t index = 1; index < path.size(); ++index)
        {
            const std::vector<Point> segmentCells = lineCells(path[index - 1], path[index]);
            if (std::find(segmentCells.begin(), segmentCells.end(), obstacle) != segmentCells.end())
            {
                return true;
            }
        }
    }

    return false;
}

/// Computes the additional risk cost for a candidate cell.
/// @param map Map manager used for visible terrain and obstacle checks.
/// @param point Candidate coordinate being scored.
/// @return Extra traversal cost from uncertainty, slopes, and obstacle proximity.
double Navigation::riskCost(const MapManager& map, Point point)
{
    double risk = 0.0;

    if (!map.isVisible(point))
    {
        risk += 0.35;
    }
    else if (map.cellAt(point).terrain == TerrainType::Slope)
    {
        risk += 1.0;
    }

    for (int y = point.y - 2; y <= point.y + 2; ++y)
    {
        for (int x = point.x - 2; x <= point.x + 2; ++x)
        {
            const Point neighbor{x, y};
            if (!map.inBounds(neighbor) || !map.isVisible(neighbor) || !map.isObstacle(neighbor))
            {
                continue;
            }

            const double distance = heuristic(point, neighbor);
            if (distance > 0.0)
            {
                risk += 2.0 / distance;
            }
        }
    }

    return risk;
}

/// Computes Euclidean distance between two grid coordinates.
/// @param a First grid coordinate.
/// @param b Second grid coordinate.
/// @return Straight-line distance between the points.
double Navigation::heuristic(Point a, Point b)
{
    const double dx = static_cast<double>(a.x - b.x);
    const double dy = static_cast<double>(a.y - b.y);
    return std::sqrt(dx * dx + dy * dy);
}

/// Returns all grid cells crossed by a straight line segment.
/// @param start Starting grid coordinate.
/// @param end Ending grid coordinate.
/// @return Ordered cells touched by the segment.
std::vector<Point> Navigation::lineCells(Point start, Point end)
{
    std::vector<Point> cells;
    int x0 = start.x;
    int y0 = start.y;
    const int x1 = end.x;
    const int y1 = end.y;
    const int dx = std::abs(x1 - x0);
    const int sx = x0 < x1 ? 1 : -1;
    const int dy = -std::abs(y1 - y0);
    const int sy = y0 < y1 ? 1 : -1;
    int error = dx + dy;

    while (true)
    {
        cells.push_back({x0, y0});
        if (x0 == x1 && y0 == y1)
        {
            break;
        }

        const int doubleError = 2 * error;
        if (doubleError >= dy)
        {
            error += dy;
            x0 += sx;
        }

        if (doubleError <= dx)
        {
            error += dx;
            y0 += sy;
        }
    }

    return cells;
}

/// Checks whether a straight segment is clear of known obstacles.
/// @param map Map manager used for known obstacle costs.
/// @param start Starting grid coordinate.
/// @param end Ending grid coordinate.
/// @return True when the segment does not cross a known obstacle.
bool Navigation::hasLineOfSight(const MapManager& map, Point start, Point end)
{
    const std::vector<Point> cells = lineCells(start, end);
    return std::all_of(cells.begin(), cells.end(), [&map](Point point) {
        return map.inBounds(point) && std::isfinite(map.knownTraversalCost(point));
    });
}

/// Smooths a grid path by shortcutting visible straight-line segments.
/// @param map Map manager used for known obstacle visibility.
/// @param path Raw A* path.
/// @return Smoothed path with unnecessary intermediate waypoints removed.
std::vector<Point> Navigation::smoothPath(const MapManager& map, const std::vector<Point>& path)
{
    if (path.size() <= 2)
    {
        return path;
    }

    std::vector<Point> smoothed;
    std::size_t anchor = 0;
    smoothed.push_back(path.front());

    while (anchor < path.size() - 1)
    {
        std::size_t furthest = path.size() - 1;
        while (furthest > anchor + 1 && !hasLineOfSight(map, path[anchor], path[furthest]))
        {
            --furthest;
        }

        smoothed.push_back(path[furthest]);
        anchor = furthest;
    }

    return smoothed;
}

/// Reconstructs a path by following parent pointers from a goal node.
/// @param goalNode Shared pointer to the terminal node.
/// @return Ordered path from start to goal.
std::vector<Point> Navigation::reconstructPath(std::shared_ptr<Node> goalNode)
{
    std::vector<Point> path;
    for (auto node = goalNode; node != nullptr; node = node->parent)
    {
        path.push_back({node->x, node->y});
    }

    std::reverse(path.begin(), path.end());
    return path;
}
