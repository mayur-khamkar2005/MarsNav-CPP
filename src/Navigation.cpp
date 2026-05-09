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
            return reconstructPath(current);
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
            const double tentativeG = current->gCost + diagonal * terrainCost;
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
    }

    return false;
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
