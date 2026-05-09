#include "ConsoleRenderer.h"

#include <iomanip>
#include <ostream>

/// Creates a renderer that writes to a terminal stream.
/// @param output Stream receiving the rendered dashboard.
ConsoleRenderer::ConsoleRenderer(std::ostream& output)
    : output_(output)
{
}

/// Draws the full simulation dashboard and map.
/// @param map Terrain map to render.
/// @param rover Rover whose state is drawn on the map.
/// @param requestedTarget Mission target requested by the operator.
/// @param commandPending True while the delayed command has not reached the rover.
void ConsoleRenderer::render(const MapManager& map,
                             const Rover& rover,
                             Point requestedTarget,
                             bool commandPending) const
{
    const TelemetryStream telemetry = rover.telemetry();
    const Vec2 position = rover.position();
    const Point roverCell = rover.gridPosition();
    const std::vector<Point> path = rover.remainingPath();
    const std::optional<Point> activeTarget = rover.activeTarget();
    const std::optional<Point> missionTarget = rover.missionTarget();
    const std::optional<Point> displayTarget = activeTarget ? activeTarget
                                                            : (missionTarget ? missionTarget
                                                                             : std::optional<Point>{requestedTarget});
    const std::vector<unsigned char> pathMask = buildPathMask(map, path);

    output_ << "\x1B[2J\x1B[H";
    output_ << "Autonomous Mars Rover Navigation - ASCII UI\n";
    output_ << "------------------------------------------------------------\n";
    output_ << std::fixed << std::setprecision(1)
            << "TIME " << telemetry.timeSeconds << "s"
            << " | COORD " << position.x << "," << position.y
            << " | CELL " << roverCell.x << "," << roverCell.y
            << " | BATT " << telemetry.batteryPercent << "%"
            << " | STATE " << roverStateToString(telemetry.state) << "\n";

    output_ << "LIDAR " << telemetry.lidarMinDistance << "m"
            << " | TILT " << telemetry.tiltDegrees << "deg"
            << " | TARGET " << requestedTarget.x << "," << requestedTarget.y
            << " | COMMAND " << (commandPending ? "3s latency pending" : "delivered") << "\n\n";

    output_ << "Legend: R rover | T target | * path | # obstacle | . flat | ~ sand | ^ slope | S solar | ? unknown\n\n";

    for (int y = 0; y < map.height(); ++y)
    {
        output_ << '|';
        for (int x = 0; x < map.width(); ++x)
        {
            const Point point{x, y};
            output_ << symbolForCell(map, point, roverCell, displayTarget, pathMask) << ' ';
        }
        output_ << "|\n";
    }

    output_ << "\nCtrl+C to stop a long run. Use --telemetry for the old scrolling log mode.\n";
    output_.flush();
}

/// Converts a grid coordinate to an index into a row-major mask.
/// @param point Grid coordinate to convert.
/// @param width Width of the associated grid.
/// @return Row-major index.
std::size_t ConsoleRenderer::maskIndex(Point point, int width)
{
    return static_cast<std::size_t>(point.y * width + point.x);
}

/// Builds a quick lookup mask for the remaining path.
/// @param map Terrain map that provides dimensions.
/// @param path Remaining planned path to mark.
/// @return Row-major mask with one for path cells and zero elsewhere.
std::vector<unsigned char> ConsoleRenderer::buildPathMask(const MapManager& map, const std::vector<Point>& path)
{
    std::vector<unsigned char> mask(static_cast<std::size_t>(map.width() * map.height()), 0);
    for (Point point : path)
    {
        if (map.inBounds(point))
        {
            mask[maskIndex(point, map.width())] = 1;
        }
    }

    return mask;
}

/// Selects the symbol for a single map cell.
/// @param map Terrain map containing visibility and terrain data.
/// @param point Grid coordinate being rendered.
/// @param roverCell Current rover grid coordinate.
/// @param displayTarget Target coordinate to draw when available.
/// @param pathMask Row-major mask of planned path cells.
/// @return ASCII symbol for the cell.
char ConsoleRenderer::symbolForCell(const MapManager& map,
                                    Point point,
                                    Point roverCell,
                                    std::optional<Point> displayTarget,
                                    const std::vector<unsigned char>& pathMask)
{
    if (point == roverCell)
    {
        return 'R';
    }

    if (displayTarget && point == *displayTarget)
    {
        return 'T';
    }

    if (pathMask[maskIndex(point, map.width())] != 0)
    {
        return '*';
    }

    if (!map.isVisible(point))
    {
        return '?';
    }

    return symbolForTerrain(map.cellAt(point).terrain);
}

/// Converts visible terrain to a compact ASCII symbol.
/// @param terrain Terrain type to display.
/// @return ASCII terrain symbol.
char ConsoleRenderer::symbolForTerrain(TerrainType terrain)
{
    switch (terrain)
    {
    case TerrainType::Flat:
        return '.';
    case TerrainType::Sand:
        return '~';
    case TerrainType::Slope:
        return '^';
    case TerrainType::Obstacle:
        return '#';
    case TerrainType::SolarZone:
        return 'S';
    }

    return '?';
}
