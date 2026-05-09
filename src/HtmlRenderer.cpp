#include "HtmlRenderer.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <optional>
#include <vector>

namespace
{
struct DashboardStats
{
    int totalCells = 0;
    int visibleCells = 0;
    int visibleObstacles = 0;
    int visibleSolarZones = 0;
    int lidarHits = 0;
    int pathNodes = 0;
    double visibilityPercent = 0.0;
    double distanceToTarget = 0.0;
    double estimatedArrivalSeconds = 0.0;
};

double distanceToPoint(Vec2 position, Point target)
{
    const double dx = static_cast<double>(target.x) - position.x;
    const double dy = static_cast<double>(target.y) - position.y;
    return std::sqrt(dx * dx + dy * dy);
}

DashboardStats calculateStats(const MapManager& map, const Rover& rover, Point requestedTarget)
{
    DashboardStats stats;
    stats.totalCells = map.width() * map.height();
    stats.pathNodes = static_cast<int>(rover.remainingPath().size());
    stats.distanceToTarget = distanceToPoint(rover.position(), requestedTarget);
    stats.estimatedArrivalSeconds = stats.distanceToTarget / 1.4;

    for (int y = 0; y < map.height(); ++y)
    {
        for (int x = 0; x < map.width(); ++x)
        {
            const Point point{x, y};
            if (!map.isVisible(point))
            {
                continue;
            }

            ++stats.visibleCells;
            const TerrainType terrain = map.cellAt(point).terrain;
            if (terrain == TerrainType::Obstacle)
            {
                ++stats.visibleObstacles;
            }
            else if (terrain == TerrainType::SolarZone)
            {
                ++stats.visibleSolarZones;
            }
        }
    }

    const LidarScan scan = rover.lidarScan();
    stats.lidarHits = static_cast<int>(std::count_if(scan.readings.begin(), scan.readings.end(), [](const LidarReading& reading) {
        return reading.hitObstacle;
    }));

    if (stats.totalCells > 0)
    {
        stats.visibilityPercent = (static_cast<double>(stats.visibleCells) / static_cast<double>(stats.totalCells)) * 100.0;
    }

    return stats;
}
}

HtmlRenderer::HtmlRenderer(std::filesystem::path outputPath)
    : outputPath_(std::move(outputPath))
{
    if (outputPath_.has_parent_path())
    {
        std::filesystem::create_directories(outputPath_.parent_path());
    }
}

const std::filesystem::path& HtmlRenderer::outputPath() const
{
    return outputPath_;
}

void HtmlRenderer::render(const MapManager& map, const Rover& rover, Point requestedTarget, bool commandPending) const
{
    std::filesystem::path dataPath = outputPath_.parent_path() / "data.js";
    std::ofstream output(dataPath);
    
    const TelemetryStream telemetry = rover.telemetry();
    const Vec2 position = rover.position();
    const Point gridPosition = rover.gridPosition();
    const DashboardStats stats = calculateStats(map, rover, requestedTarget);
    const std::vector<Point> path = rover.remainingPath();
    const LidarScan scan = rover.lidarScan();
    
    const std::optional<Point> activeTarget = rover.activeTarget();
    const std::optional<Point> missionTarget = rover.missionTarget();
    const Point target = activeTarget ? *activeTarget : (missionTarget ? *missionTarget : requestedTarget);

    output << std::fixed << std::setprecision(2);
    output << "window.updateMarsData({\n";
    output << "  time: " << telemetry.timeSeconds << ",\n";
    output << "  state: \"" << roverStateToString(telemetry.state) << "\",\n";
    output << "  commandPending: " << (commandPending ? "true" : "false") << ",\n";
    output << "  position: { x: " << position.x << ", y: " << position.y << " },\n";
    output << "  gridPosition: { x: " << gridPosition.x << ", y: " << gridPosition.y << " },\n";
    output << "  battery: " << telemetry.batteryPercent << ",\n";
    output << "  distanceToTarget: " << stats.distanceToTarget << ",\n";
    output << "  visibilityPercent: " << stats.visibilityPercent << ",\n";
    output << "  eta: " << stats.estimatedArrivalSeconds << ",\n";
    output << "  pathNodes: " << stats.pathNodes << ",\n";
    output << "  lidarMin: " << telemetry.lidarMinDistance << ",\n";
    output << "  lidarHits: " << stats.lidarHits << ",\n";
    output << "  tilt: " << telemetry.tiltDegrees << ",\n";
    output << "  visibleCells: " << stats.visibleCells << ",\n";
    output << "  visibleObstacles: " << stats.visibleObstacles << ",\n";
    output << "  visibleSolarZones: " << stats.visibleSolarZones << ",\n";
    
    output << "  map: {\n";
    output << "    width: " << map.width() << ",\n";
    output << "    height: " << map.height() << ",\n";
    output << "    cells: [\n";
    bool firstCell = true;
    for (int y = 0; y < map.height(); ++y) {
        for (int x = 0; x < map.width(); ++x) {
            Point p{x, y};
            bool visible = map.isVisible(p);
            if (!visible) continue;
            if (!firstCell) output << ",";
            output << "[" << x << "," << y << "," << static_cast<int>(map.cellAt(p).terrain) << "]";
            firstCell = false;
        }
    }
    output << "    ]\n  },\n";

    output << "  path: [";
    bool firstPath = true;
    output << "[" << position.x << "," << position.y << "]";
    for (Point p : path) {
        output << ",[" << p.x << "," << p.y << "]";
    }
    output << "],\n";

    output << "  lidar: [";
    bool firstLidar = true;
    for (const auto& r : scan.readings) {
        if (!firstLidar) output << ",";
        output << "[" << r.angleRadians << "," << r.distance << "," << (r.hitObstacle ? "1" : "0") << "]";
        firstLidar = false;
    }
    output << "],\n";

    output << "  target: { x: " << target.x << ", y: " << target.y << " }\n";
    output << "});\n";
}
