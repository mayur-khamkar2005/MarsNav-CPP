#include "CommandQueue.h"
#include "ConsoleRenderer.h"
#include "HtmlRenderer.h"
#include "MapManager.h"
#include "Rover.h"
#include "Telemetry.h"
#include "Types.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace
{
/// Represents the selected runtime output mode.
enum class OutputMode
{
    Ascii,
    Telemetry,
    Web
};

/// Stores command-line runtime options.
struct RuntimeOptions
{
    OutputMode outputMode = OutputMode::Ascii;
    Point target;
};

/// Clamps a target coordinate to the valid map interior.
/// @param target Requested target coordinate.
/// @param width Map width in cells.
/// @param height Map height in cells.
/// @return Target coordinate constrained to the map.
Point clampTarget(Point target, int width, int height)
{
    target.x = std::clamp(target.x, 0, width - 1);
    target.y = std::clamp(target.y, 0, height - 1);
    return target;
}

/// Reads a target from command-line arguments or standard input.
/// @param positionalArgs Non-flag command-line argument values.
/// @param width Map width in cells.
/// @param height Map height in cells.
/// @return Selected target coordinate.
Point readTarget(const std::vector<std::string>& positionalArgs, int width, int height)
{
    const Point defaultTarget{width - 3, height - 3};
    if (positionalArgs.size() >= 2)
    {
        return clampTarget({std::stoi(positionalArgs[0]), std::stoi(positionalArgs[1])}, width, height);
    }

    std::cout << "Enter target x y or press Enter for default ("
              << defaultTarget.x << " " << defaultTarget.y << "): ";

    std::string line;
    if (!std::getline(std::cin, line) || line.empty())
    {
        return defaultTarget;
    }

    std::istringstream parser(line);
    Point target = defaultTarget;
    parser >> target.x >> target.y;
    return clampTarget(target, width, height);
}

/// Parses runtime flags and target coordinates.
/// @param argc Number of command-line arguments.
/// @param argv Command-line argument values.
/// @param width Map width in cells.
/// @param height Map height in cells.
/// @return Parsed runtime options.
RuntimeOptions readOptions(int argc, char** argv, int width, int height)
{
    RuntimeOptions options;
    std::vector<std::string> positionalArgs;

    for (int index = 1; index < argc; ++index)
    {
        const std::string argument = argv[index];
        if (argument == "--telemetry")
        {
            options.outputMode = OutputMode::Telemetry;
        }
        else if (argument == "--ascii")
        {
            options.outputMode = OutputMode::Ascii;
        }
        else if (argument == "--web")
        {
            options.outputMode = OutputMode::Web;
        }
        else
        {
            positionalArgs.push_back(argument);
        }
    }

    options.target = readTarget(positionalArgs, width, height);
    return options;
}
}

/// Initializes the map, rover, delayed command queue, and simulation loop.
/// @param argc Number of command-line arguments.
/// @param argv Command-line argument values.
/// @return Process exit code, where zero means the mission completed successfully.
int main(int argc, char** argv)
{
    constexpr int mapWidth = 32;
    constexpr int mapHeight = 22;
    constexpr std::uint32_t mapSeed = 424242;
    constexpr double deltaTimeSeconds = 0.1;
    constexpr double maxSimulationSeconds = 180.0;

    auto map = std::make_unique<MapManager>(mapWidth, mapHeight, mapSeed);
    const Point start{1, 1};
    const RuntimeOptions options = readOptions(argc, argv, mapWidth, mapHeight);
    const Point target = options.target;

    map->clearArea(start, 2);
    map->clearArea(target, 2);

    auto rover = std::make_unique<Rover>(*map, start, 5);
    CommandQueue commandQueue(3.0);
    commandQueue.enqueueTarget(0.0, target);

    ConsoleRenderer renderer(std::cout);
    HtmlRenderer htmlRenderer("web/live.html");
    std::unique_ptr<TelemetryLogger> logger;
    if (options.outputMode == OutputMode::Telemetry)
    {
        logger = std::make_unique<TelemetryLogger>([&rover]() {
            return rover->telemetry();
        }, std::cout, std::chrono::milliseconds(100));
        logger->start();
    }
    else if (options.outputMode == OutputMode::Web)
    {
        htmlRenderer.render(*map, *rover, target, !commandQueue.empty());
        std::cout << "Web dashboard is updating at: " << htmlRenderer.outputPath().string() << std::endl;
        std::cout << "Open that file in your browser while this simulation runs." << std::endl;
    }

    bool deliveredMission = false;
    double simulationTime = 0.0;

    while (simulationTime <= maxSimulationSeconds)
    {
        for (const RoverCommand& command : commandQueue.popReady(simulationTime))
        {
            if (command.type == CommandType::SetTarget)
            {
                rover->acceptTarget(command.target);
                deliveredMission = true;
            }
        }

        rover->update(deltaTimeSeconds, simulationTime);
        if (options.outputMode == OutputMode::Ascii)
        {
            renderer.render(*map, *rover, target, !commandQueue.empty());
        }
        else if (options.outputMode == OutputMode::Web)
        {
            htmlRenderer.render(*map, *rover, target, !commandQueue.empty());
        }

        if (deliveredMission && commandQueue.empty() && rover->missionComplete())
        {
            break;
        }

        if (rover->state() == RoverState::Emergency)
        {
            break;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        simulationTime += deltaTimeSeconds;
    }

    if (logger)
    {
        logger->stop();
    }

    if (options.outputMode == OutputMode::Ascii)
    {
        std::cout << std::endl;
    }

    if (rover->missionComplete())
    {
        std::cout << "Mission complete at target (" << target.x << ", " << target.y << ")." << std::endl;
        return 0;
    }

    if (rover->state() == RoverState::Emergency)
    {
        std::cout << "Mission ended in EMERGENCY state." << std::endl;
        return 2;
    }

    std::cout << "Mission timed out before reaching target." << std::endl;
    return 1;
}
