#pragma once

#include "MapManager.h"
#include "Rover.h"
#include "Types.h"

#include <filesystem>
#include <string>

/// Exports the current simulation state as JSON for the React dashboard.
class HtmlRenderer
{
public:
    explicit HtmlRenderer(std::filesystem::path outputPath);

    const std::filesystem::path& outputPath() const;

    void render(const MapManager& map, const Rover& rover, Point requestedTarget, bool commandPending) const;

private:
    std::filesystem::path outputPath_;
};
