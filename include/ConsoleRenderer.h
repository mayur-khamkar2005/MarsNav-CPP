#pragma once

#include "MapManager.h"
#include "Rover.h"
#include "Types.h"

#include <cstddef>
#include <iosfwd>
#include <optional>
#include <vector>

/// Renders the rover simulation as a live ASCII dashboard in the terminal.
class ConsoleRenderer
{
public:
    /// Creates a renderer that writes to a terminal stream.
    /// @param output Stream receiving the rendered dashboard.
    explicit ConsoleRenderer(std::ostream& output);

    /// Draws the full simulation dashboard and map.
    /// @param map Terrain map to render.
    /// @param rover Rover whose state is drawn on the map.
    /// @param requestedTarget Mission target requested by the operator.
    /// @param commandPending True while the delayed command has not reached the rover.
    void render(const MapManager& map, const Rover& rover, Point requestedTarget, bool commandPending) const;

private:
    /// Converts a grid coordinate to an index into a row-major mask.
    /// @param point Grid coordinate to convert.
    /// @param width Width of the associated grid.
    /// @return Row-major index.
    static std::size_t maskIndex(Point point, int width);

    /// Builds a quick lookup mask for the remaining path.
    /// @param map Terrain map that provides dimensions.
    /// @param path Remaining planned path to mark.
    /// @return Row-major mask with one for path cells and zero elsewhere.
    static std::vector<unsigned char> buildPathMask(const MapManager& map, const std::vector<Point>& path);

    /// Selects the symbol for a single map cell.
    /// @param map Terrain map containing visibility and terrain data.
    /// @param point Grid coordinate being rendered.
    /// @param roverCell Current rover grid coordinate.
    /// @param displayTarget Target coordinate to draw when available.
    /// @param pathMask Row-major mask of planned path cells.
    /// @return ASCII symbol for the cell.
    static char symbolForCell(const MapManager& map,
                              Point point,
                              Point roverCell,
                              std::optional<Point> displayTarget,
                              const std::vector<unsigned char>& pathMask);

    /// Converts visible terrain to a compact ASCII symbol.
    /// @param terrain Terrain type to display.
    /// @return ASCII terrain symbol.
    static char symbolForTerrain(TerrainType terrain);

    std::ostream& output_;
};
