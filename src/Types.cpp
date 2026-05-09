#include "Types.h"

/// Compares two grid points for exact coordinate equality.
/// @param other Point to compare with this point.
/// @return True when both x and y coordinates match.
bool Point::operator==(const Point& other) const
{
    return x == other.x && y == other.y;
}

/// Converts a terrain type to a stable display string.
/// @param terrain Terrain enum value to convert.
/// @return Human-readable terrain name.
std::string terrainToString(TerrainType terrain)
{
    switch (terrain)
    {
    case TerrainType::Flat:
        return "Flat";
    case TerrainType::Sand:
        return "Sand";
    case TerrainType::Slope:
        return "Slope";
    case TerrainType::Obstacle:
        return "Obstacle";
    case TerrainType::SolarZone:
        return "SolarZone";
    }

    return "Unknown";
}

/// Converts a rover state to a stable display string.
/// @param state Rover state enum value to convert.
/// @return Human-readable rover state name.
std::string roverStateToString(RoverState state)
{
    switch (state)
    {
    case RoverState::Idle:
        return "IDLE";
    case RoverState::Scanning:
        return "SCANNING";
    case RoverState::Moving:
        return "MOVING";
    case RoverState::Recharging:
        return "RECHARGING";
    case RoverState::Emergency:
        return "EMERGENCY";
    }

    return "UNKNOWN";
}
