#pragma once

#include <string>

/// Represents the terrain classes used by the rover planner and simulator.
enum class TerrainType
{
    Flat,
    Sand,
    Slope,
    Obstacle,
    SolarZone
};

/// Represents the rover finite state machine states.
enum class RoverState
{
    Idle,
    Scanning,
    Moving,
    Recharging,
    Emergency
};

/// Represents an integer grid coordinate.
struct Point
{
    int x = 0;
    int y = 0;

    /// Compares two grid points for exact coordinate equality.
    /// @param other Point to compare with this point.
    /// @return True when both x and y coordinates match.
    bool operator==(const Point& other) const;
};

/// Represents a two-dimensional continuous position or velocity.
struct Vec2
{
    double x = 0.0;
    double y = 0.0;
};

/// Converts a terrain type to a stable display string.
/// @param terrain Terrain enum value to convert.
/// @return Human-readable terrain name.
std::string terrainToString(TerrainType terrain);

/// Converts a rover state to a stable display string.
/// @param state Rover state enum value to convert.
/// @return Human-readable rover state name.
std::string roverStateToString(RoverState state);
