#pragma once

#include "Types.h"

#include <deque>
#include <vector>

/// Represents the supported delayed command categories.
enum class CommandType
{
    SetTarget
};

/// Stores a delayed command sent to the rover.
struct RoverCommand
{
    CommandType type = CommandType::SetTarget;
    Point target;
    double issuedAtSeconds = 0.0;
    double executeAtSeconds = 0.0;
};

/// Simulates Mars-Earth command latency with a fixed execution delay.
class CommandQueue
{
public:
    /// Creates a delayed command queue.
    /// @param delaySeconds Command latency in simulated seconds.
    explicit CommandQueue(double delaySeconds);

    /// Queues a target command for future execution.
    /// @param currentTimeSeconds Current simulation time.
    /// @param target Target coordinate to deliver after the delay.
    void enqueueTarget(double currentTimeSeconds, Point target);

    /// Returns all commands whose execution time has arrived.
    /// @param currentTimeSeconds Current simulation time.
    /// @return Ready commands in original queue order.
    std::vector<RoverCommand> popReady(double currentTimeSeconds);

    /// Checks whether any delayed commands are waiting.
    /// @return True when there are no pending commands.
    bool empty() const;

private:
    double delaySeconds_ = 3.0;
    std::deque<RoverCommand> queue_;
};
