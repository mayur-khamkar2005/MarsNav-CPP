#include "CommandQueue.h"

/// Creates a delayed command queue.
/// @param delaySeconds Command latency in simulated seconds.
CommandQueue::CommandQueue(double delaySeconds)
    : delaySeconds_(delaySeconds)
{
}

/// Queues a target command for future execution.
/// @param currentTimeSeconds Current simulation time.
/// @param target Target coordinate to deliver after the delay.
void CommandQueue::enqueueTarget(double currentTimeSeconds, Point target)
{
    queue_.push_back({CommandType::SetTarget, target, currentTimeSeconds, currentTimeSeconds + delaySeconds_});
}

/// Returns all commands whose execution time has arrived.
/// @param currentTimeSeconds Current simulation time.
/// @return Ready commands in original queue order.
std::vector<RoverCommand> CommandQueue::popReady(double currentTimeSeconds)
{
    std::vector<RoverCommand> ready;
    while (!queue_.empty() && queue_.front().executeAtSeconds <= currentTimeSeconds)
    {
        ready.push_back(queue_.front());
        queue_.pop_front();
    }

    return ready;
}

/// Checks whether any delayed commands are waiting.
/// @return True when there are no pending commands.
bool CommandQueue::empty() const
{
    return queue_.empty();
}
