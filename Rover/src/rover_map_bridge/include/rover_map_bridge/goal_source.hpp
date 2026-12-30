#pragma once

#include <array>
#include <cstdint>

namespace rover_map_bridge {
// Jazzy's Controller interface receives a path, not the action handle.
// The hosting server can expose its current handle on the control thread.
class GoalSource {
 public:
  virtual ~GoalSource() = default;
  virtual std::array<uint8_t, 16> currentGoal() const = 0;
};
}  // namespace rover_map_bridge
