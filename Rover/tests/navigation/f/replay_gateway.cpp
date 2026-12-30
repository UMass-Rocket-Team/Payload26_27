// Offline timing diagnostic. Read only recorded targets and observer tick times.
#include "motion.hpp"

#include <cstdint>
#include <iomanip>
#include <iostream>
#include <vector>

namespace {
using rover_control::MotionCommand;
using rover_control::MotionLimiter;
using Time = std::int64_t;
constexpr Time window = 3000000000;
constexpr Time period = 50000000;
constexpr Time phase_step = 100000;

struct Target {
  Time ns;
  MotionCommand command;
};

void replay(const std::vector<Target> &targets, const std::vector<Time> &ticks, Time phase,
            bool spin, const char *schedule) {
  MotionLimiter limiter;
  const auto seconds = [](Time ns) { return ns * 1e-9; };
  // All windows start from a verified zero. Prime the first tick with the
  // preceding interval, so the limiter's first-call dt=0 is outside the window.
  limiter.tick(seconds(phase < 0 ? ticks.front() : ticks.front() - period));
  std::size_t index = 0;
  double travel = 0., peak = 0.;
  int moving_ticks = 0, zero_targets = 0;
  for (std::size_t i = phase < 0 ? 1 : 0; i < ticks.size(); ++i) {
    const auto now = ticks[i];
    while (index < targets.size() && targets[index].ns <= now) {
      const auto &target = targets[index++];
      if (!limiter.receive(target.command, {}, seconds(target.ns)))
        throw std::runtime_error("Invalid target");
    }
    const auto output = limiter.tick(seconds(now));
    const auto speed = spin ? output.angular : output.linear;
    const auto next = i + 1 == ticks.size() ? window : ticks[i + 1];
    travel += speed * seconds(next - now);
    peak = std::max(peak, std::abs(speed));
    moving_ticks += speed != 0.;
    if (!index || (!targets[index - 1].command.linear && !targets[index - 1].command.angular))
      ++zero_targets;
  }
  std::cout << schedule << ',' << phase << ',' << travel << ',' << peak << ',' << moving_ticks << ','
            << zero_targets << '\n';
}
}  // namespace

int main() {
  bool spin;
  std::size_t count;
  if (!(std::cin >> spin >> count)) return 1;
  std::vector<Target> targets(count);
  for (auto &target : targets)
    if (!(std::cin >> target.ns >> target.command.linear >> target.command.angular)) return 1;
  if (!(std::cin >> count) || count < 2) return 1;
  std::vector<Time> measured(count);
  for (auto &tick : measured)
    if (!(std::cin >> tick)) return 1;
  std::cout << std::setprecision(17);
  replay(targets, measured, -1, spin, "observed");
  for (Time phase = 0; phase < period; phase += phase_step) {
    std::vector<Time> ticks;
    for (Time t = phase; t < window; t += period) ticks.push_back(t);
    replay(targets, ticks, phase, spin, "fixed");
    // Shift the first observed output to the requested phase. Preserve all
    // recorded intervals and use one nominal period if the trace ends early.
    ticks.clear();
    for (std::size_t i = 1; i < measured.size(); ++i) {
      const auto t = phase + measured[i] - measured[1];
      if (t >= window) break;
      ticks.push_back(t);
    }
    if (ticks.back() + period < window) ticks.push_back(ticks.back() + period);
    replay(targets, ticks, phase, spin, "variable");
  }
}
