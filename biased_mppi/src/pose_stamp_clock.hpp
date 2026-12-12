#pragma once

#include <cmath>
#include <cstdint>
#include <deque>
#include <optional>

// PoseStampClock 클래스는 이해담 담당 (12/06 시계 점프 때 위치 나이 계산 수정, 9df3706). 국소이가 svg_mppi(12/07)와 biased_mppi(12/10)로 옮김
// A pose header uses the ROS clock. Keep recent ROS-to-steady mappings so
// a queued pose stamped before a clock step can still retain its real age.
class PoseStampClock {
public:
  std::optional<double> receive(std::int64_t stamp_ns, std::int64_t wall_ns, double steady_s) {
    constexpr double max_latency_s = 1.0;
    constexpr double clock_step_s = 0.050;
    if (wall_ns_) {
      const double wall_elapsed = (wall_ns - *wall_ns_) * 1e-9;
      const double steady_elapsed = steady_s - steady_s_;
      if (std::abs(wall_elapsed - steady_elapsed) > clock_step_s) {
        past_clocks_.push_back({*wall_ns_, steady_s_, epoch_start_s_, steady_s});
        // A header from the new epoch may precede the first observation of the step.
        epoch_start_s_ = steady_s_;
      }
    }
    wall_ns_ = wall_ns;
    steady_s_ = steady_s;
    while (!past_clocks_.empty() && steady_s - past_clocks_.front().end_s >= max_latency_s) {
      past_clocks_.pop_front();
    }

    // A repeated PF header keeps the original pose age anchor.
    if (stamp_ns_ && stamp_ns == *stamp_ns_) {
      return std::nullopt;
    }
    stamp_ns_ = stamp_ns;

    const double latency_s = (wall_ns - stamp_ns) * 1e-9;
    if (latency_s >= 0.0 && latency_s < max_latency_s &&
        steady_s - latency_s >= epoch_start_s_) {
      return latency_s;
    }
    for (auto it = past_clocks_.rbegin(); it != past_clocks_.rend(); ++it) {
      const double stamp_steady_s = it->steady_s + (stamp_ns - it->wall_ns) * 1e-9;
      const double age_s = steady_s - stamp_steady_s;
      if (age_s >= 0.0 && age_s < max_latency_s &&
          stamp_steady_s >= it->start_s && stamp_steady_s <= it->end_s) {
        return age_s;
      }
    }
    return 0.0;
  }

private:
  struct ClockEpoch {
    std::int64_t wall_ns;
    double steady_s;
    double start_s;
    double end_s;
  };
  std::optional<std::int64_t> wall_ns_;
  std::optional<std::int64_t> stamp_ns_;
  double steady_s_ = 0.0;
  double epoch_start_s_ = 0.0;
  std::deque<ClockEpoch> past_clocks_;
};
