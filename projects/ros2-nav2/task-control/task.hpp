#pragma once
#include <cmath>
#include <cstdint>
#include <string>
#include <unordered_set>

namespace evi_task {

// Arrival time uses a steady clock. Require independent streams and changing
// odometry stamps: replaying one zero sample is not evidence of a stopped base.
class Standstill {
  struct Stream {
    double last = -1, since = -1;
    bool fresh(double now) const {
      return last >= 0 && now >= last && now - last < 0.20;
    }
    void update(double now, bool zero) {
      if (!zero)
        since = -1;
      else if (!fresh(now) || since < 0)
        since = now;
      last = now;
    }
    bool quiet(double now) const {
      return fresh(now) && since >= 0 && last - since >= 0.40;
    }
  };
  Stream output_, odom_;
  int64_t stamp_ = 0;

 public:
  void reset_window() { output_.since = odom_.since = -1; }
  void output(double now, bool zero) {
    output_.update(now, zero);
    if (!zero) reset_window();
  }
  void odom(double now, int64_t stamp, double speed, double yaw_rate) {
    if (stamp <= stamp_) {
      reset_window();
      return;
    }
    stamp_ = stamp;
    const bool zero = std::abs(speed) <= 0.005 && std::abs(yaw_rate) <= 0.005;
    odom_.update(now, zero);
    if (!zero) reset_window();
  }
  bool fresh(double now) const {
    return output_.fresh(now) && odom_.fresh(now);
  }
  bool stopped(double now) const {
    return output_.quiet(now) && odom_.quiet(now);
  }
};

enum class Phase {
  IDLE,
  SENDING,
  RUNNING,
  STOPPING,
  VERIFYING,
  PAUSED,
  CANCELED,
  SUCCEEDED,
  ABORTED,
  FAILED
};

inline const char *name(Phase p) {
  switch (p) {
#define PHASE(x) \
  case Phase::x: \
    return #x
    PHASE(IDLE);
    PHASE(SENDING);
    PHASE(RUNNING);
    PHASE(STOPPING);
    PHASE(VERIFYING);
    PHASE(PAUSED);
    PHASE(CANCELED);
    PHASE(SUCCEEDED);
    PHASE(ABORTED);
    PHASE(FAILED);
#undef PHASE
  }
  return "UNKNOWN";
}

struct Task {
  Phase phase = Phase::IDLE, after_stop = Phase::IDLE;
  uint64_t revision = 0;
  std::string id, detail = "waiting for start";
  std::unordered_set<std::string> used;
  double deadline = 0, missing_since = -1;

  void change(Phase next, const std::string &why, double limit = 0) {
    phase = next;
    detail = why;
    deadline = limit;
    ++revision;
  }
  bool available() const {
    return phase == Phase::IDLE || phase == Phase::CANCELED ||
           phase == Phase::SUCCEEDED || phase == Phase::ABORTED;
  }
  // Validate first. Rejected commands never mutate the revision or the goal.
  std::string request(const std::string &op, const std::string &key,
                      uint64_t rev, bool ready, bool valid_pose, double now) {
    if (op == "start") {
      if (!available()) return "busy or faulted";
      if (key.empty() || key.size() > 64 ||
          key.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRST"
                                "UVWXYZ0123456789_-") != std::string::npos)
        return "invalid task ID";
      if (used.count(key)) return "task ID already used";
      if (rev != revision) return "stale revision";
      if (!valid_pose) return "expected finite planar map goal";
      if (!ready) return "navigation or stopped base not ready";
      used.insert(key);
      id = key;
      change(Phase::SENDING, "dispatching goal", now + 6);
      return {};
    }
    if (key != id || key.empty()) return "wrong task ID";
    if (rev != revision) return "stale revision";
    if (op == "resume" && phase == Phase::PAUSED) {
      if (!ready) return "navigation or stopped base not ready";
      change(Phase::SENDING, "resuming goal", now + 6);
    } else if (op == "cancel" && phase == Phase::PAUSED) {
      change(Phase::CANCELED, "discarded paused goal");
    } else if ((op == "cancel" || op == "pause") &&
               (phase == Phase::RUNNING || phase == Phase::SENDING)) {
      after_stop = op == "pause" ? Phase::PAUSED : Phase::CANCELED;
      change(Phase::STOPPING, "awaiting Nav2 cancellation", now + 6);
    } else {
      return "invalid transition";
    }
    return {};
  }

  void complete(Phase outcome, double now) {
    // Completion wins a race with pause. Never offer to resume a finished goal.
    if (outcome == Phase::CANCELED && phase == Phase::STOPPING)
      outcome = after_stop;
    after_stop = outcome;
    change(Phase::VERIFYING, "checking zero output and odometry", now + 5);
  }
  void tick(double now, bool stopped, bool streams_ok = true) {
    if (phase == Phase::RUNNING || phase == Phase::SENDING) {
      if (streams_ok) {
        missing_since = -1;
      } else if (missing_since < 0) {
        missing_since = now;
      } else if (now - missing_since >= .60) {
        change(Phase::FAILED, "output or odometry lost");
        return;
      }
    } else {
      missing_since = -1;
    }
    if (deadline > 0 && now >= deadline) {
      change(Phase::FAILED, std::string("timeout during ") + name(phase));
    } else if (phase == Phase::VERIFYING && stopped) {
      change(after_stop, "standstill confirmed");
    }
  }
};

}  // namespace evi_task
