#pragma once
#include "kinodynamic.hpp"
#include <chrono>
#include <string>
namespace hw9 {
// Keep the part of the guide supported by overlapping, observed free boxes.
// A greedy cover minimizes unnecessary end-to-end stops and tiny segments.
inline Route localRoute(const Map &map, const Path &path, double horizon) {
  Route r;
  if (path.size() < 2 || !map.known(map.index(path[0])))
    return r;
  int last = 0;
  double length = 0;
  while (last + 1 < int(path.size())) {
    double d = (path[last + 1] - path[last]).norm();
    if (length + d > horizon + 1e-7 || !map.known(map.index(path[last + 1])))
      break;
    length += d;
    ++last;
  }
  r.points.push_back(path.front());
  for (int i = 0; i < last && r.boxes.size() < 6;) {
    Box b;
    int j = last;
    while (j > i && !map.corridor(path[i], path[j], b))
      --j;
    if (j == i)
      break;
    r.boxes.push_back(b);
    r.points.push_back(path[j]);
    i = j;
  }
  if (r.boxes.size() > 1 && (r.points.back() - r.points[r.points.size() - 2]).norm() < .36 &&
      (r.points.back() - path.back()).norm() > .01) {
    r.boxes.pop_back();
    r.points.pop_back();
  }
  return r;
}
struct Plan {
  Path guide;
  Curve front;
  KinoStats kino;
  int qpCalls = 0;
  Route route;
  Curve curve;
  int cuts = 0;
  bool final = false;
  std::string why;
};
inline Plan plan(const Map &m, const State &x, const V &goal, const Limits &lim,
                 const KinoConfig &cfg = KinoConfig()) {
  Plan p;
  if (!m.known(m.index(x.p))) {
    p.why = "START_UNKNOWN_OR_BLOCKED";
    return p;
  }
  if (m.wall(m.index(goal))) {
    p.why = "GOAL_BLOCKED";
    return p;
  }
  p.guide = m.guide(x.p, goal, lim.unknown);
  if (p.guide.empty()) {
    p.why = "NO_GUIDE";
    return p;
  }
  if (cfg.enabled) {
    // Choose a local goal on the known part of the global A* guide.
    int last = 0;
    double arc = 0;
    while (last + 1 < int(p.guide.size())) {
      arc += (p.guide[last + 1] - p.guide[last]).norm();
      if (arc > lim.horizon + 1e-7 || !m.known(m.index(p.guide[last + 1])))
        break;
      ++last;
    }
    p.why = "NO_VISIBLE_PREFIX";
    // Try a nearer subgoal only through a new six-dimensional search.
    for (int j = last; j > 0 && p.kino.searches < 3; j -= 3) {
      V end = p.guide[j];
      p.final = (end - goal).norm() < 1e-5;
      if (!p.final && (end - x.p).norm() < .08)
        break;
      KinoConfig budget = cfg;
      budget.maxExpanded -= p.kino.expanded;
      if (budget.maxExpanded <= 0) {
        p.why = "KINO_BUDGET";
        break;
      }
      if (!kino::search(m, x, end, lim, budget, p.front, p.kino, p.why))
        continue;
      p.route = kino::corridor(m, p.front);
      if (p.route.boxes.empty()) {
        p.why = "KINO_NO_BOX";
        continue;
      }
      ++p.qpCalls;
      if (minimumSnap(p.route, x, lim, p.curve, p.cuts) && p.curve.visible(m)) {
        p.why = p.final ? "KINO_FINAL" : "KINO_ROLL";
        return p;
      }
      p.curve.clear();
      p.why = "KINO_QP_REJECTED";
    }
    return p;
  }
  p.route = localRoute(m, p.guide, lim.horizon);
  while (!p.route.boxes.empty()) {
    p.final = (p.route.points.back() - goal).norm() < 1e-5;
    if (!p.final && (p.route.points.back() - x.p).norm() < .08)
      break;
    ++p.qpCalls;
    if (minimumSnap(p.route, x, lim, p.curve, p.cuts) && p.curve.visible(m)) {
      p.why = p.final ? "FINAL" : "ROLL";
      return p;
    }
    p.curve.clear();
    p.route.boxes.pop_back();
    p.route.points.pop_back();
    p.why = "QP_REJECTED";
  }
  if (p.why.empty())
    p.why = "NO_VISIBLE_PREFIX";
  return p;
}
enum Mode { IDLE, SEEK, TRACK, FINISH, BACKUP, BRAKING, HOLD, REACHED, FAULT };
inline const char *modeName(Mode k) {
  static const char *names[] = {"IDLE",    "SEEK", "TRACK",   "FINISH", "BACKUP",
                                "BRAKING", "HOLD", "REACHED", "FAULT"};
  return names[k];
}
struct Event {
  bool send = false, abort = false, attempt = false;
  std::string note;
  double ms = 0;
};
// Same supervisor for ROS and the offline clocks. Each accepted local plan
// includes its complete stop suffix, already loaded on the trajectory server.
struct Supervisor {
  Limits lim;
  KinoConfig kino;
  Mode mode = IDLE;
  Curve active;
  Plan latest;
  V goal = V::Zero();
  double stamp = 0, next = 0;
  int retries = 0;
  double waiting = -1;
  bool changed = false;
  void target(const V &p) {
    goal = p;
    waiting = -1;
    changed = true;
    retries = 0;
    next = 0;
    if (active.empty())
      mode = SEEK;
  }
  State reference(double t) const { return active.eval(t - stamp); }
  Event tick(const Map &m, const State &odom, double now, bool fresh, bool fail = false) {
    Event e;
    if (mode == IDLE || mode == FAULT || mode == HOLD || mode == REACHED)
      return e;
    const double age = std::max(0., now - stamp), remain = active.duration() - age;
    const bool moving = !active.empty() && remain > 1e-5;
    Curve suffix;
    if (moving)
      suffix = active.section(age, active.duration());
    if (moving && !suffix.visible(m)) {
      // Newly invalid committed path: only switch to a checked immediate stop.
      Curve stop = brake(m, reference(now), lim);
      if (stop.empty()) {
        active.clear();
        mode = FAULT;
        e.abort = true;
        e.note = "NO_VALID_BRAKE";
        return e;
      }
      active = stop;
      stamp = now;
      mode = BRAKING;
      e.send = true;
      e.note = "EMERGENCY_BRAKE";
      return e;
    }
    if (!fresh) {
      if (moving && mode != BACKUP && mode != BRAKING) {
        mode = BACKUP;
        e.note = "STALE_STOP_SUFFIX";
      } else if (!moving && mode != SEEK) {
        mode = SEEK;
        active.clear();
        e.note = "WAIT_FRESH_DATA";
      }
      return e;
    }
    if (mode == BACKUP || mode == BRAKING) {
      if (moving)
        return e;
      if (odom.v.norm() > .15) {
        if (remain < -3) {
          mode = HOLD;
          active.clear();
          e.note = "SETTLE_TIMEOUT";
        }
        return e;
      }
      active.clear();
      mode = SEEK;
      next = now + .12;
    }
    if (!changed && mode == FINISH) {
      if (moving)
        return e;
      if ((goal - odom.p).norm() <= .18 && odom.v.norm() <= .18) {
        mode = REACHED;
        active.clear();
        e.note = "GOAL_REACHED";
        return e;
      }
      if (remain < -4) {
        mode = HOLD;
        active.clear();
        e.note = "FINAL_TRACKING_TIMEOUT";
      }
      return e;
    }
    if (now < next)
      return e;
    if (!moving && odom.v.norm() > .2) {
      if (waiting < 0)
        waiting = now;
      if (now - waiting > 4) {
        mode = HOLD;
        active.clear();
        e.note = "START_NOT_SETTLED";
      }
      return e;
    }
    waiting = -1;
    if (!moving && (goal - odom.p).norm() <= .06 && m.known(m.index(odom.p))) {
      mode = REACHED;
      active.clear();
      e.note = "ALREADY_AT_GOAL";
      return e;
    }
    if (moving && remain < lim.lead + .03 && !changed)
      return e;
    // Replay the old prefix during compute/transport. Both references agree
    // through the splice, including v and a. Reject stale results.
    double lead = moving ? std::min(remain, lim.lead) : 0;
    Curve prefix = moving ? active.section(age, age + lead) : Curve();
    State start = moving ? reference(now + lead) : State(odom.p, odom.v);
    auto begin = std::chrono::steady_clock::now();
    latest = fail ? Plan() : plan(m, start, goal, lim, kino);
    if (fail)
      latest.why = "INJECTED_FAILURE";
    e.ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
    e.attempt = true;
    changed = false;
    e.note = latest.why;
    if (e.ms > lim.lead * 1000 * .88) {
      latest.curve.clear();
      e.note = "DEADLINE";
    }
    if (latest.curve.empty()) {
      if (moving) {
        mode = BACKUP;
        e.note = "STOP_SUFFIX_" + e.note;
      } else {
        active.clear();
        if (++retries > 3 || e.note == "GOAL_BLOCKED") {
          mode = HOLD;
          e.note = "HOLD_" + e.note;
        } else {
          mode = SEEK;
          next = now + .35;
        }
      }
      return e;
    }
    active = prefix;
    active.insert(active.end(), latest.curve.begin(), latest.curve.end());
    mode = latest.final ? FINISH : TRACK;
    stamp = now;
    next = now + lim.period;
    retries = 0;
    e.send = true;
    return e;
  }
};
} // namespace hw9
