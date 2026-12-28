// Standalone regression suite. Assumes perfect tracking, not SO3 dynamics.
#include "hw9/rolling.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
using namespace hw9;
namespace {
void require(bool ok, std::string message) {
  if (!ok)
    throw std::runtime_error(message);
}
void scan(const Sensor &world, Map &map, V p) {
  world.scan(p, 5, [&](int i, bool hit) { map.observe(i, hit); });
}
void checkCurve(const Curve &c, const Map &m, const Limits &l) {
  require(!c.empty() && c.visible(m), "unverified curve");
  State prev;
  bool first = true;
  for (const Piece &s : c) {
    require(s.bounded(l, 4), "unbounded controls");
    State a = s.eval(0);
    if (!first) {
      require((a.p - prev.p).norm() < 2e-6 && (a.v - prev.v).norm() < 2e-6 &&
                  (a.a - prev.a).norm() < 2e-5,
              "C2 discontinuity");
    }
    first = false;
    prev = s.eval(s.t);
    auto coeff = s.power();
    for (int i = 0; i <= 50; i++) {
      double u = i / 50.;
      V p = V::Zero(), v = p, acc = p;
      for (int j = 7; j >= 0; j--) {
        p = p * u + coeff[j];
        if (j > 0)
          v = v * u + j * coeff[j] / s.t;
        if (j > 1)
          acc = acc * u + j * (j - 1) * coeff[j] / (s.t * s.t);
      }
      State ref = s.eval(u * s.t);
      require((p - ref.p).norm() < 1e-6 && (v - ref.v).norm() < 1e-6 && (acc - ref.a).norm() < 1e-4,
              "server coefficient mismatch");
    }
  }
  require(prev.v.norm() < 1e-6 && prev.a.norm() < 2e-6, "missing stop suffix");
}
// The front end is C1. Only the optimized curve must match acceleration.
void checkFront(const Curve &path, const Map &map, const Limits &l, const State &start,
                const V &goal, const KinoStats &st) {
  require(!path.empty() && st.expanded > 0 && st.shots > 0 && int(path.size()) == st.primitives + 1,
          "invalid search statistics");
  State prev = start;
  for (const auto &seg : path) {
    const State x = seg.eval(0);
    require((prev.p - x.p).norm() < 1e-6 && (prev.v - x.v).norm() < 1e-6, "broken kino connection");
    require(seg.bounded(l, 3) && seg.visible(map), "unsafe front end");
    prev = seg.eval(seg.t);
  }
  require((prev.p - goal).norm() < 1e-6 && prev.v.norm() < 1e-6, "invalid shot");
}
void testKino() {
  Map m(Grid(10, 8, 4, .2));
  Limits l;
  KinoConfig k;
  k.enabled = true;
  State start(V(-1.7, .1, 1.5), V(.6, -.1, .2));
  V end(1.7, .1, 1.5), u(.1, -1, .8);
  Piece p = kino::primitive(start, u, k.dt);
  for (double t : {.0, .11, .24, k.dt}) {
    State a = kino::advance(start, u, t), b = p.eval(t);
    require((a.p - b.p).norm() < 1.e-8 && (a.v - b.v).norm() < 1.e-8 && (a.a - b.a).norm() < 1.e-8,
            "primitive integration");
  }
  require(!kino::connect(start, end, .12).bounded(l, 3), "impossible shot");
  Estimate h = kino::estimate(end - start.p, V::Zero(), k.rho, 0.);
  require(std::abs(h.time - std::pow(36 * (end - start.p).squaredNorm() / k.rho, .25)) < 1e-6,
          "rest heuristic");
  for (V v : {V(2.9, 0, 0), V(-1.6, .5, .1), V(1.2, .2, 0)}) {
    V d(.4, 0, 0);
    Estimate z = kino::estimate(d, v, k.rho, .08);
    for (double t = .08; t < 8; t += .001)
      require(z.cost <= k.rho * t + 12 * d.squaredNorm() / (t * t * t) - 12 * d.dot(v) / (t * t) +
                            4 * v.squaredNorm() / t + 1e-7,
              "heuristic minimum");
  }
  Curve path;
  KinoStats stats;
  std::string why;
  require(!kino::search(m, start, end, l, k, path, stats, why) && path.empty(),
          "entered unobserved map");
  for (int i = 0; i < int(m.cells.size()); ++i)
    m.observe(i, false);
  k.maxExpanded = 1;
  Plan fail = plan(m, start, end, l, k);
  require(fail.why == "KINO_BUDGET" && fail.kino.expanded == 1 && fail.curve.empty() &&
              !fail.qpCalls,
          "budget bypass");
  k.maxExpanded = 600;
  stats = KinoStats();
  require(kino::search(m, start, end, l, k, path, stats, why), "free-space search");
  checkFront(path, m, l, start, end, stats);
  require(stats.primitives > 0 && stats.generated >= 53, "no motion primitives");
  for (int i = 0; i < m.size.z(); i++)
    m.observe(m.id(I(25, 20, i)), true);
  Piece cross = kino::primitive(State(V(-.45, .1, 1.5), V(2.5, 0, 0)), V::Zero(), k.dt);
  require(m.known(m.index(cross.b[0])) && m.known(m.index(cross.b[7])) && !cross.visible(m),
          "missed intermediate obstacle");
  require(!kino::connect(State(start.p), end, 4.).visible(m), "shot through pillar");
  stats = KinoStats();
  require(kino::search(m, State(start.p), end, l, k, path, stats, why), "pillar detour");
  checkFront(path, m, l, State(start.p), end, stats);
  auto r = kino::corridor(m, path);
  require(r.boxes.size() >= 2, "lost bend in corridor");
  std::cerr << "PASS kino integration, heuristic, budget, shot, pillar detour, corridor and "
               "continuous collision checks\n";
}
void unit() {
  Sensor w(12, 10, 4, .2);
  Map m(w);
  V a(-2.9, .1, 1.5), b(2.1, .1, 1.5);
  require(!m.guide(a, b).empty(), "unknown guide");
  require(plan(m, State(a), b, Limits()).curve.empty(), "unknown execution");
  require(m.guide(a, V(10, 0, 1)).empty(), "out-of-map target");
  for (int y = 0; y < w.size.y(); y++)
    for (int z = 0; z < w.size.z(); z++)
      w.cells[w.id(I(30, y, z))] = OCC;
  scan(w, m, a);
  require(m.at(m.index(V(.9, .1, 1.5))) == UNKNOWN, "see through wall");
  auto old = m.cells;
  auto count = m.count;
  scan(w, m, a);
  require(old == m.cells && count == m.count, "duplicate changed map");
  for (int k = 0; k < int(w.cells.size()); k++)
    m.observe(k, w.cells[k] == OCC);
  require(m.guide(a, b).empty(), "sealed wall");
  Sensor open(12, 10, 4, .2);
  Map known(open);
  scan(open, known, a);
  Limits l;
  State x(a, V(1.4, .05, 0), V(.1, -.2, 0));
  Curve stop = brake(known, x, l);
  checkCurve(stop, known, l);
  require((stop.eval(0).a - x.a).norm() < 1e-7 && (stop.eval(0).v - x.v).norm() < 1e-7,
          "brake boundary");
  Route bad;
  bad.points = {a, a + V(1, 0, 0)};
  bad.boxes.push_back({a - V::Ones(), a + V::Constant(.1)});
  Curve candidate;
  int cuts = 0;
  require(!minimumSnap(bad, x, l, candidate, cuts), "infeasible box");
  Route turn;
  turn.points = {a, a + V(1.5, 0, 0), a + V(1.5, 1., 0)};
  for (int i = 0; i < 2; i++) {
    Box box;
    require(known.corridor(turn.points[i], turn.points[i + 1], box), "empty corridor");
    turn.boxes.push_back(box);
  }
  require(minimumSnap(turn, State(a), l, candidate, cuts), "multi-segment QP");
  checkCurve(candidate, known, l);
  for (int i = 0; i < 2; i++)
    for (auto v : candidate[i].b)
      require(turn.boxes[i].contains(v, 1e-6), "box constraint");
  for (int k = 0; k < 2; k++) {
    Supervisor q;
    q.target(V(.5, .1, 1.5));
    Map obs = known;
    require(q.tick(obs, State(a), 1., true).send, "braking fixture");
    State s = q.reference(1.8);
    int key = obs.id(obs.index(s.p + V(k ? 0 : 2.3, 0, 0)));
    obs.observe(key, true);
    Event e = q.tick(obs, s, 1.8, true);
    if (k)
      require(e.abort && q.mode == FAULT && q.active.empty(), "unsafe stop was accepted");
    else {
      require(e.send && q.mode == BRAKING, "missing emergency brake");
      checkCurve(q.active, obs, q.lim);
    }
  }
  std::cerr << "PASS unknown / bounds / occlusion / duplicate / sealed wall / infeasible QP / turn "
               "/ valid and impossible brake\n";
}
void replay(const std::string &name, int seed, int failure, bool stale, Mode expected, bool kin) {
  Sensor world(30, 30, 4, .2);
  Map map(world), truth(world);
  if (seed) {
    std::string path = "tests/fixtures/seed" + std::to_string(seed) + ".txt";
    std::ifstream input(path.c_str());
    require(bool(input), "run from workspace root");
    int i;
    while (input >> i) {
      world.cells.at(i) = OCC;
      truth.observe(i, true);
    }
  }
  State x(V(-14, 0, 1.5));
  V goal(10, 0, 1.5);
  Supervisor q;
  q.kino.enabled = kin;
  q.target(goal);
  double len = 0, vmax = 0, amax = 0, t = 0;
  int backup = 0, cuts = 0, hits = 0, collide = 0;
  std::vector<double> times;
  std::string status;
  for (int it = 0; it <= 4500; it++) {
    t = it * .02;
    if (!q.active.empty()) {
      // Check against withheld truth every 2 ms, independently of the planner.
      for (int j = 9; j >= 0; j--) {
        State y = q.reference(t - j * .002);
        I c = world.index(y.p);
        hits += world.at(c) == OCC;
        collide += truth.wall(c);
        len += (y.p - x.p).norm();
        x = y;
        vmax = std::max(vmax, x.v.norm());
        amax = std::max(amax, x.a.norm());
      }
    }
    bool fresh = !(stale && t >= 1.4 && t < 4.);
    if (it % 5 == 0 && fresh)
      scan(world, map, x.p);
    bool wasMoving = !q.active.empty() && q.stamp + q.active.duration() > t;
    Event e = q.tick(map, x, t, fresh, int(times.size()) + 1 == failure);
    if (e.attempt) {
      times.push_back(e.ms);
      cuts += q.latest.cuts;
    }
    if (!e.note.empty()) {
      status = e.note;
      if (q.mode == BACKUP || q.mode == BRAKING)
        backup++;
    }
    if (e.send) {
      checkCurve(q.active, map, q.lim);
      State s = q.reference(t);
      if (wasMoving)
        require((s.p - x.p).norm() < 1e-6 && (s.v - x.v).norm() < 1e-6 && (s.a - x.a).norm() < 1e-5,
                "replan jump");
      if (q.mode == TRACK || q.mode == FINISH) {
        const auto &p = q.latest;
        if (kin)
          checkFront(p.front, map, q.lim, p.curve.eval(0), p.route.points.back(), p.kino);
        else
          require(p.front.empty() && p.kino.expanded == 0, "rolling mode used kino");
        require((p.route.points.back() - p.route.points.front()).norm() <= q.lim.horizon + 1e-6,
                "nonlocal plan");
        for (size_t i = 0; i < p.curve.size(); i++)
          for (auto v : p.curve[i].b)
            require(p.route.boxes[i].contains(v, 1e-6), "trajectory left SFC");
      }
    }
    if (q.mode == HOLD || q.mode == FAULT || q.mode == REACHED)
      break;
  }
  std::sort(times.begin(), times.end());
  double p95 = times.empty() ? -1 : times[size_t(std::ceil(.95 * times.size())) - 1];
  std::cout << std::fixed << std::setprecision(4) << (kin ? "kino," : "rolling,") << name << ','
            << modeName(q.mode) << ',' << status << ',' << t << ',' << len << ','
            << (x.p - goal).norm() << ',' << times.size() << ',' << p95 << ',' << backup << ','
            << cuts << ',' << vmax << ',' << amax << ',' << hits << ',' << collide << std::endl;
  require(q.mode == expected, name + " unexpected exit " + status);
  require(!hits && !collide, name + " sampled obstacle");
  require(vmax <= q.lim.v + 1e-5 && amax <= q.lim.a + 1e-5, name + " bounds");
  if (failure > 0 || stale || seed == 27)
    require(backup > 0, name + " missing stop");
  if (seed == 27)
    require(status == "HOLD_GOAL_BLOCKED", "unexpected reason");
  if (!seed && failure < 0 && !stale)
    require(cuts > 0, "constraints never active");
}
} // namespace
int main() {
  try {
    unit();
    testKino();
    std::cout
        << "mode,scene,state,reason,sim_s,length_m,goal_error_m,calls,p95_ms,stops,qp_cuts,vmax,"
           "amax,hit_samples,inflated_samples\n";
    for (bool kin : {false, true}) {
      replay("empty", 0, -1, false, REACHED, kin);
      replay("seed7", 7, -1, false, REACHED, kin);
      replay("seed17", 17, -1, false, REACHED, kin);
      replay("seed27", 27, -1, false, HOLD, kin);
      replay("fail_3", 0, 3, false, REACHED, kin);
      replay("stale", 0, -1, true, REACHED, kin);
    }
    std::cerr << "PASS replay and normalized position/velocity/acceleration round trips\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << "FAIL " << e.what() << "\n";
    return 1;
  }
}
