#include "hw9/kinodynamic.hpp"
#include <chrono>
#include <unordered_map>
namespace hw9 {
namespace kino {
// Eliminate the optimal cubic for a fixed duration:
// J(T)=rho*T + 12|d|^2/T^3 - 12 d.v/T^2 + 4|v|^2/T.
// Split at the roots of J'' so no positive local minimum of J is missed.
Estimate estimate(const V &d, const V &v, double rho, double tMin) {
  const double D = d.squaredNorm(), B = d.dot(v), K = v.squaredNorm();
  double lo = std::max(1.e-6, tMin);
  auto cost = [&](double t) {
    return rho * t + (12 * (d - .5 * t * v).squaredNorm() / (t * t) + K) / t;
  };
  auto slope = [&](double t) { return ((rho * t * t - 4 * K) * t + 24 * B) * t - 36 * D; };
  Estimate best = {lo, cost(lo)};
  double split[4] = {lo, 0, 0, 0};
  int count = 1;
  const double disc = 81 * B * B - 72 * K * D;
  if (K > 1e-16 && B > 0 && disc > 0) {
    const double root = std::sqrt(disc);
    for (double z : {(9 * B - root) / (2 * K), (9 * B + root) / (2 * K)})
      if (z > lo)
        split[count++] = z;
  }
  double upper = std::max(split[count - 1] * 2, 1.);
  while (slope(upper) < 0)
    upper *= 2;
  split[count++] = upper;
  for (int i = 1; i < count; i++) {
    double a = split[i - 1], b = split[i];
    if (slope(a) > 0 || slope(b) < 0)
      continue;
    for (int k = 0; k < 34; k++) {
      double t = .5 * (a + b);
      if (slope(t) < 0)
        a = t;
      else
        b = t;
    }
    double t = .5 * (a + b), c = cost(t);
    if (c < best.cost)
      best = {t, c};
  }
  return best;
}
State advance(const State &x, const V &u, double t) {
  return State(x.p + t * x.v + .5 * t * t * u, x.v + t * u, u);
}
// Express an exact parabola in degree-seven Bernstein form.
Piece primitive(const State &x, const V &u, double t) {
  Piece p;
  p.t = t;
  for (int i = 0; i <= 7; i++)
    p.b[i] = x.p + (i * t / 7) * x.v + (i * (i - 1) * t * t / 84) * u;
  return p;
}
// Cubic Hermite shot, elevated exactly to degree seven. End velocity is zero.
Piece connect(const State &x, const V &target, double t) {
  Piece p;
  p.t = t;
  p.b[0] = x.p;
  p.b[1] = x.p + t * x.v / 3;
  p.b[2] = p.b[3] = target;
  for (int n = 4; n <= 7; n++) {
    p.b[n] = p.b[n - 1];
    for (int i = n - 1; i > 0; i--)
      p.b[i] = (double(i) / n) * p.b[i - 1] + (1 - double(i) / n) * p.b[i];
  }
  return p;
}
namespace {
struct Key {
  int cell, vx, vy, vz;
  bool operator==(const Key &b) const {
    return cell == b.cell && vx == b.vx && vy == b.vy && vz == b.vz;
  }
};
struct Hash {
  size_t operator()(const Key &k) const {
    size_t h = k.cell;
    for (int b : {k.vx, k.vy, k.vz})
      h = h * 16777619u ^ unsigned(b);
    return h;
  }
};
struct Node {
  State s;
  Key key;
  int parent;
  double g, opt;
};
struct Entry {
  double f;
  int idx;
  bool operator<(const Entry &e) const { return f == e.f ? idx > e.idx : f > e.f; }
};
struct Clock {
  KinoStats &stats;
  std::chrono::steady_clock::time_point t;
  explicit Clock(KinoStats &s) : stats(s), t(std::chrono::steady_clock::now()) { s.searches++; }
  ~Clock() {
    stats.searchMs +=
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count();
  }
};
} // namespace
bool search(const Map &map, const State &from, const V &to, const Limits &lim,
            const KinoConfig &cfg, Curve &path, KinoStats &stats, std::string &why) {
  Clock clock(stats);
  path.clear();
  stats.cost = 0;
  stats.primitives = 0;
  if (!cfg.valid() || !(lim.v > 0 && lim.v <= 100 && lim.a > 0 && lim.a <= 100) ||
      !from.p.allFinite() || !to.allFinite() || !map.known(map.index(from.p)) ||
      !map.known(map.index(to)) || !from.v.allFinite() || from.v.norm() > lim.v + 1e-6) {
    why = "KINO_INVALID_BOUNDARY";
    return false;
  }
  auto key = [&](const State &s) {
    I v;
    for (int j = 0; j < 3; ++j)
      v[j] = int(std::lround(s.v[j] / cfg.dv));
    return Key{map.id(map.index(s.p)), v.x(), v.y(), v.z()};
  };
  auto bound = [&](const State &s) {
    V d = to - s.p;
    return estimate(d, s.v, cfg.rho, std::max(d.norm() / lim.v, s.v.norm() / lim.a));
  };
  std::vector<V> actions(1, V::Zero());
  for (int x = -1; x <= 1; x++)
    for (int y = -1; y <= 1; y++)
      for (int z = -1; z <= 1; z++) {
        V u(x, y, z);
        if (u.squaredNorm() == 0)
          continue;
        u.normalize();
        for (double f : {.5, 1.})
          actions.push_back(f * lim.a * u);
      }
  std::priority_queue<Entry> open;
  std::vector<Node> nodes;
  nodes.reserve(1024);
  std::unordered_map<Key, int, Hash> best;
  best.reserve(2048);
  auto push = [&](const State &s, Key k, int parent, double g) {
    Estimate h = bound(s);
    int idx = nodes.size();
    nodes.push_back({s, k, parent, g, h.time});
    best[k] = idx;
    open.push({g + h.cost, idx});
  };
  push(from, key(from), -1, 0);
  int expanded = 0;
  while (!open.empty() && expanded < cfg.maxExpanded) {
    int i = open.top().idx;
    open.pop();
    const Node n = nodes[i];
    if (best.at(n.key) != i)
      continue;
    ++expanded;
    ++stats.expanded;
    V d = to - n.s.p;
    if (d.norm() <= cfg.shotRange) {
      for (double factor : {1., 1.12, 1.32, 1.6, 2.1, 2.8}) {
        ++stats.shots;
        double dt = std::max(.12, n.opt * factor);
        Piece shot = connect(n.s, to, dt);
        if (!shot.bounded(lim, 3) || !shot.visible(map))
          continue;
        // Parents never change, even if their quantized bins are reopened.
        for (int j = i; nodes[j].parent >= 0; j = nodes[j].parent) {
          path.push_back(primitive(nodes[nodes[j].parent].s, nodes[j].s.a, cfg.dt));
        }
        std::reverse(path.begin(), path.end());
        stats.primitives = path.size();
        path.push_back(shot);
        stats.cost =
            n.g + cfg.rho * dt +
            (12 * (d - .5 * dt * n.s.v).squaredNorm() / (dt * dt) + n.s.v.squaredNorm()) / dt;
        why = "KINO_OK";
        return true;
      }
    }
    for (const V &u : actions) {
      ++stats.generated;
      State s = advance(n.s, u, cfg.dt);
      // Norm of affine v(t) is convex, so endpoints suffice for a primitive.
      if (s.v.norm() > lim.v + 1.e-7 || !map.known(map.index(s.p))) {
        ++stats.rejected;
        continue;
      }
      Key k = key(s);
      double g = n.g + cfg.dt * (cfg.rho + u.squaredNorm());
      auto old = best.find(k);
      if (old != best.end() && nodes[old->second].g <= g + 1e-9)
        continue;
      if (!primitive(n.s, u, cfg.dt).visible(map)) {
        ++stats.rejected;
        continue;
      }
      push(s, k, i, g);
    }
  }
  why = open.empty() ? "KINO_NO_ROUTE" : "KINO_BUDGET";
  return false;
}
// Cover the searched curve with overlapping free boxes. Never replace the
// search result with the original geometric route when a box cannot be built.
Route corridor(const Map &map, const Curve &path) {
  Route r;
  if (path.empty())
    return r;
  // Subdivide long arcs for finding feasible splits near corners.
  Curve sub;
  for (auto &p : path) {
    int n = std::max(1, std::min(32, int(std::ceil(p.t / .18))));
    for (int i = 0; i < n; i++)
      sub.push_back(p.slice(p.t * i / n, p.t * (i + 1) / n));
  }
  r.points.push_back(path.front().b[0]);
  for (size_t i = 0; i < sub.size();) {
    if (r.boxes.size() >= 6)
      return {};
    V lo = sub[i].b[0], hi = lo;
    size_t last = i;
    Box box;
    for (size_t j = i; j < sub.size(); j++) {
      for (auto &q : sub[j].b) {
        lo = lo.cwiseMin(q);
        hi = hi.cwiseMax(q);
      }
      if (!map.clear(map.index(lo), map.index(hi)))
        break;
      Box next;
      if (map.corridor(lo, hi, next)) {
        box = next;
        last = j + 1;
      }
    }
    if (last == i)
      return {};
    r.points.push_back(sub[last - 1].b[7]);
    r.boxes.push_back(box);
    i = last;
  }
  return r;
}
} // namespace kino
} // namespace hw9
