#pragma once
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <queue>
#include <stdexcept>
#include <vector>

namespace hw9 {
using V = Eigen::Vector3d;
using I = Eigen::Vector3i;
using Path = std::vector<V>;
enum Cell { UNKNOWN = 0, FREE = 1, OCC = 2 };
struct Box {
  V lo, hi;
  bool contains(const V &p, double eps = 0) const {
    return p.allFinite() && (p - lo).minCoeff() >= -eps && (hi - p).minCoeff() >= -eps;
  }
};
struct Grid {
  V origin;
  I size;
  double res;
  std::vector<uint8_t> cells;
  Grid(double x = 30, double y = 30, double z = 4, double r = .2)
      : origin(-x / 2, -y / 2, 0), res(r) {
    V dims = V(x, y, z) / r;
    if (!(r > 0) || !dims.allFinite() || dims.minCoeff() < 3 || dims.prod() > 6000000)
      throw std::invalid_argument("Invalid grid size");
    size = (dims.array() + .5).matrix().cast<int>();
    if ((dims - size.cast<double>()).norm() > 1e-6)
      throw std::invalid_argument("Use multiples of resolution");
    cells.assign(size.prod(), 0);
  }
  bool inside(const I &i) const { return i.minCoeff() >= 0 && (size - i).minCoeff() > 0; }
  int id(const I &i) const { return (i.x() * size.y() + i.y()) * size.z() + i.z(); }
  I idx(int n) const { return I(n / (size.z() * size.y()), n / size.z() % size.y(), n % size.z()); }
  I index(const V &p) const {
    if (!p.allFinite() || (p - origin).minCoeff() < 0 ||
        (p - origin - size.cast<double>() * res).maxCoeff() >= 0)
      return I::Constant(-1);
    return ((p - origin) / res).cast<int>();
  }
  V center(const I &i) const { return origin + res * (i.cast<double>() + V::Constant(.5)); }
  uint8_t at(const I &i) const { return inside(i) ? cells[id(i)] : uint8_t(OCC); }
};

// Only the sensor simulator holds this object. Report the first hit or
// free space along a ray. Rays cover all azimuths and include no-return rays.
struct Sensor : Grid {
  using Grid::Grid;
  void obstacle(const V &p) {
    I i = index(p);
    if (inside(i))
      cells[id(i)] = OCC;
  }
  // Visit integer cells on rays to the surface of a cube. Stop at range.
  template <class F> void scan(const V &p, double range, F report) const {
    I a = index(p);
    if (!inside(a) || !(range > 0))
      return;
    int n = std::min(size.maxCoeff(), int(std::ceil(range / res)) + 1);
    std::vector<uint8_t> seen(cells.size(), 0);
    for (int face = 0; face < 3; ++face)
      for (int sign = -1; sign <= 1; sign += 2)
        for (int u = -n; u <= n; u++)
          for (int v = -n; v <= n; v++) {
            I d;
            d[face] = sign * n;
            d[(face + 1) % 3] = u;
            d[(face + 2) % 3] = v;
            V next, delta;
            for (int k = 0; k < 3; k++) {
              delta[k] = d[k] ? 1. / std::abs(d[k]) : 1e10;
              next[k] = delta[k] * .5;
            }
            I c = a;
            while (inside(c)) {
              int b = id(c);
              if (!seen[b]) {
                if ((center(c) - p).squaredNorm() > range * range)
                  break;
                seen[b] = 1;
                report(b, cells[b] == OCC);
              }
              if (cells[b] == OCC)
                break;
              int k = next.x() < next.y() ? 0 : 1;
              if (next.z() < next[k])
                k = 2;
              next[k] += delta[k];
              c[k] += (d[k] > 0 ? 1 : -1);
            }
          }
  }
};

// The planner never receives the simulator's world. A cell is executable
// only if all voxels in its footprint were observed and are unoccupied.
struct Map : Grid {
  int pad, need;
  I obsLo = I::Constant(10000000), obsHi = I::Constant(-1);
  std::vector<int> count;
  std::vector<uint8_t> blocked, nearby;
  explicit Map(const Grid &g, int radius = 1)
      : Grid(g.origin.x() * -2, g.origin.y() * -2, g.size.z() * g.res, g.res), pad(radius) {
    if (pad < 0 || pad > 4)
      throw std::invalid_argument("Invalid padding");
    need = (2 * pad + 1) * (2 * pad + 1) * (2 * pad + 1);
    count.assign(cells.size(), 0);
    blocked.assign(cells.size(), 0);
    nearby = blocked;
  }
  // Static map: a hit overrides a previous miss. Count each free voxel once.
  void observe(int b, bool hit) {
    if (b < 0 || b >= int(cells.size()) || cells[b] == OCC || (!hit && cells[b] == FREE))
      return;
    I a = idx(b);
    obsLo = obsLo.cwiseMin(a);
    obsHi = obsHi.cwiseMax(a);
    cells[b] = hit ? OCC : FREE;
    int r = pad + (hit ? 1 : 0);
    for (int x = -r; x <= r; x++)
      for (int y = -r; y <= r; y++)
        for (int z = -r; z <= r; z++) {
          I c = a + I(x, y, z);
          if (!inside(c))
            continue;
          int j = id(c);
          if (!hit)
            ++count[j];
          else {
            nearby[j] = 1;
            if (std::max(std::abs(z), std::max(std::abs(x), std::abs(y))) <= pad)
              blocked[j] = 1;
          }
        }
  }
  bool wall(const I &i) const {
    return i.minCoeff() < pad || (size - i).minCoeff() <= pad || blocked[id(i)];
  }
  bool known(const I &i) const { return !wall(i) && count[id(i)] == need; }
  bool clear(const I &lo, const I &hi) const {
    if (!inside(lo) || !inside(hi))
      return false;
    for (int x = lo.x(); x <= hi.x(); x++)
      for (int y = lo.y(); y <= hi.y(); y++)
        for (int z = lo.z(); z <= hi.z(); z++)
          if (!known(I(x, y, z)))
            return false;
    return true;
  }
  // An axis-aligned box grown exclusively through known, padded free voxels.
  bool corridor(const V &a, const V &b, Box &out, int grow = 4) const {
    I ia = index(a), ib = index(b), lo = ia.cwiseMin(ib), hi = ia.cwiseMax(ib);
    if (!clear(lo, hi))
      return false;
    for (int r = 0; r < grow; r++)
      for (int k = 0; k < 3; k++) {
        I l = lo, h = hi;
        l[k]--;
        h[k] = l[k];
        if (clear(l, h))
          lo[k]--;
        l = lo;
        h = hi;
        h[k]++;
        l[k] = h[k];
        if (clear(l, h))
          hi[k]++;
      }
    out.lo = origin + res * lo.cast<double>() + V::Constant(1e-5);
    out.hi = origin + res * (hi.cast<double>() + V::Ones()) - V::Constant(1e-5);
    return out.contains(a) && out.contains(b);
  }
  // Unknown is traversable only in the global guide. Do not cut corners.
  Path guide(V start, V goal, double unknown = .25) const {
    I a = index(start), b = index(goal);
    if (wall(a) || wall(b))
      return {};
    struct Entry {
      double f, g;
      int k;
      bool operator<(const Entry &o) const { return f == o.f ? g < o.g : f > o.f; }
    };
    std::priority_queue<Entry> q;
    std::vector<int> pred(cells.size(), -1);
    std::vector<double> cost(cells.size(), 1e30);
    // A suffix that lies beyond the observation bounds must pay at
    // least this many unknown-cell penalties. This is a lower bound.
    const int unseen = std::max(0, std::max((obsLo - b).maxCoeff(), (b - obsHi).maxCoeff()));
    int first = id(a), last = id(b);
    cost[first] = 0;
    q.push({0, 0, first});
    while (!q.empty()) {
      Entry cur = q.top();
      q.pop();
      if (cur.g > cost[cur.k])
        continue;
      if (cur.k == last) {
        Path path;
        for (int k = last; k != -1; k = pred[k])
          path.push_back(center(idx(k)));
        std::reverse(path.begin(), path.end());
        path.front() = start;
        if (path.size() == 1)
          path.push_back(goal);
        else
          path.back() = goal;
        return path;
      }
      I c = idx(cur.k);
      for (int x = -1; x <= 1; x++)
        for (int y = -1; y <= 1; y++)
          for (int z = -1; z <= 1; z++) {
            I d(x, y, z), j = c + d;
            int s = d.squaredNorm();
            if (!s || wall(j))
              continue;
            int k = id(j);
            double g =
                cur.g + std::sqrt(double(s)) + (known(j) ? 0 : unknown) + (nearby[k] ? .6 : 0);
            if (g >= cost[k] - 1e-10)
              continue;
            bool cut = false;
            if (s > 1)
              for (int m = 0; m < 3; m++)
                if (d[m]) {
                  I t = I::Zero();
                  t[m] = d[m];
                  if (wall(c + t) || wall(j - t))
                    cut = true;
                }
            if (cut)
              continue;
            cost[k] = g;
            pred[k] = cur.k;
            I r = (j - b).cwiseAbs();
            int l = r.maxCoeff(), h = r.minCoeff();
            double heuristic =
                l + (std::sqrt(2.) - 1) * (r.sum() - l - h) + (std::sqrt(3.) - std::sqrt(2.)) * h;
            q.push({g + heuristic + unknown * std::min(l, unseen), g, k});
          }
    }
    return {};
  }
};
} // namespace hw9
