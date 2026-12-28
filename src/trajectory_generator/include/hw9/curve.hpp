#pragma once
#include "grid.hpp"
#include <array>
namespace hw9 {
struct State {
  V p, v, a;
  State(V x = V::Zero(), V y = V::Zero(), V z = V::Zero()) : p(x), v(y), a(z) {}
};
struct Limits {
  double v = 3, a = 2, horizon = 3.6, period = .48, lead = .13, unknown = .25;
};
struct Piece {
  double t;
  std::array<V, 8> b;
  // De Casteljau evaluation, including first and second time derivatives.
  State eval(double time) const {
    const double u = std::max(0., std::min(1., time / t));
    auto q = b;
    for (int r = 7; r > 2; r--)
      for (int i = 0; i < r; i++)
        q[i] = (1 - u) * q[i] + u * q[i + 1];
    V a = 42. * (q[2] - 2 * q[1] + q[0]) / (t * t);
    V x = (1 - u) * q[0] + u * q[1], y = (1 - u) * q[1] + u * q[2];
    return State((1 - u) * x + u * y, 7 * (y - x) / t, a);
  }
  void split(double u, Piece &l, Piece &r) const {
    auto q = b;
    l.t = t * u;
    r.t = t * (1 - u);
    for (int k = 7; k >= 0; k--) {
      l.b[7 - k] = q[0];
      r.b[k] = q[k];
      for (int i = 0; i < k; i++)
        q[i] = (1 - u) * q[i] + u * q[i + 1];
    }
  }
  Piece slice(double begin, double end) const {
    Piece a, c, d, e;
    split(end / t, a, c);
    a.split(begin / end, d, e);
    return e;
  }
  // Normalize time to [0,1] for the original ROS trajectory server.
  std::array<V, 8> power() const {
    auto q = b;
    std::array<V, 8> p;
    double comb = 1;
    for (int k = 0; k < 8; k++) {
      p[k] = comb * q[0];
      comb *= double(7 - k) / (k + 1);
      for (int i = 0; i < 7 - k; i++)
        q[i] = q[i + 1] - q[i];
    }
    return p;
  }
  // Certify the entire interval with bounding boxes, subdividing on demand.
  bool visible(const Map &m, int depth = 8) const {
    V lo = b[0], hi = b[0];
    for (auto &p : b) {
      if (!p.allFinite())
        return false;
      lo = lo.cwiseMin(p);
      hi = hi.cwiseMax(p);
    }
    if (m.clear(m.index(lo), m.index(hi)))
      return true;
    if (!depth || !m.known(m.index(b[0])) || !m.known(m.index(b[7])))
      return false;
    Piece l, r;
    split(.5, l, r);
    return l.visible(m, depth - 1) && r.visible(m, depth - 1);
  }
  bool bounded(const Limits &lim, int depth = 2) const {
    if (!(t > 0) || !std::isfinite(t))
      return false;
    for (auto &p : b)
      if (!p.allFinite())
        return false;
    bool ok = true;
    for (int i = 0; i < 7; i++)
      if ((b[i + 1] - b[i]).norm() * 7 > t * (lim.v + 1e-6))
        ok = false;
    for (int i = 0; i < 6; i++)
      if ((b[i + 2] - 2 * b[i + 1] + b[i]).norm() * 42 > t * t * (lim.a + 1e-6))
        ok = false;
    if (ok || !depth)
      return ok;
    Piece l, r;
    split(.5, l, r);
    return l.bounded(lim, depth - 1) && r.bounded(lim, depth - 1);
  }
};
struct Curve : std::vector<Piece> {
  double duration() const {
    double d = 0;
    for (auto &x : *this)
      d += x.t;
    return d;
  }
  State eval(double time) const {
    for (auto &x : *this) {
      if (time <= x.t)
        return x.eval(time);
      time -= x.t;
    }
    return empty() ? State() : back().eval(back().t);
  }
  Curve section(double begin, double end) const {
    Curve y;
    for (auto &x : *this) {
      double l = std::max(0., begin), r = std::min(x.t, end);
      if (r - l > 1e-6)
        y.push_back(x.slice(l, r));
      begin -= x.t;
      end -= x.t;
    }
    return y;
  }
  bool visible(const Map &m) const {
    for (auto &x : *this)
      if (!x.visible(m))
        return false;
    return true;
  }
};
// Cubic Hermite velocity joins (v,a) to (0,0). Integrate and degree-elevate.
inline Curve brake(const Map &m, const State &s, const Limits &lim) {
  for (double t = std::max(.18, s.v.norm() / lim.a); t <= 5.; t *= 1.08) {
    Piece p;
    p.t = t;
    p.b[0] = s.p;
    p.b[1] = s.p + s.v * t / 4;
    p.b[2] = p.b[1] + (s.v + s.a * t / 3) * t / 4;
    p.b[3] = p.b[4] = p.b[2];
    for (int n = 5; n <= 7; n++) {
      p.b[n] = p.b[n - 1];
      for (int i = n - 1; i > 0; i--)
        p.b[i] = (double(i) / n) * p.b[i - 1] + (1 - double(i) / n) * p.b[i];
    }
    if (p.bounded(lim, 4) && p.visible(m)) {
      Curve out;
      out.push_back(p);
      return out;
    }
  }
  return {};
}
struct Route {
  Path points;
  std::vector<Box> boxes;
};
bool minimumSnap(const Route &, const State &, const Limits &, Curve &, int &cuts);
} // namespace hw9
