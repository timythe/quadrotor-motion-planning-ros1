#include "hw9/curve.hpp"
namespace hw9 {
using Mat = Eigen::MatrixXd;
using Vec = Eigen::VectorXd;
using Row = Eigen::RowVectorXd;
namespace {
// Each row of B maps [xyz offsets, free knot derivatives] to a Bernstein control point.
// Endpoint p,v,a are fixed. Interior v,a,j and both end jerks are optimized.
Mat controls(int i, int n, double t, const Path &knots, const State &s) {
  int w = 3 * n - 1;
  Mat B = Mat::Zero(8, 3 + w);
  for (int side = 0; side <= 1; side++) {
    int k = i + side, base = side ? 7 : 0, step = side ? -1 : 1;
    Row v = Row::Zero(3 + w), a = v, j = v;
    if (k == 0) {
      v.head(3) = s.v.transpose();
      a.head(3) = s.a.transpose();
      j(3) = 1;
    } else if (k == n)
      j(3 + w - 1) = 1;
    else {
      int offset = 3 + 1 + 3 * (k - 1);
      v(offset) = 1;
      a(offset + 1) = 1;
      j(offset + 2) = 1;
    }
    double h = step * t;
    B.row(base).head(3) = knots[k].transpose();
    B.row(base + step) = B.row(base) + (h / 7) * v;
    B.row(base + 2 * step) = B.row(base) + (2 * h / 7) * v + (h * h / 42) * a;
    B.row(base + 3 * step) =
        B.row(base) + (3 * h / 7) * v + (3 * h * h / 42) * a + (h * h * h / 210) * j;
  }
  return B;
}
Mat diff(const Mat &a, double dt) {
  int n = a.rows() - 1;
  return (n / dt) * (a.bottomRows(n) - a.topRows(n));
}
// Subdivide derivative control polygons to reduce conservative norm bounds.
Mat halfNets(Mat b) {
  int n = b.rows();
  Mat r(2 * n, b.cols());
  for (int k = 0; k < n; k++) {
    r.row(k) = b.row(0);
    r.row(2 * n - k - 1) = b.row(n - 1 - k);
    for (int i = 0; i < n - 1 - k; i++)
      b.row(i) = .5 * (b.row(i) + b.row(i + 1));
  }
  return r;
}
struct Plane {
  Mat normal, hinv;
  double bound, dual;
};
struct Segment {
  Mat b, v, a;
  double t;
  Box box;
};
// Solve the strictly convex reduced QP with nonnegative dual coordinate
// updates. Add supporting planes for violated Euclidean balls, then verify
// the actual norms. A failed or unconverged solve is never returned.
bool solve(const Route &r, const State &s, const Limits &lim, double scale, Curve &out, int &cuts) {
  int n = r.boxes.size(), w = 3 * n - 1;
  Mat H = Mat::Zero(w, w), G = Mat::Zero(w, 3), M(4, 4);
  double c3[] = {1, 3, 3, 1}, c6[] = {1, 6, 15, 20, 15, 6, 1};
  for (int i = 0; i < 4; i++)
    for (int k = 0; k < 4; k++)
      M(i, k) = c3[i] * c3[k] / (7 * c6[i + k]);
  std::vector<Segment> seg;
  for (int i = 0; i < n; i++) {
    V d = r.points[i + 1] - r.points[i];
    double L = d.norm();
    double t = std::max(.48, std::max(1.65 * L / lim.v, std::sqrt(4.1 * L / lim.a)));
    if (i == 0 && L > .001)
      t /= 1 + .32 * std::max(0., s.v.dot(d) / L) / std::sqrt(lim.a * L);
    t = std::max(.38, t * scale);
    Mat B = controls(i, n, t, r.points, s);
    Mat Vc = diff(B, t), Ac = diff(Vc, t), S = diff(diff(Ac, t), t);
    Mat K = t * S.rightCols(w).transpose() * M;
    H += K * S.rightCols(w);
    G += K * S.leftCols(3);
    seg.push_back({B, halfNets(Vc), halfNets(Ac), t, r.boxes[i]});
  }
  H.diagonal().array() += 1.e-10;
  Eigen::LLT<Mat> llt(H);
  if (llt.info() != Eigen::Success)
    return false;
  Mat X = llt.solve(-G);
  std::vector<Plane> planes;
  for (int iter = 0; iter < 100; iter++) {
    if (!X.allFinite())
      return false;
    double worst = 1e-7, rhs = 0;
    Mat normal;
    for (auto &e : seg)
      for (int kind = 0; kind < 3; kind++) {
        const Mat &b = kind == 0 ? e.b : (kind == 1 ? e.v : e.a);
        Mat values = b.leftCols(3) + b.rightCols(w) * X;
        if (!values.allFinite())
          return false;
        for (int k = 0; k < b.rows(); k++) {
          V y = values.row(k).transpose();
          auto consider = [&](const V &axis, double bound) {
            if (axis.dot(y) - bound <= worst)
              return;
            worst = axis.dot(y) - bound;
            normal = b.row(k).tail(w).transpose() * axis.transpose();
            rhs = bound - b.row(k).head(3).dot(axis);
          };
          if (kind == 0) {
            for (int a = 0; a < 3; a++) {
              consider(V::Unit(a), e.box.hi[a]);
              consider(-V::Unit(a), -e.box.lo[a]);
            }
          } else if (y.norm() > 1e-12)
            consider(y.normalized(), kind == 1 ? lim.v : lim.a);
        }
      }
    if (!normal.size()) {
      Curve result;
      for (auto &e : seg) {
        Piece p;
        p.t = e.t;
        Mat pts = e.b.leftCols(3) + e.b.rightCols(w) * X;
        for (int i = 0; i < 8; i++) {
          p.b[i] = pts.row(i).transpose();
          if (!e.box.contains(p.b[i], 1e-6))
            return false;
        }
        if (!p.bounded(lim))
          return false;
        result.push_back(p);
      }
      out = result;
      cuts = planes.size();
      return true;
    }
    Mat inv = llt.solve(normal);
    double mag = std::sqrt((normal.array() * inv.array()).sum());
    if (!(mag > 1e-13))
      return false;
    planes.push_back({normal / mag, inv / mag, rhs / mag, 0});
    bool settled = false;
    for (int pass = 0; pass < 500; pass++) {
      double change = 0;
      for (auto &p : planes) {
        double step = std::max(-p.dual, (p.normal.array() * X.array()).sum() - p.bound);
        p.dual += step;
        X -= step * p.hinv;
        change = std::max(change, std::abs(step));
      }
      if (change < 1e-8) {
        settled = true;
        break;
      }
    }
    if (!settled)
      return false;
  }
  return false;
}
} // namespace
bool minimumSnap(const Route &r, const State &s, const Limits &l, Curve &out, int &cuts) {
  out.clear();
  cuts = 0;
  if (r.boxes.empty() || r.points.size() != 1 + r.boxes.size() || !s.p.allFinite() ||
      !s.v.allFinite() || !s.a.allFinite() || (s.p - r.points[0]).norm() > 1e-6 ||
      s.v.norm() > l.v + 1e-6 || s.a.norm() > l.a + 1e-6 || !(l.a > 0 && l.v > 0))
    return false;
  for (double scale : {1., 1.16, 1.36, 1.6, 1.95, 2.35, .85})
    if (solve(r, s, l, scale, out, cuts))
      return true;
  return false;
}
} // namespace hw9
