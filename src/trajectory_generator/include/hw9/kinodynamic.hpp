#pragma once
#include "curve.hpp"
#include <string>
namespace hw9 {
struct KinoConfig {
  bool enabled = false;
  double dt = .45, dv = .4, rho = 4., shotRange = 2.4;
  int maxExpanded = 600;
  bool valid() const {
    return dt >= .1 && dt <= 1.5 && dv >= .05 && dv <= 2. && rho >= .01 && rho <= 1000 &&
           shotRange >= .2 && shotRange <= 10 && maxExpanded > 0 && maxExpanded <= 20000;
  }
};
struct KinoStats {
  int expanded = 0, generated = 0, rejected = 0, shots = 0, primitives = 0, searches = 0;
  double searchMs = 0, cost = 0;
};
struct Estimate {
  double time, cost;
};
namespace kino {
// Minimum time-plus-energy cost to a specified position at rest, ignoring obstacles.
Estimate estimate(const V &displacement, const V &velocity, double rho, double tMin);
State advance(const State &x, const V &u, double t);
Piece primitive(const State &x, const V &u, double t);
Piece connect(const State &x, const V &target, double t);
// Require known space and validate the whole curve before accepting a connection.
bool search(const Map &map, const State &from, const V &to, const Limits &lim,
            const KinoConfig &cfg, Curve &path, KinoStats &stats, std::string &why);
Route corridor(const Map &map, const Curve &path);
} // namespace kino
} // namespace hw9
