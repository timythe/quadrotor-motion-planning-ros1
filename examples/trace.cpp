// Export a read-only replay of the actual planner. Perfect tracking, no rigid-body model.
#include "hw9/rolling.hpp"
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

using namespace hw9;
namespace {
void point(const V &p) {
  std::cout << '[' << p.x() << ',' << p.y() << ',' << p.z() << ']';
}
void line(const Path &path) {
  std::cout << '[';
  for (size_t i = 0; i < path.size(); ++i) {
    if (i)
      std::cout << ',';
    point(path[i]);
  }
  std::cout << ']';
}
void buildScene(Sensor &world, const std::string &scene) {
  if (scene == "slalom") {
    // Three alternating, floor-to-ceiling screens in a previously unseen map.
    for (int k = 0; k < 3; k++)
      for (int i = 0; i < world.size.y(); i++) {
        double y = world.center(I(0, i, 0)).y();
        if (std::abs(y) > 7. || (k % 2 ? -y : y) > 1.)
          continue;
        for (int j = 0; j < world.size.z(); j++)
          for (int w = 0; w < 2; w++)
            world.cells[world.id(I(34 + 30 * k + w, i, j))] = OCC;
      }
  } else if (scene == "7" || scene == "17" || scene == "27") {
    std::ifstream input("tests/fixtures/seed" + scene + ".txt");
    if (!input)
      throw std::runtime_error("Run from repository root, fixture missing");
    int key;
    while (input >> key)
      world.cells.at(key) = OCC;
  } else if (scene != "failure" && scene != "empty")
    throw std::runtime_error("Scene must be slalom, empty, failure, 7, 17 or 27");
}
// Keep the map compact. Export newly seen cells in a horizontal slice at z=1.5 m.
void cells(const Grid &map, std::vector<unsigned char> &seen, int wanted) {
  std::cout << '[';
  bool first = true;
  for (int i = 0; i < map.size.x(); ++i)
    for (int j = 0; j < map.size.y(); ++j) {
      int id = map.id(I(i, j, 7));
      if (map.cells[id] != wanted || seen[id] == wanted)
        continue;
      seen[id] = wanted;
      if (!first)
        std::cout << ',';
      first = false;
      std::cout << (i * 150 + j);
    }
  std::cout << ']';
}
} // namespace
int main(int argc, char **argv) {
  try {
    const std::string scene = argc > 1 ? argv[1] : "slalom", mode = argc > 2 ? argv[2] : "kino";
    if (mode != "kino" && mode != "rolling")
      throw std::runtime_error("Use kino or rolling");
    Sensor world(30, 30, 4, .2);
    buildScene(world, scene);
    Map obs(world), truth(world);
    for (int i = 0; i < int(world.cells.size()); ++i)
      if (world.cells[i] == OCC)
        truth.observe(i, true);
    std::vector<unsigned char> seen(world.cells.size(), 0);
    State x(V(-14, 0, 1.5));
    V goal(10, 0, 1.5);
    Supervisor q;
    q.kino.enabled = mode == "kino";
    q.target(goal);
    int calls = 0, expanded = 0, stops = 0, hits = 0;
    std::cout << std::fixed << std::setprecision(4) << "{\"scene\":\"" << scene << "\",\"mode\":\""
              << mode << "\",\"goal\":";
    point(goal);
    std::cout << ",\"walls\":";
    cells(world, seen, OCC);
    std::fill(seen.begin(), seen.end(), 0);
    std::cout << ",\"frames\":[";
    for (int it = 0; it <= 4500; it++) {
      const double t = it * .02;
      if (!q.active.empty())
        x = q.reference(t);
      hits += truth.wall(truth.index(x.p));
      if (it % 5 == 0)
        world.scan(x.p, 5, [&](int k, bool hit) { obs.observe(k, hit); });
      Event event = q.tick(obs, x, t, true, scene == "failure" && calls == 2);
      if (event.attempt) {
        ++calls;
        expanded += q.latest.kino.expanded;
      }
      if (!event.note.empty() && (q.mode == BACKUP || q.mode == BRAKING))
        ++stops;
      bool done = q.mode == FAULT || q.mode == REACHED || q.mode == HOLD;
      if (it % 5 && !done && it != 4500)
        continue;
      if (it)
        std::cout << ',';
      std::cout << "{\"t\":" << t << ",\"p\":";
      point(x.p);
      std::cout << ",\"v\":" << x.v.norm() << ",\"state\":\"" << modeName(q.mode)
                << "\",\"calls\":" << calls << ",\"expanded\":" << expanded
                << ",\"stops\":" << stops;
      std::cout << ",\"free\":";
      cells(obs, seen, FREE);
      std::cout << ",\"hits\":";
      cells(obs, seen, OCC);
      bool nominal = q.mode == TRACK || q.mode == FINISH;
      std::cout << ",\"guide\":";
      if (nominal)
        line(q.latest.guide);
      else
        std::cout << "[]";
      std::cout << ",\"boxes\":[";
      if (nominal)
        for (size_t k = 0; k < q.latest.route.boxes.size(); k++) {
          if (k)
            std::cout << ',';
          const Box &b = q.latest.route.boxes[k];
          std::cout << '[';
          point(b.lo);
          std::cout << ',';
          point(b.hi);
          std::cout << ']';
        }
      std::cout << "],\"plan\":";
      Path remaining;
      if (!q.active.empty()) {
        const double a = std::max(0., t - q.stamp);
        for (int j = 0; j <= 36; ++j)
          remaining.push_back(q.active.eval(a + (q.active.duration() - a) * j / 36.).p);
      }
      line(remaining);
      std::cout << '}';
      if (done)
        break;
    }
    std::cout << "],\"inflated_samples\":" << hits << "}\n";
    std::cerr << scene << " " << mode << ": " << modeName(q.mode) << ", " << calls << " plans, "
              << expanded << " expanded, " << stops << " backup events, " << hits
              << " inflated hits\n";
    return q.mode == (scene == "27" ? HOLD : REACHED) && !hits && (scene != "failure" || stops > 0)
               ? 0
               : 1;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 2;
  }
}
