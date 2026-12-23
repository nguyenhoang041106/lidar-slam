#include "io/g2o.hpp"

#include <algorithm>
#include <istream>
#include <limits>
#include <ostream>
#include <sstream>
#include <unordered_map>

namespace slam {

bool readG2o(std::istream& in, PoseGraph& graph, std::string& error) {
  graph = {};
  std::unordered_map<int, int> indexOf;
  struct Ends {
    int from, to, line;
  };
  std::vector<Ends> ends;
  std::string line, tag;
  int lineNumber = 0;
  auto fail = [&](const std::string& what) {
    error = "line " + std::to_string(lineNumber) + ": " + what;
    return false;
  };

  while (std::getline(in, line)) {
    ++lineNumber;
    std::istringstream fields(line);
    if (!(fields >> tag)) continue;
    if (tag == "VERTEX_SE2") {
      int id;
      Pose2 p;
      if (!(fields >> id >> p.x >> p.y >> p.theta)) return fail("bad VERTEX_SE2");
      if (!indexOf.emplace(id, static_cast<int>(graph.poses.size())).second)
        return fail("pose " + std::to_string(id) + " appears twice");
      graph.ids.push_back(id);
      graph.poses.push_back(p);
    } else if (tag == "EDGE_SE2") {
      int a, b;
      PoseEdge e;
      double xx, xy, xt, yy, yt, tt;
      if (!(fields >> a >> b >> e.measured.x >> e.measured.y >> e.measured.theta >> xx >> xy >>
            xt >> yy >> yt >> tt))
        return fail("bad EDGE_SE2");
      if (a == b) return fail("edge from a pose to itself");
      e.information = {xx, xy, xt, xy, yy, yt, xt, yt, tt};
      graph.edges.push_back(e);
      ends.push_back({a, b, lineNumber});
    }
  }

  // Some files list edges only. Their poses are created here, in order of id.
  graph.hasStartingPoses = !graph.poses.empty();
  if (!graph.hasStartingPoses) {
    for (const Ends& e : ends) graph.ids.insert(graph.ids.end(), {e.from, e.to});
    std::sort(graph.ids.begin(), graph.ids.end());
    graph.ids.erase(std::unique(graph.ids.begin(), graph.ids.end()), graph.ids.end());
    graph.poses.resize(graph.ids.size());
    for (std::size_t i = 0; i < graph.ids.size(); ++i)
      indexOf.emplace(graph.ids[i], static_cast<int>(i));
  }

  // Others list an edge before its poses, so ids are looked up at the end.
  for (std::size_t k = 0; k < ends.size(); ++k) {
    const auto from = indexOf.find(ends[k].from), to = indexOf.find(ends[k].to);
    if (from == indexOf.end() || to == indexOf.end()) {
      lineNumber = ends[k].line;
      return fail("edge to a pose that is not in the file");
    }
    graph.edges[k].from = from->second;
    graph.edges[k].to = to->second;
  }
  return true;
}

void writeG2o(std::ostream& out, const PoseGraph& graph) {
  out.precision(std::numeric_limits<double>::max_digits10);
  for (std::size_t i = 0; i < graph.poses.size(); ++i) {
    const auto& p = graph.poses[i];
    out << "VERTEX_SE2 " << graph.ids[i] << ' ' << p.x << ' ' << p.y << ' ' << p.theta << '\n';
  }
  for (const auto& e : graph.edges) {
    const auto& m = e.measured;
    const auto& w = e.information;
    out << "EDGE_SE2 " << graph.ids[e.from] << ' ' << graph.ids[e.to] << ' ' << m.x << ' ' << m.y
        << ' ' << m.theta << ' ' << w[0] << ' ' << w[1] << ' ' << w[2] << ' ' << w[4] << ' '
        << w[5] << ' ' << w[8] << '\n';
  }
}

}  // namespace slam
