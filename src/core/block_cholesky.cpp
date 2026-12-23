#include "core/block_cholesky.hpp"

#include <queue>

namespace slam {

// Minimum degree with a quotient graph. Eliminating a vertex joins all its
// neighbours into a clique. Storing the clique as one "element" instead of its
// edges keeps memory bounded; a vertex's neighbours are then its remaining direct
// edges plus the members of every element it belongs to.
std::vector<int> minimumDegreeOrder(int n, const std::vector<std::pair<int, int>>& edges) {
  std::vector<std::vector<int>> neighbours(n);  // direct edges
  std::vector<std::vector<int>> elementsOf(n);  // elements a vertex belongs to
  std::vector<std::vector<int>> members(n);     // vertices of an element
  std::vector<char> eliminated(n, 0), absorbed(n, 0);
  std::vector<int> degree(n, 0), mark(n, -1);
  int stamp = 0;

  for (const auto& [a, b] : edges) {
    neighbours[a].push_back(b);
    neighbours[b].push_back(a);
  }

  // (degree, vertex); stale entries are skipped when popped.
  using Entry = std::pair<int, int>;
  std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>> queue;
  for (int v = 0; v < n; ++v) {
    auto& list = neighbours[v];
    std::sort(list.begin(), list.end());
    list.erase(std::unique(list.begin(), list.end()), list.end());
    degree[v] = static_cast<int>(list.size());
    queue.push({degree[v], v});
  }

  std::vector<int> order;
  order.reserve(n);
  while (static_cast<int>(order.size()) < n) {
    const auto [d, v] = queue.top();
    queue.pop();
    if (eliminated[v] || d != degree[v]) continue;
    eliminated[v] = 1;
    order.push_back(v);

    // The new element is everything v can still reach.
    auto& clique = members[v];
    ++stamp;
    mark[v] = stamp;
    auto collect = [&](int u) {
      if (!eliminated[u] && mark[u] != stamp) {
        mark[u] = stamp;
        clique.push_back(u);
      }
    };
    for (int u : neighbours[v]) collect(u);
    for (int e : elementsOf[v]) {
      for (int u : members[e]) collect(u);
      absorbed[e] = 1;
      std::vector<int>().swap(members[e]);
    }
    std::vector<int>().swap(neighbours[v]);
    std::vector<int>().swap(elementsOf[v]);
    const int cliqueStamp = stamp;

    // Edges inside the clique are now covered by the element.
    for (int u : clique) {
      auto& list = neighbours[u];
      std::erase_if(list, [&](int w) { return eliminated[w] || mark[w] == cliqueStamp; });
      auto& elements = elementsOf[u];
      std::erase_if(elements, [&](int e) { return absorbed[e] != 0; });
      elements.push_back(v);
    }
    for (int u : clique) {
      ++stamp;
      mark[u] = stamp;
      int count = 0;
      auto visit = [&](int w) {
        if (!eliminated[w] && mark[w] != stamp) {
          mark[w] = stamp;
          ++count;
        }
      };
      for (int w : neighbours[u]) visit(w);
      for (int e : elementsOf[u])
        for (int w : members[e]) visit(w);
      degree[u] = count;
      queue.push({count, u});
    }
  }
  return order;
}

}  // namespace slam
