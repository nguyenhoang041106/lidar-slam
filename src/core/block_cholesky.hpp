// Sparse Cholesky factorisation of symmetric positive definite matrices made of
// B x B blocks.
//
// Pose graphs produce exactly this kind of matrix: one block row per pose, and an
// off-diagonal block for every pair of poses joined by a measurement. Almost all
// blocks are zero, so the work is in choosing an elimination order that keeps them
// zero. The steps are the textbook ones:
//
//   1. order    minimum degree on the block graph
//   2. analyze  elimination tree and the pattern of L
//   3. factor   left-looking numeric factorisation, one block column at a time
//   4. solve    forward and backward substitution
//
// Steps 1 and 2 depend only on the pattern, so they run once per graph and are
// reused by every iteration of the optimiser.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace slam {

// Returns an elimination order for a graph given by its edges. order[k] is the
// vertex eliminated at step k.
std::vector<int> minimumDegreeOrder(int n, const std::vector<std::pair<int, int>>& edges);

template <int B>
class BlockCholesky {
 public:
  using Block = std::array<double, B * B>;  // row major

  // `edges` lists the off-diagonal blocks that may be non-zero. Duplicates and
  // either orientation are fine; self edges are not allowed.
  void analyze(int n, const std::vector<std::pair<int, int>>& edges) {
    n_ = n;
    order_ = minimumDegreeOrder(n, edges);
    position_.assign(n, 0);
    for (int k = 0; k < n; ++k) position_[order_[k]] = k;

    // Pattern of the permuted lower triangle, by column.
    std::vector<std::vector<int>> below(n);
    for (const auto& [a, b] : edges) {
      const int i = position_[a], j = position_[b];
      below[std::min(i, j)].push_back(std::max(i, j));
    }

    // Pattern of L: column j holds its own entries plus those of its children in
    // the elimination tree. The parent of a column is its first entry below the
    // diagonal.
    std::vector<std::vector<int>> children(n);
    std::vector<int> mark(n, -1);
    columnStart_.assign(1, 0);
    rows_.clear();
    for (int j = 0; j < n; ++j) {
      mark[j] = j;
      const std::size_t begin = rows_.size();
      auto add = [&](int row) {
        if (row > j && mark[row] != j) {
          mark[row] = j;
          rows_.push_back(row);
        }
      };
      for (int row : below[j]) add(row);
      for (int child : children[j]) {
        for (int p = columnStart_[child]; p < columnStart_[child + 1]; ++p) add(rows_[p]);
      }
      std::sort(rows_.begin() + begin, rows_.end());
      if (rows_.size() > begin) children[rows_[begin]].push_back(j);
      columnStart_.push_back(static_cast<int>(rows_.size()));
    }
    values_.assign(rows_.size(), Block{});
    diagonal_.assign(n, Block{});
  }

  // Clears the numeric values. Call before adding the blocks of a new matrix.
  void setZero() {
    std::fill(values_.begin(), values_.end(), Block{});
    std::fill(diagonal_.begin(), diagonal_.end(), Block{});
  }

  void addDiagonal(int i, const Block& a) { accumulate(diagonal_[position_[i]], a); }

  // Adds block A(i, j). The mirrored block A(j, i) is implied, so add each pair once.
  void addOffDiagonal(int i, int j, const Block& a) {
    const int pi = position_[i], pj = position_[j];
    if (pi > pj) {
      accumulate(values_[find(pi, pj)], a);
    } else {
      Block t;
      for (int r = 0; r < B; ++r)
        for (int c = 0; c < B; ++c) t[c * B + r] = a[r * B + c];
      accumulate(values_[find(pj, pi)], t);
    }
  }

  // Replaces the matrix by its factor L, with L L^T = A. Returns false if the
  // matrix is not positive definite.
  bool factor() {
    std::vector<int> cursor(n_);       // next entry of each finished column
    std::vector<int> nextInRow(n_, -1);  // linked lists: columns that update column j
    std::vector<int> firstInRow(n_, -1);
    std::vector<int> slot(n_, -1);

    for (int j = 0; j < n_; ++j) {
      const int begin = columnStart_[j], end = columnStart_[j + 1];
      for (int p = begin; p < end; ++p) slot[rows_[p]] = p;

      for (int k = firstInRow[j]; k != -1;) {
        const int next = nextInRow[k];
        const int start = cursor[k];
        const Block& ljk = values_[start];
        subtractProduct(diagonal_[j], ljk, ljk);
        for (int p = start + 1; p < columnStart_[k + 1]; ++p) {
          subtractProduct(values_[slot[rows_[p]]], values_[p], ljk);
        }
        advance(k, start + 1, cursor, nextInRow, firstInRow);
        k = next;
      }

      if (!choleskyInPlace(diagonal_[j])) return false;
      for (int p = begin; p < end; ++p) solveRight(values_[p], diagonal_[j]);
      advance(j, begin, cursor, nextInRow, firstInRow);
    }
    return true;
  }

  // Solves A x = b in place. `x` holds B numbers per block row.
  void solve(std::vector<double>& x) const {
    std::vector<double> y(x.size());
    for (int k = 0; k < n_; ++k)
      for (int r = 0; r < B; ++r) y[k * B + r] = x[order_[k] * B + r];

    for (int j = 0; j < n_; ++j) {
      double* yj = &y[j * B];
      const Block& d = diagonal_[j];
      for (int r = 0; r < B; ++r) {
        for (int c = 0; c < r; ++c) yj[r] -= d[r * B + c] * yj[c];
        yj[r] /= d[r * B + r];
      }
      for (int p = columnStart_[j]; p < columnStart_[j + 1]; ++p) {
        double* yi = &y[rows_[p] * B];
        for (int r = 0; r < B; ++r)
          for (int c = 0; c < B; ++c) yi[r] -= values_[p][r * B + c] * yj[c];
      }
    }
    for (int j = n_ - 1; j >= 0; --j) {
      double* yj = &y[j * B];
      for (int p = columnStart_[j]; p < columnStart_[j + 1]; ++p) {
        const double* yi = &y[rows_[p] * B];
        for (int r = 0; r < B; ++r)
          for (int c = 0; c < B; ++c) yj[c] -= values_[p][r * B + c] * yi[r];
      }
      const Block& d = diagonal_[j];
      for (int r = B - 1; r >= 0; --r) {
        for (int c = r + 1; c < B; ++c) yj[r] -= d[c * B + r] * yj[c];
        yj[r] /= d[r * B + r];
      }
    }

    for (int k = 0; k < n_; ++k)
      for (int r = 0; r < B; ++r) x[order_[k] * B + r] = y[k * B + r];
  }

  // Number of off-diagonal blocks stored in L.
  std::size_t factorBlocks() const { return rows_.size(); }

 private:
  static void accumulate(Block& to, const Block& from) {
    for (int i = 0; i < B * B; ++i) to[i] += from[i];
  }

  // c -= a b^T
  static void subtractProduct(Block& c, const Block& a, const Block& b) {
    for (int r = 0; r < B; ++r)
      for (int s = 0; s < B; ++s) {
        double sum = 0.0;
        for (int k = 0; k < B; ++k) sum += a[r * B + k] * b[s * B + k];
        c[r * B + s] -= sum;
      }
  }

  static bool choleskyInPlace(Block& a) {
    for (int c = 0; c < B; ++c) {
      double d = a[c * B + c];
      for (int k = 0; k < c; ++k) d -= a[c * B + k] * a[c * B + k];
      if (!(d > 0.0) || !std::isfinite(d)) return false;
      d = std::sqrt(d);
      a[c * B + c] = d;
      for (int r = c + 1; r < B; ++r) {
        double s = a[r * B + c];
        for (int k = 0; k < c; ++k) s -= a[r * B + k] * a[c * B + k];
        a[r * B + c] = s / d;
      }
    }
    return true;
  }

  // a = a L^-T, where L is a factored diagonal block.
  static void solveRight(Block& a, const Block& l) {
    for (int r = 0; r < B; ++r)
      for (int c = 0; c < B; ++c) {
        double s = a[r * B + c];
        for (int k = 0; k < c; ++k) s -= a[r * B + k] * l[c * B + k];
        a[r * B + c] = s / l[c * B + c];
      }
  }

  // Files column k under the row of its next unused entry.
  void advance(int k, int entry, std::vector<int>& cursor, std::vector<int>& nextInRow,
               std::vector<int>& firstInRow) const {
    cursor[k] = entry;
    if (entry < columnStart_[k + 1]) {
      const int row = rows_[entry];
      nextInRow[k] = firstInRow[row];
      firstInRow[row] = k;
    }
  }

  int find(int row, int column) const {
    const auto begin = rows_.begin() + columnStart_[column];
    const auto end = rows_.begin() + columnStart_[column + 1];
    return static_cast<int>(std::lower_bound(begin, end, row) - rows_.begin());
  }

  int n_ = 0;
  std::vector<int> order_;     // order_[k]: matrix row eliminated at step k
  std::vector<int> position_;  // inverse of order_
  std::vector<int> columnStart_, rows_;
  std::vector<Block> values_, diagonal_;
};

}  // namespace slam
