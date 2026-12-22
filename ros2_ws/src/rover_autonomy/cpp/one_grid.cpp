// rover-zero 5d26b96 zero/grid.cpp. Direct search for the 8-connected cost grid. No simulator inputs.
#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

#ifdef _WIN32
#define EXPORT __declspec(dllexport)
#else
#define EXPORT
#endif

// Ordered compact arcs in world coordinates. Each accepted arc has at least
// three points, so the caller provides space for floor(count/3) centres.
extern "C" EXPORT int scan_centers(int count, const double* points,
                                   double x, double y, double* centers) noexcept {
    auto separation = [&](int a, int b) {
        const double u = points[2*a]-points[2*b], v = points[2*a+1]-points[2*b+1];
        return u*u + v*v;
    };
    int size = 0;
    auto emit = [&](int start, int end) {
        if (end-start < 3) return;
        const int last = (end-1)%count;
        const double span = std::sqrt(separation(start, last));
        if (!(span > .05 && span < .65)) return;
        double a = 0., b = 0.;
        for (int i = start; i < end; ++i) {
            const int k = i < count ? i : i-count;
            a += points[2*k];
            b += points[2*k+1];
        }
        a /= end-start;
        b /= end-start;
        const double u = a-x, v = b-y, distance = std::sqrt(u*u + v*v);
        if (distance > 4.) return;
        // Same compactness test as mapping.scan_centers. A wall
        // surrounding the sensor can have a short endpoint chord.
        for (int i = start; i < end; ++i) {
            const int k = i < count ? i : i-count;
            const double dx = points[2*k]-a, dy = points[2*k+1]-b;
            if (dx*dx + dy*dy >= .65*.65) return;
        }
        const double radius = std::min(.17, span*.42);
        centers[2*size] = a + radius*u/std::max(.01, distance);
        centers[2*size+1] = b + radius*v/std::max(.01, distance);
        ++size;
    };
    if (count < 3) return 0;
    // The seam group goes first, tail followed by head. The order matters
    // for greedy assignment when two arcs compete for one previous track.
    int start = 0, stop = count;
    if (std::sqrt(separation(0, count-1)) < .16) {
        int tail = count-1;
        while (tail > 0 && separation(tail-1, tail) <= .16*.16) --tail;
        if (tail > 0) {
            stop = tail;
            start = 1;
            while (start < stop && separation(start-1, start) <= .16*.16) ++start;
            emit(tail, count+start);
        }
    }
    for (int i = start+1; i < stop; ++i) {
        if (separation(i-1, i) > .16*.16) {
            emit(start, i);
            start = i;
        }
    }
    emit(start, stop);
    return size;
}

// Rasterize free cells before Python applies endpoints. Many beams can cross
// a cell, but their collective vote is one decrement per scan.
extern "C" EXPORT int grid_clear(int rows, int cols, signed char* evidence,
                                 int x, int y, int count, const int* ends) noexcept {
    try {
        std::vector<unsigned char> seen(rows * cols);
        for (int i = 0; i < count; ++i) {
            const int dx = ends[2*i]-x, dy = ends[2*i+1]-y;
            const int n = std::max({1, std::abs(dx), std::abs(dy)});
            for (int j = 0; j < n; ++j) {
                // Match NumPy's division before multiplication and even ties.
                const double t = double(j)/n;
                const int a = std::clamp(x+int(std::nearbyint(dx*t)), 0, rows-1);
                const int b = std::clamp(y+int(std::nearbyint(dy*t)), 0, cols-1);
                const int k = a*cols+b;
                if (!seen[k]) {
                    seen[k] = 1;
                    evidence[k] = static_cast<signed char>(std::max(-6, evidence[k]-6));
                }
            }
        }
        return 0;
    } catch (...) {
        return 1;
    }
}

// Exact Euclidean distance in cells to the closest marked cell. The caller
// handles empty masks. Store vertical distances first, then minimize the
// sum of squared vertical and horizontal distances on each row.
extern "C" EXPORT int grid_distance(int rows, int cols, const unsigned char* marks,
                                    double* result) noexcept {
    try {
        for (int x = 0; x < rows; ++x) {
            for (int i = x*cols; i < (x+1)*cols; ++i)
                result[i] = marks[i] ? 0 : (x ? result[i-cols]+1 : INFINITY);
        }
        for (int i = (rows-1)*cols-1; i >= 0; --i)
            if (result[i+cols]+1 < result[i]) result[i] = result[i+cols]+1;

        // A site at j with vertical cost h contributes h + (y-j)^2.
        // Keep the lower envelope in increasing order of intersection.
        struct Site { double j, h, begin; };
        std::vector<Site> sites;
        sites.reserve(cols);
        for (int x = 0; x < rows; ++x) {
            double* line = result + x*cols;
            sites.clear();
            for (int y = 0; y < cols; ++y) {
                if (!std::isfinite(line[y])) continue;
                const double h = line[y]*line[y];
                double begin = -INFINITY;
                while (!sites.empty()) {
                    const auto& s = sites.back();
                    begin = .5 * (y+s.j + (h-s.h)/(y-s.j));
                    if (begin > s.begin) break;
                    sites.pop_back();
                }
                sites.push_back({double(y), h, begin});
            }
            if (sites.empty()) return 1;
            size_t k = 0;
            for (int y = 0; y < cols; ++y) {
                while (k+1 < sites.size() && sites[k+1].begin <= y) ++k;
                const double d = y-sites[k].j;
                line[y] = std::sqrt(sites[k].h + d*d);
            }
        }
        return 0;
    } catch (...) {
        return 1;
    }
}

// The caller initializes all distances to infinity and parents to -1.
// With a goal, only the path to it is final unless the queue empties.
extern "C" EXPORT int grid_search(int rows, int cols, const double* cost,
                                  int start, int goal, double step, double diagonal,
                                  double* dist, int* parent) noexcept {
    try {
        // Prefer the higher flat index on equal distances, matching the
        // ordering used in the host SciPy comparison.
        std::priority_queue<std::pair<double, int>> queue;
        dist[start] = 0;
        queue.emplace(0, start);
        while (!queue.empty()) {
            auto item = queue.top();
            queue.pop();
            const int i = item.second;
            if (-item.first != dist[i]) continue;
            if (i == goal) break;
            const int col = i % cols;
            for (int dx = -1; dx <= 1; ++dx) {
                const int row_neighbor = i + dx * cols;
                if (row_neighbor < 0 || row_neighbor >= rows * cols ||
                    !std::isfinite(cost[row_neighbor])) continue;
                for (int dy = -1; dy <= 1; ++dy) {
                    if ((!dx && !dy) || col + dy < 0 || col + dy >= cols) continue;
                    const int j = row_neighbor + dy;
                    // Both adjacent axis steps must be free on a diagonal.
                    if (!std::isfinite(cost[i + dy]) || !std::isfinite(cost[j])) continue;
                    const double length = dx && dy ? diagonal : step;
                    const double candidate = dist[i] + (cost[i] + cost[j]) * length;
                    if (candidate < dist[j]) {
                        dist[j] = candidate;
                        parent[j] = i;
                        queue.emplace(-candidate, j);
                    }
                }
            }
        }
        return 0;
    } catch (...) {
        return -1;
    }
}
