// Freiraum je Lage für den Planer: kleinster Abstand der Wandpunkte zum Umriss des Roboters (negativ: stößt an).
#include <algorithm>
#include <cmath>
#include <vector>

extern "C" void raum(const float * edges, int n_edges, const float * X, int nx, const float * Y, int ny, const float * T, int nt,
                     const float * hull, int n_hull, float * room)
{
#pragma omp parallel for schedule(dynamic)
  for (int i = 0; i < nx; ++i) {
    std::vector<float> ex, ey;       // weiter weg als 35 cm stößt nichts an
    for (int e = 0; e < n_edges; ++e) {
      if (std::fabs(edges[2 * e] - X[i]) < .35f) {
        ex.push_back(edges[2 * e] - X[i]);
        ey.push_back(edges[2 * e + 1]);
      }
    }
    const int n = ex.size();
    for (int k = 0; k < nt; ++k) {
      const float c = std::cos(T[k]), s = std::sin(T[k]);
      for (int j = 0; j < ny; ++j) {
        float least = n ? 1e9f : .1f;
        for (int h = 0; h < n_hull; ++h) {
          const float hx = hull[2 * h], hy = hull[2 * h + 1];
#pragma omp simd reduction(min : least)
          for (int e = 0; e < n; ++e) {
            const float px = ex[e], py = ey[e] - Y[j];
            least = std::min(least, std::max(std::fabs(c * px + s * py) - hx, std::fabs(c * py - s * px) - hy));
          }
        }
        room[(static_cast<long>(i) * ny + j) * nt + k] = least;
      }
    }
  }
}
