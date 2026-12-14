// SPDX-License-Identifier: GPL-3.0-only
#include <algorithm>
#include <cmath>
#include <vector>
using namespace std;
// Each triangle carries nine coordinates, RGB, intensity and an ID for visible
// callouts.
extern "C" void paint(int w, int h, int count, double *tri, unsigned char *rgb,
                      int *ids) {
  vector<float> depth(w * h, -1e7), shade(w * h);
  vector<int> edge(w * h);
  for (int i = 0; i < count; i++, tri += 14) {
    auto a = tri, b = tri + 3, c = tri + 6;
    double u = b[0] - a[0], v = b[1] - a[1], r = c[0] - a[0], s = c[1] - a[1],
           det = u * s - v * r;
    if (fabs(det) < 1e-9)
      continue;
    int x0 = max(0, (int)floor(min({a[0], b[0], c[0]}))),
        x1 = min(w - 1, (int)ceil(max({a[0], b[0], c[0]})));
    int y0 = max(0, (int)floor(min({a[1], b[1], c[1]}))),
        y1 = min(h - 1, (int)ceil(max({a[1], b[1], c[1]})));
    for (int y = y0; y <= y1; y++)
      for (int x = x0; x <= x1; x++) {
        double m = x - a[0], n = y - a[1], p = (m * s - n * r) / det,
               q = (n * u - m * v) / det;
        if (p < -1e-6 || q < -1e-6 || p + q > 1.000001)
          continue;
        double z = (1 - p - q) * a[2] + p * b[2] + q * c[2];
        int j = y * w + x;
        if (z > depth[j]) {
          ids[j] = tri[13];
          depth[j] = z;
          shade[j] = tri[12];
          for (int k = 0; k < 3; k++)
            rgb[3 * j + k] = min(255., tri[9 + k] * tri[12] + 4);
        }
      }
  }
  for (int y = 1; y < h - 1; y++)
    for (int x = 1; x < w - 1; x++) {
      int j = y * w + x;
      if (!ids[j])
        continue;
      for (int k : {j - 1, j + 1, j - w, j + w}) {
        if (ids[k] != ids[j] || abs(depth[j] - depth[k]) > 6) {
          edge[j] = 2;
          break;
        }
        if (abs(shade[j] - shade[k]) > .13)
          edge[j] = 1;
      }
    }
  for (int j = 0; j < w * h; j++)
    if (edge[j]) {
      double alpha = edge[j] == 2 ? .91 : .55;
      for (int k = 0; k < 3; k++)
        rgb[3 * j + k] = rgb[3 * j + k] * (1 - alpha) + alpha * (20 + 12 * k);
    }
}
