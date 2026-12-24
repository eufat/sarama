// SPDX-License-Identifier: GPL-3.0-only
#include <algorithm>
#include <cmath>
#include <vector>
using namespace std;
// Orthographic z-buffer with ink outlines. Each triangle carries nine pixel
// coordinates, RGB, shade, unit normal, an ID for visible callouts and the grey
// level of its ink. Line weights are radii in pixels: outer contour, border
// between two parts, crease within one part.
extern "C" void paint(int w, int h, int count, double *tri, unsigned char *rgb,
                      int *ids, const double *weight, double step) {
  const int N = 18;
  const size_t size = size_t(w) * h;
  vector<float> depth(size, -1e7);
  vector<int> face(size, -1);
  double *t = tri;
  for (int i = 0; i < count; i++, t += N) {
    auto a = t, b = t + 3, c = t + 6;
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
        size_t j = size_t(y) * w + x;
        if (z > depth[j]) {
          depth[j] = z;
          face[j] = i;
        }
      }
  }
  for (size_t j = 0; j < size; j++)
    if (face[j] >= 0) {
      t = tri + size_t(face[j]) * N;
      ids[j] = t[16];
      for (int k = 0; k < 3; k++)
        rgb[3 * j + k] = min(255., t[9 + k] * t[12]);
    }
  // Classify before inking so that thick lines never hide a thinner neighbour.
  vector<unsigned char> edge(size);
  for (int y = 1; y < h - 1; y++)
    for (int x = 1; x < w - 1; x++) {
      size_t j = size_t(y) * w + x;
      if (!ids[j])
        continue;
      auto n = tri + size_t(face[j]) * N + 13;
      int e = 0;
      for (int k : {1, -1, w, -w}) {
        size_t o = j + k, back = j - k;
        if (!ids[o])
          e = 3;
        else if (ids[o] != ids[j]) {
          if (depth[j] >= depth[o])
            e = max(e, 2);
        } else {
          // A second difference ignores planes at a grazing angle.
          if (ids[back] == ids[j] &&
              2 * depth[j] - depth[o] - depth[back] > step)
            e = max(e, 2);
          auto m = tri + size_t(face[o]) * N + 13;
          if (n[0] * m[0] + n[1] * m[1] + n[2] * m[2] < .88)
            e = max(e, 1);
        }
      }
      edge[j] = e;
    }
  vector<unsigned char> ink(size, 255);
  for (int level = 1; level <= 3; level++) {
    double r = weight[3 - level];
    int m = ceil(r);
    for (int y = 1; y < h - 1; y++)
      for (int x = 1; x < w - 1; x++) {
        size_t j = size_t(y) * w + x;
        if (edge[j] != level)
          continue;
        unsigned char g = tri[size_t(face[j]) * N + 17];
        for (int v = max(0, y - m); v <= min(h - 1, y + m); v++)
          for (int u = max(0, x - m); u <= min(w - 1, x + m); u++)
            if ((u - x) * (u - x) + (v - y) * (v - y) <= r * r + .1) {
              size_t o = size_t(v) * w + u;
              ink[o] = min(ink[o], g);
            }
      }
  }
  for (size_t j = 0; j < size; j++)
    if (ink[j] < 255)
      rgb[3 * j] = rgb[3 * j + 1] = rgb[3 * j + 2] = ink[j];
}
