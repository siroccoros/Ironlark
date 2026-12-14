#pragma once
// Pure C++20 autonomy math & geometry kernels for Ironlark:
// - 3D Vec3 / Mat3 / Quat / coordinate-frame helpers (single source of truth)
// - 3D OccupancyMap (Amanatides-Woo DDA raycasting, 64-bit column-packed dilation,
//   3D prefix-sum frontiers, 2D GCS slice)
// - Exact O(N) 2D Felzenszwalb-Huttenlocher Euclidean Distance Transform
// - 3D A* path planner (generation-stamped flat arrays, binary heap) + LOS shortcutting + elastic string-pulling
// - 6-DoF LIO (single-pass voxel downsample, flat 3D KD-tree, exact 3x3 Jacobi normals, 8-iter hybrid Gauss-Newton ICP)
// - C2 trajectory speed/yaw profiling and B-spline evaluation

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <vector>

namespace ironlark::kernels {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTau = 2.0 * kPi;

using Vec3 = std::array<double, 3>;
using Mat3 = std::array<double, 9>;  // row-major 3x3
using Quat = std::array<double, 4>;  // (x, y, z, w)

inline constexpr Vec3 v3_add(const Vec3 &a, const Vec3 &b) {
  return {a[0] + b[0], a[1] + b[1], a[2] + b[2]};
}
inline constexpr Vec3 v3_sub(const Vec3 &a, const Vec3 &b) {
  return {a[0] - b[0], a[1] - b[1], a[2] - b[2]};
}
inline constexpr Vec3 v3_scale(const Vec3 &a, double s) {
  return {a[0] * s, a[1] * s, a[2] * s};
}
inline constexpr double v3_dot(const Vec3 &a, const Vec3 &b) {
  return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
inline constexpr Vec3 v3_cross(const Vec3 &a, const Vec3 &b) {
  return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}
inline double v3_norm2(const Vec3 &a) {
  return v3_dot(a, a);
}
inline double v3_norm(const Vec3 &a) {
  return std::sqrt(v3_norm2(a));
}
inline double v3_dist(const Vec3 &a, const Vec3 &b) {
  return v3_norm(v3_sub(a, b));
}
inline double v3_norm_xy(const Vec3 &a) {
  return std::hypot(a[0], a[1]);
}
inline double v3_dist_xy(const Vec3 &a, const Vec3 &b) {
  return std::hypot(a[0] - b[0], a[1] - b[1]);
}

inline constexpr Mat3 mat3_eye() {
  return {1, 0, 0, 0, 1, 0, 0, 0, 1};
}

inline Vec3 mat3_mul_vec(const Mat3 &R, const Vec3 &v) {
  return {
      R[0] * v[0] + R[1] * v[1] + R[2] * v[2],
      R[3] * v[0] + R[4] * v[1] + R[5] * v[2],
      R[6] * v[0] + R[7] * v[1] + R[8] * v[2],
  };
}

inline void mat3_mul(const double A[9], const double B[9], double C[9]) {
  double out[9];
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c)
      out[r * 3 + c] = A[r * 3 + 0] * B[0 * 3 + c] + A[r * 3 + 1] * B[1 * 3 + c] + A[r * 3 + 2] * B[2 * 3 + c];
  std::memcpy(C, out, sizeof(out));
}

inline Mat3 mat3_mul(const Mat3 &A, const Mat3 &B) {
  Mat3 C;
  mat3_mul(A.data(), B.data(), C.data());
  return C;
}

inline double wrap_angle(double a) {
  double r = std::fmod(a + kPi, kTau);
  if (r < 0.0) r += kTau;
  return r - kPi;
}

inline double sqrt_controller(double err, double p, double limit) {
  if (limit <= 0.0 || p <= 0.0) return p * err;
  double lin = limit / (p * p);
  if (std::abs(err) <= lin) return p * err;
  double mag = std::sqrt(2.0 * limit * (std::abs(err) - 0.5 * lin));
  return err >= 0.0 ? mag : -mag;
}

inline void rodrigues_mat(const double w[3], double R[9]) {
  double ang = std::sqrt(w[0] * w[0] + w[1] * w[1] + w[2] * w[2]);
  if (ang < 1e-10) {
    R[0] = 1;
    R[1] = 0;
    R[2] = 0;
    R[3] = 0;
    R[4] = 1;
    R[5] = 0;
    R[6] = 0;
    R[7] = 0;
    R[8] = 1;
    return;
  }
  double inv = 1.0 / ang;
  double x = w[0] * inv, y = w[1] * inv, z = w[2] * inv;
  double s = std::sin(ang), c = std::cos(ang), t = 1.0 - c;
  R[0] = t * x * x + c;
  R[1] = t * x * y - s * z;
  R[2] = t * x * z + s * y;
  R[3] = t * x * y + s * z;
  R[4] = t * y * y + c;
  R[5] = t * y * z - s * x;
  R[6] = t * x * z - s * y;
  R[7] = t * y * z + s * x;
  R[8] = t * z * z + c;
}

inline Mat3 rodrigues(const Vec3 &w) {
  Mat3 R;
  rodrigues_mat(w.data(), R.data());
  return R;
}

inline Quat matrix_to_quaternion(const Mat3 &R) {
  double tr = R[0] + R[4] + R[8];
  Quat q;
  if (tr > 0.0) {
    double s = std::sqrt(tr + 1.0) * 2.0;
    q = {(R[7] - R[5]) / s, (R[2] - R[6]) / s, (R[3] - R[1]) / s, 0.25 * s};
  } else if (R[0] > R[4] && R[0] > R[8]) {
    double s = std::sqrt(1.0 + R[0] - R[4] - R[8]) * 2.0;
    q = {0.25 * s, (R[1] + R[3]) / s, (R[2] + R[6]) / s, (R[7] - R[5]) / s};
  } else if (R[4] > R[8]) {
    double s = std::sqrt(1.0 + R[4] - R[0] - R[8]) * 2.0;
    q = {(R[1] + R[3]) / s, 0.25 * s, (R[5] + R[7]) / s, (R[2] - R[6]) / s};
  } else {
    double s = std::sqrt(1.0 + R[8] - R[0] - R[4]) * 2.0;
    q = {(R[2] + R[6]) / s, (R[5] + R[7]) / s, 0.25 * s, (R[3] - R[1]) / s};
  }
  double n = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  if (n > 0.0) {
    double inv = 1.0 / n;
    for (int i = 0; i < 4; ++i)
      q[i] *= inv;
  }
  return q;
}

inline Vec3 quaternion_to_euler(const Quat &q) {
  double x = q[0], y = q[1], z = q[2], w = q[3];
  double roll = std::atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
  double sinp = std::clamp(2.0 * (w * y - z * x), -1.0, 1.0);
  double pitch = std::asin(sinp);
  double yaw = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
  return {roll, pitch, yaw};
}

inline constexpr Vec3 webots_to_sitl_ned(const Vec3 &v) {
  return {v[0], -v[1], -v[2]};
}
inline constexpr Vec3 sitl_ned_to_webots(const Vec3 &v) {
  return {v[0], -v[1], -v[2]};
}
inline constexpr Vec3 webots_euler_to_sitl_ned(const Vec3 &rpy) {
  return {rpy[0], -rpy[1], -rpy[2]};
}

// ============================================================================
// Internal linear algebra & workspace pools
// ============================================================================

struct StampPool {
  std::vector<uint16_t> stamps;
  uint16_t gen = 1;
  void prepare(size_t n) {
    if (stamps.size() < n) stamps.assign(n, 0);
    ++gen;
    if (gen == 0) {
      std::fill(stamps.begin(), stamps.end(), 0);
      gen = 1;
    }
  }
};

inline thread_local StampPool tl_occ_stamp;

inline void sym_eigh_3x3(const double A_in[6], double evals[3], double evecs[9]) {
  double a[3][3] = {
      {A_in[0], A_in[1], A_in[2]},
      {A_in[1], A_in[3], A_in[4]},
      {A_in[2], A_in[4], A_in[5]},
  };
  double v[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  for (int sweep = 0; sweep < 12; ++sweep) {
    double off = std::abs(a[0][1]) + std::abs(a[0][2]) + std::abs(a[1][2]);
    if (off < 1e-14) break;
    static constexpr int pairs[3][2] = {{0, 1}, {0, 2}, {1, 2}};
    for (int pi = 0; pi < 3; ++pi) {
      int p = pairs[pi][0], q = pairs[pi][1];
      double apq = a[p][q];
      if (std::abs(apq) < 1e-15) continue;
      double tau = (a[q][q] - a[p][p]) / (2.0 * apq);
      double t =
          (tau >= 0.0) ? (1.0 / (tau + std::sqrt(1.0 + tau * tau))) : (-1.0 / (-tau + std::sqrt(1.0 + tau * tau)));
      double c = 1.0 / std::sqrt(1.0 + t * t);
      double s = t * c;
      double app = a[p][p] - t * apq;
      double aqq = a[q][q] + t * apq;
      a[p][p] = app;
      a[q][q] = aqq;
      a[p][q] = a[q][p] = 0.0;
      int r = 3 - p - q;
      double arp = c * a[r][p] - s * a[r][q];
      double arq = s * a[r][p] + c * a[r][q];
      a[r][p] = a[p][r] = arp;
      a[r][q] = a[q][r] = arq;
      for (int i = 0; i < 3; ++i) {
        double vip = c * v[i][p] - s * v[i][q];
        double viq = s * v[i][p] + c * v[i][q];
        v[i][p] = vip;
        v[i][q] = viq;
      }
    }
  }
  int ord[3] = {0, 1, 2};
  if (a[ord[1]][ord[1]] < a[ord[0]][ord[0]]) std::swap(ord[0], ord[1]);
  if (a[ord[2]][ord[2]] < a[ord[1]][ord[1]]) std::swap(ord[1], ord[2]);
  if (a[ord[1]][ord[1]] < a[ord[0]][ord[0]]) std::swap(ord[0], ord[1]);
  for (int k = 0; k < 3; ++k) {
    evals[k] = a[ord[k]][ord[k]];
    evecs[0 * 3 + k] = v[0][ord[k]];
    evecs[1 * 3 + k] = v[1][ord[k]];
    evecs[2 * 3 + k] = v[2][ord[k]];
  }
}

inline bool solve_6x6(double A[6][6], const double b[6], double x[6]) {
  double M[6][7];
  for (int i = 0; i < 6; ++i) {
    for (int j = 0; j < 6; ++j)
      M[i][j] = A[i][j];
    M[i][6] = b[i];
  }
  for (int col = 0; col < 6; ++col) {
    int piv = col;
    double best = std::abs(M[col][col]);
    for (int r = col + 1; r < 6; ++r) {
      double v = std::abs(M[r][col]);
      if (v > best) {
        best = v;
        piv = r;
      }
    }
    if (best < 1e-15) return false;
    if (piv != col) {
      for (int c = col; c < 7; ++c)
        std::swap(M[col][c], M[piv][c]);
    }
    double inv_d = 1.0 / M[col][col];
    for (int r = col + 1; r < 6; ++r) {
      double f = M[r][col] * inv_d;
      if (f == 0.0) continue;
      for (int c = col + 1; c < 7; ++c)
        M[r][c] -= f * M[col][c];
    }
  }
  for (int r = 5; r >= 0; --r) {
    double sum = M[r][6];
    for (int c = r + 1; c < 6; ++c)
      sum -= M[r][c] * x[c];
    x[r] = sum / M[r][r];
  }
  return true;
}

// ============================================================================
// Flat cache-friendly 3D KD-tree for LIO
// ============================================================================

struct LioTree {
  struct Node {
    int32_t left;
    int32_t right;
    uint8_t axis;
    double split;
  };

  std::vector<double> pts;
  std::vector<double> normals;
  std::vector<uint8_t> planar;
  std::vector<int32_t> indices;
  std::vector<double> leaf_x, leaf_y, leaf_z;
  std::vector<Node> nodes;
  int n = 0;

  static constexpr int kLeafSize = 8;

  int build_rec(int start, int count) {
    int node_id = static_cast<int>(nodes.size());
    nodes.push_back({});
    if (count <= kLeafSize) {
      nodes[node_id].left = -(start + 1);
      nodes[node_id].right = count;
      nodes[node_id].axis = 0;
      nodes[node_id].split = 0.0;
      return node_id;
    }
    double mn[3] = {1e30, 1e30, 1e30}, mx[3] = {-1e30, -1e30, -1e30};
    for (int i = start; i < start + count; ++i) {
      const double *p = &pts[indices[i] * 3];
      for (int a = 0; a < 3; ++a) {
        if (p[a] < mn[a]) mn[a] = p[a];
        if (p[a] > mx[a]) mx[a] = p[a];
      }
    }
    uint8_t axis = 0;
    double span = mx[0] - mn[0];
    if (mx[1] - mn[1] > span) {
      span = mx[1] - mn[1];
      axis = 1;
    }
    if (mx[2] - mn[2] > span) {
      span = mx[2] - mn[2];
      axis = 2;
    }
    int mid = start + count / 2;
    std::nth_element(indices.begin() + start, indices.begin() + mid, indices.begin() + start + count,
                     [&](int32_t a, int32_t b) { return pts[a * 3 + axis] < pts[b * 3 + axis]; });
    double split = pts[indices[mid] * 3 + axis];
    int l = build_rec(start, mid - start);
    int r = build_rec(mid, start + count - mid);
    nodes[node_id].left = l;
    nodes[node_id].right = r;
    nodes[node_id].axis = axis;
    nodes[node_id].split = split;
    return node_id;
  }

  void build(const double *in_pts, int count) {
    n = count;
    pts.assign(in_pts, in_pts + static_cast<size_t>(count) * 3);
    indices.resize(count);
    for (int i = 0; i < count; ++i)
      indices[i] = i;
    nodes.clear();
    nodes.reserve(static_cast<size_t>(count) / 2 + 16);
    if (count > 0) build_rec(0, count);
    leaf_x.resize(count);
    leaf_y.resize(count);
    leaf_z.resize(count);
    for (int i = 0; i < count; ++i) {
      int orig = indices[i];
      leaf_x[i] = pts[orig * 3 + 0];
      leaf_y[i] = pts[orig * 3 + 1];
      leaf_z[i] = pts[orig * 3 + 2];
    }
    compute_normals();
  }

  int query_1nn(double qx, double qy, double qz, double max_d2, double &best_d2) const {
    if (n == 0) return -1;
    best_d2 = max_d2;
    int best_idx = -1;
    const double q[3] = {qx, qy, qz};
    int stack[64];
    int sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
      const Node &nd = nodes[stack[--sp]];
      if (nd.left < 0) {
        int start = -(nd.left + 1);
        int end = start + nd.right;
        for (int i = start; i < end; ++i) {
          double dx = leaf_x[i] - qx;
          double dy = leaf_y[i] - qy;
          double dz = leaf_z[i] - qz;
          double d2 = dx * dx + dy * dy + dz * dz;
          if (d2 < best_d2) {
            best_d2 = d2;
            best_idx = indices[i];
          }
        }
      } else {
        double diff = q[nd.axis] - nd.split;
        int near_c = diff <= 0.0 ? nd.left : nd.right;
        int far_c = diff <= 0.0 ? nd.right : nd.left;
        if (diff * diff < best_d2) stack[sp++] = far_c;
        stack[sp++] = near_c;
      }
    }
    return best_idx;
  }

  void query_knn(double qx, double qy, double qz, int k, int *out_idx) const {
    double best_d2[8];
    int best_i[8];
    for (int i = 0; i < k; ++i) {
      best_d2[i] = 1e30;
      best_i[i] = 0;
    }
    double worst = 1e30;
    const double q[3] = {qx, qy, qz};
    int stack[64];
    int sp = 0;
    stack[sp++] = 0;
    while (sp > 0) {
      const Node &nd = nodes[stack[--sp]];
      if (nd.left < 0) {
        int start = -(nd.left + 1);
        int end = start + nd.right;
        for (int i = start; i < end; ++i) {
          double dx = leaf_x[i] - qx;
          double dy = leaf_y[i] - qy;
          double dz = leaf_z[i] - qz;
          double d2 = dx * dx + dy * dy + dz * dz;
          if (d2 < worst) {
            int pos = k - 1;
            while (pos > 0 && d2 < best_d2[pos - 1]) {
              best_d2[pos] = best_d2[pos - 1];
              best_i[pos] = best_i[pos - 1];
              --pos;
            }
            best_d2[pos] = d2;
            best_i[pos] = indices[i];
            worst = best_d2[k - 1];
          }
        }
      } else {
        double diff = q[nd.axis] - nd.split;
        int near_c = diff <= 0.0 ? nd.left : nd.right;
        int far_c = diff <= 0.0 ? nd.right : nd.left;
        if (diff * diff < worst) stack[sp++] = far_c;
        stack[sp++] = near_c;
      }
    }
    for (int i = 0; i < k; ++i)
      out_idx[i] = best_i[i];
  }

  void compute_normals() {
    normals.assign(static_cast<size_t>(n) * 3, 0.0);
    planar.assign(static_cast<size_t>(n), 0);
    int k = std::min(6, n);
    if (k < 4) return;
    int nbrs[8];
    const double inv_k = 1.0 / static_cast<double>(k);
    for (int i = 0; i < n; ++i) {
      const double *p = &pts[i * 3];
      query_knn(p[0], p[1], p[2], k, nbrs);
      double mx = 0, my = 0, mz = 0;
      for (int j = 0; j < k; ++j) {
        const double *q = &pts[nbrs[j] * 3];
        mx += q[0];
        my += q[1];
        mz += q[2];
      }
      mx *= inv_k;
      my *= inv_k;
      mz *= inv_k;
      double cov[6] = {0, 0, 0, 0, 0, 0};
      for (int j = 0; j < k; ++j) {
        const double *q = &pts[nbrs[j] * 3];
        double dx = q[0] - mx, dy = q[1] - my, dz = q[2] - mz;
        cov[0] += dx * dx;
        cov[1] += dx * dy;
        cov[2] += dx * dz;
        cov[3] += dy * dy;
        cov[4] += dy * dz;
        cov[5] += dz * dz;
      }
      for (int c = 0; c < 6; ++c)
        cov[c] *= inv_k;
      double evals[3], evecs[9];
      sym_eigh_3x3(cov, evals, evecs);
      normals[i * 3 + 0] = evecs[0];
      normals[i * 3 + 1] = evecs[3];
      normals[i * 3 + 2] = evecs[6];
      planar[i] = (evals[1] > 1e-4 && (evals[0] / (evals[1] + 1e-9)) < 0.25) ? 1 : 0;
    }
  }
};

// ============================================================================
// Planner helpers & 1D distance transform
// ============================================================================

inline bool cell_clear(const float *grid, const uint8_t *inflated, int nx, int ny, int nz, int ix, int iy, int iz,
                       int allow_unknown) {
  if (ix < 0 || ix >= nx || iy < 0 || iy >= ny || iz < 0 || iz >= nz) return false;
  int idx = (ix * ny + iy) * nz + iz;
  if (inflated[idx]) return false;
  if (!allow_unknown && !(grid[idx] < -0.45f)) return false;
  return true;
}

inline bool line_is_clear_impl(const float *grid, const uint8_t *inflated, int nx, int ny, int nz,
                               const double origin[3], double res, const double a[3], const double b[3],
                               int allow_unknown) {
  const double inv_res = 1.0 / res;
  const double d[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};

  double stack_ts[512];
  std::vector<double> heap_ts;
  double *ts = stack_ts;
  int nt = 0;
  int cap = 512;
  auto push_t = [&](double v) {
    if (nt >= cap) {
      if (heap_ts.empty()) heap_ts.assign(stack_ts, stack_ts + nt);
      heap_ts.push_back(v);
      ts = heap_ts.data();
      cap = static_cast<int>(heap_ts.capacity());
      ++nt;
    } else {
      ts[nt++] = v;
    }
  };

  push_t(0.0);
  push_t(1.0);
  for (int axis = 0; axis < 3; ++axis) {
    if (std::abs(d[axis]) > 1e-9) {
      double lo = std::min(a[axis], b[axis]);
      double hi = std::max(a[axis], b[axis]);
      int k0 = static_cast<int>(std::floor((lo - origin[axis]) * inv_res));
      int k1 = static_cast<int>(std::ceil((hi - origin[axis]) * inv_res));
      double inv_d = 1.0 / d[axis];
      for (int k = k0; k <= k1; ++k) {
        double plane = origin[axis] + k * res;
        double t = (plane - a[axis]) * inv_d;
        if (t > 0.0 && t < 1.0) push_t(t);
      }
    }
  }
  std::sort(ts, ts + nt);

  auto test_t = [&](double t) -> bool {
    int ix = static_cast<int>(std::floor((a[0] + t * d[0] - origin[0]) * inv_res));
    int iy = static_cast<int>(std::floor((a[1] + t * d[1] - origin[1]) * inv_res));
    int iz = static_cast<int>(std::floor((a[2] + t * d[2] - origin[2]) * inv_res));
    return cell_clear(grid, inflated, nx, ny, nz, ix, iy, iz, allow_unknown);
  };

  for (int i = 0; i < nt - 1; ++i) {
    if (!test_t(0.5 * (ts[i] + ts[i + 1]))) return false;
  }
  for (int i = 0; i < nt; ++i) {
    double tm = std::clamp(ts[i] - 1e-5, 0.0, 1.0);
    double tp = std::clamp(ts[i] + 1e-5, 0.0, 1.0);
    if (!test_t(tm) || !test_t(tp)) return false;
  }
  return true;
}

struct AstarWorkspace {
  std::vector<float> g_score;
  std::vector<int32_t> came_from;
  std::vector<uint16_t> stamp;
  uint16_t gen = 1;
  struct HeapItem {
    float f;
    float g;
    int32_t idx;
  };
  std::vector<HeapItem> heap;

  void prepare(size_t n) {
    if (g_score.size() < n) {
      g_score.resize(n);
      came_from.resize(n);
      stamp.assign(n, 0);
    }
    ++gen;
    if (gen == 0) {
      std::fill(stamp.begin(), stamp.end(), 0);
      gen = 1;
    }
    heap.clear();
  }

  void heap_push(float f, float g, int32_t idx) {
    size_t i = heap.size();
    heap.push_back({f, g, idx});
    while (i > 0) {
      size_t p = (i - 1) >> 1;
      if (heap[p].f <= heap[i].f) break;
      std::swap(heap[p], heap[i]);
      i = p;
    }
  }

  HeapItem heap_pop() {
    HeapItem top = heap[0];
    heap[0] = heap.back();
    heap.pop_back();
    size_t n = heap.size();
    size_t i = 0;
    for (;;) {
      size_t l = (i << 1) + 1;
      if (l >= n) break;
      size_t r = l + 1;
      size_t s = (r < n && heap[r].f < heap[l].f) ? r : l;
      if (heap[i].f <= heap[s].f) break;
      std::swap(heap[i], heap[s]);
      i = s;
    }
    return top;
  }
};

inline thread_local AstarWorkspace tl_astar;

inline void dt_1d_f(const float *f, float *out, int n, int *v, float *z) {
  constexpr float kInf = 1e15f;
  int k = 0;
  v[0] = 0;
  z[0] = -kInf;
  z[1] = kInf;
  for (int q = 1; q < n; ++q) {
    float fq = f[q];
    if (fq >= kInf * 0.5f) continue;
    float q2 = fq + static_cast<float>(q * q);
    float s;
    for (;;) {
      int vk = v[k];
      float fvk = f[vk];
      if (fvk >= kInf * 0.5f) {
        s = -kInf;
      } else {
        s = (q2 - (fvk + static_cast<float>(vk * vk))) / static_cast<float>(2 * (q - vk));
      }
      if (s <= z[k]) {
        if (k == 0) {
          v[0] = q;
          z[1] = kInf;
          goto next_q;
        }
        --k;
      } else {
        break;
      }
    }
    ++k;
    v[k] = q;
    z[k] = s;
    z[k + 1] = kInf;
  next_q:;
  }
  k = 0;
  for (int q = 0; q < n; ++q) {
    while (z[k + 1] < static_cast<float>(q))
      ++k;
    float dq = static_cast<float>(q - v[k]);
    out[q] = dq * dq + f[v[k]];
  }
}

// ============================================================================
// Public Kernels
// ============================================================================

inline void occ_update(float *grid, int nx, int ny, int nz, const double origin[3], double res,
                       const double sensor_pos[3], const double *pts, int n_pts, double max_ray, int stride) {
  if (n_pts <= 0) return;
  const size_t total = static_cast<size_t>(nx) * ny * nz;
  const double inv_res = 1.0 / res;
  const double min_r2 = 0.25;
  const double max_r2 = max_ray * max_ray;
  const double sx = sensor_pos[0], sy = sensor_pos[1], sz = sensor_pos[2];

  tl_occ_stamp.prepare(total);
  uint16_t hit_gen = tl_occ_stamp.gen;
  uint16_t *stamps = tl_occ_stamp.stamps.data();

  struct Ray {
    double dx, dy, dz, dist;
    int hit_idx;
  };
  thread_local std::vector<Ray> rays;
  rays.clear();
  const int step_stride = std::max(1, stride);
  rays.reserve(static_cast<size_t>(n_pts / step_stride) + 16);

  int kept = 0;
  for (int i = 0; i < n_pts; ++i) {
    double px = pts[i * 3 + 0], py = pts[i * 3 + 1], pz = pts[i * 3 + 2];
    double dx = px - sx, dy = py - sy, dz = pz - sz;
    double d2 = dx * dx + dy * dy + dz * dz;
    if (!(d2 >= min_r2 && d2 <= max_r2)) continue;
    int ix = static_cast<int>(std::floor((px - origin[0]) * inv_res));
    int iy = static_cast<int>(std::floor((py - origin[1]) * inv_res));
    int iz = static_cast<int>(std::floor((pz - origin[2]) * inv_res));
    int hit_idx = -1;
    if (ix >= 0 && ix < nx && iy >= 0 && iy < ny && iz >= 0 && iz < nz) {
      hit_idx = (ix * ny + iy) * nz + iz;
      if (stamps[hit_idx] != hit_gen) {
        stamps[hit_idx] = hit_gen;
        float v = grid[hit_idx] + 1.2f;
        grid[hit_idx] = v > 4.0f ? 4.0f : v;
      }
    }
    if (kept % step_stride == 0) {
      rays.push_back({dx, dy, dz, std::sqrt(d2), hit_idx});
    }
    ++kept;
  }

  tl_occ_stamp.prepare(total);
  uint16_t free_gen = tl_occ_stamp.gen;
  stamps = tl_occ_stamp.stamps.data();

  for (const auto &ray : rays) {
    double end_dist = ray.dist - res * 1.1;
    if (end_dist <= res * 0.05) continue;
    double inv_d = 1.0 / ray.dist;
    double ux = ray.dx * inv_d, uy = ray.dy * inv_d, uz = ray.dz * inv_d;
    double start_dist = 0.05 * end_dist;
    double len = end_dist - start_dist;

    double gx = (sx + ux * start_dist - origin[0]) * inv_res;
    double gy = (sy + uy * start_dist - origin[1]) * inv_res;
    double gz = (sz + uz * start_dist - origin[2]) * inv_res;
    int ix = static_cast<int>(std::floor(gx));
    int iy = static_cast<int>(std::floor(gy));
    int iz = static_cast<int>(std::floor(gz));

    double vx = ux * inv_res, vy = uy * inv_res, vz = uz * inv_res;
    int step_x = (vx > 0) ? 1 : (vx < 0 ? -1 : 0);
    int step_y = (vy > 0) ? 1 : (vy < 0 ? -1 : 0);
    int step_z = (vz > 0) ? 1 : (vz < 0 ? -1 : 0);

    double t_max_x = (step_x > 0) ? ((ix + 1 - gx) / vx) : ((step_x < 0) ? ((ix - gx) / vx) : 1e30);
    double t_max_y = (step_y > 0) ? ((iy + 1 - gy) / vy) : ((step_y < 0) ? ((iy - gy) / vy) : 1e30);
    double t_max_z = (step_z > 0) ? ((iz + 1 - gz) / vz) : ((step_z < 0) ? ((iz - gz) / vz) : 1e30);
    double t_dx = (step_x != 0) ? std::abs(1.0 / vx) : 1e30;
    double t_dy = (step_y != 0) ? std::abs(1.0 / vy) : 1e30;
    double t_dz = (step_z != 0) ? std::abs(1.0 / vz) : 1e30;

    double t = 0.0;
    int max_iters = static_cast<int>(len * inv_res * 3.0) + 8;
    for (int it = 0; it < max_iters; ++it) {
      if (ix >= 0 && ix < nx && iy >= 0 && iy < ny && iz >= 0 && iz < nz) {
        int idx = (ix * ny + iy) * nz + iz;
        if (idx != ray.hit_idx && stamps[idx] != free_gen) {
          stamps[idx] = free_gen;
          float v = grid[idx] - 0.35f;
          grid[idx] = v < -3.0f ? -3.0f : v;
        }
      }
      if (t_max_x <= t_max_y && t_max_x <= t_max_z) {
        t = t_max_x;
        t_max_x += t_dx;
        ix += step_x;
      } else if (t_max_y <= t_max_z) {
        t = t_max_y;
        t_max_y += t_dy;
        iy += step_y;
      } else {
        t = t_max_z;
        t_max_z += t_dz;
        iz += step_z;
      }
      if (t > len) break;
    }
  }

  int cx = static_cast<int>(std::floor((sx - origin[0]) * inv_res));
  int cy = static_cast<int>(std::floor((sy - origin[1]) * inv_res));
  int cz = static_cast<int>(std::floor((sz - origin[2]) * inv_res));
  if (cx >= 0 && cx < nx && cy >= 0 && cy < ny && cz >= 0 && cz < nz) {
    grid[(cx * ny + cy) * nz + cz] = -2.0f;
  }
}

inline void occ_update_body(float *grid, int nx, int ny, int nz, const double origin[3], double res,
                            const double sensor_pos[3], const double R[9], const double p_nav[3],
                            const double *pts_body, int n_pts, int pt_stride, double max_ray, int ray_stride) {
  if (n_pts <= 0) return;
  const int ps = std::max(1, pt_stride);
  const double r00 = R[0], r01 = R[1], r02 = R[2];
  const double r10 = R[3], r11 = R[4], r12 = R[5];
  const double r20 = R[6], r21 = R[7], r22 = R[8];
  const double px0 = p_nav[0], py0 = p_nav[1], pz0 = p_nav[2];
  const double max_r2 = (max_ray + 1.0) * (max_ray + 1.0);

  thread_local std::vector<double> world_pts;
  world_pts.clear();
  world_pts.reserve(static_cast<size_t>(n_pts / ps + 1) * 3);

  for (int i = 0; i < n_pts; i += ps) {
    double bx = pts_body[i * 3 + 0], by = pts_body[i * 3 + 1], bz = pts_body[i * 3 + 2];
    double b2 = bx * bx + by * by + bz * bz;
    if (!(b2 >= 0.16 && b2 <= max_r2)) continue;
    world_pts.push_back(r00 * bx + r01 * by + r02 * bz + px0);
    world_pts.push_back(r10 * bx + r11 * by + r12 * bz + py0);
    world_pts.push_back(r20 * bx + r21 * by + r22 * bz + pz0);
  }
  occ_update(grid, nx, ny, nz, origin, res, sensor_pos, world_pts.data(), static_cast<int>(world_pts.size() / 3),
             max_ray, ray_stride);
}

inline void occ_inflate(const float *grid, uint8_t *out, int nx, int ny, int nz, int rz, const int32_t *xy_offsets,
                        int n_offsets) {
  const size_t nxy = static_cast<size_t>(nx) * ny;
  if (nz <= 64) {
    int max_r = 0;
    for (int k = 0; k < n_offsets; ++k) {
      max_r = std::max(max_r, std::abs(xy_offsets[k * 2 + 0]));
      max_r = std::max(max_r, std::abs(xy_offsets[k * 2 + 1]));
    }
    const int pnx = nx + 2 * max_r;
    const int pny = ny + 2 * max_r;
    thread_local std::vector<uint64_t> pad_cols;
    thread_local std::vector<uint64_t> out_cols;
    pad_cols.assign(static_cast<size_t>(pnx) * pny, 0ULL);
    out_cols.assign(nxy, 0ULL);
    const uint64_t z_mask = (nz == 64) ? ~0ULL : ((1ULL << nz) - 1ULL);

    bool any = false;
    for (int x = 0; x < nx; ++x) {
      uint64_t *pdst = &pad_cols[(x + max_r) * pny + max_r];
      const float *gbase = grid + static_cast<size_t>(x) * ny * nz;
      for (int y = 0; y < ny; ++y) {
        const float *col = gbase + y * nz;
        uint64_t m = 0ULL;
        for (int z = 0; z < nz; ++z) {
          m |= static_cast<uint64_t>(col[z] > 0.7f) << z;
        }
        if (m) {
          any = true;
          uint64_t zd = m;
          for (int dz = 1; dz <= rz; ++dz)
            zd |= (m << dz) | (m >> dz);
          pdst[y] = zd & z_mask;
        }
      }
    }
    if (!any) {
      std::memset(out, 0, nxy * nz);
      return;
    }
    for (int k = 0; k < n_offsets; ++k) {
      const int ox = max_r - xy_offsets[k * 2 + 0];
      const int oy = max_r - xy_offsets[k * 2 + 1];
      for (int x = 0; x < nx; ++x) {
        const uint64_t *__restrict src = &pad_cols[(x + ox) * pny + oy];
        uint64_t *__restrict dst = &out_cols[x * ny];
        for (int y = 0; y < ny; ++y)
          dst[y] |= src[y];
      }
    }
    for (size_t c = 0; c < nxy; ++c) {
      uint64_t m = out_cols[c];
      uint8_t *dst = out + c * nz;
      if (!m) {
        std::memset(dst, 0, nz);
      } else {
        for (int z = 0; z < nz; ++z)
          dst[z] = static_cast<uint8_t>((m >> z) & 1ULL);
      }
    }
    return;
  }

  std::memset(out, 0, nxy * nz);
  for (int x = 0; x < nx; ++x) {
    for (int y = 0; y < ny; ++y) {
      const float *col = grid + (x * ny + y) * nz;
      for (int z = 0; z < nz; ++z) {
        if (!(col[z] > 0.7f)) continue;
        int zlo = std::max(0, z - rz), zhi = std::min(nz - 1, z + rz);
        for (int k = 0; k < n_offsets; ++k) {
          int tx = x + xy_offsets[k * 2 + 0];
          int ty = y + xy_offsets[k * 2 + 1];
          if (static_cast<unsigned>(tx) < static_cast<unsigned>(nx) &&
              static_cast<unsigned>(ty) < static_cast<unsigned>(ny)) {
            uint8_t *dst = out + (tx * ny + ty) * nz;
            for (int tz = zlo; tz <= zhi; ++tz)
              dst[tz] = 1;
          }
        }
      }
    }
  }
}

inline void occ_slice_2d(const float *grid, int nx, int ny, int nz, int z0, int z1, int rz, const int32_t *xy_offsets,
                         int n_offsets, uint8_t *out_cells) {
  const size_t nxy = static_cast<size_t>(nx) * ny;
  std::memset(out_cells, 0, nxy);
  if (z1 <= z0) return;
  const int z_inf_lo = std::max(0, z0 - rz);
  const int z_inf_hi = std::min(nz, z1 + rz);

  int max_r = 0;
  for (int k = 0; k < n_offsets; ++k) {
    max_r = std::max(max_r, std::abs(xy_offsets[k * 2 + 0]));
    max_r = std::max(max_r, std::abs(xy_offsets[k * 2 + 1]));
  }
  const int pnx = nx + 2 * max_r;
  const int pny = ny + 2 * max_r;
  thread_local std::vector<uint8_t> pad_occ;
  thread_local std::vector<uint8_t> inf2d;
  pad_occ.assign(static_cast<size_t>(pnx) * pny, 0);
  inf2d.assign(nxy, 0);

  bool any_occ = false;
  for (int x = 0; x < nx; ++x) {
    const int base = x * ny;
    uint8_t *pdst = &pad_occ[(x + max_r) * pny + max_r];
    for (int y = 0; y < ny; ++y) {
      const float *col = grid + (base + y) * nz;
      uint8_t is_free = 0, is_occ = 0, is_wide = 0;
      for (int z = z_inf_lo; z < z_inf_hi; ++z) {
        float v = col[z];
        if (v > 0.7f) {
          is_wide = 1;
          if (z >= z0 && z < z1) is_occ = 1;
        } else if (v < -0.45f && z >= z0 && z < z1) {
          is_free = 1;
        }
      }
      if (is_wide) {
        pdst[y] = 1;
        any_occ = true;
      }
      out_cells[base + y] = is_occ ? 3 : is_free;
    }
  }
  if (any_occ) {
    for (int k = 0; k < n_offsets; ++k) {
      const int ox = max_r - xy_offsets[k * 2 + 0];
      const int oy = max_r - xy_offsets[k * 2 + 1];
      for (int x = 0; x < nx; ++x) {
        const uint8_t *__restrict src = &pad_occ[(x + ox) * pny + oy];
        uint8_t *__restrict dst = &inf2d[x * ny];
        for (int y = 0; y < ny; ++y)
          dst[y] |= src[y];
      }
    }
    for (size_t i = 0; i < nxy; ++i) {
      if (inf2d[i] && out_cells[i] != 3) out_cells[i] = 2;
    }
  }
}

inline int occ_frontiers(const float *grid, const uint8_t *inflated, int nx, int ny, int nz, const double origin[3],
                         double res, const int lo[3], const int hi[3], const double cur[3], const double *visited,
                         int n_visited, double min_sep, int top_k, double *out_pts) {
  if (hi[0] < lo[0] || hi[1] < lo[1] || hi[2] < lo[2]) return 0;
  const int ox = std::max(0, lo[0] - 2);
  const int oy = std::max(0, lo[1] - 2);
  const int oz = std::max(0, lo[2] - 2);
  const int ex = std::min(nx, hi[0] + 3);
  const int ey = std::min(ny, hi[1] + 3);
  const int ez = std::min(nz, hi[2] + 3);
  const int rx = ex - ox, ry = ey - oy, rz = ez - oz;

  const int py = ry + 1, pz = rz + 1;
  thread_local std::vector<uint8_t> unk;
  thread_local std::vector<int32_t> psum;
  unk.resize(static_cast<size_t>(rx) * ry * rz);
  psum.assign(static_cast<size_t>(rx + 1) * py * pz, 0);

  for (int x = 0; x < rx; ++x) {
    for (int y = 0; y < ry; ++y) {
      const float *col = grid + ((ox + x) * ny + (oy + y)) * nz + oz;
      uint8_t *ucol = &unk[(x * ry + y) * rz];
      int32_t *p11 = &psum[((x + 1) * py + (y + 1)) * pz];
      int32_t *p01 = &psum[(x * py + (y + 1)) * pz];
      int32_t *p10 = &psum[((x + 1) * py + y) * pz];
      int32_t *p00 = &psum[(x * py + y) * pz];
      for (int z = 0; z < rz; ++z) {
        float v = col[z];
        uint8_t u = (v <= 0.7f && v >= -0.45f) ? 1 : 0;
        ucol[z] = u;
        p11[z + 1] = u + p01[z + 1] + p10[z + 1] + p11[z] - p00[z + 1] - p01[z] - p10[z] + p00[z];
      }
    }
  }

  auto box_sum = [&](int x0, int y0, int z0, int x1, int y1, int z1) -> int32_t {
    ++x1;
    ++y1;
    ++z1;
    auto P = [&](int x, int y, int z) -> int32_t { return psum[(x * py + y) * pz + z]; };
    return P(x1, y1, z1) - P(x0, y1, z1) - P(x1, y0, z1) - P(x1, y1, z0) + P(x0, y0, z1) + P(x0, y1, z0) +
           P(x1, y0, z0) - P(x0, y0, z0);
  };

  struct Cand {
    double score, x, y, z;
  };
  thread_local std::vector<Cand> cands;
  cands.clear();
  const double min_sep2 = min_sep * min_sep;

  for (int gx = lo[0]; gx <= hi[0]; ++gx) {
    int lx = gx - ox;
    for (int gy = lo[1]; gy <= hi[1]; ++gy) {
      int ly = gy - oy;
      const float *gcol = grid + (gx * ny + gy) * nz;
      const uint8_t *icol = inflated + (gx * ny + gy) * nz;
      for (int gz = lo[2]; gz <= hi[2]; ++gz) {
        if (!(gcol[gz] < -0.45f) || icol[gz]) continue;
        int lz = gz - oz;
        bool has_unk_nbr =
            (lx > 0 && unk[((lx - 1) * ry + ly) * rz + lz]) || (lx + 1 < rx && unk[((lx + 1) * ry + ly) * rz + lz]) ||
            (ly > 0 && unk[(lx * ry + (ly - 1)) * rz + lz]) || (ly + 1 < ry && unk[(lx * ry + (ly + 1)) * rz + lz]) ||
            (lz > 0 && unk[(lx * ry + ly) * rz + (lz - 1)]) || (lz + 1 < rz && unk[(lx * ry + ly) * rz + (lz + 1)]);
        if (!has_unk_nbr) continue;

        double wx = origin[0] + (gx + 0.5) * res;
        double wy = origin[1] + (gy + 0.5) * res;
        double wz = origin[2] + (gz + 0.5) * res;
        double dx = wx - cur[0], dy = wy - cur[1], dz = wz - cur[2];
        double dist2 = dx * dx + dy * dy + dz * dz;
        if (dist2 < 1.44) continue;

        int gain = box_sum(std::max(0, lx - 2), std::max(0, ly - 2), std::max(0, lz - 2), std::min(rx - 1, lx + 2),
                           std::min(ry - 1, ly + 2), std::min(rz - 1, lz + 2));
        if (gain < 6) continue;

        bool too_close = false;
        for (int v = 0; v < n_visited; ++v) {
          double vx = wx - visited[v * 2 + 0], vy = wy - visited[v * 2 + 1];
          if (vx * vx + vy * vy < min_sep2) {
            too_close = true;
            break;
          }
        }
        if (too_close) continue;

        cands.push_back({static_cast<double>(gain) / (std::sqrt(dist2) + 2.5), wx, wy, wz});
      }
    }
  }

  std::sort(cands.begin(), cands.end(), [](const Cand &a, const Cand &b) { return a.score > b.score; });

  int out_n = 0;
  for (const auto &c : cands) {
    bool ok = true;
    for (int i = 0; i < out_n; ++i) {
      double dx = c.x - out_pts[i * 3 + 0], dy = c.y - out_pts[i * 3 + 1];
      if (dx * dx + dy * dy < min_sep2) {
        ok = false;
        break;
      }
    }
    if (ok) {
      out_pts[out_n * 3 + 0] = c.x;
      out_pts[out_n * 3 + 1] = c.y;
      out_pts[out_n * 3 + 2] = c.z;
      if (++out_n >= top_k) break;
    }
  }
  return out_n;
}

inline void map_clear2d(const float *grid, int nx, int ny, int nz, int z0, int z1, double res, double *out_clear) {
  const size_t nxy = static_cast<size_t>(nx) * ny;
  constexpr float kInf = 1e15f;
  thread_local std::vector<float> tmp, tmp_t, fbuf, dbuf, zbuf;
  thread_local std::vector<int> vbuf;

  const int max_dim = std::max(nx, ny);
  tmp.resize(nxy);
  tmp_t.resize(nxy);
  fbuf.resize(max_dim);
  dbuf.resize(max_dim);
  vbuf.resize(max_dim);
  zbuf.resize(max_dim + 1);

  bool any_occ = false;
  for (int x = 0; x < nx; ++x) {
    const int base = x * ny;
    for (int y = 0; y < ny; ++y) {
      const float *col = grid + (base + y) * nz;
      bool occ = false;
      for (int z = z0; z < z1; ++z) {
        if (col[z] > 0.7f) {
          occ = true;
          break;
        }
      }
      if (occ) {
        any_occ = true;
        fbuf[y] = 0.0f;
      } else
        fbuf[y] = kInf;
    }
    dt_1d_f(fbuf.data(), &tmp[base], ny, vbuf.data(), zbuf.data());
  }

  if (!any_occ) {
    for (size_t i = 0; i < nxy; ++i)
      out_clear[i] = 99.0;
    return;
  }

  for (int x = 0; x < nx; ++x)
    for (int y = 0; y < ny; ++y)
      tmp_t[y * nx + x] = tmp[x * ny + y];

  const double half_res = 0.5 * res;
  for (int y = 0; y < ny; ++y) {
    dt_1d_f(&tmp_t[y * nx], dbuf.data(), nx, vbuf.data(), zbuf.data());
    for (int x = 0; x < nx; ++x) {
      out_clear[x * ny + y] = std::sqrt(static_cast<double>(dbuf[x])) * res - half_res;
    }
  }
}

inline int planner_line_is_clear(const float *grid, const uint8_t *inflated, int nx, int ny, int nz,
                                 const double origin[3], double res, const double a[3], const double b[3],
                                 int allow_unknown) {
  return line_is_clear_impl(grid, inflated, nx, ny, nz, origin, res, a, b, allow_unknown) ? 1 : 0;
}

inline int planner_shortcut(const float *grid, const uint8_t *inflated, int nx, int ny, int nz, const double origin[3],
                            double res, const double *waypoints, int n_wp, int allow_unknown, double *out_pts,
                            int max_out) {
  if (n_wp <= 0) return 0;
  if (n_wp <= 2) {
    int c = std::min(n_wp, max_out);
    std::memcpy(out_pts, waypoints, static_cast<size_t>(c) * 3 * sizeof(double));
    return c;
  }
  auto clear = [&](const double a[3], const double b[3]) {
    return line_is_clear_impl(grid, inflated, nx, ny, nz, origin, res, a, b, allow_unknown);
  };

  thread_local std::vector<std::array<double, 3>> out;
  out.clear();
  out.reserve(static_cast<size_t>(n_wp));
  out.push_back({waypoints[0], waypoints[1], waypoints[2]});

  int i = 0;
  while (i < n_wp - 1) {
    int j = n_wp - 1;
    while (j > i + 1) {
      if (clear(&waypoints[i * 3], &waypoints[j * 3])) break;
      --j;
    }
    if (j == i + 1 && !clear(&waypoints[i * 3], &waypoints[j * 3])) {
      const double *a = &waypoints[i * 3];
      const double *b = &waypoints[j * 3];
      const double mids[6][3] = {
          {b[0], a[1], a[2]}, {a[0], b[1], a[2]}, {a[0], a[1], b[2]},
          {b[0], b[1], a[2]}, {b[0], a[1], b[2]}, {a[0], b[1], b[2]},
      };
      for (int m = 0; m < 6; ++m) {
        if (clear(a, mids[m]) && clear(mids[m], b)) {
          out.push_back({mids[m][0], mids[m][1], mids[m][2]});
          break;
        }
      }
    }
    out.push_back({waypoints[j * 3 + 0], waypoints[j * 3 + 1], waypoints[j * 3 + 2]});
    i = j;
  }

  if (out.size() >= 3) {
    for (int iter = 0; iter < 10; ++iter) {
      bool moved = false;
      for (size_t k = 1; k + 1 < out.size(); ++k) {
        double cand[3] = {
            0.5 * out[k][0] + 0.25 * (out[k - 1][0] + out[k + 1][0]),
            0.5 * out[k][1] + 0.25 * (out[k - 1][1] + out[k + 1][1]),
            0.5 * out[k][2] + 0.25 * (out[k - 1][2] + out[k + 1][2]),
        };
        if (clear(out[k - 1].data(), cand) && clear(cand, out[k + 1].data())) {
          double dx = cand[0] - out[k][0], dy = cand[1] - out[k][1], dz = cand[2] - out[k][2];
          if (dx * dx + dy * dy + dz * dz > 0.0004) moved = true;
          out[k] = {cand[0], cand[1], cand[2]};
        }
      }
      if (!moved) break;
    }
    thread_local std::vector<std::array<double, 3>> cleaned;
    cleaned.clear();
    cleaned.reserve(out.size());
    cleaned.push_back(out[0]);
    size_t idx = 0;
    while (idx + 1 < out.size()) {
      size_t j = out.size() - 1;
      while (j > idx + 1 && !clear(out[idx].data(), out[j].data()))
        --j;
      cleaned.push_back(out[j]);
      idx = j;
    }
    out.swap(cleaned);
  }

  int c = std::min(static_cast<int>(out.size()), max_out);
  for (int k = 0; k < c; ++k) {
    out_pts[k * 3 + 0] = out[k][0];
    out_pts[k * 3 + 1] = out[k][1];
    out_pts[k * 3 + 2] = out[k][2];
  }
  return c;
}

inline int planner_astar(const float *grid, const uint8_t *inflated, int nx, int ny, int nz, const double origin[3],
                         double res, const double start[3], const double goal[3], double z_lo, double z_hi,
                         int allow_unknown, double unknown_penalty, int max_expansions, double *out_pts, int max_out) {
  const double inv_res = 1.0 / res;
  const int z_min = std::max(1, static_cast<int>(std::floor((z_lo - origin[2]) * inv_res)));
  const int z_max =
      std::min(nz - 2, std::max(z_min, static_cast<int>(std::floor((z_hi - 1e-6 - origin[2]) * inv_res))));

  auto nearest_safe = [&](const double p[3], int allow_unk, int &ox, int &oy, int &oz) -> bool {
    int x0 = static_cast<int>(std::floor((p[0] - origin[0]) * inv_res));
    int y0 = static_cast<int>(std::floor((p[1] - origin[1]) * inv_res));
    int z0 = std::clamp(static_cast<int>(std::floor((p[2] - origin[2]) * inv_res)), z_min, z_max);
    for (int r = 0; r <= 6; ++r) {
      int best_d2 = 1 << 30;
      bool found = false;
      int rz_lim = std::min(r, 2);
      for (int dx = -r; dx <= r; ++dx) {
        int x = x0 + dx;
        if (x < 0 || x >= nx) continue;
        for (int dy = -r; dy <= r; ++dy) {
          int y = y0 + dy;
          if (y < 0 || y >= ny) continue;
          int base = (x * ny + y) * nz;
          for (int dz = -rz_lim; dz <= rz_lim; ++dz) {
            int z = z0 + dz;
            if (z < z_min || z > z_max) continue;
            int idx = base + z;
            if (inflated[idx]) continue;
            if (!allow_unk && !(grid[idx] < -0.45f)) continue;
            int d2 = dx * dx + dy * dy + dz * dz;
            if (d2 < best_d2) {
              best_d2 = d2;
              ox = x;
              oy = y;
              oz = z;
              found = true;
            }
          }
        }
      }
      if (found) return true;
    }
    return false;
  };

  int sx = 0, sy = 0, sz = 0, gx = 0, gy = 0, gz = 0;
  if (!nearest_safe(start, 1, sx, sy, sz)) return 0;
  if (!nearest_safe(goal, allow_unknown, gx, gy, gz)) return 0;

  if (sx == gx && sy == gy && sz == gz) {
    if (max_out < 2) return 0;
    out_pts[0] = start[0];
    out_pts[1] = start[1];
    out_pts[2] = start[2];
    out_pts[3] = origin[0] + (gx + 0.5) * res;
    out_pts[4] = origin[1] + (gy + 0.5) * res;
    out_pts[5] = origin[2] + (gz + 0.5) * res;
    return 2;
  }

  static constexpr int8_t kDirs[18][3] = {
      {-1, -1, 0}, {-1, 0, -1}, {-1, 0, 0}, {-1, 0, 1}, {-1, 1, 0}, {0, -1, -1}, {0, -1, 0}, {0, -1, 1}, {0, 0, -1},
      {0, 0, 1},   {0, 1, -1},  {0, 1, 0},  {0, 1, 1},  {1, -1, 0}, {1, 0, -1},  {1, 0, 0},  {1, 0, 1},  {1, 1, 0},
  };
  static constexpr float kSqrt2 = 1.4142135623730951f;
  static constexpr float kStep[18] = {
      kSqrt2, kSqrt2, 1.0f, kSqrt2, kSqrt2, kSqrt2, 1.0f, kSqrt2, 1.0f,
      1.0f,   kSqrt2, 1.0f, kSqrt2, kSqrt2, kSqrt2, 1.0f, kSqrt2, kSqrt2,
  };

  const size_t total = static_cast<size_t>(nx) * ny * nz;
  tl_astar.prepare(total);
  const uint16_t gen = tl_astar.gen;
  float *g_score = tl_astar.g_score.data();
  int32_t *came_from = tl_astar.came_from.data();
  uint16_t *stamp = tl_astar.stamp.data();

  const int32_t s_idx = (sx * ny + sy) * nz + sz;
  const int32_t g_idx = (gx * ny + gy) * nz + gz;
  stamp[s_idx] = gen;
  g_score[s_idx] = 0.0f;
  came_from[s_idx] = -1;
  float h0 = std::sqrt(static_cast<float>((sx - gx) * (sx - gx) + (sy - gy) * (sy - gy) + (sz - gz) * (sz - gz)));
  tl_astar.heap_push(h0, 0.0f, s_idx);

  const float unk_pen = static_cast<float>(unknown_penalty);
  const int yz_stride = ny * nz;
  int expanded = 0;

  while (!tl_astar.heap.empty() && expanded < max_expansions) {
    auto item = tl_astar.heap_pop();
    int32_t cur = item.idx;
    if (item.g > g_score[cur]) continue;
    if (cur == g_idx) {
      thread_local std::vector<int32_t> cells;
      cells.clear();
      for (int32_t c = cur; c != -1; c = came_from[c])
        cells.push_back(c);
      std::reverse(cells.begin(), cells.end());
      thread_local std::vector<double> raw;
      raw.resize((cells.size() + 1) * 3);
      raw[0] = start[0];
      raw[1] = start[1];
      raw[2] = start[2];
      for (size_t k = 0; k < cells.size(); ++k) {
        int32_t c = cells[k];
        int cz = c % nz;
        int tmp = c / nz;
        int cy = tmp % ny;
        int cx = tmp / ny;
        raw[(k + 1) * 3 + 0] = origin[0] + (cx + 0.5) * res;
        raw[(k + 1) * 3 + 1] = origin[1] + (cy + 0.5) * res;
        raw[(k + 1) * 3 + 2] = origin[2] + (cz + 0.5) * res;
      }
      return planner_shortcut(grid, inflated, nx, ny, nz, origin, res, raw.data(), static_cast<int>(cells.size() + 1),
                              allow_unknown, out_pts, max_out);
    }
    ++expanded;
    int cz = cur % nz;
    int tmp = cur / nz;
    int cy = tmp % ny;
    int cx = tmp / ny;
    float g_cur = item.g;

    for (int d = 0; d < 18; ++d) {
      int dx = kDirs[d][0], dy = kDirs[d][1], dz = kDirs[d][2];
      int x = cx + dx, y = cy + dy, z = cz + dz;
      if (static_cast<unsigned>(x) >= static_cast<unsigned>(nx) ||
          static_cast<unsigned>(y) >= static_cast<unsigned>(ny) || z < z_min || z > z_max)
        continue;
      int32_t nxt = x * yz_stride + y * nz + z;
      if (inflated[nxt]) continue;
      if (dx != 0 && dy != 0 && inflated[x * yz_stride + cy * nz + cz] && inflated[cx * yz_stride + y * nz + cz])
        continue;
      if (dx != 0 && dz != 0 && inflated[x * yz_stride + cy * nz + cz] && inflated[cx * yz_stride + cy * nz + z])
        continue;
      if (dy != 0 && dz != 0 && inflated[cx * yz_stride + y * nz + cz] && inflated[cx * yz_stride + cy * nz + z])
        continue;
      bool is_free = grid[nxt] < -0.45f;
      if (!allow_unknown && !is_free) continue;
      float cost = kStep[d] * (is_free ? 1.0f : unk_pen) + (dz != 0 ? 0.25f : 0.0f);
      float ng = g_cur + cost;
      if (stamp[nxt] != gen || ng < g_score[nxt]) {
        stamp[nxt] = gen;
        g_score[nxt] = ng;
        came_from[nxt] = cur;
        float h = std::sqrt(static_cast<float>((x - gx) * (x - gx) + (y - gy) * (y - gy) + (z - gz) * (z - gz)));
        tl_astar.heap_push(ng + 1.35f * h, ng, nxt);
      }
    }
  }
  return 0;
}

inline int lio_voxel_downsample(const double *pts, int n_pts, double min_range, double max_range, double voxel_size,
                                const double R_prior[9], double pz, int max_scan_pts, double *out_pts) {
  if (n_pts <= 0) return 0;
  const double min_r2 = min_range * min_range;
  const double max_r2 = max_range * max_range;
  const double inv_v = 1.0 / voxel_size;

  struct Slot {
    int64_t key;
    uint32_t gen;
  };
  thread_local std::vector<Slot> table(16384, {0, 0});
  thread_local uint32_t cur_gen = 1;
  if (++cur_gen == 0) {
    for (auto &s : table)
      s.gen = 0;
    cur_gen = 1;
  }
  const uint32_t mask = static_cast<uint32_t>(table.size() - 1);

  thread_local std::vector<double> kept;
  kept.clear();
  kept.reserve(6000);

  for (int i = 0; i < n_pts; ++i) {
    double x = pts[i * 3 + 0], y = pts[i * 3 + 1], z = pts[i * 3 + 2];
    double r2 = x * x + y * y + z * z;
    if (!(r2 >= min_r2 && r2 <= max_r2)) continue;
    int64_t gx = static_cast<int64_t>(std::floor(x * inv_v)) + (1LL << 20);
    int64_t gy = static_cast<int64_t>(std::floor(y * inv_v)) + (1LL << 20);
    int64_t gz = static_cast<int64_t>(std::floor(z * inv_v)) + (1LL << 20);
    int64_t key = (gx << 42) | ((gy & 0x1FFFFFLL) << 21) | (gz & 0x1FFFFFLL);
    uint64_t h = static_cast<uint64_t>(key) * 0x9E3779B97F4A7C15ULL;
    uint32_t slot = static_cast<uint32_t>(h >> 50) & mask;
    bool dup = false;
    while (table[slot].gen == cur_gen) {
      if (table[slot].key == key) {
        dup = true;
        break;
      }
      slot = (slot + 1) & mask;
    }
    if (!dup) {
      table[slot].key = key;
      table[slot].gen = cur_gen;
      kept.push_back(x);
      kept.push_back(y);
      kept.push_back(z);
      if (kept.size() / 3 > 10000) break;
    }
  }

  int count = static_cast<int>(kept.size() / 3);
  if (count <= max_scan_pts || max_scan_pts <= 0) {
    std::memcpy(out_pts, kept.data(), kept.size() * sizeof(double));
    return count;
  }

  thread_local std::vector<int> above, ground;
  above.clear();
  ground.clear();
  for (int i = 0; i < count; ++i) {
    double x = kept[i * 3 + 0], y = kept[i * 3 + 1], z = kept[i * 3 + 2];
    double za = R_prior[6] * x + R_prior[7] * y + R_prior[8] * z + pz;
    if (za > 0.3)
      above.push_back(i);
    else
      ground.push_back(i);
  }
  int out_n = 0;
  const int n_above = static_cast<int>(above.size());
  const int a_take = std::min(n_above, 600);
  for (int k = 0; k < a_take; ++k) {
    int idx = above[(static_cast<int64_t>(k) * n_above) / a_take];
    out_pts[out_n * 3 + 0] = kept[idx * 3 + 0];
    out_pts[out_n * 3 + 1] = kept[idx * 3 + 1];
    out_pts[out_n * 3 + 2] = kept[idx * 3 + 2];
    ++out_n;
  }
  const int n_ground = static_cast<int>(ground.size());
  const int g_take = std::min(n_ground, std::max(150, max_scan_pts - out_n));
  for (int k = 0; k < g_take; ++k) {
    int idx = ground[(static_cast<int64_t>(k) * n_ground) / g_take];
    out_pts[out_n * 3 + 0] = kept[idx * 3 + 0];
    out_pts[out_n * 3 + 1] = kept[idx * 3 + 1];
    out_pts[out_n * 3 + 2] = kept[idx * 3 + 2];
    ++out_n;
  }
  return out_n;
}

inline void lio_icp_solve(const LioTree &tree, const double *scan, int n_scan, double p_io[3], double R_io[9],
                          double max_corr, double huber_delta, int max_iters, int *out_inliers, double *out_rmse,
                          double *out_min_eig, double *out_xy_min_eig) {
  int inliers = 0;
  double rmse = 0.0, min_eig = 0.0, xy_min_eig = 0.0;

  for (int it = 0; it < max_iters; ++it) {
    const double lim = (it < 3) ? max_corr : 0.55;
    const double lim2 = lim * lim;

    double H[6][6] = {};
    double g[6] = {};
    double sq_err_sum = 0.0;
    inliers = 0;

    double w_sum = 0.0, w_cn2 = 0.0;
    double cw_sum[3] = {0, 0, 0};
    double cwc[3][3] = {};

    const double px = p_io[0], py = p_io[1], pz = p_io[2];
    const double r00 = R_io[0], r01 = R_io[1], r02 = R_io[2];
    const double r10 = R_io[3], r11 = R_io[4], r12 = R_io[5];
    const double r20 = R_io[6], r21 = R_io[7], r22 = R_io[8];

    for (int i = 0; i < n_scan; ++i) {
      double sx = scan[i * 3 + 0], sy = scan[i * 3 + 1], sz = scan[i * 3 + 2];
      double cx = r00 * sx + r01 * sy + r02 * sz;
      double cy = r10 * sx + r11 * sy + r12 * sz;
      double cz = r20 * sx + r21 * sy + r22 * sz;
      double wx = cx + px, wy = cy + py, wz = cz + pz;

      double d2 = 0.0;
      int idx = tree.query_1nn(wx, wy, wz, lim2, d2);
      if (idx < 0) continue;
      ++inliers;

      const double *mp = &tree.pts[idx * 3];
      double dx = wx - mp[0], dy = wy - mp[1], dz = wz - mp[2];
      double diff2 = dx * dx + dy * dy + dz * dz;
      sq_err_sum += diff2;

      if (tree.planar[idx]) {
        const double *nm = &tree.normals[idx * 3];
        double nx = nm[0], ny = nm[1], nz = nm[2];
        double res_p = nx * dx + ny * dy + nz * dz;
        double w = std::min(1.0, huber_delta / (std::abs(res_p) + 1e-6));
        double J[6] = {
            cy * nz - cz * ny, cz * nx - cx * nz, cx * ny - cy * nx, nx, ny, nz,
        };
        double wr = w * res_p;
        for (int a = 0; a < 6; ++a) {
          double wja = w * J[a];
          g[a] += wr * J[a];
          for (int b = a; b < 6; ++b)
            H[a][b] += wja * J[b];
        }
      } else {
        double norm = std::sqrt(diff2);
        double w = 0.35 * std::min(1.0, huber_delta / (norm + 1e-6));
        w_sum += w;
        w_cn2 += w * (cx * cx + cy * cy + cz * cz);
        double wcx = w * cx, wcy = w * cy, wcz = w * cz;
        cw_sum[0] += wcx;
        cw_sum[1] += wcy;
        cw_sum[2] += wcz;
        cwc[0][0] += wcx * cx;
        cwc[0][1] += wcx * cy;
        cwc[0][2] += wcx * cz;
        cwc[1][1] += wcy * cy;
        cwc[1][2] += wcy * cz;
        cwc[2][2] += wcz * cz;
        g[0] += w * (cy * dz - cz * dy);
        g[1] += w * (cz * dx - cx * dz);
        g[2] += w * (cx * dy - cy * dx);
        g[3] += w * dx;
        g[4] += w * dy;
        g[5] += w * dz;
      }
    }

    if (inliers < 25) break;

    for (int a = 0; a < 6; ++a)
      for (int b = 0; b < a; ++b)
        H[a][b] = H[b][a];

    H[0][0] += w_cn2 - cwc[0][0];
    H[0][1] -= cwc[0][1];
    H[0][2] -= cwc[0][2];
    H[1][0] -= cwc[0][1];
    H[1][1] += w_cn2 - cwc[1][1];
    H[1][2] -= cwc[1][2];
    H[2][0] -= cwc[0][2];
    H[2][1] -= cwc[1][2];
    H[2][2] += w_cn2 - cwc[2][2];

    H[0][4] -= cw_sum[2];
    H[0][5] += cw_sum[1];
    H[1][3] += cw_sum[2];
    H[1][5] -= cw_sum[0];
    H[2][3] -= cw_sum[1];
    H[2][4] += cw_sum[0];

    H[4][0] -= cw_sum[2];
    H[5][0] += cw_sum[1];
    H[3][1] += cw_sum[2];
    H[5][1] -= cw_sum[0];
    H[3][2] -= cw_sum[1];
    H[4][2] += cw_sum[0];

    H[3][3] += w_sum;
    H[4][4] += w_sum;
    H[5][5] += w_sum;

    double ht[6] = {H[3][3], H[3][4], H[3][5], H[4][4], H[4][5], H[5][5]};
    double evals3[3], evecs3[9];
    sym_eigh_3x3(ht, evals3, evecs3);
    min_eig = evals3[0];
    double tr2 = H[3][3] + H[4][4];
    double diff2 = H[3][3] - H[4][4];
    xy_min_eig = 0.5 * (tr2 - std::sqrt(diff2 * diff2 + 4.0 * H[3][4] * H[3][4]));

    double z_reg = (H[5][5] > 15.0) ? 1.0 : 40.0;
    const double diag_reg[6] = {0.8, 0.8, 0.35, 0.2, 0.2, z_reg};
    for (int a = 0; a < 6; ++a)
      H[a][a] += diag_reg[a];

    double neg_g[6] = {-g[0], -g[1], -g[2], -g[3], -g[4], -g[5]};
    double dx_sol[6];
    if (!solve_6x6(H, neg_g, dx_sol)) break;
    dx_sol[5] = std::clamp(dx_sol[5], -0.4, 0.4);

    double dR[9], R_new[9];
    rodrigues_mat(dx_sol, dR);
    mat3_mul(dR, R_io, R_new);
    std::memcpy(R_io, R_new, sizeof(R_new));
    p_io[0] += dx_sol[3];
    p_io[1] += dx_sol[4];
    p_io[2] += dx_sol[5];

    rmse = std::sqrt(sq_err_sum / static_cast<double>(inliers));
    double r_step = std::sqrt(dx_sol[0] * dx_sol[0] + dx_sol[1] * dx_sol[1] + dx_sol[2] * dx_sol[2]);
    double t_step = std::sqrt(dx_sol[3] * dx_sol[3] + dx_sol[4] * dx_sol[4] + dx_sol[5] * dx_sol[5]);
    if (r_step < 1e-4 && t_step < 1e-3) break;
  }

  *out_inliers = inliers;
  *out_rmse = rmse;
  *out_min_eig = min_eig;
  *out_xy_min_eig = xy_min_eig;
}

inline int traj_speed_profile(const double *s_grid, const double *v_lim, const double *kappa, int n_grid, double v0,
                              double a0, double a_acc, double a_brake, double jerk, double dt, double ds_nom,
                              double *out_s, double *out_v, double *out_a, int max_steps) {
  if (n_grid <= 0) return 0;
  const double s_end = s_grid[n_grid - 1];
  if (s_end < 1e-4) {
    out_s[0] = 0.0;
    out_v[0] = 0.0;
    out_a[0] = 0.0;
    return 1;
  }
  const double ab = 0.75 * a_brake;
  thread_local std::vector<double> env;
  env.assign(v_lim, v_lim + n_grid);
  env[n_grid - 1] = 0.0;
  for (int k = n_grid - 2; k >= 0; --k) {
    double ds = s_grid[k + 1] - s_grid[k];
    double lim_prev = std::sqrt(env[k + 1] * env[k + 1] + 2.0 * ab * ds);
    if (lim_prev < env[k]) env[k] = lim_prev;
  }

  const double j = 0.8 * jerk;
  const double kv = j / a_brake;
  const double kp = 2.2;
  const int last_idx = n_grid - 1;
  const bool uniform = (n_grid >= 2 && std::abs((s_grid[1] - s_grid[0]) - ds_nom) < 1e-6 &&
                        (n_grid <= 2 || std::abs((s_grid[n_grid - 2] - s_grid[0]) - (n_grid - 2) * ds_nom) < 1e-4));
  const double inv_ds = 1.0 / ds_nom;

  auto lookup = [&](const double *arr, double x) -> double {
    if (x <= 0.0) return arr[0];
    if (x >= s_end) return arr[last_idx];
    int i;
    if (uniform) {
      i = static_cast<int>(x * inv_ds);
      if (i >= last_idx) i = last_idx - 1;
    } else {
      i = static_cast<int>(std::upper_bound(s_grid, s_grid + n_grid, x) - s_grid) - 1;
      if (i < 0) i = 0;
      if (i >= last_idx) i = last_idx - 1;
    }
    double ds_i = s_grid[i + 1] - s_grid[i];
    double u = (ds_i > 1e-12) ? ((x - s_grid[i]) / ds_i) : 0.0;
    return arr[i] + u * (arr[i + 1] - arr[i]);
  };

  double s = 0.0, v = std::max(0.0, v0), a = a0;
  int count = 0;
  out_s[count] = s;
  out_v[count] = v;
  out_a[count] = a;
  ++count;

  const int limit_steps = std::min(max_steps - 1, static_cast<int>(600.0 / dt));
  for (int step = 0; step < limit_steps; ++step) {
    double rem = s_end - s;
    if (rem <= 1.2e-2 && v <= 2.5e-2) break;
    double look = v * (std::max(a, 0.0) + a_brake) / j;
    double vt =
        std::min({lookup(env.data(), s), lookup(env.data(), s + look), std::max(0.0, sqrt_controller(rem, kp, ab))});
    double e = vt - v;
    double a_t = sqrt_controller(e, kv, j);
    double turn = kappa ? (2.0 * lookup(kappa, s) * v) : 0.0;
    double a_up = (turn > 1e-6) ? std::min(a_acc, 0.3 * jerk / turn) : a_acc;
    double a_down = (turn > 1e-6) ? std::max(ab, std::min(a_brake, 0.3 * jerk / turn)) : a_brake;
    a_t = std::clamp(a_t, -a_down, a_up);
    if (std::abs(a_t) * dt > std::abs(e) && e != 0.0) a_t = e / dt;
    a += std::clamp(a_t - a, -j * dt, j * dt);
    double v_new = v + a * dt;
    if (v_new < 0.0) {
      v_new = 0.0;
      a = 0.0;
    }
    s = std::min(s_end, s + 0.5 * (v + v_new) * dt);
    v = v_new;
    out_s[count] = s;
    out_v[count] = v;
    out_a[count] = a;
    ++count;
  }
  out_s[count - 1] = s_end;
  out_v[count - 1] = 0.0;
  out_a[count - 1] = 0.0;
  return count;
}

inline int traj_yaw_profile(const double *heading, int n_heading, double yaw0, double rate0, double yaw_rate,
                            double yaw_acc, double dt, int hold_after, double *out_y, double *out_w, int max_steps) {
  const double ky = yaw_acc / std::max(yaw_rate, 1e-6);
  const double tol_a = 0.3 * kPi / 180.0;
  const double tol_w = 0.5 * kPi / 180.0;
  double yaw = yaw0, w = rate0;
  double target = heading[0];
  int k = 0;
  int max_k = std::min(max_steps - 1, n_heading + static_cast<int>(30.0 / dt));
  while (k < max_k) {
    if (k < n_heading) {
      if (k < hold_after) target = heading[k];
    } else if (std::abs(wrap_angle(target - yaw)) < tol_a && std::abs(w) < tol_w) {
      break;
    }
    out_y[k] = yaw;
    out_w[k] = w;
    double e = wrap_angle(target - yaw);
    double w_t = std::clamp(sqrt_controller(e, ky, yaw_acc), -yaw_rate, yaw_rate);
    w += std::clamp(w_t - w, -yaw_acc * dt, yaw_acc * dt);
    yaw = wrap_angle(yaw + w * dt);
    ++k;
  }
  out_y[k] = (std::abs(wrap_angle(target - yaw)) < tol_a) ? target : yaw;
  out_w[k] = 0.0;
  return k + 1;
}

inline int traj_spline_points(const double *ctrl, int n_ctrl, double ds, double *out_pts, int max_pts) {
  if (n_ctrl <= 0 || max_pts <= 0) return 0;
  const int nC = n_ctrl + 4;
  auto getC = [&](int idx) -> const double * {
    if (idx < 2) return &ctrl[0];
    if (idx >= n_ctrl + 2) return &ctrl[(n_ctrl - 1) * 3];
    return &ctrl[(idx - 2) * 3];
  };

  int out_n = 0;
  for (int i = 0; i < nC - 3; ++i) {
    const double *c0 = getC(i);
    const double *c1 = getC(i + 1);
    const double *c2 = getC(i + 2);
    const double *c3 = getC(i + 3);
    auto seg_dist = [](const double *a, const double *b) {
      double dx = b[0] - a[0], dy = b[1] - a[1], dz = b[2] - a[2];
      return std::sqrt(dx * dx + dy * dy + dz * dz);
    };
    double span = std::max({seg_dist(c0, c1), seg_dist(c1, c2), seg_dist(c2, c3)});
    if (span < 1e-9) continue;
    int n = std::min(400, std::max(4, static_cast<int>(std::ceil(1.5 * span / ds))));
    constexpr double inv6 = 1.0 / 6.0;
    double a3[3], a2[3], a1[3], a0[3];
    for (int k = 0; k < 3; ++k) {
      a3[k] = (-c0[k] + 3.0 * c1[k] - 3.0 * c2[k] + c3[k]) * inv6;
      a2[k] = (3.0 * c0[k] - 6.0 * c1[k] + 3.0 * c2[k]) * inv6;
      a1[k] = (-3.0 * c0[k] + 3.0 * c2[k]) * inv6;
      a0[k] = (c0[k] + 4.0 * c1[k] + c2[k]) * inv6;
    }
    const double inv_n = 1.0 / static_cast<double>(n);
    for (int j = 0; j < n && out_n < max_pts - 1; ++j) {
      double u = j * inv_n;
      out_pts[out_n * 3 + 0] = ((a3[0] * u + a2[0]) * u + a1[0]) * u + a0[0];
      out_pts[out_n * 3 + 1] = ((a3[1] * u + a2[1]) * u + a1[1]) * u + a0[1];
      out_pts[out_n * 3 + 2] = ((a3[2] * u + a2[2]) * u + a1[2]) * u + a0[2];
      ++out_n;
    }
  }
  const double *last = &ctrl[(n_ctrl - 1) * 3];
  out_pts[out_n * 3 + 0] = last[0];
  out_pts[out_n * 3 + 1] = last[1];
  out_pts[out_n * 3 + 2] = last[2];
  return out_n + 1;
}

inline int traj_first_collision(const float *grid, const uint8_t *inflated, int nx, int ny, int nz,
                                const double origin[3], double res, const double *pts, int n_pts, int allow_unknown) {
  if (n_pts <= 0) return -1;
  const double inv_res = 1.0 / res;
  auto is_bad = [&](int i) -> bool {
    int ix = static_cast<int>(std::floor((pts[i * 3 + 0] - origin[0]) * inv_res));
    int iy = static_cast<int>(std::floor((pts[i * 3 + 1] - origin[1]) * inv_res));
    int iz = static_cast<int>(std::floor((pts[i * 3 + 2] - origin[2]) * inv_res));
    if (static_cast<unsigned>(ix) >= static_cast<unsigned>(nx) ||
        static_cast<unsigned>(iy) >= static_cast<unsigned>(ny) ||
        static_cast<unsigned>(iz) >= static_cast<unsigned>(nz))
      return true;
    int idx = (ix * ny + iy) * nz + iz;
    if (inflated[idx]) return true;
    if (!allow_unknown && !(grid[idx] < -0.45f)) return true;
    return false;
  };
  int start = 0;
  if (is_bad(0)) {
    while (start < n_pts && is_bad(start))
      ++start;
    if (start >= n_pts) return 0;
  }
  for (int i = start; i < n_pts; ++i) {
    if (is_bad(i)) return i;
  }
  return -1;
}

}  // namespace ironlark::kernels
