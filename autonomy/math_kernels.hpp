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
// ============================================================================
// O(1) Spatial-Hash 3D Index for LIO (0.65 m CSR cells, center-first shrink)
// ============================================================================

struct LioTree {
  static constexpr double kCellSize = 0.65;
  static constexpr double kInvCell = 1.0 / kCellSize;

  struct Bucket {
    int64_t key;
    uint32_t gen;
    int32_t start;
    int32_t count;
  };

  std::vector<double> pts;
  std::vector<double> normals;
  std::vector<uint8_t> planar;
  std::vector<double> cell_pts;
  std::vector<int32_t> cell_orig;
  std::vector<Bucket> table;
  std::vector<int32_t> pt_slot;
  std::vector<int32_t> active_slots;
  uint32_t hash_mask = 8191;
  uint32_t hash_shift = 51;
  uint32_t gen = 1;
  int n = 0;

  LioTree() : table(8192, {0, 0, 0, 0}) {}

  static inline int64_t cell_key(int cx, int cy, int cz) {
    return (static_cast<int64_t>(cx + (1 << 20)) << 42) |
           ((static_cast<int64_t>(cy + (1 << 20)) & 0x1FFFFFLL) << 21) |
           (static_cast<int64_t>(cz + (1 << 20)) & 0x1FFFFFLL);
  }

  inline uint32_t hash_key(int64_t key) const {
    return static_cast<uint32_t>((static_cast<uint64_t>(key) * 0x9E3779B97F4A7C15ULL) >> hash_shift) & hash_mask;
  }

  int32_t find_bucket(int64_t key) const;
  void build_index(const double *in_pts, int count);
  void build(const double *in_pts, int count);
  void build_incremental(const double *in_pts, int count, const double *cached_normals, const uint8_t *cached_planar,
                         const uint8_t *valid_mask);
  int query_1nn(double qx, double qy, double qz, double max_d2, double &best_d2) const;
  void query_knn(double qx, double qy, double qz, int k, int *out_idx) const;
  void compute_normals(const uint8_t *valid_mask = nullptr);
};

// ============================================================================
// Public Kernels (compiled once in autonomy/math_kernels.cpp at -O3)
// ============================================================================

void occ_update(float *grid, int nx, int ny, int nz, const double origin[3], double res,
                const double sensor_pos[3], const double *pts, int n_pts, double max_ray, int stride);
void occ_update_body(float *grid, int nx, int ny, int nz, const double origin[3], double res,
                     const double sensor_pos[3], const double R[9], const double p_nav[3], const double *pts_body,
                     int n_pts, int pt_stride, double max_ray, int ray_stride);
void occ_inflate(const float *grid, uint8_t *out, int nx, int ny, int nz, int rz, const int32_t *xy_offsets,
                 int n_offsets);
void occ_slice_2d(const float *grid, int nx, int ny, int nz, int z0, int z1, int rz, const int32_t *xy_offsets,
                  int n_offsets, uint8_t *out);
int occ_frontiers(const float *grid, const uint8_t *inflated, int nx, int ny, int nz, const double origin[3],
                  double res, const int lo[3], const int hi[3], const double cur_pos[3], const double *visited_xy,
                  int n_visited, double min_sep, int top_k, double *out_pts);
void map_clear2d(const float *grid, int nx, int ny, int nz, int z0, int z1, double res, double *out_clear);
int planner_line_is_clear(const float *grid, const uint8_t *inflated, int nx, int ny, int nz, const double origin[3],
                          double res, const double a[3], const double b[3], int allow_unknown);
int planner_shortcut(const float *grid, const uint8_t *inflated, int nx, int ny, int nz, const double origin[3],
                     double res, const double *waypoints, int n_wp, int allow_unknown, double *out_pts, int max_out);
int planner_astar(const float *grid, const uint8_t *inflated, int nx, int ny, int nz, const double origin[3],
                  double res, const double start[3], const double goal[3], double z_lo, double z_hi,
                  int allow_unknown, double unknown_penalty, int max_expansions, double *out_pts, int max_out);
int lio_voxel_downsample(const double *pts, int n_pts, double min_range, double max_range, double voxel_size,
                         const double R_prior[9], double pz, int max_scan_pts, double *out_pts);
void lio_icp_solve(const LioTree &tree, const double *scan, int n_scan, double p_io[3], double R_io[9],
                   double max_corr, double huber_delta, int max_iters, int *out_inliers, double *out_rmse,
                   double *out_min_eig, double *out_xy_min_eig);
int traj_speed_profile(const double *s_grid, const double *v_lim, const double *kappa, int n_grid, double v0,
                       double a0, double a_acc, double a_brake, double jerk, double dt, double ds_nom,
                       double *out_s, double *out_v, double *out_a, int max_steps);
int traj_yaw_profile(const double *heading, int n_heading, double yaw0, double rate0, double yaw_rate,
                     double yaw_acc, double dt, int hold_after, double *out_y, double *out_w, int max_steps);
int traj_spline_points(const double *ctrl, int n_ctrl, double ds, double *out_pts, int max_pts);
int traj_first_collision(const float *grid, const uint8_t *inflated, int nx, int ny, int nz,
                         const double origin[3], double res, const double *pts, int n_pts, int allow_unknown);

}  // namespace ironlark::kernels
