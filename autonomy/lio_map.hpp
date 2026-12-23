#pragma once
// Pure C++20 LidarInertialOdometry, 3D OccupancyMap, 3D A* planner wrappers, and NativePerception.
// Zero Python, zero ctypes, zero NumPy, zero allocations on hot paths.

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "math_kernels.hpp"
#include "mavlink_pilot.hpp"
#include "shm_sub.hpp"

namespace ironlark::nav {

using kernels::Mat3;
using kernels::Quat;
using kernels::Vec3;

constexpr double LIDAR_CAPTURE_LEAD_S = 0.0;
constexpr double VISION_LAG_ALLOWANCE_S = 0.015;

struct Bounds3D {
  double x0, x1;
  double y0, y1;
  double z0, z1;
};

// ============================================================================
// 1. LidarInertialOdometry (6-DoF rolling-submap hybrid ICP)
// ============================================================================

class LidarInertialOdometry {
public:
  Vec3 p;
  Mat3 R;
  Vec3 v{0.0, 0.0, 0.0};

  double scan_voxel = 0.45;
  double map_voxel = 0.50;
  double min_range = 0.45;
  double max_range = 38.0;
  double submap_radius = 34.0;
  int max_scan_pts = 900;

  bool has_last_scan_t = false;
  double last_scan_t = 0.0;
  int scan_count = 0;
  bool healthy = true;
  double last_rmse = 0.0;
  int last_inliers = 0;
  double last_min_eig = 0.0;

  explicit LidarInertialOdometry(Vec3 initial_pos = {0.0, 0.0, 0.09})
      : p(initial_pos), R(kernels::mat3_eye()), last_kf_p_(initial_pos), last_kf_R_(kernels::mat3_eye()) {
    scan_buf_.resize(10004 * 3);
  }

  bool on_lidar(double stamp_s, const double *pts_body, int n_pts, const Mat3 &R_prior) {
    if (n_pts < 20) {
      healthy = false;
      return false;
    }
    int n_scan = kernels::lio_voxel_downsample(pts_body, n_pts, min_range, max_range, scan_voxel, R_prior.data(), p[2],
                                               max_scan_pts, scan_buf_.data());
    if (n_scan < 15) {
      healthy = false;
      return false;
    }

    if (scan_count == 0) {
      R = R_prior;
      insert_submap_body(scan_buf_.data(), n_scan, R, p);
      last_scan_t = stamp_s;
      has_last_scan_t = true;
      scan_count = 1;
      healthy = true;
      return true;
    }

    double raw_dt = stamp_s - last_scan_t;
    double dt = std::clamp(raw_dt, 1e-3, 0.5);
    last_scan_t = stamp_s;

    Vec3 p_pred = kernels::v3_add(p, kernels::v3_scale(v, dt));
    Vec3 p_est = p_pred;
    Mat3 R_est = R_prior;

    rebuild_tree_if_dirty();

    double max_corr = (raw_dt > 0.25) ? 1.8 : 1.2;
    int inliers = 0;
    double rmse = 0.0, min_eig = 0.0, xy_min_eig = 0.0;
    kernels::lio_icp_solve(tree_, scan_buf_.data(), n_scan, p_est.data(), R_est.data(), max_corr, 0.25, 8, &inliers,
                           &rmse, &min_eig, &xy_min_eig);

    double step_err = kernels::v3_dist(p_est, p_pred);
    double dz_err = std::abs(p_est[2] - p_pred[2]);
    double inlier_ratio = static_cast<double>(inliers) / static_cast<double>(std::max(1, n_scan));
    bool ok = (raw_dt <= 0.85 && inliers >= 25 && inlier_ratio >= 0.30 && rmse <= 0.65 && step_err <= 1.6 &&
               dz_err <= std::max(0.6, 4.5 * dt) && min_eig >= 1.0 && xy_min_eig >= 2.5);

    last_inliers = inliers;
    last_rmse = rmse;
    last_min_eig = min_eig;
    healthy = ok;

    if (ok) {
      Vec3 v_meas = kernels::v3_scale(kernels::v3_sub(p_est, p), 1.0 / dt);
      v_meas[2] = std::clamp(v_meas[2], -1.8, 1.8);
      for (int k = 0; k < 3; ++k)
        v[k] = 0.45 * v[k] + 0.55 * v_meas[k];
      p = p_est;
      R = R_est;

      double moved = kernels::v3_dist(p, last_kf_p_);
      double tr = R[0] * last_kf_R_[0] + R[3] * last_kf_R_[3] + R[6] * last_kf_R_[6] + R[1] * last_kf_R_[1] +
                  R[4] * last_kf_R_[4] + R[7] * last_kf_R_[7] + R[2] * last_kf_R_[2] + R[5] * last_kf_R_[5] +
                  R[8] * last_kf_R_[8];
      double rot_cos = std::clamp((tr - 1.0) * 0.5, -1.0, 1.0);
      double turned_deg = std::acos(rot_cos) * (180.0 / kernels::kPi);
      if (moved > 0.65 || turned_deg > 8.0 || (scan_count < 20 && scan_count % 5 == 0)) {
        insert_submap_body(scan_buf_.data(), n_scan, R, p);
        last_kf_p_ = p;
        last_kf_R_ = R;
      }
    } else {
      p = p_pred;
      R = R_prior;
      for (int k = 0; k < 3; ++k)
        v[k] *= 0.8;
    }

    ++scan_count;
    return healthy;
  }

  size_t submap_size() const { return submap_.size; }

private:
  struct SubmapCell {
    int64_t key;
    double sx, sy, sz;
    double nx, ny, nz;
    int count;
    uint8_t occupied;
    uint8_t planar;
    uint8_t norm_valid;
  };

  struct SubmapTable {
    std::vector<SubmapCell> slots;
    size_t size = 0;

    explicit SubmapTable(size_t cap = 8192) : slots(cap) {
      for (auto &s : slots) s.occupied = 0;
    }

    static inline uint32_t hash_k(int64_t key, uint32_t mask) {
      return static_cast<uint32_t>((static_cast<uint64_t>(key) * 0x9E3779B97F4A7C15ULL) >> 48) & mask;
    }

    void rehash(size_t new_cap) {
      std::vector<SubmapCell> next(new_cap);
      for (auto &s : next) s.occupied = 0;
      const uint32_t mask = static_cast<uint32_t>(new_cap - 1);
      for (const auto &c : slots) {
        if (!c.occupied) continue;
        uint32_t i = hash_k(c.key, mask);
        while (next[i].occupied) i = (i + 1) & mask;
        next[i] = c;
      }
      slots.swap(next);
    }

    SubmapCell *find(int64_t key) {
      const uint32_t mask = static_cast<uint32_t>(slots.size() - 1);
      uint32_t i = hash_k(key, mask);
      while (slots[i].occupied) {
        if (slots[i].key == key) return &slots[i];
        i = (i + 1) & mask;
      }
      return nullptr;
    }

    SubmapCell *insert_or_find(int64_t key, bool &inserted) {
      if ((size + 1) * 10 >= slots.size() * 7) rehash(slots.size() * 2);
      const uint32_t mask = static_cast<uint32_t>(slots.size() - 1);
      uint32_t i = hash_k(key, mask);
      while (slots[i].occupied) {
        if (slots[i].key == key) {
          inserted = false;
          return &slots[i];
        }
        i = (i + 1) & mask;
      }
      inserted = true;
      ++size;
      slots[i].key = key;
      slots[i].occupied = 1;
      return &slots[i];
    }
  };

  static int64_t pack_key(int64_t gx, int64_t gy, int64_t gz) {
    return ((gx + (1LL << 20)) << 42) | (((gy + (1LL << 20)) & 0x1FFFFFLL) << 21) | ((gz + (1LL << 20)) & 0x1FFFFFLL);
  }

  void insert_submap_body(const double *scan_body, int n_scan, const Mat3 &R_cur, const Vec3 &p_cur) {
    const double inv_v = 1.0 / map_voxel;
    changed_cells_.clear();
    for (int i = 0; i < n_scan; ++i) {
      double bx = scan_body[i * 3 + 0], by = scan_body[i * 3 + 1], bz = scan_body[i * 3 + 2];
      double wx = R_cur[0] * bx + R_cur[1] * by + R_cur[2] * bz + p_cur[0];
      double wy = R_cur[3] * bx + R_cur[4] * by + R_cur[5] * bz + p_cur[1];
      double wz = R_cur[6] * bx + R_cur[7] * by + R_cur[8] * bz + p_cur[2];
      int64_t gx = static_cast<int64_t>(std::floor(wx * inv_v));
      int64_t gy = static_cast<int64_t>(std::floor(wy * inv_v));
      int64_t gz = static_cast<int64_t>(std::floor(wz * inv_v));
      int64_t key = pack_key(gx, gy, gz);
      bool inserted = false;
      SubmapCell *cell = submap_.insert_or_find(key, inserted);
      if (inserted) {
        cell->sx = wx;
        cell->sy = wy;
        cell->sz = wz;
        cell->nx = cell->ny = cell->nz = 0.0;
        cell->count = 1;
        cell->planar = 0;
        cell->norm_valid = 0;
        changed_cells_.push_back({gx, gy, gz});
      } else if (cell->count < 16) {
        cell->sx += wx;
        cell->sy += wy;
        cell->sz += wz;
        cell->count += 1;
        cell->norm_valid = 0;
        changed_cells_.push_back({gx, gy, gz});
      }
    }

    // Prune distant cells cleanly via compact rebuild when over budget.
    if (submap_.size > 2800) {
      const double r2_lim = submap_radius * submap_radius;
      std::vector<SubmapCell> kept;
      kept.reserve(submap_.size);
      for (const auto &c : submap_.slots) {
        if (!c.occupied) continue;
        double inv_c = 1.0 / static_cast<double>(c.count);
        double dx = c.sx * inv_c - p[0], dy = c.sy * inv_c - p[1], dz = c.sz * inv_c - p[2];
        if (dx * dx + dy * dy + dz * dz <= r2_lim) kept.push_back(c);
      }
      for (auto &s : submap_.slots) s.occupied = 0;
      submap_.size = 0;
      const uint32_t mask = static_cast<uint32_t>(submap_.slots.size() - 1);
      for (const auto &c : kept) {
        uint32_t i = SubmapTable::hash_k(c.key, mask);
        while (submap_.slots[i].occupied) i = (i + 1) & mask;
        submap_.slots[i] = c;
        ++submap_.size;
      }
    }

    // Invalidate cached normals for modified cells and their +/-2 voxel neighborhood (~1.0 m).
    for (const auto &c : changed_cells_) {
      for (int64_t dx = -2; dx <= 2; ++dx)
        for (int64_t dy = -2; dy <= 2; ++dy)
          for (int64_t dz = -2; dz <= 2; ++dz) {
            if (SubmapCell *nb = submap_.find(pack_key(c[0] + dx, c[1] + dy, c[2] + dz))) nb->norm_valid = 0;
          }
    }

    map_pts_.clear();
    map_slots_.clear();
    map_normals_.clear();
    map_planar_.clear();
    map_valid_.clear();
    const size_t sz = submap_.size;
    map_pts_.reserve(sz * 3);
    map_slots_.reserve(sz);
    map_normals_.reserve(sz * 3);
    map_planar_.reserve(sz);
    map_valid_.reserve(sz);
    for (uint32_t si = 0; si < submap_.slots.size(); ++si) {
      const auto &c = submap_.slots[si];
      if (!c.occupied) continue;
      double inv_c = 1.0 / static_cast<double>(c.count);
      map_pts_.push_back(c.sx * inv_c);
      map_pts_.push_back(c.sy * inv_c);
      map_pts_.push_back(c.sz * inv_c);
      map_slots_.push_back(si);
      map_normals_.push_back(c.nx);
      map_normals_.push_back(c.ny);
      map_normals_.push_back(c.nz);
      map_planar_.push_back(c.planar);
      map_valid_.push_back(c.norm_valid);
    }
    map_dirty_ = true;
  }

  void rebuild_tree_if_dirty() {
    if (!map_dirty_) return;
    const int n = static_cast<int>(map_pts_.size() / 3);
    tree_.build_incremental(map_pts_.data(), n, map_normals_.data(), map_planar_.data(), map_valid_.data());
    // Write back freshly computed normals directly by slot index (O(1), zero hash probes).
    for (int i = 0; i < n; ++i) {
      if (!map_valid_[i]) {
        auto &cell = submap_.slots[map_slots_[i]];
        cell.nx = tree_.normals[static_cast<size_t>(i) * 3 + 0];
        cell.ny = tree_.normals[static_cast<size_t>(i) * 3 + 1];
        cell.nz = tree_.normals[static_cast<size_t>(i) * 3 + 2];
        cell.planar = tree_.planar[i];
        cell.norm_valid = 1;
      }
    }
    map_dirty_ = false;
  }

  SubmapTable submap_;
  std::vector<std::array<int64_t, 3>> changed_cells_;
  std::vector<double> map_pts_;
  std::vector<uint32_t> map_slots_;
  std::vector<double> map_normals_;
  std::vector<uint8_t> map_planar_;
  std::vector<uint8_t> map_valid_;
  std::vector<double> scan_buf_;
  kernels::LioTree tree_;
  bool map_dirty_ = true;
  Vec3 last_kf_p_;
  Mat3 last_kf_R_;
};

// ============================================================================
// 2. OccupancyMap (3D float32 log-odds voxel grid + inflation + frontiers + 2D slice)
// ============================================================================

class OccupancyMap {
public:
  Vec3 origin{-42.0, -42.0, 0.0};
  double resolution = 0.5;
  int nx = 168, ny = 168, nz = 14;
  std::vector<float> grid;
  mutable std::vector<uint8_t> inflated;
  mutable bool inflate_dirty = true;
  int r_xy = 3;
  int r_z = 2;
  std::vector<int32_t> xy_offsets;  // pairs (ox, oy)

  OccupancyMap(Vec3 org = {-42.0, -42.0, 0.0}, Vec3 size = {84.0, 84.0, 7.0}, double res = 0.5,
               double inflate_xy = 1.05, double inflate_z = 0.75)
      : origin(org),
        resolution(res),
        nx(static_cast<int>(std::llround(size[0] / res))),
        ny(static_cast<int>(std::llround(size[1] / res))),
        nz(static_cast<int>(std::llround(size[2] / res))),
        grid(static_cast<size_t>(nx) * ny * nz, 0.0f),
        inflated(static_cast<size_t>(nx) * ny * nz, 0) {
    r_xy = std::max(1, static_cast<int>(std::ceil(inflate_xy / resolution)));
    r_z = std::max(0, static_cast<int>(std::ceil(inflate_z / resolution)));
    build_xy_offsets(r_xy);
  }

  OccupancyMap copy() const { return *this; }

  void copy_into(OccupancyMap &dst) const {
    dst.nx = nx;
    dst.ny = ny;
    dst.nz = nz;
    dst.origin = origin;
    dst.resolution = resolution;
    dst.r_xy = r_xy;
    dst.r_z = r_z;
    dst.xy_offsets = xy_offsets;
    dst.grid = grid;
    dst.inflated = inflated;
    dst.inflate_dirty = inflate_dirty;
  }

  void relaxed_into(OccupancyMap &dst) const {
    copy_into(dst);
    int nr = std::max(1, r_xy - 1);
    if (dst.r_xy != nr || dst.xy_offsets.empty()) {
      dst.r_xy = nr;
      dst.build_xy_offsets(dst.r_xy);
    }
    dst.inflate_dirty = true;
  }

  OccupancyMap relaxed_copy() const {
    OccupancyMap snap;
    relaxed_into(snap);
    return snap;
  }

  void world_to_idx(const Vec3 &pt, int &ix, int &iy, int &iz) const {
    const double inv = 1.0 / resolution;
    ix = static_cast<int>(std::floor((pt[0] - origin[0]) * inv));
    iy = static_cast<int>(std::floor((pt[1] - origin[1]) * inv));
    iz = static_cast<int>(std::floor((pt[2] - origin[2]) * inv));
  }

  Vec3 idx_to_world(int ix, int iy, int iz) const {
    return {origin[0] + (ix + 0.5) * resolution, origin[1] + (iy + 0.5) * resolution,
            origin[2] + (iz + 0.5) * resolution};
  }

  bool in_bounds(int ix, int iy, int iz) const {
    return static_cast<unsigned>(ix) < static_cast<unsigned>(nx) &&
           static_cast<unsigned>(iy) < static_cast<unsigned>(ny) &&
           static_cast<unsigned>(iz) < static_cast<unsigned>(nz);
  }

  int flat_idx(int ix, int iy, int iz) const { return (ix * ny + iy) * nz + iz; }

  void update(const Vec3 &sensor_pos, const double *world_pts, int n_pts, double max_ray = 26.0, int stride = 4) {
    if (n_pts <= 0) return;
    kernels::occ_update(grid.data(), nx, ny, nz, origin.data(), resolution, sensor_pos.data(), world_pts, n_pts,
                        max_ray, stride);
    inflate_dirty = true;
  }

  void update_body(const Vec3 &sensor_pos, const Mat3 &R, const Vec3 &p_nav, const double *pts_body, int n_pts,
                   int pt_stride = 3, double max_ray = 26.0, int ray_stride = 4) {
    if (n_pts <= 0) return;
    kernels::occ_update_body(grid.data(), nx, ny, nz, origin.data(), resolution, sensor_pos.data(), R.data(),
                             p_nav.data(), pts_body, n_pts, pt_stride, max_ray, ray_stride);
    inflate_dirty = true;
  }

  const std::vector<uint8_t> &inflated_obstacles() const {
    if (inflate_dirty) {
      if (inflated.size() != grid.size()) inflated.resize(grid.size());
      kernels::occ_inflate(grid.data(), inflated.data(), nx, ny, nz, r_z, xy_offsets.data(),
                           static_cast<int>(xy_offsets.size() / 2));
      inflate_dirty = false;
    }
    return inflated;
  }

  bool is_safe(const Vec3 &pt) const {
    int ix, iy, iz;
    world_to_idx(pt, ix, iy, iz);
    if (!in_bounds(ix, iy, iz)) return false;
    return inflated_obstacles()[flat_idx(ix, iy, iz)] == 0;
  }

  bool is_free_idx(int ix, int iy, int iz) const { return grid[flat_idx(ix, iy, iz)] < -0.45f; }

  std::vector<Vec3> frontiers(const Bounds3D &bounds, const Vec3 &current_pos, const std::vector<Vec3> &visited = {},
                              double min_sep = 2.5, int top_k = 12) const {
    int lo[3], hi[3];
    world_to_idx({bounds.x0, bounds.y0, bounds.z0}, lo[0], lo[1], lo[2]);
    world_to_idx({bounds.x1, bounds.y1, bounds.z1}, hi[0], hi[1], hi[2]);
    lo[0] = std::max(0, lo[0]);
    lo[1] = std::max(0, lo[1]);
    lo[2] = std::max(0, lo[2]);
    hi[0] = std::min(nx - 1, hi[0]);
    hi[1] = std::min(ny - 1, hi[1]);
    hi[2] = std::min(nz - 1, hi[2]);
    if (hi[0] < lo[0] || hi[1] < lo[1] || hi[2] < lo[2]) return {};

    const auto &inf = inflated_obstacles();
    thread_local std::vector<double> vis_xy;
    vis_xy.clear();
    if (!visited.empty()) {
      vis_xy.reserve(visited.size() * 2);
      for (const auto &v : visited) {
        vis_xy.push_back(v[0]);
        vis_xy.push_back(v[1]);
      }
    }
    double stack_buf[64 * 3];
    thread_local std::vector<double> heap_buf;
    double *out_buf = stack_buf;
    if (top_k > 64) {
      heap_buf.resize(static_cast<size_t>(top_k) * 3);
      out_buf = heap_buf.data();
    }
    int n = kernels::occ_frontiers(grid.data(), inf.data(), nx, ny, nz, origin.data(), resolution, lo, hi,
                                   current_pos.data(), vis_xy.empty() ? nullptr : vis_xy.data(),
                                   static_cast<int>(visited.size()), min_sep, top_k, out_buf);
    std::vector<Vec3> out;
    out.reserve(static_cast<size_t>(n));
    for (int i = 0; i < n; ++i) {
      out.push_back({out_buf[i * 3 + 0], out_buf[i * 3 + 1], out_buf[i * 3 + 2]});
    }
    return out;
  }

  double free_volume_m3(const Bounds3D &bounds) const {
    int lo[3], hi[3];
    world_to_idx({bounds.x0, bounds.y0, bounds.z0}, lo[0], lo[1], lo[2]);
    world_to_idx({bounds.x1, bounds.y1, bounds.z1}, hi[0], hi[1], hi[2]);
    lo[0] = std::max(0, lo[0]);
    lo[1] = std::max(0, lo[1]);
    lo[2] = std::max(0, lo[2]);
    hi[0] = std::min(nx - 1, hi[0]);
    hi[1] = std::min(ny - 1, hi[1]);
    hi[2] = std::min(nz - 1, hi[2]);
    if (hi[0] < lo[0] || hi[1] < lo[1] || hi[2] < lo[2]) return 0.0;
    size_t count = 0;
    for (int x = lo[0]; x <= hi[0]; ++x)
      for (int y = lo[1]; y <= hi[1]; ++y) {
        const float *col = grid.data() + (x * ny + y) * nz;
        for (int z = lo[2]; z <= hi[2]; ++z)
          if (col[z] < -0.45f) ++count;
      }
    return static_cast<double>(count) * (resolution * resolution * resolution);
  }

  void slice_2d(double z_lo, double z_hi, std::vector<uint8_t> &out_cells) const {
    int z0 = std::max(0, static_cast<int>((z_lo - origin[2]) / resolution));
    int z1 = std::min(nz, static_cast<int>((z_hi - origin[2]) / resolution) + 1);
    out_cells.resize(static_cast<size_t>(nx) * ny);
    kernels::occ_slice_2d(grid.data(), nx, ny, nz, z0, z1, r_z, xy_offsets.data(),
                          static_cast<int>(xy_offsets.size() / 2), out_cells.data());
  }

private:
  void build_xy_offsets(int r) {
    xy_offsets.clear();
    double r2 = (static_cast<double>(r) + 0.25) * (static_cast<double>(r) + 0.25);
    for (int dx = -r; dx <= r; ++dx)
      for (int dy = -r; dy <= r; ++dy)
        if (dx * dx + dy * dy <= r2) {
          xy_offsets.push_back(dx);
          xy_offsets.push_back(dy);
        }
  }
};

// ============================================================================
// 3. Planner wrappers
// ============================================================================

inline bool line_is_clear(const OccupancyMap &occ, const Vec3 &a, const Vec3 &b, bool allow_unknown = true) {
  const auto &inf = occ.inflated_obstacles();
  return kernels::planner_line_is_clear(occ.grid.data(), inf.data(), occ.nx, occ.ny, occ.nz, occ.origin.data(),
                                        occ.resolution, a.data(), b.data(), allow_unknown ? 1 : 0) != 0;
}

inline std::vector<Vec3> shortcut_path(const OccupancyMap &occ, const std::vector<Vec3> &wps,
                                       bool allow_unknown = true) {
  if (wps.size() <= 2) return wps;
  const auto &inf = occ.inflated_obstacles();
  thread_local std::vector<double> in_flat, out_flat;
  in_flat.resize(wps.size() * 3);
  for (size_t i = 0; i < wps.size(); ++i) {
    in_flat[i * 3 + 0] = wps[i][0];
    in_flat[i * 3 + 1] = wps[i][1];
    in_flat[i * 3 + 2] = wps[i][2];
  }
  int max_out = static_cast<int>(wps.size()) * 2 + 4;
  out_flat.resize(static_cast<size_t>(max_out) * 3);
  int n = kernels::planner_shortcut(occ.grid.data(), inf.data(), occ.nx, occ.ny, occ.nz, occ.origin.data(),
                                    occ.resolution, in_flat.data(), static_cast<int>(wps.size()), allow_unknown ? 1 : 0,
                                    out_flat.data(), max_out);
  std::vector<Vec3> out(static_cast<size_t>(n));
  for (int i = 0; i < n; ++i)
    out[i] = {out_flat[i * 3 + 0], out_flat[i * 3 + 1], out_flat[i * 3 + 2]};
  return out;
}

inline std::vector<Vec3> plan_path(const OccupancyMap &occ, const Vec3 &start, const Vec3 &goal,
                                   std::pair<double, double> z_bounds = {1.2, 3.6}, bool allow_unknown = true,
                                   double unknown_penalty = 1.35, int max_expansions = 7500) {
  const auto &inf = occ.inflated_obstacles();
  constexpr int kMaxOut = 2048;
  thread_local std::vector<double> out_flat(kMaxOut * 3);
  int n = kernels::planner_astar(occ.grid.data(), inf.data(), occ.nx, occ.ny, occ.nz, occ.origin.data(), occ.resolution,
                                 start.data(), goal.data(), z_bounds.first, z_bounds.second, allow_unknown ? 1 : 0,
                                 unknown_penalty, max_expansions, out_flat.data(), kMaxOut);
  if (n <= 0) return {};
  std::vector<Vec3> out(static_cast<size_t>(n));
  for (int i = 0; i < n; ++i)
    out[i] = {out_flat[i * 3 + 0], out_flat[i * 3 + 1], out_flat[i * 3 + 2]};
  return out;
}

// ============================================================================
// 4. NativePerception (onboard SHM -> LIO + Vision + OccupancyMap + Camera)
// ============================================================================

struct LioLogEntry {
  double time;
  Vec3 position;
  double yaw_deg;
  bool healthy;
  int inliers;
  double rmse;
};

struct PerceptionSnapshot {
  Vec3 p{0, 0, 0};
  Mat3 R = kernels::mat3_eye();
  Vec3 v{0, 0, 0};
  bool healthy = true;
  int scans = 0;
  int last_inliers = 0;
  double stamp = 0.0;
};

struct PerceptionTiming {
  double sync_wait_max_s = 0.0;
  int unsynced_scans = 0;
  std::vector<double> queue_lag_s;
  std::vector<double> send_lag_s;
};

struct CameraFrame {
  uint64_t seq = 0;
  int width = 0;
  int height = 0;
  int64_t recv_ms = 0;
  std::vector<uint8_t> bgra;
};

class NativePerception {
public:
  NativePerception(mav::MavlinkPilot &pilot, const std::string &shm_name, bool capture_camera)
      : pilot_(pilot),
        capture_camera_(capture_camera),
        lio_({0.0, 0.0, pilot.pad_z()}),
        shm_(shm_name, capture_camera) {
    latest_.p = lio_.p;
    latest_.R = lio_.R;
    latest_.v = lio_.v;
    latest_.healthy = true;
    latest_.scans = 0;
    worker_ = std::thread(&NativePerception::lidar_loop, this);
  }

  ~NativePerception() { shutdown(); }

  void set_scan_callback(std::function<void()> cb) {
    std::lock_guard<std::mutex> lk(cb_mu_);
    on_scan_cb_ = std::move(cb);
  }

  void shutdown() {
    if (stop_.exchange(true)) return;
    shm_.stop();
    if (worker_.joinable()) worker_.join();
  }

  PerceptionSnapshot snapshot() const {
    std::lock_guard<std::mutex> lk(latest_mu_);
    return latest_;
  }

  Vec3 nav_pos() const {
    PerceptionSnapshot snap = snapshot();
    double last_imu = shm_.last_imu_stamp();
    double dt = (snap.healthy && snap.stamp > 0.0) ? std::clamp(last_imu - snap.stamp, 0.0, 0.25) : 0.0;
    Vec3 off = pilot_.frame_offset();
    return {snap.p[0] + snap.v[0] * dt + off[0], snap.p[1] + snap.v[1] * dt + off[1],
            snap.p[2] + snap.v[2] * dt + off[2]};
  }

  OccupancyMap map_snapshot() const {
    std::lock_guard<std::mutex> lk(map_mu_);
    return occ_map_.copy();
  }

  void map_snapshot_into(OccupancyMap &dst) const {
    std::lock_guard<std::mutex> lk(map_mu_);
    occ_map_.copy_into(dst);
  }

  double map_free_volume_m3(const Bounds3D &bounds) const {
    std::lock_guard<std::mutex> lk(map_mu_);
    return occ_map_.free_volume_m3(bounds);
  }

  void map_slice_2d(double z_lo, double z_hi, int &nx_out, int &ny_out, Vec3 &origin_out, double &res_out,
                    std::vector<uint8_t> &cells_out) const {
    std::lock_guard<std::mutex> lk(map_mu_);
    nx_out = occ_map_.nx;
    ny_out = occ_map_.ny;
    origin_out = occ_map_.origin;
    res_out = occ_map_.resolution;
    occ_map_.slice_2d(z_lo, z_hi, cells_out);
  }

  std::vector<std::array<double, 2>> trail_snapshot() const {
    std::lock_guard<std::mutex> lk(lio_mu_);
    return trail_;
  }

  std::vector<LioLogEntry> lio_log_snapshot(int &scan_count_out) const {
    std::lock_guard<std::mutex> lk(lio_mu_);
    scan_count_out = lio_.scan_count;
    return lio_log_;
  }

  PerceptionTiming timing_snapshot() const {
    std::lock_guard<std::mutex> lk(timing_mu_);
    return timing_;
  }

  bool gcs_camera_frame(uint64_t after_seq, int timeout_ms, CameraFrame &out) {
    if (!capture_camera_) return false;
    return shm_.wait_camera(after_seq, timeout_ms, out.seq, out.width, out.height, out.recv_ms, out.bgra);
  }

private:
  void lidar_loop() {
    std::vector<double> pts_body;
    pts_body.reserve(16384 * 3);
    uint64_t last_seq = 0;

    while (!stop_.load(std::memory_order_acquire)) {
      uint64_t seq = 0;
      double stamp = 0.0, recv_lag = 0.0;
      int n = shm_.wait_lidar(last_seq, 50, seq, stamp, recv_lag, pts_body);
      if (n < 0) break;
      if (n == 0) continue;
      last_seq = seq;

      Vec3 p{}, p_send{};
      Mat3 R{}, R_send{};
      bool healthy = false;
      double sensor_now = 0.0;
      double lead = 0.0;

      {
        std::lock_guard<std::mutex> lk(lio_mu_);
        Mat3 R_prior = lio_.R;
        double t0 = lio_.has_last_scan_t ? lio_.last_scan_t : stamp;
        double last_imu = 0.0, wait_s = 0.0;
        bool synced = shm_.wait_imu_and_propagate(t0, stamp, true, R_prior.data(), &last_imu, &wait_s);
        {
          std::lock_guard<std::mutex> tlk(timing_mu_);
          timing_.sync_wait_max_s = std::max(timing_.sync_wait_max_s, wait_s);
          if (!synced && lio_.scan_count > 0) {
            timing_.unsynced_scans += 1;
            continue;
          }
        }
        healthy = lio_.on_lidar(stamp, pts_body.data(), n, R_prior);
        p = lio_.p;
        R = lio_.R;
        Vec3 v = lio_.v;
        shm_.set_velocity(v[0], v[1], v[2]);

        Quat quat = kernels::matrix_to_quaternion(R);
        sensor_now = shm_.last_imu_stamp();
        lead = std::max(0.0, sensor_now - stamp - VISION_LAG_ALLOWANCE_S);
        if (lead > 0.0) {
          p_send = kernels::v3_add(p, kernels::v3_scale(v, lead));
          R_send = R;
          shm_.propagate_rotation(stamp, stamp + lead, R_send.data());
        } else {
          p_send = p;
          R_send = R;
        }

        {
          std::lock_guard<std::mutex> llk(latest_mu_);
          latest_.p = p;
          latest_.R = R;
          latest_.v = v;
          latest_.healthy = healthy;
          latest_.scans = lio_.scan_count;
          latest_.last_inliers = lio_.last_inliers;
          latest_.stamp = stamp;
        }

        double yaw_deg = kernels::quaternion_to_euler(quat)[2] * (180.0 / kernels::kPi);
        lio_log_.push_back({stamp, p, yaw_deg, healthy, lio_.last_inliers, lio_.last_rmse});
        if (trail_.empty() || std::hypot(p[0] - trail_.back()[0], p[1] - trail_.back()[1]) >= 0.4) {
          trail_.push_back({std::round(p[0] * 100.0) / 100.0, std::round(p[1] * 100.0) / 100.0});
          if (trail_.size() > 400) {
            trail_.erase(trail_.begin(), trail_.begin() + static_cast<ptrdiff_t>(trail_.size() - 400));
          }
        }

        if (!healthy && pilot_.ekf_source() == 1 && pilot_.gps_fix() >= 3) {
          std::optional<Vec3> ekf_cap;
          if (auto clk = pilot_.median_clock_offset()) {
            ekf_cap = pilot_.ekf_position_at(stamp - LIDAR_CAPTURE_LEAD_S + *clk);
          }
          if (!ekf_cap) ekf_cap = pilot_.ekf_local_webots();
          if (ekf_cap) {
            Vec3 off = pilot_.frame_offset();
            lio_.p = kernels::v3_sub(*ekf_cap, off);
            if (auto ev = pilot_.ekf_vel_webots()) lio_.v = *ev;
          }
        }
      }

      if (healthy) {
        double send_lag = std::max(0.0, sensor_now - stamp);
        {
          std::lock_guard<std::mutex> tlk(timing_mu_);
          if (timing_.queue_lag_s.size() < 20000) {
            timing_.queue_lag_s.push_back(std::round(recv_lag * 10000.0) / 10000.0);
            timing_.send_lag_s.push_back(std::round(send_lag * 10000.0) / 10000.0);
          }
        }
        double since_vis = (last_vision_stamp_ > 0.0) ? (sensor_now - last_vision_stamp_) : 9.0;
        double max_lag = (since_vis < 0.6) ? 0.22 : 0.35;
        if (send_lag <= max_lag) {
          pilot_.note_sensor_time(sensor_now);
          pilot_.send_vision_estimate(stamp + lead, p_send, kernels::matrix_to_quaternion(R_send),
                                      stamp + lead - LIDAR_CAPTURE_LEAD_S);
          last_vision_stamp_ = sensor_now;
        }
        Vec3 off = pilot_.frame_offset();
        Vec3 p_nav = kernels::v3_add(p, off);
        if (pilot_.ekf_source() == 1 && pilot_.gps_fix() >= 3) {
          if (auto clk = pilot_.median_clock_offset()) {
            if (auto ekf_cap = pilot_.ekf_position_at(stamp - LIDAR_CAPTURE_LEAD_S + *clk)) {
              p_nav = *ekf_cap;
            }
          }
        }
        double t_off[3], q_off[4];
        shm_.get_lidar_tf(t_off, q_off);
        Vec3 sensor_pos = {p_nav[0] + t_off[0], p_nav[1] + t_off[1], p_nav[2] + t_off[2]};
        {
          std::lock_guard<std::mutex> mlk(map_mu_);
          occ_map_.update_body(sensor_pos, R, p_nav, pts_body.data(), n, 3, 26.0, 4);
        }
      }

      shm_.notify_lidar_done(static_cast<int64_t>(std::llround(stamp * 1000.0)));
      {
        std::function<void()> cb;
        {
          std::lock_guard<std::mutex> clk(cb_mu_);
          cb = on_scan_cb_;
        }
        if (cb) cb();
      }
    }
  }

  mav::MavlinkPilot &pilot_;
  bool capture_camera_ = false;

  mutable std::mutex lio_mu_;
  LidarInertialOdometry lio_;
  std::vector<LioLogEntry> lio_log_;
  std::vector<std::array<double, 2>> trail_;

  mutable std::mutex map_mu_;
  OccupancyMap occ_map_;

  mutable std::mutex latest_mu_;
  PerceptionSnapshot latest_;

  mutable std::mutex timing_mu_;
  PerceptionTiming timing_;
  double last_vision_stamp_ = -1.0;

  std::mutex cb_mu_;
  std::function<void()> on_scan_cb_;

  shm::NativeShmSub shm_;
  std::atomic<bool> stop_{false};
  std::thread worker_;
};

}  // namespace ironlark::nav
