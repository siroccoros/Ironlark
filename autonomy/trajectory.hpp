#pragma once
// Pure C++20 C2 cubic B-spline trajectory planner, timing & retiming engine for Ironlark.
// Calls ironlark::kernels directly (zero Python/NumPy/ctypes).

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <optional>
#include <span>
#include <tuple>
#include <utility>
#include <vector>

#include "lio_map.hpp"
#include "math_kernels.hpp"

namespace ironlark::traj {

using kernels::Vec3;
static_assert(sizeof(Vec3) == 3 * sizeof(double), "Vec3 must be tightly packed 3 doubles");

constexpr double DT = 0.02;  // s: profile step & setpoint period
constexpr double DS = 0.05;  // m: geometry resolution along arc

struct Limits {
  double v_max = 2.1;
  double a_acc = 1.2;
  double a_brake = 1.6;
  double a_lat = 1.0;
  double jerk = 2.8;
  double yaw_rate = 22.0 * kernels::kPi / 180.0;
  double yaw_acc = 55.0 * kernels::kPi / 180.0;
  double v_unknown = 1.10;
  double clear_v0 = 1.25;
  double clear_gain = 0.70;
  double corner_r = 2.5;
};

struct State {
  Vec3 p{0, 0, 0};
  Vec3 v{0, 0, 0};
  Vec3 a{0, 0, 0};
  double yaw = 0.0;
  double yaw_rate = 0.0;
};

struct Geometry {
  std::vector<Vec3> P;
  std::vector<Vec3> T;
  std::vector<Vec3> K;
  std::vector<double> s;
  std::vector<double> kc;
};

struct Profile {
  std::vector<double> s;
  std::vector<double> v;
  std::vector<double> a;
};

// ============================================================================
// Single thread-local scratch arena for trajectory planning (zero transient
// heap allocs, single thread_local guard, and zero per-vector unwind pads).
// ============================================================================

struct TrajScratch {
  std::vector<Vec3> pts, ctrl;
  std::vector<Vec3> P_all, D1_all, D2_all, P, D1, D2, T, K;
  std::vector<double> s_raw, speed;
  std::vector<double> kappa_smooth, dk, dk_smooth, v_lim, heading;
  std::vector<Vec3> poly2;
  std::vector<double> radii;
  std::vector<int> pushed;
  std::vector<size_t> order;
  std::vector<double> v_cap, hd, strongest, sh_acc, lg_acc;
  std::vector<double> os, ov, oa, oy, ow;
  Geometry geo;
  Profile prof, ts_prof;
};

inline TrajScratch &traj_scratch() {
  thread_local TrajScratch s;
  return s;
}

inline double interp1_ptr(double x, const double *xp, const double *fp, size_t n) {
  if (n == 0) return 0.0;
  if (n == 1 || x <= xp[0]) return fp[0];
  if (x >= xp[n - 1]) return fp[n - 1];
  const double *it = std::upper_bound(xp, xp + n, x);
  size_t i = static_cast<size_t>(it - xp) - 1;
  if (i >= n - 1) i = n - 2;
  double dx = xp[i + 1] - xp[i];
  double u = (dx > 1e-15) ? (x - xp[i]) / dx : 0.0;
  return fp[i] + u * (fp[i + 1] - fp[i]);
}

inline double interp1(double x, std::span<const double> xp, std::span<const double> fp) {
  return interp1_ptr(x, xp.data(), fp.data(), xp.size());
}

inline Vec3 interp_vec3(double x, std::span<const double> xp, std::span<const Vec3> fp) {
  const size_t n = xp.size();
  if (n == 0) return {0, 0, 0};
  if (n == 1 || x <= xp[0]) return fp[0];
  if (x >= xp[n - 1]) return fp[n - 1];
  auto it = std::upper_bound(xp.begin(), xp.end(), x);
  size_t i = static_cast<size_t>(it - xp.begin()) - 1;
  if (i >= n - 1) i = n - 2;
  double dx = xp[i + 1] - xp[i];
  double u = (dx > 1e-15) ? (x - xp[i]) / dx : 0.0;
  return {
      fp[i][0] + u * (fp[i + 1][0] - fp[i][0]),
      fp[i][1] + u * (fp[i + 1][1] - fp[i][1]),
      fp[i][2] + u * (fp[i + 1][2] - fp[i][2]),
  };
}

inline void gradient_1d(std::span<const double> y, std::span<const double> x, std::vector<double> &out) {
  const size_t n = y.size();
  out.resize(n);
  if (n == 0) return;
  if (n == 1) {
    out[0] = 0.0;
    return;
  }
  out[0] = (y[1] - y[0]) / (x[1] - x[0]);
  out[n - 1] = (y[n - 1] - y[n - 2]) / (x[n - 1] - x[n - 2]);
  for (size_t i = 1; i + 1 < n; ++i) {
    double hs = x[i] - x[i - 1];
    double hd = x[i + 1] - x[i];
    double sum = hs + hd;
    double a = -hd / (hs * sum);
    double b = (hd - hs) / (hs * hd);
    double c = hs / (hd * sum);
    out[i] = a * y[i - 1] + b * y[i] + c * y[i + 1];
  }
}

inline double percentile(std::vector<double> vals, double q) {
  if (vals.empty()) return 0.0;
  std::sort(vals.begin(), vals.end());
  double k = static_cast<double>(vals.size() - 1) * q / 100.0;
  size_t lo = static_cast<size_t>(std::floor(k));
  size_t hi = static_cast<size_t>(std::ceil(k));
  return vals[lo] + (vals[hi] - vals[lo]) * (k - static_cast<double>(lo));
}

// ============================================================================
// MapView & zero-copy collision check
// ============================================================================

class MapView {
public:
  std::shared_ptr<const nav::OccupancyMap> map;
  std::pair<double, double> band{1.0, 3.25};

  explicit MapView(nav::OccupancyMap m, std::pair<double, double> b = {1.0, 3.25})
      : map(std::make_shared<const nav::OccupancyMap>(std::move(m))), band(b) {
    map->inflated_obstacles();
  }

  explicit MapView(std::shared_ptr<const nav::OccupancyMap> m, std::pair<double, double> b = {1.0, 3.25})
      : map(std::move(m)), band(b) {
    if (map) map->inflated_obstacles();
  }

  void invalidate_cache() const { clear2d_ready_ = false; }

  const std::vector<double> &clear2d() const {
    if (!clear2d_ready_) {
      int z0 = std::max(0, static_cast<int>((band.first - map->origin[2]) / map->resolution));
      int z1 = std::min(map->nz, static_cast<int>((band.second - map->origin[2]) / map->resolution) + 1);
      clear2d_.resize(static_cast<size_t>(map->nx) * map->ny);
      kernels::map_clear2d(map->grid.data(), map->nx, map->ny, map->nz, z0, z1, map->resolution, clear2d_.data());
      clear2d_ready_ = true;
    }
    return clear2d_;
  }

  bool is_blocked_pt(const Vec3 &p, bool allow_unknown = true) const {
    int ix, iy, iz;
    map->world_to_idx(p, ix, iy, iz);
    if (!map->in_bounds(ix, iy, iz)) return true;
    int idx = map->flat_idx(ix, iy, iz);
    if (map->inflated_obstacles()[idx]) return true;
    if (!allow_unknown && !(map->grid[idx] < -0.45f)) return true;
    return false;
  }

  bool any_blocked_segment(const Vec3 &a, const Vec3 &b, int steps, bool allow_unknown = true) const {
    for (int k = 0; k < steps; ++k) {
      double u = (steps > 1) ? static_cast<double>(k) / static_cast<double>(steps - 1) : 0.0;
      Vec3 pt = {a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2])};
      if (is_blocked_pt(pt, allow_unknown)) return true;
    }
    return false;
  }

  double clearance_pt(const Vec3 &p) const {
    int ix, iy, iz;
    map->world_to_idx(p, ix, iy, iz);
    if (!map->in_bounds(ix, iy, iz)) return 0.0;
    return clear2d()[ix * map->ny + iy];
  }

  bool is_known_free_pt(const Vec3 &p) const {
    int ix, iy, iz;
    map->world_to_idx(p, ix, iy, iz);
    if (!map->in_bounds(ix, iy, iz)) return false;
    return map->grid[map->flat_idx(ix, iy, iz)] < -0.45f;
  }

private:
  mutable std::vector<double> clear2d_;
  mutable bool clear2d_ready_ = false;
};

inline int first_collision(const MapView &view, std::span<const Vec3> pts, bool allow_unknown = true) {
  if (pts.empty()) return -1;
  const auto &occ = *view.map;
  return kernels::traj_first_collision(occ.grid.data(), occ.inflated_obstacles().data(), occ.nx, occ.ny, occ.nz,
                                       occ.origin.data(), occ.resolution, pts.data()->data(),
                                       static_cast<int>(pts.size()), allow_unknown ? 1 : 0);
}

// ============================================================================
// Geometry
// ============================================================================

inline void control_points_into(const std::vector<Vec3> &poly, const std::vector<double> &radii,
                                std::vector<Vec3> &ctrl) {
  ctrl.clear();
  if (poly.empty()) return;
  ctrl.reserve(poly.size() * 3);
  ctrl.push_back(poly[0]);
  const double cos3 = std::cos(3.0 * kernels::kPi / 180.0);
  for (size_t i = 1; i + 1 < poly.size(); ++i) {
    const Vec3 &a = poly[i - 1];
    const Vec3 &v = poly[i];
    const Vec3 &b = poly[i + 1];
    Vec3 u_in = kernels::v3_sub(v, a);
    Vec3 u_out = kernels::v3_sub(b, v);
    double l_in = kernels::v3_norm(u_in);
    double l_out = kernels::v3_norm(u_out);
    if (l_in < 1e-6 || l_out < 1e-6) continue;
    u_in = kernels::v3_scale(u_in, 1.0 / l_in);
    u_out = kernels::v3_scale(u_out, 1.0 / l_out);
    double r = std::min({radii[i], 0.45 * l_in, 0.45 * l_out});
    if (r <= 0.02) {
      ctrl.push_back(v);
      ctrl.push_back(v);
      ctrl.push_back(v);
    } else if (kernels::v3_dot(u_in, u_out) > cos3) {
      ctrl.push_back(v);
    } else {
      ctrl.push_back(kernels::v3_sub(v, kernels::v3_scale(u_in, r)));
      ctrl.push_back(v);
      ctrl.push_back(kernels::v3_add(v, kernels::v3_scale(u_out, r)));
    }
  }
  ctrl.push_back(poly.back());
}

inline void set_point_geometry(Geometry &g, const Vec3 &p) {
  g.P.assign(1, p);
  g.T.assign(1, {1.0, 0.0, 0.0});
  g.K.assign(1, {0.0, 0.0, 0.0});
  g.s.assign(1, 0.0);
  g.kc.assign(1, 0.0);
}

inline Vec3 chord_tangent_at(const std::vector<Vec3> &P, const std::vector<double> &s_raw, size_t i) {
  const size_t M = P.size();
  Vec3 d{0.0, 0.0, 0.0};
  if (M <= 1) return {1.0, 0.0, 0.0};
  if (i == 0) {
    double inv = 1.0 / (s_raw[1] - s_raw[0]);
    for (int k = 0; k < 3; ++k) d[k] = (P[1][k] - P[0][k]) * inv;
  } else if (i + 1 == M) {
    double inv = 1.0 / (s_raw[M - 1] - s_raw[M - 2]);
    for (int k = 0; k < 3; ++k) d[k] = (P[M - 1][k] - P[M - 2][k]) * inv;
  } else {
    double hs = s_raw[i] - s_raw[i - 1];
    double hd = s_raw[i + 1] - s_raw[i];
    double sum = hs + hd;
    double a = -hd / (hs * sum);
    double b = (hd - hs) / (hs * hd);
    double c = hs / (hd * sum);
    for (int k = 0; k < 3; ++k) d[k] = a * P[i - 1][k] + b * P[i][k] + c * P[i + 1][k];
  }
  double cn = std::max(kernels::v3_norm(d), 1e-12);
  return kernels::v3_scale(d, 1.0 / cn);
}

// Evaluates the C2 cubic B-spline into g. When view != nullptr, checks collision
// directly on raw spline points P_all before tangents/curvature/resampling, returning
// true if clear (false with hit_pt set on collision).
inline bool geometry_into(const std::vector<Vec3> &ctrl, Geometry &g, const MapView *view = nullptr,
                          bool allow_unknown = true, Vec3 *hit_pt = nullptr) {
  if (ctrl.empty()) {
    set_point_geometry(g, {0, 0, 0});
    return true;
  }
  const size_t n_ctrl = ctrl.size();
  const size_t nC = n_ctrl + 4;
  auto getC = [&](size_t idx) -> const Vec3 & {
    if (idx < 2) return ctrl[0];
    if (idx >= n_ctrl + 2) return ctrl[n_ctrl - 1];
    return ctrl[idx - 2];
  };

  auto &sc = traj_scratch();
  auto &P_all = sc.P_all;
  auto &D1_all = sc.D1_all;
  auto &D2_all = sc.D2_all;
  P_all.clear();
  D1_all.clear();
  D2_all.clear();
  P_all.reserve(nC * 32);
  D1_all.reserve(nC * 32);
  D2_all.reserve(nC * 32);

  constexpr double inv6 = 1.0 / 6.0;
  for (size_t i = 0; i + 3 < nC; ++i) {
    const Vec3 &c0 = getC(i);
    const Vec3 &c1 = getC(i + 1);
    const Vec3 &c2 = getC(i + 2);
    const Vec3 &c3 = getC(i + 3);
    double span = std::max({kernels::v3_dist(c0, c1), kernels::v3_dist(c1, c2), kernels::v3_dist(c2, c3)});
    if (span < 1e-9) continue;
    int n = std::min(800, std::max(6, static_cast<int>(std::ceil(3.0 * span / DS))));
    Vec3 a3, a2, a1, a0;
    for (int k = 0; k < 3; ++k) {
      a3[k] = (-c0[k] + 3.0 * c1[k] - 3.0 * c2[k] + c3[k]) * inv6;
      a2[k] = (3.0 * c0[k] - 6.0 * c1[k] + 3.0 * c2[k]) * inv6;
      a1[k] = (-3.0 * c0[k] + 3.0 * c2[k]) * inv6;
      a0[k] = (c0[k] + 4.0 * c1[k] + c2[k]) * inv6;
    }
    const double inv_n = 1.0 / static_cast<double>(n);
    for (int j = 0; j < n; ++j) {
      double u = j * inv_n;
      Vec3 p, d1, d2;
      for (int k = 0; k < 3; ++k) {
        p[k] = ((a3[k] * u + a2[k]) * u + a1[k]) * u + a0[k];
        d1[k] = (3.0 * a3[k] * u + 2.0 * a2[k]) * u + a1[k];
        d2[k] = 6.0 * a3[k] * u + 2.0 * a2[k];
      }
      P_all.push_back(p);
      D1_all.push_back(d1);
      D2_all.push_back(d2);
    }
  }
  if (P_all.empty()) {
    set_point_geometry(g, ctrl.back());
    if (view != nullptr && first_collision(*view, g.P, allow_unknown) >= 0) {
      if (hit_pt) *hit_pt = g.P[0];
      return false;
    }
    return true;
  }
  P_all.push_back(ctrl.back());
  D1_all.push_back({0.0, 0.0, 0.0});
  D2_all.push_back({0.0, 0.0, 0.0});

  if (view != nullptr) {
    int hit = first_collision(*view, P_all, allow_unknown);
    if (hit >= 0) {
      if (hit_pt) *hit_pt = P_all[static_cast<size_t>(hit)];
      return false;
    }
  }

  auto &P = sc.P;
  auto &D1 = sc.D1;
  auto &D2 = sc.D2;
  P.clear();
  D1.clear();
  D2.clear();
  P.reserve(P_all.size());
  D1.reserve(P_all.size());
  D2.reserve(P_all.size());
  P.push_back(P_all[0]);
  D1.push_back(D1_all[0]);
  D2.push_back(D2_all[0]);
  for (size_t i = 1; i < P_all.size(); ++i) {
    if (kernels::v3_dist(P_all[i], P_all[i - 1]) > 1e-9) {
      P.push_back(P_all[i]);
      D1.push_back(D1_all[i]);
      D2.push_back(D2_all[i]);
    }
  }
  const size_t M = P.size();
  auto &s_raw = sc.s_raw;
  s_raw.resize(M);
  s_raw[0] = 0.0;
  for (size_t i = 1; i < M; ++i) s_raw[i] = s_raw[i - 1] + kernels::v3_dist(P[i], P[i - 1]);
  if (s_raw.back() < 1e-6) {
    set_point_geometry(g, P.back());
    return true;
  }

  auto &speed = sc.speed;
  auto &T = sc.T;
  auto &K = sc.K;
  speed.resize(M);
  T.resize(M);
  K.resize(M);
  for (size_t i = 0; i < M; ++i) {
    double sp = kernels::v3_norm(D1[i]);
    speed[i] = sp;
    if (sp > 1e-3) {
      T[i] = kernels::v3_scale(D1[i], 1.0 / sp);
    } else {
      T[i] = chord_tangent_at(P, s_raw, i);
    }
    if (sp > 1e-2) {
      double dt_dot = kernels::v3_dot(D2[i], T[i]);
      Vec3 perp = kernels::v3_sub(D2[i], kernels::v3_scale(T[i], dt_dot));
      double inv_s2 = 1.0 / (sp * sp);
      Vec3 kv = kernels::v3_scale(perp, inv_s2);
      double km = kernels::v3_norm(kv);
      if (km > 8.0) kv = kernels::v3_scale(kv, 8.0 / km);
      K[i] = kv;
    } else {
      K[i] = {0.0, 0.0, 0.0};
    }
  }

  double s_end = s_raw.back();
  g.s.clear();
  g.s.reserve(static_cast<size_t>(std::ceil(s_end / DS)) + 2);
  for (double sv = 0.0; sv < s_end; sv += DS) g.s.push_back(sv);
  if (g.s.empty() || s_end - g.s.back() > 1e-6) g.s.push_back(s_end);

  const size_t N = g.s.size();
  g.P.resize(N);
  g.T.resize(N);
  g.K.resize(N);
  g.kc.assign(N, 0.0);
  size_t cursor = 0;
  for (size_t i = 0; i < N; ++i) {
    double sv = g.s[i];
    while (cursor + 1 < M - 1 && s_raw[cursor + 1] < sv) ++cursor;
    double ds_i = s_raw[cursor + 1] - s_raw[cursor];
    double u = (ds_i > 1e-15) ? std::clamp((sv - s_raw[cursor]) / ds_i, 0.0, 1.0) : 0.0;
    for (int k = 0; k < 3; ++k) {
      g.P[i][k] = P[cursor][k] + u * (P[cursor + 1][k] - P[cursor][k]);
      g.T[i][k] = T[cursor][k] + u * (T[cursor + 1][k] - T[cursor][k]);
      g.K[i][k] = K[cursor][k] + u * (K[cursor + 1][k] - K[cursor][k]);
    }
    double tn = std::max(kernels::v3_norm(g.T[i]), 1e-12);
    g.T[i] = kernels::v3_scale(g.T[i], 1.0 / tn);
  }

  for (size_t idx = 1; idx + 1 < M; ++idx) {
    if (speed[idx] >= 1e-6) continue;
    double target_s = s_raw[idx];
    auto it = std::lower_bound(g.s.begin(), g.s.end(), target_s);
    size_t best_j = static_cast<size_t>(it - g.s.begin());
    if (best_j >= N) best_j = N - 1;
    if (best_j > 0 && std::abs(g.s[best_j - 1] - target_s) < std::abs(g.s[best_j] - target_s)) --best_j;
    g.kc[best_j] = 1e3;
  }

  if (view != nullptr) {
    int hit = first_collision(*view, g.P, allow_unknown);
    if (hit >= 0) {
      if (hit_pt) *hit_pt = g.P[static_cast<size_t>(hit)];
      return false;
    }
  }
  return true;
}

// ============================================================================
// Speed & Yaw Profiling (scratch-backed, zero heap allocs on steady state)
// ============================================================================

inline bool speed_limits_into(const MapView *view, const Geometry &geo, const Limits &lim, bool allow_unknown,
                              std::vector<double> &v) {
  auto &sc = traj_scratch();
  const size_t N = geo.s.size();
  auto &kappa_smooth = sc.kappa_smooth;
  kappa_smooth.resize(N);
  v.assign(N, lim.v_max);
  for (size_t i = 0; i < N; ++i) {
    kappa_smooth[i] = kernels::v3_norm(geo.K[i]);
    double kappa = std::max(kappa_smooth[i], geo.kc[i]);
    v[i] = std::min(v[i], std::sqrt(lim.a_lat / std::max(kappa, 1e-6)));
  }
  if (N > 2) {
    auto &dk = sc.dk;
    gradient_1d(kappa_smooth, geo.s, dk);
    for (double &d : dk) d = std::abs(d);
    auto &dk_smooth = sc.dk_smooth;
    dk_smooth.resize(N);
    for (size_t i = 0; i < N; ++i) {
      double acc = 0.0;
      for (int off = -2; off <= 2; ++off) {
        int j = static_cast<int>(i) + off;
        if (j >= 0 && j < static_cast<int>(N)) acc += dk[static_cast<size_t>(j)];
      }
      dk_smooth[i] = std::max(dk[i], acc * 0.2);
      v[i] = std::min(v[i], std::cbrt(0.3 * lim.jerk / std::max(dk_smooth[i], 1e-6)));
    }
  }
  if (view != nullptr) {
    for (size_t i = 0; i < N; ++i) {
      double clr = view->clearance_pt(geo.P[i]);
      v[i] = std::min(v[i], lim.clear_v0 + lim.clear_gain * std::max(0.0, clr - 1.05));
    }
  }
  bool horizon_limited = false;
  if (view != nullptr && allow_unknown) {
    size_t first_unk = N;
    for (size_t i = 0; i < N; ++i) {
      if (geo.s[i] >= 1.0 && !view->is_known_free_pt(geo.P[i])) {
        first_unk = i;
        break;
      }
    }
    if (first_unk < N) {
      double s_u = geo.s[first_unk];
      for (size_t i = 0; i < first_unk; ++i) {
        double cap =
            std::sqrt(lim.v_unknown * lim.v_unknown + 2.0 * 0.75 * lim.a_brake * std::max(0.0, s_u - geo.s[i]));
        if (cap < v[i] - 1e-6) horizon_limited = true;
        v[i] = std::min(v[i], cap);
      }
      for (size_t i = first_unk; i < N; ++i) v[i] = std::min(v[i], lim.v_unknown);
    }
  }
  for (double &vi : v) vi = std::max(vi, 0.05);
  return horizon_limited;
}

inline void speed_profile_into(const std::vector<double> &s_grid, const std::vector<double> &v_lim, double v0,
                               double a0, const Limits &lim, const std::vector<double> *kappa, Profile &prof) {
  if (s_grid.empty() || s_grid.back() < 1e-4) {
    prof.s.assign(1, 0.0);
    prof.v.assign(1, 0.0);
    prof.a.assign(1, 0.0);
    return;
  }
  const int max_steps = static_cast<int>(600.0 / DT) + 2;
  auto &sc = traj_scratch();
  if (static_cast<int>(sc.os.size()) < max_steps) {
    sc.os.resize(max_steps);
    sc.ov.resize(max_steps);
    sc.oa.resize(max_steps);
  }
  int n = kernels::traj_speed_profile(s_grid.data(), v_lim.data(), kappa ? kappa->data() : nullptr,
                                      static_cast<int>(s_grid.size()), v0, a0, lim.a_acc, lim.a_brake, lim.jerk, DT, DS,
                                      sc.os.data(), sc.ov.data(), sc.oa.data(), max_steps);
  prof.s.assign(sc.os.begin(), sc.os.begin() + n);
  prof.v.assign(sc.ov.begin(), sc.ov.begin() + n);
  prof.a.assign(sc.oa.begin(), sc.oa.begin() + n);
}

inline int yaw_profile_into(const std::vector<double> &heading, double yaw0, double rate0, const Limits &lim) {
  const int max_steps = static_cast<int>(heading.size()) + static_cast<int>(30.0 / DT) + 4;
  auto &sc = traj_scratch();
  if (static_cast<int>(sc.oy.size()) < max_steps) {
    sc.oy.resize(max_steps);
    sc.ow.resize(max_steps);
  }
  return kernels::traj_yaw_profile(heading.data(), static_cast<int>(heading.size()), yaw0, rate0, lim.yaw_rate,
                                   lim.yaw_acc, DT, sc.oy.data(), sc.ow.data(), max_steps);
}

inline int headings_into(const Geometry &geo, const std::vector<double> &ps, double yaw0, double rate0,
                         const Limits &lim, double lookahead_m = 2.5) {
  auto &sc = traj_scratch();
  auto &heading = sc.heading;
  double max_flat = 0.0;
  for (const auto &t : geo.T) max_flat = std::max(max_flat, std::hypot(t[0], t[1]));
  if (geo.s.size() <= 1 || max_flat < 0.3) {
    heading.assign(1, yaw0);
    return yaw_profile_into(heading, yaw0, rate0, lim);
  }
  const size_t N = ps.size();
  heading.resize(N);
  int hold_after = static_cast<int>(N);
  const double s_end = geo.s.back();
  for (size_t i = 0; i < N; ++i) {
    Vec3 p = interp_vec3(ps[i], geo.s, geo.P);
    double s_la = std::min(s_end, ps[i] + lookahead_m);
    Vec3 pla = interp_vec3(s_la, geo.s, geo.P);
    double lx = pla[0] - p[0], ly = pla[1] - p[1];
    double dist_la = std::hypot(lx, ly);
    if (dist_la >= 0.45) {
      heading[i] = std::atan2(ly, lx);
    } else {
      auto it = std::lower_bound(geo.s.begin(), geo.s.end(), ps[i]);
      size_t idx = std::min(geo.s.size() - 1, static_cast<size_t>(it - geo.s.begin()));
      heading[i] = std::atan2(geo.T[idx][1], geo.T[idx][0]);
    }
    if (hold_after == static_cast<int>(N) && (s_end - ps[i]) < 0.6) {
      hold_after = static_cast<int>(i);
    }
  }
  double target_hold = (hold_after > 0) ? heading[std::min(N - 1, static_cast<size_t>(hold_after - 1))] : yaw0;
  for (size_t i = static_cast<size_t>(hold_after); i < N; ++i) heading[i] = target_hold;
  return yaw_profile_into(heading, yaw0, rate0, lim);
}

// ============================================================================
// Trajectory (immutable, packed into 2 contiguous slabs instead of 10 vectors)
// ============================================================================

struct Trajectory {
  double t0 = 0.0;
  std::span<const Vec3> P, T, K;
  std::span<const double> s, kc;
  std::span<const double> ps, pv, pa;
  std::span<const double> yaw, yaw_rate;
  Vec3 goal{0, 0, 0};
  bool horizon_limited = false;

  std::unique_ptr<Vec3[]> vec_slab_;
  std::unique_ptr<double[]> dbl_slab_;

  double t_motion_end() const { return t0 + static_cast<double>(ps.empty() ? 0 : ps.size() - 1) * DT; }
  double t_end() const {
    size_t m = std::max(ps.size(), yaw.size());
    return t0 + static_cast<double>(m > 0 ? m - 1 : 0) * DT;
  }

  std::array<double, 3> arc_at(double t) const {
    double x = (t - t0) / DT;
    size_t n = ps.size();
    if (n == 0) return {0.0, 0.0, 0.0};
    if (x <= 0.0) return {ps[0], pv[0], pa[0]};
    if (x >= static_cast<double>(n - 1)) return {ps[n - 1], 0.0, 0.0};
    size_t i = static_cast<size_t>(x);
    double u = x - static_cast<double>(i);
    return {ps[i] + u * (ps[i + 1] - ps[i]), pv[i] + u * (pv[i + 1] - pv[i]), pa[i] + u * (pa[i + 1] - pa[i])};
  }

  std::tuple<Vec3, Vec3, Vec3> geo(double sv) const {
    if (s.size() <= 1) return {P[0], T[0], K[0]};
    Vec3 p = interp_vec3(sv, s, P);
    Vec3 tan = interp_vec3(sv, s, T);
    double tn = std::max(1e-12, kernels::v3_norm(tan));
    tan = kernels::v3_scale(tan, 1.0 / tn);
    Vec3 kv = interp_vec3(sv, s, K);
    return {p, tan, kv};
  }

  State sample(double t) const {
    auto [sv, v, a] = arc_at(t);
    auto [p, tan, kv] = geo(sv);
    State st;
    st.p = p;
    st.v = kernels::v3_scale(tan, v);
    st.a = kernels::v3_add(kernels::v3_scale(tan, a), kernels::v3_scale(kv, v * v));
    double x = (t - t0) / DT;
    size_t m = yaw.size();
    if (m == 0) {
      st.yaw = 0.0;
      st.yaw_rate = 0.0;
    } else if (x <= 0.0) {
      st.yaw = yaw[0];
      st.yaw_rate = yaw_rate[0];
    } else if (x >= static_cast<double>(m - 1)) {
      st.yaw = yaw[m - 1];
      st.yaw_rate = 0.0;
    } else {
      size_t i = static_cast<size_t>(x);
      double u = x - static_cast<double>(i);
      st.yaw = kernels::wrap_angle(yaw[i] + u * kernels::wrap_angle(yaw[i + 1] - yaw[i]));
      st.yaw_rate = yaw_rate[i] + u * (yaw_rate[i + 1] - yaw_rate[i]);
    }
    return st;
  }

  void remaining_points_into(double t, std::vector<Vec3> &out, double spacing = 0.25) const {
    out.clear();
    double s0 = arc_at(t)[0];
    if (s.size() <= 1 || s0 > s.back() + 1e-9) {
      out.push_back(P.back());
      return;
    }
    out.reserve(static_cast<size_t>((s.back() - s0) / spacing) + 2);
    for (double sv = s0; sv <= s.back() + 1e-9; sv += spacing) {
      out.push_back(interp_vec3(sv, s, P));
    }
    if (out.empty()) out.push_back(P.back());
  }

  double remaining_length(double t) const { return s.empty() ? 0.0 : (s.back() - arc_at(t)[0]); }
};

inline std::shared_ptr<Trajectory> pack_trajectory(double t0, const Geometry &geo, const Profile &prof,
                                                   std::span<const double> y, std::span<const double> w, Vec3 goal,
                                                   bool horizon_limited) {
  const size_t ng = geo.P.size();
  const size_t np = prof.s.size();
  const size_t ny = y.size();

  auto tr = std::make_shared<Trajectory>();
  tr->t0 = t0;
  tr->goal = goal;
  tr->horizon_limited = horizon_limited;

  tr->vec_slab_ = std::make_unique<Vec3[]>(3 * ng);
  Vec3 *vp = tr->vec_slab_.get();
  std::memcpy(vp, geo.P.data(), ng * sizeof(Vec3));
  std::memcpy(vp + ng, geo.T.data(), ng * sizeof(Vec3));
  std::memcpy(vp + 2 * ng, geo.K.data(), ng * sizeof(Vec3));
  tr->P = {vp, ng};
  tr->T = {vp + ng, ng};
  tr->K = {vp + 2 * ng, ng};

  tr->dbl_slab_ = std::make_unique<double[]>(2 * ng + 3 * np + 2 * ny);
  double *dp = tr->dbl_slab_.get();
  auto take = [&](const double *src, size_t n) -> std::span<const double> {
    if (n > 0) std::memcpy(dp, src, n * sizeof(double));
    std::span<const double> sp(dp, n);
    dp += n;
    return sp;
  };
  tr->s = take(geo.s.data(), ng);
  tr->kc = take(geo.kc.data(), ng);
  tr->ps = take(prof.s.data(), np);
  tr->pv = take(prof.v.data(), np);
  tr->pa = take(prof.a.data(), np);
  tr->yaw = take(y.data(), ny);
  tr->yaw_rate = take(w.data(), ny);
  return tr;
}

inline std::shared_ptr<Trajectory> rest(double t0, const Vec3 &p, double yaw) {
  auto tr = std::make_shared<Trajectory>();
  tr->t0 = t0;
  tr->goal = p;
  tr->vec_slab_ = std::make_unique<Vec3[]>(3);
  tr->vec_slab_[0] = p;
  tr->vec_slab_[1] = {std::cos(yaw), std::sin(yaw), 0.0};
  tr->vec_slab_[2] = {0.0, 0.0, 0.0};
  tr->P = {tr->vec_slab_.get(), 1};
  tr->T = {tr->vec_slab_.get() + 1, 1};
  tr->K = {tr->vec_slab_.get() + 2, 1};
  tr->dbl_slab_ = std::make_unique<double[]>(7);
  for (int i = 0; i < 7; ++i) tr->dbl_slab_[i] = 0.0;
  tr->dbl_slab_[5] = kernels::wrap_angle(yaw);
  tr->s = {tr->dbl_slab_.get(), 1};
  tr->kc = {tr->dbl_slab_.get() + 1, 1};
  tr->ps = {tr->dbl_slab_.get() + 2, 1};
  tr->pv = {tr->dbl_slab_.get() + 3, 1};
  tr->pa = {tr->dbl_slab_.get() + 4, 1};
  tr->yaw = {tr->dbl_slab_.get() + 5, 1};
  tr->yaw_rate = {tr->dbl_slab_.get() + 6, 1};
  return tr;
}

inline std::shared_ptr<Trajectory> timed(double t0, const Geometry &geo, const MapView *view, const Limits &lim,
                                         const State &start, bool allow_unknown,
                                         std::optional<Vec3> goal = std::nullopt, bool check_feasible = false) {
  auto &sc = traj_scratch();
  double vt0 = (geo.s.size() > 1) ? kernels::v3_dot(start.v, geo.T[0]) : 0.0;
  double at0 = (geo.s.size() > 1) ? kernels::v3_dot(start.a, geo.T[0]) : 0.0;
  bool horizon = speed_limits_into(view, geo, lim, allow_unknown, sc.v_lim);
  const auto &k_norm = sc.kappa_smooth;  // already computed inside speed_limits_into

  if (check_feasible && geo.s.size() > 1 && vt0 > 0.25) {
    double ab = 0.75 * lim.a_brake;
    size_t M = geo.s.size();
    double env0 = std::sqrt(1.35 * lim.a_lat / std::max({k_norm[M - 1], geo.kc[M - 1], 1e-6}));
    for (int k = static_cast<int>(M) - 2; k >= 0; --k) {
      double vc = std::sqrt(1.35 * lim.a_lat / std::max({k_norm[k], geo.kc[k], 1e-6}));
      double ds = geo.s[k + 1] - geo.s[k];
      env0 = std::min(vc, std::sqrt(env0 * env0 + 2.0 * ab * ds));
    }
    if (vt0 > env0 + 0.20) return nullptr;
  }

  speed_profile_into(geo.s, sc.v_lim, std::max(0.0, vt0), at0, lim, &k_norm, sc.prof);
  if (check_feasible && sc.prof.s.size() >= 2) {
    for (size_t i = sc.prof.s.size() - 1; i-- > 0;) {
      if (sc.prof.s[i] < geo.s.back() - 1e-6) break;
      if (sc.prof.v[i] > 0.05) return nullptr;
    }
  }
  int n_yaw = headings_into(geo, sc.prof.s, start.yaw, start.yaw_rate, lim);
  return pack_trajectory(t0, geo, sc.prof, {sc.oy.data(), static_cast<size_t>(n_yaw)},
                         {sc.ow.data(), static_cast<size_t>(n_yaw)}, goal.value_or(geo.P.back()), horizon);
}

inline bool rest_of_into(const Trajectory &traj, double t_r, std::optional<double> s_stop_opt, Geometry &g) {
  double s_r = traj.arc_at(t_r)[0];
  double s_stop = s_stop_opt.value_or(traj.s.back());
  if (traj.s.back() - s_r < 1e-3) return false;
  auto [p_r, tan_r, k_r] = traj.geo(s_r);
  g.P.clear();
  g.T.clear();
  g.K.clear();
  g.s.clear();
  g.kc.clear();
  g.P.push_back(p_r);
  g.T.push_back(tan_r);
  g.K.push_back(k_r);
  g.s.push_back(0.0);
  g.kc.push_back(0.0);
  for (size_t i = 0; i < traj.s.size(); ++i) {
    if (traj.s[i] > s_r && traj.s[i] <= s_stop) {
      g.P.push_back(traj.P[i]);
      g.T.push_back(traj.T[i]);
      g.K.push_back(traj.K[i]);
      g.s.push_back(traj.s[i] - s_r);
      g.kc.push_back(traj.kc[i]);
    }
  }
  if (s_stop > s_r + 1e-3 && (g.s.empty() || g.s.back() < (s_stop - s_r) - 1e-6)) {
    auto [pe, te, ke] = traj.geo(s_stop);
    g.P.push_back(pe);
    g.T.push_back(te);
    g.K.push_back(ke);
    g.s.push_back(s_stop - s_r);
    g.kc.push_back(0.0);
  }
  return g.s.size() > 1;
}

inline std::shared_ptr<Trajectory> retime(const Trajectory &traj, double t_r, const MapView &view, const Limits &lim,
                                          bool allow_unknown = true) {
  State start = traj.sample(t_r);
  auto &sc = traj_scratch();
  if (!rest_of_into(traj, t_r, std::nullopt, sc.geo)) {
    return (kernels::v3_norm(start.v) < 1e-3) ? rest(t_r, start.p, start.yaw) : nullptr;
  }
  return timed(t_r, sc.geo, &view, lim, start, allow_unknown, traj.goal, true);
}

inline bool try_push_corner_outward(std::vector<Vec3> &poly2, std::vector<int> &pushed,
                                    const std::vector<double> &radii, const std::vector<size_t> &order, const Vec3 &q,
                                    const MapView &view, bool allow_unknown) {
  for (size_t i : order) {
    if (pushed[i] >= 3 || radii[i] < 0.7 || kernels::v3_dist(poly2[i], q) >= 3.5) continue;
    const Vec3 &a_pt = poly2[i - 1];
    const Vec3 &v_pt = poly2[i];
    const Vec3 &b_pt = poly2[i + 1];
    Vec3 u_in = kernels::v3_sub(v_pt, a_pt);
    Vec3 u_out = kernels::v3_sub(b_pt, v_pt);
    double l_in = kernels::v3_norm(u_in), l_out = kernels::v3_norm(u_out);
    if (l_in <= 0.8 || l_out <= 0.8) continue;
    Vec3 inward = kernels::v3_sub(kernels::v3_scale(u_out, 1.0 / l_out), kernels::v3_scale(u_in, 1.0 / l_in));
    inward[2] = 0.0;
    double in_n = kernels::v3_norm(inward);
    if (in_n <= 0.15) continue;
    int n_in = std::max(3, static_cast<int>(l_in / 0.15) + 2);
    int n_out = std::max(3, static_cast<int>(l_out / 0.15) + 2);
    for (double sp : {0.45, 0.25}) {
      Vec3 cand_v = kernels::v3_sub(v_pt, kernels::v3_scale(inward, sp / in_n));
      if (!view.any_blocked_segment(a_pt, cand_v, n_in, allow_unknown) &&
          !view.any_blocked_segment(cand_v, b_pt, n_out, allow_unknown)) {
        poly2[i] = cand_v;
        pushed[i] += 1;
        return true;
      }
    }
  }
  return false;
}

inline bool lateral_accel_within_limit(const Trajectory &tr, const Limits &lim, const std::vector<double> &k_norm) {
  size_t n = std::min(tr.ps.size(), static_cast<size_t>(2.0 / DT) + 1);
  for (size_t i = 0; i < n; ++i) {
    double ki = interp1(tr.ps[i], tr.s, k_norm);
    if (ki * tr.pv[i] * tr.pv[i] > lim.a_lat + 1e-6) return false;
  }
  return true;
}

inline std::shared_ptr<Trajectory> build(const std::vector<Vec3> &poly, const State &start, const MapView *view,
                                         const Limits &lim, double t0, bool allow_unknown = true,
                                         std::optional<Vec3> goal = std::nullopt) {
  if (poly.empty()) return rest(t0, start.p, start.yaw);
  auto &sc = traj_scratch();
  auto &pts = sc.pts;
  pts.clear();
  pts.push_back(start.p);
  for (size_t i = 1; i < poly.size(); ++i) {
    if (kernels::v3_dist(poly[i], pts.back()) > 1e-3) pts.push_back(poly[i]);
  }
  if (pts.size() < 2) return rest(t0, start.p, start.yaw);

  double speed0 = kernels::v3_norm_xy(start.v);
  std::optional<double> lead_options[6];
  int n_leads = 0;
  Vec3 u{0, 0, 0};
  bool has_u = false;
  if (speed0 > 0.15) {
    double vn = std::max(1e-9, kernels::v3_norm(start.v));
    u = kernels::v3_scale(start.v, 1.0 / vn);
    has_u = true;
    Vec3 first = kernels::v3_sub(pts[1], start.p);
    double first_norm = kernels::v3_norm(first);
    if (first_norm > 1e-6 && kernels::v3_dot(u, kernels::v3_scale(first, 1.0 / first_norm)) < 0.0) {
      return nullptr;
    }
    double L_des = std::clamp(0.8 * speed0, 0.3, 2.5);
    for (double f : {1.0, 1.65, 2.4, 0.6, 0.35}) {
      double L = std::min(L_des * f, 0.5 * first_norm);
      if (L <= 0.05) continue;
      bool dup = false;
      for (int li = 0; li < n_leads; ++li)
        dup = dup || (lead_options[li] && std::abs(*lead_options[li] - L) < 1e-12);
      if (!dup) lead_options[n_leads++] = L;
    }
  }
  if (n_leads == 0) lead_options[n_leads++] = std::nullopt;

  auto &poly2 = sc.poly2;
  auto &radii = sc.radii;
  auto &pushed = sc.pushed;
  auto &ctrl = sc.ctrl;
  auto &order = sc.order;
  auto &geo = sc.geo;

  for (int li = 0; li < n_leads; ++li) {
    const auto &lead_opt = lead_options[li];
    poly2.clear();
    if (lead_opt) {
      Vec3 lead_pt = kernels::v3_add(start.p, kernels::v3_scale(u, *lead_opt));
      bool skip_first = false;
      if (pts.size() >= 3 && kernels::v3_dist(pts[1], lead_pt) < 1.3 && view != nullptr) {
        int steps = std::max(3, static_cast<int>(kernels::v3_dist(pts[2], lead_pt) / 0.15) + 2);
        skip_first = !view->any_blocked_segment(lead_pt, pts[2], steps, allow_unknown);
      }
      poly2.push_back(start.p);
      poly2.push_back(lead_pt);
      poly2.insert(poly2.end(), pts.begin() + (skip_first ? 2 : 1), pts.end());
    } else {
      poly2.assign(pts.begin(), pts.end());
    }

    radii.assign(poly2.size(), lim.corner_r);
    pushed.assign(poly2.size(), 0);
    for (int it = 0; it < 36; ++it) {
      control_points_into(poly2, radii, ctrl);
      Vec3 hit_pt{0, 0, 0};
      if (geometry_into(ctrl, geo, view, allow_unknown, &hit_pt)) {
        if (speed0 > 0.35 && has_u && kernels::v3_dot(u, geo.T[0]) < 0.85) break;
        auto tr = timed(t0, geo, view, lim, start, allow_unknown, goal, view != nullptr);
        if (!tr) break;
        if (speed0 > 0.35 && !lateral_accel_within_limit(*tr, lim, sc.kappa_smooth)) break;
        return tr;
      }

      if (it == 34) {
        poly2.clear();
        if (lead_opt) {
          poly2.push_back(start.p);
          poly2.push_back(kernels::v3_add(start.p, kernels::v3_scale(u, *lead_opt)));
          poly2.insert(poly2.end(), pts.begin() + 1, pts.end());
        } else {
          poly2.assign(pts.begin(), pts.end());
        }
        bool any_r = false;
        for (size_t i = 1; i + 1 < radii.size(); ++i) any_r = any_r || (radii[i] > 0.0);
        if (!any_r) break;
        radii.assign(poly2.size(), 0.0);
        continue;
      }

      order.clear();
      for (size_t i = 1; i + 1 < poly2.size(); ++i) order.push_back(i);
      std::sort(order.begin(), order.end(),
                [&](size_t a, size_t b) { return kernels::v3_dist(poly2[a], hit_pt) < kernels::v3_dist(poly2[b], hit_pt); });

      if (try_push_corner_outward(poly2, pushed, radii, order, hit_pt, *view, allow_unknown)) continue;

      bool shrunk = false;
      for (size_t i : order) {
        if (radii[i] <= 0.0) continue;
        radii[i] = (radii[i] > 0.30) ? (radii[i] * 0.65) : 0.0;
        shrunk = true;
        break;
      }
      if (!shrunk) break;
    }
  }
  return nullptr;
}

inline bool turnaround_stop_into(const Profile &prof, const Limits &lim, Profile &out) {
  double v = prof.v[0], a = prof.a[0];
  double step = 0.8 * lim.jerk * DT;
  double min_a = *std::min_element(prof.a.begin(), prof.a.end());
  double peak = std::min(-min_a, lim.a_brake);
  if (peak <= 0.0 || a < -peak) return false;
  const int N = static_cast<int>(prof.v.size());
  auto &sc = traj_scratch();
  auto &strongest = sc.strongest;
  strongest.resize(static_cast<size_t>(N));
  for (int t = 0; t < N; ++t) strongest[t] = std::max(a - step * t, -peak);

  auto fill_schedule = [&](int n, std::vector<double> &buf) {
    buf.resize(static_cast<size_t>(n + 1));
    for (int t = 0; t <= n; ++t) buf[t] = std::max(strongest[t], (t - n) * step);
  };
  auto loss = [&](const std::vector<double> &acc) -> double {
    double sum = 0.0;
    for (size_t i = 1; i < acc.size(); ++i) sum += acc[i];
    return -DT * (sum + 0.5 * a);
  };

  int lo = std::max(1, static_cast<int>(std::ceil(-a / step)));
  int hi = N - 2;
  if (lo >= hi) return false;
  fill_schedule(lo, sc.sh_acc);
  if (loss(sc.sh_acc) >= v) return false;
  fill_schedule(hi, sc.lg_acc);
  if (loss(sc.lg_acc) < v) return false;
  while (hi - lo > 1) {
    int mid = (lo + hi) / 2;
    fill_schedule(mid, sc.sh_acc);
    if (loss(sc.sh_acc) < v)
      lo = mid;
    else
      hi = mid;
  }
  fill_schedule(lo, sc.sh_acc);
  sc.sh_acc.push_back(0.0);
  fill_schedule(hi, sc.lg_acc);
  double sh_loss = loss(sc.sh_acc);
  double weight = (v - sh_loss) / (loss(sc.lg_acc) - sh_loss);
  out.a.resize(sc.lg_acc.size());
  out.v.resize(sc.lg_acc.size());
  out.s.resize(sc.lg_acc.size());
  for (size_t i = 0; i < sc.lg_acc.size(); ++i) out.a[i] = sc.sh_acc[i] + weight * (sc.lg_acc[i] - sc.sh_acc[i]);
  out.v[0] = v;
  out.s[0] = 0.0;
  for (size_t i = 0; i + 1 < sc.lg_acc.size(); ++i) out.v[i + 1] = out.v[i] + (out.a[i + 1] + out.a[i]) * (DT * 0.5);
  out.v.back() = 0.0;
  for (size_t i = 0; i + 1 < sc.lg_acc.size(); ++i) {
    if (out.v[i] < 0.0) return false;
    out.s[i + 1] = out.s[i] + (out.v[i + 1] + out.v[i]) * (DT * 0.5);
  }
  return out.s.back() <= prof.s.back();
}

inline std::shared_ptr<Trajectory> brake(const Trajectory &traj, double t_r, const Limits &lim,
                                         bool turnaround = false) {
  auto [s_r, v_r, a_r] = traj.arc_at(t_r);
  State st = traj.sample(t_r);
  if (traj.s.size() <= 1 || v_r < 1e-3) return rest(t_r, st.p, st.yaw);

  double s = 0.0, v = v_r, a = a_r;
  const int max_it = static_cast<int>(20.0 / DT);
  for (int i = 0; i < max_it; ++i) {
    a += std::clamp(-0.75 * lim.a_brake - a, -0.8 * lim.jerk * DT, 0.8 * lim.jerk * DT);
    double v_new = std::max(0.0, v + a * DT);
    s += 0.5 * (v + v_new) * DT;
    v = v_new;
    if (v <= 0.0) break;
  }
  double rem_t = std::max(0.0, traj.t_motion_end() - t_r);
  auto &sc = traj_scratch();
  auto &geo = sc.geo;
  auto &prof = sc.prof;
  bool has_geo = rest_of_into(traj, t_r, std::min(traj.s.back(), s_r + 1.5 * s + 0.25), geo);
  bool slice_existing = false;
  if (!has_geo || geo.s.size() < 2) {
    if (rem_t <= 1e-6) return rest(t_r, st.p, st.yaw);
    auto [p0, t0_tan, k0] = traj.geo(s_r);
    geo.P.assign(1, p0);
    geo.T.assign(1, t0_tan);
    geo.K.assign(1, k0);
    geo.s.assign(1, 0.0);
    geo.kc.assign(1, 0.0);
    if (traj.s.back() > s_r + 1e-7) {
      auto [pe, te, ke] = traj.geo(traj.s.back());
      geo.P.push_back(pe);
      geo.T.push_back(te);
      geo.K.push_back(ke);
      geo.s.push_back(traj.s.back() - s_r);
      geo.kc.push_back(0.0);
    }
    slice_existing = true;
  } else {
    auto &v_cap = sc.v_cap;
    v_cap.assign(geo.s.size(), v_r + 1.0);
    speed_profile_into(geo.s, v_cap, v_r, a_r, lim, nullptr, prof);
    if (turnaround && turnaround_stop_into(prof, lim, sc.ts_prof)) {
      std::swap(prof, sc.ts_prof);
      double end_s = prof.s.back();
      size_t idx = static_cast<size_t>(std::lower_bound(geo.s.begin(), geo.s.end(), end_s) - geo.s.begin());
      auto [pe, te, ke] = traj.geo(s_r + end_s);
      double kc_end = (idx < geo.kc.size()) ? geo.kc[idx] : 0.0;
      geo.P.resize(idx);
      geo.T.resize(idx);
      geo.K.resize(idx);
      geo.kc.resize(idx);
      geo.s.resize(idx);
      geo.P.push_back(pe);
      geo.T.push_back(te);
      geo.K.push_back(ke);
      geo.kc.push_back(kc_end);
      geo.s.push_back(end_s);
    }
    bool pinned = false;
    if (prof.s.size() >= 2) {
      for (size_t i = prof.s.size() - 1; i-- > 0;) {
        if (prof.s[i] < geo.s.back() - 1e-6) break;
        if (prof.v[i] > 0.05) {
          pinned = true;
          break;
        }
      }
    }
    double prof_t = static_cast<double>(prof.s.empty() ? 0 : prof.s.size() - 1) * DT;
    if ((pinned || prof_t > rem_t + 1e-9) && rem_t > 1e-6) {
      if (rest_of_into(traj, t_r, std::nullopt, geo)) slice_existing = true;
    }
  }
  if (slice_existing) {
    int n_rem = std::max(1, static_cast<int>(std::ceil(rem_t / DT)));
    prof.s.resize(static_cast<size_t>(n_rem + 1));
    prof.v.resize(static_cast<size_t>(n_rem + 1));
    prof.a.resize(static_cast<size_t>(n_rem + 1));
    for (int k = 0; k < n_rem; ++k) {
      auto arc = traj.arc_at(t_r + k * DT);
      prof.s[static_cast<size_t>(k)] = std::clamp(arc[0] - s_r, 0.0, geo.s.back());
      prof.v[static_cast<size_t>(k)] = arc[1];
      prof.a[static_cast<size_t>(k)] = arc[2];
    }
    prof.s.back() = geo.s.back();
    prof.v.back() = 0.0;
    prof.a.back() = 0.0;
  }
  double stop_yaw = kernels::wrap_angle(st.yaw + st.yaw_rate * std::abs(st.yaw_rate) / (2.0 * lim.yaw_acc));
  sc.hd.assign(prof.s.size(), stop_yaw);
  int n_yaw = yaw_profile_into(sc.hd, st.yaw, st.yaw_rate, lim);
  return pack_trajectory(t_r, geo, prof, {sc.oy.data(), static_cast<size_t>(n_yaw)},
                         {sc.ow.data(), static_cast<size_t>(n_yaw)}, geo.P.back(), false);
}

}  // namespace ironlark::traj
