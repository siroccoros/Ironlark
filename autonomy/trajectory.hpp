#pragma once
// Pure C++20 C2 cubic B-spline trajectory planner, timing & retiming engine for Ironlark.
// Direct port of autonomy/trajectory.py calling ironlark::kernels directly (zero Python/NumPy/ctypes).

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

#include "lio_map.hpp"
#include "math_kernels.hpp"

namespace ironlark::traj {

using kernels::Vec3;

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
  bool has_nominal = false;
  double nominal = 0.0;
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
// Small numerical helpers matching NumPy semantics exactly
// ============================================================================

// Single thread-local scratch arena for trajectory planning (zero transient heap allocs,
// single thread_local guard, and zero per-vector unwind landing pads).
struct TrajScratch {
  std::vector<Vec3> ctrl;
  std::vector<double> c_flat, spline_flat;
  std::vector<Vec3> P_all, D1_all, D2_all, P, D1, D2, chord, T, K;
  std::vector<double> s_raw, speed, comp, grad_c;
  std::vector<double> kappa_smooth, dk, dk_smooth, v_lim, v_lim2, k_norm, heading;
  std::vector<double> norm_m, acc_m, jerk_m, curv, orig_lat_v, a_r, v_r, d_r, t_lat, ts, tb, tk, aw, atw, s_shift;
  std::vector<Vec3> acc;
  std::vector<Vec3> poly2;
  std::vector<double> radii;
  std::vector<int> pushed;
  std::vector<size_t> order;
  std::vector<double> v_cap, hd, strongest, sh_acc, lg_acc;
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

inline double interp1(double x, const std::vector<double> &xp, const std::vector<double> &fp) {
  return interp1_ptr(x, xp.data(), fp.data(), xp.size());
}

inline Vec3 interp_vec3(double x, const std::vector<double> &xp, const std::vector<Vec3> &fp) {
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

inline void gradient_1d(const std::vector<double> &y, const std::vector<double> &x, std::vector<double> &out) {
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

inline std::pair<double, double> percentile_95_100_inplace(std::vector<double> &vals) {
  if (vals.empty()) return {0.0, 0.0};
  std::sort(vals.begin(), vals.end());
  double k = static_cast<double>(vals.size() - 1) * 0.95;
  size_t lo = static_cast<size_t>(std::floor(k));
  size_t hi = static_cast<size_t>(std::ceil(k));
  double p95 = vals[lo] + (vals[hi] - vals[lo]) * (k - static_cast<double>(lo));
  return {p95, vals.back()};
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

inline std::vector<Vec3> control_points(const std::vector<Vec3> &poly, const std::vector<double> &radii) {
  std::vector<Vec3> ctrl;
  control_points_into(poly, radii, ctrl);
  return ctrl;
}

inline int spline_points_flat(const std::vector<Vec3> &ctrl, std::vector<double> &out_flat) {
  if (ctrl.empty()) return 0;
  auto &sc = traj_scratch();
  int n_ctrl = static_cast<int>(ctrl.size());
  int max_pts = (n_ctrl + 2) * 400 + 2;
  sc.c_flat.resize(static_cast<size_t>(n_ctrl) * 3);
  for (int i = 0; i < n_ctrl; ++i) {
    sc.c_flat[i * 3 + 0] = ctrl[i][0];
    sc.c_flat[i * 3 + 1] = ctrl[i][1];
    sc.c_flat[i * 3 + 2] = ctrl[i][2];
  }
  if (static_cast<int>(out_flat.size()) < max_pts * 3) out_flat.resize(static_cast<size_t>(max_pts) * 3);
  return kernels::traj_spline_points(sc.c_flat.data(), n_ctrl, DS, out_flat.data(), max_pts);
}

inline std::vector<Vec3> spline_points(const std::vector<Vec3> &ctrl) {
  auto &sc = traj_scratch();
  int n = spline_points_flat(ctrl, sc.spline_flat);
  std::vector<Vec3> out(static_cast<size_t>(n));
  for (int i = 0; i < n; ++i) {
    out[i] = {sc.spline_flat[i * 3 + 0], sc.spline_flat[i * 3 + 1], sc.spline_flat[i * 3 + 2]};
  }
  return out;
}

inline Geometry point_geometry(const Vec3 &p) {
  Geometry g;
  g.P = {p};
  g.T = {{1.0, 0.0, 0.0}};
  g.K = {{0.0, 0.0, 0.0}};
  g.s = {0.0};
  g.kc = {0.0};
  return g;
}

inline Geometry geometry(const std::vector<Vec3> &ctrl) {
  if (ctrl.empty()) return point_geometry({0, 0, 0});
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
  if (P_all.empty()) return point_geometry(ctrl.back());
  P_all.push_back(ctrl.back());
  D1_all.push_back({0.0, 0.0, 0.0});
  D2_all.push_back({0.0, 0.0, 0.0});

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
  for (size_t i = 1; i < M; ++i)
    s_raw[i] = s_raw[i - 1] + kernels::v3_dist(P[i], P[i - 1]);
  if (s_raw.back() < 1e-6) return point_geometry(P.back());

  auto &speed = sc.speed;
  speed.resize(M);
  for (size_t i = 0; i < M; ++i)
    speed[i] = kernels::v3_norm(D1[i]);

  auto &comp = sc.comp;
  auto &grad_c = sc.grad_c;
  auto &chord = sc.chord;
  comp.resize(M);
  grad_c.resize(M);
  chord.resize(M);
  for (int k = 0; k < 3; ++k) {
    for (size_t i = 0; i < M; ++i)
      comp[i] = P[i][k];
    gradient_1d(comp, s_raw, grad_c);
    for (size_t i = 0; i < M; ++i)
      chord[i][k] = grad_c[i];
  }
  for (size_t i = 0; i < M; ++i) {
    double cn = std::max(kernels::v3_norm(chord[i]), 1e-12);
    chord[i] = kernels::v3_scale(chord[i], 1.0 / cn);
  }

  auto &T = sc.T;
  auto &K = sc.K;
  T.resize(M);
  K.resize(M);
  for (size_t i = 0; i < M; ++i) {
    if (speed[i] > 1e-3) {
      T[i] = kernels::v3_scale(D1[i], 1.0 / speed[i]);
    } else {
      T[i] = chord[i];
    }
    if (speed[i] > 1e-2) {
      double dt_dot = kernels::v3_dot(D2[i], T[i]);
      Vec3 perp = kernels::v3_sub(D2[i], kernels::v3_scale(T[i], dt_dot));
      double inv_s2 = 1.0 / (speed[i] * speed[i]);
      Vec3 kv = kernels::v3_scale(perp, inv_s2);
      double km = kernels::v3_norm(kv);
      if (km > 8.0) kv = kernels::v3_scale(kv, 8.0 / km);
      K[i] = kv;
    } else {
      K[i] = {0.0, 0.0, 0.0};
    }
  }

  Geometry g;
  double s_end = s_raw.back();
  g.s.reserve(static_cast<size_t>(std::ceil(s_end / DS)) + 2);
  for (double sv = 0.0; sv < s_end; sv += DS)
    g.s.push_back(sv);
  if (g.s.empty() || s_end - g.s.back() > 1e-6) g.s.push_back(s_end);

  const size_t N = g.s.size();
  g.P.resize(N);
  g.T.resize(N);
  g.K.resize(N);
  g.kc.assign(N, 0.0);
  size_t cursor = 0;
  for (size_t i = 0; i < N; ++i) {
    double sv = g.s[i];
    while (cursor + 1 < M - 1 && s_raw[cursor + 1] < sv)
      ++cursor;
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
    if (speed[idx] < 1e-6) {
      double target_s = s_raw[idx];
      size_t best_j = 0;
      double best_d = std::abs(g.s[0] - target_s);
      for (size_t j = 1; j < N; ++j) {
        double d = std::abs(g.s[j] - target_s);
        if (d < best_d) {
          best_d = d;
          best_j = j;
        }
      }
      g.kc[best_j] = 1e3;
    }
  }
  return g;
}

// ============================================================================
// MapView
// ============================================================================

class MapView {
public:
  std::shared_ptr<const nav::OccupancyMap> map;
  std::pair<double, double> band{1.5, 3.25};

  explicit MapView(nav::OccupancyMap m, std::pair<double, double> b = {1.5, 3.25})
      : map(std::make_shared<const nav::OccupancyMap>(std::move(m))), band(b) {
    map->inflated_obstacles();  // ensure inflated cache is built once
  }

  explicit MapView(std::shared_ptr<const nav::OccupancyMap> m, std::pair<double, double> b = {1.5, 3.25})
      : map(std::move(m)), band(b) {
    if (map) map->inflated_obstacles();
  }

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

inline int first_collision(const MapView &view, const std::vector<Vec3> &pts, bool allow_unknown = true) {
  if (pts.empty()) return -1;
  thread_local std::vector<double> flat;
  flat.resize(pts.size() * 3);
  for (size_t i = 0; i < pts.size(); ++i) {
    flat[i * 3 + 0] = pts[i][0];
    flat[i * 3 + 1] = pts[i][1];
    flat[i * 3 + 2] = pts[i][2];
  }
  const auto &occ = *view.map;
  return kernels::traj_first_collision(occ.grid.data(), occ.inflated_obstacles().data(), occ.nx, occ.ny, occ.nz,
                                       occ.origin.data(), occ.resolution, flat.data(), static_cast<int>(pts.size()),
                                       allow_unknown ? 1 : 0);
}

// ============================================================================
// Speed & Yaw Profiling
// ============================================================================

inline bool speed_limits_into(const MapView *view, const std::vector<Vec3> &P, const std::vector<Vec3> & /*T*/,
                              const std::vector<Vec3> &K, const std::vector<double> &s, const std::vector<double> &kc,
                              const Limits &lim, bool allow_unknown, std::vector<double> &v) {
  auto &sc = traj_scratch();
  const size_t N = s.size();
  auto &kappa_smooth = sc.kappa_smooth;
  kappa_smooth.resize(N);
  v.assign(N, lim.v_max);
  for (size_t i = 0; i < N; ++i) {
    kappa_smooth[i] = kernels::v3_norm(K[i]);
    double kappa = std::max(kappa_smooth[i], kc[i]);
    v[i] = std::min(v[i], std::sqrt(lim.a_lat / std::max(kappa, 1e-6)));
  }
  if (N > 2) {
    auto &dk = sc.dk;
    gradient_1d(kappa_smooth, s, dk);
    for (double &d : dk)
      d = std::abs(d);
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
      double clr = view->clearance_pt(P[i]);
      v[i] = std::min(v[i], lim.clear_v0 + lim.clear_gain * std::max(0.0, clr - 1.05));
    }
  }
  bool horizon_limited = false;
  if (view != nullptr && allow_unknown) {
    int first_unk = -1;
    for (size_t i = 0; i < N; ++i) {
      if (s[i] >= 1.0 && !view->is_known_free_pt(P[i])) {
        first_unk = static_cast<int>(i);
        break;
      }
    }
    if (first_unk >= 0) {
      double s_u = s[static_cast<size_t>(first_unk)];
      for (size_t i = 0; i < N; ++i) {
        if (s[i] < s_u) {
          double cap = std::sqrt(lim.v_unknown * lim.v_unknown + 2.0 * 0.75 * lim.a_brake * std::max(0.0, s_u - s[i]));
          if (cap < v[i] - 1e-6) horizon_limited = true;
          v[i] = std::min(v[i], cap);
        } else {
          v[i] = std::min(v[i], lim.v_unknown);
        }
      }
    }
  }
  for (double &vi : v)
    vi = std::max(vi, 0.05);
  return horizon_limited;
}

inline std::pair<std::vector<double>, bool> speed_limits(const MapView *view, const std::vector<Vec3> &P,
                                                         const std::vector<Vec3> &T, const std::vector<Vec3> &K,
                                                         const std::vector<double> &s, const std::vector<double> &kc,
                                                         const Limits &lim, bool allow_unknown = true) {
  std::vector<double> v;
  bool h = speed_limits_into(view, P, T, K, s, kc, lim, allow_unknown, v);
  return {std::move(v), h};
}

inline Profile speed_profile(const std::vector<double> &s_grid, const std::vector<double> &v_lim, double v0, double a0,
                             const Limits &lim, const std::vector<double> *kappa = nullptr) {
  Profile prof;
  if (s_grid.empty() || s_grid.back() < 1e-4) {
    prof.s = {0.0};
    prof.v = {0.0};
    prof.a = {0.0};
    return prof;
  }
  const int max_steps = static_cast<int>(600.0 / DT) + 2;
  thread_local std::vector<double> os, ov, oa;
  if (static_cast<int>(os.size()) < max_steps) {
    os.resize(max_steps);
    ov.resize(max_steps);
    oa.resize(max_steps);
  }
  int n = kernels::traj_speed_profile(s_grid.data(), v_lim.data(), kappa ? kappa->data() : nullptr,
                                      static_cast<int>(s_grid.size()), v0, a0, lim.a_acc, lim.a_brake, lim.jerk, DT, DS,
                                      os.data(), ov.data(), oa.data(), max_steps);
  prof.s.assign(os.begin(), os.begin() + n);
  prof.v.assign(ov.begin(), ov.begin() + n);
  prof.a.assign(oa.begin(), oa.begin() + n);
  return prof;
}

inline std::pair<std::vector<double>, std::vector<double>> yaw_profile(const std::vector<double> &heading, double yaw0,
                                                                       double rate0, const Limits &lim,
                                                                       int hold_after) {
  const int max_steps = static_cast<int>(heading.size()) + static_cast<int>(30.0 / DT) + 4;
  thread_local std::vector<double> oy, ow;
  if (static_cast<int>(oy.size()) < max_steps) {
    oy.resize(max_steps);
    ow.resize(max_steps);
  }
  int n = kernels::traj_yaw_profile(heading.data(), static_cast<int>(heading.size()), yaw0, rate0, lim.yaw_rate,
                                    lim.yaw_acc, DT, hold_after, oy.data(), ow.data(), max_steps);
  return {{oy.begin(), oy.begin() + n}, {ow.begin(), ow.begin() + n}};
}

// ============================================================================
// Trajectory
// ============================================================================

struct Trajectory {
  double t0 = 0.0;
  std::vector<Vec3> P, T, K;
  std::vector<double> s, kc;
  std::vector<double> ps, pv, pa;
  std::vector<double> yaw, yaw_rate;
  Vec3 goal{0, 0, 0};
  bool horizon_limited = false;
  double cruise_saved_s = 0.0;
  std::vector<Vec3> poly;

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

  std::vector<Vec3> remaining_points(double t, double spacing = 0.25) const {
    double s0 = arc_at(t)[0];
    if (s.size() <= 1 || s0 > s.back() + 1e-9) return {P.back()};
    std::vector<Vec3> out;
    out.reserve(static_cast<size_t>((s.back() - s0) / spacing) + 2);
    for (double sv = s0; sv <= s.back() + 1e-9; sv += spacing) {
      out.push_back(interp_vec3(sv, s, P));
    }
    if (out.empty()) out.push_back(P.back());
    return out;
  }

  double remaining_length(double t) const { return s.empty() ? 0.0 : (s.back() - arc_at(t)[0]); }
};

inline std::shared_ptr<Trajectory> rest(double t0, const Vec3 &p, double yaw) {
  auto tr = std::make_shared<Trajectory>();
  tr->t0 = t0;
  tr->P = {p};
  tr->T = {{std::cos(yaw), std::sin(yaw), 0.0}};
  tr->K = {{0.0, 0.0, 0.0}};
  tr->s = {0.0};
  tr->kc = {0.0};
  tr->ps = {0.0};
  tr->pv = {0.0};
  tr->pa = {0.0};
  tr->yaw = {kernels::wrap_angle(yaw)};
  tr->yaw_rate = {0.0};
  tr->goal = p;
  return tr;
}

// ============================================================================
// Adaptive faster-cruise profiles (when lim.has_nominal == true)
// ============================================================================

inline std::optional<Profile> cruise_profile(double length, double speed, double accel, double jerk, double initial,
                                             double final_v = 0.0) {
  auto ticks = [&](double delta) -> int {
    if (delta <= 0.0) return 1;
    double d1 = kernels::kPi * delta / (2.0 * accel);
    double d2 = kernels::kPi * std::sqrt(delta / (2.0 * jerk));
    return std::max(1, static_cast<int>(std::ceil(std::max(d1, d2) / DT)));
  };
  int up = ticks(speed - initial);
  int down = ticks(speed - final_v);
  double area = length / DT - 0.5 * (initial * up + final_v * down);
  int coast = std::max(0, static_cast<int>(std::ceil(area / speed - 0.5 * (up + down))));
  double peak = area / (coast + 0.5 * (up + down));
  if (peak <= std::max(initial, final_v)) return std::nullopt;

  Profile out;
  size_t total = static_cast<size_t>(up + coast + down + 1);
  out.s.resize(total);
  out.v.resize(total);
  out.a.resize(total);
  const double w0 = kernels::kPi / (up * DT);
  const double sc0 = 0.5 * (peak - initial);
  const double s0_end = initial * (up * DT) + sc0 * (up * DT - std::sin(w0 * up * DT) / w0);
  size_t pos = 0;
  for (int i = 0; i < up; ++i) {
    double t = i * DT;
    out.s[pos] = initial * t + sc0 * (t - std::sin(w0 * t) / w0);
    out.v[pos] = initial + sc0 * (1.0 - std::cos(w0 * t));
    out.a[pos] = sc0 * w0 * std::sin(w0 * t);
    ++pos;
  }
  for (int i = 0; i < coast; ++i) {
    out.s[pos] = s0_end + peak * DT * i;
    out.v[pos] = peak;
    out.a[pos] = 0.0;
    ++pos;
  }
  const double w1 = kernels::kPi / (down * DT);
  const double sc1 = 0.5 * (peak - final_v);
  for (int i = down; i >= 0; --i) {
    double t = i * DT;
    out.s[pos] = length - (final_v * t + sc1 * (t - std::sin(w1 * t) / w1));
    out.v[pos] = final_v + sc1 * (1.0 - std::cos(w1 * t));
    out.a[pos] = -(sc1 * w1 * std::sin(w1 * t));
    ++pos;
  }
  return out;
}

struct Loads {
  double norm95, norm100;
  double acc95, acc100;
  double jerk95, jerk100;
};

inline Loads compute_loads(const std::vector<double> &s, const std::vector<Vec3> &T, const std::vector<Vec3> &K,
                           const Profile &prof) {
  auto &sc = traj_scratch();
  const size_t n = prof.s.size();
  sc.norm_m.resize(n);
  sc.acc_m.resize(n);
  sc.jerk_m.resize(n > 1 ? n - 1 : 0);
  sc.acc.resize(n);
  for (size_t i = 0; i < n; ++i) {
    Vec3 tan = interp_vec3(prof.s[i], s, T);
    double tn = std::max(1e-12, kernels::v3_norm(tan));
    tan = kernels::v3_scale(tan, 1.0 / tn);
    Vec3 kv = interp_vec3(prof.s[i], s, K);
    Vec3 nrm = kernels::v3_scale(kv, prof.v[i] * prof.v[i]);
    sc.acc[i] = kernels::v3_add(kernels::v3_scale(tan, prof.a[i]), nrm);
    sc.norm_m[i] = kernels::v3_norm(nrm);
    sc.acc_m[i] = kernels::v3_norm(sc.acc[i]);
  }
  for (size_t i = 0; i + 1 < n; ++i) {
    sc.jerk_m[i] = kernels::v3_norm(kernels::v3_sub(sc.acc[i + 1], sc.acc[i])) / DT;
  }
  auto [n95, n100] = percentile_95_100_inplace(sc.norm_m);
  auto [a95, a100] = percentile_95_100_inplace(sc.acc_m);
  auto [j95, j100] = percentile_95_100_inplace(sc.jerk_m);
  return {n95, n100, a95, a100, j95, j100};
}

inline std::optional<Profile> faster_profile(const std::vector<Vec3> &P, const std::vector<Vec3> &T,
                                             const std::vector<Vec3> &K, const std::vector<double> &s,
                                             const std::vector<double> &kc, const MapView *view, const Limits &lim,
                                             const Profile &reference) {
  if (!view || !lim.has_nominal || s.back() < 8.0 || reference.v[0] >= lim.v_max) return std::nullopt;
  for (const auto &t : T)
    if (std::abs(t[2]) > 0.1) return std::nullopt;

  size_t end = s.size() - 1;
  for (size_t i = 0; i < P.size(); ++i) {
    if (view->is_blocked_pt(P[i], false)) {
      end = i;
      break;
    }
  }
  auto &sc = traj_scratch();
  auto &bounds = sc.v_lim2;
  speed_limits_into(view, P, T, K, s, kc, lim, true, bounds);
  double max_b = *std::max_element(bounds.begin(), bounds.end());
  if (s[end] < 8.0 || max_b <= lim.nominal) return std::nullopt;

  // Approach profile before a bend
  auto try_approach = [&]() -> std::optional<Profile> {
    if (reference.v[0] >= lim.nominal || s[end] < 6.0 || bounds[0] < lim.nominal) return std::nullopt;
    auto &curv = sc.curv;
    curv.resize(K.size());
    int turn_idx = -1;
    for (size_t i = 0; i < K.size(); ++i) {
      curv[i] = kernels::v3_norm(K[i]);
      if (turn_idx < 0 && (bounds[i] <= lim.nominal || curv[i] > 0.06)) turn_idx = static_cast<int>(i);
    }
    if (turn_idx < 0 || s[turn_idx] < 5.0) return std::nullopt;
    double join = std::min(s[end], s[turn_idx] + 0.5);
    size_t k =
        static_cast<size_t>(std::lower_bound(reference.s.begin(), reference.s.end(), join) - reference.s.begin());
    if (k >= reference.s.size() || reference.s[k] >= s[end] || reference.s[k] > 14.0 || reference.v[k] < 0.5)
      return std::nullopt;
    Loads loads = compute_loads(s, T, K, reference);
    double accel = std::min({lim.a_acc, lim.a_brake, loads.acc95});
    if (accel < 0.1) return std::nullopt;
    double j_eff = 0.8 * lim.jerk;
    auto &orig_lat_v = sc.orig_lat_v;
    orig_lat_v.resize(s.size());
    for (size_t i = 0; i < s.size(); ++i) {
      double vi = interp1(s[i], reference.s, reference.v);
      orig_lat_v[i] = curv[i] * vi * vi;
    }
    auto [orig_lat95, orig_lat100] = percentile_95_100_inplace(orig_lat_v);

    int up = std::max(1, static_cast<int>(std::ceil((accel - reference.a[0]) / (j_eff * DT))));
    int down = std::max(1, static_cast<int>(std::ceil((accel + reference.a[k]) / (j_eff * DT))));
    int ramp = static_cast<int>(std::ceil(accel / (j_eff * DT)));
    int n_lo = up + down + 2 * ramp;
    int n_hi = static_cast<int>(k) - 4;
    int valid_seen = 0;
    for (int n_cur = n_lo; n_cur < n_hi; ++n_cur) {
      int mid = static_cast<int>(
          std::llround(0.5 * (n_cur + 0.5 * (up - down) + (reference.v[k] - reference.v[0]) / (accel * DT))));
      mid = std::clamp(mid, up + ramp, n_cur - ramp - down);
      auto pulse = [&](int rise, int e) -> std::pair<double, double> {
        double fe = static_cast<double>(e - ramp);
        double ed = static_cast<double>(e);
        double rd = static_cast<double>(rise);
        return {0.5 * (fe + ed - rd), (ed * ed + fe * ed + fe * fe - rd * rd) / 6.0};
      };
      auto [area, moment] = pulse(up, mid);
      auto [tail_a, rev_m] = pulse(down, n_cur - mid);
      double dv = (reference.v[k] - reference.v[0]) / DT - 0.5 * (reference.a[0] * up + reference.a[k] * down);
      double ds_v = (reference.s[k] / DT - n_cur * reference.v[0]) / DT -
                    0.5 * reference.a[0] * up * (n_cur - up / 3.0) - reference.a[k] * down * down / 6.0;
      double lever = rev_m / tail_a;
      double high = (ds_v - lever * dv) / ((n_cur - lever) * area - moment);
      double low = (dv - high * area) / tail_a;
      if (!(high > 0.0 && high <= accel && low < 0.0 && low >= -accel &&
            std::abs(high - reference.a[0]) <= up * j_eff * DT && std::abs(low - reference.a[k]) <= down * j_eff * DT))
        continue;
      if (valid_seen >= 12) break;
      bool take = (valid_seen % 2 == 0);
      ++valid_seen;
      if (!take) continue;

      const double knots[7] = {0.0,
                               static_cast<double>(up),
                               static_cast<double>(mid - ramp),
                               static_cast<double>(mid),
                               static_cast<double>(mid + ramp),
                               static_cast<double>(n_cur - down),
                               static_cast<double>(n_cur)};
      const double kvals[7] = {reference.a[0], high, high, 0.0, low, low, reference.a[k]};
      auto &a_r = sc.a_r;
      auto &v_r = sc.v_r;
      auto &d_r = sc.d_r;
      a_r.resize(static_cast<size_t>(n_cur + 1));
      v_r.resize(static_cast<size_t>(n_cur + 1));
      d_r.resize(static_cast<size_t>(n_cur + 1));
      v_r[0] = reference.v[0];
      d_r[0] = 0.0;
      double vmax = v_r[0], vmin = v_r[0];
      for (int t = 0; t <= n_cur; ++t)
        a_r[t] = interp1_ptr(static_cast<double>(t), knots, kvals, 7);
      for (int t = 0; t < n_cur; ++t) {
        v_r[t + 1] = v_r[t] + (a_r[t + 1] + a_r[t]) * (DT * 0.5);
        d_r[t + 1] = d_r[t] + (v_r[t + 1] + v_r[t]) * (DT * 0.5) - (a_r[t + 1] - a_r[t]) * (DT * DT / 12.0);
        vmax = std::max(vmax, v_r[t + 1]);
        vmin = std::min(vmin, v_r[t + 1]);
      }
      if (vmax < std::max(lim.nominal, 2.5) || vmin < 0.0) continue;
      bool b_ok = true;
      for (size_t t = 0; t < d_r.size(); ++t) {
        if (v_r[t] > interp1(d_r[t], s, bounds) + 1e-8) {
          b_ok = false;
          break;
        }
      }
      if (!b_ok) continue;
      for (size_t i = 0; i < s.size() && s[i] <= reference.s[k]; ++i) {
        if (interp1(s[i], d_r, v_r) > bounds[i] + 1e-8) {
          b_ok = false;
          break;
        }
      }
      if (!b_ok) continue;
      Profile trial;
      size_t tot = (d_r.size() - 1) + (reference.s.size() - k);
      trial.s.reserve(tot);
      trial.v.reserve(tot);
      trial.a.reserve(tot);
      trial.s.insert(trial.s.end(), d_r.begin(), d_r.end() - 1);
      trial.s.insert(trial.s.end(), reference.s.begin() + static_cast<ptrdiff_t>(k), reference.s.end());
      trial.v.insert(trial.v.end(), v_r.begin(), v_r.end() - 1);
      trial.v.insert(trial.v.end(), reference.v.begin() + static_cast<ptrdiff_t>(k), reference.v.end());
      trial.a.insert(trial.a.end(), a_r.begin(), a_r.end() - 1);
      trial.a.insert(trial.a.end(), reference.a.begin() + static_cast<ptrdiff_t>(k), reference.a.end());
      Loads nl = compute_loads(s, T, K, trial);
      auto &t_lat = sc.t_lat;
      t_lat.resize(s.size());
      for (size_t i = 0; i < s.size(); ++i) {
        double vi = interp1(s[i], trial.s, trial.v);
        t_lat[i] = curv[i] * vi * vi;
      }
      auto [t_lat95, t_lat100] = percentile_95_100_inplace(t_lat);
      if (t_lat95 <= orig_lat95 + 1e-8 && t_lat100 <= orig_lat100 + 1e-8 && nl.norm100 <= loads.norm100 + 1e-8 &&
          nl.acc95 <= loads.acc95 + 1e-8 && nl.acc100 <= loads.acc100 + 1e-8 && nl.jerk95 <= loads.jerk95 + 1e-8 &&
          nl.jerk100 <= loads.jerk100 + 1e-8) {
        return trial;
      }
    }
    return std::nullopt;
  };

  if (auto ap = try_approach()) return ap;
  if (std::abs(reference.a[0]) > 1e-8) return std::nullopt;

  Loads loads = compute_loads(s, T, K, reference);
  double accel = std::min({lim.a_acc, lim.a_brake, loads.acc95});
  double jerk = std::min(0.8 * lim.jerk, loads.jerk95);
  if (accel < 0.1 || jerk < 0.1) return std::nullopt;

  std::optional<Profile> tail;
  double final_v = 0.0;
  if (end < s.size() - 1) {
    if (s.back() - s[end] < 3.0) return std::nullopt;
    final_v = std::min(bounds[end], lim.v_unknown);
    auto &ts = sc.ts;
    auto &tb = sc.tb;
    auto &tk = sc.tk;
    ts.clear();
    tb.clear();
    tk.clear();
    ts.reserve(s.size() - end);
    tb.reserve(s.size() - end);
    tk.reserve(s.size() - end);
    for (size_t i = end; i < s.size(); ++i) {
      ts.push_back(s[i] - s[end]);
      tb.push_back(bounds[i]);
      tk.push_back(kernels::v3_norm(K[i]));
    }
    tail = speed_profile(ts, tb, final_v, 0.0, lim, &tk);
  }

  const double peaks[3] = {lim.v_max, 2.5, 2.0};
  for (double peak : peaks) {
    if (peak <= std::max(lim.nominal, reference.v[0]) || peak > lim.v_max) continue;
    auto cp = cruise_profile(s[end], peak, accel, jerk, reference.v[0], final_v);
    if (!cp) continue;
    Profile trial = std::move(*cp);
    if (tail) {
      trial.s.pop_back();
      trial.v.pop_back();
      trial.a.pop_back();
      for (size_t i = 0; i < tail->s.size(); ++i) {
        trial.s.push_back(tail->s[i] + s[end]);
        trial.v.push_back(tail->v[i]);
        trial.a.push_back(tail->a[i]);
      }
    }
    if (trial.v.size() >= reference.v.size()) continue;
    if (*std::max_element(trial.v.begin(), trial.v.end()) <= lim.nominal) continue;
    bool ok = true;
    for (size_t i = 0; i < s.size(); ++i) {
      if (interp1(s[i], trial.s, trial.v) > bounds[i] + 1e-8) {
        ok = false;
        break;
      }
    }
    if (!ok) continue;
    for (size_t i = 0; i < trial.s.size(); ++i) {
      if (trial.v[i] > interp1(trial.s[i], s, bounds) + 1e-8) {
        ok = false;
        break;
      }
    }
    if (!ok) continue;
    Loads nl = compute_loads(s, T, K, trial);
    if (nl.norm95 <= loads.norm95 + 1e-8 && nl.norm100 <= loads.norm100 + 1e-8 && nl.acc95 <= loads.acc95 + 1e-8 &&
        nl.acc100 <= loads.acc100 + 1e-8 && nl.jerk95 <= loads.jerk95 + 1e-8 && nl.jerk100 <= loads.jerk100 + 1e-8) {
      return trial;
    }
  }
  return std::nullopt;
}

inline std::pair<std::vector<double>, std::vector<double>> headings(
    const std::vector<Vec3> &P, const std::vector<Vec3> &T, const std::vector<double> &s, const std::vector<double> &ps,
    double yaw0, double rate0, const Limits &lim, double lookahead_m = 2.5) {
  auto &sc = traj_scratch();
  auto &heading = sc.heading;
  double max_flat = 0.0;
  for (const auto &t : T)
    max_flat = std::max(max_flat, std::hypot(t[0], t[1]));
  if (s.size() <= 1 || max_flat < 0.3) {
    heading.assign(1, yaw0);
    return yaw_profile(heading, yaw0, rate0, lim, 1);
  }
  const size_t N = ps.size();
  heading.resize(N);
  int hold_after = static_cast<int>(N);
  const double s_end = s.back();
  for (size_t i = 0; i < N; ++i) {
    Vec3 p = interp_vec3(ps[i], s, P);
    double s_la = std::min(s_end, ps[i] + lookahead_m);
    Vec3 pla = interp_vec3(s_la, s, P);
    double lx = pla[0] - p[0], ly = pla[1] - p[1];
    double dist_la = std::hypot(lx, ly);
    if (dist_la >= 0.45) {
      heading[i] = std::atan2(ly, lx);
    } else {
      auto it = std::lower_bound(s.begin(), s.end(), ps[i]);
      size_t idx = std::min(s.size() - 1, static_cast<size_t>(it - s.begin()));
      heading[i] = std::atan2(T[idx][1], T[idx][0]);
    }
    if (hold_after == static_cast<int>(N) && (s_end - ps[i]) < 0.6) {
      hold_after = static_cast<int>(i);
    }
  }
  double target_hold = (hold_after > 0) ? heading[std::min(N - 1, static_cast<size_t>(hold_after - 1))] : yaw0;
  for (size_t i = static_cast<size_t>(hold_after); i < N; ++i)
    heading[i] = target_hold;
  return yaw_profile(heading, yaw0, rate0, lim, static_cast<int>(N));
}

inline std::shared_ptr<Trajectory> timed(double t0, Geometry geo, const MapView *view, const Limits &lim,
                                         const State &start, bool allow_unknown,
                                         std::optional<Vec3> goal = std::nullopt, std::vector<Vec3> poly = {},
                                         bool check_feasible = false) {
  auto &sc = traj_scratch();
  double vt0 = (geo.s.size() > 1) ? kernels::v3_dot(start.v, geo.T[0]) : 0.0;
  double at0 = (geo.s.size() > 1) ? kernels::v3_dot(start.a, geo.T[0]) : 0.0;
  Limits normal = lim;
  if (lim.has_nominal) normal.v_max = lim.nominal;
  bool horizon = speed_limits_into(view, geo.P, geo.T, geo.K, geo.s, geo.kc, normal, allow_unknown, sc.v_lim);

  auto &k_norm = sc.k_norm;
  k_norm.resize(geo.K.size());
  for (size_t i = 0; i < geo.K.size(); ++i)
    k_norm[i] = kernels::v3_norm(geo.K[i]);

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

  Profile prof = speed_profile(geo.s, sc.v_lim, std::max(0.0, vt0), at0, lim, &k_norm);
  if (check_feasible && prof.s.size() >= 2) {
    for (size_t i = prof.s.size() - 1; i-- > 0;) {
      if (prof.s[i] < geo.s.back() - 1e-6) break;
      if (prof.v[i] > 0.05) return nullptr;
    }
  }
  auto [yaw, yaw_rate] = headings(geo.P, geo.T, geo.s, prof.s, start.yaw, start.yaw_rate, lim);

  double cruise_saved_s = 0.0;
  if (lim.has_nominal) {
    if (auto faster = faster_profile(geo.P, geo.T, geo.K, geo.s, geo.kc, view, lim, prof)) {
      auto [ty, tw] = headings(geo.P, geo.T, geo.s, faster->s, start.yaw, start.yaw_rate, lim);
      sc.aw.resize(yaw_rate.size());
      sc.atw.resize(tw.size());
      for (size_t i = 0; i < yaw_rate.size(); ++i)
        sc.aw[i] = std::abs(yaw_rate[i]);
      for (size_t i = 0; i < tw.size(); ++i)
        sc.atw[i] = std::abs(tw[i]);
      auto [aw95, aw100] = percentile_95_100_inplace(sc.aw);
      auto [atw95, atw100] = percentile_95_100_inplace(sc.atw);
      if (ty.size() <= yaw.size() && atw95 <= aw95 && atw100 <= aw100) {
        cruise_saved_s = static_cast<double>(prof.s.size() - faster->s.size()) * DT;
        prof = std::move(*faster);
        yaw = std::move(ty);
        yaw_rate = std::move(tw);
      }
    }
  }

  auto tr = std::make_shared<Trajectory>();
  tr->t0 = t0;
  tr->P = std::move(geo.P);
  tr->T = std::move(geo.T);
  tr->K = std::move(geo.K);
  tr->s = std::move(geo.s);
  tr->kc = std::move(geo.kc);
  tr->ps = std::move(prof.s);
  tr->pv = std::move(prof.v);
  tr->pa = std::move(prof.a);
  tr->yaw = std::move(yaw);
  tr->yaw_rate = std::move(yaw_rate);
  tr->goal = goal.value_or(tr->P.back());
  tr->horizon_limited = horizon;
  tr->cruise_saved_s = cruise_saved_s;
  tr->poly = std::move(poly);
  return tr;
}

inline std::optional<Geometry> rest_of(const Trajectory &traj, double t_r,
                                       std::optional<double> s_stop_opt = std::nullopt) {
  double s_r = traj.arc_at(t_r)[0];
  double s_stop = s_stop_opt.value_or(traj.s.back());
  if (traj.s.back() - s_r < 1e-3) return std::nullopt;
  auto [p_r, tan_r, k_r] = traj.geo(s_r);
  Geometry g;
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
  if (g.s.size() <= 1) return std::nullopt;
  return g;
}

inline bool cruise_clear(const Trajectory &traj, double t_r, const MapView &view, const Limits &lim) {
  if (traj.cruise_saved_s <= 0.0 || !lim.has_nominal) return false;
  double start = traj.arc_at(t_r)[0];
  bool any_fast = false;
  double last = start;
  for (size_t i = 0; i < traj.ps.size(); ++i) {
    if (traj.ps[i] >= start && traj.pv[i] > lim.nominal) {
      any_fast = true;
      last = traj.ps[i];
    }
  }
  if (!any_fast) return false;
  for (size_t i = 0; i < traj.s.size(); ++i) {
    if (traj.s[i] >= start && traj.s[i] <= last + DS) {
      if (view.is_blocked_pt(traj.P[i], false)) return false;
    }
  }
  auto &sc = traj_scratch();
  auto &s_shift = sc.s_shift;
  s_shift.resize(traj.s.size());
  for (size_t i = 0; i < traj.s.size(); ++i)
    s_shift[i] = traj.s[i] - start;
  auto &bounds = sc.v_lim;
  speed_limits_into(&view, traj.P, traj.T, traj.K, s_shift, traj.kc, lim, true, bounds);
  for (size_t i = 0; i < traj.ps.size(); ++i) {
    if (traj.ps[i] >= start && traj.pv[i] > lim.nominal) {
      if (traj.pv[i] > interp1(traj.ps[i], traj.s, bounds) + 1e-8) return false;
    }
  }
  for (size_t i = 0; i < traj.s.size(); ++i) {
    if (traj.s[i] >= start && traj.s[i] <= last + DS) {
      if (interp1(traj.s[i], traj.ps, traj.pv) > bounds[i] + 1e-8) return false;
    }
  }
  return true;
}

inline std::shared_ptr<Trajectory> retime(const Trajectory &traj, double t_r, const MapView &view, const Limits &lim,
                                          bool allow_unknown = true) {
  State start = traj.sample(t_r);
  auto geo = rest_of(traj, t_r);
  if (!geo) {
    return (kernels::v3_norm(start.v) < 1e-3) ? rest(t_r, start.p, start.yaw) : nullptr;
  }
  return timed(t_r, std::move(*geo), &view, lim, start, allow_unknown, traj.goal, traj.poly, true);
}

inline std::shared_ptr<Trajectory> build(const std::vector<Vec3> &poly, const State &start, const MapView *view,
                                         const Limits &lim, double t0, bool allow_unknown = true,
                                         std::optional<Vec3> goal = std::nullopt) {
  if (poly.empty()) return rest(t0, start.p, start.yaw);
  std::vector<Vec3> pts;
  pts.reserve(poly.size());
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
    const double factors[5] = {1.0, 1.65, 2.4, 0.6, 0.35};
    for (double f : factors) {
      double L = std::min(L_des * f, 0.5 * first_norm);
      if (L > 0.05) {
        bool dup = false;
        for (int li = 0; li < n_leads; ++li) {
          if (lead_options[li] && std::abs(*lead_options[li] - L) < 1e-12) {
            dup = true;
            break;
          }
        }
        if (!dup) lead_options[n_leads++] = L;
      }
    }
  }
  if (n_leads == 0) lead_options[n_leads++] = std::nullopt;

  auto &sc = traj_scratch();
  auto &poly2 = sc.poly2;
  auto &radii = sc.radii;
  auto &pushed = sc.pushed;
  auto &ctrl = sc.ctrl;
  auto &order = sc.order;

  for (int li = 0; li < n_leads; ++li) {
    const auto &lead_opt = lead_options[li];
    poly2.clear();
    if (lead_opt) {
      Vec3 lead_pt = kernels::v3_add(start.p, kernels::v3_scale(u, *lead_opt));
      bool skip_first = false;
      if (pts.size() >= 3 && kernels::v3_dist(pts[1], lead_pt) < 1.3 && view != nullptr) {
        int steps = std::max(3, static_cast<int>(kernels::v3_dist(pts[2], lead_pt) / 0.15) + 2);
        if (!view->any_blocked_segment(lead_pt, pts[2], steps, allow_unknown)) skip_first = true;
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
      int hit = -1;
      if (view != nullptr) {
        int n_sp = spline_points_flat(ctrl, sc.spline_flat);
        if (n_sp > 0) {
          const auto &occ = *view->map;
          hit = kernels::traj_first_collision(occ.grid.data(), occ.inflated_obstacles().data(), occ.nx, occ.ny, occ.nz,
                                              occ.origin.data(), occ.resolution, sc.spline_flat.data(), n_sp,
                                              allow_unknown ? 1 : 0);
          if (hit >= 0) {
            hit_pt = {sc.spline_flat[hit * 3 + 0], sc.spline_flat[hit * 3 + 1], sc.spline_flat[hit * 3 + 2]};
          }
        }
      }
      Geometry geo;
      if (hit < 0) {
        geo = geometry(ctrl);
        if (view != nullptr) {
          int hit2 = first_collision(*view, geo.P, allow_unknown);
          if (hit2 >= 0) {
            hit = hit2;
            hit_pt = geo.P[static_cast<size_t>(hit2)];
          }
        }
      }
      if (hit < 0) {
        if (speed0 > 0.35 && has_u && kernels::v3_dot(u, geo.T[0]) < 0.85) break;
        auto tr = timed(t0, std::move(geo), view, lim, start, allow_unknown, goal, {}, view != nullptr);
        if (tr && speed0 > 0.35) {
          size_t n = std::min(tr->ps.size(), static_cast<size_t>(2.0 / DT) + 1);
          auto &k_norm = sc.k_norm;
          k_norm.resize(tr->K.size());
          for (size_t i = 0; i < tr->K.size(); ++i)
            k_norm[i] = kernels::v3_norm(tr->K[i]);
          bool ok_lat = true;
          for (size_t i = 0; i < n; ++i) {
            double ki = interp1(tr->ps[i], tr->s, k_norm);
            if (ki * tr->pv[i] * tr->pv[i] > lim.a_lat + 1e-6) {
              ok_lat = false;
              break;
            }
          }
          if (!ok_lat) break;
        }
        if (tr) {
          tr->poly = std::move(pts);
          return tr;
        }
        break;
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
        for (size_t i = 1; i + 1 < radii.size(); ++i)
          if (radii[i] > 0.0) any_r = true;
        if (!any_r) break;
        radii.assign(poly2.size(), 0.0);
        continue;
      }

      const Vec3 &q = hit_pt;
      order.clear();
      for (size_t i = 1; i + 1 < poly2.size(); ++i)
        order.push_back(i);
      std::sort(order.begin(), order.end(),
                [&](size_t a, size_t b) { return kernels::v3_dist(poly2[a], q) < kernels::v3_dist(poly2[b], q); });

      bool adjusted = false;
      for (size_t i : order) {
        if (pushed[i] < 3 && radii[i] >= 0.7 && kernels::v3_dist(poly2[i], q) < 3.5) {
          const Vec3 &a_pt = poly2[i - 1];
          const Vec3 &v_pt = poly2[i];
          const Vec3 &b_pt = poly2[i + 1];
          Vec3 u_in = kernels::v3_sub(v_pt, a_pt);
          Vec3 u_out = kernels::v3_sub(b_pt, v_pt);
          double l_in = kernels::v3_norm(u_in), l_out = kernels::v3_norm(u_out);
          if (l_in > 0.8 && l_out > 0.8) {
            Vec3 inward = kernels::v3_sub(kernels::v3_scale(u_out, 1.0 / l_out), kernels::v3_scale(u_in, 1.0 / l_in));
            inward[2] = 0.0;
            double in_n = kernels::v3_norm(inward);
            if (in_n > 0.15) {
              const double steps_push[2] = {0.45, 0.25};
              for (double sp : steps_push) {
                Vec3 cand_v = kernels::v3_sub(v_pt, kernels::v3_scale(inward, sp / in_n));
                int n_in = std::max(3, static_cast<int>(l_in / 0.15) + 2);
                int n_out = std::max(3, static_cast<int>(l_out / 0.15) + 2);
                if (!view->any_blocked_segment(a_pt, cand_v, n_in, allow_unknown) &&
                    !view->any_blocked_segment(cand_v, b_pt, n_out, allow_unknown)) {
                  poly2[i] = cand_v;
                  pushed[i] += 1;
                  adjusted = true;
                  break;
                }
              }
              if (adjusted) break;
            }
          }
        }
      }
      if (adjusted) continue;

      bool shrunk = false;
      for (size_t i : order) {
        if (radii[i] > 0.0) {
          radii[i] = (radii[i] > 0.30) ? (radii[i] * 0.65) : 0.0;
          shrunk = true;
          break;
        }
      }
      if (!shrunk) break;
    }
  }
  return nullptr;
}

inline std::optional<Profile> turnaround_stop(const Profile &prof, const Limits &lim) {
  double v = prof.v[0], a = prof.a[0];
  double step = 0.8 * lim.jerk * DT;
  double min_a = *std::min_element(prof.a.begin(), prof.a.end());
  double peak = std::min(-min_a, lim.a_brake);
  if (peak <= 0.0 || a < -peak) return std::nullopt;
  const int N = static_cast<int>(prof.v.size());
  std::vector<double> strongest(static_cast<size_t>(N));
  for (int t = 0; t < N; ++t)
    strongest[t] = std::max(a - step * t, -peak);

  auto schedule = [&](int n) -> std::vector<double> {
    std::vector<double> out(static_cast<size_t>(n + 1));
    for (int t = 0; t <= n; ++t)
      out[t] = std::max(strongest[t], (t - n) * step);
    return out;
  };
  auto loss = [&](const std::vector<double> &acc) -> double {
    double sum = 0.0;
    for (size_t i = 1; i < acc.size(); ++i)
      sum += acc[i];
    return -DT * (sum + 0.5 * a);
  };

  int lo = std::max(1, static_cast<int>(std::ceil(-a / step)));
  int hi = N - 2;
  if (lo >= hi || loss(schedule(lo)) >= v || loss(schedule(hi)) < v) return std::nullopt;
  while (hi - lo > 1) {
    int mid = (lo + hi) / 2;
    if (loss(schedule(mid)) < v)
      lo = mid;
    else
      hi = mid;
  }
  auto sh = schedule(lo);
  sh.push_back(0.0);
  auto lg = schedule(hi);
  double sh_loss = loss(sh);
  double weight = (v - sh_loss) / (loss(lg) - sh_loss);
  Profile out;
  out.a.resize(lg.size());
  out.v.resize(lg.size());
  out.s.resize(lg.size());
  for (size_t i = 0; i < lg.size(); ++i)
    out.a[i] = sh[i] + weight * (lg[i] - sh[i]);
  out.v[0] = v;
  out.s[0] = 0.0;
  for (size_t i = 0; i + 1 < lg.size(); ++i) {
    out.v[i + 1] = out.v[i] + (out.a[i + 1] + out.a[i]) * (DT * 0.5);
  }
  out.v.back() = 0.0;
  for (size_t i = 0; i + 1 < lg.size(); ++i) {
    if (out.v[i] < 0.0) return std::nullopt;
    out.s[i + 1] = out.s[i] + (out.v[i + 1] + out.v[i]) * (DT * 0.5);
  }
  if (out.s.back() > prof.s.back()) return std::nullopt;
  return out;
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
  auto geo = rest_of(traj, t_r, std::min(traj.s.back(), s_r + 1.5 * s + 0.25));
  auto &sc = traj_scratch();
  Profile prof;
  bool slice_existing = false;
  if (!geo || geo->s.size() < 2) {
    if (rem_t <= 1e-6) return rest(t_r, st.p, st.yaw);
    auto [p0, t0_tan, k0] = traj.geo(s_r);
    Geometry g_tiny;
    g_tiny.P = {p0};
    g_tiny.T = {t0_tan};
    g_tiny.K = {k0};
    g_tiny.s = {0.0};
    g_tiny.kc = {0.0};
    if (traj.s.back() > s_r + 1e-7) {
      auto [pe, te, ke] = traj.geo(traj.s.back());
      g_tiny.P.push_back(pe);
      g_tiny.T.push_back(te);
      g_tiny.K.push_back(ke);
      g_tiny.s.push_back(traj.s.back() - s_r);
      g_tiny.kc.push_back(0.0);
    }
    geo = std::move(g_tiny);
    slice_existing = true;
  } else {
    auto &v_cap = sc.v_cap;
    v_cap.assign(geo->s.size(), v_r + 1.0);
    prof = speed_profile(geo->s, v_cap, v_r, a_r, lim);
    if (turnaround) {
      if (auto ts = turnaround_stop(prof, lim)) {
        prof = std::move(*ts);
        double end_s = prof.s.back();
        size_t idx = static_cast<size_t>(std::lower_bound(geo->s.begin(), geo->s.end(), end_s) - geo->s.begin());
        auto [pe, te, ke] = traj.geo(s_r + end_s);
        double kc_end = (idx < geo->kc.size()) ? geo->kc[idx] : 0.0;
        geo->P.resize(idx);
        geo->T.resize(idx);
        geo->K.resize(idx);
        geo->kc.resize(idx);
        geo->s.resize(idx);
        geo->P.push_back(pe);
        geo->T.push_back(te);
        geo->K.push_back(ke);
        geo->kc.push_back(kc_end);
        geo->s.push_back(end_s);
      }
    }
    bool pinned = false;
    if (prof.s.size() >= 2) {
      for (size_t i = prof.s.size() - 1; i-- > 0;) {
        if (prof.s[i] < geo->s.back() - 1e-6) break;
        if (prof.v[i] > 0.05) {
          pinned = true;
          break;
        }
      }
    }
    double prof_t = static_cast<double>(prof.s.empty() ? 0 : prof.s.size() - 1) * DT;
    if ((pinned || prof_t > rem_t + 1e-9) && rem_t > 1e-6) {
      if (auto geo_rem = rest_of(traj, t_r)) {
        geo = std::move(geo_rem);
        slice_existing = true;
      }
    }
  }
  if (slice_existing) {
    int n_rem = std::max(1, static_cast<int>(std::ceil(rem_t / DT)));
    prof.s.resize(static_cast<size_t>(n_rem + 1));
    prof.v.resize(static_cast<size_t>(n_rem + 1));
    prof.a.resize(static_cast<size_t>(n_rem + 1));
    for (int k = 0; k < n_rem; ++k) {
      auto arc = traj.arc_at(t_r + k * DT);
      prof.s[static_cast<size_t>(k)] = std::clamp(arc[0] - s_r, 0.0, geo->s.back());
      prof.v[static_cast<size_t>(k)] = arc[1];
      prof.a[static_cast<size_t>(k)] = arc[2];
    }
    prof.s.back() = geo->s.back();
    prof.v.back() = 0.0;
    prof.a.back() = 0.0;
  }
  double stop_yaw = kernels::wrap_angle(st.yaw + st.yaw_rate * std::abs(st.yaw_rate) / (2.0 * lim.yaw_acc));
  sc.hd.assign(prof.s.size(), stop_yaw);
  auto [y, w] = yaw_profile(sc.hd, st.yaw, st.yaw_rate, lim, static_cast<int>(prof.s.size()));

  auto tr = std::make_shared<Trajectory>();
  tr->t0 = t_r;
  tr->P = std::move(geo->P);
  tr->T = std::move(geo->T);
  tr->K = std::move(geo->K);
  tr->s = std::move(geo->s);
  tr->kc = std::move(geo->kc);
  tr->ps = std::move(prof.s);
  tr->pv = std::move(prof.v);
  tr->pa = std::move(prof.a);
  tr->yaw = std::move(y);
  tr->yaw_rate = std::move(w);
  tr->goal = tr->P.back();
  return tr;
}

}  // namespace ironlark::traj
