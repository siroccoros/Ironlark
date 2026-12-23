// Native C++20 supervisor controller for Ironlark:
// Records 10 Hz ground truth, enforces GPS-denied zones, exports collision geometry,
// drives the SmartCamera spring-arm spectator, and runs microsecond-accurate real-time pacing.

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#ifdef IRONLARK_INPROC_PLUGIN
#include <webots/inproc.h>
struct WbMouseState {
  double u, v, x, y, z;
  bool left, middle, right;
};
struct WbContactPoint {
  double point[3];
  int node_id;
};
enum WbSimulationMode {
  WB_SUPERVISOR_SIMULATION_MODE_PAUSE = 0,
  WB_SUPERVISOR_SIMULATION_MODE_REAL_TIME = 1,
  WB_SUPERVISOR_SIMULATION_MODE_FAST = 2
};
#else
#include <webots/keyboard.h>
#include <webots/mouse.h>
#include <webots/robot.h>
#include <webots/supervisor.h>
#endif

#include "../../autonomy/json_mini.hpp"
#include "../../sensing/shm_bus.hpp"
#include "../../sensing/mavlink_crc.hpp"

#ifdef IRONLARK_INPROC_PLUGIN
namespace {
static const WbInprocApi *g_inproc_api = nullptr;
static void *g_inproc_robot = nullptr;

inline double wb_robot_get_basic_time_step() {
  return g_inproc_api->get_basic_time_step(g_inproc_robot);
}
inline double wb_robot_get_time() {
  return g_inproc_api->get_time(g_inproc_robot);
}
inline void wb_keyboard_enable(int period) {
  g_inproc_api->keyboard_enable(g_inproc_robot, period);
}
inline int wb_keyboard_get_key() {
  return g_inproc_api->keyboard_get_key(g_inproc_robot);
}
inline void wb_mouse_enable(int period) {
  g_inproc_api->mouse_enable(g_inproc_robot, period);
}
inline WbMouseState wb_mouse_get_state() {
  WbMouseState s{};
  int l = 0, m = 0, r = 0;
  g_inproc_api->mouse_get_state(g_inproc_robot, &l, &m, &r, &s.u, &s.v, &s.x, &s.y, &s.z);
  s.left = (l != 0);
  s.middle = (m != 0);
  s.right = (r != 0);
  return s;
}

inline WbNodeRef wb_supervisor_node_get_root() {
  return reinterpret_cast<WbNodeRef>(g_inproc_api->sup_get_root(g_inproc_robot));
}
inline WbNodeRef wb_supervisor_node_get_from_def(const char *def) {
  return reinterpret_cast<WbNodeRef>(g_inproc_api->sup_get_from_def(g_inproc_robot, def));
}
inline const char *wb_supervisor_node_get_def(WbNodeRef n) {
  return g_inproc_api->sup_node_get_def(n);
}
inline const char *wb_supervisor_node_get_type_name(WbNodeRef n) {
  return g_inproc_api->sup_node_get_type_name(n);
}
inline const char *wb_supervisor_node_get_base_type_name(WbNodeRef n) {
  return g_inproc_api->sup_node_get_base_type_name(n);
}
inline bool wb_supervisor_node_is_proto(WbNodeRef n) {
  return g_inproc_api->sup_node_is_proto(n) != 0;
}
inline WbFieldRef wb_supervisor_node_get_field(WbNodeRef n, const char *name) {
  return reinterpret_cast<WbFieldRef>(g_inproc_api->sup_node_get_field(n, name));
}
inline WbFieldRef wb_supervisor_node_get_base_node_field(WbNodeRef n, const char *name) {
  return reinterpret_cast<WbFieldRef>(g_inproc_api->sup_node_get_base_node_field(n, name));
}
inline int wb_supervisor_field_get_count(WbFieldRef f) {
  return g_inproc_api->sup_field_get_count(f);
}
inline int wb_supervisor_field_get_sf_int32(WbFieldRef f) {
  return g_inproc_api->sup_field_get_sf_int32(f);
}
inline double wb_supervisor_field_get_sf_float(WbFieldRef f) {
  return g_inproc_api->sup_field_get_sf_float(f);
}
inline const char *wb_supervisor_field_get_sf_string(WbFieldRef f) {
  return g_inproc_api->sup_field_get_sf_string(f);
}
inline const double *wb_supervisor_field_get_sf_vec3f(WbFieldRef f) {
  static thread_local double buf[4][3];
  static thread_local unsigned idx = 0;
  return g_inproc_api->sup_field_get_sf_vec3f(f, buf[idx++ & 3u]);
}
inline const double *wb_supervisor_field_get_sf_rotation(WbFieldRef f) {
  static thread_local double buf[4][4];
  static thread_local unsigned idx = 0;
  return g_inproc_api->sup_field_get_sf_rotation(f, buf[idx++ & 3u]);
}
inline WbNodeRef wb_supervisor_field_get_sf_node(WbFieldRef f) {
  return reinterpret_cast<WbNodeRef>(g_inproc_api->sup_field_get_sf_node(f));
}
inline double wb_supervisor_field_get_mf_float(WbFieldRef f, int i) {
  return g_inproc_api->sup_field_get_mf_float(f, i);
}
inline WbNodeRef wb_supervisor_field_get_mf_node(WbFieldRef f, int i) {
  return reinterpret_cast<WbNodeRef>(g_inproc_api->sup_field_get_mf_node(f, i));
}
inline void wb_supervisor_field_set_sf_float(WbFieldRef f, double v) {
  g_inproc_api->sup_field_set_sf_float(f, v);
}
inline void wb_supervisor_field_set_sf_vec3f(WbFieldRef f, const double v[3]) {
  g_inproc_api->sup_field_set_sf_vec3f(f, v);
}
inline void wb_supervisor_field_set_sf_rotation(WbFieldRef f, const double v[4]) {
  g_inproc_api->sup_field_set_sf_rotation(f, v);
}
inline const double *wb_supervisor_node_get_position(WbNodeRef n) {
  static thread_local double buf[4][3];
  static thread_local unsigned idx = 0;
  return g_inproc_api->sup_node_get_position(n, buf[idx++ & 3u]);
}
inline const double *wb_supervisor_node_get_orientation(WbNodeRef n) {
  static thread_local double buf[4][9];
  static thread_local unsigned idx = 0;
  return g_inproc_api->sup_node_get_orientation(n, buf[idx++ & 3u]);
}
inline const double *wb_supervisor_node_get_pose(WbNodeRef n, WbNodeRef) {
  static thread_local double buf[4][16];
  static thread_local unsigned idx = 0;
  return g_inproc_api->sup_node_get_pose(n, buf[idx++ & 3u]);
}
inline const double *wb_supervisor_node_get_velocity(WbNodeRef n) {
  static thread_local double buf[4][6];
  static thread_local unsigned idx = 0;
  return g_inproc_api->sup_node_get_velocity(n, buf[idx++ & 3u]);
}
inline void wb_supervisor_node_enable_pose_tracking(WbNodeRef, int, WbNodeRef) {}
inline void wb_supervisor_node_enable_contact_points_tracking(WbNodeRef, int, bool) {}
inline WbContactPoint *wb_supervisor_node_get_contact_points(WbNodeRef n, bool inc, int *count) {
  static thread_local WbContactPoint pts[16];
  double xyz[16 * 3];
  int total = g_inproc_api->sup_node_get_contact_points(n, inc ? 1 : 0, xyz, 16);
  int c = total < 16 ? total : 16;
  for (int i = 0; i < c; ++i) {
    pts[i].point[0] = xyz[i * 3 + 0];
    pts[i].point[1] = xyz[i * 3 + 1];
    pts[i].point[2] = xyz[i * 3 + 2];
    pts[i].node_id = 0;
  }
  if (count) *count = c;
  return c > 0 ? pts : nullptr;
}
inline void wb_supervisor_simulation_set_mode(WbSimulationMode mode) {
  g_inproc_api->sup_set_sim_mode(g_inproc_robot, static_cast<int>(mode));
}
inline void wb_supervisor_set_label(int id, const char *text, double x, double y, double size, int color,
                                    double transparency, const char *font) {
  g_inproc_api->sup_set_label(g_inproc_robot, id, text, x, y, size, color, transparency, font);
}
inline void wb_supervisor_movie_start_recording(const char *file, int w, int h, int codec, int q, int acc, bool cap) {
  g_inproc_api->sup_movie_start(g_inproc_robot, file, w, h, codec, q, acc, cap ? 1 : 0);
}
inline void wb_supervisor_movie_stop_recording() {
  g_inproc_api->sup_movie_stop(g_inproc_robot);
}
inline bool wb_supervisor_movie_is_ready() {
  return g_inproc_api->sup_movie_get_status(g_inproc_robot) == 0;
}
inline bool wb_supervisor_movie_failed() {
  return g_inproc_api->sup_movie_get_status(g_inproc_robot) >= 3;
}
}  // namespace
#endif

namespace fs = std::filesystem;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTau = 2.0 * kPi;

struct Box3 {
  double x0, x1, y0, y1, z0, z1;
};

struct Aabb {
  double x0, x1, y0, y1, z0, z1;
};

using Vec3 = std::array<double, 3>;
using Mat3 = std::array<std::array<double, 3>, 3>;

struct Transform3 {
  Vec3 t;
  Mat3 R;
};

constexpr Mat3 kEye = {{{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}}};

bool in_box(const Vec3 &p, const Box3 &b) {
  return b.x0 <= p[0] && p[0] <= b.x1 && b.y0 <= p[1] && p[1] <= b.y1 && b.z0 <= p[2] && p[2] <= b.z1;
}

double wrap_angle(double a) {
  double r = std::fmod(a + kPi, kTau);
  if (r < 0.0) r += kTau;
  return r - kPi;
}

double vec3_dist(const Vec3 &a, const Vec3 &b) {
  double dx = a[0] - b[0], dy = a[1] - b[1], dz = a[2] - b[2];
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

Mat3 axis_angle_matrix(const double rot[4]) {
  double x = rot[0], y = rot[1], z = rot[2], a = rot[3];
  double n = std::sqrt(x * x + y * y + z * z);
  if (n == 0.0) n = 1.0;
  x /= n;
  y /= n;
  z /= n;
  double c = std::cos(a), s = std::sin(a), t = 1.0 - c;
  return {{{t * x * x + c, t * x * y - s * z, t * x * z + s * y},
           {t * x * y + s * z, t * y * y + c, t * y * z - s * x},
           {t * x * z - s * y, t * y * z + s * x, t * z * z + c}}};
}

Transform3 compose(const Transform3 &T, const Vec3 &local_t, const Mat3 &local_R) {
  Transform3 out;
  for (int i = 0; i < 3; ++i) {
    out.t[i] = T.t[i] + T.R[i][0] * local_t[0] + T.R[i][1] * local_t[1] + T.R[i][2] * local_t[2];
    for (int j = 0; j < 3; ++j) {
      out.R[i][j] = T.R[i][0] * local_R[0][j] + T.R[i][1] * local_R[1][j] + T.R[i][2] * local_R[2][j];
    }
  }
  return out;
}

std::array<double, 4> look_at(const Vec3 &eye, const Vec3 &target) {
  double fx = target[0] - eye[0], fy = target[1] - eye[1], fz = target[2] - eye[2];
  double n = std::sqrt(fx * fx + fy * fy + fz * fz);
  if (n == 0.0) n = 1.0;
  fx /= n;
  fy /= n;
  fz /= n;
  double rx = fy, ry = -fx, rz = 0.0;
  double rn = std::sqrt(rx * rx + ry * ry);
  if (rn < 1e-8) {
    rx = 0.0;
    ry = -1.0;
    rz = 0.0;
    rn = 1.0;
  }
  rx /= rn;
  ry /= rn;
  double ux = ry * fz - rz * fy;
  double uy = rz * fx - rx * fz;
  double uz = rx * fy - ry * fx;
  double m[3][3] = {{fx, -rx, ux}, {fy, -ry, uy}, {fz, -rz, uz}};
  double tr = m[0][0] + m[1][1] + m[2][2];
  double qw, qx, qy, qz;
  if (tr > 0.0) {
    double s = std::sqrt(tr + 1.0) * 2.0;
    qw = 0.25 * s;
    qx = (m[2][1] - m[1][2]) / s;
    qy = (m[0][2] - m[2][0]) / s;
    qz = (m[1][0] - m[0][1]) / s;
  } else if (m[0][0] > m[1][1] && m[0][0] > m[2][2]) {
    double s = std::sqrt(1.0 + m[0][0] - m[1][1] - m[2][2]) * 2.0;
    qw = (m[2][1] - m[1][2]) / s;
    qx = 0.25 * s;
    qy = (m[0][1] + m[1][0]) / s;
    qz = (m[0][2] + m[2][0]) / s;
  } else if (m[1][1] > m[2][2]) {
    double s = std::sqrt(1.0 + m[1][1] - m[0][0] - m[2][2]) * 2.0;
    qw = (m[0][2] - m[2][0]) / s;
    qx = (m[0][1] + m[1][0]) / s;
    qy = 0.25 * s;
    qz = (m[1][2] + m[2][1]) / s;
  } else {
    double s = std::sqrt(1.0 + m[2][2] - m[0][0] - m[1][1]) * 2.0;
    qw = (m[1][0] - m[0][1]) / s;
    qx = (m[0][2] + m[2][0]) / s;
    qy = (m[1][2] + m[2][1]) / s;
    qz = 0.25 * s;
  }
  double ang = 2.0 * std::acos(std::clamp(qw, -1.0, 1.0));
  double s = std::sqrt(std::max(1e-12, 1.0 - qw * qw));
  return {qx / s, qy / s, qz / s, ang};
}

std::string replace_all(std::string s, const std::string &from, const std::string &to) {
  size_t pos = 0;
  while ((pos = s.find(from, pos)) != std::string::npos) {
    s.replace(pos, from.size(), to);
    pos += to.size();
  }
  return s;
}

std::string part_name(WbNodeRef node, const std::string &def_name) {
  const char *label = wb_supervisor_node_get_def(node);
  if (label && std::strncmp(label, "PART_", 5) == 0) {
    std::string s(label + 5);
    s = replace_all(std::move(s), "_dot_", ".");
    s = replace_all(std::move(s), "_minus_", "-");
    return s;
  }
  return def_name;
}

bool ends_with_any(const std::string &s, const std::array<const char *, 5> &suffixes) {
  for (const char *suf : suffixes) {
    size_t slen = std::strlen(suf);
    if (s.size() >= slen && s.compare(s.size() - slen, slen, suf) == 0) return true;
  }
  return false;
}

WbFieldRef get_node_field(WbNodeRef node, const char *name) {
  return wb_supervisor_node_is_proto(node) ? wb_supervisor_node_get_base_node_field(node, name)
                                           : wb_supervisor_node_get_field(node, name);
}

// Fast JSON serializer for world-obstacles.json
void append_double(std::string &out, double v) {
  char buf[48];
  if (!std::isfinite(v)) v = 0.0;
  int n = std::snprintf(buf, sizeof(buf), "%.15g", v);
  out.append(buf, n > 0 ? static_cast<size_t>(n) : 0);
}

void append_vec3(std::string &out, const Vec3 &v) {
  out.push_back('[');
  append_double(out, v[0]);
  out.push_back(',');
  append_double(out, v[1]);
  out.push_back(',');
  append_double(out, v[2]);
  out.push_back(']');
}

void append_mat3(std::string &out, const Mat3 &R) {
  out.push_back('[');
  for (int i = 0; i < 3; ++i) {
    if (i) out.push_back(',');
    append_vec3(out, R[i]);
  }
  out.push_back(']');
}

void export_collision_geometry_json(const std::set<std::string> &skip_defs, std::string &out) {
  std::string prims;
  prims.reserve(1 << 18);
  bool first_prim = true;
  std::map<std::string, int> skipped;

  auto emit_prefix = [&]() {
    if (!first_prim) prims.push_back(',');
    first_prim = false;
  };

  auto geom = [&](auto &self, WbNodeRef node, const Transform3 &T, const std::string &owner) -> void {
    if (!node) return;
    const char *kind_c = wb_supervisor_node_is_proto(node) ? wb_supervisor_node_get_base_type_name(node)
                                                           : wb_supervisor_node_get_type_name(node);
    if (!kind_c) return;
    std::string kind(kind_c);
    if (kind == "Pose" || kind == "Transform") {
      std::string next_owner = part_name(node, owner);
      WbFieldRef tf = get_node_field(node, "translation");
      WbFieldRef rf = get_node_field(node, "rotation");
      Vec3 lt{0.0, 0.0, 0.0};
      if (tf) {
        const double *v = wb_supervisor_field_get_sf_vec3f(tf);
        lt = {v[0], v[1], v[2]};
      }
      Mat3 lR = rf ? axis_angle_matrix(wb_supervisor_field_get_sf_rotation(rf)) : kEye;
      Transform3 next_T = compose(T, lt, lR);
      WbFieldRef ch = get_node_field(node, "children");
      int n = ch ? wb_supervisor_field_get_count(ch) : 0;
      for (int i = 0; i < n; ++i)
        self(self, wb_supervisor_field_get_mf_node(ch, i), next_T, next_owner);
    } else if (kind == "Group") {
      WbFieldRef ch = get_node_field(node, "children");
      int n = ch ? wb_supervisor_field_get_count(ch) : 0;
      for (int i = 0; i < n; ++i)
        self(self, wb_supervisor_field_get_mf_node(ch, i), T, owner);
    } else if (kind == "Shape") {
      WbFieldRef g = get_node_field(node, "geometry");
      self(self, g ? wb_supervisor_field_get_sf_node(g) : nullptr, T, owner);
    } else if (kind == "Box") {
      WbFieldRef sf = get_node_field(node, "size");
      const double *sz = wb_supervisor_field_get_sf_vec3f(sf);
      emit_prefix();
      prims += "{\"type\":\"box\",\"name\":";
      ironlark::json::append_escaped(prims, owner);
      prims += ",\"t\":";
      append_vec3(prims, T.t);
      prims += ",\"R\":";
      append_mat3(prims, T.R);
      prims += ",\"size\":";
      append_vec3(prims, {sz[0], sz[1], sz[2]});
      prims.push_back('}');
    } else if (kind == "Cylinder" || kind == "Capsule") {
      double r = wb_supervisor_field_get_sf_float(get_node_field(node, "radius"));
      double h = wb_supervisor_field_get_sf_float(get_node_field(node, "height"));
      if (kind == "Capsule") h += 2.0 * r;
      emit_prefix();
      prims += "{\"type\":\"cyl\",\"name\":";
      ironlark::json::append_escaped(prims, owner);
      prims += ",\"t\":";
      append_vec3(prims, T.t);
      prims += ",\"R\":";
      append_mat3(prims, T.R);
      prims += ",\"radius\":";
      append_double(prims, r);
      prims += ",\"height\":";
      append_double(prims, h);
      prims.push_back('}');
    } else if (kind == "Sphere") {
      double r = wb_supervisor_field_get_sf_float(get_node_field(node, "radius"));
      emit_prefix();
      prims += "{\"type\":\"sphere\",\"name\":";
      ironlark::json::append_escaped(prims, owner);
      prims += ",\"t\":";
      append_vec3(prims, T.t);
      prims += ",\"radius\":";
      append_double(prims, r);
      prims.push_back('}');
    } else {
      skipped[kind]++;
    }
  };

  auto walk = [&](auto &self, WbNodeRef node, const Transform3 &parent_T) -> void {
    if (!node) return;
    const char *def_c = wb_supervisor_node_get_def(node);
    if (def_c && *def_c && skip_defs.count(def_c)) return;
    const char *base_c = wb_supervisor_node_get_base_type_name(node);
    if (!base_c) return;
    std::string base(base_c);
    if (base == "Robot") return;
    Transform3 T = parent_T;
    if (base == "Solid") {
      const double *pose = wb_supervisor_node_get_pose(node, nullptr);
      T.t = {pose[3], pose[7], pose[11]};
      T.R = {{{pose[0], pose[1], pose[2]}, {pose[4], pose[5], pose[6]}, {pose[8], pose[9], pose[10]}}};
      WbFieldRef nf = get_node_field(node, "name");
      WbFieldRef bo = get_node_field(node, "boundingObject");
      std::string owner = nf ? std::string(wb_supervisor_field_get_sf_string(nf)) : base;
      geom(geom, bo ? wb_supervisor_field_get_sf_node(bo) : nullptr, T, owner);
    } else if (base == "Pose" || base == "Transform") {
      WbFieldRef tf = get_node_field(node, "translation");
      WbFieldRef rf = get_node_field(node, "rotation");
      Vec3 lt{0.0, 0.0, 0.0};
      if (tf) {
        const double *v = wb_supervisor_field_get_sf_vec3f(tf);
        lt = {v[0], v[1], v[2]};
      }
      Mat3 lR = rf ? axis_angle_matrix(wb_supervisor_field_get_sf_rotation(rf)) : kEye;
      T = compose(parent_T, lt, lR);
    }
    WbFieldRef ch = get_node_field(node, "children");
    int n = ch ? wb_supervisor_field_get_count(ch) : 0;
    for (int i = 0; i < n; ++i)
      self(self, wb_supervisor_field_get_mf_node(ch, i), T);
  };

  WbNodeRef root = wb_supervisor_node_get_root();
  WbFieldRef children = wb_supervisor_node_get_field(root, "children");
  int count = children ? wb_supervisor_field_get_count(children) : 0;
  Transform3 identity{{0.0, 0.0, 0.0}, kEye};
  for (int i = 0; i < count; ++i)
    walk(walk, wb_supervisor_field_get_mf_node(children, i), identity);

  out.clear();
  out.reserve(prims.size() + 256);
  out += "{\"primitives\":[";
  out += prims;
  out += "],\"skipped\":{";
  bool first_skip = true;
  for (const auto &[k, v] : skipped) {
    if (!first_skip) out.push_back(',');
    first_skip = false;
    ironlark::json::append_escaped(out, k);
    out.push_back(':');
    out += std::to_string(v);
  }
  out += "}}";
}

std::vector<Aabb> extract_obstacle_aabbs(double pad = 0.38) {
  static const std::set<std::string> ignore = {"ground", "home pad", "Ironlark", "flight evaluator"};
  static const std::array<const char *, 5> ignore_suffixes = {"_floor", "_apron", "_rim", "_lane", "_arch"};
  std::vector<Aabb> boxes;
  WbNodeRef root = wb_supervisor_node_get_root();
  if (!root) return boxes;

  auto add_box = [&](const Vec3 &pos, const double rot[9], double sx, double sy, double sz) {
    double hx = 0.5 * (std::abs(rot[0]) * sx + std::abs(rot[1]) * sy + std::abs(rot[2]) * sz) + pad;
    double hy = 0.5 * (std::abs(rot[3]) * sx + std::abs(rot[4]) * sy + std::abs(rot[5]) * sz) + pad;
    double hz = 0.5 * (std::abs(rot[6]) * sx + std::abs(rot[7]) * sy + std::abs(rot[8]) * sz) + pad;
    boxes.push_back({pos[0] - hx, pos[0] + hx, pos[1] - hy, pos[1] + hy, pos[2] - hz, pos[2] + hz});
  };

  auto add_pose_geom = [&](const Vec3 &pos, const double rot[9], WbNodeRef pnode) {
    if (ends_with_any(part_name(pnode, ""), ignore_suffixes)) return;
    WbFieldRef tf = wb_supervisor_node_get_field(pnode, "translation");
    WbFieldRef rf = wb_supervisor_node_get_field(pnode, "rotation");
    Vec3 lt{0.0, 0.0, 0.0};
    if (tf) {
      const double *v = wb_supervisor_field_get_sf_vec3f(tf);
      lt = {v[0], v[1], v[2]};
    }
    Mat3 lR = rf ? axis_angle_matrix(wb_supervisor_field_get_sf_rotation(rf)) : kEye;
    Transform3 pT{pos, {{{rot[0], rot[1], rot[2]}, {rot[3], rot[4], rot[5]}, {rot[6], rot[7], rot[8]}}}};
    Transform3 wT = compose(pT, lt, lR);
    double axes[9] = {wT.R[0][0], wT.R[0][1], wT.R[0][2], wT.R[1][0], wT.R[1][1],
                      wT.R[1][2], wT.R[2][0], wT.R[2][1], wT.R[2][2]};
    WbFieldRef pch = wb_supervisor_node_get_field(pnode, "children");
    if (!pch || wb_supervisor_field_get_count(pch) == 0) return;
    WbNodeRef geom = wb_supervisor_field_get_mf_node(pch, 0);
    if (!geom) return;
    const char *gtype_c = wb_supervisor_node_get_type_name(geom);
    if (!gtype_c) return;
    std::string gtype(gtype_c);
    if (gtype == "Box") {
      WbFieldRef sf = wb_supervisor_node_get_field(geom, "size");
      if (sf) {
        const double *s = wb_supervisor_field_get_sf_vec3f(sf);
        add_box(wT.t, axes, s[0], s[1], s[2]);
      }
    } else if (gtype == "Cylinder" || gtype == "Cone") {
      double d = 2.0 * wb_supervisor_field_get_sf_float(
                           wb_supervisor_node_get_field(geom, gtype == "Cylinder" ? "radius" : "bottomRadius"));
      double h = wb_supervisor_field_get_sf_float(wb_supervisor_node_get_field(geom, "height"));
      add_box(wT.t, axes, d, d, h);
    }
  };

  WbFieldRef children = wb_supervisor_node_get_field(root, "children");
  int count = children ? wb_supervisor_field_get_count(children) : 0;
  for (int i = 0; i < count; ++i) {
    WbNodeRef node = wb_supervisor_field_get_mf_node(children, i);
    if (!node) continue;
    const char *ntype_c = wb_supervisor_node_get_type_name(node);
    if (!ntype_c) continue;
    std::string ntype(ntype_c);
    if (ntype == "Pine" || ntype == "Oak" || ntype == "Cypress") {
      const double *pos = wb_supervisor_node_get_position(node);
      double r = (ntype == "Oak") ? 1.6 : 1.2;
      boxes.push_back({pos[0] - r, pos[0] + r, pos[1] - r, pos[1] + r, pos[2], pos[2] + 9.0});
      continue;
    }
    if (ntype != "Solid") continue;
    WbFieldRef nf = wb_supervisor_node_get_field(node, "name");
    std::string name = nf ? wb_supervisor_field_get_sf_string(nf) : "";
    if (ignore.count(name) || ends_with_any(name, ignore_suffixes)) continue;
    WbFieldRef bf = wb_supervisor_node_get_field(node, "boundingObject");
    WbNodeRef bo = bf ? wb_supervisor_field_get_sf_node(bf) : nullptr;
    if (!bo) continue;
    const double *pos_p = wb_supervisor_node_get_position(node);
    Vec3 pos{pos_p[0], pos_p[1], pos_p[2]};
    const double *rot = wb_supervisor_node_get_orientation(node);
    const char *btype_c = wb_supervisor_node_get_type_name(bo);
    if (!btype_c) continue;
    std::string btype(btype_c);
    if (btype == "Box") {
      WbFieldRef sf = wb_supervisor_node_get_field(bo, "size");
      if (sf) {
        const double *s = wb_supervisor_field_get_sf_vec3f(sf);
        add_box(pos, rot, s[0], s[1], s[2]);
      }
    } else if (btype == "Cylinder") {
      double d = 2.0 * wb_supervisor_field_get_sf_float(wb_supervisor_node_get_field(bo, "radius"));
      double h = wb_supervisor_field_get_sf_float(wb_supervisor_node_get_field(bo, "height"));
      add_box(pos, rot, d, d, h);
    } else if (btype == "Pose") {
      add_pose_geom(pos, rot, bo);
    } else if (btype == "Group") {
      WbFieldRef gch = wb_supervisor_node_get_field(bo, "children");
      int gc = gch ? wb_supervisor_field_get_count(gch) : 0;
      for (int j = 0; j < gc; ++j) {
        WbNodeRef pnode = wb_supervisor_field_get_mf_node(gch, j);
        if (pnode && std::strcmp(wb_supervisor_node_get_type_name(pnode), "Pose") == 0) add_pose_geom(pos, rot, pnode);
      }
    }
  }
  return boxes;
}

double ray_aabb(const Vec3 &origin, const Vec3 &delta, const Aabb &b) {
  if (b.x0 <= origin[0] && origin[0] <= b.x1 && b.y0 <= origin[1] && origin[1] <= b.y1 && b.z0 <= origin[2] &&
      origin[2] <= b.z1)
    return 2.0;  // sentinel: no hit
  double tmin = 0.0, tmax = 1.0;
  const double lo[3] = {b.x0, b.y0, b.z0};
  const double hi[3] = {b.x1, b.y1, b.z1};
  for (int axis = 0; axis < 3; ++axis) {
    double o = origin[axis], d = delta[axis];
    if (std::abs(d) < 1e-9) {
      if (o < lo[axis] || o > hi[axis]) return 2.0;
    } else {
      double inv = 1.0 / d;
      double t0 = (lo[axis] - o) * inv;
      double t1 = (hi[axis] - o) * inv;
      if (t0 > t1) std::swap(t0, t1);
      if (t0 > tmin) tmin = t0;
      if (t1 < tmax) tmax = t1;
      if (tmax < tmin) return 2.0;
    }
  }
  return (0.02 < tmin && tmin <= 1.0) ? tmin : 2.0;
}

double arm_clearance(const Vec3 &origin, const Vec3 &desired, const std::vector<Aabb> &boxes) {
  Vec3 delta{desired[0] - origin[0], desired[1] - origin[1], desired[2] - origin[2]};
  double best = 1.0;
  for (const auto &b : boxes) {
    double t = ray_aabb(origin, delta, b);
    if (t < best) best = t;
  }
  return best;
}

double mono_now() {
  struct timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
}

void sleep_until_mono(double target_s) {
  if (target_s <= 0.0) return;
  struct timespec ts;
  ts.tv_sec = static_cast<time_t>(target_s);
  ts.tv_nsec = static_cast<long>((target_s - static_cast<double>(ts.tv_sec)) * 1e9);
  if (ts.tv_nsec >= 1000000000L) {
    ts.tv_sec += 1;
    ts.tv_nsec -= 1000000000L;
  }
  while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR) {
  }
}

class ScanPacer {
public:
  explicit ScanPacer(std::string shm_name)
      : shm_name_(shm_name.empty() ? std::string() : ironlark::normalize_shm_name(shm_name)) {}
  ~ScanPacer() { detach(); }

  int waits = 0;
  double seconds = 0.0;

  void wait(int64_t stamp_ms) {
    if (!ensure_attached()) return;
    int64_t seen = hdr_->lidar_done_ms.load(std::memory_order_acquire);
    if (seen < 0 || seen >= stamp_ms) return;
    double start = mono_now();
    for (;;) {
      double elapsed = mono_now() - start;
      if (elapsed >= 0.20) break;
      uint32_t seq = hdr_->lidar_done_seq.load(std::memory_order_acquire);
      hdr_->lidar_done_waiters.fetch_add(1, std::memory_order_acq_rel);
      int64_t cur = hdr_->lidar_done_ms.load(std::memory_order_acquire);
      if (cur < stamp_ms) {
        int rem_ms = std::max(1, static_cast<int>((0.20 - elapsed) * 1000.0));
        ironlark::futex_wait(&hdr_->lidar_done_seq, seq, rem_ms);
      }
      hdr_->lidar_done_waiters.fetch_sub(1, std::memory_order_acq_rel);
      if (hdr_->lidar_done_ms.load(std::memory_order_acquire) >= stamp_ms) break;
    }
    seconds += mono_now() - start;
    waits += 1;
  }

private:
  bool ensure_attached() {
    if (hdr_) return true;
    if (shm_name_.empty()) return false;
    int fd = ::shm_open(shm_name_.c_str(), O_RDWR, 0600);
    if (fd < 0) return false;
    struct stat st{};
    if (::fstat(fd, &st) != 0 || static_cast<size_t>(st.st_size) < ironlark::kShmHeaderBytes) {
      ::close(fd);
      return false;
    }
    void *p = ::mmap(nullptr, ironlark::kShmHeaderBytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (p == MAP_FAILED) return false;
    auto *h = reinterpret_cast<ironlark::ShmHeader *>(p);
    if (h->magic.load(std::memory_order_acquire) != ironlark::kShmMagic) {
      ::munmap(p, ironlark::kShmHeaderBytes);
      return false;
    }
    hdr_ = h;
    return true;
  }

  void detach() {
    if (hdr_) {
      ::munmap(hdr_, ironlark::kShmHeaderBytes);
      hdr_ = nullptr;
    }
  }

  std::string shm_name_;
  ironlark::ShmHeader *hdr_ = nullptr;
};

class RealTimePacer {
public:
  static constexpr double kMaxLag = 0.1;
  static constexpr double kCycle = 0.1;
  static constexpr double kStall = 0.003;

  explicit RealTimePacer(double step_s)
      : step_s_(step_s), cost_(static_cast<size_t>(std::llround(kCycle / step_s)), 0.0) {}

  void start(double sim_time) {
    origin_ = mono_now() - sim_time;
    active_ = true;
    has_requested_ = false;
  }

  void wait(double sim_time) {
    if (!active_) return;
    double now = mono_now();
    int n = static_cast<int>(cost_.size());
    int phase = static_cast<int>(std::llround(sim_time / step_s_)) % n;
    if (phase < 0) phase += n;
    if (has_requested_) {
      double took = now - requested_;
      int i = (phase - 1 + n) % n;
      cost_[i] += 0.05 * (took - cost_[i]);
      if (cost_[i] - median_ < kStall && took <= quiet_ + 0.0025) {
        quiet_ += 0.05 * (took - quiet_);
      }
    }
    double ahead = origin_ + sim_time - now;
    if (ahead < -kMaxLag) origin_ -= ahead + kMaxLag;
    double gain = step_s_ - 2.0 * quiet_;
    double lead = 0.0;
    for (const auto &[sp, excess] : stalls_) {
      int dist = (sp - phase + n) % n;
      lead = std::max(lead, excess - dist * gain);
    }
    ahead -= lead;
    if (ahead > 0.00005)  // > 50 us: use absolute monotonic nanosleep
      sleep_until_mono(now + ahead);
    requested_ = mono_now();
    has_requested_ = true;
  }

  void update() {
    std::vector<double> sorted = cost_;
    std::sort(sorted.begin(), sorted.end());
    median_ = sorted[sorted.size() / 2];
    stalls_.clear();
    for (size_t i = 0; i < cost_.size(); ++i) {
      if (cost_[i] - median_ > kStall) stalls_.emplace_back(static_cast<int>(i), cost_[i] - median_);
    }
  }

private:
  double step_s_;
  bool active_ = false;
  double origin_ = 0.0;
  std::vector<double> cost_;
  double median_ = 0.0;
  std::vector<std::pair<int, double>> stalls_;
  double quiet_ = 0.0005;
  bool has_requested_ = false;
  double requested_ = 0.0;
};

class Terrain {
public:
  Terrain() {
    WbNodeRef grid = wb_supervisor_node_get_from_def("SITE_HEIGHTS");
    if (grid) {
      WbNodeRef terr = wb_supervisor_node_get_from_def("SITE_TERRAIN");
      const double *p = wb_supervisor_node_get_position(terr);
      x0_ = p[0];
      y0_ = p[1];
      nx_ = wb_supervisor_field_get_sf_int32(wb_supervisor_node_get_field(grid, "xDimension"));
      ny_ = wb_supervisor_field_get_sf_int32(wb_supervisor_node_get_field(grid, "yDimension"));
      dx_ = wb_supervisor_field_get_sf_float(wb_supervisor_node_get_field(grid, "xSpacing"));
      dy_ = wb_supervisor_field_get_sf_float(wb_supervisor_node_get_field(grid, "ySpacing"));
      field_ = wb_supervisor_node_get_field(grid, "height");
      if (nx_ > 0 && ny_ > 0) cache_.assign(static_cast<size_t>(nx_) * ny_, std::numeric_limits<double>::quiet_NaN());
    }
  }

  double floor(double x, double y) {
    constexpr double clearance = 0.2;
    if (!field_) return clearance;
    double u = (x - x0_) / dx_, v = (y - y0_) / dy_;
    if (u < 0.0 || u >= nx_ - 1 || v < 0.0 || v >= ny_ - 1) return clearance;
    int iu = static_cast<int>(u), iv = static_cast<int>(v);
    int idx = iv * nx_ + iu;
    u -= iu;
    v -= iv;
    double a = height(idx), b = height(idx + 1);
    double c = height(idx + nx_), d = height(idx + nx_ + 1);
    double cross = d - b - c + a;
    double w = (cross >= 0.0) ? std::min(u, v) : std::max(0.0, u + v - 1.0);
    double h = a + (b - a) * u + (c - a) * v + cross * w;
    return std::max(clearance, h + clearance);
  }

private:
  double height(int idx) {
    double &slot = cache_[static_cast<size_t>(idx)];
    if (std::isnan(slot)) slot = wb_supervisor_field_get_mf_float(field_, idx);
    return slot;
  }
  double x0_ = 0.0, y0_ = 0.0, dx_ = 1.0, dy_ = 1.0;
  int nx_ = 0, ny_ = 0;
  WbFieldRef field_ = nullptr;
  std::vector<double> cache_;
};

std::array<double, 3> spherical(const Vec3 &eye, const Vec3 &centre) {
  double x = eye[0] - centre[0], y = eye[1] - centre[1], z = eye[2] - centre[2];
  return {std::atan2(y, x), std::atan2(z, std::hypot(x, y)), std::sqrt(x * x + y * y + z * z)};
}

Vec3 orbit_eye(const Vec3 &pos, double az, double el, double radius) {
  double r = radius * std::cos(el);
  return {pos[0] + r * std::cos(az), pos[1] + r * std::sin(az), pos[2] + radius * std::sin(el)};
}

class SmartCamera {
public:
  static constexpr double kReach = 6.5;

  SmartCamera(const std::vector<Box3> &interiors, double step_s)
      : interiors_(interiors), boxes_(extract_obstacle_aabbs()), k_(step_s / 0.010) {
    view_ = wb_supervisor_node_get_from_def("IRONLARK_VIEW");
    wb_keyboard_enable(20);
    if (view_) {
      terrain_ = std::make_unique<Terrain>();
      wb_mouse_enable(10);
      pos_field_ = wb_supervisor_node_get_field(view_, "position");
      ori_field_ = wb_supervisor_node_get_field(view_, "orientation");
      draw_hud();
    }
  }

  void set_dt(double step_s) { k_ = step_s / 0.010; }

  void update(const Vec3 &pos, double yaw) {
    if (!view_) return;
    int key = wb_keyboard_get_key();
    while (key != -1) {
      int next_mode = -1;
      if (key == '1')
        next_mode = 0;
      else if (key == '2')
        next_mode = 1;
      else if (key == '3')
        next_mode = 2;
      else if (key == '4')
        next_mode = 3;
      if (next_mode != -1 && next_mode != mode_) {
        mode_ = next_mode;
        has_drag_ = false;
        has_pointer_ = false;
        returning_ = false;
        draw_hud();
      }
      key = wb_keyboard_get_key();
    }

    WbMouseState ms = wb_mouse_get_state();
    double du = 0.0, dv = 0.0;
    int action = pointer_delta(ms, du, dv);  // -1=none, 0=idle, 1=orbit, 2=pan, 3=zoom
    if (mode_ == 3) {
      if (!has_eye_) {
        const double *p = wb_supervisor_field_get_sf_vec3f(pos_field_);
        eye_ = {p[0], p[1], p[2]};
        target_ = pos;
        has_eye_ = true;
      }
      free_cam(action, du, dv);
    } else {
      follow(pos, yaw, action, du, dv);
    }
    eye_[2] = std::max(eye_[2], terrain_->floor(eye_[0], eye_[1]));
    wb_supervisor_field_set_sf_vec3f(pos_field_, eye_.data());
    auto ori = look_at(eye_, target_);
    wb_supervisor_field_set_sf_rotation(ori_field_, ori.data());
  }

private:
  void draw_hud() {
    static const char *kTags[4][2] = {{"1", "CHASE"}, {"2", "TAIL"}, {"3", "OVERVIEW"}, {"4", "FREE"}};
    std::string label;
    for (int i = 0; i < 4; ++i) {
      if (i) label += "   ";
      if (i == mode_)
        label += std::string("[") + kTags[i][0] + " " + kTags[i][1] + "]";
      else
        label += std::string(kTags[i][0]) + " " + kTags[i][1];
    }
    if (mode_ == 3) label += "      L orbit   R pan   M zoom";
    wb_supervisor_set_label(0, label.c_str(), 0.02, 0.94, 0.045, 0xF0F4F8, 0.0, "Arial");
  }

  double gain(double per_10ms) const { return 1.0 - std::pow(1.0 - per_10ms, k_); }

  Vec3 arm_point(double x, double y, double z, double yaw, double dist, double height, double shoulder) const {
    double fx = std::cos(yaw), fy = std::sin(yaw);
    double rx = fy, ry = -fx;
    double ez = z + height;
    if (active_interior_ && indoor_blend_ > 0.25) ez = std::min(active_interior_->z1 - 0.55, ez);
    return {x - dist * fx + shoulder * rx, y - dist * fy + shoulder * ry, std::max(0.55, ez)};
  }

  const std::vector<Aabb> &obstacles_near(double x, double y, double z) {
    if (!has_near_ || std::abs(x - near_centre_[0]) > 1.0 || std::abs(y - near_centre_[1]) > 1.0 ||
        std::abs(z - near_centre_[2]) > 1.0) {
      double r = kReach + 1.0;
      near_centre_ = {x, y, z};
      has_near_ = true;
      near_boxes_.clear();
      for (const auto &b : boxes_) {
        if (b.x0 - r <= x && x <= b.x1 + r && b.y0 - r <= y && y <= b.y1 + r && b.z0 - r <= z && z <= b.z1 + r)
          near_boxes_.push_back(b);
      }
    }
    return near_boxes_;
  }

  const Box3 *nearest_interior(double x, double y, double margin = 3.6) const {
    for (const auto &b : interiors_) {
      if (b.x0 - margin <= x && x <= b.x1 + margin && b.y0 - margin <= y && y <= b.y1 + margin) return &b;
    }
    return nullptr;
  }

  int pointer_delta(const WbMouseState &ms, double &du, double &dv) {
    du = dv = 0.0;
    if (!std::isfinite(ms.u) || !std::isfinite(ms.v)) {
      missing_s_ += k_ * 0.010;
      if (ms.left || missing_s_ < 0.05) return -1;
      has_pointer_ = false;
      return 0;
    }
    missing_s_ = 0.0;
    int action = 0;
    if (ms.middle || (ms.left && ms.right))
      action = 3;
    else if (ms.left)
      action = 1;
    else if (ms.right)
      action = 2;
    bool same = has_pointer_ && ptr_action_ == action;
    double pu = ptr_u_, pv = ptr_v_;
    has_pointer_ = true;
    ptr_action_ = action;
    ptr_u_ = ms.u;
    ptr_v_ = ms.v;
    if (!same) return action;
    du = ms.u - pu;
    dv = ms.v - pv;
    return action;
  }

  void orbit(const Vec3 &pos, double du, double dv) {
    if (!has_drag_) {
      auto sp = spherical(eye_, pos);
      drag_az_ = sp[0];
      drag_el_ = sp[1];
      drag_rad_ = sp[2];
      has_drag_ = true;
    }
    double rad = std::max(0.65, drag_rad_);
    double az = drag_az_ - du * kTau;
    double el = drag_el_ + dv * kPi * 1.5;
    double pole = kPi * 0.5 - 1e-5;
    double height = pos[2] - terrain_->floor(pos[0], pos[1]);
    double limit = (height > 0.0) ? 0.65 : rad;
    double lowest = std::asin(std::clamp(-height / limit, -1.0, 1.0));
    el = std::min(pole, std::max({-pole, lowest, el}));
    drag_az_ = az;
    drag_el_ = el;
    drag_rad_ = rad;
    double reach = (el < 0.0) ? std::min(rad, height / -std::sin(el)) : rad;
    eye_ = orbit_eye(pos, az, el, reach);
    target_ = pos;
  }

  void avoid_walls(const Vec3 &pos) {
    double d = vec3_dist(pos, eye_);
    const auto &boxes = (d <= kReach) ? obstacles_near(pos[0], pos[1], pos[2]) : boxes_;
    double hit = arm_clearance(pos, eye_, boxes);
    if (hit < 1.0 && d > 0.45) {
      double s = std::max(0.45 / d, hit);
      for (int i = 0; i < 3; ++i)
        eye_[i] = pos[i] + (eye_[i] - pos[i]) * s;
    }
  }

  void free_cam(int action, double du, double dv) {
    if (action == 1) {
      orbit(target_, du, dv);
      return;
    }
    if (action < 0) return;
    has_drag_ = false;
    if (action == 2) {
      auto ori = look_at(eye_, target_);
      Mat3 axes = axis_angle_matrix(ori.data());
      double scale = vec3_dist(eye_, target_) * 1.5;
      Vec3 shift;
      for (int i = 0; i < 3; ++i)
        shift[i] = scale * (du * axes[i][1] + dv * axes[i][2]);
      shift[2] = std::max(shift[2], -target_[2]);
      for (int i = 0; i < 3; ++i) {
        eye_[i] += shift[i];
        target_[i] += shift[i];
      }
    } else if (action == 3) {
      auto sp = spherical(eye_, target_);
      double rad = std::clamp(sp[2] * std::exp(4.0 * dv), 0.65, 120.0);
      eye_ = orbit_eye(target_, sp[0], sp[1], rad);
    }
  }

  void resume(const Vec3 &pos, const Vec3 &desired, const Vec3 &desired_target) {
    auto sp = spherical(eye_, pos);
    auto gsp = spherical(desired, pos);
    double delta = wrap_angle(gsp[0] - sp[0]);
    double g = gain(0.075);
    eye_ = orbit_eye(pos, sp[0] + g * delta, sp[1] + g * (gsp[1] - sp[1]), sp[2] + g * (gsp[2] - sp[2]));
    for (int i = 0; i < 3; ++i)
      target_[i] += g * (desired_target[i] - target_[i]);
    returning_ = std::abs(delta) > 0.03 || std::abs(gsp[1] - sp[1]) > 0.03;
  }

  void follow(const Vec3 &pos, double yaw, int action, double du, double dv) {
    double x = pos[0], y = pos[1], z = pos[2];
    cam_yaw_ = wrap_angle(cam_yaw_ + gain(0.035) * wrap_angle(yaw - cam_yaw_));
    const Box3 *hit_int = nearest_interior(x, y);
    if (hit_int) active_interior_ = hit_int;
    double in_zone = hit_int ? 1.0 : 0.0;
    indoor_blend_ += gain(0.035) * (in_zone - indoor_blend_);
    double b = indoor_blend_;

    Vec3 desired, desired_target;
    double alpha_pos = 0.075;
    if (mode_ == 2) {
      desired = {-18.0, -18.0, 24.0};
      desired_target = {std::clamp(x * 0.6, -24.0, 24.0), std::clamp(y * 0.6, -24.0, 24.0), std::max(1.0, z)};
      alpha_pos = 0.06;
    } else {
      double dist, height, shoulder, look;
      if (mode_ == 1) {
        dist = 2.15;
        height = 0.62;
        shoulder = 0.0;
        look = 1.8;
      } else {
        dist = 4.6 * (1.0 - b) + 2.65 * b;
        height = 1.55 * (1.0 - b) + 0.72 * b;
        shoulder = 0.48 * (1.0 - b) + 0.20 * b;
        look = 2.1 * (1.0 - b) + 1.5 * b;
      }
      Vec3 anchor{x, y, z + 0.14};
      const auto &boxes = obstacles_near(x, y, z);
      Vec3 cand = arm_point(x, y, z, cam_yaw_, dist, height, shoulder);
      double t_best = arm_clearance(anchor, cand, boxes);
      if (t_best < 0.96) {
        for (double dyaw : {-0.42, 0.42}) {
          Vec3 alt = arm_point(x, y, z, cam_yaw_ + dyaw, dist, height * 0.9, 0.0);
          double t_alt = arm_clearance(anchor, alt, boxes);
          if (t_alt > t_best + 0.18) {
            cand = alt;
            t_best = t_alt;
          }
        }
      }
      double target_scale = (t_best >= 0.99) ? 1.0 : std::max(0.34, t_best - 0.04);
      arm_scale_ += gain(target_scale < arm_scale_ ? 0.28 : 0.04) * (target_scale - arm_scale_);
      double scale = (t_best < 0.99) ? std::min(arm_scale_, target_scale) : arm_scale_;
      desired = {anchor[0] + scale * (cand[0] - anchor[0]), anchor[1] + scale * (cand[1] - anchor[1]),
                 std::max(0.45, anchor[2] + scale * (cand[2] - anchor[2]))};
      double fx = std::cos(cam_yaw_), fy = std::sin(cam_yaw_);
      desired_target = {x + look * fx, y + look * fy, std::max(0.55, z + 0.06)};
      alpha_pos = (t_best < 0.98) ? 0.22 : 0.075;
    }

    if (!has_eye_) {
      eye_ = desired;
      target_ = desired_target;
      has_eye_ = true;
    }
    if (action == 1 || (action < 0 && has_drag_)) {
      orbit(pos, du, dv);
      avoid_walls(pos);
    } else if (has_drag_ || returning_) {
      has_drag_ = false;
      resume(pos, desired, desired_target);
      avoid_walls(pos);
    } else {
      double ap = gain(alpha_pos), at = gain(0.12);
      for (int i = 0; i < 3; ++i) {
        eye_[i] += ap * (desired[i] - eye_[i]);
        target_[i] += at * (desired_target[i] - target_[i]);
      }
    }
  }

  WbNodeRef view_ = nullptr;
  WbFieldRef pos_field_ = nullptr;
  WbFieldRef ori_field_ = nullptr;
  std::unique_ptr<Terrain> terrain_;
  std::vector<Box3> interiors_;
  const Box3 *active_interior_ = nullptr;
  std::vector<Aabb> boxes_;
  std::vector<Aabb> near_boxes_;
  Vec3 near_centre_{0.0, 0.0, 0.0};
  bool has_near_ = false;
  double k_ = 1.0;
  int mode_ = 0;  // 0=chase, 1=tail, 2=overview, 3=free
  bool has_eye_ = false;
  Vec3 eye_{0.0, 0.0, 0.0}, target_{0.0, 0.0, 0.0};
  double cam_yaw_ = 0.0;
  double indoor_blend_ = 0.0;
  double arm_scale_ = 1.0;
  bool has_drag_ = false;
  double drag_az_ = 0.0, drag_el_ = 0.0, drag_rad_ = 1.0;
  bool has_pointer_ = false;
  int ptr_action_ = 0;
  double ptr_u_ = 0.0, ptr_v_ = 0.0;
  double missing_s_ = 0.0;
  bool returning_ = false;
};

std::vector<Box3> parse_boxes(const ironlark::json::Value &meta, const char *list_key, const char *single_key) {
  std::vector<Box3> out;
  auto push_one = [&](const ironlark::json::Value &b) {
    if (!b.is_obj()) return;
    const auto &x = b["x"];
    const auto &y = b["y"];
    const auto &z = b["z"];
    if (x.size() >= 2 && y.size() >= 2 && z.size() >= 2)
      out.push_back(
          {x[0].num_or(), x[1].num_or(), y[0].num_or(), y[1].num_or(), z[0].num_or(), z[1].num_or()});
  };
  if (meta.has(list_key) && meta[list_key].is_arr() && meta[list_key].size() > 0) {
    for (size_t i = 0; i < meta[list_key].size(); ++i)
      push_one(meta[list_key][i]);
  } else if (meta.has(single_key)) {
    push_one(meta[single_key]);
  }
  return out;
}

std::string read_flight_state(const std::string &path) {
  if (::access(path.c_str(), F_OK) != 0) return {};
  try {
    ironlark::json::Value v = ironlark::json::parse_file(path);
    return v["state"].str_or();
  } catch (...) {
    return {};
  }
}

void write_atomic_file(const fs::path &path, const std::string &content) {
  std::string tmp = path.string() + ".tmp";
  if (FILE *f = std::fopen(tmp.c_str(), "wb")) {
    if (!content.empty()) std::fwrite(content.data(), 1, content.size(), f);
    std::fclose(f);
  }
  std::rename(tmp.c_str(), path.c_str());
}

// Native zero-dependency MAVLink v1 PARAM_SET injector on SITL serial1 (TCP 127.0.0.1:5762).
// Eliminates the separate sim_gps_zone.py Python process and 50 ms file-polling latency.
class GpsZoneInjector {
public:
  ~GpsZoneInjector() { close_sock(); }

  void set_denied(bool denied) { desired_ = denied ? 1 : 0; }

  void poll() {
    if (desired_ < 0) return;
    if (fd_ < 0) {
      try_connect();
      return;
    }
    uint8_t rx[512];
    for (;;) {
      ssize_t n = ::recv(fd_, rx, sizeof(rx), MSG_DONTWAIT);
      if (n > 0) {
        ready_ = true;
      } else if (n == 0) {
        close_sock();
        return;
      } else {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINPROGRESS) break;
        close_sock();
        return;
      }
    }
    if (ready_ && desired_ != applied_) {
      float enable_val = desired_ ? 0.0f : 1.0f;
      float sats_val = desired_ ? 0.0f : 10.0f;
      if (send_param_set("SIM_GPS1_NUMSATS", sats_val) && send_param_set("SIM_GPS1_ENABLE", enable_val)) {
        applied_ = desired_;
        std::printf("[sim-env] GPS %s (SIM_GPS1_ENABLE=%d, NUMSATS=%d)\n", desired_ ? "DENIED" : "RESTORED",
                    static_cast<int>(enable_val), static_cast<int>(sats_val));
        std::fflush(stdout);
      } else {
        close_sock();
      }
    }
  }

private:
  void close_sock() {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
    ready_ = false;
  }

  void try_connect() {
    int fd = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK, 0);
    if (fd < 0) return;
    const char *inst_env = std::getenv("IRONLARK_INSTANCE");
    const int inst = (inst_env && *inst_env) ? std::max(0, std::atoi(inst_env)) : 0;
    struct sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(5762 + 10 * inst));
    ::inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
    int r = ::connect(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr));
    if (r == 0 || errno == EINPROGRESS) {
      fd_ = fd;
    } else {
      ::close(fd);
    }
  }

  bool send_param_set(const char *name, float val) {
    uint8_t pkt[31]{};
    pkt[0] = 0xFE;
    pkt[1] = 23;
    pkt[2] = seq_++;
    pkt[3] = 254;
    pkt[4] = 0;
    pkt[5] = 23;
    std::memcpy(pkt + 6, &val, 4);
    pkt[10] = 1;  // target_system
    pkt[11] = 1;  // target_component
    std::strncpy(reinterpret_cast<char *>(pkt + 12), name, 16);
    pkt[28] = 2;  // MAV_PARAM_TYPE_INT8
    uint16_t crc = ironlark::mavlink_crc16_x25(pkt + 1, 28, 168);
    pkt[29] = static_cast<uint8_t>(crc & 0xFF);
    pkt[30] = static_cast<uint8_t>((crc >> 8) & 0xFF);
    ssize_t w = ::send(fd_, pkt, sizeof(pkt), MSG_NOSIGNAL);
    return w == static_cast<ssize_t>(sizeof(pkt));
  }

  int fd_ = -1;
  bool ready_ = false;
  int desired_ = -1;
  int applied_ = -1;
  uint8_t seq_ = 0;
};

struct Extractor {
  WbFieldRef rot;
  double speed;
};

class ObserverRunner {
public:
  enum MovieState { MovieOff, MovieIdle, MovieRecording, MovieFinalizing, MovieDone };

  bool init() {
    const char *no_spec = std::getenv("IRONLARK_NO_SPECTATOR");
    const bool want_spectator = (!no_spec || std::strcmp(no_spec, "1") != 0);
    const char *no_pace = std::getenv("IRONLARK_NO_PACING");
    no_pacing_ = (no_pace && std::strcmp(no_pace, "1") == 0);
    const int basic_ms = std::max(1, static_cast<int>(std::llround(wb_robot_get_basic_time_step())));
    active_step_ms_ = want_spectator ? basic_ms : 10;
    drone_ = wb_supervisor_node_get_from_def("IRONLARK_DRONE");
    if (!drone_) {
      std::fprintf(stderr, "flight_observer: DEF IRONLARK_DRONE not found in world.\n");
      return false;
    }
    wb_supervisor_node_enable_pose_tracking(drone_, active_step_ms_, nullptr);

    const char *dest = std::getenv("IRONLARK_RUN_DIR");
    if (!dest || !*dest) {
      std::fprintf(stderr, "Start this world through ./ironlark so its evaluation output has a destination.\n");
      return false;
    }
    run_ = fs::path(dest);

    fs::path sim_meta_path = run_ / "sim-meta.json";
    if (fs::is_regular_file(sim_meta_path)) {
      ironlark::json::Value meta = ironlark::json::parse_file(sim_meta_path.string());
      if (meta.is_obj() && meta.size() > 0) {
        has_sim_meta_ = true;
        gps_denied_boxes_ = parse_boxes(meta, "gps_denied_boxes", "gps_denied_box");
        interior_boxes_ = parse_boxes(meta, "interior_boxes", "interior_box");
      }
    }

    const char *fs_env = std::getenv("IRONLARK_FAST_START");
    fast_start_ = (fs_env && std::strcmp(fs_env, "1") == 0);
    cur_step_ms_ = fast_start_ ? 10 : active_step_ms_;
    if (want_spectator) camera_ = std::make_unique<SmartCamera>(interior_boxes_, cur_step_ms_ / 1000.0);

    for (const auto &[name, speed] :
         std::array<std::pair<const char *, double>, 2>{{{"PUMP_EXTRACTOR", 3.1}, {"MINE_EXTRACTOR", -2.4}}}) {
      WbNodeRef n = wb_supervisor_node_get_from_def(name);
      if (n) extractors_.push_back({wb_supervisor_node_get_field(n, "rotation"), speed});
    }

    if (has_sim_meta_) {
      std::string geom_json;
      export_collision_geometry_json({"IRONLARK_DRONE"}, geom_json);
      write_atomic_file(run_ / "world-obstacles.json", geom_json);
      wb_supervisor_node_enable_contact_points_tracking(drone_, 100, true);
    }

    if (FILE *f = std::fopen((run_ / "world-ready").c_str(), "wb")) std::fclose(f);

    WbNodeRef root = wb_supervisor_node_get_root();
    WbFieldRef root_ch = wb_supervisor_node_get_field(root, "children");
    WbNodeRef world_info = nullptr;
    int rcount = wb_supervisor_field_get_count(root_ch);
    for (int i = 0; i < rcount; ++i) {
      WbNodeRef c = wb_supervisor_field_get_mf_node(root_ch, i);
      if (c && std::strcmp(wb_supervisor_node_get_type_name(c), "WorldInfo") == 0) {
        world_info = c;
        break;
      }
    }
    fps_field_ = world_info ? wb_supervisor_node_get_field(world_info, "FPS") : nullptr;
    frame_fps_ = fps_field_ ? wb_supervisor_field_get_sf_float(fps_field_) : 60.0;

    pacer_ = std::make_unique<RealTimePacer>(active_step_ms_ / 1000.0);
    const char *shm_env = std::getenv("IRONLARK_SHM");
    scans_ = std::make_unique<ScanPacer>(shm_env ? std::string(shm_env) : std::string());
    const char *movie_env = std::getenv("IRONLARK_MOVIE");
    movie_path_ = (movie_env && *movie_env) ? std::string(movie_env) : std::string();
    movie_state_ = movie_path_.empty() ? MovieOff : MovieIdle;

    flight_state_path_ = (run_ / "flight-state.json").string();
    report_path_ = (run_ / "autonomy_report.json").string();

    wb_supervisor_simulation_set_mode(WB_SUPERVISOR_SIMULATION_MODE_FAST);
    if (!fast_start_ && !no_pacing_) pacer_->start(wb_robot_get_time());

    gt_ = std::fopen((run_ / "ground_truth.jsonl").c_str(), "w");
    if (!gt_) {
      std::perror("ground_truth.jsonl");
      return false;
    }
    std::setvbuf(gt_, nullptr, _IOLBF, 0);
    line_buf_.reserve(512);
    return true;
  }

  ~ObserverRunner() {
    if (gt_) {
      std::fclose(gt_);
      gt_ = nullptr;
    }
  }

  int cur_step_ms() const { return cur_step_ms_; }

  int step() {
    double now = wb_robot_get_time();
    int64_t now_ms = std::llround(now * 1000.0);

    const double *pose = nullptr;
    Vec3 position{0.0, 0.0, 0.0};
    if (camera_ || now_ms % 100 == 0) {
      pose = wb_supervisor_node_get_pose(drone_, nullptr);
      position = {pose[3], pose[7], pose[11]};
      if (camera_) camera_->update(position, std::atan2(pose[4], pose[0]));
    }

    if (now_ms % 50 == 0 && !extractors_.empty()) {
      for (const auto &ex : extractors_) {
        double a = std::fmod(ex.speed * now, kTau);
        if (a < 0.0) a += kTau;
        double rot[4] = {1.0, 0.0, 0.0, a};
        wb_supervisor_field_set_sf_rotation(ex.rot, rot);
      }
    }

    if (now_ms % 1000 == 0 && !fast_start_ && !no_pacing_ && movie_state_ != MovieRecording) {
      pacer_->update();
    }

    if (now_ms % 100 == 0) {
      std::string state;
      if (fast_start_ || movie_state_ != MovieOff) state = read_flight_state(flight_state_path_);
      if (fast_start_ && !state.empty() && state != "CONNECTING" && state != "WAITING_FOR_POSITION") {
        if (fps_field_) wb_supervisor_field_set_sf_float(fps_field_, movie_path_.empty() ? frame_fps_ : 30.0);
        cur_step_ms_ = active_step_ms_;
        if (camera_) camera_->set_dt(cur_step_ms_ / 1000.0);
        if (!no_pacing_) pacer_->start(now);
        fast_start_ = false;
      }
      if (movie_state_ == MovieIdle && (state == "ARMING" || state == "TAKING_OFF")) {
        if (fps_field_) wb_supervisor_field_set_sf_float(fps_field_, 30.0);
        wb_supervisor_movie_start_recording(movie_path_.c_str(), 1920, 1080, 0, 80, 1, false);
        movie_state_ = MovieRecording;
      } else if (movie_state_ == MovieRecording) {
        if (state == "LANDING") saw_landing_ = true;
        if (saw_landing_ && !has_movie_stop_ &&
            (state == "COMPLETED" || state == "STANDBY" || ::access(report_path_.c_str(), F_OK) == 0)) {
          movie_stop_at_ = now + 2.0;
          has_movie_stop_ = true;
        }
        if (has_movie_stop_ && now >= movie_stop_at_) {
          wb_supervisor_movie_stop_recording();
          movie_state_ = MovieFinalizing;
        }
      } else if (movie_state_ == MovieFinalizing) {
        if (wb_supervisor_movie_is_ready() || wb_supervisor_movie_failed()) {
          write_atomic_file(run_ / "movie-done", wb_supervisor_movie_failed() ? "failed\n" : "ok\n");
          movie_state_ = MovieDone;
        }
      }

      bool denied = false;
      for (const auto &b : gps_denied_boxes_) {
        if (in_box(position, b)) {
          denied = true;
          break;
        }
      }
      if (!gps_denied_boxes_.empty()) {
        if (static_cast<int>(denied) != last_denied_) {
          char buf[128];
          std::snprintf(buf, sizeof(buf), "{\"denied\": %s, \"time\": %.15g}\n", denied ? "true" : "false", now);
          write_atomic_file(run_ / "gps-denied.json", buf);
          last_denied_ = static_cast<int>(denied);
          gps_injector_.set_denied(denied);
        }
        gps_injector_.poll();
      }

      const double *vel = wb_supervisor_node_get_velocity(drone_);
      line_buf_.clear();
      line_buf_ += "{\"time\":";
      append_double(line_buf_, now);
      line_buf_ += ",\"position\":";
      append_vec3(line_buf_, position);
      line_buf_ += ",\"velocity\":[";
      for (int i = 0; i < 6; ++i) {
        if (i) line_buf_.push_back(',');
        append_double(line_buf_, vel[i]);
      }
      line_buf_ += "],\"orientation\":[";
      const int idx[9] = {0, 1, 2, 4, 5, 6, 8, 9, 10};
      for (int i = 0; i < 9; ++i) {
        if (i) line_buf_.push_back(',');
        append_double(line_buf_, pose[idx[i]]);
      }
      line_buf_ += "],\"gps_denied\":";
      line_buf_ += denied ? "true" : "false";

      if (has_sim_meta_ && position[2] > 0.4) {
        int n_contacts = 0;
        WbContactPoint *cps = wb_supervisor_node_get_contact_points(drone_, true, &n_contacts);
        if (cps && n_contacts > 0) {
          int cap = std::min(n_contacts, 4);
          line_buf_ += ",\"contacts\":[";
          for (int i = 0; i < cap; ++i) {
            if (i) line_buf_.push_back(',');
            char cb[96];
            std::snprintf(cb, sizeof(cb), "[%.3f,%.3f,%.3f]", std::round(cps[i].point[0] * 1000.0) / 1000.0,
                          std::round(cps[i].point[1] * 1000.0) / 1000.0, std::round(cps[i].point[2] * 1000.0) / 1000.0);
            line_buf_ += cb;
          }
          line_buf_.push_back(']');
        }
      }
      line_buf_ += "}\n";
      std::fwrite(line_buf_.data(), 1, line_buf_.size(), gt_);
    }

    int pace_offset = no_pacing_ ? 20 : 80;
    if (has_sim_meta_ && now_ms % 100 == pace_offset) {
      scans_->wait(now_ms - pace_offset);
      if (now_ms % 5000 == pace_offset && scans_->waits > 0) {
        std::printf("Lidar pacing waited %.3f s across %d scans\n", scans_->seconds, scans_->waits);
        std::fflush(stdout);
      }
    }
    if (!no_pacing_) pacer_->wait(now);
    int rem = static_cast<int>(now_ms % cur_step_ms_);
    return rem ? (cur_step_ms_ - rem) : cur_step_ms_;
  }

private:
  WbNodeRef drone_ = nullptr;
  WbFieldRef fps_field_ = nullptr;
  fs::path run_;
  bool has_sim_meta_ = false;
  bool fast_start_ = false;
  bool no_pacing_ = false;
  int active_step_ms_ = 10;
  int cur_step_ms_ = 10;
  double frame_fps_ = 60.0;
  std::vector<Box3> gps_denied_boxes_;
  std::vector<Box3> interior_boxes_;
  std::unique_ptr<SmartCamera> camera_;
  std::vector<Extractor> extractors_;
  std::unique_ptr<RealTimePacer> pacer_;
  std::unique_ptr<ScanPacer> scans_;
  std::string movie_path_;
  MovieState movie_state_ = MovieOff;
  bool has_movie_stop_ = false;
  double movie_stop_at_ = 0.0;
  bool saw_landing_ = false;
  std::string flight_state_path_;
  std::string report_path_;
  FILE *gt_ = nullptr;
  int last_denied_ = -1;
  GpsZoneInjector gps_injector_;
  std::string line_buf_;
};

}  // namespace

#ifdef IRONLARK_INPROC_PLUGIN

extern "C" {

__attribute__((visibility("default"))) void *wb_inproc_create(const WbInprocApi *api, void *robot) {
  if (!api || api->abi_version < 2 || !robot) return nullptr;
  g_inproc_api = api;
  g_inproc_robot = robot;
  auto *runner = new ObserverRunner();
  if (!runner->init()) {
    delete runner;
    return nullptr;
  }
  return runner;
}

__attribute__((visibility("default"))) int wb_inproc_step(void *ctx, int /*dt_ms*/) {
  auto *runner = static_cast<ObserverRunner *>(ctx);
  if (!runner || g_inproc_api->should_stop(g_inproc_robot)) return -1;
  return runner->step();
}

__attribute__((visibility("default"))) void wb_inproc_destroy(void *ctx) {
  delete static_cast<ObserverRunner *>(ctx);
  g_inproc_api = nullptr;
  g_inproc_robot = nullptr;
}

}  // extern "C"

#else

int main() {
  wb_robot_init();
  ObserverRunner runner;
  if (!runner.init()) {
    wb_robot_cleanup();
    return 1;
  }
  while (wb_robot_step(runner.cur_step_ms()) != -1)
    runner.step();
  wb_robot_cleanup();
  return 0;
}

#endif
