// Ironlark Pure C++20 Autonomy Executable (ironlark-autonomy).
// Zero Python, zero NumPy, zero SciPy, zero ctypes, zero ROS 2, zero Docker.
// Reads strictly onboard sensors from lock-free /dev/shm (IMU, LiDAR, camera, static TF),
// talks to ArduPilot SITL over TCP MAVLink, serves the Supervisory GCS HTTP/1.1 dashboard,
// and executes outdoor-to-interior GPS-denied autonomous missions.

#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gcs_server.hpp"
#include "json_mini.hpp"
#include "lio_map.hpp"
#include "math_kernels.hpp"
#include "mavlink_pilot.hpp"
#include "trajectory.hpp"

namespace fs = std::filesystem;
using ironlark::kernels::Vec3;
using ironlark::nav::Bounds3D;

namespace {

std::atomic<bool> g_shutdown{false};

void handle_signal(int) {
  g_shutdown.store(true, std::memory_order_release);
}

constexpr std::pair<double, double> PLAN_Z_LEVEL{2.0, 2.45};
constexpr std::pair<double, double> PLAN_Z{2.0, 2.6};

struct MissionBrief {
  Vec3 home{0.0, 0.0, 2.2};
  Vec3 entrance_approach{0.0, 0.0, 2.2};
  Vec3 interior_entry{0.0, 0.0, 2.2};
  Bounds3D explore_bounds{-10, 10, -10, 10, 1.5, 3.0};
};

std::string read_file_bytes(const fs::path &p) {
  FILE *fp = std::fopen(p.c_str(), "rb");
  if (!fp) return {};
  std::fseek(fp, 0, SEEK_END);
  long sz = std::ftell(fp);
  std::rewind(fp);
  std::string out;
  if (sz > 0) {
    out.resize(static_cast<size_t>(sz));
    size_t n = std::fread(out.data(), 1, out.size(), fp);
    out.resize(n);
  }
  std::fclose(fp);
  return out;
}

MissionBrief parse_brief(const fs::path &path) {
  std::string raw = read_file_bytes(path);
  if (raw.empty()) throw std::runtime_error("Cannot open brief: " + path.string());
  auto root = ironlark::json::parse(raw);
  auto get_v3 = [&](const char *k) -> Vec3 {
    const auto &a = root.at(k).as_arr();
    return {a[0].as_num(), a[1].as_num(), a[2].as_num()};
  };
  MissionBrief b;
  b.home = get_v3("home");
  b.entrance_approach = get_v3("entrance_approach");
  b.interior_entry = get_v3("interior_entry");
  const auto &eb = root.at("explore_bounds");
  b.explore_bounds = {
      eb.at("x").as_arr()[0].as_num(), eb.at("x").as_arr()[1].as_num(), eb.at("y").as_arr()[0].as_num(),
      eb.at("y").as_arr()[1].as_num(), eb.at("z").as_arr()[0].as_num(), eb.at("z").as_arr()[1].as_num(),
  };
  return b;
}

fs::path find_gcs_html() {
  char buf[4096];
  ssize_t n = ::readlink("/proc/self/exe", buf, sizeof(buf) - 1);
  if (n > 0) {
    buf[n] = '\0';
    fs::path p = fs::path(buf).parent_path() / "gcs.html";
    if (fs::is_regular_file(p)) return p;
  }
  if (fs::is_regular_file("autonomy/gcs.html")) return "autonomy/gcs.html";
  return "gcs.html";
}

// ============================================================================
// SetpointStreamer (50 Hz autopilot-clock GUIDED PVA+yaw streamer)
// ============================================================================

class SetpointStreamer {
public:
  explicit SetpointStreamer(ironlark::mav::MavlinkPilot &pilot) : pilot_(pilot) {
    worker_ = std::thread(&SetpointStreamer::run, this);
  }

  ~SetpointStreamer() { shutdown(); }

  void shutdown() {
    if (stop_.exchange(true)) return;
    pilot_.wake_waiters();
    if (worker_.joinable()) worker_.join();
  }

  double now() const { return pilot_.has_sim_time() ? pilot_.sim_time() : 0.0; }
  bool enabled() const { return enabled_.load(std::memory_order_acquire); }

  void start(std::shared_ptr<const ironlark::traj::Trajectory> traj) {
    std::lock_guard<std::mutex> lk(mu_);
    active_ = std::move(traj);
    queue_.clear();
    enabled_.store(true, std::memory_order_release);
  }

  void stop() { enabled_.store(false, std::memory_order_release); }

  void commit(std::shared_ptr<const ironlark::traj::Trajectory> traj) {
    std::lock_guard<std::mutex> lk(mu_);
    std::vector<std::shared_ptr<const ironlark::traj::Trajectory>> kept;
    kept.reserve(queue_.size() + 1);
    for (auto &q : queue_) {
      if (q->t0 < traj->t0 - 1e-6) kept.push_back(std::move(q));
    }
    kept.push_back(std::move(traj));
    queue_.swap(kept);
  }

  std::shared_ptr<const ironlark::traj::Trajectory> at(double t) const {
    std::lock_guard<std::mutex> lk(mu_);
    auto cur = active_;
    for (const auto &q : queue_) {
      if (t >= q->t0)
        cur = q;
      else
        break;
    }
    return cur;
  }

  std::vector<double> gaps_snapshot() const {
    std::lock_guard<std::mutex> lk(gaps_mu_);
    return gaps_;
  }

private:
  void run() {
    bool has_next = false, has_last = false;
    double next_t = 0.0, last = 0.0;
    while (!pilot_.closing() && !stop_.load(std::memory_order_acquire)) {
      pilot_.wait_message(0.02);
      if (!pilot_.has_sim_time() || !enabled_.load(std::memory_order_acquire)) {
        has_next = has_last = false;
        continue;
      }
      double cur_now = pilot_.sim_time();
      if (has_next && cur_now < next_t) continue;

      std::shared_ptr<const ironlark::traj::Trajectory> tr;
      {
        std::lock_guard<std::mutex> lk(mu_);
        while (!queue_.empty() && cur_now >= queue_.front()->t0) {
          active_ = std::move(queue_.front());
          queue_.erase(queue_.begin());
        }
        tr = active_;
      }
      if (!tr) continue;

      auto st = tr->sample(cur_now);
      pilot_.send_pva_target(st.p, st.v, st.a, st.yaw, st.yaw_rate);

      if (has_last) {
        std::lock_guard<std::mutex> glk(gaps_mu_);
        if (gaps_.size() < 200000) {
          gaps_.push_back(std::round((cur_now - last) * 1000.0) / 1000.0);
        }
      }
      last = cur_now;
      has_last = true;
      next_t = (has_next && cur_now - next_t < ironlark::traj::DT) ? (next_t + ironlark::traj::DT)
                                                                   : (cur_now + ironlark::traj::DT);
      has_next = true;
    }
  }

  ironlark::mav::MavlinkPilot &pilot_;
  mutable std::mutex mu_;
  std::shared_ptr<const ironlark::traj::Trajectory> active_;
  std::vector<std::shared_ptr<const ironlark::traj::Trajectory>> queue_;
  std::atomic<bool> enabled_{false};
  std::atomic<bool> stop_{false};
  mutable std::mutex gaps_mu_;
  std::vector<double> gaps_;
  std::thread worker_;
};

// ============================================================================
// Path helpers
// ============================================================================

double path_length(const std::vector<Vec3> &path) {
  double total = 0.0;
  for (size_t i = 1; i < path.size(); ++i)
    total += ironlark::kernels::v3_dist(path[i], path[i - 1]);
  return total;
}

double path_min_clearance(const ironlark::traj::MapView &view, const std::vector<Vec3> &path) {
  if (path.empty()) return 0.0;
  double best = view.clearance_pt(path[0]);
  for (size_t i = 1; i < path.size(); ++i) {
    const Vec3 &a = path[i - 1], &b = path[i];
    double d = ironlark::kernels::v3_dist(b, a);
    int steps = std::max(1, static_cast<int>(std::ceil(d / 0.25)));
    for (int k = 1; k <= steps; ++k) {
      double u = static_cast<double>(k) / static_cast<double>(steps);
      Vec3 pt = {a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2])};
      best = std::min(best, view.clearance_pt(pt));
    }
  }
  return best;
}

bool frontier_stalled(double elapsed, double best_distance, double dx, double dy, const std::optional<Vec3> &velocity) {
  if (elapsed < 5.5) return false;
  if (elapsed >= 7.5 || !velocity) return true;
  double distance = std::hypot(dx, dy);
  double closing = ((*velocity)[0] * dx + (*velocity)[1] * dy) / std::max(1e-6, distance);
  return closing < 0.3 || (distance - best_distance + 0.6 > closing * (7.5 - elapsed));
}

std::vector<Vec3> exact_goal(const ironlark::traj::MapView &view, const std::vector<Vec3> &path, const Vec3 &goal,
                             bool allow_unknown) {
  if (path.empty()) return path;
  if (!(PLAN_Z.first <= goal[2] && goal[2] <= PLAN_Z.second)) return path;
  if (view.clearance_pt(goal) < 0.85) return path;
  const Vec3 &a = (path.size() > 1) ? path[path.size() - 2] : path.back();
  int steps1 = std::max(2, static_cast<int>(ironlark::kernels::v3_dist(goal, a) / ironlark::traj::DS) + 2);
  if (!view.any_blocked_segment(a, goal, steps1, allow_unknown)) {
    std::vector<Vec3> out(path.begin(), path.end() - 1);
    out.push_back(goal);
    return out;
  }
  const Vec3 &b = path.back();
  if (ironlark::kernels::v3_dist(goal, b) > 0.02) {
    int steps2 = std::max(2, static_cast<int>(ironlark::kernels::v3_dist(goal, b) / ironlark::traj::DS) + 2);
    if (!view.any_blocked_segment(b, goal, steps2, allow_unknown)) {
      std::vector<Vec3> out = path;
      out.push_back(goal);
      return out;
    }
  }
  return path;
}

// ============================================================================
// MissionExecutive
// ============================================================================

enum class NavStatus { Reached, Failed, Preempted };

struct NavStats {
  int plans = 0;
  int replan_blocked = 0;
  int replan_shorter = 0;
  int retime = 0;
  int brake = 0;
  int no_path = 0;
};

class MissionExecutive {
public:
  MissionExecutive(ironlark::mav::MavlinkPilot &pilot, ironlark::nav::NativePerception &perception,
                   const MissionBrief &brief)
      : pilot_(pilot), perception_(perception), brief_(brief), streamer_(pilot) {
    plan_s_.push_back(0.06);
    perception_.set_scan_callback([this] { notify_scan(); });
  }

  ~MissionExecutive() {
    perception_.set_scan_callback(nullptr);
    streamer_.shutdown();
  }

  void notify_scan() {
    {
      std::lock_guard<std::mutex> lk(cmd_mu_);
      ++scan_tick_;
    }
    cmd_cv_.notify_all();
  }

  void shutdown() {
    preempt();
    streamer_.shutdown();
  }

  void preempt() {
    {
      std::lock_guard<std::mutex> lk(cmd_mu_);
      preempt_.store(true, std::memory_order_release);
    }
    cmd_cv_.notify_all();
  }

  bool is_preempted() const {
    return preempt_.load(std::memory_order_acquire) || g_shutdown.load(std::memory_order_acquire);
  }

  void clear_preempt() { preempt_.store(false, std::memory_order_release); }

  bool wait_preempt(double seconds) {
    std::unique_lock<std::mutex> lk(cmd_mu_);
    return cmd_cv_.wait_for(lk, std::chrono::duration<double>(seconds), [&] {
      return preempt_.load(std::memory_order_acquire) || g_shutdown.load(std::memory_order_acquire);
    });
  }

  void wait_fly_tick(double seconds, uint64_t &seen_scan_tick) {
    std::unique_lock<std::mutex> lk(cmd_mu_);
    cmd_cv_.wait_for(lk, std::chrono::duration<double>(seconds), [&] {
      return preempt_.load(std::memory_order_acquire) || g_shutdown.load(std::memory_order_acquire) ||
             scan_tick_ != seen_scan_tick;
    });
    seen_scan_tick = scan_tick_;
  }

  void push_command(ironlark::json::Value cmd) {
    {
      std::lock_guard<std::mutex> lk(cmd_mu_);
      cmd_queue_.push_back(std::move(cmd));
      preempt_.store(true, std::memory_order_release);
    }
    cmd_cv_.notify_all();
  }

  bool has_pending_commands() const {
    std::lock_guard<std::mutex> lk(cmd_mu_);
    return !cmd_queue_.empty();
  }

  std::optional<ironlark::json::Value> drain_latest_command() {
    std::lock_guard<std::mutex> lk(cmd_mu_);
    std::optional<ironlark::json::Value> last;
    while (!cmd_queue_.empty()) {
      last = std::move(cmd_queue_.front());
      cmd_queue_.pop_front();
    }
    return last;
  }

  std::string submit_command(const ironlark::json::Value &cmd) {
    const std::string &kind = ironlark::gcs::validate_supervisory_command(cmd);
    push_command(cmd);
    pilot_.event("OPERATOR_CMD", ironlark::json::dump(cmd));
    std::string ack = "{\"ok\":true,\"accepted\":";
    ironlark::json::append_escaped(ack, kind);
    ack += "}";
    return ack;
  }

  void set_phase(const std::string &name, const std::string &detail = "") {
    {
      std::lock_guard<std::mutex> lk(gcs_mu_);
      phase_ = name;
    }
    pilot_.event(name, detail);
  }

  std::string gcs_state_json() {
    auto snap = perception_.snapshot();
    Vec3 p = perception_.nav_pos();
    double yaw = ironlark::kernels::quaternion_to_euler(ironlark::kernels::matrix_to_quaternion(snap.R))[2];
    double spd = ironlark::kernels::v3_norm(snap.v);

    double now_m = ironlark::mav::monotonic_sec();
    double vol = 0.0;
    {
      std::lock_guard<std::mutex> lk(vol_mu_);
      if (now_m - vol_cache_t_ >= 1.0) {
        Bounds3D all_b{-41.0, 41.0, -41.0, 41.0, 1.0, 3.5};
        vol_cache_val_ = std::round(perception_.map_free_volume_m3(all_b) * 10.0) / 10.0;
        vol_cache_t_ = now_m;
      }
      vol = vol_cache_val_;
    }

    std::string phase;
    std::vector<Vec3> path_s, fr_s;
    std::optional<Vec3> goal_s;
    std::optional<Bounds3D> box_s;
    {
      std::lock_guard<std::mutex> lk(gcs_mu_);
      phase = phase_;
      path_s = active_path_;
      goal_s = active_goal_;
      fr_s = active_frontiers_;
      box_s = active_explore_box_;
    }
    auto trail = perception_.trail_snapshot();
    auto events = pilot_.events_snapshot();

    std::string out;
    out.reserve(4096);
    out += "{\"phase\":";
    ironlark::json::append_escaped(out, phase);
    out += ",\"armed\":";
    out += pilot_.armed() ? "true" : "false";
    out += ",\"sim_time\":";
    if (pilot_.has_sim_time())
      ironlark::json::append_num(out, pilot_.sim_time());
    else
      out += "null";
    out += ",\"pos\":[";
    ironlark::json::append_num(out, p[0], 2);
    out += ',';
    ironlark::json::append_num(out, p[1], 2);
    out += ',';
    ironlark::json::append_num(out, p[2], 2);
    out += "],\"speed\":";
    ironlark::json::append_num(out, spd, 2);
    out += ",\"yaw\":";
    ironlark::json::append_num(out, yaw, 3);
    out += ",\"gps_fix\":";
    ironlark::json::append_i64(out, pilot_.gps_fix());
    out += ",\"ekf_source\":";
    ironlark::json::append_i64(out, pilot_.ekf_source());
    out += ",\"lio_healthy\":";
    out += snap.healthy ? "true" : "false";
    out += ",\"lio_inliers\":";
    ironlark::json::append_i64(out, snap.last_inliers);
    out += ",\"lio_scans\":";
    ironlark::json::append_i64(out, snap.scans);
    out += ",\"free_volume_m3\":";
    ironlark::json::append_num(out, vol, 1);
    out += ",\"frontiers_visited\":";
    ironlark::json::append_i64(out, frontiers_visited_.load(std::memory_order_relaxed));

    out += ",\"path\":[";
    for (size_t i = 0; i < path_s.size(); ++i) {
      if (i) out += ',';
      out += '[';
      ironlark::json::append_num(out, path_s[i][0], 2);
      out += ',';
      ironlark::json::append_num(out, path_s[i][1], 2);
      out += ']';
    }
    out += "],\"trail\":[";
    for (size_t i = 0; i < trail.size(); ++i) {
      if (i) out += ',';
      out += '[';
      ironlark::json::append_num(out, trail[i][0], 2);
      out += ',';
      ironlark::json::append_num(out, trail[i][1], 2);
      out += ']';
    }
    out += "],\"frontiers\":[";
    for (size_t i = 0; i < fr_s.size(); ++i) {
      if (i) out += ',';
      out += '[';
      ironlark::json::append_num(out, fr_s[i][0], 2);
      out += ',';
      ironlark::json::append_num(out, fr_s[i][1], 2);
      out += ']';
    }
    out += "],\"active_goal\":";
    if (goal_s) {
      out += '[';
      ironlark::json::append_num(out, (*goal_s)[0], 2);
      out += ',';
      ironlark::json::append_num(out, (*goal_s)[1], 2);
      out += ',';
      ironlark::json::append_num(out, (*goal_s)[2], 2);
      out += ']';
    } else {
      out += "null";
    }
    out += ",\"explore_box\":";
    if (box_s) {
      out += "{\"x\":[";
      ironlark::json::append_num(out, box_s->x0);
      out += ',';
      ironlark::json::append_num(out, box_s->x1);
      out += "],\"y\":[";
      ironlark::json::append_num(out, box_s->y0);
      out += ',';
      ironlark::json::append_num(out, box_s->y1);
      out += "],\"z\":[";
      ironlark::json::append_num(out, box_s->z0);
      out += ',';
      ironlark::json::append_num(out, box_s->z1);
      out += "]}";
    } else {
      out += "null";
    }
    out += ",\"events\":[";
    size_t ev_start = (events.size() > 18) ? (events.size() - 18) : 0;
    for (size_t i = ev_start; i < events.size(); ++i) {
      if (i > ev_start) out += ',';
      append_event_json(out, events[i]);
    }
    out += "]}";
    return out;
  }

  std::pair<std::string, std::string> gcs_map_json_and_etag() {
    double now_m = ironlark::mav::monotonic_sec();
    std::lock_guard<std::mutex> lk(map_cache_mu_);
    if (map_cache_body_.empty() || now_m - map_cache_t_ >= 0.85) {
      int nx = 0, ny = 0;
      Vec3 origin{};
      double res = 0.5;
      perception_.map_slice_2d(1.1, 3.2, nx, ny, origin, res, map_slice_cells_);
      map_cache_body_ = ironlark::gcs::encode_map_slice_json(nx, ny, origin, res, map_slice_cells_);
      uint32_t crc =
          ironlark::gcs::crc32_ieee(reinterpret_cast<const uint8_t *>(map_cache_body_.data()), map_cache_body_.size());
      char et[16];
      std::snprintf(et, sizeof(et), "\"%08x\"", crc);
      map_cache_etag_ = et;
      map_cache_t_ = now_m;
    }
    return {map_cache_body_, map_cache_etag_};
  }

  void ensure_airborne(double altitude = 2.2) {
    auto tick = [this] { this->tick(); };
    if (!pilot_.armed()) {
      streamer_.stop();
      pilot_.wait_ready_and_takeoff(altitude, tick);
    } else if (pilot_.custom_mode() != 4) {
      pilot_.set_mode(4, tick);
    }
    if (!streamer_.enabled()) {
      auto ekf = pilot_.ekf_local_webots();
      Vec3 here = ekf ? *ekf : perception_.nav_pos();
      streamer_.start(ironlark::traj::rest(streamer_.now(), here, pilot_.yaw_webots()));
    }
  }

  void land() {
    set_phase("LANDING");
    streamer_.stop();
    pilot_.land_and_disarm([this] { this->tick(); });
  }

  NavStatus fly_to_goal(const Vec3 &goal, bool allow_unknown = true, double tolerance = 0.85,
                        double sim_timeout = 75.0, std::optional<double> max_speed = std::nullopt,
                        bool abort_if_blocked = false, bool through = false, double normal_speed = 3.6,
                        std::optional<double> max_handoff = std::nullopt, bool allow_relaxed = false) {
    set_active_goal(goal);
    std::shared_ptr<const ironlark::traj::Trajectory> traj;
    bool traj_relaxed = false;
    auto map_buf = std::make_shared<ironlark::nav::OccupancyMap>();
    auto relaxed_buf = std::make_shared<ironlark::nav::OccupancyMap>();
    ironlark::traj::MapView view(std::static_pointer_cast<const ironlark::nav::OccupancyMap>(map_buf));
    ironlark::traj::MapView r_view(std::static_pointer_cast<const ironlark::nav::OccupancyMap>(relaxed_buf));
    bool has_view = false;
    int view_scans = -1;
    double last_plan = -999.0, last_retime = -999.0, last_log = -999.0;
    std::optional<double> blocked_since, diverged_since, unhealthy_since, pending_src_retime_t;
    double best_dist = std::numeric_limits<double>::infinity();
    double best_dist_t = streamer_.now();
    int leg_brakes = 0, leg_blocked = 0, stall_count = 0;
    int source = pilot_.ekf_source();
    double sim_start = streamer_.now();
    double wall_start = ironlark::mav::monotonic_sec();
    uint64_t seen_scan_tick = 0;

    for (;;) {
      if (is_preempted()) return NavStatus::Preempted;
      if (!pilot_.armed()) throw std::runtime_error("Autopilot disarmed mid-flight");

      auto snap = perception_.snapshot();
      pilot_.update_gps_ekf_transition(snap.healthy);
      double now = streamer_.now();
      auto ekf = pilot_.ekf_local_webots();
      Vec3 pos = (pilot_.ekf_source() == 1 && ekf) ? *ekf : perception_.nav_pos();

      if (now - sim_start > sim_timeout ||
          ironlark::mav::monotonic_sec() - wall_start > std::max(4.0 * sim_timeout, 120.0)) {
        brake_active(max_speed);
        return NavStatus::Failed;
      }

      if (abort_if_blocked) {
        double d_goal = std::hypot(pos[0] - goal[0], pos[1] - goal[1]);
        if (d_goal < best_dist - 0.6) {
          best_dist = d_goal;
          best_dist_t = now;
        } else if (frontier_stalled(now - best_dist_t, best_dist, goal[0] - pos[0], goal[1] - pos[1],
                                    traj ? pilot_.ekf_vel_webots() : std::nullopt)) {
          brake_active(max_speed);
          return NavStatus::Failed;
        }
      }

      if (traj && goal_reached(*traj, now, pos, tolerance, through, abort_if_blocked, max_speed, normal_speed,
                               max_handoff)) {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%.2f,%.2f,%.2f", traj->goal[0], traj->goal[1], traj->goal[2]);
        pilot_.event("ARRIVED", buf);
        if (!through) clear_active_nav();
        return NavStatus::Reached;
      }

      if (!snap.healthy && pilot_.ekf_source() == 2) {
        if (!unhealthy_since) unhealthy_since = now;
        if (now - *unhealthy_since >= 0.3 && traj) {
          brake_active(max_speed);
          traj.reset();
        }
        wait_preempt(0.02);
        continue;
      }
      unhealthy_since.reset();

      ekf = pilot_.ekf_local_webots();
      auto ekf_vel = pilot_.ekf_vel_webots();
      auto cur_at_now = streamer_.at(now);
      Vec3 ref = cur_at_now ? cur_at_now->sample(now).p : pos;
      double ekf_speed = ekf_vel ? std::hypot((*ekf_vel)[0], (*ekf_vel)[1]) : 0.0;
      if (ekf && std::hypot((*ekf)[0] - ref[0], (*ekf)[1] - ref[1]) > 0.9 && ekf_speed < 0.65) {
        if (!diverged_since) diverged_since = now;
        if (now - *diverged_since >= 1.5) {
          ++stall_count;
          pilot_.event("STALL_RECOVERY", "count=" + std::to_string(stall_count));
          streamer_.commit(ironlark::traj::rest(now, *ekf, pilot_.yaw_webots()));
          traj.reset();
          diverged_since.reset();
          last_plan = -999.0;
          if (stall_count >= 2) {
            clear_active_nav();
            return NavStatus::Failed;
          }
        }
      } else {
        diverged_since.reset();
      }

      bool new_scan = (snap.scans != view_scans);
      if (new_scan) {
        perception_.map_snapshot_into(*map_buf);
        map_buf->inflated_obstacles();
        view.invalidate_cache();
        has_view = true;
        view_scans = snap.scans;
      }
      auto lim = limits(max_speed, normal_speed);
      int hit_idx = -1;
      if (traj && new_scan && has_view) {
        if (traj_relaxed) {
          map_buf->relaxed_into(*relaxed_buf);
          relaxed_buf->inflated_obstacles();
          r_view.invalidate_cache();
          hit_idx = ironlark::traj::first_collision(r_view, traj->remaining_points(now), allow_unknown);
        } else {
          hit_idx = ironlark::traj::first_collision(view, traj->remaining_points(now), allow_unknown);
        }
      }

      if (hit_idx == 0 && !through) {
        if (traj && traj == braking_ && now < traj->t_motion_end()) {
          wait_preempt(ironlark::traj::DT);
          continue;
        }
        if (auto stop = stop_on_target(traj, goal, pos, ekf_vel, tolerance, lim)) {
          streamer_.commit(stop);
          braking_ = traj = stop;
          show_traj(*stop);
          continue;
        }
      }

      bool settling_on_goal = (!through && traj && traj->remaining_length(now) <= std::min(tolerance, 0.45) &&
                               ironlark::kernels::v3_dist_xy(pos, goal) <= std::min(tolerance, 0.45));
      double look_m = (pilot_.ekf_source() == 1) ? 16.0 : 9.0;
      bool blocked = (hit_idx >= 0 && !settling_on_goal && (hit_idx * 0.25 <= look_m || now - last_plan >= 0.8));
      bool periodic = (traj && now - last_plan >= 6.0);
      bool retry = (!traj && now - last_plan >= 0.45);

      if ((blocked || periodic || retry) && has_view) {
        double plan_start = streamer_.now();
        auto [t_r, start_st] = stitch();
        double t_wall = ironlark::mav::monotonic_sec();

        const ironlark::traj::MapView *plan_view = &view;
        bool used_relaxed = false;
        int max_exp = allow_unknown ? 7500 : 4500;
        auto path = plan_goal_path(*map_buf, *relaxed_buf, view, r_view, start_st.p, goal, allow_unknown,
                                   abort_if_blocked, allow_relaxed, max_exp, plan_view, used_relaxed);
        if (used_relaxed) lim = limits(max_speed.value_or(normal_speed), normal_speed);

        auto [cand, brk_prefix] = build_or_turnaround(path, *plan_view, start_st, goal, lim, t_r, allow_unknown,
                                                      max_exp, traj, blocked, leg_blocked);
        note_plan_time(t_wall, plan_start);

        if (cand && cand->t0 == t_r && streamer_.now() > t_r - 0.02 && ironlark::kernels::v3_norm(start_st.v) < 0.05) {
          cand->t0 = streamer_.now() + 0.06;
        }
        double commit_t0 = brk_prefix ? brk_prefix->t0 : (cand ? cand->t0 : -1.0);
        if (cand && streamer_.now() <= commit_t0 - 0.02) {
          last_plan = now;
          nav_stats_.plans += 1;
          if (blocked) {
            ++leg_blocked;
            nav_stats_.replan_blocked += 1;
          } else if (periodic) {
            nav_stats_.replan_shorter += 1;
          }
          commit_plan(cand, brk_prefix);
          traj = cand;
          traj_relaxed = used_relaxed;
          last_retime = now;
          blocked_since.reset();
          show_traj(*cand);
        } else if (cand) {
          last_plan = -std::numeric_limits<double>::infinity();
        } else if (!traj || blocked) {
          last_plan = now;
          ++leg_brakes;
          if (path.empty())
            nav_stats_.no_path += 1;
          else
            nav_stats_.brake += 1;
          brake_active(max_speed);
          traj.reset();
          set_active_path({});
          if (!blocked_since) blocked_since = now;
          if (abort_if_blocked && (now - *blocked_since > 2.0 || leg_brakes >= 3)) return NavStatus::Failed;
        } else {
          last_plan = now;
        }
      } else if (traj && has_view &&
                 ((traj->horizon_limited && new_scan && now - last_retime >= 0.85) || pilot_.ekf_source() != source ||
                  (pending_src_retime_t && now >= *pending_src_retime_t))) {
        maybe_retime_traj(traj, view, lim, allow_unknown, now, source, pending_src_retime_t, last_retime);
      }
      source = pilot_.ekf_source();

      if (now - last_log >= 5.0) {
        std::printf(
            "  [nav] t=%.1fs pos=(%.1f,%.1f,%.1f) goal=(%.1f,%.1f,%.1f) gps=%d src=%d lio=%s "
            "left=%.1fm plans=%d blk=%d brk=%d\n",
            now, pos[0], pos[1], pos[2], goal[0], goal[1], goal[2], pilot_.gps_fix(), pilot_.ekf_source(),
            snap.healthy ? "ok" : "BAD", traj ? traj->remaining_length(now) : -1.0, nav_stats_.plans,
            nav_stats_.replan_blocked, nav_stats_.brake);
        std::fflush(stdout);
        last_log = now;
      }
      wait_fly_tick(0.01, seen_scan_tick);
    }
  }

  NavStatus explore_region(const Bounds3D &bounds, int max_frontiers = 4, double budget_s = 75.0) {
    set_active_explore_box(bounds);
    Vec3 pos0 = perception_.nav_pos();
    std::vector<Vec3> visited = {pos0};
    double start_sim = pilot_.has_sim_time() ? pilot_.sim_time() : 0.0;

    while ((static_cast<int>(visited.size()) - 1 < max_frontiers ||
            (frontiers_visited_.load(std::memory_order_relaxed) == 0 &&
             static_cast<int>(visited.size()) - 1 < max_frontiers + 2)) &&
           ((pilot_.has_sim_time() ? pilot_.sim_time() : 0.0) - start_sim) < budget_s) {
      if (is_preempted()) return NavStatus::Preempted;
      std::optional<Vec3> target;
      bool target_relaxed = false;
      bool target_allow_unk = false;
      {
      Vec3 pos = perception_.nav_pos();
      auto snap_sp = std::make_shared<ironlark::nav::OccupancyMap>();
      perception_.map_snapshot_into(*snap_sp);
      auto &snap = *snap_sp;
      auto cands = snap.frontiers(bounds, pos, visited, 3.2);
      set_active_frontiers(cands);

      auto vel = pilot_.ekf_vel_webots();
      double vx = vel ? (*vel)[0] : 0.0, vy = vel ? (*vel)[1] : 0.0;
      double v_spd = std::hypot(vx, vy);

      std::vector<std::pair<double, Vec3>> scored;
      size_t top_n = std::min<size_t>(8, cands.size());
      scored.reserve(top_n);
      for (size_t rank = 0; rank < top_n; ++rank) {
        Vec3 c = cands[rank];
        c[2] = std::clamp(c[2], PLAN_Z_LEVEL.first + 0.1, PLAN_Z_LEVEL.second - 0.1);
        double dx = c[0] - pos[0], dy = c[1] - pos[1];
        double dn = std::hypot(dx, dy);
        double align = (v_spd > 0.35 && dn > 0.5) ? ((vx * dx + vy * dy) / (v_spd * dn)) : 0.0;
        scored.emplace_back(static_cast<double>(rank) - 0.8 * align, c);
      }
      std::sort(scored.begin(), scored.end(), [](const auto &a, const auto &b) { return a.first < b.first; });

      for (const auto &[_, cand] : scored) {
        if (!ironlark::nav::plan_path(snap, pos, cand, PLAN_Z_LEVEL, false, 1.35, 3000).empty() ||
            !ironlark::nav::plan_path(snap, pos, cand, PLAN_Z, false, 1.35, 3000).empty()) {
          target = cand;
          break;
        }
      }

      std::optional<ironlark::nav::OccupancyMap> r_snap_opt;
      std::optional<ironlark::traj::MapView> snap_view_opt;
      auto ensure_relaxed = [&] {
        if (!r_snap_opt) r_snap_opt = snap.relaxed_copy();
        if (!snap_view_opt) snap_view_opt.emplace(snap_sp);
      };

      if (!target && !scored.empty()) {
        ensure_relaxed();
        const int n_unk = (frontiers_visited_.load() == 0) ? 2 : 1;
        for (int ui = 0; ui < n_unk && !target; ++ui) {
          bool unk_opt = (ui == 1);
          for (const auto &[_, cand] : scored) {
            auto p = ironlark::nav::plan_path(*r_snap_opt, pos, cand, PLAN_Z_LEVEL, unk_opt, 1.35, 4000);
            if (p.empty()) p = ironlark::nav::plan_path(*r_snap_opt, pos, cand, PLAN_Z, unk_opt, 1.35, 4000);
            if (p.empty() || path_min_clearance(*snap_view_opt, p) < 1.25) continue;
            target = cand;
            target_relaxed = true;
            target_allow_unk = unk_opt;
            break;
          }
        }
      }
      if (!target && frontiers_visited_.load() == 0) {
        int lo[3], hi[3];
        snap.world_to_idx({bounds.x0 + 5.0, bounds.y0, 2.0}, lo[0], lo[1], lo[2]);
        snap.world_to_idx({bounds.x1, bounds.y1, 2.5}, hi[0], hi[1], hi[2]);
        for (int k = 0; k < 3; ++k) lo[k] = std::max(0, lo[k]);
        hi[0] = std::min(snap.nx - 1, hi[0]);
        hi[1] = std::min(snap.ny - 1, hi[1]);
        hi[2] = std::min(snap.nz - 1, hi[2]);
        std::vector<Vec3> pts;
        if (hi[0] >= lo[0] && hi[1] >= lo[1] && hi[2] >= lo[2]) {
          ensure_relaxed();
          const auto &inf = snap.inflated_obstacles();
          const auto &clr2d = snap_view_opt->clear2d();
          for (int x = lo[0]; x <= hi[0]; ++x) {
            for (int y = lo[1]; y <= hi[1]; ++y) {
              if (clr2d[x * snap.ny + y] < 1.45) continue;
              for (int z = lo[2]; z <= hi[2]; ++z) {
                int idx = snap.flat_idx(x, y, z);
                if (snap.grid[idx] < -0.45f && !inf[idx]) pts.push_back(snap.idx_to_world(x, y, z));
              }
            }
          }
        }
        std::sort(pts.begin(), pts.end(), [](const Vec3 &a, const Vec3 &b) {
          return (a[0] + 0.35 * std::abs(a[1])) > (b[0] + 0.35 * std::abs(b[1]));
        });
        size_t step = std::max<size_t>(1, pts.size() / 12);
        for (size_t i = 0, tried = 0; i < pts.size() && tried < 12; i += step, ++tried) {
          const Vec3 &cand = pts[i];
          bool close = std::any_of(visited.begin(), visited.end(), [&](const Vec3 &v) {
            return std::hypot(cand[0] - v[0], cand[1] - v[1]) < 3.2;
          });
          if (close) continue;
          if (!ironlark::nav::plan_path(snap, pos, cand, PLAN_Z, false, 1.35, 3500).empty()) {
            target = cand;
            break;
          }
          auto rp = ironlark::nav::plan_path(*r_snap_opt, pos, cand, PLAN_Z, false, 1.35, 3500);
          if (!rp.empty() && path_min_clearance(*snap_view_opt, rp) >= 1.25) {
            target = cand;
            target_relaxed = true;
            break;
          }
        }
      }
      }
      if (!target) break;

      double eff_budget =
          frontiers_visited_.load(std::memory_order_relaxed) > 0 ? std::min(budget_s, 25.0) : budget_s;
      double rem_budget = eff_budget - ((pilot_.has_sim_time() ? pilot_.sim_time() : 0.0) - start_sim);
      if (frontiers_visited_.load(std::memory_order_relaxed) > 0 && rem_budget < 8.0) break;
      double leg_timeout = std::clamp(rem_budget, 8.0, 28.0);

      char det[64];
      std::snprintf(det, sizeof(det), "(%.1f, %.1f, %.1f)", (*target)[0], (*target)[1], (*target)[2]);
      set_phase("EXPLORE_FRONTIER", det);
      NavStatus status = fly_to_goal(*target, target_allow_unk, 1.3, leg_timeout, std::nullopt, true, true, 3.6,
                                     std::nullopt, target_relaxed);
      if (status == NavStatus::Preempted) return NavStatus::Preempted;
      visited.push_back(*target);
      if (status == NavStatus::Reached) frontiers_visited_.fetch_add(1, std::memory_order_relaxed);
    }

    free_volume_m3_ = std::round(perception_.map_free_volume_m3(bounds) * 10.0) / 10.0;
    set_active_frontiers({});
    set_active_explore_box(std::nullopt);
    return NavStatus::Reached;
  }

  NavStatus settle_over(const Vec3 &target, double timeout_s = 4.5) {
    auto [t_r, start] = stitch();
    double distance = ironlark::kernels::v3_dist(start.p, target);
    std::shared_ptr<ironlark::traj::Trajectory> hop;
    if (distance > 0.05 || ironlark::kernels::v3_norm(start.v) > 0.05) {
      ironlark::traj::Limits lim;
      lim.v_max = 0.8;
      hop = ironlark::traj::build({start.p, target}, start, nullptr, lim, t_r, true, target);
      if (hop) streamer_.commit(hop);
    }
    double start_sim = streamer_.now();
    while (!is_preempted()) {
      auto snap = perception_.snapshot();
      pilot_.update_gps_ekf_transition(snap.healthy);
      Vec3 err = ironlark::kernels::v3_sub(target, perception_.nav_pos());
      double now = streamer_.now();
      bool finished = (!hop || now >= hop->t_motion_end());
      bool settled = (std::hypot(err[0], err[1]) <= 0.10 && std::hypot(snap.v[0], snap.v[1]) <= 0.10);
      if ((finished && settled) || (now - start_sim >= timeout_s)) {
        if (distance > 0.35) {
          char buf[64];
          std::snprintf(buf, sizeof(buf), "%.2f,%.2f,%.2f", target[0], target[1], target[2]);
          pilot_.event("ARRIVED", buf);
        }
        return NavStatus::Reached;
      }
      wait_preempt(0.02);
    }
    return NavStatus::Preempted;
  }

  void hold_loop() {
    clear_active_nav();
    set_active_frontiers({});
    set_active_explore_box(std::nullopt);
    set_phase(pilot_.armed() ? "HOLDING" : "STANDBY");
    if (pilot_.armed() && streamer_.enabled()) brake_active(2.1);
    while (!is_preempted()) {
      tick();
      wait_preempt(0.05);
    }
  }

  std::pair<NavStatus, std::string> execute_full_mission() {
    ensure_airborne(brief_.home[2]);

    set_phase("OUTDOOR_TRANSIT");
    NavStatus st = fly_to_goal(brief_.entrance_approach, true, 1.1, 70.0, std::nullopt, false, true);
    if (st != NavStatus::Reached) return {st, "Failed to reach cave entrance approach"};

    set_phase("ENTERING_INTERIOR");
    st = fly_to_goal(brief_.interior_entry, true, 1.0, 45.0, std::nullopt, false, true, 3.6, 1.8);
    if (st != NavStatus::Reached) return {st, "Failed to enter cave interior"};

    set_phase("EXPLORING_INTERIOR");
    if (explore_region(brief_.explore_bounds, 4, 75.0) == NavStatus::Preempted) return {NavStatus::Preempted, {}};

    set_phase("EXITING_INTERIOR");
    st = fly_to_goal(brief_.interior_entry, true, 1.2, 45.0, std::nullopt, false, true);
    if (st != NavStatus::Reached) return {st, "Failed to reach cave exit staging point"};
    st = fly_to_goal(brief_.entrance_approach, true, 1.2, 45.0, std::nullopt, false, true);
    if (st != NavStatus::Reached) return {st, "Failed to exit cave outdoors"};

    set_phase("RETURNING_HOME");
    st = fly_to_goal(brief_.home, true, 0.6, 75.0);
    if (st != NavStatus::Reached) return {st, "Failed to return to home pad"};
    if (settle_over(brief_.home, 4.5) == NavStatus::Preempted) return {NavStatus::Preempted, {}};
    land();
    set_phase("COMPLETED");
    return {NavStatus::Reached, {}};
  }

  __attribute__((noinline, cold)) void write_report(const fs::path &run_dir, bool passed, const std::string &error) {
    int scan_count = 0;
    auto lio_trace = perception_.lio_log_snapshot(scan_count);
    {
      FILE *fp = std::fopen((run_dir / "lio_trajectory.jsonl").c_str(), "wb");
      if (fp) {
        std::string line;
        line.reserve(256);
        for (const auto &r : lio_trace) {
          line.clear();
          line += "{\"time\":";
          ironlark::json::append_num(line, r.time, 3);
          line += ",\"position\":[";
          ironlark::json::append_num(line, r.position[0], 4);
          line += ',';
          ironlark::json::append_num(line, r.position[1], 4);
          line += ',';
          ironlark::json::append_num(line, r.position[2], 4);
          line += "],\"yaw_deg\":";
          ironlark::json::append_num(line, r.yaw_deg, 2);
          line += ",\"healthy\":";
          line += r.healthy ? "true" : "false";
          line += ",\"inliers\":";
          ironlark::json::append_i64(line, r.inliers);
          line += ",\"rmse\":";
          ironlark::json::append_num(line, r.rmse, 4);
          line += "}\n";
          std::fwrite(line.data(), 1, line.size(), fp);
        }
        std::fclose(fp);
      }
    }

    auto timing = perception_.timing_snapshot();
    auto gaps = streamer_.gaps_snapshot();
    std::sort(gaps.begin(), gaps.end());
    auto switches = pilot_.source_switches_snapshot();
    auto events = pilot_.events_snapshot();

    std::string out;
    out.reserve(32768);
    out += "{\n";
    out += "  \"passed\": ";
    out += passed ? "true" : "false";
    out += ",\n";
    out += "  \"mission\": \"outdoor-to-cave-exploration\",\n";
    out += "  \"estimator\": \"EKF3\",\n";
    if (!error.empty()) {
      out += "  \"error\": ";
      ironlark::json::append_escaped(out, error);
      out += ",\n";
    }
    out += "  \"frontiers_visited\": ";
    ironlark::json::append_i64(out, frontiers_visited_.load());
    out += ",\n";
    out += "  \"interior_free_volume_m3\": ";
    ironlark::json::append_num(out, free_volume_m3_, 1);
    out += ",\n";
    out += "  \"lio_scans\": ";
    ironlark::json::append_i64(out, scan_count);
    out += ",\n";
    out += "  \"vision_messages_sent\": ";
    ironlark::json::append_i64(out, pilot_.vision_sent());
    out += ",\n";
    out += "  \"gps_lost_observed\": ";
    out += pilot_.gps_lost_seen() ? "true" : "false";
    out += ",\n";

    out += "  \"ekf_source_switches\": [";
    for (size_t i = 0; i < switches.size(); ++i) {
      if (i) out += ", ";
      out += "{\"sim_time\": ";
      if (switches[i].has_sim_time)
        ironlark::json::append_num(out, switches[i].sim_time);
      else
        out += "null";
      out += ", \"source\": ";
      ironlark::json::append_i64(out, switches[i].source);
      out += ", \"reason\": ";
      ironlark::json::append_escaped(out, switches[i].reason);
      out += "}";
    }
    out += "],\n";

    out += "  \"timing\": {\n";
    out += "    \"sync_wait_max_s\": ";
    ironlark::json::append_num(out, timing.sync_wait_max_s);
    out += ",\n";
    out += "    \"unsynced_scans\": ";
    ironlark::json::append_i64(out, timing.unsynced_scans);
    out += ",\n";
    out += "    \"queue_lag_s\": [";
    for (size_t i = 0; i < timing.queue_lag_s.size(); ++i) {
      if (i) out += ',';
      ironlark::json::append_num(out, timing.queue_lag_s[i], 4);
    }
    out += "],\n    \"send_lag_s\": [";
    for (size_t i = 0; i < timing.send_lag_s.size(); ++i) {
      if (i) out += ',';
      ironlark::json::append_num(out, timing.send_lag_s[i], 4);
    }
    out += "],\n";
    if (!gaps.empty()) {
      size_t idx99 = static_cast<size_t>(0.99 * static_cast<double>(gaps.size() - 1));
      out += "    \"setpoint_gap_p99_s\": ";
      ironlark::json::append_num(out, gaps[idx99], 3);
      out += ",\n";
      out += "    \"setpoint_gap_max_s\": ";
      ironlark::json::append_num(out, gaps.back(), 3);
      out += ",\n";
    }
    if (!plan_wall_s_.empty()) {
      std::vector<double> pw(plan_wall_s_.begin(), plan_wall_s_.end());
      out += "    \"plan_s_p50\": ";
      ironlark::json::append_num(out, ironlark::traj::percentile(pw, 50.0), 4);
      out += ",\n";
      out += "    \"plan_s_p95\": ";
      ironlark::json::append_num(out, ironlark::traj::percentile(pw, 95.0), 4);
      out += ",\n";
    }
    if (!queue_wait_s_.empty()) {
      std::vector<double> qw(queue_wait_s_.begin(), queue_wait_s_.end());
      out += "    \"queued_sim_s_p50\": ";
      ironlark::json::append_num(out, ironlark::traj::percentile(qw, 50.0), 4);
      out += ",\n";
      out += "    \"queued_sim_s_p95\": ";
      ironlark::json::append_num(out, ironlark::traj::percentile(qw, 95.0), 4);
      out += ",\n";
    }
    out += "    \"plan_s_max\": ";
    ironlark::json::append_num(out, plan_s_max_, 3);
    out += "\n";
    out += "  },\n";

    out += "  \"nav\": {\n";
    out += "    \"plans\": ";
    ironlark::json::append_i64(out, nav_stats_.plans);
    out += ",\n";
    out += "    \"replan_blocked\": ";
    ironlark::json::append_i64(out, nav_stats_.replan_blocked);
    out += ",\n";
    out += "    \"replan_shorter\": ";
    ironlark::json::append_i64(out, nav_stats_.replan_shorter);
    out += ",\n";
    out += "    \"retime\": ";
    ironlark::json::append_i64(out, nav_stats_.retime);
    out += ",\n";
    out += "    \"brake\": ";
    ironlark::json::append_i64(out, nav_stats_.brake);
    out += ",\n";
    out += "    \"no_path\": ";
    ironlark::json::append_i64(out, nav_stats_.no_path);
    out += "\n";
    out += "  },\n";

    out += "  \"events\": [";
    for (size_t i = 0; i < events.size(); ++i) {
      if (i) out += ", ";
      append_event_json(out, events[i]);
    }
    out += "]\n}\n";

    fs::path tmp = run_dir / "autonomy_report.json.tmp";
    FILE *fp = std::fopen(tmp.c_str(), "wb");
    if (fp) {
      std::fwrite(out.data(), 1, out.size(), fp);
      std::fclose(fp);
      std::rename(tmp.c_str(), (run_dir / "autonomy_report.json").c_str());
    }
  }

private:
  static void append_event_json(std::string &out, const ironlark::mav::EventEntry &e) {
    out += "{\"state\":";
    ironlark::json::append_escaped(out, e.state);
    out += ",\"sim_time\":";
    if (e.has_sim_time)
      ironlark::json::append_num(out, e.sim_time);
    else
      out += "null";
    out += ",\"wall_seconds\":";
    ironlark::json::append_num(out, e.wall_seconds, 2);
    if (!e.detail.empty()) {
      out += ",\"detail\":";
      ironlark::json::append_escaped(out, e.detail);
    }
    out += '}';
  }

  void tick() {
    auto snap = perception_.snapshot();
    pilot_.update_gps_ekf_transition(snap.healthy);
  }

  double latency() const {
    double mx = 0.0;
    for (double v : plan_s_)
      mx = std::max(mx, v);
    return std::min(0.85, std::max(3.0 * ironlark::traj::DT, mx + 2.0 * ironlark::traj::DT));
  }

  void note_plan_time(double wall_start, double sim_start) {
    double seconds = ironlark::mav::monotonic_sec() - wall_start;
    double sim_elapsed = std::max(0.0, streamer_.now() - sim_start);
    if (plan_s_.size() >= 8) plan_s_.pop_front();
    plan_s_.push_back(sim_elapsed);
    if (plan_wall_s_.size() >= 20000) plan_wall_s_.pop_front();
    plan_wall_s_.push_back(seconds);
    plan_s_max_ = std::max(plan_s_max_, seconds);
  }

  ironlark::traj::Limits limits(std::optional<double> max_speed, double normal_speed = 3.6) const {
    constexpr double kDeg = ironlark::kernels::kPi / 180.0;
    ironlark::traj::Limits lim;
    if (pilot_.ekf_source() == 2) {
      lim.v_max = max_speed ? std::min(*max_speed, 2.5) : std::min(normal_speed, 2.5);
      lim.a_acc = 0.82;
      lim.a_brake = 1.28;
      lim.a_lat = 0.76;
      lim.jerk = 1.85;
      lim.yaw_rate = 15.5 * kDeg;
      lim.yaw_acc = 24.0 * kDeg;
      lim.v_unknown = 1.45;
      lim.clear_v0 = 2.05;
      lim.clear_gain = 0.50;
      lim.corner_r = 2.8;
    } else {
      lim.v_max = max_speed.value_or(normal_speed);
      lim.a_acc = 0.88;
      lim.a_brake = 1.30;
      lim.a_lat = 0.82;
      lim.jerk = 1.75;
      lim.yaw_rate = 17.0 * kDeg;
      lim.yaw_acc = 26.0 * kDeg;
      lim.v_unknown = 1.85;
      lim.clear_v0 = 2.65;
      lim.clear_gain = 0.65;
      lim.corner_r = 3.4;
    }
    return lim;
  }

  std::pair<double, ironlark::traj::State> stitch() const {
    double t_r = streamer_.now() + latency();
    auto tr = streamer_.at(t_r);
    return {t_r, tr ? tr->sample(t_r) : ironlark::traj::State{}};
  }

  void brake_active(std::optional<double> max_speed) {
    double t_r = streamer_.now() + latency();
    auto cur = streamer_.at(t_r);
    if (cur && t_r < cur->t_motion_end()) {
      if (cur == braking_ && streamer_.at(std::numeric_limits<double>::infinity()) == cur) return;
      braking_ = ironlark::traj::brake(*cur, t_r, limits(max_speed));
      streamer_.commit(braking_);
    }
  }

  bool goal_reached(const ironlark::traj::Trajectory &traj, double now, const Vec3 &pos, double tolerance,
                    bool through, bool abort_if_blocked, std::optional<double> max_speed, double normal_speed,
                    std::optional<double> max_handoff) const {
    if (!through) {
      return now >= traj.t_motion_end() && ironlark::kernels::v3_dist(pos, traj.goal) <= tolerance;
    }
    double v_now = traj.arc_at(now)[1];
    auto lim_h = limits(max_speed, normal_speed);
    double handoff =
        v_now * v_now / (2.0 * 0.75 * lim_h.a_brake) + v_now * (lim_h.a_brake / (0.8 * lim_h.jerk) + latency());
    if (abort_if_blocked) handoff = std::min(handoff, 2.2);
    if (max_handoff) handoff = std::min(handoff, *max_handoff);
    return traj.remaining_length(now) <= std::max(tolerance, handoff);
  }

  std::vector<Vec3> plan_goal_path(const ironlark::nav::OccupancyMap &map_buf, ironlark::nav::OccupancyMap &relaxed_buf,
                                   const ironlark::traj::MapView &view, ironlark::traj::MapView &r_view,
                                   const Vec3 &start_p, const Vec3 &goal, bool allow_unknown, bool abort_if_blocked,
                                   bool allow_relaxed, int max_exp, const ironlark::traj::MapView *&plan_view,
                                   bool &used_relaxed) const {
    plan_view = &view;
    used_relaxed = false;
    auto path = ironlark::nav::plan_path(*view.map, start_p, goal, PLAN_Z_LEVEL, allow_unknown, 1.35, max_exp);
    if (path.empty()) {
      path = ironlark::nav::plan_path(*view.map, start_p, goal, PLAN_Z, allow_unknown, 1.35, max_exp);
    }
    if (path.empty() && !allow_unknown && !abort_if_blocked) {
      path = ironlark::nav::plan_path(*view.map, start_p, goal, PLAN_Z, true, 1.35, 4500);
    }
    bool can_relax = (!abort_if_blocked) || allow_relaxed;
    if (!can_relax || (!path.empty() && (abort_if_blocked || path_length(path) <= 22.0))) return path;

    map_buf.relaxed_into(relaxed_buf);
    relaxed_buf.inflated_obstacles();
    r_view.invalidate_cache();
    bool r_unk = (path.empty() && !abort_if_blocked) ? true : allow_unknown;
    auto r_path = ironlark::nav::plan_path(*r_view.map, start_p, goal, PLAN_Z_LEVEL, r_unk, 1.35, 7500);
    if (r_path.empty()) {
      r_path = ironlark::nav::plan_path(*r_view.map, start_p, goal, PLAN_Z, r_unk, 1.35, 7500);
    }
    if (r_path.empty()) return path;

    bool accept_relaxed = false;
    if (path.empty()) {
      accept_relaxed = !abort_if_blocked || path_min_clearance(view, r_path) >= 1.25;
    } else {
      double full_len = path_length(path);
      double rel_len = path_length(r_path);
      accept_relaxed = (rel_len * 1.8 < full_len && full_len - rel_len > 12.0 && path_min_clearance(view, r_path) >= 1.15);
    }
    if (accept_relaxed) {
      plan_view = &r_view;
      used_relaxed = true;
      return r_path;
    }
    return path;
  }

  std::pair<std::shared_ptr<ironlark::traj::Trajectory>, std::shared_ptr<const ironlark::traj::Trajectory>>
  build_or_turnaround(std::vector<Vec3> &path, const ironlark::traj::MapView &plan_view,
                      const ironlark::traj::State &start_st, const Vec3 &goal, const ironlark::traj::Limits &lim,
                      double t_r, bool allow_unknown, int max_exp,
                      const std::shared_ptr<const ironlark::traj::Trajectory> &traj, bool blocked, int leg_blocked) {
    if (path.empty()) return {nullptr, nullptr};
    path = exact_goal(plan_view, path, goal, allow_unknown);

    bool periodic_reverse = false;
    if (traj && !blocked && leg_blocked > 0 && path.size() >= 2) {
      double vx = start_st.v[0], vy = start_st.v[1];
      double sx = path[1][0] - path[0][0], sy = path[1][1] - path[0][1];
      periodic_reverse = (std::hypot(vx, vy) > 0.4 && std::hypot(sx, sy) > 0.2 && (vx * sx + vy * sy) < 0.0);
    }
    if (traj && !blocked && (periodic_reverse || path_length(path) + 1.5 >= traj->remaining_length(t_r))) {
      return {nullptr, nullptr};
    }

    auto cand = ironlark::traj::build(path, start_st, &plan_view, lim, t_r, allow_unknown, path.back());
    if (cand || ironlark::kernels::v3_norm_xy(start_st.v) <= 0.15) return {cand, nullptr};

    auto cur_t = streamer_.at(t_r);
    if (!cur_t || t_r >= cur_t->t_motion_end()) return {nullptr, nullptr};
    auto [stop, prefix] = turnaround(cur_t, t_r, plan_view, lim, allow_unknown);
    if (!stop) return {nullptr, nullptr};

    double t_stop = stop->t_motion_end();
    auto stop_st = stop->sample(t_stop);
    auto path2 = ironlark::nav::plan_path(*plan_view.map, stop_st.p, goal, PLAN_Z_LEVEL, allow_unknown, 1.35, max_exp);
    if (path2.empty()) {
      path2 = ironlark::nav::plan_path(*plan_view.map, stop_st.p, goal, PLAN_Z, allow_unknown, 1.35, max_exp);
    }
    if (path2.empty()) return {nullptr, nullptr};
    path2 = exact_goal(plan_view, path2, goal, allow_unknown);
    cand = ironlark::traj::build(path2, stop_st, &plan_view, lim, t_stop, allow_unknown, path2.back());
    return {cand, cand ? prefix : nullptr};
  }

  void maybe_retime_traj(std::shared_ptr<const ironlark::traj::Trajectory> &traj, const ironlark::traj::MapView &view,
                         const ironlark::traj::Limits &lim, bool allow_unknown, double now, int prev_source,
                         std::optional<double> &pending_src_retime_t, double &last_retime) {
    if (pilot_.ekf_source() != prev_source && pilot_.ekf_source() == 1) {
      pending_src_retime_t = now + 0.6;
      return;
    }
    bool src_changed = (pilot_.ekf_source() != prev_source) || (pending_src_retime_t && now >= *pending_src_retime_t);
    if (pending_src_retime_t && now >= *pending_src_retime_t) pending_src_retime_t.reset();
    double plan_start = streamer_.now();
    double t_r = plan_start + latency();
    if (streamer_.at(t_r) == traj && t_r < traj->t_motion_end()) {
      double t_wall = ironlark::mav::monotonic_sec();
      auto cand = ironlark::traj::retime(*traj, t_r, view, lim, allow_unknown);
      note_plan_time(t_wall, plan_start);
      bool meaningful = (cand && (src_changed || cand->t_motion_end() < traj->t_motion_end() - 0.25));
      if (meaningful && streamer_.now() <= t_r - 0.02) {
        nav_stats_.retime += 1;
        commit_plan(cand);
        traj = cand;
      }
    }
    last_retime = now;
  }

  std::pair<std::shared_ptr<const ironlark::traj::Trajectory>, std::shared_ptr<const ironlark::traj::Trajectory>>
  turnaround(const std::shared_ptr<const ironlark::traj::Trajectory> &cur, double t_r,
             const ironlark::traj::MapView &view, const ironlark::traj::Limits &lim, bool allow_unknown) {
    double now = streamer_.now();
    std::shared_ptr<const ironlark::traj::Trajectory> stop, prefix;
    if (cur == braking_ && streamer_.at(std::numeric_limits<double>::infinity()) == cur) {
      stop = cur;
      prefix = nullptr;
    } else {
      stop = prefix = ironlark::traj::brake(*cur, t_r, lim, true);
    }
    if (stop->t_motion_end() > now + 3.0) return {nullptr, nullptr};
    std::vector<Vec3> rem;
    if (prefix) {
      rem = stop->P;
    } else {
      rem = stop->remaining_points(t_r, ironlark::traj::DS);
      rem.push_back(stop->P.back());
    }
    if (ironlark::traj::first_collision(view, rem, allow_unknown) >= 0) return {nullptr, nullptr};
    return {stop, prefix};
  }

  std::shared_ptr<const ironlark::traj::Trajectory> stop_on_target(
      const std::shared_ptr<const ironlark::traj::Trajectory> &traj, const Vec3 &goal, const Vec3 &pos,
      const std::optional<Vec3> &velocity, double tolerance, const ironlark::traj::Limits &lim) {
    if (!velocity || ironlark::kernels::v3_norm(*velocity) > 0.10 ||
        ironlark::kernels::v3_dist(pos, goal) > std::min(tolerance, 0.10))
      return nullptr;
    double t_r = streamer_.now() + latency();
    if (streamer_.at(t_r) != traj || traj->remaining_length(t_r) > ironlark::traj::DS ||
        ironlark::kernels::v3_dist(traj->goal, goal) > 1e-6 || traj->arc_at(t_r)[1] > 0.05)
      return nullptr;
    return ironlark::traj::brake(*traj, t_r, lim);
  }

  void commit_plan(const std::shared_ptr<const ironlark::traj::Trajectory> &traj,
                   const std::shared_ptr<const ironlark::traj::Trajectory> &prefix = nullptr) {
    const auto &first = prefix ? prefix : traj;
    if (queue_wait_s_.size() >= 20000) queue_wait_s_.pop_front();
    queue_wait_s_.push_back(std::max(0.0, first->t0 - streamer_.now()));
    if (prefix) streamer_.commit(prefix);
    streamer_.commit(traj);
  }

  void show_traj(const ironlark::traj::Trajectory &tr) {
    std::vector<Vec3> pts;
    pts.reserve(tr.P.size() / 10 + 2);
    for (size_t i = 0; i < tr.P.size(); i += 10)
      pts.push_back(tr.P[i]);
    if (!tr.P.empty()) pts.push_back(tr.P.back());
    set_active_path(std::move(pts));
  }

  void set_active_path(std::vector<Vec3> p) {
    std::lock_guard<std::mutex> lk(gcs_mu_);
    active_path_ = std::move(p);
  }
  void set_active_goal(std::optional<Vec3> g) {
    std::lock_guard<std::mutex> lk(gcs_mu_);
    active_goal_ = g;
  }
  void clear_active_nav() {
    std::lock_guard<std::mutex> lk(gcs_mu_);
    active_path_.clear();
    active_goal_.reset();
  }
  void set_active_frontiers(std::vector<Vec3> f) {
    std::lock_guard<std::mutex> lk(gcs_mu_);
    active_frontiers_ = std::move(f);
  }
  void set_active_explore_box(std::optional<Bounds3D> b) {
    std::lock_guard<std::mutex> lk(gcs_mu_);
    active_explore_box_ = b;
  }

  ironlark::mav::MavlinkPilot &pilot_;
  ironlark::nav::NativePerception &perception_;
  MissionBrief brief_;
  SetpointStreamer streamer_;

  mutable std::mutex cmd_mu_;
  std::condition_variable cmd_cv_;
  std::deque<ironlark::json::Value> cmd_queue_;
  std::atomic<bool> preempt_{false};
  uint64_t scan_tick_ = 0;

  mutable std::mutex gcs_mu_;
  std::string phase_ = "INIT";
  std::vector<Vec3> active_path_;
  std::optional<Vec3> active_goal_;
  std::vector<Vec3> active_frontiers_;
  std::optional<Bounds3D> active_explore_box_;

  std::mutex vol_mu_;
  double vol_cache_t_ = 0.0;
  double vol_cache_val_ = 0.0;

  std::mutex map_cache_mu_;
  double map_cache_t_ = 0.0;
  std::vector<uint8_t> map_slice_cells_;
  std::string map_cache_body_;
  std::string map_cache_etag_;

  std::atomic<int> frontiers_visited_{0};
  double free_volume_m3_ = 0.0;
  std::deque<double> plan_s_;
  std::deque<double> plan_wall_s_;
  std::deque<double> queue_wait_s_;
  double plan_s_max_ = 0.0;
  std::shared_ptr<const ironlark::traj::Trajectory> braking_;
  NavStats nav_stats_;
};

}  // namespace

int main(int argc, char **argv) {
  std::signal(SIGPIPE, SIG_IGN);
  std::signal(SIGINT, handle_signal);
  std::signal(SIGTERM, handle_signal);

  fs::path run_dir;
  fs::path brief_path;
  bool interactive = false;
  bool standby = false;
  int gcs_port = 0;
  std::string mav_endpoint = "tcp:127.0.0.1:5760";
  const char *env_shm = std::getenv("IRONLARK_SHM");
  std::string shm_name = env_shm ? env_shm : "/ironlark-shm";

  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--run" && i + 1 < argc)
      run_dir = argv[++i];
    else if (a == "--brief" && i + 1 < argc)
      brief_path = argv[++i];
    else if (a == "--interactive")
      interactive = true;
    else if (a == "--standby")
      standby = true;
    else if (a == "--gcs-port" && i + 1 < argc)
      gcs_port = std::atoi(argv[++i]);
    else if (a == "--mavlink" && i + 1 < argc)
      mav_endpoint = argv[++i];
    else if (a == "--shm" && i + 1 < argc)
      shm_name = argv[++i];
    else {
      std::fprintf(stderr,
                   "Usage: %s --run DIR --brief FILE [--interactive] [--standby] [--gcs-port N] [--mavlink ENDPOINT] "
                   "[--shm NAME]\n",
                   argv[0]);
      return 2;
    }
  }
  if (run_dir.empty() || brief_path.empty()) {
    std::fprintf(stderr, "ironlark-autonomy: --run and --brief are required\n");
    return 2;
  }

  MissionBrief brief;
  try {
    brief = parse_brief(brief_path);
  } catch (const std::exception &ex) {
    std::fprintf(stderr, "ironlark-autonomy: failed to parse brief: %s\n", ex.what());
    return 1;
  }

  ironlark::mav::MavlinkPilot pilot(mav_endpoint, run_dir / "telemetry.jsonl", run_dir / "flight-state.json", 0.09,
                                    &g_shutdown);
  ironlark::nav::NativePerception perception(pilot, shm_name, gcs_port > 0);
  MissionExecutive exec_mgr(pilot, perception, brief);

  std::unique_ptr<ironlark::gcs::GcsServer> gcs_server;
  bool passed = false;
  std::string error_msg;

  try {
    if (gcs_port > 0) {
      std::string html = read_file_bytes(find_gcs_html());
      ironlark::gcs::GcsCallbacks cbs;
      cbs.state_json = [&] { return exec_mgr.gcs_state_json(); };
      cbs.map_json_and_etag = [&] { return exec_mgr.gcs_map_json_and_etag(); };
      cbs.camera_frame = [&](uint64_t after, ironlark::nav::CameraFrame &f) {
        return perception.gcs_camera_frame(after, f);
      };
      cbs.submit_command = [&](const ironlark::json::Value &cmd) { return exec_mgr.submit_command(cmd); };
      gcs_server = std::make_unique<ironlark::gcs::GcsServer>(std::move(html), std::move(cbs));
      int bound_port = gcs_port;
      if (!gcs_server->start("127.0.0.1", gcs_port, bound_port)) {
        throw std::runtime_error("Failed to bind GCS HTTP port " + std::to_string(gcs_port));
      }
      std::printf("[gcs] Supervisory GCS live at http://127.0.0.1:%d\n", bound_port);
      std::fflush(stdout);
    }

    pilot.connect();
    try {
      pilot.wait("LiDAR scans", [&](const ironlark::mav::MavMsg &) { return perception.snapshot().scans >= 2; }, 30.0);
    } catch (const std::runtime_error &) {
      throw std::runtime_error("No LiDAR scans received on /lidar/points before takeoff");
    }

    if (!interactive) {
      auto [status, err] = exec_mgr.execute_full_mission();
      if (status != NavStatus::Reached) throw std::runtime_error(err.empty() ? "Mission preempted" : err);
      passed = true;
    } else {
      if (!standby) {
        ironlark::json::Object obj;
        obj["cmd"] = ironlark::json::Value(std::string("mission"));
        exec_mgr.push_command(ironlark::json::Value(std::move(obj)));
      }
      while (!g_shutdown.load(std::memory_order_acquire)) {
        if (!exec_mgr.is_preempted() && !exec_mgr.has_pending_commands()) {
          exec_mgr.hold_loop();
        }
        if (g_shutdown.load(std::memory_order_acquire)) break;
        exec_mgr.clear_preempt();
        auto cmd_opt = exec_mgr.drain_latest_command();
        if (!cmd_opt) continue;
        const auto &cmd = *cmd_opt;
        try {
          const std::string &kind = ironlark::gcs::validate_supervisory_command(cmd);
          if (kind == "mission") {
            auto [res, _] = exec_mgr.execute_full_mission();
            if (res == NavStatus::Reached) {
              passed = true;
              exec_mgr.write_report(run_dir, passed, error_msg);
            }
          } else if (kind == "goto") {
            exec_mgr.ensure_airborne();
            double gx = std::clamp(cmd.at("x").as_num(), -40.5, 40.5);
            double gy = std::clamp(cmd.at("y").as_num(), -40.5, 40.5);
            double gz = std::clamp((cmd.has("z") && !cmd.at("z").is_null()) ? cmd.at("z").as_num() : 2.2, 1.6, 3.2);
            char det[48];
            std::snprintf(det, sizeof(det), "(%.1f, %.1f)", gx, gy);
            exec_mgr.set_phase("GOTO", det);
            exec_mgr.fly_to_goal({gx, gy, gz}, true, 0.75, 90.0);
          } else if (kind == "explore") {
            exec_mgr.ensure_airborne();
            double ax0 = std::clamp(cmd.at("x0").as_num(), -40.5, 40.5);
            double ax1 = std::clamp(cmd.at("x1").as_num(), -40.5, 40.5);
            double ay0 = std::clamp(cmd.at("y0").as_num(), -40.5, 40.5);
            double ay1 = std::clamp(cmd.at("y1").as_num(), -40.5, 40.5);
            Bounds3D b{std::min(ax0, ax1), std::max(ax0, ax1), std::min(ay0, ay1), std::max(ay0, ay1), 1.8, 2.7};
            Vec3 center{0.5 * (b.x0 + b.x1), 0.5 * (b.y0 + b.y1), 2.2};
            exec_mgr.set_phase("TRANSIT_TO_REGION");
            NavStatus st = exec_mgr.fly_to_goal(center, true, 2.2, 80.0);
            if (st != NavStatus::Preempted) {
              exec_mgr.set_phase("EXPLORING_REGION");
              exec_mgr.explore_region(b, 6, 90.0);
            }
          } else if (kind == "rth") {
            if (!pilot.armed()) continue;
            exec_mgr.set_phase("RETURNING_HOME");
            NavStatus st = exec_mgr.fly_to_goal(brief.home, true, 0.6, 90.0);
            if (st != NavStatus::Reached || exec_mgr.settle_over(brief.home, 4.5) != NavStatus::Reached) continue;
            exec_mgr.land();
            exec_mgr.write_report(run_dir, passed, error_msg);
          } else if (kind == "land") {
            if (!pilot.armed()) continue;
            exec_mgr.land();
            exec_mgr.write_report(run_dir, passed, error_msg);
          } else if (kind == "hold") {
            exec_mgr.hold_loop();
          }
        } catch (const std::exception &ex) {
          if (!g_shutdown.load(std::memory_order_acquire)) {
            exec_mgr.set_phase("CMD_ERROR", ex.what());
          }
        }
      }
    }
  } catch (const std::exception &ex) {
    if (!g_shutdown.load(std::memory_order_acquire)) {
      error_msg = ex.what();
      pilot.event("FAILED", error_msg);
    }
  }

  if (gcs_server) gcs_server->shutdown();
  exec_mgr.write_report(run_dir, passed, error_msg);
  exec_mgr.shutdown();
  pilot.close();
  perception.shutdown();
  return passed ? 0 : 1;
}
