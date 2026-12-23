// Native C++20 ArduPilot SITL lockstep bridge + lock-free /dev/shm sensor publisher for Ironlark.
// Compiles both as a zero-fork in-process Webots plugin (flight_bridge.wbplugin.so, -DIRONLARK_INPROC_PLUGIN)
// and as a standalone Webots controller executable (flight_bridge).
// Zero TCP copies, zero DDS/ROS middleware, zero background sender threads, zero hot-path allocations.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#ifdef IRONLARK_INPROC_PLUGIN
#include <dlfcn.h>
#include <webots/inproc.h>
#else
#include <webots/accelerometer.h>
#include <webots/camera.h>
#include <webots/gps.h>
#include <webots/gyro.h>
#include <webots/inertial_unit.h>
#include <webots/lidar.h>
#include <webots/motor.h>
#include <webots/robot.h>
#endif

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <memory>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>

#include "../../autonomy/json_mini.hpp"
#include "../../sensing/shm_bus.hpp"

namespace fs = std::filesystem;

namespace {

static_assert(sizeof(WbLidarPoint) == 20, "WbLidarPoint must be 20 bytes");

struct __attribute__((packed)) FdmPacket {
  double timestamp;
  double gyro[3];
  double accel[3];
  double rpy[3];
  double vel[3];
  double pos[3];
};
static_assert(sizeof(FdmPacket) == 16 * sizeof(double), "FdmPacket must be 128 bytes");

double monotonic_seconds() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

#ifdef IRONLARK_INPROC_PLUGIN
struct WbOps {
  const WbInprocApi *api;
  void *robot;

  double get_basic_time_step() const { return api->get_basic_time_step(robot); }
  double get_time() const { return api->get_time(robot); }
  bool should_stop() const { return api->should_stop(robot) != 0; }
  WbDeviceTag get_device(const char *name) const { return api->get_device(robot, name); }
  void accel_enable(WbDeviceTag t, int ms) const { api->device_enable(robot, t, ms); }
  void gyro_enable(WbDeviceTag t, int ms) const { api->device_enable(robot, t, ms); }
  void imu_enable(WbDeviceTag t, int ms) const { api->device_enable(robot, t, ms); }
  void gps_enable(WbDeviceTag t, int ms) const { api->device_enable(robot, t, ms); }
  void lidar_enable(WbDeviceTag t, int ms) const { api->device_enable(robot, t, ms); }
  void camera_enable(WbDeviceTag t, int ms) const { api->device_enable(robot, t, ms); }
  const double *accel_values(WbDeviceTag t) const { return api->accel_get_values(robot, t); }
  const double *gyro_values(WbDeviceTag t) const { return api->gyro_get_values(robot, t); }
  const double *imu_quat(WbDeviceTag t, double buf[4]) const { return api->imu_get_quaternion(robot, t, buf); }
  const double *imu_rpy(WbDeviceTag t, double buf[3]) const { return api->imu_get_rpy(robot, t, buf); }
  const double *gps_values(WbDeviceTag t) const { return api->gps_get_values(robot, t); }
  const double *gps_speed(WbDeviceTag t) const { return api->gps_get_speed_vector(robot, t); }
  void lidar_enable_pc(WbDeviceTag t) const { api->lidar_enable_point_cloud(robot, t); }
  int lidar_horiz_res(WbDeviceTag t) const { return api->lidar_get_horizontal_resolution(robot, t); }
  int lidar_num_points(WbDeviceTag t) const { return api->lidar_get_number_of_points(robot, t); }
  const WbLidarPoint *lidar_point_cloud(WbDeviceTag t) const { return api->lidar_get_point_cloud(robot, t); }
  int camera_width(WbDeviceTag t) const { return api->camera_get_width(robot, t); }
  int camera_height(WbDeviceTag t) const { return api->camera_get_height(robot, t); }
  const unsigned char *camera_image(WbDeviceTag t) const { return api->camera_get_image(robot, t); }
  void motor_set_position(WbDeviceTag t, double p) const { api->motor_set_position(robot, t, p); }
  void motor_set_velocity(WbDeviceTag t, double v) const { api->motor_set_velocity(robot, t, v); }
  double motor_max_velocity(WbDeviceTag t) const { return api->motor_get_max_velocity(robot, t); }

  fs::path resolve_project_root() const {
    if (api->get_project_path) {
      const char *pp = api->get_project_path(robot);
      if (pp && *pp) {
        fs::path p(pp);
        if (fs::is_regular_file(p / "config/sensors.json")) return p;
      }
    }
    Dl_info dli{};
    if (dladdr(reinterpret_cast<const void *>(&monotonic_seconds), &dli) && dli.dli_fname) {
      std::error_code ec;
      fs::path canon = fs::canonical(dli.dli_fname, ec);
      fs::path p = (ec ? fs::path(dli.dli_fname) : canon).parent_path().parent_path().parent_path();
      if (fs::is_regular_file(p / "config/sensors.json")) return p;
    }
    if (const char *run_env = std::getenv("IRONLARK_RUN_DIR"); run_env && *run_env) {
      fs::path p = fs::path(run_env).parent_path().parent_path();
      if (fs::is_regular_file(p / "config/sensors.json")) return p;
    }
    return fs::current_path();
  }
};
#else
struct WbOps {
  double get_basic_time_step() const { return wb_robot_get_basic_time_step(); }
  double get_time() const { return wb_robot_get_time(); }
  bool should_stop() const { return false; }
  WbDeviceTag get_device(const char *name) const { return wb_robot_get_device(name); }
  void accel_enable(WbDeviceTag t, int ms) const { wb_accelerometer_enable(t, ms); }
  void gyro_enable(WbDeviceTag t, int ms) const { wb_gyro_enable(t, ms); }
  void imu_enable(WbDeviceTag t, int ms) const { wb_inertial_unit_enable(t, ms); }
  void gps_enable(WbDeviceTag t, int ms) const { wb_gps_enable(t, ms); }
  void lidar_enable(WbDeviceTag t, int ms) const { wb_lidar_enable(t, ms); }
  void camera_enable(WbDeviceTag t, int ms) const { wb_camera_enable(t, ms); }
  const double *accel_values(WbDeviceTag t) const { return wb_accelerometer_get_values(t); }
  const double *gyro_values(WbDeviceTag t) const { return wb_gyro_get_values(t); }
  const double *imu_quat(WbDeviceTag t, double[4]) const { return wb_inertial_unit_get_quaternion(t); }
  const double *imu_rpy(WbDeviceTag t, double[3]) const { return wb_inertial_unit_get_roll_pitch_yaw(t); }
  const double *gps_values(WbDeviceTag t) const { return wb_gps_get_values(t); }
  const double *gps_speed(WbDeviceTag t) const { return wb_gps_get_speed_vector(t); }
  void lidar_enable_pc(WbDeviceTag t) const { wb_lidar_enable_point_cloud(t); }
  int lidar_horiz_res(WbDeviceTag t) const { return wb_lidar_get_horizontal_resolution(t); }
  int lidar_num_points(WbDeviceTag t) const { return wb_lidar_get_number_of_points(t); }
  const WbLidarPoint *lidar_point_cloud(WbDeviceTag t) const { return wb_lidar_get_point_cloud(t); }
  int camera_width(WbDeviceTag t) const { return wb_camera_get_width(t); }
  int camera_height(WbDeviceTag t) const { return wb_camera_get_height(t); }
  const unsigned char *camera_image(WbDeviceTag t) const { return wb_camera_get_image(t); }
  void motor_set_position(WbDeviceTag t, double p) const { wb_motor_set_position(t, p); }
  void motor_set_velocity(WbDeviceTag t, double v) const { wb_motor_set_velocity(t, v); }
  double motor_max_velocity(WbDeviceTag t) const { return wb_motor_get_max_velocity(t); }

  fs::path resolve_project_root() const {
    char buf[4096];
    ssize_t n = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (n > 0) {
      buf[n] = '\0';
      fs::path p = fs::path(buf).parent_path().parent_path().parent_path();
      if (fs::is_regular_file(p / "config/sensors.json")) return p;
    }
    return fs::current_path();
  }
};
#endif

void axis_angle_to_quat(const ironlark::json::Value &rot, double q[4]) {
  double x = rot[0].num_or(0.0);
  double y = rot[1].num_or(0.0);
  double z = rot[2].num_or(1.0);
  double a = rot[3].num_or(0.0);
  double norm = std::sqrt(x * x + y * y + z * z);
  if (norm == 0.0) norm = 1.0;
  double s = std::sin(a * 0.5) / norm;
  q[0] = x * s;
  q[1] = y * s;
  q[2] = z * s;
  q[3] = std::cos(a * 0.5);
}

class ShmSensorStream {
public:
  __attribute__((cold)) ShmSensorStream(const WbOps &wb, int step_ms, WbDeviceTag truth_gps, WbDeviceTag truth_att)
      : wb_(wb), step_ms_(step_ms), gps_(truth_gps), truth_att_(truth_att) {
    const char *run_env = std::getenv("IRONLARK_RUN_DIR");
    if (!run_env || !*run_env) throw std::runtime_error("IRONLARK_RUN_DIR is not set");
    run_dir_ = fs::path(run_env);
    sensing_end_path_ = (run_dir_ / "sensing-end").string();

    const char *shm_env = std::getenv("IRONLARK_SHM");
    std::string shm_name = (shm_env && *shm_env) ? std::string(shm_env) : ("/ironlark-" + std::to_string(::getpid()));
    const char *wait_env = std::getenv("IRONLARK_SHM_WAIT_READERS");
    if (wait_env && *wait_env) {
      wait_readers_ = std::max(0, std::atoi(wait_env));
    }

    fs::path cfg_path = wb_.resolve_project_root() / "config/sensors.json";
    FILE *cf = std::fopen(cfg_path.c_str(), "rb");
    if (!cf) throw std::runtime_error("Cannot open " + cfg_path.string());
    std::string raw_json;
    if (std::fseek(cf, 0, SEEK_END) == 0) {
      long sz = std::ftell(cf);
      if (sz > 0) {
        std::rewind(cf);
        raw_json.resize(static_cast<size_t>(sz));
        raw_json.resize(std::fread(raw_json.data(), 1, raw_json.size(), cf));
      }
    }
    std::fclose(cf);
    ironlark::json::Value cfg = ironlark::json::parse(raw_json);

    auto period_of = [&](double rate_hz) -> int {
      int ms = static_cast<int>(std::llround(1000.0 / rate_hz));
      if (ms <= 0 || ms % step_ms_ != 0)
        throw std::runtime_error("sensor rate is not a whole multiple of basicTimeStep");
      return ms;
    };

    const auto &imu = cfg["imu"];
    const auto &lidar = cfg["lidar"];
    const auto &camera = cfg["camera"];

    rng_.seed(static_cast<uint64_t>(imu["seed"].i64_or(0)));
    accel_noise_ = imu["accelerometer_noise"].num_or(0.03);
    gyro_noise_ = imu["gyro_noise"].num_or(0.002);
    imu_period_ = period_of(imu["rate_hz"].num_or(250.0));

    std::string imu_name = imu["name"].str_or();
    imu_accel_ = wb_.get_device((imu_name + " accelerometer").c_str());
    imu_gyro_ = wb_.get_device((imu_name + " gyro").c_str());
    imu_att_ = wb_.get_device((imu_name + " inertial unit").c_str());
    wb_.accel_enable(imu_accel_, imu_period_);
    wb_.gyro_enable(imu_gyro_, imu_period_);
    wb_.imu_enable(imu_att_, imu_period_);

    lidar_period_ = period_of(lidar["rate_hz"].num_or(10.0));
    lidar_layers_ = lidar["layers"].int_or(32);
    lidar_ = wb_.get_device(lidar["name"].str_or().c_str());
    wb_.lidar_enable(lidar_, lidar_period_);
    wb_.lidar_enable_pc(lidar_);
    lidar_horiz_res_ = wb_.lidar_horiz_res(lidar_);

    camera_enabled_ = !(std::getenv("IRONLARK_NO_RGB") && std::getenv("IRONLARK_NO_RGB")[0] == '1');
    camera_period_ = period_of(camera["rate_hz"].num_or(20.0));
    camera_ = wb_.get_device(camera["name"].str_or().c_str());
    if (camera_enabled_) {
      wb_.camera_enable(camera_, camera_period_);
    }
    cam_width_ = wb_.camera_width(camera_);
    cam_height_ = wb_.camera_height(camera_);

    ironlark::ShmStaticMeta meta{};
    for (int i = 0; i < 3; ++i) {
      meta.imu_t[i] = imu["translation"][i].num_or(0.0);
      meta.lidar_t[i] = lidar["translation"][i].num_or(0.0);
      meta.cam_t[i] = camera["translation"][i].num_or(0.0);
    }
    axis_angle_to_quat(imu["rotation"], meta.imu_q);
    axis_angle_to_quat(lidar["rotation"], meta.lidar_q);
    axis_angle_to_quat(camera["rotation"], meta.cam_q);
    meta.cam_opt_q[0] = -0.5;
    meta.cam_opt_q[1] = 0.5;
    meta.cam_opt_q[2] = -0.5;
    meta.cam_opt_q[3] = 0.5;

    meta.imu_acc_noise = accel_noise_;
    meta.imu_gyro_noise = gyro_noise_;
    meta.imu_rate_hz = imu["rate_hz"].num_or(250.0);
    meta.lidar_noise = lidar["noise"].num_or(0.02);
    meta.lidar_rate_hz = lidar["rate_hz"].num_or(10.0);
    meta.lidar_layers = lidar_layers_;
    meta.lidar_horiz_res = lidar_horiz_res_;
    meta.cam_fov = camera["field_of_view"].num_or(1.570796);
    meta.cam_rate_hz = camera["rate_hz"].num_or(20.0);
    meta.cam_width = cam_width_;
    meta.cam_height = cam_height_;
    meta.step_ms = step_ms_;

    size_t jlen = std::min(raw_json.size(), ironlark::kShmMaxSensorsJson - 1);
    meta.sensors_json_len = static_cast<uint32_t>(jlen);
    std::memcpy(meta.sensors_json, raw_json.data(), jlen);
    meta.sensors_json[jlen] = '\0';

    shm_ = std::make_unique<ironlark::ShmWriter>(shm_name, meta);
    if (wait_readers_ == 0) {
      started_ = true;
    }
  }

  ~ShmSensorStream() { end_stream(std::nullopt); }

  void after_step() {
    if (ended_) return;
    int64_t now_ms = std::llround(wb_.get_time() * 1000.0);
    if (now_ms % 100 == 0 && ::access(sensing_end_path_.c_str(), F_OK) == 0) {
      if (started_)
        end_stream(std::nullopt);
      else
        end_stream("the shared-memory sensor consumer never connected");
      return;
    }
    if (!started_) {
      if (shm_->active_reader_count() >= wait_readers_) {
        started_ = true;
      } else {
        return;
      }
    }
    if (now_ms <= last_sample_ms_) return;
    last_sample_ms_ = now_ms;

    try {
      sample(now_ms);
    } catch (const std::exception &e) {
      char msg[512];
      std::snprintf(msg, sizeof(msg), "RuntimeError while sampling at %.3f s: %s", now_ms / 1000.0, e.what());
      end_stream(std::string(msg));
    }
  }

private:
  void emit(uint8_t kind, int64_t stamp, const void *p1, size_t n1, const void *p2 = nullptr, size_t n2 = 0) {
    ++queued_;
    if (shm_->write_frame(kind, stamp, p1, n1, p2, n2)) {
      ++sent_;
    } else {
      ++dropped_;
    }
  }

  void sample(int64_t now_ms) {
    const int64_t stamp = now_ms * 1000000LL;
    if (now_ms % 5000 == 0) {
      std::printf("sensing: %llu sent, %llu dropped, 0 queued at %lld s, wall %.3f\n",
                  static_cast<unsigned long long>(sent_), static_cast<unsigned long long>(dropped_),
                  static_cast<long long>(now_ms / 1000), monotonic_seconds());
      std::fflush(stdout);
    }

    // CLOCK
    emit(ironlark::KIND_CLOCK, stamp, nullptr, 0);

    // IMU + TRUTH
    if (now_ms % imu_period_ == 0) {
      double qbuf[4];
      const double *q = wb_.imu_quat(imu_att_, qbuf);
      const double *g = wb_.gyro_values(imu_gyro_);
      const double *a = wb_.accel_values(imu_accel_);
      double imu_vals[10] = {
          q[0],
          q[1],
          q[2],
          q[3],
          g[0] + normal_(rng_) * gyro_noise_,
          g[1] + normal_(rng_) * gyro_noise_,
          g[2] + normal_(rng_) * gyro_noise_,
          a[0] + normal_(rng_) * accel_noise_,
          a[1] + normal_(rng_) * accel_noise_,
          a[2] + normal_(rng_) * accel_noise_,
      };
      emit(ironlark::KIND_IMU, stamp, imu_vals, sizeof(imu_vals));

      double tqbuf[4];
      const double *gp = wb_.gps_values(gps_);
      const double *tq = wb_.imu_quat(truth_att_, tqbuf);
      const double *gv = wb_.gps_speed(gps_);
      double truth_vals[10] = {
          gp[0], gp[1], gp[2], tq[0], tq[1], tq[2], tq[3], gv[0], gv[1], gv[2],
      };
      emit(ironlark::KIND_TRUTH, stamp, truth_vals, sizeof(truth_vals));
    }

    // LIDAR
    if (now_ms % lidar_period_ == 0) {
      int total = wb_.lidar_num_points(lidar_);
      int cap = lidar_layers_ * lidar_horiz_res_;
      uint32_t count = static_cast<uint32_t>(total < cap ? total : cap);
      const WbLidarPoint *pts = wb_.lidar_point_cloud(lidar_);
      if (!count || !pts) throw std::runtime_error("the LiDAR returned no points");
      emit(ironlark::KIND_LIDAR, stamp, &count, sizeof(count), pts, static_cast<size_t>(count) * sizeof(WbLidarPoint));
    }

    // CAMERA
    if (camera_enabled_ && now_ms % camera_period_ == 0) {
      const unsigned char *img = wb_.camera_image(camera_);
      if (!img) throw std::runtime_error("the camera returned no image");
      uint16_t dims[2] = {static_cast<uint16_t>(cam_width_), static_cast<uint16_t>(cam_height_)};
      const size_t img_bytes = static_cast<size_t>(cam_width_) * static_cast<size_t>(cam_height_) * 4;
      emit(ironlark::KIND_IMAGE, stamp, dims, sizeof(dims), img, img_bytes);
    }
  }

  void end_stream(const std::optional<std::string> &failure) {
    if (ended_) return;
    ended_ = true;
    if (failure && !failure_) {
      failure_ = *failure;
      std::printf("sensing failed: %s\n", failure_->c_str());
      std::fflush(stdout);
    }
    if (shm_) {
      bool had_lossless = false;
      int64_t ack = shm_->finish_and_wait(failure_ ? 2u : 1u, 15000, &had_lossless);
      if (ack >= 0) {
        acknowledged_ = static_cast<uint64_t>(ack);
      } else if (!failure_ && started_ && !had_lossless && dropped_ == 0) {
        acknowledged_ = sent_;
      }
      shm_->close_and_unlink();
    }
    write_account();
  }

  __attribute__((cold)) void write_account() noexcept {
    char tmp_path[4096], final_path[4096];
    const char *dir = run_dir_.c_str();
    std::snprintf(tmp_path, sizeof(tmp_path), "%s/sensing.json.tmp", dir);
    std::snprintf(final_path, sizeof(final_path), "%s/sensing.json", dir);
    FILE *f = std::fopen(tmp_path, "wb");
    if (!f) return;
    std::fprintf(f, "{\n  \"queued\": %llu,\n  \"sent\": %llu,\n  \"acknowledged\": ",
                 static_cast<unsigned long long>(queued_), static_cast<unsigned long long>(sent_));
    if (acknowledged_)
      std::fprintf(f, "%llu", static_cast<unsigned long long>(*acknowledged_));
    else
      std::fputs("null", f);
    std::fprintf(f, ",\n  \"dropped\": %llu,\n  \"failure\": ", static_cast<unsigned long long>(dropped_));
    if (failure_) {
      std::fputc('"', f);
      for (unsigned char c : *failure_) {
        if (c == '"' || c == '\\') {
          std::fputc('\\', f);
          std::fputc(c, f);
        } else if (c == '\n') {
          std::fputs("\\n", f);
        } else if (c == '\r') {
          std::fputs("\\r", f);
        } else if (c == '\t') {
          std::fputs("\\t", f);
        } else if (c < 0x20) {
          std::fprintf(f, "\\u%04x", c);
        } else {
          std::fputc(c, f);
        }
      }
      std::fputc('"', f);
    } else {
      std::fputs("null", f);
    }
    std::fputs("\n}\n", f);
    std::fclose(f);
    std::rename(tmp_path, final_path);
  }

  WbOps wb_;
  int step_ms_;
  WbDeviceTag gps_, truth_att_;
  WbDeviceTag imu_accel_ = 0, imu_gyro_ = 0, imu_att_ = 0;
  WbDeviceTag lidar_ = 0, camera_ = 0;
  int imu_period_ = 4, lidar_period_ = 100, camera_period_ = 50;
  int lidar_layers_ = 32, lidar_horiz_res_ = 900;
  int cam_width_ = 640, cam_height_ = 480;
  double accel_noise_ = 0.03, gyro_noise_ = 0.002;
  std::mt19937_64 rng_;
  std::normal_distribution<double> normal_{0.0, 1.0};

  fs::path run_dir_;
  std::string sensing_end_path_;
  int wait_readers_ = 1;
  std::unique_ptr<ironlark::ShmWriter> shm_;
  uint64_t queued_ = 0, sent_ = 0, dropped_ = 0;
  std::optional<uint64_t> acknowledged_;
  std::optional<std::string> failure_;
  bool started_ = false;
  bool ended_ = false;
  bool camera_enabled_ = true;
  int64_t last_sample_ms_ = -1;
};

class FlightBridge {
public:
  explicit FlightBridge(WbOps wb) : wb_(wb) {
    timestep_ = static_cast<int>(wb_.get_basic_time_step());

    // Iris dynamics sensors for ArduPilot SITL
    accel_ = wb_.get_device("accelerometer");
    imu_ = wb_.get_device("inertial unit");
    gyro_ = wb_.get_device("gyro");
    gps_ = wb_.get_device("gps");
    wb_.accel_enable(accel_, timestep_);
    wb_.imu_enable(imu_, timestep_);
    wb_.gyro_enable(gyro_, timestep_);
    wb_.gps_enable(gps_, timestep_);

    // Iris unidirectional motors
    const char *motor_names[4] = {"m1_motor", "m2_motor", "m3_motor", "m4_motor"};
    for (int i = 0; i < 4; ++i) {
      motors_[i] = wb_.get_device(motor_names[i]);
      wb_.motor_set_position(motors_[i], INFINITY);
      wb_.motor_set_velocity(motors_[i], 0.0);
      caps_[i] = wb_.motor_max_velocity(motors_[i]);
    }

    // Optional lock-free /dev/shm sensor stream (IRONLARK_SENSING=1)
    const char *sensing_env = std::getenv("IRONLARK_SENSING");
    if (sensing_env && std::strcmp(sensing_env, "1") == 0) {
      sensors_ = std::make_unique<ShmSensorStream>(wb_, timestep_, gps_, imu_);
    }

    // Bind UDP 0.0.0.0:(9002 + 10*inst) for ArduPilot SITL lockstep, reply to 127.0.0.1:(9003 + 10*inst)
    const char *inst_env = std::getenv("IRONLARK_INSTANCE");
    const int inst = (inst_env && *inst_env) ? std::max(0, std::atoi(inst_env)) : 0;
    const int kPort = 9002 + 10 * inst;
    sock_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_ < 0) {
      throw std::runtime_error("socket() failed");
    }
    int reuse = 1;
    ::setsockopt(sock_, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));
    struct timeval rcv_tv{0, 20000};  // 20 ms receive timeout for lockstep retry
    ::setsockopt(sock_, SOL_SOCKET, SO_RCVTIMEO, &rcv_tv, sizeof(rcv_tv));
    struct sockaddr_in bind_addr{};
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_addr.s_addr = INADDR_ANY;
    bind_addr.sin_port = htons(static_cast<uint16_t>(kPort));
    if (::bind(sock_, reinterpret_cast<struct sockaddr *>(&bind_addr), sizeof(bind_addr)) != 0) {
      ::close(sock_);
      sock_ = -1;
      throw std::runtime_error("bind " + std::to_string(kPort) + " failed");
    }

    sitl_addr_.sin_family = AF_INET;
    sitl_addr_.sin_port = htons(static_cast<uint16_t>(kPort + 1));
    ::inet_pton(AF_INET, "127.0.0.1", &sitl_addr_.sin_addr);

    std::printf("Listening for ardupilot SITL (I%d) at 127.0.0.1:%d\n", inst, kPort);
    std::fflush(stdout);
  }

  ~FlightBridge() {
    if (sock_ >= 0) {
      ::close(sock_);
      sock_ = -1;
    }
    sensors_.reset();
  }

  void send_fdm() const {
    double rpy_buf[3];
    const double *rpy = wb_.imu_rpy(imu_, rpy_buf);
    const double *g = wb_.gyro_values(gyro_);
    const double *a = wb_.accel_values(accel_);
    const double *gp = wb_.gps_values(gps_);
    const double *gv = wb_.gps_speed(gps_);
    FdmPacket pkt;
    pkt.timestamp = wb_.get_time();
    pkt.gyro[0] = g[0];
    pkt.gyro[1] = -g[1];
    pkt.gyro[2] = -g[2];
    pkt.accel[0] = a[0];
    pkt.accel[1] = -a[1];
    pkt.accel[2] = -a[2];
    pkt.rpy[0] = rpy[0];
    pkt.rpy[1] = -rpy[1];
    pkt.rpy[2] = -rpy[2];
    pkt.vel[0] = gv[0];
    pkt.vel[1] = -gv[1];
    pkt.vel[2] = -gv[2];
    pkt.pos[0] = gp[0];
    pkt.pos[1] = -gp[1];
    pkt.pos[2] = -gp[2];
    ::sendto(sock_, &pkt, sizeof(pkt), 0, reinterpret_cast<const struct sockaddr *>(&sitl_addr_), sizeof(sitl_addr_));
  }

  // Called once after every physics step + sensor refresh (in-process plugin mode).
  int step_once() {
    if (wb_.should_stop()) return -1;
    if (sensors_) sensors_->after_step();

    struct pollfd pfd{sock_, POLLIN, 0};
    if (!sitl_connected_) {
      if (::poll(&pfd, 1, 0) <= 0) {
        return timestep_;
      }
      sitl_connected_ = true;
      std::printf("Connected to ardupilot SITL (I0)\n");
      std::fflush(stdout);
    }

    send_fdm();
    float cmd[16];
    uint8_t rxbuf[512];
    bool got_cmd = false;
    int idle_ticks = 0;
    while (!got_cmd) {
      if (wb_.should_stop()) return -1;
      ssize_t n = ::recv(sock_, rxbuf, sizeof(rxbuf), 0);
      if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
          if (++idle_ticks >= 50) {
            idle_ticks = 0;
            send_fdm();
          }
        }
        continue;
      }
      if (static_cast<size_t>(n) >= sizeof(cmd)) {
        std::memcpy(cmd, rxbuf, sizeof(cmd));
        got_cmd = true;
      }
      // Drain any queued newer servo packet without blocking
      for (;;) {
        ssize_t n2 = ::recv(sock_, rxbuf, sizeof(rxbuf), MSG_DONTWAIT);
        if (n2 < 0) break;
        if (static_cast<size_t>(n2) >= sizeof(cmd)) {
          std::memcpy(cmd, rxbuf, sizeof(cmd));
          got_cmd = true;
        }
      }
    }

    for (int i = 0; i < 4; ++i) {
      double v = (cmd[i] > 0.0f) ? (std::sqrt(static_cast<double>(cmd[i])) * caps_[i]) : 0.0;
      wb_.motor_set_velocity(motors_[i], v);
    }
    return timestep_;
  }

  int timestep() const { return timestep_; }

private:
  WbOps wb_;
  int timestep_ = 2;
  WbDeviceTag accel_ = 0, imu_ = 0, gyro_ = 0, gps_ = 0;
  WbDeviceTag motors_[4]{0, 0, 0, 0};
  double caps_[4]{0.0, 0.0, 0.0, 0.0};
  std::unique_ptr<ShmSensorStream> sensors_;
  int sock_ = -1;
  struct sockaddr_in sitl_addr_{};
  bool sitl_connected_ = false;
};

}  // namespace

#ifdef IRONLARK_INPROC_PLUGIN

extern "C" {

__attribute__((visibility("default"))) void *wb_inproc_create(const WbInprocApi *api, void *robot) {
  if (!api || api->abi_version < 1 || !robot) return nullptr;
  try {
    return new FlightBridge(WbOps{api, robot});
  } catch (const std::exception &e) {
    std::fprintf(stderr, "flight_bridge.wbplugin.so init failed: %s\n", e.what());
    return nullptr;
  }
}

__attribute__((visibility("default"))) int wb_inproc_step(void *ctx, int /*dt_ms*/) {
  if (!ctx) return -1;
  try {
    return static_cast<FlightBridge *>(ctx)->step_once();
  } catch (const std::exception &e) {
    std::fprintf(stderr, "flight_bridge.wbplugin.so step failed: %s\n", e.what());
    return -1;
  }
}

__attribute__((visibility("default"))) void wb_inproc_destroy(void *ctx) {
  delete static_cast<FlightBridge *>(ctx);
}

}  // extern "C"

#else

int main() {
  wb_robot_init();
  try {
    FlightBridge bridge(WbOps{});
    const int dt = bridge.timestep();
    for (;;) {
      if (wb_robot_step_begin(dt) == -1) break;
      if (wb_robot_step_end() == -1) break;
      if (bridge.step_once() < 0) break;
    }
  } catch (const std::exception &e) {
    std::fprintf(stderr, "flight_bridge error: %s\n", e.what());
    wb_robot_cleanup();
    return 1;
  }
  std::printf("Lost connection to Webots (I0)\n");
  std::fflush(stdout);
  wb_robot_cleanup();
  return 0;
}

#endif
