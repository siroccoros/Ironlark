#pragma once
// Direct C++20 lock-free /dev/shm onboard sensor subscriber for Ironlark autonomy.
// Reads strictly onboard sensors (KIND_IMU, KIND_LIDAR, KIND_IMAGE, static lidar TF)
// — NEVER KIND_TRUTH or KIND_CLOCK — with zero shared-library/ctypes overhead.

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "math_kernels.hpp"
#include "../sensing/shm_bus.hpp"

namespace ironlark::shm {

struct ImuSample {
  double stamp;
  double gx, gy, gz;
  double gbx, gby, gbz;
};

inline void rotate_vec_quat(const double q[4], double vx, double vy, double vz, double &ox, double &oy, double &oz) {
  double qx = q[0], qy = q[1], qz = q[2], qw = q[3];
  double tx = 2.0 * (qy * vz - qz * vy);
  double ty = 2.0 * (qz * vx - qx * vz);
  double tz = 2.0 * (qx * vy - qy * vx);
  ox = vx + qw * tx + (qy * tz - qz * ty);
  oy = vy + qw * ty + (qz * tx - qx * tz);
  oz = vz + qw * tz + (qx * ty - qy * tx);
}

class NativeShmSub {
public:
  NativeShmSub(const std::string &shm_name, bool capture_camera)
      : shm_name_(shm_name), capture_camera_(capture_camera) {
    reader_thread_ = std::thread(&NativeShmSub::reader_loop, this);
  }

  ~NativeShmSub() { stop(); }

  void stop_consumers() {
    consumers_stop_.store(true, std::memory_order_release);
    lidar_cv_.notify_all();
    imu_cv_.notify_all();
    cam_cv_.notify_all();
  }

  void stop() {
    stop_consumers();
    if (stop_.exchange(true)) return;
    lidar_cv_.notify_all();
    imu_cv_.notify_all();
    cam_cv_.notify_all();
    if (reader_thread_.joinable()) reader_thread_.join();
  }

  void set_velocity(double vx, double vy, double vz) {
    vel_x_.store(vx, std::memory_order_relaxed);
    vel_y_.store(vy, std::memory_order_relaxed);
    vel_z_.store(vz, std::memory_order_relaxed);
  }

  double last_imu_stamp() const { return last_imu_stamp_.load(std::memory_order_acquire); }

  void notify_lidar_done(int64_t stamp_ms) {
    std::lock_guard<std::mutex> lk(shm_hdr_mu_);
    if (shm_hdr_) {
      shm_hdr_->lidar_done_ms.store(stamp_ms, std::memory_order_seq_cst);
      shm_hdr_->lidar_done_seq.fetch_add(1, std::memory_order_release);
      if (shm_hdr_->lidar_done_waiters.load(std::memory_order_seq_cst) > 0) {
        ironlark::futex_wake_all(&shm_hdr_->lidar_done_seq);
      }
    }
  }

  void get_lidar_tf(double t_out[3], double q_out[4]) const {
    std::lock_guard<std::mutex> lk(tf_mu_);
    std::memcpy(t_out, lidar_t_, 3 * sizeof(double));
    std::memcpy(q_out, lidar_q_, 4 * sizeof(double));
  }

  bool wait_imu_and_propagate(double t0, double t1, bool do_wait, double R_io[9], double *out_last_imu,
                              double *out_wait_s) {
    auto w0 = std::chrono::steady_clock::now();
    bool synced = true;
    if (do_wait && last_imu_stamp_.load(std::memory_order_acquire) < t1 - 0.01) {
      std::unique_lock<std::mutex> lk(imu_mu_);
      synced = imu_cv_.wait_for(lk, std::chrono::milliseconds(1500), [&] {
        return last_imu_stamp_.load(std::memory_order_acquire) >= t1 - 0.01 ||
               consumers_stop_.load(std::memory_order_acquire) || stop_.load(std::memory_order_acquire);
      });
    }
    if (out_wait_s) {
      *out_wait_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();
    }
    if (out_last_imu) *out_last_imu = last_imu_stamp_.load(std::memory_order_acquire);
    if (!synced) return false;

    if (t1 > t0) {
      propagate_rotation(t0, t1, R_io);
    }
    return true;
  }

  void propagate_rotation(double t0, double t1, double R_io[9]) {
    thread_local std::vector<ImuSample> sel;
    sel.clear();
    double bias[3];
    {
      std::lock_guard<std::mutex> lk(imu_mu_);
      bias[0] = gyro_bias_[0];
      bias[1] = gyro_bias_[1];
      bias[2] = gyro_bias_[2];
      if (sel.capacity() < 64) sel.reserve(64);
      for (const auto &s : imu_buf_) {
        if (s.stamp > t0 && s.stamp <= t1 + 1e-4) sel.push_back(s);
      }
      while (!imu_buf_.empty() && imu_buf_.front().stamp < t1 - 2.0)
        imu_buf_.pop_front();
    }
    double prev_t = t0;
    for (const auto &s : sel) {
      double dt = s.stamp - prev_t;
      prev_t = s.stamp;
      if (!(dt > 0.0 && dt < 0.1)) continue;
      double w[3] = {(s.gx - bias[0]) * dt, (s.gy - bias[1]) * dt, (s.gz - bias[2]) * dt};
      double dR[9];
      kernels::rodrigues_mat(w, dR);
      kernels::mat3_mul(R_io, dR, R_io);
    }
    if (!sel.empty()) {
      // Align world roll/pitch to ICP-independent 6-axis IMU gravity unit vector (yaw untouched).
      const auto &s = sel.back();
      double ux = R_io[0] * s.gbx + R_io[1] * s.gby + R_io[2] * s.gbz;
      double uy = R_io[3] * s.gbx + R_io[4] * s.gby + R_io[5] * s.gbz;
      double uz = R_io[6] * s.gbx + R_io[7] * s.gby + R_io[8] * s.gbz;
      double sin_a = std::hypot(ux, uy);
      if (sin_a > 1e-9 && uz > 0.0) {
        double k = std::atan2(sin_a, uz) / sin_a;
        double corr[3] = {uy * k, -ux * k, 0.0};
        double cR[9];
        kernels::rodrigues_mat(corr, cR);
        kernels::mat3_mul(cR, R_io, R_io);
      }
    }
  }

  int wait_lidar(uint64_t after_seq, int timeout_ms, uint64_t &out_seq, double &out_stamp, double &out_recv_lag,
                 std::vector<double> &out_pts) {
    std::unique_lock<std::mutex> lk(lidar_mu_);
    bool ok = lidar_cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms), [&] {
      return lidar_seq_ != after_seq || consumers_stop_.load(std::memory_order_acquire) ||
             stop_.load(std::memory_order_acquire);
    });
    if (consumers_stop_.load(std::memory_order_acquire) || stop_.load(std::memory_order_acquire)) return -1;
    if (!ok || lidar_seq_ == after_seq) return 0;
    out_seq = lidar_seq_;
    out_stamp = lidar_stamp_;
    out_recv_lag = lidar_recv_lag_;
    out_pts.assign(lidar_pts_.begin(), lidar_pts_.begin() + static_cast<size_t>(lidar_count_) * 3);
    return lidar_count_;
  }

  bool wait_camera(uint64_t after_seq, uint64_t &out_seq, int &out_w, int &out_h, int64_t &out_recv_ms,
                   std::vector<uint8_t> &out_buf) {
    std::lock_guard<std::mutex> lk(cam_mu_);
    if (consumers_stop_.load(std::memory_order_acquire) || stop_.load(std::memory_order_acquire) || cam_seq_ == 0 ||
        cam_seq_ == after_seq || cam_data_.size() <= 4)
      return false;
    out_seq = cam_seq_;
    out_w = cam_w_;
    out_h = cam_h_;
    out_recv_ms = cam_recv_ms_;
    out_buf.assign(cam_data_.begin() + 4, cam_data_.end());
    return !out_buf.empty();
  }

private:
  void reader_loop() {
    ironlark::ShmReader reader;
    if (!reader.attach(shm_name_, /*lossless=*/false, 60000, &stop_)) {
      if (!stop_.load(std::memory_order_acquire)) {
        std::fprintf(stderr, "NativeShmSub: failed to attach to %s\n", shm_name_.c_str());
      }
      lidar_cv_.notify_all();
      imu_cv_.notify_all();
      cam_cv_.notify_all();
      return;
    }

    {
      const auto &m = reader.meta();
      std::lock_guard<std::mutex> lk(tf_mu_);
      std::memcpy(lidar_t_, m.lidar_t, sizeof(lidar_t_));
      std::memcpy(lidar_q_, m.lidar_q, sizeof(lidar_q_));
      lidar_rot_ident_ = (lidar_q_[0] == 0.0 && lidar_q_[1] == 0.0 && lidar_q_[2] == 0.0 && lidar_q_[3] == 1.0);
    }
    {
      std::lock_guard<std::mutex> lk(shm_hdr_mu_);
      shm_hdr_ = reader.header();
    }

    std::vector<uint8_t> scratch;
    scratch.reserve(256 * 1024);
    if (capture_camera_) cam_scratch_.reserve(640 * 480 * 4 + 4);

    while (!stop_.load(std::memory_order_acquire)) {
      auto st = reader.read_next(
          50,
          [&](const ironlark::WireHeader &wh, auto &&copy_payload) {
            const double stamp = static_cast<double>(wh.time_ns) * 1e-9;

            // Strictly onboard sensors only — NEVER KIND_TRUTH or KIND_CLOCK!
            if (wh.kind == ironlark::KIND_IMU) {
              if (wh.length < 80) return;
              double vals[10];
              if (copy_payload(vals, sizeof(vals)) < sizeof(vals)) return;
              on_imu(stamp, vals[4], vals[5], vals[6], vals[7], vals[8], vals[9]);
            } else if (wh.kind == ironlark::KIND_LIDAR) {
              if (wh.length < 4) return;
              scratch.resize(wh.length);
              if (copy_payload(scratch.data(), wh.length) != wh.length) return;
              uint32_t count = 0;
              std::memcpy(&count, scratch.data(), 4);
              if (count == 0 || 4 + static_cast<size_t>(count) * 20 > scratch.size()) return;
              on_lidar(stamp, scratch.data() + 4, static_cast<int>(count));
            } else if (wh.kind == ironlark::KIND_IMAGE && capture_camera_) {
              if (wh.length < 4) return;
              cam_scratch_.resize(wh.length);
              if (copy_payload(cam_scratch_.data(), wh.length) != wh.length) return;
              uint16_t dims[2];
              std::memcpy(dims, cam_scratch_.data(), 4);
              size_t expected = static_cast<size_t>(dims[0]) * static_cast<size_t>(dims[1]) * 4;
              if (4 + expected != cam_scratch_.size()) return;
              on_camera_swap(dims[0], dims[1]);
            }
          },
          &stop_);

      if (st == ironlark::ShmReader::ReadStatus::Eof || st == ironlark::ShmReader::ReadStatus::Error) {
        break;
      }
    }
    {
      std::lock_guard<std::mutex> lk(shm_hdr_mu_);
      shm_hdr_ = nullptr;
    }
    reader.detach();
  }

  void on_imu(double stamp, double gx, double gy, double gz, double ax, double ay, double az) {
    {
      std::lock_guard<std::mutex> lk(imu_mu_);
      double vx = vel_x_.load(std::memory_order_relaxed);
      double vy = vel_y_.load(std::memory_order_relaxed);
      double vz = vel_z_.load(std::memory_order_relaxed);
      double v2 = vx * vx + vy * vy + vz * vz;
      double g2 = gx * gx + gy * gy + gz * gz;
      double a_norm = std::sqrt(ax * ax + ay * ay + az * az);
      if (bias_count_ < 2500 && v2 < 0.0225 && g2 < 0.0025 && std::abs(a_norm - 9.81) < 0.35) {
        bias_sum_[0] += gx;
        bias_sum_[1] += gy;
        bias_sum_[2] += gz;
        if (++bias_count_ >= 250) {
          double inv = 1.0 / static_cast<double>(bias_count_);
          gyro_bias_[0] = bias_sum_[0] * inv;
          gyro_bias_[1] = bias_sum_[1] * inv;
          gyro_bias_[2] = bias_sum_[2] * inv;
        }
      }
      double dt = (imu_g_stamp_ >= 0.0) ? (stamp - imu_g_stamp_) : 0.0;
      if (dt > 0.0 && dt < 0.1) {
        double nw[3] = {-(gx - gyro_bias_[0]) * dt, -(gy - gyro_bias_[1]) * dt, -(gz - gyro_bias_[2]) * dt};
        double dRt[9];
        kernels::rodrigues_mat(nw, dRt);
        double nx = dRt[0] * imu_g_[0] + dRt[1] * imu_g_[1] + dRt[2] * imu_g_[2];
        double ny = dRt[3] * imu_g_[0] + dRt[4] * imu_g_[1] + dRt[5] * imu_g_[2];
        double nz = dRt[6] * imu_g_[0] + dRt[7] * imu_g_[1] + dRt[8] * imu_g_[2];
        // Align gravity to accelerometer only during stationary ground calibration; in flight a
        // tilted accelerating quadrotor at v=0 still reads a_body ≈ (0,0,+9.81) along body +Z.
        if (bias_count_ < 2500 && a_norm > 1e-6 && v2 < 0.0225 && g2 < 0.0025 && std::abs(a_norm - 9.81) < 0.35) {
          constexpr double alpha = 0.05;
          double inv_a = alpha / a_norm;
          double keep = 1.0 - alpha;
          nx = keep * nx + ax * inv_a;
          ny = keep * ny + ay * inv_a;
          nz = keep * nz + az * inv_a;
        }
        double gn = std::sqrt(nx * nx + ny * ny + nz * nz);
        if (gn > 1e-9) {
          imu_g_[0] = nx / gn;
          imu_g_[1] = ny / gn;
          imu_g_[2] = nz / gn;
        }
      }
      imu_g_stamp_ = stamp;
      if (imu_buf_.size() >= 2000) imu_buf_.pop_front();
      imu_buf_.push_back({stamp, gx, gy, gz, imu_g_[0], imu_g_[1], imu_g_[2]});
    }
    double prev = last_imu_stamp_.load(std::memory_order_relaxed);
    if (stamp > prev) {
      last_imu_stamp_.store(stamp, std::memory_order_release);
      imu_cv_.notify_all();
    }
  }

  void on_lidar(double stamp, const uint8_t *raw, int count) {
    double recv_lag = std::max(0.0, last_imu_stamp_.load(std::memory_order_acquire) - stamp);

    double t_off[3], q_off[4];
    bool rot_ident;
    {
      std::lock_guard<std::mutex> lk(tf_mu_);
      std::memcpy(t_off, lidar_t_, sizeof(t_off));
      std::memcpy(q_off, lidar_q_, sizeof(q_off));
      rot_ident = lidar_rot_ident_;
    }

    lidar_scratch_.resize(static_cast<size_t>(count) * 3);
    double *dst = lidar_scratch_.data();
    constexpr size_t pstep = 20;
    if (rot_ident) {
      const double tx = t_off[0], ty = t_off[1], tz = t_off[2];
      for (int i = 0; i < count; ++i) {
        float xyz[3];
        std::memcpy(xyz, raw + static_cast<size_t>(i) * pstep, 12);
        dst[i * 3 + 0] = static_cast<double>(xyz[0]) + tx;
        dst[i * 3 + 1] = static_cast<double>(xyz[1]) + ty;
        dst[i * 3 + 2] = static_cast<double>(xyz[2]) + tz;
      }
    } else {
      for (int i = 0; i < count; ++i) {
        float xyz[3];
        std::memcpy(xyz, raw + static_cast<size_t>(i) * pstep, 12);
        double ox, oy, oz;
        rotate_vec_quat(q_off, xyz[0], xyz[1], xyz[2], ox, oy, oz);
        dst[i * 3 + 0] = ox + t_off[0];
        dst[i * 3 + 1] = oy + t_off[1];
        dst[i * 3 + 2] = oz + t_off[2];
      }
    }

    {
      std::lock_guard<std::mutex> lk(lidar_mu_);
      lidar_pts_.swap(lidar_scratch_);
      lidar_count_ = count;
      lidar_stamp_ = stamp;
      lidar_recv_lag_ = recv_lag;
      ++lidar_seq_;
    }
    lidar_cv_.notify_all();
  }

  void on_camera_swap(int w, int h) {
    int64_t recv_ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::system_clock::now().time_since_epoch())
            .count();
    {
      std::lock_guard<std::mutex> lk(cam_mu_);
      cam_data_.swap(cam_scratch_);
      cam_w_ = w;
      cam_h_ = h;
      cam_recv_ms_ = recv_ms;
      ++cam_seq_;
    }
    cam_cv_.notify_all();
  }

  std::string shm_name_;
  bool capture_camera_ = false;
  std::atomic<bool> consumers_stop_{false};
  std::atomic<bool> stop_{false};
  std::mutex shm_hdr_mu_;
  ironlark::ShmHeader *shm_hdr_ = nullptr;
  std::thread reader_thread_;

  mutable std::mutex tf_mu_;
  double lidar_t_[3] = {0.0, 0.0, 0.083};
  double lidar_q_[4] = {0.0, 0.0, 0.0, 1.0};
  bool lidar_rot_ident_ = true;

  std::mutex imu_mu_;
  std::condition_variable imu_cv_;
  std::deque<ImuSample> imu_buf_;
  double bias_sum_[3] = {0, 0, 0};
  double gyro_bias_[3] = {0, 0, 0};
  int bias_count_ = 0;
  double imu_g_[3] = {0.0, 0.0, 1.0};
  double imu_g_stamp_ = -1.0;
  std::atomic<double> last_imu_stamp_{-1.0};
  std::atomic<double> vel_x_{0.0}, vel_y_{0.0}, vel_z_{0.0};

  std::mutex lidar_mu_;
  std::condition_variable lidar_cv_;
  std::vector<double> lidar_pts_, lidar_scratch_;
  int lidar_count_ = 0;
  double lidar_stamp_ = 0.0;
  double lidar_recv_lag_ = 0.0;
  uint64_t lidar_seq_ = 0;

  std::mutex cam_mu_;
  std::condition_variable cam_cv_;
  std::vector<uint8_t> cam_data_, cam_scratch_;
  int cam_w_ = 0, cam_h_ = 0;
  int64_t cam_recv_ms_ = 0;
  uint64_t cam_seq_ = 0;
};

}  // namespace ironlark::shm
