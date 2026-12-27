#pragma once
// Native C++20 MAVLink v1/v2 TCP client & ArduPilot EKF3 flight interface for Ironlark.
// Zero Python, zero pymavlink, zero external dependencies.

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <filesystem>
#include <functional>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "json_mini.hpp"
#include "math_kernels.hpp"
#include "../sensing/mavlink_crc.hpp"

namespace ironlark::mav {

using kernels::Quat;
using kernels::Vec3;

constexpr uint8_t MAV_TYPE_GCS = 6;
constexpr uint8_t MAV_AUTOPILOT_INVALID = 8;
constexpr uint8_t MAV_MODE_FLAG_SAFETY_ARMED = 128;
constexpr uint8_t MAV_MODE_FLAG_CUSTOM_MODE_ENABLED = 1;
constexpr uint8_t MAV_RESULT_ACCEPTED = 0;
constexpr uint8_t MAV_DATA_STREAM_ALL = 0;
constexpr uint8_t MAV_FRAME_LOCAL_NED = 1;
constexpr uint8_t MAV_PARAM_TYPE_INT8 = 2;

constexpr uint16_t MAV_CMD_NAV_TAKEOFF = 22;
constexpr uint16_t MAV_CMD_DO_SET_MODE = 176;
constexpr uint16_t MAV_CMD_COMPONENT_ARM_DISARM = 400;
constexpr uint16_t MAV_CMD_SET_MESSAGE_INTERVAL = 511;
constexpr uint16_t MAV_CMD_SET_EKF_SOURCE_SET = 42007;

constexpr uint32_t MAVLINK_MSG_ID_LOCAL_POSITION_NED = 32;
constexpr uint32_t MAVLINK_MSG_ID_POSITION_TARGET_LOCAL_NED = 85;
constexpr uint16_t MASK_PVA_YAW_RATE = 0x0000;

inline uint16_t crc16_x25(const uint8_t *data, size_t len, uint8_t crc_extra) {
  return ironlark::mavlink_crc16_x25(data, len, crc_extra);
}

#pragma pack(push, 1)
struct WireHeartbeat {
  uint32_t custom_mode;
  uint8_t type, autopilot, base_mode, system_status, mavlink_version;
};
struct WireSystemTime {
  uint64_t time_unix_usec;
  uint32_t time_boot_ms;
};
struct WireParamRequestRead {
  int16_t param_index;
  uint8_t target_system, target_component;
  char param_id[16];
};
struct WireParamValue {
  float param_value;
  uint16_t param_count, param_index;
  char param_id[16];
  uint8_t param_type;
};
struct WireParamSet {
  float param_value;
  uint8_t target_system, target_component;
  char param_id[16];
  uint8_t param_type;
};
struct WireGpsRawInt {
  uint64_t time_usec;
  int32_t lat, lon, alt;
  uint16_t eph, epv, vel, cog;
  uint8_t fix_type, satellites_visible;
  int32_t alt_ellipsoid;
  uint32_t h_acc, v_acc, vel_acc, hdg_acc;
  uint16_t yaw;
};
struct WireAttitude {
  uint32_t time_boot_ms;
  float roll, pitch, yaw, rollspeed, pitchspeed, yawspeed;
};
struct WireLocalPosNed {
  uint32_t time_boot_ms;
  float x, y, z, vx, vy, vz;
};
struct WireGlobalPosInt {
  uint32_t time_boot_ms;
  int32_t lat, lon, alt, relative_alt;
  int16_t vx, vy, vz;
  uint16_t hdg;
};
struct WireReqDataStream {
  uint16_t req_message_rate;
  uint8_t target_system, target_component, req_stream_id, start_stop;
};
struct WireCommandLong {
  float p1, p2, p3, p4, p5, p6, p7;
  uint16_t command;
  uint8_t target_system, target_component, confirmation;
};
struct WireCommandAck {
  uint16_t command;
  uint8_t result, progress;
  int32_t result_param2;
  uint8_t target_system, target_component;
};
struct WireSetPosTargetLocalNed {
  uint32_t time_boot_ms;
  float x, y, z, vx, vy, vz, afx, afy, afz, yaw, yaw_rate;
  uint16_t type_mask;
  uint8_t target_system, target_component, coordinate_frame;
};
struct WirePosTargetLocalNed {
  uint32_t time_boot_ms;
  float x, y, z, vx, vy, vz, afx, afy, afz, yaw, yaw_rate;
  uint16_t type_mask;
  uint8_t coordinate_frame;
};
struct WireVisionPosEst {
  uint64_t usec;
  float x, y, z, roll, pitch, yaw;
};
struct WireEkfStatus {
  float velocity_variance, pos_horiz_variance, pos_vert_variance;
  float compass_variance, terrain_alt_variance;
  uint16_t flags;
  float airspeed_variance;
};
struct WireStatusText {
  uint8_t severity;
  char text[50];
  uint16_t id;
  uint8_t chunk_seq;
};
#pragma pack(pop)

static_assert(sizeof(WireHeartbeat) == 9);
static_assert(sizeof(WireSystemTime) == 12);
static_assert(sizeof(WireParamRequestRead) == 20);
static_assert(sizeof(WireParamValue) == 25);
static_assert(sizeof(WireParamSet) == 23);
static_assert(sizeof(WireGpsRawInt) == 52);
static_assert(sizeof(WireAttitude) == 28);
static_assert(sizeof(WireLocalPosNed) == 28);
static_assert(sizeof(WireGlobalPosInt) == 28);
static_assert(sizeof(WireReqDataStream) == 6);
static_assert(sizeof(WireCommandLong) == 33);
static_assert(sizeof(WireCommandAck) == 10);
static_assert(sizeof(WireSetPosTargetLocalNed) == 53);
static_assert(sizeof(WirePosTargetLocalNed) == 51);
static_assert(sizeof(WireVisionPosEst) == 32);
static_assert(sizeof(WireEkfStatus) == 26);
static_assert(sizeof(WireStatusText) == 54);

inline int crc_extra_for(uint32_t msgid) {
  switch (msgid) {
    case 0:
      return 50;
    case 2:
      return 137;
    case 20:
      return 214;
    case 22:
      return 220;
    case 23:
      return 168;
    case 24:
      return 24;
    case 30:
      return 39;
    case 32:
      return 185;
    case 33:
      return 104;
    case 66:
      return 148;
    case 76:
      return 152;
    case 77:
      return 143;
    case 84:
      return 143;
    case 85:
      return 140;
    case 102:
      return 158;
    case 193:
      return 71;
    case 253:
      return 83;
    default:
      return -1;
  }
}

struct MavMsg {
  uint32_t msgid = 0;
  uint8_t src_sys = 0;
  uint8_t src_comp = 0;
  bool has_boot_ms = false;
  uint32_t time_boot_ms = 0;
  union {
    WireHeartbeat hb;
    WireSystemTime sys_time;
    WireParamValue param_val;
    WireGpsRawInt gps;
    WireAttitude att;
    WireLocalPosNed local_pos;
    WireGlobalPosInt global_pos;
    WireCommandAck ack;
    WirePosTargetLocalNed pos_target;
    WireEkfStatus ekf;
    WireStatusText status;
  } u{};

  std::string param_id_str() const {
    size_t n = strnlen(u.param_val.param_id, 16);
    return std::string(u.param_val.param_id, n);
  }
  std::string status_text_str() const {
    size_t n = strnlen(u.status.text, 50);
    return std::string(u.status.text, n);
  }

  void append_json_line(std::string &s) const {
    s.clear();
    if (s.capacity() < 256) s.reserve(256);
    s += "{\"mavpackettype\":";
    auto f_num = [&](const char *k, double v) {
      s += ",\"";
      s += k;
      s += "\":";
      json::append_num(s, v);
    };
    auto f_i64 = [&](const char *k, int64_t v) {
      s += ",\"";
      s += k;
      s += "\":";
      json::append_i64(s, v);
    };
    auto f_u64 = [&](const char *k, uint64_t v) {
      s += ",\"";
      s += k;
      s += "\":";
      json::append_u64(s, v);
    };
    auto f_str = [&](const char *k, std::string_view v) {
      s += ",\"";
      s += k;
      s += "\":";
      json::append_escaped(s, v);
    };
    switch (msgid) {
      case 0:
        s += "\"HEARTBEAT\"";
        f_u64("custom_mode", u.hb.custom_mode);
        f_u64("type", u.hb.type);
        f_u64("autopilot", u.hb.autopilot);
        f_u64("base_mode", u.hb.base_mode);
        f_u64("system_status", u.hb.system_status);
        f_u64("mavlink_version", u.hb.mavlink_version);
        break;
      case 2:
        s += "\"SYSTEM_TIME\"";
        f_u64("time_unix_usec", u.sys_time.time_unix_usec);
        f_u64("time_boot_ms", u.sys_time.time_boot_ms);
        break;
      case 22:
        s += "\"PARAM_VALUE\"";
        f_num("param_value", u.param_val.param_value);
        f_u64("param_count", u.param_val.param_count);
        f_u64("param_index", u.param_val.param_index);
        f_str("param_id", param_id_str());
        f_u64("param_type", u.param_val.param_type);
        break;
      case 24:
        s += "\"GPS_RAW_INT\"";
        f_u64("time_usec", u.gps.time_usec);
        f_i64("lat", u.gps.lat);
        f_i64("lon", u.gps.lon);
        f_i64("alt", u.gps.alt);
        f_u64("eph", u.gps.eph);
        f_u64("epv", u.gps.epv);
        f_u64("vel", u.gps.vel);
        f_u64("cog", u.gps.cog);
        f_u64("fix_type", u.gps.fix_type);
        f_u64("satellites_visible", u.gps.satellites_visible);
        f_i64("alt_ellipsoid", u.gps.alt_ellipsoid);
        f_u64("h_acc", u.gps.h_acc);
        f_u64("v_acc", u.gps.v_acc);
        f_u64("vel_acc", u.gps.vel_acc);
        f_u64("hdg_acc", u.gps.hdg_acc);
        f_u64("yaw", u.gps.yaw);
        break;
      case 30:
        s += "\"ATTITUDE\"";
        f_u64("time_boot_ms", u.att.time_boot_ms);
        f_num("roll", u.att.roll);
        f_num("pitch", u.att.pitch);
        f_num("yaw", u.att.yaw);
        f_num("rollspeed", u.att.rollspeed);
        f_num("pitchspeed", u.att.pitchspeed);
        f_num("yawspeed", u.att.yawspeed);
        break;
      case 32:
        s += "\"LOCAL_POSITION_NED\"";
        f_u64("time_boot_ms", u.local_pos.time_boot_ms);
        f_num("x", u.local_pos.x);
        f_num("y", u.local_pos.y);
        f_num("z", u.local_pos.z);
        f_num("vx", u.local_pos.vx);
        f_num("vy", u.local_pos.vy);
        f_num("vz", u.local_pos.vz);
        break;
      case 33:
        s += "\"GLOBAL_POSITION_INT\"";
        f_u64("time_boot_ms", u.global_pos.time_boot_ms);
        f_i64("lat", u.global_pos.lat);
        f_i64("lon", u.global_pos.lon);
        f_i64("alt", u.global_pos.alt);
        f_i64("relative_alt", u.global_pos.relative_alt);
        f_i64("vx", u.global_pos.vx);
        f_i64("vy", u.global_pos.vy);
        f_i64("vz", u.global_pos.vz);
        f_u64("hdg", u.global_pos.hdg);
        break;
      case 77:
        s += "\"COMMAND_ACK\"";
        f_u64("command", u.ack.command);
        f_u64("result", u.ack.result);
        f_u64("progress", u.ack.progress);
        f_i64("result_param2", u.ack.result_param2);
        f_u64("target_system", u.ack.target_system);
        f_u64("target_component", u.ack.target_component);
        break;
      case 85:
        s += "\"POSITION_TARGET_LOCAL_NED\"";
        f_u64("time_boot_ms", u.pos_target.time_boot_ms);
        f_num("x", u.pos_target.x);
        f_num("y", u.pos_target.y);
        f_num("z", u.pos_target.z);
        f_num("vx", u.pos_target.vx);
        f_num("vy", u.pos_target.vy);
        f_num("vz", u.pos_target.vz);
        f_num("afx", u.pos_target.afx);
        f_num("afy", u.pos_target.afy);
        f_num("afz", u.pos_target.afz);
        f_num("yaw", u.pos_target.yaw);
        f_num("yaw_rate", u.pos_target.yaw_rate);
        f_u64("type_mask", u.pos_target.type_mask);
        f_u64("coordinate_frame", u.pos_target.coordinate_frame);
        break;
      case 193:
        s += "\"EKF_STATUS_REPORT\"";
        f_num("velocity_variance", u.ekf.velocity_variance);
        f_num("pos_horiz_variance", u.ekf.pos_horiz_variance);
        f_num("pos_vert_variance", u.ekf.pos_vert_variance);
        f_num("compass_variance", u.ekf.compass_variance);
        f_num("terrain_alt_variance", u.ekf.terrain_alt_variance);
        f_u64("flags", u.ekf.flags);
        f_num("airspeed_variance", u.ekf.airspeed_variance);
        break;
      case 253:
        s += "\"STATUSTEXT\"";
        f_u64("severity", u.status.severity);
        f_str("text", status_text_str());
        f_u64("id", u.status.id);
        f_u64("chunk_seq", u.status.chunk_seq);
        break;
      default:
        s += "\"UNKNOWN\"";
        break;
    }
    s += "}\n";
  }

  std::string to_json_line() const {
    std::string s;
    append_json_line(s);
    return s;
  }
};

class MavTcpConn {
public:
  uint8_t target_system = 1;
  uint8_t target_component = 1;

  MavTcpConn() { wake_fd_ = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC); }
  ~MavTcpConn() {
    close_sock();
    if (wake_fd_ >= 0) {
      ::close(wake_fd_);
      wake_fd_ = -1;
    }
  }

  bool connect_endpoint(const std::string &endpoint) {
    // Expect "tcp:host:port"
    if (endpoint.rfind("tcp:", 0) != 0) return false;
    auto colon = endpoint.find(':', 4);
    if (colon == std::string::npos) return false;
    std::string host = endpoint.substr(4, colon - 4);
    std::string port_s = endpoint.substr(colon + 1);

    struct addrinfo hints{}, *res = nullptr;
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    if (getaddrinfo(host.c_str(), port_s.c_str(), &hints, &res) != 0 || !res) return false;

    int fd = ::socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (fd < 0) {
      freeaddrinfo(res);
      return false;
    }
    struct timeval tv{2, 0};
    setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));
    bool ok = (::connect(fd, res->ai_addr, res->ai_addrlen) == 0);
    freeaddrinfo(res);
    if (!ok) {
      ::close(fd);
      return false;
    }
    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    int fl = fcntl(fd, F_GETFL, 0);
    if (fl >= 0) fcntl(fd, F_SETFL, fl | O_NONBLOCK);
    {
      std::lock_guard<std::mutex> lk(tx_mu_);
      if (fd_ >= 0) ::close(fd_);
      fd_ = fd;
      stop_.store(false, std::memory_order_release);
      open_.store(true, std::memory_order_release);
    }
    if (wake_fd_ >= 0) {
      uint64_t drain = 0;
      ssize_t ign = ::read(wake_fd_, &drain, sizeof(drain));
      (void)ign;
    }
    buf_.clear();
    buf_head_ = 0;
    buf_.reserve(32768);
    return true;
  }

  // Wake any thread blocked in poll()/recv_msg()/send_v1() without closing fd_ concurrently.
  void request_stop() {
    stop_.store(true, std::memory_order_release);
    open_.store(false, std::memory_order_release);
    if (wake_fd_ >= 0) {
      uint64_t one = 1;
      ssize_t ign = ::write(wake_fd_, &one, sizeof(one));
      (void)ign;
    }
  }

  // Must be called only after the reader thread (if any) has been joined.
  void close_sock() {
    request_stop();
    std::lock_guard<std::mutex> lk(tx_mu_);
    if (fd_ >= 0) {
      ::shutdown(fd_, SHUT_RDWR);
      ::close(fd_);
      fd_ = -1;
    }
  }

  bool is_open() const { return open_.load(std::memory_order_acquire); }

  bool send_v1(uint8_t msgid, const void *payload, uint8_t plen) {
    std::lock_guard<std::mutex> lk(tx_mu_);
    if (stop_.load(std::memory_order_acquire) || fd_ < 0) return false;
    int ce = crc_extra_for(msgid);
    if (ce < 0) return false;
    uint8_t pkt[280];
    pkt[0] = 0xFE;
    pkt[1] = plen;
    pkt[2] = seq_++;
    pkt[3] = 255;  // src_sys
    pkt[4] = 0;    // src_comp
    pkt[5] = msgid;
    std::memcpy(pkt + 6, payload, plen);
    uint16_t crc = crc16_x25(pkt + 1, static_cast<size_t>(5 + plen), static_cast<uint8_t>(ce));
    pkt[6 + plen] = static_cast<uint8_t>(crc & 0xFF);
    pkt[7 + plen] = static_cast<uint8_t>((crc >> 8) & 0xFF);

    size_t total = static_cast<size_t>(8 + plen);
    size_t sent = 0;
    while (sent < total) {
      if (stop_.load(std::memory_order_acquire)) return false;
      ssize_t n = ::send(fd_, pkt + sent, total - sent, MSG_NOSIGNAL);
      if (n > 0) {
        sent += static_cast<size_t>(n);
      } else if (n < 0 && errno == EINTR) {
        continue;
      } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        struct pollfd pfds[2] = {{fd_, POLLOUT, 0}, {wake_fd_, POLLIN, 0}};
        nfds_t nfds = (wake_fd_ >= 0) ? 2 : 1;
        if (::poll(pfds, nfds, 200) <= 0 || stop_.load(std::memory_order_acquire)) return false;
      } else {
        return false;
      }
    }
    return true;
  }

  // Returns 1 if decoded a known message into `out`, 0 on timeout/wouldblock, -1 on EOF/error.
  int recv_msg(MavMsg &out, int timeout_ms) {
    if (parse_one(out)) return 1;
    if (timeout_ms <= 0) {
      int r = fill(0);
      if (r < 0) return -1;
      return parse_one(out) ? 1 : 0;
    }
    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    for (;;) {
      auto now = std::chrono::steady_clock::now();
      int rem = static_cast<int>(std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count());
      if (rem <= 0) {
        int r = fill(0);
        if (r < 0) return -1;
        return parse_one(out) ? 1 : 0;
      }
      int r = fill(rem);
      if (r < 0) return -1;
      if (r == 0) return 0;
      if (parse_one(out)) return 1;
    }
  }

private:
  int fill(int timeout_ms) {
    if (stop_.load(std::memory_order_acquire) || fd_ < 0) return -1;
    if (timeout_ms > 0) {
      struct pollfd pfds[2] = {{fd_, POLLIN, 0}, {wake_fd_, POLLIN, 0}};
      nfds_t nfds = (wake_fd_ >= 0) ? 2 : 1;
      int pr = ::poll(pfds, nfds, timeout_ms);
      if (pr == 0) return 0;
      if (pr < 0) return (errno == EINTR) ? 0 : -1;
      if (stop_.load(std::memory_order_acquire) || (nfds == 2 && (pfds[1].revents & POLLIN))) return -1;
      if (pfds[0].revents & (POLLERR | POLLHUP | POLLNVAL)) {
        // Still try recv to drain buffered bytes before reporting EOF
      }
    }
    uint8_t tmp[16384];
    ssize_t n = ::recv(fd_, tmp, sizeof(tmp), 0);
    if (n > 0) {
      if (buf_head_ > 0) {
        if (buf_head_ == buf_.size()) {
          buf_.clear();
          buf_head_ = 0;
        } else if (buf_head_ >= 4096) {
          size_t rem = buf_.size() - buf_head_;
          std::memmove(buf_.data(), buf_.data() + buf_head_, rem);
          buf_.resize(rem);
          buf_head_ = 0;
        }
      }
      buf_.insert(buf_.end(), tmp, tmp + n);
      return 1;
    }
    if (n == 0) return -1;
    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) return 0;
    return -1;
  }

  static bool decode_known(uint32_t msgid, uint8_t src_sys, uint8_t src_comp, const uint8_t *payload, size_t plen,
                           MavMsg &out) {
    out = MavMsg{};
    out.msgid = msgid;
    out.src_sys = src_sys;
    out.src_comp = src_comp;
    auto copy_into = [&](auto &dst) {
      std::memset(&dst, 0, sizeof(dst));
      std::memcpy(&dst, payload, std::min(plen, sizeof(dst)));
    };
    switch (msgid) {
      case 0:
        copy_into(out.u.hb);
        return true;
      case 2:
        copy_into(out.u.sys_time);
        out.has_boot_ms = true;
        out.time_boot_ms = out.u.sys_time.time_boot_ms;
        return true;
      case 22:
        copy_into(out.u.param_val);
        return true;
      case 24:
        copy_into(out.u.gps);
        return true;
      case 30:
        copy_into(out.u.att);
        out.has_boot_ms = true;
        out.time_boot_ms = out.u.att.time_boot_ms;
        return true;
      case 32:
        copy_into(out.u.local_pos);
        out.has_boot_ms = true;
        out.time_boot_ms = out.u.local_pos.time_boot_ms;
        return true;
      case 33:
        copy_into(out.u.global_pos);
        out.has_boot_ms = true;
        out.time_boot_ms = out.u.global_pos.time_boot_ms;
        return true;
      case 77:
        copy_into(out.u.ack);
        return true;
      case 85:
        copy_into(out.u.pos_target);
        out.has_boot_ms = true;
        out.time_boot_ms = out.u.pos_target.time_boot_ms;
        return true;
      case 193:
        copy_into(out.u.ekf);
        return true;
      case 253:
        copy_into(out.u.status);
        return true;
      default:
        return false;
    }
  }

  bool parse_one(MavMsg &out) {
    size_t pos = buf_head_;
    const size_t n = buf_.size();
    auto advance_head = [&](size_t next_pos) {
      if (next_pos >= buf_.size()) {
        buf_.clear();
        buf_head_ = 0;
      } else {
        buf_head_ = next_pos;
      }
    };
    while (pos < n) {
      uint8_t stx = buf_[pos];
      if (stx == 0xFE) {
        if (n - pos < 8) break;
        uint8_t plen = buf_[pos + 1];
        size_t total = 8 + plen;
        if (n - pos < total) break;
        uint8_t src_sys = buf_[pos + 3], src_comp = buf_[pos + 4], msgid = buf_[pos + 5];
        uint16_t wire_crc = static_cast<uint16_t>(buf_[pos + 6 + plen] | (buf_[pos + 7 + plen] << 8));
        int ce = crc_extra_for(msgid);
        if (ce >= 0) {
          if (crc16_x25(&buf_[pos + 1], 5 + plen, static_cast<uint8_t>(ce)) != wire_crc) {
            ++pos;
            continue;
          }
          bool ok = decode_known(msgid, src_sys, src_comp, &buf_[pos + 6], plen, out);
          pos += total;
          if (ok) {
            advance_head(pos);
            return true;
          }
        } else {
          if (pos + total < n && buf_[pos + total] != 0xFE && buf_[pos + total] != 0xFD) {
            ++pos;
            continue;
          }
          pos += total;
        }
      } else if (stx == 0xFD) {
        if (n - pos < 12) break;
        uint8_t plen = buf_[pos + 1];
        uint8_t incompat = buf_[pos + 2];
        if ((incompat & ~0x01u) != 0) {
          ++pos;
          continue;
        }
        size_t sig_len = (incompat & 0x01) ? 13 : 0;
        size_t total = 12 + plen + sig_len;
        if (n - pos < total) break;
        uint8_t src_sys = buf_[pos + 5], src_comp = buf_[pos + 6];
        uint32_t msgid =
            buf_[pos + 7] | (static_cast<uint32_t>(buf_[pos + 8]) << 8) | (static_cast<uint32_t>(buf_[pos + 9]) << 16);
        uint16_t wire_crc = static_cast<uint16_t>(buf_[pos + 10 + plen] | (buf_[pos + 11 + plen] << 8));
        int ce = crc_extra_for(msgid);
        if (ce >= 0) {
          if (crc16_x25(&buf_[pos + 1], 9 + plen, static_cast<uint8_t>(ce)) != wire_crc) {
            ++pos;
            continue;
          }
          bool ok = decode_known(msgid, src_sys, src_comp, &buf_[pos + 10], plen, out);
          pos += total;
          if (ok) {
            advance_head(pos);
            return true;
          }
        } else {
          if (pos + total < n && buf_[pos + total] != 0xFE && buf_[pos + total] != 0xFD) {
            ++pos;
            continue;
          }
          pos += total;
        }
      } else {
        ++pos;
      }
    }
    advance_head(pos);
    return false;
  }

  std::mutex tx_mu_;
  int fd_ = -1;
  int wake_fd_ = -1;
  std::atomic<bool> stop_{false};
  std::atomic<bool> open_{false};
  uint8_t seq_ = 0;
  std::vector<uint8_t> buf_;
  size_t buf_head_ = 0;
};

struct EventEntry {
  std::string state;
  bool has_sim_time = false;
  double sim_time = 0.0;
  double wall_seconds = 0.0;
  std::string detail;
};

struct SourceSwitch {
  bool has_sim_time = false;
  double sim_time = 0.0;
  int source = 1;
  std::string reason;
};

inline double monotonic_sec() {
  using clk = std::chrono::steady_clock;
  static const auto t0 = clk::now();
  return std::chrono::duration<double>(clk::now() - t0).count();
}

class MavlinkPilot {
public:
  MavlinkPilot(std::string endpoint, std::filesystem::path telemetry_path, std::filesystem::path state_path,
               double pad_z = 0.09, std::atomic<bool> *abort_flag = nullptr)
      : endpoint_(std::move(endpoint)),
        state_path_(std::move(state_path)),
        pad_z_(pad_z),
        started_(monotonic_sec()),
        abort_flag_(abort_flag) {
    if (!telemetry_path.empty()) {
      log_fp_ = std::fopen(telemetry_path.c_str(), "wb");
      if (log_fp_) {
        log_buf_.resize(65536);
        std::setvbuf(log_fp_, log_buf_.data(), _IOFBF, log_buf_.size());
      }
    }
  }

  ~MavlinkPilot() { close(); }

  double pad_z() const { return pad_z_; }
  bool closing() const { return closing_.load(std::memory_order_acquire); }
  bool armed() const { return armed_.load(std::memory_order_acquire); }
  int custom_mode() const { return custom_mode_.load(std::memory_order_acquire); }
  int gps_fix() const { return gps_fix_.load(std::memory_order_acquire); }
  int ekf_source() const { return ekf_source_.load(std::memory_order_acquire); }
  bool gps_lost_seen() const { return gps_lost_seen_.load(std::memory_order_acquire); }
  int vision_sent() const { return vision_sent_.load(std::memory_order_acquire); }

  bool has_sim_time() const { return has_sim_time_.load(std::memory_order_acquire); }
  double sim_time() const { return sim_time_.load(std::memory_order_acquire); }

  std::optional<Vec3> ekf_local_webots() const {
    std::lock_guard<std::mutex> lk(state_mu_);
    return ekf_local_webots_;
  }
  std::optional<Vec3> ekf_vel_webots() const {
    std::lock_guard<std::mutex> lk(state_mu_);
    return ekf_vel_webots_;
  }
  Vec3 frame_offset() const {
    std::lock_guard<std::mutex> lk(state_mu_);
    return frame_offset_;
  }
  double yaw_webots() const { return -att_yaw_.load(std::memory_order_acquire); }

  std::vector<EventEntry> events_snapshot() const {
    std::lock_guard<std::mutex> lk(event_mu_);
    return events_;
  }
  std::vector<SourceSwitch> source_switches_snapshot() const {
    std::lock_guard<std::mutex> lk(state_mu_);
    return source_switches_;
  }

  void event(const std::string &state, const std::string &detail = "") {
    EventEntry entry;
    entry.state = state;
    entry.has_sim_time = has_sim_time();
    entry.sim_time = sim_time();
    entry.wall_seconds = std::round((monotonic_sec() - started_) * 100.0) / 100.0;
    entry.detail = detail;
    std::lock_guard<std::mutex> lk(event_mu_);
    events_.push_back(entry);
    if (detail.empty()) {
      std::printf("[autonomy] %s\n", state.c_str());
    } else {
      std::printf("[autonomy] %s (%s)\n", state.c_str(), detail.c_str());
    }
    std::fflush(stdout);
    if (!state_path_.empty()) {
      auto tmp = state_path_;
      tmp.replace_extension(".tmp");
      FILE *fp = std::fopen(tmp.c_str(), "wb");
      if (fp) {
        std::string s = "{\"state\":";
        json::append_escaped(s, state);
        s += "}\n";
        std::fwrite(s.data(), 1, s.size(), fp);
        std::fclose(fp);
        std::rename(tmp.c_str(), state_path_.c_str());
      }
    }
  }

  void wake_waiters() { msg_cond_.notify_all(); }

  void wait_message(double timeout_s) {
    std::unique_lock<std::mutex> lk(msg_mu_);
    msg_cond_.wait_for(lk, std::chrono::duration<double>(timeout_s));
  }

  uint64_t cursor() const {
    std::lock_guard<std::mutex> lk(msg_mu_);
    return seq_;
  }

  void connect() {
    event("CONNECTING");
    double deadline = monotonic_sec() + 45.0;
    bool ok = false;
    while (monotonic_sec() < deadline && !aborted()) {
      if (conn_.connect_endpoint(endpoint_)) {
        ok = true;
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(400));
    }
    if (!ok) throw std::runtime_error("SITL did not expose MAVLink on " + endpoint_);

    MavMsg hb = wait("heartbeat", [](const MavMsg &m) { return m.msgid == 0; }, 45.0);
    conn_.target_system = hb.src_sys;
    conn_.target_component = hb.src_comp;

    {
      WireReqDataStream req{10, conn_.target_system, conn_.target_component, MAV_DATA_STREAM_ALL, 1};
      std::lock_guard<std::mutex> lk(send_mu_);
      conn_.send_v1(66, &req, sizeof(req));
    }
    {
      WireParamRequestRead pr{-1, conn_.target_system, conn_.target_component, {}};
      std::memcpy(pr.param_id, "AHRS_EKF_TYPE", 13);
      std::lock_guard<std::mutex> lk(send_mu_);
      conn_.send_v1(20, &pr, sizeof(pr));
    }
    MavMsg est = wait(
        "AHRS_EKF_TYPE", [](const MavMsg &m) { return m.msgid == 22 && m.param_id_str() == "AHRS_EKF_TYPE"; }, 45.0);
    if (static_cast<int>(std::llround(est.u.param_val.param_value)) != 3) {
      throw std::runtime_error("Expected EKF3; refusing to run on ground-truth sim AHRS");
    }

    start_reader();
    command(MAV_CMD_SET_MESSAGE_INTERVAL, {static_cast<float>(MAVLINK_MSG_ID_LOCAL_POSITION_NED), 20000.0f});
    command(MAV_CMD_SET_MESSAGE_INTERVAL, {static_cast<float>(MAVLINK_MSG_ID_POSITION_TARGET_LOCAL_NED), 100000.0f});
  }

  MavMsg wait(const std::string &desc, const std::function<bool(const MavMsg &)> &pred, double sim_timeout = 45.0,
              const std::function<void()> &tick = nullptr, std::optional<uint64_t> since_opt = std::nullopt) {
    bool has_sim_start = has_sim_time();
    double sim_start = sim_time();
    double wall_start = monotonic_sec();
    bool has_last_tick = false;
    double last_tick = 0.0;
    uint64_t since = since_opt.value_or(cursor());

    for (;;) {
      if (aborted()) throw std::runtime_error("Interrupted: " + desc);
      std::vector<MavMsg> msgs;
      if (reader_started_) {
        std::unique_lock<std::mutex> lk(msg_mu_);
        msg_cond_.wait_for(lk, std::chrono::milliseconds(50), [&] {
          return seq_ > since || closing_.load(std::memory_order_acquire) ||
                 disconnected_.load(std::memory_order_acquire) || aborted();
        });
        if (!recent_.empty() && recent_.front().first > since + 1) {
          since = recent_.front().first - 1;
        }
        for (const auto &p : recent_) {
          if (p.first > since) msgs.push_back(p.second);
        }
        since = seq_;
      } else {
        send_heartbeat_if_due();
        MavMsg m;
        int r = conn_.recv_msg(m, 0);
        if (r == 0) r = conn_.recv_msg(m, 30);
        if (r < 0) {
          disconnected_.store(true, std::memory_order_release);
          throw std::runtime_error("MAVLink disconnected while waiting for: " + desc);
        }
        if (r > 0) {
          handle_msg(m);
          msgs.push_back(m);
        }
      }
      if (!has_sim_start && has_sim_time()) {
        has_sim_start = true;
        sim_start = sim_time();
      }
      for (const auto &m : msgs) {
        if (pred(m)) return m;
      }
      if (disconnected_.load(std::memory_order_acquire) || closing_.load(std::memory_order_acquire)) {
        throw std::runtime_error("MAVLink disconnected while waiting for: " + desc);
      }
      if (tick && has_sim_time()) {
        double now_sim = sim_time();
        if (!has_last_tick || now_sim - last_tick >= 0.1) {
          tick();
          has_last_tick = true;
          last_tick = now_sim;
        }
      }
      if (has_sim_time() && has_sim_start && sim_time() - sim_start > sim_timeout) {
        throw std::runtime_error("Timeout (sim): " + desc);
      }
      if (monotonic_sec() - wall_start > std::max(4.0 * sim_timeout, 90.0)) {
        throw std::runtime_error("Timeout (wall): " + desc);
      }
    }
  }

  void command(uint16_t cmd, std::initializer_list<float> params, const std::function<void()> &tick = nullptr) {
    float p[7] = {0, 0, 0, 0, 0, 0, 0};
    int i = 0;
    for (float v : params) {
      if (i < 7) p[i++] = v;
    }
    uint64_t since = cursor();
    {
      WireCommandLong cl{p[0], p[1], p[2], p[3], p[4], p[5], p[6], cmd, conn_.target_system, conn_.target_component, 0};
      std::lock_guard<std::mutex> lk(send_mu_);
      conn_.send_v1(76, &cl, sizeof(cl));
    }
    MavMsg ack = wait(
        "ACK " + std::to_string(cmd), [cmd](const MavMsg &m) { return m.msgid == 77 && m.u.ack.command == cmd; }, 10.0,
        tick, since);
    if (ack.u.ack.result != MAV_RESULT_ACCEPTED) {
      throw std::runtime_error("MAVLink command " + std::to_string(cmd) +
                               " rejected (result=" + std::to_string(ack.u.ack.result) + ")");
    }
  }

  void set_mode(uint32_t mode_id, const std::function<void()> &tick = nullptr) {
    command(MAV_CMD_DO_SET_MODE, {static_cast<float>(MAV_MODE_FLAG_CUSTOM_MODE_ENABLED), static_cast<float>(mode_id)},
            tick);
    wait(
        "mode " + std::to_string(mode_id),
        [mode_id](const MavMsg &m) { return m.msgid == 0 && m.u.hb.custom_mode == mode_id; }, 15.0, tick);
  }

  void wait_ready_and_takeoff(double altitude_m = 2.2, const std::function<void()> &tick = nullptr) {
    event("WAITING_FOR_POSITION");
    wait("GPS 3D fix", [](const MavMsg &m) { return m.msgid == 24 && m.u.gps.fix_type >= 3; }, 60.0, tick);
    wait(
        "EKF3 position",
        [](const MavMsg &m) { return m.msgid == 193 && (m.u.ekf.flags & 16) && !(m.u.ekf.flags & 128); }, 60.0, tick);
    wait("LOCAL_POSITION_NED", [](const MavMsg &m) { return m.msgid == 32; }, 30.0, tick);
    set_mode(4, tick);  // GUIDED
    event("ARMING");
    for (int attempt = 0; attempt < 8; ++attempt) {
      try {
        command(MAV_CMD_COMPONENT_ARM_DISARM, {1.0f}, tick);
        break;
      } catch (const std::runtime_error &) {
        if (attempt == 7) throw;
        double retry_at = (has_sim_time() ? sim_time() : 0.0) + 1.0;
        wait(
            "arming retry",
            [this, retry_at](const MavMsg &) { return (has_sim_time() ? sim_time() : 0.0) >= retry_at; }, 5.0, tick);
      }
    }
    wait(
        "armed", [](const MavMsg &m) { return m.msgid == 0 && (m.u.hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED); }, 15.0,
        tick);
    command(MAV_CMD_NAV_TAKEOFF, {0, 0, 0, 0, 0, 0, static_cast<float>(altitude_m)}, tick);
    event("TAKING_OFF");
    char desc[48];
    std::snprintf(desc, sizeof(desc), "%.1f m altitude", altitude_m);
    wait(
        desc,
        [altitude_m](const MavMsg &m) {
          return m.msgid == 32 && std::abs((-m.u.local_pos.z) - altitude_m) <= 0.18 &&
                 std::abs(m.u.local_pos.vz) <= 0.22;
        },
        45.0, tick);
  }

  void land_and_disarm(const std::function<void()> &tick = nullptr) {
    event("LANDING");
    set_mode(9, tick);  // LAND
    wait(
        "disarmed", [](const MavMsg &m) { return m.msgid == 0 && !(m.u.hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED); },
        75.0, tick);
  }

  std::optional<Vec3> ekf_position_at(double t_ap) const {
    std::lock_guard<std::mutex> lk(state_mu_);
    return ekf_position_at_locked(t_ap);
  }

  std::optional<double> median_clock_offset() const {
    std::lock_guard<std::mutex> lk(state_mu_);
    return median_clock_offset_locked();
  }

  void note_sensor_time(double sensor_now) {
    if (!has_sim_time()) return;
    double st = sim_time();
    std::lock_guard<std::mutex> lk(state_mu_);
    if (clock_offsets_.size() >= 51) clock_offsets_.pop_front();
    clock_offsets_.push_back(st - sensor_now);
  }

  void send_vision_estimate(double stamp_s, const Vec3 &pos_webots, const Quat &quat_xyzw,
                            std::optional<double> capture_s = std::nullopt) {
    if (!conn_.is_open()) return;
    Vec3 offset{};
    {
      std::lock_guard<std::mutex> lk(state_mu_);
      std::optional<Vec3> ekf;
      if (ekf_source_.load(std::memory_order_acquire) == 1 && gps_fix_.load(std::memory_order_acquire) >= 3 &&
          !clock_offsets_.empty()) {
        if (auto clk = median_clock_offset_locked()) ekf = ekf_position_at_locked(capture_s.value_or(stamp_s) + *clk);
      }
      if (ekf) {
        Vec3 errs = {(*ekf)[0] - pos_webots[0], (*ekf)[1] - pos_webots[1], (*ekf)[2] - pos_webots[2]};
        double drift = std::hypot(errs[0] - frame_offset_[0], errs[1] - frame_offset_[1]);
        double spd_xy = ekf_vel_webots_ ? std::hypot((*ekf_vel_webots_)[0], (*ekf_vel_webots_)[1]) : 0.0;
        if (drift > 2.5) {
          frame_offset_ = errs;
        } else if (spd_xy < 0.55) {
          for (int k = 0; k < 3; ++k)
            frame_offset_[k] = 0.92 * frame_offset_[k] + 0.08 * errs[k];
        }
      }
      offset = frame_offset_;
    }

    Vec3 aligned = {pos_webots[0] + offset[0], pos_webots[1] + offset[1], pos_webots[2] + offset[2]};
    uint64_t usec = static_cast<uint64_t>(stamp_s * 1e6);
    Vec3 ned = kernels::webots_to_sitl_ned({aligned[0], aligned[1], aligned[2] - pad_z_});
    Vec3 rpy = kernels::webots_euler_to_sitl_ned(kernels::quaternion_to_euler(quat_xyzw));
    WireVisionPosEst vpe{usec,
                         static_cast<float>(ned[0]),
                         static_cast<float>(ned[1]),
                         static_cast<float>(ned[2]),
                         static_cast<float>(rpy[0]),
                         static_cast<float>(rpy[1]),
                         static_cast<float>(rpy[2])};
    {
      std::lock_guard<std::mutex> lk(send_mu_);
      conn_.send_v1(102, &vpe, sizeof(vpe));
    }
    vision_sent_.fetch_add(1, std::memory_order_relaxed);
  }

  void set_ekf_source(int source_set, const std::string &reason = "") {
    if (source_set == ekf_source_.load(std::memory_order_acquire) || !conn_.is_open()) return;
    {
      WireCommandLong cl{
          static_cast<float>(source_set), 0, 0, 0, 0, 0, 0, MAV_CMD_SET_EKF_SOURCE_SET, conn_.target_system,
          conn_.target_component,         0};
      std::lock_guard<std::mutex> lk(send_mu_);
      conn_.send_v1(76, &cl, sizeof(cl));
    }
    ekf_source_.store(source_set, std::memory_order_release);
    {
      std::lock_guard<std::mutex> lk(state_mu_);
      source_switches_.push_back({has_sim_time(), sim_time(), source_set, reason});
    }
    std::string label = (source_set == 2) ? "EXTERNAL_NAV (LIO)" : "GPS";
    event("EKF_SOURCE_" + std::to_string(source_set), label + ": " + reason);
  }

  void update_gps_ekf_transition(bool lio_healthy) {
    if (!armed()) return;
    int fix = gps_fix();
    int src = ekf_source();
    if (fix < 3 && src == 1 && lio_healthy) {
      set_ekf_source(2, "GPS fix lost");
    } else if (fix >= 3 && src == 2) {
      if (!lio_healthy) {
        set_ekf_source(1, "GPS immediate fallback (LIO degraded outdoors)");
      } else {
        std::optional<double> good_since;
        {
          std::lock_guard<std::mutex> lk(state_mu_);
          good_since = gps_good_since_;
        }
        if (good_since && has_sim_time() && (sim_time() - *good_since) >= 1.2) {
          set_ekf_source(1, "GPS fix restored outdoors");
        }
      }
    }
  }

  void send_pva_target(const Vec3 &pos_webots, const Vec3 &vel_webots, const Vec3 &acc_webots, double yaw_webots,
                       double yaw_rate_webots) {
    Vec3 np = kernels::webots_to_sitl_ned({pos_webots[0], pos_webots[1], pos_webots[2] - pad_z_});
    Vec3 nv = kernels::webots_to_sitl_ned(vel_webots);
    Vec3 na = kernels::webots_to_sitl_ned(acc_webots);
    WireSetPosTargetLocalNed tgt{
        0,
        static_cast<float>(np[0]),
        static_cast<float>(np[1]),
        static_cast<float>(np[2]),
        static_cast<float>(nv[0]),
        static_cast<float>(nv[1]),
        static_cast<float>(nv[2]),
        static_cast<float>(na[0]),
        static_cast<float>(na[1]),
        static_cast<float>(na[2]),
        static_cast<float>(-yaw_webots),
        static_cast<float>(-yaw_rate_webots),
        MASK_PVA_YAW_RATE,
        conn_.target_system,
        conn_.target_component,
        MAV_FRAME_LOCAL_NED,
    };
    std::lock_guard<std::mutex> lk(send_mu_);
    conn_.send_v1(84, &tgt, sizeof(tgt));
  }

  void close() {
    if (closing_.exchange(true)) return;
    conn_.request_stop();
    msg_cond_.notify_all();
    if (reader_.joinable()) reader_.join();
    conn_.close_sock();
    std::lock_guard<std::mutex> lk(log_mu_);
    if (log_fp_) {
      std::fflush(log_fp_);
      std::fclose(log_fp_);
      log_fp_ = nullptr;
    }
  }

private:
  bool aborted() const { return abort_flag_ && abort_flag_->load(std::memory_order_acquire); }

  void start_reader() {
    if (!reader_started_) {
      reader_started_ = true;
      reader_ = std::thread(&MavlinkPilot::read_loop, this);
    }
  }

  void send_heartbeat_if_due() {
    double now = monotonic_sec();
    if (now - last_heartbeat_ >= 1.0) {
      WireHeartbeat hb{0, MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, 3};
      std::lock_guard<std::mutex> lk(send_mu_);
      conn_.send_v1(0, &hb, sizeof(hb));
      last_heartbeat_ = now;
    }
  }

  void read_loop() {
    std::vector<MavMsg> batch;
    batch.reserve(65);
    while (!closing_.load(std::memory_order_acquire)) {
      send_heartbeat_if_due();
      MavMsg m;
      int r = conn_.recv_msg(m, 50);
      if (r < 0) {
        if (!closing_.load(std::memory_order_acquire)) {
          std::fprintf(stderr, "MavlinkPilot: TCP connection closed or lost\n");
          disconnected_.store(true, std::memory_order_release);
          conn_.request_stop();
          msg_cond_.notify_all();
        }
        break;
      }
      if (r == 0) continue;
      batch.clear();
      batch.push_back(m);
      for (int i = 0; i < 64; ++i) {
        MavMsg nxt;
        if (conn_.recv_msg(nxt, 0) <= 0) break;
        batch.push_back(nxt);
      }
      for (const auto &msg : batch)
        handle_msg(msg);
      {
        std::lock_guard<std::mutex> lk(msg_mu_);
        for (const auto &msg : batch) {
          ++seq_;
          if (recent_.size() >= 4000) recent_.pop_front();
          recent_.emplace_back(seq_, msg);
        }
      }
      msg_cond_.notify_all();
    }
  }

  void handle_msg(const MavMsg &msg) {
    if (msg.has_boot_ms) {
      double t = static_cast<double>(msg.time_boot_ms) * 1e-3;
      if (!has_sim_time_.load(std::memory_order_relaxed) || t > sim_time_.load(std::memory_order_relaxed)) {
        sim_time_.store(t, std::memory_order_release);
        has_sim_time_.store(true, std::memory_order_release);
      }
    }
    if (log_fp_) {
      std::lock_guard<std::mutex> lk(log_mu_);
      if (log_fp_) {
        msg.append_json_line(log_line_);
        std::fwrite(log_line_.data(), 1, log_line_.size(), log_fp_);
      }
    }
    switch (msg.msgid) {
      case 0:
        armed_.store((msg.u.hb.base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0, std::memory_order_release);
        custom_mode_.store(static_cast<int>(msg.u.hb.custom_mode), std::memory_order_release);
        break;
      case 24: {
        int fix = msg.u.gps.fix_type;
        gps_fix_.store(fix, std::memory_order_release);
        std::lock_guard<std::mutex> lk(state_mu_);
        if (fix < 3 && armed_.load(std::memory_order_acquire)) {
          gps_lost_seen_.store(true, std::memory_order_release);
          gps_good_since_.reset();
        } else if (fix >= 3 && !gps_good_since_.has_value() && has_sim_time()) {
          gps_good_since_ = sim_time();
        }
        break;
      }
      case 30:
        att_yaw_.store(static_cast<double>(msg.u.att.yaw), std::memory_order_release);
        break;
      case 32: {
        Vec3 wp = kernels::sitl_ned_to_webots({msg.u.local_pos.x, msg.u.local_pos.y, msg.u.local_pos.z});
        wp[2] += pad_z_;
        Vec3 wv = kernels::sitl_ned_to_webots({msg.u.local_pos.vx, msg.u.local_pos.vy, msg.u.local_pos.vz});
        double t = static_cast<double>(msg.u.local_pos.time_boot_ms) * 1e-3;
        std::lock_guard<std::mutex> lk(state_mu_);
        ekf_local_webots_ = wp;
        ekf_vel_webots_ = wv;
        if (ekf_track_.size() >= 120) ekf_track_.pop_front();
        ekf_track_.emplace_back(t, wp);
        break;
      }
      case 253: {
        auto txt = msg.status_text_str();
        std::printf("  ArduPilot: %s\n", txt.c_str());
        std::fflush(stdout);
        break;
      }
      default:
        break;
    }
  }

  std::optional<Vec3> ekf_position_at_locked(double t_ap) const {
    if (ekf_track_.size() < 2 || t_ap < ekf_track_.front().first || t_ap > ekf_track_.back().first) return std::nullopt;
    auto it = std::lower_bound(ekf_track_.begin(), ekf_track_.end(), t_ap,
                               [](const auto &p, double t) { return p.first < t; });
    size_t i = static_cast<size_t>(it - ekf_track_.begin());
    size_t i0 = (i > 0) ? (i - 1) : 0;
    size_t i1 = std::min(ekf_track_.size() - 1, i);
    double t0 = ekf_track_[i0].first, t1 = ekf_track_[i1].first;
    double u = (t1 > t0) ? (t_ap - t0) / (t1 - t0) : 0.0;
    const Vec3 &a = ekf_track_[i0].second;
    const Vec3 &b = ekf_track_[i1].second;
    return Vec3{a[0] + u * (b[0] - a[0]), a[1] + u * (b[1] - a[1]), a[2] + u * (b[2] - a[2])};
  }

  std::optional<double> median_clock_offset_locked() const {
    if (clock_offsets_.empty()) return std::nullopt;
    double buf[64];
    size_t n = std::min<size_t>(clock_offsets_.size(), 64);
    for (size_t i = 0; i < n; ++i) buf[i] = clock_offsets_[i];
    size_t mid = n / 2;
    std::nth_element(buf, buf + mid, buf + n);
    return buf[mid];
  }

  std::string endpoint_;
  std::filesystem::path state_path_;
  double pad_z_ = 0.09;
  double started_ = 0.0;
  double last_heartbeat_ = 0.0;
  std::atomic<bool> *abort_flag_ = nullptr;

  MavTcpConn conn_;
  std::mutex send_mu_;
  std::mutex log_mu_;
  FILE *log_fp_ = nullptr;
  std::vector<char> log_buf_;
  std::string log_line_;

  mutable std::mutex event_mu_;
  std::vector<EventEntry> events_;

  std::atomic<bool> has_sim_time_{false};
  std::atomic<double> sim_time_{0.0};
  std::atomic<bool> armed_{false};
  std::atomic<int> custom_mode_{-1};
  std::atomic<int> gps_fix_{0};
  std::atomic<int> ekf_source_{1};
  std::atomic<bool> gps_lost_seen_{false};
  std::atomic<int> vision_sent_{0};
  std::atomic<double> att_yaw_{0.0};

  mutable std::mutex state_mu_;
  std::optional<Vec3> ekf_local_webots_;
  std::optional<Vec3> ekf_vel_webots_;
  Vec3 frame_offset_{0.0, 0.0, 0.0};
  std::optional<double> gps_good_since_;
  std::deque<std::pair<double, Vec3>> ekf_track_;
  std::deque<double> clock_offsets_;
  std::vector<SourceSwitch> source_switches_;

  bool reader_started_ = false;
  std::atomic<bool> closing_{false};
  std::atomic<bool> disconnected_{false};
  std::thread reader_;
  mutable std::mutex msg_mu_;
  std::condition_variable msg_cond_;
  std::deque<std::pair<uint64_t, MavMsg>> recent_;
  uint64_t seq_ = 0;
};

}  // namespace ironlark::mav
