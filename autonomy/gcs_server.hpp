#pragma once
// Zero-dependency POSIX TCP HTTP/1.1 keep-alive Supervisory GCS server for Ironlark.
// Serves autonomy/gcs.html, /api/state, /api/map (Base64 + IEEE CRC32 ETag + 304),
// /api/camera.raw (zero-copy bgra8 + legacy half-res rgba8), and POST /api/command.

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

#include "json_mini.hpp"
#include "lio_map.hpp"

namespace ironlark::gcs {

inline uint32_t crc32_ieee(const uint8_t *data, size_t len) {
  static uint32_t table[256];
  static bool init = [] {
    for (uint32_t i = 0; i < 256; ++i) {
      uint32_t c = i;
      for (int k = 0; k < 8; ++k)
        c = (c & 1) ? (0xEDB88320U ^ (c >> 1)) : (c >> 1);
      table[i] = c;
    }
    return true;
  }();
  (void)init;
  uint32_t c = 0xFFFFFFFFU;
  for (size_t i = 0; i < len; ++i)
    c = table[(c ^ data[i]) & 0xFF] ^ (c >> 8);
  return c ^ 0xFFFFFFFFU;
}

inline std::string base64_encode(const uint8_t *data, size_t len) {
  static constexpr char kTab[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  out.reserve(((len + 2) / 3) * 4);
  size_t i = 0;
  while (i + 2 < len) {
    uint32_t n = (static_cast<uint32_t>(data[i]) << 16) | (static_cast<uint32_t>(data[i + 1]) << 8) | data[i + 2];
    out.push_back(kTab[(n >> 18) & 63]);
    out.push_back(kTab[(n >> 12) & 63]);
    out.push_back(kTab[(n >> 6) & 63]);
    out.push_back(kTab[n & 63]);
    i += 3;
  }
  if (i < len) {
    uint32_t n = static_cast<uint32_t>(data[i]) << 16;
    if (i + 1 < len) n |= static_cast<uint32_t>(data[i + 1]) << 8;
    out.push_back(kTab[(n >> 18) & 63]);
    out.push_back(kTab[(n >> 12) & 63]);
    out.push_back((i + 1 < len) ? kTab[(n >> 6) & 63] : '=');
    out.push_back('=');
  }
  return out;
}

inline std::string encode_map_slice_json(int nx, int ny, const kernels::Vec3 &origin, double resolution,
                                         const std::vector<uint8_t> &cells) {
  std::string b64 = base64_encode(cells.data(), cells.size());
  std::string out;
  out.reserve(b64.size() + 128);
  out += "{\"nx\":";
  json::append_i64(out, nx);
  out += ",\"ny\":";
  json::append_i64(out, ny);
  out += ",\"origin\":[";
  json::append_num(out, origin[0]);
  out += ',';
  json::append_num(out, origin[1]);
  out += "],\"resolution\":";
  json::append_num(out, resolution);
  out += ",\"data_b64\":\"";
  out += b64;
  out += "\"}";
  return out;
}

inline std::string encode_map_slice_json(const nav::OccupancyMap &occ, double z_lo = 1.1, double z_hi = 3.2) {
  std::vector<uint8_t> cells;
  occ.slice_2d(z_lo, z_hi, cells);
  return encode_map_slice_json(occ.nx, occ.ny, occ.origin, occ.resolution, cells);
}

struct GcsCallbacks {
  std::function<std::string()> state_json;
  std::function<std::pair<std::string, std::string>()> map_json_and_etag;
  std::function<bool(uint64_t after_seq, int timeout_ms, nav::CameraFrame &out)> camera_frame;
  std::function<std::string(const json::Value &cmd)> submit_command;
};

class GcsServer {
public:
  GcsServer(std::string html_bytes, GcsCallbacks cbs) : html_(std::move(html_bytes)), cbs_(std::move(cbs)) {}

  ~GcsServer() { shutdown(); }

  bool start(const std::string &host, int port, int &bound_port_out) {
    int fd = ::socket(AF_INET, SOCK_STREAM, 0);
    if (fd < 0) return false;
    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (inet_pton(AF_INET, host.c_str(), &addr.sin_addr) != 1) {
      ::close(fd);
      return false;
    }
    if (::bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0 || ::listen(fd, 32) != 0) {
      ::close(fd);
      return false;
    }
    socklen_t alen = sizeof(addr);
    if (getsockname(fd, reinterpret_cast<sockaddr *>(&addr), &alen) == 0) {
      bound_port_out = ntohs(addr.sin_port);
    } else {
      bound_port_out = port;
    }
    int fl = ::fcntl(fd, F_GETFL, 0);
    if (fl >= 0) ::fcntl(fd, F_SETFL, fl | O_NONBLOCK);
    listen_fd_ = fd;
    serve_thread_ = std::thread(&GcsServer::serve_loop, this);
    return true;
  }

  void shutdown() {
    if (stop_.exchange(true)) return;
    int fd = listen_fd_.exchange(-1);
    if (fd >= 0) {
      ::shutdown(fd, SHUT_RDWR);
      ::close(fd);
    }
    if (serve_thread_.joinable()) serve_thread_.join();
  }

private:
  struct Client {
    int fd = -1;
    std::string buf;
    bool closed = false;
    bool waiting_cam = false;
    uint64_t cam_after = 0;
    bool cam_native_bgra = false;
    bool cam_keep_alive = true;
    std::chrono::steady_clock::time_point cam_deadline{};
  };

  static bool send_all(int fd, const void *buf, size_t len) {
    const uint8_t *p = static_cast<const uint8_t *>(buf);
    size_t sent = 0;
    while (sent < len) {
      ssize_t n = ::send(fd, p + sent, len - sent, MSG_NOSIGNAL);
      if (n > 0) {
        sent += static_cast<size_t>(n);
      } else if (n < 0 && errno == EINTR) {
        continue;
      } else if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
        struct pollfd pfd{fd, POLLOUT, 0};
        if (::poll(&pfd, 1, 5000) <= 0) return false;
      } else {
        return false;
      }
    }
    return true;
  }

  static bool send_response(int fd, int code, const char *status, const char *ctype, const void *body, size_t len,
                            const std::string &extra_headers = "", bool keep_alive = true) {
    char hdr[512];
    int n = std::snprintf(hdr, sizeof(hdr),
                          "HTTP/1.1 %d %s\r\n"
                          "Content-Type: %s\r\n"
                          "Content-Length: %zu\r\n"
                          "Cache-Control: no-store\r\n"
                          "Connection: %s\r\n"
                          "%s\r\n",
                          code, status, ctype, len, keep_alive ? "keep-alive" : "close", extra_headers.c_str());
    if (n <= 0) return false;
    if (!send_all(fd, hdr, static_cast<size_t>(n))) return false;
    return (len == 0) || send_all(fd, body, len);
  }

  static std::string to_lower(std::string_view s) {
    std::string out(s);
    for (char &c : out)
      c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    return out;
  }

  bool send_camera_frame(int fd, bool native_bgra, bool keep_alive, const nav::CameraFrame &cam_frame,
                         std::vector<uint8_t> &rgba_half) {
    const uint8_t *raw_ptr = cam_frame.bgra.data();
    size_t raw_len = cam_frame.bgra.size();
    int w = cam_frame.width, h = cam_frame.height;
    if (!native_bgra) {
      int hw = (w + 1) / 2, hh = (h + 1) / 2;
      rgba_half.resize(static_cast<size_t>(hw) * hh * 4);
      for (int y = 0; y < hh; ++y) {
        const uint8_t *src_row = cam_frame.bgra.data() + static_cast<size_t>(y * 2) * w * 4;
        uint8_t *dst_row = rgba_half.data() + static_cast<size_t>(y) * hw * 4;
        for (int x = 0; x < hw; ++x) {
          const uint8_t *sp = src_row + static_cast<size_t>(x * 2) * 4;
          uint8_t *dp = dst_row + static_cast<size_t>(x) * 4;
          dp[0] = sp[2];
          dp[1] = sp[1];
          dp[2] = sp[0];
          dp[3] = sp[3];
        }
      }
      w = hw;
      h = hh;
      raw_ptr = rgba_half.data();
      raw_len = rgba_half.size();
    }
    char extra[256];
    std::snprintf(extra, sizeof(extra),
                  "X-Seq: %llu\r\n"
                  "X-Received-Ms: %lld\r\n"
                  "X-Format: %s\r\n"
                  "X-Width: %d\r\n"
                  "X-Height: %d\r\n",
                  static_cast<unsigned long long>(cam_frame.seq), static_cast<long long>(cam_frame.recv_ms),
                  native_bgra ? "bgra8" : "rgba8", w, h);
    return send_response(fd, 200, "OK", "application/octet-stream", raw_ptr, raw_len, extra, keep_alive);
  }

  static bool valid_camera_frame(const nav::CameraFrame &f, uint64_t after) {
    return f.seq != after && f.width > 0 && f.height > 0 &&
           f.bgra.size() >= static_cast<size_t>(f.width) * static_cast<size_t>(f.height) * 4;
  }

  // Returns true if a full request was consumed (caller may loop for pipelined requests).
  bool process_one_request(Client &c, nav::CameraFrame &cam_frame, std::vector<uint8_t> &rgba_half) {
    size_t hdr_end = c.buf.find("\r\n\r\n");
    if (hdr_end == std::string::npos) return false;

    std::string_view req_hdr(c.buf.data(), hdr_end);
    size_t line_end = req_hdr.find("\r\n");
    std::string_view req_line = req_hdr.substr(0, line_end);
    size_t sp1 = req_line.find(' ');
    size_t sp2 = (sp1 != std::string_view::npos) ? req_line.find(' ', sp1 + 1) : std::string_view::npos;
    if (sp1 == std::string_view::npos || sp2 == std::string_view::npos) {
      c.closed = true;
      return false;
    }
    std::string method(req_line.substr(0, sp1));
    std::string target(req_line.substr(sp1 + 1, sp2 - sp1 - 1));
    std::string version(req_line.substr(sp2 + 1));

    size_t content_len = 0;
    std::string if_none_match;
    bool keep_alive = (version != "HTTP/1.0");
    size_t cur = (line_end == std::string_view::npos) ? req_hdr.size() : (line_end + 2);
    while (cur < req_hdr.size()) {
      size_t nxt = req_hdr.find("\r\n", cur);
      std::string_view hline = (nxt == std::string_view::npos) ? req_hdr.substr(cur) : req_hdr.substr(cur, nxt - cur);
      cur = (nxt == std::string_view::npos) ? req_hdr.size() : (nxt + 2);
      size_t col = hline.find(':');
      if (col == std::string_view::npos) continue;
      std::string k = to_lower(hline.substr(0, col));
      std::string_view v = hline.substr(col + 1);
      while (!v.empty() && (v.front() == ' ' || v.front() == '\t'))
        v.remove_prefix(1);
      if (k == "content-length") {
        while (!v.empty() && (v.back() == ' ' || v.back() == '\t'))
          v.remove_suffix(1);
        if (v.empty()) {
          c.closed = true;
          return false;
        }
        size_t parsed = 0;
        for (char ch : v) {
          if (ch < '0' || ch > '9' || parsed > 1024 * 1024) {
            c.closed = true;
            return false;
          }
          parsed = parsed * 10 + static_cast<size_t>(ch - '0');
        }
        content_len = parsed;
      } else if (k == "if-none-match") {
        if_none_match = std::string(v);
      } else if (k == "connection") {
        std::string vl = to_lower(v);
        if (vl.find("close") != std::string::npos)
          keep_alive = false;
        else if (vl.find("keep-alive") != std::string::npos)
          keep_alive = true;
      }
    }

    size_t body_start = hdr_end + 4;
    if (content_len > 1024 * 1024) {
      c.closed = true;
      return false;
    }
    if (c.buf.size() < body_start + content_len) return false;

    std::string body = c.buf.substr(body_start, content_len);
    c.buf.erase(0, body_start + content_len);

    std::string path = target;
    std::string query;
    if (auto qpos = target.find('?'); qpos != std::string::npos) {
      path = target.substr(0, qpos);
      query = target.substr(qpos + 1);
    }

    bool sent_ok = true;
    if (method == "GET") {
      if (path == "/" || path == "/index.html") {
        sent_ok = send_response(c.fd, 200, "OK", "text/html; charset=utf-8", html_.data(), html_.size(), "", keep_alive);
      } else if (path == "/api/state") {
        std::string js = cbs_.state_json();
        sent_ok = send_response(c.fd, 200, "OK", "application/json", js.data(), js.size(), "", keep_alive);
      } else if (path == "/api/map") {
        auto [js, etag] = cbs_.map_json_and_etag();
        std::string eh = "ETag: " + etag + "\r\n";
        if (!if_none_match.empty() && if_none_match == etag) {
          sent_ok = send_response(c.fd, 304, "Not Modified", "application/json", nullptr, 0, eh, keep_alive);
        } else {
          sent_ok = send_response(c.fd, 200, "OK", "application/json", js.data(), js.size(), eh, keep_alive);
        }
      } else if (path == "/api/camera.raw") {
        uint64_t after = 0;
        bool native_bgra = false;
        size_t p0 = 0;
        while (p0 <= query.size()) {
          size_t amp = query.find('&', p0);
          std::string_view part = (amp == std::string::npos) ? std::string_view(query).substr(p0)
                                                             : std::string_view(query).substr(p0, amp - p0);
          if (part.rfind("after=", 0) == 0) {
            after = std::strtoull(std::string(part.substr(6)).c_str(), nullptr, 10);
          } else if (part == "format=bgra") {
            native_bgra = true;
          }
          if (amp == std::string::npos) break;
          p0 = amp + 1;
        }
        if (cbs_.camera_frame(after, 0, cam_frame) && valid_camera_frame(cam_frame, after)) {
          sent_ok = send_camera_frame(c.fd, native_bgra, keep_alive, cam_frame, rgba_half);
        } else {
          c.waiting_cam = true;
          c.cam_after = after;
          c.cam_native_bgra = native_bgra;
          c.cam_keep_alive = keep_alive;
          c.cam_deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(150);
          return true;
        }
      } else {
        sent_ok = send_response(c.fd, 404, "Not Found", "text/plain", "not found", 9, "", keep_alive);
      }
    } else if (method == "POST") {
      if (path != "/api/command") {
        sent_ok = send_response(c.fd, 404, "Not Found", "text/plain", "not found", 9, "", keep_alive);
      } else {
        try {
          json::Value cmd = json::parse(body);
          std::string ack = cbs_.submit_command(cmd);
          sent_ok = send_response(c.fd, 200, "OK", "application/json", ack.data(), ack.size(), "", keep_alive);
        } catch (const std::exception &ex) {
          std::string err = "{\"ok\":false,\"error\":";
          json::append_escaped(err, ex.what());
          err += "}";
          sent_ok = send_response(c.fd, 400, "Bad Request", "application/json", err.data(), err.size(), "", keep_alive);
        }
      }
    } else {
      sent_ok = send_response(c.fd, 405, "Method Not Allowed", "text/plain", "method not allowed", 18, "", keep_alive);
    }

    if (!sent_ok || !keep_alive) c.closed = true;
    return true;
  }

  void serve_loop() {
    constexpr size_t kMaxClients = 32;
    std::vector<Client> clients;
    std::vector<struct pollfd> pfds;
    nav::CameraFrame cam_frame;
    std::vector<uint8_t> rgba_half;
    char tmp[4096];

    while (!stop_.load(std::memory_order_acquire)) {
      int lfd = listen_fd_.load();
      if (lfd < 0) break;

      pfds.clear();
      pfds.push_back({lfd, POLLIN, 0});
      bool any_cam_wait = false;
      for (const auto &c : clients) {
        pfds.push_back({c.fd, POLLIN, 0});
        if (c.waiting_cam) any_cam_wait = true;
      }

      int pr = ::poll(pfds.data(), pfds.size(), any_cam_wait ? 15 : 50);
      if (pr < 0 && errno != EINTR) break;

      if (pr > 0 && (pfds[0].revents & POLLIN)) {
        for (;;) {
          int cfd = ::accept(lfd, nullptr, nullptr);
          if (cfd < 0) break;
          if (clients.size() >= kMaxClients) {
            ::close(cfd);
            continue;
          }
          int one = 1;
          ::setsockopt(cfd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
          int fl = ::fcntl(cfd, F_GETFL, 0);
          if (fl >= 0) ::fcntl(cfd, F_SETFL, fl | O_NONBLOCK);
          Client c;
          c.fd = cfd;
          c.buf.reserve(4096);
          clients.push_back(std::move(c));
        }
      }

      const size_t n_polled = pfds.size() - 1;
      for (size_t i = 0; i < n_polled; ++i) {
        auto &c = clients[i];
        short rev = pfds[i + 1].revents;
        if (rev & POLLIN) {
          for (;;) {
            ssize_t n = ::recv(c.fd, tmp, sizeof(tmp), 0);
            if (n > 0) {
              c.buf.append(tmp, static_cast<size_t>(n));
              if (c.buf.size() > 65536 + 1024 * 1024) {
                c.closed = true;
                break;
              }
            } else if (n == 0) {
              c.closed = true;
              break;
            } else {
              if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) break;
              c.closed = true;
              break;
            }
          }
        } else if (rev & (POLLERR | POLLHUP | POLLNVAL)) {
          c.closed = true;
        }
        while (!c.closed && !c.waiting_cam && process_one_request(c, cam_frame, rgba_half)) {
        }
      }

      auto now = std::chrono::steady_clock::now();
      for (auto &c : clients) {
        if (c.closed || !c.waiting_cam) continue;
        if (cbs_.camera_frame(c.cam_after, 0, cam_frame) && valid_camera_frame(cam_frame, c.cam_after)) {
          bool ok = send_camera_frame(c.fd, c.cam_native_bgra, c.cam_keep_alive, cam_frame, rgba_half);
          c.waiting_cam = false;
          if (!ok || !c.cam_keep_alive) c.closed = true;
        } else if (now >= c.cam_deadline) {
          bool ok = send_response(c.fd, 204, "No Content", "application/octet-stream", nullptr, 0, "", c.cam_keep_alive);
          c.waiting_cam = false;
          if (!ok || !c.cam_keep_alive) c.closed = true;
        }
      }

      size_t out_idx = 0;
      for (size_t i = 0; i < clients.size(); ++i) {
        if (clients[i].closed) {
          ::close(clients[i].fd);
        } else {
          if (out_idx != i) clients[out_idx] = std::move(clients[i]);
          ++out_idx;
        }
      }
      clients.resize(out_idx);
    }

    for (auto &c : clients)
      ::close(c.fd);
  }

  std::string html_;
  GcsCallbacks cbs_;
  std::atomic<int> listen_fd_{-1};
  std::atomic<bool> stop_{false};
  std::thread serve_thread_;
};

}  // namespace ironlark::gcs
