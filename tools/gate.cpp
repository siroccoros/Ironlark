// Ironlark C++20 Zero-Regression Gate (tools/ironlark-gate).
// Zero Python runtime in fast gate; sub-second ELF64 + static firewall + unit tests +
// concurrency/state-machine fuzzers + AVX2 microbench ceilings + parallel --flight gate + --ratchet.

#include <arpa/inet.h>
#include <dirent.h>
#include <elf.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <map>
#include <mutex>
#include <new>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include "gcs_server.hpp"
#include "json_mini.hpp"
#include "lio_map.hpp"
#include "math_kernels.hpp"
#include "mavlink_pilot.hpp"
#include "shm_bus.hpp"
#include "shm_sub.hpp"
#include "trajectory.hpp"

namespace fs = std::filesystem;
using namespace ironlark;
using kernels::Mat3;
using kernels::Vec3;

#if defined(__SANITIZE_ADDRESS__) || defined(__SANITIZE_THREAD__)
#define IRONLARK_SANITIZED 1
#elif defined(__has_feature)
#if __has_feature(address_sanitizer) || __has_feature(thread_sanitizer)
#define IRONLARK_SANITIZED 1
#endif
#endif

#ifndef IRONLARK_SANITIZED
namespace {
thread_local bool g_track_allocs = false;
thread_local int64_t g_alloc_count = 0;
thread_local int64_t g_alloc_bytes = 0;
}  // namespace

// Replaceable global new/delete instrumentation (gate binary only; 0 B added to production binaries).
__attribute__((visibility("default"))) void *operator new(std::size_t sz) {
  if (g_track_allocs) {
    ++g_alloc_count;
    g_alloc_bytes += static_cast<int64_t>(sz);
  }
  void *p = std::malloc(sz ? sz : 1);
  if (!p) throw std::bad_alloc();
  return p;
}
__attribute__((visibility("default"))) void *operator new[](std::size_t sz) {
  return ::operator new(sz);
}
__attribute__((visibility("default"))) void *operator new(std::size_t sz, std::align_val_t al) {
  if (g_track_allocs) {
    ++g_alloc_count;
    g_alloc_bytes += static_cast<int64_t>(sz);
  }
  std::size_t a = std::max(static_cast<std::size_t>(al), sizeof(void *));
  std::size_t bytes = sz ? ((sz + a - 1) / a) * a : a;
  void *p = std::aligned_alloc(a, bytes);
  if (!p) throw std::bad_alloc();
  return p;
}
__attribute__((visibility("default"))) void *operator new[](std::size_t sz, std::align_val_t al) {
  return ::operator new(sz, al);
}
__attribute__((visibility("default"))) void *operator new(std::size_t sz, const std::nothrow_t &) noexcept {
  if (g_track_allocs) {
    ++g_alloc_count;
    g_alloc_bytes += static_cast<int64_t>(sz);
  }
  return std::malloc(sz ? sz : 1);
}
__attribute__((visibility("default"))) void *operator new[](std::size_t sz, const std::nothrow_t &nt) noexcept {
  return ::operator new(sz, nt);
}
__attribute__((visibility("default"))) void operator delete(void *p) noexcept {
  std::free(p);
}
__attribute__((visibility("default"))) void operator delete[](void *p) noexcept {
  std::free(p);
}
__attribute__((visibility("default"))) void operator delete(void *p, std::size_t) noexcept {
  std::free(p);
}
__attribute__((visibility("default"))) void operator delete[](void *p, std::size_t) noexcept {
  std::free(p);
}
__attribute__((visibility("default"))) void operator delete(void *p, std::align_val_t) noexcept {
  std::free(p);
}
__attribute__((visibility("default"))) void operator delete[](void *p, std::align_val_t) noexcept {
  std::free(p);
}
__attribute__((visibility("default"))) void operator delete(void *p, std::size_t, std::align_val_t) noexcept {
  std::free(p);
}
__attribute__((visibility("default"))) void operator delete[](void *p, std::size_t, std::align_val_t) noexcept {
  std::free(p);
}
#endif  // !IRONLARK_SANITIZED

namespace {

std::string read_file(const fs::path &p) {
  FILE *fp = std::fopen(p.c_str(), "rb");
  if (!fp) return {};
  std::string out;
  if (std::fseek(fp, 0, SEEK_END) == 0) {
    long sz = std::ftell(fp);
    if (sz > 0) {
      std::rewind(fp);
      out.resize(static_cast<size_t>(sz));
      size_t n = std::fread(out.data(), 1, out.size(), fp);
      out.resize(n);
      std::fclose(fp);
      return out;
    }
    std::rewind(fp);
  }
  // Virtual files (e.g. /proc/*) report size 0 on SEEK_END: stream directly.
  char buf[8192];
  for (;;) {
    size_t n = std::fread(buf, 1, sizeof(buf), fp);
    if (n == 0) break;
    out.append(buf, n);
  }
  std::fclose(fp);
  return out;
}

double now_us() {
  using clk = std::chrono::steady_clock;
  return std::chrono::duration<double, std::micro>(clk::now().time_since_epoch()).count();
}

double median(std::vector<double> v) {
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  return v[v.size() / 2];
}

// Strip comments while preserving string literals so forbidden filenames (e.g. "sim-meta.json")
// are still caught by the truth-isolation firewall.
std::string strip_comments(const std::string &src, bool is_hash) {
  std::string out;
  out.reserve(src.size());
  const size_t n = src.size();
  size_t i = 0;
  while (i < n) {
    char c = src[i];
    if (is_hash && c == '#') {
      while (i < n && src[i] != '\n')
        ++i;
      continue;
    }
    if (!is_hash && c == '/' && i + 1 < n && src[i + 1] == '/') {
      while (i < n && src[i] != '\n')
        ++i;
      continue;
    }
    if (!is_hash && c == '/' && i + 1 < n && src[i + 1] == '*') {
      i += 2;
      while (i + 1 < n && !(src[i] == '*' && src[i + 1] == '/')) {
        if (src[i] == '\n') out.push_back('\n');
        ++i;
      }
      if (i + 1 < n) i += 2;
      out.push_back(' ');
      continue;
    }
    if (is_hash && (c == '"' || c == '\'') && i + 2 < n && src[i + 1] == c && src[i + 2] == c) {
      out.append(src, i, 3);
      i += 3;
      while (i < n) {
        if (src[i] == '\\' && i + 1 < n) {
          out.append(src, i, 2);
          i += 2;
          continue;
        }
        if (i + 2 < n && src[i] == c && src[i + 1] == c && src[i + 2] == c) {
          out.append(src, i, 3);
          i += 3;
          break;
        }
        out.push_back(src[i++]);
      }
      continue;
    }
    if (c == '"' || c == '\'') {
      out.push_back(src[i++]);
      while (i < n) {
        if (src[i] == '\\' && i + 1 < n) {
          out.append(src, i, 2);
          i += 2;
          continue;
        }
        char ch = src[i++];
        out.push_back(ch);
        if (ch == c || ch == '\n') break;
      }
      continue;
    }
    out.push_back(src[i++]);
  }
  return out;
}

// ============================================================================
// 1. Direct ELF64 Inspector (zero readelf/nm/ldd subprocesses)
// ============================================================================

struct ElfMetrics {
  bool ok = false;
  std::string error;
  int64_t file_bytes = 0;
  int64_t text_bytes = 0;
  int64_t eh_frame_bytes = 0;
  int64_t rela_dyn_bytes = 0;
  int64_t exported_dynsyms = 0;
  std::vector<std::string> dt_needed;
};

ElfMetrics inspect_elf64(const fs::path &path) {
  ElfMetrics m;
  std::string raw = read_file(path);
  if (raw.size() < sizeof(Elf64_Ehdr)) {
    m.error = "missing or truncated ELF: " + path.string();
    return m;
  }
  m.file_bytes = static_cast<int64_t>(raw.size());
  const auto *bytes = reinterpret_cast<const uint8_t *>(raw.data());
  const auto *eh = reinterpret_cast<const Elf64_Ehdr *>(bytes);
  if (std::memcmp(eh->e_ident, ELFMAG, SELFMAG) != 0 || eh->e_ident[EI_CLASS] != ELFCLASS64) {
    m.error = "not ELF64: " + path.string();
    return m;
  }
  if (eh->e_shoff == 0 || eh->e_shnum == 0 || eh->e_shentsize < sizeof(Elf64_Shdr) || eh->e_shoff > raw.size() ||
      static_cast<uint64_t>(eh->e_shnum) * eh->e_shentsize > raw.size() - eh->e_shoff ||
      eh->e_shstrndx >= eh->e_shnum) {
    m.error = "invalid section headers";
    return m;
  }
  auto sec_in_bounds = [&](const Elf64_Shdr *s) {
    return s->sh_offset <= raw.size() && s->sh_size <= raw.size() - s->sh_offset;
  };
  auto shdr = [&](uint16_t i) -> const Elf64_Shdr * {
    return reinterpret_cast<const Elf64_Shdr *>(bytes + eh->e_shoff + static_cast<size_t>(i) * eh->e_shentsize);
  };
  const Elf64_Shdr *shstr = shdr(eh->e_shstrndx);
  if (!sec_in_bounds(shstr)) {
    m.error = "corrupt shstrtab";
    return m;
  }
  const char *shstrtab = reinterpret_cast<const char *>(bytes + shstr->sh_offset);
  const Elf64_Shdr *dynsym_sec = nullptr;
  const Elf64_Shdr *dynamic_sec = nullptr;

  for (uint16_t i = 0; i < eh->e_shnum; ++i) {
    const Elf64_Shdr *s = shdr(i);
    if (s->sh_name >= shstr->sh_size) continue;
    size_t max_len = shstr->sh_size - s->sh_name;
    size_t nlen = ::strnlen(shstrtab + s->sh_name, max_len);
    std::string_view name(shstrtab + s->sh_name, nlen);
    if (name == ".text")
      m.text_bytes = static_cast<int64_t>(s->sh_size);
    else if (name == ".eh_frame" || name == ".eh_frame_hdr" || name == ".gcc_except_table")
      m.eh_frame_bytes += static_cast<int64_t>(s->sh_size);
    else if (name == ".rela.dyn" || name == ".relr.dyn")
      m.rela_dyn_bytes += static_cast<int64_t>(s->sh_size);
    if (s->sh_type == SHT_DYNSYM)
      dynsym_sec = s;
    else if (s->sh_type == SHT_DYNAMIC)
      dynamic_sec = s;
  }

  if (dynsym_sec && sec_in_bounds(dynsym_sec) && dynsym_sec->sh_entsize >= sizeof(Elf64_Sym)) {
    size_t n = dynsym_sec->sh_size / dynsym_sec->sh_entsize;
    for (size_t i = 0; i < n; ++i) {
      const auto *sym = reinterpret_cast<const Elf64_Sym *>(bytes + dynsym_sec->sh_offset + i * dynsym_sec->sh_entsize);
      uint8_t bind = ELF64_ST_BIND(sym->st_info);
      if (sym->st_shndx != SHN_UNDEF && (bind == STB_GLOBAL || bind == STB_WEAK)) ++m.exported_dynsyms;
    }
  }

  if (dynamic_sec && dynamic_sec->sh_link < eh->e_shnum) {
    const Elf64_Shdr *dynstr_sec = shdr(static_cast<uint16_t>(dynamic_sec->sh_link));
    if (sec_in_bounds(dynamic_sec) && sec_in_bounds(dynstr_sec)) {
      const char *dynstr = reinterpret_cast<const char *>(bytes + dynstr_sec->sh_offset);
      size_t n = dynamic_sec->sh_size / sizeof(Elf64_Dyn);
      const auto *dyns = reinterpret_cast<const Elf64_Dyn *>(bytes + dynamic_sec->sh_offset);
      for (size_t i = 0; i < n; ++i) {
        if (dyns[i].d_tag == DT_NEEDED && dyns[i].d_un.d_val < dynstr_sec->sh_size) {
          size_t max_len = dynstr_sec->sh_size - dyns[i].d_un.d_val;
          size_t dlen = ::strnlen(dynstr + dyns[i].d_un.d_val, max_len);
          m.dt_needed.emplace_back(dynstr + dyns[i].d_un.d_val, dlen);
        }
      }
    }
  }
  m.ok = true;
  return m;
}

// ============================================================================
// 2. Native C++20 Unit Tests + tear-inspired Concurrency & State-Machine Fuzzers
// ============================================================================

struct TestCtx {
  int checks = 0;
  int failures = 0;
  void check(const std::string &name, bool ok, const std::string &detail = "") {
    ++checks;
    if (!ok) ++failures;
    std::printf("  [%s] %-46s %s\n", ok ? " ok " : "FAIL", name.c_str(), detail.c_str());
  }
  void check_max_i64(const std::string &name, int64_t actual, int64_t lim) {
    ++checks;
    bool fail = actual > lim;
    if (fail) ++failures;
    std::printf("  [%s] %-46s actual=%-10lld budget<=%-10lld\n", fail ? "FAIL" : " ok ", name.c_str(),
                static_cast<long long>(actual), static_cast<long long>(lim));
  }
  void check_max_dbl(const std::string &name, double actual, double lim) {
    ++checks;
    bool fail = !std::isfinite(actual) || actual > lim;
    if (fail) ++failures;
    std::printf("  [%s] %-46s actual=%-10.4f budget<=%-10.4f\n", fail ? "FAIL" : " ok ", name.c_str(), actual, lim);
  }
  void check_min_dbl(const std::string &name, double actual, double lim) {
    ++checks;
    bool fail = !std::isfinite(actual) || actual < lim;
    if (fail) ++failures;
    std::printf("  [%s] %-46s actual=%-10.4f budget>=%-10.4f\n", fail ? "FAIL" : " ok ", name.c_str(), actual, lim);
  }
};

// Build a structured synthetic 3D room + pillars point cloud for LIO/OccMap tests & benchmarks
std::vector<double> make_synthetic_room_cloud() {
  std::vector<double> pts;
  pts.reserve(4000 * 3);
  // 4 walls at x=+-8, y=+-6, z in [0.2..4.0]
  for (int i = -16; i <= 16; ++i) {
    double c = i * 0.5;
    for (int k = 1; k <= 8; ++k) {
      double z = k * 0.45;
      if (std::abs(c) <= 6.0) {
        pts.insert(pts.end(), {8.0, c, z, -8.0, c, z});
      }
      pts.insert(pts.end(), {c, 6.0, z, c, -6.0, z});
    }
  }
  // Floor & ceiling grid
  for (int ix = -14; ix <= 14; ix += 2) {
    for (int iy = -10; iy <= 10; iy += 2) {
      pts.insert(pts.end(), {ix * 0.5, iy * 0.5, 0.0, ix * 0.5, iy * 0.5, 4.2});
    }
  }
  // 4 interior pillars
  const double px[4] = {-3.5, 3.5, -3.5, 3.5};
  const double py[4] = {-2.5, -2.5, 2.5, 2.5};
  for (int p = 0; p < 4; ++p) {
    for (int a = 0; a < 12; ++a) {
      double th = a * kernels::kTau / 12.0;
      for (int k = 1; k <= 7; ++k) {
        pts.insert(pts.end(), {px[p] + 0.45 * std::cos(th), py[p] + 0.45 * std::sin(th), k * 0.5});
      }
    }
  }
  return pts;
}

void render_room_scan(const std::vector<double> &room, const Vec3 &pt, double yaw, std::vector<double> &out) {
  const int n_pts = static_cast<int>(room.size() / 3);
  out.resize(room.size());
  Mat3 Rt = kernels::rodrigues({0.0, 0.0, yaw});
  for (int i = 0; i < n_pts; ++i) {
    double dx = room[i * 3 + 0] - pt[0], dy = room[i * 3 + 1] - pt[1], dz = room[i * 3 + 2] - pt[2];
    out[i * 3 + 0] = Rt[0] * dx + Rt[3] * dy + Rt[6] * dz;
    out[i * 3 + 1] = Rt[1] * dx + Rt[4] * dy + Rt[7] * dz;
    out[i * 3 + 2] = Rt[2] * dx + Rt[5] * dy + Rt[8] * dz;
  }
}

int run_cmd_argv(const std::vector<std::string> &argv, const fs::path &log_out = {},
                 const std::vector<std::pair<std::string, std::string>> &extra_env = {}) {
  pid_t pid = ::fork();
  if (pid < 0) return -1;
  if (pid == 0) {
    int fd = ::open(log_out.empty() ? "/dev/null" : log_out.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd >= 0) {
      ::dup2(fd, STDOUT_FILENO);
      ::dup2(fd, STDERR_FILENO);
      ::close(fd);
    }
    for (const auto &[k, v] : extra_env)
      ::setenv(k.c_str(), v.c_str(), 1);
    std::vector<char *> cargv;
    cargv.reserve(argv.size() + 1);
    for (const auto &a : argv)
      cargv.push_back(const_cast<char *>(a.c_str()));
    cargv.push_back(nullptr);
    ::execvp(cargv[0], cargv.data());
    ::_exit(127);
  }
  int st = 0;
  if (::waitpid(pid, &st, 0) != pid) return -1;
  return WIFEXITED(st) ? WEXITSTATUS(st) : (128 + WTERMSIG(st));
}

void run_unit_tests_and_fuzzers(TestCtx &tc, const fs::path &root) {
  std::printf("=== 3. Native C++20 Unit Tests & Concurrency/State-Machine Fuzzers ===\n");

  // 1. Frames & Rodrigues/Quat/Euler round-trips
  {
    Vec3 w = {0.15, -0.22, 0.48};
    Mat3 R = kernels::rodrigues(w);
    auto q = kernels::matrix_to_quaternion(R);
    auto rpy = kernels::quaternion_to_euler(q);
    double qn = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
    // Verify R^T R == I
    double orth_err = 0.0;
    for (int r = 0; r < 3; ++r)
      for (int c = 0; c < 3; ++c) {
        double dot = R[0 * 3 + r] * R[0 * 3 + c] + R[1 * 3 + r] * R[1 * 3 + c] + R[2 * 3 + r] * R[2 * 3 + c];
        orth_err = std::max(orth_err, std::abs(dot - (r == c ? 1.0 : 0.0)));
      }
    Vec3 v = {1.5, -2.3, 3.7};
    Vec3 rt = kernels::sitl_ned_to_webots(kernels::webots_to_sitl_ned(v));
    bool ok = (std::abs(qn - 1.0) < 1e-12 && orth_err < 1e-12 && kernels::v3_dist(v, rt) < 1e-12 &&
               std::isfinite(rpy[0]) && std::isfinite(rpy[2]));
    tc.check("test_frames_rodrigues_quat_euler", ok, ok ? "orth_err<1e-12" : "failed");
  }

  // 2. config/sensors.json rate divisibility (must divide 2 ms basicTimeStep)
  {
    auto cfg = json::parse(read_file(root / "config/sensors.json"));
    bool ok = true;
    for (const char *k : {"imu", "lidar", "camera"}) {
      int hz = static_cast<int>(cfg.at(k).at("rate_hz").as_i64());
      if (hz <= 0 || (1000 % hz) != 0 || ((1000 / hz) % 2) != 0) ok = false;
    }
    tc.check("test_sensors_config_rates_fit_2ms_step", ok);
  }

  // 3. MAVLink v1/v2 wire codec & CRC16 X.25
  {
    mav::WireLocalPosNed lp{12345, 1.5f, -2.5f, -3.0f, 0.4f, -0.2f, 0.1f};
    uint8_t pkt[8 + sizeof(lp)];
    pkt[0] = 0xFE;
    pkt[1] = sizeof(lp);
    pkt[2] = 7;
    pkt[3] = 1;
    pkt[4] = 1;
    pkt[5] = 32;
    std::memcpy(pkt + 6, &lp, sizeof(lp));
    uint16_t crc = mav::crc16_x25(pkt + 1, 5 + sizeof(lp), 185);
    uint16_t crc_bad = mav::crc16_x25(pkt + 1, 5 + sizeof(lp), 184);
    bool ok = (crc != crc_bad && crc != 0 && mav::crc_extra_for(32) == 185 && mav::crc_extra_for(102) == 158 &&
               mav::crc_extra_for(84) == 143);
    tc.check("test_mavlink_wire_crc16_x25", ok);
  }

  // 4. Bit-exact 3D dilation parity & 2D EDT exactness
  {
    nav::OccupancyMap occ({-10.0, -10.0, 0.0}, {20.0, 20.0, 5.0}, 0.5, 1.05, 0.5);
    // Seed scattered obstacles
    const int seeds[4][3] = {{10, 10, 4}, {25, 18, 2}, {0, 0, 0}, {39, 39, 9}};
    for (const auto &s : seeds)
      occ.grid[occ.flat_idx(s[0], s[1], s[2])] = 2.0f;
    occ.inflate_dirty = true;
    const auto &fast_inf = occ.inflated_obstacles();

    // Brute-force reference 3D dilation
    std::vector<uint8_t> ref(occ.grid.size(), 0);
    for (int x = 0; x < occ.nx; ++x)
      for (int y = 0; y < occ.ny; ++y)
        for (int z = 0; z < occ.nz; ++z) {
          if (!(occ.grid[occ.flat_idx(x, y, z)] > 0.7f)) continue;
          for (int dz = -occ.r_z; dz <= occ.r_z; ++dz) {
            int tz = z + dz;
            if (tz < 0 || tz >= occ.nz) continue;
            for (size_t k = 0; k < occ.xy_offsets.size(); k += 2) {
              int tx = x + occ.xy_offsets[k];
              int ty = y + occ.xy_offsets[k + 1];
              if (occ.in_bounds(tx, ty, tz)) ref[occ.flat_idx(tx, ty, tz)] = 1;
            }
          }
        }
    bool dil_exact = (fast_inf == ref);

    // Exact 2D EDT check at (15, 10) -> distance to (10, 10) is 5 cells * 0.5 - 0.25 = 2.25 m
    traj::MapView view(occ);
    double d_est = view.clearance_pt(occ.idx_to_world(15, 10, 4));
    bool edt_exact = std::abs(d_est - 2.25) < 1e-5;
    tc.check("test_occ_dilation_bitexact_and_edt", dil_exact && edt_exact,
             (dil_exact && edt_exact) ? "0/16000 diffs, edt=2.25m" : "mismatch");
  }

  // 5. 3D A* + LOS shortcutting + pinhole rejection
  {
    nav::OccupancyMap occ({-12.0, -12.0, 0.0}, {24.0, 24.0, 6.0}, 0.5, 1.05, 0.5);
    std::fill(occ.grid.begin(), occ.grid.end(), -2.0f);  // all free
    // Build a vertical wall at x=0 with a doorway gap at y in [3.0, 8.0]
    for (int y = 0; y < occ.ny; ++y) {
      double wy = occ.origin[1] + (y + 0.5) * occ.resolution;
      if (wy >= 3.0 && wy <= 8.0) continue;
      int ix = static_cast<int>(std::floor((0.0 - occ.origin[0]) / occ.resolution));
      for (int z = 0; z < occ.nz; ++z)
        occ.grid[occ.flat_idx(ix, y, z)] = 3.0f;
    }
    occ.inflate_dirty = true;
    auto path = nav::plan_path(occ, {-6.0, 0.0, 2.2}, {6.0, 0.0, 2.2}, {1.5, 3.0}, false, 1.35, 7500);
    bool ok = path.size() >= 3;
    if (ok) {
      for (size_t i = 1; i < path.size(); ++i) {
        if (!nav::line_is_clear(occ, path[i - 1], path[i], false)) ok = false;
      }
      // Must pass through the doorway (max y > 3.5)
      double max_y = -1e9;
      for (const auto &p : path)
        max_y = std::max(max_y, p[1]);
      if (max_y < 3.5) ok = false;
    }
    tc.check("test_astar_doorway_and_los_safety", ok, ok ? ("waypoints=" + std::to_string(path.size())) : "failed");
  }

  // 5b. Amanatides-Woo 3D DDA pinhole, single-corner, near-axis, OOB, and allow_unknown edge cases
  {
    nav::OccupancyMap occ({0.0, 0.0, 0.0}, {5.0, 5.0, 5.0}, 1.0, 0.1, 0.0);
    std::fill(occ.grid.begin(), occ.grid.end(), -2.0f);
    // Block (2,1,2) and (1,2,2) -> diagonal pinhole between (1,1,2) and (2,2,2)
    occ.inflated.assign(occ.grid.size(), 0);
    occ.inflate_dirty = false;
    occ.inflated[occ.flat_idx(2, 1, 2)] = 1;
    occ.inflated[occ.flat_idx(1, 2, 2)] = 1;
    bool pinhole_rej = !nav::line_is_clear(occ, {1.5, 1.5, 2.5}, {2.5, 2.5, 2.5}, true);
    // Unblock one side -> single-corner diagonal pass MUST be allowed (matches planner_astar)
    occ.inflated[occ.flat_idx(1, 2, 2)] = 0;
    bool corner_ok = nav::line_is_clear(occ, {1.5, 1.5, 2.5}, {2.5, 2.5, 2.5}, true);
    // Exact-integer start with negative direction, near-boundary endpoint inside grid, and OOB rejection
    bool neg_ok = nav::line_is_clear(occ, {4.0, 0.5, 2.5}, {0.5, 0.5, 2.5}, true);
    bool near_edge_ok = nav::line_is_clear(occ, {0.5, 0.5, 0.5}, {4.9999999999, 4.5, 0.5}, true);
    bool oob_rej = !nav::line_is_clear(occ, {0.5, 0.5, 0.5}, {5.2, 0.5, 0.5}, true);
    // Unknown cell check: allow_unknown=true passes, allow_unknown=false rejects
    occ.grid[occ.flat_idx(2, 3, 2)] = 0.0f;
    bool unk_allow = nav::line_is_clear(occ, {0.5, 3.5, 2.5}, {4.5, 3.5, 2.5}, true);
    bool unk_deny = !nav::line_is_clear(occ, {0.5, 3.5, 2.5}, {4.5, 3.5, 2.5}, false);
    tc.check("test_dda_3d_pinhole_and_boundaries",
             pinhole_rej && corner_ok && neg_ok && near_edge_ok && oob_rej && unk_allow && unk_deny);
  }

  // 6. 6-DoF LIO ICP recovery accuracy
  {
    auto room = make_synthetic_room_cloud();
    int n_pts = static_cast<int>(room.size() / 3);
    nav::LidarInertialOdometry lio({0.0, 0.0, 1.5});
    std::vector<double> scan0, scan1;
    render_room_scan(room, {0.0, 0.0, 1.5}, 0.0, scan0);
    bool ok0 = lio.on_lidar(1.0, scan0.data(), n_pts, kernels::mat3_eye());

    // Second scan at true p=(0.35, -0.28, 1.62), yaw=4.5 deg; give identity prior (zero hint!)
    Vec3 p_true = {0.35, -0.28, 1.62};
    render_room_scan(room, p_true, 4.5 * kernels::kPi / 180.0, scan1);
    bool ok1 = lio.on_lidar(1.1, scan1.data(), n_pts, kernels::mat3_eye());
    double pos_err = kernels::v3_dist(lio.p, p_true);
    double yaw_est = kernels::quaternion_to_euler(kernels::matrix_to_quaternion(lio.R))[2];
    double yaw_err_deg = std::abs(kernels::wrap_angle(yaw_est - 4.5 * kernels::kPi / 180.0)) * 180.0 / kernels::kPi;
    bool ok = ok0 && ok1 && pos_err < 0.03 && yaw_err_deg < 0.5;
    char buf[96];
    std::snprintf(buf, sizeof(buf), "pos_err=%.4fm yaw_err=%.3fdeg", pos_err, yaw_err_deg);
    tc.check("test_lio_6dof_icp_recovery", ok, buf);
  }

  // 7. C2 Trajectory limits + replan/brake continuity
  {
    nav::OccupancyMap occ({-15.0, -15.0, 0.0}, {30.0, 30.0, 6.0}, 0.5, 1.05, 0.5);
    std::fill(occ.grid.begin(), occ.grid.end(), -2.0f);
    // Pillar at (0, 0)
    int cx = static_cast<int>(std::floor((0.0 - occ.origin[0]) / occ.resolution));
    int cy = static_cast<int>(std::floor((0.0 - occ.origin[1]) / occ.resolution));
    for (int z = 0; z < occ.nz; ++z)
      occ.grid[occ.flat_idx(cx, cy, z)] = 3.0f;
    occ.inflate_dirty = true;
    traj::MapView view(occ);
    auto path = nav::plan_path(occ, {-8.0, 0.0, 2.2}, {8.0, 0.0, 2.2}, {1.5, 3.0}, false, 1.35, 7500);
    traj::Limits lim;
    traj::State st0{{-8.0, 0.0, 2.2}, {0, 0, 0}, {0, 0, 0}, 0.0, 0.0};
    auto tr = traj::build(path, st0, &view, lim, 10.0, false);
    bool ok = (tr != nullptr && traj::first_collision(view, tr->P, false) < 0);
    if (ok) {
      double t_mid = 10.0 + 0.5 * (tr->t_motion_end() - 10.0);
      auto st_mid = tr->sample(t_mid);
      auto rt = traj::retime(*tr, t_mid, view, lim, false);
      auto br = traj::brake(*tr, t_mid, lim, true);
      auto st_rt = rt->sample(t_mid);
      auto st_br = br->sample(t_mid);
      double dp1 = kernels::v3_dist(st_mid.p, st_rt.p);
      double dv1 = kernels::v3_dist(st_mid.v, st_rt.v);
      double dp2 = kernels::v3_dist(st_mid.p, st_br.p);
      double dv2 = kernels::v3_dist(st_mid.v, st_br.v);
      ok = (dp1 < 1e-6 && dv1 < 1e-6 && dp2 < 1e-6 && dv2 < 1e-6 && traj::first_collision(view, br->P, false) < 0);
    }
    tc.check("test_trajectory_c2_retime_brake_continuity", ok);
  }

  // 8. GCS HTTP/1.1 Keep-Alive + ETag 304 (zero body copy) + Command Validation Loopback
  {
    int map_body_copies = 0;
    gcs::GcsCallbacks cbs;
    cbs.state_json = [] { return std::string("{\"phase\":\"STANDBY\",\"ok\":true}"); };
    cbs.map_response = [&](std::string_view inm, std::string &body_out, std::string &etag_out) {
      etag_out = "\"deadbeef\"";
      if (!inm.empty() && inm == etag_out) return false;
      ++map_body_copies;
      body_out = "{\"nx\":4,\"ny\":4}";
      return true;
    };
    cbs.camera_frame = [](uint64_t, nav::CameraFrame &) { return false; };
    cbs.submit_command = [](const json::Value &cmd) {
      if (!cmd.has("cmd") || cmd.at("cmd").as_str() != "hold") throw std::runtime_error("bad cmd");
      return std::string("{\"ok\":true,\"accepted\":\"hold\"}");
    };
    gcs::GcsServer srv("<html>IRONLARK</html>", std::move(cbs));
    int port = 0;
    bool ok = srv.start("127.0.0.1", 0, port) && port > 0;
    if (ok) {
      int fd = ::socket(AF_INET, SOCK_STREAM, 0);
      sockaddr_in addr{};
      addr.sin_family = AF_INET;
      addr.sin_port = htons(static_cast<uint16_t>(port));
      inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
      ok = (fd >= 0 && ::connect(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) == 0);
      if (ok) {
        auto req_resp = [&](const std::string &req) -> std::string {
          if (::send(fd, req.data(), req.size(), 0) != static_cast<ssize_t>(req.size())) return {};
          std::string resp;
          char buf[4096];
          for (;;) {
            ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
            if (n <= 0) break;
            resp.append(buf, static_cast<size_t>(n));
            auto hend = resp.find("\r\n\r\n");
            if (hend != std::string::npos) {
              auto clp = resp.find("Content-Length:");
              size_t cl = (clp != std::string::npos)
                              ? static_cast<size_t>(std::strtoull(resp.c_str() + clp + 15, nullptr, 10))
                              : 0;
              if (resp.size() >= hend + 4 + cl) break;
            }
          }
          return resp;
        };
        // 4 pipelined/keep-alive requests on ONE TCP connection
        std::string r1 = req_resp("GET /api/state HTTP/1.1\r\nHost: x\r\n\r\n");
        std::string r2 = req_resp("GET /api/map HTTP/1.1\r\nHost: x\r\nIf-None-Match: \"deadbeef\"\r\n\r\n");
        std::string r3 =
            req_resp("POST /api/command HTTP/1.1\r\nHost: x\r\nContent-Length: 14\r\n\r\n{\"cmd\":\"hold\"}");
        std::string r4 = req_resp(
            "POST /api/command HTTP/1.1\r\nHost: x\r\nContent-Length: 15\r\nConnection: "
            "close\r\n\r\n{\"cmd\":\"bogus\"}");
        ok = (r1.find("200 OK") != std::string::npos && r1.find("STANDBY") != std::string::npos &&
              r2.find("304 Not Modified") != std::string::npos && map_body_copies == 0 &&
              r3.find("200 OK") != std::string::npos && r3.find("hold") != std::string::npos &&
              r4.find("400 Bad Request") != std::string::npos);
        ::close(fd);
      }
      srv.shutdown();
    }
    tc.check("test_gcs_http11_keepalive_etag_cmd", ok);
  }

  // 9. Concurrency Fuzzer #1: lock-free /dev/shm ring buffer (multi-wrap lossless backpressure + lossy lapping)
  {
    auto fill_pattern = [](std::vector<uint8_t> &buf, uint32_t seq, size_t body_len) {
      size_t aligned_body = (body_len + 7u) & ~size_t(7u);
      buf.resize(8 + aligned_body);
      std::memcpy(buf.data(), &seq, 4);
      uint32_t len32 = static_cast<uint32_t>(aligned_body);
      std::memcpy(buf.data() + 4, &len32, 4);
      uint64_t *words = reinterpret_cast<uint64_t *>(buf.data() + 8);
      size_t nw = aligned_body / 8;
      uint64_t base = (static_cast<uint64_t>(seq) << 32) ^ 0xA5A55A5A13572468ULL;
      for (size_t k = 0; k < nw; ++k)
        words[k] = base ^ (static_cast<uint64_t>(k) * 0x9E3779B97F4A7C15ULL);
    };
    auto verify_pattern = [](const uint8_t *data, size_t len, uint32_t &seq_out) -> bool {
      if (len < 16 || ((len - 8) & 7u) != 0) return false;
      uint32_t seq = 0, len32 = 0;
      std::memcpy(&seq, data, 4);
      std::memcpy(&len32, data + 4, 4);
      if (len32 != len - 8) return false;
      seq_out = seq;
      const uint64_t *words = reinterpret_cast<const uint64_t *>(data + 8);
      size_t nw = len32 / 8;
      uint64_t base = (static_cast<uint64_t>(seq) << 32) ^ 0xA5A55A5A13572468ULL;
      for (size_t k = 0; k < nw; ++k) {
        if (words[k] != (base ^ (static_cast<uint64_t>(k) * 0x9E3779B97F4A7C15ULL))) return false;
      }
      return true;
    };

    try {
      // Phase A: Lossless backpressure across >= 96 MiB (3+ wraps of 32 MiB ring) with 576 KiB & 1.23 MiB frames.
      std::string shm_ll = "/ironlark-fuzz-ll-" + std::to_string(getpid());
      ironlark::ShmStaticMeta meta{};
      meta.lidar_t[2] = 0.083;
      meta.lidar_q[3] = 1.0;
      constexpr int kLosslessMsgs = 180;
      std::atomic<bool> stop_ll{false};
      std::atomic<int> ll_ok{0}, ll_bad{0}, ll_err{0};
      uint64_t bytes_ll = 0;
      int64_t acked = -1;
      bool write_ll_ok = true;
      {
        ironlark::ShmWriter writer(shm_ll, meta);
        std::thread t_ll([&] {
          ironlark::ShmReader rdr;
          if (!rdr.attach(shm_ll, true, 5000, &stop_ll)) {
            ll_bad.fetch_add(1);
            return;
          }
          std::vector<uint8_t> buf;
          buf.reserve(1300000);
          uint32_t prev_seq = 0;
          for (;;) {
            auto st = rdr.read_next(
                200,
                [&](const ironlark::WireHeader &wh, auto &&copy) {
                  buf.resize(wh.length);
                  if (copy(buf.data(), wh.length) != wh.length) {
                    ll_bad.fetch_add(1);
                    return;
                  }
                  uint32_t seq = 0;
                  if (!verify_pattern(buf.data(), buf.size(), seq) || seq != prev_seq + 1)
                    ll_bad.fetch_add(1);
                  else
                    ll_ok.fetch_add(1);
                  prev_seq = seq;
                  if (seq % 12 == 0) ::usleep(1500);  // exercise real backpressure blocking
                },
                &stop_ll);
            if (st == ironlark::ShmReader::ReadStatus::Error) {
              ll_err.fetch_add(1);
              break;
            }
            if (st == ironlark::ShmReader::ReadStatus::Eof) break;
          }
          rdr.detach();
        });
        for (int w = 0; w < 200 && writer.active_reader_count() < 1; ++w)
          ::usleep(2000);
        std::vector<uint8_t> payload;
        payload.reserve(1300000);
        for (uint32_t seq = 1; seq <= kLosslessMsgs; ++seq) {
          size_t body_len = (seq % 3 == 0) ? (640u * 480u * 4u) : ((seq % 3 == 1) ? (576u * 1024u) : 128u);
          fill_pattern(payload, seq, body_len);
          bytes_ll += payload.size() + sizeof(ironlark::WireHeader);
          if (!writer.write_frame(ironlark::KIND_LIDAR, static_cast<int64_t>(seq) * 1000000LL, payload.data(),
                                  payload.size())) {
            write_ll_ok = false;
            break;
          }
        }
        acked = writer.finish_and_wait(1, 10000);
        t_ll.join();
        writer.close_and_unlink();
      }

      // Phase B: Slow lossy reader genuinely lapped across >= 128 MiB of 576 KiB & 1.23 MiB frames (zero tearing!).
      std::string shm_ls = "/ironlark-fuzz-ls-" + std::to_string(getpid());
      constexpr int kLossyMsgs = 160;
      std::atomic<bool> stop_ls{false};
      std::atomic<int> ls_ok{0}, ls_bad{0}, ls_err{0};
      std::atomic<uint64_t> ls_lapped{0};
      uint64_t bytes_ls = 0;
      bool write_ls_ok = true;
      {
        ironlark::ShmWriter writer(shm_ls, meta);
        std::thread t_ls([&] {
          ironlark::ShmReader rdr;
          if (!rdr.attach(shm_ls, false, 5000, &stop_ls)) {
            ls_bad.fetch_add(1);
            return;
          }
          std::vector<uint8_t> buf;
          buf.reserve(1300000);
          uint32_t prev_seq = 0;
          for (;;) {
            auto st = rdr.read_next(
                200,
                [&](const ironlark::WireHeader &wh, auto &&copy) {
                  buf.resize(wh.length);
                  if (copy(buf.data(), wh.length) != wh.length) return;  // torn read discarded cleanly by seqlock
                  uint32_t seq = 0;
                  if (!verify_pattern(buf.data(), buf.size(), seq) || seq <= prev_seq)
                    ls_bad.fetch_add(1);
                  else
                    ls_ok.fetch_add(1);
                  prev_seq = seq;
                  ::usleep(3000);  // intentionally slow reader so 128+ MiB writer laps it repeatedly
                },
                &stop_ls);
            if (st == ironlark::ShmReader::ReadStatus::Error) {
              ls_err.fetch_add(1);
              break;
            }
            if (st == ironlark::ShmReader::ReadStatus::Eof) break;
          }
          ls_lapped.store(rdr.lapped_count(), std::memory_order_release);
          rdr.detach();
        });
        for (int w = 0; w < 200 && writer.active_reader_count() < 1; ++w)
          ::usleep(2000);
        std::vector<uint8_t> payload;
        payload.reserve(1300000);
        for (uint32_t seq = 1; seq <= kLossyMsgs; ++seq) {
          size_t body_len = (seq % 2 == 0) ? (640u * 480u * 4u) : (576u * 1024u);
          fill_pattern(payload, seq, body_len);
          bytes_ls += payload.size() + sizeof(ironlark::WireHeader);
          if (!writer.write_frame(ironlark::KIND_IMAGE, static_cast<int64_t>(seq) * 1000000LL, payload.data(),
                                  payload.size())) {
            write_ls_ok = false;
            break;
          }
          if (seq % 4 == 0) ::usleep(200);  // give lossy reader a chance to read some frames between laps
        }
        writer.finish_and_wait(1, 5000);
        t_ls.join();
        writer.close_and_unlink();
      }

      bool ok = write_ll_ok && bytes_ll >= 96ULL * 1024 * 1024 && acked == kLosslessMsgs &&
                ll_ok.load() == kLosslessMsgs && ll_bad.load() == 0 && ll_err.load() == 0 && write_ls_ok &&
                bytes_ls >= 120ULL * 1024 * 1024 && ls_ok.load() > 0 && ls_bad.load() == 0 && ls_err.load() == 0 &&
                ls_lapped.load() > 0;
      char buf[160];
      std::snprintf(buf, sizeof(buf), "ll=%d/%d (%.0fMB) bad=%d ls_ok=%d lapped=%llu (%.0fMB) bad=%d err=%d",
                    ll_ok.load(), kLosslessMsgs, bytes_ll / (1024.0 * 1024.0), ll_bad.load(), ls_ok.load(),
                    static_cast<unsigned long long>(ls_lapped.load()), bytes_ls / (1024.0 * 1024.0), ls_bad.load(),
                    ll_err.load() + ls_err.load());
      tc.check("fuzz_shm_bus_concurrent_wraparound", ok, buf);
    } catch (const std::exception &ex) {
      tc.check("fuzz_shm_bus_concurrent_wraparound", false, ex.what());
    }
  }

  // 10. tear-inspired State-Machine Fuzzer #2: 150 randomized trajectory replan/brake/turnaround stitches
  {
    nav::OccupancyMap occ({-16.0, -16.0, 0.0}, {32.0, 32.0, 6.0}, 0.5, 1.05, 0.5);
    std::fill(occ.grid.begin(), occ.grid.end(), -2.0f);
    // 3 interior obstacles
    const double obs_xy[3][2] = {{-3.0, 1.5}, {2.5, -2.0}, {5.0, 3.0}};
    for (const auto &o : obs_xy) {
      int ix, iy, iz;
      occ.world_to_idx({o[0], o[1], 2.2}, ix, iy, iz);
      for (int z = 0; z < occ.nz; ++z)
        occ.grid[occ.flat_idx(ix, iy, z)] = 3.0f;
    }
    occ.inflate_dirty = true;
    traj::MapView view(occ);
    traj::Limits lim;

    std::mt19937 rng(0x12345678u);
    std::uniform_real_distribution<double> xy_dist(-11.0, 11.0);
    auto active = traj::rest(0.0, {-10.0, -10.0, 2.2}, 0.0);
    double t_now = 0.0;
    int stitches = 0, bad_stitches = 0;
    for (int iter = 0; iter < 150; ++iter) {
      Vec3 goal = {xy_dist(rng), xy_dist(rng), 2.2};
      if (!occ.is_safe(goal)) continue;
      double t_r = t_now + 0.08;
      auto st = active->sample(t_r);
      auto path = nav::plan_path(occ, st.p, goal, {2.0, 2.5}, false, 1.35, 3000);
      if (path.empty()) continue;
      auto cand = traj::build(path, st, &view, lim, t_r, false, goal);
      if (!cand) {
        auto brk = traj::brake(*active, t_r, lim, true);
        auto st_b = brk->sample(t_r);
        // brake() snaps to rest() only when v_r < 1e-3 or remaining arc < 1e-3
        double dv_lim = (kernels::v3_norm(st.v) < 1e-3 || brk->s.size() <= 1) ? 1.5e-3 : 1e-5;
        if (kernels::v3_dist(st.p, st_b.p) > 1e-5 || kernels::v3_dist(st.v, st_b.v) > dv_lim) {
          ++bad_stitches;
          if (bad_stitches <= 4) {
            auto arc = active->arc_at(t_r);
            std::fprintf(stderr,
                         "    [fuzz-brk] iter=%d dp=%.6f dv=%.6f |v|=%.6f s_r=%.4f act_s_end=%.4f brk_s_end=%.4f\n",
                         iter, kernels::v3_dist(st.p, st_b.p), kernels::v3_dist(st.v, st_b.v), kernels::v3_norm(st.v),
                         arc[0], active->s.back(), brk->s.back());
          }
        }
        active = brk;
        t_now = std::min(brk->t_motion_end(), t_r + 0.4);
        ++stitches;
      } else {
        auto st_c = cand->sample(t_r);
        bool finite = std::isfinite(st_c.p[0]) && std::isfinite(st_c.v[0]) && std::isfinite(st_c.a[0]);
        double dp = kernels::v3_dist(st.p, st_c.p);
        double speed0 = kernels::v3_norm_xy(st.v);
        double vt_proj = std::max(0.0, kernels::v3_dot(st.v, cand->T[0]));
        double dv_tan = std::abs(vt_proj - kernels::v3_norm(st_c.v));
        bool vel_ok = (cand->s.back() < 0.02 && speed0 <= 0.03)
                          ? (dv_tan <= 0.03)
                          : ((speed0 <= 0.35) ? (dv_tan < 1e-4)
                                              : (dv_tan < 1e-4 &&
                                                 kernels::v3_dot(st.v, cand->T[0]) >= 0.849 * kernels::v3_norm(st.v)));
        int col = traj::first_collision(view, cand->P, false);
        if (!finite || dp > 1e-5 || !vel_ok || col >= 0) {
          ++bad_stitches;
          if (bad_stitches <= 4) {
            std::fprintf(stderr, "    [fuzz-cand] iter=%d dp=%.6f dv_tan=%.6f speed0=%.4f dot=%.4f col=%d s_end=%.4f\n",
                         iter, dp, dv_tan, speed0,
                         kernels::v3_dot(st.v, cand->T[0]) / std::max(1e-9, kernels::v3_norm(st.v)), col,
                         cand->s.back());
          }
        }
        active = cand;
        t_now = std::min(cand->t_motion_end(), t_r + 0.6);
        ++stitches;
      }
    }
    bool ok = stitches >= 80 && bad_stitches == 0;
    char buf[64];
    std::snprintf(buf, sizeof(buf), "stitches=%d bad=%d", stitches, bad_stitches);
    tc.check("fuzz_trajectory_replan_brake_continuity", ok, buf);
  }

  // 11. MAVLink TCP parser (chunked TCP, bad CRC, unknown-msgid false-STX resync, v2 frames, EOF wakeup)
  {
    auto build_v1 = [](uint8_t msgid, const void *payload, uint8_t plen, uint8_t seq = 1) {
      std::vector<uint8_t> pkt(8 + plen);
      pkt[0] = 0xFE;
      pkt[1] = plen;
      pkt[2] = seq;
      pkt[3] = 1;
      pkt[4] = 1;
      pkt[5] = msgid;
      if (plen > 0) std::memcpy(pkt.data() + 6, payload, plen);
      uint16_t crc = mav::crc16_x25(pkt.data() + 1, 5 + plen, static_cast<uint8_t>(mav::crc_extra_for(msgid)));
      pkt[6 + plen] = static_cast<uint8_t>(crc & 0xFF);
      pkt[7 + plen] = static_cast<uint8_t>((crc >> 8) & 0xFF);
      return pkt;
    };
    auto build_v2 = [](uint32_t msgid, const void *payload, uint8_t plen, uint8_t seq = 2) {
      std::vector<uint8_t> pkt(12 + plen);
      pkt[0] = 0xFD;
      pkt[1] = plen;
      pkt[2] = 0;  // incompat
      pkt[3] = 0;  // compat
      pkt[4] = seq;
      pkt[5] = 1;
      pkt[6] = 1;
      pkt[7] = static_cast<uint8_t>(msgid & 0xFF);
      pkt[8] = static_cast<uint8_t>((msgid >> 8) & 0xFF);
      pkt[9] = static_cast<uint8_t>((msgid >> 16) & 0xFF);
      if (plen > 0) std::memcpy(pkt.data() + 10, payload, plen);
      uint16_t crc = mav::crc16_x25(pkt.data() + 1, 9 + plen, static_cast<uint8_t>(mav::crc_extra_for(msgid)));
      pkt[10 + plen] = static_cast<uint8_t>(crc & 0xFF);
      pkt[11 + plen] = static_cast<uint8_t>((crc >> 8) & 0xFF);
      return pkt;
    };

    int lfd = ::socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    ::setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0;
    socklen_t alen = sizeof(addr);
    bool srv_ok = (lfd >= 0 && ::bind(lfd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) == 0 &&
                   ::listen(lfd, 4) == 0 && ::getsockname(lfd, reinterpret_cast<sockaddr *>(&addr), &alen) == 0);
    int port = ntohs(addr.sin_port);
    bool ok = false;
    if (srv_ok) {
      std::thread peer([&] {
        // Connection 1: chunked v1, bad-CRC, false-STX unknown msgid, v2 zero-trimmed, then EOF
        int c1 = ::accept(lfd, nullptr, nullptr);
        if (c1 >= 0) {
          mav::WireHeartbeat hb{4, 2, 3, 128, 4, 3};
          auto f_hb = build_v1(0, &hb, sizeof(hb), 1);
          auto f_bad = f_hb;
          f_bad.back() ^= 0xFF;  // corrupt CRC
          // False 0xFE with unknown msgid=200 & plen=50 followed by non-STX garbage, then valid v1 LOCAL_POSITION_NED
          std::vector<uint8_t> false_stx = {0xFE, 50, 0, 1, 1, 200, 0x11, 0x22, 0x33};
          mav::WireLocalPosNed lp{2500, 1.25f, -2.5f, -3.0f, 0.5f, 0.0f, 0.0f};
          auto f_lp = build_v1(32, &lp, sizeof(lp), 2);
          // MAVLink v2 ATTITUDE with zero-trimmed payload (only first 16 bytes)
          mav::WireAttitude att{2600, 0.1f, -0.2f, 0.75f, 0.0f, 0.0f, 0.0f};
          auto f_v2 = build_v2(30, &att, 16, 3);

          std::vector<uint8_t> stream;
          stream.insert(stream.end(), f_bad.begin(), f_bad.end());
          stream.insert(stream.end(), f_hb.begin(), f_hb.end());
          stream.insert(stream.end(), false_stx.begin(), false_stx.end());
          stream.insert(stream.end(), f_lp.begin(), f_lp.end());
          stream.insert(stream.end(), f_v2.begin(), f_v2.end());
          // Also stream 600 valid v1 heartbeats (~10.2 KB * 2 > 20 KB) to stress rx_[16384] compaction
          for (int k = 0; k < 600; ++k) {
            auto f_bulk = build_v1(0, &hb, sizeof(hb), static_cast<uint8_t>(k & 0xFF));
            stream.insert(stream.end(), f_bulk.begin(), f_bulk.end());
          }
          // Send initial frames in tiny 3-byte chunks, then bulk stream in 4 KB chunks across compaction boundary
          size_t split = std::min<size_t>(160, stream.size());
          for (size_t off = 0; off < split; off += 3) {
            size_t chunk = std::min<size_t>(3, split - off);
            ssize_t ign = ::send(c1, stream.data() + off, chunk, MSG_NOSIGNAL);
            (void)ign;
            ::usleep(500);
          }
          for (size_t off = split; off < stream.size(); off += 4096) {
            size_t chunk = std::min<size_t>(4096, stream.size() - off);
            ssize_t ign = ::send(c1, stream.data() + off, chunk, MSG_NOSIGNAL);
            (void)ign;
          }
          ::close(c1);
        }
        // Connection 2: MavlinkPilot EOF wakeup test (connect -> close after 30ms)
        int c2 = ::accept(lfd, nullptr, nullptr);
        if (c2 >= 0) {
          ::usleep(30000);
          ::close(c2);
        }
      });

      mav::MavTcpConn conn;
      bool c_ok = conn.connect_endpoint("tcp:127.0.0.1:" + std::to_string(port));
      mav::MavMsg m1, m2, m3, m4;
      int r1 = c_ok ? conn.recv_msg(m1, 2000) : -1;
      int r2 = c_ok ? conn.recv_msg(m2, 2000) : -1;
      int r3 = c_ok ? conn.recv_msg(m3, 2000) : -1;
      int bulk_ok = 0;
      for (int k = 0; k < 600; ++k) {
        mav::MavMsg mb{};
        if (conn.recv_msg(mb, 2000) == 1 && mb.msgid == 0 && mb.u.hb.custom_mode == 4) ++bulk_ok;
      }
      int r4 = c_ok ? conn.recv_msg(m4, 2000) : 0;  // must hit EOF (-1)
      conn.close_sock();

      bool parse_ok =
          (r1 == 1 && m1.msgid == 0 && m1.u.hb.custom_mode == 4 && r2 == 1 && m2.msgid == 32 &&
           std::abs(m2.u.local_pos.x - 1.25f) < 1e-5f && r3 == 1 && m3.msgid == 30 &&
           std::abs(m3.u.att.yaw - 0.75f) < 1e-5f && m3.u.att.yawspeed == 0.0f && bulk_ok == 600 && r4 == -1);

      // Verify MavlinkPilot::wait() wakes quickly on EOF instead of hanging 90s
      mav::MavlinkPilot pilot("tcp:127.0.0.1:" + std::to_string(port), {}, {});
      double t_eof0 = now_us();
      bool eof_threw = false;
      try {
        pilot.connect();
      } catch (const std::runtime_error &) {
        eof_threw = true;
      }
      double eof_ms = (now_us() - t_eof0) * 1e-3;
      pilot.close();
      peer.join();
      ::close(lfd);

      ok = parse_ok && eof_threw && eof_ms < 2000.0;
      char buf[96];
      std::snprintf(buf, sizeof(buf), "parse=%d eof_wake=%.1fms", parse_ok ? 1 : 0, eof_ms);
      tc.check("test_mavlink_tcp_parser_and_eof", ok, buf);
    } else {
      if (lfd >= 0) ::close(lfd);
      tc.check("test_mavlink_tcp_parser_and_eof", false, "bind failed");
    }
  }

  // 12. json_mini malformed inputs + recursion depth cap
  {
    auto must_throw = [](std::string_view s) {
      try {
        (void)json::parse(s);
        return false;
      } catch (const std::runtime_error &) {
        return true;
      }
    };
    std::string deep32(32, '[');
    deep32.append(32, ']');
    std::string deep33(33, '[');
    deep33.append(33, ']');
    std::string deep1000(1000, '[');
    deep1000.append(1000, ']');
    bool depth32_ok = false;
    try {
      (void)json::parse(deep32);
      depth32_ok = true;
    } catch (...) {
    }
    bool ok = depth32_ok && must_throw("") && must_throw("{") && must_throw("[1,]") && must_throw("{\"a\":}") &&
              must_throw("\"unterminated") && must_throw("1e9999") && must_throw("{} []") && must_throw(deep33) &&
              must_throw(deep1000);
    tc.check("test_json_mini_malformed_and_depth", ok);
  }

  // 13. GCS supervisory command validation + non-blocking response under stalled client
  {
    auto cmd_throws = [](std::string_view s) {
      try {
        auto v = json::parse(s);
        (void)gcs::validate_supervisory_command(v);
        return false;
      } catch (const std::runtime_error &) {
        return true;
      }
    };
    auto cmd_ok = [](std::string_view s) {
      try {
        auto v = json::parse(s);
        (void)gcs::validate_supervisory_command(v);
        return true;
      } catch (...) {
        return false;
      }
    };
    bool val_ok = cmd_throws("{}") && cmd_throws("[1,2]") && cmd_throws("{\"cmd\":\"goto\"}") &&
                  cmd_throws("{\"cmd\":\"goto\",\"x\":\"nan\",\"y\":1}") &&
                  cmd_throws("{\"cmd\":\"goto\",\"x\":1,\"y\":2,\"z\":\"bad\"}") &&
                  cmd_throws("{\"cmd\":\"explore\",\"x0\":0,\"x1\":1}") && cmd_throws("{\"cmd\":\"bogus\"}") &&
                  cmd_ok("{\"cmd\":\"hold\"}") && cmd_ok("{\"cmd\":\"goto\",\"x\":1.5,\"y\":-2.0}") &&
                  cmd_ok("{\"cmd\":\"goto\",\"x\":1.5,\"y\":-2.0,\"z\":2.2}") &&
                  cmd_ok("{\"cmd\":\"explore\",\"x0\":0,\"y0\":-5,\"x1\":10,\"y1\":5}");

    // Also verify a slow/stalled camera client does NOT block /api/command on another client
    bool nonblock_ok = false;
    gcs::GcsCallbacks cbs;
    cbs.state_json = [] { return std::string("{\"ok\":true}"); };
    cbs.map_response = [](std::string_view inm, std::string &body, std::string &etag) {
      etag = "\"1\"";
      if (inm == etag) return false;
      body = "{}";
      return true;
    };
    cbs.camera_frame = [](uint64_t after, nav::CameraFrame &out) {
      if (after >= 1) return false;
      out.seq = 1;
      out.width = 640;
      out.height = 480;
      out.recv_ms = 1000;
      out.bgra.assign(640u * 480u * 4u, 0xAB);
      return true;
    };
    cbs.submit_command = [](const json::Value &cmd) {
      const auto &k = gcs::validate_supervisory_command(cmd);
      return std::string("{\"ok\":true,\"accepted\":\"") + k + "\"}";
    };
    gcs::GcsServer srv("<html></html>", std::move(cbs));
    int port = 0;
    if (srv.start("127.0.0.1", 0, port) && port > 0) {
      auto open_conn = [&] {
        int fd = ::socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in a{};
        a.sin_family = AF_INET;
        a.sin_port = htons(static_cast<uint16_t>(port));
        inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
        if (fd >= 0 && ::connect(fd, reinterpret_cast<sockaddr *>(&a), sizeof(a)) != 0) {
          ::close(fd);
          return -1;
        }
        return fd;
      };
      int slow_fd = open_conn();
      int fast_fd = open_conn();
      if (slow_fd >= 0 && fast_fd >= 0) {
        int rcv = 4096;
        ::setsockopt(slow_fd, SOL_SOCKET, SO_RCVBUF, &rcv, sizeof(rcv));
        const char *cam_req = "GET /api/camera.raw?after=0 HTTP/1.1\r\nHost: x\r\n\r\n";
        ssize_t ign = ::send(slow_fd, cam_req, std::strlen(cam_req), MSG_NOSIGNAL);
        (void)ign;
        ::usleep(10000);  // let server start sending 1.23 MB frame to slow_fd (which never reads!)
        double t0 = now_us();
        const char *cmd_req =
            "POST /api/command HTTP/1.1\r\nHost: x\r\nContent-Length: 14\r\nConnection: "
            "close\r\n\r\n{\"cmd\":\"hold\"}";
        ign = ::send(fast_fd, cmd_req, std::strlen(cmd_req), MSG_NOSIGNAL);
        (void)ign;
        std::string resp;
        char buf[512];
        for (;;) {
          ssize_t n = ::recv(fast_fd, buf, sizeof(buf), 0);
          if (n <= 0) break;
          resp.append(buf, static_cast<size_t>(n));
        }
        double cmd_ms = (now_us() - t0) * 1e-3;
        nonblock_ok =
            (resp.find("200 OK") != std::string::npos && resp.find("hold") != std::string::npos && cmd_ms < 500.0);
      }
      if (slow_fd >= 0) ::close(slow_fd);
      if (fast_fd >= 0) ::close(fast_fd);
      srv.shutdown();
    }
    tc.check("test_gcs_command_validation_and_nonblocking", val_ok && nonblock_ok);
  }

  // 14. LioTree::query_knn point index 0 in fallback path + occ_inflate guards (nz > 64 and rz >= 64)
  {
    // 5 points; index 0 is closest to query (5,0,0) among far points (> 2.0m so fallback scan triggers!)
    double pts[5 * 3] = {
        2.5,  0.0, 0.0,  // idx 0 (dist 2.5m - closest!)
        10.0, 0.0, 0.0,  // idx 1
        12.0, 0.0, 0.0,  // idx 2
        14.0, 0.0, 0.0,  // idx 3
        16.0, 0.0, 0.0,  // idx 4
    };
    kernels::LioTree tree;
    tree.build_index(pts, 5);
    int out_idx[4] = {-1, -1, -1, -1};
    tree.query_knn(5.0, 0.0, 0.0, 4, out_idx);
    // CSR-ordered tree: verify the 4 returned indices are distinct, in-bounds, and ordered by distance (2.5, 10, 12,
    // 14).
    const double expected_x[4] = {2.5, 10.0, 12.0, 14.0};
    bool knn_ok = true;
    for (int i = 0; i < 4; ++i) {
      if (out_idx[i] < 0 || out_idx[i] >= 5 || std::abs(tree.pts[out_idx[i] * 3] - expected_x[i]) > 1e-9)
        knn_ok = false;
      for (int j = 0; j < i; ++j)
        if (out_idx[i] == out_idx[j]) knn_ok = false;
    }

    // occ_inflate with nz = 70 (> 64) must NOT silently zero out the obstacle map
    const int nx = 6, ny = 6, nz = 70;
    std::vector<float> grid(static_cast<size_t>(nx) * ny * nz, -1.0f);
    grid[(2 * ny + 2) * nz + 66] = 2.5f;
    int32_t offs[10] = {0, 0, 1, 0, -1, 0, 0, 1, 0, -1};
    std::vector<uint8_t> inf(grid.size(), 0);
    kernels::occ_inflate(grid.data(), inf.data(), nx, ny, nz, 2, offs, 5);
    bool nz70_ok =
        (inf[(2 * ny + 2) * nz + 66] == 1 && inf[(3 * ny + 2) * nz + 68] == 1 && inf[(2 * ny + 2) * nz + 63] == 0);

    // occ_inflate with nz = 14, rz = 64 must have zero shift UB and inflate full column
    std::vector<float> grid14(static_cast<size_t>(nx) * ny * 14, -1.0f);
    grid14[(2 * ny + 2) * 14 + 0] = 2.5f;
    std::vector<uint8_t> inf14(grid14.size(), 0);
    kernels::occ_inflate(grid14.data(), inf14.data(), nx, ny, 14, 64, offs, 5);
    bool rz64_ok = true;
    for (int z = 0; z < 14; ++z)
      if (inf14[(2 * ny + 2) * 14 + z] != 1) rz64_ok = false;

    tc.check("test_lio_knn_idx0_and_occ_inflate_guards", knn_ok && nz70_ok && rz64_ok);
  }

  // 15. LIO moving trajectory exercising keyframe submap insertion + incremental tree rebuild
  {
    auto room = make_synthetic_room_cloud();
    int n_pts = static_cast<int>(room.size() / 3);
    nav::LidarInertialOdometry lio({0.0, 0.0, 1.5});
    std::vector<double> scan(room.size());
    bool all_ok = true;
    double max_err = 0.0;
    size_t init_submap = 0;
    for (int step = 0; step < 25; ++step) {
      Vec3 pt = {step * 0.12, 0.25 * std::sin(step * 0.25), 1.5 + 0.08 * std::sin(step * 0.2)};
      double yaw = 0.04 * step;
      render_room_scan(room, pt, yaw, scan);
      Mat3 R_prior = kernels::rodrigues({0.0, 0.0, yaw - 0.01});
      if (!lio.on_lidar(1.0 + step * 0.1, scan.data(), n_pts, R_prior)) all_ok = false;
      if (step == 0) init_submap = lio.submap_size();
      max_err = std::max(max_err, kernels::v3_dist(lio.p, pt));
    }
    bool ok = all_ok && max_err < 0.06 && lio.submap_size() >= init_submap;
    char buf[96];
    std::snprintf(buf, sizeof(buf), "max_err=%.4fm submap=%zu", max_err, lio.submap_size());
    tc.check("test_lio_moving_keyframes_submap", ok, buf);
  }

  // 15b. LIO >2,800-cell submap-prune path (exercises distant-cell eviction & compact table rebuild)
  {
    nav::LidarInertialOdometry lio({0.0, 0.0, 1.5});
    lio.submap_radius = 12.0;  // tight radius so moving along a long corridor genuinely triggers >2800 prune
    std::vector<double> scan;
    scan.reserve(1600 * 3);
    size_t peak_submap = 0;
    bool pruned = false;
    bool all_ok = true;
    for (int step = 0; step < 30; ++step) {
      double x0 = step * 1.1;
      scan.clear();
      // Textured corridor walls + floor + ceiling around x0 (spanning 30m in X)
      for (int ix = -15; ix <= 15; ++ix) {
        double bx = ix * 0.65;
        for (int iz = 1; iz <= 6; ++iz) {
          double bz = iz * 0.5 - 1.5;
          scan.insert(scan.end(), {bx, 5.0, bz, bx, -5.0, bz});
        }
        for (int iy = -4; iy <= 4; iy += 2) {
          scan.insert(scan.end(), {bx, iy * 1.0, -1.5, bx, iy * 1.0, 2.5});
        }
      }
      // Cross-ribs every 6m in world X so longitudinal X is well constrained
      for (int rx = -12; rx <= 48; rx += 6) {
        double bx = static_cast<double>(rx) - x0;
        if (std::abs(bx) > 14.0) continue;
        for (int iy = -4; iy <= 4; ++iy) {
          if (std::abs(iy) <= 1) continue;
          for (int iz = 1; iz <= 5; ++iz)
            scan.insert(scan.end(), {bx, iy * 1.0, iz * 0.5 - 1.5});
        }
      }
      if (!lio.on_lidar(1.0 + step * 0.5, scan.data(), static_cast<int>(scan.size() / 3), kernels::mat3_eye()))
        all_ok = false;
      if (lio.submap_size() < peak_submap) pruned = true;
      peak_submap = std::max(peak_submap, lio.submap_size());
    }
    char buf[96];
    std::snprintf(buf, sizeof(buf), "peak=%zu final=%zu pruned=%d", peak_submap, lio.submap_size(), pruned ? 1 : 0);
    tc.check("test_lio_submap_prune_gt2800", all_ok && pruned && lio.submap_size() <= 2800, buf);
  }

  // 16. NativeShmSub shutdown + notify_lidar_done race stress (ASan/TSan verified)
  {
    std::string shm_name = "/ironlark-sub-shut-" + std::to_string(getpid());
    ironlark::ShmStaticMeta meta{};
    meta.lidar_t[2] = 0.083;
    meta.lidar_q[3] = 1.0;
    ironlark::ShmWriter writer(shm_name, meta);
    shm::NativeShmSub sub(shm_name, false);
    for (int w = 0; w < 200 && writer.active_reader_count() < 1; ++w)
      ::usleep(1000);
    bool attached = (writer.active_reader_count() >= 1);
    std::atomic<bool> done{false};
    std::thread notifier([&] {
      int64_t ms = 100;
      while (!done.load(std::memory_order_acquire)) {
        sub.notify_lidar_done(ms);
        ms += 100;
      }
    });
    // Send a few IMU frames then trigger EOF while notifier hammers notify_lidar_done()
    double imu_vals[10] = {0, 0, 0, 1, 0, 0, 0, 0, 0, 9.81};
    bool wrote_ok = true;
    for (int i = 1; i <= 10; ++i)
      wrote_ok &=
          writer.write_frame(ironlark::KIND_IMU, static_cast<int64_t>(i) * 4000000LL, imu_vals, sizeof(imu_vals));
    writer.finish_and_wait(1, 1000);
    ::usleep(10000);
    sub.stop_consumers();
    done.store(true, std::memory_order_release);
    notifier.join();
    sub.stop();
    writer.close_and_unlink();
    tc.check("test_shm_sub_shutdown_race", attached && wrote_ok);
  }

  // 17. ilbag record/play ShmStaticMeta extrinsics bit-exact round-trip
  {
    fs::path ilbag_bin = root / "tools/ilbag";
    if (!fs::is_regular_file(ilbag_bin)) {
      tc.check("test_ilbag_extrinsics_roundtrip", false, "missing tools/ilbag");
    } else {
      fs::path bag_dir = fs::temp_directory_path() / ("ilbag-rt-" + std::to_string(getpid()));
      std::error_code ec;
      fs::remove_all(bag_dir, ec);
      std::string shm_rec = "/ironlark-ilbag-rec-" + std::to_string(getpid());
      std::string shm_ply = "/ironlark-ilbag-ply-" + std::to_string(getpid());
      ironlark::ShmStaticMeta orig{};
      orig.imu_t[0] = 0.01;
      orig.imu_t[2] = 0.012;
      orig.imu_q[3] = 1.0;
      orig.imu_acc_noise = 0.03;
      orig.imu_gyro_noise = 0.002;
      orig.imu_rate_hz = 250.0;
      orig.lidar_t[0] = 0.05;
      orig.lidar_t[1] = -0.02;
      orig.lidar_t[2] = 0.083;
      orig.lidar_q[1] = 0.1;
      orig.lidar_q[3] = std::sqrt(1.0 - 0.01);
      orig.lidar_noise = 0.02;
      orig.lidar_rate_hz = 10.0;
      orig.lidar_layers = 32;
      orig.lidar_horiz_res = 900;
      orig.cam_t[0] = 0.12;
      orig.cam_t[2] = -0.012;
      orig.cam_q[3] = 1.0;
      orig.cam_opt_q[0] = -0.5;
      orig.cam_opt_q[1] = 0.5;
      orig.cam_opt_q[2] = -0.5;
      orig.cam_opt_q[3] = 0.5;
      orig.cam_fov = 1.570796;
      orig.cam_rate_hz = 50.0;
      orig.cam_width = 640;
      orig.cam_height = 480;
      orig.step_ms = 2;
      const char *sj = "{\"ok\":true}";
      orig.sensors_json_len = static_cast<uint32_t>(std::strlen(sj));
      std::memcpy(orig.sensors_json, sj, orig.sensors_json_len + 1);

      bool ok = false;
      try {
        ironlark::ShmWriter w(shm_rec, orig);
        pid_t rpid = ::fork();
        if (rpid == 0) {
          ::execl(ilbag_bin.c_str(), ilbag_bin.c_str(), "record", shm_rec.c_str(), bag_dir.c_str(), nullptr);
          ::_exit(127);
        }
        for (int i = 0; i < 400 && w.active_reader_count() < 1; ++i)
          ::usleep(5000);
        uint64_t dummy = 42;
        w.write_frame(ironlark::KIND_CLOCK, 4000000LL, &dummy, sizeof(dummy));
        w.finish_and_wait(1, 5000);
        int st = 0;
        ::waitpid(rpid, &st, 0);
        w.close_and_unlink();

        if (WIFEXITED(st) && WEXITSTATUS(st) == 0) {
          pid_t ppid = ::fork();
          if (ppid == 0) {
            ::execl(ilbag_bin.c_str(), ilbag_bin.c_str(), "play", bag_dir.c_str(), "--shm", shm_ply.c_str(),
                    "--wait-readers", "1", nullptr);
            ::_exit(127);
          }
          ironlark::ShmReader rdr;
          if (rdr.attach(shm_ply, true, 5000)) {
            ironlark::ShmStaticMeta got = rdr.meta();
            while (rdr.read_next(500, [](const ironlark::WireHeader &, auto &&) {}) ==
                   ironlark::ShmReader::ReadStatus::Ok) {
            }
            rdr.detach();
            ok = (std::memcmp(&orig, &got, offsetof(ironlark::ShmStaticMeta, sensors_json_len)) == 0 &&
                  got.sensors_json_len == orig.sensors_json_len &&
                  std::memcmp(got.sensors_json, orig.sensors_json, orig.sensors_json_len) == 0);
          }
          ::waitpid(ppid, &st, 0);
        }
      } catch (...) {
        ok = false;
      }
      fs::remove_all(bag_dir, ec);
      tc.check("test_ilbag_extrinsics_roundtrip", ok);
    }
  }
}

// ============================================================================
// 3. Microbenchmark Latency & Hot-Path Heap Allocation Suite
// ============================================================================

struct KernelSample {
  double us = 0.0;
  int64_t alloc_count = 0;
  int64_t alloc_bytes = 0;
};

struct BenchMetrics {
  KernelSample occ_update;
  KernelSample occ_inflate;
  KernelSample map_clear2d;
  KernelSample occ_slice2d;
  KernelSample occ_frontiers;
  KernelSample astar_shortcut;
  KernelSample lio_icp;
  KernelSample traj_build;
};

BenchMetrics run_microbenchmarks() {
  BenchMetrics bm;
  auto bench = [](int warmup, int iters, auto &&fn) -> KernelSample {
#ifndef IRONLARK_SANITIZED
    g_track_allocs = false;
#endif
    for (int i = 0; i < warmup; ++i)
      fn();
    std::vector<double> samples;
    samples.reserve(static_cast<size_t>(iters));
    for (int i = 0; i < iters; ++i) {
      double t0 = now_us();
      fn();
      samples.push_back(now_us() - t0);
    }
    KernelSample ks;
    ks.us = median(samples);
#ifndef IRONLARK_SANITIZED
    // Measure exact steady-state heap allocations per call (max of 3 post-warmup calls).
    for (int i = 0; i < 3; ++i) {
      g_alloc_count = 0;
      g_alloc_bytes = 0;
      std::atomic_signal_fence(std::memory_order_seq_cst);
      g_track_allocs = true;
      std::atomic_signal_fence(std::memory_order_seq_cst);
      fn();
      std::atomic_signal_fence(std::memory_order_seq_cst);
      g_track_allocs = false;
      std::atomic_signal_fence(std::memory_order_seq_cst);
      ks.alloc_count = std::max(ks.alloc_count, g_alloc_count);
      ks.alloc_bytes = std::max(ks.alloc_bytes, g_alloc_bytes);
    }
#endif
    return ks;
  };

  // Realistic 10,000-pt body-frame LiDAR scan + full 168x168x14 OccupancyMap
  std::vector<double> scan10k(10000 * 3);
  for (int i = 0; i < 10000; ++i) {
    double az = (i % 400) * kernels::kTau / 400.0;
    double el = ((i / 400) - 5) * 0.035;
    double r = 12.0 + 4.0 * std::sin(az * 3.0);
    scan10k[i * 3 + 0] = r * std::cos(el) * std::cos(az);
    scan10k[i * 3 + 1] = r * std::cos(el) * std::sin(az);
    scan10k[i * 3 + 2] = r * std::sin(el);
  }

  nav::OccupancyMap occ;
  Mat3 I = kernels::mat3_eye();
  Vec3 p0 = {0.0, 0.0, 2.2};
  bm.occ_update = bench(2, 11, [&] { occ.update_body({0.0, 0.0, 2.283}, I, p0, scan10k.data(), 10000, 3, 26.0, 4); });

  bm.occ_inflate = bench(2, 11, [&] {
    occ.inflate_dirty = true;
    (void)occ.inflated_obstacles();
  });

  std::vector<double> c2d(static_cast<size_t>(occ.nx) * occ.ny);
  bm.map_clear2d = bench(
      2, 11, [&] { kernels::map_clear2d(occ.grid.data(), occ.nx, occ.ny, occ.nz, 3, 7, occ.resolution, c2d.data()); });

  std::vector<uint8_t> slice;
  bm.occ_slice2d = bench(2, 11, [&] { occ.slice_2d(1.1, 3.2, slice); });

  nav::Bounds3D eb{-15.0, 15.0, -15.0, 15.0, 1.5, 3.0};
  bm.occ_frontiers = bench(2, 11, [&] {
    auto f = occ.frontiers(eb, p0);
    (void)f.size();
  });

  // 3D A* + LOS shortcut across a 20m obstacle-strewn corridor
  nav::OccupancyMap occ_plan;
  std::fill(occ_plan.grid.begin(), occ_plan.grid.end(), -2.0f);
  for (int y = -10; y <= 10; ++y) {
    if (std::abs(y) > 4) continue;
    int ix, iy, iz;
    occ_plan.world_to_idx({0.0, y * 0.5, 2.2}, ix, iy, iz);
    for (int z = 0; z < occ_plan.nz; ++z)
      occ_plan.grid[occ_plan.flat_idx(ix, iy, z)] = 3.0f;
  }
  occ_plan.inflate_dirty = true;
  (void)occ_plan.inflated_obstacles();

  std::vector<Vec3> planned_path;
  bm.astar_shortcut = bench(2, 11, [&] {
    planned_path = nav::plan_path(occ_plan, {-10.0, 0.0, 2.2}, {10.0, 0.0, 2.2}, {2.0, 2.45}, false, 1.35, 7500);
  });

  traj::MapView view(occ_plan);
  (void)view.clear2d();
  traj::Limits lim;
  traj::State st0{{-10.0, 0.0, 2.2}, {0, 0, 0}, {0, 0, 0}, 0.0, 0.0};
  bm.traj_build = bench(2, 11, [&] {
    auto tr = traj::build(planned_path, st0, &view, lim, 10.0, false);
    (void)tr;
  });

  // LIO ICP benchmark (moving scans with realistic 10 Hz displacement & yaw perturbation)
  auto room = make_synthetic_room_cloud();
  int n_room = static_cast<int>(room.size() / 3);
  constexpr int kPoses = 8;
  std::vector<std::vector<double>> moving_scans(kPoses, std::vector<double>(room.size()));
  std::vector<Mat3> moving_priors(kPoses);
  for (int k = 0; k < kPoses; ++k) {
    double ang = k * kernels::kTau / kPoses;
    Vec3 pt = {0.22 * std::cos(ang), 0.18 * std::sin(ang), 1.5 + 0.04 * std::sin(ang)};
    double yaw = 0.03 * std::sin(ang);
    render_room_scan(room, pt, yaw, moving_scans[k]);
    moving_priors[k] = kernels::rodrigues({0.0, 0.0, yaw - 0.008});
  }
  nav::LidarInertialOdometry lio({0.22, 0.0, 1.5});
  double t_s = 1.0;
  // Advance past the initial 20-scan bootstrap keyframe window so we measure steady-state 10 Hz moving ICP.
  for (int k = 0; k < 21; ++k) {
    int pi = k % kPoses;
    lio.on_lidar(t_s, moving_scans[pi].data(), n_room, moving_priors[pi]);
    t_s += 0.1;
  }
  int bm_pose = 21;
  bm.lio_icp = bench(2, 11, [&] {
    int pi = (bm_pose++) % kPoses;
    lio.on_lidar(t_s, moving_scans[pi].data(), n_room, moving_priors[pi]);
    t_s += 0.1;
  });

  return bm;
}

// ============================================================================
// 4. Flight Gate Runner (Parallel Local or Single-World CI Matrix)
//    Monitors ironlark-autonomy live via /proc (PSS, CPU time, threads, FDs).
// ============================================================================

struct AutonomyProcStats {
  int64_t peak_pss_kb = 0;
  double cpu_s = 0.0;
  int64_t max_threads = 0;
  int64_t max_fds = 0;
};

pid_t find_descendant_autonomy(pid_t root_pid) {
  DIR *d = opendir("/proc");
  if (!d) return -1;
  std::map<pid_t, pid_t> ppid_of;
  std::vector<pid_t> candidates;
  while (auto *ent = readdir(d)) {
    if (ent->d_name[0] < '0' || ent->d_name[0] > '9') continue;
    pid_t p = static_cast<pid_t>(std::atoi(ent->d_name));
    std::string st = read_file(std::string("/proc/") + ent->d_name + "/stat");
    auto rparen = st.rfind(')');
    if (rparen == std::string::npos || rparen + 2 >= st.size()) continue;
    char state = 0;
    int ppid = 0;
    if (std::sscanf(st.c_str() + rparen + 2, "%c %d", &state, &ppid) == 2) {
      ppid_of[p] = static_cast<pid_t>(ppid);
      std::string comm = read_file(std::string("/proc/") + ent->d_name + "/comm");
      // TASK_COMM_LEN=16 truncates "ironlark-autonomy" to "ironlark-autono".
      if (comm.rfind("ironlark-autono", 0) == 0) candidates.push_back(p);
    }
  }
  closedir(d);

  for (pid_t p : candidates) {
    pid_t cur = p;
    for (int hop = 0; hop < 16 && cur > 1; ++hop) {
      if (cur == root_pid) return p;
      auto it = ppid_of.find(cur);
      if (it == ppid_of.end() || it->second == cur) break;
      cur = it->second;
    }
  }
  return -1;
}

bool sample_autonomy_pid(pid_t p, AutonomyProcStats &acc) {
  static const double clk_tck = static_cast<double>(std::max<long>(1, ::sysconf(_SC_CLK_TCK)));
  std::string pdir = "/proc/" + std::to_string(p);
  std::string stat = read_file(pdir + "/stat");
  if (stat.empty()) return false;
  if (auto rparen = stat.rfind(')'); rparen != std::string::npos && rparen + 2 < stat.size()) {
    unsigned long long utime = 0, stime = 0;
    if (std::sscanf(stat.c_str() + rparen + 2, "%*c %*d %*d %*d %*d %*d %*u %*lu %*lu %*lu %*lu %llu %llu", &utime,
                    &stime) == 2) {
      acc.cpu_s = std::max(acc.cpu_s, static_cast<double>(utime + stime) / clk_tck);
    }
  }
  std::string smaps = read_file(pdir + "/smaps_rollup");
  if (auto pos = smaps.find("Pss:"); pos != std::string::npos) {
    acc.peak_pss_kb = std::max<int64_t>(acc.peak_pss_kb, std::strtoll(smaps.c_str() + pos + 4, nullptr, 10));
  }
  std::string status = read_file(pdir + "/status");
  if (auto pos = status.find("Threads:"); pos != std::string::npos) {
    acc.max_threads = std::max<int64_t>(acc.max_threads, std::strtoll(status.c_str() + pos + 8, nullptr, 10));
  }
  if (DIR *fd_d = opendir((pdir + "/fd").c_str())) {
    int64_t fds = 0;
    while (auto *e = readdir(fd_d)) {
      if (e->d_name[0] != '.') ++fds;
    }
    closedir(fd_d);
    acc.max_fds = std::max(acc.max_fds, fds);
  }
  return true;
}

struct FlightCase {
  std::string key;
  std::string world;
  int seed;
};

struct FlightOutcome {
  std::string key;
  bool ok = false;
  std::string run_dir;
  std::string error;
  json::Value result;
  json::Value report;
  AutonomyProcStats proc;
};

FlightOutcome run_one_flight(const fs::path &root, const FlightCase &fc, int instance) {
  FlightOutcome out;
  out.key = fc.key;
  fs::path log_path = fs::temp_directory_path() / ("il-gate-" + fc.key + "-" + std::to_string(getpid()) + ".log");
  std::string il_bin = (root / "ironlark").string();
  std::string seed_str = std::to_string(fc.seed);
  std::string inst_str = std::to_string(instance);

  pid_t child = ::fork();
  if (child == 0) {
    int fd = ::open(log_path.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
    if (fd >= 0) {
      ::dup2(fd, STDOUT_FILENO);
      ::dup2(fd, STDERR_FILENO);
      ::close(fd);
    }
    ::setenv("IRONLARK_NO_PACING", "1", 1);
    ::setenv("IRONLARK_NO_WINDOW", "1", 1);
    char *const argv_list[] = {
        const_cast<char *>(il_bin.c_str()),
        const_cast<char *>("check"),
        const_cast<char *>("--world"),
        const_cast<char *>(fc.world.c_str()),
        const_cast<char *>("--seed"),
        const_cast<char *>(seed_str.c_str()),
        const_cast<char *>("--instance"),
        const_cast<char *>(inst_str.c_str()),
        nullptr,
    };
    ::execv(il_bin.c_str(), argv_list);
    ::_exit(127);
  }

  int rc = -1;
  if (child > 0) {
    int st = 0;
    pid_t autonomy_pid = -1;
    bool autonomy_done = false;
    for (;;) {
      pid_t w = ::waitpid(child, &st, WNOHANG);
      if (w == child) {
        rc = WIFEXITED(st) ? WEXITSTATUS(st) : 128 + WTERMSIG(st);
        break;
      }
      if (w < 0) break;
      if (!autonomy_done) {
        if (autonomy_pid <= 0) {
          autonomy_pid = find_descendant_autonomy(child);
        }
        if (autonomy_pid > 0 && !sample_autonomy_pid(autonomy_pid, out.proc)) {
          autonomy_done = true;
        }
      }
      ::usleep(100000);
    }
  }
  std::string log = read_file(log_path);
  auto pos = log.find("Run folder: ");
  if (pos != std::string::npos) {
    auto eol = log.find('\n', pos);
    out.run_dir = log.substr(pos + 12, (eol == std::string::npos ? log.size() : eol) - (pos + 12));
    while (!out.run_dir.empty() && (out.run_dir.back() == '\r' || out.run_dir.back() == ' '))
      out.run_dir.pop_back();
  }
  if (rc != 0 || out.run_dir.empty()) {
    out.error = "flight exited rc=" + std::to_string(rc) + " run=" + out.run_dir + " log=" + log_path.string();
    auto print_tail = [](const char *tag, const std::string &txt) {
      if (txt.empty()) return;
      std::printf("  --- %s (tail) ---\n", tag);
      size_t start = txt.size() > 2000 ? txt.size() - 2000 : 0;
      std::fwrite(txt.data() + start, 1, txt.size() - start, stdout);
      if (txt.back() != '\n') std::putchar('\n');
    };
    print_tail("flight.log", log);
    if (!out.run_dir.empty()) {
      print_tail("webots.log", read_file(fs::path(out.run_dir) / "webots.log"));
      print_tail("sitl.log", read_file(fs::path(out.run_dir) / "sitl.log"));
    }
    return out;
  }
  try {
    out.result = json::parse(read_file(fs::path(out.run_dir) / "result.json"));
    out.report = json::parse(read_file(fs::path(out.run_dir) / "autonomy_report.json"));
    out.ok = out.result.at("passed").as_bool() && out.report.at("passed").as_bool();
    if (!out.ok) out.error = "mission/report passed=false";
  } catch (const std::exception &ex) {
    out.error = std::string("failed to read flight reports: ") + ex.what();
  }
  std::error_code ec;
  fs::remove(log_path, ec);
  return out;
}

static constexpr const char *kActiveElfTargets[] = {
    "autonomy/ironlark-autonomy",
    "tools/ilbag",
    "controllers/flight_bridge/flight_bridge.wbplugin.so",
    "controllers/flight_observer/flight_observer.wbplugin.so",
};

bool is_active_elf_target(std::string_view rel) {
  for (const char *t : kActiveElfTargets)
    if (rel == t) return true;
  return false;
}

void check_monotone_obj(const json::Value &base, const json::Value &head, const std::string &prefix, int &checked,
                        std::vector<std::string> &violations) {
  if (!base.is_obj() || !head.is_obj()) {
    violations.push_back(prefix + ": expected JSON object");
    return;
  }
  for (const auto &[k, bv] : base.as_obj()) {
    std::string path = prefix.empty() ? k : (prefix + "." + k);
    if (!head.has(k)) {
      if (prefix == "elf" && !is_active_elf_target(k)) continue;  // retired binary removed from build.sh
      violations.push_back(path + ": deleted existing budget key");
      continue;
    }
    const json::Value &hv = head.at(k);
    if (bv.is_obj()) {
      check_monotone_obj(bv, hv, path, checked, violations);
    } else if (bv.is_num()) {
      if (!hv.is_num()) {
        violations.push_back(path + ": expected numeric budget value");
        continue;
      }
      ++checked;
      bool is_floor = (k.size() >= 4 && k.compare(k.size() - 4, 4, "_min") == 0);
      if (is_floor) {
        if (hv.as_num() < bv.as_num() - 1e-9) {
          char buf[256];
          std::snprintf(buf, sizeof(buf), "%s: floor lowered (%.4f -> %.4f)", path.c_str(), bv.as_num(), hv.as_num());
          violations.emplace_back(buf);
        }
      } else {
        if (hv.as_num() > bv.as_num() + 1e-9) {
          char buf[256];
          std::snprintf(buf, sizeof(buf), "%s: ceiling loosened (%.4f -> %.4f)", path.c_str(), bv.as_num(),
                        hv.as_num());
          violations.emplace_back(buf);
        }
      }
    }
  }
}

static constexpr const char *kBannedAutonomyTokens[] = {
    "ground_truth", "world-obstacles", "sim-meta", "imu_get_quaternion", "InertialUnit", "KIND_TRUTH",
    "KIND_CLOCK",   "SIM_GPS",         "5762",
};

void check_autonomy_firewall_text(const std::string &rel, const std::string &stripped_txt,
                                  std::vector<std::string> &violations) {
  for (const char *needle : kBannedAutonomyTokens) {
    if (stripped_txt.find(needle) != std::string::npos) {
      violations.push_back(rel + " contains banned '" + needle + "'");
    }
  }
}

int run_verify_checks() {
  std::printf("=== Planted-Fault Gate Self-Verification (--verify-checks) ===\n");
  TestCtx tc;

  // 1. Monotone ratchet must catch loosened ceiling, lowered floor, AND numeric->string type downgrade
  {
    json::Value base = json::parse(
        "{\"elf\":{\"tools/"
        "ilbag\":{\"file_bytes\":100}},\"flights\":{\"m\":{\"min_clearance_m_min\":1.5,\"airborne_s_max\":90}}}");
    json::Value bad = json::parse(
        "{\"elf\":{\"tools/"
        "ilbag\":{\"file_bytes\":101}},\"flights\":{\"m\":{\"min_clearance_m_min\":1.4,\"airborne_s_max\":\"off\"}}}");
    int checked = 0;
    std::vector<std::string> viol;
    check_monotone_obj(base, bad, "", checked, viol);
    tc.check("planted_fault_monotone_ratchet", viol.size() == 3, "caught=" + std::to_string(viol.size()));
  }

  // 2. Truth-isolation firewall must catch every banned token outside comments, ignore comments
  {
    bool all_caught = true;
    for (const char *tok : kBannedAutonomyTokens) {
      std::vector<std::string> v_code, v_cmt;
      check_autonomy_firewall_text("autonomy/x.cpp", strip_comments(std::string("auto s = \"") + tok + "\";", false),
                                   v_code);
      check_autonomy_firewall_text("autonomy/x.cpp", strip_comments(std::string("// never ") + tok + "\n", false),
                                   v_cmt);
      if (v_code.empty() || !v_cmt.empty()) all_caught = false;
    }
    tc.check("planted_fault_truth_firewall", all_caught);
  }

  // 3. Real ShmWriter/ShmReader must reject a torn frame (corrupted ring WireHeader magic / length)
  {
    std::string shm_name = "/ironlark-pf-tear-" + std::to_string(getpid());
    ironlark::ShmStaticMeta meta{};
    bool caught = false;
    try {
      ironlark::ShmWriter writer(shm_name, meta);
      ironlark::ShmReader reader;
      if (reader.attach(shm_name, true, 2000)) {
        uint8_t payload[64]{};
        writer.write_frame(ironlark::KIND_IMU, 1000000LL, payload, sizeof(payload));
        // Corrupt the first WireHeader magic byte directly in shared memory to simulate a torn/corrupt slot
        auto *ring = reinterpret_cast<uint8_t *>(reader.header()) + ironlark::kShmHeaderBytes;
        ring[0] ^= 0xFF;
        auto st = reader.read_next(200, [](const ironlark::WireHeader &, auto &&) {});
        caught = (st == ironlark::ShmReader::ReadStatus::Error);
        reader.detach();
      }
      writer.close_and_unlink();
    } catch (...) {
      caught = false;
    }
    tc.check("planted_fault_shm_corrupt_frame_rejected", caught);
  }

  // 4. Real MavTcpConn parser must reject a 1-bit CRC-flipped packet and recover cleanly on the next valid packet
  {
    int lfd = ::socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    ::setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t alen = sizeof(addr);
    bool caught = false;
    if (lfd >= 0 && ::bind(lfd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) == 0 && ::listen(lfd, 2) == 0 &&
        ::getsockname(lfd, reinterpret_cast<sockaddr *>(&addr), &alen) == 0) {
      int port = ntohs(addr.sin_port);
      std::thread peer([&] {
        int c = ::accept(lfd, nullptr, nullptr);
        if (c >= 0) {
          auto make_hb = [](uint32_t mode, uint8_t seq) {
            mav::WireHeartbeat hb{mode, 2, 3, 128, 4, 3};
            std::vector<uint8_t> pkt(8 + sizeof(hb));
            pkt[0] = 0xFE;
            pkt[1] = sizeof(hb);
            pkt[2] = seq;
            pkt[3] = 1;
            pkt[4] = 1;
            pkt[5] = 0;
            std::memcpy(pkt.data() + 6, &hb, sizeof(hb));
            uint16_t crc = mav::crc16_x25(pkt.data() + 1, 5 + sizeof(hb), 50);
            pkt[6 + sizeof(hb)] = static_cast<uint8_t>(crc & 0xFF);
            pkt[7 + sizeof(hb)] = static_cast<uint8_t>((crc >> 8) & 0xFF);
            return pkt;
          };
          auto bad = make_hb(99, 1);
          bad[7] ^= 0x01;  // flip 1 payload bit
          auto good = make_hb(4, 2);
          ssize_t ign = ::send(c, bad.data(), bad.size(), MSG_NOSIGNAL);
          ign = ::send(c, good.data(), good.size(), MSG_NOSIGNAL);
          (void)ign;
          ::close(c);
        }
      });
      mav::MavTcpConn conn;
      mav::MavMsg m{};
      if (conn.connect_endpoint("tcp:127.0.0.1:" + std::to_string(port))) {
        int r = conn.recv_msg(m, 1000);
        // Corrupted mode=99 packet must be skipped; only valid mode=4 packet may surface
        caught = (r == 1 && m.msgid == 0 && m.u.hb.custom_mode == 4);
      }
      conn.close_sock();
      peer.join();
    }
    if (lfd >= 0) ::close(lfd);
    tc.check("planted_fault_mavlink_crc_flip_rejected", caught);
  }

  // 5. Deep JSON nesting & malformed GCS command must throw
  {
    bool json_caught = false, cmd_caught = false;
    try {
      std::string s(64, '[');
      s.append(64, ']');
      (void)json::parse(s);
    } catch (const std::runtime_error &) {
      json_caught = true;
    }
    try {
      (void)gcs::validate_supervisory_command(json::parse("{\"cmd\":\"goto\",\"x\":1}"));
    } catch (const std::runtime_error &) {
      cmd_caught = true;
    }
    tc.check("planted_fault_json_depth_and_gcs_cmd", json_caught && cmd_caught);
  }

  // 6. occ_inflate nz > 64 must not erase obstacles
  {
    std::vector<float> g(4 * 4 * 70, -1.0f);
    g[(1 * 4 + 1) * 70 + 67] = 3.0f;
    std::vector<uint8_t> inf(g.size(), 0);
    int32_t offs[2] = {0, 0};
    kernels::occ_inflate(g.data(), inf.data(), 4, 4, 70, 1, offs, 1);
    tc.check("planted_fault_occ_inflate_nz70", inf[(1 * 4 + 1) * 70 + 67] == 1);
  }

  std::printf("\nverify-checks: %s (%d checks, %d failed)\n", tc.failures == 0 ? "PASS" : "FAIL", tc.checks,
              tc.failures);
  return tc.failures == 0 ? 0 : 1;
}

}  // namespace

int main(int argc, char **argv) {
  auto t0_all = std::chrono::steady_clock::now();
  fs::path root;
  fs::path budget_path;
  fs::path monotone_base;
  bool run_flight = false;
  bool run_recording_smoke = false;
  bool unit_only = false;
  bool verify_checks = false;
  bool ratchet = false;
  bool dump_measured = false;
  bool ci_mode = false;
  std::string single_world;
  int single_seed = 7;
  int max_jobs = 4;

  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--fast") {
      run_flight = false;
      run_recording_smoke = false;
    } else if (a == "--unit-only") {
      unit_only = true;
    } else if (a == "--verify-checks") {
      verify_checks = true;
    } else if (a == "--flight") {
      run_flight = true;
    } else if (a == "--record-smoke") {
      run_recording_smoke = true;
    } else if (a == "--all") {
      run_flight = true;
      run_recording_smoke = true;
    } else if (a == "--ratchet")
      ratchet = true;
    else if (a == "--dump")
      dump_measured = true;
    else if (a == "--ci")
      ci_mode = true;
    else if (a == "--check-monotone" && i + 1 < argc)
      monotone_base = argv[++i];
    else if (a == "--world" && i + 1 < argc) {
      single_world = argv[++i];
      run_flight = true;
    } else if (a == "--seed" && i + 1 < argc)
      single_seed = std::atoi(argv[++i]);
    else if (a == "--jobs" && i + 1 < argc)
      max_jobs = std::max(1, std::atoi(argv[++i]));
    else if (a == "--root" && i + 1 < argc)
      root = argv[++i];
    else if (a == "--budgets" && i + 1 < argc)
      budget_path = argv[++i];
    else {
      std::fprintf(stderr,
                   "Usage: %s [--fast|--unit-only|--verify-checks|--flight|--record-smoke|--all] [--world W --seed S] "
                   "[--jobs N] [--ratchet] [--dump] [--ci] [--check-monotone BASE_JSON]\n",
                   argv[0]);
      return 2;
    }
  }

  if (verify_checks) return run_verify_checks();

  if (root.empty()) {
    char buf[4096];
    ssize_t n = ::readlink("/proc/self/exe", buf, sizeof(buf) - 1);
    if (n > 0) {
      buf[n] = '\0';
      root = fs::path(buf).parent_path().parent_path();
    } else {
      root = fs::current_path();
    }
  }
  if (unit_only) {
    TestCtx tc;
    run_unit_tests_and_fuzzers(tc, root);
    double wall_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0_all).count();
    std::printf("\nironlark-gate (--unit-only): %s (%d checks, %d failed) in %.1f ms\n",
                tc.failures == 0 ? "PASS" : "FAIL", tc.checks, tc.failures, wall_ms);
    return tc.failures == 0 ? 0 : 1;
  }
  if (budget_path.empty()) budget_path = root / "budgets.json";

  json::Value budgets;
  bool has_budgets = fs::is_regular_file(budget_path);
  if (has_budgets) {
    try {
      budgets = json::parse(read_file(budget_path));
    } catch (const std::exception &ex) {
      std::fprintf(stderr, "FAIL: invalid %s: %s\n", budget_path.c_str(), ex.what());
      return 1;
    }
  } else if (!dump_measured) {
    std::fprintf(stderr, "FAIL: missing %s (run with --dump first)\n", budget_path.c_str());
    return 1;
  }

  if (!monotone_base.empty()) {
    try {
      json::Value base_j = json::parse(read_file(monotone_base));
      int checked = 0;
      std::vector<std::string> violations;
      check_monotone_obj(base_j, budgets, "", checked, violations);
      if (violations.empty()) {
        std::printf("monotone-ratchet: PASS (%d budget keys verified monotone vs base)\n", checked);
        return 0;
      }
      for (const auto &v : violations)
        std::fprintf(stderr, "  [FAIL] monotone-ratchet: %s\n", v.c_str());
      std::fprintf(stderr, "monotone-ratchet: FAIL (%zu violation(s) across %d keys)\n", violations.size(), checked);
      return 1;
    } catch (const std::exception &ex) {
      std::fprintf(stderr, "FAIL: monotone check failed: %s\n", ex.what());
      return 1;
    }
  }

  TestCtx tc;

  // ==========================================================================
  // 1. Direct ELF64 Binary, Section, Builder-Leak & DT_NEEDED Gate
  // ==========================================================================
  std::printf("=== 1. ELF64 Binary, Section & DT_NEEDED Gate ===\n");
  const std::vector<std::string> banned_libs = {
      "libpython", "libz.so", "libQt", "libGLU", "librclcpp", "libfastrtps", "librmw", "libController",
  };
  const char *env_user = std::getenv("USER");
  std::string user_home = (env_user && std::strlen(env_user) >= 3) ? (std::string("/home/") + env_user) : "";

  std::map<std::string, ElfMetrics> elf_res;
  const double sz_mul = ci_mode ? 1.08 : 1.0;
  const int64_t small_pad = ci_mode ? 256 : 0;
  for (const char *rel_c : kActiveElfTargets) {
    std::string rel(rel_c);
    ElfMetrics m = inspect_elf64(root / rel);
    elf_res[rel] = m;
    if (!m.ok) {
      tc.check(rel, false, m.error);
      continue;
    }
    if (!user_home.empty()) {
      std::string raw_bin = read_file(root / rel);
      if (raw_bin.find(user_home) != std::string::npos) {
        tc.check(rel + " builder_path_leak", false, "binary leaks " + user_home);
      }
    }
    for (const auto &lib : m.dt_needed) {
      for (const auto &ban : banned_libs) {
        if (lib.find(ban) != std::string::npos) {
          tc.check(rel + " banned DT_NEEDED", false, "found " + lib);
        }
      }
    }
    if (has_budgets && budgets.has("elf") && budgets.at("elf").has(rel)) {
      const auto &b = budgets.at("elf").at(rel);
      tc.check_max_i64(rel + " file_bytes", m.file_bytes,
                       static_cast<int64_t>(std::llround(b.at("file_bytes").as_num() * sz_mul)));
      tc.check_max_i64(rel + " text_bytes", m.text_bytes,
                       static_cast<int64_t>(std::llround(b.at("text_bytes").as_num() * sz_mul)));
      tc.check_max_i64(rel + " eh_frame_bytes", m.eh_frame_bytes,
                       static_cast<int64_t>(std::llround(b.at("eh_frame_bytes").as_num() * sz_mul)) + small_pad);
      tc.check_max_i64(rel + " rela_dyn_bytes", m.rela_dyn_bytes,
                       static_cast<int64_t>(std::llround(b.at("rela_dyn_bytes").as_num() * sz_mul)) + small_pad);
      tc.check_max_i64(rel + " exported_dynsyms", m.exported_dynsyms, b.at("exported_dynsyms").as_i64());
      tc.check_max_i64(rel + " dt_needed_count", static_cast<int64_t>(m.dt_needed.size()),
                       b.at("dt_needed_count").as_i64());
    }
  }

  // ==========================================================================
  // 2. Multi-Threaded Static Boundary & Truth-Isolation Firewall
  // ==========================================================================
  std::printf("=== 2. Static Boundary & Truth-Isolation Firewall ===\n");
  {
    std::vector<fs::path> files;
    auto add_dir = [&](const fs::path &dir) {
      if (!fs::is_directory(dir)) return;
      for (auto it = fs::recursive_directory_iterator(dir); it != fs::recursive_directory_iterator(); ++it) {
        if (it->is_directory() && it->path().filename() == "__pycache__") {
          it.disable_recursion_pending();
          continue;
        }
        if (!it->is_regular_file()) continue;
        auto ext = it->path().extension().string();
        if (ext == ".cpp" || ext == ".hpp" || ext == ".h" || ext == ".py" || ext == ".sh") {
          auto fn = it->path().filename();
          if (fn == "gate.cpp") continue;
          files.push_back(it->path());
        }
      }
    };
    add_dir(root / "autonomy");
    add_dir(root / "controllers");
    add_dir(root / "sensing");
    add_dir(root / "tools");
    files.push_back(root / "ironlark");
    files.push_back(root / "build.sh");

    std::atomic<size_t> next_i{0};
    std::mutex mu;
    std::vector<std::string> violations;

    auto worker = [&] {
      for (;;) {
        size_t i = next_i.fetch_add(1, std::memory_order_relaxed);
        if (i >= files.size()) break;
        const auto &p = files[i];
        std::string rel = fs::relative(p, root).string();
        std::string raw_txt = read_file(p);
        auto ext = p.extension().string();
        bool is_hash = (ext == ".py" || ext == ".sh" || p.filename() == "ironlark");
        std::string txt = strip_comments(raw_txt, is_hash);

        auto forbid = [&](const char *needle) {
          if (txt.find(needle) != std::string::npos) {
            std::lock_guard<std::mutex> lk(mu);
            violations.push_back(rel + " contains banned '" + needle + "'");
          }
        };
        auto forbid_raw = [&](const std::string &needle, const char *tag) {
          if (!needle.empty() && raw_txt.find(needle) != std::string::npos) {
            std::lock_guard<std::mutex> lk(mu);
            violations.push_back(rel + " " + tag);
          }
        };
        if (!user_home.empty()) forbid_raw(user_home, "leaks personal HOME path");
        forbid_raw(std::string("-----BEGIN ") + "OPENSSH PRIVATE KEY-----", "leaks SSH private key");
        forbid_raw(std::string("sk-") + "ant-api03-", "leaks API token");
        forbid_raw(std::string("ghp") + "_", "leaks GitHub token");

        // Truth-isolation firewall inside autonomy/: NEVER touch ground truth or world obstacle oracle
        if (rel.rfind("autonomy/", 0) == 0) {
          std::vector<std::string> local_v;
          check_autonomy_firewall_text(rel, txt, local_v);
          if (!local_v.empty()) {
            std::lock_guard<std::mutex> lk(mu);
            violations.insert(violations.end(), local_v.begin(), local_v.end());
          }
        }
        // Global zero-legacy-bloat firewall
        forbid("Dockerfile");
        forbid("docker run");
        forbid("docker build");
        forbid("import pymavlink");
        forbid("from pymavlink");
        forbid("rclpy");
        forbid("flight_observer.py");
        forbid("flight_bridge.py");
        forbid("_native.so");
        forbid("_shm_sub.so");
        forbid("scipy");
      }
    };

    unsigned nth = std::max(1u, std::min(8u, std::thread::hardware_concurrency()));
    std::vector<std::thread> pool;
    for (unsigned t = 0; t < nth; ++t)
      pool.emplace_back(worker);
    for (auto &th : pool)
      th.join();

    // Ensure dead directories/files stay gone
    for (const char *dead : {"docker", "ros", "autonomy/mission.py", "autonomy/Makefile",
                             "controllers/flight_bridge/Makefile", "controllers/flight_observer/Makefile"}) {
      if (fs::exists(root / dead)) violations.push_back(std::string("dead path reappeared: ") + dead);
    }

    if (violations.empty()) {
      tc.check("static_firewall_lexer (" + std::to_string(files.size()) + " files)", true, "0 violations");
    } else {
      for (const auto &v : violations)
        tc.check("static_firewall", false, v);
    }
    int sh_rc = run_cmd_argv({"bash", "-n", (root / "build.sh").string()});
    tc.check("shell_syntax_build_sh", sh_rc == 0);
  }

  // ==========================================================================
  // 3. Unit Tests + Concurrency Fuzzers
  // ==========================================================================
  run_unit_tests_and_fuzzers(tc, root);

  // ==========================================================================
  // 4. Microbenchmark Latency & Hot-Path Allocation Gate
  // ==========================================================================
  std::printf("=== 4. Microbenchmark Latency (median us) & Heap Alloc Gate ===\n");
  BenchMetrics bm = run_microbenchmarks();
  const double bench_mul = ci_mode ? 1.75 : 1.0;
  auto check_bm = [&](const std::string &name, const KernelSample &ks) {
    std::string tk = name + "_us";
    if (has_budgets && budgets.has("bench") && budgets.at("bench").has(tk)) {
      tc.check_max_dbl("bench " + tk, ks.us, budgets.at("bench").at(tk).as_num() * bench_mul);
    } else {
      std::printf("  [info] %-46s %.1f us\n", ("bench " + tk).c_str(), ks.us);
    }
    std::string ck = name + "_count";
    std::string bk = name + "_bytes";
    if (has_budgets && budgets.has("allocs") && budgets.at("allocs").has(ck)) {
      tc.check_max_i64("alloc " + ck, ks.alloc_count, budgets.at("allocs").at(ck).as_i64());
      if (budgets.at("allocs").has(bk)) {
        tc.check_max_i64("alloc " + bk, ks.alloc_bytes, budgets.at("allocs").at(bk).as_i64());
      }
    } else {
      std::printf("  [info] %-46s count=%lld bytes=%lld\n", ("alloc " + name).c_str(),
                  static_cast<long long>(ks.alloc_count), static_cast<long long>(ks.alloc_bytes));
    }
  };
  check_bm("occ_update", bm.occ_update);
  check_bm("occ_inflate", bm.occ_inflate);
  check_bm("map_clear2d", bm.map_clear2d);
  check_bm("occ_slice2d", bm.occ_slice2d);
  check_bm("occ_frontiers", bm.occ_frontiers);
  check_bm("astar_shortcut", bm.astar_shortcut);
  check_bm("lio_icp", bm.lio_icp);
  check_bm("traj_build", bm.traj_build);

  // ==========================================================================
  // 5. Optional Recording + Bit-Exact Replay Smoke (--record-smoke / --all)
  // ==========================================================================
  if (run_recording_smoke) {
    std::printf("=== 5. Recording + Calibration + Bit-Exact Replay Smoke ===\n");
    fs::path log_p = fs::temp_directory_path() / ("il-gate-rec-" + std::to_string(getpid()) + ".log");
    const std::string il = (root / "ironlark").string();
    int rc1 = run_cmd_argv({il, "check", "--world", "empty", "--record"}, log_p, {{"IRONLARK_NO_WINDOW", "1"}});
    std::string log = read_file(log_p);
    std::string run_dir;
    if (auto pos = log.find("Run folder: "); pos != std::string::npos) {
      auto eol = log.find('\n', pos);
      run_dir = log.substr(pos + 12, (eol == std::string::npos ? log.size() : eol) - (pos + 12));
    }
    tc.check("flight_empty_record", rc1 == 0 && !run_dir.empty(), run_dir);
    if (rc1 == 0 && !run_dir.empty()) {
      int rc2 = run_cmd_argv({il, "check-recording", run_dir});
      int rc3 = run_cmd_argv({il, "check-replay", run_dir});
      tc.check("check_recording_sensor_calibration", rc2 == 0);
      tc.check("check_replay_sha256_bitexact", rc3 == 0);
    }
    std::error_code ec;
    fs::remove(log_p, ec);
  }

  // ==========================================================================
  // 6. Optional Autonomous Flight Zero-Regression Suite (--flight / --all)
  // ==========================================================================
  std::map<std::string, FlightOutcome> flight_outcomes;
  if (run_flight) {
    std::vector<FlightCase> cases;
    if (!single_world.empty()) {
      cases.push_back({single_world + "_s" + std::to_string(single_seed), single_world, single_seed});
    } else {
      cases = {
          {"mission_s7", "mission", 7}, {"mission_s11", "mission", 11}, {"warehouse_s7", "warehouse", 7},
          {"canyon_s7", "canyon", 7},   {"compound_s7", "compound", 7},
      };
    }
    std::printf("=== 6. Autonomous Flight Suite (%zu worlds, max_jobs=%d) ===\n", cases.size(), max_jobs);
    std::atomic<size_t> next_c{0};
    std::mutex out_mu;
    int workers = std::min(max_jobs, static_cast<int>(cases.size()));
    std::vector<std::thread> pool;
    for (int w = 0; w < workers; ++w) {
      int inst = w + 1;
      pool.emplace_back([&, inst] {
        for (;;) {
          size_t idx = next_c.fetch_add(1, std::memory_order_relaxed);
          if (idx >= cases.size()) break;
          FlightOutcome fo = run_one_flight(root, cases[idx], inst);
          std::lock_guard<std::mutex> lk(out_mu);
          flight_outcomes[fo.key] = std::move(fo);
        }
      });
    }
    for (auto &th : pool)
      th.join();

    for (const auto &fc : cases) {
      const auto &fo = flight_outcomes.at(fc.key);
      if (!fo.ok) {
        tc.check("flight " + fc.key, false, fo.error);
        continue;
      }
      const auto &meas = fo.result.at("measurements");
      const auto &mot = fo.result.at("motion");
      const auto &tim = fo.report.at("timing");

      // Hard-zero safety invariants (never loosened)
      tc.check_max_i64(fc.key + " airborne_contacts", mot.at("airborne_contacts").as_i64(), 0);
      tc.check_max_i64(fc.key + " stop_reversals_max", mot.at("stop_reversals_max").as_i64(), 0);
      tc.check_max_i64(fc.key + " stall_recoveries", mot.at("stall_recoveries").as_i64(), 0);
      tc.check_max_i64(fc.key + " unsynced_scans", mot.at("unsynced_scans").as_i64(), 0);
      tc.check_min_dbl(fc.key + " ekf_source_switches", meas.at("ekf_source_switches").as_num(), 2.0);

      if (!has_budgets || !budgets.has("flights") || !budgets.at("flights").has(fc.key)) {
        std::printf(
            "  [info] %s: air=%.1fs spd=%.2f clr=%.2fm lio=%.3fm ekf2=%.3fm roll95=%.1f pitch95=%.1f plan95=%.4fs "
            "vol=%.0f pss=%lldKB cpu=%.2fs thr=%lld fd=%lld\n",
            fc.key.c_str(), mot.at("airborne_s").as_num(), mot.at("speed_moving_mean").as_num(),
            mot.at("min_clearance_m").as_num(), meas.at("lio_rmse_m").as_num(), mot.at("src2_ekf_pos_err_p95").as_num(),
            mot.at("roll_rate_p95_dps").as_num(), mot.at("pitch_rate_p95_dps").as_num(), tim.at("plan_s_p95").as_num(),
            meas.at("interior_free_volume_m3").as_num(), static_cast<long long>(fo.proc.peak_pss_kb), fo.proc.cpu_s,
            static_cast<long long>(fo.proc.max_threads), static_cast<long long>(fo.proc.max_fds));
        continue;
      }
      const auto &fb = budgets.at("flights").at(fc.key);
      const double lat_mul = ci_mode ? 1.6 : 1.0;
      enum Src : uint8_t { Mot, Meas, Tim };
      struct FlightMetric {
        const char *name;
        const char *bkey;
        Src src;
        bool is_min;
        bool scale_lat;
      };
      static constexpr FlightMetric kFlightMetrics[] = {
          {"min_clearance_m", "min_clearance_m_min", Mot, true, false},
          {"min_upright_cos", "min_upright_cos_min", Mot, true, false},
          {"lio_rmse_m", "lio_rmse_m_max", Meas, false, false},
          {"src2_ekf_pos_err_p95", "src2_ekf_pos_err_p95_max", Mot, false, false},
          {"return_home_error_m", "return_home_error_m_max", Meas, false, false},
          {"stop_overshoot_max_m", "stop_overshoot_max_m_max", Mot, false, false},
          {"airborne_s", "airborne_s_max", Mot, false, false},
          {"speed_moving_mean", "speed_moving_mean_min", Mot, true, false},
          {"tilt_p95_deg", "tilt_p95_deg_max", Mot, false, false},
          {"roll_rate_p95_dps", "roll_rate_p95_dps_max", Mot, false, false},
          {"pitch_rate_p95_dps", "pitch_rate_p95_dps_max", Mot, false, false},
          {"yaw_rate_p95_dps", "yaw_rate_p95_dps_max", Mot, false, false},
          {"jerk_xy_p95", "jerk_xy_p95_max", Mot, false, false},
          {"plan_s_p95", "plan_s_p95_max", Tim, false, true},
          {"plan_s_max", "plan_s_max_max", Tim, false, true},
          {"setpoint_gap_p99_s", "setpoint_gap_p99_s_max", Tim, false, true},
          {"frontiers_visited", "frontiers_visited_min", Meas, true, false},
          {"interior_free_volume_m3", "interior_free_volume_m3_min", Meas, true, false},
      };
      for (const auto &fm : kFlightMetrics) {
        const auto &src_obj = (fm.src == Mot) ? mot : ((fm.src == Meas) ? meas : tim);
        double actual = src_obj.at(fm.name).as_num();
        double lim = fb.at(fm.bkey).as_num() * (fm.scale_lat ? lat_mul : 1.0);
        if (fm.is_min)
          tc.check_min_dbl(fc.key + " " + fm.name, actual, lim);
        else
          tc.check_max_dbl(fc.key + " " + fm.name, actual, lim);
      }
      // Live bare-metal resource ceilings for ironlark-autonomy (RAM, CPU, threads, FDs)
      if (fo.proc.peak_pss_kb <= 0) {
        if (fb.has("autonomy_peak_pss_kb_max"))
          tc.check(fc.key + " autonomy_proc_sampled", false, "failed to observe ironlark-autonomy in /proc");
        continue;
      }
      if (fb.has("autonomy_peak_pss_kb_max"))
        tc.check_max_i64(fc.key + " autonomy_peak_pss_kb", fo.proc.peak_pss_kb,
                         fb.at("autonomy_peak_pss_kb_max").as_i64() + (ci_mode ? 4096 : 0));
      if (fb.has("autonomy_cpu_s_max"))
        tc.check_max_dbl(fc.key + " autonomy_cpu_s", fo.proc.cpu_s,
                         fb.at("autonomy_cpu_s_max").as_num() * (ci_mode ? 1.4 : 1.0));
      if (fb.has("autonomy_max_threads_max"))
        tc.check_max_i64(fc.key + " autonomy_max_threads", fo.proc.max_threads,
                         fb.at("autonomy_max_threads_max").as_i64());
      if (fb.has("autonomy_max_fds_max"))
        tc.check_max_i64(fc.key + " autonomy_max_fds", fo.proc.max_fds,
                         fb.at("autonomy_max_fds_max").as_i64() + (ci_mode ? 2 : 0));
    }
  }

  // ==========================================================================
  // 7. --dump or --ratchet (single candidate budget builder shared by both)
  // ==========================================================================
  if (dump_measured || ratchet) {
#ifdef IRONLARK_SANITIZED
    std::fprintf(stderr, "REFUSED: --dump/--ratchet cannot run under sanitizers (alloc tracking disabled).\n");
    return 1;
#endif
    auto r3 = [](double x) { return std::round(x * 1000.0) / 1000.0; };
    auto r2 = [](double x) { return std::round(x * 100.0) / 100.0; };
    auto r1 = [](double x) { return std::round(x * 10.0) / 10.0; };

    json::Object cand;
    json::Object elf_j;
    for (const auto &[rel, m] : elf_res) {
      if (!m.ok) continue;
      json::Object o;
      o["file_bytes"] = json::Value(m.file_bytes);
      o["text_bytes"] = json::Value(m.text_bytes);
      o["eh_frame_bytes"] = json::Value(m.eh_frame_bytes);
      o["rela_dyn_bytes"] = json::Value(m.rela_dyn_bytes);
      o["exported_dynsyms"] = json::Value(m.exported_dynsyms);
      o["dt_needed_count"] = json::Value(static_cast<int64_t>(m.dt_needed.size()));
      elf_j[rel] = json::Value(std::move(o));
    }
    cand["elf"] = json::Value(std::move(elf_j));

    const std::pair<const char *, const KernelSample *> kBenchItems[] = {
        {"occ_update", &bm.occ_update},   {"occ_inflate", &bm.occ_inflate},     {"map_clear2d", &bm.map_clear2d},
        {"occ_slice2d", &bm.occ_slice2d}, {"occ_frontiers", &bm.occ_frontiers}, {"astar_shortcut", &bm.astar_shortcut},
        {"lio_icp", &bm.lio_icp},         {"traj_build", &bm.traj_build},
    };
    json::Object bj, aj;
    for (const auto &[name, ks] : kBenchItems) {
      bj[std::string(name) + "_us"] = json::Value(r1(ks->us * 1.45));
      aj[std::string(name) + "_count"] = json::Value(ks->alloc_count);
      aj[std::string(name) + "_bytes"] = json::Value(ks->alloc_bytes);
    }
    cand["bench"] = json::Value(std::move(bj));
    cand["allocs"] = json::Value(std::move(aj));

    if (!flight_outcomes.empty()) {
      json::Object fj;
      for (const auto &[k, fo] : flight_outcomes) {
        if (!fo.ok) continue;
        const auto &meas = fo.result.at("measurements");
        const auto &mot = fo.result.at("motion");
        const auto &tim = fo.report.at("timing");
        json::Object o;
        o["min_clearance_m_min"] = json::Value(r2(std::max(1.0, mot.at("min_clearance_m").as_num() - 0.15)));
        o["min_upright_cos_min"] = json::Value(r3(std::min(0.975, mot.at("min_upright_cos").as_num() - 0.015)));
        o["lio_rmse_m_max"] = json::Value(r3(std::max(0.08, meas.at("lio_rmse_m").as_num() * 1.5 + 0.02)));
        o["src2_ekf_pos_err_p95_max"] =
            json::Value(r3(std::max(0.18, mot.at("src2_ekf_pos_err_p95").as_num() * 1.4 + 0.03)));
        o["return_home_error_m_max"] =
            json::Value(r3(std::max(0.15, meas.at("return_home_error_m").as_num() * 2.0 + 0.03)));
        o["stop_overshoot_max_m_max"] =
            json::Value(r3(std::max(0.10, mot.at("stop_overshoot_max_m").as_num() * 2.0 + 0.04)));
        o["airborne_s_max"] = json::Value(r1(mot.at("airborne_s").as_num() * 1.18 + 5.0));
        o["speed_moving_mean_min"] = json::Value(r2(mot.at("speed_moving_mean").as_num() * 0.85));
        o["tilt_p95_deg_max"] = json::Value(r2(mot.at("tilt_p95_deg").as_num() + 1.5));
        o["roll_rate_p95_dps_max"] = json::Value(r2(mot.at("roll_rate_p95_dps").as_num() * 1.25 + 1.5));
        o["pitch_rate_p95_dps_max"] = json::Value(r2(mot.at("pitch_rate_p95_dps").as_num() * 1.25 + 1.5));
        o["yaw_rate_p95_dps_max"] = json::Value(r2(mot.at("yaw_rate_p95_dps").as_num() * 1.15 + 1.5));
        o["jerk_xy_p95_max"] = json::Value(r2(mot.at("jerk_xy_p95").as_num() * 1.25 + 0.3));
        o["plan_s_p95_max"] = json::Value(r3(std::max(0.015, tim.at("plan_s_p95").as_num() * 2.5)));
        o["plan_s_max_max"] = json::Value(r3(std::max(0.040, tim.at("plan_s_max").as_num() * 2.5)));
        o["setpoint_gap_p99_s_max"] = json::Value(r3(std::max(0.040, tim.at("setpoint_gap_p99_s").as_num() * 1.25)));
        o["frontiers_visited_min"] = json::Value(std::max<int64_t>(1, meas.at("frontiers_visited").as_i64() - 1));
        o["interior_free_volume_m3_min"] = json::Value(r1(meas.at("interior_free_volume_m3").as_num() * 0.85));
        if (fo.proc.peak_pss_kb > 0) {
          o["autonomy_peak_pss_kb_max"] = json::Value(static_cast<int64_t>(std::llround(fo.proc.peak_pss_kb * 1.18)));
          o["autonomy_cpu_s_max"] = json::Value(r2(std::max(1.0, fo.proc.cpu_s * 1.35 + 0.5)));
          o["autonomy_max_threads_max"] = json::Value(fo.proc.max_threads);
          o["autonomy_max_fds_max"] = json::Value(fo.proc.max_fds + 4);
        }
        fj[k] = json::Value(std::move(o));
      }
      cand["flights"] = json::Value(std::move(fj));
    }

    if (dump_measured) {
      std::printf("\n%s\n", json::dump(json::Value(std::move(cand)), 2).c_str());
      return 0;
    }

    if (tc.failures > 0) {
      std::fprintf(stderr, "RATCHET REFUSED: %d check(s) failed — cannot loosen budgets.\n", tc.failures);
      return 1;
    }
    int tightened = 0;
    auto tighten_obj = [&](auto &&self, json::Object &dst, const json::Object &src) -> void {
      for (const auto &[k, sv] : src) {
        if (!dst.count(k)) continue;
        auto &dv = dst[k];
        if (dv.is_obj() && sv.is_obj()) {
          self(self, dv.as_obj_mut(), sv.as_obj());
          continue;
        }
        if (!dv.is_num() || !sv.is_num()) continue;
        bool is_floor = (k.size() >= 4 && k.compare(k.size() - 4, 4, "_min") == 0);
        bool better = is_floor ? (sv.as_num() > dv.as_num() + 1e-6) : (sv.as_num() < dv.as_num() - 1e-6);
        if (!better) continue;
        std::printf("  [ratchet] %s: %.4f -> %.4f\n", k.c_str(), dv.as_num(), sv.as_num());
        dv = sv;
        ++tightened;
      }
    };
    tighten_obj(tighten_obj, budgets.as_obj_mut(), cand);
    if (tightened > 0) {
      fs::path tmp = budget_path;
      tmp += ".tmp";
      std::string js = json::dump(budgets, 2) + "\n";
      bool wrote_ok = false;
      if (FILE *fp = std::fopen(tmp.c_str(), "wb")) {
        bool w1 = (std::fwrite(js.data(), 1, js.size(), fp) == js.size());
        bool w2 = (std::fclose(fp) == 0);
        wrote_ok = (w1 && w2 && std::rename(tmp.c_str(), budget_path.c_str()) == 0);
      }
      if (!wrote_ok) {
        std::fprintf(stderr, "RATCHET ERROR: failed to write %s\n", budget_path.c_str());
        return 1;
      }
      std::printf("RATCHET: tightened %d budget(s) in %s\n", tightened, budget_path.c_str());
    } else {
      std::printf("RATCHET: all budgets already at current floor.\n");
    }
  }

  double wall_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0_all).count();
  std::printf("\nironlark-gate: %s (%d checks, %d failed) in %.1f ms\n", tc.failures == 0 ? "PASS" : "FAIL", tc.checks,
              tc.failures, wall_ms);
  return tc.failures == 0 ? 0 : 1;
}
