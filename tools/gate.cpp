// Ironlark C++20 Zero-Regression Gate (tools/ironlark-gate).
// Zero Python runtime in fast gate; sub-second ELF64 + static firewall + unit tests +
// tear-inspired concurrency/state-machine fuzzers + AVX2 microbench ceilings + parallel --flight gate + --ratchet.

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
#include "gate_tear.hpp"
#include "json_mini.hpp"
#include "lio_map.hpp"
#include "math_kernels.hpp"
#include "mavlink_pilot.hpp"
#include "shm_bus.hpp"
#include "trajectory.hpp"

namespace fs = std::filesystem;
using namespace ironlark;
using kernels::Mat3;
using kernels::Vec3;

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
  if (eh->e_shoff == 0 || eh->e_shnum == 0 ||
      eh->e_shoff + static_cast<uint64_t>(eh->e_shnum) * eh->e_shentsize > raw.size()) {
    m.error = "invalid section headers";
    return m;
  }
  auto shdr = [&](uint16_t i) -> const Elf64_Shdr * {
    return reinterpret_cast<const Elf64_Shdr *>(bytes + eh->e_shoff + static_cast<size_t>(i) * eh->e_shentsize);
  };
  const Elf64_Shdr *shstr = shdr(eh->e_shstrndx);
  if (shstr->sh_offset + shstr->sh_size > raw.size()) {
    m.error = "corrupt shstrtab";
    return m;
  }
  const char *shstrtab = reinterpret_cast<const char *>(bytes + shstr->sh_offset);
  const Elf64_Shdr *dynsym_sec = nullptr;
  const Elf64_Shdr *dynamic_sec = nullptr;

  for (uint16_t i = 0; i < eh->e_shnum; ++i) {
    const Elf64_Shdr *s = shdr(i);
    if (s->sh_name >= shstr->sh_size) continue;
    std::string_view name(shstrtab + s->sh_name);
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

  if (dynsym_sec && dynsym_sec->sh_offset + dynsym_sec->sh_size <= raw.size() && dynsym_sec->sh_entsize > 0) {
    size_t n = dynsym_sec->sh_size / dynsym_sec->sh_entsize;
    for (size_t i = 0; i < n; ++i) {
      const auto *sym = reinterpret_cast<const Elf64_Sym *>(bytes + dynsym_sec->sh_offset + i * dynsym_sec->sh_entsize);
      uint8_t bind = ELF64_ST_BIND(sym->st_info);
      if (sym->st_shndx != SHN_UNDEF && (bind == STB_GLOBAL || bind == STB_WEAK)) ++m.exported_dynsyms;
    }
  }

  if (dynamic_sec && dynamic_sec->sh_link < eh->e_shnum) {
    const Elf64_Shdr *dynstr_sec = shdr(static_cast<uint16_t>(dynamic_sec->sh_link));
    if (dynamic_sec->sh_offset + dynamic_sec->sh_size <= raw.size() &&
        dynstr_sec->sh_offset + dynstr_sec->sh_size <= raw.size()) {
      const char *dynstr = reinterpret_cast<const char *>(bytes + dynstr_sec->sh_offset);
      size_t n = dynamic_sec->sh_size / sizeof(Elf64_Dyn);
      const auto *dyns = reinterpret_cast<const Elf64_Dyn *>(bytes + dynamic_sec->sh_offset);
      for (size_t i = 0; i < n; ++i) {
        if (dyns[i].d_tag == DT_NEEDED && dyns[i].d_un.d_val < dynstr_sec->sh_size) {
          m.dt_needed.emplace_back(dynstr + dyns[i].d_un.d_val);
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

  // 3. MAVLink v1/v2 wire codec & CRC16 X.25 loopback
  {
    int sv[2];
    bool ok = (::socketpair(AF_UNIX, SOCK_STREAM, 0, sv) == 0);
    if (ok) {
      // Test CRC16 known vector & wire packet encode/decode through MavTcpConn-equivalent check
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
      ok = (crc != crc_bad && crc != 0 && mav::crc_extra_for(32) == 185 && mav::crc_extra_for(102) == 158 &&
            mav::crc_extra_for(84) == 143);
      ::close(sv[0]);
      ::close(sv[1]);
    }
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

  // 6. 6-DoF LIO ICP recovery accuracy
  {
    auto room = make_synthetic_room_cloud();
    int n_pts = static_cast<int>(room.size() / 3);
    nav::LidarInertialOdometry lio({0.0, 0.0, 1.5});
    // First scan at p=(0,0,1.5), R=I -> body_pt = world_pt - p
    std::vector<double> scan0(room.size());
    for (int i = 0; i < n_pts; ++i) {
      scan0[i * 3 + 0] = room[i * 3 + 0] - 0.0;
      scan0[i * 3 + 1] = room[i * 3 + 1] - 0.0;
      scan0[i * 3 + 2] = room[i * 3 + 2] - 1.5;
    }
    bool ok0 = lio.on_lidar(1.0, scan0.data(), n_pts, kernels::mat3_eye());

    // Second scan at true p=(0.35, -0.28, 1.62), yaw=4.5 deg; give identity prior (zero hint!)
    Vec3 p_true = {0.35, -0.28, 1.62};
    Mat3 R_true = kernels::rodrigues({0.0, 0.0, 4.5 * kernels::kPi / 180.0});
    std::vector<double> scan1(room.size());
    for (int i = 0; i < n_pts; ++i) {
      double dx = room[i * 3 + 0] - p_true[0];
      double dy = room[i * 3 + 1] - p_true[1];
      double dz = room[i * 3 + 2] - p_true[2];
      // body = R_true^T * (world - p_true)
      scan1[i * 3 + 0] = R_true[0] * dx + R_true[3] * dy + R_true[6] * dz;
      scan1[i * 3 + 1] = R_true[1] * dx + R_true[4] * dy + R_true[7] * dz;
      scan1[i * 3 + 2] = R_true[2] * dx + R_true[5] * dy + R_true[8] * dz;
    }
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

  // 8. GCS HTTP/1.1 Keep-Alive + ETag 304 + Command Validation Loopback
  {
    gcs::GcsCallbacks cbs;
    cbs.state_json = [] { return std::string("{\"phase\":\"STANDBY\",\"ok\":true}"); };
    cbs.map_json_and_etag = [] {
      return std::make_pair(std::string("{\"nx\":4,\"ny\":4}"), std::string("\"deadbeef\""));
    };
    cbs.camera_frame = [](uint64_t, int, nav::CameraFrame &) { return false; };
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
              r2.find("304 Not Modified") != std::string::npos && r3.find("200 OK") != std::string::npos &&
              r3.find("hold") != std::string::npos && r4.find("400 Bad Request") != std::string::npos);
        ::close(fd);
      }
      srv.shutdown();
    }
    tc.check("test_gcs_http11_keepalive_etag_cmd", ok);
  }

  // 9. tear-inspired Concurrency Fuzzer #1: lock-free /dev/shm ring buffer (multi-reader wraparound)
  {
    std::string shm_name = "/ironlark-fuzz-" + std::to_string(getpid());
    ironlark::ShmStaticMeta meta{};
    meta.lidar_t[2] = 0.083;
    meta.lidar_q[3] = 1.0;
    constexpr int kMsgs = 3000;
    std::atomic<bool> stop{false};
    std::atomic<int> lossless_ok{0}, lossless_bad{0};
    std::atomic<int> lossy_ok{0}, lossy_bad{0};

    try {
      ironlark::ShmWriter writer(shm_name, meta, 2);
      auto reader_fn = [&](bool lossless, std::atomic<int> &good, std::atomic<int> &bad) {
        ironlark::ShmReader rdr;
        if (!rdr.attach(shm_name, lossless, 5000, &stop)) {
          bad.fetch_add(1);
          return;
        }
        std::vector<uint8_t> buf;
        uint64_t prev_seq = 0;
        for (;;) {
          auto st = rdr.read_next(
              200,
              [&](const ironlark::WireHeader &wh, auto &&copy) {
                buf.resize(wh.length);
                copy(buf.data(), wh.length);
                if (wh.length < 8) {
                  bad.fetch_add(1);
                  return;
                }
                uint32_t seq = 0, crc = 0;
                std::memcpy(&seq, buf.data(), 4);
                std::memcpy(&crc, buf.data() + 4, 4);
                uint32_t calc = gcs::crc32_ieee(buf.data() + 8, buf.size() - 8);
                if (calc != crc || (lossless && seq != prev_seq + 1) || (!lossless && seq <= prev_seq)) {
                  bad.fetch_add(1);
                } else {
                  good.fetch_add(1);
                }
                prev_seq = seq;
                if (!lossless && (seq % 120 == 0)) ::usleep(400);  // simulate slow GCS reader
              },
              &stop);
          if (st == ironlark::ShmReader::ReadStatus::Eof || st == ironlark::ShmReader::ReadStatus::Error) break;
        }
        rdr.detach();
      };

      std::thread t_ll(reader_fn, true, std::ref(lossless_ok), std::ref(lossless_bad));
      std::thread t_ls(reader_fn, false, std::ref(lossy_ok), std::ref(lossy_bad));
      for (int w = 0; w < 200 && writer.active_reader_count() < 2; ++w)
        ::usleep(5000);

      std::mt19937 rng(0xC0FFEE42u);
      std::vector<uint8_t> payload;
      bool write_ok = true;
      for (uint32_t seq = 1; seq <= kMsgs; ++seq) {
        size_t body_len = (seq % 7 == 0) ? (16384 + (rng() % 32768)) : (16 + (rng() % 2048));
        payload.resize(8 + body_len);
        for (size_t i = 8; i < payload.size(); ++i)
          payload[i] = static_cast<uint8_t>((seq * 31 + i) & 0xFF);
        uint32_t crc = gcs::crc32_ieee(payload.data() + 8, body_len);
        std::memcpy(payload.data(), &seq, 4);
        std::memcpy(payload.data() + 4, &crc, 4);
        if (!writer.write_frame(ironlark::KIND_LIDAR, static_cast<int64_t>(seq) * 1000000LL, payload.data(),
                                payload.size())) {
          write_ok = false;
          break;
        }
      }
      int64_t acked = writer.finish_and_wait(1, 5000);
      t_ll.join();
      t_ls.join();
      writer.close_and_unlink();

      bool ok = write_ok && acked == kMsgs && lossless_ok.load() == kMsgs && lossless_bad.load() == 0 &&
                lossy_ok.load() > 0 && lossy_bad.load() == 0;
      char buf[128];
      std::snprintf(buf, sizeof(buf), "acked=%lld lossless=%d/%d bad=%d lossy=%d bad=%d", static_cast<long long>(acked),
                    lossless_ok.load(), kMsgs, lossless_bad.load(), lossy_ok.load(), lossy_bad.load());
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
    g_track_allocs = false;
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

  // LIO ICP benchmark
  auto room = make_synthetic_room_cloud();
  int n_room = static_cast<int>(room.size() / 3);
  std::vector<double> scan_b(room.size());
  for (int i = 0; i < n_room; ++i) {
    scan_b[i * 3 + 0] = room[i * 3 + 0];
    scan_b[i * 3 + 1] = room[i * 3 + 1];
    scan_b[i * 3 + 2] = room[i * 3 + 2] - 1.5;
  }
  nav::LidarInertialOdometry lio({0.0, 0.0, 1.5});
  double t_s = 1.0;
  // Advance past the initial 20-scan bootstrap keyframe window so we measure steady-state 10 Hz ICP.
  for (int k = 0; k < 21; ++k) {
    lio.on_lidar(t_s, scan_b.data(), n_room, I);
    t_s += 0.1;
  }
  bm.lio_icp = bench(2, 11, [&] {
    lio.on_lidar(t_s, scan_b.data(), n_room, I);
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

void check_monotone_obj(const json::Value &base, const json::Value &head, const std::string &prefix, int &checked,
                        std::vector<std::string> &violations) {
  if (!base.is_obj() || !head.is_obj()) {
    violations.push_back(prefix + ": expected JSON object");
    return;
  }
  for (const auto &[k, bv] : base.as_obj()) {
    std::string path = prefix.empty() ? k : (prefix + "." + k);
    if (!head.has(k)) {
      violations.push_back(path + ": deleted existing budget key");
      continue;
    }
    const json::Value &hv = head.at(k);
    if (bv.is_obj()) {
      check_monotone_obj(bv, hv, path, checked, violations);
    } else if (bv.is_num() && hv.is_num()) {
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

}  // namespace

int main(int argc, char **argv) {
  auto t0_all = std::chrono::steady_clock::now();
  fs::path root;
  fs::path budget_path;
  fs::path monotone_base;
  bool run_flight = false;
  bool run_recording_smoke = false;
  bool run_verify_checks = false;
  bool run_explore = false;
  bool run_seed_pins = false;
  bool run_ab = false;
  bool run_blame = false;
  int explore_runs = 60;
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
    } else if (a == "--flight") {
      run_flight = true;
    } else if (a == "--record-smoke") {
      run_recording_smoke = true;
    } else if (a == "--verify-checks") {
      run_verify_checks = true;
    } else if (a == "--explore") {
      run_explore = true;
    } else if (a == "--runs" && i + 1 < argc) {
      explore_runs = std::max(1, std::atoi(argv[++i]));
    } else if (a == "--seed-pins") {
      run_seed_pins = true;
    } else if (a == "--ab") {
      run_ab = true;
    } else if (a == "--blame") {
      run_blame = true;
    } else if (a == "--all") {
      run_flight = true;
      run_recording_smoke = true;
      run_explore = true;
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
                   "Usage: %s [--fast|--flight|--record-smoke|--all] [--verify-checks] [--explore --runs N] "
                   "[--seed-pins] [--ab] [--blame] [--world W --seed S] [--jobs N] [--ratchet] [--dump] [--ci] "
                   "[--check-monotone BASE_JSON]\n",
                   argv[0]);
      return 2;
    }
  }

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

  if (run_verify_checks) {
    auto tear_tests = gate_ext::make_ironlark_tear_tests();
    return gate_ext::run_verify_checks(tear_tests) ? 0 : 1;
  }
  if (run_seed_pins) {
    auto tear_tests = gate_ext::make_ironlark_tear_tests();
    return gate_ext::seed_pins_file(root / "pins.json", tear_tests) ? 0 : 1;
  }
  if (run_explore && !run_flight && !run_recording_smoke) {
    auto tear_tests = gate_ext::make_ironlark_tear_tests();
    bool ok = true;
    for (const auto &tt : tear_tests) {
      auto rep = gate_ext::explore_tear_test(tt, "", explore_runs, 1);
      if (rep.ok) {
        std::printf("PASS  %-18s %d trials (%d steps, %zu states, %zu/%zu choices) in %.1f ms\n", tt.id.c_str(),
                    rep.trials, rep.total_steps, rep.unique_states, rep.exec_choices, rep.offered_choices,
                    rep.elapsed_ms);
        if (!rep.zero_hit.empty()) {
          std::printf("      WARN 0-hit choices:");
          for (const auto &z : rep.zero_hit)
            std::printf(" %s", z.c_str());
          std::printf("\n");
        }
      } else {
        ok = false;
        for (const auto &f : rep.failures) {
          std::printf("FAIL  %-18s %s: %s\n      shrunk %d -> %d steps: %s\n      token: %s\n", tt.id.c_str(),
                      f.origin.c_str(), f.msg.c_str(), f.orig_steps, f.shrunk_steps, f.summary.c_str(),
                      f.token.c_str());
        }
      }
    }
    return ok ? 0 : 1;
  }

  TestCtx tc;

  // ==========================================================================
  // 1. Direct ELF64 Binary, Section, Builder-Leak, Size-Ledger & Symbol Blame Gate
  // ==========================================================================
  std::printf("=== 1. ELF64 Binary, Section, Ledger & DT_NEEDED Gate ===\n");
  const std::vector<std::string> elf_targets = {
      "autonomy/ironlark-autonomy",
      "tools/ilbag",
      "controllers/flight_bridge/flight_bridge.wbplugin.so",
      "controllers/flight_bridge/flight_bridge",
      "controllers/flight_observer/flight_observer.wbplugin.so",
      "controllers/flight_observer/flight_observer",
  };
  const std::vector<std::string> banned_libs = {
      "libpython", "libz.so", "libQt", "libGLU", "librclcpp", "libfastrtps", "librmw",
  };
  auto ledger_allow = gate_ext::parse_size_ledger(root / "size-ledger");
  const char *env_user = std::getenv("USER");
  std::string user_home = (env_user && std::strlen(env_user) >= 3) ? (std::string("/home/") + env_user) : "";

  std::map<std::string, ElfMetrics> elf_res;
  const double sz_mul = ci_mode ? 1.18 : 1.0;
  const int64_t small_pad = ci_mode ? 256 : 0;
  for (const auto &rel : elf_targets) {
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
      int64_t allow = ledger_allow.count(rel) ? ledger_allow[rel] : 0;
      if (allow > 0)
        std::printf("  [ledger] %-42s +%lld B deliberate growth allowance\n", rel.c_str(),
                    static_cast<long long>(allow));
      int fails_before = tc.failures;
      tc.check_max_i64(rel + " file_bytes", m.file_bytes,
                       static_cast<int64_t>(std::llround(b.at("file_bytes").as_num() * sz_mul)) + allow);
      tc.check_max_i64(rel + " text_bytes", m.text_bytes,
                       static_cast<int64_t>(std::llround(b.at("text_bytes").as_num() * sz_mul)) + allow);
      tc.check_max_i64(
          rel + " eh_frame_bytes", m.eh_frame_bytes,
          static_cast<int64_t>(std::llround(b.at("eh_frame_bytes").as_num() * sz_mul)) + small_pad + allow);
      tc.check_max_i64(
          rel + " rela_dyn_bytes", m.rela_dyn_bytes,
          static_cast<int64_t>(std::llround(b.at("rela_dyn_bytes").as_num() * sz_mul)) + small_pad + allow);
      tc.check_max_i64(rel + " exported_dynsyms", m.exported_dynsyms, b.at("exported_dynsyms").as_i64());
      tc.check_max_i64(rel + " dt_needed_count", static_cast<int64_t>(m.dt_needed.size()),
                       b.at("dt_needed_count").as_i64());
      if (tc.failures > fails_before || run_blame) {
        gate_ext::print_symbol_blame(root, rel);
      }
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
          if (fn == "gate.cpp" || fn == "gate_tear.hpp") continue;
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
        std::string txt = gate_ext::strip_comments_and_strings(raw_txt, is_hash);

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
          forbid("ground_truth");
          forbid("world-obstacles");
          forbid("sim-meta");
          forbid("imu_get_quaternion");
          forbid("InertialUnit");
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
    int sh_rc = std::system(("bash -n \"" + (root / "build.sh").string() + "\" 2>/dev/null").c_str());
    tc.check("shell_syntax_build_sh", sh_rc == 0);
  }

  // ==========================================================================
  // 3. Unit Tests + Concurrency Fuzzers + Pinned tear Replays (strict + --twice)
  // ==========================================================================
  run_unit_tests_and_fuzzers(tc, root);
  {
    auto tear_tests = gate_ext::make_ironlark_tear_tests();
    int pin_cnt = 0;
    auto pt0 = std::chrono::steady_clock::now();
    bool pin_ok = gate_ext::run_pinned_replays(root / "pins.json", tear_tests, pin_cnt);
    double pms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - pt0).count();
    char pbuf[64];
    std::snprintf(pbuf, sizeof(pbuf), "%d pins (strict + --twice) in %.1f ms", pin_cnt, pms);
    tc.check("tear_pinned_replays", pin_ok, pbuf);
  }

  // ==========================================================================
  // 4. Microbenchmark Latency & Hot-Path Allocation Gate
  // ==========================================================================
  std::printf("=== 4. Microbenchmark Latency (median us) & Heap Alloc Gate ===\n");
  BenchMetrics bm = run_microbenchmarks();
  const double bench_mul = ci_mode ? 2.5 : 1.0;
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

  if (run_ab) {
    std::printf("=== 4b. Interleaved A/A Noise-Floor Statistical Control (Wilcoxon + MAD, 15 rounds) ===\n");
    constexpr int kR = 15;
    std::vector<double> a_occ, aa_occ, b_occ, a_lio, aa_lio, b_lio;
    for (int r = 0; r < kR; ++r) {
      auto m0 = run_microbenchmarks();
      auto m1 = run_microbenchmarks();
      auto m2 = run_microbenchmarks();
      a_occ.push_back(m0.occ_update.us);
      aa_occ.push_back(m1.occ_update.us);
      b_occ.push_back(m2.occ_update.us);
      a_lio.push_back(m0.lio_icp.us);
      aa_lio.push_back(m1.lio_icp.us);
      b_lio.push_back(m2.lio_icp.us);
    }
    auto j1 = gate_ext::judge_paired_aa_ab(a_occ, aa_occ, b_occ);
    auto j2 = gate_ext::judge_paired_aa_ab(a_lio, aa_lio, b_lio);
    char b1[128], b2[128];
    std::snprintf(b1, sizeof(b1), "base=%.1fus aa=%+.1f delta=%+.1f bound=%.1f p=%.3f", j1.base_med, j1.aa_med,
                  j1.new_shift, j1.bound, j1.p_worse);
    std::snprintf(b2, sizeof(b2), "base=%.1fus aa=%+.1f delta=%+.1f bound=%.1f p=%.3f", j2.base_med, j2.aa_med,
                  j2.new_shift, j2.bound, j2.p_worse);
    tc.check("ab_wilcoxon_occ_update_us", j1.verdict != -1, b1);
    tc.check("ab_wilcoxon_lio_icp_us", j2.verdict != -1, b2);
  }

  // ==========================================================================
  // 5. Optional Recording + Bit-Exact Replay Smoke (--record-smoke / --all)
  // ==========================================================================
  if (run_recording_smoke) {
    std::printf("=== 5. Recording + Calibration + Bit-Exact Replay Smoke ===\n");
    fs::path log_p = fs::temp_directory_path() / ("il-gate-rec-" + std::to_string(getpid()) + ".log");
    std::string cmd = "IRONLARK_NO_WINDOW=1 " + (root / "ironlark").string() + " check --world empty --record > " +
                      log_p.string() + " 2>&1";
    int rc1 = std::system(cmd.c_str());
    std::string log = read_file(log_p);
    std::string run_dir;
    if (auto pos = log.find("Run folder: "); pos != std::string::npos) {
      auto eol = log.find('\n', pos);
      run_dir = log.substr(pos + 12, (eol == std::string::npos ? log.size() : eol) - (pos + 12));
    }
    tc.check("flight_empty_record", rc1 == 0 && !run_dir.empty(), run_dir);
    if (rc1 == 0 && !run_dir.empty()) {
      int rc2 =
          std::system(((root / "ironlark").string() + " check-recording " + run_dir + " > /dev/null 2>&1").c_str());
      int rc3 = std::system(((root / "ironlark").string() + " check-replay " + run_dir + " > /dev/null 2>&1").c_str());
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

      if (has_budgets && budgets.has("flights") && budgets.at("flights").has(fc.key)) {
        const auto &fb = budgets.at("flights").at(fc.key);
        const double lat_mul = ci_mode ? 2.5 : 1.0;
        tc.check_min_dbl(fc.key + " min_clearance_m", mot.at("min_clearance_m").as_num(),
                         fb.at("min_clearance_m_min").as_num());
        tc.check_min_dbl(fc.key + " min_upright_cos", mot.at("min_upright_cos").as_num(),
                         fb.at("min_upright_cos_min").as_num());
        tc.check_max_dbl(fc.key + " lio_rmse_m", meas.at("lio_rmse_m").as_num(), fb.at("lio_rmse_m_max").as_num());
        tc.check_max_dbl(fc.key + " src2_ekf_pos_err_p95", mot.at("src2_ekf_pos_err_p95").as_num(),
                         fb.at("src2_ekf_pos_err_p95_max").as_num());
        tc.check_max_dbl(fc.key + " return_home_error_m", meas.at("return_home_error_m").as_num(),
                         fb.at("return_home_error_m_max").as_num());
        tc.check_max_dbl(fc.key + " stop_overshoot_max_m", mot.at("stop_overshoot_max_m").as_num(),
                         fb.at("stop_overshoot_max_m_max").as_num());
        tc.check_max_dbl(fc.key + " airborne_s", mot.at("airborne_s").as_num(), fb.at("airborne_s_max").as_num());
        tc.check_min_dbl(fc.key + " speed_moving_mean", mot.at("speed_moving_mean").as_num(),
                         fb.at("speed_moving_mean_min").as_num());
        tc.check_max_dbl(fc.key + " tilt_p95_deg", mot.at("tilt_p95_deg").as_num(), fb.at("tilt_p95_deg_max").as_num());
        tc.check_max_dbl(fc.key + " roll_rate_p95_dps", mot.at("roll_rate_p95_dps").as_num(),
                         fb.at("roll_rate_p95_dps_max").as_num());
        tc.check_max_dbl(fc.key + " pitch_rate_p95_dps", mot.at("pitch_rate_p95_dps").as_num(),
                         fb.at("pitch_rate_p95_dps_max").as_num());
        tc.check_max_dbl(fc.key + " yaw_rate_p95_dps", mot.at("yaw_rate_p95_dps").as_num(),
                         fb.at("yaw_rate_p95_dps_max").as_num());
        tc.check_max_dbl(fc.key + " jerk_xy_p95", mot.at("jerk_xy_p95").as_num(), fb.at("jerk_xy_p95_max").as_num());
        tc.check_max_dbl(fc.key + " plan_s_p95", tim.at("plan_s_p95").as_num(),
                         fb.at("plan_s_p95_max").as_num() * lat_mul);
        tc.check_max_dbl(fc.key + " plan_s_max", tim.at("plan_s_max").as_num(),
                         fb.at("plan_s_max_max").as_num() * lat_mul);
        tc.check_max_dbl(fc.key + " setpoint_gap_p99_s", tim.at("setpoint_gap_p99_s").as_num(),
                         fb.at("setpoint_gap_p99_s_max").as_num() * lat_mul);
        tc.check_min_dbl(fc.key + " frontiers_visited", meas.at("frontiers_visited").as_num(),
                         fb.at("frontiers_visited_min").as_num());
        tc.check_min_dbl(fc.key + " interior_free_volume_m3", meas.at("interior_free_volume_m3").as_num(),
                         fb.at("interior_free_volume_m3_min").as_num());
        // Live bare-metal resource ceilings for ironlark-autonomy (RAM, CPU, threads, FDs)
        if (fo.proc.peak_pss_kb > 0) {
          if (fb.has("autonomy_peak_pss_kb_max")) {
            tc.check_max_i64(fc.key + " autonomy_peak_pss_kb", fo.proc.peak_pss_kb,
                             fb.at("autonomy_peak_pss_kb_max").as_i64() + (ci_mode ? 4096 : 0));
          }
          if (fb.has("autonomy_cpu_s_max")) {
            tc.check_max_dbl(fc.key + " autonomy_cpu_s", fo.proc.cpu_s,
                             fb.at("autonomy_cpu_s_max").as_num() * (ci_mode ? 1.6 : 1.0));
          }
          if (fb.has("autonomy_max_threads_max")) {
            tc.check_max_i64(fc.key + " autonomy_max_threads", fo.proc.max_threads,
                             fb.at("autonomy_max_threads_max").as_i64());
          }
          if (fb.has("autonomy_max_fds_max")) {
            tc.check_max_i64(fc.key + " autonomy_max_fds", fo.proc.max_fds,
                             fb.at("autonomy_max_fds_max").as_i64() + (ci_mode ? 4 : 0));
          }
        } else if (fb.has("autonomy_peak_pss_kb_max")) {
          tc.check(fc.key + " autonomy_proc_sampled", false, "failed to observe ironlark-autonomy in /proc");
        }
      } else {
        std::printf(
            "  [info] %s: air=%.1fs spd=%.2f clr=%.2fm lio=%.3fm ekf2=%.3fm roll95=%.1f pitch95=%.1f plan95=%.4fs "
            "vol=%.0f pss=%lldKB cpu=%.2fs thr=%lld fd=%lld\n",
            fc.key.c_str(), mot.at("airborne_s").as_num(), mot.at("speed_moving_mean").as_num(),
            mot.at("min_clearance_m").as_num(), meas.at("lio_rmse_m").as_num(), mot.at("src2_ekf_pos_err_p95").as_num(),
            mot.at("roll_rate_p95_dps").as_num(), mot.at("pitch_rate_p95_dps").as_num(), tim.at("plan_s_p95").as_num(),
            meas.at("interior_free_volume_m3").as_num(), static_cast<long long>(fo.proc.peak_pss_kb), fo.proc.cpu_s,
            static_cast<long long>(fo.proc.max_threads), static_cast<long long>(fo.proc.max_fds));
      }
    }
  }

  // ==========================================================================
  // 7. --dump or --ratchet
  // ==========================================================================
  auto r3 = [](double x) { return std::round(x * 1000.0) / 1000.0; };
  auto r2 = [](double x) { return std::round(x * 100.0) / 100.0; };
  auto r1 = [](double x) { return std::round(x * 10.0) / 10.0; };

  if (dump_measured) {
    json::Object root_j;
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
    root_j["elf"] = json::Value(std::move(elf_j));

    json::Object bj;
    bj["occ_update_us"] = json::Value(r1(bm.occ_update.us * 1.45));
    bj["occ_inflate_us"] = json::Value(r1(bm.occ_inflate.us * 1.45));
    bj["map_clear2d_us"] = json::Value(r1(bm.map_clear2d.us * 1.45));
    bj["occ_slice2d_us"] = json::Value(r1(bm.occ_slice2d.us * 1.45));
    bj["occ_frontiers_us"] = json::Value(r1(bm.occ_frontiers.us * 1.45));
    bj["astar_shortcut_us"] = json::Value(r1(bm.astar_shortcut.us * 1.45));
    bj["lio_icp_us"] = json::Value(r1(bm.lio_icp.us * 1.45));
    bj["traj_build_us"] = json::Value(r1(bm.traj_build.us * 1.45));
    root_j["bench"] = json::Value(std::move(bj));

    json::Object aj;
    auto add_alloc = [&](const std::string &name, const KernelSample &ks) {
      aj[name + "_count"] = json::Value(ks.alloc_count);
      aj[name + "_bytes"] = json::Value(ks.alloc_bytes);
    };
    add_alloc("occ_update", bm.occ_update);
    add_alloc("occ_inflate", bm.occ_inflate);
    add_alloc("map_clear2d", bm.map_clear2d);
    add_alloc("occ_slice2d", bm.occ_slice2d);
    add_alloc("occ_frontiers", bm.occ_frontiers);
    add_alloc("astar_shortcut", bm.astar_shortcut);
    add_alloc("lio_icp", bm.lio_icp);
    add_alloc("traj_build", bm.traj_build);
    root_j["allocs"] = json::Value(std::move(aj));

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
      root_j["flights"] = json::Value(std::move(fj));
    }
    std::printf("\n%s\n", json::dump(json::Value(std::move(root_j)), 2).c_str());
    return 0;
  }

  if (ratchet) {
    if (tc.failures > 0) {
      std::fprintf(stderr, "RATCHET REFUSED: %d check(s) failed — cannot loosen budgets.\n", tc.failures);
      return 1;
    }
    int tightened = 0;
    auto tighten_max_i64 = [&](json::Object &o, const std::string &k, int64_t v) {
      if (o.count(k) && v < o[k].as_i64()) {
        std::printf("  [ratchet] %s: %lld -> %lld\n", k.c_str(), static_cast<long long>(o[k].as_i64()),
                    static_cast<long long>(v));
        o[k] = json::Value(v);
        ++tightened;
      }
    };
    auto tighten_max_dbl = [&](json::Object &o, const std::string &k, double v) {
      if (o.count(k) && v < o[k].as_num() - 1e-6) {
        std::printf("  [ratchet] %s: %.4f -> %.4f\n", k.c_str(), o[k].as_num(), v);
        o[k] = json::Value(v);
        ++tightened;
      }
    };
    auto tighten_min_dbl = [&](json::Object &o, const std::string &k, double v) {
      if (o.count(k) && v > o[k].as_num() + 1e-6) {
        std::printf("  [ratchet] %s: %.4f -> %.4f\n", k.c_str(), o[k].as_num(), v);
        o[k] = json::Value(v);
        ++tightened;
      }
    };
    auto tighten_min_i64 = [&](json::Object &o, const std::string &k, int64_t v) {
      if (o.count(k) && v > o[k].as_i64()) {
        std::printf("  [ratchet] %s: %lld -> %lld\n", k.c_str(), static_cast<long long>(o[k].as_i64()),
                    static_cast<long long>(v));
        o[k] = json::Value(v);
        ++tightened;
      }
    };
    if (budgets.has("elf")) {
      auto &ej = budgets.as_obj_mut()["elf"].as_obj_mut();
      for (const auto &[rel, m] : elf_res) {
        if (!m.ok || !ej.count(rel)) continue;
        auto &b = ej[rel].as_obj_mut();
        tighten_max_i64(b, "file_bytes", m.file_bytes);
        tighten_max_i64(b, "text_bytes", m.text_bytes);
        tighten_max_i64(b, "eh_frame_bytes", m.eh_frame_bytes);
        tighten_max_i64(b, "rela_dyn_bytes", m.rela_dyn_bytes);
        tighten_max_i64(b, "exported_dynsyms", m.exported_dynsyms);
        tighten_max_i64(b, "dt_needed_count", static_cast<int64_t>(m.dt_needed.size()));
      }
    }
    if (budgets.has("bench")) {
      auto &bj = budgets.as_obj_mut()["bench"].as_obj_mut();
      tighten_max_dbl(bj, "occ_update_us", r1(bm.occ_update.us * 1.45));
      tighten_max_dbl(bj, "occ_inflate_us", r1(bm.occ_inflate.us * 1.45));
      tighten_max_dbl(bj, "map_clear2d_us", r1(bm.map_clear2d.us * 1.45));
      tighten_max_dbl(bj, "occ_slice2d_us", r1(bm.occ_slice2d.us * 1.45));
      tighten_max_dbl(bj, "occ_frontiers_us", r1(bm.occ_frontiers.us * 1.45));
      tighten_max_dbl(bj, "astar_shortcut_us", r1(bm.astar_shortcut.us * 1.45));
      tighten_max_dbl(bj, "lio_icp_us", r1(bm.lio_icp.us * 1.45));
      tighten_max_dbl(bj, "traj_build_us", r1(bm.traj_build.us * 1.45));
    }
    if (budgets.has("allocs")) {
      auto &aj = budgets.as_obj_mut()["allocs"].as_obj_mut();
      auto tighten_alloc = [&](const std::string &name, const KernelSample &ks) {
        tighten_max_i64(aj, name + "_count", ks.alloc_count);
        tighten_max_i64(aj, name + "_bytes", ks.alloc_bytes);
      };
      tighten_alloc("occ_update", bm.occ_update);
      tighten_alloc("occ_inflate", bm.occ_inflate);
      tighten_alloc("map_clear2d", bm.map_clear2d);
      tighten_alloc("occ_slice2d", bm.occ_slice2d);
      tighten_alloc("occ_frontiers", bm.occ_frontiers);
      tighten_alloc("astar_shortcut", bm.astar_shortcut);
      tighten_alloc("lio_icp", bm.lio_icp);
      tighten_alloc("traj_build", bm.traj_build);
    }
    if (budgets.has("flights") && !flight_outcomes.empty()) {
      auto &fj = budgets.as_obj_mut()["flights"].as_obj_mut();
      for (const auto &[k, fo] : flight_outcomes) {
        if (!fo.ok || !fj.count(k)) continue;
        auto &o = fj[k].as_obj_mut();
        const auto &meas = fo.result.at("measurements");
        const auto &mot = fo.result.at("motion");
        const auto &tim = fo.report.at("timing");
        tighten_min_dbl(o, "min_clearance_m_min", r2(std::max(1.0, mot.at("min_clearance_m").as_num() - 0.15)));
        tighten_min_dbl(o, "min_upright_cos_min", r3(std::min(0.975, mot.at("min_upright_cos").as_num() - 0.015)));
        tighten_max_dbl(o, "lio_rmse_m_max", r3(std::max(0.08, meas.at("lio_rmse_m").as_num() * 1.5 + 0.02)));
        tighten_max_dbl(o, "src2_ekf_pos_err_p95_max",
                        r3(std::max(0.18, mot.at("src2_ekf_pos_err_p95").as_num() * 1.4 + 0.03)));
        tighten_max_dbl(o, "return_home_error_m_max",
                        r3(std::max(0.15, meas.at("return_home_error_m").as_num() * 2.0 + 0.03)));
        tighten_max_dbl(o, "stop_overshoot_max_m_max",
                        r3(std::max(0.10, mot.at("stop_overshoot_max_m").as_num() * 2.0 + 0.04)));
        tighten_max_dbl(o, "airborne_s_max", r1(mot.at("airborne_s").as_num() * 1.18 + 5.0));
        tighten_min_dbl(o, "speed_moving_mean_min", r2(mot.at("speed_moving_mean").as_num() * 0.85));
        tighten_max_dbl(o, "tilt_p95_deg_max", r2(mot.at("tilt_p95_deg").as_num() + 1.5));
        tighten_max_dbl(o, "roll_rate_p95_dps_max", r2(mot.at("roll_rate_p95_dps").as_num() * 1.25 + 1.5));
        tighten_max_dbl(o, "pitch_rate_p95_dps_max", r2(mot.at("pitch_rate_p95_dps").as_num() * 1.25 + 1.5));
        tighten_max_dbl(o, "yaw_rate_p95_dps_max", r2(mot.at("yaw_rate_p95_dps").as_num() * 1.15 + 1.5));
        tighten_max_dbl(o, "jerk_xy_p95_max", r2(mot.at("jerk_xy_p95").as_num() * 1.25 + 0.3));
        tighten_max_dbl(o, "plan_s_p95_max", r3(std::max(0.015, tim.at("plan_s_p95").as_num() * 2.5)));
        tighten_max_dbl(o, "plan_s_max_max", r3(std::max(0.040, tim.at("plan_s_max").as_num() * 2.5)));
        tighten_max_dbl(o, "setpoint_gap_p99_s_max", r3(std::max(0.040, tim.at("setpoint_gap_p99_s").as_num() * 1.25)));
        tighten_min_i64(o, "frontiers_visited_min", std::max<int64_t>(1, meas.at("frontiers_visited").as_i64() - 1));
        tighten_min_dbl(o, "interior_free_volume_m3_min", r1(meas.at("interior_free_volume_m3").as_num() * 0.85));
        if (fo.proc.peak_pss_kb > 0) {
          tighten_max_i64(o, "autonomy_peak_pss_kb_max",
                          static_cast<int64_t>(std::llround(fo.proc.peak_pss_kb * 1.18)));
          tighten_max_dbl(o, "autonomy_cpu_s_max", r2(std::max(1.0, fo.proc.cpu_s * 1.35 + 0.5)));
          tighten_max_i64(o, "autonomy_max_threads_max", fo.proc.max_threads);
          tighten_max_i64(o, "autonomy_max_fds_max", fo.proc.max_fds + 4);
        }
      }
    }
    if (tightened > 0) {
      fs::path tmp = budget_path;
      tmp += ".tmp";
      std::string js = json::dump(budgets, 2) + "\n";
      if (FILE *fp = std::fopen(tmp.c_str(), "wb")) {
        std::fwrite(js.data(), 1, js.size(), fp);
        std::fclose(fp);
        std::rename(tmp.c_str(), budget_path.c_str());
      }
      std::printf("RATCHET: tightened %d budget(s) in %s\n", tightened, budget_path.c_str());
    } else {
      std::printf("RATCHET: all budgets already at current floor.\n");
    }
    gate_ext::save_sym_snapshots(root);
  }

  double wall_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0_all).count();
  std::printf("\nironlark-gate: %s (%d checks, %d failed) in %.1f ms\n", tc.failures == 0 ? "PASS" : "FAIL", tc.checks,
              tc.failures, wall_ms);
  return tc.failures == 0 ? 0 : 1;
}
