// Native C++20 Zstd binary bag recorder, replayer, and inspector for Ironlark.
// Replaces ros2 bag record/play + SQLite3 + CDR + FastDDS + Docker with a ~60 KB native binary
// operating directly on the lock-free /dev/shm ring buffer at >500 MB/s.

#include <zstd.h>

#include <atomic>
#include <chrono>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "../sensing/shm_bus.hpp"

namespace fs = std::filesystem;

namespace {

constexpr char kBagMagic[8] = {'I', 'L', 'B', 'A', 'G', '0', '1', '\0'};
constexpr uint32_t kBagVersion = 1;
constexpr uint32_t kMetaPrefixBytes = static_cast<uint32_t>(offsetof(ironlark::ShmStaticMeta, sensors_json_len));

struct __attribute__((packed)) BagFileHeader {
  char magic[8];
  uint32_t version;
  uint32_t step_ms;
  uint32_t sensors_json_len;
  uint32_t reserved;
};
static_assert(sizeof(BagFileHeader) == 24, "BagFileHeader must be 24 bytes");

std::atomic<bool> g_stop{false};
void on_sig(int) {
  g_stop.store(true, std::memory_order_release);
}

int cmd_record(const std::string &shm_name, const fs::path &bag_dir) {
  fs::create_directories(bag_dir);
  const fs::path bag_file = bag_dir / "recording.ilbag";

  ironlark::ShmReader reader;
  if (!reader.attach(shm_name, /*lossless=*/true, 60000, &g_stop)) {
    std::fprintf(stderr, "ilbag record: timed out waiting for shm %s\n", shm_name.c_str());
    return 1;
  }

  FILE *fp = std::fopen(bag_file.c_str(), "wb");
  if (!fp) {
    std::perror("fopen recording.ilbag");
    return 1;
  }
  // 1 MiB stdio output buffer
  std::vector<char> stdio_buf(1024 * 1024);
  std::setvbuf(fp, stdio_buf.data(), _IOFBF, stdio_buf.size());

  const auto &meta = reader.meta();
  BagFileHeader fh{};
  std::memcpy(fh.magic, kBagMagic, sizeof(kBagMagic));
  fh.version = kBagVersion;
  fh.step_ms = static_cast<uint32_t>(meta.step_ms);
  fh.sensors_json_len = meta.sensors_json_len;
  fh.reserved = kMetaPrefixBytes;

  if (std::fwrite(&fh, sizeof(fh), 1, fp) != 1 ||
      (fh.sensors_json_len > 0 && std::fwrite(meta.sensors_json, 1, fh.sensors_json_len, fp) != fh.sensors_json_len) ||
      std::fwrite(&meta, kMetaPrefixBytes, 1, fp) != 1) {
    std::fprintf(stderr, "ilbag record: failed writing bag header\n");
    std::fclose(fp);
    return 1;
  }

  ZSTD_CCtx *cctx = ZSTD_createCCtx();
  ZSTD_CCtx_setParameter(cctx, ZSTD_c_compressionLevel, -1);
  ZSTD_CCtx_setParameter(cctx, ZSTD_c_nbWorkers, 4);

  std::vector<uint8_t> in_buf;
  in_buf.reserve(4 * 1024 * 1024);
  std::vector<uint8_t> out_buf(ZSTD_CStreamOutSize() * 4);

  uint64_t raw_bytes = 0;
  uint64_t comp_bytes = sizeof(fh) + fh.sensors_json_len + kMetaPrefixBytes;
  uint64_t counts[6] = {0};
  int64_t first_ns = -1, last_ns = -1;

  auto flush_in = [&](ZSTD_EndDirective mode) {
    ZSTD_inBuffer zin{in_buf.data(), in_buf.size(), 0};
    for (;;) {
      ZSTD_outBuffer zout{out_buf.data(), out_buf.size(), 0};
      size_t rem = ZSTD_compressStream2(cctx, &zout, &zin, mode);
      if (ZSTD_isError(rem)) {
        throw std::runtime_error(std::string("zstd compress error: ") + ZSTD_getErrorName(rem));
      }
      if (zout.pos > 0) {
        if (std::fwrite(out_buf.data(), 1, zout.pos, fp) != zout.pos) {
          throw std::runtime_error("fwrite failed");
        }
        comp_bytes += zout.pos;
      }
      if (mode == ZSTD_e_continue) {
        if (zin.pos == zin.size) break;
      } else {
        if (rem == 0) break;
      }
    }
    in_buf.clear();
  };

  while (!g_stop.load(std::memory_order_acquire)) {
    auto st = reader.read_next(
        50,
        [&](const ironlark::WireHeader &wh, auto &&copy_payload) {
          if (wh.kind < 6) ++counts[wh.kind];
          if (first_ns < 0) first_ns = wh.time_ns;
          last_ns = wh.time_ns;

          const size_t base = in_buf.size();
          const size_t total = sizeof(ironlark::WireHeader) + wh.length;
          in_buf.resize(base + total);
          std::memcpy(in_buf.data() + base, &wh, sizeof(wh));
          if (wh.length > 0) {
            copy_payload(in_buf.data() + base + sizeof(wh), wh.length);
          }
          raw_bytes += total;

          if (in_buf.size() >= 2 * 1024 * 1024) {
            flush_in(ZSTD_e_continue);
          }
        },
        &g_stop);

    if (st == ironlark::ShmReader::ReadStatus::Eof || st == ironlark::ShmReader::ReadStatus::Error) {
      break;
    }
  }

  flush_in(ZSTD_e_end);
  ZSTD_freeCCtx(cctx);
  std::fflush(fp);
  std::fclose(fp);

  // Acknowledge exact consumed count to flight_bridge AFTER closing the bag cleanly.
  const uint64_t total_msgs = reader.count();
  reader.detach();

  double dur_s = (first_ns >= 0 && last_ns >= first_ns) ? ((last_ns - first_ns) * 1e-9) : 0.0;
  if (FILE *mf = std::fopen((bag_dir / "metadata.json").c_str(), "wb")) {
    std::fprintf(mf,
                 "{\n"
                 "  \"format\": \"ilbag\",\n"
                 "  \"version\": %u,\n"
                 "  \"step_ms\": %u,\n"
                 "  \"messages\": %llu,\n"
                 "  \"duration_s\": %.12g,\n"
                 "  \"raw_bytes\": %llu,\n"
                 "  \"compressed_bytes\": %llu,\n"
                 "  \"topics\": {\n"
                 "    \"/clock\": %llu,\n"
                 "    \"/imu/data\": %llu,\n"
                 "    \"/lidar/points\": %llu,\n"
                 "    \"/camera/image_raw\": %llu,\n"
                 "    \"/camera/camera_info\": %llu,\n"
                 "    \"/tf_static\": 1,\n"
                 "    \"/ground_truth/pose\": %llu,\n"
                 "    \"/ground_truth/velocity\": %llu\n"
                 "  }\n"
                 "}\n",
                 kBagVersion, fh.step_ms, static_cast<unsigned long long>(total_msgs), dur_s,
                 static_cast<unsigned long long>(raw_bytes), static_cast<unsigned long long>(comp_bytes),
                 static_cast<unsigned long long>(counts[ironlark::KIND_CLOCK]),
                 static_cast<unsigned long long>(counts[ironlark::KIND_IMU]),
                 static_cast<unsigned long long>(counts[ironlark::KIND_LIDAR]),
                 static_cast<unsigned long long>(counts[ironlark::KIND_IMAGE]),
                 static_cast<unsigned long long>(counts[ironlark::KIND_IMAGE]),
                 static_cast<unsigned long long>(counts[ironlark::KIND_TRUTH]),
                 static_cast<unsigned long long>(counts[ironlark::KIND_TRUTH]));
    std::fclose(mf);
  }
  return 0;
}

class BagDecompressor {
public:
  explicit BagDecompressor(const fs::path &bag_file) {
    fp_ = std::fopen(bag_file.c_str(), "rb");
    if (!fp_) throw std::runtime_error("Cannot open " + bag_file.string());
    if (std::fread(&fh_, sizeof(fh_), 1, fp_) != 1 || std::memcmp(fh_.magic, kBagMagic, sizeof(kBagMagic)) != 0) {
      fail("Invalid ilbag header");
    }
    sensors_json_.resize(fh_.sensors_json_len);
    if (fh_.sensors_json_len > 0 &&
        std::fread(sensors_json_.data(), 1, fh_.sensors_json_len, fp_) != fh_.sensors_json_len) {
      fail("Truncated sensors_json");
    }
    if (fh_.reserved == kMetaPrefixBytes) {
      if (std::fread(meta_prefix_, kMetaPrefixBytes, 1, fp_) != 1) fail("Truncated ShmStaticMeta");
      has_meta_ = true;
    }
    dctx_ = ZSTD_createDCtx();
    in_buf_.resize(ZSTD_DStreamInSize() * 4);
    out_buf_.resize(ZSTD_DStreamOutSize() * 8);
  }

  ~BagDecompressor() {
    if (dctx_) ZSTD_freeDCtx(dctx_);
    if (fp_) std::fclose(fp_);
  }

  const BagFileHeader &header() const { return fh_; }
  const std::string &sensors_json() const { return sensors_json_; }
  bool has_meta() const { return has_meta_; }
  const uint8_t *meta_prefix() const { return meta_prefix_; }

  bool read_exact(void *dst, size_t n, bool allow_eof_at_start) {
    uint8_t *out = static_cast<uint8_t *>(dst);
    size_t got = 0;
    while (got < n) {
      size_t avail = out_end_ - out_pos_;
      if (avail > 0) {
        size_t take = std::min(avail, n - got);
        std::memcpy(out + got, out_buf_.data() + out_pos_, take);
        out_pos_ += take;
        got += take;
        continue;
      }
      if (!refill()) {
        if (got == 0 && allow_eof_at_start) return false;
        throw std::runtime_error("Unexpected EOF in ilbag stream");
      }
    }
    return true;
  }

  bool next_frame(ironlark::WireHeader &wh, std::vector<uint8_t> &payload) {
    if (!read_exact(&wh, sizeof(wh), true)) return false;
    if (wh.magic[0] != 'I' || wh.magic[1] != 'R' || wh.magic[2] != 'L' || wh.magic[3] != 'K') {
      throw std::runtime_error("Corrupt WireHeader magic in ilbag");
    }
    payload.resize(wh.length);
    if (wh.length > 0) {
      read_exact(payload.data(), wh.length, false);
    }
    return true;
  }

private:
  bool refill() {
    out_pos_ = out_end_ = 0;
    for (;;) {
      if (in_pos_ < in_end_) {
        ZSTD_inBuffer zin{in_buf_.data(), in_end_, in_pos_};
        ZSTD_outBuffer zout{out_buf_.data(), out_buf_.size(), 0};
        size_t ret = ZSTD_decompressStream(dctx_, &zout, &zin);
        if (ZSTD_isError(ret)) {
          throw std::runtime_error(std::string("zstd decompress error: ") + ZSTD_getErrorName(ret));
        }
        in_pos_ = zin.pos;
        if (zout.pos > 0) {
          out_end_ = zout.pos;
          return true;
        }
      }
      if (eof_) return false;
      in_pos_ = 0;
      in_end_ = std::fread(in_buf_.data(), 1, in_buf_.size(), fp_);
      if (in_end_ == 0) {
        eof_ = true;
        return false;
      }
    }
  }

  [[noreturn]] __attribute__((noinline, cold)) void fail(const char *msg) {
    if (fp_) {
      std::fclose(fp_);
      fp_ = nullptr;
    }
    throw std::runtime_error(msg);
  }

  FILE *fp_ = nullptr;
  BagFileHeader fh_{};
  uint8_t meta_prefix_[kMetaPrefixBytes]{};
  bool has_meta_ = false;
  std::string sensors_json_;
  ZSTD_DCtx *dctx_ = nullptr;
  std::vector<uint8_t> in_buf_, out_buf_;
  size_t in_pos_ = 0, in_end_ = 0;
  size_t out_pos_ = 0, out_end_ = 0;
  bool eof_ = false;
};

int cmd_info(const fs::path &bag_dir) {
  const fs::path meta_path = bag_dir / "metadata.json";
  if (FILE *f = std::fopen(meta_path.c_str(), "rb")) {
    char buf[4096];
    while (size_t n = std::fread(buf, 1, sizeof(buf), f))
      std::fwrite(buf, 1, n, stdout);
    std::fclose(f);
    return 0;
  }
  BagDecompressor dec(bag_dir / "recording.ilbag");
  ironlark::WireHeader wh;
  std::vector<uint8_t> payload;
  uint64_t total = 0, counts[6] = {0};
  int64_t first_ns = -1, last_ns = -1;
  while (dec.next_frame(wh, payload)) {
    ++total;
    if (wh.kind < 6) ++counts[wh.kind];
    if (first_ns < 0) first_ns = wh.time_ns;
    last_ns = wh.time_ns;
  }
  double dur = (first_ns >= 0 && last_ns >= first_ns) ? (last_ns - first_ns) * 1e-9 : 0.0;
  std::printf("ilbag: %llu messages, %.2f s (/clock=%llu /imu=%llu /lidar=%llu /camera=%llu /truth=%llu)\n",
              static_cast<unsigned long long>(total), dur, static_cast<unsigned long long>(counts[1]),
              static_cast<unsigned long long>(counts[2]), static_cast<unsigned long long>(counts[3]),
              static_cast<unsigned long long>(counts[4]), static_cast<unsigned long long>(counts[5]));
  return 0;
}

int cmd_play(const fs::path &bag_dir, const std::string &shm_name, int wait_readers, bool realtime) {
  BagDecompressor dec(bag_dir / "recording.ilbag");
  ironlark::ShmStaticMeta meta{};
  if (dec.has_meta()) {
    std::memcpy(&meta, dec.meta_prefix(), kMetaPrefixBytes);
  } else {
    meta.imu_q[3] = meta.lidar_q[3] = meta.cam_q[3] = 1.0;
    meta.cam_opt_q[0] = -0.5;
    meta.cam_opt_q[1] = 0.5;
    meta.cam_opt_q[2] = -0.5;
    meta.cam_opt_q[3] = 0.5;
  }
  meta.step_ms = static_cast<int32_t>(dec.header().step_ms);
  size_t jlen = std::min(dec.sensors_json().size(), ironlark::kShmMaxSensorsJson - 1);
  meta.sensors_json_len = static_cast<uint32_t>(jlen);
  std::memcpy(meta.sensors_json, dec.sensors_json().data(), jlen);
  meta.sensors_json[jlen] = '\0';

  ironlark::ShmWriter writer(shm_name, meta);
  if (wait_readers > 0) {
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
    while (writer.active_reader_count() < wait_readers && !g_stop.load(std::memory_order_acquire)) {
      if (std::chrono::steady_clock::now() > deadline) {
        std::fprintf(stderr, "ilbag play: timed out waiting for %d reader(s)\n", wait_readers);
        return 1;
      }
      ::usleep(1000);
    }
  }

  ironlark::WireHeader wh;
  std::vector<uint8_t> payload;
  int64_t sim0 = -1;
  auto wall0 = std::chrono::steady_clock::now();
  uint64_t sent = 0;

  while (!g_stop.load(std::memory_order_acquire) && dec.next_frame(wh, payload)) {
    if (realtime) {
      if (sim0 < 0) {
        sim0 = wh.time_ns;
        wall0 = std::chrono::steady_clock::now();
      } else {
        auto target = wall0 + std::chrono::nanoseconds(wh.time_ns - sim0);
        auto now = std::chrono::steady_clock::now();
        if (target > now) {
          std::this_thread::sleep_until(target);
        }
      }
    }
    if (!writer.write_frame(wh.kind, wh.time_ns, payload.data(), payload.size(), nullptr, 0, 30000)) {
      std::fprintf(stderr, "ilbag play: backpressure timeout at message %llu\n", static_cast<unsigned long long>(sent));
      writer.finish_and_wait(2u, 5000);
      return 1;
    }
    ++sent;
  }

  int64_t ack = writer.finish_and_wait(1u, 30000);
  if (wait_readers > 0 && ack != static_cast<int64_t>(sent)) {
    std::fprintf(stderr, "ilbag play: reader acknowledged %lld of %llu messages\n", static_cast<long long>(ack),
                 static_cast<unsigned long long>(sent));
    return 1;
  }
  return 0;
}

// Stream raw header + decompressed WireHeader+payload stream to stdout for Python tools.
int cmd_stream(const fs::path &bag_dir) {
  BagDecompressor dec(bag_dir / "recording.ilbag");
  BagFileHeader fh = dec.header();
  fh.reserved = 0;
  if (std::fwrite(&fh, sizeof(fh), 1, stdout) != 1 ||
      (fh.sensors_json_len > 0 &&
       std::fwrite(dec.sensors_json().data(), 1, fh.sensors_json_len, stdout) != fh.sensors_json_len)) {
    return 1;
  }
  ironlark::WireHeader wh;
  std::vector<uint8_t> payload;
  while (dec.next_frame(wh, payload)) {
    if (std::fwrite(&wh, sizeof(wh), 1, stdout) != 1) return 1;
    if (!payload.empty() && std::fwrite(payload.data(), 1, payload.size(), stdout) != payload.size()) return 1;
  }
  std::fflush(stdout);
  return 0;
}

// Zero-dependency FIPS 180-4 SHA-256 for high-speed native bag verification.
struct Sha256 {
  uint32_t h[8];
  uint8_t buf[64];
  size_t buflen = 0;
  uint64_t total_bits = 0;

  static inline uint32_t rotr(uint32_t x, unsigned n) { return (x >> n) | (x << (32 - n)); }

  void init() {
    h[0] = 0x6a09e667u;
    h[1] = 0xbb67ae85u;
    h[2] = 0x3c6ef372u;
    h[3] = 0xa54ff53au;
    h[4] = 0x510e527fu;
    h[5] = 0x9b05688cu;
    h[6] = 0x1f83d9abu;
    h[7] = 0x5be0cd19u;
    buflen = 0;
    total_bits = 0;
  }

  void compress(const uint8_t blk[64]) {
    static constexpr uint32_t K[64] = {
        0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u, 0xab1c5ed5u,
        0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu, 0x9bdc06a7u, 0xc19bf174u,
        0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu, 0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau,
        0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u, 0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u,
        0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu, 0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u,
        0xa2bfe8a1u, 0xa81a664bu, 0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u,
        0x19a4c116u, 0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
        0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u, 0xc67178f2u};
    uint32_t w[64];
    for (int i = 0; i < 16; ++i) {
      w[i] = (uint32_t(blk[4 * i]) << 24) | (uint32_t(blk[4 * i + 1]) << 16) | (uint32_t(blk[4 * i + 2]) << 8) |
             uint32_t(blk[4 * i + 3]);
    }
    for (int i = 16; i < 64; ++i) {
      uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
      uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
      w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
    for (int i = 0; i < 64; ++i) {
      uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
      uint32_t ch = (e & f) ^ ((~e) & g);
      uint32_t t1 = hh + S1 + ch + K[i] + w[i];
      uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
      uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
      uint32_t t2 = S0 + maj;
      hh = g;
      g = f;
      f = e;
      e = d + t1;
      d = c;
      c = b;
      b = a;
      a = t1 + t2;
    }
    h[0] += a;
    h[1] += b;
    h[2] += c;
    h[3] += d;
    h[4] += e;
    h[5] += f;
    h[6] += g;
    h[7] += hh;
  }

  void update(const void *data, size_t len) {
    const uint8_t *p = static_cast<const uint8_t *>(data);
    total_bits += uint64_t(len) * 8u;
    if (buflen > 0) {
      size_t take = std::min(64 - buflen, len);
      std::memcpy(buf + buflen, p, take);
      buflen += take;
      p += take;
      len -= take;
      if (buflen == 64) {
        compress(buf);
        buflen = 0;
      }
    }
    while (len >= 64) {
      compress(p);
      p += 64;
      len -= 64;
    }
    if (len > 0) {
      std::memcpy(buf, p, len);
      buflen = len;
    }
  }

  void final(uint8_t out[32]) {
    buf[buflen++] = 0x80;
    if (buflen > 56) {
      std::memset(buf + buflen, 0, 64 - buflen);
      compress(buf);
      buflen = 0;
    }
    std::memset(buf + buflen, 0, 56 - buflen);
    for (int i = 0; i < 8; ++i) {
      buf[56 + i] = static_cast<uint8_t>(total_bits >> (56 - 8 * i));
    }
    compress(buf);
    for (int i = 0; i < 8; ++i) {
      out[4 * i] = static_cast<uint8_t>(h[i] >> 24);
      out[4 * i + 1] = static_cast<uint8_t>(h[i] >> 16);
      out[4 * i + 2] = static_cast<uint8_t>(h[i] >> 8);
      out[4 * i + 3] = static_cast<uint8_t>(h[i]);
    }
  }
};

static inline void append_sha256(std::vector<uint8_t> &dst, const void *p1, size_t n1, const void *p2 = nullptr,
                                 size_t n2 = 0) {
  Sha256 s;
  s.init();
  if (n1) s.update(p1, n1);
  if (n2) s.update(p2, n2);
  size_t off = dst.size();
  dst.resize(off + 32);
  s.final(dst.data() + off);
}

// Compute per-topic SHA-256 digests directly in C++ without piping multi-GB frames to Python.
// Topic order matches check_replay.TOPICS:
// 0:/clock 1:/imu/data 2:/lidar/points 3:/camera/image_raw 4:/camera/camera_info
// 5:/tf_static 6:/ground_truth/pose 7:/ground_truth/velocity
int cmd_digests(const fs::path &bag_dir) {
  BagDecompressor dec(bag_dir / "recording.ilbag");
  std::vector<uint8_t> topics[8];
  topics[0].reserve(32 * 32768);
  topics[1].reserve(32 * 16384);
  topics[2].reserve(32 * 1024);
  topics[3].reserve(32 * 2048);
  topics[4].reserve(32 * 2048);
  topics[5].reserve(32);
  topics[6].reserve(32 * 16384);
  topics[7].reserve(32 * 16384);

  if (!dec.sensors_json().empty()) {
    append_sha256(topics[5], dec.sensors_json().data(), dec.sensors_json().size());
  }

  ironlark::WireHeader wh;
  std::vector<uint8_t> payload;
  while (dec.next_frame(wh, payload)) {
    switch (wh.kind) {
      case ironlark::KIND_CLOCK:
        append_sha256(topics[0], &wh, sizeof(wh));
        break;
      case ironlark::KIND_IMU:
        append_sha256(topics[1], &wh, sizeof(wh), payload.data(), payload.size());
        break;
      case ironlark::KIND_LIDAR:
        append_sha256(topics[2], &wh, sizeof(wh), payload.data(), payload.size());
        break;
      case ironlark::KIND_IMAGE:
        append_sha256(topics[3], &wh, sizeof(wh), payload.data(), payload.size());
        append_sha256(topics[4], &wh, 16, payload.data(), std::min<size_t>(payload.size(), 4));
        break;
      case ironlark::KIND_TRUTH:
        append_sha256(topics[6], &wh, 16, payload.data(), std::min<size_t>(payload.size(), 56));
        if (payload.size() >= 80) {
          append_sha256(topics[7], &wh, 16, payload.data() + 56, 24);
        } else {
          append_sha256(topics[7], &wh, 16);
        }
        break;
      default:
        break;
    }
  }

  for (int i = 0; i < 8; ++i) {
    uint32_t count = static_cast<uint32_t>(topics[i].size() / 32);
    if (std::fwrite(&count, sizeof(count), 1, stdout) != 1) return 1;
    if (!topics[i].empty() && std::fwrite(topics[i].data(), 1, topics[i].size(), stdout) != topics[i].size()) return 1;
  }
  std::fflush(stdout);
  return 0;
}

}  // namespace

int main(int argc, char **argv) {
  std::signal(SIGINT, on_sig);
  std::signal(SIGTERM, on_sig);
  if (argc < 3) {
    std::fprintf(stderr,
                 "Usage:\n"
                 "  ilbag record <shm_name> <bag_dir>\n"
                 "  ilbag play <bag_dir> [--shm <name>] [--wait-readers N] [--realtime]\n"
                 "  ilbag info <bag_dir>\n"
                 "  ilbag stream <bag_dir>\n"
                 "  ilbag digests <bag_dir>\n");
    return 2;
  }
  try {
    std::string cmd = argv[1];
    if (cmd == "record") {
      if (argc < 4) return 2;
      return cmd_record(argv[2], argv[3]);
    }
    if (cmd == "info") {
      return cmd_info(argv[2]);
    }
    if (cmd == "stream") {
      return cmd_stream(argv[2]);
    }
    if (cmd == "digests") {
      return cmd_digests(argv[2]);
    }
    if (cmd == "play") {
      fs::path bag_dir = argv[2];
      std::string shm_name = "/ironlark-replay-" + std::to_string(::getpid());
      int wait_readers = 0;
      bool realtime = false;
      for (int i = 3; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--shm" && i + 1 < argc)
          shm_name = argv[++i];
        else if (arg == "--wait-readers" && i + 1 < argc)
          wait_readers = std::atoi(argv[++i]);
        else if (arg == "--realtime")
          realtime = true;
      }
      return cmd_play(bag_dir, shm_name, wait_readers, realtime);
    }
    std::fprintf(stderr, "Unknown command: %s\n", cmd.c_str());
    return 2;
  } catch (const std::exception &e) {
    std::fprintf(stderr, "ilbag error: %s\n", e.what());
    return 1;
  }
}
