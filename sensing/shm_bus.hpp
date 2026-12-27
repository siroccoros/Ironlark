// Lock-free POSIX shared-memory SPMC sensor ring buffer for Ironlark.
// Zero TCP, zero DDS, zero CDR serialization, zero heap allocations on the hot path.
// Single writer (flight_bridge or ilbag play), up to 4 concurrent readers (autonomy, ilbag record).

#pragma once

#include <fcntl.h>
#include <linux/futex.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <climits>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <stdexcept>
#include <string>

namespace ironlark {

// Wire frame format (little-endian, 20-byte header)
constexpr uint8_t KIND_CLOCK = 1;
constexpr uint8_t KIND_IMU = 2;
constexpr uint8_t KIND_LIDAR = 3;
constexpr uint8_t KIND_IMAGE = 4;
constexpr uint8_t KIND_TRUTH = 5;

struct __attribute__((packed)) WireHeader {
  char magic[4];
  uint8_t kind;
  uint8_t pad[3];
  int64_t time_ns;
  uint32_t length;
};
static_assert(sizeof(WireHeader) == 20, "WireHeader must be 20 bytes");

constexpr uint32_t kShmVersion = 1;
constexpr size_t kShmHeaderBytes = 4096;
constexpr size_t kShmRingBytes = 32u * 1024u * 1024u;  // 32 MiB power-of-2 ring
constexpr size_t kShmRingMask = kShmRingBytes - 1;
constexpr size_t kShmTotalBytes = kShmHeaderBytes + kShmRingBytes;
constexpr int kShmMaxReaders = 4;
constexpr size_t kShmMaxSensorsJson = 3072;

inline size_t align8(size_t n) {
  return (n + 7u) & ~size_t(7u);
}

inline int futex_wait(std::atomic<uint32_t> *addr, uint32_t expected, int timeout_ms) {
  struct timespec ts{};
  struct timespec *pts = nullptr;
  if (timeout_ms >= 0) {
    ts.tv_sec = timeout_ms / 1000;
    ts.tv_nsec = (timeout_ms % 1000) * 1000000L;
    pts = &ts;
  }
  return static_cast<int>(
      ::syscall(SYS_futex, reinterpret_cast<uint32_t *>(addr), FUTEX_WAIT, expected, pts, nullptr, 0));
}

inline void futex_wake_all(std::atomic<uint32_t> *addr) {
  ::syscall(SYS_futex, reinterpret_cast<uint32_t *>(addr), FUTEX_WAKE, INT_MAX, nullptr, nullptr, 0);
}

struct alignas(64) ShmReaderSlot {
  std::atomic<uint32_t> state;        // 0 = free, 1 = active, 2 = finished, 3 = initializing
  std::atomic<uint32_t> lossless;     // 1 = writer blocks rather than overwriting unread data
  std::atomic<uint64_t> read_pos;     // byte offset in infinite ring stream
  std::atomic<uint64_t> acked_count;  // total messages consumed
  std::atomic<int32_t> pid;
  uint32_t pad_[7];
};
static_assert(sizeof(ShmReaderSlot) == 64, "ShmReaderSlot must be 64 bytes");

struct ShmStaticMeta {
  double imu_t[3];
  double imu_q[4];
  double imu_acc_noise;
  double imu_gyro_noise;
  double imu_rate_hz;

  double lidar_t[3];
  double lidar_q[4];
  double lidar_noise;
  double lidar_rate_hz;
  int32_t lidar_layers;
  int32_t lidar_horiz_res;

  double cam_t[3];
  double cam_q[4];
  double cam_opt_q[4];
  double cam_fov;
  double cam_rate_hz;
  int32_t cam_width;
  int32_t cam_height;

  int32_t step_ms;
  uint32_t sensors_json_len;
  char sensors_json[kShmMaxSensorsJson];
};

struct alignas(4096) ShmHeader {
  // Cache line 0: immutable identity + startup ready flag
  alignas(64) std::atomic<uint64_t> magic;  // set to kShmMagic with release LAST during init
  uint32_t version;
  uint32_t ring_bytes;
  int32_t writer_pid;
  uint32_t pad0_[11];

  // Cache line 1: writer cursors + reader wakeup futex
  alignas(64) std::atomic<uint64_t> write_pos;
  std::atomic<uint64_t> write_reserve_pos;  // advanced BEFORE writing ring bytes (seqlock guard for lossy readers)
  std::atomic<uint64_t> msg_count;
  std::atomic<uint32_t> ended;  // 0 = running, 1 = clean EOF, 2 = failed
  std::atomic<uint32_t> futex_seq;
  std::atomic<uint32_t> waiters;
  uint32_t pad1_[7];

  // Cache line 2: backpressure wakeup futex (readers -> writer) + LiDAR scan-done futex (autonomy -> observer)
  alignas(64) std::atomic<uint32_t> space_seq;
  std::atomic<uint32_t> writer_waiting;
  std::atomic<int64_t> lidar_done_ms;     // last completed LiDAR scan timestamp (ms), -1 until first scan
  std::atomic<uint32_t> lidar_done_seq;
  std::atomic<uint32_t> lidar_done_waiters;
  uint32_t pad2_[10];

  // Cache lines 3..6: up to 4 concurrent readers
  ShmReaderSlot readers[kShmMaxReaders];

  // Static sensor geometry & config snapshot
  ShmStaticMeta meta;
};
static_assert(sizeof(ShmHeader) <= kShmHeaderBytes, "ShmHeader must fit in 4096 bytes");

constexpr uint64_t kShmMagic = 0x31304d48534c49ULL;  // "ILSHM01\0" LE

#if defined(__SANITIZE_THREAD__)
#define IRONLARK_TSAN 1
#elif defined(__has_feature)
#if __has_feature(thread_sanitizer)
#define IRONLARK_TSAN 1
#endif
#endif

// Helper: copy src[0..n) into ring at logical byte offset pos
inline void ring_write_bytes(uint8_t *ring, uint64_t pos, const void *src, size_t n) {
  const size_t off = static_cast<size_t>(pos & kShmRingMask);
  const size_t first = std::min(n, kShmRingBytes - off);
  const auto *s = static_cast<const uint8_t *>(src);
#ifdef IRONLARK_TSAN
  auto copy_atomic_w = [](uint8_t *dst, const uint8_t *in, size_t len) {
    size_t i = 0;
    while (i < len && (reinterpret_cast<uintptr_t>(dst + i) & 7u) != 0) {
      std::atomic_ref<uint8_t>(dst[i]).store(in[i], std::memory_order_relaxed);
      ++i;
    }
    for (; i + 8 <= len; i += 8) {
      uint64_t v = 0;
      std::memcpy(&v, in + i, 8);
      std::atomic_ref<uint64_t>(*reinterpret_cast<uint64_t *>(dst + i)).store(v, std::memory_order_relaxed);
    }
    for (; i < len; ++i) std::atomic_ref<uint8_t>(dst[i]).store(in[i], std::memory_order_relaxed);
  };
  copy_atomic_w(ring + off, s, first);
  if (first < n) copy_atomic_w(ring, s + first, n - first);
#else
  std::memcpy(ring + off, s, first);
  if (first < n) {
    std::memcpy(ring, s + first, n - first);
  }
#endif
}

// Helper: copy n bytes from ring at logical byte offset pos into dst
inline void ring_read_bytes(const uint8_t *ring, uint64_t pos, void *dst, size_t n) {
  const size_t off = static_cast<size_t>(pos & kShmRingMask);
  const size_t first = std::min(n, kShmRingBytes - off);
  auto *d = static_cast<uint8_t *>(dst);
#ifdef IRONLARK_TSAN
  auto copy_atomic_r = [](uint8_t *out, uint8_t *in, size_t len) {
    size_t i = 0;
    while (i < len && (reinterpret_cast<uintptr_t>(in + i) & 7u) != 0) {
      out[i] = std::atomic_ref<uint8_t>(in[i]).load(std::memory_order_relaxed);
      ++i;
    }
    for (; i + 8 <= len; i += 8) {
      uint64_t v = std::atomic_ref<uint64_t>(*reinterpret_cast<uint64_t *>(in + i)).load(std::memory_order_relaxed);
      std::memcpy(out + i, &v, 8);
    }
    for (; i < len; ++i) out[i] = std::atomic_ref<uint8_t>(in[i]).load(std::memory_order_relaxed);
  };
  uint8_t *mring = const_cast<uint8_t *>(ring);
  copy_atomic_r(d, mring + off, first);
  if (first < n) copy_atomic_r(d + first, mring, n - first);
#else
  std::memcpy(d, ring + off, first);
  if (first < n) {
    std::memcpy(d + first, ring, n - first);
  }
#endif
}

inline std::string normalize_shm_name(const std::string &name) {
  if (name.empty()) return "/ironlark-shm";
  return (name[0] == '/') ? name : ("/" + name);
}

class ShmWriter {
public:
  ShmWriter(const std::string &name, const ShmStaticMeta &meta)
      : name_(normalize_shm_name(name)) {
    ::shm_unlink(name_.c_str());
    fd_ = ::shm_open(name_.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
    if (fd_ < 0) {
      throw std::runtime_error("shm_open(" + name_ + ") failed: " + std::strerror(errno));
    }
    if (::ftruncate(fd_, static_cast<off_t>(kShmTotalBytes)) != 0) {
      ::close(fd_);
      ::shm_unlink(name_.c_str());
      throw std::runtime_error(std::string("ftruncate shm failed: ") + std::strerror(errno));
    }
    void *p = ::mmap(nullptr, kShmTotalBytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
    if (p == MAP_FAILED) {
      ::close(fd_);
      ::shm_unlink(name_.c_str());
      throw std::runtime_error(std::string("mmap shm failed: ") + std::strerror(errno));
    }
    base_ = static_cast<uint8_t *>(p);
    hdr_ = reinterpret_cast<ShmHeader *>(base_);
    ring_ = base_ + kShmHeaderBytes;

    std::memset(base_, 0, kShmHeaderBytes);
    hdr_->version = kShmVersion;
    hdr_->ring_bytes = static_cast<uint32_t>(kShmRingBytes);
    hdr_->writer_pid = ::getpid();
    hdr_->lidar_done_ms.store(-1, std::memory_order_relaxed);
    hdr_->meta = meta;
    hdr_->magic.store(kShmMagic, std::memory_order_release);
  }

  ~ShmWriter() { close_and_unlink(); }

  ShmWriter(const ShmWriter &) = delete;
  ShmWriter &operator=(const ShmWriter &) = delete;

  int active_reader_count() const {
    int n = 0;
    for (int i = 0; i < kShmMaxReaders; ++i) {
      uint32_t st = hdr_->readers[i].state.load(std::memory_order_acquire);
      if (st == 1) ++n;
    }
    return n;
  }

  // Write a single framed message (header + up to two payload chunks) into the ring.
  // Returns false if backpressure timed out on a lossless reader.
  bool write_frame(uint8_t kind, int64_t time_ns, const void *p1, size_t n1, const void *p2 = nullptr, size_t n2 = 0,
                   int backpressure_timeout_ms = 5000) {
    const uint32_t total_payload = static_cast<uint32_t>(n1 + n2);
    const size_t frame_bytes = align8(sizeof(WireHeader) + total_payload);
    if (frame_bytes >= kShmRingBytes) return false;

    const uint64_t wpos = hdr_->write_pos.load(std::memory_order_relaxed);
    auto is_blocked = [&] {
      for (int i = 0; i < kShmMaxReaders; ++i) {
        if (hdr_->readers[i].state.load(std::memory_order_acquire) != 1 ||
            hdr_->readers[i].lossless.load(std::memory_order_relaxed) == 0)
          continue;
        if (wpos - hdr_->readers[i].read_pos.load(std::memory_order_seq_cst) + frame_bytes > kShmRingBytes - 64)
          return true;
      }
      return false;
    };

    // Wait for any active lossless reader so we never overwrite unread recorded data.
    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(backpressure_timeout_ms);
    while (is_blocked()) {
      if (std::chrono::steady_clock::now() >= deadline) return false;
      uint32_t seq = hdr_->space_seq.load(std::memory_order_acquire);
      hdr_->writer_waiting.fetch_add(1, std::memory_order_seq_cst);
      if (is_blocked()) futex_wait(&hdr_->space_seq, seq, 10);
      hdr_->writer_waiting.fetch_sub(1, std::memory_order_acq_rel);
    }

    // Publish reserve cursor BEFORE overwriting ring bytes so lossy readers immediately detect lapping.
    hdr_->write_reserve_pos.store(wpos + frame_bytes, std::memory_order_release);
    std::atomic_thread_fence(std::memory_order_seq_cst);

    WireHeader wh;
    wh.magic[0] = 'I';
    wh.magic[1] = 'R';
    wh.magic[2] = 'L';
    wh.magic[3] = 'K';
    wh.kind = kind;
    wh.pad[0] = wh.pad[1] = wh.pad[2] = 0;
    wh.time_ns = time_ns;
    wh.length = total_payload;

    uint64_t cur = wpos;
    ring_write_bytes(ring_, cur, &wh, sizeof(wh));
    cur += sizeof(wh);
    if (n1 > 0) {
      ring_write_bytes(ring_, cur, p1, n1);
      cur += n1;
    }
    if (n2 > 0) {
      ring_write_bytes(ring_, cur, p2, n2);
      cur += n2;
    }

    hdr_->msg_count.fetch_add(1, std::memory_order_relaxed);
    hdr_->write_pos.store(wpos + frame_bytes, std::memory_order_seq_cst);
    hdr_->futex_seq.fetch_add(1, std::memory_order_release);
    if (hdr_->waiters.load(std::memory_order_seq_cst) > 0) {
      futex_wake_all(&hdr_->futex_seq);
    }
    return true;
  }

  // Signal end of stream and wait for lossless readers (and any live readers) to acknowledge.
  // Returns acknowledged count (or -1 if a lossless reader timed out without acknowledging).
  int64_t finish_and_wait(uint32_t end_code, int timeout_ms, bool *had_lossless = nullptr) {
    if (!hdr_) return -1;
    hdr_->ended.store(end_code, std::memory_order_seq_cst);
    hdr_->futex_seq.fetch_add(1, std::memory_order_release);
    futex_wake_all(&hdr_->futex_seq);

    const uint64_t sent = hdr_->msg_count.load(std::memory_order_acquire);
    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);

    bool any_lossless = false;
    bool any_reader = false;
    for (;;) {
      bool lossless_pending = false;
      any_lossless = false;
      any_reader = false;
      uint64_t min_lossless_ack = UINT64_MAX;
      for (int i = 0; i < kShmMaxReaders; ++i) {
        uint32_t st = hdr_->readers[i].state.load(std::memory_order_acquire);
        if (st == 0) continue;
        any_reader = true;
        if (st == 3) {
          lossless_pending = true;
          continue;
        }
        if (hdr_->readers[i].lossless.load(std::memory_order_acquire) == 0) continue;
        any_lossless = true;
        if (st != 2) {
          lossless_pending = true;
          continue;
        }
        uint64_t ack = hdr_->readers[i].acked_count.load(std::memory_order_acquire);
        if (ack < min_lossless_ack) min_lossless_ack = ack;
      }
      if (had_lossless) *had_lossless = any_lossless;
      if (!lossless_pending) {
        if (any_lossless) {
          return static_cast<int64_t>(min_lossless_ack);
        }
        return any_reader ? static_cast<int64_t>(sent) : -1;
      }
      if (std::chrono::steady_clock::now() >= deadline) {
        return -1;
      }
      uint32_t seq = hdr_->space_seq.load(std::memory_order_acquire);
      hdr_->writer_waiting.fetch_add(1, std::memory_order_acq_rel);
      futex_wait(&hdr_->space_seq, seq, 20);
      hdr_->writer_waiting.fetch_sub(1, std::memory_order_acq_rel);
    }
  }

  void close_and_unlink() {
    if (base_) {
      ::munmap(base_, kShmTotalBytes);
      base_ = nullptr;
      hdr_ = nullptr;
      ring_ = nullptr;
    }
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
    if (!name_.empty()) {
      ::shm_unlink(name_.c_str());
      name_.clear();
    }
  }

private:
  std::string name_;
  int fd_ = -1;
  uint8_t *base_ = nullptr;
  ShmHeader *hdr_ = nullptr;
  uint8_t *ring_ = nullptr;
};

class ShmReader {
public:
  ShmReader() = default;
  ~ShmReader() { detach(); }

  ShmReader(const ShmReader &) = delete;
  ShmReader &operator=(const ShmReader &) = delete;

  bool attach(const std::string &name, bool lossless, int timeout_ms = 30000,
              const std::atomic<bool> *cancel = nullptr) {
    name_ = normalize_shm_name(name);
    auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
    while (std::chrono::steady_clock::now() < deadline) {
      if (cancel && cancel->load(std::memory_order_acquire)) return false;
      int fd = ::shm_open(name_.c_str(), O_RDWR, 0600);
      if (fd < 0) {
        ::usleep(5000);
        continue;
      }
      struct stat st{};
      if (::fstat(fd, &st) != 0 || static_cast<size_t>(st.st_size) < kShmTotalBytes) {
        ::close(fd);
        ::usleep(5000);
        continue;
      }
      void *p = ::mmap(nullptr, kShmTotalBytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
      if (p == MAP_FAILED) {
        ::close(fd);
        ::usleep(5000);
        continue;
      }
      auto *hdr = reinterpret_cast<ShmHeader *>(p);
      if (hdr->magic.load(std::memory_order_acquire) != kShmMagic) {
        ::munmap(p, kShmTotalBytes);
        ::close(fd);
        ::usleep(5000);
        continue;
      }
      for (int i = 0; i < kShmMaxReaders; ++i) {
        uint32_t zero = 0;
        if (!hdr->readers[i].state.compare_exchange_strong(zero, 3, std::memory_order_acq_rel)) continue;
        ::close(fd);  // mmap holds the kernel reference; closing fd saves an FD slot.
        base_ = static_cast<uint8_t *>(p);
        hdr_ = hdr;
        ring_ = base_ + kShmHeaderBytes;
        slot_ = i;
        lossless_ = lossless;
        hdr_->readers[i].pid.store(::getpid(), std::memory_order_relaxed);
        hdr_->readers[i].lossless.store(lossless ? 1u : 0u, std::memory_order_relaxed);
        uint64_t start_pos = lossless ? 0ULL : hdr_->write_pos.load(std::memory_order_acquire);
        read_pos_ = start_pos;
        hdr_->readers[i].read_pos.store(start_pos, std::memory_order_relaxed);
        hdr_->readers[i].acked_count.store(0, std::memory_order_relaxed);
        hdr_->readers[i].state.store(1, std::memory_order_release);
        return true;
      }
      ::munmap(p, kShmTotalBytes);
      ::close(fd);
      ::usleep(5000);
    }
    return false;
  }

  const ShmStaticMeta &meta() const { return hdr_->meta; }
  ShmHeader *header() const { return hdr_; }

  enum class ReadStatus { Ok, Timeout, Eof, Error };

  // Read next message header and invoke callback(hdr, payload_copy_fn) without allocating.
  // Advances read_pos and signals writer if backpressured.
  template <typename Fn>
  ReadStatus read_next(int timeout_ms, Fn &&on_payload, const std::atomic<bool> *cancel = nullptr) {
    if (!hdr_ || slot_ < 0) return ReadStatus::Error;
    for (;;) {
      if (cancel && cancel->load(std::memory_order_acquire)) return ReadStatus::Eof;
      uint64_t wpos = hdr_->write_pos.load(std::memory_order_acquire);
      if (read_pos_ < wpos) {
        auto resync = [&] {
          read_pos_ = hdr_->write_pos.load(std::memory_order_acquire);
          hdr_->readers[slot_].read_pos.store(read_pos_, std::memory_order_release);
          ++lapped_count_;
        };
        if (is_lapped()) {
          resync();
          continue;
        }
        WireHeader wh;
        ring_read_bytes(ring_, read_pos_, &wh, sizeof(wh));
        std::atomic_thread_fence(std::memory_order_seq_cst);
        if (is_lapped()) {
          resync();
          continue;
        }
        if (wh.magic[0] != 'I' || wh.magic[1] != 'R' || wh.magic[2] != 'L' || wh.magic[3] != 'K' ||
            wh.length >= kShmRingBytes - sizeof(WireHeader)) {
          if (!lossless_) {
            resync();
            continue;
          }
          return ReadStatus::Error;
        }
        const size_t frame_bytes = align8(sizeof(WireHeader) + wh.length);
        const uint64_t payload_pos = read_pos_ + sizeof(WireHeader);
        bool torn = false;
        auto copy_payload = [&](void *dst, size_t max_len) -> size_t {
          size_t n = std::min(static_cast<size_t>(wh.length), max_len);
          if (n > 0) ring_read_bytes(ring_, payload_pos, dst, n);
          std::atomic_thread_fence(std::memory_order_seq_cst);
          if (is_lapped()) {
            torn = true;
            return 0;
          }
          return n;
        };
        on_payload(wh, copy_payload);

        if (torn || is_lapped()) {
          resync();
          continue;
        }
        read_pos_ += frame_bytes;
        ++count_;
        hdr_->readers[slot_].read_pos.store(read_pos_, std::memory_order_seq_cst);
        if (lossless_ && hdr_->writer_waiting.load(std::memory_order_seq_cst) > 0) {
          hdr_->space_seq.fetch_add(1, std::memory_order_release);
          futex_wake_all(&hdr_->space_seq);
        }
        return ReadStatus::Ok;
      }

      uint32_t end_code = hdr_->ended.load(std::memory_order_acquire);
      if (end_code != 0) {
        // Re-check write_pos once after seeing ended != 0
        if (read_pos_ < hdr_->write_pos.load(std::memory_order_acquire)) continue;
        return ReadStatus::Eof;
      }

      if (timeout_ms == 0) return ReadStatus::Timeout;
      uint32_t seq = hdr_->futex_seq.load(std::memory_order_acquire);
      hdr_->waiters.fetch_add(1, std::memory_order_seq_cst);
      if (read_pos_ == hdr_->write_pos.load(std::memory_order_seq_cst) &&
          hdr_->ended.load(std::memory_order_seq_cst) == 0) {
        futex_wait(&hdr_->futex_seq, seq, timeout_ms);
      }
      hdr_->waiters.fetch_sub(1, std::memory_order_acq_rel);
      if (read_pos_ == hdr_->write_pos.load(std::memory_order_acquire) &&
          hdr_->ended.load(std::memory_order_acquire) == 0) {
        return ReadStatus::Timeout;
      }
    }
  }

  uint64_t count() const { return count_; }
  uint64_t lapped_count() const { return lapped_count_; }

  void mark_finished() {
    if (hdr_ && slot_ >= 0) {
      hdr_->readers[slot_].acked_count.store(count_, std::memory_order_release);
      hdr_->readers[slot_].state.store(2, std::memory_order_release);
      hdr_->space_seq.fetch_add(1, std::memory_order_release);
      futex_wake_all(&hdr_->space_seq);
      slot_ = -1;
    }
  }

  void detach() {
    mark_finished();
    if (base_) {
      ::munmap(base_, kShmTotalBytes);
      base_ = nullptr;
      hdr_ = nullptr;
      ring_ = nullptr;
    }
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
  }

private:
  bool is_lapped() const noexcept {
    if (lossless_) return false;
    uint64_t rpos = hdr_->write_reserve_pos.load(std::memory_order_acquire);
    return rpos > read_pos_ && (rpos - read_pos_) > kShmRingBytes;
  }

  std::string name_;
  int fd_ = -1;
  uint8_t *base_ = nullptr;
  ShmHeader *hdr_ = nullptr;
  uint8_t *ring_ = nullptr;
  int slot_ = -1;
  bool lossless_ = false;
  uint64_t read_pos_ = 0;
  uint64_t count_ = 0;
  uint64_t lapped_count_ = 0;
};

}  // namespace ironlark
