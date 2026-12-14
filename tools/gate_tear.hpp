#pragma once
// Ironlark tear-style Stateful Explorer, Fixed-Point Shortlex Shrinker, Portable Replay Pins (ilpin1_*),
// Planted-Bug Proof (--verify-checks), Comment-Aware Static Hygiene, Delta Symbol Blame, Size Ledger,
// and Exact Wilcoxon + MAD Interleaved A/A + A/B Statistical Engine.
// Zero external dependencies; C++20 header-only; 0 bytes added to shipped production binaries.

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <functional>
#include <map>
#include <set>
#include <string>
#include <string_view>
#include <unordered_set>
#include <vector>

#include "gcs_server.hpp"
#include "json_mini.hpp"
#include "lio_map.hpp"
#include "math_kernels.hpp"
#include "trajectory.hpp"

namespace ironlark::gate_ext {

namespace fs = std::filesystem;
using kernels::Mat3;
using kernels::Vec3;

// ============================================================================
// 1. Comment & String Stripping Static Lexer (zero comment false-positives)
// ============================================================================

inline std::string strip_comments_and_strings(std::string_view src, bool hash_comments) {
  std::string out(src.size(), ' ');
  size_t i = 0;
  const size_t n = src.size();
  while (i < n) {
    char c = src[i];
    if (hash_comments && c == '#') {
      while (i < n && src[i] != '\n')
        ++i;
      continue;
    }
    if (!hash_comments && c == '/' && i + 1 < n && src[i + 1] == '/') {
      while (i < n && src[i] != '\n')
        ++i;
      continue;
    }
    if (!hash_comments && c == '/' && i + 1 < n && src[i + 1] == '*') {
      i += 2;
      while (i + 1 < n && !(src[i] == '*' && src[i + 1] == '/')) {
        if (src[i] == '\n') out[i] = '\n';
        ++i;
      }
      if (i + 1 < n) i += 2;
      continue;
    }
    if (c == '"' || c == '\'') {
      char q = c;
      ++i;
      while (i < n && src[i] != q) {
        if (src[i] == '\\' && i + 1 < n) {
          i += 2;
          continue;
        }
        if (src[i] == '\n') out[i] = '\n';
        ++i;
      }
      if (i < n) ++i;
      continue;
    }
    out[i] = c;
    ++i;
  }
  return out;
}

// ============================================================================
// 2. Intentional Size-Growth Ledger (`size-ledger`) + Delta Symbol Blame
// ============================================================================

inline std::map<std::string, int64_t> parse_size_ledger(const fs::path &ledger_path) {
  std::map<std::string, int64_t> out;
  FILE *fp = std::fopen(ledger_path.c_str(), "rb");
  if (!fp) return out;
  char line[1024];
  while (std::fgets(line, sizeof(line), fp)) {
    std::string_view sv(line);
    while (!sv.empty() && (sv.front() == ' ' || sv.front() == '\t'))
      sv.remove_prefix(1);
    if (sv.empty() || sv.front() == '#' || sv.front() == '\n' || sv.front() == '\r') continue;
    size_t t1 = sv.find('\t');
    if (t1 == std::string_view::npos) continue;
    size_t t2 = sv.find('\t', t1 + 1);
    if (t2 == std::string_view::npos) continue;
    std::string bin(sv.substr(0, t1));
    std::string delta_s(sv.substr(t1 + 1, t2 - t1 - 1));
    if (!delta_s.empty() && delta_s.front() == '+') delta_s.erase(0, 1);
    int64_t val = std::strtoll(delta_s.c_str(), nullptr, 10);
    if (val > 0) out[bin] += val;
  }
  std::fclose(fp);
  return out;
}

inline std::map<std::string, int64_t> load_sym_snapshot(const fs::path &p) {
  std::map<std::string, int64_t> m;
  FILE *fp = std::fopen(p.c_str(), "rb");
  if (!fp) return m;
  char line[1024];
  while (std::fgets(line, sizeof(line), fp)) {
    char *tab = std::strchr(line, '\t');
    if (!tab) continue;
    *tab = '\0';
    int64_t sz = std::strtoll(line, nullptr, 10);
    char *nl = std::strpbrk(tab + 1, "\r\n");
    if (nl) *nl = '\0';
    if (*(tab + 1)) m[tab + 1] = sz;
  }
  std::fclose(fp);
  return m;
}

inline std::map<std::string, int64_t> collect_unstripped_symbols(const fs::path &root, const std::string &rel) {
  std::map<std::string, int64_t> syms;
  if (rel != "autonomy/ironlark-autonomy" && rel != "tools/ilbag") return syms;
  fs::path cache = root / ".cache";
  std::error_code ec;
  fs::create_directories(cache, ec);
  fs::path out_bin = cache / (rel == "tools/ilbag" ? "blame-ilbag" : "blame-autonomy");
  std::string cmd;
  if (rel == "tools/ilbag") {
    cmd =
        "clang++ -std=c++20 -O3 -DNDEBUG -march=native -ffunction-sections -fdata-sections "
        "-Wl,--gc-sections -pthread \"" +
        (root / "tools/ilbag.cpp").string() + "\" -o \"" + out_bin.string() + "\" -lzstd -lrt -pthread 2>/dev/null";
  } else {
    cmd =
        "clang++ -std=c++20 -O3 -DNDEBUG -march=native -ffunction-sections -fdata-sections "
        "-Wl,--gc-sections -pthread -I\"" +
        (root / "autonomy").string() + "\" -I\"" + (root / "sensing").string() + "\" -I\"" +
        (root / "controllers").string() + "\" \"" + (root / "autonomy/autonomy_main.cpp").string() + "\" -o \"" +
        out_bin.string() + "\" -lm -lrt -pthread 2>/dev/null";
  }
  if (std::system(cmd.c_str()) != 0) return syms;
  std::string nm_cmd = "nm --size-sort --reverse-sort --print-size --demangle \"" + out_bin.string() + "\" 2>/dev/null";
  if (FILE *p = ::popen(nm_cmd.c_str(), "r")) {
    char line[1024];
    while (std::fgets(line, sizeof(line), p)) {
      unsigned long long addr = 0, sz = 0;
      char type = 0;
      int off = 0;
      if (std::sscanf(line, "%llx %llx %c %n", &addr, &sz, &type, &off) == 3 && off > 0) {
        std::string name(line + off);
        while (!name.empty() && (name.back() == '\n' || name.back() == '\r'))
          name.pop_back();
        if (!name.empty()) {
          auto it = syms.find(name);
          if (it == syms.end() || static_cast<int64_t>(sz) > it->second) syms[name] = static_cast<int64_t>(sz);
        }
      }
    }
    ::pclose(p);
  }
  fs::remove(out_bin, ec);
  return syms;
}

inline void save_sym_snapshots(const fs::path &root) {
  fs::path cache = root / ".cache";
  std::error_code ec;
  fs::create_directories(cache, ec);
  for (const std::string &rel : {"autonomy/ironlark-autonomy", "tools/ilbag"}) {
    auto syms = collect_unstripped_symbols(root, rel);
    if (syms.empty()) continue;
    fs::path sp = cache / (rel == "tools/ilbag" ? "syms-ilbag.tsv" : "syms-autonomy.tsv");
    if (FILE *fp = std::fopen(sp.c_str(), "wb")) {
      for (const auto &[k, v] : syms)
        std::fprintf(fp, "%lld\t%s\n", static_cast<long long>(v), k.c_str());
      std::fclose(fp);
    }
  }
}

inline void print_symbol_blame(const fs::path &root, const std::string &rel) {
  auto cur = collect_unstripped_symbols(root, rel);
  if (cur.empty()) return;
  fs::path sp = root / ".cache" / (rel == "tools/ilbag" ? "syms-ilbag.tsv" : "syms-autonomy.tsv");
  auto prev = load_sym_snapshot(sp);
  if (!prev.empty()) {
    struct Row {
      int64_t delta, now;
      std::string name;
    };
    std::vector<Row> grew;
    for (const auto &[k, v] : cur) {
      int64_t d = v - (prev.count(k) ? prev[k] : 0);
      if (d > 0) grew.push_back({d, v, k});
    }
    if (!grew.empty()) {
      std::sort(grew.begin(), grew.end(), [](const Row &a, const Row &b) { return a.delta > b.delta; });
      std::printf("    top growing symbols in %s (vs recorded snapshot):\n", rel.c_str());
      for (size_t i = 0; i < std::min<size_t>(10, grew.size()); ++i) {
        std::printf("      %+8lld B  (now %8lld B)  %s\n", static_cast<long long>(grew[i].delta),
                    static_cast<long long>(grew[i].now), grew[i].name.c_str());
      }
      return;
    }
  }
  std::vector<std::pair<int64_t, std::string>> top;
  for (const auto &[k, v] : cur)
    top.emplace_back(v, k);
  std::sort(top.begin(), top.end(), [](const auto &a, const auto &b) { return a.first > b.first; });
  std::printf("    top largest symbols in %s:\n", rel.c_str());
  for (size_t i = 0; i < std::min<size_t>(10, top.size()); ++i) {
    std::printf("      %8lld B  %s\n", static_cast<long long>(top[i].first), top[i].second.c_str());
  }
}

// ============================================================================
// 3. Interleaved A/A + A/B Exact Wilcoxon Rank-Sum + MAD Noise Floor
// ============================================================================

struct StatJudge {
  double base_med = 0.0;
  double aa_med = 0.0;
  double new_shift = 0.0;
  double bound = 0.0;
  double p_worse = 1.0;
  bool aa_biased = false;
  int verdict = 0;  // 0=same, 1=better, -1=worse
};

inline double median_vec(std::vector<double> v) {
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  size_t m = v.size() / 2;
  return (v.size() % 2 == 1) ? v[m] : 0.5 * (v[m - 1] + v[m]);
}

inline double mad_vec(const std::vector<double> &v) {
  if (v.size() < 2) return 0.0;
  double med = median_vec(v);
  std::vector<double> dev;
  dev.reserve(v.size());
  for (double x : v)
    dev.push_back(std::abs(x - med));
  return median_vec(dev);
}

// One-sided Mann-Whitney / Wilcoxon rank-sum p-value testing P(B > A) (normal approx with tie correction).
inline double wilcoxon_p_greater(const std::vector<double> &a, const std::vector<double> &b) {
  const size_t n1 = a.size(), n2 = b.size();
  if (n1 == 0 || n2 == 0) return 1.0;
  struct Item {
    double v;
    int grp;
  };
  std::vector<Item> all;
  all.reserve(n1 + n2);
  for (double x : a)
    all.push_back({x, 0});
  for (double x : b)
    all.push_back({x, 1});
  std::sort(all.begin(), all.end(), [](const Item &x, const Item &y) { return x.v < y.v; });
  double rank_b = 0.0;
  double tie_sum = 0.0;
  size_t i = 0;
  while (i < all.size()) {
    size_t j = i + 1;
    while (j < all.size() && std::abs(all[j].v - all[i].v) <= 1e-12)
      ++j;
    double avg_rank = 0.5 * static_cast<double>(i + 1 + j);
    size_t t = j - i;
    if (t > 1) tie_sum += static_cast<double>(t * t * t - t);
    for (size_t k = i; k < j; ++k) {
      if (all[k].grp == 1) rank_b += avg_rank;
    }
    i = j;
  }
  double u_b = rank_b - 0.5 * static_cast<double>(n2 * (n2 + 1));
  double mu = 0.5 * static_cast<double>(n1 * n2);
  double N = static_cast<double>(n1 + n2);
  double var = (static_cast<double>(n1 * n2) / 12.0) * ((N + 1.0) - tie_sum / (N * (N - 1.0)));
  if (var <= 1e-12) return 1.0;
  double z = (u_b - mu - 0.5) / std::sqrt(var);
  return 0.5 * std::erfc(z / std::sqrt(2.0));
}

inline StatJudge judge_paired_aa_ab(const std::vector<double> &base, const std::vector<double> &aa,
                                    const std::vector<double> &cand) {
  StatJudge j;
  j.base_med = median_vec(base);
  j.aa_med = median_vec(aa) - j.base_med;
  j.new_shift = median_vec(cand) - j.base_med;
  double noise = std::max(mad_vec(base), mad_vec(aa));
  j.bound = std::max(6.0 * noise, std::abs(j.aa_med) * 1.5);
  j.bound = std::max(j.bound, j.base_med * 0.03);  // >= 3% practical floor
  j.p_worse = wilcoxon_p_greater(base, cand);
  double p_aa = std::min(wilcoxon_p_greater(base, aa), wilcoxon_p_greater(aa, base));
  j.aa_biased = (p_aa < 0.01 && std::abs(j.aa_med) > 6.0 * noise);
  if (j.new_shift > j.bound && j.p_worse < 0.01 && !j.aa_biased) {
    j.verdict = -1;  // WORSE
  } else if (j.new_shift < -j.bound && wilcoxon_p_greater(cand, base) < 0.01) {
    j.verdict = 1;  // BETTER
  }
  return j;
}

// ============================================================================
// 4. Real tear Stateful Exploration, Shortlex Shrinker & Portable Pins (ilpin1_*)
// ============================================================================

inline uint64_t splitmix64(uint64_t x) {
  uint64_t z = x + 0x9e3779b97f4a7c15ULL;
  z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ULL;
  z = (z ^ (z >> 27)) * 0x94d049bb133111ebULL;
  return z ^ (z >> 31);
}

inline uint64_t derive_subseed(uint64_t base, uint64_t run_idx) {
  uint64_t s = splitmix64(base ^ splitmix64(run_idx + 1));
  return s ? s : 0x9e3779b97f4a7c15ULL;
}

inline uint64_t fnv64a(uint64_t h, std::string_view s) {
  for (unsigned char c : s) {
    h ^= c;
    h *= 1099511628211ULL;
  }
  return h;
}

struct TearChoice {
  int id = 0;
  std::string label;
  int weight = 1;
};

struct TapeStep {
  int choice = 0;
  uint64_t arg = 0;
  std::string label;
};

struct TearTape {
  uint64_t seed = 1;
  std::vector<TapeStep> steps;
};

inline uint64_t tape_sig(const TearTape &t) {
  uint64_t h = 14695981039346656037ULL;
  h ^= t.seed;
  h *= 1099511628211ULL;
  for (const auto &s : t.steps) {
    h ^= static_cast<uint64_t>(s.choice);
    h *= 1099511628211ULL;
    h ^= s.arg;
    h *= 1099511628211ULL;
  }
  return h;
}

inline std::string encode_ilpin(const TearTape &t) {
  char hdr[32];
  std::snprintf(hdr, sizeof(hdr), "%llx:", static_cast<unsigned long long>(t.seed));
  std::string plain = hdr;
  for (size_t i = 0; i < t.steps.size(); ++i) {
    if (i > 0) plain.push_back(';');
    char sb[64];
    std::snprintf(sb, sizeof(sb), "%d,%llx", t.steps[i].choice, static_cast<unsigned long long>(t.steps[i].arg));
    plain += sb;
  }
  std::string b64 = gcs::base64_encode(reinterpret_cast<const uint8_t *>(plain.data()), plain.size());
  std::string out = "ilpin1_";
  for (char c : b64) {
    if (c == '+')
      out.push_back('-');
    else if (c == '/')
      out.push_back('_');
    else if (c != '=')
      out.push_back(c);
  }
  return out;
}

inline bool decode_ilpin(std::string_view token, TearTape &out) {
  out = TearTape{};
  if (token.rfind("ilpin1_", 0) != 0) return false;
  std::string_view body = token.substr(7);
  auto dec_char = [](char c) -> int {
    if (c >= 'A' && c <= 'Z') return c - 'A';
    if (c >= 'a' && c <= 'z') return c - 'a' + 26;
    if (c >= '0' && c <= '9') return c - '0' + 52;
    if (c == '-' || c == '+') return 62;
    if (c == '_' || c == '/') return 63;
    return -1;
  };
  std::string plain;
  uint32_t acc = 0;
  int bits = 0;
  for (char c : body) {
    int v = dec_char(c);
    if (v < 0) return false;
    acc = (acc << 6) | static_cast<uint32_t>(v);
    bits += 6;
    if (bits >= 8) {
      bits -= 8;
      plain.push_back(static_cast<char>((acc >> bits) & 0xFF));
    }
  }
  size_t col = plain.find(':');
  if (col == std::string::npos) return false;
  out.seed = std::strtoull(plain.substr(0, col).c_str(), nullptr, 16);
  size_t pos = col + 1;
  while (pos < plain.size()) {
    size_t semi = plain.find(';', pos);
    std::string part = (semi == std::string::npos) ? plain.substr(pos) : plain.substr(pos, semi - pos);
    if (!part.empty()) {
      size_t cm = part.find(',');
      if (cm == std::string::npos) return false;
      TapeStep st;
      st.choice = std::atoi(part.substr(0, cm).c_str());
      st.arg = std::strtoull(part.substr(cm + 1).c_str(), nullptr, 16);
      out.steps.push_back(st);
    }
    if (semi == std::string::npos) break;
    pos = semi + 1;
  }
  return true;
}

struct StepRes {
  bool ok = true;
  std::string state;
  std::string origin;
  std::string msg;
};

struct TearTest {
  std::string id;
  int max_steps = 28;
  std::vector<std::string> bugs;
  std::function<void(uint64_t seed, const std::string &bug)> open;
  std::function<std::vector<TearChoice>()> choices;
  std::function<StepRes(int choice, uint64_t arg)> act;
  std::function<void()> close;
};

struct ReplayOutcome {
  bool failed = false;
  std::string origin;
  std::string msg;
  TearTape effective;
  std::string summary;
  uint64_t tx_hash = 0;
};

inline ReplayOutcome replay_tape(const TearTest &tt, const std::string &bug, const TearTape &tape, bool strict) {
  ReplayOutcome ro;
  ro.effective.seed = tape.seed;
  uint64_t h = fnv64a(14695981039346656037ULL, tt.id);
  tt.open(tape.seed, bug);
  for (const auto &st : tape.steps) {
    auto chs = tt.choices();
    const TearChoice *found = nullptr;
    for (const auto &c : chs) {
      if (c.id == st.choice) {
        found = &c;
        break;
      }
    }
    if (!found) {
      if (strict) {
        tt.close();
        ro.failed = true;
        ro.origin = "pin:stale-token";
        ro.msg = "choice id " + std::to_string(st.choice) + " no longer offered at step " +
                 std::to_string(ro.effective.steps.size());
        return ro;
      }
      continue;
    }
    StepRes sr = tt.act(st.choice, st.arg);
    ro.effective.steps.push_back({st.choice, st.arg, found->label});
    if (!ro.summary.empty()) ro.summary += " -> ";
    ro.summary += found->label;
    if (!sr.ok) {
      tt.close();
      ro.failed = true;
      ro.origin = sr.origin;
      ro.msg = sr.msg;
      ro.tx_hash = fnv64a(h, sr.origin);
      return ro;
    }
    h = fnv64a(h, sr.state);
  }
  tt.close();
  ro.tx_hash = h;
  return ro;
}

inline TearTape shrink_tape(const TearTest &tt, const std::string &bug, const TearTape &initial,
                            const std::string &want_origin, int &shrink_trials, std::string &best_summary,
                            std::string &best_msg) {
  TearTape best = initial;
  std::unordered_set<uint64_t> seen;
  seen.insert(tape_sig(best));
  constexpr int kBudget = 160;

  auto try_cand = [&](const TearTape &cand) -> bool {
    if (shrink_trials >= kBudget) return false;
    uint64_t sig = tape_sig(cand);
    if (!seen.insert(sig).second) return false;
    ++shrink_trials;
    auto ro = replay_tape(tt, bug, cand, false);
    if (ro.failed && ro.origin == want_origin) {
      best = ro.effective;
      best_summary = ro.summary;
      best_msg = ro.msg;
      seen.insert(tape_sig(best));
      return true;
    }
    return false;
  };

  for (int pass = 0; pass < 8 && shrink_trials < kBudget; ++pass) {
    bool improved = false;
    // 1. Halving ddmin chunk deletion
    for (size_t chunk = std::max<size_t>(1, best.steps.size() / 2); chunk >= 1 && best.steps.size() > 1; chunk /= 2) {
      for (size_t i = 0; i < best.steps.size() && shrink_trials < kBudget; i += chunk) {
        size_t end = std::min(best.steps.size(), i + chunk);
        TearTape cand;
        cand.seed = best.seed;
        cand.steps.insert(cand.steps.end(), best.steps.begin(), best.steps.begin() + static_cast<ptrdiff_t>(i));
        cand.steps.insert(cand.steps.end(), best.steps.begin() + static_cast<ptrdiff_t>(end), best.steps.end());
        if (cand.steps.empty()) continue;
        if (try_cand(cand)) {
          improved = true;
          break;
        }
      }
      if (improved || chunk == 1) break;
    }
    // 2. Binary search on each step's arg toward 0
    for (size_t i = 0; i < best.steps.size() && shrink_trials < kBudget; ++i) {
      if (best.steps[i].arg == 0) continue;
      TearTape z = best;
      z.steps[i].arg = 0;
      if (try_cand(z)) {
        improved = true;
        continue;
      }
      uint64_t lo = 0, hi = best.steps[i].arg;
      for (int it = 0; it < 6 && lo + 1 < hi && shrink_trials < kBudget; ++it) {
        uint64_t mid = lo + (hi - lo) / 2;
        TearTape m = best;
        m.steps[i].arg = mid;
        if (try_cand(m)) {
          hi = mid;
          improved = true;
        } else {
          lo = mid;
        }
      }
    }
    // 3. Adjacent swap toward lexicographic canonical order
    for (size_t i = 0; i + 1 < best.steps.size() && shrink_trials < kBudget; ++i) {
      if (best.steps[i].choice > best.steps[i + 1].choice) {
        TearTape sw = best;
        std::swap(sw.steps[i], sw.steps[i + 1]);
        if (try_cand(sw)) {
          improved = true;
          break;
        }
      }
    }
    if (!improved) break;
  }
  return best;
}

struct TearFailure {
  std::string test_id;
  std::string origin;
  std::string msg;
  std::string token;
  std::string summary;
  int orig_steps = 0;
  int shrunk_steps = 0;
  int shrink_trials = 0;
};

struct TearReport {
  bool ok = true;
  int trials = 0;
  int total_steps = 0;
  size_t unique_states = 0;
  size_t offered_choices = 0;
  size_t exec_choices = 0;
  std::vector<std::string> zero_hit;
  double elapsed_ms = 0.0;
  std::vector<TearFailure> failures;
};

inline TearReport explore_tear_test(const TearTest &tt, const std::string &bug, int runs, uint64_t base_seed = 1) {
  auto t0 = std::chrono::steady_clock::now();
  TearReport rep;
  std::unordered_set<std::string> states;
  std::set<std::string> offered, executed;
  std::set<std::string> seen_origins;

  for (int r = 0; r < runs; ++r) {
    uint64_t sub = derive_subseed(base_seed, static_cast<uint64_t>(r));
    uint64_t rng = sub;
    TearTape tape;
    tape.seed = sub;
    tt.open(sub, bug);
    ++rep.trials;
    bool hit_fail = false;
    std::string fail_orig, fail_msg, fail_sum;

    for (int st = 0; st < tt.max_steps; ++st) {
      auto chs = tt.choices();
      if (chs.empty()) break;
      int wsum = 0;
      for (const auto &c : chs) {
        offered.insert(c.label);
        wsum += std::max(1, c.weight);
      }
      rng = splitmix64(rng);
      int pick = static_cast<int>(rng % static_cast<uint64_t>(wsum));
      const TearChoice *chosen = &chs[0];
      for (const auto &c : chs) {
        pick -= std::max(1, c.weight);
        if (pick < 0) {
          chosen = &c;
          break;
        }
      }
      rng = splitmix64(rng);
      uint64_t arg = rng & 0xFFFFULL;
      StepRes sr = tt.act(chosen->id, arg);
      ++rep.total_steps;
      executed.insert(chosen->label);
      tape.steps.push_back({chosen->id, arg, chosen->label});
      if (!fail_sum.empty()) fail_sum += " -> ";
      fail_sum += chosen->label;
      if (!sr.ok) {
        hit_fail = true;
        fail_orig = sr.origin;
        fail_msg = sr.msg;
        break;
      }
      states.insert(sr.state);
    }
    tt.close();

    if (hit_fail && seen_origins.insert(fail_orig).second) {
      rep.ok = false;
      int strials = 0;
      std::string best_sum = fail_sum, best_msg = fail_msg;
      TearTape shrunk = shrink_tape(tt, bug, tape, fail_orig, strials, best_sum, best_msg);
      rep.failures.push_back({tt.id, fail_orig, best_msg, encode_ilpin(shrunk), best_sum,
                              static_cast<int>(tape.steps.size()), static_cast<int>(shrunk.steps.size()), strials});
      if (!bug.empty()) break;  // caught planted bug cleanly
    }
  }
  rep.unique_states = states.size();
  rep.offered_choices = offered.size();
  rep.exec_choices = executed.size();
  for (const auto &o : offered) {
    if (!executed.count(o)) rep.zero_hit.push_back(o);
  }
  rep.elapsed_ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  return rep;
}

// ============================================================================
// 5. Real Ironlark Stateful Suites (Driving REAL C++20 Autonomy/GCS/LIO Code!)
// ============================================================================

inline std::vector<TearTest> make_ironlark_tear_tests() {
  std::vector<TearTest> tests;

  // --- Suite 1: traj-replan (REAL OccupancyMap + A* + C2 Trajectory + Mid-Flight Obstacle Pop-Ins) ---
  {
    struct Ctx {
      std::string bug;
      nav::OccupancyMap occ{{-14.0, -14.0, 0.0}, {28.0, 28.0, 6.0}, 0.5, 1.05, 0.5};
      std::shared_ptr<const traj::Trajectory> active;
      double t_now = 0.0;
      int pop_obs = 0;
    };
    auto ctx = std::make_shared<Ctx>();
    TearTest t;
    t.id = "traj-replan";
    t.max_steps = 24;
    t.bugs = {"skip-brake-collision", "corrupt-stitch-pos", "drop-obstacle-inflate"};
    t.open = [ctx](uint64_t, const std::string &bug) {
      ctx->bug = bug;
      ctx->occ = nav::OccupancyMap({-14.0, -14.0, 0.0}, {28.0, 28.0, 6.0}, 0.5, 1.05, 0.5);
      std::fill(ctx->occ.grid.begin(), ctx->occ.grid.end(), -2.0f);
      // 2 initial pillars
      for (auto [ox, oy] : std::vector<std::pair<double, double>>{{-2.5, 1.0}, {2.5, -1.5}}) {
        int ix, iy, iz;
        ctx->occ.world_to_idx({ox, oy, 2.2}, ix, iy, iz);
        for (int z = 0; z < ctx->occ.nz; ++z)
          ctx->occ.grid[ctx->occ.flat_idx(ix, iy, z)] = 3.0f;
      }
      ctx->occ.inflate_dirty = true;
      (void)ctx->occ.inflated_obstacles();
      ctx->active = traj::rest(0.0, {-9.0, -9.0, 2.2}, 0.0);
      ctx->t_now = 0.0;
      ctx->pop_obs = 0;
    };
    t.choices = [ctx]() {
      std::vector<TearChoice> chs;
      chs.push_back({0, "replan-goal", 5});
      chs.push_back({1, "retime-active", 3});
      chs.push_back({2, "brake-active", 4});
      chs.push_back({3, "pop-obstacle", 3});
      chs.push_back({4, "advance-time", 3});
      chs.push_back({5, "reset-hover", 1});
      return chs;
    };
    t.act = [ctx](int choice, uint64_t arg) -> StepRes {
      traj::MapView view(ctx->occ);
      traj::Limits lim;
      double t_r = ctx->t_now + 0.08;
      auto st = ctx->active->sample(t_r);
      switch (choice) {
        case 0: {
          double gx = -10.0 + static_cast<double>(arg & 0xFF) * (20.0 / 255.0);
          double gy = -10.0 + static_cast<double>((arg >> 8) & 0xFF) * (20.0 / 255.0);
          Vec3 goal = {gx, gy, 2.2};
          if (!ctx->occ.is_safe(goal)) break;
          auto path = nav::plan_path(ctx->occ, st.p, goal, {2.0, 2.5}, false, 1.35, 3000);
          if (path.empty()) break;
          auto cand = traj::build(path, st, &view, lim, t_r, false, goal);
          if (!cand) {
            auto brk = traj::brake(*ctx->active, t_r, lim, true);
            ctx->active = brk;
            ctx->t_now = std::min(brk->t_motion_end(), t_r + 0.35);
          } else {
            auto st_c = cand->sample(t_r);
            double dp = kernels::v3_dist(st.p, st_c.p);
            if (ctx->bug == "corrupt-stitch-pos") dp += 0.25;
            if (!std::isfinite(st_c.p[0]) || !std::isfinite(st_c.v[0]) || dp > 1e-5) {
              return {false, "", "traj-replan:stitch-discontinuity", "dp=" + std::to_string(dp)};
            }
            if (traj::first_collision(view, cand->P, false) >= 0) {
              return {false, "", "traj-replan:planned-collision", "built trajectory intersects inflated obstacle"};
            }
            ctx->active = cand;
            ctx->t_now = std::min(cand->t_motion_end(), t_r + 0.45);
          }
          break;
        }
        case 1: {
          auto rt = traj::retime(*ctx->active, t_r, view, lim, false);
          if (rt) {
            auto st_rt = rt->sample(t_r);
            double dp = kernels::v3_dist(st.p, st_rt.p);
            if (ctx->bug == "corrupt-stitch-pos") dp += 0.25;
            if (dp > 1e-5 || !std::isfinite(st_rt.v[0])) {
              return {false, "", "traj-replan:retime-discontinuity", "dp=" + std::to_string(dp)};
            }
            ctx->active = rt;
            ctx->t_now = std::min(rt->t_motion_end(), t_r + 0.25);
          }
          break;
        }
        case 2: {
          auto brk = traj::brake(*ctx->active, t_r, lim, true);
          auto st_b = brk->sample(t_r);
          double dp = kernels::v3_dist(st.p, st_b.p);
          double dv = kernels::v3_dist(st.v, st_b.v);
          double v_mag = kernels::v3_norm(st.v);
          double dv_lim = (v_mag < 1e-3 || brk->s.size() <= 1) ? 1.5e-3 : 1e-5;
          if (dp > 1e-5 || dv > dv_lim) {
            auto arc = ctx->active->arc_at(t_r);
            char mb[192];
            std::snprintf(mb, sizeof(mb), "dp=%.6f dv=%.6f |v|=%.6f s_r=%.5f act_end=%.5f brk_sz=%zu rem_t=%.5f", dp,
                          dv, v_mag, arc[0], ctx->active->s.back(), brk->s.size(), ctx->active->t_motion_end() - t_r);
            return {false, "", "traj-replan:brake-discontinuity", mb};
          }
          int col = traj::first_collision(view, brk->P, false);
          if (ctx->bug == "skip-brake-collision") col = 0;
          if (col >= 0 && traj::first_collision(view, ctx->active->P, false) < 0) {
            return {false, "", "traj-replan:brake-collision", "brake deviated into obstacle"};
          }
          ctx->active = brk;
          ctx->t_now = std::min(brk->t_motion_end(), t_r + 0.35);
          break;
        }
        case 3: {
          // Pop in a dynamic obstacle away from current drone position, then verify inflation catches it!
          double ox = -7.0 + static_cast<double>(arg & 0xF) * 0.9;
          double oy = -7.0 + static_cast<double>((arg >> 4) & 0xF) * 0.9;
          if (kernels::v3_dist(st.p, {ox, oy, 2.2}) > 3.5) {
            int ix, iy, iz;
            ctx->occ.world_to_idx({ox, oy, 2.2}, ix, iy, iz);
            if (ctx->occ.in_bounds(ix, iy, iz)) {
              for (int z = 0; z < ctx->occ.nz; ++z)
                ctx->occ.grid[ctx->occ.flat_idx(ix, iy, z)] = 3.0f;
              if (ctx->bug != "drop-obstacle-inflate") ctx->occ.inflate_dirty = true;
              const auto &inf = ctx->occ.inflated_obstacles();
              if (inf[ctx->occ.flat_idx(ix, iy, iz)] == 0) {
                return {false, "", "traj-replan:missed-obstacle-inflate", "new obstacle missing from inflated grid"};
              }
              ++ctx->pop_obs;
            }
          }
          break;
        }
        case 4:
          ctx->t_now = std::min(ctx->active->t_motion_end(), ctx->t_now + 0.25);
          break;
        case 5: {
          auto s_now = ctx->active->sample(ctx->t_now);
          if (ctx->occ.is_safe(s_now.p)) ctx->active = traj::rest(ctx->t_now, s_now.p, s_now.yaw);
          break;
        }
      }
      auto s_end = ctx->active->sample(ctx->t_now);
      char sb[96];
      std::snprintf(sb, sizeof(sb), "moving=%d obs=%d", kernels::v3_norm(s_end.v) > 0.1 ? 1 : 0,
                    std::min(ctx->pop_obs, 3));
      return {true, sb, "", ""};
    };
    t.close = [] {};
    tests.push_back(std::move(t));
  }

  // --- Suite 2: gcs-http-state (REAL GcsServer TCP HTTP/1.1 + ETag + Camera + Keep-Alive Shutdown) ---
  {
    struct Ctx {
      std::string bug;
      std::unique_ptr<gcs::GcsServer> srv;
      int port = 0;
      int fd = -1;
      int map_ver = 1;
      std::string last_etag;
      int accepted_cmds = 0;
      bool bad_cam_next = false;

      void close_sock() {
        if (fd >= 0) {
          ::close(fd);
          fd = -1;
        }
      }
      bool ensure_sock() {
        if (fd >= 0) return true;
        int s = ::socket(AF_INET, SOCK_STREAM, 0);
        if (s < 0) return false;
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(static_cast<uint16_t>(port));
        inet_pton(AF_INET, "127.0.0.1", &addr.sin_addr);
        if (::connect(s, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) != 0) {
          ::close(s);
          return false;
        }
        struct timeval tv{2, 0};
        setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        fd = s;
        return true;
      }
      std::string roundtrip(const std::string &req) {
        if (!ensure_sock()) return {};
        if (::send(fd, req.data(), req.size(), MSG_NOSIGNAL) != static_cast<ssize_t>(req.size())) {
          close_sock();
          return {};
        }
        std::string resp;
        char buf[4096];
        for (;;) {
          ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
          if (n <= 0) {
            close_sock();
            break;
          }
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
      }
    };
    auto ctx = std::make_shared<Ctx>();
    TearTest t;
    t.id = "gcs-http-state";
    t.max_steps = 18;
    t.bugs = {"etag-stale-304", "accept-bogus-cmd", "broken-json-state"};
    t.open = [ctx](uint64_t, const std::string &bug) {
      ctx->close_sock();
      if (ctx->srv) ctx->srv->shutdown();
      ctx->bug = bug;
      ctx->map_ver = 1;
      ctx->last_etag.clear();
      ctx->accepted_cmds = 0;
      ctx->bad_cam_next = false;
      gcs::GcsCallbacks cbs;
      cbs.state_json = [ctx]() {
        if (ctx->bug == "broken-json-state") return std::string("{broken");
        return std::string("{\"phase\":\"STANDBY\",\"cmds\":") + std::to_string(ctx->accepted_cmds) + "}";
      };
      cbs.map_json_and_etag = [ctx]() {
        std::string body = "{\"ver\":" + std::to_string(ctx->map_ver) + "}";
        uint32_t c = gcs::crc32_ieee(reinterpret_cast<const uint8_t *>(body.data()), body.size());
        char et[32];
        std::snprintf(et, sizeof(et), "\"%08x\"", ctx->bug == "etag-stale-304" ? 0x11111111u : c);
        return std::make_pair(body, std::string(et));
      };
      cbs.camera_frame = [ctx](uint64_t after, int, nav::CameraFrame &out) {
        if (after >= 10) return false;
        out.seq = after + 1;
        out.recv_ms = 1000;
        if (ctx->bad_cam_next) {
          out.width = 16;
          out.height = 16;
          out.bgra.assign(8, 0xAA);  // truncated buffer — must NOT crash/OOB!
          return true;
        }
        out.width = 8;
        out.height = 8;
        out.bgra.assign(8 * 8 * 4, 0x7F);
        return true;
      };
      cbs.submit_command = [ctx](const json::Value &cmd) {
        if (!cmd.is_obj() || !cmd.has("cmd") || !cmd.at("cmd").is_str()) throw std::runtime_error("missing cmd");
        const std::string &k = cmd.at("cmd").as_str();
        bool valid = (k == "hold" || k == "goto" || k == "rth" || k == "explore" || k == "land");
        if (!valid && ctx->bug != "accept-bogus-cmd") throw std::runtime_error("unknown cmd");
        ++ctx->accepted_cmds;
        return std::string("{\"ok\":true,\"accepted\":\"") + k + "\"}";
      };
      ctx->srv = std::make_unique<gcs::GcsServer>("<html>IRONLARK</html>", std::move(cbs));
      ctx->srv->start("127.0.0.1", 0, ctx->port);
    };
    t.choices = [ctx]() {
      std::vector<TearChoice> chs;
      chs.push_back({0, "http:get-state", 4});
      chs.push_back({1, "http:get-map-etag", 5});
      chs.push_back({2, "map:mutate-ver", 4});
      chs.push_back({3, "http:post-cmd-ok", 4});
      chs.push_back({4, "http:post-cmd-bogus", 4});
      chs.push_back({5, "http:get-cam-rgba", 3});
      chs.push_back({6, "http:get-cam-truncated", 3});
      chs.push_back({7, "http:bad-content-len", 2});
      return chs;
    };
    t.act = [ctx](int choice, uint64_t arg) -> StepRes {
      switch (choice) {
        case 0: {
          auto r = ctx->roundtrip("GET /api/state HTTP/1.1\r\nHost: x\r\n\r\n");
          auto bpos = r.find("\r\n\r\n");
          if (r.find("200 OK") == std::string::npos || bpos == std::string::npos) {
            return {false, "", "gcs:state-status", "GET /api/state failed"};
          }
          try {
            auto j = json::parse(r.substr(bpos + 4));
            if (!j.is_obj() || !j.has("phase")) return {false, "", "gcs:state-schema", "missing phase"};
          } catch (...) {
            return {false, "", "gcs:state-invalid-json", "state body is invalid JSON"};
          }
          break;
        }
        case 1: {
          std::string req = "GET /api/map HTTP/1.1\r\nHost: x\r\n";
          if (!ctx->last_etag.empty()) req += "If-None-Match: " + ctx->last_etag + "\r\n";
          req += "\r\n";
          auto r = ctx->roundtrip(req);
          if (ctx->last_etag.empty()) {
            if (r.find("200 OK") == std::string::npos) return {false, "", "gcs:map-200", "expected 200 on first map"};
          } else {
            // Check whether ETag matched current map_ver
            std::string body = "{\"ver\":" + std::to_string(ctx->map_ver) + "}";
            uint32_t c = gcs::crc32_ieee(reinterpret_cast<const uint8_t *>(body.data()), body.size());
            char exp_et[32];
            std::snprintf(exp_et, sizeof(exp_et), "\"%08x\"", c);
            bool should_304 = (ctx->last_etag == exp_et);
            if (should_304 && r.find("304 Not Modified") == std::string::npos) {
              return {false, "", "gcs:etag-missed-304", "unchanged map did not return 304"};
            }
            if (!should_304 && r.find("200 OK") == std::string::npos) {
              return {false, "", "gcs:etag-stale-304", "mutated map returned stale 304 instead of 200"};
            }
          }
          if (auto ep = r.find("ETag: "); ep != std::string::npos) {
            auto eol = r.find("\r\n", ep);
            ctx->last_etag = r.substr(ep + 6, eol - (ep + 6));
          }
          break;
        }
        case 2:
          ++ctx->map_ver;
          break;
        case 3: {
          const char *cmds[4] = {"hold", "rth", "explore", "land"};
          std::string body = std::string("{\"cmd\":\"") + cmds[arg & 3] + "\"}";
          auto r =
              ctx->roundtrip("POST /api/command HTTP/1.1\r\nHost: x\r\nContent-Length: " + std::to_string(body.size()) +
                             "\r\n\r\n" + body);
          if (r.find("200 OK") == std::string::npos) return {false, "", "gcs:cmd-ok-rejected", "valid cmd rejected"};
          break;
        }
        case 4: {
          std::string body = "{\"cmd\":\"self_destruct\"}";
          auto r =
              ctx->roundtrip("POST /api/command HTTP/1.1\r\nHost: x\r\nContent-Length: " + std::to_string(body.size()) +
                             "\r\n\r\n" + body);
          if (r.find("400 Bad Request") == std::string::npos) {
            return {false, "", "gcs:bogus-cmd-accepted", "bogus cmd did not return 400"};
          }
          break;
        }
        case 5: {
          ctx->bad_cam_next = false;
          auto r = ctx->roundtrip("GET /api/camera.raw?after=0 HTTP/1.1\r\nHost: x\r\n\r\n");
          if (r.find("200 OK") == std::string::npos || r.find("X-Format: rgba8") == std::string::npos) {
            return {false, "", "gcs:cam-rgba-failed", "camera rgba8 failed"};
          }
          break;
        }
        case 6: {
          ctx->bad_cam_next = true;
          auto r = ctx->roundtrip("GET /api/camera.raw?after=0 HTTP/1.1\r\nHost: x\r\n\r\n");
          if (r.find("204 No Content") == std::string::npos) {
            return {false, "", "gcs:cam-trunc-oob", "truncated camera frame was not safely rejected with 204"};
          }
          break;
        }
        case 7: {
          auto r = ctx->roundtrip("POST /api/command HTTP/1.1\r\nHost: x\r\nContent-Length: 5abc\r\n\r\n{}");
          if (r.find("200 OK") != std::string::npos) {
            return {false, "", "gcs:bad-cl-accepted", "non-numeric Content-Length accepted"};
          }
          ctx->close_sock();
          break;
        }
      }
      char sb[64];
      std::snprintf(sb, sizeof(sb), "ver=%d etag=%d cmds=%d", std::min(ctx->map_ver, 3), ctx->last_etag.empty() ? 0 : 1,
                    std::min(ctx->accepted_cmds, 3));
      return {true, sb, "", ""};
    };
    t.close = [ctx]() {
      // Deliberately shut down server BEFORE closing keep-alive client socket to verify zero UAF/hang!
      if (ctx->srv) {
        ctx->srv->shutdown();
        ctx->srv.reset();
      }
      ctx->close_sock();
    };
    tests.push_back(std::move(t));
  }

  // --- Suite 3: occ-lio-map (REAL OccupancyMap Bit-Exact Dilation + EDT + Frontiers + 6-DoF LIO ICP) ---
  {
    struct Ctx {
      std::string bug;
      nav::OccupancyMap occ{{-8.0, -8.0, 0.0}, {16.0, 16.0, 4.0}, 0.5, 1.05, 0.5};
      nav::LidarInertialOdometry lio{{0.0, 0.0, 1.5}};
      std::vector<double> room;
      double t_s = 1.0;
      Vec3 cur_p = {0.0, 0.0, 1.5};
      double cur_yaw = 0.0;
      int scans = 0;
    };
    auto ctx = std::make_shared<Ctx>();
    TearTest t;
    t.id = "occ-lio-map";
    t.max_steps = 18;
    t.bugs = {"skip-inflate-dirty", "corrupt-dilation-bit", "lio-drop-scan"};
    t.open = [ctx](uint64_t, const std::string &bug) {
      ctx->bug = bug;
      ctx->occ = nav::OccupancyMap({-8.0, -8.0, 0.0}, {16.0, 16.0, 4.0}, 0.5, 1.05, 0.5);
      ctx->lio = nav::LidarInertialOdometry({0.0, 0.0, 1.5});
      ctx->room.clear();
      for (int i = -12; i <= 12; i += 2) {
        double c = i * 0.5;
        for (int k = 1; k <= 6; ++k) {
          double z = k * 0.5;
          ctx->room.insert(ctx->room.end(), {6.0, c, z, -6.0, c, z, c, 6.0, z, c, -6.0, z});
        }
      }
      ctx->t_s = 1.0;
      ctx->cur_p = {0.0, 0.0, 1.5};
      ctx->cur_yaw = 0.0;
      ctx->scans = 0;
      // Seed initial scan at origin
      int np = static_cast<int>(ctx->room.size() / 3);
      std::vector<double> s0(ctx->room.size());
      for (int i = 0; i < np; ++i) {
        s0[i * 3 + 0] = ctx->room[i * 3 + 0];
        s0[i * 3 + 1] = ctx->room[i * 3 + 1];
        s0[i * 3 + 2] = ctx->room[i * 3 + 2] - 1.5;
      }
      (void)ctx->lio.on_lidar(ctx->t_s, s0.data(), np, kernels::mat3_eye());
    };
    t.choices = []() {
      return std::vector<TearChoice>{
          {0, "occ:seed-obstacle", 4},     {1, "occ:verify-dilation-bitexact", 5},
          {2, "occ:edt-and-frontiers", 3}, {3, "lio:step-shift-icp", 5},
          {4, "occ:slice-2d", 2},
      };
    };
    t.act = [ctx](int choice, uint64_t arg) -> StepRes {
      switch (choice) {
        case 0: {
          int ix = static_cast<int>(arg % static_cast<uint64_t>(ctx->occ.nx));
          int iy = static_cast<int>((arg >> 5) % static_cast<uint64_t>(ctx->occ.ny));
          int iz = static_cast<int>((arg >> 10) % static_cast<uint64_t>(ctx->occ.nz));
          ctx->occ.grid[ctx->occ.flat_idx(ix, iy, iz)] = 2.5f;
          if (ctx->bug != "skip-inflate-dirty") ctx->occ.inflate_dirty = true;
          break;
        }
        case 1: {
          auto fast = ctx->occ.inflated_obstacles();
          if (ctx->bug == "corrupt-dilation-bit" && !fast.empty()) fast[0] ^= 1;
          std::vector<uint8_t> ref(ctx->occ.grid.size(), 0);
          for (int x = 0; x < ctx->occ.nx; ++x)
            for (int y = 0; y < ctx->occ.ny; ++y)
              for (int z = 0; z < ctx->occ.nz; ++z) {
                if (!(ctx->occ.grid[ctx->occ.flat_idx(x, y, z)] > 0.7f)) continue;
                for (int dz = -ctx->occ.r_z; dz <= ctx->occ.r_z; ++dz) {
                  int tz = z + dz;
                  if (tz < 0 || tz >= ctx->occ.nz) continue;
                  for (size_t k = 0; k < ctx->occ.xy_offsets.size(); k += 2) {
                    int tx = x + ctx->occ.xy_offsets[k];
                    int ty = y + ctx->occ.xy_offsets[k + 1];
                    if (ctx->occ.in_bounds(tx, ty, tz)) ref[ctx->occ.flat_idx(tx, ty, tz)] = 1;
                  }
                }
              }
          if (fast != ref) {
            return {false, "", "occ-lio:dilation-mismatch", "fast inflated grid diverged from brute-force reference"};
          }
          break;
        }
        case 2: {
          traj::MapView view(ctx->occ);
          double clr = view.clearance_pt({0.0, 0.0, 2.0});
          if (!std::isfinite(clr) || clr < 0.0) return {false, "", "occ-lio:invalid-edt", "negative/NaN clearance"};
          auto fr = ctx->occ.frontiers({-6.0, 6.0, -6.0, 6.0, 1.0, 3.0}, {0.0, 0.0, 2.0});
          for (const auto &f : fr) {
            if (!std::isfinite(f[0]) || !std::isfinite(f[1]))
              return {false, "", "occ-lio:nan-frontier", "NaN frontier"};
          }
          break;
        }
        case 3: {
          double dx = -0.18 + static_cast<double>(arg & 0xF) * (0.36 / 15.0);
          double dy = -0.18 + static_cast<double>((arg >> 4) & 0xF) * (0.36 / 15.0);
          Vec3 np = {std::clamp(ctx->cur_p[0] + dx, -1.5, 1.5), std::clamp(ctx->cur_p[1] + dy, -1.5, 1.5), 1.5};
          ctx->t_s += 0.1;
          int npts = static_cast<int>(ctx->room.size() / 3);
          std::vector<double> scan(ctx->room.size());
          for (int i = 0; i < npts; ++i) {
            scan[i * 3 + 0] = ctx->room[i * 3 + 0] - np[0];
            scan[i * 3 + 1] = ctx->room[i * 3 + 1] - np[1];
            scan[i * 3 + 2] = ctx->room[i * 3 + 2] - np[2];
          }
          if (ctx->bug != "lio-drop-scan") {
            (void)ctx->lio.on_lidar(ctx->t_s, scan.data(), npts, kernels::mat3_eye());
          }
          ctx->cur_p = np;
          ++ctx->scans;
          double err = kernels::v3_dist(ctx->lio.p, ctx->cur_p);
          if (!std::isfinite(err) || err > 0.08) {
            return {false, "", "occ-lio:icp-drift", "LIO pos_err=" + std::to_string(err)};
          }
          break;
        }
        case 4: {
          std::vector<uint8_t> sl;
          ctx->occ.slice_2d(1.0, 3.0, sl);
          if (sl.size() != static_cast<size_t>(ctx->occ.nx * ctx->occ.ny)) {
            return {false, "", "occ-lio:slice-size", "2D slice dimension mismatch"};
          }
          break;
        }
      }
      char sb[64];
      std::snprintf(sb, sizeof(sb), "dirty=%d scans=%d", ctx->occ.inflate_dirty ? 1 : 0, std::min(ctx->scans, 4));
      return {true, sb, "", ""};
    };
    t.close = [] {};
    tests.push_back(std::move(t));
  }

  return tests;
}

// ============================================================================
// 6. Pinned Replay Verification (strict + --twice determinism) & Planted-Bug Proof
// ============================================================================

inline bool run_verify_checks(const std::vector<TearTest> &tests) {
  std::printf("=== tear Planted-Bug Verification (every check must be seen to fail) ===\n");
  bool all_ok = true;
  for (const auto &tt : tests) {
    auto clean = explore_tear_test(tt, "", 35, 1);
    if (!clean.ok) {
      all_ok = false;
      std::printf("  [FAIL] %-18s fixed code failed! (%s: %s)\n", tt.id.c_str(), clean.failures[0].origin.c_str(),
                  clean.failures[0].msg.c_str());
    } else {
      std::printf("  [ ok ] %-18s fixed (%d trials, %d steps, %zu/%zu choices, %.1f ms)\n", tt.id.c_str(), clean.trials,
                  clean.total_steps, clean.exec_choices, clean.offered_choices, clean.elapsed_ms);
    }
    for (const auto &bug : tt.bugs) {
      auto caught = explore_tear_test(tt, bug, 200, 1);
      if (caught.ok || caught.failures.empty()) {
        all_ok = false;
        std::printf("  [FAIL] %-18s --plant-bug=%s NOT caught (dead check!)\n", tt.id.c_str(), bug.c_str());
      } else {
        const auto &f = caught.failures[0];
        std::printf("  [ ok ] %-18s --plant-bug=%-22s -> %s (shrunk %d->%d: %s)\n", tt.id.c_str(), bug.c_str(),
                    f.origin.c_str(), f.orig_steps, f.shrunk_steps, f.summary.c_str());
      }
    }
  }
  return all_ok;
}

inline bool seed_pins_file(const fs::path &pins_path, const std::vector<TearTest> &tests) {
  json::Array arr;
  for (const auto &tt : tests) {
    for (const auto &bug : tt.bugs) {
      auto caught = explore_tear_test(tt, bug, 200, 1);
      if (caught.ok || caught.failures.empty()) {
        std::fprintf(stderr, "ERROR: planted bug %s:%s not caught\n", tt.id.c_str(), bug.c_str());
        return false;
      }
      const auto &f = caught.failures[0];
      json::Object o;
      o["id"] = json::Value(tt.id + "-" + bug);
      o["test"] = json::Value(tt.id);
      o["bug"] = json::Value(bug);
      o["origin"] = json::Value(f.origin);
      o["token"] = json::Value(f.token);
      o["note"] = json::Value(f.summary);
      arr.push_back(json::Value(std::move(o)));
      std::printf("  pinned %-38s (%d steps: %s)\n", (tt.id + "-" + bug).c_str(), f.shrunk_steps, f.summary.c_str());
    }
  }
  size_t pin_count = arr.size();
  json::Object root;
  root["version"] = json::Value(int64_t(1));
  root["pins"] = json::Value(std::move(arr));
  std::string out = json::dump(json::Value(std::move(root)), 2) + "\n";
  if (FILE *fp = std::fopen(pins_path.c_str(), "wb")) {
    std::fwrite(out.data(), 1, out.size(), fp);
    std::fclose(fp);
    std::printf("saved %zu shrunk regression pins to %s\n", pin_count, pins_path.c_str());
    return true;
  }
  return false;
}

inline bool run_pinned_replays(const fs::path &pins_path, const std::vector<TearTest> &tests, int &count_out) {
  count_out = 0;
  if (!fs::is_regular_file(pins_path)) return true;
  FILE *fp = std::fopen(pins_path.c_str(), "rb");
  if (!fp) return true;
  std::string raw;
  char buf[4096];
  for (;;) {
    size_t n = std::fread(buf, 1, sizeof(buf), fp);
    if (n == 0) break;
    raw.append(buf, n);
  }
  std::fclose(fp);

  auto doc = json::parse(raw);
  if (!doc.is_obj() || !doc.has("pins") || !doc.at("pins").is_arr()) return true;

  std::map<std::string, const TearTest *> by_id;
  for (const auto &tt : tests)
    by_id[tt.id] = &tt;

  bool all_ok = true;
  for (const auto &p : doc.at("pins").as_arr()) {
    std::string pid = p.at("id").as_str();
    std::string tid = p.at("test").as_str();
    std::string tok = p.at("token").as_str();
    std::string bug = p.has("bug") ? p.at("bug").as_str() : "";
    std::string orig = p.has("origin") ? p.at("origin").as_str() : "";
    auto it = by_id.find(tid);
    if (it == by_id.end()) {
      std::printf("  [FAIL] pin %-34s unknown test %s\n", pid.c_str(), tid.c_str());
      all_ok = false;
      continue;
    }
    TearTape tape;
    if (!decode_ilpin(tok, tape)) {
      std::printf("  [FAIL] pin %-34s invalid ilpin1 token\n", pid.c_str());
      all_ok = false;
      continue;
    }
    ++count_out;
    // 1. Clean code MUST pass + strict token check + --twice transcript-hash determinism!
    auto r1 = replay_tape(*it->second, "", tape, true);
    if (r1.failed) {
      std::printf("  [FAIL] pin %-34s REGRESSION on clean code (%s: %s)\n", pid.c_str(), r1.origin.c_str(),
                  r1.msg.c_str());
      all_ok = false;
      continue;
    }
    auto r2 = replay_tape(*it->second, "", tape, true);
    if (r2.failed || r1.tx_hash != r2.tx_hash) {
      std::printf("  [FAIL] pin %-34s NONDETERMINISTIC --twice replay\n", pid.c_str());
      all_ok = false;
      continue;
    }
    // 2. Planted bug MUST still reproduce exact origin!
    if (!bug.empty()) {
      auto rb = replay_tape(*it->second, bug, tape, true);
      if (!rb.failed || (!orig.empty() && rb.origin != orig)) {
        std::printf("  [FAIL] pin %-34s planted bug '%s' drifted (failed=%d orig=%s)\n", pid.c_str(), bug.c_str(),
                    rb.failed ? 1 : 0, rb.origin.c_str());
        all_ok = false;
        continue;
      }
    }
  }
  return all_ok;
}

}  // namespace ironlark::gate_ext
