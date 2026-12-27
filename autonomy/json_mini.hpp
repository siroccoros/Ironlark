#pragma once
// Tiny zero-dependency JSON parser + writer for Ironlark C++20 tools & autonomy.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <stdexcept>
#include <string>
#include <string_view>
#include <variant>
#include <vector>

namespace ironlark::json {

struct Value;
using Object = std::map<std::string, Value, std::less<>>;
using Array = std::vector<Value>;

struct Value {
  std::variant<std::nullptr_t, bool, double, std::string, Array, Object> v;

  Value() noexcept : v(nullptr) {}
  Value(std::nullptr_t) noexcept : v(nullptr) {}
  Value(bool b) noexcept : v(b) {}
  Value(int i) noexcept : v(static_cast<double>(i)) {}
  Value(int64_t i) noexcept : v(static_cast<double>(i)) {}
  Value(double d) noexcept : v(d) {}
  Value(const char *s) : v(std::string(s)) {}
  Value(std::string s) noexcept : v(std::move(s)) {}
  Value(Array a) noexcept : v(std::move(a)) {}
  Value(Object o) noexcept : v(std::move(o)) {}

  bool is_null() const noexcept { return std::holds_alternative<std::nullptr_t>(v); }
  bool is_bool() const noexcept { return std::holds_alternative<bool>(v); }
  bool is_num() const noexcept { return std::holds_alternative<double>(v); }
  bool is_str() const noexcept { return std::holds_alternative<std::string>(v); }
  bool is_arr() const noexcept { return std::holds_alternative<Array>(v); }
  bool is_obj() const noexcept { return std::holds_alternative<Object>(v); }

  bool as_bool() const { return std::get<bool>(v); }
  double as_num() const { return std::get<double>(v); }
  int64_t as_i64() const { return static_cast<int64_t>(std::llround(std::get<double>(v))); }
  const std::string &as_str() const { return std::get<std::string>(v); }
  const Array &as_arr() const { return std::get<Array>(v); }
  const Object &as_obj() const { return std::get<Object>(v); }
  Object &as_obj_mut() { return std::get<Object>(v); }
  Array &as_arr_mut() { return std::get<Array>(v); }

  bool has(std::string_view k) const {
    const auto *o = std::get_if<Object>(&v);
    return o && o->find(k) != o->end();
  }
  const Value &at(std::string_view k) const {
    const auto &o = as_obj();
    auto it = o.find(k);
    if (it == o.end()) throw std::runtime_error("missing JSON key");
    return it->second;
  }
  const Value &operator[](std::string_view k) const noexcept {
    static const Value kNull;
    const auto *o = std::get_if<Object>(&v);
    if (!o) return kNull;
    auto it = o->find(k);
    return it == o->end() ? kNull : it->second;
  }
  const Value &operator[](size_t i) const noexcept {
    static const Value kNull;
    const auto *a = std::get_if<Array>(&v);
    return (a && i < a->size()) ? (*a)[i] : kNull;
  }
  size_t size() const noexcept {
    if (const auto *a = std::get_if<Array>(&v)) return a->size();
    if (const auto *o = std::get_if<Object>(&v)) return o->size();
    return 0;
  }
  double num_or(double def = 0.0) const noexcept {
    const auto *d = std::get_if<double>(&v);
    return d ? *d : def;
  }
  int int_or(int def = 0) const noexcept {
    const auto *d = std::get_if<double>(&v);
    return d ? static_cast<int>(std::llround(*d)) : def;
  }
  int64_t i64_or(int64_t def = 0) const noexcept {
    const auto *d = std::get_if<double>(&v);
    return d ? static_cast<int64_t>(std::llround(*d)) : def;
  }
  const std::string &str_or() const noexcept {
    static const std::string kEmpty;
    const auto *s = std::get_if<std::string>(&v);
    return s ? *s : kEmpty;
  }
};

class Parser {
public:
  explicit Parser(std::string_view src) noexcept : s_(src) {}

  Value parse() {
    skip_ws();
    Value out = parse_val();
    skip_ws();
    if (pos_ != s_.size()) fail("trailing garbage in JSON");
    return out;
  }

private:
  static constexpr int kMaxDepth = 32;
  std::string_view s_;
  size_t pos_ = 0;
  int depth_ = 0;

  [[noreturn]] __attribute__((noinline, cold)) static void fail(const char *msg) { throw std::runtime_error(msg); }

  void skip_ws() noexcept {
    while (pos_ < s_.size() && (s_[pos_] == ' ' || s_[pos_] == '\t' || s_[pos_] == '\n' || s_[pos_] == '\r'))
      ++pos_;
  }
  char peek() const {
    if (pos_ >= s_.size()) fail("unexpected EOF in JSON");
    return s_[pos_];
  }
  char get() {
    char c = peek();
    ++pos_;
    return c;
  }
  bool consume(const char *lit) noexcept {
    size_t len = std::strlen(lit);
    if (s_.substr(pos_, len) == lit) {
      pos_ += len;
      return true;
    }
    return false;
  }

  __attribute__((noinline)) Value parse_val() {
    skip_ws();
    char c = peek();
    if (c == '{') {
      if (++depth_ > kMaxDepth) fail("JSON nesting too deep");
      ++pos_;
      Object out;
      skip_ws();
      if (peek() == '}') {
        ++pos_;
        --depth_;
        return Value(std::move(out));
      }
      for (;;) {
        skip_ws();
        std::string key = parse_str();
        skip_ws();
        if (get() != ':') fail("expected ':'");
        out.emplace(std::move(key), parse_val());
        skip_ws();
        char sep = get();
        if (sep == '}') break;
        if (sep != ',') fail("expected ',' or '}'");
      }
      --depth_;
      return Value(std::move(out));
    }
    if (c == '[') {
      if (++depth_ > kMaxDepth) fail("JSON nesting too deep");
      ++pos_;
      Array out;
      skip_ws();
      if (peek() == ']') {
        ++pos_;
        --depth_;
        return Value(std::move(out));
      }
      for (;;) {
        out.push_back(parse_val());
        skip_ws();
        char sep = get();
        if (sep == ']') break;
        if (sep != ',') fail("expected ',' or ']'");
      }
      --depth_;
      return Value(std::move(out));
    }
    if (c == '"') return Value(parse_str());
    if (c == 't' && consume("true")) return Value(true);
    if (c == 'f' && consume("false")) return Value(false);
    if (c == 'n' && consume("null")) return Value(nullptr);
    if (c == '-' || (c >= '0' && c <= '9')) return Value(parse_num());
    fail("invalid JSON value");
  }

  __attribute__((noinline)) std::string parse_str() {
    if (get() != '"') fail("expected '\"'");
    std::string out;
    while (pos_ < s_.size()) {
      char c = get();
      if (c == '"') return out;
      if (c == '\\') {
        char e = get();
        switch (e) {
          case '"':
            out.push_back('"');
            break;
          case '\\':
            out.push_back('\\');
            break;
          case '/':
            out.push_back('/');
            break;
          case 'b':
            out.push_back('\b');
            break;
          case 'f':
            out.push_back('\f');
            break;
          case 'n':
            out.push_back('\n');
            break;
          case 'r':
            out.push_back('\r');
            break;
          case 't':
            out.push_back('\t');
            break;
          case 'u': {
            if (pos_ + 4 > s_.size()) fail("bad \\u escape");
            unsigned code = 0;
            for (int i = 0; i < 4; ++i) {
              char h = s_[pos_++];
              code <<= 4;
              if (h >= '0' && h <= '9')
                code |= static_cast<unsigned>(h - '0');
              else if (h >= 'a' && h <= 'f')
                code |= static_cast<unsigned>(10 + h - 'a');
              else if (h >= 'A' && h <= 'F')
                code |= static_cast<unsigned>(10 + h - 'A');
              else
                fail("bad hex in \\u escape");
            }
            if (code < 0x80)
              out.push_back(static_cast<char>(code));
            else if (code < 0x800) {
              out.push_back(static_cast<char>(0xC0 | (code >> 6)));
              out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
            } else {
              out.push_back(static_cast<char>(0xE0 | (code >> 12)));
              out.push_back(static_cast<char>(0x80 | ((code >> 6) & 0x3F)));
              out.push_back(static_cast<char>(0x80 | (code & 0x3F)));
            }
            break;
          }
          default:
            fail("invalid JSON escape");
        }
      } else {
        out.push_back(c);
      }
    }
    fail("unterminated JSON string");
  }

  double parse_num() {
    size_t start = pos_;
    if (pos_ < s_.size() && s_[pos_] == '-') ++pos_;
    while (pos_ < s_.size() && s_[pos_] >= '0' && s_[pos_] <= '9')
      ++pos_;
    if (pos_ < s_.size() && s_[pos_] == '.') {
      ++pos_;
      while (pos_ < s_.size() && s_[pos_] >= '0' && s_[pos_] <= '9')
        ++pos_;
    }
    if (pos_ < s_.size() && (s_[pos_] == 'e' || s_[pos_] == 'E')) {
      ++pos_;
      if (pos_ < s_.size() && (s_[pos_] == '+' || s_[pos_] == '-')) ++pos_;
      while (pos_ < s_.size() && s_[pos_] >= '0' && s_[pos_] <= '9')
        ++pos_;
    }
    size_t len = pos_ - start;
    if (len == 0) fail("invalid JSON number");
    char stack_buf[64];
    std::string heap_buf;
    const char *cstr = nullptr;
    if (len < sizeof(stack_buf)) {
      std::memcpy(stack_buf, s_.data() + start, len);
      stack_buf[len] = '\0';
      cstr = stack_buf;
    } else {
      heap_buf.assign(s_.data() + start, len);
      cstr = heap_buf.c_str();
    }
    char *endp = nullptr;
    double val = std::strtod(cstr, &endp);
    if (!endp || endp != cstr + len || !std::isfinite(val)) fail("invalid JSON number");
    return val;
  }
};

inline Value parse(std::string_view s) {
  return Parser(s).parse();
}

inline Value parse_file(const std::string &path) {
  FILE *fp = std::fopen(path.c_str(), "rb");
  if (!fp) throw std::runtime_error("Cannot open " + path);
  std::string raw;
  if (std::fseek(fp, 0, SEEK_END) == 0) {
    long sz = std::ftell(fp);
    if (sz > 0) {
      std::rewind(fp);
      raw.resize(static_cast<size_t>(sz));
      raw.resize(std::fread(raw.data(), 1, raw.size(), fp));
    }
  }
  std::fclose(fp);
  return parse(raw);
}

inline void append_escaped(std::string &out, std::string_view s) {
  out.push_back('"');
  for (unsigned char c : s) {
    switch (c) {
      case '"':
        out += "\\\"";
        break;
      case '\\':
        out += "\\\\";
        break;
      case '\b':
        out += "\\b";
        break;
      case '\f':
        out += "\\f";
        break;
      case '\n':
        out += "\\n";
        break;
      case '\r':
        out += "\\r";
        break;
      case '\t':
        out += "\\t";
        break;
      default:
        if (c < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof(buf), "\\u%04x", c);
          out += buf;
        } else {
          out.push_back(static_cast<char>(c));
        }
    }
  }
  out.push_back('"');
}

inline void append_num(std::string &out, double v, int decimals = -1) {
  if (!std::isfinite(v)) {
    out += "null";
    return;
  }
  char buf[64];
  if (decimals >= 0) {
    double scale = std::pow(10.0, decimals);
    double r = std::round(v * scale) / scale;
    if (r == 0.0) r = 0.0;  // avoid -0.0
    std::snprintf(buf, sizeof(buf), "%.*f", decimals, r);
    // Strip trailing zeros after decimal point unless leaving ".0" isn't needed —
    // keep clean minimal JSON floats like Python's round().
    char *dot = std::strchr(buf, '.');
    if (dot) {
      char *end = buf + std::strlen(buf) - 1;
      while (end > dot + 1 && *end == '0')
        *end-- = '\0';
    }
  } else {
    if (v == 0.0) v = 0.0;
    std::snprintf(buf, sizeof(buf), "%.12g", v);
  }
  out += buf;
}

inline void append_i64(std::string &out, int64_t v) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%lld", static_cast<long long>(v));
  out += buf;
}

inline void append_u64(std::string &out, uint64_t v) {
  char buf[32];
  std::snprintf(buf, sizeof(buf), "%llu", static_cast<unsigned long long>(v));
  out += buf;
}

inline void dump_to(const Value &val, std::string &out, int indent = -1, int depth = 0) {
  if (val.is_null()) {
    out += "null";
    return;
  }
  if (val.is_bool()) {
    out += val.as_bool() ? "true" : "false";
    return;
  }
  if (val.is_num()) {
    double d = val.as_num();
    if (std::isfinite(d) && std::floor(d) == d && std::abs(d) < 9007199254740992.0) {
      append_i64(out, static_cast<int64_t>(d));
    } else {
      append_num(out, d);
    }
    return;
  }
  if (val.is_str()) {
    append_escaped(out, val.as_str());
    return;
  }
  if (val.is_arr()) {
    const auto &a = val.as_arr();
    out.push_back('[');
    for (size_t i = 0; i < a.size(); ++i) {
      if (i) out.push_back(',');
      if (indent >= 0) {
        out.push_back('\n');
        out.append(static_cast<size_t>((depth + 1) * indent), ' ');
      }
      dump_to(a[i], out, indent, depth + 1);
    }
    if (!a.empty() && indent >= 0) {
      out.push_back('\n');
      out.append(static_cast<size_t>(depth * indent), ' ');
    }
    out.push_back(']');
    return;
  }
  const auto &o = val.as_obj();
  out.push_back('{');
  bool first = true;
  for (const auto &[k, v] : o) {
    if (!first) out.push_back(',');
    first = false;
    if (indent >= 0) {
      out.push_back('\n');
      out.append(static_cast<size_t>((depth + 1) * indent), ' ');
    }
    append_escaped(out, k);
    out += (indent >= 0) ? ": " : ":";
    dump_to(v, out, indent, depth + 1);
  }
  if (!o.empty() && indent >= 0) {
    out.push_back('\n');
    out.append(static_cast<size_t>(depth * indent), ' ');
  }
  out.push_back('}');
}

inline std::string dump(const Value &val, int indent = -1) {
  std::string out;
  out.reserve(256);
  dump_to(val, out, indent, 0);
  return out;
}

}  // namespace ironlark::json
