#pragma once
// Minimal zero-dependency JSON parser for Ironlark native C++20 controllers.

#include <cctype>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace mini_json {

struct Value {
  enum Type { Null, Bool, Number, String, Array, Object } type = Null;
  bool b = false;
  double num = 0.0;
  std::string str;
  std::vector<Value> arr;
  std::map<std::string, Value> obj;

  bool is_null() const { return type == Null; }
  bool is_bool() const { return type == Bool; }
  bool is_number() const { return type == Number; }
  bool is_string() const { return type == String; }
  bool is_array() const { return type == Array; }
  bool is_object() const { return type == Object; }

  bool contains(const std::string &k) const { return type == Object && obj.find(k) != obj.end(); }
  const Value &operator[](const std::string &k) const {
    static const Value kNull;
    if (type != Object) return kNull;
    auto it = obj.find(k);
    return it == obj.end() ? kNull : it->second;
  }
  const Value &operator[](size_t i) const {
    static const Value kNull;
    return (type == Array && i < arr.size()) ? arr[i] : kNull;
  }
  size_t size() const {
    if (type == Array) return arr.size();
    if (type == Object) return obj.size();
    return 0;
  }
  double as_double(double def = 0.0) const { return type == Number ? num : def; }
  int as_int(int def = 0) const { return type == Number ? static_cast<int>(std::llround(num)) : def; }
  long long as_i64(long long def = 0) const { return type == Number ? std::llround(num) : def; }
  bool as_bool(bool def = false) const { return type == Bool ? b : def; }
  const std::string &as_string() const {
    static const std::string kEmpty;
    return type == String ? str : kEmpty;
  }
};

class Parser {
  const char *p_;
  const char *end_;

  void skip_ws() {
    while (p_ < end_ && (*p_ == ' ' || *p_ == '\t' || *p_ == '\n' || *p_ == '\r'))
      ++p_;
  }
  char peek() {
    skip_ws();
    return p_ < end_ ? *p_ : '\0';
  }
  std::string parse_string() {
    if (p_ >= end_ || *p_ != '"') throw std::runtime_error("JSON: expected '\"'");
    ++p_;
    std::string out;
    while (p_ < end_ && *p_ != '"') {
      if (*p_ == '\\') {
        ++p_;
        if (p_ >= end_) throw std::runtime_error("JSON: unterminated escape");
        switch (*p_++) {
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
            if (end_ - p_ < 4) throw std::runtime_error("JSON: short \\u escape");
            unsigned code = 0;
            for (int i = 0; i < 4; ++i) {
              char c = *p_++;
              code <<= 4;
              if (c >= '0' && c <= '9')
                code |= (c - '0');
              else if (c >= 'a' && c <= 'f')
                code |= (c - 'a' + 10);
              else if (c >= 'A' && c <= 'F')
                code |= (c - 'A' + 10);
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
            out.push_back(*(p_ - 1));
            break;
        }
      } else {
        out.push_back(*p_++);
      }
    }
    if (p_ >= end_ || *p_ != '"') throw std::runtime_error("JSON: unterminated string");
    ++p_;
    return out;
  }

public:
  Parser(const char *data, size_t len) : p_(data), end_(data + len) {}

  Value parse() {
    char c = peek();
    if (c == '{') {
      ++p_;
      Value v;
      v.type = Value::Object;
      if (peek() == '}') {
        ++p_;
        return v;
      }
      for (;;) {
        skip_ws();
        std::string key = parse_string();
        if (peek() != ':') throw std::runtime_error("JSON: expected ':'");
        ++p_;
        v.obj.emplace(std::move(key), parse());
        c = peek();
        if (c == ',') {
          ++p_;
          continue;
        }
        if (c == '}') {
          ++p_;
          break;
        }
        throw std::runtime_error("JSON: expected ',' or '}'");
      }
      return v;
    }
    if (c == '[') {
      ++p_;
      Value v;
      v.type = Value::Array;
      if (peek() == ']') {
        ++p_;
        return v;
      }
      for (;;) {
        v.arr.push_back(parse());
        c = peek();
        if (c == ',') {
          ++p_;
          continue;
        }
        if (c == ']') {
          ++p_;
          break;
        }
        throw std::runtime_error("JSON: expected ',' or ']'");
      }
      return v;
    }
    if (c == '"') {
      Value v;
      v.type = Value::String;
      v.str = parse_string();
      return v;
    }
    if (c == 't' && end_ - p_ >= 4 && std::string(p_, 4) == "true") {
      p_ += 4;
      Value v;
      v.type = Value::Bool;
      v.b = true;
      return v;
    }
    if (c == 'f' && end_ - p_ >= 5 && std::string(p_, 5) == "false") {
      p_ += 5;
      Value v;
      v.type = Value::Bool;
      v.b = false;
      return v;
    }
    if (c == 'n' && end_ - p_ >= 4 && std::string(p_, 4) == "null") {
      p_ += 4;
      return Value{};
    }
    if (c == '-' || (c >= '0' && c <= '9')) {
      char *next = nullptr;
      double num = std::strtod(p_, &next);
      if (next == p_) throw std::runtime_error("JSON: bad number");
      p_ = next;
      Value v;
      v.type = Value::Number;
      v.num = num;
      return v;
    }
    throw std::runtime_error(std::string("JSON: unexpected char '") + c + "'");
  }
};

inline Value parse(const std::string &text) {
  Parser parser(text.data(), text.size());
  return parser.parse();
}

inline Value parse_file(const std::string &path) {
  std::ifstream f(path, std::ios::binary);
  if (!f) throw std::runtime_error("Cannot open " + path);
  std::ostringstream ss;
  ss << f.rdbuf();
  return parse(ss.str());
}

inline std::string escape_string(const std::string &s) {
  std::string out;
  out.reserve(s.size() + 2);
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
  return out;
}

}  // namespace mini_json
