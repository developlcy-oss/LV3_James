#include "recycle_mission/cycle_log.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <sstream>

namespace recycle_mission
{

std::string json_escape(const std::string & s)
{
  std::string out;
  out.reserve(s.size() + 2);
  for (const char ch : s) {
    const auto c = static_cast<unsigned char>(ch);
    switch (c) {
      case '"': out += "\\\""; break;
      case '\\': out += "\\\\"; break;
      case '\n': out += "\\n"; break;
      case '\r': out += "\\r"; break;
      case '\t': out += "\\t"; break;
      default:
        if (c < 0x20) {
          char buf[8];
          std::snprintf(buf, sizeof(buf), "\\u%04x", c);
          out += buf;
        } else {
          out += ch;  // UTF-8 은 그대로
        }
    }
  }
  return out;
}

namespace
{
std::string num(double v, int prec = 3)
{
  if (!std::isfinite(v)) {
    return "null";
  }
  std::ostringstream o;
  o.setf(std::ios::fixed);
  o.precision(prec);
  o << v;
  return o.str();
}
std::string str(const std::string & s) { return "\"" + json_escape(s) + "\""; }
}  // namespace

std::string to_json(const CycleRecord & r)
{
  std::ostringstream o;
  o << "{\"type\":\"cycle\",\"cycle\":" << r.cycle << ",\"class\":" << str(r.cls)
    << ",\"attempt\":" << r.attempt
    << ",\"object\":{\"frame\":" << str(r.frame) << ",\"x\":" << num(r.x) << ",\"y\":" << num(r.y)
    << ",\"z\":" << num(r.z) << "}"
    << ",\"start\":" << num(r.start) << ",\"end\":" << num(r.end)
    << ",\"cycle_time_s\":" << num(r.end - r.start)
    << ",\"result\":" << str(r.success ? "success" : "fail") << ",\"reason\":" << str(r.reason)
    << ",\"stages\":[";
  for (std::size_t i = 0; i < r.stages.size(); ++i) {
    const auto & s = r.stages[i];
    o << (i ? "," : "") << "{\"name\":" << str(s.name) << ",\"start\":" << num(s.start)
      << ",\"end\":" << num(s.end) << ",\"duration_s\":" << num(s.end - s.start)
      << ",\"result\":" << str(s.result) << ",\"reason\":" << str(s.reason) << "}";
  }
  o << "]}";
  return o.str();
}

std::string expand_user(const std::string & path)
{
  if (!path.empty() && path[0] == '~') {
    const char * home = std::getenv("HOME");
    return std::string(home ? home : "") + path.substr(1);
  }
  return path;
}

bool JsonlWriter::open(const std::string & path)
{
  path_ = path;
  std::error_code ec;
  const auto dir = std::filesystem::path(path).parent_path();
  if (!dir.empty()) {
    std::filesystem::create_directories(dir, ec);
    if (ec) {
      error_ = "디렉터리 생성 실패: " + ec.message();
      return false;
    }
  }
  out_.open(path, std::ios::app);
  if (!out_) {
    error_ = "파일 열기 실패: " + path;
    return false;
  }
  return true;
}

void JsonlWriter::write_line(const std::string & line)
{
  if (out_.is_open()) {
    out_ << line << '\n';
    out_.flush();  // 전원이 꺼져도 남도록 매 줄 flush
  }
}

}  // namespace recycle_mission
