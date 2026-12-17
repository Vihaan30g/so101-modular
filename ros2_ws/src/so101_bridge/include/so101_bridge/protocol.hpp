#pragma once
// Line protocol v2 (mirror of server/so101_server/protocol.py).
//   ROS -> server: P2 <t> p0..p5 | V2 <t> v0..v5 | M2 <id> <mode> | R2 <id>
//   server -> ROS: S2 <t> mode fault mask p0..p5 i0..i5 | L2 ... | A2 <id> ok|err text | E2 <t> level text
#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <optional>
#include <sstream>
#include <string>

namespace so101
{
constexpr std::array<const char *, 6> kJointNames{
  "shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"};

inline double wallTime()
{
  return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
}

inline std::string formatVector(const char * tag, const std::array<double, 6> & v)
{
  std::ostringstream s;
  s << std::setprecision(17) << tag << ' ' << wallTime();
  for (double x : v) {s << ' ' << x;}
  s << '\n';
  return s.str();
}

struct State
{
  int mode{0};
  int fault{0};
  int mask{0};
  std::array<double, 6> pos{};
  std::array<double, 6> cur_ma{};
};

inline std::optional<State> parseState(std::istringstream & in)
{
  State st;
  double t;
  if (!(in >> t >> st.mode >> st.fault >> st.mask)) {return std::nullopt;}
  for (auto & p : st.pos) {if (!(in >> p) || !std::isfinite(p)) {return std::nullopt;}}
  for (auto & c : st.cur_ma) {if (!(in >> c) || !std::isfinite(c)) {return std::nullopt;}}
  return st;
}

inline const char * modeName(int m)
{
  return m == 1 ? "position" : m == 2 ? "velocity" : "unknown";
}
inline const char * faultText(int f)
{
  switch (f) {
    case 0: return "none";
    case 1: return "over-current: motion stopped, torque limited";
    case 2: return "over-current persisted: torque disabled";
    case 3: return "motor bus communication lost";
    default: return "internal error";
  }
}
}  // namespace so101
