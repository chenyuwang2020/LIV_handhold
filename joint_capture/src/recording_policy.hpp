#pragma once
#include <chrono>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>

namespace recording_policy {
constexpr unsigned all = 7;
// Device bits: MID360 = 1, Hikrobot = 2, X5 = 4. Stream order follows recorder.cpp.
inline bool includes(unsigned devices, unsigned stream) {
  return (devices & (stream < 2 ? 1U : stream == 2 ? 2U : 4U)) != 0;
}
inline unsigned parse(const std::string& value) {
  if (value.size() != 1 || value[0] < '1' || value[0] > '7')
    throw std::runtime_error("请至少选择一种录制设备");
  return unsigned(value[0] - '0');
}
inline std::string devices_json(unsigned devices) {
  std::string result = "[";
  for (unsigned i = 0; i < 3; ++i) {
    if (!(devices & (1U << i))) continue;
    if (result.size() > 1) result += ',';
    result += std::string("\"") + (i == 0 ? "lidar" : i == 1 ? "hik" : "x5") + "\"";
  }
  return result + "]";
}
inline std::filesystem::path session_path(const std::filesystem::path& root,
    std::chrono::system_clock::time_point now = std::chrono::system_clock::now()) {
  const auto seconds = std::chrono::time_point_cast<std::chrono::seconds>(now);
  const auto millis = std::chrono::duration_cast<std::chrono::milliseconds>(now - seconds).count();
  const auto time = std::chrono::system_clock::to_time_t(seconds);
  std::tm local{};
  if (!localtime_r(&time, &local)) throw std::runtime_error("无法读取本机时间");
  std::ostringstream name;
  name << "joint_" << std::put_time(&local, "%Y-%m-%d_%H-%M-%S") << '_'
       << std::setfill('0') << std::setw(3) << millis;
  auto path = root / name.str();
  for (unsigned suffix = 2; std::filesystem::exists(path); ++suffix)
    path = root / (name.str() + "_" + std::to_string(suffix));
  return path;
}
}  // namespace recording_policy
