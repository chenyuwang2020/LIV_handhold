#include "recording_policy.hpp"
#include <cassert>
#include <cstdlib>
#include <fstream>

int main() {
  char temporary[] = "/tmp/joint-policy-XXXXXX";
  const std::filesystem::path root = mkdtemp(temporary);
  setenv("TZ", "UTC", 1);
  tzset();
  const auto now = std::chrono::system_clock::from_time_t(0) + std::chrono::milliseconds(123);
  const auto first = recording_policy::session_path(root, now);
  assert(first.filename() == "joint_1970-01-01_00-00-00_123");
  std::filesystem::create_directory(first);
  std::ofstream(first / "keep") << "existing recording";
  const auto second = recording_policy::session_path(root, now);
  assert(second.filename() == "joint_1970-01-01_00-00-00_123_2");
  std::filesystem::create_directory(second);
  assert(recording_policy::session_path(root, now).filename() == "joint_1970-01-01_00-00-00_123_3");
  assert(std::filesystem::file_size(first / "keep") > 0);
  setenv("TZ", "UTC-8", 1);
  tzset();
  assert(recording_policy::session_path(root, now).filename() == "joint_1970-01-01_08-00-00_123");
  for (unsigned mask = 1; mask <= 7; ++mask) {
    assert(recording_policy::parse(std::to_string(mask)) == mask);
    for (unsigned stream = 0; stream < 7; ++stream)
      assert(recording_policy::includes(mask, stream) == bool(mask & (stream < 2 ? 1 : stream == 2 ? 2 : 4)));
  }
  for (const std::string value : {"", "0", "8", "-1", "7junk"}) {
    bool rejected = false;
    try { recording_policy::parse(value); } catch (const std::runtime_error&) { rejected = true; }
    assert(rejected);
  }
  assert(recording_policy::devices_json(5) == "[\"lidar\",\"x5\"]");
  std::filesystem::remove_all(root);
}
