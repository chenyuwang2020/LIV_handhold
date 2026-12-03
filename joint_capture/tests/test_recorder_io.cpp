#include "recorder.hpp"
#include <cassert>
#include <iostream>
namespace fs = std::filesystem;
static std::string read(const fs::path& p) {
  std::ifstream f(p, std::ios::binary);
  return std::string(std::istreambuf_iterator<char>(f), std::istreambuf_iterator<char>());
}
int main() {
  char pattern[] = "/tmp/x5-writer-test-XXXXXX";
  const char* temporary = ::mkdtemp(pattern);
  if (!temporary) return 1;
  const fs::path root = temporary;
  fs::create_directory(root/"normal");
  {
    x5::Recorder recorder(root/"normal", false);
    const uint8_t bytes[] = {1,2,3,4};
    recorder.video(bytes,4,0,0,0,1794977375768368608LL,14949635630977LL);
    recorder.video(bytes,4,40,0,0,1794977375808368608LL,14949675630977LL);
    std::vector<ins_camera::GyroData> imu(1000);
    for (size_t i=0;i<imu.size();++i) { imu[i].timestamp=2*i; imu[i].ax=1.25; }
    recorder.imu(imu,1794977375808368608LL,14949675630977LL);
    recorder.stop(); // Must drain every queued event before reporting stopped.
  }
  assert(read(root/"normal/stream_0.h264")==std::string("\1\2\3\4\1\2\3\4",8));
  const auto normal=read(root/"normal/capture.json");
  assert(normal.find("\"status\":\"stopped\"")!=std::string::npos);
  assert(normal.find("\"imu_samples\":1000")!=std::string::npos);
  assert(normal.find("\"invalid_video_timestamps\":1")!=std::string::npos);
  assert(read(root/"normal/video_packets.csv").find("1794977375768368608,14949635630977")!=std::string::npos);
  fs::create_directory(root/"interrupted");
  {
    x5::Recorder recorder(root/"interrupted", false);
    const uint8_t bytes[] = {1,2,3,4};
    recorder.video(bytes,4,1,0,0,1,1);
    recorder.stop("camera_shutdown");
  }
  assert(read(root/"interrupted/stream_0.h264")==std::string("\1\2\3\4",4));
  const auto interrupted=read(root/"interrupted/capture.json");
  assert(interrupted.find("\"status\":\"interrupted\"")!=std::string::npos);
  assert(interrupted.find("\"stop_reason\":\"camera_shutdown\"")!=std::string::npos);
  fs::create_directory(root/"full");
  fs::create_symlink("/dev/full",root/"full/stream_0.h264");
  {
    x5::Recorder recorder(root/"full",false);
    std::vector<uint8_t> bytes(65536);
    recorder.video(bytes.data(),bytes.size(),1,0,0,1,1);
    recorder.stop();
  }
  const auto failure=read(root/"full/capture.json");
  assert(failure.find("\"status\":\"error\"")!=std::string::npos);
  assert(failure.find("录制文件写入失败")!=std::string::npos);
  fs::remove_all(root);
  std::cout << "PASS: queue drain, raw bytes, nanosecond precision, invalid timestamps, interruption, disk write failure\n";
}
