#pragma once
#include <algorithm>
#include <stdexcept>
#include <stream/stream_types.h>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <thread>
#include <vector>
#include <fcntl.h>
#include <unistd.h>

namespace x5 {
inline int64_t unix_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
}
inline int64_t mono_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
inline std::string json_string(const std::string& value) {
  std::ostringstream s; s << '"';
  for (unsigned char c : value) {
    if (c == '"' || c == '\\') s << '\\' << c;
    else if (c < 32) s << "\\u" << std::hex << std::setw(4) << std::setfill('0') << int(c) << std::dec;
    else s << c;
  }
  s << '"'; return s.str();
}

// Disk I/O never runs on a CameraSDK callback. A bounded queue fails explicitly
// instead of silently losing sensor data when storage cannot keep up.
class Recorder {
 public:
  Recorder(std::filesystem::path directory, bool hevc) : directory_(std::move(directory)), hevc_(hevc) {
    start_unix_ = unix_ns(); start_mono_ = mono_ns();
    persist("recording");
    worker_ = std::thread([this] { run(); });
  }
  ~Recorder() { stop(); }
  bool accepting() const { return accepting_.load(); }
  void video(const uint8_t* data, size_t size, int64_t timestamp, uint8_t type, int index, int64_t host, int64_t mono) {
    if (!accepting()) return;
    Event e; e.kind = 0; e.timestamp = timestamp; e.host = host; e.mono = mono; e.type = type; e.index = index;
    e.video.assign(data, data+size); enqueue(std::move(e));
  }
  void imu(const std::vector<ins_camera::GyroData>& samples, int64_t host, int64_t mono) {
    if (!accepting()) return;
    Event e; e.kind = 1; e.host = host; e.mono = mono; e.imu = samples; enqueue(std::move(e));
  }
  void exposure(const ins_camera::ExposureData& sample, int64_t host, int64_t mono) {
    if (!accepting()) return;
    Event e; e.kind = 2; e.host = host; e.mono = mono; e.exposure = sample; enqueue(std::move(e));
  }
  void stop(const std::string& reason = "user_stop") {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      accepting_ = false; quit_ = true;
      if (reason_.empty()) reason_ = reason;
    }
    ready_.notify_one();
    if (worker_.joinable()) worker_.join();
  }
 private:
  struct Event {
    int kind = 0, index = 0; uint8_t type = 0;
    int64_t timestamp = 0, host = 0, mono = 0;
    std::vector<uint8_t> video;
    std::vector<ins_camera::GyroData> imu;
    ins_camera::ExposureData exposure{};
    size_t weight() const { return sizeof(Event)+video.size()+imu.size()*sizeof(ins_camera::GyroData); }
  };
  void enqueue(Event e) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!accepting_) return;
    if (queued_bytes_ + e.weight() > 256 * 1024 * 1024) {
      error_ = "录制写入队列已满，已停止录制；本次数据不完整。";
      accepting_ = false; quit_ = true;
    } else { queued_bytes_ += e.weight(); queue_.push_back(std::move(e)); }
    ready_.notify_one();
  }
  void persist(const std::string& status) {
    std::string reason, error;
    { std::lock_guard<std::mutex> lock(mutex_); reason = reason_; error = error_; }
    std::ostringstream s;
    s << std::setprecision(17) << "{\"status\":" << json_string(status)
      << ",\"message\":" << json_string(error) << ",\"stop_reason\":" << json_string(reason)
      << ",\"path\":" << json_string(directory_.string())
      << ",\"start_host_unix_ns\":" << json_string(std::to_string(start_unix_))
      << ",\"start_host_monotonic_ns\":" << json_string(std::to_string(start_mono_))
      << ",\"end_host_unix_ns\":" << json_string(std::to_string(unix_ns()))
      << ",\"elapsed_s\":" << (mono_ns()-start_mono_)/1e9
      << ",\"video_packets\":" << packets_ << ",\"video_bytes\":" << bytes_
      << ",\"imu_samples\":" << samples_ << ",\"exposures\":" << exposures_
      << ",\"invalid_video_timestamps\":" << invalid_video_ << ",\"imu_gaps_gt_3ms\":" << imu_gaps_
      << ",\"max_imu_gap_ms\":" << max_imu_gap_ << ",\"timestamp_backwards\":" << backwards_
      << ",\"first_video_timestamp_raw\":" << first_video_ << ",\"last_video_timestamp_raw\":" << last_video_
      << ",\"first_imu_timestamp_raw\":" << first_imu_ << ",\"last_imu_timestamp_raw\":" << last_imu_ << '}';
    std::ofstream out(directory_/"capture.json.tmp"); out.exceptions(std::ios::failbit|std::ios::badbit);
    out << s.str(); out.close(); std::filesystem::rename(directory_/"capture.json.tmp", directory_/"capture.json");
  }
  void run() {
    const auto video_name = hevc_ ? "stream_0.h265" : "stream_0.h264";
    std::ofstream video, packets, imu, exposure;
    try {
      for (auto* f : {&video, &packets, &imu, &exposure}) f->exceptions(std::ios::failbit|std::ios::badbit);
      video.open(directory_/video_name, std::ios::binary);
      packets.open(directory_/"video_packets.csv"); imu.open(directory_/"imu.csv"); exposure.open(directory_/"exposure.csv");
      packets << "packet_index,stream_index,sdk_timestamp_raw,host_unix_ns,host_monotonic_ns,byte_offset,bytes,stream_type\n";
      imu << "sample_index,sdk_timestamp_raw,host_unix_ns,host_monotonic_ns,ax_raw,ay_raw,az_raw,gx_raw,gy_raw,gz_raw\n" << std::setprecision(17);
      exposure << "exposure_index,sdk_timestamp_raw,host_unix_ns,host_monotonic_ns,exposure_time_raw\n" << std::setprecision(17);
      int64_t last_flush = mono_ns();
      while (true) {
        Event e; bool have_event = false, done = false;
        {
          std::unique_lock<std::mutex> lock(mutex_);
          ready_.wait_for(lock, std::chrono::milliseconds(200), [&] { return quit_ || !queue_.empty(); });
          if (!queue_.empty()) { e = std::move(queue_.front()); queued_bytes_ -= e.weight(); queue_.pop_front(); have_event = true; }
          else done = quit_;
        }
        if (done) break;
        if (have_event && e.kind == 0) {
          if (e.index != 0) throw std::runtime_error("收到非预期视频流，录制已停止。");
          video.write(reinterpret_cast<const char*>(e.video.data()), e.video.size());
          packets << packets_ << ',' << e.index << ',' << e.timestamp << ',' << e.host << ',' << e.mono << ','
                  << bytes_ << ',' << e.video.size() << ',' << unsigned(e.type) << '\n';
          if (!packets_) first_video_ = e.timestamp;
          if (e.timestamp <= 0) ++invalid_video_;
          else if (last_video_ > 0 && e.timestamp < last_video_) ++backwards_;
          last_video_ = e.timestamp; ++packets_; bytes_ += e.video.size();
        } else if (have_event && e.kind == 1) {
          for (const auto& v : e.imu) {
            imu << samples_ << ',' << v.timestamp << ',' << e.host << ',' << e.mono << ','
                << v.ax << ',' << v.ay << ',' << v.az << ',' << v.gx << ',' << v.gy << ',' << v.gz << '\n';
            if (!samples_) first_imu_ = v.timestamp;
            else { const auto gap = v.timestamp-last_imu_; if (gap < 0) ++backwards_; if (gap > 3) ++imu_gaps_; max_imu_gap_ = std::max(max_imu_gap_, gap); }
            last_imu_ = v.timestamp; ++samples_;
          }
        } else if (have_event) {
          exposure << exposures_++ << ',' << e.exposure.timestamp << ',' << e.host << ',' << e.mono << ',' << e.exposure.exposure_time << '\n';
        }
        if (mono_ns()-last_flush >= 1000000000) {
          video.flush(); packets.flush(); imu.flush(); exposure.flush(); persist("recording"); last_flush = mono_ns();
          if (std::filesystem::space(directory_).available < 256*1024*1024) throw std::runtime_error("磁盘剩余空间不足 256 MiB，录制已停止。");
        }
      }
      video.close(); packets.close(); imu.close(); exposure.close();
      for (const auto* name : {video_name, "video_packets.csv", "imu.csv", "exposure.csv"}) {
        const auto file = directory_/name; int fd = ::open(file.c_str(), O_RDONLY);
        if (fd < 0) throw std::runtime_error("Cannot open output for fsync");
        const int result = ::fsync(fd); ::close(fd);
        if (result < 0) throw std::runtime_error("Cannot sync recording to disk");
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (reason_ == "user_stop" && (!packets_ || !samples_) && error_.empty())
          error_ = "没有收到完整的视频和 IMU 数据。";
      }
    } catch (const std::ios_base::failure&) {
      std::lock_guard<std::mutex> lock(mutex_); error_ = "录制文件写入失败，请检查磁盘空间和目录权限。";
    } catch (const std::exception& error) {
      std::lock_guard<std::mutex> lock(mutex_); error_ = error.what();
    }
    accepting_ = false;
    std::string status;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      status = !error_.empty() ? "error" : (reason_ == "user_stop" ? "stopped" : "interrupted");
      queue_.clear(); queued_bytes_ = 0;
    }
    try { persist(status); } catch (...) {}
  }
  std::filesystem::path directory_; bool hevc_;
  std::atomic<bool> accepting_{true};
  std::mutex mutex_; std::condition_variable ready_; std::deque<Event> queue_; std::thread worker_;
  bool quit_ = false; size_t queued_bytes_ = 0; std::string error_, reason_;
  int64_t start_unix_ = 0, start_mono_ = 0, first_video_ = 0, last_video_ = 0, first_imu_ = 0, last_imu_ = 0, max_imu_gap_ = 0;
  uint64_t packets_ = 0, bytes_ = 0, samples_ = 0, exposures_ = 0, invalid_video_ = 0, imu_gaps_ = 0, backwards_ = 0;
};
} // namespace x5
