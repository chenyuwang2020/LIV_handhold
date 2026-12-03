#pragma once

#include <joint_capture_msgs/msg/x5_exposure.hpp>
#include <joint_capture_msgs/msg/x5_imu_batch.hpp>
#include <joint_capture_msgs/msg/x5_video.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

#include <array>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>
#include <variant>

namespace joint {

// A random-access picture can start a new bag anywhere in the live session.
// Keep the Annex B parameter sets separately; never alter a callback payload.
class VideoStart {
public:
  explicit VideoStart(bool hevc) : hevc_(hevc) {}

  void inspect(joint_capture_msgs::msg::X5Video& video) {
    const auto& bytes = video.data;
    auto start = next_start(bytes, 0);
    bool key = false;
    while (start < bytes.size()) {
      size_t nal = start + (bytes[start + 2] == 1 ? 3 : 4);
      auto end = next_start(bytes, nal);
      if (nal >= end) break;
      unsigned type = hevc_ ? ((bytes[nal] >> 1) & 63) : (bytes[nal] & 31);
      key |= hevc_ ? (type >= 16 && type <= 21) : (type == 5);
      int slot = hevc_ && type >= 32 && type <= 34 ? int(type) - 32
                : !hevc_ && type >= 7 && type <= 8 ? int(type) - 6 : -1;
      if (slot >= 0) headers_[slot].assign(bytes.begin() + start, bytes.begin() + end);
      start = end;
    }
    video.random_access = key && (!hevc_ || !headers_[0].empty())
      && !headers_[1].empty() && !headers_[2].empty();
    if (video.random_access) {
      for (const auto& header : headers_)
        video.decoder_config.insert(video.decoder_config.end(), header.begin(), header.end());
    }
  }

private:
  static size_t next_start(const std::vector<uint8_t>& bytes, size_t pos) {
    for (; pos + 2 < bytes.size(); ++pos) {
      if (bytes[pos] == 0 && bytes[pos + 1] == 0 &&
          (bytes[pos + 2] == 1 || (pos + 3 < bytes.size() && bytes[pos + 2] == 0 && bytes[pos + 3] == 1)))
        return pos;
    }
    return bytes.size();
  }
  bool hevc_;
  std::array<std::vector<uint8_t>, 3> headers_;
};

class X5RosFeed {
  using Video = joint_capture_msgs::msg::X5Video;
  using Imu = joint_capture_msgs::msg::X5ImuBatch;
  using Exposure = joint_capture_msgs::msg::X5Exposure;
  using Event = std::variant<Video, Imu, Exposure>;

public:
  explicit X5RosFeed(bool hevc)
      : codec_(hevc ? "h265" : "h264"), video_start_(hevc),
        node_(std::make_shared<rclcpp::Node>("joint_x5_sdk")) {
    video_ = node_->create_publisher<Video>("/x5/video", rclcpp::QoS(128));
    imu_ = node_->create_publisher<Imu>("/x5/imu", rclcpp::QoS(256));
    exposure_ = node_->create_publisher<Exposure>("/x5/exposure", rclcpp::QoS(256));
    session_ = node_->create_publisher<std_msgs::msg::String>("/x5/session", rclcpp::QoS(1).transient_local());
    worker_ = std::thread([this] { run(); });
  }

  ~X5RosFeed() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      quit_ = true;
    }
    wake_.notify_one();
    worker_.join();
  }

  void video(const uint8_t* data, size_t size, int64_t ts, uint8_t type, int index, int64_t host, int64_t mono) {
    Video value;
    value.sdk_timestamp_raw = ts;
    value.host_unix_ns = host;
    value.host_monotonic_ns = mono;
    value.stream_type = type;
    value.stream_index = index;
    try {
      if (!data || !size || size > max_bytes) throw std::runtime_error("X5 SDK 返回无效视频包");
      value.data.assign(data, data + size);
      enqueue(std::move(value), size);
    } catch (const std::exception& e) {
      fail(e.what());
    }
  }

  void imu(const std::vector<ins_camera::GyroData>& samples, int64_t host, int64_t mono) {
    if (samples.empty()) return;
    try {
      Imu value;
      value.host_unix_ns = host;
      value.host_monotonic_ns = mono;
      value.samples.reserve(samples.size());
      for (const auto& s : samples) {
        joint_capture_msgs::msg::X5ImuSample sample;
        sample.sdk_timestamp_raw = s.timestamp;
        sample.ax = s.ax; sample.ay = s.ay; sample.az = s.az;
        sample.gx = s.gx; sample.gy = s.gy; sample.gz = s.gz;
        value.samples.push_back(sample);
      }
      enqueue(std::move(value), samples.size() * sizeof(joint_capture_msgs::msg::X5ImuSample));
    } catch (const std::exception& e) {
      fail(e.what());
    }
  }

  void exposure(const ins_camera::ExposureData& sample, int64_t host, int64_t mono) {
    try {
      Exposure value;
      value.host_unix_ns = host;
      value.host_monotonic_ns = mono;
      value.sdk_timestamp_raw = sample.timestamp;
      value.exposure_time_raw = sample.exposure_time;
      enqueue(std::move(value), 0);
    } catch (const std::exception& e) {
      fail(e.what());
    }
  }

  void session(const std::string& json) {
    std_msgs::msg::String message;
    message.data = json;
    session_->publish(message);
  }

  std::string failure() {
    std::lock_guard<std::mutex> lock(mutex_);
    return failure_;
  }

private:
  static constexpr size_t max_bytes = 64 * 1024 * 1024;
  struct Queued { Event event; size_t bytes; };

  void enqueue(Event event, size_t bytes) {
    bytes += sizeof(Queued);
    std::lock_guard<std::mutex> lock(mutex_);
    if (quit_) return;
    if (bytes > max_bytes - queued_bytes_) {
      failure_ = "X5 SDK 转发队列已满，检测到丢数据";
      quit_ = true;
    } else {
      queue_.push_back({std::move(event), bytes});
      queued_bytes_ += bytes;
    }
    wake_.notify_one();
  }

  void fail(const std::string& reason) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (failure_.empty()) failure_ = reason;
    quit_ = true;
    wake_.notify_one();
  }

  void run() {
    try {
      while (true) {
        Queued entry;
        {
          std::unique_lock<std::mutex> lock(mutex_);
          wake_.wait(lock, [&] { return quit_ || !queue_.empty(); });
          if (queue_.empty()) break;
          entry = std::move(queue_.front());
          queue_.pop_front();
          queued_bytes_ -= entry.bytes;
        }
        std::visit([this](auto& value) { publish(value); }, entry.event);
      }
    } catch (const std::exception& e) {
      fail(std::string("X5 ROS 转发失败：") + e.what());
    }
  }

  void publish(Video& value) {
    if (value.stream_index != 0) throw std::runtime_error("X5 返回非预期视频流编号");
    value.sequence = ++video_seq_;
    value.codec = codec_;
    video_start_.inspect(value);
    video_->publish(value);
  }
  void publish(Imu& value) { value.sequence = ++imu_seq_; imu_->publish(value); }
  void publish(Exposure& value) { value.sequence = ++exposure_seq_; exposure_->publish(value); }

  std::string codec_;
  VideoStart video_start_;
  const rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<Video>::SharedPtr video_;
  rclcpp::Publisher<Imu>::SharedPtr imu_;
  rclcpp::Publisher<Exposure>::SharedPtr exposure_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr session_;
  std::mutex mutex_;
  std::condition_variable wake_;
  std::deque<Queued> queue_;
  std::thread worker_;
  bool quit_ = false;
  size_t queued_bytes_ = 0;
  uint64_t video_seq_ = 0, imu_seq_ = 0, exposure_seq_ = 0;
  std::string failure_;
};

}  // namespace joint
