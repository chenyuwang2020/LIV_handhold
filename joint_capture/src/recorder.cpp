#include "recording_policy.hpp"
#include <joint_capture_msgs/msg/x5_exposure.hpp>
#include <joint_capture_msgs/msg/x5_imu_batch.hpp>
#include <joint_capture_msgs/msg/x5_video.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <mcap/reader.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/u_int64_multi_array.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <mutex>
#include <sstream>
#include <thread>
#include <variant>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

namespace fs = std::filesystem;
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Point = livox_ros_driver2::msg::CustomMsg;
using Imu = sensor_msgs::msg::Imu;
using Image = sensor_msgs::msg::Image;
using XVideo = joint_capture_msgs::msg::X5Video;
using XImu = joint_capture_msgs::msg::X5ImuBatch;
using XExposure = joint_capture_msgs::msg::X5Exposure;
using Session = std_msgs::msg::String;

enum Stream { PointId, ImuId, ImageId, VideoId, GyroId, ExposureId, SessionId, StreamCount };
const std::array<const char*, StreamCount> topics = {
  "/livox/lidar", "/livox/imu", "/left_camera/image",
  "/x5/video", "/x5/imu", "/x5/exposure", "/x5/session"
};
const std::array<const char*, StreamCount> types = {
  "livox_ros_driver2/msg/CustomMsg", "sensor_msgs/msg/Imu", "sensor_msgs/msg/Image",
  "joint_capture_msgs/msg/X5Video", "joint_capture_msgs/msg/X5ImuBatch",
  "joint_capture_msgs/msg/X5Exposure", "std_msgs/msg/String"
};
using Payload = std::variant<Point::ConstSharedPtr, Imu::ConstSharedPtr, Image::ConstSharedPtr,
  XVideo::ConstSharedPtr, XImu::ConstSharedPtr, XExposure::ConstSharedPtr, Session::ConstSharedPtr>;
using Counts = std::array<uint64_t, StreamCount>;
constexpr auto queue_capacity = 256ULL * 1024 * 1024;
constexpr auto reserve_bytes = 256ULL * 1024 * 1024;
// mcap.yaml uses uncompressed 4 MiB chunks. Leave room for one in-progress
// chunk, the largest message and library/stdio buffering.
constexpr uint64_t mcap_buffer_allowance = 8ULL * 1024 * 1024;
volatile std::sig_atomic_t stopping = 0;

int64_t unix_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
}

std::string json(const std::string& text) {
  std::ostringstream out;
  out << '"';
  for (unsigned char c : text) {
    if (c == '"' || c == '\\') out << '\\' << c;
    else if (c < 32) out << "\\u00" << "0123456789abcdef"[c / 16] << "0123456789abcdef"[c % 16];
    else out << c;
  }
  out << '"';
  return out.str();
}

void atomic_file(const fs::path& path, const std::string& data) {
  auto temp = path;
  temp += ".tmp";
  std::ofstream file(temp);
  file.exceptions(std::ios::badbit | std::ios::failbit);
  file << data;
  file.close();
  fs::rename(temp, path);
}

class FileProgress {
public:
  explicit FileProgress(const fs::path& path) : fd_(open(path.c_str(), O_RDONLY | O_CLOEXEC)) {
    if (fd_ < 0) throw std::system_error(errno, std::generic_category(), path.string());
  }
  ~FileProgress() { close(fd_); }

  void account(size_t bytes) {
    payload_bytes_ += bytes;
    largest_message_ = std::max(largest_message_, bytes);
  }

  void check() const {
    struct stat st {};
    if (fstat(fd_, &st) < 0 || fsync(fd_) < 0)
      throw std::system_error(errno, std::generic_category(), "MCAP fstat/fsync");
    if (payload_bytes_ > uint64_t(st.st_size) + mcap_buffer_allowance + largest_message_)
      throw std::runtime_error("磁盘文件长度落后于已提交数据，MCAP 插件未报告完整写入");
  }

private:
  int fd_;
  uint64_t payload_bytes_ = 0;
  size_t largest_message_ = 0;
};

void sync_file(const fs::path& path, bool is_directory = false) {
  const int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC | (is_directory ? O_DIRECTORY : 0));
  if (fd < 0) throw std::system_error(errno, std::generic_category(), path.string());
  const int code = fsync(fd);
  const int error = errno;
  close(fd);
  if (code < 0) throw std::system_error(error, std::generic_category(), "fsync " + path.string());
}

std::string counts_json(const Counts& counts) {
  std::ostringstream out;
  out << '{';
  for (size_t i = 0; i < counts.size(); ++i) {
    if (i) out << ',';
    out << json(topics[i]) << ':' << counts[i];
  }
  out << '}';
  return out.str();
}

struct Readback {
  Counts counts{};
  uint64_t imu_samples = 0;
};

Readback check_mcap(const fs::path& file, const Counts& expected, uint64_t expected_samples) {
  mcap::McapReader reader;
  auto status = reader.open(file.string());
  if (status.ok()) status = reader.readSummary(mcap::ReadSummaryMethod::NoFallbackScan);
  if (!status.ok() || !reader.footer() || !reader.statistics())
    throw std::runtime_error("MCAP 文件尾或索引校验失败：" + status.message);
  Readback actual;
  std::string problem;
  for (const auto& entry : reader.readMessages([&](const mcap::Status& e) {
      if (problem.empty()) problem = e.message;
    })) {
    auto topic = std::find(topics.begin(), topics.end(), entry.channel->topic);
    if (topic == topics.end() || !entry.schema || entry.schema->data.empty() ||
        entry.schema->name != types[topic - topics.begin()] || entry.channel->messageEncoding != "cdr" ||
        entry.message.dataSize < 4)
      throw std::runtime_error("MCAP 话题类型或消息格式校验失败");
    const auto index = topic - topics.begin();
    ++actual.counts[index];
    if (index == GyroId) {
      rclcpp::SerializedMessage data(entry.message.dataSize);
      auto& buffer = data.get_rcl_serialized_message();
      std::memcpy(buffer.buffer, entry.message.data, entry.message.dataSize);
      buffer.buffer_length = entry.message.dataSize;
      XImu batch;
      rclcpp::Serialization<XImu>().deserialize_message(&data, &batch);
      actual.imu_samples += batch.samples.size();
    }
  }
  if (!problem.empty()) throw std::runtime_error("MCAP 消息扫描失败：" + problem);
  uint64_t total = 0;
  for (size_t i = 0; i < actual.counts.size(); ++i) {
    total += actual.counts[i];
    if (expected[i] != actual.counts[i])
      throw std::runtime_error(std::string("MCAP 计数不一致：") + topics[i] + " 写入 " +
        std::to_string(expected[i]) + "，读回 " + std::to_string(actual.counts[i]));
  }
  if (reader.statistics()->messageCount != total) throw std::runtime_error("MCAP 索引计数不一致");
  if (actual.imu_samples != expected_samples) throw std::runtime_error("X5 IMU 样本读回计数不一致");
  return actual;
}

struct Event {
  Stream id;
  Payload payload;
  int64_t time;
  size_t bytes;
  size_t samples;
};

class Writer {
public:
  explicit Writer(fs::path root, fs::path config) : root_(std::move(root)), config_(std::move(config)) {}
  ~Writer() {
    stop("服务退出");
    if (worker_.joinable()) worker_.join();
  }

  void arm(unsigned devices) {
    if (worker_.joinable()) worker_.join();
    std::lock_guard<std::mutex> lock(mutex_);
    if (fs::space(root_).available < 1024ULL * 1024 * 1024)
      throw std::runtime_error("磁盘可用空间不足 1 GiB");
    path_ = recording_policy::session_path(root_);
    devices_ = devices;
    state_ = "starting";
    reason_.clear();
    received_ = {};
    timing_gaps_ = {};
    largest_gap_ = {};
    written_ = {};
    readback_ = {};
    received_samples_ = written_samples_ = readback_samples_ = 0;
    start_ = Clock::now();
    elapsed_ = 0;
    closed_ = false;
  }

  unsigned devices() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return devices_;
  }
  bool selected(Stream id) const { return recording_policy::includes(devices(), id); }

  bool waiting() const { return phase() == "starting"; }
  bool recording() const {
    const auto state = phase();
    return state == "opening" || state == "recording";
  }
  bool active() const { return waiting() || recording(); }
  bool busy() const {
    const auto state = phase();
    return state == "starting" || state == "opening" || state == "recording" ||
      state == "stopping" || state == "finalizing";
  }

  void open() {
    std::lock_guard<std::mutex> lock(mutex_);
    worker_ = std::thread([this, path = path_] { run(path); });
    state_ = "opening";
    start_ = Clock::now();
  }

  void push(Stream id, Payload payload, int64_t time, size_t bytes, size_t samples = 0) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!recording_policy::includes(devices_, id) || (state_ != "opening" && state_ != "recording")) return;
    ++received_[id];
    received_samples_ += samples;
    bytes += sizeof(Event);
    if (bytes > queue_capacity - queued_bytes_) {
      reason_ = std::string("MCAP 写入队列已满，检测到丢数据：") + topics[id];
      state_ = "stopping";
    } else {
      queue_.push_back({id, std::move(payload), time, bytes, samples});
      queued_bytes_ += bytes;
    }
    wake_.notify_one();
  }

  void note_x5_timing(Stream id, int64_t delta) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!recording_policy::includes(devices_, id) || (state_ != "opening" && state_ != "recording")) return;
    ++timing_gaps_[id];
    largest_gap_[id] = std::max(largest_gap_[id], uint64_t(delta < 0 ? -delta : delta));
  }

  void stop(const std::string& reason = {}) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (state_ == "stopping") {
      if (reason_.empty() && !reason.empty()) reason_ = reason;
      return;
    }
    if (state_ == "starting") {
      state_ = reason.empty() ? "interrupted" : "error";
      reason_ = reason.empty() ? "等待 X5 关键帧时停止，未生成录制文件" : reason;
      path_.clear();
    } else if (state_ == "opening" || state_ == "recording") {
      reason_ = reason;
      state_ = "stopping";
      wake_.notify_one();
    }
  }

  std::string phase() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_;
  }

  std::string status() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return describe(state_);
  }

  void reject(const std::string& message) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (state_ == "opening" || state_ == "recording" || state_ == "stopping" || state_ == "finalizing") return;
    state_ = "error";
    reason_ = message;
    if (!closed_) path_.clear();
  }

private:
  static fs::path mcap_path(const fs::path& dir) { return dir / (dir.filename().string() + "_0.mcap"); }

  std::string describe(const std::string& state) const {
    const bool start_wait = state == "starting";
    const auto elapsed = state == "recording" || state == "opening" ?
      std::chrono::duration<double>(Clock::now() - start_).count() : elapsed_;
    std::ostringstream out;
    out << "{\"status\":" << json(state) << ",\"message\":" << json(reason_)
        << ",\"root\":" << json(root_.string()) << ",\"path\":"
        << json(!path_.empty() && !start_wait ? mcap_path(path_).string() : "")
        << ",\"devices\":" << recording_policy::devices_json(devices_)
        << ",\"checked\":" << (closed_ ? "true" : "false")
        << ",\"elapsed_s\":" << elapsed << ",\"received\":" << counts_json(received_)
        << ",\"written\":" << counts_json(written_) << ",\"readback\":" << counts_json(readback_)
        << ",\"imu_samples\":" << received_samples_ << ",\"written_imu_samples\":" << written_samples_
        << ",\"readback_imu_samples\":" << readback_samples_ << ",\"queue_bytes\":" << queued_bytes_
        << ",\"timing_gaps\":" << counts_json(timing_gaps_) << ",\"largest_gap_ms\":" << counts_json(largest_gap_) << '}';
    return out.str();
  }

  void run(const fs::path& path) {
    rosbag2_cpp::Writer writer;
    bool opened = false;
    std::string error;
    try {
      rosbag2_storage::StorageOptions options;
      options.uri = path.string();
      options.storage_id = "mcap";
      options.storage_config_uri = config_.string();
      writer.open(options);
      opened = true;
      for (size_t i = 0; i < topics.size(); ++i)
        if (recording_policy::includes(devices_, i)) writer.create_topic({topics[i], types[i], "cdr", ""});
      FileProgress progress(mcap_path(path));
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (state_ == "opening") state_ = "recording";
      }
      auto next_check = Clock::now();
      while (true) {
        Event event;
        bool have_event = false;
        {
          std::unique_lock<std::mutex> lock(mutex_);
          wake_.wait_for(lock, 300ms, [&] { return !queue_.empty() || state_ == "stopping"; });
          if (queue_.empty() && state_ == "stopping") break;
          if (!queue_.empty()) {
            event = std::move(queue_.front());
            queue_.pop_front();
            queued_bytes_ -= event.bytes;
            have_event = true;
          }
        }
        if (have_event) {
          auto data = std::make_shared<rclcpp::SerializedMessage>();
          std::visit([&](const auto& value) {
            using Message = std::remove_const_t<typename std::decay_t<decltype(value)>::element_type>;
            rclcpp::Serialization<Message>().serialize_message(value.get(), data.get());
          }, event.payload);
          const auto written_bytes = data->size();
          writer.write(data, topics[event.id], types[event.id], rclcpp::Time(event.time));
          progress.account(written_bytes);
          std::lock_guard<std::mutex> lock(mutex_);
          ++written_[event.id];
          written_samples_ += event.samples;
        }
        if (Clock::now() >= next_check) {
          progress.check();
          if (fs::space(root_).available < reserve_bytes)
            stop("磁盘可用空间低于 256 MiB，录制已停止");
          next_check = Clock::now() + 1s;
        }
      }
    } catch (const std::exception& e) {
      error = std::string("MCAP 打开或写入失败：") + e.what();
    }
    Counts written;
    uint64_t written_samples;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      elapsed_ = std::chrono::duration<double>(Clock::now() - start_).count();
      state_ = "finalizing";
      queue_.clear();
      queued_bytes_ = 0;
      written = written_;
      written_samples = written_samples_;
    }

    Readback readback;
    bool checked = false;
    try {
      if (opened) {
        writer.close();
        sync_file(mcap_path(path));
        sync_file(path / "metadata.yaml");
        sync_file(path, true);
        sync_file(root_, true);
        readback = check_mcap(mcap_path(path), written, written_samples);
        checked = true;
      }
    } catch (const std::exception& e) {
      if (!error.empty()) error += "；";
      error += std::string("关闭或检查失败：") + e.what();
    }
    std::string terminal, report;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!error.empty()) {
        if (!reason_.empty()) reason_ += "；";
        reason_ += error;
      }
      for (size_t i = 0; i < StreamCount; ++i)
        if (reason_.empty() && recording_policy::includes(devices_, i) && !readback.counts[i])
          reason_ = std::string("所选设备的话题没有数据，已保留文件：") + topics[i];
      if (reason_.empty() && (readback.counts != received_ || readback.imu_samples != received_samples_)) reason_ = "采集入口与 MCAP 计数不一致，已保留文件";
      closed_ = checked;
      readback_ = readback.counts;
      readback_samples_ = readback.imu_samples;
      terminal = reason_.empty() && checked ? "complete" : "error";
      if (!fs::exists(mcap_path(path), exists_error_)) path_.clear();
      report = describe(terminal);
    }
    if (fs::is_directory(path, exists_error_)) {
      try {
        atomic_file(path / "capture.json", report);
        sync_file(path / "capture.json");
        sync_file(path, true);
      } catch (const std::exception& e) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!reason_.empty()) reason_ += "；";
        reason_ += std::string("保存录制检查结果失败：") + e.what();
        terminal = "error";
      }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    state_ = terminal;
  }

  fs::path root_, config_, path_;
  mutable std::mutex mutex_;
  std::condition_variable wake_;
  std::thread worker_;
  std::deque<Event> queue_;
  size_t queued_bytes_ = 0;
  Counts received_{}, written_{}, readback_{}, timing_gaps_{}, largest_gap_{};
  uint64_t received_samples_ = 0, written_samples_ = 0, readback_samples_ = 0;
  std::string state_ = "idle", reason_;
  Clock::time_point start_;
  double elapsed_ = 0;
  bool closed_ = false;
  unsigned devices_ = recording_policy::all;
  std::error_code exists_error_;
};

class HikPreview {
public:
  explicit HikPreview(fs::path path) : path_(std::move(path)), thread_([this] { run(); }) {}
  ~HikPreview() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      quit_ = true;
    }
    cv_.notify_one();
    thread_.join();
  }

  void accept(Image::ConstSharedPtr image) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_ = std::move(image);
    cv_.notify_one();
  }

private:
  void run() {
    while (true) {
      Image::ConstSharedPtr image;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [&] { return quit_ || latest_; });
        if (quit_) return;
        image = std::move(latest_);
      }
      try {
        if ((image->encoding != "rgb8" && image->encoding != "bgr8") ||
            image->step < image->width * 3 || image->data.size() < size_t(image->height) * image->step)
          throw std::runtime_error("不支持的海康预览像素格式");
        cv::Mat source(image->height, image->width, CV_8UC3, const_cast<uint8_t*>(image->data.data()), image->step);
        cv::Mat bgr;
        if (image->encoding == "rgb8") cv::cvtColor(source, bgr, cv::COLOR_RGB2BGR);
        else bgr = source;
        std::vector<uint8_t> jpg;
        if (!cv::imencode(".jpg", bgr, jpg, {cv::IMWRITE_JPEG_QUALITY, 82}))
          throw std::runtime_error("海康预览 JPEG 编码失败");
        atomic_file(path_, std::string(jpg.begin(), jpg.end()));
      } catch (const std::exception& e) {
        std::cerr << "Hik preview: " << e.what() << std::endl;
      }
      std::this_thread::sleep_for(100ms);
    }
  }

  fs::path path_;
  std::mutex mutex_;
  std::condition_variable cv_;
  Image::ConstSharedPtr latest_;
  bool quit_ = false;
  std::thread thread_;
};

// Preview keeps a single reference to the newest ROS message. Sampling and
// publishing the display buffer happen after the original message is queued.
class PointPreview {
public:
  explicit PointPreview(fs::path path) : path_(std::move(path)), thread_([this] { run(); }) {}
  ~PointPreview() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      quit_ = true;
    }
    cv_.notify_one();
    thread_.join();
  }

  void accept(Point::ConstSharedPtr points) {
    std::lock_guard<std::mutex> lock(mutex_);
    latest_ = std::move(points);
    cv_.notify_one();
  }

private:
  static void put_float(std::string& out, float value) {
    static_assert(sizeof(float) == sizeof(uint32_t), "Preview uses float32 coordinates");
    uint32_t bits;
    std::memcpy(&bits, &value, sizeof(bits));
    for (unsigned shift = 0; shift < 32; shift += 8)
      out.push_back(static_cast<char>((bits >> shift) & 0xff));
  }

  void run() {
    constexpr size_t max_points = 4096;
    while (true) {
      Point::ConstSharedPtr cloud;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        cv_.wait(lock, [&] { return quit_ || latest_; });
        if (quit_) return;
        cloud = std::move(latest_);
      }
      try {
        const auto size = cloud->points.size();
        const auto count = std::min(size, max_points);
        std::string binary;
        binary.reserve(count * 4 * sizeof(float));
        for (size_t i = 0; i < count; ++i) {
          const auto& point = cloud->points[i * size / count];
          if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z) ||
              (point.x == 0 && point.y == 0 && point.z == 0)) continue;
          for (const float value : {point.x, point.y, point.z, float(point.reflectivity)})
            put_float(binary, value);
        }
        atomic_file(path_, binary);
      } catch (const std::exception& e) {
        std::cerr << "Point preview: " << e.what() << std::endl;
      }
      std::this_thread::sleep_for(200ms);
    }
  }

  fs::path path_;
  std::mutex mutex_;
  std::condition_variable cv_;
  Point::ConstSharedPtr latest_;
  bool quit_ = false;
  std::thread thread_;
};

struct StreamState {
  Clock::time_point last{};
  uint64_t count = 0, sequence = 0;
  int64_t stamp = 0;
  rmw_gid_t publisher{};
};

class Capture : public rclcpp::Node {
public:
  Capture(fs::path runtime, fs::path output, fs::path config)
      : Node("joint_recorder"), runtime_(std::move(runtime)), writer_(std::move(output), std::move(config)),
        preview_(runtime_ / "hik.jpg"), point_preview_(runtime_ / "lidar-preview.bin") {
    subscribe<Point>(PointId, 48, [this](const Point::ConstSharedPtr& msg, const rclcpp::MessageInfo& info) {
      const auto time = unix_ns();
      observe(PointId, info);
      timestamp(PointId, msg->timebase, 250000000);
      if (msg->timebase) recent(points_, msg->timebase, images_);
      writer_.push(PointId, msg, time, msg->points.size() * sizeof(livox_ros_driver2::msg::CustomPoint));
      lidar_points_ = msg->points.size();
      point_preview_.accept(msg);
    });
    subscribe<Imu>(ImuId, 256, [this](const Imu::ConstSharedPtr& msg, const rclcpp::MessageInfo& info) {
      const auto time = unix_ns();
      observe(ImuId, info);
      timestamp(ImuId, header_stamp(msg->header.stamp), 50000000);
      writer_.push(ImuId, msg, time, sizeof(Imu));
    });
    subscribe<Image>(ImageId, 64, [this](const Image::ConstSharedPtr& msg, const rclcpp::MessageInfo& info) {
      const auto time = unix_ns();
      observe(ImageId, info);
      hik_width_ = msg->width;
      hik_height_ = msg->height;
      const auto stamp = header_stamp(msg->header.stamp);
      if (stamp > 0) recent(images_, stamp, points_);
      writer_.push(ImageId, msg, time, msg->data.size());
      preview_.accept(msg);
    });
    subscribe<XVideo>(VideoId, 128, [this](const XVideo::ConstSharedPtr& msg, const rclcpp::MessageInfo& info) {
      observe(VideoId, info, msg->sequence);
      timestamp(VideoId, msg->sdk_timestamp_raw, 150);
      if (writer_.waiting() && writer_.selected(VideoId) && msg->random_access && !msg->decoder_config.empty() &&
          msg->stream_index == 0 && msg->sdk_timestamp_raw > 0 && msg->host_monotonic_ns >= arm_mono_ns_) {
        if (const auto why = unavailable(writer_.devices()); !why.empty()) {
          writer_.stop(why);
          return;
        }
        writer_.open();
        writer_.push(SessionId, session_, msg->host_unix_ns, session_->data.size());
      }
      writer_.push(VideoId, msg, msg->host_unix_ns, msg->data.size() + msg->decoder_config.size());
    });
    subscribe<XImu>(GyroId, 256, [this](const XImu::ConstSharedPtr& msg, const rclcpp::MessageInfo& info) {
      if (msg->samples.empty()) return;
      observe(GyroId, info, msg->sequence);
      for (const auto& sample : msg->samples) timestamp(GyroId, sample.sdk_timestamp_raw, 3);
      writer_.push(GyroId, msg, msg->host_unix_ns,
        msg->samples.size() * sizeof(joint_capture_msgs::msg::X5ImuSample), msg->samples.size());
    });
    subscribe<XExposure>(ExposureId, 256, [this](const XExposure::ConstSharedPtr& msg, const rclcpp::MessageInfo& info) {
      observe(ExposureId, info, msg->sequence);
      writer_.push(ExposureId, msg, msg->host_unix_ns, sizeof(XExposure));
    });
    subs_[SessionId] = create_subscription<Session>(topics[SessionId], rclcpp::QoS(1).transient_local(),
      [this](Session::ConstSharedPtr msg) {
        if (writer_.active() && writer_.selected(SessionId) && session_ && msg->data != session_->data)
          writer_.stop("X5 采集会话在录制期间发生变化");
        session_ = std::move(msg);
      });
    hik_status_ = create_subscription<std_msgs::msg::UInt64MultiArray>(
      "/left_camera/capture_status", rclcpp::QoS(20), [this](std_msgs::msg::UInt64MultiArray::ConstSharedPtr msg) {
        if (msg->data.size() != 4) return;
        if (have_hik_status_ && writer_.active() && writer_.selected(ImageId) && msg->data[1] > hik_counts_[1])
          writer_.stop("海康 SDK 帧编号跳变，检测到丢帧");
        if (have_hik_status_ && writer_.active() && writer_.selected(ImageId) && msg->data[2] > hik_counts_[2])
          writer_.stop("海康图像像素转换失败，检测到丢帧");
        std::copy(msg->data.begin(), msg->data.end(), hik_counts_.begin());
        have_hik_status_ = true;
      });
  }

  void tick() {
    const fs::path command_path = runtime_ / "command";
    const fs::path claimed = runtime_ / "command.claimed";
    std::error_code ec;
    fs::rename(command_path, claimed, ec);
    if (!ec) {
      std::ifstream file(claimed);
      std::string action;
      std::getline(file, action);
      fs::remove(claimed, ec);
      try {
        if ((action == "start" || action.rfind("start ", 0) == 0) && !writer_.busy()) {
          const auto devices = action == "start" ? recording_policy::all : recording_policy::parse(action.substr(6));
          const auto why = unavailable(devices);
          if (!why.empty()) throw std::runtime_error(why);
          writer_.arm(devices);
          armed_at_ = Clock::now();
          arm_mono_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
            armed_at_.time_since_epoch()).count();
          if (!(devices & 4U)) writer_.open();
        } else if (action == "stop") {
          writer_.stop(writer_.recording() ? unavailable(writer_.devices()) : std::string{});
        } else if (action.rfind("abort ", 0) == 0) {
          writer_.stop(action.substr(6));
        }
      } catch (const std::exception& e) {
        writer_.reject(e.what());
      }
    }
    if (writer_.active()) {
      if (const auto why = unavailable(writer_.devices()); !why.empty()) writer_.stop(why);
      if (writer_.waiting() && Clock::now() - armed_at_ > 12s)
        writer_.stop("12 秒内未收到可独立解码的 X5 关键帧及参数集");
    }
    publish_status();
  }

  void shutdown() {
    writer_.stop("录制服务退出，已保留已写数据");
    while (writer_.busy()) {
      publish_status();
      std::this_thread::sleep_for(100ms);
    }
    publish_status();
  }

private:
  template<class Message, class Callback>
  void subscribe(Stream id, size_t depth, Callback cb) {
    rclcpp::SubscriptionOptions options;
    options.event_callbacks.message_lost_callback = [this, id](rclcpp::QOSMessageLostInfo& event) {
      if (event.total_count_change > 0 && writer_.active() && writer_.selected(id))
        writer_.stop(std::string("ROS 2 报告丢数据：") + topics[id] + " (" +
          std::to_string(event.total_count_change) + ")");
    };
    subs_[id] = create_subscription<Message>(topics[id], rclcpp::QoS(depth), std::move(cb), options);
  }

  static int64_t header_stamp(const builtin_interfaces::msg::Time& time) {
    return int64_t(time.sec) * 1000000000LL + time.nanosec;
  }

  void observe(Stream id, const rclcpp::MessageInfo& info, uint64_t source_sequence = 0) {
    auto& stream = streams_[id];
    const auto& rmw = info.get_rmw_message_info();
    const bool same = stream.count && std::equal(std::begin(stream.publisher.data),
      std::end(stream.publisher.data), std::begin(rmw.publisher_gid.data));
    auto sequence = source_sequence ? source_sequence : rmw.publication_sequence_number;
    if (sequence == RMW_MESSAGE_INFO_SEQUENCE_NUMBER_UNSUPPORTED) sequence = 0;
    if (!same) {
      if (stream.count && writer_.active() && writer_.selected(id))
        writer_.stop(std::string("采集发布端已变化：") + topics[id]);
      stream.stamp = 0;
      if (stream.count && id == VideoId) session_.reset();
    } else if (sequence && stream.sequence && sequence != stream.sequence + 1 && writer_.active() && writer_.selected(id)) {
      writer_.stop(std::string("采集序号跳变，检测到丢数据：") + topics[id] + " " +
        std::to_string(stream.sequence) + " → " + std::to_string(sequence));
    }
    stream.sequence = sequence;
    stream.publisher = rmw.publisher_gid;
    stream.last = Clock::now();
    ++stream.count;
  }

  void timestamp(Stream id, int64_t incoming, int64_t limit) {
    auto& stamp = streams_[id].stamp;
    if (incoming > 0 && stamp > 0 && writer_.recording() && writer_.selected(id)) {
      const auto delta = incoming - stamp;
      if (delta > limit || delta < 0) {
        if (id == VideoId || id == GyroId) {
          writer_.note_x5_timing(id, delta);
        } else {
          writer_.stop(std::string(delta < 0 ? "设备时间戳回退：" : "设备时间戳间隔异常，疑似丢数据：") +
            topics[id] + " (" + std::to_string(delta) + " ns)");
        }
      }
    }
    if (incoming > 0) stamp = incoming;
  }

  using StampHistory = std::deque<std::pair<int64_t, Clock::time_point>>;
  void recent(StampHistory& own, int64_t stamp, StampHistory& other) {
    const auto now = Clock::now();
    while (!own.empty() && now - own.front().second > 1s) own.pop_front();
    while (!other.empty() && now - other.front().second > 1s) other.pop_front();
    if (std::any_of(other.begin(), other.end(), [=](const auto& item) { return item.first == stamp; }))
      last_sync_ = now;
    own.emplace_back(stamp, now);
  }

  bool fresh(Stream id) const { return Clock::now() - streams_[id].last < 2s; }
  bool sync_ok() const { return Clock::now() - last_sync_ < 1500ms; }

  std::string unavailable(unsigned devices = recording_policy::all) const {
    for (size_t i = 0; i < SessionId; ++i) {
      if (recording_policy::includes(devices, i) && !fresh(static_cast<Stream>(i))) return std::string("未收到数据或数据流已中断：") + topics[i];
    }
    if ((devices & 4U) && !session_) return "未收到 X5 会话曝光与采集参数";
    if ((devices & 3U) == 3U && !sync_ok()) return "海康时间戳与 MID360 timebase 未匹配，检查硬触发和同步链路";
    return {};
  }

  void publish_status() {
    std::ostringstream out;
    auto why = unavailable();
    out << "{\"recording\":" << writer_.status() << ",\"ready\":" << (why.empty() ? "true" : "false")
        << ",\"unavailable\":" << json(why) << ",\"hik_sync\":" << (sync_ok() ? "true" : "false")
        << ",\"lidar_points\":" << lidar_points_
        << ",\"hik_width\":" << hik_width_ << ",\"hik_height\":" << hik_height_
        << ",\"hik_sdk_frames\":" << hik_counts_[0] << ",\"hik_sdk_missing\":" << hik_counts_[1]
        << ",\"hik_conversion_failures\":" << hik_counts_[2] << ",\"hik_published\":" << hik_counts_[3]
        << ",\"selections\":{";
    for (unsigned devices = 1; devices <= recording_policy::all; ++devices) {
      if (devices > 1) out << ',';
      out << json(std::to_string(devices)) << ':' << json(unavailable(devices));
    }
    out << "},\"topics\":{";
    const auto now = Clock::now();
    for (size_t i = 0; i < SessionId; ++i) {
      if (i) out << ',';
      const auto& s = streams_[i];
      auto age = s.count ? std::chrono::duration_cast<std::chrono::milliseconds>(now - s.last).count() : -1;
      out << json(topics[i]) << ":{\"count\":" << s.count << ",\"age_ms\":" << age << '}';
    }
    out << "}}";
    try {
      atomic_file(runtime_ / "recorder.json", out.str());
    } catch (const std::exception& e) {
      std::cerr << "Recorder status: " << e.what() << std::endl;
    }
  }

  fs::path runtime_;
  Writer writer_;
  HikPreview preview_;
  PointPreview point_preview_;
  std::array<rclcpp::SubscriptionBase::SharedPtr, StreamCount> subs_;
  rclcpp::Subscription<std_msgs::msg::UInt64MultiArray>::SharedPtr hik_status_;
  std::array<StreamState, SessionId> streams_;
  Session::ConstSharedPtr session_;
  StampHistory points_, images_;
  Clock::time_point last_sync_{}, armed_at_{};
  int64_t arm_mono_ns_ = 0;
  size_t lidar_points_ = 0;
  uint32_t hik_width_ = 0, hik_height_ = 0;
  bool have_hik_status_ = false;
  std::array<uint64_t, 4> hik_counts_{};
};

int main(int argc, char** argv) {
  if (argc != 4) {
    std::cerr << "Usage: joint_recorder RUNTIME_DIR BAG_DIR MCAP_CONFIG" << std::endl;
    return 2;
  }
  std::signal(SIGINT, [](int) { stopping = 1; });
  std::signal(SIGTERM, [](int) { stopping = 1; });
  rclcpp::init(0, nullptr, rclcpp::InitOptions{}, rclcpp::SignalHandlerOptions::None);
  try {
    auto capture = std::make_shared<Capture>(argv[1], argv[2], argv[3]);
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(capture);
    auto next_tick = Clock::now();
    while (!stopping) {
      executor.spin_once(10ms);
      if (Clock::now() >= next_tick) {
        capture->tick();
        next_tick = Clock::now() + 100ms;
      }
    }
    capture->shutdown();
    executor.remove_node(capture);
    capture.reset();
  } catch (const std::exception& e) {
    std::cerr << "Joint recorder: " << e.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
