// Diagnostic capture only: keep SDK timestamps and sensor units unchanged.
// Video callback counts are packet counts, not decoded frame rates.
#include <camera/camera.h>
#include <camera/device_discovery.h>
#include <atomic>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <mutex>
#include <stdexcept>
#include <thread>

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
static volatile std::sig_atomic_t interrupted = 0;
static void signal_handler(int) { interrupted = 1; }
static int64_t host_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
}
static int64_t monotonic_ns() {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
}

struct Counters {
  uint64_t video_packets = 0, video_bytes = 0, imu_samples = 0, exposures = 0;
  uint64_t imu_backwards = 0, video_backwards = 0;
};

class Capture final : public ins_camera::StreamDelegate {
 public:
  Capture(const fs::path& directory, const std::string& suffix)
      : directory_(directory), suffix_(suffix),
        video_(directory / "video_packets.csv"), imu_(directory / "imu.csv"),
        exposure_(directory / "exposure.csv") {
    if (!video_ || !imu_ || !exposure_) throw std::runtime_error("Cannot create capture files");
    video_ << "stream_index,sdk_timestamp_raw,host_unix_ns,host_monotonic_ns,byte_offset,bytes,stream_type\n";
    imu_ << "sdk_timestamp_raw,host_unix_ns,host_monotonic_ns,ax_raw,ay_raw,az_raw,gx_raw,gy_raw,gz_raw\n";
    exposure_ << "sdk_timestamp_raw,host_unix_ns,host_monotonic_ns,exposure_time_raw\n";
    imu_ << std::setprecision(17);
    exposure_ << std::setprecision(17);
  }
  void OnAudioData(const uint8_t*, size_t, int64_t) override {}
  void OnVideoData(const uint8_t* data, size_t size, int64_t timestamp,
                   uint8_t type, int index) override {
    const auto received = host_ns(), monotonic = monotonic_ns();
    std::lock_guard<std::mutex> guard(mutex_);
    auto& sink = streams_[index];
    if (!sink.file.is_open()) {
      sink.file.open(directory_ / ("stream_" + std::to_string(index) + suffix_), std::ios::binary);
    }
    if (sink.seen && timestamp < sink.last_timestamp) ++counts_.video_backwards;
    sink.seen = true;
    sink.last_timestamp = timestamp;
    sink.file.write(reinterpret_cast<const char*>(data), size);
    video_ << index << ',' << timestamp << ',' << received << ',' << monotonic << ','
           << sink.offset << ',' << size << ',' << static_cast<unsigned>(type) << '\n';
    sink.offset += size;
    ++counts_.video_packets;
    counts_.video_bytes += size;
    if (!sink.file || !video_) io_failed = true;
  }
  void OnGyroData(const std::vector<ins_camera::GyroData>& samples) override {
    const auto received = host_ns(), monotonic = monotonic_ns();
    std::lock_guard<std::mutex> guard(mutex_);
    for (const auto& sample : samples) {
      if (imu_seen_ && sample.timestamp < last_imu_timestamp_) ++counts_.imu_backwards;
      imu_seen_ = true;
      last_imu_timestamp_ = sample.timestamp;
      imu_ << sample.timestamp << ',' << received << ',' << monotonic << ','
           << sample.ax << ',' << sample.ay << ',' << sample.az << ','
           << sample.gx << ',' << sample.gy << ',' << sample.gz << '\n';
      ++counts_.imu_samples;
    }
    if (!imu_) io_failed = true;
  }
  void OnExposureData(const ins_camera::ExposureData& sample) override {
    const auto received = host_ns(), monotonic = monotonic_ns();
    std::lock_guard<std::mutex> guard(mutex_);
    exposure_ << sample.timestamp << ',' << received << ',' << monotonic << ',' << sample.exposure_time << '\n';
    ++counts_.exposures;
    if (!exposure_) io_failed = true;
  }
  Counters snapshot() {
    std::lock_guard<std::mutex> guard(mutex_);
    return counts_;
  }
  void flush() {
    std::lock_guard<std::mutex> guard(mutex_);
    video_.flush(); imu_.flush(); exposure_.flush();
    if (!video_ || !imu_ || !exposure_) io_failed = true;
    for (auto& [index, sink] : streams_) {
      (void)index;
      sink.file.flush();
      if (!sink.file) io_failed = true;
    }
  }
  std::atomic<bool> io_failed{false};
 private:
  struct Sink {
    std::ofstream file;
    uint64_t offset = 0;
    int64_t last_timestamp = 0;
    bool seen = false;
  };
  fs::path directory_;
  std::string suffix_;
  std::ofstream video_, imu_, exposure_;
  std::map<int, Sink> streams_;
  std::mutex mutex_;
  Counters counts_;
  int64_t last_imu_timestamp_ = 0;
  bool imu_seen_ = false;
};

struct Session {
  std::shared_ptr<ins_camera::Camera> camera;
  bool opened = false, streaming = false;
  ~Session() {
    if (streaming) camera->StopLiveStreaming();
    if (opened) camera->Close();
  }
};

int main(int argc, char** argv) {
  try {
    bool list_only = false;
    int seconds = 30;
    std::string resolution = "1920x960";
    fs::path output;
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      if (arg == "--help") {
        std::cout << "x5_probe --list\n"
                     "x5_probe --seconds 30 --output NEW_DIRECTORY [--resolution 1920x960|2160x1080|2560x1280|3840x1920]\n"
                     "Captures USB preview, IMU and exposure; does not start SD recording.\n"
                     "SDK timestamps and units remain raw and must be verified before SLAM.\n";
        return 0;
      } else if (arg == "--list") list_only = true;
      else if (arg == "--seconds" && i + 1 < argc) seconds = std::stoi(argv[++i]);
      else if (arg == "--output" && i + 1 < argc) output = argv[++i];
      else if (arg == "--resolution" && i + 1 < argc) resolution = argv[++i];
      else throw std::runtime_error("Invalid argument: " + arg);
    }
    if (seconds < 1 || seconds > 3600) throw std::runtime_error("seconds must be 1..3600");
    const std::map<std::string, ins_camera::VideoResolution> resolutions = {
      {"1920x960", ins_camera::VideoResolution::RES_1920_960P30},
      {"2160x1080", ins_camera::VideoResolution::RES_2160_1080P30},
      {"2560x1280", ins_camera::VideoResolution::RES_2560_1280P30},
      {"3840x1920", ins_camera::VideoResolution::RES_3840_1920P30}
    };
    if (!resolutions.count(resolution)) throw std::runtime_error("Unsupported resolution argument");
    if (!list_only && output.empty()) throw std::runtime_error("Specify --output NEW_DIRECTORY");
    ins_camera::SetLogLevel(ins_camera::LogLevel::ERR);
    ins_camera::DeviceDiscovery discovery;
    auto devices = discovery.GetAvailableDevices();
    std::cout << "Discovered cameras: " << devices.size() << std::endl;
    if (devices.empty()) {
      std::cerr << "No accessible camera. Check power, USB Android-control mode and USB permissions.\n";
      return 2;
    }
    for (size_t i = 0; i < devices.size(); ++i)
      std::cout << '[' << i << "] " << devices[i].camera_name << " firmware=" << devices[i].fw_version << '\n';
    if (list_only || devices.size() != 1) {
      discovery.FreeDeviceDescriptors(devices);
      if (list_only) return 0;
      throw std::runtime_error("Connect exactly one camera for this diagnostic");
    }
    const auto model = devices[0].camera_name, firmware = devices[0].fw_version;
    Session session;
    session.camera = std::make_shared<ins_camera::Camera>(devices[0].info);
    session.opened = session.camera->Open();
    discovery.FreeDeviceDescriptors(devices);
    if (!session.opened) throw std::runtime_error("Camera Open failed");
    auto& camera = session.camera;
    if (camera->CaptureCurrentStatus()) throw std::runtime_error("Camera is already capturing; stop it before testing");
    if (output.has_parent_path()) fs::create_directories(output.parent_path());
    if (!fs::create_directory(output)) throw std::runtime_error("Output directory already exists; choose a new one");
    std::ofstream metadata(output / "metadata.txt");
    if (!metadata) throw std::runtime_error("Cannot create metadata file");
    metadata << "model=" << model << "\nfirmware=" << firmware
             << "\nsdk_package=CameraSDK-2.1.1.1-Linux\nrequested_resolution=" << resolution
             << "\ntimestamp_units=SDK raw; not yet verified\nsensor_units=SDK raw; no scaling applied\n";
    if (!camera->SetVideoSubMode(ins_camera::SubVideoMode::VIDEO_LIVEVIEW))
      throw std::runtime_error("SetVideoSubMode(VIDEO_LIVEVIEW) failed");
    ins_camera::RecordParams record{};
    record.resolution = resolutions.at(resolution);
    if (!camera->SetVideoCaptureParams(record, ins_camera::CameraFunctionMode::FUNCTION_MODE_LIVE_STREAM))
      throw std::runtime_error("SetVideoCaptureParams(LIVE_STREAM) failed");
    const auto codec = camera->GetVideoEncodeType();
    const std::string suffix = codec == ins_camera::VideoEncodeType::H265 ? ".h265" : ".h264";
    metadata << "codec=" << suffix.substr(1) << '\n';
    auto capture = std::make_shared<Capture>(output, suffix);
    std::shared_ptr<ins_camera::StreamDelegate> delegate = capture;
    camera->SetStreamDelegate(delegate);
    ins_camera::LiveStreamParam params{};
    params.video_resolution = record.resolution;
    params.lrv_video_resulution = ins_camera::VideoResolution::RES_1440_720P30;
    params.video_bitrate = 4 * 1024 * 1024;
    params.enable_audio = false;
    params.enable_gyro = true;
    params.using_lrv = false;
    std::signal(SIGINT, signal_handler);
    std::signal(SIGTERM, signal_handler);
    session.streaming = camera->StartLiveStreaming(params);
    if (!session.streaming) throw std::runtime_error("StartLiveStreaming failed");
    const auto preview = camera->GetPreviewParam();
    metadata << "preview_src_width=" << preview.crop_info.src_width
             << "\npreview_src_height=" << preview.crop_info.src_height
             << "\npreview_dst_width=" << preview.crop_info.dst_width
             << "\npreview_dst_height=" << preview.crop_info.dst_height
             << "\ndelay_timestamp_raw=" << preview.delay_timestamp
             << "\nsweep_time_raw=" << preview.sweep_time
             << "\nacceleration_range_raw=" << preview.acceleration_range
             << "\ngyro_range_raw=" << preview.gyro_range << '\n';
    for (size_t i = 0; i < preview.offset.size(); ++i)
      metadata << "camera_offset_" << i << '=' << preview.offset[i] << '\n';
    metadata.flush();
    std::cout << "Capturing " << seconds << " seconds to " << output << std::endl;
    const auto start = Clock::now();
    int last_second = -1;
    bool disconnected = false;
    while (!interrupted && !capture->io_failed) {
      const auto elapsed = std::chrono::duration_cast<std::chrono::seconds>(Clock::now() - start).count();
      if (elapsed >= seconds) break;
      if (elapsed != last_second) {
        if (!camera->IsConnected()) { disconnected = true; break; }
        const auto c = capture->snapshot();
        std::cout << "t=" << elapsed << "s packets=" << c.video_packets << " bytes=" << c.video_bytes
                  << " imu=" << c.imu_samples << " exposure=" << c.exposures
                  << " backwards(video/imu)=" << c.video_backwards << '/' << c.imu_backwards << std::endl;
        capture->flush();
        last_second = static_cast<int>(elapsed);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (!camera->StopLiveStreaming()) std::cerr << "Warning: stop preview was not acknowledged\n";
    session.streaming = false;
    camera->Close();
    session.opened = false;
    capture->flush();
    const auto c = capture->snapshot();
    metadata << "video_packets=" << c.video_packets << "\nimu_samples=" << c.imu_samples
             << "\nexposures=" << c.exposures << "\ninterrupted=" << bool(interrupted)
             << "\ndisconnected=" << disconnected << "\nio_failed=" << capture->io_failed.load() << '\n';
    if (disconnected || capture->io_failed || !c.video_bytes || !c.imu_samples) {
      std::cerr << "Capture incomplete: check video, IMU, USB and disk state.\n";
      return 3;
    }
    std::cout << "Video and IMU received. Validate decoding, timestamp units and alignment before SLAM.\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << "Error: " << error.what() << std::endl;
    return 1;
  }
}
