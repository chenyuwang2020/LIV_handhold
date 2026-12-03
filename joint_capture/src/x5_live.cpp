#include <camera/camera.h>
#include <camera/device_discovery.h>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
extern "C" {
#include <libavcodec/avcodec.h>
#include <libswscale/swscale.h>
}
#include <array>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <csignal>
#include <cstring>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <map>
#include <mutex>
#include <sstream>
#include <thread>
#include <vector>
#include "recorder.hpp"
#include "capture_controls.hpp"
#include <optional>
#include <sys/prctl.h>
#ifdef X5_JOINT_ROS
#include "x5_ros_feed.hpp"
#endif

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;
static volatile std::sig_atomic_t stopped = 0;
static volatile std::sig_atomic_t record_stop_requested = 0;
static void handle_signal(int) { stopped = 1; }
static void handle_record_stop(int) { record_stop_requested = 1; }
static double steady_s() { return std::chrono::duration<double>(Clock::now().time_since_epoch()).count(); }
static double unix_s() { return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count(); }
static std::string quote(const std::string& text) {
  std::ostringstream out;
  out << '"';
  for (unsigned char c : text) {
    if (c == '"' || c == '\\') out << '\\' << c;
    else if (c < 32) out << "\\u" << std::hex << std::setw(4) << std::setfill('0') << int(c) << std::dec;
    else out << c;
  }
  out << '"';
  return out.str();
}
static void atomic_text(const fs::path& path, const std::string& text) {
  auto tmp = path; tmp += ".tmp";
  std::ofstream file(tmp);
  file << text;
  file.close();
  if (!file) throw std::runtime_error("Cannot write panel state");
  fs::rename(tmp, path);
}

struct Packet {
  std::vector<uint8_t> data;
  int64_t timestamp;
  int stream;
};
struct State {
  uint64_t packets = 0, bytes = 0, frames = 0, imu_count = 0, exposures = 0;
  uint64_t invalid_video_ts = 0, imu_gaps = 0, backwards = 0, queue_drops = 0, decode_errors = 0;
  uint64_t image_id = 0;
  double max_imu_gap = 0, last_video_arrival = 0, last_imu_arrival = 0, last_image_arrival = 0, exposure_s = 0;
  std::string decoder_failure;
  int64_t last_video_ts = 0, last_imu_ts = 0, decoded_ts = 0;
  int width = 0, height = 0;
  std::array<double, 6> imu{};
  std::deque<std::array<double, 7>> history;
};

class LiveCapture final : public ins_camera::StreamDelegate {
 public:
  LiveCapture(fs::path directory, AVCodecID codec, std::shared_ptr<x5::Recorder> recorder)
      : directory_(std::move(directory)), codec_(codec), recorder_(std::move(recorder)) {
    worker_ = std::thread([this] { worker(); });
  }
  ~LiveCapture() { shutdown(); }
#ifdef X5_JOINT_ROS
  void attach(std::shared_ptr<joint::X5RosFeed> feed) { feed_ = std::move(feed); }
#endif
  void shutdown() {
    { std::lock_guard<std::mutex> lock(queue_mutex_); quit_ = true; queue_.clear(); }
    ready_.notify_one();
    if (worker_.joinable()) worker_.join();
  }
  void OnAudioData(const uint8_t*, size_t, int64_t) override {}
  void OnVideoData(const uint8_t* data, size_t size, int64_t timestamp, uint8_t type, int index) override {
    const auto host = x5::unix_ns(), mono = x5::mono_ns();
    if (recorder_) recorder_->video(data, size, timestamp, type, index, host, mono);
#ifdef X5_JOINT_ROS
    if (feed_) feed_->video(data, size, timestamp, type, index, host, mono);
#endif
    {
      std::lock_guard<std::mutex> lock(state_mutex_);
      ++state_.packets; state_.bytes += size; state_.last_video_arrival = steady_s();
      if (timestamp <= 0) ++state_.invalid_video_ts;
      else {
        if (state_.last_video_ts && timestamp < state_.last_video_ts) ++state_.backwards;
        state_.last_video_ts = timestamp;
      }
    }
    // This panel expects the X5's side-by-side preview in stream 0.
    if (index != 0) return;
    std::lock_guard<std::mutex> lock(queue_mutex_);
    if (quit_) return;
    if (queue_.size() >= 30) {
      std::lock_guard<std::mutex> state_lock(state_mutex_);
      ++state_.queue_drops;
      return;
    }
    queue_.push_back({std::vector<uint8_t>(data, data + size), timestamp, index});
    ready_.notify_one();
  }
  void OnGyroData(const std::vector<ins_camera::GyroData>& samples) override {
    const auto host = x5::unix_ns(), mono = x5::mono_ns();
    if (recorder_) recorder_->imu(samples, host, mono);
#ifdef X5_JOINT_ROS
    if (feed_) feed_->imu(samples, host, mono);
#endif
    std::lock_guard<std::mutex> lock(state_mutex_);
    state_.last_imu_arrival = steady_s();
    for (const auto& s : samples) {
      if (state_.last_imu_ts) {
        const double gap = static_cast<double>(s.timestamp - state_.last_imu_ts);
        if (gap < 0) ++state_.backwards;
        if (gap > 3) ++state_.imu_gaps;
        state_.max_imu_gap = std::max(gap, state_.max_imu_gap);
      }
      state_.last_imu_ts = s.timestamp;
      state_.imu = {s.ax, s.ay, s.az, s.gx, s.gy, s.gz};
      ++state_.imu_count;
      if (state_.imu_count % 10 == 0) {
        state_.history.push_back({double(s.timestamp), s.ax, s.ay, s.az, s.gx, s.gy, s.gz});
        if (state_.history.size() > 500) state_.history.pop_front();
      }
    }
  }
  void OnExposureData(const ins_camera::ExposureData& sample) override {
    const auto host = x5::unix_ns(), mono = x5::mono_ns();
    if (recorder_) recorder_->exposure(sample, host, mono);
#ifdef X5_JOINT_ROS
    if (feed_) feed_->exposure(sample, host, mono);
#endif
    std::lock_guard<std::mutex> lock(state_mutex_);
    ++state_.exposures;
    state_.exposure_s = sample.exposure_time;
  }
  State snapshot() { std::lock_guard<std::mutex> lock(state_mutex_); return state_; }
 private:
  void count_error() { std::lock_guard<std::mutex> lock(state_mutex_); ++state_.decode_errors; }
  void worker() {
    AVCodecContext* context = nullptr;
    AVFrame* frame = nullptr;
    AVPacket* packet = nullptr;
    SwsContext* scaler = nullptr;
    try {
      const AVCodec* codec = avcodec_find_decoder(codec_);
      if (!codec) throw std::runtime_error("Video decoder unavailable");
      context = avcodec_alloc_context3(codec);
      if (!context) throw std::runtime_error("Cannot allocate decoder");
      context->thread_count = 2;
      context->thread_type = FF_THREAD_SLICE;
      context->pkt_timebase = AVRational{1, 1000}; // This SDK/firmware pair was measured in milliseconds.
      if (avcodec_open2(context, codec, nullptr) < 0) throw std::runtime_error("Cannot open decoder");
      frame = av_frame_alloc(); packet = av_packet_alloc();
      if (!frame || !packet) throw std::runtime_error("Cannot allocate video frame");
      double last_jpeg = 0;
      auto drain = [&] {
        int rc;
        while ((rc = avcodec_receive_frame(context, frame)) >= 0) {
          uint64_t frame_id;
          {
            std::lock_guard<std::mutex> lock(state_mutex_);
            frame_id = ++state_.frames;
            state_.width = frame->width; state_.height = frame->height;
            state_.decoded_ts = frame->best_effort_timestamp == AV_NOPTS_VALUE ? 0 : frame->best_effort_timestamp;
          }
          // Decode every frame; only downsample the browser display to reduce CPU and traffic.
          if (steady_s() - last_jpeg >= 1.0 / 15.0) {
            const int w = std::min(1280, frame->width);
            const int h = frame->height * w / frame->width;
            scaler = sws_getCachedContext(scaler, frame->width, frame->height,
                static_cast<AVPixelFormat>(frame->format), w, h, AV_PIX_FMT_BGR24,
                SWS_BILINEAR, nullptr, nullptr, nullptr);
            if (!scaler) throw std::runtime_error("Cannot scale video");
            cv::Mat bgr(h, w, CV_8UC3);
            uint8_t* planes[] = {bgr.data, nullptr, nullptr, nullptr};
            int strides[] = {static_cast<int>(bgr.step), 0, 0, 0};
            sws_scale(scaler, frame->data, frame->linesize, 0, frame->height, planes, strides);
            std::vector<uint8_t> jpeg;
            if (!cv::imencode(".jpg", bgr, jpeg, {cv::IMWRITE_JPEG_QUALITY, 82}))
              throw std::runtime_error("JPEG encoding failed");
            std::ofstream out(directory_ / "frame.tmp", std::ios::binary);
            out.write(reinterpret_cast<const char*>(jpeg.data()), jpeg.size()); out.close();
            if (!out) throw std::runtime_error("Cannot write preview frame");
            fs::rename(directory_ / "frame.tmp", directory_ / "frame.jpg");
            { std::lock_guard<std::mutex> lock(state_mutex_); state_.image_id = frame_id; state_.last_image_arrival = steady_s(); }
            last_jpeg = steady_s();
          }
          av_frame_unref(frame);
        }
        if (rc != AVERROR(EAGAIN) && rc != AVERROR_EOF) count_error();
      };
      while (true) {
        Packet input;
        {
          std::unique_lock<std::mutex> lock(queue_mutex_);
          ready_.wait(lock, [&] { return quit_ || !queue_.empty(); });
          if (quit_) break;
          input = std::move(queue_.front()); queue_.pop_front();
        }
        av_packet_unref(packet);
        if (av_new_packet(packet, input.data.size()) < 0) throw std::runtime_error("Cannot allocate video packet");
        std::memcpy(packet->data, input.data.data(), input.data.size());
        packet->pts = input.timestamp > 0 ? input.timestamp : AV_NOPTS_VALUE;
        packet->dts = AV_NOPTS_VALUE;
        int rc = avcodec_send_packet(context, packet);
        if (rc == AVERROR(EAGAIN)) { drain(); rc = avcodec_send_packet(context, packet); }
        if (rc < 0) count_error();
        else drain();
      }
    } catch (const std::exception& error) {
      count_error(); std::cerr << "Decoder: " << error.what() << std::endl;
      std::lock_guard<std::mutex> lock(state_mutex_);
      state_.decoder_failure = error.what();
    }
    sws_freeContext(scaler);
    av_packet_free(&packet); av_frame_free(&frame); avcodec_free_context(&context);
  }
  fs::path directory_;
  AVCodecID codec_;
  std::shared_ptr<x5::Recorder> recorder_;
#ifdef X5_JOINT_ROS
  std::shared_ptr<joint::X5RosFeed> feed_;
#endif
  std::mutex state_mutex_, queue_mutex_;
  std::condition_variable ready_;
  std::deque<Packet> queue_;
  State state_;
  bool quit_ = false;
  std::thread worker_;
};

int main(int argc, char** argv) {
  std::signal(SIGINT, handle_signal); std::signal(SIGTERM, handle_signal);
  std::signal(SIGUSR1, handle_record_stop);
  const auto parent = getppid();
  if (prctl(PR_SET_PDEATHSIG, SIGTERM) != 0 || getppid() != parent) return 1;
  if (argc < 3) { std::cerr << "Usage: x5_live RUNTIME_DIRECTORY RESOLUTION [RECORD_DIRECTORY] [--profile live|controlled --fps 30 --exposure preserve|auto|manual --shutter DENOM --iso ISO]\n"; return 1; }
  const fs::path directory = argv[1];
  std::shared_ptr<ins_camera::Camera> camera;
  std::shared_ptr<LiveCapture> capture;
  std::shared_ptr<x5::Recorder> recorder;
#ifdef X5_JOINT_ROS
  std::shared_ptr<joint::X5RosFeed> feed;
  std::string session_json;
  double last_session_publish = 0;
#endif
  bool opened = false, streaming = false;
  CaptureControls controls;
  fs::path record_directory;
  std::optional<ExposureSnapshot> original_exposure, applied_exposure;
  std::shared_ptr<ins_camera::ExposureSettings> exposure_settings;
  int result = 0;
  try {
    for(int i=3;i<argc;++i) {
      const std::string arg=argv[i];
      if(arg.rfind("--",0)!=0 && record_directory.empty()) { record_directory=arg;continue; }
      if(i+1>=argc) throw std::runtime_error("Missing control argument");
      const std::string value=argv[++i];
      if(arg=="--profile")controls.profile=value;
      else if(arg=="--fps")controls.fps=std::stoi(value);
      else if(arg=="--exposure")controls.exposure=value;
      else if(arg=="--shutter")controls.shutter=std::stoi(value);
      else if(arg=="--iso")controls.iso=std::stoi(value);
      else throw std::runtime_error("Unknown control argument: "+arg);
    }
    controls.validate(argv[2]);
#ifdef X5_JOINT_ROS
    if (!record_directory.empty() || controls.profile != "controlled")
      throw std::runtime_error("联录入口要求 X5 可控曝光模式");
    rclcpp::init(0, nullptr, rclcpp::InitOptions{}, rclcpp::SignalHandlerOptions::None);
#endif
    fs::create_directories(directory);
    atomic_text(directory / "state.json", "{\"status\":\"connecting\"}");
    ins_camera::SetLogLevel(ins_camera::LogLevel::ERR);
    av_log_set_level(AV_LOG_ERROR);
    ins_camera::DeviceDiscovery discovery;
    auto devices = discovery.GetAvailableDevices();
    if (devices.empty()) throw std::runtime_error("未找到可访问的 X5，请检查 USB 连接、安卓手机控制模式和访问权限。");
    if (devices.size() != 1) {
      discovery.FreeDeviceDescriptors(devices);
      throw std::runtime_error("请只连接一台相机。");
    }
    const auto name = devices[0].camera_name, firmware = devices[0].fw_version;
    camera = std::make_shared<ins_camera::Camera>(devices[0].info);
    opened = camera->Open();
    discovery.FreeDeviceDescriptors(devices);
    if (!opened) throw std::runtime_error("相机连接失败，请关闭其他占用相机的程序后重试。");
    if (camera->CaptureCurrentStatus()) throw std::runtime_error("相机正在录制，请先停止机内录制再连接面板。");
    const std::string resolution = argv[2];
    const bool controlled=controls.profile=="controlled";
    const auto res = resolution == "1920x960" ? ins_camera::VideoResolution::RES_1920_960P30 : ins_camera::VideoResolution::RES_3840_1920P30;
    const auto function_mode=controlled?ins_camera::CameraFunctionMode::FUNCTION_MODE_NORMAL_VIDEO:ins_camera::CameraFunctionMode::FUNCTION_MODE_LIVE_STREAM;
    if(controlled) original_exposure=ExposureSnapshot::read(camera->GetExposureSettings(function_mode));
    if (!camera->SetVideoSubMode(controlled?ins_camera::SubVideoMode::VIDEO_NORMAL:ins_camera::SubVideoMode::VIDEO_LIVEVIEW)) throw std::runtime_error("切换预览模式失败。");
    ins_camera::RecordParams record{}; record.resolution = res;
    if (!camera->SetVideoCaptureParams(record, function_mode))
      throw std::runtime_error("设置预览分辨率失败。");
    if(controlled) {
      exposure_settings=original_exposure->settings();
      exposure_settings->SetExposureMode(controls.exposure=="manual"?ins_camera::PhotographyOptions_ExposureMode::MANUAL:ins_camera::PhotographyOptions_ExposureMode::FULL_AUTO);
      if(controls.exposure=="manual") { exposure_settings->SetShutterSpeed(1.0/controls.shutter);exposure_settings->SetIso(controls.iso); }
      if(!camera->SetExposureSettings(function_mode,exposure_settings))throw std::runtime_error("相机拒绝曝光设置。");
    }
    const bool hevc = camera->GetVideoEncodeType() == ins_camera::VideoEncodeType::H265;
    if (!record_directory.empty()) recorder = std::make_shared<x5::Recorder>(record_directory, hevc);
    capture = std::make_shared<LiveCapture>(directory, hevc ? AV_CODEC_ID_HEVC : AV_CODEC_ID_H264, recorder);
#ifdef X5_JOINT_ROS
    feed = std::make_shared<joint::X5RosFeed>(hevc);
    capture->attach(feed);
#endif
    std::shared_ptr<ins_camera::StreamDelegate> delegate = capture;
    camera->SetStreamDelegate(delegate);
    ins_camera::LiveStreamParam params{};
    params.video_resolution = res;
    params.lrv_video_resulution = ins_camera::VideoResolution::RES_1440_720P30;
    params.enable_audio = false; params.enable_gyro = true; params.using_lrv = false;
    params.video_bitrate = 4 * 1024 * 1024;
    std::signal(SIGINT, handle_signal); std::signal(SIGTERM, handle_signal);
    std::signal(SIGUSR1, handle_record_stop);
    streaming = camera->StartLiveStreaming(params);
    if (!streaming) throw std::runtime_error("启动预览失败。");
    if(controlled) {
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      if(!camera->SetExposureSettings(function_mode,exposure_settings)) throw std::runtime_error("启动预览后应用曝光失败。");
      applied_exposure=ExposureSnapshot::read(camera->GetExposureSettings(function_mode));
      if(controls.exposure=="manual" && (applied_exposure->mode!=ins_camera::PhotographyOptions_ExposureMode::MANUAL || applied_exposure->iso!=controls.iso || std::abs(applied_exposure->shutter-1.0/controls.shutter)>1e-6))
        throw std::runtime_error("相机曝光参数读回与请求不符。");
    }
    if (recorder
#ifdef X5_JOINT_ROS
        || feed
#endif
    ) {
      const auto preview = camera->GetPreviewParam();
      std::ostringstream calibration;
      calibration << std::setprecision(17) << "{\"model\":" << quote(name) << ",\"firmware\":" << quote(firmware)
        << ",\"capture_started_host_unix_ns\":" << x5::unix_ns()
        << ",\"codec\":" << quote(hevc ? "h265" : "h264") << ",\"requested_resolution\":" << quote(resolution)
        << ",\"controls_requested\":" << controls.json()
        << ",\"exposure_readback\":" << (applied_exposure?applied_exposure->json():"null")
        << ",\"exposure_original\":" << (original_exposure?original_exposure->json():"null")
        << ",\"src_width\":" << preview.crop_info.src_width << ",\"src_height\":" << preview.crop_info.src_height
        << ",\"dst_width\":" << preview.crop_info.dst_width << ",\"dst_height\":" << preview.crop_info.dst_height
        << ",\"delay_timestamp_raw\":" << preview.delay_timestamp << ",\"sweep_time_raw\":" << preview.sweep_time
        << ",\"acceleration_range_raw\":" << preview.acceleration_range << ",\"gyro_range_raw\":" << preview.gyro_range
        << ",\"camera_offsets_raw\":[";
      for (size_t i = 0; i < preview.offset.size(); ++i) { if (i) calibration << ','; calibration << quote(preview.offset[i]); }
      calibration << "]}";
      if (recorder) atomic_text(record_directory/"camera.json", calibration.str());
#ifdef X5_JOINT_ROS
      session_json = calibration.str();
      feed->session(session_json);
      last_session_publish = steady_s();
#endif
    }
    const double start = steady_s();
    double previous_time = start, last_battery = -100, last_check = start;
    State previous=capture->snapshot(); // Exclude frames received during startup/configuration from the first rate interval.
    double fps = 0, imu_hz = 0, mbps = 0;
    ins_camera::BatteryStatus battery{};
    bool battery_known = false;
    while (!stopped) {
      if (record_stop_requested && recorder) { recorder->stop(); record_stop_requested = 0; }
      double now = steady_s();
      if (now - last_check >= 2) {
        if (!camera->IsConnected()) throw std::runtime_error("相机连接已中断。");
        last_check = now;
      }
      if (now - last_battery >= 10) {
        battery_known = camera->GetBatteryStatus(battery); last_battery = now;
      }
      const auto s = capture->snapshot();
      now = steady_s();
#ifdef X5_JOINT_ROS
      if (const auto error = feed->failure(); !error.empty()) throw std::runtime_error(error);
      if (now - last_session_publish >= 1) {
        feed->session(session_json);
        last_session_publish = now;
      }
      const bool has_stream = s.packets && s.imu_count;
#else
      if (!s.decoder_failure.empty()) throw std::runtime_error("视频解码已停止：" + s.decoder_failure);
      const bool has_stream = s.image_id;
#endif
      const double dt = now - previous_time;
      if (dt >= 1) {
        fps = (s.frames - previous.frames) / dt;
        imu_hz = (s.imu_count - previous.imu_count) / dt;
        mbps = (s.bytes - previous.bytes) * 8.0 / dt / 1000000.0;
        previous = s; previous_time = now;
      }
      std::ostringstream out;
      out << std::setprecision(15) << "{\"status\":" << quote(has_stream ? "streaming" : "connecting")
          << ",\"updated_at\":" << unix_s()
          << ",\"name\":" << quote(name) << ",\"firmware\":" << quote(firmware)
          << ",\"codec\":" << quote(hevc ? "H.265" : "H.264") << ",\"resolution\":" << quote(resolution)
          << ",\"controls\":" << controls.json()
          << ",\"exposure_readback\":" << (applied_exposure?applied_exposure->json():"null")
          << ",\"exposure_verified\":" << (controls.exposure=="manual" && s.exposures>0 && std::abs(s.exposure_s-1.0/controls.shutter)<std::max(0.00003,0.02/controls.shutter)?"true":"false")
          << ",\"uptime\":" << now-start << ",\"fps\":" << fps << ",\"imu_hz\":" << imu_hz
          << ",\"mbps\":" << mbps << ",\"frames\":" << s.frames << ",\"imu_count\":" << s.imu_count
          << ",\"exposures\":" << s.exposures << ",\"video_packets\":" << s.packets
          << ",\"video_age_ms\":" << (s.last_video_arrival ? (now-s.last_video_arrival)*1000 : -1)
          << ",\"imu_age_ms\":" << (s.last_imu_arrival ? (now-s.last_imu_arrival)*1000 : -1)
          << ",\"image_age_ms\":" << (s.last_image_arrival ? (now-s.last_image_arrival)*1000 : -1)
          << ",\"image_id\":" << s.image_id << ",\"width\":" << s.width << ",\"height\":" << s.height
          << ",\"video_timestamp_ms\":" << s.decoded_ts << ",\"imu_timestamp_ms\":" << s.last_imu_ts
          << ",\"invalid_video_ts\":" << s.invalid_video_ts << ",\"imu_gaps\":" << s.imu_gaps
          << ",\"max_imu_gap_ms\":" << s.max_imu_gap << ",\"backwards\":" << s.backwards
          << ",\"queue_drops\":" << s.queue_drops << ",\"decode_errors\":" << s.decode_errors << ",\"preview_error\":" << quote(s.decoder_failure)
          << ",\"exposure_ms\":" << s.exposure_s*1000 << ",\"battery\":";
      if (battery_known) {
        out << "{\"level\":" << battery.battery_level << ",\"scale\":" << battery.battery_scale
            << ",\"power_type\":" << static_cast<int>(battery.power_type) << '}';
      } else out << "null";
      out << ",\"imu\":[";
      for (size_t i=0;i<s.imu.size();++i) { if(i) out<<','; out << (std::isfinite(s.imu[i]) ? s.imu[i] : 0); }
      out << "],\"history\":[";
      for (size_t i=0;i<s.history.size();++i) {
        if(i) out<<',';
        out<<'[';
        for(size_t j=0;j<7;++j) { if(j) out<<','; out << (std::isfinite(s.history[i][j]) ? s.history[i][j] : 0); }
        out<<']';
      }
      out << "]}";
      atomic_text(directory / "state.json", out.str());
      std::this_thread::sleep_for(std::chrono::milliseconds(200));
    }
  } catch (const std::exception& error) {
    std::cerr << error.what() << std::endl;
    try { atomic_text(directory / "state.json", "{\"status\":\"error\",\"message\":"+quote(error.what())+"}"); } catch (...) {}
    result = 1;
  }
  if (recorder) recorder->stop(result ? "camera_error" : "camera_shutdown");
  if (streaming) camera->StopLiveStreaming();
  if (opened && original_exposure) {
    const bool restored=camera->SetExposureSettings(ins_camera::CameraFunctionMode::FUNCTION_MODE_NORMAL_VIDEO,original_exposure->settings());
    const auto actual=camera->GetExposureSettings(ins_camera::CameraFunctionMode::FUNCTION_MODE_NORMAL_VIDEO);
    const std::string restore_json=std::string("{\"ok\":")+(restored?"true":"false")+",\"original\":"+original_exposure->json()+
      ",\"readback\":"+(actual?ExposureSnapshot::read(actual).json():"null")+"}";
    try {
      atomic_text(directory/"exposure_restore.json",restore_json);
      if(!record_directory.empty())atomic_text(record_directory/"exposure_restore.json",restore_json);
    } catch(const std::exception& error) { std::cerr<<error.what()<<std::endl; }
    if(!restored) { std::cerr<<"恢复原有曝光配置失败，请检查相机。"<<std::endl;result=1; }
  }
  if (opened) camera->Close();
  if (capture) capture->shutdown();
#ifdef X5_JOINT_ROS
  camera.reset();
  capture.reset();
  feed.reset();
  if (rclcpp::ok()) rclcpp::shutdown();
#endif
  return result;
}
