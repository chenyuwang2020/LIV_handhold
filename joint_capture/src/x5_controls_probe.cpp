// Hardware diagnostic: every case saves raw callbacks, then restores exposure.
#include <camera/camera.h>
#include <camera/device_discovery.h>
#include "recorder.hpp"
#include <csignal>
#include <cstdlib>
#include <iostream>
#include <map>
#include <thread>

namespace fs = std::filesystem;
using namespace ins_camera;
static volatile std::sig_atomic_t quit = 0;
static void stop(int) { quit = 1; }
static std::string exposure_json(const std::shared_ptr<ExposureSettings>& s) {
  if (!s) return "null";
  std::ostringstream out;
  out << std::setprecision(17) << "{\"mode\":" << int(s->ExposureMode())
      << ",\"iso\":" << s->Iso() << ",\"shutter_s\":" << s->ShutterSpeed()
      << ",\"ev_bias\":" << s->EVBias() << ",\"iso_limit\":" << s->VideoISOTopLimit() << '}';
  return out.str();
}
static std::shared_ptr<ExposureSettings> clone(const std::shared_ptr<ExposureSettings>& s) {
  if (!s) throw std::runtime_error("Cannot read original exposure; refusing to change it");
  auto copy = std::make_shared<ExposureSettings>();
  copy->SetExposureMode(s->ExposureMode()); copy->SetIso(s->Iso());
  copy->SetShutterSpeed(s->ShutterSpeed()); copy->SetEVBias(s->EVBias());
  copy->SetVideoISOTopLimit(s->VideoISOTopLimit()); return copy;
}
class Sink : public StreamDelegate {
 public:
  std::shared_ptr<x5::Recorder> recorder;
  void OnAudioData(const uint8_t*, size_t, int64_t) override {}
  void OnVideoData(const uint8_t* p,size_t n,int64_t ts,uint8_t type,int index) override {
    recorder->video(p,n,ts,type,index,x5::unix_ns(),x5::mono_ns());
  }
  void OnGyroData(const std::vector<GyroData>& v) override { recorder->imu(v,x5::unix_ns(),x5::mono_ns()); }
  void OnExposureData(const ExposureData& v) override { recorder->exposure(v,x5::unix_ns(),x5::mono_ns()); }
};
int main(int argc,char** argv) {
  if(argc!=8){std::cerr<<"Usage: x5_controls_probe NEW_DIRECTORY WIDTH FPS MODE SHUTTER_DENOM ISO FUNCTION_MODE\n";return 1;}
  const fs::path dir=argv[1];
  std::shared_ptr<Camera> camera;
  std::shared_ptr<ExposureSettings> original;
  std::shared_ptr<Sink> sink;
  const auto function=static_cast<CameraFunctionMode>(std::stoi(argv[7]));
  bool opened=false,streaming=false,restore_ok=false,created=false;
  std::string error,readback="null",readback_live="null",original_json="null",restored="null";
  int card=-1; bool mode_ok=false,params_ok=false,exposure_ok=false;
  try {
    if(!fs::create_directory(dir)) throw std::runtime_error("Use a new output directory");
    created=true;
    std::signal(SIGINT,stop);std::signal(SIGTERM,stop);
    SetLogLevel(LogLevel::ERR);
    DeviceDiscovery discovery;auto devices=discovery.GetAvailableDevices();
    if(devices.size()!=1){discovery.FreeDeviceDescriptors(devices);throw std::runtime_error("Expected one accessible camera");}
    camera=std::make_shared<Camera>(devices[0].info);
    opened=camera->Open();discovery.FreeDeviceDescriptors(devices);
    if(!opened)throw std::runtime_error("Open failed");
    if(camera->CaptureCurrentStatus())throw std::runtime_error("Camera already capturing");
    StorageStatus storage{};if(camera->GetStorageState(storage))card=int(storage.state);
    original=clone(camera->GetExposureSettings(function));original_json=exposure_json(original);
    const std::map<std::pair<int,int>,VideoResolution> choices={
      {{3840,20},RES_3840_1920P20},{{3840,24},RES_3840_1920P24},{{3840,25},RES_3840_1920P25},
      {{3840,30},RES_3840_1920P30},{{3840,50},RES_3840_1920P50},{{3840,60},RES_3840_1920P60},
      {{1920,20},RES_1920_960P20},{{1920,30},RES_1920_960P30},{{2560,60},RES_2560_1280P60}};
    const auto res=choices.at({std::stoi(argv[2]),std::stoi(argv[3])});
    const bool normal_preview=std::getenv("X5_PROBE_NORMAL_PREVIEW");
    mode_ok=camera->SetVideoSubMode(normal_preview?SubVideoMode::VIDEO_NORMAL:SubVideoMode::VIDEO_LIVEVIEW);
    if(!mode_ok)throw std::runtime_error("SetVideoSubMode rejected");
    RecordParams p{};p.resolution=res;
    params_ok=camera->SetVideoCaptureParams(p,normal_preview?FUNCTION_MODE_NORMAL_VIDEO:FUNCTION_MODE_LIVE_STREAM);
    if(!params_ok)throw std::runtime_error("SetVideoCaptureParams rejected");
    auto settings=clone(original);
    settings->SetExposureMode(static_cast<PhotographyOptions_ExposureMode>(std::stoi(argv[4])));
    settings->SetShutterSpeed(1.0/std::stoi(argv[5]));settings->SetIso(std::stoi(argv[6]));
    exposure_ok=camera->SetExposureSettings(function,settings);
    if(!exposure_ok)throw std::runtime_error("SetExposureSettings rejected");
    readback=exposure_json(camera->GetExposureSettings(function));
    sink=std::make_shared<Sink>();sink->recorder=std::make_shared<x5::Recorder>(dir,camera->GetVideoEncodeType()==VideoEncodeType::H265);
    std::shared_ptr<StreamDelegate> delegate=sink;camera->SetStreamDelegate(delegate);
    LiveStreamParam live{};live.video_resolution=res;live.lrv_video_resulution=RES_1440_720P30;
    live.enable_audio=false;live.enable_gyro=true;live.using_lrv=false;
    streaming=camera->StartLiveStreaming(live);
    if(!streaming)throw std::runtime_error("StartLiveStreaming rejected");
    if(std::getenv("X5_PROBE_APPLY_AFTER_START")) {
      std::this_thread::sleep_for(std::chrono::milliseconds(500));
      exposure_ok=camera->SetExposureSettings(function,settings);
      if(!exposure_ok)throw std::runtime_error("Post-start exposure rejected");
    }
    auto until=std::chrono::steady_clock::now()+std::chrono::seconds(4);
    while(!quit && std::chrono::steady_clock::now()<until)std::this_thread::sleep_for(std::chrono::milliseconds(50));
    readback_live=exposure_json(camera->GetExposureSettings(function));
    sink->recorder->stop(quit?"interrupted":"user_stop");
  }catch(const std::exception& e){error=e.what();}
  if(sink)sink->recorder->stop(error.empty()?"user_stop":"test_error");
  if(streaming)camera->StopLiveStreaming();
  if(opened && original){
    restore_ok=camera->SetExposureSettings(function,original);
    restored=exposure_json(camera->GetExposureSettings(function));
    camera->SetVideoSubMode(SubVideoMode::VIDEO_LIVEVIEW);
    RecordParams p{};p.resolution=RES_3840_1920P30;camera->SetVideoCaptureParams(p,FUNCTION_MODE_LIVE_STREAM);
  }
  if(opened)camera->Close();
  std::ostringstream out;
  out<<"{\"width\":"<<argv[2]<<",\"requested_fps\":"<<argv[3]<<",\"requested_mode\":"<<argv[4]
     <<",\"shutter_denominator\":"<<argv[5]<<",\"requested_iso\":"<<argv[6]<<",\"function_mode\":"<<argv[7]
     <<",\"card_state\":"<<card<<",\"set_mode_ok\":"<<mode_ok<<",\"set_params_ok\":"<<params_ok
     <<",\"set_exposure_ok\":"<<exposure_ok<<",\"stream_started\":"<<streaming
     <<",\"applied_after_start\":"<<(std::getenv("X5_PROBE_APPLY_AFTER_START")?1:0)
     <<",\"normal_preview\":"<<(std::getenv("X5_PROBE_NORMAL_PREVIEW")?1:0)
     <<",\"original\":"<<original_json<<",\"readback\":"<<readback<<",\"readback_live\":"<<readback_live
     <<",\"restore_ok\":"<<restore_ok<<",\"restored\":"<<restored<<",\"error\":"<<x5::json_string(error)<<"}";
  if(created){std::ofstream file(dir/"probe.json");file<<out.str()<<'\n';}
  std::cout<<out.str()<<std::endl;
  return error.empty()&&restore_ok?0:2;
}
