#pragma once
#include <camera/camera.h>
#include <algorithm>
#include <cmath>
#include <iomanip>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

// Allow only configurations verified on X5 v1.10.7 / CameraSDK 2.1.1.1.
struct CaptureControls {
  std::string profile = "live", exposure = "preserve";
  int fps = 30, shutter = 120, iso = 400;
  void validate(const std::string& resolution) const {
    if (fps != 30) throw std::runtime_error("当前 USB 预览仅验证了 30 fps；相机录像帧率不等于 USB 帧率。");
    if (profile == "live") {
      if (resolution != "1920x960" && resolution != "3840x1920") throw std::runtime_error("实时流分辨率无效。");
      if (exposure != "preserve") throw std::runtime_error("4K/1920 实时流未验证手动曝光，请选择可控曝光预览。");
    } else if (profile == "controlled") {
      if (resolution != "2656x1328") throw std::runtime_error("可控曝光预览的输出尺寸为 2656×1328。");
      if (exposure != "auto" && exposure != "manual") throw std::runtime_error("曝光模式无效。");
      const std::vector<int> shutters{60,100,120,200,240,500,1000};
      if (std::find(shutters.begin(),shutters.end(),shutter)==shutters.end()) throw std::runtime_error("快门档位未经验证。");
      const std::vector<int> isos{100,400,800,1600};
      if (std::find(isos.begin(),isos.end(),iso)==isos.end()) throw std::runtime_error("ISO 档位未经验证。");
    } else throw std::runtime_error("采集模式无效。");
  }
  std::string json() const {
    return "{\"profile\":\""+profile+"\",\"fps\":"+std::to_string(fps)+",\"exposure_mode\":\""+exposure+
      "\",\"shutter_denominator\":"+std::to_string(shutter)+",\"iso\":"+std::to_string(iso)+"}";
  }
};

struct ExposureSnapshot {
  ins_camera::PhotographyOptions_ExposureMode mode;
  int iso, ev, limit;
  double shutter;
  static ExposureSnapshot read(const std::shared_ptr<ins_camera::ExposureSettings>& s) {
    if(!s) throw std::runtime_error("读取相机原有曝光设置失败。");
    return {s->ExposureMode(),s->Iso(),s->EVBias(),s->VideoISOTopLimit(),s->ShutterSpeed()};
  }
  std::shared_ptr<ins_camera::ExposureSettings> settings() const {
    auto s=std::make_shared<ins_camera::ExposureSettings>();
    s->SetExposureMode(mode);s->SetIso(iso);s->SetEVBias(ev);s->SetVideoISOTopLimit(limit);s->SetShutterSpeed(shutter);return s;
  }
  std::string json() const {
    std::ostringstream s;s<<std::setprecision(17)<<"{\"mode\":"<<int(mode)<<",\"iso\":"<<iso
      <<",\"shutter_s\":"<<shutter<<",\"ev_bias\":"<<ev<<",\"iso_limit\":"<<limit<<'}';return s.str();
  }
};
