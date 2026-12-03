#include "MvCameraControl.h"
#include <cv_bridge/cv_bridge.h>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_msgs/msg/u_int64_multi_array.hpp>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <vector>
#include <stdio.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>

using namespace std;

struct time_stamp {
  int64_t high;
  int64_t low;
};

enum PixelFormat : unsigned int {
  RGB8 = 0x02180014,
  BayerRG8 = 0x01080009,
  BayerRG12Packed = 0x010C002B,
  BayerGB12Packed = 0x010C002C,
  BayerGB8 = 0x0108000A
};
const auto logger = rclcpp::get_logger("mvs_ros_driver");
std::vector<PixelFormat> PIXEL_FORMAT = { RGB8, BayerRG8, BayerRG12Packed, BayerGB12Packed, BayerGB8 };
float image_scale = 0.0;
int trigger_enable = 1;


bool PrintDeviceInfo(MV_CC_DEVICE_INFO* pstMVDevInfo)
{
  if (NULL == pstMVDevInfo)
  {
    printf("The Pointer of pstMVDevInfo is NULL!\n");
    return false;
  }
  if (pstMVDevInfo->nTLayerType == MV_GIGE_DEVICE)
  {
    int nIp1 = ((pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0xff000000) >> 24);
    int nIp2 = ((pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0x00ff0000) >> 16);
    int nIp3 = ((pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0x0000ff00) >> 8);
    int nIp4 = (pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0x000000ff);

    printf("Device Model Name: %s\n", pstMVDevInfo->SpecialInfo.stGigEInfo.chModelName);
    printf("CurrentIp: %d.%d.%d.%d\n", nIp1, nIp2, nIp3, nIp4);
    printf("SerialNumber: %s\n", pstMVDevInfo->SpecialInfo.stGigEInfo.chSerialNumber);
  }
  else if (pstMVDevInfo->nTLayerType == MV_USB_DEVICE)
  {
    printf("Device Model Name: %s\n", pstMVDevInfo->SpecialInfo.stUsb3VInfo.chModelName);
    printf("SerialNumber: %s\n", pstMVDevInfo->SpecialInfo.stUsb3VInfo.chSerialNumber);
  }
  else
  {
    printf("Not support.\n");
  }
  return true;
}

std::vector<std::string> setParams(void *handle, const cv::FileStorage &params) {
  image_scale = params["image_scale"];
  if (image_scale < 0.1) image_scale = 1;

  const int exposure_mode = params["ExposureAutoMode"];
  const int gain_mode = params["GainAuto"];
  const int gamma_selector = params["GammaSelector"];
  std::vector<std::string> failed;
  auto check = [&](const char *key, int result) {
    if (result != MV_OK) {
      failed.emplace_back(key);
      RCLCPP_WARN(logger, "Setting %s failed: 0x%x", key, result);
    }
  };

  check("ExposureAutoMode", MV_CC_SetExposureAutoMode(handle, exposure_mode));
  if (exposure_mode == 2) {
    const unsigned lower = static_cast<int>(params["AutoExposureTimeLower"]);
    const unsigned upper = static_cast<int>(params["AutoExposureTimeUpper"]);
    MVCC_INTVALUE current_upper{};
    const bool upper_first = MV_CC_GetAutoExposureTimeUpper(handle, &current_upper) == MV_OK &&
      lower > current_upper.nCurValue;
    if (upper_first) check("AutoExposureTimeUpper", MV_CC_SetAutoExposureTimeUpper(handle, upper));
    check("AutoExposureTimeLower", MV_CC_SetAutoExposureTimeLower(handle, lower));
    if (!upper_first) check("AutoExposureTimeUpper", MV_CC_SetAutoExposureTimeUpper(handle, upper));
  }
  if (exposure_mode == 0) check("ExposureTime", MV_CC_SetExposureTime(handle, static_cast<float>(params["ExposureTime"])));

  check("GainAuto", MV_CC_SetEnumValue(handle, "GainAuto", gain_mode));
  if (gain_mode == 0) check("Gain", MV_CC_SetGain(handle, static_cast<float>(params["Gain"])));

  check("GammaSelector", MV_CC_SetGammaSelector(handle, gamma_selector));
  check("Gamma", MV_CC_SetGamma(handle, static_cast<float>(params["Gamma"])));
  return failed;
}

void reportParams(const std::string &path, void *handle, const std::vector<std::string> &failed) {
  if (path.empty()) return;
  const std::string tmp = path + ".tmp";
  try {
    cv::FileStorage output(tmp, cv::FileStorage::WRITE | cv::FileStorage::FORMAT_JSON);
    if (!output.isOpened()) throw std::runtime_error("cannot open settings report");
    output << "failed" << "[";
    for (const auto &key : failed) output << key;
    output << "]";
    output << "values" << "{";
    MVCC_ENUMVALUE mode{};
    if (MV_CC_GetExposureAutoMode(handle, &mode) == MV_OK)
      output << "ExposureAutoMode" << static_cast<int>(mode.nCurValue);
    if (MV_CC_GetGainMode(handle, &mode) == MV_OK)
      output << "GainAuto" << static_cast<int>(mode.nCurValue);
    MVCC_FLOATVALUE exposure{}, gain{}, gamma{};
    const bool have_exposure = MV_CC_GetExposureTime(handle, &exposure) == MV_OK;
    const bool have_gain = MV_CC_GetGain(handle, &gain) == MV_OK;
    const bool have_gamma = MV_CC_GetGamma(handle, &gamma) == MV_OK;
    if (have_exposure) output << "ExposureTime" << exposure.fCurValue;
    if (have_gain) output << "Gain" << gain.fCurValue;
    if (have_gamma) output << "Gamma" << gamma.fCurValue;
    MVCC_INTVALUE bound{};
    if (MV_CC_GetAutoExposureTimeLower(handle, &bound) == MV_OK)
      output << "AutoExposureTimeLower" << static_cast<double>(bound.nCurValue);
    if (MV_CC_GetAutoExposureTimeUpper(handle, &bound) == MV_OK)
      output << "AutoExposureTimeUpper" << static_cast<double>(bound.nCurValue);
    output << "image_scale" << image_scale << "}";
    output << "limits" << "{";
    if (have_exposure) output << "ExposureTime" << "[" << exposure.fMin << exposure.fMax << "]";
    if (have_gain) output << "Gain" << "[" << gain.fMin << gain.fMax << "]";
    if (have_gamma) output << "Gamma" << "[" << gamma.fMin << gamma.fMax << "]";
    output << "}";
    output.release();
    if (std::rename(tmp.c_str(), path.c_str()) != 0) throw std::runtime_error("cannot rename settings report");
  } catch (const std::exception &error) {
    RCLCPP_WARN(logger, "Failed to report Hikrobot settings: %s", error.what());
  }
}

class LidarTimestamp {
public:
  ~LidarTimestamp() {
    if (mapping_) {
      munmap(mapping_, sizeof(time_stamp));
    }
  }

  int64_t read() {
    if (!mapping_) {
      const char *home = std::getenv("HOME");
      if (!home || !*home) {
        return 0;
      }
      const std::string path = std::string(home) + "/timeshare";
      const int fd = open(path.c_str(), O_RDONLY | O_CLOEXEC);
      if (fd < 0) {
        return 0;
      }
      struct stat status {};
      if (fstat(fd, &status) == 0 && status.st_size >= sizeof(time_stamp)) {
        void *mapped = mmap(nullptr, sizeof(time_stamp), PROT_READ, MAP_SHARED, fd, 0);
        if (mapped != MAP_FAILED) {
          mapping_ = static_cast<time_stamp *>(mapped);
        }
      }
      close(fd);
    }
    return mapping_ ? __atomic_load_n(&mapping_->low, __ATOMIC_RELAXED) : 0;
  }

private:
  time_stamp *mapping_{nullptr};
};

struct CameraHandle {
  ~CameraHandle() {
    if (grabbing) {
      MV_CC_StopGrabbing(handle);
    }
    if (opened) {
      MV_CC_CloseDevice(handle);
    }
    if (handle) {
      MV_CC_DestroyHandle(handle);
    }
  }

  void *handle{nullptr};
  bool opened{false};
  bool grabbing{false};
};

int captureImages(void *handle, const rclcpp::Node::SharedPtr &node,
                  const rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr &publisher) {
  MVCC_INTVALUE payload{};
  const int size_result = MV_CC_GetIntValue(handle, "PayloadSize", &payload);
  if (size_result != MV_OK || payload.nCurValue == 0) {
    RCLCPP_ERROR(logger, "Get PayloadSize failed: 0x%x", size_result);
    return 1;
  }

  std::vector<unsigned char> raw(payload.nCurValue);
  std::vector<unsigned char> rgb;
  LidarTimestamp lidar_timestamp;
  rclcpp::Publisher<std_msgs::msg::UInt64MultiArray>::SharedPtr capture_status;
  std_msgs::msg::UInt64MultiArray counters;
  uint32_t last_frame_number = 0;
  bool have_frame_number = false;
  if (node->declare_parameter<bool>("publish_capture_status", false)) {
    capture_status = node->create_publisher<std_msgs::msg::UInt64MultiArray>(
        "left_camera/capture_status", rclcpp::QoS(20));
    // SDK frames received, gaps in SDK frame number, conversion failures, ROS images published.
    counters.data.resize(4);
  }
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);

  while (rclcpp::ok()) {
    executor.spin_some();
    MV_FRAME_OUT_INFO_EX frame{};
    const int frame_result = MV_CC_GetOneFrameTimeout(
        handle, raw.data(), raw.size(), &frame, 1000);
    if (frame_result != MV_OK) {
      continue;
    }

    const auto receive_time = node->now();
    if (capture_status) {
      ++counters.data[0];
      if (have_frame_number) {
        const uint32_t advance = frame.nFrameNum - last_frame_number;
        if (advance > 1) counters.data[1] += advance < 1000000 ? advance - 1 : 1;
      }
      last_frame_number = frame.nFrameNum;
      have_frame_number = true;
    }
    const int64_t sync_timestamp = trigger_enable ? lidar_timestamp.read() : 0;
    rgb.resize(static_cast<size_t>(frame.nWidth) * frame.nHeight * 3);
    MV_CC_PIXEL_CONVERT_PARAM conversion{};
    conversion.nWidth = frame.nWidth;
    conversion.nHeight = frame.nHeight;
    conversion.pSrcData = raw.data();
    conversion.nSrcDataLen = frame.nFrameLen;
    conversion.enSrcPixelType = frame.enPixelType;
    conversion.enDstPixelType = PixelType_Gvsp_RGB8_Packed;
    conversion.pDstBuffer = rgb.data();
    conversion.nDstBufferSize = rgb.size();
    const int conversion_result = MV_CC_ConvertPixelType(handle, &conversion);
    if (conversion_result != MV_OK) {
      RCLCPP_WARN(logger, "Pixel conversion failed: 0x%x", conversion_result);
      if (capture_status) {
        ++counters.data[2];
        capture_status->publish(counters);
      }
      continue;
    }

    cv::Mat image(frame.nHeight, frame.nWidth, CV_8UC3, rgb.data());
    if (image_scale != 1.0) {
      cv::resize(image, image, cv::Size(), image_scale, image_scale, cv::INTER_LINEAR);
    }
    std_msgs::msg::Header header;
    header.stamp = sync_timestamp > 0 ? rclcpp::Time(sync_timestamp) : receive_time;
    publisher->publish(*cv_bridge::CvImage(header, "rgb8", image).toImageMsg());
    if (capture_status) {
      ++counters.data[3];
      capture_status->publish(counters);
    }
  }
  return 0;
}

int runCamera(const rclcpp::Node::SharedPtr &node) {
  const std::string params_file = node->declare_parameter<std::string>("config_file", "");
  cv::FileStorage params(params_file, cv::FileStorage::READ);
  if (!params.isOpened()) {
    RCLCPP_ERROR(logger, "Failed to open settings file: %s", params_file.c_str());
    return 1;
  }
  trigger_enable = params["TriggerEnable"];
  const std::string expect_serial_number = params["SerialNumber"];
  const std::string topic = params["TopicName"];
  const int pixel_format = params["PixelFormat"];
  if (pixel_format < 0 || static_cast<size_t>(pixel_format) >= PIXEL_FORMAT.size()) {
    RCLCPP_ERROR(logger, "Unsupported PixelFormat index: %d", pixel_format);
    return 1;
  }
  const auto publisher = node->create_publisher<sensor_msgs::msg::Image>(
      topic, rclcpp::SensorDataQoS().reliable());

  int nRet = MV_OK;
  MV_CC_DEVICE_INFO_LIST stDeviceList;
  memset(&stDeviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));

  nRet = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &stDeviceList);
  if (MV_OK != nRet) {
    printf("MV_CC_EnumDevices fail! nRet [%x]\n", nRet);
    return -1;
  }

  if (stDeviceList.nDeviceNum > 0)
  {
    for (int i = 0; i < stDeviceList.nDeviceNum; i++)
    {
      printf("[device %d]:\n", i);
      MV_CC_DEVICE_INFO* pDeviceInfo = stDeviceList.pDeviceInfo[i];
      if (pDeviceInfo == NULL)
      {
        printf("Device info is NULL for device %d\n", i);
        return -1;
      } 
      PrintDeviceInfo(pDeviceInfo);            
    }  
  } 
  else
  {
    printf("Find No Devices!\n");
    return -1;
  }

  bool find_expect_camera = false;
  unsigned int nIndex = 0;

  if (stDeviceList.nDeviceNum > 1) 
  {
    if (expect_serial_number.empty()) 
    {
      RCLCPP_ERROR(logger, "Expected serial number is empty!");
      return -1;
    }
    for (int i = 0; i < stDeviceList.nDeviceNum; i++) 
    {
      if (stDeviceList.pDeviceInfo[i] == NULL) 
      {
        printf("Device info is NULL for device %d\n", i);
        continue;
      }
      
      std::string serial_number;
      if (stDeviceList.pDeviceInfo[i]->nTLayerType == MV_USB_DEVICE)
      {
        serial_number = 
            std::string((char *)stDeviceList.pDeviceInfo[i]->SpecialInfo.stUsb3VInfo.chSerialNumber);
      }
      else if (stDeviceList.pDeviceInfo[i]->nTLayerType == MV_GIGE_DEVICE)
      {
        serial_number = 
            std::string((char *)stDeviceList.pDeviceInfo[i]->SpecialInfo.stGigEInfo.chSerialNumber);
      }
      else
      {
        printf("Unknown device type!\n");
        continue;
      }
      if (serial_number.empty()) 
      {
        printf("Serial number is empty for device %d\n", i);
        continue;
      }
      if (expect_serial_number == serial_number) 
      {
        find_expect_camera = true;
        nIndex = i;
        break;
      }
    }
    if (!find_expect_camera) 
    {
      std::string msg =
          "Can not find the camera with serial number " + expect_serial_number;
      RCLCPP_ERROR_STREAM(logger, msg.c_str());
      return -1;
    }
  }
  else
  {
    nIndex = 0;
  }
  
  // select device and create handle
  CameraHandle camera;
  nRet = MV_CC_CreateHandle(&camera.handle, stDeviceList.pDeviceInfo[nIndex]);
  void *handle = camera.handle;
  if (MV_OK != nRet)
  {
    printf("MV_CC_CreateHandle fail! nRet [%x]\n", nRet);
    return -1;
  }

  // open device
  nRet = MV_CC_OpenDevice(handle);
  if (MV_OK != nRet)
  {
    printf("MV_CC_OpenDevice fail! nRet [%x]\n", nRet);
    return -1;
  }

  camera.opened = true;

  nRet = MV_CC_SetBoolValue(handle, "AcquisitionFrameRateEnable", false);
  if (MV_OK != nRet) {
    printf("set AcquisitionFrameRateEnable fail! nRet [%x]\n", nRet);
    return -1;
  }

  nRet = MV_CC_SetEnumValue(handle, "PixelFormat", PIXEL_FORMAT[pixel_format]); // BayerRG8 0x01080009 RGB8 0x02180014 BayerRG12Packed 0x010C002B
  if (nRet != MV_OK) {
    printf("Pixel setting can't work.");
    return -1;
  }

  const auto settings_path = node->declare_parameter<std::string>("settings_status_file", "");
  const auto settings_failures = setParams(handle, params);

  // set trigger mode as on
  nRet = MV_CC_SetEnumValue(handle, "TriggerMode", trigger_enable);
  if (MV_OK != nRet) {
    printf("MV_CC_SetTriggerMode fail! nRet [%x]\n", nRet);
    return -1;
  }

  if (trigger_enable) {
    nRet = MV_CC_SetEnumValue(handle, "TriggerSource", MV_TRIGGER_SOURCE_LINE0);
    if (nRet != MV_OK) {
      RCLCPP_ERROR(logger, "Setting trigger source failed: 0x%x", nRet);
      return 1;
    }
  }

  RCLCPP_INFO(logger, "Finish all params set! Start grabbing...");
  nRet = MV_CC_StartGrabbing(handle);
  if (MV_OK != nRet) {
    printf("Start Grabbing fail.\n");
    return -1;
  }

  camera.grabbing = true;
  reportParams(settings_path, handle, settings_failures);
  return captureImages(handle, node, publisher);
}

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  const int result = runCamera(std::make_shared<rclcpp::Node>("mvs_trigger"));
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}
