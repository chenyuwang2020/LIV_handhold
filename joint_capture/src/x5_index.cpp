// Decode saved callback packets with synthetic packet IDs as PTS. This preserves
// the exact source timestamp association, including zero/duplicate SDK times.
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
extern "C" {
#include <libavcodec/avcodec.h>
#include <libswscale/swscale.h>
}
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <map>
#include <sstream>
#include <vector>
#include <stdexcept>
namespace fs = std::filesystem;
static std::vector<std::string> split(const std::string& line) {
  std::istringstream in(line); std::string item; std::vector<std::string> out;
  while (std::getline(in,item,',')) out.push_back(item);
  return out;
}
struct Source { int64_t timestamp, host, mono; uint64_t offset, bytes; };
int main(int argc, char** argv) {
  AVCodecContext* context = nullptr; AVFrame* frame = nullptr; AVPacket* packet = nullptr; SwsContext* scaler = nullptr;
  int result = 0;
  try {
    if (argc < 2) throw std::runtime_error("Usage: x5_index SESSION_DIRECTORY [--images NEW_DIRECTORY] [--limit N]");
    const fs::path directory = argv[1]; fs::path images; uint64_t limit = 0;
    for (int i=2;i<argc;++i) {
      const std::string arg = argv[i];
      if (arg == "--images" && i+1<argc) images = argv[++i];
      else if (arg == "--limit" && i+1<argc) limit = std::stoull(argv[++i]);
      else throw std::runtime_error("Unknown argument: "+arg);
    }
    // Do not inspect a live file: the server calls this only after the writer closes it.
    std::ifstream metadata(directory/"video_packets.csv"); std::string line;
    if (!std::getline(metadata,line) || line != "packet_index,stream_index,sdk_timestamp_raw,host_unix_ns,host_monotonic_ns,byte_offset,bytes,stream_type")
      throw std::runtime_error("Unsupported or missing video_packets.csv header");
    std::vector<Source> sources; uint64_t expected_offset = 0;
    while (std::getline(metadata,line)) {
      const auto v = split(line);
      if (v.size()!=8 || std::stoull(v[0])!=sources.size() || v[1]!="0") throw std::runtime_error("Invalid packet index");
      Source source{std::stoll(v[2]),std::stoll(v[3]),std::stoll(v[4]),std::stoull(v[5]),std::stoull(v[6])};
      if (source.offset != expected_offset || !source.bytes || source.bytes>64*1024*1024) throw std::runtime_error("Invalid packet byte range");
      expected_offset += source.bytes; sources.push_back(source);
    }
    const bool hevc = fs::exists(directory/"stream_0.h265");
    const auto stream_path = directory/(hevc?"stream_0.h265":"stream_0.h264");
    if (sources.empty() || fs::file_size(stream_path)!=expected_offset) throw std::runtime_error("Video size and packet index disagree");
    std::ifstream video(stream_path,std::ios::binary);
    std::map<int64_t,std::string> exposures;
    std::ifstream exposure(directory/"exposure.csv"); std::getline(exposure,line);
    while (std::getline(exposure,line)) { const auto v=split(line); if(v.size()==5) { const double t=std::stod(v[1]); if(t>0 && t==int64_t(t)) exposures[int64_t(t)]=v[4]; } }
    // Normal-video preview may send a cached frame from the preceding session.
    // Preserve it for decoding, but exclude timestamps older than this IMU window.
    int64_t first_imu_timestamp=0;
    std::ifstream imu(directory/"imu.csv"); std::getline(imu,line);
    while(std::getline(imu,line)) {
      const auto v=split(line);
      if(v.size()==10 && std::stoll(v[1])>0) { first_imu_timestamp=std::stoll(v[1]);break; }
    }
    const auto output = images.empty()?directory:images;
    if (!images.empty() && !fs::create_directory(images)) throw std::runtime_error("Image output directory already exists; choose a new one");
    std::ofstream index(output/"frames.csv.tmp"); index.exceptions(std::ios::failbit|std::ios::badbit);
    index << "frame_index,packet_index,sdk_timestamp_raw,timestamp_valid,host_unix_ns,host_monotonic_ns,width,height,key_frame,exposure_time_raw,image_file,timestamp_issue\n";
    av_log_set_level(AV_LOG_ERROR);
    const auto* codec=avcodec_find_decoder(hevc?AV_CODEC_ID_HEVC:AV_CODEC_ID_H264);
    if(!codec) throw std::runtime_error("Decoder unavailable");
    context=avcodec_alloc_context3(codec); if(!context) throw std::runtime_error("Decoder allocation failed");
    context->thread_count=2; context->thread_type=FF_THREAD_SLICE;
    if(avcodec_open2(context,codec,nullptr)<0) throw std::runtime_error("Decoder open failed");
    frame=av_frame_alloc(); packet=av_packet_alloc();
    if(!frame||!packet) throw std::runtime_error("Frame allocation failed");
    uint64_t count=0, invalid=0, stale=0, errors=0, exposure_matches=0, image_count=0; int width=0,height=0;
    auto drain=[&] {
      int rc;
      while((rc=avcodec_receive_frame(context,frame))>=0) {
        if(frame->pts<0 || uint64_t(frame->pts)>=sources.size()) throw std::runtime_error("Decoder lost source packet association");
        const auto& source=sources.at(frame->pts); width=frame->width; height=frame->height;
        if(frame->decode_error_flags) ++errors;
        const bool cached=source.timestamp>0 && first_imu_timestamp>0 && source.timestamp<first_imu_timestamp-100;
        const bool valid=source.timestamp>0 && !cached;
        if(!valid) ++invalid;
        if(cached) ++stale;
        const auto match=exposures.find(source.timestamp); if(match!=exposures.end()) ++exposure_matches;
        std::string filename;
        if(!images.empty() && (!limit || count<limit)) {
          std::ostringstream name; name << std::setw(8) << std::setfill('0') << count << ".png"; filename=name.str();
          scaler=sws_getCachedContext(scaler,width,height,static_cast<AVPixelFormat>(frame->format),width,height,AV_PIX_FMT_BGR24,SWS_BILINEAR,nullptr,nullptr,nullptr);
          if(!scaler) throw std::runtime_error("Cannot convert frame");
          cv::Mat bgr(height,width,CV_8UC3); uint8_t* planes[]={bgr.data,nullptr,nullptr,nullptr}; int strides[]={int(bgr.step),0,0,0};
          sws_scale(scaler,frame->data,frame->linesize,0,height,planes,strides);
          if(!cv::imwrite((output/filename).string(),bgr,{cv::IMWRITE_PNG_COMPRESSION,1})) throw std::runtime_error("Cannot save PNG");
          ++image_count;
        }
        index << count++ << ',' << frame->pts << ',' << source.timestamp << ',' << (valid?1:0) << ','
              << source.host << ',' << source.mono << ',' << width << ',' << height << ',' << frame->key_frame << ','
              << (match==exposures.end()?"":match->second) << ',' << filename << ','
              << (source.timestamp<=0?"zero_or_negative":cached?"before_imu_window":"") << '\n';
        av_frame_unref(frame);
      }
      if(rc!=AVERROR(EAGAIN) && rc!=AVERROR_EOF) ++errors;
    };
    for(size_t i=0;i<sources.size();++i) {
      av_packet_unref(packet);
      if(av_new_packet(packet,int(sources[i].bytes))<0) throw std::runtime_error("Packet allocation failed");
      video.read(reinterpret_cast<char*>(packet->data),sources[i].bytes);
      if(!video) throw std::runtime_error("Truncated video packet");
      packet->pts=i; packet->dts=AV_NOPTS_VALUE;
      int rc=avcodec_send_packet(context,packet);
      if(rc==AVERROR(EAGAIN)){drain();rc=avcodec_send_packet(context,packet);}
      if(rc<0) ++errors; else drain();
    }
    const int rc=avcodec_send_packet(context,nullptr); if(rc<0 && rc!=AVERROR_EOF) ++errors; drain();
    index.close();
    if(errors || !count) throw std::runtime_error("Decode validation failed: "+std::to_string(errors)+" errors; "+std::to_string(count)+" frames");
    fs::rename(output/"frames.csv.tmp",output/"frames.csv");
    std::cout << "{\"frames\":" << count << ",\"video_packets\":" << sources.size()
              << ",\"invalid_frame_timestamps\":" << invalid << ",\"exposure_matches\":" << exposure_matches
              << ",\"cached_start_frames\":" << stale
              << ",\"width\":" << width << ",\"height\":" << height << ",\"decode_errors\":0,\"png_images\":" << image_count << "}\n";
  } catch(const std::exception& error) { std::cerr << error.what() << '\n'; result=1; }
  sws_freeContext(scaler); av_packet_free(&packet); av_frame_free(&frame); avcodec_free_context(&context);
  return result;
}
