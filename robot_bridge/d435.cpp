// C ABI for front.py. One handle owns one continuous RealSense pipeline.
// Buffers belong to the caller. No SDK frame escapes read().
#include <librealsense2/rs.hpp>
#include <cstdio>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

namespace {
constexpr int W = 640, H = 480;
thread_local char error[512];

struct Camera {
    rs2::pipeline pipeline;
    rs2::align align{RS2_STREAM_COLOR};
    float scale;

    Camera() {
        rs2::context ctx;
        std::string serial;
        for (const auto& dev : ctx.query_devices()) {
            std::string name = dev.get_info(RS2_CAMERA_INFO_NAME);
            name = name.substr(name.find_last_of(' ') + 1);
            if (name != "D435" && name != "D435I" && name != "D435i") continue;
            if (!serial.empty()) throw std::runtime_error("Multiple D435 cameras");
            serial = dev.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER);
        }
        if (serial.empty()) throw std::runtime_error("No D435 camera");
        rs2::config cfg;
        cfg.enable_device(serial);
        cfg.enable_stream(RS2_STREAM_COLOR, W, H, RS2_FORMAT_BGR8, 30);
        cfg.enable_stream(RS2_STREAM_DEPTH, W, H, RS2_FORMAT_Z16, 30);
        auto profile = pipeline.start(cfg);
        scale = profile.get_device().first<rs2::depth_sensor>().get_depth_scale();
        if (!(scale > 0)) throw std::runtime_error("Invalid depth scale");
    }

    void read(unsigned char* rgb, float* z, double* info) {
        auto frames = align.process(pipeline.wait_for_frames(1500));
        auto color = frames.get_color_frame();
        auto depth = frames.get_depth_frame();
        if (!color || !depth || color.get_width()!=W || color.get_height()!=H ||
            depth.get_width()!=W || depth.get_height()!=H ||
            color.get_bytes_per_pixel()!=3 || depth.get_bytes_per_pixel()!=2)
            throw std::runtime_error("Invalid aligned pair");
        auto k = color.get_profile().as<rs2::video_stream_profile>().get_intrinsics();
        info[0]=color.get_timestamp(); info[1]=depth.get_timestamp();
        info[2]=k.fx; info[3]=k.fy; info[4]=k.ppx; info[5]=k.ppy; info[6]=k.model;
        for (int i=0; i<5; ++i) info[7+i]=k.coeffs[i];
        for (int row=0; row<H; ++row) {
            auto src = static_cast<const unsigned char*>(color.get_data()) + row*color.get_stride_in_bytes();
            std::memcpy(rgb+row*W*3, src, W*3);
            auto raw = static_cast<const unsigned char*>(depth.get_data()) + row*depth.get_stride_in_bytes();
            auto values = reinterpret_cast<const uint16_t*>(raw);
            for (int x=0; x<W; ++x) z[row*W+x] = values[x]*scale;
        }
    }
};

template<class F> int checked(F fn) noexcept {
    try { fn(); return 0; }
    catch (const std::exception& e) { std::snprintf(error,sizeof(error),"%s",e.what()); }
    catch (...) { std::snprintf(error,sizeof(error),"Unknown RealSense error"); }
    return -1;
}
}

extern "C" {
const char* d435_error() { return error; }
int d435_open(void** handle) {
    return checked([&]{ *handle = new Camera(); });
}
int d435_read(void* handle, unsigned char* rgb, float* metres, double* info) {
    return checked([&]{ static_cast<Camera*>(handle)->read(rgb,metres,info); });
}
void d435_close(void* handle) {
    std::unique_ptr<Camera> camera(static_cast<Camera*>(handle));
    if (camera) checked([&]{ camera->pipeline.stop(); });
}
}
