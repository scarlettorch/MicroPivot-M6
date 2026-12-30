// Copyright (c) 2026 Yanan Li 913842972@qq.com
// SPDX-License-Identifier: Apache-2.0
//
#include <atomic>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <mutex>
#include <string>
#include <unistd.h>

#include "as_camera_sdk_api.h"  // Vendor SDK API.

namespace {

std::atomic<bool> running{true};
int output_fd = -1;
AS_CAM_PTR camera = nullptr;
std::string config_file;
std::atomic<int> startup_result{-1};
std::mutex output_mutex;

int check(int result, const char *operation);

#pragma pack(push, 1)
struct FrameHeader {
    char magic[8];
    uint32_t type;
    uint32_t width;
    uint32_t height;
    uint32_t size;
};
#pragma pack(pop)

constexpr uint32_t kCalibrationPacketType = 3;

static_assert(sizeof(AS_CAM_Parameter_s) == 30 * sizeof(float),
              "unexpected camera calibration layout");

bool write_all(const void *data, size_t size)
{
    const auto *cursor = static_cast<const uint8_t *>(data);
    while (size > 0) {
        ssize_t written = write(output_fd, cursor, size);
        if (written < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        cursor += written;
        size -= static_cast<size_t>(written);
    }
    return true;
}

void send_frame(uint32_t type, const AS_Frame_s &frame)
{
    if (!frame.data || frame.size == 0 || frame.width == 0 || frame.height == 0) {
        return;
    }
    FrameHeader header{{'H', 'P', '6', '0', 'F', 'R', 'M', '\0'}, type,
                       frame.width, frame.height, frame.size};
    if (!write_all(&header, sizeof(header)) || !write_all(frame.data, frame.size)) {
        running = false;
    }
}

void send_calibration(const AS_CAM_Parameter_s &parameters)
{
    std::lock_guard<std::mutex> guard(output_mutex);
    FrameHeader header{{'H', 'P', '6', '0', 'F', 'R', 'M', '\0'},
                       kCalibrationPacketType, 0, 0,
                       static_cast<uint32_t>(sizeof(parameters))};
    if (!write_all(&header, sizeof(header)) ||
        !write_all(&parameters, sizeof(parameters))) {
        running = false;
    }
}

bool rgb_calibration_ready(const AS_CAM_Parameter_s &p)
{
    for (float value : {p.fxrgb, p.fyrgb, p.cxrgb, p.cyrgb,
                        p.K1rgb, p.K2rgb, p.K3rgb, p.P1rgb, p.P2rgb}) {
        if (!std::isfinite(value)) return false;
    }
    return p.fxrgb > 1.0f && p.fyrgb > 1.0f;
}

bool fusion_calibration_ready(const AS_CAM_Parameter_s &p)
{
    float values[30];
    std::memcpy(values, &p, sizeof(values));
    for (float value : values) {
        if (!std::isfinite(value)) return false;
    }
    if (!rgb_calibration_ready(p) || p.fxir <= 1.0f || p.fyir <= 1.0f) return false;
    const float r[3][3] = {{p.R00,p.R01,p.R02}, {p.R10,p.R11,p.R12}, {p.R20,p.R21,p.R22}};
    float error = 0.0f;
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            float dot = 0.0f;
            for (int k = 0; k < 3; ++k) dot += r[i][k]*r[j][k];
            float residual = dot - (i == j ? 1.0f : 0.0f);
            error += residual*residual;
        }
    }
    float det = r[0][0]*(r[1][1]*r[2][2]-r[1][2]*r[2][1])
              - r[0][1]*(r[1][0]*r[2][2]-r[1][2]*r[2][0])
              + r[0][2]*(r[1][0]*r[2][1]-r[1][1]*r[2][0]);
    return std::abs(det) >= 0.5f && error <= 0.25f*0.25f;
}

void on_frame(AS_CAM_PTR, const AS_SDK_Data_s *data, void *)
{
    std::lock_guard<std::mutex> guard(output_mutex);
    static bool logged = false;
    if (!logged && data->rgbImg.size > 0 && data->depthImg.size > 0) {
        std::cerr << "RGB frame: " << data->rgbImg.width << "x" << data->rgbImg.height
                  << ", " << data->rgbImg.size << " bytes; depth frame: "
                  << data->depthImg.width << "x" << data->depthImg.height << ", "
                  << data->depthImg.size << " bytes" << std::endl;
        logged = true;
    }
    // Empty markers preserve the existing 24-byte packet format. Missing images
    // cannot accidentally pair with an image left over from another callback.
    for (uint32_t type : {4u, 1u, 2u, 5u}) {
        if (type == 1 || type == 2) {
            send_frame(type, type == 1 ? data->rgbImg : data->depthImg);
        } else {
            FrameHeader header{{'H', 'P', '6', '0', 'F', 'R', 'M', '\0'},
                               type, 0, 0, 0};
            if (!write_all(&header, sizeof(header))) {
                running = false;
            }
        }
    }
}

void on_attached(AS_CAM_ATTR_S *attributes, void *)
{
    if (camera != nullptr) {
        return;
    }

    AS_CAM_PTR new_camera = nullptr;
    int result = AS_SDK_CreateCamHandle(new_camera, attributes);
    if (check(result, "AS_SDK_CreateCamHandle") != 0) {
        startup_result = result;
        return;
    }

    AS_SDK_CAM_MODEL_E model = AS_SDK_CAM_MODEL_UNKNOWN;
    result = AS_SDK_GetCameraModel(new_camera, model);
    if (check(result, "AS_SDK_GetCameraModel") != 0) {
        AS_SDK_DestoryCamHandle(new_camera);
        startup_result = result;
        return;
    }
    std::cerr << "camera model: " << static_cast<int>(model) << std::endl;

    result = AS_SDK_OpenCamera(new_camera, config_file.c_str());
    if (check(result, "AS_SDK_OpenCamera") != 0) {
        AS_SDK_DestoryCamHandle(new_camera);
        startup_result = result;
        return;
    }

    // HP60C initializes its factory parameters from stream metadata. Querying
    // immediately after OpenCamera returns -1 even for a healthy camera.
    std::cerr << "camera calibration pending stream metadata" << std::endl;

    AS_STREAM_Param_s depth{640, 480, 25};
    AS_STREAM_Param_s rgb{640, 480, 25};
    check(AS_SDK_SetStreamParam(new_camera, AS_MEDIA_TYPE_DEPTH, &depth),
          "set depth stream");
    check(AS_SDK_SetStreamParam(new_camera, AS_MEDIA_TYPE_RGB, &rgb),
          "set RGB stream");

    AS_CAM_Stream_Cb_s callback{on_frame, nullptr};
    result = AS_SDK_RegisterStreamCallback(new_camera, &callback);
    if (check(result, "register callback") == 0) {
        result = AS_SDK_StartStream(new_camera);
        check(result, "AS_SDK_StartStream");
    }
    if (result != 0) {
        AS_SDK_CloseCamera(new_camera);
        AS_SDK_DestoryCamHandle(new_camera);
        startup_result = result;
        return;
    }

    camera = new_camera;
    startup_result = 0;
}

void on_detached(AS_CAM_ATTR_S *, void *)
{
    running = false;
}

void stop_handler(int)
{
    running = false;
}

int check(int result, const char *operation)
{
    if (result != 0) {
        std::cerr << operation << " failed: " << result << std::endl;
    }
    return result;
}

}  // namespace

int main(int argc, char **argv)
{
    if (argc != 3) {
        std::cerr << "usage: hp60c_sdk_bridge CONFIG_FILE OUTPUT_FD" << std::endl;
        return 2;
    }
    output_fd = std::stoi(argv[2]);
    config_file = argv[1];
    signal(SIGINT, stop_handler);
    signal(SIGTERM, stop_handler);

    if (check(AS_SDK_Init(), "AS_SDK_Init") != 0) {
        return 1;
    }

    AS_LISTENER_CALLBACK_S listener{on_attached, on_detached, nullptr};
    if (check(AS_SDK_StartListener(listener, AS_LISTENNER_TYPE_USB, true),
              "AS_SDK_StartListener") != 0) {
        AS_SDK_Deinit();
        return 1;
    }

    for (int attempts = 0; attempts < 100 && startup_result == -1; ++attempts) {
        usleep(100000);
    }
    if (startup_result != 0) {
        std::cerr << "camera startup failed or timed out" << std::endl;
        AS_SDK_StopListener();
        AS_SDK_Deinit();
        return 1;
    }

    bool rgb_calibration_sent = false;
    bool full_calibration_sent = false;
    int calibration_attempts = 0;
    while (running) {
        if (!full_calibration_sent && calibration_attempts < 300) {
            ++calibration_attempts;
            AS_CAM_Parameter_s parameters{};
            if (AS_SDK_GetCamParameter(camera, &parameters) == 0 &&
                rgb_calibration_ready(parameters)) {
                const bool full_ready = fusion_calibration_ready(parameters);
                if (!rgb_calibration_sent || full_ready) {
                    send_calibration(parameters);
                    rgb_calibration_sent = true;
                    full_calibration_sent = full_ready;
                    std::cerr << "RGB intrinsics ready: fx=" << parameters.fxrgb
                              << " fy=" << parameters.fyrgb
                              << "; depth/RGB calibration "
                              << (full_ready ? "ready" : "pending; RGB-only distance available")
                              << std::endl;
                }
            }
            if (!full_calibration_sent && calibration_attempts == 300) {
                std::cerr << (rgb_calibration_sent
                    ? "depth calibration unavailable after 30s; RGB-only distance remains available"
                    : "RGB calibration unavailable after 30s; detection continues without metric distance")
                          << std::endl;
            }
        }
        usleep(100000);
    }

    AS_SDK_StopListener();
    if (camera != nullptr) {
        AS_SDK_StopStream(camera);
        AS_SDK_CloseCamera(camera);
        AS_SDK_DestoryCamHandle(camera);
    }
    AS_SDK_Deinit();
    return 0;
}
