// Copyright (c) 2026 Yanan Li 913842972@qq.com
// SPDX-License-Identifier: Apache-2.0
//
// RKNN inference worker for hp60c_live_view.py.
// YOLO11 post-processing is derived from Rockchip rknn_model_zoo (Apache-2.0).

#include <algorithm>
#include <chrono>
#include <cerrno>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <unistd.h>

#include "rknn_api.h"
#include "yolo11.h"

namespace {

constexpr char kRequestMagic[8] = {'Y', '1', '1', 'R', 'E', 'Q', '\0', '\0'};
constexpr char kResponseMagic[8] = {'Y', '1', '1', 'R', 'E', 'S', '\0', '\0'};
constexpr uint32_t kMaxDimension = 8192;

#pragma pack(push, 1)
struct RequestHeader {
    char magic[8];
    uint32_t stream_id;
    uint32_t width;
    uint32_t height;
    uint32_t size;
};

struct ResponseHeader {
    char magic[8];
    uint32_t stream_id;
    uint32_t width;
    uint32_t height;
    uint32_t count;
    uint32_t inference_us;
};

struct DetectionRecord {
    int32_t class_id;
    int32_t left;
    int32_t top;
    int32_t right;
    int32_t bottom;
    float confidence;
};
#pragma pack(pop)

static_assert(sizeof(RequestHeader) == 24, "unexpected request header layout");
static_assert(sizeof(ResponseHeader) == 28, "unexpected response header layout");
static_assert(sizeof(DetectionRecord) == 24, "unexpected detection record layout");

bool read_all(int fd, void *buffer, size_t size)
{
    auto *cursor = static_cast<uint8_t *>(buffer);
    while (size > 0) {
        const ssize_t received = read(fd, cursor, size);
        if (received == 0) {
            return false;
        }
        if (received < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        cursor += received;
        size -= static_cast<size_t>(received);
    }
    return true;
}

bool write_all(int fd, const void *buffer, size_t size)
{
    const auto *cursor = static_cast<const uint8_t *>(buffer);
    while (size > 0) {
        const ssize_t written = write(fd, cursor, size);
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

bool load_model(const std::string &path, int expected_class_count,
                rknn_app_context_t &app)
{
    std::ifstream input(path, std::ios::binary | std::ios::ate);
    if (!input) {
        std::cerr << "cannot open RKNN model: " << path << std::endl;
        return false;
    }
    const std::streamsize size = input.tellg();
    if (size <= 0) {
        std::cerr << "invalid RKNN model: " << path << std::endl;
        return false;
    }
    input.seekg(0, std::ios::beg);
    std::vector<uint8_t> model(static_cast<size_t>(size));
    if (!input.read(reinterpret_cast<char *>(model.data()), size)) {
        std::cerr << "failed to read RKNN model: " << path << std::endl;
        return false;
    }

    int ret = rknn_init(&app.rknn_ctx, model.data(), model.size(), 0, nullptr);
    if (ret != RKNN_SUCC) {
        std::cerr << "rknn_init failed: " << ret << std::endl;
        return false;
    }
    ret = rknn_query(app.rknn_ctx, RKNN_QUERY_IN_OUT_NUM, &app.io_num,
                     sizeof(app.io_num));
    if (ret != RKNN_SUCC || app.io_num.n_input != 1 || app.io_num.n_output != 9) {
        std::cerr << "unexpected YOLO11 input/output count: "
                  << app.io_num.n_input << "/" << app.io_num.n_output << std::endl;
        return false;
    }

    app.input_attrs = static_cast<rknn_tensor_attr *>(
        calloc(app.io_num.n_input, sizeof(rknn_tensor_attr)));
    app.output_attrs = static_cast<rknn_tensor_attr *>(
        calloc(app.io_num.n_output, sizeof(rknn_tensor_attr)));
    if (!app.input_attrs || !app.output_attrs) {
        std::cerr << "failed to allocate tensor metadata" << std::endl;
        return false;
    }

    for (uint32_t i = 0; i < app.io_num.n_input; ++i) {
        app.input_attrs[i].index = i;
        ret = rknn_query(app.rknn_ctx, RKNN_QUERY_INPUT_ATTR, &app.input_attrs[i],
                         sizeof(rknn_tensor_attr));
        if (ret != RKNN_SUCC) {
            std::cerr << "query input tensor failed: " << ret << std::endl;
            return false;
        }
    }
    for (uint32_t i = 0; i < app.io_num.n_output; ++i) {
        app.output_attrs[i].index = i;
        ret = rknn_query(app.rknn_ctx, RKNN_QUERY_OUTPUT_ATTR, &app.output_attrs[i],
                         sizeof(rknn_tensor_attr));
        if (ret != RKNN_SUCC) {
            std::cerr << "query output tensor failed: " << ret << std::endl;
            return false;
        }
    }

    const rknn_tensor_attr &input_attr = app.input_attrs[0];
    if (input_attr.fmt == RKNN_TENSOR_NCHW) {
        app.model_channel = input_attr.dims[1];
        app.model_height = input_attr.dims[2];
        app.model_width = input_attr.dims[3];
    } else {
        app.model_height = input_attr.dims[1];
        app.model_width = input_attr.dims[2];
        app.model_channel = input_attr.dims[3];
    }
    app.is_quant = app.output_attrs[0].qnt_type == RKNN_TENSOR_QNT_AFFINE_ASYMMETRIC &&
                   app.output_attrs[0].type == RKNN_TENSOR_INT8;

    const rknn_tensor_attr &score_attr = app.output_attrs[1];
    const rknn_tensor_attr &score_sum_attr = app.output_attrs[2];
    app.class_count = score_sum_attr.n_elems > 0 &&
                              score_attr.n_elems % score_sum_attr.n_elems == 0
                          ? score_attr.n_elems / score_sum_attr.n_elems
                          : 0;

    if (app.model_channel != 3 || app.model_width <= 0 || app.model_height <= 0 ||
        app.class_count <= 0 || app.class_count > OBJ_CLASS_NUM_MAX) {
        std::cerr << "unsupported model input shape" << std::endl;
        return false;
    }
    if (expected_class_count > 0 && app.class_count != expected_class_count) {
        std::cerr << "model has " << app.class_count << " classes but label file has "
                  << expected_class_count << std::endl;
        return false;
    }
    std::cerr << "RKNN YOLO11 ready: " << app.model_width << "x" << app.model_height
              << (app.is_quant ? " INT8" : " FP") << ", " << app.class_count
              << " classes" << std::endl;
    return true;
}

void release_model(rknn_app_context_t &app)
{
    free(app.input_attrs);
    free(app.output_attrs);
    app.input_attrs = nullptr;
    app.output_attrs = nullptr;
    if (app.rknn_ctx != 0) {
        rknn_destroy(app.rknn_ctx);
        app.rknn_ctx = 0;
    }
}

int infer(rknn_app_context_t &app, const RequestHeader &request,
          const std::vector<uint8_t> &bgr_data, float confidence_threshold,
          float nms_threshold, object_detect_result_list &results, uint32_t &elapsed_us)
{
    const auto started = std::chrono::steady_clock::now();
    cv::Mat source(static_cast<int>(request.height), static_cast<int>(request.width),
                   CV_8UC3, const_cast<uint8_t *>(bgr_data.data()));

    const float scale = std::min(
        static_cast<float>(app.model_width) / static_cast<float>(request.width),
        static_cast<float>(app.model_height) / static_cast<float>(request.height));
    const int resized_width = std::max(1, static_cast<int>(request.width * scale + 0.5f));
    const int resized_height = std::max(1, static_cast<int>(request.height * scale + 0.5f));
    const int x_pad = (app.model_width - resized_width) / 2;
    const int y_pad = (app.model_height - resized_height) / 2;

    cv::Mat resized;
    cv::resize(source, resized, cv::Size(resized_width, resized_height), 0, 0,
               cv::INTER_LINEAR);
    cv::Mat model_bgr(app.model_height, app.model_width, CV_8UC3,
                      cv::Scalar(114, 114, 114));
    resized.copyTo(model_bgr(cv::Rect(x_pad, y_pad, resized_width, resized_height)));
    cv::Mat model_rgb;
    cv::cvtColor(model_bgr, model_rgb, cv::COLOR_BGR2RGB);

    rknn_input input{};
    input.index = 0;
    input.type = RKNN_TENSOR_UINT8;
    input.fmt = RKNN_TENSOR_NHWC;
    input.size = model_rgb.total() * model_rgb.elemSize();
    input.buf = model_rgb.data;

    int ret = rknn_inputs_set(app.rknn_ctx, 1, &input);
    if (ret != RKNN_SUCC) {
        std::cerr << "rknn_inputs_set failed: " << ret << std::endl;
        return ret;
    }
    ret = rknn_run(app.rknn_ctx, nullptr);
    if (ret != RKNN_SUCC) {
        std::cerr << "rknn_run failed: " << ret << std::endl;
        return ret;
    }

    std::vector<rknn_output> outputs(app.io_num.n_output);
    for (uint32_t i = 0; i < app.io_num.n_output; ++i) {
        outputs[i].index = i;
        outputs[i].want_float = !app.is_quant;
    }
    ret = rknn_outputs_get(app.rknn_ctx, app.io_num.n_output, outputs.data(), nullptr);
    if (ret != RKNN_SUCC) {
        std::cerr << "rknn_outputs_get failed: " << ret << std::endl;
        return ret;
    }

    letterbox_t letterbox{};
    letterbox.x_pad = x_pad;
    letterbox.y_pad = y_pad;
    letterbox.scale = scale;
    ret = post_process(&app, outputs.data(), &letterbox, confidence_threshold,
                       nms_threshold, &results);
    rknn_outputs_release(app.rknn_ctx, app.io_num.n_output, outputs.data());

    const auto elapsed = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - started);
    elapsed_us = static_cast<uint32_t>(
        std::min<int64_t>(elapsed.count(), static_cast<int64_t>(UINT32_MAX)));
    return ret;
}

}  // namespace

int main(int argc, char **argv)
{
    if (argc < 2 || argc > 5) {
        std::cerr << "usage: yolo11_rknn_worker MODEL [CONFIDENCE] [NMS] "
                     "[CLASS_COUNT]" << std::endl;
        return 2;
    }

    const float confidence_threshold = argc >= 3 ? std::stof(argv[2]) : 0.25f;
    const float nms_threshold = argc >= 4 ? std::stof(argv[3]) : 0.45f;
    const int expected_class_count = argc >= 5 ? std::stoi(argv[4]) : 0;
    if (confidence_threshold <= 0.0f || confidence_threshold >= 1.0f ||
        nms_threshold <= 0.0f || nms_threshold >= 1.0f ||
        expected_class_count < 0 || expected_class_count > OBJ_CLASS_NUM_MAX) {
        std::cerr << "invalid confidence, NMS, or class-count argument" << std::endl;
        return 2;
    }

    rknn_app_context_t app{};
    if (!load_model(argv[1], expected_class_count, app)) {
        release_model(app);
        return 1;
    }

    int exit_code = 0;
    while (true) {
        RequestHeader request{};
        if (!read_all(STDIN_FILENO, &request, sizeof(request))) {
            break;
        }
        const uint64_t expected_size = static_cast<uint64_t>(request.width) *
                                       static_cast<uint64_t>(request.height) * 3;
        if (memcmp(request.magic, kRequestMagic, sizeof(kRequestMagic)) != 0 ||
            request.width == 0 || request.height == 0 ||
            request.width > kMaxDimension || request.height > kMaxDimension ||
            request.size != expected_size) {
            std::cerr << "invalid inference request" << std::endl;
            exit_code = 1;
            break;
        }

        std::vector<uint8_t> image(request.size);
        if (!read_all(STDIN_FILENO, image.data(), image.size())) {
            break;
        }

        object_detect_result_list results{};
        uint32_t inference_us = 0;
        if (infer(app, request, image, confidence_threshold, nms_threshold,
                  results, inference_us) != RKNN_SUCC) {
            exit_code = 1;
            break;
        }

        ResponseHeader response{};
        memcpy(response.magic, kResponseMagic, sizeof(kResponseMagic));
        response.stream_id = request.stream_id;
        response.width = request.width;
        response.height = request.height;
        response.count = static_cast<uint32_t>(results.count);
        response.inference_us = inference_us;
        if (!write_all(STDOUT_FILENO, &response, sizeof(response))) {
            break;
        }
        for (int i = 0; i < results.count; ++i) {
            const object_detect_result &result = results.results[i];
            DetectionRecord record{result.cls_id,
                                   result.box.left,
                                   result.box.top,
                                   result.box.right,
                                   result.box.bottom,
                                   result.prop};
            if (!write_all(STDOUT_FILENO, &record, sizeof(record))) {
                exit_code = 1;
                break;
            }
        }
        if (exit_code != 0) {
            break;
        }
    }

    release_model(app);
    return exit_code;
}
