/*
 * yolo_capi.cpp — yolo_core 的纯 C 接口实现（HALCON-free）
 *
 * 三个函数与 HALCON 扩展包 `Halcon_YouloBe` 的三个算子一一对应：
 *   yolo_openvino_load_model ↔ OpenvinoLoadModel(::DictHandle:Handle)
 *   yolo_seg_detect          ↔ yolo_seg_detect(::Handle,DictHandle:)
 *   yolo_openvino_infer      —— 通用推理：扩展包侧已无对应算子（纯 C/C++ 工程用）
 *
 * 字典直接复用 Halcon_SoftwarePackage 的 hdict_core（DictPtr），本文件只做
 * "字典键 ⇄ 推理参数"的搬运 + 结果回写；推理算法本体一律留在 yolo::Model。
 *
 * 中文键名统一用 yolo_capi.h 里的 UTF-8 转义宏，避免源码编码差异导致键名不匹配。
 */
#include "yolo/yolo_capi.h"
#include "yolo/yolo.hpp"
#include "hdict_core.h"
#include "json.hpp"

#include <windows.h>   // __try/__except（delay-load 的 SEH）+ GetExceptionCode
#include <cstdio>
#include <memory>
#include <string>
#include <utility>
#include <vector>

using MLIQMetrics::hdict::DictPtr;

namespace {

thread_local std::string g_last_error;   // 最近一次失败原因（每线程一份）

/* 记错误文本 + 返回错误码（所有失败路径都走这里，供 yolo_last_error 取用）*/
int Fail(int code, const std::string& msg)
{
    g_last_error = msg;
    return code;
}

inline DictPtr& AsDict(YoloDict dict)
{
    return *static_cast<DictPtr*>(dict);
}

/*---------------------------------------------------------------------------
 * 字典读取小工具
 *   缺键 / 类型不符 → 返回 false（调用方保留默认值）
 *   语义与 HALCON 侧 `try { GetDictTuple(...) } catch (...) {}` 一致
 *-------------------------------------------------------------------------*/

bool GetInt(const DictPtr& dict, const char* key, int& out)
{
    try {
        if (!MLIQMetrics::hdict::key_exists(dict, key)) return false;
        const nlohmann::json v = MLIQMetrics::hdict::get_dict_tuple(dict, key);
        if (!v.is_number()) return false;
        out = v.get<int>();
        return true;
    } catch (...) {
        return false;
    }
}

bool GetFloat(const DictPtr& dict, const char* key, float& out)
{
    try {
        if (!MLIQMetrics::hdict::key_exists(dict, key)) return false;
        const nlohmann::json v = MLIQMetrics::hdict::get_dict_tuple(dict, key);
        if (!v.is_number()) return false;
        out = v.get<float>();
        return true;
    } catch (...) {
        return false;
    }
}

bool GetString(const DictPtr& dict, const char* key, std::string& out)
{
    try {
        if (!MLIQMetrics::hdict::key_exists(dict, key)) return false;
        const nlohmann::json v = MLIQMetrics::hdict::get_dict_tuple(dict, key);
        if (!v.is_string()) return false;
        out = v.get<std::string>();
        return true;
    } catch (...) {
        return false;
    }
}

/* 取图像对象（shared_ptr<cv::Mat>，零拷贝拿到句柄） */
bool GetImage(const DictPtr& dict, const char* key, std::shared_ptr<cv::Mat>& out)
{
    try {
        out = MLIQMetrics::hdict::get_dict_object_as<std::shared_ptr<cv::Mat>>(dict, key);
        return out && !out->empty();
    } catch (...) {
        return false;
    }
}

/*---------------------------------------------------------------------------
 * 结果回写（键名 / 语义与 HALCON 算子完全相同）
 *   NumDetections    恒写
 *   ClassIDs / Confidences / ClassLabelImage / BoundingBoxes  仅 n > 0 时写
 *-------------------------------------------------------------------------*/
void WriteResults(const DictPtr& dict, const std::vector<yolo::Detection>& results,
                  int orig_w, int orig_h)
{
    MLIQMetrics::hdict::set_dict_tuple(dict, YOLO_DICT_NUM_DETECTIONS,
                                       static_cast<int>(results.size()));
    if (results.empty()) return;

    nlohmann::json class_ids = nlohmann::json::array();
    nlohmann::json confs     = nlohmann::json::array();

    // 标签图：与原图等大，0 = 背景，像素值 = 类别ID + 1（与 HALCON 侧一致）
    auto label = std::make_shared<cv::Mat>(orig_h, orig_w, CV_16UC1, cv::Scalar(0));
    auto boxes = std::make_shared<std::vector<cv::Rect>>();
    boxes->reserve(results.size());

    for (const auto& r : results) {
        class_ids.push_back(r.class_id);
        confs.push_back(static_cast<double>(r.conf));
        boxes->push_back(r.box);

        if (r.mask.empty()) continue;
        if (r.box.x < 0 || r.box.y < 0 ||
            r.box.x + r.box.width > orig_w || r.box.y + r.box.height > orig_h) {
            continue;  // 越界保护（detect 内已 clamp，正常不会走到这里）
        }
        if (r.mask.rows != r.box.height || r.mask.cols != r.box.width) continue;

        cv::Mat dst_roi = (*label)(r.box);
        cv::Mat fill_mat(r.box.height, r.box.width, CV_16UC1,
                         cv::Scalar(static_cast<ushort>(r.class_id + 1)));
        fill_mat.copyTo(dst_roi, r.mask);
    }

    MLIQMetrics::hdict::set_dict_tuple(dict, YOLO_DICT_CLASS_IDS, std::move(class_ids));
    MLIQMetrics::hdict::set_dict_tuple(dict, YOLO_DICT_CONFIDENCES, std::move(confs));
    MLIQMetrics::hdict::set_dict_object_shared(dict, YOLO_DICT_CLASS_LABEL, label);
    MLIQMetrics::hdict::set_dict_object_shared(dict, YOLO_DICT_BOUNDING_BOXES, boxes);
}

}  // namespace

/*===========================================================================
 * OpenVINO 运行时自检
 *   openvino.dll 是 linker /DELAYLOAD 的：进程加载扩展包时完全不碰它，
 *   第一次调用 OpenVINO API 才真正 LoadLibrary。失败时 delayimp 抛的是
 *   **SEH 异常**（码 0xC06D0000 | Win32 码：126 缺 DLL / 127 缺导出符号），
 *   catch(...) 捕不到 ⇒ 必须 __try/__except 接住，否则会把 HDevelop 打挂。
 *   这里主动调一次只读的 ov::get_openvino_version()：能加载 + 能解析符号才算可用。
 *   注意 __try 所在函数不能有需要析构的局部对象（MSVC C2712），故只传裸指针。
 *=========================================================================*/
namespace {

int FilterDelayLoad(unsigned code, PEXCEPTION_POINTERS, int *delay_err) noexcept
{
    if ((code & 0xFFFF0000u) != 0xC06D0000u) return EXCEPTION_CONTINUE_SEARCH;
    if (delay_err != nullptr) *delay_err = (int)(code & 0xFFFFu);
    return EXCEPTION_EXECUTE_HANDLER;
}

int ProbeOpenVino(const char **build_number, int *delay_err) noexcept
{
    int ok = 0;
    __try
    {
        const ov::Version v = ov::get_openvino_version();
        if (build_number != nullptr) *build_number = v.buildNumber;
        ok = 1;
    }
    __except (FilterDelayLoad(GetExceptionCode(), GetExceptionInformation(), delay_err))
    {
        ok = 0;
    }
    return ok;
}

}  // namespace

int yolo_openvino_check_runtime(char *version, int version_len)
{
    int delay_err = 0;
    const char *ver = nullptr;
    if (!ProbeOpenVino(&ver, &delay_err)) {
        if (delay_err == 126)
            return Fail(YOLO_ERR_LOAD_MODEL,
                        "找不到 OpenVINO 运行时 openvino.dll——请把 OpenVINO 的 DLL 目录"
                        "（本包为 <包目录>\\bin\\openvino）加进 PATH");
        if (delay_err == 127)
            return Fail(YOLO_ERR_LOAD_MODEL,
                        "已加载的 openvino.dll 与本包编译时的版本不匹配（缺少导出符号）"
                        "——请换成与本包一致的 OpenVINO 运行时");
        return Fail(YOLO_ERR_LOAD_MODEL, "OpenVINO 运行时 openvino.dll 加载失败");
    }
    if (version != nullptr && version_len > 0) {
        std::snprintf(version, (size_t)version_len, "%s", ver != nullptr ? ver : "");
    }
    return YOLO_OK;
}

/*===========================================================================
 * OpenvinoLoadModel(::DictHandle:Handle)
 *=========================================================================*/
int yolo_openvino_load_model(YoloDict dict, YoloModel* model)
{
    if (!dict || !model) return Fail(YOLO_ERR_PARAM, "字典句柄或模型指针为空");
    *model = nullptr;

    DictPtr& d = AsDict(dict);

    std::string path, device;
    if (!GetString(d, YOLO_DICT_MODEL_PATH, path))
        return Fail(YOLO_ERR_DICT_KEY, "字典缺少 '工程路径'（模型 .xml 路径）");
    if (!GetString(d, YOLO_DICT_DEVICE, device))
        return Fail(YOLO_ERR_DICT_KEY, "字典缺少 '使用设备'（CPU / GPU / NPU）");

    /* OpenVINO 是 delay-load：先探测一次，缺 DLL / 版本不符时给可读原因，
     * 而不是让 delay-load 的 SEH 异常穿出去（catch(...) 接不住）。*/
    {
        const int rc = yolo_openvino_check_runtime(nullptr, 0);
        if (rc != YOLO_OK) return rc;
    }

    // 异常兜底：本文件是纯 C 接口（extern "C"），异常绝不能穿出 C ABI
    try {
        auto* handle = new yolo::Model();
        std::string err;
        if (!handle->load(path, device, err)) {
            delete handle;
            return Fail(YOLO_ERR_LOAD_MODEL, err.empty() ? "模型加载失败" : err);
        }

        // 与 HALCON 算子一致：把模型输入尺寸写回字典
        MLIQMetrics::hdict::set_dict_tuple(d, YOLO_DICT_WIDTH,  handle->input_width());
        MLIQMetrics::hdict::set_dict_tuple(d, YOLO_DICT_HEIGHT, handle->input_height());

        *model = handle;
    } catch (const std::exception& e) {
        return Fail(YOLO_ERR_LOAD_MODEL, e.what());
    } catch (...) {
        return Fail(YOLO_ERR_LOAD_MODEL, "模型加载时发生未知异常");
    }
    return YOLO_OK;
}

/*===========================================================================
 * yolo_openvino_infer(model, dict)   —— 通用推理（纯 C/C++ 侧；扩展包已无该算子）
 *=========================================================================*/
int yolo_openvino_infer(YoloModel model, YoloDict dict)
{
    if (!model || !dict) return Fail(YOLO_ERR_PARAM, "模型句柄或字典为空");

    DictPtr& d = AsDict(dict);
    std::shared_ptr<cv::Mat> image;
    if (!GetImage(d, YOLO_DICT_INPUT_IMAGE, image))
        return Fail(YOLO_ERR_DICT_IMAGE, "字典里没有可用的 'InputImage'（8UC1 灰度或 8UC3 BGR）");

    // infer_raw 的约定是 3 通道 BGR（与 HALCON 侧原实现一致：灰度先转 BGR）
    cv::Mat gray2bgr;
    const cv::Mat* input = image.get();
    if (image->channels() == 1)
    {
        cv::cvtColor(*image, gray2bgr, cv::COLOR_GRAY2BGR);
        input = &gray2bgr;
    }

    ov::Tensor output;
    std::string err;
    try {
        if (!static_cast<yolo::Model*>(model)->infer_raw(*input, output, &err))
            return Fail(YOLO_ERR_INFER, err.empty() ? "推理失败" : err);

        auto tensor = std::make_shared<ov::Tensor>(std::move(output));
        MLIQMetrics::hdict::set_dict_object_shared(d, YOLO_DICT_OUTPUT_IMAGE, tensor);
    } catch (const std::exception& e) {
        return Fail(YOLO_ERR_INFER, e.what());   // 异常不穿出 C ABI
    } catch (...) {
        return Fail(YOLO_ERR_INFER, "推理时发生未知异常");
    }
    return YOLO_OK;
}

/*===========================================================================
 * yolo_seg_detect(::Handle,DictHandle:)
 *=========================================================================*/
int yolo_seg_detect(YoloModel model, YoloDict dict)
{
    if (!model || !dict) return Fail(YOLO_ERR_PARAM, "模型句柄或字典为空");

    DictPtr& d = AsDict(dict);
    std::shared_ptr<cv::Mat> image;
    if (!GetImage(d, YOLO_DICT_INPUT_IMAGE, image))
        return Fail(YOLO_ERR_DICT_IMAGE, "字典里没有可用的 'InputImage'（8UC1 灰度或 8UC3 BGR）");

    auto* m = static_cast<yolo::Model*>(model);

    // 阈值（未设置时用 yolo::InferParams 默认值）
    yolo::InferParams params;
    GetFloat(d, YOLO_DICT_CONF_THRESHOLD, params.conf_threshold);
    GetFloat(d, YOLO_DICT_MASK_THRESHOLD, params.mask_threshold);
    GetFloat(d, YOLO_DICT_NMS_THRESHOLD,  params.nms_threshold);

    // 窗口尺寸与滑窗步长：窗口默认 = 模型输入尺寸，字典可覆盖；
    // 步长默认由重叠度 Overlap 算（默认 0.2 → 640 窗口即 512），显式步长优先
    int win_w = m->input_width();
    int win_h = m->input_height();
    GetInt(d, YOLO_DICT_WIDTH,  win_w);
    GetInt(d, YOLO_DICT_HEIGHT, win_h);

    int step_x = 0, step_y = 0;
    if (GetInt(d, YOLO_DICT_STEP, step_x)) step_y = step_x;  // '步长' 同时覆盖 X/Y
    GetInt(d, YOLO_DICT_STEP_X, step_x);
    GetInt(d, YOLO_DICT_STEP_Y, step_y);
    GetFloat(d, YOLO_DICT_OVERLAP, params.overlap);

    params.win_w  = win_w;
    params.win_h  = win_h;
    params.step_x = step_x;
    params.step_y = step_y;

    // 输出格式识别 / argmax / NMS / 缩放 / 滑窗 / 掩膜 全在 yolo::Model::detect 内
    std::vector<yolo::Detection> results;
    std::string err;
    try {
        if (!m->detect(*image, params, results, err))
            return Fail(YOLO_ERR_INFER, err.empty() ? "检测失败" : err);

        WriteResults(d, results, image->cols, image->rows);
    } catch (const std::exception& e) {
        return Fail(YOLO_ERR_INFER, e.what());   // 异常不穿出 C ABI
    } catch (...) {
        return Fail(YOLO_ERR_INFER, "检测时发生未知异常");
    }
    return YOLO_OK;
}

/*===========================================================================
 * 释放模型句柄
 *=========================================================================*/
void yolo_model_destroy(YoloModel model)
{
    delete static_cast<yolo::Model*>(model);
}

/*===========================================================================
 * 最近一次失败的详细原因
 *=========================================================================*/
const char *yolo_last_error(void)
{
    return g_last_error.c_str();
}
