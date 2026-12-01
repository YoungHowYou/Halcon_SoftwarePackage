/*
 * seg_capi.cpp — seg_core 的纯 C 接口实现（HALCON-free）
 *
 * 两个函数与 HALCON 扩展包算子一一对应：
 *   seg_openvino_load_model ↔ semseg_load_model(::DictHandle:Handle)
 *   seg_predict             ↔ semseg_predict(::Handle,DictHandle:)
 *
 * 字典直接复用 Halcon_SoftwarePackage 的 hdict_core（DictPtr），本文件只做
 * "字典键 ⇄ 推理参数"的搬运 + 结果回写；推理算法本体一律留在 seg::Model。
 *
 * 中文键名统一用 seg_capi.h 里的 UTF-8 转义宏，避免源码编码差异导致键名不匹配。
 */
#include "seg/seg_capi.h"
#include "seg/seg.hpp"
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

int Fail(int code, const std::string& msg)
{
    g_last_error = msg;
    return code;
}

/*---------------------------------------------------------------------------
 * OpenVINO 运行时探测（openvino.dll 是 linker /DELAYLOAD 的）
 *
 * 进程加载扩展包时完全不碰 openvino.dll，第一次调用 OpenVINO API 才真正
 * LoadLibrary。失败时 delayimp 抛的是 **SEH 异常**（码 0xC06D0000 | Win32 码：
 * 126 缺 DLL / 127 缺导出符号），catch(...) 捕不到 ⇒ 必须 __try/__except 接住，
 * 否则异常会穿出 supply 层把 HDevelop 打挂。
 *
 * 这里主动调一次只读的 ov::get_openvino_version()：DLL 能加载 + 符号能解析才算可用。
 * 注意 __try 所在函数不能有需要析构的局部对象（MSVC C2712），故只传裸指针。
 *-------------------------------------------------------------------------*/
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

inline DictPtr& AsDict(SegDict dict)
{
    return *static_cast<DictPtr*>(dict);
}

/*---------------------------------------------------------------------------*/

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

bool GetImage(const DictPtr& dict, const char* key, std::shared_ptr<cv::Mat>& out)
{
    try {
        out = MLIQMetrics::hdict::get_dict_object_as<std::shared_ptr<cv::Mat>>(dict, key);
        return out && !out->empty();
    } catch (...) {
        return false;
    }
}

/* 读 '阈值'：单个数值 = 广播；tuple = 逐类（长度不足的部分由调用方补默认）。
 * 返回 false = 键不存在或非法（用加载时固化的默认值）。 */
bool GetThresholds(const DictPtr& dict, std::vector<float>& out)
{
    try {
        if (!MLIQMetrics::hdict::key_exists(dict, SEG_DICT_THRESHOLD)) return false;
        const nlohmann::json v = MLIQMetrics::hdict::get_dict_tuple(dict, SEG_DICT_THRESHOLD);
        out.clear();
        if (v.is_number()) {
            out.push_back(v.get<float>());
            return true;
        }
        if (v.is_array()) {
            for (const auto& e : v) {
                if (!e.is_number()) return false;
                out.push_back(e.get<float>());
            }
            return !out.empty();
        }
        return false;
    } catch (...) {
        return false;
    }
}

/* 加载成功后把模型信息写回字典（OpenVINO / TensorRT 两个后端共用同一套键）*/
void WriteModelInfo(const DictPtr& d, int width, int height, int num_classes,
                    int halo, int stride, const std::vector<std::string>& names,
                    const std::vector<float>& thr)
{
    MLIQMetrics::hdict::set_dict_tuple(d, SEG_DICT_WIDTH,       width);
    MLIQMetrics::hdict::set_dict_tuple(d, SEG_DICT_HEIGHT,      height);
    MLIQMetrics::hdict::set_dict_tuple(d, SEG_DICT_NUM_CLASSES, num_classes);
    MLIQMetrics::hdict::set_dict_tuple(d, SEG_DICT_HALO,        halo);
    MLIQMetrics::hdict::set_dict_tuple(d, SEG_DICT_STRIDE,      stride);

    nlohmann::json jnames = nlohmann::json::array();
    nlohmann::json ids    = nlohmann::json::array();
    nlohmann::json thrs   = nlohmann::json::array();
    for (int i = 0; i < num_classes; ++i) {
        jnames.push_back(names[(size_t)i]);
        ids.push_back(i + 1);              // label 图里的像素值
        thrs.push_back(thr[(size_t)i]);
    }
    MLIQMetrics::hdict::set_dict_tuple(d, SEG_DICT_CLASS_NAMES, std::move(jnames));
    MLIQMetrics::hdict::set_dict_tuple(d, SEG_DICT_CLASS_IDS,   std::move(ids));
    MLIQMetrics::hdict::set_dict_tuple(d, SEG_DICT_THRESHOLD,   std::move(thrs));
}

/* 默认阈值：load 时字典给的（单个数值广播 / tuple 逐类），缺类补 0.6 */
std::vector<float> ExpandThresholds(const std::vector<float>& given, int num_classes)
{
    std::vector<float> thr((size_t)num_classes, 0.6f);
    for (int i = 0; i < num_classes && i < (int)given.size(); ++i) thr[(size_t)i] = given[(size_t)i];
    return thr;
}

} // namespace

/*===========================================================================*/
int seg_openvino_check_runtime(char *version, int version_len)
{
    int delay_err = 0;
    const char *ver = nullptr;
    if (!ProbeOpenVino(&ver, &delay_err)) {
        if (delay_err == 126)
            return Fail(SEG_ERR_LOAD_MODEL,
                        "找不到 OpenVINO 运行时 openvino.dll——请把 OpenVINO 的 DLL 目录"
                        "（本包为 <包目录>\\bin\\openvino）加进 PATH");
        if (delay_err == 127)
            return Fail(SEG_ERR_LOAD_MODEL,
                        "已加载的 openvino.dll 与本包编译时的版本不匹配（缺少导出符号）"
                        "——请换成与本包一致的 OpenVINO 运行时");
        return Fail(SEG_ERR_LOAD_MODEL, "OpenVINO 运行时 openvino.dll 加载失败");
    }
    if (version != nullptr && version_len > 0) {
        std::snprintf(version, (size_t)version_len, "%s", ver != nullptr ? ver : "");
    }
    return SEG_OK;
}

/*===========================================================================*/
int seg_openvino_load_model(SegDict dict, SegModel* model)
{
    if (!dict || !model) return Fail(SEG_ERR_PARAM, "字典句柄或模型指针为空");
    *model = nullptr;

    DictPtr& d = AsDict(dict);

    std::string path, device;
    if (!GetString(d, SEG_DICT_MODEL_PATH, path))
        return Fail(SEG_ERR_DICT_KEY, "字典缺少 '工程路径'（模型 .xml 路径）");
    if (!GetString(d, SEG_DICT_DEVICE, device))
        return Fail(SEG_ERR_DICT_KEY, "字典缺少 '使用设备'（CPU / GPU / NPU）");

    /* OpenVINO 是 delay-load：这里先探测一次，缺 DLL / 版本不符时给出可读原因，
     * 而不是让 delay-load 的 SEH 异常穿出去（catch(...) 接不住）。*/
    {
        const int rc = seg_openvino_check_runtime(nullptr, 0);
        if (rc != SEG_OK) return rc;
    }

    int halo = 32, stride = 512;
    GetInt(d, SEG_DICT_HALO, halo);
    GetInt(d, SEG_DICT_STRIDE, stride);

    std::vector<float> def_thr;
    GetThresholds(d, def_thr);

    try {
        auto* handle = new seg::Model();
        std::string err;
        if (!handle->load(path, device, halo, stride, err)) {
            delete handle;
            return Fail(SEG_ERR_LOAD_MODEL, err.empty() ? "模型加载失败" : err);
        }

        const int n = handle->num_classes();

        const std::vector<float> thr = ExpandThresholds(def_thr, n);
        handle->set_default_thresholds(thr);

        // 模型输入尺寸 / 类别信息写回字典
        WriteModelInfo(d, handle->input_width(), handle->input_height(), n,
                       handle->halo(), handle->stride(), handle->class_names(), thr);

        *model = handle;
    } catch (const std::exception& e) {
        return Fail(SEG_ERR_LOAD_MODEL, e.what());
    } catch (...) {
        return Fail(SEG_ERR_LOAD_MODEL, "模型加载时发生未知异常");
    }
    return SEG_OK;
}

/*===========================================================================*/
int seg_predict(SegModel model, SegDict dict)
{
    if (!model || !dict) return Fail(SEG_ERR_PARAM, "模型句柄或字典为空");

    DictPtr& d = AsDict(dict);
    std::shared_ptr<cv::Mat> image;
    if (!GetImage(d, SEG_DICT_INPUT_IMAGE, image))
        return Fail(SEG_ERR_DICT_IMAGE, "字典里没有可用的 'InputImage'（8UC1 灰度或 8UC3 BGR）");

    auto* m = static_cast<seg::Model*>(model);

    // 阈值：load 时写回的是逐类默认 tuple；用户在两次调用之间改 '阈值'
    // （单个数值广播 / tuple 逐类）即本次生效，未覆盖到的类沿用加载值
    std::vector<float> thr;
    if (!GetThresholds(d, thr)) thr.assign((size_t)m->num_classes(), 0.6f);

    cv::Mat label;
    std::string err;
    try {
        if (!m->predict(*image, thr, label, err))
            return Fail(SEG_ERR_INFER, err.empty() ? "推理失败" : err);

        auto out = std::make_shared<cv::Mat>(std::move(label));
        MLIQMetrics::hdict::set_dict_object_shared(d, SEG_DICT_LABEL_IMAGE, out);
    } catch (const std::exception& e) {
        return Fail(SEG_ERR_INFER, e.what());   // 异常不穿出 C ABI
    } catch (...) {
        return Fail(SEG_ERR_INFER, "推理时发生未知异常");
    }
    return SEG_OK;
}

/*===========================================================================*/
void seg_model_destroy(SegModel model)
{
    delete static_cast<seg::Model*>(model);
}

/*===========================================================================*/
const char *seg_last_error(void)
{
    return g_last_error.c_str();
}

/*===========================================================================*/
/* TensorRT 后端                                                             */
/*===========================================================================*/

/* 同一线程的最近错误文本（与 seg_last_error 共用一份，语义一致）*/
const char *seg_trt_last_error(void)
{
    return g_last_error.c_str();
}

int seg_trt_load_model(SegDict dict, SegTrtModel *model)
{
    if (!dict || !model) return Fail(SEG_ERR_PARAM, "字典句柄或模型指针为空");
    *model = nullptr;

    DictPtr& d = AsDict(dict);

    std::string path, device;
    if (!GetString(d, SEG_DICT_MODEL_PATH, path))
        return Fail(SEG_ERR_DICT_KEY, "字典缺少 '工程路径'（ONNX 路径）");
    if (!GetString(d, SEG_DICT_DEVICE, device))
        return Fail(SEG_ERR_DICT_KEY, "字典缺少 '使用设备'（TensorRT 用 'GPU' / 'GPU:0'）");

    int halo = 32, stride = 512, rebuild = 0;
    GetInt(d, SEG_DICT_HALO, halo);
    GetInt(d, SEG_DICT_STRIDE, stride);
    GetInt(d, SEG_DICT_REBUILD, rebuild);

    std::vector<float> def_thr;
    GetThresholds(d, def_thr);

    seg::TrtOptions opt;
    GetString(d, SEG_DICT_PRECISION, opt.precision);
    GetString(d, SEG_DICT_ENGINE_PATH, opt.engine_path);
    GetInt(d, SEG_DICT_WORKSPACE, opt.workspace_mb);
    GetInt(d, SEG_DICT_WIDTH,  opt.input_width);
    GetInt(d, SEG_DICT_HEIGHT, opt.input_height);
    opt.force_rebuild = (rebuild != 0);

    try {
        auto* handle = new seg::TrtModel();
        std::string err;
        if (!handle->load(path, device, opt, halo, stride, err)) {
            delete handle;
            return Fail(SEG_ERR_LOAD_MODEL, err.empty() ? "TensorRT 模型加载失败" : err);
        }

        const int n = handle->num_classes();
        const std::vector<float> thr = ExpandThresholds(def_thr, n);
        handle->set_default_thresholds(thr);

        WriteModelInfo(d, handle->input_width(), handle->input_height(), n,
                       handle->halo(), handle->stride(), handle->class_names(), thr);

        // engine 缓存路径与"这次是否新编译"回写字典，方便现场确认走的是缓存还是重编
        MLIQMetrics::hdict::set_dict_tuple(d, SEG_DICT_ENGINE_FILE, handle->engine_file());
        MLIQMetrics::hdict::set_dict_tuple(d, SEG_DICT_ENGINE_NEW, handle->engine_built() ? 1 : 0);

        *model = handle;
    } catch (const std::exception& e) {
        return Fail(SEG_ERR_LOAD_MODEL, e.what());
    } catch (...) {
        return Fail(SEG_ERR_LOAD_MODEL, "TensorRT 模型加载时发生未知异常");
    }
    return SEG_OK;
}

/*===========================================================================*/
int seg_trt_predict(SegTrtModel model, SegDict dict)
{
    if (!model || !dict) return Fail(SEG_ERR_PARAM, "模型句柄或字典为空");

    DictPtr& d = AsDict(dict);
    std::shared_ptr<cv::Mat> image;
    if (!GetImage(d, SEG_DICT_INPUT_IMAGE, image))
        return Fail(SEG_ERR_DICT_IMAGE, "字典里没有可用的 'InputImage'（8UC1 灰度或 8UC3 BGR）");

    auto* m = static_cast<seg::TrtModel*>(model);

    std::vector<float> thr;
    if (!GetThresholds(d, thr)) thr.assign((size_t)m->num_classes(), 0.6f);

    cv::Mat label;
    std::string err;
    try {
        if (!m->predict(*image, thr, label, err))
            return Fail(SEG_ERR_INFER, err.empty() ? "推理失败" : err);

        auto out = std::make_shared<cv::Mat>(std::move(label));
        MLIQMetrics::hdict::set_dict_object_shared(d, SEG_DICT_LABEL_IMAGE, out);
    } catch (const std::exception& e) {
        return Fail(SEG_ERR_INFER, e.what());   // 异常不穿出 C ABI
    } catch (...) {
        return Fail(SEG_ERR_INFER, "推理时发生未知异常");
    }
    return SEG_OK;
}

/*===========================================================================*/
void seg_trt_model_destroy(SegTrtModel model)
{
    delete static_cast<seg::TrtModel*>(model);
}
