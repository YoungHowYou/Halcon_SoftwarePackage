// TensorRT 推理算子（ResUNet34 语义分割：ONNX → engine 编译缓存）。
// 本文件只与 seg_capi 的 seg_trt_*（纯 C、不带 TensorRT 头）打交道：算法、engine
// 编译 / 缓存 / 反序列化全在 seg_core 的 seg::TrtModel 里，这里只做「dict ⇄ capi」搬运，
// 与 OpenVINO 后端（Halcon_OpenVino.cpp 的 semseg_*）走同一套字典键与同一份推理策略。
#include <opencv2/opencv.hpp>      // cv::Mat / cvtColor：字典里对象载荷的类型

#include "Halcon_Def.h"
#include "Halcon_SoftwarePackage.h"  // 本算子函数的 extern "C" 声明（C 侧包装按 C 名字引用）
#include "Halcon_DictObject.h"      // 原生 dict 边界桥（NativeDict）+ 算子产出对象的引用载荷
#include "HalconCpp.h"             // HObject / HTuple / 算子调用
#include "seg/seg_capi.h"          // seg_core 的字典式 C 接口（HALCON-free，与算子 1:1）
#include <mutex>
#include <string>

using namespace HalconCpp;

// TAG 分配见 README.md「句柄 TAG 分配表」：0xC0FFEF00 = TensorRT 推理模型句柄
#define H_TensorRT_TAG 0xC0FFEF00
#define H_TensorRT_SEM_TYPE "TensorRT"
extern "C"
{
    typedef std::mutex TensorRTMutex;

    typedef struct
    {
        SegTrtModel Model;   // seg_capi 的 TensorRT 模型句柄（void*）
        HTuple      Keeper;  // 原生 dict：算子产出对象的保活容器（见 HDictObj::WriteObject）
        TensorRTMutex Mtx;   // 句柄级互斥：seg::TrtModel 内只有一个 IExecutionContext，
                             // 同一句柄不能并发调用（见 README「线程安全」）
    } TensorRTHUserHandleData;

    static Herror TensorRTHUserHandleDestructor(Hproc_handle ph, TensorRTHUserHandleData *data)
    {
        if (data->Model) seg_trt_model_destroy(data->Model);
        data->Model = nullptr;
        data->Keeper.~HTuple();       // HAlloc 原始内存：HTuple 需显式析构（释放保活 dict 句柄）
        data->Mtx.~TensorRTMutex();
        return HFree(ph, data);
    }
    const HHandleInfo TensorRTHandleTypeUser = HANDLE_INFO_INITIALIZER_NOSER(
        H_TensorRT_TAG, H_TensorRT_SEM_TYPE, TensorRTHUserHandleDestructor, NULL, NULL);
}

using MLIQMetrics::hdict::DictPtr;

/*---------------------------------------------------------------------------
 * 返回错误码，并把详细原因挂到该错误码上
 *-------------------------------------------------------------------------*/
static Herror FailWithText(Hproc_handle proc_handle, Herror code, const char *text)
{
    if (text != nullptr && *text != '\0')
    {
        (void)HSetExtendedErrorInfo(proc_handle, code, text);
    }
    return code;
}

/*---------------------------------------------------------------------------
 * HALCON 图像 → cv::Mat（seg_capi 的 InputImage 载荷：8UC1 / 8UC3-BGR）
 *   单通道：转成 8UC3 BGR（自持内存——字典里不能再引用 HALCON 的像素缓冲区）
 *   三通道：R/G/B 平面按 BGR 合并成 8UC3
 *-------------------------------------------------------------------------*/
static bool HalconImageToMat(const HObject &image, std::shared_ptr<cv::Mat> &out, std::string &err)
{
    HTuple hv_Channels;
    CountChannels(image, &hv_Channels);
    if (hv_Channels.I() == 3)
    {
        HTuple ptrR, ptrG, ptrB, type, w, h;
        GetImagePointer3(image, &ptrR, &ptrG, &ptrB, &type, &w, &h);
        if (std::string(type[0].S()) != "byte")
        {
            // 只认 8 位图：uint2 / int4 / real 等被当成 8 位读会得到静默错误结果
            err = "InputImage 必须是 byte（8 位）图像";
            return false;
        }
        const int width = w.I();
        const int height = h.I();
        cv::Mat planes[3] = {
            cv::Mat(height, width, CV_8UC1, (uchar *)ptrB.L()),
            cv::Mat(height, width, CV_8UC1, (uchar *)ptrG.L()),
            cv::Mat(height, width, CV_8UC1, (uchar *)ptrR.L())};
        auto bgr = std::make_shared<cv::Mat>();
        cv::merge(planes, 3, *bgr);
        out = bgr;
        return !out->empty();
    }

    HTuple ptr, type, w, h;
    GetImagePointer1(image, &ptr, &type, &w, &h);
    if (std::string(type.S()) != "byte")
    {
        err = "InputImage 必须是 byte（8 位）图像";
        return false;
    }
    cv::Mat gray(h.I(), w.I(), CV_8UC1, (uchar *)ptr.L());
    auto bgr = std::make_shared<cv::Mat>();
    cv::cvtColor(gray, *bgr, cv::COLOR_GRAY2BGR);
    out = bgr;
    return !out->empty();
}

/*---------------------------------------------------------------------------
 * 把字典里的 InputImage 归一化成 cv::Mat
 *   ① 纯 C/C++ 侧建的字典：本来就是 shared_ptr<cv::Mat>
 *   ② HALCON 侧：hdict_set_object 塞的是 HObject → 转成 cv::Mat 并就地覆盖该键
 *-------------------------------------------------------------------------*/
static bool NormalizeInputImage(const DictPtr &dict, std::shared_ptr<cv::Mat> &out, std::string &err)
{
    try
    {
        out = MLIQMetrics::hdict::get_dict_object_as<std::shared_ptr<cv::Mat>>(
            dict, SEG_DICT_INPUT_IMAGE);
        if (out && !out->empty()) return true;
    }
    catch (...)
    {
    }

    try
    {
        auto obj = MLIQMetrics::hdict::get_dict_object_as<std::shared_ptr<HObject>>(
            dict, SEG_DICT_INPUT_IMAGE);
        if (!obj || !obj->IsInitialized())
        {
            err = "字典里没有可用的 'InputImage'（需 byte 灰度或 3 通道图，用 hdict_set_object 写入）";
            return false;
        }

        std::shared_ptr<cv::Mat> mat;
        if (!HalconImageToMat(*obj, mat, err)) return false;
        MLIQMetrics::hdict::set_dict_object_shared(dict, SEG_DICT_INPUT_IMAGE, mat);
        out = mat;
        return true;
    }
    catch (...)
    {
        err = "'InputImage' 的载荷类型无法识别（既不是 cv::Mat 也不是 HALCON 图像）";
        return false;
    }
}

#define Def_INTensorRTObject(pos, pUserData) \
    TensorRTHUserHandleData *(pUserData);    \
    HGetCElemH1(proc_handle, (pos), &TensorRTHandleTypeUser, &(pUserData))

#define Def_OUTTensorRTObject(pos, pUserData)                                            \
    TensorRTHUserHandleData **(pUserData);                                               \
    HCkP(HAllocOutputHandle(proc_handle, 1, &(pUserData), &TensorRTHandleTypeUser));     \
    HCkP(HAlloc(proc_handle, sizeof(TensorRTHUserHandleData), (void **)(pUserData)))
#define OUTTensorRTObject(pUserData) (*(pUserData))

/*=============================================================================
 * 算子: semseg_trt_load_model(::DictHandle:Handle)
 *
 * ResUNet34 语义分割模型加载（算法本体在 seg_core/seg::TrtModel）：
 *   ONNX 首次加载 → 编译 TensorRT engine（几秒到几十秒）→ 存 ONNX 同目录；
 *   下次命中缓存直接反序列化。字典键与 OpenVINO 后端一致，另加
 *   '精度' / '引擎路径' / '重建' / '工作空间'，并写回 '引擎文件' / '引擎新建'。
 *===========================================================================*/
Herror Hsemseg_trt_load_model(Hproc_handle proc_handle)
try
{
    // 输入控制 1 = 字典（HALCON 原生 dict）：边界桥搬成内部 hdict::Dict，
    //   传 &dict 给 capi（SegDict 实为 DictPtr*）
    HDictObj::NativeDict native(proc_handle, 1);
    if (!native.ok()) return 10000 * H__LINE__;
    DictPtr dict = native.dict();

    // 调 C 接口（等价 semseg_trt_load_model 算子）：编译 / 缓存 / 反序列化在库里，
    // 模型输入尺寸、类别信息、engine 路径也会写回同一字典
    SegTrtModel model = nullptr;
    if (seg_trt_load_model(&dict, &model) != SEG_OK || model == nullptr)
    {
        // 把 C 接口（TensorRT / CUDA 原文）的错误原因带进 HALCON 的错误文本
        return FailWithText(proc_handle, 10000 * H__LINE__, seg_trt_last_error());
    }
    // 存句柄（HAlloc 是原始内存，字段必须显式构造）
    Def_OUTTensorRTObject(1, handle_data);
    OUTTensorRTObject(handle_data)->Model = model;

    new (&(OUTTensorRTObject(handle_data)->Keeper)) HTuple();
    new (&(OUTTensorRTObject(handle_data)->Mtx)) TensorRTMutex();
    try
    {
        CreateDict(&OUTTensorRTObject(handle_data)->Keeper);
    }
    catch (...)
    {
        return 10000 * H__LINE__;
    }

    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    // HALCON/C++ 的低层错误：直接沿用其错误码（HALCON 自带文本，不再覆盖）。
    // 绝不能让 C++ 异常穿出 supply —— HDevelop 会 fail-fast 崩溃（0xe06d7363 / 0xc0000409）。
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    return FailWithText(proc_handle, 30050,
                        msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception");
}
catch (const std::exception &e)
{
    return FailWithText(proc_handle, 30051, e.what());
}
catch (...)
{
    return FailWithText(proc_handle, 30052, "Hsemseg_trt_load_model: unknown C++ exception");
}

/*=============================================================================
 * 算子: semseg_trt_predict(::Handle,DictHandle:)
 *
 * TensorRT 语义分割推理（推理策略与 semseg_predict 完全一致：同一份 predict_with）：
 *   字典读 'InputImage' / '阈值'（选填，覆盖加载时的逐类默认），
 *   写回 'LabelImage'（uint2，0=背景，像素值=类号）。
 *===========================================================================*/
Herror Hsemseg_trt_predict(Hproc_handle proc_handle)
try
{
    // 输入控制 1 = Handle（模型句柄），2 = 字典（HALCON 原生 dict）
    Def_INTensorRTObject(1, handle_data);
    if (!handle_data->Model)
        return FailWithText(proc_handle, 10000 * H__LINE__,
                            "句柄不是 semseg_trt_load_model 产出的 TensorRT 模型句柄");
    HDictObj::NativeDict native(proc_handle, 2);
    if (!native.ok()) return 10000 * H__LINE__;

    DictPtr dict = native.dict();

    // 同一句柄串行（模型内只有一个 IExecutionContext）
    std::lock_guard<TensorRTMutex> guard(handle_data->Mtx);

    // 1. 字典里的 InputImage 归一化成 cv::Mat（与 OpenVINO 侧同一套约定）
    std::shared_ptr<cv::Mat> image;
    std::string img_err;
    if (!NormalizeInputImage(dict, image, img_err))
        return FailWithText(proc_handle, 10000 * H__LINE__, img_err.c_str());

    // 2. 调 C 接口（等价 semseg_trt_predict 算子）：阈值覆盖 / Halo 滑窗 / argmax /
    //    逐类阈值判定 / 标签图生成 全在 seg_core 库内
    if (seg_trt_predict(handle_data->Model, &dict) != SEG_OK)
    {
        return FailWithText(proc_handle, 10000 * H__LINE__, seg_trt_last_error());
    }

    // 3. LabelImage（CV_16UC1）→ HALCON uint2 图像，写进原生仓库保活（回写由边界桥完成）
    try
    {
        auto label = MLIQMetrics::hdict::get_dict_object_as<std::shared_ptr<cv::Mat>>(
            dict, SEG_DICT_LABEL_IMAGE);
        if (label && !label->empty() && label->type() == CV_16UC1)
        {
            HObject ho_LabelImage;
            GenImage1(&ho_LabelImage, "uint2", label->cols, label->rows, (int64)label->data);
            if (!HDictObj::WriteObject(dict, SEG_DICT_LABEL_IMAGE, ho_LabelImage))
                return 10000 * H__LINE__;
        }
    }
    catch (...)
    {
        return 10000 * H__LINE__;
    }

    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    return FailWithText(proc_handle, 30050,
                        msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception");
}
catch (const std::exception &e)
{
    return FailWithText(proc_handle, 30051, e.what());
}
catch (...)
{
    return FailWithText(proc_handle, 30052, "Hsemseg_trt_predict: unknown C++ exception");
}
