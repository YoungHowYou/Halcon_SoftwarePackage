/*
 * seg_capi.h — seg_core 的纯 C 接口（HALCON-free，可脱离 HALCON 独立调用）
 *
 * 接口形式与 HALCON 扩展包算子 1:1 一致（同字典、同键名、同默认值、同输出），
 * 因此 HALCON 侧 supply 层只是"搬运字典"，本 C 接口也能被任意 C/C++ 工程直接调用。
 *
 * ---------------------------------------------------------------------------
 * 字典：复用 Halcon_SoftwarePackage 的 hdict_core（同 yolo_capi）
 *
 *   SegDict 实际类型 = MLIQMetrics::hdict::DictPtr*（即 shared_ptr<Dict> 的地址）
 *
 *   字典里"对象"的载荷约定：
 *     InputImage   std::shared_ptr<cv::Mat>   8UC1(灰度) 或 8UC3(BGR)
 *     LabelImage   std::shared_ptr<cv::Mat>   CV_16UC1，0=背景，像素值=类号
 *
 * ---------------------------------------------------------------------------
 * 类别 / 阈值对应关系（按下标一一对应）：
 *     '类别名'[i]  <->  '阈值'[i]  <->  label 图里像素值 '类号'[i] = i+1
 *   '阈值' 传单个数值 = 广播给所有类；传 tuple = 逐类覆盖（长度不足补 0.6）。
 */

#ifndef SEG_CAPI_H
#define SEG_CAPI_H

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32) && defined(SEG_CAPI_SHARED)
  #ifdef SEG_CAPI_BUILD
    #define SEG_CAPI_API __declspec(dllexport)
  #else
    #define SEG_CAPI_API __declspec(dllimport)
  #endif
#else
  #define SEG_CAPI_API
#endif

typedef void *SegDict;    /* 字典句柄：MLIQMetrics::hdict::DictPtr*（调用方所有）*/
typedef void *SegModel;   /* 模型句柄：seg_openvino_load_model 产出，seg_model_destroy 释放 */

/* 返回码（0 = 成功）*/
#define SEG_OK                0
#define SEG_ERR_PARAM         1   /* 句柄/字典为空，或字典对象类型不符 */
#define SEG_ERR_DICT_KEY      2   /* 字典缺少必填 tuple 键（'工程路径' / '使用设备'）*/
#define SEG_ERR_DICT_IMAGE    3   /* 字典缺少 InputImage 图像对象 */
#define SEG_ERR_LOAD_MODEL    4   /* OpenVINO 读模型 / 编译模型失败 */
#define SEG_ERR_INFER         5   /* 推理或结果解析失败 */

/* 字典键（与 HALCON 算子完全一致）。
 * 中文键写成 UTF-8 转义，避免调用方源码编码（GBK/UTF-8）影响键名匹配 */
#define SEG_DICT_MODEL_PATH   "\xe5\xb7\xa5\xe7\xa8\x8b\xe8\xb7\xaf\xe5\xbe\x84"  /* 工程路径 */
#define SEG_DICT_DEVICE       "\xe4\xbd\xbf\xe7\x94\xa8\xe8\xae\xbe\xe5\xa4\x87"  /* 使用设备 */
#define SEG_DICT_HALO         "Halo"          /* 窗口四边合计的不可信宽度，每侧内缩 halo/2；默认 32*/
#define SEG_DICT_STRIDE       "Stride"        /* 滑窗步长（默认 512，上限 = 模型输入宽 - Halo，超过该上限被夹紧）*/
#define SEG_DICT_THRESHOLD    "\xe9\x98\x88\xe5\x80\xbc"                        /* 阈值 */
#define SEG_DICT_WIDTH        "\xe5\xae\xbd"                                    /* 宽 */
#define SEG_DICT_HEIGHT       "\xe9\xab\x98"                                    /* 高 */
#define SEG_DICT_NUM_CLASSES  "\xe7\xb1\xbb\xe5\x88\xab\xe6\x95\xb0"            /* 类别数 */
#define SEG_DICT_CLASS_NAMES  "\xe7\xb1\xbb\xe5\x88\xab\xe5\x90\x8d"            /* 类别名 */
#define SEG_DICT_CLASS_IDS    "\xe7\xb1\xbb\xe5\x8f\xb7"                        /* 类号 */
#define SEG_DICT_INPUT_IMAGE  "InputImage"        /* 对象：shared_ptr<cv::Mat> 8UC1/8UC3 */
#define SEG_DICT_LABEL_IMAGE  "LabelImage"        /* 对象：shared_ptr<cv::Mat> CV_16UC1 */

/*=============================================================================
 * TensorRT 后端（seg_trt_*）的专有键；其余键与 OpenVINO 后端完全一致
 *   输入（选填）：
 *     '精度'     FP32（默认）/ FP16 / INT8（INT8 需要 ONNX 里已带 Q/DQ，不做校准）
 *     '引擎路径' 显式指定 engine 文件（默认自动放在 ONNX 同目录并自动命名）
 *     '重建'     1 = 忽略已有 engine 强制重新编译
 *     '工作空间' builder 的 workspace 上限（MB，默认 1024）
 *     '宽'/'高'  动态尺寸的 ONNX 必填（同时作为编译期优化尺寸）
 *   输出：
 *     '引擎文件' 本次实际使用的 engine 全路径
 *     '引擎新建' 1 = 本次新编译，0 = 命中已有 engine
 *===========================================================================*/
#define SEG_DICT_PRECISION    "\xe7\xb2\xbe\xe5\xba\xa6"                        /* 精度 */
#define SEG_DICT_ENGINE_PATH  "\xe5\xbc\x95\xe6\x93\x8e\xe8\xb7\xaf\xe5\xbe\x84" /* 引擎路径 */
#define SEG_DICT_REBUILD      "\xe9\x87\x8d\xe5\xbb\xba"                        /* 重建 */
#define SEG_DICT_WORKSPACE    "\xe5\xb7\xa5\xe4\xbd\x9c\xe7\xa9\xba\xe9\x97\xb4" /* 工作空间 */
#define SEG_DICT_ENGINE_FILE  "\xe5\xbc\x95\xe6\x93\x8e\xe6\x96\x87\xe4\xbb\xb6" /* 引擎文件 */
#define SEG_DICT_ENGINE_NEW   "\xe5\xbc\x95\xe6\x93\x8e\xe6\x96\xb0\xe5\xbb\xba" /* 引擎新建 */

/*=============================================================================
 * OpenVINO 运行时自检（openvino.dll 是 delay-load：进程加载扩展包时不加载它，
 * 第一次调用 OpenVINO 算子才真正 LoadLibrary）
 *
 *   返回 SEG_OK = 可用；否则返回错误码，原因见 seg_last_error()。
 *   成功时 version（可为 NULL）写入形如 "2026.1.0-..." 的版本串。
 *   semseg_load_model 内部已自动调用，纯 C/C++ 工程想提前检查时手动调。
 *===========================================================================*/
SEG_CAPI_API int seg_openvino_check_runtime(char *version, int version_len);

/*=============================================================================
 * semseg_load_model(::DictHandle:Handle)
 *   读字典：'工程路径'（必填）、'使用设备'（必填）、'Halo'（选填，默认 32）、
 *           'Stride'（选填，默认 512，上限 = 模型输入宽 - Halo，超过该上限被夹紧）、'阈值'（选填，默认 0.6，单个数值广播）
 *   写字典：'宽' '高'（模型输入尺寸）、'类别数'、'类别名'（tuple）、'类号'（tuple 1..N）、
 *           '阈值'（展开成逐类 tuple，与 '类别名' 一一对应）
 *   halo/stride/默认阈值加载后固化进句柄，推理期不可改。
 *===========================================================================*/
SEG_CAPI_API int seg_openvino_load_model(SegDict dict, SegModel *model);

/*=============================================================================
 * semseg_predict(::Handle,DictHandle:)
 *   读字典：'InputImage'（必填）、'阈值'（选填：单个数值广播 / tuple 逐类，
 *           覆盖 load 时固化的默认值）
 *   写字典：'LabelImage'（0=背景，像素值=类号，与原图同尺寸）
 *===========================================================================*/
SEG_CAPI_API int seg_predict(SegModel model, SegDict dict);

/* 释放模型句柄 */
SEG_CAPI_API void seg_model_destroy(SegModel model);

/*=============================================================================
 * TensorRT 后端（ONNX → engine 编译 + 同目录缓存）
 *
 *   semseg_trt_load_model(::DictHandle:Handle)
 *     读字典：'工程路径'（.onnx，必填）、'使用设备'（'GPU' / 'GPU:0'，必填）、
 *             'Halo' 'Stride' '阈值' '精度' '引擎路径' '重建' '工作空间'（选填）
 *     写字典：'宽' '高' '类别数' '类别名' '类号' '阈值'（同 OpenVINO 后端）
 *             + '引擎文件'（实际使用的 engine 路径）、'引擎新建'（1=本次新编译）
 *     engine 缓存在 ONNX 同目录，文件名带"内容指纹 + 显卡 + 精度 + TRT 版本"，
 *     命中就直接反序列化，没有就编译（编译失败不会留下半截文件）。
 *
 *   semseg_trt_predict(::Handle,DictHandle:)
 *     读字典：'InputImage'（必填）、'阈值'（选填）
 *     写字典：'LabelImage'（0=背景，像素值=类号）
 *     推理策略与 seg_predict 完全一致（同一份 predict_with）。
 *
 * 本包未启用 TensorRT（构建期没找到 SDK）时这两个函数仍存在，返回
 * SEG_ERR_LOAD_MODEL 并在 seg_trt_last_error() 里给出原因。
 *===========================================================================*/
typedef void *SegTrtModel;

SEG_CAPI_API int  seg_trt_load_model(SegDict dict, SegTrtModel *model);
SEG_CAPI_API int  seg_trt_predict(SegTrtModel model, SegDict dict);
SEG_CAPI_API void seg_trt_model_destroy(SegTrtModel model);
SEG_CAPI_API const char *seg_trt_last_error(void);

/* 最近一次失败的详细原因（每线程一份，下调用覆盖）*/
SEG_CAPI_API const char *seg_last_error(void);

#ifdef __cplusplus
}
#endif

#endif /* SEG_CAPI_H */
