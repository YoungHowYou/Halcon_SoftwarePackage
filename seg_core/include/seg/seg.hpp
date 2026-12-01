/*
 * seg.hpp — ResUNet34 语义分割推理核心（内部接口，供扩展包 supply 层与其它 C++ 工程复用）
 *
 * 模型形态（examples/resunet34/semseg_640*.xml，MMDetection 训练 + NNCF INT8 导出；
 * 同一张图导出成 ONNX 后可交给 TensorRT 后端 TrtModel 跑）：
 *   输入  : 1x3xWxH FP32 NCHW，BGR→RGB，(x - mean)/std（ImageNet mean/std，0-255 直送）
 *   输出  : 1xCxWxH FP32，SoftMax 已烘焙进图，通道 0 = 背景，1..C-1 = 前景类
 *
 * Halo 滑窗（训练侧 DefectPatchDataset 的 patch_size/crop_size 机制在推理侧的对应）：
 *   模型输入 W（窗口），halo = W - crop 是**四边合计**的不可信宽度（每侧内缩 halo/2）；每个窗口只有中心有效区
 *   [halo/2, W-halo/2) 的输出可信，拼接时重叠处按概率累加平均；步长上限 = W - halo。
 *   图 <= 窗口：不启用滑窗——等于直接送，小于四周补黑（原始域 0），输出裁回原尺寸。
 *
 * 两个后端共用同一套推理策略（predict_with）：OpenVINO 的 Model（.xml/.bin）与
 * TensorRT 的 TrtModel（.onnx → .engine 编译缓存）只在"单窗口前向"上不同。
 *
 * 线程安全：同一句柄不可并发（Model 内只有一个 ov::InferRequest，TrtModel 内只有一个
 * IExecutionContext），由 supply 层句柄级互斥保证。
 */
#pragma once

// Windows.h 的 min/max 宏会破坏 std::min/std::max，必须在任何 windows 头之前定义
#ifdef _WIN32
  #ifndef NOMINMAX
    #define NOMINMAX
  #endif
#endif

#include <opencv2/opencv.hpp>
#include <openvino/openvino.hpp>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace seg {

/*-------------------------------------------------------------------------
 * 推理后端抽象：只负责"单窗口前向"，其余（补边 / Halo 滑窗 / 概率累加平均 /
 * argmax / 逐类阈值）全在 predict_with 里，两个后端逐行共用同一份实现。
 *-------------------------------------------------------------------------*/
class Backend {
public:
    virtual ~Backend() = default;

    virtual int input_width()  const = 0;
    virtual int input_height() const = 0;
    virtual int num_classes()  const = 0;   // 前景类数 = softmax 通道 - 1

    // bgr：已补到 input_width()×input_height() 的 8UC3 窗口；
    // *probs 指向 C×H×W（C = num_classes()+1，通道 0 = 背景）行优先的 softmax 概率，
    // 有效期到下一次 forward 调用（后端内部持有）。
    virtual bool forward(const cv::Mat& bgr, const float** probs, std::string& err) = 0;
};

// BGR 8UC3 → NCHW 归一化（BGR→RGB，(x-mean)/std，ImageNet 均值方差），dst 长 3*width*height
void preprocess_chw(const cv::Mat& bgr, int width, int height, float* dst);

// 读模型同目录 metadata.yaml 的 class_names（两个后端共用）；读不到返回空
std::vector<std::string> read_class_names(const std::string& model_path);

// 与后端无关的推理策略：小图补黑直送 / 大图按 Halo 滑窗、重叠处概率累加平均、
// argmax + 逐类阈值（赢家是前景类且平均概率 >= thr[类号-1] 才保留）。
// thr = 本次显式给的逐类阈值（长度不足沿用 def_thr），stride <= 0 / 未传取默认 512（上限 = 窗口 − halo，超限夹紧）。
bool predict_with(Backend& backend, const cv::Mat& image,
                  const std::vector<float>& thr, const std::vector<float>& def_thr,
                  int halo, int stride, cv::Mat& label, std::string& err);

class Model : public Backend {
public:
    // halo/stride 在加载时固化，推理期不可改；stride <= 0 / 未传取默认 512（上限 = 窗口 − halo，超限夹紧），超过该上限也会被夹紧。
    // 类别名优先读模型同目录 metadata.yaml 的 class_names，缺失退化为 "1".."N-1"。
    bool load(const std::string& xml_path, const std::string& device,
              int halo, int stride, std::string& err);

    // 输入 8UC1（灰度）或 8UC3（BGR）；thr 为逐类阈值（下标 = 前景类号-1，与类别名一一对应）。
    // 输出 label：CV_16UC1，0 = 背景，像素值 = 类号（1..C-1），与原图同尺寸。
    // 判定：argmax(平均 softmax)；赢家是前景类且其平均概率 >= thr[类号-1] 才保留，否则归 0。
    bool predict(const cv::Mat& image, const std::vector<float>& thr,
                 cv::Mat& label, std::string& err);

    int input_width()  const override { return input_w_; }
    int input_height() const override { return input_h_; }
    int num_classes()  const override { return num_classes_; }   // 前景类数 = softmax 通道 - 1
    int halo()         const { return halo_; }
    int stride()       const { return stride_; }
    const std::vector<std::string>& class_names() const { return class_names_; }

    // 单窗口推理：BGR 8UC3 → NCHW 归一化 → 推理（predict_with 用它，正常不直接调）
    bool forward(const cv::Mat& bgr, const float** probs, std::string& err) override;

    // 加载时固化的逐类默认阈值（capi 在 load 时写入；predict 时用户只改部分类，
    // 其余类回落到这里，而不是全局 0.6）
    void set_default_thresholds(std::vector<float> thr) { def_thr_ = std::move(thr); }
    const std::vector<float>& default_thresholds() const { return def_thr_; }

private:
    // forward 的实体：输出张量视图 [C, win_h, win_w]
    bool infer_window(const cv::Mat& bgr, ov::Tensor& output, std::string& err);

    ov::Core           core_;
    ov::CompiledModel  compiled_model_;
    ov::InferRequest   infer_request_;
    ov::Tensor         last_out_;          // forward 返回的指针要活到下次调用
    int                input_w_      = 0;
    int                input_h_      = 0;
    int                num_classes_  = 0;   // 前景类数
    int                halo_         = 32;
    int                stride_       = 512;
    std::vector<float>             def_thr_;
    std::vector<std::string>       class_names_;
};

/*-------------------------------------------------------------------------
 * TensorRT 后端：ONNX 进、engine 出
 *
 * TensorRT 的序列化 engine 与"显卡型号（compute capability）+ TensorRT 版本 + 精度 +
 * 输入尺寸"绑定，所以 ONNX 第一次进来要单独编译（buildSerializedNetwork），编好的
 * engine 存到 ONNX 同目录；下次加载时按文件名里的指纹命中缓存就直接反序列化。
 * engine 文件名：
 *   <onnx 主名>.<内容指纹 12 hex>_<精度>_sm<CC>_trt<主>.<次>.<修订>.engine
 * 内容指纹 = ONNX 全文件 FNV-1a 64（换模型即换名，不会误用旧 engine）。
 * 缓存文件损坏 / 与本机不匹配 → 自动重新编译（原子写：临时文件 + rename）。
 *-------------------------------------------------------------------------*/
struct TrtOptions {
    std::string precision    = "FP32";   // FP32 / FP16 / INT8（INT8 需 ONNX 里已含 Q/DQ）
    int         input_width  = 0;        // 0 = 取 ONNX 里的静态尺寸；动态模型必须给
    int         input_height = 0;        // 同上
    int         workspace_mb = 1024;     // builder 的 workspace 上限
    std::string engine_path;             // 空 = 自动放在 ONNX 同目录
    bool        force_rebuild = false;   // true = 忽略已有 engine 重新编译
};

class TrtModel : public Backend {
public:
    TrtModel();
    ~TrtModel() override;
    TrtModel(const TrtModel&)            = delete;
    TrtModel& operator=(const TrtModel&) = delete;

    // device：'GPU' / 'GPU:0' / 'CUDA:0' / '0'（TensorRT 只有 GPU；CPU/NPU 会被拒绝）
    // halo/stride 在加载时固化，stride <= 0 / 未传取默认 512（上限 = 窗口 − halo，超限夹紧），超过该上限也会被夹紧。
    // 类别名优先读 ONNX 同目录 metadata.yaml 的 class_names，缺失退化为 "1".."N-1"。
    bool load(const std::string& onnx_path, const std::string& device,
              const TrtOptions& opt, int halo, int stride, std::string& err);

    bool predict(const cv::Mat& image, const std::vector<float>& thr,
                 cv::Mat& label, std::string& err);

    int input_width()  const override;
    int input_height() const override;
    int num_classes()  const override;
    bool forward(const cv::Mat& bgr, const float** probs, std::string& err) override;

    int halo()   const;
    int stride() const;
    const std::vector<std::string>& class_names() const;
    const std::string& engine_file() const;    // 实际使用的 engine 路径
    bool engine_built() const;                 // true = 本次加载时新编译
    void set_default_thresholds(std::vector<float> thr);
    const std::vector<float>& default_thresholds() const;

private:
    struct Impl;                    // TensorRT/CUDA 细节藏在 seg_trt.cpp（头文件不依赖 TRT）
    std::unique_ptr<Impl> impl_;
};

} // namespace seg
