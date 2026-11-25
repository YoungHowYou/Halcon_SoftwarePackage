/*
 * seg.cpp — ResUNet34 语义分割推理核心实现
 *
 * 预处理对应 mmseg SegDataPreProcessor：bgr_to_rgb=True，mean/std 归一化（0-255 直送），
 * pad_val=0（补黑在原始域做，再归一化）。滑窗语义对齐训练侧 Halo 机制：
 * 每窗只取中心 [halo, win-halo) 有效区，重叠处概率累加平均后 argmax + 逐类阈值。
 */
#include "seg/seg.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace seg {

namespace {

// ImageNet mean/std（metadata.yaml 固定值，模型重训练不换数据配方就不必动）
const float kMean[3] = {123.675f, 116.28f, 103.53f};
const float kStd[3]  = {58.395f,  57.12f,  57.375f};

/* 解析 JSON 风格字符串数组字面量（["a", "b"] 或 ['a', 'b']，yaml 两种引号都认）——
 * 不引 JSON 库，只处理引号串与 \ 转义 */
std::vector<std::string> ParseStringArray(const std::string& s)
{
    std::vector<std::string> out;
    size_t i = 0;
    while (i < s.size())
    {
        if (s[i] != '"' && s[i] != '\'') { ++i; continue; }
        const char quote = s[i];
        std::string item;
        ++i;
        while (i < s.size() && s[i] != quote)
        {
            if (s[i] == '\\' && i + 1 < s.size()) ++i;
            item += s[i++];
        }
        if (i < s.size()) ++i;   // 跳过收尾引号
        out.push_back(item);
    }
    return out;
}

/* 从 .xml 同目录找 metadata.yaml，解析 class_names 行（值是合法 JSON 字符串数组）。
 * yaml 不依赖完整解析器：只取我们认的这一行。 */
std::vector<std::string> ParseClassNames(const std::string& xml_path)
{
    const auto slash = xml_path.find_last_of("/\\");
    const std::string dir = (slash == std::string::npos) ? "" : xml_path.substr(0, slash + 1);
    std::ifstream f(dir + "metadata.yaml");
    if (!f) return {};

    std::string line;
    while (std::getline(f, line))
    {
        const auto pos = line.find("class_names:");
        if (pos == std::string::npos) continue;
        const auto lb = line.find('[', pos);
        const auto rb = line.find(']', lb);
        if (lb == std::string::npos || rb == std::string::npos) return {};
        return ParseStringArray(line.substr(lb, rb - lb + 1));
    }
    return {};
}

} // namespace

/* 与后端无关：BGR 8UC3 → NCHW 归一化（BGR→RGB，(x-mean)/std）*/
void preprocess_chw(const cv::Mat& bgr, int width, int height, float* dst)
{
    cv::Mat rgb;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    rgb.convertTo(rgb, CV_32F);

    std::vector<cv::Mat> planes;
    cv::split(rgb, planes);
    for (int c = 0; c < 3; ++c) {
        planes[c] = (planes[c] - kMean[c]) / kStd[c];
        memcpy(dst + (size_t)c * height * width, planes[c].data,
               sizeof(float) * (size_t)height * width);
    }
}

std::vector<std::string> read_class_names(const std::string& model_path)
{
    return ParseClassNames(model_path);
}

bool predict_with(Backend& backend, const cv::Mat& image,
                  const std::vector<float>& thr, const std::vector<float>& def_thr,
                  int halo, int stride, cv::Mat& label, std::string& err)
{
    const int num_classes = backend.num_classes();
    if (num_classes <= 0) {
        err = "模型未加载";
        return false;
    }

    // 输入统一成 8UC3 BGR；按收到的顺序处理（通道语义由调用方保证）
    cv::Mat bgr;
    if (image.channels() == 1)      cv::cvtColor(image, bgr, cv::COLOR_GRAY2BGR);
    else if (image.channels() == 4) cv::cvtColor(image, bgr, cv::COLOR_BGRA2BGR);
    else if (image.channels() == 3) bgr = image;
    else {
        err = "输入图像必须是单通道 / 3 通道 / 4 通道";
        return false;
    }

    const int W0 = bgr.cols, H0 = bgr.rows;
    const int win_w = backend.input_width(), win_h = backend.input_height();
    const int step = (stride > 0) ? stride : win_w;
    std::vector<float> thr_eff = def_thr;                  // 先取加载时固化的逐类默认
    thr_eff.resize(num_classes, 0.6f);
    for (int i = 0; i < num_classes && i < (int)thr.size(); ++i)
        thr_eff[i] = thr[i];                               // 用户本次显式给的覆盖

    label = cv::Mat::zeros(H0, W0, CV_16UC1);

    const bool single = (W0 <= win_w && H0 <= win_h);
    if (single) {
        // 小于窗口：右下补黑到窗口尺寸（原始域 0），整窗输出都有效，裁回原尺寸
        cv::Mat padded;
        if (W0 < win_w || H0 < win_h) {
            cv::copyMakeBorder(bgr, padded, 0, win_h - H0, 0, win_w - W0,
                               cv::BORDER_CONSTANT, cv::Scalar(0, 0, 0));
        } else {
            padded = bgr;
        }

        const float* p = nullptr;
        if (!backend.forward(padded, &p, err)) return false;

        const int C = num_classes + 1;
        for (int y = 0; y < H0; ++y) {
            ushort* lr = label.ptr<ushort>(y);
            for (int x = 0; x < W0; ++x) {
                int   best = 0;
                float bestv = -1.f;
                for (int c = 0; c < C; ++c) {
                    const float v = p[(size_t)c * win_h * win_w + (size_t)y * win_w + x];
                    if (v > bestv) { bestv = v; best = c; }
                }
                if (best > 0 && bestv >= thr_eff[best - 1]) lr[x] = (ushort)best;
            }
        }
        return true;
    }

    // 大图：滑窗。起点 0, step, ...，并保证最后一窗贴边（覆盖右/下边缘）。
    std::vector<int> ys, xs;
    auto make_starts = [](int len, int win, int st) {
        std::vector<int> v;
        const int last = len - win;
        if (last < 0) { v.push_back(0); return v; }
        for (int p = 0; p <= last; p += st) v.push_back(p);
        if (v.back() != last) v.push_back(last);
        return v;
    };
    ys = make_starts(H0, win_h, step);
    xs = make_starts(W0, win_w, step);

    // 概率累加器（全类 float + 计数），重叠处平均；内存 ≈ (C+1)*W0*H0*4 字节
    const int C = num_classes + 1;
    std::vector<cv::Mat> prob_sum(C);
    for (int c = 0; c < C; ++c)
        prob_sum[c] = cv::Mat::zeros(H0, W0, CV_32FC1);
    cv::Mat count = cv::Mat::zeros(H0, W0, CV_32FC1);

    for (int y : ys) {
        for (int x : xs) {
            const cv::Rect roi(x, y, win_w, win_h);
            const float* p = nullptr;
            if (!backend.forward(bgr(roi), &p, err)) return false;

            // 有效区 = 窗口中心去掉一圈 halo，贴图边界裁剪
            cv::Rect valid(x + halo, y + halo, win_w - 2 * halo, win_h - 2 * halo);
            valid &= cv::Rect(0, 0, W0, H0);
            if (valid.empty()) continue;

            for (int c = 0; c < C; ++c) {
                cv::Mat chw(win_h, win_w, CV_32FC1,
                            const_cast<float*>(p + (size_t)c * win_h * win_w));
                cv::Mat src = chw(valid - cv::Point(x, y));
                cv::Mat dst = prob_sum[c](valid);
                cv::add(dst, src, dst);
            }
            cv::Mat cdst = count(valid);
            cv::add(cdst, cv::Scalar(1.f), cdst);
        }
    }

    // 平均 → argmax → 逐类阈值（赢家是前景类且概率达标才保留）
    for (int y = 0; y < H0; ++y) {
        ushort* lr = label.ptr<ushort>(y);
        const float* cnt = count.ptr<float>(y);
        for (int x = 0; x < W0; ++x) {
            if (cnt[x] <= 0.f) continue;   // 理论上 halo 以内不会漏覆盖
            int   best = 0;
            float bestv = -1.f;
            for (int c = 0; c < C; ++c) {
                const float v = prob_sum[c].ptr<float>(y)[x] / cnt[x];
                if (v > bestv) { bestv = v; best = c; }
            }
            if (best > 0 && bestv >= thr_eff[best - 1]) lr[x] = (ushort)best;
        }
    }
    return true;
}

bool Model::load(const std::string& xml_path, const std::string& device,
                 int halo, int stride, std::string& err)
{
    try {
        auto model = core_.read_model(xml_path);

        ov::AnyMap config;
        const bool is_cpu = device.rfind("CPU", 0) == 0;
        if (!is_cpu && model->input().get_element_type() == ov::element::f32) {
            config[ov::hint::inference_precision.name()] = ov::element::f32;
            config[ov::hint::execution_mode.name()] = ov::hint::ExecutionMode::ACCURACY;
        }

        compiled_model_ = core_.compile_model(model, device, config);

        auto in_shape = compiled_model_.input().get_shape();
        if (in_shape.size() != 4) {
            err = "模型输入不是 4 维 NCHW 图像张量";
            return false;
        }
        input_h_ = static_cast<int>(in_shape[2]);
        input_w_ = static_cast<int>(in_shape[3]);
        if (input_h_ <= 0 || input_w_ <= 0) {
            err = "模型输入尺寸非法";
            return false;
        }

        auto out_shape = compiled_model_.output().get_shape();
        if (out_shape.size() != 4 || out_shape[1] < 2) {
            err = "模型输出不是 1xCxHxW 的多类 softmax 张量";
            return false;
        }
        num_classes_ = static_cast<int>(out_shape[1]) - 1;   // 通道 0 = 背景

        if (halo < 0 || 2 * halo >= std::min(input_w_, input_h_)) {
            err = "Halo 非法：需要 0 <= halo < 窗口尺寸/2";
            return false;
        }
        halo_   = halo;
        stride_ = (stride > 0) ? stride : input_w_;

        class_names_ = ParseClassNames(xml_path);
        if (class_names_.empty()) {
            class_names_.reserve(num_classes_);
            for (int c = 1; c <= num_classes_; ++c)
                class_names_.push_back(std::to_string(c));
        }

        infer_request_ = compiled_model_.create_infer_request();
        return true;
    } catch (const std::exception& e) {
        err = e.what();
        return false;
    } catch (...) {
        err = "模型加载时发生未知异常";
        return false;
    }
}

bool Model::infer_window(const cv::Mat& bgr, ov::Tensor& output, std::string& err)
{
    ov::Tensor input(ov::element::f32, {1, 3, (size_t)input_h_, (size_t)input_w_});
    preprocess_chw(bgr, input_w_, input_h_, input.data<float>());   // 与 mmseg 预处理逐像素一致

    try {
        infer_request_.set_input_tensor(input);
        infer_request_.infer();
        output = infer_request_.get_output_tensor();   // 引用语义，本函数内立即消费
        return true;
    } catch (const std::exception& e) {
        err = e.what();
        return false;
    } catch (...) {
        err = "推理时发生未知异常";
        return false;
    }
}

bool Model::predict(const cv::Mat& image, const std::vector<float>& thr,
                    cv::Mat& label, std::string& err)
{
    return predict_with(*this, image, thr, def_thr_, halo_, stride_, label, err);
}

bool Model::forward(const cv::Mat& bgr, const float** probs, std::string& err)
{
    if (!infer_window(bgr, last_out_, err)) return false;
    *probs = last_out_.data<float>();
    return true;
}

} // namespace seg
