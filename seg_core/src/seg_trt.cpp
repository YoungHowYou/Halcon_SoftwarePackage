/*
 * seg_trt.cpp — ResUNet34 语义分割的 TensorRT 后端（ONNX 进，engine 出）
 *
 * 为什么与 OpenVINO 后端分开：TensorRT 的序列化 engine 与"显卡型号（compute
 * capability）+ TensorRT 版本 + 精度 + 输入尺寸"强绑定，ONNX 不能直接跑，必须先
 * 编译（buildSerializedNetwork）。推理策略（Halo 滑窗 / 概率累加平均 / argmax /
 * 逐类阈值）与 OpenVINO 后端完全共用 seg::predict_with，本文件只实现"单窗口前向"。
 *
 * engine 缓存（编译成功存到 ONNX 同目录，下次有就直接加载）：
 *   <onnx 主名>.<内容指纹>_<W>x<H>_sm<CC>_<精度>_trt<主>.<次>.<修订>.engine
 *   内容指纹 = ONNX 全文件 FNV-1a 64 的低 48 位（换模型/改模型即换名，不会误用旧 engine）。
 *   命中缓存 → 反序列化直接推理；反序列化失败（换显卡 / 换 TensorRT / 文件损坏）
 *   → 自动重新编译并覆盖缓存。写盘走"临时文件 + rename"，编译中途崩溃不留半截文件。
 *
 * 依赖：编译期只要 TensorRT 头 + 导入库（nvinfer / nvonnxparser）；CUDA 运行时
 * （cudaMalloc / cudaMemcpy ...）在运行期用 LoadLibrary + GetProcAddress 取，
 * 所以构建机不必装 CUDA Toolkit。TensorRT 的 DLL 走 linker /DELAYLOAD，
 * 没装 TensorRT 的机器仍能加载本扩展包（只有这几个算子报错）。
 *
 * 线程安全：同一句柄不可并发（只有一个 IExecutionContext），由 supply 层互斥保证。
 */
#include "seg/seg.hpp"

#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include <vector>

#ifdef SEG_WITH_TENSORRT
#include <windows.h>          // LoadLibraryA / GetProcAddress（NOMINMAX 已在 seg.hpp 定义）
#include <NvInfer.h>
#include <NvOnnxParser.h>
#endif

namespace seg {
namespace {

/*===========================================================================*/
/* 与 TensorRT 无关的小工具（engine 命名 / 缓存指纹）                        */
/*===========================================================================*/

std::string ToLower(std::string s)
{
    for (char& c : s) c = (char)std::tolower((unsigned char)c);
    return s;
}

std::string ToUpper(std::string s)
{
    for (char& c : s) c = (char)std::toupper((unsigned char)c);
    return s;
}

bool FileExists(const std::string& path)
{
    std::error_code ec;
    return std::filesystem::is_regular_file(std::filesystem::u8path(path), ec);
}

std::string DirOf(const std::string& path)
{
    const auto slash = path.find_last_of("/\\");
    return (slash == std::string::npos) ? std::string() : path.substr(0, slash + 1);
}

std::string StemOf(const std::string& path)
{
    const auto slash = path.find_last_of("/\\");
    std::string name = (slash == std::string::npos) ? path : path.substr(slash + 1);
    const auto dot = name.find_last_of('.');
    if (dot != std::string::npos && dot > 0) name.resize(dot);
    return name;
}

/* ONNX 全文件 FNV-1a 64（内容指纹：换模型即换 engine 名，不做安全用途）*/
bool Fnv1a64File(const std::string& path, uint64_t& hash, uint64_t& size, std::string& err)
{
    std::FILE* f = std::fopen(path.c_str(), "rb");
    if (f == nullptr) {
        err = "打不开 ONNX 文件：" + path;
        return false;
    }
    uint64_t h = 0xcbf29ce484222325ull;
    size = 0;
    std::vector<unsigned char> buf(1 << 20);
    for (;;) {
        const size_t n = std::fread(buf.data(), 1, buf.size(), f);
        for (size_t i = 0; i < n; ++i) {
            h ^= buf[i];
            h *= 0x100000001b3ull;
        }
        size += n;
        if (n < buf.size()) break;
    }
    const bool bad = std::ferror(f) != 0;
    std::fclose(f);
    if (bad) {
        err = "读 ONNX 文件失败：" + path;
        return false;
    }
    hash = h;
    return true;
}

/* '使用设备' → GPU 序号：'GPU' / 'GPU:0' / 'CUDA:1' / '0'。
 * TensorRT 只能在 NVIDIA GPU 上跑，CPU / NPU 直接拒绝（别让用户以为能跑）。 */
bool ParseTrtDevice(const std::string& device, int& index, std::string& err)
{
    const std::string d = ToLower(device);
    if (d.empty()) {
        err = "'使用设备' 为空（TensorRT 只支持 GPU，写 'GPU' 或 'GPU:0'）";
        return false;
    }
    if (d.rfind("cpu", 0) == 0 || d.rfind("npu", 0) == 0) {
        err = "TensorRT 只支持 GPU，'使用设备' 不能是 '" + device + "'";
        return false;
    }
    const auto colon = d.find(':');
    if (colon == std::string::npos) {
        index = 0;
        return true;
    }
    const std::string num = d.substr(colon + 1);
    if (num.empty() || num.find_first_not_of("0123456789") != std::string::npos) {
        err = "'使用设备' 的 GPU 序号不合法：" + device;
        return false;
    }
    index = std::stoi(num);
    return true;
}

#ifdef SEG_WITH_TENSORRT

/*===========================================================================*/
/* CUDA 运行时（动态加载：构建机不需要 CUDA Toolkit 的头与导入库）           */
/*===========================================================================*/
enum : int { kCudaMemcpyHostToDevice = 1, kCudaMemcpyDeviceToHost = 2 };
enum : int { kCudaDevAttrCcMajor = 75, kCudaDevAttrCcMinor = 76 };   /* cudaDeviceAttr 稳定值 */

class Cudart {
public:
    using GetCountFn  = int (*)(int*);
    using SetDeviceFn = int (*)(int);
    using GetAttrFn   = int (*)(int*, int, int);
    using MallocFn    = int (*)(void**, size_t);
    using FreeFn      = int (*)(void*);
    using MemcpyFn    = int (*)(void*, const void*, size_t, int);
    using ErrorStrFn  = const char* (*)(int);

    static Cudart& Get()
    {
        static Cudart inst;
        return inst;
    }
    bool ok() const { return ok_; }
    const std::string& error() const { return err_; }

    GetCountFn  get_count   = nullptr;
    SetDeviceFn set_device  = nullptr;
    GetAttrFn   get_attr    = nullptr;
    MallocFn    malloc_dev  = nullptr;
    FreeFn      free_dev    = nullptr;
    MemcpyFn    memcpy_kind = nullptr;
    ErrorStrFn  error_str   = nullptr;

    std::string LastError(int code) const
    {
        if (error_str != nullptr) {
            const char* s = error_str(code);
            if (s != nullptr && *s != '\0') return s;
        }
        char buf[32];
        std::snprintf(buf, sizeof(buf), "cudaError %d", code);
        return buf;
    }

private:
    Cudart()
    {
        /* 后缀随 CUDA 主版本变：cudart64_12.dll / _13 / _11 ... 逐个试，
         * 谁先加载成功用谁（TensorRT 本身也依赖它，装了 TRT 就一定有）。 */
        static const char* kCandidates[] = {
            "cudart64_13.dll", "cudart64_12.dll", "cudart64_11.dll", "cudart64_10.dll"};
        HMODULE mod = nullptr;
        for (const char* name : kCandidates) {
            mod = ::LoadLibraryA(name);
            if (mod != nullptr) break;
        }
        if (mod == nullptr) {
            err_ = "找不到 CUDA 运行时（cudart64_*.dll）——TensorRT 需要它，请安装 CUDA 或 TensorRT";
            return;
        }
        get_count   = (GetCountFn)::GetProcAddress(mod, "cudaGetDeviceCount");
        set_device  = (SetDeviceFn)::GetProcAddress(mod, "cudaSetDevice");
        get_attr    = (GetAttrFn)::GetProcAddress(mod, "cudaDeviceGetAttribute");
        malloc_dev  = (MallocFn)::GetProcAddress(mod, "cudaMalloc");
        free_dev    = (FreeFn)::GetProcAddress(mod, "cudaFree");
        memcpy_kind = (MemcpyFn)::GetProcAddress(mod, "cudaMemcpy");
        error_str   = (ErrorStrFn)::GetProcAddress(mod, "cudaGetErrorString");
        ok_ = get_count != nullptr && set_device != nullptr && malloc_dev != nullptr &&
              free_dev != nullptr && memcpy_kind != nullptr;
        if (!ok_) err_ = "CUDA 运行时缺少必需的导出函数（cudaMalloc / cudaMemcpy 等）";
    }

    bool ok_ = false;
    std::string err_;
};

/*---------------------------------------------------------------------------
 * delay-load 探测
 *
 * TensorRT 的 DLL 是 linker /DELAYLOAD 的：**进程加载本扩展包时完全不碰它**，
 * 直到第一次调用它的导入函数才真正 LoadLibrary。这正是"没装 TensorRT 的机器
 * 也能加载扩展包"的原因。
 *
 * 但 delay-load 失败时 MSVC 抛的是 **SEH 异常**（delayimp 的 VcppException，
 * 代码 0xC06D007F；ExceptionInformation[0] = 126 缺 DLL / 127 缺导出符号），
 * 不是 C++ 异常 ⇒ supply 层的 catch(...) 捕不到，异常会穿出去把 HDevelop 打挂。
 * 所以这里主动调一次只读的版本查询函数，用 __try/__except 接住：
 *   - 返回 >= 0  ⇒ DLL 能加载且符号能解析，后续调用不会再触发延迟加载失败
 *   - 返回 -1    ⇒ 用 delay_err 区分"没装"和"版本不对"，给出可操作的提示
 *
 * 注意：__try 所在函数不能有需要析构的局部对象（MSVC C2712），故纯 int 出入。
 *-------------------------------------------------------------------------*/
enum TrtProbeKind { kProbeInfer = 0, kProbeOnnxParser = 1 };

/* SEH 过滤函数：只接手 delay-load 的 VcppException，其它异常继续上抛。
 * 码字布局实测为 0xC06D0000 | Win32 错误码（低 16 位）：
 *   0xC06D007E = 126 ERROR_MOD_NOT_FOUND   → PATH 里没有这个 DLL
 *   0xC06D007F = 127 ERROR_PROC_NOT_FOUND  → DLL 在但缺导出符号（版本不对）
 * 注意 ExceptionInformation[0] 是空的（delayimp 调 RaiseException 时传 0 个参数），
 * 错误码只能从异常码本身取。*/
static int FilterDelayLoadFailure(unsigned code, PEXCEPTION_POINTERS, int *delay_err) noexcept
{
    if ((code & 0xFFFF0000u) != 0xC06D0000u) return EXCEPTION_CONTINUE_SEARCH;
    if (delay_err != nullptr) *delay_err = (int)(code & 0xFFFFu);
    return EXCEPTION_EXECUTE_HANDLER;
}

static int ProbeTrtSymbol(int kind, int *delay_err) noexcept
{
    int value = -1;
    __try
    {
        value = (kind == kProbeInfer) ? getInferLibVersion() : getNvOnnxParserVersion();
    }
    __except (FilterDelayLoadFailure(GetExceptionCode(), GetExceptionInformation(), delay_err))
    {
        value = -1;
    }
    return value;
}

/* TensorRT 的 DLL 用 linker /DELAYLOAD 链接：先确认它真的能用（能加载 + 能解析符号），
 * 再调 API。这样没装 TensorRT 的机器加载扩展包时不会整包加载失败。 */
bool EnsureTensorRtLoaded(std::string& err)
{
    const std::string want = std::string("TensorRT ") + std::to_string(NV_TENSORRT_MAJOR) + "." +
                             std::to_string(NV_TENSORRT_MINOR) + "." +
                             std::to_string(NV_TENSORRT_PATCH);

    int delay_err = 0;
    const int infer_ver = ProbeTrtSymbol(kProbeInfer, &delay_err);
    if (infer_ver < 0)
    {
        if (delay_err == 126)
        {
            err = "找不到 TensorRT 运行时 nvinfer_*.dll（本包按 " + want +
                  " 编译）——请把该版本 TensorRT 的 bin 目录加进 PATH";
        }
        else if (delay_err == 127)
        {
            err = "PATH 里的 nvinfer_*.dll 与 " + want +
                  " 不匹配（缺少导出符号）——现场可能装的是别的 TensorRT 版本";
        }
        else
        {
            err = "TensorRT 运行时 nvinfer_*.dll 加载失败（本包按 " + want + " 编译）";
        }
        return false;
    }

    delay_err = 0;
    if (ProbeTrtSymbol(kProbeOnnxParser, &delay_err) < 0)
    {
        err = (delay_err == 126)
                  ? "找不到 TensorRT 的 ONNX 解析器 nvonnxparser_*.dll（在 TensorRT 的 bin/ 下，请加进 PATH）"
                  : "PATH 里的 nvonnxparser_*.dll 与 " + want + " 不匹配（缺少导出符号）";
        return false;
    }

    /* 大版本必须一致：TensorRT 的 ABI 不跨大版本兼容，混跑会得到错误结果 */
    if (infer_ver / 10000 != NV_TENSORRT_MAJOR)
    {
        err = "TensorRT 运行时是 " + std::to_string(infer_ver / 10000) + ".x，本包编译用的是 " +
              want + "（大版本必须一致），请换成同版本 TensorRT";
        return false;
    }
    return true;
}

/* TensorRT 日志：只留最后一条 warning/error，失败时当错误文本给用户 */
class TrtLogger : public nvinfer1::ILogger {
public:
    void log(Severity severity, const char* msg) noexcept override
    {
        if (msg == nullptr) return;
        if (severity <= Severity::kWARNING) last_ = msg;
    }
    const std::string& last() const { return last_; }
    void clear() { last_.clear(); }

private:
    std::string last_;
};

template <typename T>
void Release(T*& p)
{
    if (p != nullptr) {
        delete p;
        p = nullptr;
    }
}

int OutputChannels(const nvinfer1::Dims& d)
{
    return (d.nbDims == 4 && d.d[1] > 0) ? (int)d.d[1] : 0;
}

/*---------------------------------------------------------------------------
 * engine 编译前的前置检查：本机显卡 SM 对应的 builder resource 在不在
 *
 * TensorRT 的 IBuilder 会**按名字动态加载** nvinfer_builder_resource_sm<CC>_<主版本>.dll，
 * 而且 **PTX 版本不兜底**（实测：删掉 sm89 → 报 "Unable to load library: …
 *  nvinfer_builder_resource_sm89_11.dll: 126"）。这是"换了台机器就编不出 engine"
 * 的真凶，而原始报错完全看不出是缺文件。这里提前查一次，把文件名和 SM 直接给出来。
 *-------------------------------------------------------------------------*/
bool CheckBuilderResource(int sm, std::string& err)
{
    char name[96];
    std::snprintf(name, sizeof(name), "nvinfer_builder_resource_sm%d_%d.dll", sm,
                  NV_TENSORRT_MAJOR);
    if (::LoadLibraryA(name) != nullptr) return true;   // 已在 PATH 或已加载
    err = "缺少 " + std::string(name) + "（本机显卡计算能力 SM=" + std::to_string(sm) +
          "，engine 编译必须用它，PTX 不能替代）——请从 bin\\tensorrt 补齐该 SM 的"
          " builder resource，或把已编好的 .engine 放到 ONNX 同目录";
    return false;
}

#endif /* SEG_WITH_TENSORRT */

} // namespace

/*===========================================================================*/
/* TrtModel::Impl                                                            */
/*===========================================================================*/
struct TrtModel::Impl {
    /* 两个分支共用的"模型常量"（stub 分支里加载必然失败，这些值保持默认）*/
    int input_w_       = 0;
    int input_h_       = 0;
    int num_classes_   = 0;
    int halo_          = 32;
    int stride_        = 512;
    bool engine_built_ = false;    /* true = 本次加载时新编译 */
    std::string engine_file_;      /* 实际使用的 engine 路径 */
    std::vector<std::string> class_names_;
    std::vector<float>       def_thr_;

#ifdef SEG_WITH_TENSORRT
    TrtLogger logger;
    nvinfer1::IRuntime*          runtime = nullptr;
    nvinfer1::ICudaEngine*       engine  = nullptr;
    nvinfer1::IExecutionContext* ctx     = nullptr;

    std::string input_name;
    std::string output_name;
    bool output_half = false;   /* FP16 引擎可能把输出降成 half，读的时候转 float */
    bool dynamic_in  = false;   /* 动态 batch/尺寸：推理前要 setInputShape */

    void*  dev_in        = nullptr;
    void*  dev_out       = nullptr;
    size_t dev_in_bytes  = 0;
    size_t dev_out_bytes = 0;
    size_t out_elems     = 0;
    std::vector<float>         host_in;        /* 3*H*W */
    std::vector<float>         host_out;       /* C*H*W */
    std::vector<unsigned char> host_out_raw;   /* 按引擎输出类型原样 */

    ~Impl()
    {
        Release(ctx);
        Release(engine);
        Release(runtime);
        Cudart& cu = Cudart::Get();
        if (cu.ok()) {
            if (dev_in != nullptr)  cu.free_dev(dev_in);
            if (dev_out != nullptr) cu.free_dev(dev_out);
        }
        dev_in = dev_out = nullptr;
    }

    /* engine 文件名的"尾段"：显卡计算能力 + 精度 + TensorRT 版本 */
    static std::string EngineTail(const std::string& precision, int cc_major, int cc_minor)
    {
        char buf[96];
        std::snprintf(buf, sizeof(buf), "_sm%d%d_%s_trt%d.%d.%d.engine", cc_major, cc_minor,
                      precision.c_str(), NV_TENSORRT_MAJOR, NV_TENSORRT_MINOR,
                      NV_TENSORRT_PATCH);
        return buf;
    }

    static std::string HashText(uint64_t hash)
    {
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%012llx",
                      (unsigned long long)(hash & 0xffffffffffffull));
        return buf;
    }

    /* engine 文件名：<onnx 主名>.<内容指纹>_<W>x<H>_<尾段> */
    static std::string EngineName(const std::string& onnx_path, uint64_t hash,
                                  int w, int h, const std::string& precision,
                                  int cc_major, int cc_minor)
    {
        char mid[48];
        std::snprintf(mid, sizeof(mid), "%dx%d", w, h);
        return DirOf(onnx_path) + StemOf(onnx_path) + "." + HashText(hash) + "_" + mid +
               EngineTail(precision, cc_major, cc_minor);
    }

    /* 缓存查找：静态模型加载前不知道 W/H，按"主名 + 指纹 + 尾段"匹配目录里的 engine */
    static std::string FindCachedEngine(const std::string& onnx_path, uint64_t hash,
                                        const std::string& precision, int cc_major,
                                        int cc_minor)
    {
        const std::string dir  = DirOf(onnx_path);
        const std::string head = StemOf(onnx_path) + "." + HashText(hash) + "_";
        const std::string tail = EngineTail(precision, cc_major, cc_minor);

        std::error_code ec;
        const auto root = std::filesystem::u8path(dir.empty() ? std::string(".") : dir);
        for (auto it = std::filesystem::directory_iterator(root, ec);
             !ec && it != std::filesystem::directory_iterator(); it.increment(ec)) {
            if (!it->is_regular_file()) continue;
            const std::string name = it->path().filename().u8string();
            if (name.size() <= head.size() + tail.size()) continue;
            if (name.compare(0, head.size(), head) != 0) continue;
            if (name.compare(name.size() - tail.size(), tail.size(), tail) != 0) continue;
            return it->path().u8string();
        }
        return std::string();
    }

    /* ---- 编译 ONNX → 序列化 engine ---- */
    bool Build(const std::string& onnx_path, const TrtOptions& opt,
               std::vector<char>& serialized, std::string& err)
    {
        logger.clear();
        nvinfer1::IBuilder*           builder = nvinfer1::createInferBuilder(logger);
        nvinfer1::INetworkDefinition* network =
            builder != nullptr ? builder->createNetworkV2(0U) : nullptr;
        nvonnxparser::IParser*        parser =
            network != nullptr ? nvonnxparser::createParser(*network, logger) : nullptr;
        nvinfer1::IBuilderConfig*     config =
            builder != nullptr ? builder->createBuilderConfig() : nullptr;

        bool ok = false;
        do {
            if (builder == nullptr) {
                err = "createInferBuilder 失败";
                break;
            }
            if (network == nullptr || parser == nullptr || config == nullptr) {
                err = "TensorRT 对象创建失败" + (logger.last().empty() ? "" : "：" + logger.last());
                break;
            }
            if (!parser->parseFromFile(onnx_path.c_str(),
                                       (int)nvinfer1::ILogger::Severity::kWARNING)) {
                std::string detail;
                for (int i = 0; i < parser->getNbErrors(); ++i) {
                    const char* d = parser->getError(i)->desc();
                    if (d != nullptr) {
                        if (!detail.empty()) detail += " | ";
                        detail += d;
                    }
                }
                if (detail.empty()) detail = logger.last();
                err = "ONNX 解析失败：" + (detail.empty() ? std::string("未知原因") : detail);
                break;
            }

            /* 输入形状：静态尺寸优先用 ONNX 里的；动态尺寸必须由调用方给 '宽'/'高' */
            nvinfer1::ITensor* input = network->getInput(0);
            if (input == nullptr) { err = "ONNX 里没有输入张量"; break; }
            const nvinfer1::Dims dims = input->getDimensions();
            if (dims.nbDims != 4) { err = "模型输入不是 4 维 NCHW 图像张量"; break; }

            const int n = dims.d[0] > 0 ? (int)dims.d[0] : 1;
            const int c = dims.d[1] > 0 ? (int)dims.d[1] : 3;
            const int h = dims.d[2] > 0 ? (int)dims.d[2] : opt.input_height;
            const int w = dims.d[3] > 0 ? (int)dims.d[3] : opt.input_width;
            if (h <= 0 || w <= 0) {
                err = "ONNX 的输入尺寸是动态的，必须用字典键 '宽' / '高' 指定编译尺寸";
                break;
            }
            if (c != 3) { err = "模型输入通道数不是 3（本算子按 BGR 三通道送图）"; break; }
            input_w_  = w;
            input_h_  = h;
            dynamic_in = (dims.d[0] <= 0 || dims.d[2] <= 0 || dims.d[3] <= 0);

            if (dynamic_in) {
                nvinfer1::IOptimizationProfile* prof = builder->createOptimizationProfile();
                if (prof == nullptr) { err = "createOptimizationProfile 失败"; break; }
                const nvinfer1::Dims4 shape{n, c, h, w};
                prof->setDimensions(input->getName(), nvinfer1::OptProfileSelector::kMIN, shape);
                prof->setDimensions(input->getName(), nvinfer1::OptProfileSelector::kOPT, shape);
                prof->setDimensions(input->getName(), nvinfer1::OptProfileSelector::kMAX, shape);
                if (config->addOptimizationProfile(prof) < 0) {
                    err = "addOptimizationProfile 失败";
                    break;
                }
            }

            /* 精度：FP16/INT8 走 builder flag（TensorRT 10 及以前）；TensorRT 11 起
             * kFP16 / kINT8 标志被移除，精度改由网络里的张量类型决定（strongly typed），
             * 所以这里只接受 FP32，非 FP32 的模型请先在导出侧转精度。 */
            const std::string precision = ToUpper(opt.precision.empty() ? "FP32" : opt.precision);
#if NV_TENSORRT_MAJOR < 11
            if (precision == "FP16") {
                if (!builder->platformHasFastFp16()) {
                    err = "本机 GPU 不支持 FP16 快速实现，请把 '精度' 改成 'FP32'";
                    break;
                }
                config->setFlag(nvinfer1::BuilderFlag::kFP16);
            } else if (precision == "INT8") {
                if (!builder->platformHasFastInt8()) {
                    err = "本机 GPU 不支持 INT8 快速实现，请把 '精度' 改成 'FP32' 或 'FP16'";
                    break;
                }
                config->setFlag(nvinfer1::BuilderFlag::kINT8);
                if (builder->platformHasFastFp16()) config->setFlag(nvinfer1::BuilderFlag::kFP16);
            } else if (precision != "FP32") {
                err = "'精度' 只能是 FP32 / FP16 / INT8，收到 '" + opt.precision + "'";
                break;
            }
#else
            if (precision != "FP32") {
                err = "本机 TensorRT " + std::to_string(NV_TENSORRT_MAJOR) +
                      " 起不再有 FP16/INT8 的 builder flag（精度由网络张量类型决定），"
                      "请把 '精度' 设为 'FP32' 或改用已在导出侧转好精度的 ONNX";
                break;
            }
#endif

            const size_t workspace = (size_t)std::max(1, opt.workspace_mb) * (size_t)(1 << 20);
            config->setMemoryPoolLimit(nvinfer1::MemoryPoolType::kWORKSPACE, workspace);

            nvinfer1::IHostMemory* mem = builder->buildSerializedNetwork(*network, *config);
            if (mem == nullptr) {
                err = "engine 编译失败" + (logger.last().empty() ? "" : "：" + logger.last());
                break;
            }
            serialized.assign((const char*)mem->data(), (const char*)mem->data() + mem->size());
            Release(mem);
            ok = !serialized.empty();
            if (!ok) err = "engine 编译结果为空";
        } while (false);

        Release(config);
        Release(parser);
        Release(network);
        Release(builder);
        return ok;
    }

    /* ---- 反序列化 + 绑定 I/O ---- */
    bool Activate(const std::vector<char>& serialized, int fallback_w, int fallback_h,
                  std::string& err)
    {
        logger.clear();
        runtime = nvinfer1::createInferRuntime(logger);
        if (runtime == nullptr) {
            err = "createInferRuntime 失败" + (logger.last().empty() ? "" : "：" + logger.last());
            return false;
        }
        engine = runtime->deserializeCudaEngine(serialized.data(), serialized.size());
        if (engine == nullptr) {
            err = "engine 反序列化失败（与本机 GPU / TensorRT 版本不匹配）";
            if (!logger.last().empty()) err += "：" + logger.last();
            return false;
        }
        ctx = engine->createExecutionContext();
        if (ctx == nullptr) { err = "createExecutionContext 失败"; return false; }

        /* I/O：第一个 kINPUT 当图像输入、第一个 kOUTPUT 当概率输出 */
        const int nb = engine->getNbIOTensors();
        for (int i = 0; i < nb; ++i) {
            const char* name = engine->getIOTensorName(i);
            if (name == nullptr) continue;
            const auto mode = engine->getTensorIOMode(name);
            if (mode == nvinfer1::TensorIOMode::kINPUT && input_name.empty())   input_name = name;
            if (mode == nvinfer1::TensorIOMode::kOUTPUT && output_name.empty()) output_name = name;
        }
        if (input_name.empty() || output_name.empty()) {
            err = "engine 里找不到图像输入 / 概率输出张量";
            return false;
        }
        if (engine->getTensorDataType(input_name.c_str()) != nvinfer1::DataType::kFLOAT) {
            err = "模型输入张量不是 float32（本算子按 FP32 NCHW 送图）";
            return false;
        }
        const auto out_type = engine->getTensorDataType(output_name.c_str());
        if (out_type != nvinfer1::DataType::kFLOAT && out_type != nvinfer1::DataType::kHALF) {
            err = "模型输出张量既不是 float32 也不是 float16";
            return false;
        }
        output_half = (out_type == nvinfer1::DataType::kHALF);

        /* 输入尺寸：静态引擎从 engine 里读（缓存加载时编译期尺寸不会自己出现）；
         * 动态形状则用调用方给的 '宽'/'高'（编译时 min=opt=max，运行期尺寸一致）*/
        const nvinfer1::Dims in_dims = engine->getTensorShape(input_name.c_str());
        dynamic_in = (in_dims.nbDims != 4) ||
                     (in_dims.d[2] <= 0 || in_dims.d[3] <= 0);
        if (!dynamic_in) {
            input_h_ = (int)in_dims.d[2];
            input_w_ = (int)in_dims.d[3];
        }
        if (input_w_ <= 0) input_w_ = fallback_w;
        if (input_h_ <= 0) input_h_ = fallback_h;
        if (input_w_ <= 0 || input_h_ <= 0) {
            err = "engine 的输入尺寸是动态的，加载缓存时必须用字典键 '宽' / '高' 指定尺寸";
            return false;
        }

        const int channels = OutputChannels(engine->getTensorShape(output_name.c_str()));
        if (channels < 2) {
            err = "模型输出不是 1xCxHxW 的多类 softmax 张量";
            return false;
        }
        num_classes_ = channels - 1;

        /* 设备缓冲 */
        Cudart& cu = Cudart::Get();
        if (!cu.ok()) { err = cu.error(); return false; }

        host_in.assign((size_t)3 * input_w_ * input_h_, 0.f);
        out_elems     = (size_t)channels * input_w_ * input_h_;
        dev_in_bytes  = host_in.size() * sizeof(float);
        dev_out_bytes = out_elems * (output_half ? sizeof(uint16_t) : sizeof(float));
        host_out_raw.assign(dev_out_bytes, 0);
        host_out.assign(out_elems, 0.f);

        int rc = cu.malloc_dev(&dev_in, dev_in_bytes);
        if (rc != 0) { err = "cudaMalloc(输入) 失败：" + cu.LastError(rc); return false; }
        rc = cu.malloc_dev(&dev_out, dev_out_bytes);
        if (rc != 0) { err = "cudaMalloc(输出) 失败：" + cu.LastError(rc); return false; }

        if (dynamic_in) {
            const nvinfer1::Dims4 shape{1, 3, input_h_, input_w_};
            if (!ctx->setInputShape(input_name.c_str(), shape)) {
                err = "setInputShape 失败（编译时的优化尺寸与本次输入不符）";
                return false;
            }
        }
        if (!ctx->setTensorAddress(input_name.c_str(), dev_in)) {
            err = "setTensorAddress(输入) 失败";
            return false;
        }
        if (!ctx->setTensorAddress(output_name.c_str(), dev_out)) {
            err = "setTensorAddress(输出) 失败";
            return false;
        }
        return true;
    }

    bool Infer(const cv::Mat& bgr, const float** probs, std::string& err)
    {
        if (ctx == nullptr) { err = "模型未加载"; return false; }
        Cudart& cu = Cudart::Get();
        preprocess_chw(bgr, input_w_, input_h_, host_in.data());

        int rc = cu.memcpy_kind(dev_in, host_in.data(), dev_in_bytes, kCudaMemcpyHostToDevice);
        if (rc != 0) { err = "cudaMemcpy(输入 H2D) 失败：" + cu.LastError(rc); return false; }

        if (!ctx->enqueueV3(nullptr)) {
            err = "enqueueV3 推理失败";
            if (!logger.last().empty()) err += "：" + logger.last();
            return false;
        }

        rc = cu.memcpy_kind(host_out_raw.data(), dev_out, dev_out_bytes, kCudaMemcpyDeviceToHost);
        if (rc != 0) { err = "cudaMemcpy(输出 D2H) 失败：" + cu.LastError(rc); return false; }

        if (output_half) {
            const uint16_t* src = (const uint16_t*)host_out_raw.data();
            for (size_t i = 0; i < out_elems; ++i) host_out[i] = HalfToFloat(src[i]);
        } else {
            std::memcpy(host_out.data(), host_out_raw.data(), dev_out_bytes);
        }
        *probs = host_out.data();
        return true;
    }

    /* IEEE 754 binary16 → binary32 */
    static float HalfToFloat(uint16_t h)
    {
        const uint32_t sign = (uint32_t)(h & 0x8000u) << 16;
        uint32_t exp  = (h >> 10) & 0x1fu;
        uint32_t mant = h & 0x3ffu;
        uint32_t bits = 0;
        if (exp == 0) {
            if (mant == 0) {
                bits = sign;                                   /* ±0 */
            } else {                                           /* 次正规数：规格化 */
                exp = 127 - 15 + 1;
                while ((mant & 0x400u) == 0) { mant <<= 1; --exp; }
                mant &= 0x3ffu;
                bits = sign | (exp << 23) | (mant << 13);
            }
        } else if (exp == 0x1fu) {
            bits = sign | 0x7f800000u | (mant << 13);           /* inf / nan */
        } else {
            bits = sign | ((exp + 127 - 15) << 23) | (mant << 13);
        }
        float f;
        std::memcpy(&f, &bits, sizeof(f));
        return f;
    }
#endif /* SEG_WITH_TENSORRT */
};

/*===========================================================================*/
/* TrtModel 公开接口                                                          */
/*===========================================================================*/
TrtModel::TrtModel() : impl_(new Impl()) {}
TrtModel::~TrtModel() = default;

int TrtModel::input_width()  const { return impl_->input_w_; }
int TrtModel::input_height() const { return impl_->input_h_; }
int TrtModel::num_classes()  const { return impl_->num_classes_; }
int TrtModel::halo()         const { return impl_->halo_; }
int TrtModel::stride()       const { return impl_->stride_; }
const std::vector<std::string>& TrtModel::class_names() const { return impl_->class_names_; }
const std::string& TrtModel::engine_file() const { return impl_->engine_file_; }
bool TrtModel::engine_built() const { return impl_->engine_built_; }

void TrtModel::set_default_thresholds(std::vector<float> thr) { impl_->def_thr_ = std::move(thr); }
const std::vector<float>& TrtModel::default_thresholds() const { return impl_->def_thr_; }

bool TrtModel::predict(const cv::Mat& image, const std::vector<float>& thr,
                       cv::Mat& label, std::string& err)
{
    return predict_with(*this, image, thr, impl_->def_thr_, impl_->halo_, impl_->stride_,
                        label, err);
}

bool TrtModel::forward(const cv::Mat& bgr, const float** probs, std::string& err)
{
#ifdef SEG_WITH_TENSORRT
    return impl_->Infer(bgr, probs, err);
#else
    (void)bgr;
    (void)probs;
    err = "本包构建时未启用 TensorRT 支持";
    return false;
#endif
}

bool TrtModel::load(const std::string& onnx_path, const std::string& device,
                    const TrtOptions& opt, int halo, int stride, std::string& err)
{
#ifdef SEG_WITH_TENSORRT
    if (!EnsureTensorRtLoaded(err)) return false;

    int device_index = 0;
    if (!ParseTrtDevice(device, device_index, err)) return false;

    Cudart& cu = Cudart::Get();
    if (!cu.ok()) { err = cu.error(); return false; }

    int count = 0;
    if (cu.get_count(&count) != 0 || count <= 0) {
        err = "本机没有可见的 NVIDIA GPU（或驱动不可用）";
        return false;
    }
    if (device_index < 0 || device_index >= count) {
        err = "'使用设备' 的 GPU 序号越界：本机只有 0.." + std::to_string(count - 1);
        return false;
    }
    if (cu.set_device(device_index) != 0) {
        err = "cudaSetDevice 失败：GPU " + std::to_string(device_index) + " 不可用";
        return false;
    }

    /* 缓存指纹：ONNX 内容 + 显卡 compute capability + 精度 + 编译尺寸 + TRT 版本 */
    uint64_t hash = 0, size = 0;
    if (!Fnv1a64File(onnx_path, hash, size, err)) return false;
    if (size == 0) { err = "ONNX 文件为空：" + onnx_path; return false; }

    int cc_major = 0, cc_minor = 0;
    if (cu.get_attr != nullptr) {
        if (cu.get_attr(&cc_major, kCudaDevAttrCcMajor, device_index) != 0) cc_major = 0;
        if (cu.get_attr(&cc_minor, kCudaDevAttrCcMinor, device_index) != 0) cc_minor = 0;
    }

    const std::string precision = ToUpper(opt.precision.empty() ? "FP32" : opt.precision);
    const bool explicit_path = !opt.engine_path.empty();

    /* 1. 找缓存：显式路径优先，否则按"主名 + 内容指纹 + 显卡 + 精度 + TRT 版本"扫目录 */
    std::string engine_path;
    if (explicit_path) {
        engine_path = opt.engine_path;
    } else if (!opt.force_rebuild) {
        engine_path = Impl::FindCachedEngine(onnx_path, hash, precision, cc_major, cc_minor);
    }

    std::vector<char> serialized;
    bool loaded_from_cache = false;
    if (!opt.force_rebuild && !engine_path.empty() && FileExists(engine_path)) {
        std::FILE* f = std::fopen(engine_path.c_str(), "rb");
        if (f != nullptr) {
            std::fseek(f, 0, SEEK_END);
            const long n = std::ftell(f);
            std::fseek(f, 0, SEEK_SET);
            if (n > 0) {
                serialized.resize((size_t)n);
                if (std::fread(serialized.data(), 1, (size_t)n, f) != (size_t)n)
                    serialized.clear();
            }
            std::fclose(f);
        }
        if (!serialized.empty() && impl_->Activate(serialized, opt.input_width, opt.input_height, err)) {
            loaded_from_cache    = true;
            impl_->engine_file_  = engine_path;
            impl_->engine_built_ = false;
        } else {
            /* 缓存与本机不匹配（换显卡 / 换 TensorRT / 文件损坏）→ 重新编译 */
            impl_ = std::unique_ptr<Impl>(new Impl());
            serialized.clear();
            err.clear();
        }
    }

    /* 2. 没命中缓存就编译，编完按真实尺寸定名并落盘（临时文件 + rename） */
    if (!loaded_from_cache) {
        // 编译必须加载与显卡 SM 精确匹配的 builder resource（PTX 不兜底）：
        // 先查一次，缺文件时直接报出文件名，而不是只给 TensorRT 的晦涩错误
        const int sm = cc_major * 10 + cc_minor;
        if (sm > 0 && !CheckBuilderResource(sm, err)) return false;

        if (!impl_->Build(onnx_path, opt, serialized, err)) return false;

        if (!explicit_path) {
            engine_path = Impl::EngineName(onnx_path, hash, impl_->input_w_, impl_->input_h_,
                                           precision, cc_major, cc_minor);
        }
        if (!impl_->Activate(serialized, opt.input_width, opt.input_height, err)) return false;
        impl_->engine_file_  = engine_path;
        impl_->engine_built_ = true;

        const std::string tmp = engine_path + ".tmp";
        std::FILE* f = std::fopen(tmp.c_str(), "wb");
        if (f != nullptr) {
            const size_t wrote = std::fwrite(serialized.data(), 1, serialized.size(), f);
            std::fclose(f);
            std::error_code ec;
            if (wrote == serialized.size()) {
                std::filesystem::rename(std::filesystem::u8path(tmp),
                                        std::filesystem::u8path(engine_path), ec);
            }
            if (ec) std::filesystem::remove(std::filesystem::u8path(tmp), ec);
        }
    }

    /* 3. halo/stride 固化 + 类别名（同 OpenVINO 后端：优先 metadata.yaml 的 class_names）*/
    if (halo < 0 || halo >= std::min(impl_->input_w_, impl_->input_h_)) {
        err = "Halo 非法：需要 0 <= halo < 窗口尺寸（halo 为四边合计宽度，每侧内缩 halo/2）";
        return false;
    }
    impl_->halo_   = halo;
    // 步长默认 512，上限 = 窗口减去 halo（有效区宽度；再大相邻有效区之间就会留缝，
    // 缝里没有窗口贡献 → 标签掉成背景）；超限夹紧（同 OpenVINO 后端）
    {
        const int stride_cap =
            std::max(1, std::min(impl_->input_w_, impl_->input_h_) - halo);
        impl_->stride_ = (stride > 0) ? std::min(stride, stride_cap) : stride_cap;
    }

    impl_->class_names_ = read_class_names(onnx_path);
    if (impl_->class_names_.empty()) {
        impl_->class_names_.reserve((size_t)impl_->num_classes_);
        for (int c = 1; c <= impl_->num_classes_; ++c)
            impl_->class_names_.push_back(std::to_string(c));
    }
    return true;
#else
    (void)onnx_path;
    (void)device;
    (void)opt;
    (void)halo;
    (void)stride;
    err = "本包构建时未启用 TensorRT 支持（cmake -DSEG_WITH_TENSORRT=ON "
          "-DTENSORRT_ROOT=<TensorRT 目录>）";
    return false;
#endif
}

} // namespace seg
