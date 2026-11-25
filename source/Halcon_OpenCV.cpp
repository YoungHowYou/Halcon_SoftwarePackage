/*=============================================================================
 * Halcon_OpenCV.cpp — HALCON OpenCV & exiv2 Extension Operators
 * 从 Halcon_YouloBe 迁移的非 OpenVINO 功能
 *
 * 涵盖算子:
 *   remap, PNGIn, PNGOut,
 *   add_roi, mul_roi, sub_B_roi, div_B_roi, div_A_roi, sub_A_roi,
 *   CLAHE_image, write_image_exif,
 *   cv_orb_detect, cv_akaze_detect, cv_sift_detect, cv_bf_knn_match,
 *   cv_estimate_affine_partial2d, cv_estimate_rigid_2d
 *===========================================================================*/

#if defined(_WIN32) || defined(_WIN64)
  #include <windows.h>
  #include <conio.h>
#endif

#include <stdio.h>
#include <iostream>
#include <opencv2/opencv.hpp>
#include "cvflow/measure.hpp"
#include "cvflow/fit.hpp"
#include "cvflow/features.hpp"
#include "cvflow/roi_arith.hpp"
#include "HalconCpp.h"
#include "HDevThread.h"
#include <string>
#include <vector>
#include <memory>
#include <stdlib.h>
#include <string>
#include <fstream>
#include <algorithm>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <exception>   // std::exception（supply 异常守卫的 catch 分支）
#include <limits>   // std::numeric_limits（cv_divide 的除零 / 非有限值保护）
#include <exiv2/exiv2.hpp>
#include "Halcon_SoftwarePackage.h"
#include "Halcon_Def.h"            // 本包的 HALCON C 接口封装
#include "Halcon_DictObject.h"     // HDictObj：原生 dict 边界桥 / 对象、元组小工具

#if !defined(_WIN32) && !defined(_WIN64)
  typedef int64_t  INT64;
  typedef uint64_t UINT64;
#endif

// exiv2 0.28 以上把 Image::AutoPtr / Value::AutoPtr 改名为 UniquePtr
#if defined(EXIV2_TEST_VERSION) && EXIV2_TEST_VERSION(0,28,0)
  using ExivImagePtr = Exiv2::Image::UniquePtr;
  using ExivValuePtr = Exiv2::Value::UniquePtr;
#else
  using ExivImagePtr = Exiv2::Image::AutoPtr;
  using ExivValuePtr = Exiv2::Value::AutoPtr;
#endif

using namespace std;
using namespace HalconCpp;

using MLIQMetrics::hdict::DictPtr;

/*=============================================================================
 * OpenCV 枚举字符串映射
 *   DEF 中相应控制参数 type_list 为 string,integer（向后兼容整数输入）。
 *   字符串不区分大小写；小表（≤16 项）线性查找——比 unordered_map 快且无
 *   首次构造开销。数值字符串（如 "4"）自动按整数解析（HALCON 可能把整数
 *   参数转成字符串再传给 supply）。
 *===========================================================================*/
struct CvEnumEntry { const char* name; int value; };

static bool enum_from_string(const CvEnumEntry* table, size_t n,
                             const char* s, int& out)
{
    if (!s || !*s) return false;
    for (size_t i = 0; i < n; ++i) {
        const char* p = s;
        const char* q = table[i].name;
        while (*p && *q) {
            char a = *p, b = *q;
            if (a >= 'A' && a <= 'Z') a = (char)(a - 'A' + 'a');
            if (b >= 'A' && b <= 'Z') b = (char)(b - 'A' + 'a');
            if (a != b) break;
            ++p; ++q;
        }
        if (*p == '\0' && *q == '\0') { out = table[i].value; return true; }
    }
    return false;
}

/* 读"字符串或整数"参数。HGetSPar 宏失败时会 return，故拆到小函数里。
 * 注意：不在这里分配字符串内存——每个算子开头统一 HAllocStringMem 一次
 * （多次 HAllocStringMem 会泄漏 temp memory 块，触发 HALCON 弹窗检查）。 */
static Herror fetch_str(Hproc_handle ph, INT4_8 par, std::string& out)
{
    Hcpar p;
    HGetSPar(ph, par, STRING_PAR, &p, 1);
    out = p.par.s ? p.par.s : "";
    return H_MSG_TRUE;
}
static Herror fetch_long(Hproc_handle ph, INT4_8 par, long& out)
{
    Hcpar p;
    HGetSPar(ph, par, LONG_PAR, &p, 1);
    out = p.par.l;
    return H_MSG_TRUE;
}
/* 读"实数或整数"控制参数（DEF type_list: real,integer；整数以 LONG_PAR 到达，
 * CONV_CAST 统一成 double）。返回 false 表示取不到该参数。 */
static bool fetch_double(Hproc_handle ph, INT4_8 par, double& out)
{
    double const* p = nullptr;
    INT4_8 n = 0;
    if (HPGetPElemD(ph, par, CONV_CAST, &p, &n) != H_MSG_TRUE) return false;
    if (n < 1 || p == nullptr) return false;
    out = p[0];
    return true;
}

/* 读整数控制参数（CONV_CAST 兼容 36.0 这类整值实数） */
static bool fetch_int(Hproc_handle ph, INT4_8 par, long& out)
{
    INT4_8 const* p = nullptr;
    INT4_8 n = 0;
    if (HPGetPElemL(ph, par, CONV_CAST, &p, &n) != H_MSG_TRUE) return false;
    if (n < 1 || p == nullptr) return false;
    out = (long)p[0];
    return true;
}

/* 读取枚举参数：字符串按表映射（大小写不敏感），数值字符串/整数直用。
 * 失败返回 false（调用方应 HSetErrText + 返回参数错误码）。 */
static bool read_enum_param(Hproc_handle ph, INT4_8 par,
                            const CvEnumEntry* table, size_t n, int* out)
{
    std::string s;
    if (fetch_str(ph, par, s) == H_MSG_OK && !s.empty()) {
        if (enum_from_string(table, n, s.c_str(), *out)) return true;
        char* end = nullptr;
        const long v = std::strtol(s.c_str(), &end, 10);
        if (end && *end == '\0') { *out = (int)v; return true; }
        return false;
    }
    long v = 0;
    if (fetch_long(ph, par, v) == H_MSG_OK) { *out = (int)v; return true; }
    return false;
}

/* 预定义枚举表（值 = OpenCV 常量） */
static const CvEnumEntry kBorderTypeTable[] = {
    { "constant",  cv::BORDER_CONSTANT },
    { "replicate", cv::BORDER_REPLICATE },
    { "reflect",   cv::BORDER_REFLECT },
    { "wrap",      cv::BORDER_WRAP },
    { "reflect101", cv::BORDER_REFLECT101 },
    { "default",   cv::BORDER_DEFAULT },
    { "transparent", cv::BORDER_TRANSPARENT },
    { "isolated",  cv::BORDER_ISOLATED },
    { "border_constant",   cv::BORDER_CONSTANT },
    { "border_replicate",  cv::BORDER_REPLICATE },
    { "border_reflect",    cv::BORDER_REFLECT },
    { "border_wrap",       cv::BORDER_WRAP },
    { "border_reflect101", cv::BORDER_REFLECT101 },
    { "border_default",    cv::BORDER_DEFAULT },
    { "border_transparent", cv::BORDER_TRANSPARENT },
    { "border_isolated",   cv::BORDER_ISOLATED },
};
static const size_t kBorderTypeN = sizeof(kBorderTypeTable) / sizeof(kBorderTypeTable[0]);

static const CvEnumEntry kDdepthTable[] = {
    { "src",   -1 },
    { "same",  -1 },
    { "u8",    CV_8U },  { "uint8",  CV_8U },
    { "s8",    CV_8S },  { "int8",   CV_8S },
    { "u16",   CV_16U }, { "uint16", CV_16U },
    { "s16",   CV_16S }, { "int16",  CV_16S },
    { "s32",   CV_32S }, { "int32",  CV_32S },
    { "f32",   CV_32F }, { "float",  CV_32F }, { "float32", CV_32F },
    { "f64",   CV_64F }, { "double", CV_64F }, { "float64", CV_64F },
};
static const size_t kDdepthN = sizeof(kDdepthTable) / sizeof(kDdepthTable[0]);

/* 图像类型 / 深度映射助手（定义在「四则运算族」一节，多个算子共用） */
static int   arith_cv_type_of_kind(int kind);
static void* arith_pixels_of_kind(int kind, Himage img);
static int   arith_kind_of_depth(int depth);

/* 滤波类（filter2D / sepFilter2D）的 Ddepth 白名单：-1/'same' 或 u8/u16/f32。
 * 实测 OpenCV 4.12 这两个函数不支持 CV_32S/CV_16S/CV_64F 输出深度，
 * 且 s16/f64 也没有 HALCON 图像类型可对应 → 超出白名单直接报参数错。 */
static bool filter_ddepth_ok(int ddepth)
{
    return ddepth == -1 || ddepth == CV_8U || ddepth == CV_16U || ddepth == CV_32F;
}

static const CvEnumEntry kMatchMethodTable[] = {
    { "sqdiff", 0 }, { "sqdiff_normed", 1 },
    { "ccorr", 2 },  { "ccorr_normed", 3 },
    { "ccoeff", 4 }, { "ccoeff_normed", 5 },
    { "tm_sqdiff", 0 }, { "tm_sqdiff_normed", 1 },
    { "tm_ccorr", 2 },  { "tm_ccorr_normed", 3 },
    { "tm_ccoeff", 4 }, { "tm_ccoeff_normed", 5 },
};
static const size_t kMatchMethodN = sizeof(kMatchMethodTable) / sizeof(kMatchMethodTable[0]);

static const CvEnumEntry kKmeansFlagsTable[] = {
    { "random", 0 }, { "random_centers", 0 },
    { "pp", 1 }, { "pp_centers", 1 },
    { "use_initial_labels", 2 },
};
static const size_t kKmeansFlagsN = sizeof(kKmeansFlagsTable) / sizeof(kKmeansFlagsTable[0]);

static const CvEnumEntry kGemmFlagsTable[] = {
    { "none", 0 },
    { "transpose_a", 1 }, { "a_trans", 1 }, { "a_t", 1 },
    { "transpose_b", 2 }, { "b_trans", 2 }, { "b_t", 2 },
    { "transpose_c", 4 }, { "c_trans", 4 }, { "c_t", 4 },
};
static const size_t kGemmFlagsN = sizeof(kGemmFlagsTable) / sizeof(kGemmFlagsTable[0]);

static const CvEnumEntry kMorphOpTable[] = {
    { "erode", 0 }, { "dilate", 1 },
    { "open", 2 },  { "close", 3 },
    { "gradient", 4 }, { "tophat", 5 }, { "blackhat", 6 },
    { "morph_erode", 0 }, { "morph_dilate", 1 },
    { "morph_open", 2 },  { "morph_close", 3 },
    { "morph_gradient", 4 }, { "morph_tophat", 5 }, { "morph_blackhat", 6 },
};
static const size_t kMorphOpN = sizeof(kMorphOpTable) / sizeof(kMorphOpTable[0]);

static const CvEnumEntry kMorphShapeTable[] = {
    { "rect", cv::MORPH_RECT }, { "cross", cv::MORPH_CROSS },
    { "ellipse", cv::MORPH_ELLIPSE },
    { "morph_rect", cv::MORPH_RECT }, { "morph_cross", cv::MORPH_CROSS },
    { "morph_ellipse", cv::MORPH_ELLIPSE },
};
static const size_t kMorphShapeN = sizeof(kMorphShapeTable) / sizeof(kMorphShapeTable[0]);

/*=============================================================================
 * remap 算子
 *===========================================================================*/
Herror HCremap(Hproc_handle proc_handle)
try
{
    HCkNoObj(proc_handle);
    HAllocStringMem(proc_handle, 1024);
    HDictObj::NativeDict native(proc_handle, 1);   // 字典参数 = HALCON 原生 dict（create_dict 建）
    if (!native.ok()) return H__LINE__ * 10000;
    DictPtr d = native.dict();

    HObject iMAGE, dstiMAGE, MapXiMAGE, MapYiMAGE;
    if (!HDictObj::ReadObject(d, "InputImage", iMAGE))   return H__LINE__ * 10000;
    if (!HDictObj::ReadObject(d, "OutputImage", dstiMAGE)) return H__LINE__ * 10000;
    if (!HDictObj::ReadObject(d, "MapX", MapXiMAGE))     return H__LINE__ * 10000;
    if (!HDictObj::ReadObject(d, "MapY", MapYiMAGE))     return H__LINE__ * 10000;

    HTuple  hv_Pointer, hv_Type, hv_Width, hv_Height;
    GetImagePointer1(iMAGE, &hv_Pointer, &hv_Type, &hv_Width, &hv_Height);

    HTuple  dsthv_Pointer, dsthv_Type, dsthv_Width, dsthv_Height;
    GetImagePointer1(dstiMAGE, &dsthv_Pointer, &dsthv_Type, &dsthv_Width, &dsthv_Height);

    HTuple  Mapxhv_Pointer, Mapxhv_Type, Mapxhv_Width, Mapxhv_Height;
    GetImagePointer1(MapXiMAGE, &Mapxhv_Pointer, &Mapxhv_Type, &Mapxhv_Width, &Mapxhv_Height);

    HTuple  Mapyhv_Pointer, Mapyhv_Type, Mapyhv_Width, Mapyhv_Height;
    GetImagePointer1(MapYiMAGE, &Mapyhv_Pointer, &Mapyhv_Type, &Mapyhv_Width, &Mapyhv_Height);

    cv::Mat srcImage((int)hv_Height.D(), (int)hv_Width.D(), CV_16UC1, (char*)hv_Pointer.L());
    cv::Mat dstImage((int)dsthv_Height.D(), (int)dsthv_Width.D(), CV_16UC1, (char*)dsthv_Pointer.L());

    cv::Mat xMapArra((int)Mapxhv_Height.D(), (int)Mapxhv_Width.D(), CV_32FC1, (char*)Mapxhv_Pointer.L());
    cv::Mat yMapArra((int)Mapyhv_Height.D(), (int)Mapyhv_Width.D(), CV_32FC1, (char*)Mapyhv_Pointer.L());

    cv::remap(srcImage, dstImage, xMapArra, yMapArra, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));

    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    // HALCON/C++ 的低层错误：直接沿用其错误码（get_error_text 可读）。
    // 绝不能让 C++ 异常穿出 supply —— HDevelop 会 fail-fast 崩溃（0xe06d7363 / 0xc0000409）。
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCremap: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * PNGIn — 将图像编码为 PNG 存入 Halcon 图像（"乱码图"）
 *
 *   单通道：直接 PNG 编码原始像素
 *   三通道：R/G/B 纵向拼接为一张高=3h 的单通道图，再 PNG 编码
 *   输出格式：[8字节压缩后大小][1字节通道数][PNG数据...]
 *   解码端通过通道数字段还原 1 或 3 通道。
 *===========================================================================*/
Herror HPNGIn(Hproc_handle proc_handle)
{
    Hcpar  acceleration;

    Hkey      in_obj_key, out_obj_key, out_image_key;
    Himage    outimage;
    HGetSPar(proc_handle, 1, LONG_PAR, &acceleration, 1);

    HGetObj(proc_handle, 1, 1, &in_obj_key);

    // 判断输入通道数：依次尝试读取，能读到第3通道则为3通道
    INT4_8 num_channels = 1;
    {
        Himage chk2 = {}, chk3 = {};   // 零初始化：HGetDImage 对缺失通道不写 pixel，未初始化会误检成多通道
        // 必须检查返回值：对单通道图像请求第 2/3 通道时返回非 OK 且 pixel 可能非空（误检）
        Herror _e3 = HPGetDImage(proc_handle, in_obj_key, 3, &chk3);
        Herror _e2 = HPGetDImage(proc_handle, in_obj_key, 2, &chk2);
        (void)_e2; (void)_e3;
        // 通道3的像素指针非空则认为存在
        if (_e3 == H_MSG_OK && chk3.pixel.b != NULL) {
            num_channels = 3;
        } else if (_e2 == H_MSG_OK && chk2.pixel.b != NULL) {
            num_channels = 2;
        }
    }

    cv::Mat img;
    int out_width = 0;
    int out_height = 0;

    if (num_channels == 1)
    {
        // ---- 单通道：原逻辑 ----
        Himage inimage;
        HGetDImage(proc_handle, in_obj_key, 1, &inimage);
        out_width  = inimage.width;
        out_height = inimage.height;

        switch (inimage.kind)
        {
        case UINT2_IMAGE:
            img = cv::Mat(out_height, out_width, CV_16UC1, inimage.pixel.u.p).clone();
            break;
        case BYTE_IMAGE:
            img = cv::Mat(out_height, out_width, CV_8UC1,  inimage.pixel.b).clone();
            break;
        default: return H__LINE__ * 10000;
        }
    }
    else if (num_channels == 3)
    {
        // ---- 三通道：R/G/B 纵向拼接为单通道图 ----
        Himage R, G, B;
        HGetDImage(proc_handle, in_obj_key, 1, &R);
        HGetDImage(proc_handle, in_obj_key, 2, &G);
        HGetDImage(proc_handle, in_obj_key, 3, &B);
        out_width  = R.width;
        out_height = R.height;   // 原始单通道高度，输出时会 ×3

        if (R.kind == UINT2_IMAGE)
        {
            cv::Mat chR(out_height, out_width, CV_16UC1, R.pixel.u.p);
            cv::Mat chG(out_height, out_width, CV_16UC1, G.pixel.u.p);
            cv::Mat chB(out_height, out_width, CV_16UC1, B.pixel.u.p);
            img = cv::Mat(out_height * 3, out_width, CV_16UC1);
            chR.copyTo(img(cv::Rect(0, 0,                 out_width, out_height)));
            chG.copyTo(img(cv::Rect(0, out_height,         out_width, out_height)));
            chB.copyTo(img(cv::Rect(0, out_height * 2,     out_width, out_height)));
        }
        else if (R.kind == BYTE_IMAGE)
        {
            cv::Mat chR(out_height, out_width, CV_8UC1, R.pixel.b);
            cv::Mat chG(out_height, out_width, CV_8UC1, G.pixel.b);
            cv::Mat chB(out_height, out_width, CV_8UC1, B.pixel.b);
            img = cv::Mat(out_height * 3, out_width, CV_8UC1);
            chR.copyTo(img(cv::Rect(0, 0,                 out_width, out_height)));
            chG.copyTo(img(cv::Rect(0, out_height,         out_width, out_height)));
            chB.copyTo(img(cv::Rect(0, out_height * 2,     out_width, out_height)));
        }
        else { return H__LINE__ * 10000; }
    }
    else { return H__LINE__ * 10000; }

    // ---- PNG 编码 ----
    std::vector<uchar> png_buf;
    std::vector<int> params = { cv::IMWRITE_PNG_COMPRESSION, (int)acceleration.par.l };
    cv::imencode(".png", img, png_buf, params);

    // ---- 打包为“乱码图”：8字节size + 1字节通道数 + PNG数据 ----
    size_t   cmpBytes = png_buf.size();
    uint8_t  chFlag   = (uint8_t)num_channels;   // 1 或 3
    size_t   hdrSize  = 8 + 1;                   // size(8) + channel(1)

    int dstHeight = (cmpBytes + hdrSize + out_width - 1) / out_width;
    Herror err = HNewImage(proc_handle, &outimage, BYTE_IMAGE, out_width, dstHeight);
    HCkP(err);
    memset(outimage.pixel.b, 0, out_width * dstHeight);
    memcpy(outimage.pixel.b,       &cmpBytes, 8);
    memcpy(outimage.pixel.b + 8,   &chFlag,   1);
    memcpy(outimage.pixel.b + hdrSize, png_buf.data(), cmpBytes);

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}

// PNGOut — 从"乱码图"中解码 PNG，还原 1 或 3 通道图像
Herror HPNGOut(Hproc_handle proc_handle)
{
    Hkey      in_obj_key, out_obj_key, out_image_key;
    Himage    inimage;
    HGetObj(proc_handle, 1, 1, &in_obj_key);
    HGetDImage(proc_handle, in_obj_key, 1, &inimage);

    // ---- 读取头部：8字节size + 1字节通道数 ----
    size_t  cmpBytes;
    uint8_t chFlag = 1;   // 兼容旧格式（无通道数字段）
    memcpy(&cmpBytes, inimage.pixel.b, 8);

    size_t hdrSize = 8 + 1;
    if (cmpBytes + hdrSize <= (size_t)(inimage.width * inimage.height))
    {
        chFlag = inimage.pixel.b[8];   // 新格式有通道数
    }
    else
    {
        hdrSize = 8;                   // 旧格式只有 size
    }

    // ---- 提取 PNG 数据并解码 ----
    std::vector<uchar> png_buf(inimage.pixel.b + hdrSize,
                               inimage.pixel.b + hdrSize + cmpBytes);
    cv::Mat decoded = cv::imdecode(png_buf, cv::IMREAD_UNCHANGED);
    if (decoded.empty()) return H__LINE__ * 10000;

    HCrObj(proc_handle, 1, &out_obj_key);

    if (chFlag == 1)
    {
        // ---- 单通道输出 ----
        Himage outimage;
        switch (decoded.type())
        {
        case CV_16UC1: {
            Herror e = HNewImage(proc_handle, &outimage, UINT2_IMAGE, decoded.cols, decoded.rows);
            HCkP(e);
            memcpy(outimage.pixel.u.p, decoded.data, decoded.cols * decoded.rows * 2);
            break; }
        case CV_8UC1: {
            Herror e = HNewImage(proc_handle, &outimage, BYTE_IMAGE, decoded.cols, decoded.rows);
            HCkP(e);
            memcpy(outimage.pixel.b, decoded.data, decoded.cols * decoded.rows);
            break; }
        default: return H__LINE__ * 10000;
        }
        HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
        HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);
    }
    else if (chFlag == 3)
    {
        // ---- 三通道输出：纵向 1/3 拆分 R/G/B ----
        int w = decoded.cols;
        int h = decoded.rows / 3;
        if (h * 3 != decoded.rows) return H__LINE__ * 10000;

        Himage outR, outG, outB;

        // 提取 R 通道（顶部）
        {
            cv::Mat roi = decoded(cv::Rect(0, 0, w, h));
            if (decoded.depth() == CV_16U) {
                Herror e = HNewImage(proc_handle, &outR, UINT2_IMAGE, w, h);
                HCkP(e);
                memcpy(outR.pixel.u.p, roi.data, w * h * 2);
            } else {
                Herror e = HNewImage(proc_handle, &outR, BYTE_IMAGE, w, h);
                HCkP(e);
                memcpy(outR.pixel.b, roi.data, w * h);
            }
        }
        // 提取 G 通道（中部）
        {
            cv::Mat roi = decoded(cv::Rect(0, h, w, h));
            if (decoded.depth() == CV_16U) {
                Herror e = HNewImage(proc_handle, &outG, UINT2_IMAGE, w, h);
                HCkP(e);
                memcpy(outG.pixel.u.p, roi.data, w * h * 2);
            } else {
                Herror e = HNewImage(proc_handle, &outG, BYTE_IMAGE, w, h);
                HCkP(e);
                memcpy(outG.pixel.b, roi.data, w * h);
            }
        }
        // 提取 B 通道（底部）
        {
            cv::Mat roi = decoded(cv::Rect(0, h * 2, w, h));
            if (decoded.depth() == CV_16U) {
                Herror e = HNewImage(proc_handle, &outB, UINT2_IMAGE, w, h);
                HCkP(e);
                memcpy(outB.pixel.u.p, roi.data, w * h * 2);
            } else {
                Herror e = HNewImage(proc_handle, &outB, BYTE_IMAGE, w, h);
                HCkP(e);
                memcpy(outB.pixel.b, roi.data, w * h);
            }
        }

        HPutDImage(proc_handle, out_obj_key, 1, &outR, FALSE, &out_image_key);
        HPutDImage(proc_handle, out_obj_key, 2, &outG, FALSE, &out_image_key);
        HPutDImage(proc_handle, out_obj_key, 3, &outB, FALSE, &out_image_key);
        HPutRect(proc_handle, out_obj_key, w, h);
    }
    else { return H__LINE__ * 10000; }

    return H_MSG_TRUE;
}

/*=============================================================================
 * ROI 算术运算（流程已迁入 cv_flow，见 cvflow/roi_arith.hpp；
 * 这里仅做像素类型校验 + Himage→cv::Mat 包装 + 错误码透传）
 *===========================================================================*/
static int roi_kind_check(const Himage& small_image, const Himage& big_image)
{
    if (small_image.kind != UINT2_IMAGE) return 1;
    if (big_image.kind   != UINT2_IMAGE) return 2;
    return 0;
}

/*=============================================================================
 * add_roi 算子
 *===========================================================================*/
Herror HCadd_roi(Hproc_handle proc_handle)
try
{
    Hkey in_smallobj_key, in_bigobj_key, out_image_key;
    Himage    insmallimage;
    Himage    inbig_image;
    Hcpar sy, sx, ew, eh;
    INT4_8 iRes;
    HGetSPar(proc_handle, 1, LONG_PAR, &sy, 1);
    HGetSPar(proc_handle, 2, LONG_PAR, &sx, 1);
    HGetSPar(proc_handle, 3, LONG_PAR, &ew, 1);
    HGetSPar(proc_handle, 4, LONG_PAR, &eh, 1);

    HGetObj(proc_handle, 1, 1, &in_smallobj_key);
    HGetDImage(proc_handle, in_smallobj_key, 1, &insmallimage);
    HGetObj(proc_handle, 2, 1, &in_bigobj_key);
    HGetDImage(proc_handle, in_bigobj_key, 1, &inbig_image);

    iRes = roi_kind_check(insmallimage, inbig_image);
    if (0 == iRes) {
        cv::Mat small16(insmallimage.height, insmallimage.width, CV_16UC1, insmallimage.pixel.u.p);
        cv::Mat   big16(inbig_image.height,  inbig_image.width,  CV_16UC1, inbig_image.pixel.u.p);
        iRes = cvflow::roi_add(small16, big16, sx.par.l, sy.par.l, ew.par.l, eh.par.l);
    }
    if (0 != iRes) return 30000 + iRes;
    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    // HALCON/C++ 的低层错误直接返回错误码（get_error_text 可读），
    // 不吞成 C++ 异常；否则 supply 层越界到 HDevelop 会 fail-fast（0xe06d7363 / 0xc0000409）。
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCadd_roi: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * mul_roi 算子
 *===========================================================================*/
Herror HCmul_roi(Hproc_handle proc_handle)
try
{
    Hkey in_smallobj_key, in_bigobj_key, out_image_key;
    Himage    insmallimage;
    Himage    inbig_image;
    Hcpar sy, sx, ew, eh;
    INT4_8 iRes;
    HGetSPar(proc_handle, 1, LONG_PAR, &sy, 1);
    HGetSPar(proc_handle, 2, LONG_PAR, &sx, 1);
    HGetSPar(proc_handle, 3, LONG_PAR, &ew, 1);
    HGetSPar(proc_handle, 4, LONG_PAR, &eh, 1);

    HGetObj(proc_handle, 1, 1, &in_smallobj_key);
    HGetDImage(proc_handle, in_smallobj_key, 1, &insmallimage);
    HGetObj(proc_handle, 2, 1, &in_bigobj_key);
    HGetDImage(proc_handle, in_bigobj_key, 1, &inbig_image);

    iRes = roi_kind_check(insmallimage, inbig_image);
    if (0 == iRes) {
        cv::Mat small16(insmallimage.height, insmallimage.width, CV_16UC1, insmallimage.pixel.u.p);
        cv::Mat   big16(inbig_image.height,  inbig_image.width,  CV_16UC1, inbig_image.pixel.u.p);
        iRes = cvflow::roi_mul(small16, big16, sx.par.l, sy.par.l, ew.par.l, eh.par.l);
    }
    if (0 != iRes) return 30000 + iRes;
    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCmul_roi: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * sub_B_roi 算子
 *===========================================================================*/
Herror HCsub_B_roi(Hproc_handle proc_handle)
try
{
    Hkey in_smallobj_key, in_bigobj_key, out_image_key;
    Himage    insmallimage;
    Himage    inbig_image;
    Hcpar sy, sx, ew, eh;
    INT4_8 iRes;
    HGetSPar(proc_handle, 1, LONG_PAR, &sy, 1);
    HGetSPar(proc_handle, 2, LONG_PAR, &sx, 1);
    HGetSPar(proc_handle, 3, LONG_PAR, &ew, 1);
    HGetSPar(proc_handle, 4, LONG_PAR, &eh, 1);

    HGetObj(proc_handle, 1, 1, &in_smallobj_key);
    HGetDImage(proc_handle, in_smallobj_key, 1, &insmallimage);
    HGetObj(proc_handle, 2, 1, &in_bigobj_key);
    HGetDImage(proc_handle, in_bigobj_key, 1, &inbig_image);

    iRes = roi_kind_check(insmallimage, inbig_image);
    if (0 == iRes) {
        cv::Mat small16(insmallimage.height, insmallimage.width, CV_16UC1, insmallimage.pixel.u.p);
        cv::Mat   big16(inbig_image.height,  inbig_image.width,  CV_16UC1, inbig_image.pixel.u.p);
        iRes = cvflow::roi_subB(small16, big16, sx.par.l, sy.par.l, ew.par.l, eh.par.l);
    }
    if (0 != iRes) return 30000 + iRes;
    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCsub_B_roi: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * div_B_roi 算子
 *===========================================================================*/
Herror HCdiv_B_roi(Hproc_handle proc_handle)
try
{
    Hkey in_smallobj_key, in_bigobj_key, out_image_key;
    Himage    insmallimage;
    Himage    inbig_image;
    Hcpar sy, sx, ew, eh;
    INT4_8 iRes;
    HGetSPar(proc_handle, 1, LONG_PAR, &sy, 1);
    HGetSPar(proc_handle, 2, LONG_PAR, &sx, 1);
    HGetSPar(proc_handle, 3, LONG_PAR, &ew, 1);
    HGetSPar(proc_handle, 4, LONG_PAR, &eh, 1);

    HGetObj(proc_handle, 1, 1, &in_smallobj_key);
    HGetDImage(proc_handle, in_smallobj_key, 1, &insmallimage);
    HGetObj(proc_handle, 2, 1, &in_bigobj_key);
    HGetDImage(proc_handle, in_bigobj_key, 1, &inbig_image);

    iRes = roi_kind_check(insmallimage, inbig_image);
    if (0 == iRes) {
        cv::Mat small16(insmallimage.height, insmallimage.width, CV_16UC1, insmallimage.pixel.u.p);
        cv::Mat   big16(inbig_image.height,  inbig_image.width,  CV_16UC1, inbig_image.pixel.u.p);
        iRes = cvflow::roi_divB(small16, big16, sx.par.l, sy.par.l, ew.par.l, eh.par.l);
    }
    if (0 != iRes) return 30000 + iRes;
    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCdiv_B_roi: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * div_A_roi 算子
 *===========================================================================*/
Herror HCdiv_A_roi(Hproc_handle proc_handle)
try
{
    Hkey in_smallobj_key, in_bigobj_key, out_image_key;
    Himage    insmallimage;
    Himage    inbig_image;
    Hcpar sy, sx, ew, eh;
    INT4_8 iRes;
    HGetSPar(proc_handle, 1, LONG_PAR, &sy, 1);
    HGetSPar(proc_handle, 2, LONG_PAR, &sx, 1);
    HGetSPar(proc_handle, 3, LONG_PAR, &ew, 1);
    HGetSPar(proc_handle, 4, LONG_PAR, &eh, 1);

    /* DEF 对象顺序为 (smallimage, bigimage)，与 B 系算子保持一致 */
    HGetObj(proc_handle, 1, 1, &in_smallobj_key);
    HGetDImage(proc_handle, in_smallobj_key, 1, &insmallimage);
    HGetObj(proc_handle, 2, 1, &in_bigobj_key);
    HGetDImage(proc_handle, in_bigobj_key, 1, &inbig_image);

    iRes = roi_kind_check(insmallimage, inbig_image);
    if (0 == iRes) {
        cv::Mat small16(insmallimage.height, insmallimage.width, CV_16UC1, insmallimage.pixel.u.p);
        cv::Mat   big16(inbig_image.height,  inbig_image.width,  CV_16UC1, inbig_image.pixel.u.p);
        iRes = cvflow::roi_divA(big16, small16, sx.par.l, sy.par.l, ew.par.l, eh.par.l);
    }
    if (0 != iRes) return 30000 + iRes;
    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCdiv_A_roi: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * sub_A_roi 算子
 *===========================================================================*/
Herror HCsub_A_roi(Hproc_handle proc_handle)
try
{
    Hkey in_smallobj_key, in_bigobj_key, out_image_key;
    Himage    insmallimage;
    Himage    inbig_image;
    Hcpar sy, sx, ew, eh;
    INT4_8 iRes;
    HGetSPar(proc_handle, 1, LONG_PAR, &sy, 1);
    HGetSPar(proc_handle, 2, LONG_PAR, &sx, 1);
    HGetSPar(proc_handle, 3, LONG_PAR, &ew, 1);
    HGetSPar(proc_handle, 4, LONG_PAR, &eh, 1);

    /* DEF 对象顺序为 (smallimage, bigimage)，与 B 系算子保持一致 */
    HGetObj(proc_handle, 1, 1, &in_smallobj_key);
    HGetDImage(proc_handle, in_smallobj_key, 1, &insmallimage);
    HGetObj(proc_handle, 2, 1, &in_bigobj_key);
    HGetDImage(proc_handle, in_bigobj_key, 1, &inbig_image);

    iRes = roi_kind_check(insmallimage, inbig_image);
    if (0 == iRes) {
        cv::Mat small16(insmallimage.height, insmallimage.width, CV_16UC1, insmallimage.pixel.u.p);
        cv::Mat   big16(inbig_image.height,  inbig_image.width,  CV_16UC1, inbig_image.pixel.u.p);
        iRes = cvflow::roi_subA(big16, small16, sx.par.l, sy.par.l, ew.par.l, eh.par.l);
    }
    if (0 != iRes) return 30000 + iRes;
    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCsub_A_roi: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * CLAHE_image 算子
 *===========================================================================*/
Herror HCCLAHE_image(Hproc_handle proc_handle)
{
    Hkey      in_obj_key, out_obj_key, out_image_key;
    Himage    inimage;
    Himage    outimage;
    Hcpar     k_width, k_height, clipLimit;

    HGetSPar(proc_handle, 1, LONG_PAR, &k_width, 1);
    HGetSPar(proc_handle, 2, LONG_PAR, &k_height, 1);
    HGetSPar(proc_handle, 3, LONG_PAR, &clipLimit, 1);

    HGetObj(proc_handle, 1, 1, &in_obj_key);
    HGetDImage(proc_handle, in_obj_key, 1, &inimage);

    if (k_width.par.l <= 0 || k_height.par.l <= 0 || clipLimit.par.l < 0)
        return 30001;

    if (inimage.kind != BYTE_IMAGE && inimage.kind != UINT2_IMAGE)
        return 30002;

    int  cvType      = (inimage.kind == BYTE_IMAGE) ? CV_8UC1 : CV_16UC1;
    void* inPixels   = (inimage.kind == BYTE_IMAGE) ? (void*)inimage.pixel.b
                                                    : (void*)inimage.pixel.u.p;

    cv::Mat imageIn(inimage.height, inimage.width, cvType, inPixels);

    HCkP(HNewImage(proc_handle, &outimage, inimage.kind, inimage.width, inimage.height));
    void* outPixels  = (inimage.kind == BYTE_IMAGE) ? (void*)outimage.pixel.b
                                                    : (void*)outimage.pixel.u.p;
    cv::Mat imageOut(outimage.height, outimage.width, cvType, outPixels);

    cv::Ptr<cv::CLAHE> clahe = cv::createCLAHE(
        static_cast<double>(clipLimit.par.l),
        cv::Size(static_cast<int>(k_width.par.l), static_cast<int>(k_height.par.l))
    );

    try
    {
        clahe->apply(imageIn, imageOut);
    }
    catch (const cv::Exception& e)
    {
        return 30004;
    }

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}

/*=============================================================================
 * write_image_exif — EXIF 元数据写入
 *===========================================================================*/

#if defined(_WIN32) || defined(_WIN64)
string utf8Path(const wstring& wpath)
{
    if (wpath.empty()) return "";
    int size = WideCharToMultiByte(CP_UTF8, 0, wpath.c_str(), -1, nullptr, 0, nullptr, nullptr);
    string result(size - 1, 0);
    WideCharToMultiByte(CP_UTF8, 0, wpath.c_str(), -1, &result[0], size, nullptr, nullptr);
    return result;
}

wstring widePath(const string& path)
{
    if (path.empty()) return L"";
    int size = MultiByteToWideChar(CP_UTF8, 0, path.c_str(), -1, nullptr, 0);
    wstring result(size - 1, 0);
    MultiByteToWideChar(CP_UTF8, 0, path.c_str(), -1, &result[0], size);
    return result;
}
#endif

string decimalToExifString(double decimal)
{
    double abs_val = fabs(decimal);
    int32_t deg = static_cast<int32_t>(abs_val);
    double min_float = (abs_val - deg) * 60.0;
    int32_t min = static_cast<int32_t>(min_float);
    double sec = (min_float - min) * 60.0;

    int32_t sec_num = static_cast<int32_t>(sec * 100);
    int32_t sec_den = 100;

    auto gcd = [](int32_t a, int32_t b) {
        while (b != 0) { int32_t t = b; b = a % b; a = t; }
        return a;
    };
    int32_t g = gcd(sec_num, sec_den);

    return to_string(deg) + "/1 " + to_string(min) + "/1 " +
           to_string(sec_num / g) + "/" + to_string(sec_den / g);
}

void eraseExifKey(Exiv2::ExifData& exif, const char* key)
{
    auto it = exif.findKey(Exiv2::ExifKey(key));
    if (it != exif.end()) exif.erase(it);
}

bool writeImageExif(const string& imagePath,
                    double latitude, double longitude, double altitude,
                    double aperture, double shutterSpeed, int iso,
                    double focalLength, const string& dateTime,
                    const string& make, const string& model)
{
    try {
        ExivImagePtr image = Exiv2::ImageFactory::open(imagePath);
        if (!image.get()) {
            cerr << "错误：无法打开图像 " << imagePath << endl;
            return false;
        }

        image->readMetadata();
        Exiv2::ExifData& exif = image->exifData();

        // GPS 纬度
        eraseExifKey(exif, "Exif.GPSInfo.GPSLatitude");
        exif["Exif.GPSInfo.GPSLatitudeRef"] = (latitude >= 0) ? "N" : "S";
        ExivValuePtr latVal = Exiv2::Value::create(Exiv2::unsignedRational);
        latVal->read(decimalToExifString(latitude));
        exif.add(Exiv2::ExifKey("Exif.GPSInfo.GPSLatitude"), latVal.get());

        // GPS 经度
        eraseExifKey(exif, "Exif.GPSInfo.GPSLongitude");
        exif["Exif.GPSInfo.GPSLongitudeRef"] = (longitude >= 0) ? "E" : "W";
        ExivValuePtr lonVal = Exiv2::Value::create(Exiv2::unsignedRational);
        lonVal->read(decimalToExifString(longitude));
        exif.add(Exiv2::ExifKey("Exif.GPSInfo.GPSLongitude"), lonVal.get());

        // 海拔
        eraseExifKey(exif, "Exif.GPSInfo.GPSAltitude");
        exif["Exif.GPSInfo.GPSAltitudeRef"] = static_cast<uint16_t>(0);
        int32_t alt_num = static_cast<int32_t>(fabs(altitude) * 100);
        exif["Exif.GPSInfo.GPSAltitude"] = Exiv2::Rational(alt_num, 100);

        exif["Exif.GPSInfo.GPSVersionID"] = static_cast<uint16_t>(2);

        // 光圈
        if (aperture > 0) {
            int32_t fnum = static_cast<int32_t>(aperture * 10);
            exif["Exif.Photo.FNumber"] = Exiv2::Rational(fnum, 10);
            exif["Exif.Photo.ApertureValue"] = Exiv2::Rational(fnum, 10);
        }

        // 曝光时间
        if (shutterSpeed > 0) {
            if (shutterSpeed >= 1.0) {
                exif["Exif.Photo.ExposureTime"] = Exiv2::Rational(static_cast<int32_t>(shutterSpeed), 1);
            } else {
                int32_t denom = static_cast<int32_t>(1.0 / shutterSpeed);
                exif["Exif.Photo.ExposureTime"] = Exiv2::Rational(1, denom);
            }
        }

        // ISO
        if (iso > 0) {
            exif["Exif.Photo.ISOSpeedRatings"] = static_cast<uint16_t>(iso);
        }

        // 焦距
        if (focalLength > 0) {
            int32_t focal = static_cast<int32_t>(focalLength * 10);
            exif["Exif.Photo.FocalLength"] = Exiv2::Rational(focal, 10);
        }

        // 拍摄时间
        if (!dateTime.empty()) {
            exif["Exif.Photo.DateTimeOriginal"] = dateTime;
            exif["Exif.Photo.DateTimeDigitized"] = dateTime;
            exif["Exif.Image.DateTime"] = dateTime;
        }

        // 相机厂商/型号
        if (!make.empty()) exif["Exif.Image.Make"] = make;
        if (!model.empty()) exif["Exif.Image.Model"] = model;

        image->setExifData(exif);
        image->writeMetadata();

        cout << "成功写入 EXIF: " << imagePath << endl;
        return true;

    } catch (Exiv2::Error& e) {
        cerr << "EXIF 错误: " << e.what() << endl;
        return false;
    } catch (exception& e) {
        cerr << "标准错误: " << e.what() << endl;
        return false;
    }
}

Herror HCWriteImageExif(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);

    char const* const* imagePath;
    double const* latitude;
    double const* longitude;
    double const* altitude;
    double const* aperture;
    double const* shutterSpeed;
    INT4_8 const* iso;
    double const* focalLength;
    char const* const* dateTime;
    char const* const* make;
    char const* const* model;
    INT4_8 num;

    HGetPElemS(proc_handle, 1, CONV_NONE, &imagePath, &num);
    HGetPElemD(proc_handle, 2, CONV_NONE, &latitude, &num);
    HGetPElemD(proc_handle, 3, CONV_NONE, &longitude, &num);
    HGetPElemD(proc_handle, 4, CONV_NONE, &altitude, &num);
    HGetPElemD(proc_handle, 5, CONV_NONE, &aperture, &num);
    HGetPElemD(proc_handle, 6, CONV_NONE, &shutterSpeed, &num);
    HGetPElemL(proc_handle, 7, CONV_NONE, &iso, &num);
    HGetPElemD(proc_handle, 8, CONV_NONE, &focalLength, &num);
    HGetPElemS(proc_handle, 9, CONV_NONE, &dateTime, &num);
    HGetPElemS(proc_handle, 10, CONV_NONE, &make, &num);
    HGetPElemS(proc_handle, 11, CONV_NONE, &model, &num);

    bool result = writeImageExif(
        string(imagePath[0]),
        latitude[0], longitude[0], altitude[0],
        aperture[0], shutterSpeed[0],
        static_cast<int>(iso[0]),
        focalLength[0],
        string(dateTime[0]),
        string(make[0]),
        string(model[0])
    );

    if (!result) return 30001;
    return H_MSG_TRUE;
}

/*=============================================================================
 * cv_orb_detect — ORB 特征检测
 *===========================================================================*/
Herror HCcv_orb_detect(Hproc_handle proc_handle)
try
{
    HCkNoObj(proc_handle);
    HAllocStringMem(proc_handle, 1024);
    HDictObj::NativeDict native(proc_handle, 1);   // 字典参数 = HALCON 原生 dict（create_dict 建）
    if (!native.ok()) return H__LINE__ * 10000;
    DictPtr d = native.dict();

    HObject ho_InputImage;
    if (!HDictObj::ReadObject(d, "InputImage", ho_InputImage)) return H__LINE__ * 10000;

    HTuple hv_Pointer, hv_Type, hv_Width, hv_Height;
    GetImagePointer1(ho_InputImage, &hv_Pointer, &hv_Type, &hv_Width, &hv_Height);

    cv::Mat img((int)hv_Height.D(), (int)hv_Width.D(), CV_8UC1,
                (uchar *)hv_Pointer.L());

    const int nFeatures = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "NFeatures", 3000), 3000);

    /* ---- ORB 全开放参数（从 dict 键读取，带默认值） ---- */
    const double scaleFactor   = HDictObj::JsonNum(HDictObj::GetTupleOr(d, "ScaleFactor", 1.2), 1.2);
    const int    nlevels       = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "NLevels", 8), 8);
    const int    edgeThreshold = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "EdgeThreshold", 31), 31);
    const int    firstLevel    = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "FirstLevel", 0), 0);
    const int    WTA_K         = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "WTA_K", 2), 2);
    const int    scoreType     = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "ScoreType", 0), 0);
    const int    patchSize     = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "PatchSize", 31), 31);
    const int    fastThreshold = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "FastThreshold", 20), 20);

    cvflow::OrbParams op;
    op.nFeatures = nFeatures; op.scaleFactor = scaleFactor; op.nlevels = nlevels;
    op.edgeThreshold = edgeThreshold; op.firstLevel = firstLevel; op.WTA_K = WTA_K;
    op.scoreType = scoreType; op.patchSize = patchSize; op.fastThreshold = fastThreshold;

    std::vector<cv::KeyPoint> keypoints;
    cv::Mat descU8;
    cvflow::orb_detect(img, op, keypoints, descU8);   // 流程在 cv_flow

    const int nKP = (int)keypoints.size();

    std::vector<double> rows((size_t)nKP), cols((size_t)nKP);
    for (int i = 0; i < nKP; ++i)
    {
        rows[(size_t)i] = (double)keypoints[i].pt.y;
        cols[(size_t)i] = (double)keypoints[i].pt.x;
    }
    MLIQMetrics::hdict::set_dict_tuple(d, "KeypointsRow", HDictObj::VecToJson(rows));
    MLIQMetrics::hdict::set_dict_tuple(d, "KeypointsCol", HDictObj::VecToJson(cols));
    MLIQMetrics::hdict::set_dict_tuple(d, "NumKeypoints", nKP);

    if (nKP > 0 && !descU8.empty())
    {
        HObject ho_Desc;
        GenImage1(&ho_Desc, "byte", descU8.cols, nKP, (Hlong)descU8.data);
        HDictObj::WriteObject(d, "Descriptors", ho_Desc);
    }

    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    // HALCON/C++ 的低层错误：直接沿用其错误码（get_error_text 可读）。
    // 绝不能让 C++ 异常穿出 supply —— HDevelop 会 fail-fast 崩溃（0xe06d7363 / 0xc0000409）。
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCcv_orb_detect: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * cv_akaze_detect — AKAZE 特征检测
 *===========================================================================*/
Herror HCcv_akaze_detect(Hproc_handle proc_handle)
try
{
    HCkNoObj(proc_handle);
    HAllocStringMem(proc_handle, 1024);
    HDictObj::NativeDict native(proc_handle, 1);   // 字典参数 = HALCON 原生 dict（create_dict 建）
    if (!native.ok()) return H__LINE__ * 10000;
    DictPtr d = native.dict();

    HObject ho_InputImage;
    if (!HDictObj::ReadObject(d, "InputImage", ho_InputImage)) return H__LINE__ * 10000;

    HTuple hv_Pointer, hv_Type, hv_Width, hv_Height;
    GetImagePointer1(ho_InputImage, &hv_Pointer, &hv_Type, &hv_Width, &hv_Height);

    cv::Mat img((int)hv_Height.D(), (int)hv_Width.D(), CV_8UC1,
                (uchar *)hv_Pointer.L());

    /* ---- AKAZE 全开放参数（从 dict 键读取，带默认值） ---- */
    const int    descriptorType     = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "DescriptorType", 4), 4);
    const int    descriptorSize     = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "DescriptorSize", 0), 0);
    const int    descriptorChannels = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "DescriptorChannels", 3), 3);
    const double threshold          = HDictObj::JsonNum(HDictObj::GetTupleOr(d, "Threshold", 0.001), 0.001);
    const int    nOctaves           = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "NOctaves", 4), 4);
    const int    nOctaveLayers      = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "NOctaveLayers", 4), 4);
    const int    diffusivity        = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "Diffusivity", 1), 1);

    cvflow::AkazeParams ap;
    ap.descriptorType = descriptorType; ap.descriptorSize = descriptorSize;
    ap.descriptorChannels = descriptorChannels; ap.threshold = threshold;
    ap.nOctaves = nOctaves; ap.nOctaveLayers = nOctaveLayers; ap.diffusivity = diffusivity;

    std::vector<cv::KeyPoint> keypoints;
    cv::Mat descU8;
    cvflow::akaze_detect(img, ap, keypoints, descU8);   // 流程在 cv_flow（含 u8 转换）

    const int nKP = (int)keypoints.size();

    std::vector<double> rows((size_t)nKP), cols((size_t)nKP);
    for (int i = 0; i < nKP; ++i)
    {
        rows[(size_t)i] = (double)keypoints[i].pt.y;
        cols[(size_t)i] = (double)keypoints[i].pt.x;
    }
    MLIQMetrics::hdict::set_dict_tuple(d, "KeypointsRow", HDictObj::VecToJson(rows));
    MLIQMetrics::hdict::set_dict_tuple(d, "KeypointsCol", HDictObj::VecToJson(cols));
    MLIQMetrics::hdict::set_dict_tuple(d, "NumKeypoints", nKP);

    if (nKP > 0 && !descU8.empty())
    {
        int descWidth = descU8.cols;
        HObject ho_Desc;
        GenImage1(&ho_Desc, "byte", descWidth, nKP, (Hlong)descU8.data);
        HDictObj::WriteObject(d, "Descriptors", ho_Desc);
        MLIQMetrics::hdict::set_dict_tuple(d, "DescWidth", descWidth);
    }

    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    // HALCON/C++ 的低层错误：直接沿用其错误码（get_error_text 可读）。
    // 绝不能让 C++ 异常穿出 supply —— HDevelop 会 fail-fast 崩溃（0xe06d7363 / 0xc0000409）。
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCcv_akaze_detect: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * cv_sift_detect — SIFT 特征检测
 *===========================================================================*/
Herror HCcv_sift_detect(Hproc_handle proc_handle)
try
{
    HCkNoObj(proc_handle);
    HAllocStringMem(proc_handle, 1024);
    HDictObj::NativeDict native(proc_handle, 1);   // 字典参数 = HALCON 原生 dict（create_dict 建）
    if (!native.ok()) return H__LINE__ * 10000;
    DictPtr d = native.dict();

    HObject ho_InputImage;
    if (!HDictObj::ReadObject(d, "InputImage", ho_InputImage)) return H__LINE__ * 10000;

    HTuple hv_Pointer, hv_Type, hv_Width, hv_Height;
    GetImagePointer1(ho_InputImage, &hv_Pointer, &hv_Type, &hv_Width, &hv_Height);

    cv::Mat img((int)hv_Height.D(), (int)hv_Width.D(), CV_8UC1,
                (uchar *)hv_Pointer.L());

    const int nFeatures = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "NFeatures", 0), 0);

    /* ---- SIFT 全开放参数（从 dict 键读取，带默认值） ---- */
    const int    nOctaveLayers     = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "NOctaveLayers", 3), 3);
    const double contrastThreshold = HDictObj::JsonNum(HDictObj::GetTupleOr(d, "ContrastThreshold", 0.04), 0.04);
    const double edgeThreshold     = HDictObj::JsonNum(HDictObj::GetTupleOr(d, "EdgeThreshold", 10.0), 10.0);
    const double sigma             = HDictObj::JsonNum(HDictObj::GetTupleOr(d, "Sigma", 1.6), 1.6);

    cvflow::SiftParams sp;
    sp.nFeatures = nFeatures; sp.nOctaveLayers = nOctaveLayers;
    sp.contrastThreshold = contrastThreshold; sp.edgeThreshold = edgeThreshold;
    sp.sigma = sigma;

    std::vector<cv::KeyPoint> keypoints;
    cv::Mat descU8;
    cvflow::sift_detect(img, sp, keypoints, descU8);   // 流程在 cv_flow（含 u8 转换）

    const int nKP = (int)keypoints.size();

    std::vector<double> rows((size_t)nKP), cols((size_t)nKP);
    for (int i = 0; i < nKP; ++i)
    {
        rows[(size_t)i] = (double)keypoints[i].pt.y;
        cols[(size_t)i] = (double)keypoints[i].pt.x;
    }
    MLIQMetrics::hdict::set_dict_tuple(d, "KeypointsRow", HDictObj::VecToJson(rows));
    MLIQMetrics::hdict::set_dict_tuple(d, "KeypointsCol", HDictObj::VecToJson(cols));
    MLIQMetrics::hdict::set_dict_tuple(d, "NumKeypoints", nKP);

    if (nKP > 0 && !descU8.empty())
    {
        int descWidth = descU8.cols;
        HObject ho_Desc;
        GenImage1(&ho_Desc, "byte", descWidth, nKP, (Hlong)descU8.data);
        HDictObj::WriteObject(d, "Descriptors", ho_Desc);
        MLIQMetrics::hdict::set_dict_tuple(d, "DescWidth", descWidth);
    }

    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    // HALCON/C++ 的低层错误：直接沿用其错误码（get_error_text 可读）。
    // 绝不能让 C++ 异常穿出 supply —— HDevelop 会 fail-fast 崩溃（0xe06d7363 / 0xc0000409）。
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCcv_sift_detect: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * cv_bf_knn_match — BF 暴力匹配 + Lowe's Ratio Test
 *===========================================================================*/
Herror HCcv_bf_knn_match(Hproc_handle proc_handle)
try
{
    HCkNoObj(proc_handle);
    HAllocStringMem(proc_handle, 1024);
    HDictObj::NativeDict native(proc_handle, 1);   // 字典参数 = HALCON 原生 dict（create_dict 建）
    if (!native.ok()) return H__LINE__ * 10000;
    DictPtr d = native.dict();

    HObject ho_DescRef, ho_DescTarget;
    if (!HDictObj::ReadObject(d, "DescriptorsRef", ho_DescRef))       return H__LINE__ * 10000;
    if (!HDictObj::ReadObject(d, "DescriptorsTarget", ho_DescTarget)) return H__LINE__ * 10000;

    HTuple ptrRef, typeRef, wRef, hRef;
    GetImagePointer1(ho_DescRef, &ptrRef, &typeRef, &wRef, &hRef);

    HTuple ptrTarget, typeTarget, wTarget, hTarget;
    GetImagePointer1(ho_DescTarget, &ptrTarget, &typeTarget, &wTarget, &hTarget);

    const int    descWidth   = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "DescWidth", 32), 32);
    const double ratioThresh = HDictObj::JsonNum(HDictObj::GetTupleOr(d, "RatioThresh", 0.75), 0.75);

    /* ---- BF 匹配全开放参数（从 dict 键读取，带默认值） ---- */
    const int normType   = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "NormType", 4), 4);
    const int crossCheck = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "CrossCheck", 0), 0);
    const int knnK       = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "K", 2), 2);

    const int nRef = (int)hRef.D();
    const int nTarget = (int)hTarget.D();

    cv::Mat matRef(nRef, descWidth, CV_8UC1, (uchar *)ptrRef.L());
    cv::Mat matTarget(nTarget, descWidth, CV_8UC1, (uchar *)ptrTarget.L());

    cvflow::BfMatchParams bp;
    bp.descWidth = descWidth; bp.ratioThresh = ratioThresh;
    bp.normType = normType; bp.crossCheck = crossCheck; bp.knnK = knnK;

    std::vector<int> goodIdxRef, goodIdxTarget;
    cvflow::bf_knn_match(matRef, matTarget, bp, goodIdxRef, goodIdxTarget);  // 流程在 cv_flow

    const int nGood = (int)goodIdxRef.size();

    std::vector<long long> idxRef((size_t)nGood), idxTarget((size_t)nGood);
    for (int i = 0; i < nGood; ++i)
    {
        idxRef[(size_t)i]    = (long long)goodIdxRef[i];
        idxTarget[(size_t)i] = (long long)goodIdxTarget[i];
    }
    MLIQMetrics::hdict::set_dict_tuple(d, "MatchIdxRef", HDictObj::IntVecToJson(idxRef));
    MLIQMetrics::hdict::set_dict_tuple(d, "MatchIdxTarget", HDictObj::IntVecToJson(idxTarget));
    MLIQMetrics::hdict::set_dict_tuple(d, "NumGoodMatches", nGood);

    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    // HALCON/C++ 的低层错误：直接沿用其错误码（get_error_text 可读）。
    // 绝不能让 C++ 异常穿出 supply —— HDevelop 会 fail-fast 崩溃（0xe06d7363 / 0xc0000409）。
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCcv_bf_knn_match: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * cv_estimate_affine_partial2d — RANSAC 部分仿射估计
 *===========================================================================*/
Herror HCcv_estimate_affine_partial2d(Hproc_handle proc_handle)
try
{
    HCkNoObj(proc_handle);
    HAllocStringMem(proc_handle, 1024);
    HDictObj::NativeDict native(proc_handle, 1);   // 字典参数 = HALCON 原生 dict（create_dict 建）
    if (!native.ok()) return H__LINE__ * 10000;
    DictPtr d = native.dict();

    const std::vector<double> srcRow = HDictObj::JsonToVec(HDictObj::GetTupleOr(d, "SrcRow", nlohmann::json::array()));
    const std::vector<double> srcCol = HDictObj::JsonToVec(HDictObj::GetTupleOr(d, "SrcCol", nlohmann::json::array()));
    const std::vector<double> dstRow = HDictObj::JsonToVec(HDictObj::GetTupleOr(d, "DstRow", nlohmann::json::array()));
    const std::vector<double> dstCol = HDictObj::JsonToVec(HDictObj::GetTupleOr(d, "DstCol", nlohmann::json::array()));

    const size_t nPts = std::min(std::min(srcRow.size(), srcCol.size()),
                                 std::min(dstRow.size(), dstCol.size()));
    if (nPts < 4)
    {
        MLIQMetrics::hdict::set_dict_tuple(d, "Success", 0);
        MLIQMetrics::hdict::set_dict_tuple(d, "InlierCount", 0);
        return H_MSG_TRUE;
    }

    const double ransacThresh =
        HDictObj::JsonNum(HDictObj::GetTupleOr(d, "RansacThreshold", 3.0), 3.0);

    /* ---- RANSAC 全开放参数（从 dict 键读取，带默认值） ---- */
    const int    method      = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "Method", 8), 8);   // 8=RANSAC, 4=LMEDS
    const int    maxIters    = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "MaxIters", 2000), 2000);
    const double confidence  = HDictObj::JsonNum(HDictObj::GetTupleOr(d, "Confidence", 0.99), 0.99);
    const int    refineIters = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "RefineIters", 10), 10);

    cvflow::AffinePartialParams ap;
    ap.ransacThresh = ransacThresh; ap.method = method; ap.maxIters = maxIters;
    ap.confidence = confidence; ap.refineIters = refineIters;

    cvflow::AffinePartialResult res;
    if (!cvflow::estimate_affine_partial2d(srcRow, srcCol, dstRow, dstCol, ap, res))
    {
        MLIQMetrics::hdict::set_dict_tuple(d, "Success", 0);
        MLIQMetrics::hdict::set_dict_tuple(d, "InlierCount", 0);
        return H_MSG_TRUE;
    }

    MLIQMetrics::hdict::set_dict_tuple(
        d, "HomMat2D", HDictObj::VecToJson(std::vector<double>(res.hom, res.hom + 6)));
    MLIQMetrics::hdict::set_dict_tuple(d, "Success", 1);
    MLIQMetrics::hdict::set_dict_tuple(d, "InlierCount", (int)res.inlierCount);
    MLIQMetrics::hdict::set_dict_tuple(d, "TranslateRow", res.translateRow);
    MLIQMetrics::hdict::set_dict_tuple(d, "TranslateCol", res.translateCol);
    MLIQMetrics::hdict::set_dict_tuple(d, "Angle", res.angle);
    MLIQMetrics::hdict::set_dict_tuple(d, "Scale", res.scale);

    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    // HALCON/C++ 的低层错误：直接沿用其错误码（get_error_text 可读）。
    // 绝不能让 C++ 异常穿出 supply —— HDevelop 会 fail-fast 崩溃（0xe06d7363 / 0xc0000409）。
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCcv_estimate_affine_partial2d: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * cv_estimate_rigid_2d — RANSAC 刚体变换估计（平移 + 旋转，无缩放）
 *   与 cv_estimate_affine_partial2d 的区别：不含缩放自由度，更贴合
 *   SIFT/ORB 匹配后的图像配准（尺度一致的场景）。
 *===========================================================================*/
Herror HCcv_estimate_rigid_2d(Hproc_handle proc_handle)
try
{
    HCkNoObj(proc_handle);
    HAllocStringMem(proc_handle, 1024);
    HDictObj::NativeDict native(proc_handle, 1);   // 字典参数 = HALCON 原生 dict（create_dict 建）
    if (!native.ok()) return H__LINE__ * 10000;
    DictPtr d = native.dict();

    const std::vector<double> srcRow = HDictObj::JsonToVec(HDictObj::GetTupleOr(d, "SrcRow", nlohmann::json::array()));
    const std::vector<double> srcCol = HDictObj::JsonToVec(HDictObj::GetTupleOr(d, "SrcCol", nlohmann::json::array()));
    const std::vector<double> dstRow = HDictObj::JsonToVec(HDictObj::GetTupleOr(d, "DstRow", nlohmann::json::array()));
    const std::vector<double> dstCol = HDictObj::JsonToVec(HDictObj::GetTupleOr(d, "DstCol", nlohmann::json::array()));

    const size_t nPts = std::min(std::min(srcRow.size(), srcCol.size()),
                                 std::min(dstRow.size(), dstCol.size()));
    if (nPts < 2)
    {
        MLIQMetrics::hdict::set_dict_tuple(d, "Success", 0);
        MLIQMetrics::hdict::set_dict_tuple(d, "InlierCount", 0);
        return H_MSG_TRUE;
    }

    const double ransacThresh =
        HDictObj::JsonNum(HDictObj::GetTupleOr(d, "RansacThreshold", 3.0), 3.0);

    /* ---- RANSAC 全开放参数（从 dict 键读取，带默认值） ---- */
    const int maxIter = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "MaxIter", 500), 500);
    const int seed    = HDictObj::JsonInt(HDictObj::GetTupleOr(d, "Seed", 12345), 12345);

    cvflow::RigidParams rp;
    rp.ransacThresh = ransacThresh; rp.maxIter = maxIter; rp.seed = seed;

    cvflow::RigidResult res;
    if (!cvflow::estimate_rigid_2d(srcRow, srcCol, dstRow, dstCol, rp, res))
    {
        MLIQMetrics::hdict::set_dict_tuple(d, "Success", 0);
        MLIQMetrics::hdict::set_dict_tuple(d, "InlierCount", 0);
        return H_MSG_TRUE;
    }

    MLIQMetrics::hdict::set_dict_tuple(
        d, "HomMat2D", HDictObj::VecToJson(std::vector<double>(res.hom, res.hom + 6)));
    MLIQMetrics::hdict::set_dict_tuple(d, "Success", 1);
    MLIQMetrics::hdict::set_dict_tuple(d, "InlierCount", (int)res.inlierCount);
    MLIQMetrics::hdict::set_dict_tuple(d, "TranslateRow", res.translateRow);
    MLIQMetrics::hdict::set_dict_tuple(d, "TranslateCol", res.translateCol);
    MLIQMetrics::hdict::set_dict_tuple(d, "Angle", res.angle);
    MLIQMetrics::hdict::set_dict_tuple(d, "Scale", 1.0);

    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    // HALCON/C++ 的低层错误：直接沿用其错误码（get_error_text 可读）。
    // 绝不能让 C++ 异常穿出 supply —— HDevelop 会 fail-fast 崩溃（0xe06d7363 / 0xc0000409）。
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCcv_estimate_rigid_2d: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * cv_affine_trans_image — 图像仿射变换（内部 cv::warpAffine）
 *   HomMat2D 为 HALCON hom_mat2d 口径的 6 元素 tuple：
 *     Row' = h0*Row + h1*Col + h2   、   Col' = h3*Row + h4*Col + h5
 *   换成 cv 的 (x=Col, y=Row) 正向矩阵 M = [[h4,h3,h5],[h1,h0,h2]]；
 *   warpAffine 默认语义 dst(x,y) = src(M^-1 (x,y)) 正好是"把源图变换到目标帧"。
 *   Interpolation 只能映射到 cv 的 INTER_NEAREST / INTER_LINEAR / INTER_CUBIC；
 *   AdaptImageSize='true' 时按变换后图像包围盒取输出尺寸（floor/ceil 取整）。
 *   错误码：30001 HomMat2D 长度不足 / 30002 枚举字符串非法 /
 *           30003 图像类型不支持 / 30005 尺寸非法 / 30004 OpenCV 抛异常
 *===========================================================================*/
static const CvEnumEntry kAffineInterpTable[] = {
    { "nearest_neighbor", cv::INTER_NEAREST },
    { "nearest",          cv::INTER_NEAREST },
    { "bilinear",         cv::INTER_LINEAR  },
    { "constant",         cv::INTER_LINEAR  },
    { "weighted",         cv::INTER_LINEAR  },
    { "bicubic",          cv::INTER_CUBIC   },
};
static const size_t kAffineInterpN =
    sizeof(kAffineInterpTable) / sizeof(kAffineInterpTable[0]);

Herror HCcv_affine_trans_image(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);  // 字符串枚举参数读取需在此分配一次 temp 内存
    Hkey   in_obj_key, out_obj_key, out_image_key;
    Himage inimage, outimage;

    HGetObj(proc_handle, 1, 1, &in_obj_key);
    HGetDImage(proc_handle, in_obj_key, 1, &inimage);

    /* ---- HomMat2D：real tuple，至少 6 个元素 ---- */
    double const* hom = nullptr;
    INT4_8 nHom = 0;
    HGetPElemD(proc_handle, 1, CONV_NONE, &hom, &nHom);
    if (!hom || nHom < 6) return 30001;

    /* ---- Interpolation / AdaptImageSize ---- */
    std::string interpStr, adaptStr;
    fetch_str(proc_handle, 2, interpStr);
    fetch_str(proc_handle, 3, adaptStr);

    int interpFlag = cv::INTER_LINEAR;
    if (!interpStr.empty() &&
        !enum_from_string(kAffineInterpTable, kAffineInterpN, interpStr.c_str(), interpFlag))
    {
        HSetErrText(const_cast<char*>(
            "cv_affine_trans_image: unknown Interpolation "
            "(nearest_neighbor/bilinear/constant/weighted/bicubic expected)"));
        return 30002;
    }

    bool adaptSize = false;
    if (adaptStr.empty() || adaptStr == "false" || adaptStr == "0")
        adaptSize = false;
    else if (adaptStr == "true" || adaptStr == "1")
        adaptSize = true;
    else
    {
        HSetErrText(const_cast<char*>(
            "cv_affine_trans_image: AdaptImageSize must be 'true' or 'false'"));
        return 30002;
    }

    /* ---- 输入图像 -> cv::Mat（零拷贝包装）---- */
    int   cvType;
    void* inPixels;
    switch (inimage.kind)
    {
    case BYTE_IMAGE:  cvType = CV_8UC1;  inPixels = (void*)inimage.pixel.b;   break;
    case UINT2_IMAGE: cvType = CV_16UC1; inPixels = (void*)inimage.pixel.u.p; break;
    case FLOAT_IMAGE: cvType = CV_32FC1; inPixels = (void*)inimage.pixel.f;   break;
    default: return 30003;   // 仅支持 byte / uint2 / real 单通道
    }
    cv::Mat src(inimage.height, inimage.width, cvType, inPixels);

    /* ---- HALCON hom -> cv 正向矩阵 M（x = Col, y = Row）---- */
    const double h0 = hom[0], h1 = hom[1], h2 = hom[2];
    const double h3 = hom[3], h4 = hom[4], h5 = hom[5];
    cv::Mat M = (cv::Mat_<double>(2, 3) << h4, h3, h5,
                                            h1, h0, h2);

    /* ---- 输出尺寸 ---- */
    /* AdaptImageSize='true' 的口径与原生 affine_trans_image 一致：只保证
     * "右/下边不被裁掉"，原点仍锚在 (0,0)（左/上越界部分会被裁）。实测
     * （平移 100 / 100.25 / 100.5 / 100.9、缩放、旋转共 6 组）尺寸规则为
     * round(变换后四角最大 x/y) + 1，即 floor(max + 0.5) + 1。 */
    int outW = (int)inimage.width, outH = (int)inimage.height;
    if (adaptSize)
    {
        const double xw = (double)(inimage.width  > 0 ? inimage.width  - 1 : 0);
        const double yh = (double)(inimage.height > 0 ? inimage.height - 1 : 0);
        const double xs[4] = { 0.0, xw, 0.0, xw };
        const double ys[4] = { 0.0, 0.0, yh, yh };
        double maxX = 0, maxY = 0;
        for (int i = 0; i < 4; ++i)
        {
            const double X = h4 * xs[i] + h3 * ys[i] + h5;
            const double Y = h1 * xs[i] + h0 * ys[i] + h2;
            if (i == 0) { maxX = X; maxY = Y; }
            else
            {
                maxX = std::max(maxX, X);
                maxY = std::max(maxY, Y);
            }
        }
        outW = (int)std::floor(maxX + 0.5) + 1;
        outH = (int)std::floor(maxY + 0.5) + 1;
        if (outW < 1) outW = 1;
        if (outH < 1) outH = 1;
    }
    if (outW > 1000000 || outH > 1000000)
        return 30005;   // 变换后退化或尺寸过大

    HCkP(HNewImage(proc_handle, &outimage, inimage.kind,
                   (INT4_8)outW, (INT4_8)outH));
    void* outPixels;
    switch (inimage.kind)
    {
    case BYTE_IMAGE:  outPixels = (void*)outimage.pixel.b;   break;
    case UINT2_IMAGE: outPixels = (void*)outimage.pixel.u.p; break;
    default:          outPixels = (void*)outimage.pixel.f;   break;
    }
    cv::Mat dst(outH, outW, cvType, outPixels);

    try
    {
        cv::warpAffine(src, dst, M, cv::Size(outW, outH), interpFlag,
                       cv::BORDER_CONSTANT, cv::Scalar(0));
    }
    catch (const cv::Exception&)
    {
        return 30004;
    }

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}

/*=============================================================================
 * cv_write_image — 将图像保存为 PNG 文件
 *   支持 8/16 位、单/三通道 图像
 *===========================================================================*/
Herror HCcv_write_image(Hproc_handle proc_handle)
try
{
    Hcpar filename, compression;
    HAllocStringMem(proc_handle, 1024);
    HGetSPar(proc_handle, 1, STRING_PAR, &filename, 1);
    HGetSPar(proc_handle, 2, LONG_PAR,  &compression, 1);

    Hkey  in_obj_key;
    HGetObj(proc_handle, 1, 1, &in_obj_key);

    // 检测通道数
    INT4_8 num_channels = 1;
    {
        Himage chk2 = {}, chk3 = {};   // 零初始化：HGetDImage 对缺失通道不写 pixel，未初始化会误检成多通道
        // 必须检查返回值：对单通道图像请求第 2/3 通道时返回非 OK 且 pixel 可能非空（误检）
        Herror _e3 = HPGetDImage(proc_handle, in_obj_key, 3, &chk3);
        Herror _e2 = HPGetDImage(proc_handle, in_obj_key, 2, &chk2);
        (void)_e2; (void)_e3;
        if (_e3 == H_MSG_OK && chk3.pixel.b != NULL) num_channels = 3;
        else if (_e2 == H_MSG_OK && chk2.pixel.b != NULL) num_channels = 2;
    }

    cv::Mat cv_img;
    if (num_channels == 1)
    {
        Himage inimage;
        HGetDImage(proc_handle, in_obj_key, 1, &inimage);
        switch (inimage.kind)
        {
        case UINT2_IMAGE:
            cv_img = cv::Mat(inimage.height, inimage.width, CV_16UC1, inimage.pixel.u.p).clone();
            break;
        case BYTE_IMAGE:
            cv_img = cv::Mat(inimage.height, inimage.width, CV_8UC1,  inimage.pixel.b).clone();
            break;
        default: return H__LINE__ * 10000;
        }
    }
    else if (num_channels == 3)
    {
        Himage R, G, B;
        HGetDImage(proc_handle, in_obj_key, 1, &R);
        HGetDImage(proc_handle, in_obj_key, 2, &G);
        HGetDImage(proc_handle, in_obj_key, 3, &B);
        if (R.kind == UINT2_IMAGE)
        {
            cv::Mat chR(R.height, R.width, CV_16UC1, R.pixel.u.p);
            cv::Mat chG(G.height, G.width, CV_16UC1, G.pixel.u.p);
            cv::Mat chB(B.height, B.width, CV_16UC1, B.pixel.u.p);
            std::vector<cv::Mat> channels = {chR.clone(), chG.clone(), chB.clone()};
            cv::merge(channels, cv_img);
        }
        else
        {
            cv::Mat chR(R.height, R.width, CV_8UC1, R.pixel.b);
            cv::Mat chG(G.height, G.width, CV_8UC1, G.pixel.b);
            cv::Mat chB(B.height, B.width, CV_8UC1, B.pixel.b);
            std::vector<cv::Mat> channels = {chR.clone(), chG.clone(), chB.clone()};
            cv::merge(channels, cv_img);
        }
    }
    else { return H__LINE__ * 10000; }

    std::vector<int> params = { cv::IMWRITE_PNG_COMPRESSION, (int)compression.par.l };
    if (!cv::imwrite(filename.par.s, cv_img, params))
    {
        HSetErrText(const_cast<char *>(
            "cv_write_image: cv::imwrite failed（检查目录是否存在/可写、文件名扩展名是否为 png/jpg/bmp 等）"));
        return 30004;
    }

    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    // 扩展名缺失/非法时 cv::imwrite 抛出 cv::Exception（不是返回 false）——
    // 必须在此接住，否则异常穿出 C ABI 会让 HDevelop fail-fast（0xc0000409）。
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCcv_write_image: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * cv_mat_mul — 两个 16 位单通道图像做矩阵乘法，输出 16 位单通道图
 *   C = A * B   其中 A: m×k, B: k×n → C: m×n
 *   要求 A 的列数 == B 的行数
 *===========================================================================*/
Herror HCcv_mat_mul(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);  // 枚举字符串读取统一在此分配一次（多次分配会泄漏 temp memory）
    Hkey  inA_obj_key, inB_obj_key, out_obj_key, out_image_key;
    Himage inA, inB, outimage;
    Hcpar  alpha, beta;

    HGetSPar(proc_handle, 1, DOUBLE_PAR, &alpha, 1);
    HGetSPar(proc_handle, 2, DOUBLE_PAR, &beta, 1);
    int fl = 0;
    if (!read_enum_param(proc_handle, 3, kGemmFlagsTable, kGemmFlagsN, &fl))
    {
        HSetErrText(const_cast<char*>(
            "cv_mat_mul: unknown Flags (\"none\"/\"transpose_a\"/\"transpose_b\"/\"transpose_c\" or 0/1/2/4)"));
        return 30003;
    }

    HGetObj(proc_handle, 1, 1, &inA_obj_key);
    HGetObj(proc_handle, 2, 1, &inB_obj_key);
    HGetDImage(proc_handle, inA_obj_key, 1, &inA);
    HGetDImage(proc_handle, inB_obj_key, 1, &inB);

    if (inA.kind != UINT2_IMAGE || inB.kind != UINT2_IMAGE)
        return 30001;

    cv::Mat A(inA.height, inA.width, CV_16UC1, inA.pixel.u.p);
    cv::Mat B(inB.height, inB.width, CV_16UC1, inB.pixel.u.p);

    if (fl < 0 || fl > 7)
        return 30003;

    cv::Mat Af, Bf, Cf;
    A.convertTo(Af, CV_64F);
    B.convertTo(Bf, CV_64F);
    try { cv::gemm(Af, Bf, alpha.par.d, cv::noArray(), beta.par.d, Cf, fl); }
    catch (const cv::Exception&) { return 30004; }

    cv::Mat C;
    Cf.convertTo(C, CV_16UC1);

    int outW = C.cols, outH = C.rows;

    HCkP(HNewImage(proc_handle, &outimage, UINT2_IMAGE, outW, outH));
    memcpy(outimage.pixel.u.p, C.data, (size_t)outW * outH * 2);

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}

/*=============================================================================
 * cv_median_blur — 中值滤波（cv::medianBlur）
 *   支持 8 位 / 16 位 / 浮点(real) 单通道图像
 *   ksize: 滤波核尺寸，须为 ≥3 的奇数；16 位与浮点图仅支持 3 或 5
 *===========================================================================*/
Herror HCcv_median_blur(Hproc_handle proc_handle)
{
    Hkey   in_obj_key, out_obj_key, out_image_key;
    Himage inimage, outimage;
    Hcpar  ksize;

    HGetSPar(proc_handle, 1, LONG_PAR, &ksize, 1);
    HGetObj(proc_handle, 1, 1, &in_obj_key);
    HGetDImage(proc_handle, in_obj_key, 1, &inimage);

    int k = (int)ksize.par.l;
    if (k < 3 || (k % 2) == 0)
        return 30001;   // ksize 必须为 ≥3 的奇数

    int   cvType;
    void* inPixels;
    switch (inimage.kind)
    {
    case BYTE_IMAGE:
        cvType   = CV_8UC1;
        inPixels = (void*)inimage.pixel.b;
        break;
    case UINT2_IMAGE:
        if (k > 5) return 30002;   // 16 位图仅支持 ksize=3/5
        cvType   = CV_16UC1;
        inPixels = (void*)inimage.pixel.u.p;
        break;
    case FLOAT_IMAGE:
        if (k > 5) return 30003;   // 浮点图仅支持 ksize=3/5
        cvType   = CV_32FC1;
        inPixels = (void*)inimage.pixel.f;
        break;
    default:
        return 30004;   // 仅支持 byte / uint2 / real 图像
    }

    cv::Mat imageIn(inimage.height, inimage.width, cvType, inPixels);

    HCkP(HNewImage(proc_handle, &outimage, inimage.kind, inimage.width, inimage.height));
    void* outPixels;
    switch (inimage.kind)
    {
    case BYTE_IMAGE:  outPixels = (void*)outimage.pixel.b;   break;
    case UINT2_IMAGE: outPixels = (void*)outimage.pixel.u.p; break;
    default:          outPixels = (void*)outimage.pixel.f;   break;
    }
    cv::Mat imageOut(outimage.height, outimage.width, cvType, outPixels);

    try
    {
        cv::medianBlur(imageIn, imageOut, k);
    }
    catch (const cv::Exception&)
    {
        return 30005;
    }

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}

/*=============================================================================
 * cv_reshape — 矩阵重塑（cv::reshape，单通道）
 *   支持 8 位 / 16 位 / 浮点(real) 单通道图像
 *   rows: 输出图像的新高度；cols = 总像素数 / rows（须能整除）
 *   rows <= 0 时保持原高度不变
 *===========================================================================*/
Herror HCcv_reshape(Hproc_handle proc_handle)
try
{
    Hkey   in_obj_key, out_obj_key, out_image_key;
    Himage inimage, outimage;
    Hcpar  rows;

    HGetSPar(proc_handle, 1, LONG_PAR, &rows, 1);
    HGetObj(proc_handle, 1, 1, &in_obj_key);
    HGetDImage(proc_handle, in_obj_key, 1, &inimage);

    int  cvType;
    void* inPixels;
    switch (inimage.kind)
    {
    case BYTE_IMAGE:
        cvType   = CV_8UC1;
        inPixels = (void*)inimage.pixel.b;
        break;
    case UINT2_IMAGE:
        cvType   = CV_16UC1;
        inPixels = (void*)inimage.pixel.u.p;
        break;
    case FLOAT_IMAGE:
        cvType   = CV_32FC1;
        inPixels = (void*)inimage.pixel.f;
        break;
    default:
        return 30001;   // 仅支持 byte / uint2 / real 单通道图像
    }

    int newRows = (int)rows.par.l;
    if (newRows < 0) return 30002;   // 行数不能为负
    if (newRows == 0) newRows = (int)inimage.height;

    int total = (int)inimage.width * (int)inimage.height;
    if (total % newRows != 0) return 30003;   // 总像素数须能被 rows 整除
    int newCols = total / newRows;

    cv::Mat imageIn(inimage.height, inimage.width, cvType, inPixels);
    cv::Mat reshaped = imageIn.reshape(1, newRows);   // 仅换头，不复制数据

    HCkP(HNewImage(proc_handle, &outimage, inimage.kind, newCols, newRows));
    void* outPixels;
    switch (inimage.kind)
    {
    case BYTE_IMAGE:  outPixels = (void*)outimage.pixel.b;   break;
    case UINT2_IMAGE: outPixels = (void*)outimage.pixel.u.p; break;
    default:          outPixels = (void*)outimage.pixel.f;   break;
    }
    cv::Mat imageOut(newRows, newCols, cvType, outPixels);
    reshaped.copyTo(imageOut);

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCcv_reshape: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * cv_resize — 图像缩放（cv::resize，单通道）
 *   Width/Height 同时 >0 时作为 dsize；否则按 Fx/Fy 比例缩放（OpenCV 语义：
 *   dsize 为空才用 fx/fy）。Interpolation 支持字符串枚举或 OpenCV 整数。
 *   错误码：30001 尺寸/比例非法 / 30002 插值枚举非法 /
 *           30003 图像类型不支持 / 30004 OpenCV 抛异常
 *===========================================================================*/
static const CvEnumEntry kResizeInterpTable[] = {
    { "nearest",  cv::INTER_NEAREST  },
    { "linear",   cv::INTER_LINEAR   },
    { "area",     cv::INTER_AREA     },
    { "cubic",    cv::INTER_CUBIC    },
    { "lanczos4", cv::INTER_LANCZOS4 },
};
static const size_t kResizeInterpN =
    sizeof(kResizeInterpTable) / sizeof(kResizeInterpTable[0]);

Herror HCcv_resize(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);  // 字符串枚举读取统一在此分配一次
    Hkey   in_obj_key, out_obj_key, out_image_key;
    Himage inimage, outimage;
    Hcpar  width, height;

    HGetSPar(proc_handle, 1, LONG_PAR, &width, 1);
    HGetSPar(proc_handle, 2, LONG_PAR, &height, 1);

    double fx = 0.0, fy = 0.0;
    if (!fetch_double(proc_handle, 3, fx)) return 30001;
    if (!fetch_double(proc_handle, 4, fy)) return 30001;

    int interpolation = cv::INTER_LINEAR;
    if (!read_enum_param(proc_handle, 5, kResizeInterpTable, kResizeInterpN, &interpolation))
        return 30002;

    HGetObj(proc_handle, 1, 1, &in_obj_key);
    HGetDImage(proc_handle, in_obj_key, 1, &inimage);

    int outW = 0, outH = 0;
    if (width.par.l > 0 && height.par.l > 0)
    {
        outW = (int)width.par.l;
        outH = (int)height.par.l;
    }
    else if (fx > 0.0 && fy > 0.0)
    {
        outW = (int)cvRound(fx * inimage.width);
        outH = (int)cvRound(fy * inimage.height);
    }
    else
    {
        return 30001;   // dsize 与 fx/fy 不能同时为 0
    }
    if (outW <= 0 || outH <= 0) return 30001;

    int   cvType;
    void* inPixels;
    switch (inimage.kind)
    {
    case BYTE_IMAGE:
        cvType   = CV_8UC1;
        inPixels = (void*)inimage.pixel.b;
        break;
    case UINT2_IMAGE:
        cvType   = CV_16UC1;
        inPixels = (void*)inimage.pixel.u.p;
        break;
    case FLOAT_IMAGE:
        cvType   = CV_32FC1;
        inPixels = (void*)inimage.pixel.f;
        break;
    default:
        return 30003;   // 仅支持 byte / uint2 / real 单通道图像
    }
    cv::Mat imageIn(inimage.height, inimage.width, cvType, inPixels);

    HCkP(HNewImage(proc_handle, &outimage, inimage.kind, outW, outH));
    void* outPixels;
    switch (inimage.kind)
    {
    case BYTE_IMAGE:  outPixels = (void*)outimage.pixel.b;   break;
    case UINT2_IMAGE: outPixels = (void*)outimage.pixel.u.p; break;
    default:          outPixels = (void*)outimage.pixel.f;   break;
    }
    cv::Mat imageOut(outH, outW, cvType, outPixels);

    try
    {
        cv::resize(imageIn, imageOut, cv::Size(outW, outH), 0.0, 0.0, interpolation);
    }
    catch (const cv::Exception&)
    {
        return 30004;
    }

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}

/*=============================================================================
 * cv_filter2d — 图像卷积（cv::filter2D）
 *   支持 8 位 / 16 位 / 浮点(real) 单通道图像
 *   kernel: 单通道 real 图像，作为卷积核
 *===========================================================================*/
Herror HCcv_filter2d(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);  // 枚举字符串读取统一在此分配一次（多次分配会泄漏 temp memory）
    Hkey   in_obj_key, k_obj_key, out_obj_key, out_image_key;
    Himage inimage, kimage, outimage;

    HGetObj(proc_handle, 1, 1, &in_obj_key);
    HGetDImage(proc_handle, in_obj_key, 1, &inimage);
    HGetObj(proc_handle, 2, 1, &k_obj_key);
    HGetDImage(proc_handle, k_obj_key, 1, &kimage);

    if (kimage.kind != FLOAT_IMAGE)
        return 30001;   // kernel 必须为 real 单通道图像

    int  cvType;
    void* inPixels;
    switch (inimage.kind)
    {
    case BYTE_IMAGE:
        cvType   = CV_8UC1;
        inPixels = (void*)inimage.pixel.b;
        break;
    case UINT2_IMAGE:
        cvType   = CV_16UC1;
        inPixels = (void*)inimage.pixel.u.p;
        break;
    case FLOAT_IMAGE:
        cvType   = CV_32FC1;
        inPixels = (void*)inimage.pixel.f;
        break;
    default:
        return 30002;   // 仅支持 byte / uint2 / real 单通道图像
    }

    cv::Mat imageIn(inimage.height, inimage.width, cvType, inPixels);
    cv::Mat kernel(kimage.height, kimage.width, CV_32FC1, kimage.pixel.f);

/* 全开放参数：ddepth / anchor / delta / borderType（ddepth/borderType 支持字符串枚举或整数） */
Hcpar anchorX, anchorY, delta;
HGetSPar(proc_handle, 2, LONG_PAR, &anchorX, 1);
HGetSPar(proc_handle, 3, LONG_PAR, &anchorY, 1);
HGetSPar(proc_handle, 4, DOUBLE_PAR, &delta, 1);
int ddepth = -1;
if (!read_enum_param(proc_handle, 1, kDdepthTable, kDdepthN, &ddepth))
{
    HSetErrText(const_cast<char*>(
        "cv_filter2d: unknown Ddepth (e.g. \"same\",\"s16\",\"f32\" or integer)"));
    return 30004;
}
/* Ddepth 白名单：-1/'same' 保持输入类型，u8/u16/f32 → byte/uint2/real。
 * 输出图像按映射后的类型分配：若仍按输入类型分配，OpenCV 会另分配自己的缓冲，
 * 真实 HALCON 图像内存里会留下未初始化数据（旧实现的静默错误结果）。 */
if (!filter_ddepth_ok(ddepth))
{
    HSetErrText(const_cast<char*>(
        "cv_filter2d: Ddepth must be -1/same/u8/u16/f32"));
    return 30006;
}
int borderType = cv::BORDER_DEFAULT;
if (!read_enum_param(proc_handle, 5, kBorderTypeTable, kBorderTypeN, &borderType))
{
    HSetErrText(const_cast<char*>(
        "cv_filter2d: unknown BorderType (string or integer expected)"));
    return 30003;
}

    const int outKind = (ddepth == -1) ? inimage.kind : arith_kind_of_depth(ddepth);

    HCkP(HNewImage(proc_handle, &outimage, outKind, inimage.width, inimage.height));
    cv::Mat imageOut(outimage.height, outimage.width, arith_cv_type_of_kind(outKind),
                     arith_pixels_of_kind(outKind, outimage));

    try
    {
cv::filter2D(imageIn, imageOut, ddepth, kernel,
cv::Point((int)anchorX.par.l, (int)anchorY.par.l),
delta.par.d, borderType);
    }
    catch (const cv::Exception&)
    {
        return 30003;
    }

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}

/*=============================================================================
 * cv_measure_pos — 复刻 HALCON measure_pos（OpenCV 实现）
 *
 *   在矩形测量区域内沿主轴抽取一维剖面，用高斯一阶导数卷积定位边缘，
 *   支持亚像素插值、振幅阈值与过渡方向过滤。
 *
 *   输入 : image       输入图像（byte / uint2 / real 单通道）
 *          Column      测量矩形中心列坐标 (x)
 *          Row         测量矩形中心行坐标 (y)
 *          Phi         主轴角度（弧度，相对水平方向，逆时针为正）
 *          Length1     沿主轴半长（扫描方向，单位像素）
 *          Length2     垂直主轴半宽（投影平均方向，单位像素）
 *          Sigma       高斯平滑标准差
 *          Threshold   振幅阈值（边缘两侧灰度差的下限）
 *          Transition  0=全部 1=暗→亮(正) -1=亮→暗(负)
 *   输出 : RowEdge, ColumnEdge, Amplitude
 *===========================================================================*/
Herror HCcv_measure_pos(Hproc_handle proc_handle)
try
{
    Hkey   in_obj_key;
    Himage inimage;
    Hcpar  column, row, phi, length1, length2, sigma, threshold, transition;

    HGetSPar(proc_handle, 1, DOUBLE_PAR, &column, 1);
    HGetSPar(proc_handle, 2, DOUBLE_PAR, &row, 1);
    HGetSPar(proc_handle, 3, DOUBLE_PAR, &phi, 1);
    HGetSPar(proc_handle, 4, DOUBLE_PAR, &length1, 1);
    HGetSPar(proc_handle, 5, DOUBLE_PAR, &length2, 1);
    HGetSPar(proc_handle, 6, DOUBLE_PAR, &sigma, 1);
    HGetSPar(proc_handle, 7, DOUBLE_PAR, &threshold, 1);
    HGetSPar(proc_handle, 8, LONG_PAR, &transition, 1);

    HGetObj(proc_handle, 1, 1, &in_obj_key);
    HGetDImage(proc_handle, in_obj_key, 1, &inimage);

    cv::Mat gray;
    switch (inimage.kind)
    {
    case BYTE_IMAGE:
        gray = cv::Mat(inimage.height, inimage.width, CV_8UC1, inimage.pixel.b);
        break;
    case UINT2_IMAGE:
    {
        cv::Mat tmp(inimage.height, inimage.width, CV_16UC1, inimage.pixel.u.p);
        tmp.convertTo(gray, CV_8UC1, 1.0 / 257.0);
        break;
    }
    case FLOAT_IMAGE:
    {
        cv::Mat tmp(inimage.height, inimage.width, CV_32FC1, inimage.pixel.f);
        tmp.convertTo(gray, CV_8UC1);
        break;
    }
    default:
        return 30001;   // 仅支持 byte / uint2 / real 单通道图像
    }

    cvflow::MeasureResult mres;
    cvflow::measure_pos(gray.data, gray.cols, gray.rows,
                         column.par.d, row.par.d, phi.par.d,
                         length1.par.d, length2.par.d, sigma.par.d,
                         threshold.par.d, static_cast<int>(transition.par.l),
                         mres);

    const INT4_8 n = (INT4_8)mres.row.size();

    HPutElem(proc_handle, 1, mres.row.data(), n, DOUBLE_PAR);
    HPutElem(proc_handle, 2, mres.col.data(), n, DOUBLE_PAR);
    HPutElem(proc_handle, 3, mres.amplitude.data(), n, DOUBLE_PAR);

    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCcv_measure_pos: unknown C++ exception"));
    return 30052;
}
/*=============================================================================
 * cv_circle_measure_pos — 圆周边缘测量
 *
 *   把整圆/圆弧均分为 NumPoints 个采样点，逐点调用一维边缘测量
 *   （主轴 = 该点圆周角，矩形中心在圆周上），每点命中多条边缘时只保留
 *   离圆心最远的那条。
 *
 *   输入 : image        输入图像（byte / uint2 / real 单通道）
 *          CenterRow    圆心行坐标
 *          CenterColumn 圆心列坐标
 *          Radius       圆周半径
 *          NumPoints    均分点数
 *          AngleStart   起始圆周角（弧度）
 *          AngleExtent  张角（弧度，可为负 = 顺时针）
 *          Length1      径向半长（透传一维测量）
 *          Length2      切向半宽
 *          Sigma        高斯平滑标准差
 *          Threshold    振幅阈值
 *          Transition   0=全部 1=亮->暗 -1=暗->亮
 *   输出 : Row, Column, Amplitude, Angle（按圆周角递增）
 *===========================================================================*/
Herror HCcv_circle_measure_pos(Hproc_handle proc_handle)
try
{
    Hkey   in_obj_key;
    Himage inimage;

    double centerRow = 0.0, centerColumn = 0.0, radius = 0.0;
    double angleStart = 0.0, angleExtent = 0.0;
    double length1 = 0.0, length2 = 0.0, sigma = 0.0, threshold = 0.0;
    long   numPoints = 0, transition = 0;

    const bool paramsOk =
        fetch_double(proc_handle, 1, centerRow) &&
        fetch_double(proc_handle, 2, centerColumn) &&
        fetch_double(proc_handle, 3, radius) &&
        fetch_int(proc_handle, 4, numPoints) &&
        fetch_double(proc_handle, 5, angleStart) &&
        fetch_double(proc_handle, 6, angleExtent) &&
        fetch_double(proc_handle, 7, length1) &&
        fetch_double(proc_handle, 8, length2) &&
        fetch_double(proc_handle, 9, sigma) &&
        fetch_double(proc_handle, 10, threshold) &&
        fetch_int(proc_handle, 11, transition);
    if (!paramsOk)
    {
        HSetErrText(const_cast<char *>(
            "cv_circle_measure_pos: invalid control parameter type"));
        return 30001;
    }

    HGetObj(proc_handle, 1, 1, &in_obj_key);
    HGetDImage(proc_handle, in_obj_key, 1, &inimage);

    cv::Mat gray;
    switch (inimage.kind)
    {
    case BYTE_IMAGE:
        gray = cv::Mat(inimage.height, inimage.width, CV_8UC1, inimage.pixel.b);
        break;
    case UINT2_IMAGE:
    {
        cv::Mat tmp(inimage.height, inimage.width, CV_16UC1, inimage.pixel.u.p);
        tmp.convertTo(gray, CV_8UC1, 1.0 / 257.0);
        break;
    }
    case FLOAT_IMAGE:
    {
        cv::Mat tmp(inimage.height, inimage.width, CV_32FC1, inimage.pixel.f);
        tmp.convertTo(gray, CV_8UC1);
        break;
    }
    default:
        return 30001;   // 仅支持 byte / uint2 / real 单通道图像
    }

    cvflow::CircleMeasureResult cres;
    if (!cvflow::circle_measure_pos(gray.data, gray.cols, gray.rows,
                                    centerColumn, centerRow, radius,
                                    (int)numPoints, angleStart, angleExtent,
                                    length1, length2, sigma, threshold,
                                    (int)transition, cres))
    {
        HSetErrText(const_cast<char *>(
            "cv_circle_measure_pos: invalid parameters "
            "(need Radius>0, NumPoints>0, AngleExtent!=0, Sigma>0, Length1>=1)"));
        return 30001;
    }

    const INT4_8 n = (INT4_8)cres.row.size();

    HPutElem(proc_handle, 1, cres.row.data(), n, DOUBLE_PAR);
    HPutElem(proc_handle, 2, cres.col.data(), n, DOUBLE_PAR);
    HPutElem(proc_handle, 3, cres.amplitude.data(), n, DOUBLE_PAR);
    HPutElem(proc_handle, 4, cres.angle.data(), n, DOUBLE_PAR);

    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCcv_circle_measure_pos: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * cv_plane_fit — 三维平面拟合（RANSAC → 内点最小二乘精拟合）
 *
 *   输入 : X, Y, Z                  三维点坐标（等长，至少 3 个）
 *          DistThresh               内点阈值（与 Z 同单位）
 *          MaxIters                 RANSAC 最大迭代次数
 *          Confidence               自适应提前退出置信度，须在 (0,1)
 *          GeometricDist            0 = 竖直残差，1 = 垂直距离
 *          RefineRounds             精拟合额外轮数（总次数 = 本值 + 1）
 *          Seed                     随机种子（固定值可复现）
 *   输出 : A, B, C                  平面系数 z = a*x + b*y + c
 *          InlierCount              最终内点数
 *          Inliers                  最终内点索引（0 基）
 *===========================================================================*/
Herror HCcv_plane_fit(Hproc_handle proc_handle)
try
{
    double const *pX = nullptr;
    double const *pY = nullptr;
    double const *pZ = nullptr;
    INT4_8 nX = 0, nY = 0, nZ = 0;
    HGetPElemD(proc_handle, 1, CONV_CAST, &pX, &nX);
    HGetPElemD(proc_handle, 2, CONV_CAST, &pY, &nY);
    HGetPElemD(proc_handle, 3, CONV_CAST, &pZ, &nZ);

    if (nX != nY || nX != nZ)
    {
        HSetErrText(const_cast<char *>(
            "cv_plane_fit: X, Y and Z must have the same number of values"));
        return 30001;
    }
    if (nX < 3)
    {
        HSetErrText(const_cast<char *>(
            "cv_plane_fit: at least 3 points are required"));
        return 30001;
    }

    cvflow::PlaneFitParams fp;
    long maxIters = 0, geometricDist = 0, refineRounds = 0, seed = 0;

    const bool paramsOk =
        fetch_double(proc_handle, 4, fp.dist_thresh) &&
        fetch_int(proc_handle, 5, maxIters) &&
        fetch_double(proc_handle, 6, fp.confidence) &&
        fetch_int(proc_handle, 7, geometricDist) &&
        fetch_int(proc_handle, 8, refineRounds) &&
        fetch_int(proc_handle, 9, seed);
    if (!paramsOk)
    {
        HSetErrText(const_cast<char *>("cv_plane_fit: invalid control parameter type"));
        return 30001;
    }

    fp.max_iters      = (int)maxIters;
    fp.geometric_dist = (geometricDist != 0);
    fp.refine_rounds  = (int)refineRounds;
    fp.seed           = (unsigned int)seed;

    const std::vector<double> xs(pX, pX + nX);
    const std::vector<double> ys(pY, pY + nY);
    const std::vector<double> zs(pZ, pZ + nZ);

    cvflow::PlaneFitResult fit;
    const int code = cvflow::plane_fit(xs, ys, zs, fp, fit);
    if (code != 0 || !fit.success)
    {
        HSetErrText(const_cast<char *>(
            code == 3
                ? "cv_plane_fit: degenerate data / no valid plane found "
                  "(check for collinear (x,y) projections or increase DistThresh)"
                : "cv_plane_fit: invalid parameters "
                  "(need DistThresh>0, MaxIters>=1, 0<Confidence<1, RefineRounds>=0, "
                  "and at least 3 points)"));
        return 30002;
    }

    double outA = fit.a;
    double outB = fit.b;
    double outC = fit.c;
    INT4_8 outInlierCount = (INT4_8)fit.inlier_count;

    HPutElem(proc_handle, 1, &outA, 1, DOUBLE_PAR);
    HPutElem(proc_handle, 2, &outB, 1, DOUBLE_PAR);
    HPutElem(proc_handle, 3, &outC, 1, DOUBLE_PAR);
    HPutElem(proc_handle, 4, &outInlierCount, 1, LONG_PAR);

    std::vector<INT4_8> inliers;
    inliers.reserve(fit.inlier_mask.size());
    for (size_t i = 0; i < fit.inlier_mask.size(); ++i)
        if (fit.inlier_mask[i])
            inliers.push_back((INT4_8)i);
    if (!inliers.empty())
        HPutElem(proc_handle, 5, inliers.data(), (INT4_8)inliers.size(), LONG_PAR);

    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCcv_plane_fit: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * cv_plane_fit_multi — 顺序多平面提取（sequential RANSAC）
 *
 *   输入 : X, Y, Z                  三维点坐标（等长，至少 3 个）
 *          DistThresh ~ Seed        同 cv_plane_fit
 *          MaxPlanes                最多提取平面数
 *          MinInlierFrac            内点占比下限（占原始总点数）
 *   输出 : A, B, C                  各平面系数（第 i 个平面为 A[i]/B[i]/C[i]）
 *          InlierCount              各平面内点数
 *          NumPlanes                实际提取的平面数
 *===========================================================================*/
Herror HCcv_plane_fit_multi(Hproc_handle proc_handle)
try
{
    double const *pX = nullptr;
    double const *pY = nullptr;
    double const *pZ = nullptr;
    INT4_8 nX = 0, nY = 0, nZ = 0;
    HGetPElemD(proc_handle, 1, CONV_CAST, &pX, &nX);
    HGetPElemD(proc_handle, 2, CONV_CAST, &pY, &nY);
    HGetPElemD(proc_handle, 3, CONV_CAST, &pZ, &nZ);

    if (nX != nY || nX != nZ)
    {
        HSetErrText(const_cast<char *>(
            "cv_plane_fit_multi: X, Y and Z must have the same number of values"));
        return 30001;
    }
    if (nX < 3)
    {
        HSetErrText(const_cast<char *>(
            "cv_plane_fit_multi: at least 3 points are required"));
        return 30001;
    }

    cvflow::PlaneFitMultiParams mp;
    long maxIters = 0, geometricDist = 0, refineRounds = 0, seed = 0, maxPlanes = 0;

    const bool paramsOk =
        fetch_double(proc_handle, 4, mp.fit.dist_thresh) &&
        fetch_int(proc_handle, 5, maxIters) &&
        fetch_double(proc_handle, 6, mp.fit.confidence) &&
        fetch_int(proc_handle, 7, geometricDist) &&
        fetch_int(proc_handle, 8, refineRounds) &&
        fetch_int(proc_handle, 9, seed) &&
        fetch_int(proc_handle, 10, maxPlanes) &&
        fetch_double(proc_handle, 11, mp.min_inlier_frac);
    if (!paramsOk)
    {
        HSetErrText(const_cast<char *>("cv_plane_fit_multi: invalid control parameter type"));
        return 30001;
    }

    mp.fit.max_iters      = (int)maxIters;
    mp.fit.geometric_dist = (geometricDist != 0);
    mp.fit.refine_rounds  = (int)refineRounds;
    mp.fit.seed           = (unsigned int)seed;
    mp.max_planes         = (int)maxPlanes;

    const std::vector<double> xs(pX, pX + nX);
    const std::vector<double> ys(pY, pY + nY);
    const std::vector<double> zs(pZ, pZ + nZ);

    cvflow::PlaneFitMultiResult multi;
    const int code = cvflow::plane_fit_multi(xs, ys, zs, mp, multi);
    if (code != 0 || multi.planes.empty())
    {
        HSetErrText(const_cast<char *>(
            code == 3
                ? "cv_plane_fit_multi: degenerate data / no valid plane found "
                  "(check for collinear (x,y) projections or increase DistThresh)"
                : "cv_plane_fit_multi: invalid parameters "
                  "(need DistThresh>0, MaxIters>=1, 0<Confidence<1, RefineRounds>=0, "
                  "MaxPlanes>=1, 0<MinInlierFrac<=1, and at least 3 points)"));
        return 30002;
    }

    const size_t np = multi.planes.size();
    std::vector<double> va, vb, vc;
    std::vector<INT4_8> vCount;
    va.reserve(np); vb.reserve(np); vc.reserve(np); vCount.reserve(np);
    for (size_t k = 0; k < np; ++k)
    {
        va.push_back(multi.planes[k].a);
        vb.push_back(multi.planes[k].b);
        vc.push_back(multi.planes[k].c);
        vCount.push_back((INT4_8)multi.planes[k].inlier_count);
    }
    INT4_8 outNumPlanes = (INT4_8)np;

    HPutElem(proc_handle, 1, va.data(), (INT4_8)np, DOUBLE_PAR);
    HPutElem(proc_handle, 2, vb.data(), (INT4_8)np, DOUBLE_PAR);
    HPutElem(proc_handle, 3, vc.data(), (INT4_8)np, DOUBLE_PAR);
    HPutElem(proc_handle, 4, vCount.data(), (INT4_8)np, LONG_PAR);
    HPutElem(proc_handle, 5, &outNumPlanes, 1, LONG_PAR);

    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCcv_plane_fit_multi: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * cv_circle_fit — 圆拟合（RANSAC → 3 sigma → 几何最小二乘）
 *
 *   输入 : Row, Column                采样点坐标（等长，至少 3 个）
 *          RansacThresh               内点阈值（径向距离，像素）
 *          MaxIters                   RANSAC 最大迭代次数
 *          Confidence                 自适应提前退出置信度，须在 (0,1)
 *          MinInliers                 成功所需内点数下限
 *          SigmaMult                  3 sigma 剔除倍数，<=0 关闭
 *          MaxSigmaIters              3 sigma 迭代轮数上限
 *          RefineLS                   1 = 做最终几何最小二乘
 *          MaxLSIters                 最小二乘迭代上限
 *          LSTol                      参数增量收敛阈值
 *          Seed                       随机种子，0 = 按时间取
 *   输出 : CenterRow, CenterColumn, Radius, InlierCount, Rms
 *===========================================================================*/
Herror HCcv_circle_fit(Hproc_handle proc_handle)
try
{
    double const *pRow = nullptr;
    double const *pCol = nullptr;
    INT4_8 nRow = 0, nCol = 0;
    HGetPElemD(proc_handle, 1, CONV_CAST, &pRow, &nRow);
    HGetPElemD(proc_handle, 2, CONV_CAST, &pCol, &nCol);

    if (nRow != nCol)
    {
        HSetErrText(const_cast<char *>(
            "cv_circle_fit: Row and Column must have the same number of values"));
        return 30001;
    }
    if (nRow < 3)
    {
        HSetErrText(const_cast<char *>(
            "cv_circle_fit: at least 3 points are required"));
        return 30001;
    }

    cvflow::CircleFitParams fp;
    long maxIters = 0, minInliers = 0, maxSigmaIters = 0;
    long refineLs = 0, maxLsIters = 0, seed = 0;

    const bool paramsOk =
        fetch_double(proc_handle, 3, fp.ransac_thresh) &&
        fetch_int(proc_handle, 4, maxIters) &&
        fetch_double(proc_handle, 5, fp.confidence) &&
        fetch_int(proc_handle, 6, minInliers) &&
        fetch_double(proc_handle, 7, fp.sigma_mult) &&
        fetch_int(proc_handle, 8, maxSigmaIters) &&
        fetch_int(proc_handle, 9, refineLs) &&
        fetch_int(proc_handle, 10, maxLsIters) &&
        fetch_double(proc_handle, 11, fp.ls_tol) &&
        fetch_int(proc_handle, 12, seed);
    if (!paramsOk)
    {
        HSetErrText(const_cast<char *>("cv_circle_fit: invalid control parameter type"));
        return 30001;
    }

    fp.max_iters       = (int)maxIters;
    fp.min_inliers     = (int)minInliers;
    fp.max_sigma_iters = (int)maxSigmaIters;
    fp.refine_ls       = (refineLs != 0);
    fp.max_ls_iters    = (int)maxLsIters;
    fp.seed            = (unsigned int)seed;

    const std::vector<double> row(pRow, pRow + nRow);
    const std::vector<double> col(pCol, pCol + nCol);

    cvflow::CircleFitResult fit;
    const int code = cvflow::circle_fit(row, col, fp, fit);
    if (code != 0 || !fit.success)
    {
        HSetErrText(const_cast<char *>(
            code == 3
                ? "cv_circle_fit: RANSAC found no consensus "
                  "(increase RansacThresh or lower MinInliers)"
                : "cv_circle_fit: invalid parameters "
                  "(need RansacThresh>0, MaxIters>=1, 0<Confidence<1, MinInliers>=3)"));
        return 30002;
    }

    double outCenterRow = fit.center_row;
    double outCenterCol = fit.center_col;
    double outRadius    = fit.radius;
    double outRms       = fit.rms;
    INT4_8 outInliers   = (INT4_8)fit.inlier_count;

    HPutElem(proc_handle, 1, &outCenterRow, 1, DOUBLE_PAR);
    HPutElem(proc_handle, 2, &outCenterCol, 1, DOUBLE_PAR);
    HPutElem(proc_handle, 3, &outRadius, 1, DOUBLE_PAR);
    HPutElem(proc_handle, 4, &outInliers, 1, LONG_PAR);
    HPutElem(proc_handle, 5, &outRms, 1, DOUBLE_PAR);

    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCcv_circle_fit: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * cv_blur — 均值滤波（cv::blur）
 *   支持 8 位 / 16 位 / 浮点(real) 单通道图像
 *   kwidth/kheight: 滤波核宽/高，须为 ≥1 的奇数
 *===========================================================================*/
Herror HCcv_blur(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);  // 字符串枚举参数读取需在此分配一次 temp 内存
    Hkey   in_obj_key, out_obj_key, out_image_key;
    Himage inimage, outimage;
    Hcpar  k_width, k_height;

    HGetSPar(proc_handle, 1, LONG_PAR, &k_width, 1);
    HGetSPar(proc_handle, 2, LONG_PAR, &k_height, 1);
    HGetObj(proc_handle, 1, 1, &in_obj_key);
    HGetDImage(proc_handle, in_obj_key, 1, &inimage);

    int kw = (int)k_width.par.l;
    int kh = (int)k_height.par.l;
    if (kw < 1 || (kw % 2) == 0 || kh < 1 || (kh % 2) == 0)
        return 30001;   // 滤波核宽/高必须为 ≥1 的奇数

    /* 全开放参数：anchor / borderType
     * borderType 值由接口传入：可为 OpenCV 整数常量，也可为枚举字符串（如 'border_default'） */
    Hcpar anchorX, anchorY;
    HGetSPar(proc_handle, 3, LONG_PAR, &anchorX, 1);
    HGetSPar(proc_handle, 4, LONG_PAR, &anchorY, 1);
    int borderType = cv::BORDER_DEFAULT;
    if (!read_enum_param(proc_handle, 5, kBorderTypeTable, kBorderTypeN, &borderType))
    {
        HSetErrText(const_cast<char*>(
            "cv_blur: unknown BorderType (string or integer expected)"));
        return 30003;
    }

    int  cvType;
    void* inPixels;
    switch (inimage.kind)
    {
    case BYTE_IMAGE:
        cvType   = CV_8UC1;
        inPixels = (void*)inimage.pixel.b;
        break;
    case UINT2_IMAGE:
        cvType   = CV_16UC1;
        inPixels = (void*)inimage.pixel.u.p;
        break;
    case FLOAT_IMAGE:
        cvType   = CV_32FC1;
        inPixels = (void*)inimage.pixel.f;
        break;
    default:
        return 30002;   // 仅支持 byte / uint2 / real 单通道图像
    }

    cv::Mat imageIn(inimage.height, inimage.width, cvType, inPixels);

    HCkP(HNewImage(proc_handle, &outimage, inimage.kind, inimage.width, inimage.height));
    void* outPixels;
    switch (inimage.kind)
    {
    case BYTE_IMAGE:  outPixels = (void*)outimage.pixel.b;   break;
    case UINT2_IMAGE: outPixels = (void*)outimage.pixel.u.p; break;
    default:          outPixels = (void*)outimage.pixel.f;   break;
    }
    cv::Mat imageOut(outimage.height, outimage.width, cvType, outPixels);

    try
    {
        cv::blur(imageIn, imageOut, cv::Size(kw, kh),
                 cv::Point((int)anchorX.par.l, (int)anchorY.par.l),
                 borderType);
    }
    catch (const cv::Exception&)
    {
        return 30003;
    }

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}

/*=============================================================================
 * 四则运算族（OpenCV 原生 cv::add / cv::subtract / cv::multiply / cv::divide）
 *   cv_add / cv_subtract / cv_multiply / cv_divide
 *   cv_add_masked / cv_subtract_masked / cv_multiply_masked / cv_divide_masked
 *
 *   - 输入：byte / uint2 / int4 / real 单通道，两图类型与尺寸须一致
 *   - dtype：-1 或 'same' 保持输入类型；'u8'/'u16'/'s32'/'f32' 输出
 *            byte / uint2 / int4 / real（'s8'/'s16'/'f64' 无 HALCON 对应
 *            图像类型，报 30006）；也接受 CV 深度整数
 *   - scale：仅 multiply / divide 有（默认 1.0）
 *   - 掩膜版：mask 为 byte 单通道、尺寸须与输入一致；掩膜外像素保持
 *            imageA 原值（OpenCV 语义 = 只写掩膜内像素）。multiply/divide
 *            的 OpenCV 原型没有 mask 参数，故统一"先算全图再按掩膜拷回"。
 *
 *   错误码：30001 输入类型不支持 / 30002 两图类型不一致 / 30003 两图尺寸不一致
 *           30004 OpenCV 抛异常 / 30005 mask 类型或尺寸不符 / 30006 dtype 非法
 *===========================================================================*/

// HALCON 图像类型 -> OpenCV 单通道完整类型；不支持的返回 -1
static int arith_cv_type_of_kind(int kind)
{
    switch (kind)
    {
    case BYTE_IMAGE:  return CV_8UC1;
    case UINT2_IMAGE: return CV_16UC1;
    case INT4_IMAGE:  return CV_32SC1;
    case FLOAT_IMAGE: return CV_32FC1;
    default:          return -1;
    }
}

// HALCON 图像类型 -> 像素首地址；不支持的返回 NULL
static void* arith_pixels_of_kind(int kind, Himage img)
{
    switch (kind)
    {
    case BYTE_IMAGE:  return (void*)img.pixel.b;
    case UINT2_IMAGE: return (void*)img.pixel.u.p;
    case INT4_IMAGE:  return (void*)img.pixel.l;
    case FLOAT_IMAGE: return (void*)img.pixel.f;
    default:          return NULL;
    }
}

// OpenCV 深度 -> HALCON 图像类型；无对应返回 -1
static int arith_kind_of_depth(int depth)
{
    switch (depth)
    {
    case CV_8U:  return BYTE_IMAGE;
    case CV_16U: return UINT2_IMAGE;
    case CV_32S: return INT4_IMAGE;
    case CV_32F: return FLOAT_IMAGE;
    default:     return -1;
    }
}

enum CvArithOp { CvArithAdd = 0, CvArithSub, CvArithMul, CvArithDiv };

/* cv_divide / cv_divide_masked 的除零保护（算子级统一口径，2026-10-13）
 *   OpenCV 的 cv::divide：整型输出除零得 0，但浮点输出是 IEEE 语义（±inf / NaN）。
 *   本包口径：**除数为 0 时输出 0，且输出中不出现 inf/NaN**。
 *     ① 除数 == 0 的像素 -> 0（所有类型都显式做，不依赖 cv::divide 在整型上的兜底）
 *     ② 浮点输出中残余的 NaN / ±inf（被除数为 NaN、或数值上溢）也置 0
 *   调用时机：cv::divide 之后。带掩膜的版本必须在「掩膜拷回」之前调用，
 *   否则会把掩膜外本应保留的 imageA 原值一并清成 0。 */
static void divide_guard(const cv::Mat& divisor, cv::Mat& dst)
{
    // ① 除数为 0 -> 0
    dst.setTo(0.0, (divisor == 0));

    // ② 浮点输出：残余的 NaN / ±inf -> 0，保证输出永不出现 inf/NaN
    if (dst.depth() == CV_32F)
    {
        cv::Mat bad = (dst != dst);                       // NaN：唯一自身不相等的值
        const cv::Mat absDst = cv::abs(dst);
        cv::Mat infMask;
        // 阈值取 float 最大值（转成 float 后仍有限，不会把比较退化成 |x| > inf 的假值）
        cv::compare(absDst, cv::Scalar(std::numeric_limits<float>::max()),
                    infMask, cv::CMP_GT);                 // ±inf
        cv::bitwise_or(bad, infMask, bad);
        dst.setTo(0.0, bad);
    }
}

/* 四个算子的公共实现。scale_par 传 0 表示该算子没有 scale 参数。
 * 注意：字符串枚举参数的 temp memory 由调用方（各 HC 入口）HAllocStringMem 分配。 */
static Herror cv_arith_impl(Hproc_handle proc_handle, int op, bool with_mask,
                            INT4_8 dtype_par, INT4_8 scale_par)
{
    Hkey   inA_obj_key, inB_obj_key, mask_obj_key, out_obj_key, out_image_key;
    Himage inA, inB, inMask, outimage;

    HGetObj(proc_handle, 1, 1, &inA_obj_key);
    HGetDImage(proc_handle, inA_obj_key, 1, &inA);
    HGetObj(proc_handle, 2, 1, &inB_obj_key);
    HGetDImage(proc_handle, inB_obj_key, 1, &inB);

    const int inType = arith_cv_type_of_kind(inA.kind);
    if (inType < 0)
        return 30001;   // 仅支持 byte / uint2 / int4 / real 单通道图像
    if (inB.kind != inA.kind)
        return 30002;   // 两图类型不一致
    if (inA.width != inB.width || inA.height != inB.height)
        return 30003;   // 两图尺寸不一致

    if (with_mask)
    {
        HGetObj(proc_handle, 3, 1, &mask_obj_key);
        HGetDImage(proc_handle, mask_obj_key, 1, &inMask);
        if (inMask.kind != BYTE_IMAGE)
            return 30005;   // mask 必须为 byte 单通道
        if (inMask.width != inA.width || inMask.height != inA.height)
            return 30005;   // mask 尺寸须与输入一致
    }

    // dtype：-1/'same' 保持输入类型，其余须能映射到 HALCON 图像类型
    int dtype = -1;
    if (!read_enum_param(proc_handle, dtype_par, kDdepthTable, kDdepthN, &dtype))
    {
        HSetErrText(const_cast<char*>("cv_arith: invalid dtype parameter"));
        return 30006;
    }
    if (dtype != -1 && arith_kind_of_depth(dtype) < 0)
    {
        HSetErrText(const_cast<char*>(
            "cv_arith: dtype has no HALCON image type (use -1/same/u8/u16/s32/f32)"));
        return 30006;
    }
    const int outKind = (dtype == -1) ? inA.kind : arith_kind_of_depth(dtype);
    const int outType = arith_cv_type_of_kind(outKind);

    double scale = 1.0;
    if (scale_par > 0)
    {
        Hcpar sp;
        HGetSPar(proc_handle, scale_par, DOUBLE_PAR, &sp, 1);
        scale = sp.par.d;
    }

    cv::Mat imageA(inA.height, inA.width, inType, arith_pixels_of_kind(inA.kind, inA));
    cv::Mat imageB(inB.height, inB.width, inType, arith_pixels_of_kind(inB.kind, inB));

    HCkP(HNewImage(proc_handle, &outimage, outKind, inA.width, inA.height));
    cv::Mat imageOut(outimage.height, outimage.width, outType,
                     arith_pixels_of_kind(outKind, outimage));

    try
    {
        if (!with_mask)
        {
            switch (op)
            {
            case CvArithAdd: cv::add(imageA, imageB, imageOut, cv::noArray(), dtype); break;
            case CvArithSub: cv::subtract(imageA, imageB, imageOut, cv::noArray(), dtype); break;
            case CvArithMul: cv::multiply(imageA, imageB, imageOut, scale, dtype); break;
            default:         cv::divide(imageA, imageB, imageOut, scale, dtype); break;
            }
            // 除零保护：除数为 0 -> 0，且不残留 inf/NaN
            if (op == CvArithDiv) divide_guard(imageB, imageOut);
        }
        else
        {
            // 掩膜外保持 imageA 原值：先算到临时缓冲，再按掩膜拷回
            cv::Mat tmp(outimage.height, outimage.width, outType);
            switch (op)
            {
            case CvArithAdd: cv::add(imageA, imageB, tmp, cv::noArray(), dtype); break;
            case CvArithSub: cv::subtract(imageA, imageB, tmp, cv::noArray(), dtype); break;
            case CvArithMul: cv::multiply(imageA, imageB, tmp, scale, dtype); break;
            default:         cv::divide(imageA, imageB, tmp, scale, dtype); break;
            }
            // 除零保护放在掩膜拷回之前：掩膜外仍保持 imageA 原值
            if (op == CvArithDiv) divide_guard(imageB, tmp);
            if (outType == inType) imageA.copyTo(imageOut);
            else                   imageA.convertTo(imageOut, outType);
            cv::Mat imageMask(inMask.height, inMask.width, CV_8UC1, (void*)inMask.pixel.b);
            tmp.copyTo(imageOut, imageMask);
        }
    }
    catch (const cv::Exception&)
    {
        return 30004;
    }

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}

Herror HCcv_add(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);   // 枚举字符串读取统一在此分配一次
    return cv_arith_impl(proc_handle, CvArithAdd, false, 1, 0);
}

Herror HCcv_add_masked(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);
    return cv_arith_impl(proc_handle, CvArithAdd, true, 1, 0);
}

Herror HCcv_subtract(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);
    return cv_arith_impl(proc_handle, CvArithSub, false, 1, 0);
}

Herror HCcv_subtract_masked(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);
    return cv_arith_impl(proc_handle, CvArithSub, true, 1, 0);
}

Herror HCcv_multiply(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);
    return cv_arith_impl(proc_handle, CvArithMul, false, 2, 1);
}

Herror HCcv_multiply_masked(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);
    return cv_arith_impl(proc_handle, CvArithMul, true, 2, 1);
}

Herror HCcv_divide(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);
    return cv_arith_impl(proc_handle, CvArithDiv, false, 2, 1);
}

Herror HCcv_divide_masked(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);
    return cv_arith_impl(proc_handle, CvArithDiv, true, 2, 1);
}

/*=============================================================================
 * cv_add_weighted — 加权求和（cv::addWeighted）
 *   支持 8 位 / 16 位 / 浮点(real) 单通道图像，两图类型与尺寸须一致
 *   imageOut = saturate(alpha*imageA + beta*imageB + gamma)
 *===========================================================================*/
Herror HCcv_add_weighted(Hproc_handle proc_handle)
{
    Hkey   inA_obj_key, inB_obj_key, out_obj_key, out_image_key;
    Himage inA, inB, outimage;
    Hcpar  alpha, beta, gamma;

    HGetSPar(proc_handle, 1, DOUBLE_PAR, &alpha, 1);
    HGetSPar(proc_handle, 2, DOUBLE_PAR, &beta, 1);
    HGetSPar(proc_handle, 3, DOUBLE_PAR, &gamma, 1);

    HGetObj(proc_handle, 1, 1, &inA_obj_key);
    HGetDImage(proc_handle, inA_obj_key, 1, &inA);
    HGetObj(proc_handle, 2, 1, &inB_obj_key);
    HGetDImage(proc_handle, inB_obj_key, 1, &inB);

    if (inA.kind != BYTE_IMAGE && inA.kind != UINT2_IMAGE && inA.kind != FLOAT_IMAGE)
        return 30001;   // 仅支持 byte / uint2 / real 单通道图像
    if (inB.kind != inA.kind)
        return 30002;   // 两图类型不一致
    if (inA.width != inB.width || inA.height != inB.height)
        return 30003;   // 两图尺寸不一致

    int  cvType;
    void* pixelsA;
    void* pixelsB;
    switch (inA.kind)
    {
    case BYTE_IMAGE:
        cvType  = CV_8UC1;
        pixelsA = (void*)inA.pixel.b;
        pixelsB = (void*)inB.pixel.b;
        break;
    case UINT2_IMAGE:
        cvType  = CV_16UC1;
        pixelsA = (void*)inA.pixel.u.p;
        pixelsB = (void*)inB.pixel.u.p;
        break;
    default:   // FLOAT_IMAGE
        cvType  = CV_32FC1;
        pixelsA = (void*)inA.pixel.f;
        pixelsB = (void*)inB.pixel.f;
        break;
    }

    cv::Mat imageA(inA.height, inA.width, cvType, pixelsA);
    cv::Mat imageB(inB.height, inB.width, cvType, pixelsB);

    HCkP(HNewImage(proc_handle, &outimage, inA.kind, inA.width, inA.height));
    void* outPixels;
    switch (inA.kind)
    {
    case BYTE_IMAGE:  outPixels = (void*)outimage.pixel.b;   break;
    case UINT2_IMAGE: outPixels = (void*)outimage.pixel.u.p; break;
    default:          outPixels = (void*)outimage.pixel.f;   break;
    }
    cv::Mat imageOut(outimage.height, outimage.width, cvType, outPixels);

    try
    {
        cv::addWeighted(imageA, alpha.par.d, imageB, beta.par.d, gamma.par.d, imageOut);
    }
    catch (const cv::Exception&)
    {
        return 30004;
    }

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}

/*=============================================================================
 * cv_solve — 解线性方程组（cv::solve）
 *   矩阵用 real 单通道图像承载（height=行数, width=列数）
 *   A: m×n，b: m×1 或 m×k → x: n×1 或 n×k
 *   method: DECOMP_LU=0 / DECOMP_SVD=1 / DECOMP_EIG=2 / DECOMP_CHOLESKY=3 / DECOMP_QR=4 / DECOMP_NORMAL=16
 *===========================================================================*/
Herror HCcv_solve(Hproc_handle proc_handle)
{
    Hkey   inA_obj_key, inB_obj_key, out_obj_key, out_image_key;
    Himage inA, inB, outimage;
    Hcpar  method;

    HGetSPar(proc_handle, 1, LONG_PAR, &method, 1);
    HGetObj(proc_handle, 1, 1, &inA_obj_key);
    HGetDImage(proc_handle, inA_obj_key, 1, &inA);
    HGetObj(proc_handle, 2, 1, &inB_obj_key);
    HGetDImage(proc_handle, inB_obj_key, 1, &inB);

    if (inA.kind != FLOAT_IMAGE || inB.kind != FLOAT_IMAGE)
        return 30001;   // 仅支持 real 单通道矩阵

    int m = (int)inA.height, n = (int)inA.width;
    int bcols = (int)inB.width;
    if ((int)inB.height != m)
        return 30002;   // b 的行数须等于 A 的行数

    cv::Mat Af(m, n, CV_32FC1, inA.pixel.f);
    cv::Mat Bf(m, bcols, CV_32FC1, inB.pixel.f);
    cv::Mat A, b, x;
    Af.convertTo(A, CV_64F);
    Bf.convertTo(b, CV_64F);

    try
    {
        if (!cv::solve(A, b, x, (int)method.par.l))
            return 30003;   // 求解失败（奇异/维度不匹配）
    }
    catch (const cv::Exception&)
    {
        return 30004;
    }

    int xrows = x.rows, xcols = x.cols;
    HCkP(HNewImage(proc_handle, &outimage, FLOAT_IMAGE, xcols, xrows));
    cv::Mat xf;
    x.convertTo(xf, CV_32FC1);
    memcpy(outimage.pixel.f, xf.data, (size_t)xrows * xcols * sizeof(float));

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}

/*=============================================================================
 * cv_estimate_affine_2d — 完整仿射变换估计（cv::estimateAffine2D，6 参数）
 *   点坐标用 tuple 输入；输出 HomMat2D(6元素)、Success、InlierCount
 *   method: RANSAC=8 / LMEDS=4
 *===========================================================================*/
Herror HCcv_estimate_affine_2d(Hproc_handle proc_handle)
try
{
    double const* srcRow;
    double const* srcCol;
    double const* dstRow;
    double const* dstCol;
    INT4_8 nSrc, nDst;
    Hcpar  method, ransacThresh, maxIters, confidence, refineIters;

    HGetSPar(proc_handle, 1, LONG_PAR, &method, 1);
    HGetSPar(proc_handle, 2, DOUBLE_PAR, &ransacThresh, 1);
    HGetPElemD(proc_handle, 3, CONV_NONE, &srcRow, &nSrc);
    HGetPElemD(proc_handle, 4, CONV_NONE, &srcCol, &nSrc);
    HGetPElemD(proc_handle, 5, CONV_NONE, &dstRow, &nDst);
    HGetPElemD(proc_handle, 6, CONV_NONE, &dstCol, &nDst);
    HGetSPar(proc_handle, 7, LONG_PAR, &maxIters, 1);
    HGetSPar(proc_handle, 8, DOUBLE_PAR, &confidence, 1);
    HGetSPar(proc_handle, 9, LONG_PAR, &refineIters, 1);

    std::vector<double> hom(6, 0.0);
    INT4_8 success = 0, inliers = 0;

    if (nSrc == nDst && nSrc >= 3)
    {
        cvflow::Affine2DParams ap;
        ap.method = (int)method.par.l; ap.ransacThresh = ransacThresh.par.d;
        ap.maxIters = (int)maxIters.par.l; ap.confidence = confidence.par.d;
        ap.refineIters = (int)refineIters.par.l;

        cvflow::Affine2DResult res;
        if (cvflow::estimate_affine_2d(srcRow, srcCol, dstRow, dstCol,
                                       (int)nSrc, ap, res))
        {
            hom[0] = res.hom[0]; hom[1] = res.hom[1]; hom[2] = res.hom[2];
            hom[3] = res.hom[3]; hom[4] = res.hom[4]; hom[5] = res.hom[5];
            success = 1;
            inliers = res.inliers;
        }
    }

    HPutElem(proc_handle, 1, hom.data(), 6, DOUBLE_PAR);
    HPutElem(proc_handle, 2, &success, 1, LONG_PAR);
    HPutElem(proc_handle, 3, &inliers, 1, LONG_PAR);

    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCcv_estimate_affine_2d: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * cv_threshold_triangle — 三角法自动阈值（cv::threshold + THRESH_TRIANGLE）
 *   仅支持 8 位单通道输入（OpenCV 限制），输出二值图 + 自动阈值
 *===========================================================================*/
Herror HCcv_threshold_triangle(Hproc_handle proc_handle)
{
    Hkey   in_obj_key, out_obj_key, out_image_key;
    Himage inimage, outimage;

    HGetObj(proc_handle, 1, 1, &in_obj_key);
    HGetDImage(proc_handle, in_obj_key, 1, &inimage);

    if (inimage.kind != BYTE_IMAGE)
        return 30001;   // THRESH_TRIANGLE 仅支持 8 位单通道

    cv::Mat imageIn(inimage.height, inimage.width, CV_8UC1, inimage.pixel.b);
    HCkP(HNewImage(proc_handle, &outimage, BYTE_IMAGE, inimage.width, inimage.height));
    cv::Mat imageOut(outimage.height, outimage.width, CV_8UC1, outimage.pixel.b);

    double thresh = 0.0;
    try
    {
        thresh = cv::threshold(imageIn, imageOut, 0, 255,
                               cv::THRESH_BINARY | cv::THRESH_TRIANGLE);
    }
    catch (const cv::Exception&)
    {
        return 30002;
    }

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    HPutElem(proc_handle, 1, &thresh, 1, DOUBLE_PAR);

    return H_MSG_TRUE;
}

/*=============================================================================
 * cv_threshold — 固定阈值分割（cv::threshold）
 *
 *   type 为 OpenCV 枚举整型，直接透传给 cv::threshold：
 *     基础类型（type & 7）：
 *       0 = THRESH_BINARY       （>thresh ? maxval : 0）
 *       1 = THRESH_BINARY_INV   （>thresh ? 0 : maxval）
 *       2 = THRESH_TRUNC        （>thresh ? thresh : 原值）
 *       3 = THRESH_TOZERO       （>thresh ? 原值 : 0）
 *       4 = THRESH_TOZERO_INV   （>thresh ? 0 : 原值）
 *     附加标志（type & ~7，可与基础类型按位或）：
 *       8  = THRESH_OTSU        （大津自动阈值，仅 8 位单通道，thresh 可省略）
 *       16 = THRESH_TRIANGLE    （三角法自动阈值，仅 8 位单通道）
 *     例：8 = 大津+BINARY；9 = 大津+BINARY_INV；17 = 三角法+BINARY_INV
 *
 *   threshUsed 输出实际使用的阈值（OTSU/TRIANGLE 时为自动计算值）。
 *   支持 byte / uint2 / real 单通道（OTSU/TRIANGLE 仅 byte）。
 *===========================================================================*/
Herror HCcv_threshold(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);  // 枚举字符串读取统一在此分配一次（多次分配会泄漏 temp memory）
    Hkey   in_obj_key, out_obj_key, out_image_key;
    Himage inimage, outimage;
    Hcpar  thresh_par, maxval_par;

    HGetSPar(proc_handle, 1, DOUBLE_PAR, &thresh_par, 1);
    HGetSPar(proc_handle, 2, DOUBLE_PAR, &maxval_par, 1);

    /* Type：支持字符串枚举（可以 "|" 组合，如 "binary|otsu"）或整数（向后兼容） */
    static const CvEnumEntry kThreshTypeTable[] = {
        { "binary", 0 }, { "binary_inv", 1 }, { "trunc", 2 },
        { "tozero", 3 }, { "tozero_inv", 4 },
        { "otsu", 8 }, { "triangle", 16 },
        { "thresh_binary", 0 }, { "thresh_binary_inv", 1 }, { "thresh_trunc", 2 },
        { "thresh_tozero", 3 }, { "thresh_tozero_inv", 4 },
        { "thresh_otsu", 8 }, { "thresh_triangle", 16 },
    };
    const size_t kThreshTypeN = sizeof(kThreshTypeTable) / sizeof(kThreshTypeTable[0]);
    int type = 0;
    {
        std::string s;
        bool ok = false;
        if (fetch_str(proc_handle, 3, s) == H_MSG_OK && !s.empty()) {
            type = 0;
            size_t start = 0;
            for (;;) {
                const size_t sep = s.find('|', start);
                std::string tok = (sep == std::string::npos)
                                      ? s.substr(start)
                                      : s.substr(start, sep - start);
                const size_t b = tok.find_first_not_of(" \t");
                const size_t e = tok.find_last_not_of(" \t");
                tok = (b == std::string::npos) ? "" : tok.substr(b, e - b + 1);
                int v = 0;
                char* end = nullptr;
                const long lv = std::strtol(tok.c_str(), &end, 10);
                if (enum_from_string(kThreshTypeTable, kThreshTypeN, tok.c_str(), v))
                    type |= v;
                else if (end && *end == '\0' && !tok.empty())
                    type |= (int)lv;
                else {
                    HSetErrText(const_cast<char*>(
                        "cv_threshold: unknown Type token (e.g. \"binary\",\"otsu\",\"triangle\")"));
                    return 30003;
                }
                if (sep == std::string::npos) break;
                start = sep + 1;
            }
            ok = true;
        } else {
            long v = 0;
            if (fetch_long(proc_handle, 3, v) == H_MSG_OK) { type = (int)v; ok = true; }
        }
        if (!ok) {
            HSetErrText(const_cast<char*>("cv_threshold: invalid Type"));
            return 30003;
        }
    }

    const double thresh = thresh_par.par.d;
    const double maxval = maxval_par.par.d;

    HGetObj(proc_handle, 1, 1, &in_obj_key);
    HGetDImage(proc_handle, in_obj_key, 1, &inimage);

    /* type 拆分：基础类型 = type & 7，自动阈值标志 = type & ~7 */
    const int baseType = type & 7;
    const int flags    = type & ~7;
    if (baseType < 0 || baseType > 4) {
        HSetErrText(const_cast<char*>("cv_threshold: invalid base Type (need 0..4)"));
        return 30001;
    }
    if (flags != 0 && flags != 8 && flags != 16) {
        HSetErrText(const_cast<char*>("cv_threshold: unsupported Type flag (need 0/8/16)"));
        return 30002;
    }
    /* OTSU / TRIANGLE 仅支持 8 位单通道 */
    if ((flags & (8 | 16)) && inimage.kind != BYTE_IMAGE) {
        HSetErrText(const_cast<char*>("cv_threshold: OTSU/TRIANGLE require a byte image"));
        return 30003;
    }

    int cvType = -1;
    switch (inimage.kind)
    {
    case BYTE_IMAGE:  cvType = CV_8UC1;  break;
    case UINT2_IMAGE: cvType = CV_16UC1; break;
    case FLOAT_IMAGE: cvType = CV_32FC1; break;
    default:
        HSetErrText(const_cast<char*>("cv_threshold: unsupported image type"));
        return 30004;
    }

    cv::Mat imageIn(inimage.height, inimage.width, cvType, inimage.pixel.b);
    HCkP(HNewImage(proc_handle, &outimage, inimage.kind, inimage.width, inimage.height));
    cv::Mat imageOut(outimage.height, outimage.width, cvType, outimage.pixel.b);

    double used = 0.0;
    try
    {
        used = cv::threshold(imageIn, imageOut, thresh, maxval, type);
    }
    catch (const cv::Exception&)
    {
        HSetErrText(const_cast<char*>("cv_threshold: cv::threshold failed"));
        return 30005;
    }

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    HPutElem(proc_handle, 1, &used, 1, DOUBLE_PAR);

    return H_MSG_TRUE;
}

/*=============================================================================
 * cv_in_range — 范围阈值（cv::inRange）
 *   逐通道判断像素值是否落在 [Lowerb, Upperb] 闭区间内，所有通道都满足的
 *   像素输出 255、否则 0，输出单通道 byte 掩膜图。
 *
 *   Lowerb / Upperb：实数 tuple，语义同 cv::Scalar（1..4 个分量，按通道序号
 *   对应，未给出的分量按 0 处理）；通道数须 <= 4（OpenCV Scalar 限制）。
 *   支持 byte/int1/uint2/int2/int4/real，其余类型返回 30004。
 *
 *   错误码：30001 分量数不在 1..4 / 30002 通道数不在 1..4 /
 *           30003 各通道尺寸不一致 / 30004 图像类型不支持 / 30005 OpenCV 异常
 *===========================================================================*/
Herror HCcv_in_range(Hproc_handle proc_handle)
{
    Hkey   in_obj_key, out_obj_key, out_image_key;
    Himage outimage;

    /* Lowerb / Upperb：实数 tuple（cv::Scalar 语义） */
    double const* lowerbPtr = nullptr;
    double const* upperbPtr = nullptr;
    INT4_8 nLowerb = 0, nUpperb = 0;
    HGetPElemD(proc_handle, 1, CONV_CAST, &lowerbPtr, &nLowerb);
    HGetPElemD(proc_handle, 2, CONV_CAST, &upperbPtr, &nUpperb);

    if (nLowerb < 1 || nLowerb > 4 || nUpperb < 1 || nUpperb > 4)
    {
        HSetErrText(const_cast<char*>("cv_in_range: Lowerb/Upperb need 1..4 values"));
        return 30001;
    }

    HGetObj(proc_handle, 1, 1, &in_obj_key);

    int nch = 1;
    HNumOfChannels(proc_handle, 1, &nch);
    if (nch < 1 || nch > 4)
    {
        HSetErrText(const_cast<char*>("cv_in_range: channel count must be 1..4"));
        return 30002;
    }

    /* cv::Scalar 语义：未给出的分量按 0 */
    double lowerb[4] = { 0.0, 0.0, 0.0, 0.0 };
    double upperb[4] = { 0.0, 0.0, 0.0, 0.0 };
    for (INT4_8 i = 0; i < nLowerb; ++i) lowerb[i] = lowerbPtr[i];
    for (INT4_8 i = 0; i < nUpperb; ++i) upperb[i] = upperbPtr[i];

    Himage ch1;
    HGetDImage(proc_handle, in_obj_key, 1, &ch1);
    HCkP(HNewImage(proc_handle, &outimage, BYTE_IMAGE, ch1.width, ch1.height));
    cv::Mat maskOut(outimage.height, outimage.width, CV_8UC1, outimage.pixel.b);

    for (INT4_8 c = 1; c <= nch; ++c)
    {
        Himage ch;
        HCkP(HPGetDImage(proc_handle, in_obj_key, c, &ch));

        if (ch.width != ch1.width || ch.height != ch1.height)
        {
            HSetErrText(const_cast<char*>("cv_in_range: channels have different sizes"));
            return 30003;
        }

        int   cvType = -1;
        void* pixels = nullptr;
        switch (ch.kind)
        {
        case BYTE_IMAGE:  cvType = CV_8UC1;  pixels = (void*)ch.pixel.b;   break;
        case INT1_IMAGE:  cvType = CV_8SC1;  pixels = (void*)ch.pixel.i;   break;
        case UINT2_IMAGE: cvType = CV_16UC1; pixels = (void*)ch.pixel.u.p; break;
        case INT2_IMAGE:  cvType = CV_16SC1; pixels = (void*)ch.pixel.s.p; break;
        case INT4_IMAGE:  cvType = CV_32SC1; pixels = (void*)ch.pixel.l;   break;
        case FLOAT_IMAGE: cvType = CV_32FC1; pixels = (void*)ch.pixel.f;   break;
        default:
            HSetErrText(const_cast<char*>("cv_in_range: unsupported image type"));
            return 30004;
        }

        cv::Mat imageIn(ch.height, ch.width, cvType, pixels);
        cv::Mat mask;
        try
        {
            cv::inRange(imageIn, cv::Scalar(lowerb[c - 1]), cv::Scalar(upperb[c - 1]), mask);
            if (c == 1) mask.copyTo(maskOut);
            else        cv::bitwise_and(maskOut, mask, maskOut);
        }
        catch (const cv::Exception&)
        {
            HSetErrText(const_cast<char*>("cv_in_range: cv::inRange failed"));
            return 30005;
        }
    }

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}

/*=============================================================================
 * cv_calc_hist — 计算灰度直方图（cv::calcHist）
 *   支持 8 位 / 16 位 / 浮点单通道；输出 1×HistSize 的 real 直方图
 *===========================================================================*/
Herror HCcv_calc_hist(Hproc_handle proc_handle)
{
    Hkey   in_obj_key, out_obj_key, out_image_key;
    Himage inimage, outimage;
    Hcpar  histSize, rangeMin, rangeMax;

    HGetSPar(proc_handle, 1, LONG_PAR, &histSize, 1);
    HGetSPar(proc_handle, 2, DOUBLE_PAR, &rangeMin, 1);
    HGetSPar(proc_handle, 3, DOUBLE_PAR, &rangeMax, 1);

    HGetObj(proc_handle, 1, 1, &in_obj_key);
    HGetDImage(proc_handle, in_obj_key, 1, &inimage);

    int bins = (int)histSize.par.l;
    if (bins <= 0) return 30001;

    cv::Mat srcF;
    switch (inimage.kind)
    {
    case BYTE_IMAGE:
    {
        cv::Mat t(inimage.height, inimage.width, CV_8UC1, inimage.pixel.b);
        t.convertTo(srcF, CV_32FC1);
        break;
    }
    case UINT2_IMAGE:
    {
        cv::Mat t(inimage.height, inimage.width, CV_16UC1, inimage.pixel.u.p);
        t.convertTo(srcF, CV_32FC1);
        break;
    }
    case FLOAT_IMAGE:
        srcF = cv::Mat(inimage.height, inimage.width, CV_32FC1, inimage.pixel.f);
        break;
    default:
        return 30002;
    }

    float  rangeArr[2] = { (float)rangeMin.par.d, (float)rangeMax.par.d };
    const float* rangesArr[] = { rangeArr };
    int    channels[] = { 0 };
    int    histSz = bins;
    cv::Mat hist;
    try
    {
        cv::calcHist(&srcF, 1, channels, cv::noArray(), hist, 1, &histSz,
                     rangesArr, true, false);
    }
    catch (const cv::Exception&)
    {
        return 30003;
    }

    HCkP(HNewImage(proc_handle, &outimage, FLOAT_IMAGE, bins, 1));
    cv::Mat histC = hist.isContinuous() ? hist : hist.clone();
    memcpy(outimage.pixel.f, histC.data, (size_t)bins * sizeof(float));

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}

/*=============================================================================
 * cv_match_template — 模板匹配（cv::matchTemplate, TM_CCOEFF_NORMED）
 *   仅支持 8 位 / 浮点单通道（OpenCV 限制）；输出 real 得分图
 *===========================================================================*/
Herror HCcv_match_template(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);  // 枚举字符串读取统一在此分配一次（多次分配会泄漏 temp memory）
    Hkey   in_obj_key, tpl_obj_key, out_obj_key, out_image_key;
    Himage inimage, tplimage, outimage;

    HGetObj(proc_handle, 1, 1, &in_obj_key);
    HGetDImage(proc_handle, in_obj_key, 1, &inimage);
    HGetObj(proc_handle, 2, 1, &tpl_obj_key);
    HGetDImage(proc_handle, tpl_obj_key, 1, &tplimage);

    int  cvType;
    void *inPixels, *tplPixels;
    if (inimage.kind == BYTE_IMAGE)
    {
        cvType   = CV_8UC1;
        inPixels = (void*)inimage.pixel.b;
    }
    else if (inimage.kind == FLOAT_IMAGE)
    {
        cvType   = CV_32FC1;
        inPixels = (void*)inimage.pixel.f;
    }
    else
        return 30001;   // 仅支持 byte / real 单通道

    if (tplimage.kind != inimage.kind)
        return 30002;   // 模板类型须与图像一致
    if (tplimage.width > inimage.width || tplimage.height > inimage.height)
        return 30003;   // 模板尺寸不能大于图像

    tplPixels = (tplimage.kind == BYTE_IMAGE) ? (void*)tplimage.pixel.b
                                              : (void*)tplimage.pixel.f;

    int method = 5;
    if (!read_enum_param(proc_handle, 1, kMatchMethodTable, kMatchMethodN, &method))
    {
        HSetErrText(const_cast<char*>(
            "cv_match_template: unknown MethodId (e.g. \"sqdiff_normed\",\"ccoeff_normed\" or 0..5)"));
        return 30005;
    }
    if (method < 0 || method > 5)
    {
        HSetErrText(const_cast<char*>("cv_match_template: methodId must be 0..5 (TM_SQDIFF..TM_CCOEFF_NORMED)"));
        return 30005;
    }

    cv::Mat img(inimage.height, inimage.width, cvType, inPixels);
    cv::Mat tpl(tplimage.height, tplimage.width, cvType, tplPixels);
    cv::Mat result;
    try
    {
        cv::matchTemplate(img, tpl, result, method);
    }
    catch (const cv::Exception&)
    {
        return 30004;
    }

    int rw = result.cols, rh = result.rows;
    HCkP(HNewImage(proc_handle, &outimage, FLOAT_IMAGE, rw, rh));
    memcpy(outimage.pixel.f, result.data, (size_t)rw * rh * sizeof(float));

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}

/*=============================================================================
 * cv_kmeans — K 均值聚类（cv::kmeans）
 *   样本矩阵 Samples: real N×D（N 个样本，每行 D 维）
 *   输出 Labels: real N×1（整数标签），Centers: real K×D
 *===========================================================================*/
Herror HCcv_kmeans(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);  // 枚举字符串读取统一在此分配一次（多次分配会泄漏 temp memory）
    Hkey   in_obj_key, lbl_obj_key, cen_obj_key, out_image_key;
    Himage inimage, lblimage, cenimage;
    Hcpar  K, attempts, termEps, termMaxIter;

    HGetSPar(proc_handle, 1, LONG_PAR, &K, 1);
    HGetSPar(proc_handle, 2, LONG_PAR, &attempts, 1);
    HGetSPar(proc_handle, 3, DOUBLE_PAR, &termEps, 1);
    HGetSPar(proc_handle, 4, LONG_PAR, &termMaxIter, 1);

    HGetObj(proc_handle, 1, 1, &in_obj_key);
    HGetDImage(proc_handle, in_obj_key, 1, &inimage);

    if (inimage.kind != FLOAT_IMAGE)
        return 30001;   // 样本矩阵须为 real

    int k = (int)K.par.l;
    int N = (int)inimage.height, D = (int)inimage.width;
    if (k <= 0 || k > N) return 30002;

    /* 全开放参数：flags（支持字符串枚举或整数：0=RANDOM，1=PP，2=USE_INITIAL_LABEL） */
    int kflags = 1;
    if (!read_enum_param(proc_handle, 5, kKmeansFlagsTable, kKmeansFlagsN, &kflags))
    {
        HSetErrText(const_cast<char*>(
            "cv_kmeans: unknown Flags (\"random\"/\"pp\"/\"use_initial_labels\" or 0..2)"));
        return 30004;
    }
    if (kflags < 0 || kflags > 2)
        return 30004;

    cv::Mat data = cv::Mat(N, D, CV_32FC1, inimage.pixel.f).clone();
    cv::Mat labels, centers;
    try
    {
        cv::kmeans(data, k, labels,
                   cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT,
                                    (int)termMaxIter.par.l, termEps.par.d),
                   (int)attempts.par.l, kflags, centers);
    }
    catch (const cv::Exception& e)
    {
        HSetErrText(const_cast<char*>(e.what()));
        return 30003;
    }

    cv::Mat labelsF, centersC;
    labels.convertTo(labelsF, CV_32FC1);
    centersC = centers.isContinuous() ? centers : centers.clone();

    // 输出 Labels: N×1 real
    HCkP(HNewImage(proc_handle, &lblimage, FLOAT_IMAGE, 1, N));
    memcpy(lblimage.pixel.f, labelsF.data, (size_t)N * sizeof(float));
    HCrObj(proc_handle, 1, &lbl_obj_key);
    HPutDImage(proc_handle, lbl_obj_key, 1, &lblimage, FALSE, &out_image_key);
    HPutRect(proc_handle, lbl_obj_key, lblimage.width, lblimage.height);

    // 输出 Centers: k×D real
    HCkP(HNewImage(proc_handle, &cenimage, FLOAT_IMAGE, D, k));
    memcpy(cenimage.pixel.f, centersC.data, (size_t)k * D * sizeof(float));
    HCrObj(proc_handle, 2, &cen_obj_key);
    HPutDImage(proc_handle, cen_obj_key, 1, &cenimage, FALSE, &out_image_key);
    HPutRect(proc_handle, cen_obj_key, cenimage.width, cenimage.height);

    return H_MSG_TRUE;
}

/*=============================================================================
 * cv_multi_frame_median — 多帧逐像素中值（OpenCV 实现）
 *
 *   对 N 张同尺寸 real 图像逐像素取中位数，输出一张 real 中值图。
 *   要求 N >= 2；N 为偶数时取上中位数（vals[N/2]）。
 *
 *   输入 : images      对象数组，N 张 real 单通道图像，尺寸一致
 *   输出 : imageMedian real 单通道中值图
 *===========================================================================*/
static cv::Mat cvMultiFrameMedian(const std::vector<cv::Mat>& images)
{
    const int N = (int)images.size();
    const int H = images[0].rows;
    const int W = images[0].cols;
    const int total = H * W;
    const int mid = N / 2;

    std::vector<cv::Mat> hold(N);
    std::vector<const float*> ptrs(N);
    for (int i = 0; i < N; ++i) {
        if (images[i].isContinuous()) {
            ptrs[i] = images[i].ptr<float>();
        } else {
            hold[i] = images[i].clone();
            ptrs[i] = hold[i].ptr<float>();
        }
    }

    cv::Mat ref(H, W, CV_32F);
    float* out = ref.ptr<float>();

    if (N == 3) {
        const float* p0 = ptrs[0];
        const float* p1 = ptrs[1];
        const float* p2 = ptrs[2];
        for (int i = 0; i < total; ++i) {
            const float a = p0[i];
            const float b = p1[i];
            const float c = p2[i];
            const float lo = a < b ? a : b;
            const float hi = a < b ? b : a;
            out[i] = c < lo ? lo : (c > hi ? hi : c);
        }
        return ref;
    }

    std::vector<float> vals(N);
    for (int i = 0; i < total; ++i) {
        for (int k = 0; k < N; ++k) vals[k] = ptrs[k][i];

        if (N <= 16) {
            for (int a = 1; a < N; ++a) {
                const float key = vals[a];
                int b = a - 1;
                while (b >= 0 && vals[b] > key) {
                    vals[b + 1] = vals[b];
                    --b;
                }
                vals[b + 1] = key;
            }
        } else {
            std::nth_element(vals.begin(), vals.begin() + mid, vals.end());
        }

        out[i] = vals[mid];
    }

    return ref;
}

Herror HCcv_multi_frame_median(Hproc_handle proc_handle)
try
{
    Hkey   in_obj_key, out_obj_key, out_image_key;
    Himage inimage, outimage;
    INT4_8 num_images = 0;

    HGetObjNum(proc_handle, 1, &num_images);
    if (num_images < 2)
        return 30001;   // 至少需要 2 张图像

    int W = 0, H = 0;
    std::vector<cv::Mat> images;
    images.reserve((size_t)num_images);

    for (INT4_8 k = 1; k <= num_images; ++k)
    {
        HGetObj(proc_handle, 1, k, &in_obj_key);
        HGetDImage(proc_handle, in_obj_key, 1, &inimage);

        if (inimage.kind != FLOAT_IMAGE)
            return 30002;   // 仅支持 real 单通道图像

        if (k == 1)
        {
            W = (int)inimage.width;
            H = (int)inimage.height;
        }
        else if ((int)inimage.width != W || (int)inimage.height != H)
        {
            return 30003;   // 所有图像尺寸必须一致
        }

        images.push_back(cv::Mat(H, W, CV_32FC1, inimage.pixel.f));
    }

    cv::Mat median = cvMultiFrameMedian(images);

    HCkP(HNewImage(proc_handle, &outimage, FLOAT_IMAGE, median.cols, median.rows));
    memcpy(outimage.pixel.f, median.data, (size_t)median.cols * median.rows * sizeof(float));

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}
catch (HalconCpp::HException &e)
{
    const Herror code = e.ErrorCode();
    if (code != H_MSG_TRUE) return code;
    const char *msg = e.ErrorMessage();
    HSetErrText(const_cast<char *>(msg != nullptr && *msg != '\0' ? msg : "HALCON C++ exception"));
    return 30050;
}
catch (const std::exception &e)
{
    HSetErrText(const_cast<char *>(e.what()));
    return 30051;
}
catch (...)
{
    HSetErrText(const_cast<char *>("HCcv_multi_frame_median: unknown C++ exception"));
    return 30052;
}

/*=============================================================================
 * cv_sobel — Sobel 边缘检测（cv::Sobel）
 *   支持 8 位 / 16 位 / 浮点(real) 单通道图像
 *   输出统一为 real（CV_32F），因为梯度结果含符号
 *   Dx/Dy: 导数阶数（0~2，且 Dx+Dy >= 1）
 *   Ksize: 核尺寸（1 / 3 / 5 / 7）
 *   Ddepth: 输出深度（-1 / 3=CV_16S / 5=CV_32F / 6=CV_64F）
 *   Scale / Delta: 缩放系数与偏置
 *   BorderType: OpenCV 边界模式（1=BORDER_REPLICATE 等）
 *===========================================================================*/
Herror HCcv_sobel(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);  // 枚举字符串读取统一在此分配一次（多次分配会泄漏 temp memory）
    Hkey   in_obj_key, out_obj_key, out_image_key;
    Himage inimage, outimage;
Hcpar  dx, dy, ksize, scale, delta;
HGetSPar(proc_handle, 1, LONG_PAR, &dx, 1);
HGetSPar(proc_handle, 2, LONG_PAR, &dy, 1);
HGetSPar(proc_handle, 3, LONG_PAR, &ksize, 1);
HGetSPar(proc_handle, 5, DOUBLE_PAR, &scale, 1);
HGetSPar(proc_handle, 6, DOUBLE_PAR, &delta, 1);
int ddepth = -1;
if (!read_enum_param(proc_handle, 4, kDdepthTable, kDdepthN, &ddepth))
{
    HSetErrText(const_cast<char*>(
        "cv_sobel: unknown Ddepth (e.g. \"same\",\"s16\",\"f32\" or integer)"));
    return 30003;
}
int borderType = cv::BORDER_DEFAULT;
if (!read_enum_param(proc_handle, 7, kBorderTypeTable, kBorderTypeN, &borderType))
{
    HSetErrText(const_cast<char*>(
        "cv_sobel: unknown BorderType (string or integer expected)"));
    return 30003;
}
    HGetObj(proc_handle, 1, 1, &in_obj_key);
    HGetDImage(proc_handle, in_obj_key, 1, &inimage);

    int dxi = (int)dx.par.l;
    int dyi = (int)dy.par.l;
    if (dxi < 0 || dxi > 2 || dyi < 0 || dyi > 2 || (dxi + dyi) < 1)
        return 30001;   // Dx/Dy 必须为 0~2，且至少一个非 0

    int k = (int)ksize.par.l;
    if (k != 1 && k != 3 && k != 5 && k != 7)
        return 30002;   // Ksize 必须为 1 / 3 / 5 / 7

const int dd = ddepth;
if (dd != -1 && dd != CV_16S && dd != CV_32F && dd != CV_64F)
        return 30003;   // Ddepth 非法（支持 -1 / CV_16S / CV_32F / CV_64F）

    int  cvType;
    void* inPixels;
    switch (inimage.kind)
    {
    case BYTE_IMAGE:
        cvType   = CV_8UC1;
        inPixels = (void*)inimage.pixel.b;
        break;
    case UINT2_IMAGE:
        cvType   = CV_16UC1;
        inPixels = (void*)inimage.pixel.u.p;
        break;
    case FLOAT_IMAGE:
        cvType   = CV_32FC1;
        inPixels = (void*)inimage.pixel.f;
        break;
    default:
        return 30004;   // 仅支持 byte / uint2 / real 单通道图像
    }

    cv::Mat imageIn(inimage.height, inimage.width, cvType, inPixels);

    cv::Mat grad;
    try
    {
        cv::Sobel(imageIn, grad, dd, dxi, dyi, k, scale.par.d, delta.par.d, borderType);
    }
    catch (const cv::Exception&)
    {
        return 30005;
    }

    cv::Mat out;
    if (grad.type() == CV_32FC1)
        out = grad;
    else
        grad.convertTo(out, CV_32FC1);

    HCkP(HNewImage(proc_handle, &outimage, FLOAT_IMAGE, out.cols, out.rows));
    memcpy(outimage.pixel.f, out.data, (size_t)out.cols * out.rows * sizeof(float));

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}

/*=============================================================================
 * cv_magnitude — 梯度幅值（cv::magnitude）
 *   支持 8 位 / 16 位 / 浮点(real) 单通道图像，两图类型与尺寸须一致
 *   Magnitude = sqrt(X^2 + Y^2)，输出统一为 real
 *===========================================================================*/
Herror HCcv_magnitude(Hproc_handle proc_handle)
{
    Hkey   inX_obj_key, inY_obj_key, out_obj_key, out_image_key;
    Himage inX, inY, outimage;

    HGetObj(proc_handle, 1, 1, &inX_obj_key);
    HGetDImage(proc_handle, inX_obj_key, 1, &inX);
    HGetObj(proc_handle, 2, 1, &inY_obj_key);
    HGetDImage(proc_handle, inY_obj_key, 1, &inY);

    if (inX.kind != BYTE_IMAGE && inX.kind != UINT2_IMAGE && inX.kind != FLOAT_IMAGE)
        return 30001;   // 仅支持 byte / uint2 / real 单通道图像
    if (inY.kind != inX.kind)
        return 30002;   // 两图类型不一致
    if (inX.width != inY.width || inX.height != inY.height)
        return 30003;   // 两图尺寸不一致

    int  cvType;
    void* pixelsX;
    void* pixelsY;
    switch (inX.kind)
    {
    case BYTE_IMAGE:
        cvType  = CV_8UC1;
        pixelsX = (void*)inX.pixel.b;
        pixelsY = (void*)inY.pixel.b;
        break;
    case UINT2_IMAGE:
        cvType  = CV_16UC1;
        pixelsX = (void*)inX.pixel.u.p;
        pixelsY = (void*)inY.pixel.u.p;
        break;
    default:   // FLOAT_IMAGE
        cvType  = CV_32FC1;
        pixelsX = (void*)inX.pixel.f;
        pixelsY = (void*)inY.pixel.f;
        break;
    }

    cv::Mat X(inX.height, inX.width, cvType, pixelsX);
    cv::Mat Y(inY.height, inY.width, cvType, pixelsY);

    cv::Mat mag;
    try
    {
        /* cv::magnitude 仅支持 32F/64F：byte/uint2 先转 float */
        cv::Mat Xf, Yf;
        X.convertTo(Xf, CV_32F);
        Y.convertTo(Yf, CV_32F);
        cv::magnitude(Xf, Yf, mag);
    }
    catch (const cv::Exception&)
    {
        return 30004;
    }

    HCkP(HNewImage(proc_handle, &outimage, FLOAT_IMAGE, mag.cols, mag.rows));
    memcpy(outimage.pixel.f, mag.data, (size_t)mag.cols * mag.rows * sizeof(float));

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}

/*=============================================================================
 * 灰度形态学（cv::morphologyEx）：图像域 erode/dilate/open/close/gradient/
 *   tophat/blackhat。支持 byte / uint2 / real 单通道
 *   （OpenCV morphologyEx 支持 8U / 16U / 32F）。
 *===========================================================================*/
static Herror gray_morph_run(Hproc_handle proc_handle,
                             int op, int shape, int kw, int kh, int iterations)
{
    Hkey   in_obj_key, out_obj_key, out_image_key;
    Himage inimage, outimage;
    HGetObj(proc_handle, 1, 1, &in_obj_key);
    HGetDImage(proc_handle, in_obj_key, 1, &inimage);

    int  cvType;
    void *inPixels;
    switch (inimage.kind)
    {
    case BYTE_IMAGE:  cvType = CV_8UC1;  inPixels = (void*)inimage.pixel.b;   break;
    case UINT2_IMAGE: cvType = CV_16UC1; inPixels = (void*)inimage.pixel.u.p; break;
    case FLOAT_IMAGE: cvType = CV_32FC1; inPixels = (void*)inimage.pixel.f;   break;
    default:
        return 30001;   // 仅支持 byte / uint2 / real 单通道
    }

    cv::Mat imageIn(inimage.height, inimage.width, cvType, inPixels);
    cv::Mat kernel = cv::getStructuringElement(shape, cv::Size(kw, kh));

    HCkP(HNewImage(proc_handle, &outimage, inimage.kind, inimage.width, inimage.height));
    void *outPixels;
    switch (inimage.kind)
    {
    case BYTE_IMAGE:  outPixels = (void*)outimage.pixel.b;   break;
    case UINT2_IMAGE: outPixels = (void*)outimage.pixel.u.p; break;
    default:          outPixels = (void*)outimage.pixel.f;   break;
    }
    cv::Mat imageOut(outimage.height, outimage.width, cvType, outPixels);

    try
    {
        cv::Mat a, b;
        cv::morphologyEx(imageIn, a, op, kernel);   // morphologyEx 无 iterations 槽，循环实现
        for (int it = 1; it < iterations; ++it)
        {
            cv::morphologyEx(a, b, op, kernel);
            cv::swap(a, b);
        }
        a.copyTo(imageOut);
    }
    catch (const cv::Exception&)
    {
        return 30002;
    }

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);
    return H_MSG_TRUE;
}

/* rect 预设：参数 1/2 = Width/Height */
static Herror gray_morph_rect(Hproc_handle proc_handle, int op)
{
    Hcpar w_par, h_par;
    HGetSPar(proc_handle, 1, LONG_PAR, &w_par, 1);
    HGetSPar(proc_handle, 2, LONG_PAR, &h_par, 1);
    const int kw = (int)w_par.par.l;
    const int kh = (int)h_par.par.l;
    if (kw < 1 || kh < 1)
    {
        HSetErrText(const_cast<char*>("gray morph: Width/Height must be >= 1"));
        return 30003;
    }
    return gray_morph_run(proc_handle, op, cv::MORPH_RECT, kw, kh, 1);
}

/* circle 预设：参数 1 = Radius，核尺寸 = 2R+1 椭圆核 */
static Herror gray_morph_circle(Hproc_handle proc_handle, int op)
{
    Hcpar r_par;
    HGetSPar(proc_handle, 1, DOUBLE_PAR, &r_par, 1);
    if (r_par.par.d < 0.0)
    {
        HSetErrText(const_cast<char*>("gray morph: Radius must be >= 0"));
        return 30003;
    }
    const int k = 2 * (int)std::lround(r_par.par.d) + 1;
    return gray_morph_run(proc_handle, op, cv::MORPH_ELLIPSE, k, k, 1);
}

Herror HCcv_gray_erosion_rect(Hproc_handle proc_handle)
{ return gray_morph_rect(proc_handle, cv::MORPH_ERODE); }
Herror HCcv_gray_dilation_rect(Hproc_handle proc_handle)
{ return gray_morph_rect(proc_handle, cv::MORPH_DILATE); }
Herror HCcv_gray_opening_rect(Hproc_handle proc_handle)
{ return gray_morph_rect(proc_handle, cv::MORPH_OPEN); }
Herror HCcv_gray_closing_rect(Hproc_handle proc_handle)
{ return gray_morph_rect(proc_handle, cv::MORPH_CLOSE); }

Herror HCcv_gray_erosion_circle(Hproc_handle proc_handle)
{ return gray_morph_circle(proc_handle, cv::MORPH_ERODE); }
Herror HCcv_gray_dilation_circle(Hproc_handle proc_handle)
{ return gray_morph_circle(proc_handle, cv::MORPH_DILATE); }
Herror HCcv_gray_opening_circle(Hproc_handle proc_handle)
{ return gray_morph_circle(proc_handle, cv::MORPH_OPEN); }
Herror HCcv_gray_closing_circle(Hproc_handle proc_handle)
{ return gray_morph_circle(proc_handle, cv::MORPH_CLOSE); }

/* 通用灰度形态学：Op/Shape 字符串枚举（或整数），Kwidth/Kheight 核尺寸，Iterations 迭代 */
Herror HCcv_morphology_ex(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);  // 枚举字符串读取统一在此分配一次（多次分配会泄漏 temp memory）
    int op = cv::MORPH_OPEN;
    if (!read_enum_param(proc_handle, 1, kMorphOpTable, kMorphOpN, &op))
    {
        HSetErrText(const_cast<char*>(
            "cv_morphology_ex: unknown Op (\"erode\"/\"dilate\"/\"open\"/\"close\"/\"gradient\"/\"tophat\"/\"blackhat\")"));
        return 30003;
    }
    int shape = cv::MORPH_RECT;
    if (!read_enum_param(proc_handle, 2, kMorphShapeTable, kMorphShapeN, &shape))
    {
        HSetErrText(const_cast<char*>(
            "cv_morphology_ex: unknown Shape (\"rect\"/\"cross\"/\"ellipse\")"));
        return 30003;
    }
    Hcpar kw_par, kh_par, it_par;
    HGetSPar(proc_handle, 3, LONG_PAR, &kw_par, 1);
    HGetSPar(proc_handle, 4, LONG_PAR, &kh_par, 1);
    HGetSPar(proc_handle, 5, LONG_PAR, &it_par, 1);
    const int kw = (int)kw_par.par.l;
    const int kh = (int)kh_par.par.l;
    if (kw < 1 || kh < 1)
    {
        HSetErrText(const_cast<char*>("cv_morphology_ex: Kwidth/Kheight must be >= 1"));
        return 30003;
    }
    int iterations = (int)it_par.par.l;
    if (iterations < 1) iterations = 1;

    return gray_morph_run(proc_handle, op, shape, kw, kh, iterations);
}

/*=============================================================================
 * cv_gaussian_kernel — 生成高斯核（real / float32 单通道图像）
 *   1:1 封装 cv::getGaussianKernel：输出 ksize×1 列向量（CV_32F，元素和=1），
 *   与库函数返回值完全一致，可直接作 cv_sep_filter2d 的 kernelX/kernelY。
 *   本算子不加形状参数/不做外积（保持与原接口一致）。
 *===========================================================================*/
Herror HCcv_gaussian_kernel(Hproc_handle proc_handle)
{
    Hkey   out_obj_key, out_image_key;
    Himage outimage;

    Hcpar ksize_par, sigma_par;
    HGetSPar(proc_handle, 1, LONG_PAR, &ksize_par, 1);
    HGetSPar(proc_handle, 2, DOUBLE_PAR, &sigma_par, 1);

    const int ksize = (int)ksize_par.par.l;
    if (ksize < 1)
    {
        HSetErrText(const_cast<char*>("cv_gaussian_kernel: ksize must be >= 1"));
        return 30001;
    }

    cv::Mat kernel;
    try
    {
        /* 与 cv::getGaussianKernel 完全一致：ksize×1、CV_32F、元素和归一化为 1 */
        kernel = cv::getGaussianKernel(ksize, sigma_par.par.d, CV_32F);
    }
    catch (const cv::Exception&)
    {
        HSetErrText(const_cast<char*>
            ("cv_gaussian_kernel: cv::getGaussianKernel failed"));
        return 30002;
    }

    if (kernel.type() != CV_32F || !kernel.isContinuous() ||
        kernel.rows != ksize || kernel.cols != 1)
    {
        HSetErrText(const_cast<char*>
            ("cv_gaussian_kernel: unexpected kernel layout (OpenCV behavior changed?)"));
        return 30002;
    }

    HCkP(HNewImage(proc_handle, &outimage, FLOAT_IMAGE, 1, ksize));
    memcpy(outimage.pixel.f, kernel.ptr<float>(0), sizeof(float) * (size_t)ksize);

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}

/*=============================================================================
 * cv_sep_filter2d — 可分离线性滤波（cv::sepFilter2D）
 *   kernelX（1×N 行向量）逐行卷积 + kernelY（N×1 列向量）逐列卷积：
 *   与二维卷积结果等价，但每像素运算量为 O(kx+ky) 而非 O(kx*ky)。
 *   典型搭配：cv_gaussian_kernel 的 'row'/'col' 形状生成可分离高斯核。
 *   输出类型由 Ddepth 决定（-1/'same' = 输入类型）。
 *===========================================================================*/
Herror HCcv_sep_filter2d(Hproc_handle proc_handle)
{
    HAllocStringMem(proc_handle, 1024);  // 枚举字符串读取统一在此分配一次（多次分配会泄漏 temp memory）
    Hkey   in_obj_key, kx_obj_key, ky_obj_key, out_obj_key, out_image_key;
    Himage inimage, kximage, kyimage, outimage;

    HGetObj(proc_handle, 1, 1, &in_obj_key);
    HGetDImage(proc_handle, in_obj_key, 1, &inimage);
    HGetObj(proc_handle, 2, 1, &kx_obj_key);
    HGetDImage(proc_handle, kx_obj_key, 1, &kximage);
    HGetObj(proc_handle, 3, 1, &ky_obj_key);
    HGetDImage(proc_handle, ky_obj_key, 1, &kyimage);

    if (kximage.kind != FLOAT_IMAGE || kyimage.kind != FLOAT_IMAGE)
        return 30001;   // 两个核都必须为 real 单通道图像
    /* 两个核都必须是一维核（行向量 1×N 或列向量 N×1）。OpenCV 惯用法是两个参数
     * 传同一个核（rows+cols-1 = N 同样成立），此处不限定朝向，只拦二维核误用 */
    if ((kximage.height != 1 && kximage.width != 1) ||
        (kyimage.height != 1 && kyimage.width != 1))
        return 30002;   // 传了二维核（sepFilter2D 只接受可分离的一维核）

    const int inType = arith_cv_type_of_kind(inimage.kind);
    if (inType < 0)
        return 30004;   // 仅支持 byte / uint2 / real 单通道图像

    Hcpar anchorX, anchorY, delta;
    HGetSPar(proc_handle, 2, LONG_PAR, &anchorX, 1);
    HGetSPar(proc_handle, 3, LONG_PAR, &anchorY, 1);
    HGetSPar(proc_handle, 4, DOUBLE_PAR, &delta, 1);

    int ddepth = -1;
    if (!read_enum_param(proc_handle, 1, kDdepthTable, kDdepthN, &ddepth))
    {
        HSetErrText(const_cast<char*>(
            "cv_sep_filter2d: unknown Ddepth (e.g. \"same\",\"u8\",\"f32\" or integer)"));
        return 30005;
    }
    if (!filter_ddepth_ok(ddepth))
    {
        HSetErrText(const_cast<char*>(
            "cv_sep_filter2d: Ddepth must be -1/same/u8/u16/f32"));
        return 30006;
    }
    int borderType = cv::BORDER_DEFAULT;
    if (!read_enum_param(proc_handle, 5, kBorderTypeTable, kBorderTypeN, &borderType))
    {
        HSetErrText(const_cast<char*>(
            "cv_sep_filter2d: unknown BorderType (string or integer expected)"));
        return 30005;
    }

    const int outKind = (ddepth == -1) ? inimage.kind : arith_kind_of_depth(ddepth);

    cv::Mat imageIn(inimage.height, inimage.width, inType,
                    arith_pixels_of_kind(inimage.kind, inimage));
    cv::Mat kernelX((int)kximage.height, (int)kximage.width, CV_32FC1, kximage.pixel.f);
    cv::Mat kernelY((int)kyimage.height, (int)kyimage.width, CV_32FC1, kyimage.pixel.f);

    HCkP(HNewImage(proc_handle, &outimage, outKind, inimage.width, inimage.height));
    cv::Mat imageOut(outimage.height, outimage.width, arith_cv_type_of_kind(outKind),
                     arith_pixels_of_kind(outKind, outimage));

    try
    {
        cv::sepFilter2D(imageIn, imageOut, ddepth, kernelX, kernelY,
                        cv::Point((int)anchorX.par.l, (int)anchorY.par.l),
                        delta.par.d, borderType);
    }
    catch (const cv::Exception&)
    {
        return 30003;
    }

    HCrObj(proc_handle, 1, &out_obj_key);
    HPutDImage(proc_handle, out_obj_key, 1, &outimage, FALSE, &out_image_key);
    HPutRect(proc_handle, out_obj_key, outimage.width, outimage.height);

    return H_MSG_TRUE;
}