/*=============================================================================
 * cv_region — cvr.hpp：全部公开声明（单文件约定）
 *=============================================================================
 * 说明：cv_region 现在是「1 个头 + 1 个实现」的静态库（cvr_core），本文件由原
 *       12 个 .hpp / 12 个 .cpp 机械合并而成，段落顺序与下表一致（原文件 → 段落）：
 *   include/cvr/ransac_interface.h     RANSAC 枚举 / 结构 / 句柄式 C 接口（test_m8_ransac 与配套实现）
 *   include/cvr/cvr_types.hpp          基础类型：RLE chord 编码、坐标与游程类型
 *   include/cvr/cvr_region.hpp         region 本体与基本属性
 *   include/cvr/cvr_ops.hpp            集合运算 / ROI / 生成
 *   include/cvr/cvr_conn.hpp           连通域与孔洞
 *   include/cvr/cvr_morph.hpp          形态学
 *   include/cvr/cvr_feat.hpp           形状特征
 *   include/cvr/cvr_shape.hpp          形状变换 / 矩形圆生成
 *   include/cvr/cvr_select.hpp         select_shape
 *   include/cvr/cvr_measure.hpp        1D 边缘测量
 *   src/ransac_core.h                  ransac::CoreOptions / CoreResult / ransac_run（原内部头，扩展包 supply 需要）
 *   include/cvr/cvr_io.hpp             OpenCV 桥（可选；需定义 CVR_WITH_OPENCV）
 *   include/cvr/cvr_c_api.h            遗留 C ABI（当前无人调用，保留兼容）
 *
 * 外部工程集成（两种方式任选）：
 *   1) CMake 工程（推荐）：对本目录 `cmake --install` 后
 *        find_package(cvr_core CONFIG REQUIRED)
 *        target_link_libraries(app PRIVATE cvr::cvr_core)
 *   2) 源码级：把本文件 + cvr.cpp 两个文件拷走即可，无需本仓库其它东西；
 *   - 语言/标准：C++17；ransac / measure 已迁去 cv_flow，本库依赖 = STL + **Eigen**
 *     （仅 cv_shape_trans_ex 段用：2x2 相似变换 SVD + 最小二乘；Eigen 是 header-only，无 .lib/.dll）；
 *   - **不需要 OpenCV**：<opencv2/core.hpp> 在文件末尾 #ifdef CVR_WITH_OPENCV 段内，
 *     要用 region<->mask 互转才定义该宏并补 OpenCV 头/库；
 *   - 本文件与 cvr.cpp 是 UTF-8 **with BOM**（含中文注释），拷到别处请保持；
 *     调用方自己的含中文源文件也要 BOM 或 /utf-8，否则 MSVC 按 936 解码会吞行（C4819）。
 *
 * 约定（务必遵守）：
 *   1. 新增算子/函数直接加进本文件对应段落，**非必要不要新建文件**；
 *   2. 不在这里写内部 include：内部依赖已折叠（model_expression.h / optimizer.h /
 *      ransac_core.h 的声明在 本文件）；
 *   3. OpenCV 桥（cvr_io）与遗留 C ABI 在文件末尾，分别由 CVR_WITH_OPENCV 宏控制；
 *   4. 该头用 `#pragma once`，禁止再拆分子头。
 *===========================================================================*/

#include <stddef.h>
#include <cstdint>
#include <string>
#include <vector>
#include <stdint.h>
#include <stdexcept>   // ransac::ExprInvalid / ExprBudgetExceeded（std::runtime_error）

/*===========================================================================
 * 基础类型：RLE chord 编码、坐标与游程类型
 * （原 include/cvr/cvr_types.hpp）
 *=========================================================================*/
namespace cvr {

// ----------------------------------------------------------------------------
// 基本类型（与 HALCON 类型无关，内部统一 32/64 位）
// ----------------------------------------------------------------------------
using CvrCoord  = int32_t;   // 行/列坐标，内部统一 32 位
using CvrChords = int64_t;   // run 计数，对齐 HALCON 的 HITEMCNT

constexpr double CVR_INF_VAL = 1e30;
constexpr double CVR_PI      = 3.14159265358979323846;

// ----------------------------------------------------------------------------
// 错误处理：L1 纯函数返回 bool，错误信息通过 thread_local 字符串传递
// ----------------------------------------------------------------------------
const char* cvr_last_error() noexcept;
void        cvr_set_last_error(const std::string& msg) noexcept;
void        cvr_clear_last_error() noexcept;

// ----------------------------------------------------------------------------
// 特征缓存标志（与 HALCON HFeatureFlags 语义对应，但位布局独立）
// ----------------------------------------------------------------------------
struct CvrFeatureFlags {
    uint32_t shape              : 1;
    uint32_t is_convex          : 1;
    uint32_t is_filled          : 1;
    uint32_t is_connected4      : 1;
    uint32_t is_connected8      : 1;
    uint32_t is_thin            : 1;
    uint32_t circularity        : 1;
    uint32_t compactness        : 1;
    uint32_t contlength         : 1;
    uint32_t convexity          : 1;
    uint32_t phi                : 1;
    uint32_t elliptic_axis      : 1;  // ra, rb
    uint32_t elliptic_shape     : 1;  // ra_, rb_
    uint32_t excentricity       : 1;  // anisometry, bulkiness, structure_factor
    uint32_t moments            : 1;  // m11, m20, m02, ia, ib
    uint32_t center_area        : 1;  // row, col, area
    uint32_t smallest_rectangle1: 1;  // row1, col1, row2, col2
    uint32_t smallest_rectangle2: 1;  // row_rect, col_rect, phi_rect, length1, length2
    uint32_t smallest_circle    : 1;  // row_circle, col_circle, radius
    uint32_t min_max_chord      : 1;
    uint32_t min_max_chord_gap  : 1;
    uint32_t rectangularity     : 1;
    uint32_t reserved           : 10;

    CvrFeatureFlags() noexcept { *reinterpret_cast<uint32_t*>(this) = 0; }

    void reset() noexcept { *reinterpret_cast<uint32_t*>(this) = 0; }
    bool any() const noexcept { return *reinterpret_cast<const uint32_t*>(this) != 0; }
    uint32_t raw() const noexcept { return *reinterpret_cast<const uint32_t*>(this); }
};

static_assert(sizeof(CvrFeatureFlags) == sizeof(uint32_t),
              "CvrFeatureFlags must pack into 32 bits");

} // namespace cvr

/*===========================================================================
 * region 本体与基本属性
 * （原 include/cvr/cvr_region.hpp）
 *=========================================================================*/
namespace cvr {

// ----------------------------------------------------------------------------
// 单条 chord/run：与 HALCON Hrun 语义一致
//   r  = 行号
//   cb = 起始列（包含）
//   ce = 结束列（包含）
// 不变量：cb <= ce；同一行多个 run 不重叠、不相接（相接必须合并）
// ----------------------------------------------------------------------------
struct CvrRun {
    CvrCoord r;
    CvrCoord cb;
    CvrCoord ce;
};

// ----------------------------------------------------------------------------
// 特征缓存（惰性计算）
// flags == 0 表示没有任何特征被计算过
// ----------------------------------------------------------------------------
struct CvrFeature {
    CvrFeatureFlags flags;

    // shape
    uint8_t  shape = 0;
    bool     is_convex = false;
    bool     is_filled = false;
    bool     is_connected4 = false;
    bool     is_connected8 = false;
    bool     is_thin = false;

    // scalar features
    double circularity  = 0.0;
    double compactness  = 0.0;
    double contlength   = 0.0;
    double convexity    = 0.0;
    double phi          = 0.0;
    double ra = 0.0, rb = 0.0;
    double ra_ = 0.0, rb_ = 0.0;
    double anisometry = 0.0, bulkiness = 0.0, structure_factor = 0.0;

    // moments
    double m11 = 0.0, m20 = 0.0, m02 = 0.0, ia = 0.0, ib = 0.0;

    // center / area
    double   row = 0.0, col = 0.0;
    CvrChords area = 0;

    // smallest rectangle1 (axis-aligned bbox)
    CvrCoord row1 = 0, col1 = 0, row2 = -1, col2 = -1;

    // smallest rectangle2 (oriented bbox)
    double row_rect = 0.0, col_rect = 0.0, phi_rect = 0.0;
    double length1 = 0.0, length2 = 0.0;

    // smallest outer circle
    double row_circle = 0.0, col_circle = 0.0, radius = 0.0;

    // chord statistics
    CvrCoord min_chord = 0, max_chord = 0;
    CvrCoord min_chord_gap = 0, max_chord_gap = 0;

    double rectangularity = 0.0;
};

// ----------------------------------------------------------------------------
// Region 主结构
// ----------------------------------------------------------------------------
struct CvrRegion {
    std::vector<CvrRun> runs;
    bool                is_compl = false;
    // 惰性特征缓存：cvr_feature_* 在 const 引用下按需填充（故为 mutable），
    // flags 位表示对应字段有效；修改 runs 后必须调用 cvr_region_invalidate()。
    mutable CvrFeature  feature;
};

// ----------------------------------------------------------------------------
// 比较与排序
// ----------------------------------------------------------------------------
inline bool cvr_run_less(const CvrRun& a, const CvrRun& b) noexcept {
    if (a.r != b.r) return a.r < b.r;
    if (a.cb != b.cb) return a.cb < b.cb;
    return a.ce < b.ce;
}

// ----------------------------------------------------------------------------
// 不变量维护
// ----------------------------------------------------------------------------

// 重置特征缓存（修改 runs 后必须调用）
void cvr_region_invalidate(CvrRegion& r) noexcept;

// 排序 + 合并相邻/重叠 run；完成后 region 满足 chord 三条件
bool cvr_region_normalize(CvrRegion& r);

// 判断 region 是否为空（考虑 is_compl）
bool cvr_region_is_empty(const CvrRegion& r, CvrCoord w, CvrCoord h) noexcept;

// 物化补集：将 is_compl 展开为普通 runs（结果 is_compl=false）
// 需要定义域 w,h；失败返回 false
bool cvr_region_materialize(const CvrRegion& r, CvrCoord w, CvrCoord h,
                            CvrRegion& out);

// 计算并返回轴对齐包围盒；结果写入 out 参数
bool cvr_region_bbox(const CvrRegion& r, CvrCoord& row1, CvrCoord& col1,
                     CvrCoord& row2, CvrCoord& col2);

// 行视图：访问某一行在 [0, w-1] 区间内的前景段
// 返回该行所有 run 的 [begin, end) 索引对
bool cvr_region_row_ranges(const CvrRegion& r, CvrCoord row,
                           size_t& begin, size_t& end);

// 调试辅助：检查 region 是否满足所有不变量
bool cvr_region_check_invariants(const CvrRegion& r) noexcept;

} // namespace cvr

/*===========================================================================
 * 集合运算 / ROI / 生成
 * （原 include/cvr/cvr_ops.hpp）
 *=========================================================================*/
namespace cvr {

// ====== 集合代数 ======
// 所有涉及补集的算子都需要定义域 (w,h) 以在必要时物化补集。
// 输出 is_compl 恒为 false（complement 除外，它只翻转标记）。

// Halcon: union1(Regions : RegionUnion : : )
bool cvr_union1(const std::vector<CvrRegion>& regions,
                CvrCoord w, CvrCoord h, CvrRegion& out);

// Halcon: union2(Region1, Region2 : RegionUnion : : )
bool cvr_union2(const CvrRegion& r1, const CvrRegion& r2,
                CvrCoord w, CvrCoord h, CvrRegion& out);

// Halcon: intersection(Region1, Region2 : RegionIntersection : : )
bool cvr_intersection(const CvrRegion& r1, const CvrRegion& r2,
                      CvrCoord w, CvrCoord h, CvrRegion& out);

// Halcon: difference(Region1, Region2 : RegionDifference : : )
// out = r1 - r2
bool cvr_difference(const CvrRegion& r1, const CvrRegion& r2,
                    CvrCoord w, CvrCoord h, CvrRegion& out);

// Halcon: complement(Region : RegionComplement : : )
bool cvr_complement(const CvrRegion& r, CvrRegion& out);

// Halcon: symm_difference(Region1, Region2 : RegionDifference : : )
bool cvr_symm_difference(const CvrRegion& r1, const CvrRegion& r2,
                         CvrCoord w, CvrCoord h, CvrRegion& out);

} // namespace cvr

/*===========================================================================
 * 连通域与孔洞
 * （原 include/cvr/cvr_conn.hpp）
 *=========================================================================*/
namespace cvr {

// Halcon: connection(Region : ConnectedRegions : : )
// connectivity: 4 或 8（默认 8，和 Halcon 一致）
bool cvr_connection(const CvrRegion& r, int connectivity,
                    CvrCoord w, CvrCoord h,
                    std::vector<CvrRegion>& out);

} // namespace cvr

/*===========================================================================
 * 形态学
 * （原 include/cvr/cvr_morph.hpp）
 *=========================================================================*/
namespace cvr {

// ====== 结构元（Halcon 里用 gen_circle / gen_rectangle1 生成） ======
// 约定：结构元的 runs 坐标是相对参考点 (0,0) 的偏移，可以是负数

// Halcon: gen_circle(StructElement, Row, Column, Radius)
CvrRegion cvr_gen_circle(CvrCoord row, CvrCoord col, double radius);

// Halcon: gen_rectangle1(StructElement, Row1, Column1, Row2, Column2)
CvrRegion cvr_gen_rectangle1(CvrCoord r1, CvrCoord c1, CvrCoord r2, CvrCoord c2);

// 便捷：以 (0,0) 为中心的圆/矩形/十字
CvrRegion cvr_se_disk(int radius);
CvrRegion cvr_se_rect(int w, int h);
CvrRegion cvr_se_cross(int radius);

// 结构元转置（开运算的膨胀要用转置）
bool cvr_se_transpose(const CvrRegion& se, CvrRegion& out);

// ====== 形态学 ======
// Halcon: dilation1(Region : RegionDilation : StructElement, Iterations : )
bool cvr_dilation1(const CvrRegion& r, const CvrRegion& se, int iterations,
                   CvrCoord w, CvrCoord h, CvrRegion& out);

// Halcon: erosion1(Region : RegionErosion : StructElement, Iterations : )
bool cvr_erosion1(const CvrRegion& r, const CvrRegion& se, int iterations,
                  CvrCoord w, CvrCoord h, CvrRegion& out);

// Halcon: opening(Region : RegionOpening : StructElement : )
bool cvr_opening(const CvrRegion& r, const CvrRegion& se,
                 CvrCoord w, CvrCoord h, CvrRegion& out);

// Halcon: closing(Region : RegionClosing : StructElement : )
bool cvr_closing(const CvrRegion& r, const CvrRegion& se,
                 CvrCoord w, CvrCoord h, CvrRegion& out);

// Halcon: fill_up(Region : RegionFill : : )
bool cvr_fill_up(const CvrRegion& r, CvrCoord w, CvrCoord h, CvrRegion& out);

} // namespace cvr

/*===========================================================================
 * 形状特征
 * （原 include/cvr/cvr_feat.hpp）
 *=========================================================================*/
namespace cvr {

// ----------------------------------------------------------------------------
// 形状特征计算（惰性缓存由调用方通过 CvrRegion.feature 维护）
// 所有函数：输入 region 必须已 normalize；输出 is_compl=false
// ----------------------------------------------------------------------------

// 面积与重心
bool cvr_feature_area_center(const CvrRegion& r,
                             double& row, double& col, CvrChords& area);

// 二阶中心矩
bool cvr_feature_moments(const CvrRegion& r,
                         double& m11, double& m20, double& m02);

// 椭圆等效轴：ra（长半轴）、rb（短半轴）、phi（主轴与列轴夹角，弧度）
bool cvr_feature_elliptic_axis(const CvrRegion& r,
                               double& ra, double& rb, double& phi);

// 轮廓长度 —— HALCON contlength 口径：轮廓点 = 边界像素中心，相邻轮廓点沿坐标轴
// 方向距离计 1、对角方向计 sqrt(2)；孔洞轮廓不计；空区域为 0。
// ⇒ 实心 W x H 矩形 = 2*((W-1)+(H-1))（51x81 → 260 与 HALCON 一致；8x8 → 28；
//   单像素 → 0）。实现见 cvr.cpp 的 contlength_compute（Moore 边界跟踪）。
bool cvr_feature_contlength(const CvrRegion& r, double& contlength);

// 凸包 + 凸度
bool cvr_feature_convexity(const CvrRegion& r, double& convexity, bool& is_convex);

// 轴对齐包围盒（rectangle1）
bool cvr_feature_smallest_rectangle1(const CvrRegion& r,
                                     CvrCoord& row1, CvrCoord& col1,
                                     CvrCoord& row2, CvrCoord& col2);

// 最小外接旋转矩形（rectangle2）
bool cvr_feature_smallest_rectangle2(const CvrRegion& r,
                                     double& row, double& col,
                                     double& phi, double& length1, double& length2);

// 最小外接圆
bool cvr_feature_smallest_circle(const CvrRegion& r,
                                 double& row, double& col, double& radius);

// 紧凑度 / 圆度（Halcon compactness = contlength^2 / (4*pi*area)）
bool cvr_feature_compactness(const CvrRegion& r, double& compactness);
bool cvr_feature_circularity(const CvrRegion& r, double& circularity);

// 矩形度
bool cvr_feature_rectangularity(const CvrRegion& r, double& rectangularity);

// 按名称查特征（Halcon 风格小写）
// 支持的名称：
//   "area", "row", "column", "width", "height",
//   "row1","column1","row2","column2",
//   "row_rect","column_rect","phi_rect","length1","length2",
//   "row_circle","column_circle","radius",
//   "contlength", "convexity", "compactness", "circularity", "rectangularity",
//   "anisometry", "bulkiness", "structure_factor",
//   "phi", "ra", "rb"
bool cvr_get_feature(const CvrRegion& r, const std::string& name, double& value);

// 批量按名称取特征，结果按行输出 [N_regions x N_features]
bool cvr_region_features(const std::vector<CvrRegion>& regions,
                         const std::vector<std::string>& names,
                         std::vector<double>& values);

// ----------------------------------------------------------------------------
// 特征缓存掩码（供“预计算”接口使用，如 HALCON 侧 cv_connection_ex 的 CacheFeatures）
//   位与 CvrFeatureFlags 对应；名字大小写不敏感，与 cvr_get_feature 同一套口径。
//   组合名：none / all / basic（O(runs) 级）/ hull（凸包族，最贵）。
// ----------------------------------------------------------------------------
enum CvrFeatureBits : uint32_t {
    CVR_FC_NONE           = 0u,
    CVR_FC_CENTER_AREA    = 1u << 0,   // area / row / column（一次遍历同时得到）
    CVR_FC_MOMENTS        = 1u << 1,   // m11 / m20 / m02
    CVR_FC_ELLIPTIC_AXIS  = 1u << 2,   // ra / rb / phi（依赖 moments + center_area）
    CVR_FC_EXCENTRICITY   = 1u << 3,   // anisometry / bulkiness / structure_factor
    CVR_FC_CONT_LENGTH    = 1u << 4,   // contlength
    CVR_FC_CONVEXITY      = 1u << 5,   // convexity（含 is_convex；内部建凸包）
    CVR_FC_CIRCULARITY    = 1u << 6,   // 依赖 convexity + contlength + center_area
    CVR_FC_COMPACTNESS    = 1u << 7,   // 依赖 contlength + center_area
    CVR_FC_RECTANGULARITY = 1u << 8,   // 依赖 convexity + center_area + rectangle2
    CVR_FC_RECTANGLE1     = 1u << 9,   // row1/column1/row2/column2/width/height
    CVR_FC_RECTANGLE2     = 1u << 10,  // row_rect/column_rect/phi_rect/length1/length2
    CVR_FC_CIRCLE         = 1u << 11,  // row_circle/column_circle/radius
    CVR_FC_BASIC          = CVR_FC_CENTER_AREA | CVR_FC_RECTANGLE1 | CVR_FC_MOMENTS
                            | CVR_FC_CONT_LENGTH,
    CVR_FC_HULL           = CVR_FC_CONVEXITY | CVR_FC_RECTANGLE2 | CVR_FC_CIRCLE,
    CVR_FC_ALL            = CVR_FC_CENTER_AREA | CVR_FC_MOMENTS | CVR_FC_ELLIPTIC_AXIS
                            | CVR_FC_EXCENTRICITY | CVR_FC_CONT_LENGTH | CVR_FC_CONVEXITY
                            | CVR_FC_CIRCULARITY | CVR_FC_COMPACTNESS
                            | CVR_FC_RECTANGULARITY | CVR_FC_RECTANGLE1
                            | CVR_FC_RECTANGLE2 | CVR_FC_CIRCLE
};

// 单个名字 -> 位集合（大小写不敏感；未知名字返回 false，掩码不变）
bool cvr_feature_mask_name(const std::string& name, uint32_t& bits);

// 名字列表 -> 掩码（逐个解析并按位或；任一名未知返回 false 并 set_last_error）
bool cvr_feature_mask_parse(const std::vector<std::string>& names, uint32_t& mask);

// 按掩码预计算特征并写入 r.feature 缓存（幂等：已在缓存中的组直接跳过）。
// 返回本次新置位的位数；某组计算失败不置位、也不中断其它组（错误文本被清空）。
uint32_t cvr_region_precompute_features(const CvrRegion& r, uint32_t mask);

// ----------------------------------------------------------------------------
// Halcon: gray_features(Regions, Image : : Features : Value) —— 灰度特征
// 像素类型（depth 决定 gray 指向的实际类型）：
//   CVR_GRAY_U8  -> uint8_t*   (byte / direction / cyclic)
//   CVR_GRAY_S8  -> int8_t*    (int1，signed)
//   CVR_GRAY_U16 -> uint16_t*  (uint2)
//   CVR_GRAY_S16 -> int16_t*   (int2)
//   CVR_GRAY_S32 -> int32_t*   (int4)
//   CVR_GRAY_S64 -> int64_t*   (int8)
//   CVR_GRAY_F32 -> float*     (real)
//   CVR_GRAY_F64 -> double*    (real, double 缓冲)
enum CvrGrayDepth {
    CVR_GRAY_U8  = 0, CVR_GRAY_S8  = 1, CVR_GRAY_U16 = 2, CVR_GRAY_S16 = 3,
    CVR_GRAY_S32 = 4, CVR_GRAY_S64 = 5, CVR_GRAY_F32 = 6, CVR_GRAY_F64 = 7
};

// 单区域灰度特征。name ∈ {"area","row","column","mean","deviation","min","max","median"}
//   area      = Σ g                    （灰度体积，同 HALCON area_center_gray）
//   row/column= Σ r·g / Σ g, Σ c·g / Σ g（灰度重心）
//   mean      = Σ g / F；deviation = sqrt(Σ (g-mean)^2 / F)   （F = 区域像素数）
//   min/max   = 区域内灰度极值
//   median    = 同 HALCON gray_features 的 'median'（hrun 实测口径）：
//               n 偶数取中间两值平均；n 奇数(>=3) **跳过正中间元素**、
//               取左右相邻两值的平均；n==1 取自身。整数图 round(x+0.5)，
//               实数图保留小数。整数小跨度走精确桶直方图，否则 nth_element。
// 区域按图像尺寸裁剪；runs 需按 (r, cb) 有序（构造时保证）。
bool cvr_gray_feature(const CvrRegion& r, const void* gray, int width, int height,
                      CvrGrayDepth depth, const std::string& name, double& value);

// 批量：结果按行输出 [N_regions x N_features]，顺序同 cvr_region_features
bool cvr_gray_features(const std::vector<CvrRegion>& regions, const void* gray,
                       int width, int height, CvrGrayDepth depth,
                       const std::vector<std::string>& names,
                       std::vector<double>& values);

// ----------------------------------------------------------------------------
// 图像 <-> region 互转（对应算子 cv_bin_to_region / cv_region_to_bin）
//   * 纯 C++，不依赖 OpenCV：调用方自备灰度缓冲 + 尺寸 + CvrGrayDepth
//   * 与 OpenCV 门控的 cvr_region_to_mask / cvr_region_from_mask 的区别：
//     那两个只处理 0/1 mask；这里是「任意数值类型 + 阈值」/「写前景背景值」。
//   图像 -> region：gray >= threshold 的像素为前景（等价 cv_bin_to_region）；
//                   结果 runs 保证按 (r, cb) 有序，按 [0,w)x[0,h) 裁剪。
//    region -> 图像：区域内写 foreground、区域外写 background（等价 cv_region_to_bin）；
//                   is_compl 先物化，区域按 w x h 裁剪。
bool cvr_bin_to_region(const void* gray, int width, int height, CvrGrayDepth depth,
                       double threshold, CvrRegion& out);

bool cvr_region_to_bin(const CvrRegion& r, CvrCoord w, CvrCoord h,
                       void* gray, CvrGrayDepth depth,
                       double foreground, double background);

} // namespace cvr

/*===========================================================================
 * 形状变换 / 矩形圆生成
 * （原 include/cvr/cvr_shape.hpp）
 *=========================================================================*/
namespace cvr {

// Halcon shape_trans 支持的形状
constexpr const char* CVR_SHAPE_RECTANGLE1 = "rectangle1";
constexpr const char* CVR_SHAPE_RECTANGLE2 = "rectangle2";
constexpr const char* CVR_SHAPE_ELLIPSE    = "ellipse";
constexpr const char* CVR_SHAPE_OUTER_CIRCLE = "outer_circle";
constexpr const char* CVR_SHAPE_CONVEX     = "convex";

// Halcon: shape_trans(Region : RegionTrans : Shape : )
// Shape: "rectangle1" / "rectangle2" / "ellipse" / "outer_circle" / "convex"
bool cvr_shape_trans(const CvrRegion& r, const std::string& shape, CvrRegion& out);

// Halcon: gen_rectangle2(Rectangle2 : : Row, Column, Phi, Length1, Length2 : )
// 生成旋转矩形 Region：中心 (row, col)，主轴与列轴夹角 phi（弧度），
// length1/length2 为两个方向的半边长（length1 沿主轴）。
// 栅格化口径 = 像素中心包含判定，与 HALCON gen_rectangle2 一致
// （注意与 shape_trans "rectangle2" 的口径不同：后者按 HALCON shape_trans
//  的多边形 rasterizer，同一参数下两者面积可差 ~5%，例如 140x30、phi=0.6：
//  gen_rectangle2 = 4359，shape_trans = 4599）。
CvrRegion cvr_gen_rectangle2(double row, double col, double phi,
                             double length1, double length2);

// ----------------------------------------------------------------------------
// cv_shape_trans_ex —— 用「标准形状模板」补全「有缺失的提取形状」（本库自定义，无原生对应）
//   与 shape_trans（把 region 变成内置几何形状）不同：这里的目标形状由调用方给出。
//   流程（参考实现 complete_custom_shape）：
//     ① 两个输入各取**最大面积外轮廓**（Moore 边界跟踪，忽略孔洞）；
//     ② 各自按弧长均匀重采样 n_samples 个点；
//     ③ 归一化（去中心 + 单位 RMS 尺度）；
//     ④ Trimmed 相似 ICP 对齐（含各向同性缩放 x 旋转 x 平移，丢弃缺角处的错配点）；
//     ⑤ 环形连续段缺失检测（阈值 = dist_ratio x 参考包围盒对角线；连续段短于
//        min_len 个点的按噪声回填为「已观测」）；
//     ⑥ 拼接：已观测段用 partial 的真实点，缺失段用对齐后的模板点；
//     ⑦ 周期三次 B 样条平滑（smooth_s = 残差平方和上限，见下）；
//     ⑧ 任意简单多边形扫描线栅格化成 region（像素方格 [r,r+1)x[c,c+1)，口径同
//        shape_trans 家族）。
//   参数（默认值即参考实现的默认）：
//     n_samples  >= 8      轮廓重采样点数
//     trim_ratio (0,1]     每轮 ICP 保留的最远点比例（缺角越大应越小）
//     dist_ratio > 0       缺失判定阈值系数
//     min_len    >= 0      最短缺失段长度（点数）
//     smooth_s   >= 0      周期 B 样条平滑的**残差平方和上限**（语义对齐 scipy
//                          splprep 的 s；0 = 尽量插值过点）
//   输出：
//     out       补全后的 region
//     coverage  缺失检测后被判定为「已观测」的模板轮廓点占比 [0,1]（诊断用）
//   约束：两个输入各自必须**恰好一个连通分量**（多连通报错）；轮廓点数须 >= 3；
//         空区域报错。
struct CvrShapeTransExOptions {
    int    n_samples  = 1000;
    double trim_ratio = 0.65;
    double dist_ratio = 0.04;
    int    min_len    = 20;
    double smooth_s   = 8.0;
};

bool cvr_shape_trans_ex(const CvrRegion& standard, const CvrRegion& partial,
                        const CvrShapeTransExOptions& opt,
                        CvrRegion& out, double& coverage);

} // namespace cvr

/*===========================================================================
 * select_shape
 * （原 include/cvr/cvr_select.hpp）
 *=========================================================================*/
namespace cvr {

// Halcon: select_shape(Regions : SelectedRegions : Features, Operation, Min, Max : )
// op: "and" / "or"
bool cvr_select_shape(const std::vector<CvrRegion>& regions,
                      const std::vector<std::string>& features,
                      const std::string& op,
                      const std::vector<double>& mins,
                      const std::vector<double>& maxs,
                      std::vector<CvrRegion>& selected);

// 便捷接口：按单个特征筛选
bool cvr_select_shape_single(const std::vector<CvrRegion>& regions,
                             const std::string& feature,
                             double min_val, double max_val,
                             std::vector<CvrRegion>& selected);

} // namespace cvr

/*===========================================================================
 * OpenCV 桥（可选；需定义 CVR_WITH_OPENCV）
 * （原 include/cvr/cvr_io.hpp）
 *=========================================================================*/
#ifdef CVR_WITH_OPENCV
#include <opencv2/core.hpp>

namespace cvr {

// 将 CvrRegion 渲染为 CV_8U 二值 mask（前景=255，背景=0）
// 若 r.is_compl=true，则按定义域 [w,h] 物化后渲染
bool cvr_region_to_mask(const CvrRegion& r, CvrCoord w, CvrCoord h,
                        cv::Mat& mask);

// 从 CV_8U mask 提取 region；mask 中非零视为前景
// 可选返回 mask 的宽高
bool cvr_region_from_mask(const cv::Mat& mask, CvrRegion& r,
                          CvrCoord* out_w = nullptr,
                          CvrCoord* out_h = nullptr);

} // namespace cvr

#endif // CVR_WITH_OPENCV

/*===========================================================================
 * 遗留 C ABI（当前无人调用，保留兼容）
 * （原 include/cvr/cvr_c_api.h）
 *=========================================================================*/
/*=============================================================================
 * cvr_c_api.h — cv_region DLL 的 C 外接口（ABI 稳定，可被 HALCON 扩展包调用）
 *
 * 设计要点:
 *   - 不透明句柄 cvr_region_h，隐藏 C++ std::vector 内部实现
 *   - 所有函数返回 int32_t: 非 0 成功，0 失败（失败原因用 cvr_c_last_error()）
 *   - 内存所有权: create 的句柄用 cvr_region_destroy 释放；
 *     connection 的句柄数组用 cvr_region_array_destroy 释放；
 *     select_shape 的索引数组用 cvr_free_int64 释放
 *===========================================================================*/


#if defined(_WIN32) || defined(_WIN64)
#  ifdef CVR_BUILD_DLL
#    define CVR_API __declspec(dllexport)
#  else
     /* 静态链接（当前唯一用法）：不加 dllimport，否则链静态库报 __imp_ 未解析 */
#    define CVR_API
#  endif
#else
#  define CVR_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* 【返回值约定】本段 C ABI：1 = 成功，0 = 失败（出错信息用 cvr_last_error 取）。
   注意与文件上方 ransac_* C 接口不同（那是 0 = 成功 / 负错误码）。 */

/* 单条 chord/run：闭区间 [cb, ce]，行号 r。与 HALCON Hrun 字段语义一致 */
typedef struct CvrRunC {
    int32_t r;
    int32_t cb;
    int32_t ce;
} CvrRunC;

typedef void* cvr_region_h;

/* ---- 句柄生命周期 ---- */
CVR_API cvr_region_h   cvr_region_create(const CvrRunC* runs, int64_t num_runs,
                                         int32_t is_compl);
CVR_API void           cvr_region_destroy(cvr_region_h h);
CVR_API int64_t        cvr_region_num_runs(cvr_region_h h);
CVR_API const CvrRunC* cvr_region_runs(cvr_region_h h);   /* 指针随 destroy 失效 */
CVR_API int32_t        cvr_region_is_compl(cvr_region_h h);

/* ---- 集合代数（w,h 为定义域；非补集输入可传 0） ---- */
CVR_API int32_t cvr_union2(cvr_region_h a, cvr_region_h b,
                           int32_t w, int32_t h, cvr_region_h* out);
CVR_API int32_t cvr_intersection(cvr_region_h a, cvr_region_h b,
                                 int32_t w, int32_t h, cvr_region_h* out);

/* ---- 形态学 ---- */
CVR_API int32_t cvr_erosion1(cvr_region_h r, cvr_region_h se,
                             int32_t iterations, int32_t w, int32_t h,
                             cvr_region_h* out);

/* ---- 连通域拆分：输出句柄数组（DLL 分配） ---- */
CVR_API int32_t cvr_connection(cvr_region_h r, int32_t connectivity,
                               int32_t w, int32_t h,
                               cvr_region_h** out_arr, int64_t* out_count);
CVR_API void    cvr_region_array_destroy(cvr_region_h* arr, int64_t count);

/* ---- 形状筛选：返回被选中输入区域的 0 基索引数组（DLL 分配） ---- */
CVR_API int32_t cvr_select_shape(cvr_region_h const* regions, int64_t n,
                                 const char* const* features, int64_t n_features,
                                 const char* operation,
                                 const double* mins, const double* maxs,
                                 int64_t** out_indices, int64_t* out_count);
CVR_API void    cvr_free_int64(int64_t* p);

/* ---- 集合代数（补充） ---- */
CVR_API int32_t cvr_union1(cvr_region_h const* regions, int64_t n,
                           int32_t w, int32_t h, cvr_region_h* out);
CVR_API int32_t cvr_difference(cvr_region_h a, cvr_region_h b,
                               int32_t w, int32_t h, cvr_region_h* out);
CVR_API int32_t cvr_complement(cvr_region_h r, cvr_region_h* out);
CVR_API int32_t cvr_symm_difference(cvr_region_h a, cvr_region_h b,
                                    int32_t w, int32_t h, cvr_region_h* out);

/* ---- 形态学（补充） ---- */
CVR_API int32_t cvr_dilation1(cvr_region_h r, cvr_region_h se,
                              int32_t iterations, int32_t w, int32_t h,
                              cvr_region_h* out);
CVR_API int32_t cvr_opening(cvr_region_h r, cvr_region_h se,
                            int32_t w, int32_t h, cvr_region_h* out);
CVR_API int32_t cvr_closing(cvr_region_h r, cvr_region_h se,
                            int32_t w, int32_t h, cvr_region_h* out);
CVR_API int32_t cvr_fill_up(cvr_region_h r, int32_t w, int32_t h,
                            cvr_region_h* out);

/* ---- 预设结构元形态学（HALCON erosion_circle/rectangle1 同形，无 Iterations） ---- */
CVR_API int32_t cvr_erosion_circle(cvr_region_h r, double radius,
                                   int32_t w, int32_t h, cvr_region_h* out);
CVR_API int32_t cvr_dilation_circle(cvr_region_h r, double radius,
                                    int32_t w, int32_t h, cvr_region_h* out);
CVR_API int32_t cvr_erosion_rectangle1(cvr_region_h r, int32_t rw, int32_t rh,
                                       int32_t w, int32_t h, cvr_region_h* out);
CVR_API int32_t cvr_dilation_rectangle1(cvr_region_h r, int32_t rw, int32_t rh,
                                        int32_t w, int32_t h,
                                        cvr_region_h* out);

/* ---- 区域生成 ---- */
CVR_API int32_t cvr_gen_circle(double row, double col, double radius,
                               cvr_region_h* out);
CVR_API int32_t cvr_gen_rectangle1(int32_t r1, int32_t c1, int32_t r2, int32_t c2,
                                   cvr_region_h* out);

/* ---- 特征（单区域；tuple 由调用方循环） ---- */
CVR_API int32_t cvr_area_center(cvr_region_h r, double* row, double* col,
                                double* area);
CVR_API int32_t cvr_smallest_rectangle1(cvr_region_h r, double* r1, double* c1,
                                        double* r2, double* c2);
CVR_API int32_t cvr_smallest_rectangle2(cvr_region_h r, double* row, double* col,
                                        double* phi, double* length1,
                                        double* length2);
CVR_API int32_t cvr_smallest_circle(cvr_region_h r, double* row, double* col,
                                    double* radius);
CVR_API int32_t cvr_elliptic_axis(cvr_region_h r, double* ra, double* rb,
                                  double* phi);
CVR_API int32_t cvr_get_feature(cvr_region_h r, const char* name, double* value);

/* ---- 形状变换（type: rectangle1/rectangle2/ellipse/outer_circle/convex） ---- */
CVR_API int32_t cvr_shape_trans(cvr_region_h r, const char* type,
                                cvr_region_h* out);

/* ---- region <-> 二值图（byte；fg/bg 可自定义，from_mask 按阈值 >=） ---- */
CVR_API int32_t cvr_region_to_mask(cvr_region_h r, int32_t w, int32_t h,
                                   int32_t fg, int32_t bg,
                                   uint8_t* buf, int64_t buf_size);
CVR_API int32_t cvr_region_from_mask(const uint8_t* buf, int32_t w, int32_t h,
                                     int32_t threshold, cvr_region_h* out);

/* ---- 错误 ---- */
CVR_API const char* cvr_c_last_error(void);

#ifdef __cplusplus
}
#endif
