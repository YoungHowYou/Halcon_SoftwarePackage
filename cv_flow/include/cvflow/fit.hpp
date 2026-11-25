/*=============================================================================
 * cvflow/fit.hpp — 表达式驱动的最小二乘拟合（两步式：建模一次，拟合多次）
 *
 * 设计：句柄类（LmModel / LinearModel）在建模时编译并预解析 muparser 表达式，
 * 拟合步直接复用编译结果——表达式整个生命周期只解析一次（旧一步到位算子每次
 * 调用都重新解析）。LM 路径的 Eigen 求解器会拷贝 functor，故 functor 只持有
 * 指向句柄共享状态的指针（多次拷贝共享同一份编译产物）。
 *
 * 依赖：muparser（表达式）+ Eigen（LM）+ OpenCV（QR 矩阵）。
 *
 * 返回值约定：create 失败返回 nullptr 并填 errCode/errMsg；
 *             fit 返回 0 成功，>0 为参数/数据校验错误码（supply 映射 30000+code）。
 *===========================================================================*/
#pragma once

#include <string>
#include <vector>

namespace cvflow {

// ---- 句柄类别（Halcon_Def.h 的 FitModel 句柄按此分发析构） ----
enum FitModelKind {
    FIT_MODEL_LM     = 0,   // LmModel（M 自变量 × K 输出，LM 非线性）
    FIT_MODEL_LINEAR = 1,   // LinearModel（1~2 自变量，对参数线性）
    FIT_MODEL_GEOM   = 2    // 几何 RANSAC（直接持有 RansacHandle，见 ransac.hpp）
};

struct LmFitResult {
    std::vector<double> params;   // 默认回吐初值；成功后为拟合值
    double rss = -1.0;            // 残差平方和（表达式出错时为 -1）
    int    iterations = 0;
    int    status = 0;            // Eigen LM 状态码
    std::string message;
};

// ----------------------------------------------------------------------------
// LmModel：M 个自变量、K 个输出表达式（共享同一组参数）的编译后模型
// ----------------------------------------------------------------------------
class LmModel {
public:
    /* 创建：校验 + 预编译全部表达式（muparser 仅此一次解析）。
     * errCode：1 无表达式 / 2 无自变量 / 3 无参数 / 4 表达式为空
     *          / 5 自变量名为空 / 6 自变量重名 / 7 参数名为空 / 8 参数重名
     *          / 9 参数与自变量冲突 / 10 表达式语法错误 */
    static LmModel* create(const std::vector<std::string>& expressions,
                           const std::vector<std::string>& paramNames,
                           const std::vector<std::string>& xNames,
                           int& errCode, std::string& errMsg);
    static void destroy(LmModel* m) { delete m; }

    int paramCount() const  { return (int)m_paramNames.size(); }
    int varCount() const    { return (int)m_xNames.size(); }
    int outputCount() const { return (int)m_exprs.size(); }
    const std::vector<std::string>& paramNames() const { return m_paramNames; }

    /* 共享状态求值接口（拟合 functor 用；同一句柄同时只能跑一个 fit） */
    void setParams(const double* p) const;      // 写参数槽
    void setX(const double* xv) const;          // 写自变量槽
    double eval(int k) const;                   // 用当前槽值求第 k 个表达式

private:
    LmModel() = default;

    std::vector<std::string> m_exprs;
    std::vector<std::string> m_paramNames;
    std::vector<std::string> m_xNames;

    mutable std::vector<double> m_paramSlots;   // muparser 绑定的变量地址，绝不 resize
    mutable std::vector<double> m_xSlots;
    std::vector<void*>          m_parsers;      // mu::Parser*（K 个），仅在 cpp 中解引用
};

/* LM 拟合。xFlat 行优先（点数×M）、yFlat 行优先（点数×K）。
 * 错误码：1 初值数≠参数数 / 2 自变量数据长度须为 M 的整数倍
 *         / 3 观测数据长度须为 点数×K / 4 数据点少于参数个数（欠定） */
int lm_model_fit(const LmModel& m,
                 const std::vector<double>& xFlat,
                 const std::vector<double>& yFlat,
                 const std::vector<double>& initial,
                 long maxIter, double eps,
                 LmFitResult& out);

struct LinearFitResult {
    std::vector<double> coefficients;
    double rss = -1.0;
    int    rank = 0;
    bool   success = false;
    std::string message;
};

// ----------------------------------------------------------------------------
// LinearModel：1~2 个自变量、对参数线性的编译后模型
// ----------------------------------------------------------------------------
class LinearModel {
public:
    /* 创建：校验 + 预编译表达式。errCode：1 表达式为空 / 2 无参数
     * / 3 自变量个数须为 1~2 / 4 参数名为空 / 5 参数重名
     * / 6 自变量名为空 / 7 自变量重名 / 8 参数与自变量冲突 / 9 表达式语法错误 */
    static LinearModel* create(const std::string& expression,
                               const std::vector<std::string>& paramNames,
                               const std::vector<std::string>& xNames,
                               int& errCode, std::string& errMsg);
    static void destroy(LinearModel* m) { delete m; }

    int paramCount() const { return (int)m_paramNames.size(); }
    int varCount() const   { return (int)m_xNames.size(); }
    const std::vector<std::string>& paramNames() const { return m_paramNames; }

    /* f(x; params)：写槽求值（拟合内部 N×(P+1) 次调用） */
    double eval(const std::vector<double>& x, const std::vector<double>& params) const;

private:
    LinearModel() = default;

    std::string              m_expr;
    std::vector<std::string> m_paramNames;
    std::vector<std::string> m_xNames;

    mutable std::vector<double> m_paramSlots;
    mutable std::vector<double> m_xSlots;
    void*                       m_parser = nullptr;   // mu::Parser*，仅在 cpp 中解引用
};

/* 线性拟合（设计矩阵 + 列主元 QR；含对参数线性的逐点校验）。
 * xData[i] 为第 i 个点的自变量向量（长度 = varCount），yData 为观测。 */
LinearFitResult linear_model_fit(const LinearModel& m,
                                 const std::vector<std::vector<double>>& xData,
                                 const std::vector<double>& yData,
                                 double linearTolerance = 1e-10);

/*===========================================================================
 * 圆拟合：RANSAC（核心去噪）→ 3σ 准则（可选精化）→ 几何最小二乘（最终精化）
 *
 * 与 HALCON fit_circle_contour_xld 的思路一致：用「真实径向距离」
 * |‖p - c‖ - r| 而非代数距离，因此对半径量级不敏感。
 * 线性代数求解走 OpenCV（cv::solve），随机采样走 cv::RNG。
 *=========================================================================*/

struct CircleFitParams {
    double       ransac_thresh   = 2.0;    // 内点阈值：|‖p-c‖-r| <= 该值（像素）
    int          max_iters       = 2000;   // RANSAC 最大迭代次数
    double       confidence      = 0.99;   // 自适应提前退出置信度，须在 (0,1)
    int          min_inliers     = 3;      // 内点数下限，不足即判失败
    double       sigma_mult      = 3.0;    // 3σ 剔除倍数；<=0 关闭该步
    int          max_sigma_iters = 3;      // 3σ 迭代轮数上限
    bool         refine_ls       = true;   // 是否做几何最小二乘最终精化
    int          max_ls_iters    = 50;     // 几何最小二乘 Gauss-Newton 迭代上限
    double       ls_tol          = 1e-10;  // 参数增量范数收敛阈值
    unsigned int seed            = 12345u; // 随机种子；0 = 按时间取（不可复现）
};

struct CircleFitResult {
    bool   success      = false;
    double center_row   = 0.0;   // 圆心行坐标
    double center_col   = 0.0;   // 圆心列坐标
    double radius       = 0.0;
    int    inlier_count = 0;     // 参与最终拟合的点数
    double rms          = 0.0;   // 最终内点的径向残差 RMS
    std::vector<unsigned char> inlier_mask;   // 长度 = 点数，1 = 最终内点
};

/* 输入为采样点 (col[i], row[i])，两者长度必须相同。
 * 返回 0 成功；>0 为错误码：
 *   1 点数不足（<3） / 2 参数非法 / 3 RANSAC 未找到足够内点
 * 失败时 out.success = false，其余字段保持默认值。 */
int circle_fit(const std::vector<double>& row,
               const std::vector<double>& col,
               const CircleFitParams& p,
               CircleFitResult& out);

/*===========================================================================
 * 平面拟合：RANSAC 粗筛 → 内点竖直残差最小二乘精拟合（可多轮重收集）
 *
 * 拟合显式高度场平面 z = a*x + b*y + c（无法表示竖直平面，数据若实为
 * 竖直平面会返回病态解，调用方须后置校验 a*a + b*b 是否过大）。
 * 内部计算做 (x,y) 中心化保证 3x3 方程条件数，精拟合用列主元 QR
 * （秩亏时保留上一轮结果）。内点判定默认竖直残差，可选垂直距离
 * d = |r| / sqrt(1 + a^2 + b^2)（阈值有几何意义）。
 *=========================================================================*/

struct PlaneFitParams {
    double       dist_thresh    = 0.02;       // 内点阈值（与 z 同单位，须 > 0）
    int          max_iters      = 2000;       // RANSAC 最大迭代次数
    double       confidence     = 0.99;       // 自适应提前退出置信度，须在 (0,1)
    bool         geometric_dist = false;      // true: 按垂直距离判定内点
    int          refine_rounds  = 1;          // 精拟合额外轮数（总次数 = 本值 + 1）
    unsigned int seed           = 0x9E3779B9u; // 随机种子，固定值保证可复现
};

struct PlaneFitResult {
    bool   success      = false;
    double a            = 0.0;   // 平面系数：z = a*x + b*y + c
    double b            = 0.0;
    double c            = 0.0;
    int    inlier_count = 0;     // 最终内点数
    double rms          = 0.0;   // 最终内点竖直残差 RMS
    std::vector<unsigned char> inlier_mask;   // 长度 = 点数，1 = 最终内点
};

/* 输入为点 (x[i], y[i], z[i])，三个数组长度必须相同。
 * 返回 0 成功；>0 为错误码：
 *   1 点数不足（<3） / 2 长度不一致或参数非法 / 3 数据退化（无有效平面）
 * 失败时 out.success = false，其余字段保持默认值。 */
int plane_fit(const std::vector<double>& x,
              const std::vector<double>& y,
              const std::vector<double>& z,
              const PlaneFitParams& p,
              PlaneFitResult& out);

/* 顺序多平面提取（sequential RANSAC）：反复 plane_fit → 记录 → 剔除内点，
 * 直到内点占比低于 min_inlier_frac 或达到 max_planes。
 * 用途：数据中含多个平面结构（如台阶/多表面）时，避免次结构被当成
 * 离群点丢弃——每个结构各自得到一个平面。
 * 注意：若一个平面模型就能"穿过"多个密集簇（簇径 × 台阶高/簇距 < 阈值），
 * 单次拟合会把多簇吞成一个假象平面，本函数无法区分（信息论退化）。*/
struct PlaneFitMultiParams {
    PlaneFitParams fit;                // 单个平面的拟合参数
    int    max_planes      = 3;        // 最多提取平面数
    double min_inlier_frac = 0.05;     // 内点占比下限（占原始总点数），低于即停
};

struct PlaneFitMultiResult {
    std::vector<PlaneFitResult> planes;   // 按发现顺序（内点数降序）
};

/* 返回 0 成功（≥1 个平面）；1 点数不足（<3） / 2 长度不一致或参数非法
 * / 3 未找到任何平面。失败时 out.planes 为空。 */
int plane_fit_multi(const std::vector<double>& x,
                    const std::vector<double>& y,
                    const std::vector<double>& z,
                    const PlaneFitMultiParams& p,
                    PlaneFitMultiResult& out);
} // namespace cvflow
