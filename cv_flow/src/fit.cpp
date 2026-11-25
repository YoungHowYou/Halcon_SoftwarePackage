/*=============================================================================
 * cv_flow/src/fit.cpp — 两步式拟合实现（建模一次解析，拟合零解析）
 *
 * 旧一步到位入口（lm_fit / lm_fit_2d / linear_fit_solve）已随算子重构删除；
 * qrColPivSolve（列主元 Householder QR）为线性拟合共用件，原样保留。
 *===========================================================================*/
#include "cvflow/fit.hpp"

#include <muParser.h>
#include <Eigen/Dense>
#include <unsupported/Eigen/LevenbergMarquardt>

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <set>
#include <sstream>
#include <opencv2/core.hpp>

namespace cvflow {
namespace {

/* muparser 默认没有 pow，注册一个（与 ransac 的 ModelExpression 同款） */
inline double cvflow_pow(double x, double y) { return std::pow(x, y); }

// ----------------------------------------------------------------------------
// Eigen LM 状态码 → 文本（原样保留）
// ----------------------------------------------------------------------------
std::string LmStatusMessage(int status)
{
    switch (status)
    {
    case -2: return "not started";
    case -1: return "running";
    case  0: return "improper input parameters";
    case  1: return "converged: relative reduction of sum of squares <= ftol";
    case  2: return "converged: relative error between x and solution <= xtol";
    case  3: return "converged: conditions 1 and 2 both hold";
    case  4: return "converged: cosine of angle between fvec and jacobian columns <= gtol";
    case  5: return "max function evaluations reached (increase MaxIter)";
    case  6: return "ftol too small, no further reduction possible";
    case  7: return "xtol too small, no further improvement possible";
    case  8: return "gtol too small, no further improvement possible";
    case  9: return "user asked to stop";
    default: return "unknown status";
    }
}

// ----------------------------------------------------------------------------
// LM 共享状态 functor：只持指针，Eigen 的多次拷贝共享同一份编译产物
//（muparser 表达式在 LmModel::create 时已解析，此处绝不复制 parser）
// ----------------------------------------------------------------------------
class LmSharedFunctor : public Eigen::DenseFunctor<double>
{
public:
    LmSharedFunctor(const LmModel* model,
                    const std::vector<double>* xFlat,
                    const std::vector<double>* yFlat)
        : Eigen::DenseFunctor<double>(model->paramCount(),
                                      (int)(yFlat->size())),
          m_model(model), m_x(xFlat), m_y(yFlat)
    {}

    int operator()(const InputType& params, ValueType& fvec) const
    {
        m_model->setParams(params.data());
        const int M = m_model->varCount();
        const int K = m_model->outputCount();
        const int nPts = (int)m_y->size() / K;
        for (int h = 0; h < nPts; ++h)
        {
            m_model->setX(m_x->data() + (size_t)h * M);
            for (int k = 0; k < K; ++k)
                fvec(h * K + k) = (*m_y)[(size_t)(h * K + k)] - m_model->eval(k);
        }
        return 0;
    }

private:
    const LmModel*             m_model;
    const std::vector<double>* m_x;
    const std::vector<double>* m_y;
};

} // anonymous namespace

// ----------------------------------------------------------------------------
// LmModel
// ----------------------------------------------------------------------------
LmModel* LmModel::create(const std::vector<std::string>& expressions,
                         const std::vector<std::string>& paramNames,
                         const std::vector<std::string>& xNames,
                         int& errCode, std::string& errMsg)
{
    errCode = 0; errMsg.clear();

    const size_t nExpr  = expressions.size();
    const size_t nParam = paramNames.size();
    const size_t nXName = xNames.size();

    if (nExpr < 1)  { errCode = 1;  errMsg = "at least one model expression required"; return nullptr; }
    if (nXName < 1) { errCode = 2;  errMsg = "at least one independent variable required"; return nullptr; }
    if (nParam < 1) { errCode = 3;  errMsg = "at least one parameter required"; return nullptr; }

    std::set<std::string> seen;
    for (size_t k = 0; k < nExpr; ++k)
        if (expressions[k].empty()) { errCode = 4; errMsg = "expression is empty"; return nullptr; }
    for (size_t j = 0; j < nXName; ++j)
    {
        if (xNames[j].empty())            { errCode = 5; errMsg = "independent variable name is empty"; return nullptr; }
        if (!seen.insert(xNames[j]).second){ errCode = 6; errMsg = "duplicate independent variable name: " + xNames[j]; return nullptr; }
    }
    seen.clear();
    for (size_t i = 0; i < nParam; ++i)
    {
        if (paramNames[i].empty())            { errCode = 7; errMsg = "parameter name is empty"; return nullptr; }
        if (!seen.insert(paramNames[i]).second){ errCode = 8; errMsg = "duplicate parameter name: " + paramNames[i]; return nullptr; }
    }
    for (size_t i = 0; i < nParam; ++i)
        for (size_t j = 0; j < nXName; ++j)
            if (paramNames[i] == xNames[j])
                { errCode = 9; errMsg = "parameter name conflicts with variable: " + paramNames[i]; return nullptr; }

    LmModel* m = new (std::nothrow) LmModel();
    if (!m) { errCode = 10; errMsg = "out of memory"; return nullptr; }

    m->m_exprs      = expressions;
    m->m_paramNames = paramNames;
    m->m_xNames     = xNames;
    m->m_paramSlots.assign(nParam, 0.0);
    m->m_xSlots.assign(nXName, 0.0);

    try
    {
        m->m_parsers.resize(nExpr, nullptr);
        for (size_t k = 0; k < nExpr; ++k)
        {
            mu::Parser* p = new mu::Parser();
            m->m_parsers[k] = p;
            p->DefineFun("pow", &cvflow_pow);
            p->SetExpr(m->m_exprs[k]);
            for (size_t j = 0; j < nXName; ++j)
                p->DefineVar(m->m_xNames[j], &m->m_xSlots[j]);
            for (size_t i = 0; i < nParam; ++i)
                p->DefineVar(m->m_paramNames[i], &m->m_paramSlots[i]);
            p->Eval();   // 预解析：语法错误/未知变量在此暴露（唯一一次解析）
        }
    }
    catch (mu::ParserError& e)
    {
        errCode = 10;
        errMsg  = std::string("expression parse error: ") + e.GetMsg();
        LmModel::destroy(m);
        return nullptr;
    }
    catch (...)
    {
        errCode = 10;
        errMsg  = "unknown error while compiling expressions";
        LmModel::destroy(m);
        return nullptr;
    }
    return m;
}

void LmModel::setParams(const double* p) const
{
    for (size_t i = 0; i < m_paramSlots.size(); ++i)
        m_paramSlots[i] = p[i];
}

void LmModel::setX(const double* xv) const
{
    for (size_t j = 0; j < m_xSlots.size(); ++j)
        m_xSlots[j] = xv[j];
}

double LmModel::eval(int k) const
{
    return static_cast<mu::Parser*>(m_parsers[(size_t)k])->Eval();
}

int lm_model_fit(const LmModel& m,
                 const std::vector<double>& xFlat,
                 const std::vector<double>& yFlat,
                 const std::vector<double>& initial,
                 long maxIter, double eps,
                 LmFitResult& out)
{
    out = LmFitResult();

    const size_t nParam = (size_t)m.paramCount();
    const size_t nXName = (size_t)m.varCount();
    const size_t nExpr  = (size_t)m.outputCount();

    if (initial.size() != nParam) { return 1; }                 // 初值数≠参数数
    if (xFlat.empty() || (xFlat.size() % nXName) != 0) { return 2; } // 自变量长度须为 M 整数倍

    const size_t nPoints = xFlat.size() / nXName;
    if (yFlat.size() != nPoints * nExpr) { return 3; }          // 观测长度须为 点数×K
    if (nPoints < nParam)                { return 4; }          // 欠定
    if (maxIter <= 0) maxIter = 400 * ((long)nParam + 1);       // Eigen LM 默认量级

    out.params = initial;                                       // 默认回吐初值

    try
    {
        LmSharedFunctor functor(&m, &xFlat, &yFlat);

        // eps 只能经 NumericalDiff 构造函数传入（Eigen 5.x 中该成员为 private，
        // 且 LevenbergMarquardt::setEpsilon 并不参与数值微分）
        Eigen::NumericalDiff<LmSharedFunctor> numDiff(functor, eps > 0.0 ? eps : 0.0);

        Eigen::LevenbergMarquardt<Eigen::NumericalDiff<LmSharedFunctor> > lm(numDiff);
        lm.setMaxfev((Eigen::Index)maxIter);
        lm.setFtol(1e-12);          // 相对残差下降容差
        lm.setXtol(1e-12);          // 相对参数变化容差
        lm.setGtol(0.0);            // 0 = 关闭梯度余弦判据

        Eigen::VectorXd params((Eigen::Index)nParam);
        for (size_t i = 0; i < nParam; ++i)
            params((Eigen::Index)i) = initial[i];

        out.status     = (int)lm.minimize(params);
        out.iterations = (int)lm.iterations();

        Eigen::VectorXd residual((Eigen::Index)(nPoints * nExpr));
        functor(params, residual);
        out.rss = residual.squaredNorm();

        out.message = LmStatusMessage(out.status);
        if (!std::isfinite(out.rss))
            out.message += " | warning: residual sum of squares is not finite";

        out.params.assign(params.data(), params.data() + params.size());
    }
    catch (mu::ParserError& e)
    {
        // muparser 的 ParserError 不派生自 std::exception，必须单独捕获
        out.message = std::string("expression error: ") + e.GetMsg();
    }
    catch (const std::exception& e)
    {
        out.message = std::string("error: ") + e.what();
    }
    catch (...)
    {
        out.message = "error: unknown exception";
    }
    return 0;
}

// ----------------------------------------------------------------------------
// LinearModel
// ----------------------------------------------------------------------------
LinearModel* LinearModel::create(const std::string& expression,
                                 const std::vector<std::string>& paramNames,
                                 const std::vector<std::string>& xNames,
                                 int& errCode, std::string& errMsg)
{
    errCode = 0; errMsg.clear();

    const size_t nParam = paramNames.size();
    const size_t nXName = xNames.size();

    if (expression.empty()) { errCode = 1; errMsg = "expression is empty"; return nullptr; }
    if (nParam < 1)         { errCode = 2; errMsg = "at least one parameter required"; return nullptr; }
    if (nXName < 1 || nXName > 2)
                            { errCode = 3; errMsg = "independent variable count must be 1 or 2"; return nullptr; }

    std::set<std::string> seen;
    for (size_t i = 0; i < nParam; ++i)
    {
        if (paramNames[i].empty())            { errCode = 4; errMsg = "parameter name is empty"; return nullptr; }
        if (!seen.insert(paramNames[i]).second){ errCode = 5; errMsg = "duplicate parameter name: " + paramNames[i]; return nullptr; }
    }
    seen.clear();
    for (size_t j = 0; j < nXName; ++j)
    {
        if (xNames[j].empty())                { errCode = 6; errMsg = "independent variable name is empty"; return nullptr; }
        if (!seen.insert(xNames[j]).second)   { errCode = 7; errMsg = "duplicate independent variable name: " + xNames[j]; return nullptr; }
    }
    for (size_t i = 0; i < nParam; ++i)
        for (size_t j = 0; j < nXName; ++j)
            if (paramNames[i] == xNames[j])
                { errCode = 8; errMsg = "parameter name conflicts with variable: " + paramNames[i]; return nullptr; }

    LinearModel* m = new (std::nothrow) LinearModel();
    if (!m) { errCode = 9; errMsg = "out of memory"; return nullptr; }

    m->m_expr      = expression;
    m->m_paramNames = paramNames;
    m->m_xNames    = xNames;
    m->m_paramSlots.assign(nParam, 0.0);
    m->m_xSlots.assign(nXName, 0.0);

    try
    {
        mu::Parser* p = new mu::Parser();
        m->m_parser = p;
        p->DefineFun("pow", &cvflow_pow);
        for (size_t j = 0; j < nXName; ++j)
            p->DefineVar(m->m_xNames[j], &m->m_xSlots[j]);
        for (size_t i = 0; i < nParam; ++i)
            p->DefineVar(m->m_paramNames[i], &m->m_paramSlots[i]);
        p->SetExpr(m->m_expr);
        p->Eval();   // 预解析（唯一一次）
    }
    catch (mu::ParserError& e)
    {
        errCode = 9;
        errMsg  = std::string("expression parse error: ") + e.GetMsg();
        LinearModel::destroy(m);
        return nullptr;
    }
    catch (...)
    {
        errCode = 9;
        errMsg  = "unknown error while compiling expression";
        LinearModel::destroy(m);
        return nullptr;
    }
    return m;
}

double LinearModel::eval(const std::vector<double>& x,
                         const std::vector<double>& params) const
{
    for (size_t j = 0; j < m_xSlots.size(); ++j)
        m_xSlots[j] = x[j];
    for (size_t i = 0; i < m_paramSlots.size(); ++i)
        m_paramSlots[i] = params[i];
    return static_cast<mu::Parser*>(m_parser)->Eval();
}

// ----------------------------------------------------------------------------
// 列主元 Householder QR 求解最小二乘（cv::Mat 版，原样保留）
// ----------------------------------------------------------------------------
static cv::Mat qrColPivSolve(cv::Mat Z, cv::Mat F, int* outRank = nullptr)
{
    const int m = Z.rows, n = Z.cols;
    std::vector<int> perm(n);
    std::iota(perm.begin(), perm.end(), 0);

    std::vector<double> colNorms(n);
    for (int j = 0; j < n; ++j) {
        double s = 0.0;
        for (int i = 0; i < m; ++i) s += Z.at<double>(i, j) * Z.at<double>(i, j);
        colNorms[j] = s;
    }

    const int kmax = (std::min)(m, n);
    std::vector<double> diagR(kmax, 0.0);

    for (int k = 0; k < kmax; ++k) {
        int piv = k;
        double best = colNorms[k];
        for (int j = k + 1; j < n; ++j) if (colNorms[j] > best) { best = colNorms[j]; piv = j; }
        if (piv != k) {
            for (int i = 0; i < m; ++i) std::swap(Z.at<double>(i, k), Z.at<double>(i, piv));
            std::swap(colNorms[k], colNorms[piv]);
            std::swap(perm[k], perm[piv]);
        }

        double normx = 0.0;
        for (int i = k; i < m; ++i) normx += Z.at<double>(i, k) * Z.at<double>(i, k);
        normx = std::sqrt(normx);
        if (normx < 1e-300) { diagR[k] = 0.0; continue; }

        double alpha = (Z.at<double>(k, k) >= 0) ? -normx : normx;
        std::vector<double> v(m - k);
        for (int i = k; i < m; ++i) v[i - k] = Z.at<double>(i, k);
        v[0] -= alpha;
        double vnorm2 = 0.0;
        for (double vi : v) vnorm2 += vi * vi;
        if (vnorm2 < 1e-300) { diagR[k] = Z.at<double>(k, k); continue; }

        for (int j = k; j < n; ++j) {
            double dot = 0.0;
            for (int i = k; i < m; ++i) dot += v[i - k] * Z.at<double>(i, j);
            double factor = 2.0 * dot / vnorm2;
            for (int i = k; i < m; ++i) Z.at<double>(i, j) -= factor * v[i - k];
        }
        {
            double dot = 0.0;
            for (int i = k; i < m; ++i) dot += v[i - k] * F.at<double>(i, 0);
            double factor = 2.0 * dot / vnorm2;
            for (int i = k; i < m; ++i) F.at<double>(i, 0) -= factor * v[i - k];
        }
        diagR[k] = Z.at<double>(k, k);

        for (int j = k + 1; j < n; ++j) {
            double s = 0.0;
            for (int i = k + 1; i < m; ++i) s += Z.at<double>(i, j) * Z.at<double>(i, j);
            colNorms[j] = s;
        }
    }

    double maxDiag = 0.0;
    for (int i = 0; i < kmax; ++i) maxDiag = (std::max)(maxDiag, std::abs(diagR[i]));
    const double tol = (std::max)(m, n) * std::numeric_limits<double>::epsilon() * maxDiag;
    int rank = 0;
    for (int i = 0; i < kmax; ++i) {
        if (std::abs(diagR[i]) > tol) rank = i + 1;
        else break;
    }
    if (outRank) *outRank = rank;

    std::vector<double> xPiv(n, 0.0);   // 超出秩的列保持 0
    for (int i = rank - 1; i >= 0; --i) {
        double s = F.at<double>(i, 0);
        for (int j = i + 1; j < rank; ++j) s -= Z.at<double>(i, j) * xPiv[j];
        xPiv[i] = s / Z.at<double>(i, i);
    }

    cv::Mat result(n, 1, CV_64F);
    for (int i = 0; i < n; ++i) result.at<double>(perm[i], 0) = xPiv[i];
    return result;
}

LinearFitResult linear_model_fit(const LinearModel& m,
                                 const std::vector<std::vector<double>>& xData,
                                 const std::vector<double>& yData,
                                 double linearTolerance)
{
    LinearFitResult result;

    const size_t sampleCount = xData.size();
    const size_t paramCount  = (size_t)m.paramCount();
    const size_t xCount      = (size_t)m.varCount();

    if (sampleCount == 0)
    {
        result.message = "No data.";
        return result;
    }
    if (yData.size() != sampleCount)
    {
        result.message = "XData and YData size mismatch.";
        return result;
    }
    for (size_t i = 0; i < sampleCount; ++i)
    {
        if (xData[i].size() != xCount)
        {
            result.message = "Invalid XData dimension.";
            return result;
        }
    }

    std::vector<double> zeros(paramCount, 0.0);

    // 构造设计矩阵 Z / 观测向量 F：
    //   f(x,p) = f(x,0) + Σ p_j * basis_j(x)
    //   Z(i,j) = f(x_i, e_j) - f(x_i, 0)
    //   F(i)   = y_i - f(x_i, 0)
    cv::Mat Z((int)sampleCount, (int)paramCount, CV_64F);
    cv::Mat F((int)sampleCount, 1, CV_64F);

    try
    {
        for (size_t i = 0; i < sampleCount; ++i)
        {
            const double f0 = m.eval(xData[i], zeros);
            if (!std::isfinite(f0))
            {
                result.message = "Model evaluation returned non-finite value.";
                return result;
            }
            F.at<double>((int)i, 0) = yData[i] - f0;

            for (size_t j = 0; j < paramCount; ++j)
            {
                std::vector<double> oneHot(paramCount, 0.0);
                oneHot[j] = 1.0;
                const double fj = m.eval(xData[i], oneHot);
                if (!std::isfinite(fj))
                {
                    result.message = "Model evaluation returned non-finite value.";
                    return result;
                }
                Z.at<double>((int)i, (int)j) = fj - f0;
            }
        }
    }
    catch (const mu::Parser::exception_type& e)
    {
        result.message = std::string("Model evaluation error: ") + e.GetMsg();
        return result;
    }

    // 验证模型确实对参数线性：
    //   单参数：f(2e_j) ≈ f0 + 2*basis_j
    //   交叉项：f(e_i+e_j) ≈ f0 + basis_i + basis_j
    try
    {
        for (size_t i = 0; i < sampleCount; ++i)
        {
            const double f0 = m.eval(xData[i], zeros);

            for (size_t j = 0; j < paramCount; ++j)
            {
                std::vector<double> two(paramCount, 0.0);
                two[j] = 2.0;
                const double f2 = m.eval(xData[i], two);
                const double basis = Z.at<double>((int)i, (int)j);
                const double expected = f0 + 2.0 * basis;
                const double error = std::abs(f2 - expected);
                const double scale = (std::max)({1.0, std::abs(f2), std::abs(expected)});
                if (error > linearTolerance * scale)
                {
                    std::ostringstream oss;
                    oss << "Model is nonlinear in parameter '" << m.paramNames()[j] << "'.";
                    result.message = oss.str();
                    return result;
                }
            }

            for (size_t j = 0; j < paramCount; ++j)
            {
                for (size_t k = j + 1; k < paramCount; ++k)
                {
                    std::vector<double> both(paramCount, 0.0);
                    both[j] = 1.0;
                    both[k] = 1.0;
                    const double fij = m.eval(xData[i], both);
                    const double basisJ = Z.at<double>((int)i, (int)j);
                    const double basisK = Z.at<double>((int)i, (int)k);
                    const double expected = f0 + basisJ + basisK;
                    const double error = std::abs(fij - expected);
                    const double scale = (std::max)({1.0, std::abs(fij), std::abs(expected)});
                    if (error > linearTolerance * scale)
                    {
                        std::ostringstream oss;
                        oss << "Model contains nonlinear parameter interaction between '"
                            << m.paramNames()[j] << "' and '" << m.paramNames()[k] << "'.";
                        result.message = oss.str();
                        return result;
                    }
                }
            }
        }
    }
    catch (const mu::Parser::exception_type& e)
    {
        result.message = std::string("Linearity check error: ") + e.GetMsg();
        return result;
    }

    // 列主元 Householder QR 求解（传入副本，保留原始 Z/F 用于残差）
    int rank = 0;
    cv::Mat solution = qrColPivSolve(Z.clone(), F.clone(), &rank);
    result.rank = rank;

    result.coefficients.assign(paramCount, 0.0);
    for (size_t j = 0; j < paramCount; ++j)
        result.coefficients[j] = solution.at<double>((int)j, 0);

    // RSS = || Z * coeff - F ||^2
    {
        cv::Mat residual = Z * solution - F;
        double nrm = cv::norm(residual);
        result.rss = nrm * nrm;
    }
    if (!std::isfinite(result.rss))
    {
        result.message = "RSS is not finite.";
        return result;
    }

    if (rank < (int)paramCount)
    {
        result.success = true;
        std::ostringstream oss;
        oss << "Fit succeeded, but matrix is rank deficient. Rank = "
            << rank << "/" << paramCount << ".";
        result.message = oss.str();
        return result;
    }

    result.success = true;
    result.message = "Fit succeeded.";
    return result;
}

/*=============================================================================
 * 圆拟合：RANSAC（核心去噪）→ 3σ 准则（可选精化）→ 几何最小二乘（最终精化）
 *===========================================================================*/
namespace {

/* 三点定圆（2x2 线性系统，cv::solve）；三点共线/退化返回 false */
bool circle_from_three(double x1, double y1, double x2, double y2,
                       double x3, double y3,
                       double& cx, double& cy, double& r)
{
    cv::Mat A(2, 2, CV_64F), B(2, 1, CV_64F), X;
    A.at<double>(0, 0) = 2.0 * (x2 - x1);
    A.at<double>(0, 1) = 2.0 * (y2 - y1);
    A.at<double>(1, 0) = 2.0 * (x3 - x1);
    A.at<double>(1, 1) = 2.0 * (y3 - y1);
    B.at<double>(0, 0) = x2 * x2 + y2 * y2 - x1 * x1 - y1 * y1;
    B.at<double>(1, 0) = x3 * x3 + y3 * y3 - x1 * x1 - y1 * y1;
    if (!cv::solve(A, B, X, cv::DECOMP_LU))
        return false;

    cx = X.at<double>(0, 0);
    cy = X.at<double>(1, 0);
    const double dx = x1 - cx;
    const double dy = y1 - cy;
    r = std::sqrt(dx * dx + dy * dy);
    return std::isfinite(cx) && std::isfinite(cy) && std::isfinite(r) && r > 0.0;
}

/* 径向残差：‖p - c‖ - r */
inline double circle_radial_residual(double x, double y,
                                     double cx, double cy, double r)
{
    const double dx = x - cx;
    const double dy = y - cy;
    return std::sqrt(dx * dx + dy * dy) - r;
}

/* 几何最小二乘（Gauss-Newton）：min Σ(‖p-c‖ - r)²
 * 正规方程 3x3 用 cv::solve(SVD) 解，条件数差的点集不会像 LU 那样直接失败。 */
void circle_refine_geometric(const std::vector<double>& row,
                             const std::vector<double>& col,
                             const std::vector<int>& idx,
                             int max_iters, double tol,
                             double& cx, double& cy, double& r)
{
    if (idx.size() < 3 || max_iters <= 0)
        return;

    for (int it = 0; it < max_iters; ++it) {
        double a00 = 0, a01 = 0, a02 = 0, a11 = 0, a12 = 0, a22 = 0;
        double b0 = 0, b1 = 0, b2 = 0;

        for (size_t k = 0; k < idx.size(); ++k) {
            const int i = idx[k];
            const double x = col[(size_t)i];
            const double y = row[(size_t)i];
            const double dx = x - cx;
            const double dy = y - cy;
            double d = std::sqrt(dx * dx + dy * dy);
            if (d < 1e-12) d = 1e-12;      // 点恰在圆心上：给极小下限防除零
            const double res = d - r;
            const double j0 = -dx / d;     // ∂res/∂cx
            const double j1 = -dy / d;     // ∂res/∂cy
            const double j2 = -1.0;        // ∂res/∂r

            a00 += j0 * j0; a01 += j0 * j1; a02 += j0 * j2;
            a11 += j1 * j1; a12 += j1 * j2; a22 += j2 * j2;
            b0 -= j0 * res; b1 -= j1 * res; b2 -= j2 * res;
        }

        cv::Mat A(3, 3, CV_64F), b(3, 1, CV_64F), delta;
        A.at<double>(0, 0) = a00; A.at<double>(0, 1) = a01; A.at<double>(0, 2) = a02;
        A.at<double>(1, 0) = a01; A.at<double>(1, 1) = a11; A.at<double>(1, 2) = a12;
        A.at<double>(2, 0) = a02; A.at<double>(2, 1) = a12; A.at<double>(2, 2) = a22;
        b.at<double>(0, 0) = b0;  b.at<double>(1, 0) = b1;  b.at<double>(2, 0) = b2;

        if (!cv::solve(A, b, delta, cv::DECOMP_SVD))
            return;
        const double dcx = delta.at<double>(0, 0);
        const double dcy = delta.at<double>(1, 0);
        const double dr  = delta.at<double>(2, 0);
        if (!std::isfinite(dcx) || !std::isfinite(dcy) || !std::isfinite(dr))
            return;

        cx += dcx;
        cy += dcy;
        r  += dr;
        if (std::sqrt(dcx * dcx + dcy * dcy + dr * dr) < tol)
            return;
    }
}

} // anonymous namespace

int circle_fit(const std::vector<double>& row,
               const std::vector<double>& col,
               const CircleFitParams& p,
               CircleFitResult& out)
{
    out = CircleFitResult();

    const size_t n = row.size();
    if (n != col.size())                            return 2;
    if (n < 3)                                      return 1;
    if (!(p.ransac_thresh > 0.0))                   return 2;
    if (p.max_iters < 1)                            return 2;
    if (!(p.confidence > 0.0 && p.confidence < 1.0))return 2;
    if (p.min_inliers < 3)                          return 2;

    const int ni = (int)n;

    // ---- 1) RANSAC（核心去噪） ----
    cv::RNG rng(p.seed != 0u ? p.seed : (unsigned int)cv::getTickCount());

    int    best_count = 0;
    double best_cx = 0.0, best_cy = 0.0, best_r = 0.0;
    std::vector<int> best_inliers;

    int needed = p.max_iters;
    for (int iter = 0; iter < p.max_iters && iter < needed; ++iter) {
        const int i1 = rng.uniform(0, ni);
        int i2 = rng.uniform(0, ni);
        while (i2 == i1) i2 = rng.uniform(0, ni);
        int i3 = rng.uniform(0, ni);
        while (i3 == i1 || i3 == i2) i3 = rng.uniform(0, ni);

        double cx = 0.0, cy = 0.0, r = 0.0;
        if (!circle_from_three(col[(size_t)i1], row[(size_t)i1],
                               col[(size_t)i2], row[(size_t)i2],
                               col[(size_t)i3], row[(size_t)i3],
                               cx, cy, r))
            continue;

        std::vector<int> inl;
        inl.reserve((size_t)ni);
        for (int i = 0; i < ni; ++i) {
            if (std::fabs(circle_radial_residual(col[(size_t)i], row[(size_t)i],
                                                 cx, cy, r)) <= p.ransac_thresh)
                inl.push_back(i);
        }

        if ((int)inl.size() > best_count) {
            best_count = (int)inl.size();
            best_cx = cx; best_cy = cy; best_r = r;
            best_inliers.swap(inl);

            // 自适应迭代数：N = log(1-conf) / log(1 - w^3)
            const double w = (double)best_count / (double)ni;
            const double p_all_out = 1.0 - w * w * w;
            if (p_all_out <= 0.0) {
                needed = iter + 1;                    // 全内点：立即收敛
            } else {
                const double ratio =
                    std::log(1.0 - p.confidence) / std::log(p_all_out);
                int k = (int)std::ceil(ratio);
                if (k < 1) k = 1;
                if (k < needed) needed = k;
            }
        }
    }

    if (best_count < p.min_inliers)
        return 3;

    double cx = best_cx, cy = best_cy, r = best_r;
    std::vector<int> idx = best_inliers;

    // ---- 2) 先用内点做一次几何最小二乘，给 3σ 一个稳定初值 ----
    circle_refine_geometric(row, col, idx, p.max_ls_iters, p.ls_tol, cx, cy, r);

    // ---- 3) 3σ 准则（可选精化） ----
    if (p.sigma_mult > 0.0 && p.max_sigma_iters > 0 && idx.size() > 3) {
        for (int it = 0; it < p.max_sigma_iters; ++it) {
            double s2 = 0.0;
            for (size_t k = 0; k < idx.size(); ++k) {
                const double d = circle_radial_residual(
                    col[(size_t)idx[k]], row[(size_t)idx[k]], cx, cy, r);
                s2 += d * d;
            }
            const double sigma = std::sqrt(s2 / (double)idx.size());
            if (!(sigma > 0.0))
                break;

            const double lim = p.sigma_mult * sigma;
            std::vector<int> keep;
            keep.reserve(idx.size());
            for (size_t k = 0; k < idx.size(); ++k) {
                const double d = circle_radial_residual(
                    col[(size_t)idx[k]], row[(size_t)idx[k]], cx, cy, r);
                if (std::fabs(d) <= lim)
                    keep.push_back(idx[k]);
            }
            if (keep.size() == idx.size())
                break;                                // 本轮无剔除
            if (keep.size() < 3)
                break;                                // 不能再剔

            idx.swap(keep);
            circle_refine_geometric(row, col, idx, p.max_ls_iters, p.ls_tol, cx, cy, r);
        }
    }

    // ---- 4) 几何最小二乘最终精化 ----
    if (p.refine_ls && idx.size() >= 3)
        circle_refine_geometric(row, col, idx, p.max_ls_iters, p.ls_tol, cx, cy, r);

    if (!std::isfinite(cx) || !std::isfinite(cy) || !std::isfinite(r) || r <= 0.0)
        return 3;

    // ---- 5) 汇总 ----
    double s2 = 0.0;
    out.inlier_mask.assign(n, 0);
    for (size_t k = 0; k < idx.size(); ++k) {
        const int i = idx[k];
        const double d = circle_radial_residual(col[(size_t)i], row[(size_t)i],
                                                cx, cy, r);
        s2 += d * d;
        out.inlier_mask[(size_t)i] = 1;
    }

    out.success      = true;
    out.center_col   = cx;
    out.center_row   = cy;
    out.radius       = r;
    out.inlier_count = (int)idx.size();
    out.rms          = std::sqrt(s2 / (double)idx.size());
    return 0;
}

int plane_fit(const std::vector<double>& x,
              const std::vector<double>& y,
              const std::vector<double>& z,
              const PlaneFitParams& p,
              PlaneFitResult& out)
{
    out = PlaneFitResult();

    const size_t n = x.size();
    if (n != y.size() || n != z.size())             return 2;
    if (n < 3)                                      return 1;
    if (!(p.dist_thresh > 0.0))                     return 2;
    if (p.max_iters < 1)                            return 2;
    if (!(p.confidence > 0.0 && p.confidence < 1.0))return 2;
    if (p.refine_rounds < 0)                        return 2;

    const int ni = (int)n;

    // ---- 1) (x,y) 中心化：3x3 方程元素限制在数据尺度内 ----
    double mx = 0.0, my = 0.0;
    for (int i = 0; i < ni; ++i) { mx += x[(size_t)i]; my += y[(size_t)i]; }
    mx /= (double)ni; my /= (double)ni;

    double xy_scale = 1e-12;
    for (int i = 0; i < ni; ++i) {
        xy_scale = std::max(xy_scale, std::fabs(x[(size_t)i] - mx));
        xy_scale = std::max(xy_scale, std::fabs(y[(size_t)i] - my));
    }
    const double tiny_det = 1e-10 * xy_scale * xy_scale;

    // ---- 2) RANSAC 主循环（自适应迭代数） ----
    cv::RNG rng(p.seed);

    double best_a = 0.0, best_b = 0.0, best_c = 0.0;
    int    best_count = 0;

    int needed = p.max_iters;
    for (int iter = 0; iter < p.max_iters && iter < needed; ++iter) {
        const int i0 = rng.uniform(0, ni);
        int i1 = rng.uniform(0, ni);
        while (i1 == i0) i1 = rng.uniform(0, ni);
        int i2 = rng.uniform(0, ni);
        while (i2 == i0 || i2 == i1) i2 = rng.uniform(0, ni);

        const double u0 = x[(size_t)i0] - mx, v0 = y[(size_t)i0] - my;
        const double u1 = x[(size_t)i1] - mx, v1 = y[(size_t)i1] - my;
        const double u2 = x[(size_t)i2] - mx, v2 = y[(size_t)i2] - my;

        const double det = (u1 - u0) * (v2 - v0) - (u2 - u0) * (v1 - v0);
        if (std::fabs(det) < tiny_det)
            continue;                             // 投影共线，样本退化

        Eigen::Matrix3d M;
        M << u0, v0, 1.0,
             u1, v1, 1.0,
             u2, v2, 1.0;
        const Eigen::Vector3d rhs(z[(size_t)i0], z[(size_t)i1], z[(size_t)i2]);
        const Eigen::Vector3d abc = M.partialPivLu().solve(rhs);
        if (!abc.allFinite())
            continue;

        const double a = abc(0), b = abc(1), c = abc(2);
        const double scale = p.geometric_dist
                           ? 1.0 / std::sqrt(a * a + b * b + 1.0)
                           : 1.0;

        int count = 0;
        for (int i = 0; i < ni; ++i) {
            const double r = std::fabs(
                z[(size_t)i] - (a * (x[(size_t)i] - mx) + b * (y[(size_t)i] - my) + c));
            if (r * scale <= p.dist_thresh)
                ++count;
        }

        if (count > best_count) {
            best_count = count;
            best_a = a; best_b = b; best_c = c;

            // 自适应迭代数：N = log(1-conf) / log(1 - w^3)，w^3 钳位防数值不稳定
            const double w  = (double)count / (double)ni;
            const double pw = std::min(1.0 - 1e-12, w * w * w);
            const double ratio =
                std::log(1.0 - p.confidence) / std::log(1.0 - pw);
            int k = (int)std::ceil(ratio);
            if (k < iter + 1) k = iter + 1;
            if (k < needed) needed = k;
        }
    }

    if (best_count < 3)
        return 3;

    // ---- 3) 内点精拟合（refine_rounds + 1 轮，逐轮重收集内点） ----
    double a = best_a, b = best_b, c = best_c;
    std::vector<int> idx;

    const int rounds = p.refine_rounds + 1;
    for (int round = 0; round < rounds; ++round) {
        const double scale = p.geometric_dist
                           ? std::sqrt(a * a + b * b + 1.0)
                           : 1.0;
        idx.clear();
        idx.reserve((size_t)ni);
        for (int i = 0; i < ni; ++i) {
            const double r = std::fabs(
                z[(size_t)i] - (a * (x[(size_t)i] - mx) + b * (y[(size_t)i] - my) + c));
            if (r <= p.dist_thresh * scale)
                idx.push_back(i);
        }
        if (idx.size() < 3)
            break;                                // 保留上一轮结果

        Eigen::MatrixXd A((Eigen::Index)idx.size(), 3);
        Eigen::VectorXd zz((Eigen::Index)idx.size());
        for (size_t j = 0; j < idx.size(); ++j) {
            const int i = idx[j];
            A((Eigen::Index)j, 0) = x[(size_t)i] - mx;
            A((Eigen::Index)j, 1) = y[(size_t)i] - my;
            A((Eigen::Index)j, 2) = 1.0;
            zz((Eigen::Index)j)   = z[(size_t)i];
        }

        Eigen::ColPivHouseholderQR<Eigen::MatrixXd> qr(A);
        if (qr.rank() < 3)
            break;                                // 内点 (x,y) 共线，保留上一轮
        const Eigen::Vector3d sol = qr.solve(zz);
        if (!sol.allFinite())
            break;

        a = sol(0); b = sol(1); c = sol(2);
    }

    // 坐标还原：c_out = c - a*mx - b*my
    const double c_out = c - a * mx - b * my;

    if (!std::isfinite(a) || !std::isfinite(b) || !std::isfinite(c_out))
        return 3;

    // ---- 4) 汇总（最终内点 = 用最终模型重收集一遍） ----
    const double scale = p.geometric_dist
                       ? std::sqrt(a * a + b * b + 1.0)
                       : 1.0;
    idx.clear();
    out.inlier_mask.assign(n, 0);
    double s2 = 0.0;
    for (int i = 0; i < ni; ++i) {
        const double r = std::fabs(
            z[(size_t)i] - (a * x[(size_t)i] + b * y[(size_t)i] + c_out));
        if (r <= p.dist_thresh * scale) {
            idx.push_back(i);
            out.inlier_mask[(size_t)i] = 1;
            s2 += r * r;
        }
    }
    if (idx.size() < 3)
        return 3;

    out.success      = true;
    out.a            = a;
    out.b            = b;
    out.c            = c_out;
    out.inlier_count = (int)idx.size();
    out.rms          = std::sqrt(s2 / (double)idx.size());
    return 0;
}

int plane_fit_multi(const std::vector<double>& x,
                    const std::vector<double>& y,
                    const std::vector<double>& z,
                    const PlaneFitMultiParams& p,
                    PlaneFitMultiResult& out)
{
    out = PlaneFitMultiResult();

    const size_t n = x.size();
    if (n != y.size() || n != z.size())                 return 2;
    if (n < 3)                                          return 1;
    if (p.max_planes < 1)                               return 2;
    if (!(p.min_inlier_frac > 0.0 && p.min_inlier_frac <= 1.0)) return 2;

    std::vector<int> remaining(n);
    for (size_t i = 0; i < n; ++i) remaining[i] = (int)i;

    for (int k = 0; k < p.max_planes && remaining.size() >= 3; ++k) {
        std::vector<double> xs, ys, zs;
        xs.reserve(remaining.size());
        ys.reserve(remaining.size());
        zs.reserve(remaining.size());
        for (size_t i = 0; i < remaining.size(); ++i) {
            xs.push_back(x[(size_t)remaining[i]]);
            ys.push_back(y[(size_t)remaining[i]]);
            zs.push_back(z[(size_t)remaining[i]]);
        }

        PlaneFitResult r;
        const int code = plane_fit(xs, ys, zs, p.fit, r);
        if (code != 0 || !r.success)
            break;

        if ((double)r.inlier_count < p.min_inlier_frac * (double)n)
            break;                                // 内点太少，视为残余噪声

        out.planes.push_back(r);

        // 从剩余点中剔除本平面内点（inlier_mask 对应子数组顺序）
        std::vector<int> rest;
        rest.reserve(remaining.size() - (size_t)r.inlier_count);
        for (size_t i = 0; i < remaining.size(); ++i)
            if (!r.inlier_mask[i])
                rest.push_back(remaining[i]);
        remaining.swap(rest);
    }

    return out.planes.empty() ? 3 : 0;
}
} // namespace cvflow
