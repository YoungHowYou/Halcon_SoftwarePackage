/*=============================================================================
 * test_m11_circle_fit.cpp — circle_fit 圆拟合单元测试
 *   覆盖：理想圆 + 离群点（RANSAC）、高斯噪声、3σ 剔除、参数/退化校验
 *===========================================================================*/

#include "cvflow/fit.hpp"

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

namespace {

const double kPi = 3.14159265358979323846;

int g_failures = 0;

void check(bool ok, const char* what)
{
    if (!ok) {
        std::printf("FAIL: %s\n", what);
        ++g_failures;
    } else {
        std::printf("ok:   %s\n", what);
    }
}

bool near(double a, double b, double tol)
{
    return std::fabs(a - b) <= tol;
}

/* 生成整圆上的 n 个点 */
void makeCirclePoints(double cc, double cr, double r, int n,
                      std::vector<double>& row, std::vector<double>& col)
{
    row.clear();
    col.clear();
    for (int i = 0; i < n; ++i) {
        const double th = 2.0 * kPi * (double)i / (double)n;
        col.push_back(cc + r * std::cos(th));
        row.push_back(cr + r * std::sin(th));
    }
}

} // namespace

int main()
{
    using cvflow::circle_fit;
    using cvflow::CircleFitParams;
    using cvflow::CircleFitResult;

    // 1) 理想圆 + 3 个远离的离群点：RANSAC 应剔除离群点并精确拟合
    {
        std::vector<double> row, col;
        makeCirclePoints(120.0, 100.0, 50.0, 36, row, col);
        col.push_back(600.0); row.push_back(600.0);
        col.push_back(-300.0); row.push_back(50.0);
        col.push_back(120.0); row.push_back(900.0);

        CircleFitParams p;      // 默认 ransac_thresh=2.0, seed=12345
        CircleFitResult r;
        const int code = circle_fit(row, col, p, r);

        check(code == 0 && r.success, "ideal+outliers: fit succeeds");
        check(near(r.center_col, 120.0, 1e-4), "ideal+outliers: center col exact");
        check(near(r.center_row, 100.0, 1e-4), "ideal+outliers: center row exact");
        check(near(r.radius, 50.0, 1e-4), "ideal+outliers: radius exact");
        check(r.inlier_count == 36, "ideal+outliers: 36 inliers (outliers rejected)");
        check(r.inlier_mask.size() == row.size(), "ideal+outliers: mask length = point count");
        check(near(r.rms, 0.0, 1e-6), "ideal+outliers: rms ~ 0");
    }

    // 2) 高斯噪声：拟合精度应在噪声量级以内
    {
        std::vector<double> row, col;
        makeCirclePoints(100.0, 90.0, 60.0, 100, row, col);
        std::mt19937 gen(20241104u);
        std::normal_distribution<double> noise(0.0, 0.3);
        for (size_t i = 0; i < row.size(); ++i) {
            col[i] += noise(gen);
            row[i] += noise(gen);
        }

        CircleFitParams p;
        CircleFitResult r;
        const int code = circle_fit(row, col, p, r);

        check(code == 0 && r.success, "gaussian noise: fit succeeds");
        check(near(r.center_col, 100.0, 0.3), "gaussian noise: center col within 0.3");
        check(near(r.center_row, 90.0, 0.3), "gaussian noise: center row within 0.3");
        check(near(r.radius, 60.0, 0.15), "gaussian noise: radius within 0.15");
    }

    // 3) 3σ 准则：RANSAC 阈值放宽（8px）后偏移点仍算内点，再由 3σ 剔除
    {
        std::vector<double> row, col;
        makeCirclePoints(80.0, 70.0, 40.0, 80, row, col);
        // 10%（8/80）的点沿径向向外偏移 5 像素
        for (int i = 0; i < 8; ++i) {
            const size_t k = (size_t)(i * 10);
            const double dx = col[k] - 80.0;
            const double dy = row[k] - 70.0;
            const double d = std::sqrt(dx * dx + dy * dy);
            col[k] += 5.0 * dx / d;
            row[k] += 5.0 * dy / d;
        }

        CircleFitParams pOff;
        pOff.ransac_thresh = 8.0;
        pOff.sigma_mult = 0.0;          // 关闭 3σ
        CircleFitResult rOff;
        check(circle_fit(row, col, pOff, rOff) == 0, "3sigma: fit without 3sigma succeeds");

        CircleFitParams pOn;
        pOn.ransac_thresh = 8.0;
        pOn.sigma_mult = 3.0;           // 开启 3σ
        CircleFitResult rOn;
        check(circle_fit(row, col, pOn, rOn) == 0, "3sigma: fit with 3sigma succeeds");

        check(rOff.inlier_count == 80, "3sigma off: all 80 points kept");
        check(rOn.inlier_count == 72, "3sigma on: 8 offset points rejected");
        check(rOn.rms < rOff.rms * 0.5, "3sigma on: rms significantly reduced");
        check(near(rOn.radius, 40.0, 1e-3), "3sigma on: radius back to 40");
    }

    // 4) 参数/退化校验
    {
        std::vector<double> row, col;
        makeCirclePoints(50.0, 50.0, 10.0, 10, row, col);

        CircleFitParams p;
        CircleFitResult r;

        std::vector<double> row2(row.begin(), row.begin() + 2);
        std::vector<double> col2(col.begin(), col.begin() + 2);
        check(circle_fit(row2, col2, p, r) == 1, "2 points -> error code 1");

        std::vector<double> colShort(col.begin(), col.end() - 1);
        check(circle_fit(row, colShort, p, r) == 2, "size mismatch -> error code 2");

        CircleFitParams bad = p;
        bad.confidence = 1.5;
        check(circle_fit(row, col, bad, r) == 2, "confidence out of range -> error code 2");

        bad = p;
        bad.ransac_thresh = 0.0;
        check(circle_fit(row, col, bad, r) == 2, "ransac_thresh <= 0 -> error code 2");
    }

    // 5) 随机散点 + 极小阈值 + 高内点要求：RANSAC 找不到共识 -> 错误码 3
    {
        std::mt19937 gen(7u);
        std::uniform_real_distribution<double> uni(0.0, 1000.0);
        std::vector<double> row, col;
        for (int i = 0; i < 30; ++i) {
            col.push_back(uni(gen));
            row.push_back(uni(gen));
        }

        CircleFitParams p;
        p.ransac_thresh = 0.001;
        p.min_inliers = 10;
        CircleFitResult r;
        check(circle_fit(row, col, p, r) == 3, "random scatter -> error code 3 (no consensus)");
        check(!r.success, "random scatter -> success = false");
    }

    if (g_failures == 0) std::printf("ALL PASSED\n");
    return g_failures == 0 ? 0 : 1;
}