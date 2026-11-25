/*=============================================================================
 * test_m12_plane_fit.cpp — plane_fit 平面拟合单元测试
 *   覆盖：理想平面 + 离群点（RANSAC）、高斯噪声、数值稳定性（大坐标平移）、
 *         参数/退化校验、竖直平面病态解
 *===========================================================================*/

#include "cvflow/fit.hpp"

#include <cmath>
#include <cstdio>
#include <random>
#include <vector>

namespace {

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

/* 生成 n 个高度场点：z = a*x + b*y + c + 噪声 */
void makePlanePoints(double a, double b, double c, int n, double sigma, unsigned int seed,
                     std::vector<double>& x, std::vector<double>& y, std::vector<double>& z,
                     double xoff = 0.0, double yoff = 0.0)
{
    std::mt19937 gen(seed);
    std::uniform_real_distribution<double> uni(-10.0, 10.0);
    std::normal_distribution<double> noise(0.0, sigma);
    x.clear(); y.clear(); z.clear();
    for (int i = 0; i < n; ++i) {
        const double xx = uni(gen) + xoff;
        const double yy = uni(gen) + yoff;
        x.push_back(xx);
        y.push_back(yy);
        z.push_back(a * xx + b * yy + c + noise(gen));
    }
}

} // namespace

int main()
{
    using cvflow::plane_fit;
    using cvflow::PlaneFitParams;
    using cvflow::PlaneFitResult;

    // 1) 理想平面 + 10% 飞点：RANSAC 应剔除离群点并精确拟合
    {
        std::vector<double> x, y, z;
        makePlanePoints(0.10, -0.05, 2.0, 1000, 0.005, 42u, x, y, z);
        std::mt19937 gen(43u);
        std::uniform_real_distribution<double> uni(-10.0, 10.0);
        for (int i = 0; i < 100; ++i) {   // 追加 100 个远离真平面的飞点
            const double xx = uni(gen), yy = uni(gen);
            x.push_back(xx);
            y.push_back(yy);
            z.push_back(0.10 * xx - 0.05 * yy + 2.0 + ((i % 2 == 0) ? 0.5 : -0.5));
        }

        PlaneFitParams p;      // 默认 dist_thresh=0.02
        PlaneFitResult r;
        const int code = plane_fit(x, y, z, p, r);

        check(code == 0 && r.success, "ideal+outliers: fit succeeds");
        check(near(r.a, 0.10, 0.01), "ideal+outliers: a within 0.01");
        check(near(r.b, -0.05, 0.01), "ideal+outliers: b within 0.01");
        check(near(r.c, 2.0, 0.02), "ideal+outliers: c within 0.02");
        check(std::abs(r.inlier_count - 1000) <= 10,
              "ideal+outliers: inlier count ~= 1000 (outliers rejected)");
        check(r.inlier_mask.size() == x.size(), "ideal+outliers: mask length = point count");
        check(r.rms < 0.01, "ideal+outliers: rms below noise floor margin");

        int outliers_kept = 0;
        for (size_t i = 1000; i < x.size(); ++i) outliers_kept += r.inlier_mask[i];
        check(outliers_kept == 0, "ideal+outliers: no artificial outlier kept");
    }

    // 2) 高斯噪声（无飞点）：拟合精度应在噪声量级附近
    {
        std::vector<double> x, y, z;
        makePlanePoints(-0.2, 0.3, -1.5, 500, 0.02, 7u, x, y, z);

        PlaneFitParams p;
        PlaneFitResult r;
        const int code = plane_fit(x, y, z, p, r);

        check(code == 0 && r.success, "gaussian noise: fit succeeds");
        check(near(r.a, -0.2, 0.01), "gaussian noise: a within 0.01");
        check(near(r.b, 0.3, 0.01), "gaussian noise: b within 0.01");
        check(near(r.c, -1.5, 0.02), "gaussian noise: c within 0.02");
    }

    // 3) 大坐标平移（模拟 UTM x ~ 5e5）：中心化保证精度不衰减
    {
        std::vector<double> x, y, z, x2, y2, z2;
        makePlanePoints(0.10, -0.05, 2.0, 500, 0.005, 99u, x, y, z);
        makePlanePoints(0.10, -0.05, 2.0, 500, 0.005, 99u, x2, y2, z2,
                        5.0e5, 3.0e6);

        PlaneFitParams p;
        PlaneFitResult r1, r2;
        check(plane_fit(x, y, z, p, r1) == 0, "utm shift: origin fit succeeds");
        check(plane_fit(x2, y2, z2, p, r2) == 0, "utm shift: shifted fit succeeds");

        check(near(r1.a, r2.a, 1e-8) && near(r1.b, r2.b, 1e-8),
              "utm shift: a/b invariant under +5e5/+3e6 translation");
        // 显式 c 对坐标量级天然敏感（c_out = c - da*mx - db*my，斜率估计误差
        // 被坐标放大），有意义的等价性是逐点残差一致：
        double max_dres = 0.0;
        for (size_t i = 0; i < x.size(); ++i) {
            const double res1 = z[i]  - (r1.a * x[i]  + r1.b * y[i]  + r1.c);
            const double res2 = z2[i] - (r2.a * x2[i] + r2.b * y2[i] + r2.c);
            max_dres = std::max(max_dres, std::fabs(res1 - res2));
        }
        check(max_dres < 1e-3,
              "utm shift: per-point residuals match between shifted/origin (< 1e-3)");
    }

    // 4) 参数/退化校验
    {
        std::vector<double> x, y, z;
        makePlanePoints(0.1, 0.1, 0.0, 10, 0.0, 1u, x, y, z);

        PlaneFitParams p;
        PlaneFitResult r;

        std::vector<double> z2(z.begin(), z.begin() + 2);
        check(plane_fit(x, y, z2, p, r) == 2, "size mismatch -> error code 2");

        std::vector<double> x2(x.begin(), x.begin() + 2);
        std::vector<double> y2(y.begin(), y.begin() + 2);
        check(plane_fit(x2, y2, z2, p, r) == 1, "2 points -> error code 1");

        PlaneFitParams bad = p;
        bad.dist_thresh = 0.0;
        check(plane_fit(x, y, z, bad, r) == 2, "dist_thresh <= 0 -> error code 2");

        bad = p;
        bad.confidence = 1.5;
        check(plane_fit(x, y, z, bad, r) == 2, "confidence out of range -> error code 2");

        bad = p;
        bad.refine_rounds = -1;
        check(plane_fit(x, y, z, bad, r) == 2, "refine_rounds < 0 -> error code 2");
    }

    // 5) 全部 (x,y) 共线 -> 数据退化，错误码 3
    {
        std::vector<double> x, y, z;
        for (int i = 0; i < 20; ++i) {
            x.push_back((double)i);
            y.push_back(2.0 * (double)i);   // y = 2x，全部共线
            z.push_back(0.1 * (double)i);
        }

        PlaneFitParams p;
        PlaneFitResult r;
        check(plane_fit(x, y, z, p, r) == 3, "collinear xy -> error code 3");
        check(!r.success, "collinear xy -> success = false");
    }

    // 6) refine_rounds = 0 与 = 1 结果差异应很小（二次精拟合只做微调）
    {
        std::vector<double> x, y, z;
        makePlanePoints(0.10, -0.05, 2.0, 800, 0.01, 123u, x, y, z);

        PlaneFitResult r0, r1;
        PlaneFitParams p0; p0.refine_rounds = 0;
        PlaneFitParams p1; p1.refine_rounds = 1;
        check(plane_fit(x, y, z, p0, r0) == 0, "refine 0: fit succeeds");
        check(plane_fit(x, y, z, p1, r1) == 0, "refine 1: fit succeeds");

        check(near(r0.a, r1.a, p1.dist_thresh / 10.0) &&
              near(r0.b, r1.b, p1.dist_thresh / 10.0) &&
              near(r0.c, r1.c, p1.dist_thresh / 10.0),
              "refine 0 vs 1: coefficient delta below dist_thresh/10");
    }

    // 7) geometric_dist = 1：阈值按垂直距离解释，水平平面上与竖直残差等价
    {
        std::vector<double> x, y, z;
        makePlanePoints(0.02, -0.01, 1.0, 500, 0.005, 55u, x, y, z);

        PlaneFitParams p; p.geometric_dist = true;
        PlaneFitResult r;
        check(plane_fit(x, y, z, p, r) == 0, "geometric_dist: fit succeeds");
        check(near(r.a, 0.02, 0.01) && near(r.b, -0.01, 0.01) && near(r.c, 1.0, 0.02),
              "geometric_dist: coefficients accurate on near-horizontal plane");
    }

    // 8) plane_fit_multi：三块空间展布的平面patch（20x20 网格，台阶 1.0）。
    //    跨patch桥接平面在patch边缘残差 ~ tilt*半尺寸 ≈ 0.5*1.0 >> 阈值，无法吞并；
    //    注意：若结构退化成"点状小簇"，跨簇假象平面与真平面内点数接近，
    //    是 max-consensus RANSAC 的固有歧义，本函数同样无法区分（见 fit.hpp 注释）。
    {
        std::mt19937 gen(2026u);
        std::normal_distribution<double> local(0.0, 0.005);
        const double x0[3] = {0.0, 6.0, 3.0};
        const double y0[3] = {0.0, 0.0, 6.0};
        const double cz[3] = {0.0, 1.0, 2.0};
        std::vector<double> x, y, z;
        for (int k = 0; k < 3; ++k)
            for (int i = 0; i < 20; ++i)
                for (int j = 0; j < 20; ++j) {
                    const double xx = x0[k] + i * 0.1;
                    const double yy = y0[k] + j * 0.1;
                    x.push_back(xx); y.push_back(yy);
                    z.push_back(0.10 * xx - 0.05 * yy + 2.0 + cz[k] + local(gen));
                }

        cvflow::PlaneFitMultiParams mp;
        cvflow::PlaneFitMultiResult mr;
        const int code = cvflow::plane_fit_multi(x, y, z, mp, mr);

        check(code == 0, "multi: 3 stepped patches -> success");
        check((int)mr.planes.size() == 3, "multi: exactly 3 planes extracted");

        // 三patch同斜率、截距差 1.0：按 c 排序后逐patch校验
        std::vector<double> cs;
        for (size_t k = 0; k < mr.planes.size(); ++k) {
            cs.push_back(mr.planes[k].c);
            check(near(mr.planes[k].a, 0.10, 0.01), "multi: plane a ~ 0.10");
            check(near(mr.planes[k].b, -0.05, 0.01), "multi: plane b ~ -0.05");
            check(std::abs(mr.planes[k].inlier_count - 400) <= 8,
                  "multi: plane inlier count ~ 400");
        }
        std::sort(cs.begin(), cs.end());
        check(cs.size() == 3 && near(cs[1] - cs[0], 1.0, 0.1) && near(cs[2] - cs[1], 1.0, 0.1),
              "multi: plane intercepts differ by ~1.0");

        // 退化：平面单patch数据只应提取 1 个平面（第二轮内点不足即停）
        {
            std::vector<double> x1, y1, z1;
            makePlanePoints(0.1, 0.1, 0.0, 100, 0.005, 5u, x1, y1, z1);
            cvflow::PlaneFitMultiResult mr1;
            check(cvflow::plane_fit_multi(x1, y1, z1, mp, mr1) == 0,
                  "multi: single plane data -> success");
            check(mr1.planes.size() == 1, "multi: single plane data -> 1 plane only");
        }
    }

    if (g_failures == 0) std::printf("ALL PASSED\n");
    return g_failures == 0 ? 0 : 1;
}