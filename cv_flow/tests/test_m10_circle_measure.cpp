/*=============================================================================
 * test_m10_circle_measure.cpp — circle_measure_pos 圆周边缘测量单元测试
 *   合成圆盘/圆环图，验证：均分点数、角度递增、最远边缘选择、部分弧、参数校验
 *===========================================================================*/

#include "cvflow/measure.hpp"

#include <cmath>
#include <cstdio>
#include <cstdint>
#include <vector>

namespace {

const double kPi = 3.14159265358979323846;   // MSVC <cmath> 默认不定义 M_PI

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

/* 圆环图：r_in <= d <= r_out 为亮 */
std::vector<std::uint8_t> makeAnnulus(int w, int h, double cc, double cr,
                                      double r_in, double r_out,
                                      std::uint8_t bg = 20,
                                      std::uint8_t fg = 220)
{
    std::vector<std::uint8_t> img((size_t)w * h, bg);
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) {
            const double dx = (double)x - cc;
            const double dy = (double)y - cr;
            const double d = std::sqrt(dx * dx + dy * dy);
            if (d >= r_in && d <= r_out) img[(size_t)y * w + x] = fg;
        }
    return img;
}

/* 实心圆盘图：d <= r 为亮 */
std::vector<std::uint8_t> makeDisk(int w, int h, double cc, double cr, double r,
                                   std::uint8_t bg = 20,
                                   std::uint8_t fg = 220)
{
    return makeAnnulus(w, h, cc, cr, 0.0, r, bg, fg);
}

double distTo(double col, double row, double cc, double cr)
{
    return std::sqrt((col - cc) * (col - cc) + (row - cr) * (row - cr));
}

} // namespace

int main()
{
    using cvflow::circle_measure_pos;
    using cvflow::CircleMeasureResult;

    const int W = 200, H = 160;
    const double CC = 100.0, CR = 80.0;

    // 1) 圆环：矩形同时覆盖内(30)与外(45)两条边缘，应只保留离圆心最远的那条
    {
        auto img = makeAnnulus(W, H, CC, CR, 30.0, 45.0);

        CircleMeasureResult r;
        const bool ok = circle_measure_pos(img.data(), W, H, CC, CR, 40.0,
                                           36, 0.0, 2.0 * kPi,
                                           12.0, 2.0, 1.0, 30.0, 0, r);
        check(ok, "annulus full circle: call ok");
        check(r.row.size() == 36, "annulus: all 36 points measured");
        check(r.row.size() == r.col.size() &&
              r.row.size() == r.amplitude.size() &&
              r.row.size() == r.angle.size(),
              "annulus: output arrays have equal length");

        bool allOuter = !r.row.empty();
        for (size_t i = 0; i < r.row.size(); ++i) {
            const double d = distTo(r.col[i], r.row[i], CC, CR);
            if (d < 40.0) allOuter = false;   // 内边缘在 30，外边缘在 45
        }
        check(allOuter, "annulus: farthest edge (outer ~45) chosen, never inner ~30");

        if (!r.row.empty()) {
            const double d = distTo(r.col[0], r.row[0], CC, CR);
            check(near(d, 45.0, 1.5), "annulus: outer radius near 45");
        }

        bool angleIncreasing = true;
        for (size_t i = 1; i < r.angle.size(); ++i)
            if (!(r.angle[i] > r.angle[i - 1])) angleIncreasing = false;
        check(angleIncreasing, "annulus: angle strictly increasing");
    }

    // 2) 实心圆盘：只有一条边缘，结果半径 ≈ R
    {
        auto img = makeDisk(W, H, CC, CR, 40.0);

        CircleMeasureResult r;
        check(circle_measure_pos(img.data(), W, H, CC, CR, 40.0,
                                 24, 0.0, 2.0 * kPi,
                                 10.0, 2.0, 1.0, 30.0, 0, r),
              "disk: call ok");
        check(r.row.size() == 24, "disk: all 24 points measured");

        bool radiusOk = !r.row.empty();
        for (size_t i = 0; i < r.row.size(); ++i)
            if (!near(distTo(r.col[i], r.row[i], CC, CR), 40.0, 1.2))
                radiusOk = false;
        check(radiusOk, "disk: every point near radius 40");
    }

    // 3) 部分弧 0..90 度：9 点位于右下方（col>=cc, row>=cr）
    {
        auto img = makeDisk(W, H, CC, CR, 40.0);

        CircleMeasureResult r;
        check(circle_measure_pos(img.data(), W, H, CC, CR, 40.0,
                                 9, 0.0, kPi / 2.0,
                                 10.0, 2.0, 1.0, 30.0, 0, r),
              "arc: call ok");
        check(r.row.size() == 9, "arc: 9 points measured");
        if (!r.row.empty()) {
            check(near(r.angle.front(), 0.0, 1e-9), "arc: first angle = 0");
            check(near(r.angle.back(), kPi / 2.0 * (8.0 / 9.0), 1e-9),
                  "arc: last angle = start + (n-1)*step");
        }
        bool inQuadrant = !r.row.empty();
        for (size_t i = 0; i < r.row.size(); ++i)
            if (r.col[i] < CC - 1.0 || r.row[i] < CR - 1.0) inQuadrant = false;
        check(inQuadrant, "arc: all points in first quadrant (col>=cc, row>=cr)");
    }

    // 4) 参数校验
    {
        auto img = makeDisk(W, H, CC, CR, 40.0);
        CircleMeasureResult r;
        check(!circle_measure_pos(img.data(), W, H, CC, CR, 0.0,
                                  12, 0.0, 2.0 * kPi, 10.0, 2.0, 1.0, 30.0, 0, r)
              && r.row.empty(), "invalid radius rejected");
        check(!circle_measure_pos(img.data(), W, H, CC, CR, 40.0,
                                  0, 0.0, 2.0 * kPi, 10.0, 2.0, 1.0, 30.0, 0, r)
              && r.row.empty(), "num_points < 1 rejected");
        check(!circle_measure_pos(img.data(), W, H, CC, CR, 40.0,
                                  12, 0.0, 0.0, 10.0, 2.0, 1.0, 30.0, 0, r)
              && r.row.empty(), "zero angle_extent rejected");
        check(!circle_measure_pos(nullptr, W, H, CC, CR, 40.0,
                                  12, 0.0, 2.0 * kPi, 10.0, 2.0, 1.0, 30.0, 0, r),
              "null image rejected");
        check(!circle_measure_pos(img.data(), W, H, CC, CR, 40.0,
                                  12, 0.0, 2.0 * kPi, 10.0, 2.0, 0.0, 30.0, 0, r),
              "sigma <= 0 rejected");
    }

    // 5) 圆周大部分出界：返回 true，但只保留测得到的点
    {
        auto img = makeDisk(60, 60, 5.0, 5.0, 40.0);

        CircleMeasureResult r;
        check(circle_measure_pos(img.data(), 60, 60, 5.0, 5.0, 40.0,
                                 36, 0.0, 2.0 * kPi,
                                 8.0, 2.0, 1.0, 30.0, 0, r),
              "out-of-image circle: call ok");
        check(r.row.size() < 36, "out-of-image circle: some points skipped");
    }

    if (g_failures == 0) std::printf("ALL PASSED\n");
    return g_failures == 0 ? 0 : 1;
}