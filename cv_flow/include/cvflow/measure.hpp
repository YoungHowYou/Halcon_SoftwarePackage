/*=============================================================================
 * cvflow/measure.hpp — 一维边缘测量（HALCON measure_pos 语义子集）
 * 从 cvr.hpp 迁出（工程拆分：流程类 → cv_flow；2026-09-29）。算法零三方依赖。
 *===========================================================================*/

#pragma once

#include <cstdint>
#include <vector>

/*===========================================================================
 * 1D 边缘测量
 * （原 include/cvr/cvr_measure.hpp）
 *=========================================================================*/
/*=============================================================================
 * cvr_measure.hpp — 一维边缘测量（HALCON measure_pos 语义子集）
 *
 * 算法流程（与 HALCON 一致的核心步骤）：
 *   1) 沿测量矩形主轴抽取一维灰度剖面（双线性采样 + 垂直方向平均）
 *   2) 构造高斯一阶导数核 G'(x; sigma)
 *    3) 剖面与核卷积（mode='same'）
 *   4) |d| 局部极大值 + 振幅阈值过滤
 *   5) 抛物线亚像素插值
 *   6) 按位置排序、去重（间距 <= 0.5 像素合并）
 *   7) 方向过滤（transition: 1 仅正边缘 / -1 仅负边缘 / 0 全部），映射回 2D 坐标
 *
 * 输入为 8 位单通道灰度图（raw 字节缓冲，行优先），不依赖 OpenCV。
 *===========================================================================*/


namespace cvflow {

/* 测量结果：边缘点的行/列（亚像素）与振幅（一阶梯度幅值） */
struct MeasureResult {
    std::vector<double> row;
    std::vector<double> col;
    std::vector<double> amplitude;
};

/* 参数语义与 HALCON measure_pos 对应：
 *   (column, row) 矩形中心；phi 主轴方向（弧度）；
 *   length1/length2 矩形半长/半宽（像素）；sigma 高斯平滑；
 *   threshold 振幅阈值；transition 极性（1 正 / -1 负 / 0 全部）
 * 返回 false 表示参数非法（sigma<=0、length1<1 等），结果为空向量。 */
bool measure_pos(const std::uint8_t* gray, int width, int height,
                     double column, double row, double phi,
                     double length1, double length2, double sigma,
                     double threshold, int transition,
                     MeasureResult& out);

/*===========================================================================
 * 圆周边缘测量：均分圆弧 → 逐点 measure_pos → 每点取离圆心最远的边缘
 *
 * 均分点（i = 0..num_points-1）：
 *   theta_i = angle_start + i * (angle_extent / num_points)
 *   cx = center_col + radius * cos(theta_i)
 *   cy = center_row + radius * sin(theta_i)
 * 以 (cx, cy) 为测量矩形中心、theta_i 为主轴方向（径向朝外）调用 measure_pos；
 * 一点命中多条边缘时只保留离圆心最远的那条（等价于沿主轴 t 最大）。
 *
 * 参数：
 *   center_col/center_row  圆心（列, 行）——与 measure_pos 的 (column, row) 同序
 *   radius                 圆周半径（像素，>0）
 *   num_points             均分点数（>0）；整圆时首尾不重复
 *   angle_start/angle_extent  起始角与张角（弧度）；extent 可为负（顺时针），
 *                           ==0 视为参数非法
 *   length1/length2/sigma/threshold/transition  原样透传给 measure_pos
 *
 * 输出：row/col/amplitude/angle 四组等长向量，按 theta_i 递增排列；
 *       某点未测到边缘则跳过（因此长度可能小于 num_points）。
 *
 * 返回 false 仅表示参数非法（空图、radius<=0、num_points<1、angle_extent==0、
 * sigma<=0、length1<1、尺寸不足），"部分点无边缘"不算失败。
 *
 * 注意：length1 是径向半长；length1 >= radius 时测量矩形会越过圆心，
 *       可能把对侧边缘当成"最远"结果（调用方需自行控制）。
 *=========================================================================*/
struct CircleMeasureResult {
    std::vector<double> row;
    std::vector<double> col;
    std::vector<double> amplitude;   // 所选边缘的振幅（带符号，语义同 MeasureResult）
    std::vector<double> angle;       // 该点的圆周角 theta_i（弧度）
};

bool circle_measure_pos(const std::uint8_t* gray, int width, int height,
                        double center_col, double center_row, double radius,
                        int num_points,
                        double angle_start, double angle_extent,
                        double length1, double length2, double sigma,
                        double threshold, int transition,
                        CircleMeasureResult& out);

} // namespace cvflow