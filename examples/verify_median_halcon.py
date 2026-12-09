# -*- coding: utf-8 -*-
# cv_region gray_feature('median') 与 HALCON gray_features 口径对照验证脚本
#
# HALCON median 规则（hrun 探针实测，非教科书定义）：
#   n == 1      : s[0]
#   n 偶数      : (s[n/2-1] + s[n/2]) / 2
#   n 奇数(>=3) : 跳过正中间元素，(s[(n-1)/2-1] + s[(n-1)/2+1]) / 2
#   整数图再 round(x+0.5)，实数图保留小数。
#
# 运行：python verify_median_halcon.py
import numpy as np
import cv_region as cvr


def make_region(n):
    r = cvr.Region()
    r.runs = [(0, 0, n - 1)]          # 单行 run: row=0, col 0..n-1
    return r


def median_of(vals, dtype, depth):
    arr = np.array([vals], dtype=dtype)
    return make_region(len(vals)).gray_feature(arr, len(vals), 1, depth, 'median')


def main():
    print('cv_region:', cvr.__file__)

    cases = [
        # (像素, numpy dtype, depth, HALCON 预期, 说明)
        ([1, 2, 3, 50, 100], np.uint8,   'uint8',   26.0,  '奇数跳中间 (2+50)/2'),
        ([1.0, 2.0, 100.0],  np.float32, 'float32', 50.5,  '奇数跳中间，实数不取整'),
        ([10, 20],           np.uint8,   'uint8',   15.0,  '偶数平均 + .5 进位'),
        ([42],               np.uint8,   'uint8',   42.0,  'n=1 取自身'),
        ([1, 2, 3, 4],       np.uint8,   'uint8',   3.0,   '偶数 (2+3)/2=2.5->3'),
        ([-20, 10],          np.int16,   'int16',  -5.0,   '负数偶数平均'),
    ]

    print('%-20s %-8s %10s %10s  %s' % ('pixels', 'dtype', 'cvr', 'HALCON', 'match'))
    all_ok = True
    for vals, dt, depth, expect, note in cases:
        got = median_of(vals, dt, depth)
        ok = abs(got - expect) < 1e-9
        all_ok &= ok
        print('%-20s %-8s %10s %10s  %s  (%s)'
              % (str(vals), depth, got, expect, 'OK' if ok else 'FAIL', note))

    # 与 np.median 的差异（奇数 n）
    vals = [1, 2, 3, 50, 100]
    s = sorted(vals)
    mid = len(vals) // 2
    print('\nnp.median([1,2,3,50,100]) =', np.median(vals), ' <- 取正中间')
    print('HALCON/cv_region           =', (s[mid - 1] + s[mid + 1]) / 2, ' <- 跳中间取相邻均值')

    if not all_ok:
        raise SystemExit('存在与 HALCON 不一致的用例')
    print('\n全部用例与 HALCON 一致')


if __name__ == '__main__':
    main()
