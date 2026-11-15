#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
vision_calib.py —— RoboMaster 校内赛视觉停车：相机标定与几何自检工具

用途
----
1) --check-only : 不用任何测量数据，验证默认参数、打印关键光学预算
                  （视场角、725mm 处标签像宽、像元对应的物理分辨率…）
2) 标定 fx/fy   : 读入 "不同距离下标签像宽" 的实测数据，最小二乘拟合 fx
3) 生成配置     : 输出可直接拷进 CanMV 代码的参数块，并把常数写入 JSON

测量数据格式（CSV，带表头，或 --measure D,w 追加）
------------------------------------------------
dist_mm,tag_w_px,tag_h_px
725,17.0,16.8
1000,12.3,12.2
...

tag_w_px 取 5 帧的均值；dist_mm 用卷尺量"相机光心到标签平面"的垂直距离。

原理
----
针孔模型： tag_w_px = fx * TAG_SIDE_MM / dist_mm
        =>  fx = dist_mm * tag_w_px / TAG_SIDE_MM
多组数据用最小二乘（过原点）:  fx = Σ(D_i·w_i) / Σ(D_i²/TAG_SIDE)
等价地：对 w 关于 (TAG_SIDE/D) 做斜率拟合。

用法
----
python vision_calib.py --check-only
python vision_calib.py --data calib.csv --out calib_params.json
python vision_calib.py --measure 725,17.0,16.8 --measure 1000,12.3,12.2
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

# Windows 控制台默认可能是 GBK，尽量切到 UTF-8 以免中文/符号报 UnicodeEncodeError
try:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")  # type: ignore[attr-defined]
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")  # type: ignore[attr-defined]
except Exception:
    pass

# ----------------------------------------------------------------------------
# 默认参数（换成你们实际的硬件参数后，--check-only 才有意义）
# ----------------------------------------------------------------------------
DEFAULTS = {
    # 比赛 / 标签（规则手册 V1.4）
    "tag_side_mm": 100.0,      # 3.2.3 标签外边长
    "tag_center_h_mm": 150.0,  # 3.2.3 标签中心离地
    "p0_dist_mm": 725.0,       # 2 修订表：目标停车点 P₀ 距墙
    "zone_center_mm": 175.0,   # 3.4.2 中心区 ±175 (55 分)
    "zone_middle_mm": 250.0,   # 3.4.2 中间区 ±250 (40 分)
    # 相机 / 传感器（按实际模组改）
    "framesize": (160, 120),   # QQVGA
    "sensor_width_mm": 3.6,    # 1/4" 光敏面宽（按模组 datasheet 改）
    "sensor_height_mm": 2.7,
    "sensor_px_width": 656,    # 全画幅水平像素数（OV2640: 1600x1200；OV7725: 656x488）
    "sensor_px_height": 488,
    "lens_f_mm": 2.8,          # 镜头标称焦距
    # 外参（相机 -> 承重轮接地区域形心），全部用卷尺量后改这里
    "cam_h_mm": 120.0,         # 相机光心离地高
    "cam_forward_mm": 30.0,    # 光心在行驶方向上到接地区域形心的距离（在轮心前方为正）
    "cam_lateral_mm": 0.0,     # 光心横向偏置
    "cam_pitch_deg": 0.0,      # 光轴相对水平面的下倾角（正=下倾）
    # 停车
    "brake_dist_mm": 40.0,     # 实测刹车距离（给刹车指令到静止的位移）
    # 设计目标（把 175 的容差收紧到这里）
    "design_z_tol_mm": 80.0,
    "design_x_tol_mm": 60.0,
    # 门限
    "gate_margin": 0.20,
    "gate_hamming": 1,
}


def px_focal_default(p: dict) -> tuple[float, float]:
    """由镜头焦距与传感器尺寸推算全画幅等效 fx/fy（仅用于自检）。"""
    fx_full = p["lens_f_mm"] / p["sensor_width_mm"] * p["sensor_px_width"]
    fy_full = p["lens_f_mm"] / p["sensor_height_mm"] * p["sensor_px_height"]
    return fx_full, fy_full


def scale_to_framesize(fx_full: float, fy_full: float, p: dict) -> tuple[float, float]:
    """把全画幅焦距缩放到当前 framesize。"""
    w, h = p["framesize"]
    return (fx_full * w / p["sensor_px_width"],
            fy_full * h / p["sensor_px_height"])


def fov_deg(f_px: float, n_px: int) -> float:
    return 2.0 * math.degrees(math.atan(n_px / 2.0 / f_px))


def check_only(p: dict) -> int:
    fx_full, fy_full = px_focal_default(p)
    fx, fy = scale_to_framesize(fx_full, fy_full, p)
    w, h = p["framesize"]
    cx, cy = w / 2.0, h / 2.0

    print("=" * 74)
    print("光学预算自检（把 DEFAULTS 换成你们硬件的真实参数后重跑）")
    print("=" * 74)
    print(f"全画幅等效焦距      : fx={fx_full:8.2f}px  fy={fy_full:8.2f}px")
    print(f"{w}x{h} 下焦距      : fx={fx:8.2f}px  fy={fy:8.2f}px   cx={cx:g} cy={cy:g}")
    print(f"视场角              : 水平 {fov_deg(fx, w):5.1f}°  垂直 {fov_deg(fy, h):5.1f}°")
    print()
    print("距离      标签像宽(px)  1px代表纵向(mm)  1px代表横向(mm)  是否可识别")
    print("-" * 74)
    for dist in (250, 350, 400, 500, 725, 1000, 1500, 2000, 2500, 3000):
        wpx = fx * p["tag_side_mm"] / dist
        # 距离的相对分辨率：d(dist)/d(wpx) = -dist/wpx  => 一个像素对应 |dist|/wpx mm
        dz_per_px = dist / wpx if wpx > 0 else float("inf")
        dx_per_px = dist / fx
        verdict = "OK" if wpx >= 8 else ("勉强" if wpx >= 5 else "不可用")
        print(f"{dist:6.0f}mm {wpx:12.1f} {dz_per_px:17.2f} {dx_per_px:16.2f}   {verdict}")
    print()
    wpx_725 = fx * p["tag_side_mm"] / p["p0_dist_mm"]
    print(f"P0=725mm 处标签像宽  : {wpx_725:.1f}px  "
          f"(占画幅宽 {100*wpx_725/w:.1f}%)")
    print(f"一个像素对应横向位移  : {p['p0_dist_mm']/fx:.2f}mm")
    print(f"一个像素对应纵向位移  : {p['p0_dist_mm']/wpx_725:.2f}mm  "
          f"(角点精度按 0.3px 计 -> ±{0.3*p['p0_dist_mm']/wpx_725:.1f}mm)")
    print()

    # 相机高度 / 倾角 与标签是否在视场内
    print("垂直视场自检（标签中心离地 150mm，需保持在垂直 FOV 内）")
    print("-" * 74)
    print("距离      标签中心相对光轴俯仰角   垂直半视场   结论")
    for dist in (250, 350, 500, 725, 1000, 1500, 2000):
        ax = p["cam_h_mm"] - dist * math.tan(math.radians(p["cam_pitch_deg"]))
        ang = math.degrees(math.atan((ax - p["tag_center_h_mm"]) / dist))
        half = fov_deg(fy, h) / 2.0
        ok = "在内" if abs(ang) <= half * 0.85 else "**接近/超出边界**"
        print(f"{dist:6.0f}mm {ang:20.2f}° {half:12.1f}°   {ok}")
    print()

    # 设计目标 vs 规则容差
    print("落点裕量核算")
    print("-" * 74)
    margin = p["zone_center_mm"] - max(p["design_z_tol_mm"], p["design_x_tol_mm"])
    print(f"中心区容差 ±{p['zone_center_mm']:.0f}mm，设计目标 "
          f"±{p['design_z_tol_mm']:.0f}(纵向)/±{p['design_x_tol_mm']:.0f}(横向)mm")
    print(f"留给 滤波+机械偏置+停车惯性 的裕量 : ±{margin:.0f}mm")
    print(f"停止判定距离 = P₀ - cam_forward - brake_dist = "
          f"{p['p0_dist_mm'] - p['cam_forward_mm'] - p['brake_dist_mm']:.0f}mm "
          f"(以 z_translation 为准)")
    if margin < 60:
        print("** 裕量偏小：建议把设计目标再收紧，或提升末端测量精度（切 QVGA/ROI）")
    print()
    print("提示：以上为几何估算。务必用 --measure 的实测像宽重算 fx，"
          "并以卷尺实测距离校验 z_translation。")
    return 0


def fit_fx(samples: list[tuple[float, float, float]], tag_side: float) -> dict:
    """samples: [(dist_mm, w_px, h_px)]。

    模型  w_px = fx · side / d   =>   fx = d · w_px / side
    每个相机只有一个真实 fx，多距离测量是在估计同一个数，所以取加权平均
    （权重 d²，因为 w 的噪声在换算成 fx 时被放大 d/side 倍，广基线样本更可信）。
    """
    sd2 = sum(d * d for d, _, _ in samples)
    if sd2 <= 0:
        raise ValueError("测量数据无效（距离必须为正）")
    fx = sum(d * d * (d * w / tag_side) for d, w, _ in samples) / sd2
    fy = sum(d * d * (d * h / tag_side) for d, _, h in samples) / sd2
    return {"fx": fx, "fy": fy, "n": len(samples)}


def report_fit(samples, fit, p):
    w, h = p["framesize"]
    print("=" * 74)
    print(f"标定结果（{fit['n']} 组数据，标签边长按 {p['tag_side_mm']:g}mm）")
    print("=" * 74)
    print(f"fx = {fit['fx']:.2f}px    fy = {fit['fy']:.2f}px    "
          f"cx = {w/2:g}    cy = {h/2:g}")
    print()
    print("校验：用标定出的 fx 反算每组数据的距离，看残差")
    print("实测距离    实测像宽   反算距离    残差")
    worst = 0.0
    for d, wp, _ in samples:
        d_est = fit["fx"] * p["tag_side_mm"] / wp
        err = d_est - d
        worst = max(worst, abs(err))
        print(f"{d:8.0f}mm {wp:9.1f}px {d_est:9.0f}mm {err:+8.1f}mm")
    print(f"最大残差 {worst:.1f}mm")
    if worst > 0.05 * max(d for d, _, _ in samples):
        print("** 残差偏大：检查标签打印尺寸（用卡尺量实际边长）、镜头畸变、"
              "以及是否量错了'垂直距离'")
    print()
    print("拷进 CanMV 代码：")
    print(f"    FX, FY, CX, CY = {fit['fx']:.1f}, {fit['fy']:.1f}, {w/2:g}, {h/2:g}")
    print(f"    # 注意：cx/cy 是整幅图中心，即使传了 roi 也不要改成 roi 中心")


def main() -> int:
    ap = argparse.ArgumentParser(description="K210 视觉停车标定工具")
    ap.add_argument("--check-only", action="store_true", help="只做参数与光学预算自检")
    ap.add_argument("--data", type=Path, help="实测 CSV：dist_mm,tag_w_px,tag_h_px")
    ap.add_argument("--measure", action="append", default=[],
                    help="追加一条测量：D,w,h（可重复）")
    ap.add_argument("--out", type=Path, help="把结果写入 JSON")
    ap.add_argument("--tag-side", type=float, default=None,
                    help="标签实际边长(mm)，默认取 DEFAULTS")
    args = ap.parse_args()

    p = dict(DEFAULTS)
    if args.tag_side:
        p["tag_side_mm"] = args.tag_side

    samples: list[tuple[float, float, float]] = []
    if args.data:
        with args.data.open(newline="", encoding="utf-8-sig") as f:
            for row in csv.DictReader(f):
                try:
                    samples.append((float(row["dist_mm"]),
                                    float(row["tag_w_px"]),
                                    float(row["tag_h_px"])))
                except (KeyError, TypeError, ValueError):
                    continue
    for m in args.measure:
        parts = [x for x in m.replace(";", ",").split(",") if x.strip()]
        if len(parts) != 3:
            print(f"跳过无法解析的测量值：{m}", file=sys.stderr)
            continue
        samples.append(tuple(float(x) for x in parts))  # type: ignore[arg-type]

    if args.check_only or not samples:
        if not args.check_only:
            print("未提供实测数据，退化为 --check-only 模式。\n", file=sys.stderr)
        check_only(p)

    result = {"params": p}
    if samples:
        fit = fit_fx(samples, p["tag_side_mm"])
        report_fit(samples, fit, p)
        result["fit"] = fit
        result["samples"] = samples

    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open("w", encoding="utf-8") as f:
            json.dump(result, f, ensure_ascii=False, indent=2)
        print(f"\n已写入 {args.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
