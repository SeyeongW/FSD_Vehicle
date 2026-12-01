#!/usr/bin/env python3
"""
draw_fig_single_pipeline.py — 졸업논문 Fig. 2 (단일 LiDAR 처리 파이프라인)

기존 초안 Fig. 2의 블록 구성을 Fig. 6(draw_fig_multi_pipeline.py)과 같은 스타일로 다시 그린다.
추격 제어는 Super-Twisting SMC, 영상 인식은 YOLO11로 표기.

[사용] python3 draw_fig_single_pipeline.py [출력경로.png]
"""

import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

from draw_fig_multi_pipeline import INK, NAVY, arrow, process, terminal  # noqa: E402


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else 'fig_single_lidar_pipeline.png'
    fig = plt.figure(figsize=(4.4, 6.0))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, 1)
    ax.set_ylim(-0.02, 1.36)
    ax.axis('off')

    # 직렬 단계 (기존 초안 Fig. 2와 동일한 순서)
    w, h, th = 0.56, 0.085, 0.085
    steps = [
        (1.30, 'Livox MID-360\nPoint Cloud', 'terminal'),
        (1.155, 'ROI filter', 'process'),
        (1.035, 'Self-point removal', 'process'),
        (0.915, 'DBSCAN clustering', 'process'),
        (0.795, 'TF transformation', 'process'),
        (0.675, 'Kalman filter', 'process'),
        (0.555, 'Local frame transformation', 'process'),
    ]
    prev_bottom = None
    for y, text, kind in steps:
        hh = th if kind == 'terminal' else h
        if prev_bottom is not None:
            arrow(ax, 0.5, prev_bottom, 0.5, y + hh / 2)
        (terminal if kind == 'terminal' else process)(ax, 0.5, y, w, hh, text)
        prev_bottom = y - hh / 2

    # 분기: 추격 제어 / 카메라 제어
    br_y, bw, bh = 0.355, 0.40, 0.10
    xl, xr = 0.255, 0.745
    split_y = 0.46
    ax.plot([0.5, 0.5], [prev_bottom, split_y], color=INK, lw=1.0)
    ax.plot([xl, xr], [split_y, split_y], color=INK, lw=1.0)
    arrow(ax, xl, split_y, xl, br_y + bh / 2)
    arrow(ax, xr, split_y, xr, br_y + bh / 2)
    process(ax, xl, br_y, bw, bh, 'Super-Twisting SMC\n(pursuit steering)', fs=8.5)
    process(ax, xr, br_y, bw, bh, 'Gimbal camera\ncontrol', fs=8.5)

    # YOLO11: 짐벌 카메라 영상으로 표적 재확인 → 추격 조향·위치 보정에 점선 피드백 (기존 초안과 같은 연결)
    yo_y, yo_w = 0.13, 0.40
    terminal(ax, xr, yo_y, yo_w, th, 'YOLO11')
    arrow(ax, xr, br_y - bh / 2, xr, yo_y + th / 2)
    dash = dict(color=NAVY, lw=1.0, ls=(0, (3, 2)))
    head = dict(arrowstyle='-|>', color=NAVY, lw=1.0, mutation_scale=9, shrinkA=0, shrinkB=0)
    # YOLO11 → SMC (아래에서 위로)
    ax.plot([xr - yo_w / 2, xl], [yo_y, yo_y], **dash)
    ax.annotate('', xy=(xl, br_y - bh / 2), xytext=(xl, yo_y), arrowprops=head | dict(ls=(0, (3, 2))))
    # YOLO11 → Local frame transformation (오른쪽 바깥으로 돌아서)
    xo = 0.985
    ax.plot([xr + yo_w / 2, xo, xo], [yo_y, yo_y, 0.555], **dash)
    ax.annotate('', xy=(0.5 + w / 2, 0.555), xytext=(xo, 0.555), arrowprops=head | dict(ls=(0, (3, 2))))

    fig.savefig(out, dpi=300, facecolor='white', bbox_inches='tight', pad_inches=0.08)
    print(f'저장: {out}')


if __name__ == '__main__':
    main()
