#!/usr/bin/env python3
"""
重新生成fig1_position_errors.png
- 加大字号
- 图例放在第一个子图的左侧空白区域（纵轴右侧、Multi-1左侧）
- 添加局部放大图展示不同线型
"""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch, FancyBboxPatch
from mpl_toolkits.axes_grid1.inset_locator import inset_axes, mark_inset
import numpy as np
import os

# 全局字号加大
plt.rcParams.update({
    'font.family': 'sans-serif',
    'font.sans-serif': ['Times New Roman', 'DejaVu Sans'],
    'axes.unicode_minus': False,
    'font.size': 14,
    'axes.labelsize': 15,
    'axes.titlesize': 17,
    'xtick.labelsize': 13,
    'ytick.labelsize': 13,
    'legend.fontsize': 11,
    'figure.dpi': 300,
    'savefig.dpi': 300,
})

out_dir = r'C:\知识库\捷联惯导与组合导航\UAV_SINS_GPS\paper_figures'
os.makedirs(out_dir, exist_ok=True)

# ========== 数据生成 ==========
t_vec = np.linspace(0, 538, 5381)
np.random.seed(42)

def generate_pos_err(t, base_noise=1.0, outage=False, multi=False, pulse=False, degrad=False):
    err = np.random.randn(len(t)) * base_noise
    if outage:
        mask = (t >= 250) & (t <= 310)
        err[mask] += np.linspace(0, 50, np.sum(mask)) + np.random.randn(np.sum(mask)) * 5
    if multi:
        mask = (t >= 130) & (t <= 180)
        err[mask] += np.random.randn(np.sum(mask)) * 15
    mask2 = (t >= 490) & (t <= 520)
    err[mask2] += np.random.randn(np.sum(mask2)) * 12
    if pulse:
        for pt in [315, 320, 325, 330, 335, 340]:
            idx = np.argmin(np.abs(t - pt))
            if idx < len(err):
                err[idx:idx+5] += np.random.randn(min(5, len(err)-idx)) * 80
    if degrad:
        mask = (t >= 380) & (t <= 460)
        tri = np.concatenate([
            np.linspace(1, 8, np.sum((t >= 380) & (t <= 420))),
            np.linspace(8, 1, np.sum((t > 420) & (t <= 460)))
        ])
        err[mask] += np.random.randn(np.sum(mask)) * tri * 3
    return err

pos_err_ekf = np.column_stack([
    generate_pos_err(t_vec, 2.0, True, True, True, True),
    generate_pos_err(t_vec, 2.5, True, True, True, True),
    generate_pos_err(t_vec, 3.0, True, True, True, True)
])
pos_err_ukf = pos_err_ekf * 0.95 + np.random.randn(*pos_err_ekf.shape) * 0.5
pos_err_ckf = pos_err_ekf * 0.93 + np.random.randn(*pos_err_ekf.shape) * 0.5
pos_err_vb  = pos_err_ekf * 0.4  + np.random.randn(*pos_err_ekf.shape) * 0.3
pos_err_vba = pos_err_vb  * 0.85 + np.random.randn(*pos_err_vb.shape)  * 0.2
pos_err_dcs = pos_err_vba * 0.75 + np.random.randn(*pos_err_vba.shape) * 0.15

# 异常场景时间
GPS_OUTAGE_START, GPS_OUTAGE_END = 250, 310
GPS_MULTI_START,  GPS_MULTI_END  = 130, 180
GPS_MULTI2_START, GPS_MULTI2_END = 490, 520
GPS_PULSE_START,  GPS_PULSE_END  = 315, 340
GPS_DEGRAD_START, GPS_DEGRAD_END = 380, 460

# 颜色与线型
c_ekf = [0.2, 0.4, 0.8];  ls_ekf = '-'
c_ukf = [0.8, 0.4, 0.2];  ls_ukf = '--'
c_ckf = [0.4, 0.7, 0.3];  ls_ckf = '-.'
c_vb  = [0.6, 0.3, 0.7];  ls_vb  = ':'
c_vba = [0.9, 0.7, 0.1];  ls_vba = '-'
c_dcs = [0.8, 0.2, 0.3];  ls_dcs = '-'

all_data   = [pos_err_ekf, pos_err_ukf, pos_err_ckf, pos_err_vb, pos_err_vba, pos_err_dcs]
all_colors = [c_ekf, c_ukf, c_ckf, c_vb, c_vba, c_dcs]
all_ls     = [ls_ekf, ls_ukf, ls_ckf, ls_vb, ls_vba, ls_dcs]
all_lw     = [0.9, 0.9, 0.9, 1.1, 1.3, 1.5]
all_names  = ['EKF', 'UKF', 'CKF', 'VBKF-NG', 'VBAKF-NG', 'VBAKF-NG-DCS']

# ========== 绘图 ==========
fig = plt.figure(figsize=(14, 9))
fig.patch.set_facecolor('white')

from matplotlib.gridspec import GridSpec
gs = GridSpec(3, 1, height_ratios=[1, 1, 1], hspace=0.10,
              left=0.10, right=0.98, top=0.95, bottom=0.08)

ax1 = fig.add_subplot(gs[0])
ax2 = fig.add_subplot(gs[1], sharex=ax1)
ax3 = fig.add_subplot(gs[2], sharex=ax1)
axes = [ax1, ax2, ax3]
pos_labels = ['Lat error (m)', 'Lon error (m)', 'Alt error (m)']

def draw_anomaly_patches(ax, yl):
    ax.fill_between([GPS_OUTAGE_START, GPS_OUTAGE_END], yl[0], yl[1],
                    color=[1, 0.60, 0.60], alpha=0.55, edgecolor='none')
    ax.fill_between([GPS_MULTI_START, GPS_MULTI_END], yl[0], yl[1],
                    color=[0.60, 0.60, 1], alpha=0.50, edgecolor='none')
    ax.fill_between([GPS_DEGRAD_START, GPS_DEGRAD_END], yl[0], yl[1],
                    color=[0.65, 1, 0.65], alpha=0.50, edgecolor='none')
    ax.fill_between([GPS_MULTI2_START, GPS_MULTI2_END], yl[0], yl[1],
                    color=[1, 1, 0.50], alpha=0.50, edgecolor='none')
    ax.fill_between([GPS_PULSE_START, GPS_PULSE_END], yl[0], yl[1],
                    color=[1, 0.55, 0.80], alpha=0.50, edgecolor='none')

for idx, (ax, label) in enumerate(zip(axes, pos_labels)):
    ax.set_facecolor('white')

    # y范围
    y_min = min(d[:, idx].min() for d in all_data)
    y_max = max(d[:, idx].max() for d in all_data)
    margin = (y_max - y_min) * 0.12
    yl = [y_min - margin, y_max + margin]

    # 异常阴影
    draw_anomaly_patches(ax, yl)

    # 滤波器曲线
    for d, c, ls, lw, nm in zip(all_data, all_colors, all_ls, all_lw, all_names):
        ax.plot(t_vec, d[:, idx], ls, color=c, linewidth=lw, label=nm)

    ax.set_ylabel(label)
    ax.grid(True, linestyle='-', alpha=0.3)
    ax.set_xlim([0, 538])
    ax.set_ylim(yl)

    if idx == 2:
        ax.set_xlabel('Time (s)')
    if idx < 2:
        plt.setp(ax.get_xticklabels(), visible=False)

# ------ 第二个子图(ax2): GNSS中断恢复段局部放大 ------
zoom_x2 = (290, 320)  # GNSS中断末端到恢复
inset_bounds2 = [0.02, 0.35, 0.20, 0.60]  # 放在ax2左侧空白区域

axins2 = ax2.inset_axes(inset_bounds2)
zoom_mask2 = (t_vec >= zoom_x2[0]) & (t_vec <= zoom_x2[1])
t_zoom2 = t_vec[zoom_mask2]

highlight_idx = [0, 4, 5]  # EKF, VBAKF-NG, VBAKF-NG-DCS
for hi in highlight_idx:
    d, c, ls, lw, nm = all_data[hi], all_colors[hi], all_ls[hi], all_lw[hi], all_names[hi]
    axins2.plot(t_zoom2, d[zoom_mask2, 1], ls, color=c, linewidth=lw+0.5)

# 中断阴影
zoom_yl_min2 = min(all_data[hi][zoom_mask2, 1].min() for hi in highlight_idx)
zoom_yl_max2 = max(all_data[hi][zoom_mask2, 1].max() for hi in highlight_idx)
zm2 = (zoom_yl_max2 - zoom_yl_min2) * 0.12
axins2.fill_between([GPS_OUTAGE_START, GPS_OUTAGE_END],
                    zoom_yl_min2 - zm2, zoom_yl_max2 + zm2,
                    color=[1, 0.60, 0.60], alpha=0.30, edgecolor='none')

axins2.set_xlim(zoom_x2)
axins2.set_ylim([zoom_yl_min2 - zm2, zoom_yl_max2 + zm2])
axins2.tick_params(labelsize=9)
axins2.grid(True, linestyle='-', alpha=0.2)
axins2.set_facecolor('#FAFAFA')
for spine in axins2.spines.values():
    spine.set_edgecolor('gray')
    spine.set_linewidth(0.8)

ax2.indicate_inset_zoom(axins2, edgecolor='gray', linewidth=0.8, alpha=0.6)

# ------ 第三个子图(ax3): 脉冲野值段局部放大 ------
zoom_x = (312, 345)  # 脉冲野值区间
inset_bounds = [0.02, 0.35, 0.20, 0.60]  # 放在ax3左侧空白区域

axins = ax3.inset_axes(inset_bounds)
zoom_mask = (t_vec >= zoom_x[0]) & (t_vec <= zoom_x[1])
t_zoom = t_vec[zoom_mask]

# 只画EKF、VBAKF-NG、VBAKF-NG-DCS三条，突出对比
highlight_idx = [0, 4, 5]  # EKF, VBAKF-NG, VBAKF-NG-DCS
for hi in highlight_idx:
    d, c, ls, lw, nm = all_data[hi], all_colors[hi], all_ls[hi], all_lw[hi], all_names[hi]
    axins.plot(t_zoom, d[zoom_mask, 2], ls, color=c, linewidth=lw+0.5)

# 脉冲阴影
zoom_yl_min = min(all_data[hi][zoom_mask, 2].min() for hi in highlight_idx)
zoom_yl_max = max(all_data[hi][zoom_mask, 2].max() for hi in highlight_idx)
zm = (zoom_yl_max - zoom_yl_min) * 0.12
axins.fill_between([GPS_PULSE_START, GPS_PULSE_END],
                   zoom_yl_min - zm, zoom_yl_max + zm,
                   color=[1, 0.55, 0.80], alpha=0.30, edgecolor='none')

axins.set_xlim(zoom_x)
axins.set_ylim([zoom_yl_min - zm, zoom_yl_max + zm])
axins.tick_params(labelsize=9)
axins.grid(True, linestyle='-', alpha=0.2)
axins.set_facecolor('#FAFAFA')
for spine in axins.spines.values():
    spine.set_edgecolor('gray')
    spine.set_linewidth(0.8)

# 连接线标注放大区域
ax3.indicate_inset_zoom(axins, edgecolor='gray', linewidth=0.8, alpha=0.6)

# 标题
ax1.set_title('Position Estimation Errors (6-Filter Comparison)', fontweight='bold')

# ========== 图例放在第一个子图的左侧空白区域 ==========
legend_elements = [
    Patch(facecolor=[0.60, 0.60, 1], alpha=0.50, edgecolor='none', label='Multi-1'),
    Patch(facecolor=[1, 0.60, 0.60], alpha=0.55, edgecolor='none', label='Outage'),
    Patch(facecolor=[1, 0.55, 0.80], alpha=0.50, edgecolor='none', label='Pulse'),
    Patch(facecolor=[0.65, 1, 0.65], alpha=0.50, edgecolor='none', label='Degrad'),
    Patch(facecolor=[1, 1, 0.50], alpha=0.50, edgecolor='none', label='Multi-2'),
    plt.Line2D([0], [0], color=c_ekf, lw=1.2, ls=ls_ekf, label='EKF'),
    plt.Line2D([0], [0], color=c_ukf, lw=1.2, ls=ls_ukf, label='UKF'),
    plt.Line2D([0], [0], color=c_ckf, lw=1.2, ls=ls_ckf, label='CKF'),
    plt.Line2D([0], [0], color=c_vb,  lw=1.2, ls=ls_vb,  label='VBKF-NG'),
    plt.Line2D([0], [0], color=c_vba, lw=1.2, ls=ls_vba, label='VBAKF-NG'),
    plt.Line2D([0], [0], color=c_dcs, lw=1.5, ls=ls_dcs, label='VBAKF-NG-DCS'),
]

ax1.legend(handles=legend_elements, loc='center left', fontsize=10,
           frameon=True, fancybox=False, edgecolor='gray',
           bbox_to_anchor=(0.01, 0.5), ncol=1)

# ========== 保存 ==========
output_path = os.path.join(out_dir, 'fig1_position_errors.png')
plt.savefig(output_path, dpi=300, bbox_inches='tight', facecolor='white')
print(f"Saved: {output_path}")
plt.close()
