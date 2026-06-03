#!/usr/bin/env python3
"""
绘制VBAKF-NG-DCS论文原理图和流程图
所有图片保存至 paper_figures/ 目录
"""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.patches import FancyBboxPatch, FancyArrowPatch, ArrowStyle
import numpy as np
import os

# === 全局设置 ===
plt.rcParams.update({
    'font.family': 'sans-serif',
    'font.sans-serif': ['Microsoft YaHei', 'SimHei', 'DejaVu Sans'],
    'axes.unicode_minus': False,
    'font.size': 11,
    'figure.dpi': 300,
    'savefig.dpi': 300,
    'savefig.bbox': 'tight',
    'savefig.pad_inches': 0.1,
})

out_dir = r'C:\知识库\捷联惯导与组合导航\UAV_SINS_GPS\paper_figures'
os.makedirs(out_dir, exist_ok=True)


# ================================================================
# 图1: 两层鲁棒架构原理图
# ================================================================
def draw_architecture():
    fig, ax = plt.subplots(figsize=(14, 8))
    ax.set_xlim(0, 14)
    ax.set_ylim(0, 8)
    ax.axis('off')
    
    # 颜色方案
    c_blue = '#2E86C1'
    c_green = '#27AE60'
    c_orange = '#E67E22'
    c_red = '#E74C3C'
    c_purple = '#8E44AD'
    c_gray = '#BDC3C7'
    c_lightblue = '#D6EAF8'
    c_lightgreen = '#D5F5E3'
    c_lightorange = '#FDEBD0'
    c_lightpurple = '#F4ECF7'
    
    # 标题
    ax.text(7, 7.6, 'VBAKF-NG-DCS 两层鲁棒自适应架构', fontsize=16, fontweight='bold',
            ha='center', va='center', color='#2C3E50')
    
    # === 外框: 整体滤波器 ===
    outer = FancyBboxPatch((0.3, 0.3), 13.4, 6.9, boxstyle="round,pad=0.15",
                           facecolor='#FAFAFA', edgecolor='#7F8C8D', linewidth=2)
    ax.add_patch(outer)
    
    # === 左侧: 输入 ===
    # SINS 输入
    sins_box = FancyBboxPatch((0.6, 5.4), 2.2, 1.2, boxstyle="round,pad=0.1",
                               facecolor=c_lightblue, edgecolor=c_blue, linewidth=1.5)
    ax.add_patch(sins_box)
    ax.text(1.7, 6.25, 'SINS', fontsize=12, fontweight='bold', ha='center', color=c_blue)
    ax.text(1.7, 5.8, '惯性力学编排', fontsize=9, ha='center', color='#555')
    
    # GNSS 输入
    gnss_box = FancyBboxPatch((0.6, 3.5), 2.2, 1.2, boxstyle="round,pad=0.1",
                               facecolor=c_lightorange, edgecolor=c_orange, linewidth=1.5)
    ax.add_patch(gnss_box)
    ax.text(1.7, 4.35, 'GNSS', fontsize=12, fontweight='bold', ha='center', color=c_orange)
    ax.text(1.7, 3.9, '位置量测 $z_k$', fontsize=9, ha='center', color='#555')
    
    # 箭头: SINS -> 预测
    ax.annotate('', xy=(3.4, 6.0), xytext=(2.8, 6.0),
                arrowprops=dict(arrowstyle='->', color=c_blue, lw=1.5))
    # 箭头: GNSS -> Phase 2
    ax.annotate('', xy=(5.2, 4.1), xytext=(2.8, 4.1),
                arrowprops=dict(arrowstyle='->', color=c_orange, lw=1.5))
    
    # === 预测步 ===
    pred_box = FancyBboxPatch((3.4, 5.3), 2.4, 1.4, boxstyle="round,pad=0.1",
                               facecolor='#EBF5FB', edgecolor=c_blue, linewidth=1.5)
    ax.add_patch(pred_box)
    ax.text(4.6, 6.35, '预测步', fontsize=11, fontweight='bold', ha='center', color=c_blue)
    ax.text(4.6, 5.9, r'$\hat{x}_{k|k-1} = F \hat{x}_{k-1}$', fontsize=9, ha='center')
    ax.text(4.6, 5.55, r'$P_{k|k-1} = F P F^T + Q$', fontsize=9, ha='center')

    # === 第一层: VB-NG + NIS-Q (大框) ===
    layer1 = FancyBboxPatch((3.4, 1.0), 4.8, 3.8, boxstyle="round,pad=0.1",
                             facecolor=c_lightgreen, edgecolor=c_green, linewidth=2, alpha=0.5)
    ax.add_patch(layer1)
    ax.text(5.8, 4.55, '第一层: VB-NG 时域自适应', fontsize=11, fontweight='bold',
            ha='center', color=c_green)
    
    # NIS-Q 模块
    nisq_box = FancyBboxPatch((3.7, 3.1), 2.0, 1.1, boxstyle="round,pad=0.08",
                               facecolor='white', edgecolor=c_green, linewidth=1.2)
    ax.add_patch(nisq_box)
    ax.text(4.7, 3.95, 'NIS-Q 自适应', fontsize=9, fontweight='bold', ha='center', color=c_green)
    ax.text(4.7, 3.55, '通道级 Q 缩放', fontsize=8, ha='center', color='#555')
    ax.text(4.7, 3.25, '非对称学习率', fontsize=8, ha='center', color='#555')
    
    # VB-NG 模块
    vbng_box = FancyBboxPatch((6.0, 3.1), 2.0, 1.1, boxstyle="round,pad=0.08",
                               facecolor='white', edgecolor=c_green, linewidth=1.2)
    ax.add_patch(vbng_box)
    ax.text(7.0, 3.95, 'VB-NG R 估计', fontsize=9, fontweight='bold', ha='center', color=c_green)
    ax.text(7.0, 3.55, 'Gamma 参数更新', fontsize=8, ha='center', color='#555')
    ax.text(7.0, 3.25, '非对称遗忘因子', fontsize=8, ha='center', color='#555')
    
    # 遗忘因子说明
    forget_box = FancyBboxPatch((3.7, 1.2), 4.3, 1.5, boxstyle="round,pad=0.08",
                                 facecolor='white', edgecolor='#7DCEA0', linewidth=1)
    ax.add_patch(forget_box)
    ax.text(5.85, 2.4, '非对称遗忘因子策略', fontsize=9, fontweight='bold', ha='center', color=c_green)
    ax.text(5.85, 2.0, r'异常模式 $\rho_{anom}=0.94$: 快速追踪噪声突增', fontsize=8, ha='center', color='#555')
    ax.text(5.85, 1.65, r'恢复模式 $\rho_{recov}=0.85$: 加速回归标称值', fontsize=8, ha='center', color='#555')
    ax.text(5.85, 1.35, 'NIS 在线切换两种模式', fontsize=8, ha='center', color='#555')
    
    # === 第二层: DCS (框) ===
    layer2 = FancyBboxPatch((8.6, 1.0), 3.2, 3.8, boxstyle="round,pad=0.1",
                             facecolor=c_lightorange, edgecolor=c_red, linewidth=2, alpha=0.5)
    ax.add_patch(layer2)
    ax.text(10.2, 4.55, '第二层: DCS 瞬时鲁棒', fontsize=11, fontweight='bold',
            ha='center', color=c_red)
    
    # DCS核心
    dcs_box = FancyBboxPatch((8.9, 3.0), 2.6, 1.3, boxstyle="round,pad=0.08",
                              facecolor='white', edgecolor=c_red, linewidth=1.2)
    ax.add_patch(dcs_box)
    ax.text(10.2, 4.0, 'DCS 鲁棒核', fontsize=10, fontweight='bold', ha='center', color=c_red)
    ax.text(10.2, 3.6, r'$\psi_D(\xi^2)$: 逐通道加权', fontsize=9, ha='center')
    ax.text(10.2, 3.2, r'$\theta=2.35$, 再降特性', fontsize=9, ha='center', color='#555')
    
    # DCS特性
    dcs_prop = FancyBboxPatch((8.9, 1.2), 2.6, 1.5, boxstyle="round,pad=0.08",
                               facecolor='white', edgecolor='#F0B27A', linewidth=1)
    ax.add_patch(dcs_prop)
    ax.text(10.2, 2.4, 'DCS 核心特性', fontsize=9, fontweight='bold', ha='center', color=c_red)
    ax.text(10.2, 2.05, r'正常: $\psi=1$ → $L_2$ 最优', fontsize=8, ha='center')
    ax.text(10.2, 1.7, r'异常: $\psi \to 0$ → 忽略野值', fontsize=8, ha='center')
    ax.text(10.2, 1.35, r'$R_{dcs} = \hat{R}/\psi$ 膨胀', fontsize=8, ha='center')
    
    # === 解耦更新 & 输出 ===
    decouple_box = FancyBboxPatch((12.1, 2.5), 1.5, 2.5, boxstyle="round,pad=0.1",
                                   facecolor=c_lightpurple, edgecolor=c_purple, linewidth=2)
    ax.add_patch(decouple_box)
    ax.text(12.85, 4.65, '解耦更新', fontsize=10, fontweight='bold', ha='center', color=c_purple)
    ax.text(12.85, 4.15, 'DCS→', fontsize=8, ha='center', color=c_red)
    ax.text(12.85, 3.85, '保护状态', fontsize=8, ha='center', color=c_red)
    ax.text(12.85, 3.4, '─────', fontsize=8, ha='center', color=c_gray)
    ax.text(12.85, 3.05, 'VB→', fontsize=8, ha='center', color=c_green)
    ax.text(12.85, 2.75, '学习参数', fontsize=8, ha='center', color=c_green)
    
    # 输出
    out_box = FancyBboxPatch((12.1, 5.3), 1.5, 1.4, boxstyle="round,pad=0.1",
                              facecolor='#FDEDEC', edgecolor='#C0392B', linewidth=1.5)
    ax.add_patch(out_box)
    ax.text(12.85, 6.3, '输出', fontsize=11, fontweight='bold', ha='center', color='#C0392B')
    ax.text(12.85, 5.85, r'$\hat{x}_{k|k}$', fontsize=10, ha='center')
    ax.text(12.85, 5.5, r'$P_{k|k}$, $\hat{R}_k$', fontsize=9, ha='center')
    
    # === 箭头连接 ===
    # 预测 -> Phase 1
    ax.annotate('', xy=(4.6, 5.3), xytext=(4.6, 4.8),
                arrowprops=dict(arrowstyle='->', color=c_blue, lw=1.5))
    # Phase 1 -> Phase 2
    ax.annotate('', xy=(8.6, 3.7), xytext=(8.0, 3.7),
                arrowprops=dict(arrowstyle='->', color=c_green, lw=2))
    ax.text(8.3, 3.85, r'$\hat{R}$', fontsize=9, ha='center', color=c_green)
    # Phase 2 -> 解耦
    ax.annotate('', xy=(12.1, 3.7), xytext=(11.8, 3.7),
                arrowprops=dict(arrowstyle='->', color=c_red, lw=2))
    # 解耦 -> 输出
    ax.annotate('', xy=(12.85, 5.3), xytext=(12.85, 5.0),
                arrowprops=dict(arrowstyle='->', color=c_purple, lw=2))
    # 预测 -> 输出 (经过解耦)
    ax.annotate('', xy=(12.1, 6.0), xytext=(5.8, 6.0),
                arrowprops=dict(arrowstyle='->', color=c_blue, lw=1.2, linestyle='--'))
    ax.text(9.0, 6.2, r'$\hat{x}_{k|k-1}$, $P_{k|k-1}$', fontsize=9, ha='center', color=c_blue)
    
    # NIS-Q ↔ VB-NG
    ax.annotate('', xy=(6.0, 3.6), xytext=(5.7, 3.6),
                arrowprops=dict(arrowstyle='<->', color=c_green, lw=1.2))
    
    # 底部时间尺度标注
    ax.text(5.85, 0.6, '时域学习 (多步)', fontsize=9, ha='center', color=c_green,
            style='italic', fontweight='bold')
    ax.text(10.2, 0.6, '瞬时评估 (单步)', fontsize=9, ha='center', color=c_red,
            style='italic', fontweight='bold')
    
    plt.savefig(os.path.join(out_dir, 'fig_architecture.png'), dpi=300)
    plt.close()
    print("图1: 两层鲁棒架构原理图 -> fig_architecture.png")


# ================================================================
# 图2: 解耦更新策略信息流图
# ================================================================
def draw_decoupled_strategy():
    fig, ax = plt.subplots(figsize=(13, 7))
    ax.set_xlim(0, 13)
    ax.set_ylim(0, 7)
    ax.axis('off')
    
    c_blue = '#2E86C1'
    c_green = '#27AE60'
    c_red = '#E74C3C'
    c_purple = '#8E44AD'
    c_orange = '#E67E22'
    
    ax.text(6.5, 6.7, 'VBAKF-NG-DCS 解耦更新策略 — 单次VB迭代内部信息流',
            fontsize=14, fontweight='bold', ha='center', color='#2C3E50')
    
    # 四个步骤的纵坐标
    y_positions = [5.5, 4.2, 2.8, 1.3]
    step_colors = [c_green, c_orange, c_red, c_green]
    step_labels = [
        ('步骤1: VB → R估计', r'$\hat{R}^{(j)} = \mathrm{diag}(\hat{b}_i^{(j-1)} / \hat{a}_i^{(j-1)})$', '由Gamma参数得到当前R估计值'),
        ('步骤2: DCS → 加权', r'$\psi_i = \psi_D(\nu_i^2 / S_{ii})$,  $R_{dcs,ii} = \hat{r}_i / \psi_i$', '逐通道计算归一化残差和DCS权重'),
        ('步骤3: DCS-Kalman更新 [受DCS保护]', r'$K = P H^T (H P H^T + R_{dcs})^{-1}$,  $\hat{x} = \hat{x}_{pred} + K \nu$', '使用膨胀后的 $R_{dcs}$ 计算Kalman增益'),
        ('步骤4: VB参数学习 [不受DCS影响]', r'$e_i = z_i - h_i^T \hat{x}^{(j)}$,  $\hat{b}_i = \tilde{b}_i + \frac{1}{2}(e_i^2 + [HPH^T]_{ii})$', '使用自然残差更新Gamma参数'),
    ]
    
    for idx, (y, color, (title, formula, desc)) in enumerate(zip(y_positions, step_colors, step_labels)):
        # 主框
        box = FancyBboxPatch((1.0, y-0.45), 8.5, 0.9, boxstyle="round,pad=0.08",
                              facecolor='white', edgecolor=color, linewidth=2)
        ax.add_patch(box)
        # 步骤编号圆圈
        circle = plt.Circle((0.5, y), 0.3, color=color, zorder=5)
        ax.add_patch(circle)
        ax.text(0.5, y, str(idx+1), fontsize=14, fontweight='bold', ha='center', va='center', 
                color='white', zorder=6)
        # 标题
        ax.text(1.3, y+0.25, title, fontsize=10, fontweight='bold', va='center', color=color)
        # 公式
        ax.text(1.3, y-0.05, formula, fontsize=9, va='center', color='#333')
        # 描述
        ax.text(1.3, y-0.3, desc, fontsize=8, va='center', color='#777', style='italic')
        
        # 步骤间箭头
        if idx < 3:
            next_y = y_positions[idx+1]
            ax.annotate('', xy=(5.25, next_y+0.45), xytext=(5.25, y-0.45),
                        arrowprops=dict(arrowstyle='->', color='#95A5A6', lw=2))
    
    # 右侧: 信息防火墙标注
    # 步骤3和4之间的防火墙
    firewall_y = (y_positions[2] + y_positions[3]) / 2
    ax.plot([9.8, 9.8], [y_positions[3]-0.5, y_positions[2]+0.5], color=c_purple, 
            linewidth=3, linestyle='-', zorder=4)
    ax.text(10.0, firewall_y+0.4, '信息', fontsize=10, fontweight='bold', color=c_purple, ha='left')
    ax.text(10.0, firewall_y, '防火墙', fontsize=10, fontweight='bold', color=c_purple, ha='left')
    
    # DCS保护标记 (步骤3)
    shield_box = FancyBboxPatch((10.0, y_positions[2]-0.35), 2.5, 0.7, boxstyle="round,pad=0.06",
                                 facecolor='#FDEDEC', edgecolor=c_red, linewidth=1.5)
    ax.add_patch(shield_box)
    ax.text(11.25, y_positions[2]+0.1, 'DCS 保护状态', fontsize=9, fontweight='bold', ha='center', color=c_red)
    ax.text(11.25, y_positions[2]-0.15, r'$R_{dcs}$ 膨胀 → K 降低', fontsize=8, ha='center', color='#555')
    
    # VB学习标记 (步骤4)
    learn_box = FancyBboxPatch((10.0, y_positions[3]-0.35), 2.5, 0.7, boxstyle="round,pad=0.06",
                                facecolor='#D5F5E3', edgecolor=c_green, linewidth=1.5)
    ax.add_patch(learn_box)
    ax.text(11.25, y_positions[3]+0.1, 'VB 学习参数', fontsize=9, fontweight='bold', ha='center', color=c_green)
    ax.text(11.25, y_positions[3]-0.15, '自然残差 → 正确感知噪声', fontsize=8, ha='center', color='#555')
    
    # 关键要点
    ax.text(6.5, 0.4, '关键: DCS 仅修改 Kalman 增益中的 $R$ (步骤3), VB 参数更新使用未经 DCS 修改的自然残差 (步骤4)',
            fontsize=9, ha='center', color=c_purple, fontweight='bold',
            bbox=dict(boxstyle='round,pad=0.3', facecolor='#F4ECF7', edgecolor=c_purple, alpha=0.8))
    
    plt.savefig(os.path.join(out_dir, 'fig_decoupled_strategy.png'), dpi=300)
    plt.close()
    print("图2: 解耦更新策略信息流图 -> fig_decoupled_strategy.png")


# ================================================================
# 图3: DCS权重函数曲线图 (含与Huber的对比)
# ================================================================
def draw_dcs_weight():
    fig, axes = plt.subplots(1, 2, figsize=(13, 5))
    
    theta = 2.35
    xi2 = np.linspace(0, 15, 1000)
    
    # DCS weight function
    psi = np.where(xi2 < theta, 1.0, 4*theta**2 / (theta + xi2)**2)
    psi_clipped = np.maximum(psi, 0.01)
    
    ax1 = axes[0]
    ax1.plot(xi2, psi, color='#E74C3C', linewidth=2.5, label=r'$\psi_D(\xi^2)$')
    ax1.axhline(y=0.01, color='#95A5A6', linestyle='--', linewidth=1, label=r'$\psi_{\min}=0.01$')
    ax1.axvline(x=theta, color='#3498DB', linestyle=':', linewidth=1.5, label=r'$\theta=2.35$')
    ax1.fill_between(xi2, psi, where=(xi2 < theta), alpha=0.15, color='#27AE60')
    ax1.fill_between(xi2, psi, where=(xi2 >= theta), alpha=0.15, color='#E74C3C')
    ax1.text(theta/2, 0.85, r'$L_2$ 最优区', fontsize=11, ha='center', color='#27AE60', fontweight='bold')
    ax1.text(8, 0.35, '鲁棒降权区', fontsize=11, ha='center', color='#E74C3C', fontweight='bold')
    ax1.set_xlabel(r'归一化残差平方 $\xi^2$', fontsize=12)
    ax1.set_ylabel(r'DCS 权重 $\psi_D$', fontsize=12)
    ax1.set_title('(a) DCS 权重函数', fontsize=13, fontweight='bold')
    ax1.legend(fontsize=10, loc='center right')
    ax1.set_ylim(-0.05, 1.15)
    ax1.grid(True, alpha=0.3)
    ax1.spines['top'].set_visible(False)
    ax1.spines['right'].set_visible(False)
    
    # Influence function comparison
    ax2 = axes[1]
    xi = np.linspace(0, 6, 1000)
    
    # L2: influence = xi
    inf_l2 = xi
    # Huber (c=1.5): influence = min(xi, c)
    c_huber = 1.5
    inf_huber = np.minimum(xi, c_huber)
    # DCS: influence = xi * psi(xi^2)
    psi_inf = np.where(xi**2 < theta, 1.0, 4*theta**2 / (theta + xi**2)**2)
    inf_dcs = xi * psi_inf
    
    ax2.plot(xi, inf_l2, color='#3498DB', linewidth=2, linestyle='--', label=r'$L_2$ (标准)')
    ax2.plot(xi, inf_huber, color='#F39C12', linewidth=2.5, label=f'Huber ($c={c_huber}$)')
    ax2.plot(xi, inf_dcs, color='#E74C3C', linewidth=2.5, label=r'DCS ($\theta=2.35$)')
    
    ax2.annotate('DCS: 再降特性\n影响函数→0', xy=(4.5, inf_dcs[int(4.5/6*1000)]),
                xytext=(4.5, 2.5),
                arrowprops=dict(arrowstyle='->', color='#E74C3C', lw=1.5),
                fontsize=9, color='#E74C3C', ha='center', fontweight='bold')
    ax2.annotate('Huber: 有界但恒定\n影响不消失', xy=(5, c_huber),
                xytext=(3.5, 3.8),
                arrowprops=dict(arrowstyle='->', color='#F39C12', lw=1.5),
                fontsize=9, color='#F39C12', ha='center', fontweight='bold')
    
    ax2.set_xlabel(r'归一化残差 $|\xi|$', fontsize=12)
    ax2.set_ylabel('影响函数', fontsize=12)
    ax2.set_title('(b) 影响函数对比', fontsize=13, fontweight='bold')
    ax2.legend(fontsize=10, loc='upper left')
    ax2.set_ylim(-0.2, 6.5)
    ax2.grid(True, alpha=0.3)
    ax2.spines['top'].set_visible(False)
    ax2.spines['right'].set_visible(False)
    
    plt.tight_layout()
    plt.savefig(os.path.join(out_dir, 'fig_dcs_weight_function.png'), dpi=300)
    plt.close()
    print("图3: DCS权重函数曲线图 -> fig_dcs_weight_function.png")


# ================================================================
# 图4: GNSS异常场景时间轴图
# ================================================================
def draw_scenario_timeline():
    fig, ax = plt.subplots(figsize=(14, 5))
    
    # 异常场景数据
    scenarios = [
        (130, 180, '多径-1\n15×噪声', '#E74C3C', '城市多径'),
        (250, 310, 'GNSS中断\n无信号', '#2C3E50', '隧道/遮蔽'),
        (315, 340, '脉冲野值\n100×尖峰', '#8E44AD', '信号跟踪失锁'),
        (380, 460, '渐变退化\n1×→8×→1×', '#E67E22', '半遮蔽区域'),
        (490, 520, '多径-2\n12×噪声', '#3498DB', '建筑反射'),
    ]
    
    total_time = 538
    
    # 时间轴主线
    ax.plot([0, total_time], [2.5, 2.5], color='#2C3E50', linewidth=2.5, zorder=3)
    
    # 正常工作区间 (浅绿色背景)
    normal_intervals = [(0, 130), (180, 250), (340, 380), (460, 490), (520, 538)]
    for start, end in normal_intervals:
        ax.axvspan(start, end, ymin=0.15, ymax=0.85, alpha=0.08, color='#27AE60')
    
    # 绘制异常场景
    bar_height = 1.2
    y_offsets = [3.8, 3.8, 3.8, 3.8, 3.8]  # 上方
    
    for idx, (start, end, label, color, phys) in enumerate(scenarios):
        # 异常区间着色
        ax.axvspan(start, end, ymin=0.15, ymax=0.85, alpha=0.15, color=color)
        
        # 上方标注框
        mid = (start + end) / 2
        y_top = 4.0 + (idx % 2) * 0.9
        
        box = FancyBboxPatch((start, y_top - 0.35), end-start, 0.7,
                              boxstyle="round,pad=0.05", facecolor=color, edgecolor=color,
                              linewidth=1.5, alpha=0.85)
        ax.add_patch(box)
        ax.text(mid, y_top, label, fontsize=7.5, ha='center', va='center',
                color='white', fontweight='bold')
        
        # 连接线
        ax.plot([mid, mid], [2.5, y_top-0.35], color=color, linewidth=1, linestyle='--', alpha=0.6)
        
        # 下方物理背景说明
        y_bottom = 1.5 - (idx % 2) * 0.6
        ax.text(mid, y_bottom, phys, fontsize=8, ha='center', va='center',
                color=color, style='italic',
                bbox=dict(boxstyle='round,pad=0.2', facecolor='white', edgecolor=color, alpha=0.7))
        ax.plot([mid, mid], [2.5, y_bottom+0.25], color=color, linewidth=0.8, linestyle=':', alpha=0.4)
    
    # 时间刻度
    time_ticks = [0, 60, 130, 180, 250, 310, 340, 380, 460, 490, 520, 538]
    for t in time_ticks:
        ax.plot([t, t], [2.3, 2.7], color='#2C3E50', linewidth=1.5)
        ax.text(t, 2.1, f'{t}s', fontsize=7.5, ha='center', va='top', color='#555')
    
    # 特殊标注
    ax.annotate('初始\n收敛期', xy=(30, 2.5), xytext=(30, 3.5),
                fontsize=8, ha='center', color='#27AE60',
                arrowprops=dict(arrowstyle='->', color='#27AE60', lw=1))
    
    # 脉冲注入点标记
    for t_pulse in [315, 320, 325, 330, 335, 340]:
        ax.plot(t_pulse, 2.5, 'v', color='#8E44AD', markersize=6, zorder=5)
    
    ax.set_xlim(-10, 550)
    ax.set_ylim(0.3, 5.5)
    ax.set_xlabel('飞行时间 (s)', fontsize=12)
    ax.set_title('UAV飞行过程中GNSS异常场景时空分布 (总飞行时间538s)', fontsize=14, fontweight='bold')
    ax.spines['top'].set_visible(False)
    ax.spines['right'].set_visible(False)
    ax.spines['left'].set_visible(False)
    ax.set_yticks([])
    
    plt.tight_layout()
    plt.savefig(os.path.join(out_dir, 'fig_scenario_timeline.png'), dpi=300)
    plt.close()
    print("图4: GNSS异常场景时间轴图 -> fig_scenario_timeline.png")


# ================================================================
# 图5: 完整算法流程图
# ================================================================
def draw_algorithm_flowchart():
    fig, ax = plt.subplots(figsize=(11, 15))
    ax.set_xlim(0, 11)
    ax.set_ylim(0, 15)
    ax.axis('off')
    
    c_blue = '#2E86C1'
    c_green = '#27AE60'
    c_red = '#E74C3C'
    c_purple = '#8E44AD'
    c_orange = '#E67E22'
    c_gray = '#7F8C8D'
    
    def draw_box(x, y, w, h, text, color, fontsize=9, bold=False, subtext=None):
        box = FancyBboxPatch((x-w/2, y-h/2), w, h, boxstyle="round,pad=0.08",
                              facecolor='white', edgecolor=color, linewidth=1.8)
        ax.add_patch(box)
        weight = 'bold' if bold else 'normal'
        ax.text(x, y + (0.12 if subtext else 0), text, fontsize=fontsize, 
                ha='center', va='center', fontweight=weight, color=color)
        if subtext:
            ax.text(x, y - 0.18, subtext, fontsize=8, ha='center', va='center', color='#555')
    
    def draw_diamond(x, y, w, h, text, color, fontsize=8):
        diamond = plt.Polygon([(x, y+h/2), (x+w/2, y), (x, y-h/2), (x-w/2, y)],
                              facecolor='#FFF9C4', edgecolor=color, linewidth=1.8, zorder=3)
        ax.add_patch(diamond)
        ax.text(x, y, text, fontsize=fontsize, ha='center', va='center', color=color, fontweight='bold')
    
    def arrow(x1, y1, x2, y2, color='#555', text=None, text_side='right'):
        ax.annotate('', xy=(x2, y2), xytext=(x1, y1),
                    arrowprops=dict(arrowstyle='->', color=color, lw=1.5))
        if text:
            mx, my = (x1+x2)/2, (y1+y2)/2
            offset = 0.25 if text_side == 'right' else -0.25
            ax.text(mx+offset, my, text, fontsize=7.5, ha='left' if text_side=='right' else 'right',
                    va='center', color=color)
    
    # 标题
    ax.text(5.5, 14.7, 'VBAKF-NG-DCS 完整算法流程', fontsize=15, fontweight='bold',
            ha='center', color='#2C3E50')
    
    # ====== 开始 ======
    y = 14.0
    start = plt.Polygon([(5.5, y+0.25), (6.8, y), (5.5, y-0.25), (4.2, y)],
                         facecolor='#D5F5E3', edgecolor=c_green, linewidth=2)
    ax.add_patch(start)
    ax.text(5.5, y, '接收量测 $z_k$', fontsize=10, ha='center', va='center', 
            fontweight='bold', color=c_green)
    
    # ====== Phase 1 ======
    y = 13.2
    phase1_bg = FancyBboxPatch((1.0, 10.4), 9.0, 3.05, boxstyle="round,pad=0.1",
                                facecolor='#EBF5FB', edgecolor=c_blue, linewidth=2, alpha=0.3)
    ax.add_patch(phase1_bg)
    ax.text(5.5, 13.25, 'Phase 1: NIS 驱动的 Q 自适应', fontsize=12, fontweight='bold',
            ha='center', color=c_blue)
    
    arrow(5.5, 13.75, 5.5, 13.45, c_blue)
    
    y = 12.6
    draw_box(5.5, y, 5, 0.5, '计算预测新息及NIS', c_blue, bold=True,
             subtext=r'$\nu_0 = z_k - H\hat{x}_{k|k-1}$,  NIS $= \nu_0^T S^{-1} \nu_0$')
    
    arrow(5.5, y-0.25, 5.5, y-0.6, c_blue)
    
    y = 11.7
    draw_box(5.5, y, 4.5, 0.45, '更新NIS滑动窗口，计算 $\\overline{NIS}_k$', c_blue, fontsize=9)
    
    arrow(5.5, y-0.22, 5.5, y-0.58, c_blue)
    
    y = 10.85
    draw_diamond(5.5, y, 3.5, 0.55, r'$\overline{NIS}_k > \chi^2_{m,\alpha}$ ?', c_blue, fontsize=9)
    
    # Yes branch
    arrow(3.75, y, 2.5, y, c_green, '是', 'left')
    draw_box(2.5, y, 2.2, 0.45, 'Q缩放上升', c_green, fontsize=8, subtext=r'$\alpha_k$ 向目标增大')
    
    # No branch
    arrow(7.25, y, 8.5, y, c_red, '否')
    draw_box(8.5, y, 2.2, 0.45, 'Q缩放衰减', c_red, fontsize=8, subtext=r'$\alpha_k$ 向1.0回归')
    
    # Merge
    ax.plot([2.5, 2.5], [y-0.22, y-0.65], color=c_gray, linewidth=1.2)
    ax.plot([8.5, 8.5], [y-0.22, y-0.65], color=c_gray, linewidth=1.2)
    ax.plot([2.5, 8.5], [y-0.65, y-0.65], color=c_gray, linewidth=1.2)
    
    y2 = 10.0
    ax.annotate('', xy=(5.5, y2+0.22), xytext=(5.5, y-0.65),
                arrowprops=dict(arrowstyle='->', color=c_blue, lw=1.5))
    draw_box(5.5, y2, 5, 0.45, '增量修正 $P_{k|k-1}$', c_blue, fontsize=9,
             subtext=r'$P \leftarrow P + (\alpha_k - 1) \cdot \mathrm{diag}(Q_{[7:9]})$')
    
    # ====== Phase 2 ======
    phase2_bg = FancyBboxPatch((1.0, 2.5), 9.0, 7.0, boxstyle="round,pad=0.1",
                                facecolor='#FDEBD0', edgecolor=c_orange, linewidth=2, alpha=0.2)
    ax.add_patch(phase2_bg)
    ax.text(5.5, 9.3, 'Phase 2: VB-DCS 联合迭代', fontsize=12, fontweight='bold',
            ha='center', color=c_orange)
    
    arrow(5.5, y2-0.22, 5.5, 9.5, c_orange)
    
    y = 8.8
    draw_diamond(5.5, y, 3.5, 0.5, '选择遗忘模式?', c_orange, fontsize=9)
    arrow(3.75, y, 2.5, y, c_green, '异常', 'left')
    draw_box(2.5, y, 2.0, 0.4, r'$\rho=0.94$', c_green, fontsize=9)
    arrow(7.25, y, 8.5, y, c_red, '恢复')
    draw_box(8.5, y, 2.0, 0.4, r'$\rho=0.85$', c_red, fontsize=9)
    
    # merge and continue
    ax.plot([2.5, 2.5], [y-0.2, y-0.5], color=c_gray, linewidth=1)
    ax.plot([8.5, 8.5], [y-0.2, y-0.5], color=c_gray, linewidth=1)
    ax.plot([2.5, 8.5], [y-0.5, y-0.5], color=c_gray, linewidth=1)
    
    y = 7.8
    ax.annotate('', xy=(5.5, y+0.22), xytext=(5.5, y+0.5),
                arrowprops=dict(arrowstyle='->', color=c_orange, lw=1.5))
    draw_box(5.5, y, 5, 0.45, '计算先验参数 $(\\tilde{a}, \\tilde{b})$, 初始化迭代', c_orange, fontsize=9)
    
    # VB iteration loop
    loop_bg = FancyBboxPatch((1.5, 3.3), 8.0, 4.0, boxstyle="round,pad=0.08",
                              facecolor='white', edgecolor=c_purple, linewidth=1.5, linestyle='--', alpha=0.3)
    ax.add_patch(loop_bg)
    ax.text(5.5, 7.15, 'VB迭代 $j = 1, ..., N_{max}$', fontsize=10, fontweight='bold',
            ha='center', color=c_purple)
    
    arrow(5.5, y-0.22, 5.5, 7.3, c_purple)
    
    y = 6.7
    draw_box(5.5, y, 6, 0.45, 'Step 1: VB → R估计', c_green, bold=True,
             subtext=r'$\hat{R}^{(j)} = \mathrm{diag}(\hat{b}/\hat{a})$')
    
    arrow(5.5, y-0.22, 5.5, y-0.55, c_orange)
    y = 5.9
    draw_box(5.5, y, 6, 0.45, 'Step 2: DCS权重计算', c_orange, bold=True,
             subtext=r'$\xi_i^2 = \nu_i^2/S_{ii}$,  $\psi_i = \psi_D(\xi_i^2)$,  $R_{dcs} = \hat{R}/\psi$')
    
    arrow(5.5, y-0.22, 5.5, y-0.55, c_red)
    y = 5.1
    draw_box(5.5, y, 6, 0.45, 'Step 3: DCS-Kalman更新 [状态保护]', c_red, bold=True,
             subtext=r'$K = PH^T(HPH^T + R_{dcs})^{-1}$,  $\hat{x}^{(j)} = \hat{x}_{pred} + K\nu$')
    
    arrow(5.5, y-0.22, 5.5, y-0.55, c_green)
    y = 4.3
    draw_box(5.5, y, 6, 0.45, 'Step 4: VB Gamma参数更新 [自然残差]', c_green, bold=True,
             subtext=r'$\hat{b}_i = \tilde{b}_i + 0.5(e_i^2 + [HPH^T]_{ii})$')
    
    arrow(5.5, y-0.22, 5.5, y-0.58, c_purple)
    y = 3.5
    draw_diamond(5.5, y, 3.5, 0.5, '收敛? ($j \\geq N_{min}$ 且 $\\Delta < \\epsilon$)', c_purple, fontsize=8)
    
    # No -> loop back
    arrow(7.25, y, 9.2, y, c_gray, '否')
    ax.plot([9.2, 9.2], [y, 6.7], color=c_gray, linewidth=1.2)
    ax.annotate('', xy=(8.5, 6.7), xytext=(9.2, 6.7),
                arrowprops=dict(arrowstyle='->', color=c_gray, lw=1.2))
    
    # Yes -> output
    arrow(5.5, y-0.25, 5.5, y-0.65, c_green, '是', 'right')
    
    y = 2.5
    end = plt.Polygon([(5.5, y+0.25), (7.2, y), (5.5, y-0.25), (3.8, y)],
                       facecolor='#FDEDEC', edgecolor='#C0392B', linewidth=2)
    ax.add_patch(end)
    ax.text(5.5, y, r'输出 $\hat{x}_{k|k}$, $P_{k|k}$, $\hat{R}_k$, $\psi_k$', 
            fontsize=9, ha='center', va='center', fontweight='bold', color='#C0392B')
    
    plt.savefig(os.path.join(out_dir, 'fig_algorithm_flowchart.png'), dpi=300)
    plt.close()
    print("图5: 完整算法流程图 -> fig_algorithm_flowchart.png")


# ================================================================
# 运行所有绘图
# ================================================================
if __name__ == '__main__':
    print("=" * 50)
    print("开始绘制论文原理图与流程图...")
    print("=" * 50)
    draw_architecture()
    draw_decoupled_strategy()
    draw_dcs_weight()
    draw_scenario_timeline()
    draw_algorithm_flowchart()
    print("=" * 50)
    print("所有图片已保存至:", out_dir)
    print("=" * 50)
