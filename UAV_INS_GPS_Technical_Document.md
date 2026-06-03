# 无人飞行器惯性/卫星组合导航仿真算例

## 技术文档：EKF、UKF、CKF、VBKF-NG、VBAKF-NG滤波方法对比

---

## 1 任务背景

### 1.1 任务概述

本算例设计一架固定翼中型无人机（UAV）执行侦察/巡逻任务，采用捷联惯导系统（SINS）与全球卫星导航系统（GNSS）组合导航方案。仿真目标是在典型MEMS/战术级IMU精度条件下，对比五种非线性滤波方法——扩展卡尔曼滤波（EKF）、无迹卡尔曼滤波（UKF）、容积卡尔曼滤波（CKF）、变分贝叶斯卡尔曼滤波（VBKF-NG）和自适应变分贝叶斯卡尔曼滤波（VBAKF-NG）——的导航精度差异，重点考察GPS量测异常和噪声时变条件下VB滤波的鲁棒性优势。

### 1.2 无人机平台参数

| 参数 | 数值 |
|------|------|
| 飞行器类型 | 固定翼中型无人机 |
| 巡航速度 | 60 m/s (约216 km/h) |
| 巡航高度 | 300~1000 m |
| 总飞行时间 | 约600 s |
| 最大转弯角速率 | 4 deg/s |
| 最大加速度 | 1 m/s² |

### 1.3 任务场景

无人机从西安地区（北纬34.25°，东经108.92°）起飞，执行侦察巡逻任务，飞行剖面包括：

- **阶段1（0\~80s）**：起飞爬升，从300m爬升至约1000m
- **阶段2（80\~180s）**：向北直线巡航，稳定飞行
- **阶段3（180\~360s）**：S形转弯巡逻机动（右转+左转各45s，4°/s）
- **阶段4（360\~480s）**：360°环形盘旋监视（90s完成一圈）
- **阶段5（480\~540s）**：加减速返航巡航
- **阶段6（540\~600s）**：下降进近

---

## 2 坐标系与基本定义

### 2.1 坐标系定义

- **惯性坐标系（i系）**：原点在地心，$OX_i$轴指向春分点，$OZ_i$轴沿地球自转轴指北，$OY_i$轴构成右手系。
- **地心地固坐标系（e系）**：原点在地心，随地球自转，$OX_e$轴指向格林尼治子午面与赤道面交线。
- **导航坐标系（n系）**：选取"东-北-天"（ENU）地理坐标系，原点在载体位置，$OX_n$指东，$OY_n$指北，$OZ_n$指天。
- **载体坐标系（b系）**：原点在IMU测量中心，$OX_b$指右，$OY_b$指前，$OZ_b$指上。

### 2.2 姿态参数化

采用四元数 $\mathbf{q}_{nb} = q_0 + q_1\mathbf{i} + q_2\mathbf{j} + q_3\mathbf{k}$ 表示b系到n系的旋转，方向余弦矩阵为：

$$
\mathbf{C}_b^n = \begin{bmatrix}
q_0^2+q_1^2-q_2^2-q_3^2 & 2(q_1q_2-q_0q_3) & 2(q_1q_3+q_0q_2) \\
2(q_1q_2+q_0q_3) & q_0^2-q_1^2+q_2^2-q_3^2 & 2(q_2q_3-q_0q_1) \\
2(q_1q_3-q_0q_2) & 2(q_2q_3+q_0q_1) & q_0^2-q_1^2-q_2^2+q_3^2
\end{bmatrix}
$$

姿态角（欧拉角）与方向余弦矩阵的关系：

$$
\theta = \arcsin(C_{32}^{bn}), \quad
\gamma = \text{atan2}(-C_{31}^{bn}, C_{33}^{bn}), \quad
\psi = \text{atan2}(-C_{12}^{bn}, C_{22}^{bn})
$$

其中 $\theta$ 为俯仰角，$\gamma$ 为横滚角，$\psi$ 为航向角。

---

## 3 捷联惯导力学编排算法

### 3.1 IMU测量模型

陀螺仪测量角增量：

$$
\Delta\boldsymbol{\theta}_m = \int_{t_k}^{t_{k+1}} \boldsymbol{\omega}_{ib}^b \, dt + \boldsymbol{\varepsilon}_g
$$

加速度计测量速度增量：

$$
\Delta\mathbf{v}_m = \int_{t_k}^{t_{k+1}} \mathbf{f}^b \, dt + \boldsymbol{\varepsilon}_a
$$

其中 $\boldsymbol{\omega}_{ib}^b$ 为陀螺仪感测的b系相对i系角速率，$\mathbf{f}^b$ 为加速度计感测的比力。

### 3.2 圆锥/划桨误差补偿

对于多子样（$nn$个子样）更新，等效旋转矢量的圆锥补偿公式为：

$$
\boldsymbol{\Phi}_m = \sum_{j=1}^{nn}\Delta\boldsymbol{\theta}_j + \Delta\boldsymbol{\Phi}_{cone}
$$

其中二子样补偿（本仿真采用 $nn=4$，使用PSINS内置的最优圆锥补偿系数）：

$$
\Delta\boldsymbol{\Phi}_{cone} = \frac{2}{3}\Delta\boldsymbol{\theta}_1 \times \Delta\boldsymbol{\theta}_2 \quad (\text{二子样})
$$

速度增量的划桨补偿：

$$
\Delta\mathbf{v}_{bm} = \sum_{j=1}^{nn}\Delta\mathbf{v}_j + \Delta\mathbf{v}_{rot} + \Delta\mathbf{v}_{scull}
$$

其中旋转效应补偿和划桨效应补偿为：

$$
\Delta\mathbf{v}_{rot} = \frac{1}{2}\left(\sum_{j=1}^{nn}\Delta\boldsymbol{\theta}_j\right) \times \left(\sum_{j=1}^{nn}\Delta\mathbf{v}_j\right)
$$

### 3.3 姿态更新

四元数更新采用等效旋转矢量的双向旋转更新算法：

$$
\mathbf{q}_{nb}(t_{k+1}) = \mathbf{q}(\boldsymbol{\zeta}_n) \otimes \mathbf{q}_{nb}(t_k) \otimes \mathbf{q}(\boldsymbol{\Phi}_m)
$$

其中 $\boldsymbol{\zeta}_n = \boldsymbol{\omega}_{in}^n \cdot T$ 为导航系相对惯性系的旋转矢量，$T$ 为更新周期。

等效旋转矢量到四元数的转换：

$$
\mathbf{q}(\boldsymbol{\Phi}) = \cos\frac{|\boldsymbol{\Phi}|}{2} + \frac{\boldsymbol{\Phi}}{|\boldsymbol{\Phi}|}\sin\frac{|\boldsymbol{\Phi}|}{2}
$$

### 3.4 速度更新

$$
\mathbf{v}_n(t_{k+1}) = \mathbf{v}_n(t_k) + \left[\mathbf{C}_b^n \mathbf{f}^b - (2\boldsymbol{\omega}_{ie}^n + \boldsymbol{\omega}_{en}^n)\times\mathbf{v}_n + \mathbf{g}_n\right] \cdot T
$$

在离散实现中，考虑旋转补偿：

$$
\mathbf{f}^n = \mathbf{R}\left(-\frac{\boldsymbol{\omega}_{in}^n T}{2}\right) \cdot \mathbf{C}_b^n \mathbf{f}^b
$$

$$
\mathbf{a}_n = \mathbf{f}^n + \mathbf{g}_n - (2\boldsymbol{\omega}_{ie}^n + \boldsymbol{\omega}_{en}^n)\times\mathbf{v}_n
$$

$$
\mathbf{v}_n(t_{k+1}) = \mathbf{v}_n(t_k) + \mathbf{a}_n \cdot T
$$

### 3.5 位置更新

$$
\dot{L} = \frac{v_N}{R_M + h}, \quad
\dot{\lambda} = \frac{v_E}{(R_N + h)\cos L}, \quad
\dot{h} = v_U
$$

离散化：

$$
\mathbf{p}(t_{k+1}) = \mathbf{p}(t_k) + \mathbf{M}_{pv} \cdot \frac{\mathbf{v}_n(t_k) + \mathbf{v}_n(t_{k+1})}{2} \cdot T
$$

其中位置-速度转换矩阵：

$$
\mathbf{M}_{pv} = \begin{bmatrix}
0 & \frac{1}{R_M+h} & 0 \\
\frac{1}{(R_N+h)\cos L} & 0 & 0 \\
0 & 0 & 1
\end{bmatrix}
$$

---

## 4 地球模型

### 4.1 WGS-84椭球参数

| 参数 | 符号 | 数值 |
|------|------|------|
| 长半轴 | $a$ | 6378137.0 m |
| 扁率 | $f$ | 1/298.257223563 |
| 地球自转角速率 | $\omega_e$ | 7.2921151467×10⁻⁵ rad/s |
| 赤道重力 | $g_e$ | 9.7803267714 m/s² |

### 4.2 子午圈和卯酉圈曲率半径

$$
R_M = \frac{a(1-e^2)}{(1-e^2\sin^2 L)^{3/2}}, \quad
R_N = \frac{a}{(1-e^2\sin^2 L)^{1/2}}
$$

其中 $e^2 = 2f - f^2$ 为第一偏心率的平方。

### 4.3 正常重力

$$
g = g_e(1 + 5.27094 \times 10^{-3}\sin^2 L + 2.32718 \times 10^{-5}\sin^4 L) - 3.086 \times 10^{-6} h
$$

---

## 5 传感器误差模型

### 5.1 战术级IMU参数设置

| 参数 | 符号 | 数值 | 说明 |
|------|------|------|------|
| 陀螺常值偏差 | $\varepsilon_b$ | 0.5 °/h | 每轴 |
| 加速度计常值偏差 | $\nabla_b$ | 500 μg | 每轴 |
| 角度随机游走 | ARW | 0.05 °/√h | 角速率白噪声等效 |
| 速度随机游走 | VRW | 50 μg/√Hz | 加速度白噪声等效 |

### 5.2 IMU误差数学模型

陀螺误差模型：

$$
\tilde{\boldsymbol{\omega}} = (\mathbf{I} + \delta\mathbf{K}_g)\boldsymbol{\omega}_{ib}^b + \boldsymbol{\varepsilon}_b + \mathbf{w}_g
$$

其中 $\delta\mathbf{K}_g$ 为刻度因子和安装误差矩阵，$\boldsymbol{\varepsilon}_b$ 为常值偏差，$\mathbf{w}_g$ 为白噪声（功率谱密度 $q_g = \text{ARW}^2$）。

加速度计误差模型：

$$
\tilde{\mathbf{f}} = (\mathbf{I} + \delta\mathbf{K}_a)\mathbf{f}^b + \boldsymbol{\nabla}_b + \mathbf{w}_a
$$

### 5.3 GPS测量模型

| 参数 | 数值 |
|------|------|
| 更新频率 | 1 Hz |
| 水平位置精度（1σ） | 2.5 m |
| 垂直位置精度（1σ） | 5.0 m |
| 测量类型 | 仅位置 |

GPS位置量测：

$$
\mathbf{z}_{GPS} = \mathbf{p}_{true} + \boldsymbol{\eta}_{GPS}, \quad \boldsymbol{\eta}_{GPS} \sim N(\mathbf{0}, \mathbf{R}_{GPS})
$$

---

## 6 组合导航误差状态模型

### 6.1 状态向量定义

采用15维误差状态向量：

$$
\mathbf{x} = \begin{bmatrix} \boldsymbol{\phi} \\ \delta\mathbf{v}_n \\ \delta\mathbf{p} \\ \boldsymbol{\varepsilon}_b \\ \boldsymbol{\nabla}_b \end{bmatrix}_{15 \times 1}
$$

其中：
- $\boldsymbol{\phi} = [\phi_E, \phi_N, \phi_U]^T$：平台失准角（姿态误差）
- $\delta\mathbf{v}_n = [\delta v_E, \delta v_N, \delta v_U]^T$：速度误差
- $\delta\mathbf{p} = [\delta L, \delta\lambda, \delta h]^T$：位置误差
- $\boldsymbol{\varepsilon}_b = [\varepsilon_{bx}, \varepsilon_{by}, \varepsilon_{bz}]^T$：陀螺偏差
- $\boldsymbol{\nabla}_b = [\nabla_{bx}, \nabla_{by}, \nabla_{bz}]^T$：加速度计偏差

### 6.2 连续时间误差状态方程

$$
\dot{\mathbf{x}} = \mathbf{F}\mathbf{x} + \mathbf{G}\mathbf{w}
$$

15×15状态转移矩阵 $\mathbf{F}$ 的分块结构：

$$
\mathbf{F} = \begin{bmatrix}
\mathbf{M}_{aa} & \mathbf{M}_{av} & \mathbf{M}_{ap} & -\mathbf{C}_b^n & \mathbf{0} \\
\mathbf{M}_{va} & \mathbf{M}_{vv} & \mathbf{M}_{vp} & \mathbf{0} & \mathbf{C}_b^n \\
\mathbf{0} & \mathbf{M}_{pv} & \mathbf{M}_{pp} & \mathbf{0} & \mathbf{0} \\
\mathbf{0} & \mathbf{0} & \mathbf{0} & -\frac{1}{\tau_G}\mathbf{I} & \mathbf{0} \\
\mathbf{0} & \mathbf{0} & \mathbf{0} & \mathbf{0} & -\frac{1}{\tau_A}\mathbf{I}
\end{bmatrix}
$$

各子矩阵定义：

**姿态误差相关子矩阵：**

$$
\mathbf{M}_{aa} = -[\boldsymbol{\omega}_{in}^n \times] = -\begin{bmatrix} 0 & -\omega_U & \omega_N \\ \omega_U & 0 & -\omega_E \\ -\omega_N & \omega_E & 0 \end{bmatrix}
$$

$$
\mathbf{M}_{av} = \begin{bmatrix} 0 & -\frac{1}{R_M+h} & 0 \\ \frac{1}{R_N+h} & 0 & 0 \\ \frac{\tan L}{R_N+h} & 0 & 0 \end{bmatrix}
$$

**速度误差相关子矩阵：**

$$
\mathbf{M}_{va} = [\mathbf{f}^n \times] = \begin{bmatrix} 0 & -f_U & f_N \\ f_U & 0 & -f_E \\ -f_N & f_E & 0 \end{bmatrix}
$$

$$
\mathbf{M}_{vv} = [\mathbf{v}_n \times]\mathbf{M}_{av} - [\boldsymbol{\omega}_{ie}^n + \boldsymbol{\omega}_{en}^n \times]
$$

其中 $[\mathbf{a} \times]$ 表示向量 $\mathbf{a}$ 的反对称矩阵。

### 6.3 离散化

一阶近似离散化：

$$
\boldsymbol{\Phi}_{k|k-1} = \mathbf{I} + \mathbf{F} \cdot T
$$

过程噪声协方差矩阵的离散化：

$$
\mathbf{Q}_k = \mathbf{G}\mathbf{q}\mathbf{G}^T \cdot T
$$

其中 $\mathbf{q} = \text{diag}(\sigma_{wg}^2, \sigma_{wa}^2, \mathbf{0})$ 为连续时间噪声功率谱密度矩阵。

### 6.4 量测方程

GPS位置量测方程（3维）：

$$
\mathbf{z}_k = \mathbf{H}\mathbf{x}_k + \mathbf{v}_k
$$

$$
\mathbf{z}_k = \mathbf{p}_{INS} - \mathbf{p}_{GPS} \approx \delta\mathbf{p} + \boldsymbol{\eta}_{GPS}
$$

量测矩阵：

$$
\mathbf{H} = \begin{bmatrix} \mathbf{0}_{3\times 3} & \mathbf{0}_{3\times 3} & \mathbf{I}_{3\times 3} & \mathbf{0}_{3\times 3} & \mathbf{0}_{3\times 3} \end{bmatrix}_{3\times 15}
$$

量测噪声协方差：

$$
\mathbf{R}_k = \text{diag}(\sigma_{L}^2, \sigma_{\lambda}^2, \sigma_h^2)
$$

---

## 7 滤波算法

### 7.1 扩展卡尔曼滤波（EKF）

EKF是最经典的非线性滤波方法，通过一阶Taylor展开对非线性系统进行线性化。

**时间更新（预测）：**

$$
\hat{\mathbf{x}}_{k|k-1} = \boldsymbol{\Phi}_{k|k-1} \hat{\mathbf{x}}_{k-1}
$$

$$
\mathbf{P}_{k|k-1} = \boldsymbol{\Phi}_{k|k-1} \mathbf{P}_{k-1} \boldsymbol{\Phi}_{k|k-1}^T + \mathbf{Q}_k
$$

**量测更新（校正）：**

$$
\mathbf{K}_k = \mathbf{P}_{k|k-1}\mathbf{H}_k^T (\mathbf{H}_k\mathbf{P}_{k|k-1}\mathbf{H}_k^T + \mathbf{R}_k)^{-1}
$$

$$
\hat{\mathbf{x}}_k = \hat{\mathbf{x}}_{k|k-1} + \mathbf{K}_k(\mathbf{z}_k - \mathbf{H}_k\hat{\mathbf{x}}_{k|k-1})
$$

$$
\mathbf{P}_k = (\mathbf{I} - \mathbf{K}_k\mathbf{H}_k)\mathbf{P}_{k|k-1}
$$

**特点**：计算量小（$O(n^2)$级别的矩阵运算），但依赖Jacobian矩阵的精度，对强非线性系统可能出现发散。

### 7.2 无迹卡尔曼滤波（UKF）

UKF基于无迹变换（UT），通过确定性采样的Sigma点来捕获非线性传播后的概率分布，避免了Jacobian矩阵的计算。

**Sigma点生成**：对n维状态，生成 $2n+1$ 个Sigma点：

$$
\begin{cases}
\boldsymbol{\chi}_0 = \hat{\mathbf{x}} \\
\boldsymbol{\chi}_i = \hat{\mathbf{x}} + \sqrt{(n+\lambda)} \cdot [\sqrt{\mathbf{P}}]_i, & i=1,\ldots,n \\
\boldsymbol{\chi}_{n+i} = \hat{\mathbf{x}} - \sqrt{(n+\lambda)} \cdot [\sqrt{\mathbf{P}}]_i, & i=1,\ldots,n
\end{cases}
$$

其中 $\lambda = \alpha^2(n+\kappa) - n$，$[\sqrt{\mathbf{P}}]_i$ 表示 $\mathbf{P}$ 的Cholesky分解的第i列。

**权重**：

$$
W_0^{(m)} = \frac{\lambda}{n+\lambda}, \quad
W_0^{(c)} = W_0^{(m)} + (1-\alpha^2+\beta)
$$

$$
W_i^{(m)} = W_i^{(c)} = \frac{1}{2(n+\lambda)}, \quad i=1,\ldots,2n
$$

经典文献中的典型参数为 $\alpha=10^{-3}$，$\beta=2$（高斯分布最优），$\kappa=0$。但**当状态维度较高时（如 $n=15$），小 $\alpha$ 会导致严重的数值问题**：

$$
\lambda = \alpha^2(n+\kappa) - n \approx -14.99998, \quad W_c^{(0)} = \frac{\lambda}{n+\lambda} + (1-\alpha^2+\beta) \approx -999996
$$

中心Sigma点的协方差权重为巨大负值，直接破坏协方差矩阵的正定性，导致Cholesky分解失败。

**本仿真采用的稳健参数：$\alpha=1$，$\beta=2$，$\kappa=0$**。此时 $\lambda=0$，所有均值权重为 $W_m^{(i)} = 1/(2n) = 1/30$，中心点协方差权重 $W_c^{(0)} = \beta = 2$（仅影响协方差计算），其余协方差权重 $W_c^{(i)} = 1/30$。这确保了所有均值权重非负，同时通过 $\beta=2$ 保留了高斯分布的四阶矩修正，使UKF与CKF（等权 $1/30$、无中心点）产生有意义的性能差异。

**时间更新：**

$$
\boldsymbol{\chi}_{i,k|k-1}^* = f(\boldsymbol{\chi}_{i,k-1}), \quad i=0,\ldots,2n
$$

$$
\hat{\mathbf{x}}_{k|k-1} = \sum_{i=0}^{2n} W_i^{(m)} \boldsymbol{\chi}_{i,k|k-1}^*
$$

$$
\mathbf{P}_{k|k-1} = \sum_{i=0}^{2n} W_i^{(c)}(\boldsymbol{\chi}_{i,k|k-1}^* - \hat{\mathbf{x}}_{k|k-1})(\boldsymbol{\chi}_{i,k|k-1}^* - \hat{\mathbf{x}}_{k|k-1})^T + \mathbf{Q}_k
$$

**量测更新：**

$$
\mathbf{y}_{i,k|k-1} = h(\boldsymbol{\chi}_{i,k|k-1}), \quad \hat{\mathbf{z}}_{k|k-1} = \sum_i W_i^{(m)} \mathbf{y}_{i,k|k-1}
$$

$$
\mathbf{P}_{zz} = \sum_i W_i^{(c)}(\mathbf{y}_i - \hat{\mathbf{z}})(\mathbf{y}_i - \hat{\mathbf{z}})^T + \mathbf{R}_k
$$

$$
\mathbf{P}_{xz} = \sum_i W_i^{(c)}(\boldsymbol{\chi}_i - \hat{\mathbf{x}})(\mathbf{y}_i - \hat{\mathbf{z}})^T
$$

$$
\mathbf{K}_k = \mathbf{P}_{xz}\mathbf{P}_{zz}^{-1}, \quad \hat{\mathbf{x}}_k = \hat{\mathbf{x}}_{k|k-1} + \mathbf{K}_k(\mathbf{z}_k - \hat{\mathbf{z}}_{k|k-1})
$$

**特点**：精度达到二阶Taylor展开水平（比EKF高一阶），无需计算Jacobian，但需要 $2n+1=31$ 个Sigma点（15维状态），计算量略大于EKF。

### 7.3 容积卡尔曼滤波（CKF）

CKF基于三阶球面-径向容积准则（spherical-radial cubature rule），是UKF在特定参数下的一种简化形式，具有更好的数值稳定性。

**容积点生成**：对n维状态，仅需 $2n$ 个等权重容积点：

$$
\boldsymbol{\xi}_i = \sqrt{n} \cdot \mathbf{e}_i, \quad i=1,\ldots,n
$$

$$
\boldsymbol{\xi}_{n+i} = -\sqrt{n} \cdot \mathbf{e}_i, \quad i=1,\ldots,n
$$

其中 $\mathbf{e}_i$ 为第i个单位坐标向量。

**容积点变换到状态空间：**

$$
\boldsymbol{\chi}_i = \mathbf{S}\boldsymbol{\xi}_i + \hat{\mathbf{x}}, \quad i=1,\ldots,2n
$$

其中 $\mathbf{S}$ 为 $\mathbf{P}$ 的Cholesky分解（$\mathbf{P} = \mathbf{S}\mathbf{S}^T$）。

**权重**：所有容积点等权重

$$
W_i = \frac{1}{2n}, \quad i=1,\ldots,2n
$$

**时间更新：**

1. 对 $\mathbf{P}_{k-1}$ 进行Cholesky分解：$\mathbf{P}_{k-1} = \mathbf{S}_{k-1}\mathbf{S}_{k-1}^T$
2. 生成容积点：$\boldsymbol{\chi}_{i,k-1} = \mathbf{S}_{k-1}\boldsymbol{\xi}_i + \hat{\mathbf{x}}_{k-1}$
3. 传播容积点：$\boldsymbol{\chi}_{i,k|k-1}^* = f(\boldsymbol{\chi}_{i,k-1})$
4. 计算预测均值和协方差：

$$
\hat{\mathbf{x}}_{k|k-1} = \frac{1}{2n}\sum_{i=1}^{2n}\boldsymbol{\chi}_{i,k|k-1}^*
$$

$$
\mathbf{P}_{k|k-1} = \frac{1}{2n}\sum_{i=1}^{2n}\boldsymbol{\chi}_{i,k|k-1}^*(\boldsymbol{\chi}_{i,k|k-1}^*)^T - \hat{\mathbf{x}}_{k|k-1}\hat{\mathbf{x}}_{k|k-1}^T + \mathbf{Q}_k
$$

**量测更新：**

1. 对 $\mathbf{P}_{k|k-1}$ 进行Cholesky分解
2. 生成新的容积点，传播至量测空间
3. 计算量测预测、新息协方差和互协方差
4. Kalman增益和状态更新（与EKF/UKF形式一致）

**特点**：等权重设计避免了UKF中权重可能为负的问题（当 $\lambda < 0$ 时），数值更稳定；仅需 $2n=30$ 个容积点（比UKF的31个少一个），计算效率略优。

### 7.4 三种滤波方法对比

| 特性 | EKF | UKF | CKF |
|------|-----|-----|-----|
| 线性化方法 | Jacobian一阶展开 | Sigma点（UT变换） | 容积点（容积准则） |
| 采样点数 | 无（解析） | 2n+1 = 31 | 2n = 30 |
| 精度阶数 | 一阶 | 二阶 | 三阶 |
| 权重 | 无 | 不等权（$\alpha=1, \beta=2$ 时非负） | 等权（恒正） |
| 数值稳定性 | 一般 | 较好（需合理选择 $\alpha$） | 最好 |
| 需要Jacobian | 是 | 否 | 否 |
| 计算复杂度 | $O(n^3)$ | $O(n^3)$ | $O(n^3)$ |

**注意**：在误差状态版本中，由于状态传播和量测方程均近似线性，三种滤波器性能差异很小。为此，本仿真提供了**全状态版本**（见第8节），使UKF/CKF直接传播完整导航状态，从而充分体现非线性滤波的优势。

### 7.5 变分贝叶斯卡尔曼滤波（VBKF-NG）

VBKF-NG（Variational Bayesian Kalman Filter with Normal-Gamma prior）采用变分贝叶斯推断框架，在状态估计的同时在线估计量测噪声协方差矩阵 $\mathbf{R}$。这使得滤波器在噪声统计特性不精确已知时仍能保持良好性能。

**Normal-Gamma共轭模型**：对量测噪声的精度（方差的倒数）建立Gamma先验分布：

$$
\tau_j \sim \text{Gamma}(a_j, b_j), \quad j = 1, \ldots, m
$$

其中 $\tau_j = 1/R_{jj}$ 为第 $j$ 个量测通道的噪声精度，$a_j$ 为形状参数，$b_j$ 为速率参数。量测噪声协方差估计为：

$$
\hat{R}_{jj} = \frac{b_j}{a_j}
$$

**时间更新**：VBKF-NG采用混合方案——将全状态通过完整非线性SINS力学编排传播（与UKF/CKF相同），但协方差预测使用数值Jacobian方法（类似EKF，但无需解析推导）：

$$
\hat{\mathbf{x}}_{k|k-1} = f_{SINS}(\hat{\mathbf{x}}_{k-1}, \Delta\boldsymbol{\theta}_m, \Delta\mathbf{v}_m, T)
$$

$$
\mathbf{F}_k \approx \frac{\partial f}{\partial \mathbf{x}}\bigg|_{\hat{\mathbf{x}}_{k-1}} \quad \text{(中心差分数值Jacobian)}
$$

$$
\mathbf{P}_{k|k-1} = \mathbf{F}_k \mathbf{P}_{k-1} \mathbf{F}_k^T + \mathbf{Q}_k
$$

数值Jacobian通过中心差分法计算，步长 $\epsilon = 10^{-7}$：

$$
[\mathbf{F}]_{:,j} = \frac{f(\mathbf{x} + \epsilon \mathbf{e}_j) - f(\mathbf{x} - \epsilon \mathbf{e}_j)}{2\epsilon}
$$

**量测更新（VB迭代）**：VB参数的时间传播通过遗忘因子 $\rho$ 实现：

$$
a_{k,j}^{(0)} = \rho \cdot a_{k-1,j}, \quad b_{k,j}^{(0)} = \rho \cdot b_{k-1,j}
$$

然后进行 $N_{VB}$ 次固定点迭代（$i = 1, \ldots, N_{VB}$）：

**步骤1：更新Gamma形状参数**

$$
a_{k,j}^{(i)} = a_{k,j}^{(0)} + \frac{1}{2}
$$

**步骤2：估计量测噪声协方差**

$$
\hat{\mathbf{R}}_k^{(i)} = \text{diag}\left(\frac{b_{k,1}^{(i-1)}}{a_{k,1}^{(i)}}, \ldots, \frac{b_{k,m}^{(i-1)}}{a_{k,m}^{(i)}}\right)
$$

**步骤3：标准Kalman更新**

$$
\mathbf{S}_k = \mathbf{H}\mathbf{P}_{k|k-1}\mathbf{H}^T + \hat{\mathbf{R}}_k^{(i)}
$$

$$
\mathbf{K}_k = \mathbf{P}_{k|k-1}\mathbf{H}^T\mathbf{S}_k^{-1}
$$

$$
\hat{\mathbf{x}}_k^{(i)} = \hat{\mathbf{x}}_{k|k-1} + \mathbf{K}_k(\mathbf{z}_k - \mathbf{H}\hat{\mathbf{x}}_{k|k-1})
$$

$$
\mathbf{P}_k^{(i)} = (\mathbf{I} - \mathbf{K}_k\mathbf{H})\mathbf{P}_{k|k-1}
$$

**步骤4-5：更新Gamma速率参数**

$$
d_j = (\mathbf{z}_{k,j} - \mathbf{H}_j\hat{\mathbf{x}}_k^{(i)})^2 + \mathbf{H}_j\mathbf{P}_k^{(i)}\mathbf{H}_j^T
$$

$$
b_{k,j}^{(i)} = b_{k,j}^{(0)} + \frac{1}{2} d_j
$$

**VBKF-NG参数设置**（已知噪声先验）：

| 参数 | 符号 | 数值 | 说明 |
|------|------|------|------|
| 遗忘因子 | $\rho$ | 0.99 | 接近1表示慢适应，信任先验 |
| VB迭代次数 | $N_{VB}$ | 5 | 通常3~10次即可收敛 |
| 初始形状参数 | $a_0$ | 100 | 大值表示对先验R有高置信度 |
| 初始速率参数 | $b_0$ | $a_0 \cdot R_{nominal}$ | 确保初始 $b_0/a_0 = R_{true}$ |

### 7.6 自适应变分贝叶斯卡尔曼滤波（VBAKF-NG）

VBAKF-NG在VBKF-NG的基础上增加了两项自适应机制，使其能够快速响应量测异常（如GPS多径、信号退化）：

**自适应机制一：快速R跟踪**

使用更小的遗忘因子 $\rho_a = 0.95$（比VBKF-NG的0.99更小），以及更低的初始置信度 $a_0 = 20$（比VBKF-NG的100更小），使得VB参数能够更快地适应噪声变化。更多的VB迭代次数 $N_{VB} = 8$ 确保每步充分收敛。

**自适应机制二：基于新息的Q缩放**

监控归一化新息平方（Normalized Innovation Squared, NIS）：

$$
\text{NIS}_k = \boldsymbol{\nu}_k^T \mathbf{S}_k^{-1} \boldsymbol{\nu}_k
$$

其中 $\boldsymbol{\nu}_k = \mathbf{z}_k - \mathbf{H}\hat{\mathbf{x}}_{k|k-1}$ 为新息，$\mathbf{S}_k$ 为期望新息协方差。在正常情况下，$\text{NIS}_k \sim \chi^2(m)$，其95%阈值约为 $m + 2\sqrt{2m}$。

当 $\text{NIS}_k$ 超过阈值时，表明实际不确定性大于滤波器预期，此时放大过程噪声协方差：

$$
s_Q^{new} = s_Q^{old} \cdot \left[1 + \alpha_Q \cdot \left(\frac{\text{NIS}_k}{\text{NIS}_{threshold}} - 1\right)\right], \quad s_Q \leq 100
$$

当NIS正常时，缩放因子缓慢衰减回基线值1.0。自适应Q为：

$$
\mathbf{Q}_k^{adapt} = s_Q \cdot \mathbf{Q}_{base}
$$

**VBAKF-NG参数设置**（噪声自适应）：

| 参数 | 符号 | 数值 | 说明 |
|------|------|------|------|
| 遗忘因子 | $\rho_a$ | 0.95 | 较小值实现快速R跟踪 |
| VB迭代次数 | $N_{VB}$ | 8 | 更多迭代确保充分收敛 |
| 初始形状参数 | $a_0$ | 20 | 低置信度加速学习 |
| Q缩放学习率 | $\alpha_Q$ | 0.3 | 控制Q放大速度 |

### 7.7 五种滤波方法综合对比

| 特性 | EKF | UKF | CKF | VBKF-NG | VBAKF-NG |
|------|-----|-----|-----|---------|----------|
| 状态表示 | 误差状态 | 全状态 | 全状态 | 全状态 | 全状态 |
| 协方差传播 | 解析Jacobian | Sigma点 | Cubature点 | 数值Jacobian | 数值Jacobian |
| R估计 | 固定 | 固定 | 固定 | VB在线估计 | VB快速估计 |
| Q自适应 | 无 | 无 | 无 | 无 | NIS自适应 |
| 异常鲁棒性 | 差 | 差 | 差 | 一般 | 好 |
| 计算复杂度 | $O(n^3)$ | $O(n^3)$ | $O(n^3)$ | $O(n^3 + 2n \cdot f)$ | $O(n^3 + 2n \cdot f)$ |

其中 $f$ 为单次SINS传播的计算代价（数值Jacobian需要 $2n$ 次函数评估）。

### 7.8 GPS量测异常场景

为充分展示VB滤波的鲁棒性优势，仿真中引入三种GPS异常场景：

| 异常类型 | 时间段 | 噪声倍率 | 模拟场景 |
|----------|--------|----------|----------|
| 多径效应 | 150~170 s | 10× | 城市峡谷、建筑物反射 |
| 完全中断 | 250~310 s | 无信号 | 隧道、电子干扰 |
| 渐变退化 | 400~450 s | 1×→5×→1× | 电离层闪烁、遮挡 |

在异常场景下：EKF/UKF/CKF使用固定标称R，无法感知噪声变化，可能过度信任异常量测；VBKF-NG通过VB迭代逐步增大R估计，一定程度上抑制异常影响；VBAKF-NG通过快速R跟踪和Q缩放，能够迅速识别异常并调整滤波器增益，保持最佳鲁棒性。

---

## 8 全状态（Total-State）传播模型

### 8.1 全状态与误差状态的区别

误差状态模型中，滤波器状态为导航误差小量 $\delta\mathbf{x}$，其动力学方程近似线性，导致EKF/UKF/CKF几乎等价。全状态模型中，UKF/CKF的滤波器状态为**完整导航参数本身**：

$$
\mathbf{x}_{total} = \begin{bmatrix} \theta \\ \gamma \\ \psi \\ v_E \\ v_N \\ v_U \\ p_{N} \\ p_{E} \\ h \\ \varepsilon_{bx} \\ \varepsilon_{by} \\ \varepsilon_{bz} \\ \nabla_{bx} \\ \nabla_{by} \\ \nabla_{bz} \end{bmatrix}_{15 \times 1}
$$

其中前9个状态为姿态角、速度和位置的**真实值估计**（而非误差量）。

**位置状态采用本地米制坐标**：$p_N$（北向偏移，米）、$p_E$（东向偏移，米）、$h$（高度，米），均以初始位置为参考原点。这一设计至关重要，因为若使用经纬度弧度表示（如 $L \sim 0.598$ rad，$\lambda \sim 1.901$ rad），位置状态量级约 $10^{0}$，而其协方差对角元约 $10^{-12}$（对应5米精度），与姿态状态的协方差（约 $10^{-4}$）相差8个数量级以上，协方差矩阵条件数可达 $10^{15}$，远超Cholesky分解的数值极限。改用本地米制后，所有状态量和协方差处于相近数量级，条件数降至合理范围。

本地米制与大地坐标的转换关系为：

$$
p_N = (L - L_0) \cdot R_M, \quad p_E = (\lambda - \lambda_0) \cdot R_N \cos L_0, \quad h = h
$$

其中 $L_0, \lambda_0$ 为参考点经纬度，$R_M, R_N$ 为子午/卯酉圈曲率半径。

### 8.2 全状态Sigma/Cubature点传播

对于UKF，每个Sigma点 $\boldsymbol{\chi}_i$ 代表一个完整的导航状态假设，通过完整非线性惯导力学编排方程传播：

$$
\boldsymbol{\chi}_{i,k|k-1}^* = f_{SINS}(\boldsymbol{\chi}_{i,k-1}, \Delta\boldsymbol{\theta}_m, \Delta\mathbf{v}_m, T)
$$

其中 $f_{SINS}$ 包含：

1. **姿态更新**：四元数更新 $\mathbf{q}_{new} = \mathbf{q}(\zeta_n)^{-1} \otimes \mathbf{q}_{nb} \otimes \mathbf{q}(\Phi_b)$
2. **速度更新**：$\mathbf{v}_{new} = \mathbf{v} + (\mathbf{C}_b^n \mathbf{f}^b - (2\boldsymbol{\omega}_{ie}^n + \boldsymbol{\omega}_{en}^n)\times\mathbf{v} + \mathbf{g}_n) \cdot T$
3. **位置更新**（本地米制，梯形积分）：
$$
\bar{\mathbf{v}} = \frac{\mathbf{v} + \mathbf{v}_{new}}{2}
$$
$$
p_{N,new} = p_N + \bar{v}_N \cdot T, \quad p_{E,new} = p_E + \bar{v}_E \cdot T, \quad h_{new} = h + \bar{v}_U \cdot T
$$
   其中地球参数（曲率半径、重力等）的计算使用从本地米反推的大地纬度 $L = L_0 + p_N / R_M$。
4. **偏差不变**：$\boldsymbol{\varepsilon}_{b,new} = \boldsymbol{\varepsilon}_b$，$\boldsymbol{\nabla}_{b,new} = \boldsymbol{\nabla}_b$

### 8.3 角度缠绕处理

由于全状态中包含姿态角（尤其航向角可能跨越 $\pm\pi$ 边界），在计算Sigma/Cubature点加权均值时，使用圆周均值（circular mean）避免角度平均失真：

$$
\bar{\theta} = \text{atan2}\left(\sum_i W_i \sin\theta_i, \; \sum_i W_i \cos\theta_i\right)
$$

协方差计算中，角度差值需要归一化到 $[-\pi, \pi]$：

$$
\Delta\theta = \text{mod}(\theta_i - \bar{\theta} + \pi, \; 2\pi) - \pi
$$

### 8.4 全状态量测更新

GPS量测方程为直接位置观测（本地米制）：

$$
\mathbf{z}_k = \mathbf{p}_{GPS,m} + \boldsymbol{\eta}_{GPS}
$$

其中 $\mathbf{p}_{GPS,m} = [p_{N,GPS}, p_{E,GPS}, h_{GPS}]^T$ 为GPS位置的本地米制坐标。

量测预测为滤波器当前位置估计：

$$
\hat{\mathbf{z}}_k = \mathbf{H}\mathbf{x}_{total} = [p_N, p_E, h]^T
$$

量测矩阵：$\mathbf{H} = [\mathbf{0}_{3\times6}, \mathbf{I}_{3}, \mathbf{0}_{3\times6}]$。

**新息（Innovation）**定义为测量值减去预测值：

$$
\boldsymbol{\nu}_k = \mathbf{z}_k - \hat{\mathbf{z}}_k = \mathbf{p}_{GPS,m} - \mathbf{H}\mathbf{x}_{total}
$$

Kalman增益和状态更新：

$$
\mathbf{K}_k = \mathbf{P}_{xz}\mathbf{P}_{zz}^{-1}, \quad \hat{\mathbf{x}}_k = \hat{\mathbf{x}}_{k|k-1} + \mathbf{K}_k \boldsymbol{\nu}_k
$$

由于量测方程是线性的，量测更新可直接使用标准Kalman增益公式（无需通过Sigma/Cubature点传播量测方程）。量测噪声协方差矩阵为 $\mathbf{R}_k = \text{diag}(\sigma_{N}^2, \sigma_{E}^2, \sigma_h^2)$，其中所有分量单位均为 $\text{m}^2$。

**注意**：新息方向必须为"测量减预测"（$\mathbf{z} - \mathbf{H}\hat{\mathbf{x}}$），而非"预测减测量"。方向反转会导致滤波器将状态推离真值，产生数十万米量级的发散。

### 8.5 EKF保持误差状态

在全状态版本中，EKF仍然使用标准误差状态方法（带独立INS力学编排和闭环反馈），作为工业基线。这是因为：

1. 误差状态EKF是SINS/GPS组合导航的工业标准方法
2. 误差小量满足线性化假设，EKF在此条件下是最优的
3. 全状态EKF缺乏sigma点对非线性的捕获能力，反而可能因角度缠绕问题而不稳定

### 8.6 为什么全状态能显示滤波器差异

| 方面 | 误差状态 | 全状态 |
|------|----------|--------|
| 传播方程 | 近线性（小误差假设） | 高度非线性（三角函数、Coriolis） |
| 位置表示 | 经纬度弧度/高度（误差量） | 本地米制坐标（绝对量） |
| Sigma点作用 | 在线性空间中采样，等价于线性传播 | 在非线性流形上采样，捕获高阶矩 |
| UKF/CKF优势 | 不明显（因系统近似线性） | 明显（二阶/三阶精度优于一阶EKF） |
| 协方差条件数 | 良好（误差量量级一致） | 需本地米制确保良好条件数 |
| GPS中断影响 | 三种滤波器发散速度相似 | UKF/CKF通过更准确的协方差传播，发散更慢 |

---

## 9 算法流程

### 9.1 总体流程

```
初始化：
  生成仿真轨迹 → 添加IMU误差 → 初始化INS → 初始化EKF/UKF/CKF

主循环（每nn=4个IMU子样为一步）：
  ┌─────────────────────────────────────────────┐
  │  1. 读取nn个IMU子样                          │
  │  2. 三个INS分别执行力学编排更新               │
  │     insupdate(ins, wvm)                      │
  │  3. 三个滤波器分别执行时间更新                 │
  │     Phikk_1 = kffk(ins)  → 计算状态转移矩阵  │
  │     x_pred = Phi * x                         │
  │     P_pred = Phi * P * Phi' + Q              │
  │  4. 每隔1秒（GPS更新率）：                     │
  │     a. 模拟GPS量测                            │
  │     b. 三个滤波器分别执行量测更新              │
  │     c. 滤波估计反馈修正INS                    │
  │     d. 存储结果                               │
  └─────────────────────────────────────────────┘

后处理：
  计算导航误差 → 统计RMS → 绘制对比图
```

### 9.2 反馈校正

采用闭环反馈校正策略，将滤波估计值反馈修正INS：

$$
\mathbf{v}_n^{corrected} = \mathbf{v}_n^{INS} - \delta\hat{\mathbf{v}}_n
$$

$$
\mathbf{p}^{corrected} = \mathbf{p}^{INS} - \delta\hat{\mathbf{p}}
$$

$$
\mathbf{q}_{nb}^{corrected} = \delta\mathbf{q}(\hat{\boldsymbol{\phi}}) \otimes \mathbf{q}_{nb}^{INS}
$$

反馈后，相应的状态估计清零：$\hat{\mathbf{x}}_{fb} = \hat{\mathbf{x}}_{fb} - \hat{\mathbf{x}}_{corrected}$。

---

## 10 初始对准误差设置

| 参数 | 数值 | 说明 |
|------|------|------|
| 俯仰角误差 | 0.5° | 初始平台失准角 |
| 横滚角误差 | 0.5° | 初始平台失准角 |
| 航向角误差 | 2.0° | 初始平台失准角 |
| 东向速度误差 | 0.2 m/s | 初始速度误差 |
| 北向速度误差 | 0.2 m/s | 初始速度误差 |
| 天向速度误差 | 0.5 m/s | 初始速度误差 |
| 纬度误差 | 5 m | 初始位置误差 |
| 经度误差 | 5 m | 初始位置误差 |
| 高度误差 | 10 m | 初始位置误差 |

---

## 11 代码文件说明

| 文件名 | 功能 |
|--------|------|
| `main_UAV_SINS_GPS_EKF_UKF_CKF.m` | 误差状态版本主仿真脚本（EKF/UKF/CKF均使用误差状态） |
| `main_UAV_SINS_GPS_TotalState.m` | 全状态版本主仿真脚本（EKF误差状态 + UKF/CKF全状态） |
| `main_UAV_SINS_GPS_VBKF.m` | **VBKF-NG版本**：EKF/UKF/CKF + VBKF-NG四种滤波器对比 |
| `main_UAV_SINS_GPS_5Filter.m` | **五滤波器综合版本（推荐）**：含GPS异常场景，EKF/UKF/CKF/VBKF-NG/VBAKF-NG |
| `ckf.m` | 容积卡尔曼滤波函数，兼容PSINS接口（误差状态版本使用） |
| `sinserr_nl.m` | 非线性误差状态传播函数，供误差状态版本的UKF/CKF使用 |
| `ukf_tu_nl.m` | 误差状态UKF时间更新函数，供误差状态版本使用 |
| `sins_total_propagate.m` | **全状态SINS力学编排传播函数**，位置状态使用本地米制坐标 |
| `ukf_tu_total.m` | **全状态UKF时间更新**，$\alpha=1, \beta=2, \kappa=0$，含角度缠绕处理 |
| `ckf_tu_total.m` | **全状态CKF时间更新**，$2n$等权容积点，含角度缠绕处理 |
| `vbkf_ng_predict.m` | **VBKF-NG/VBAKF-NG时间更新**：非线性SINS传播 + 数值Jacobian协方差预测 |
| `vbkf_ng_update.m` | **VBKF-NG量测更新**：VB Normal-Gamma迭代估计R |
| `vbakf_ng_update.m` | **VBAKF-NG量测更新**：快速VB R跟踪 + NIS自适应Q缩放 |
| `UAV_trj_gen.m` | 无人机轨迹生成函数（独立版本） |

### 11.1 运行说明

1. 确保PSINS工具箱（psins151009）已添加到MATLAB路径
2. 将本算例所有.m文件放在同一目录下
3. 在MATLAB中运行：

```matlab
>> addpath(genpath('path/to/psins151009'));  % 添加PSINS路径

% 方式一：运行误差状态版本（三种滤波器结果相近）
>> main_UAV_SINS_GPS_EKF_UKF_CKF

% 方式二：运行全状态版本（EKF/UKF/CKF差异明显）
>> main_UAV_SINS_GPS_TotalState

% 方式三：运行VBKF-NG版本（4种滤波器，正常噪声条件）
>> main_UAV_SINS_GPS_VBKF

% 方式四（推荐）：运行五滤波器综合版本（含GPS异常场景）
>> main_UAV_SINS_GPS_5Filter
```

全状态版本中可通过修改 `SCENARIO` 变量选择IMU等级：

```matlab
SCENARIO = 'mems';      % MEMS级IMU（差异最明显，推荐）
SCENARIO = 'tactical';  % 战术级IMU（差异较小但可见）
```

### 11.2 预期输出

**全状态版本（TotalState）**生成5张对比图：
1. 姿态误差对比（俯仰/横滚/航向，单位：角分）
2. 速度误差对比（东/北/天，单位：m/s）
3. 位置误差对比（纬度/经度/高度，单位：m）
4. 飞行轨迹与3D位置误差
5. 滤波器标准差（Pk对角线元素）对比

**VBKF-NG版本（VBKF）**额外生成：
6. VB估计的量测噪声R时间历程

**五滤波器综合版本（5Filter，推荐）**生成：
1. 位置误差对比（含GPS异常区域着色标记）
2. 姿态误差对比
3. 速度误差对比
4. 飞行轨迹与3D位置误差
5. VB估计R对比（VBKF-NG vs VBAKF-NG vs 真实R）
6. VBAKF-NG Q缩放因子时间历程

---

## 参考文献

1. 严恭敏, 翁浚. 捷联惯导算法与组合导航原理. 西北工业大学出版社, 2019.
2. I. Arasaratnam, S. Haykin. Cubature Kalman Filters. IEEE Trans. Automatic Control, 54(6):1254-1269, 2009.
3. S. J. Julier, J. K. Uhlmann. Unscented Filtering and Nonlinear Estimation. Proceedings of the IEEE, 92(3):401-422, 2004.
4. P. D. Groves. Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems. 2nd Ed., Artech House, 2013.
5. 秦永元. 惯性导航. 科学出版社, 2014.
6. S. Sarkka, A. Nummenmaa. Recursive Noise Adaptive Kalman Filtering by Variational Bayesian Approximations. IEEE Trans. Automatic Control, 54(3):596-600, 2009.
7. Y. Huang, Y. Zhang, et al. A Novel Robust Student's t-Based Kalman Filter. IEEE Trans. Aerospace and Electronic Systems, 53(3):1545-1554, 2017.
8. Y. Huang, Y. Zhang, et al. Robust Kalman Filters Based on Gaussian Scale Mixture Distributions with Application to Target Tracking. Automatica, 102:31-43, 2019.
9. 胡高歌, 等. 基于变分贝叶斯的自适应卡尔曼滤波方法. 自动化学报, 2025, 51(2): 427-444.
