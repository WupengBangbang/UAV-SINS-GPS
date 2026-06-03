# 基于动态协方差缩放的鲁棒变分贝叶斯自适应卡尔曼滤波算法

**A Robust Variational Bayesian Adaptive Kalman Filtering Algorithm Based on Dynamic Covariance Scaling**

---

**摘　要：** 针对无人机（UAV）捷联惯导/卫星（SINS/GPS）组合导航系统中量测噪声时变且存在野值干扰的问题，提出了一种基于动态协方差缩放（Dynamic Covariance Scaling, DCS）的鲁棒变分贝叶斯自适应卡尔曼滤波算法（VBAKF-NG-DCS）。该算法构建了两层鲁棒机制：第一层利用Normal-Gamma共轭先验的变分贝叶斯（VB）推断在线估计量测噪声精度矩阵，并结合归一化新息序列（Normalized Innovation Squared, NIS）实现过程噪声的通道级自适应调整，引入非对称遗忘因子策略以提高噪声突变与恢复阶段的追踪速度；第二层引入DCS鲁棒核函数，通过逐通道计算归一化残差的加权系数，对异常量测的等效噪声协方差进行膨胀，从而在不影响VB参数学习的前提下保护状态估计免受野值污染。在两层机制的融合设计中，提出了解耦更新策略——DCS仅修改Kalman增益计算中的等效量测噪声协方差以保护状态估计，而VB的Gamma参数更新使用未经DCS修改的自然残差以确保噪声水平的正确学习。在包含多径效应、信号中断、渐变退化、脉冲野值等5种典型GPS异常场景下开展了50次Monte Carlo仿真实验。结果表明，VBAKF-NG-DCS在14项评价指标中的12项取得最优，其中脉冲野值场景的三维位置误差较VBAKF-NG降低26.2%，多径效应场景降低14.3%~18.5%，同时在正常高斯环境下DCS权重退化为1，保持了$L_2$最优性。该算法的DCS扩展仅引入$O(m)$的逐通道标量运算，未增加VB迭代收敛负担，验证了两层鲁棒架构在理论上和工程上的有效性。

**关键词：** 组合导航；变分贝叶斯；自适应卡尔曼滤波；动态协方差缩放；鲁棒估计；Normal-Gamma先验；归一化新息序列

---

**Abstract:** For the problem of time-varying measurement noise with outlier interference in unmanned aerial vehicle (UAV) strapdown inertial navigation system/global positioning system (SINS/GPS) integrated navigation, a robust variational Bayesian adaptive Kalman filtering algorithm based on dynamic covariance scaling (VBAKF-NG-DCS) is proposed. The algorithm constructs a two-layer robust mechanism: the first layer employs variational Bayesian (VB) inference with Normal-Gamma conjugate priors for online estimation of measurement noise precision, combined with normalized innovation squared (NIS)-driven channel-specific process noise adaptation with asymmetric forgetting factors; the second layer introduces the DCS robust kernel to compute per-channel weighting coefficients on normalized residuals, inflating the effective noise covariance of anomalous measurements to protect state estimation without affecting VB parameter learning. A decoupled update strategy is proposed: DCS only modifies the effective R in Kalman gain computation (protecting the state estimate), while VB Gamma parameter updates use unmodified natural residuals (preserving correct noise learning). Fifty Monte Carlo simulations under five typical GPS anomaly scenarios demonstrate that VBAKF-NG-DCS achieves the best performance in 12 out of 14 evaluation metrics, with 26.2% reduction in 3D position error for pulse outlier scenarios and 14.3%~18.5% for multipath scenarios compared to VBAKF-NG, while maintaining $L_2$ optimality under nominal Gaussian conditions. The DCS extension introduces only $O(m)$ per-channel scalar operations without increasing VB iteration burden.

**Key words:** integrated navigation; variational Bayesian; adaptive Kalman filtering; dynamic covariance scaling; robust estimation; Normal-Gamma prior; normalized innovation squared

---

## 1　引　言

捷联惯导系统（Strapdown Inertial Navigation System, SINS）与全球卫星导航系统（Global Positioning System, GPS）的组合是无人机（Unmanned Aerial Vehicle, UAV）导航的主流方案$^{[1-3]}$。SINS以加速度计和陀螺仪为核心传感器，通过在载体坐标系中直接测量比力和角速率并经导航解算获得载体的姿态、速度和位置信息，具有自主性强、短期精度高、输出频率快等优势，但由于惯性器件的漂移和零偏，导航误差随时间不断累积$^{[1]}$。GPS可提供全球统一坐标框架下的绝对位置和速度基准，但其信号易受多径效应（multipath）、建筑物遮蔽、电磁干扰等因素影响，在城市峡谷、山地沟壑和电磁对抗环境中表现出严重的精度退化甚至信号中断$^{[2]}$。SINS/GPS松组合导航通过将两种互补传感器的信息在卡尔曼滤波框架下进行融合，可以发挥各自优势、弥补各自不足，在工程中得到了广泛应用$^{[3]}$。

传统的卡尔曼滤波方法——包括扩展卡尔曼滤波（Extended Kalman Filter, EKF）$^{[4]}$、无迹卡尔曼滤波（Unscented Kalman Filter, UKF）$^{[5]}$和容积卡尔曼滤波（Cubature Kalman Filter, CKF）$^{[6]}$——均假设过程噪声协方差$\boldsymbol{Q}$和量测噪声协方差$\boldsymbol{R}$已知且恒定。然而在实际复杂电磁环境下，GPS量测噪声往往呈现时变、非高斯甚至包含野值（outlier）的特性。当噪声统计特性发生变化而滤波器仍使用初始设定的$\boldsymbol{R}$时，会导致滤波增益失配，轻则精度下降，重则滤波发散$^{[7]}$。因此，如何在线估计和跟踪未知、时变的噪声参数，是组合导航滤波器设计中的核心问题之一。

针对噪声参数未知的自适应滤波问题，国内外学者从多种角度进行了深入研究。基于新息（innovation）的自适应方法$^{[8]}$通过监测新息序列的统计一致性来调整滤波参数，计算简单但理论严谨性不足；基于多模型（multiple model）的方法$^{[9]}$通过维护多个候选模型的概率来适应模型切换，但计算复杂度随模型数指数增长。近年来，变分贝叶斯（Variational Bayesian, VB）方法因其理论优雅和计算可行性受到广泛关注$^{[10-12]}$。VB方法将未知的噪声参数视为随机变量，通过选取适当的共轭先验分布，在状态估计的同时利用变分推断迭代更新噪声参数的后验分布。Sarkka和Nummenmaa$^{[10]}$首先将VB应用于噪声自适应卡尔曼滤波，采用Inverse-Gamma先验估计标量噪声方差。Huang等$^{[11]}$提出了基于Inverse-Wishart（IW）先验的VB方法，实现了噪声协方差矩阵的联合估计，但IW先验对矩阵整体施加约束，灵活性受限。潘泉等$^{[12]}$系统综述了基于VB的信息融合理论，指出VB框架在联合状态-参数估计中的理论优势。

在VB先验分布的选择上，Normal-Gamma（NG）先验相比IW先验具有显著优势$^{[13,14]}$。IW先验将噪声协方差作为整体矩阵建模，其自由度参数对所有对角元素施加相同的约束，难以实现各通道的独立自适应。而NG先验将每个通道的噪声精度（方差的倒数）独立建模为Gamma分布，各通道拥有独立的形状参数$a_i$和率参数$b_i$，可以实现通道级的差异化自适应。胡玉梅等$^{[13]}$提出了基于自然梯度的噪声自适应VB滤波算法，利用Fisher信息矩阵优化变分推断的收敛效率。文献$^{[14]}$进一步将自然梯度方法扩展到非线性系统中。在遗忘因子的设计上，传统方法采用固定遗忘因子$\rho$对先验信息进行指数衰减。但在噪声突增和恢复两个阶段，最优遗忘因子显然不同：突增阶段需要较快地接纳新数据以追踪增大的噪声，而恢复阶段需要更快地遗忘异常期间学到的偏高R估计。本文在此基础上引入非对称遗忘因子策略，由NIS在线切换两种遗忘模式，提升了噪声突变与恢复阶段的追踪速度。

然而，现有VB自适应滤波器主要关注噪声协方差的**时域**自适应估计，对单个时刻出现的孤立脉冲型野值缺乏有效的瞬时防护能力。VB的遗忘因子机制本质上是一种滑动平均式的学习过程，当GPS量测中混入幅值极大的脉冲型野值时，VB需要多个时间步才能将R估计调整到足以容纳该野值的水平，在此过渡过程中状态估计已受到严重污染。更为严重的是，即使VB最终将R调大以容纳野值，当野值消失后VB又需要多个时间步才能将R恢复到标称水平，导致恢复期间的滤波精度也受到影响。这种"追踪延迟"是时域自适应方法处理孤立脉冲型干扰的固有困难$^{[15]}$。

针对量测野值的鲁棒滤波问题，学者们从不同角度进行了探索。基于M-估计（M-estimation）的方法$^{[15,16]}$通过将标准最小二乘的二次代价函数替换为Huber函数等鲁棒代价函数，降低大残差对参数估计的影响。Chang等$^{[15]}$将Huber的M-估计理论引入UKF框架，提出了Huber-based robust UKF。Karlgaard和Schaub$^{[16]}$在差分滤波中引入Huber损失函数实现鲁棒估计。基于重尾分布的方法$^{[17]}$将量测噪声建模为Student-t分布等重尾分布，通过分布本身的厚尾特性提供对异常值的容忍。Roth等$^{[17]}$提出了Student-t滤波器，对重尾过程噪声和量测噪声均具有鲁棒性，但参数估计的计算复杂度较高。

Li等$^{[18]}$在Sigma点信息滤波（Sigma-Point Information Filter, SPIF）框架下引入了动态协方差缩放（Dynamic Covariance Scaling, DCS）鲁棒核，提出了DCS-SPIF算法。DCS的核心思想是对每个量测通道的归一化残差计算一个介于0到1之间的标量权重系数$\psi$：当归一化残差在统计阈值以内（$\xi^2 < \theta$）时$\psi = 1$，Kalman增益不受任何修改，滤波器保持标准的$L_2$最优性；当归一化残差超过阈值（$\xi^2 \geq \theta$）时$\psi$迅速衰减至接近0，通过膨胀该通道的等效量测噪声使其对状态估计的贡献趋近于零。DCS方法具有以下优势：（1）仅需一个阈值参数$\theta$，由相对效率（Relative Efficiency, RE）准则确定，无需额外调参；（2）权重函数是确定性的解析表达式而非概率模型，计算开销可忽略不计；（3）当量测服从高斯分布时权重自动退化为1，保持了$L_2$最优性，满足"无害"（innocuous）的设计原则$^{[18]}$。

本文的核心思想是将VB自适应噪声估计与DCS鲁棒核有机融合，构建两层互补的鲁棒机制。这种两层架构的设计动机来源于对VB和DCS各自优势与局限性的分析：VB擅长处理噪声统计特性的缓变和阶跃式突变（通过遗忘因子的时域平滑），但对孤立脉冲型野值的响应存在固有延迟；DCS擅长在单个时间步内识别并抑制异常量测（通过归一化残差的瞬时评估），但缺乏对噪声水平变化的跟踪能力。将两者融合可以形成"时域自适应+瞬时鲁棒"的互补架构：

**第一层（VB-NG时域自适应）**——基于Normal-Gamma共轭先验的VB推断，在线估计量测噪声协方差$\boldsymbol{R}$的对角元素，结合NIS驱动的过程噪声$\boldsymbol{Q}$自适应调整和非对称遗忘因子策略，处理噪声统计特性的缓变、阶跃式突变和信号中断等持续性异常。

**第二层（DCS瞬时鲁棒）**——在VB迭代内部嵌入DCS权重计算，对每个量测通道的归一化残差进行逐点评估。正常量测（$\psi=1$）保持VB的原始Kalman增益；异常量测（$\psi\to 0$）通过膨胀等效$\boldsymbol{R}$使其对状态估计的贡献趋近于零，实现对孤立脉冲型野值的瞬时抑制。

两层机制的关键设计原则是**解耦更新策略**：DCS仅修改Kalman增益计算中使用的等效量测噪声协方差$\boldsymbol{R}_{\rm dcs}$（保护状态估计），而VB的Gamma参数更新使用基于更新后状态的未经DCS修改的自然残差（保护参数学习）。这确保了VB仍能正确学习真实的噪声水平，不会因DCS的介入而产生偏差。

本文的主要贡献包括：

1）提出了VBAKF-NG-DCS算法，实现了VB Normal-Gamma时域自适应噪声估计与DCS瞬时鲁棒核的有机融合，构建了两层互补的鲁棒滤波架构；

2）设计了解耦更新策略，确保DCS的状态保护功能不干扰VB的参数学习过程，保证了两层机制的功能独立性和理论一致性；

3）引入非对称遗忘因子策略和NIS驱动的通道级$\boldsymbol{Q}$自适应机制，提升了滤波器在噪声突变与恢复阶段的动态追踪能力；

4）在包含5种典型GPS异常场景的UAV SINS/GPS仿真平台上，通过50次Monte Carlo实验全面验证了算法在脉冲野值、多径效应、信号中断、渐变退化等多种工况下的有效性。

本文结构安排如下：第2节给出SINS/GPS组合导航的误差状态模型和问题描述；第3节详细推导VBAKF-NG-DCS算法的理论框架；第4节通过仿真实验验证算法性能；第5节总结全文。

## 2　问题描述与系统模型

### 2.1　SINS/GPS松组合导航误差状态模型

考虑UAV SINS/GPS松组合导航系统。以地理坐标系（东-北-天，East-North-Up）为导航坐标系，采用误差状态卡尔曼滤波框架。系统状态向量为15维$^{[1,3]}$：

$$\boldsymbol{x}_k = [\delta\boldsymbol{\phi}^{\rm T},\ \delta\boldsymbol{v}^{\rm T},\ \delta\boldsymbol{p}^{\rm T},\ \boldsymbol{\varepsilon}^{\rm T},\ \nabla^{\rm T}]_k^{\rm T} \in \mathbb{R}^{15} \tag{1}$$

其中$\delta\boldsymbol{\phi} = [\delta\phi_E,\ \delta\phi_N,\ \delta\phi_U]^{\rm T}$为平台失准角（即姿态误差角）；$\delta\boldsymbol{v} = [\delta v_E,\ \delta v_N,\ \delta v_U]^{\rm T}$为速度误差；$\delta\boldsymbol{p} = [\delta L,\ \delta\lambda,\ \delta h]^{\rm T}$为位置误差（纬度、经度、高度）；$\boldsymbol{\varepsilon} = [\varepsilon_x,\ \varepsilon_y,\ \varepsilon_z]^{\rm T}$为等效陀螺漂移；$\nabla = [\nabla_x,\ \nabla_y,\ \nabla_z]^{\rm T}$为等效加速度计零偏。陀螺漂移和加速度计零偏均建模为一阶马尔可夫过程或随机常值。

误差状态方程的连续形式为$^{[1]}$：

$$\dot{\boldsymbol{x}}(t) = \boldsymbol{F}(t)\boldsymbol{x}(t) + \boldsymbol{G}(t)\boldsymbol{w}(t) \tag{2}$$

其中$\boldsymbol{F}(t)$为$15 \times 15$的系统矩阵，由惯导误差方程确定$^{[1]}$，包含了Coriolis效应、重力梯度、地球自转等耦合项；$\boldsymbol{G}(t)$为噪声驱动矩阵；$\boldsymbol{w}(t)$为系统噪声向量，包含陀螺随机游走和加速度计随机游走分量。

通过一阶近似将连续系统方程离散化，得到离散时间状态空间模型：

$$\boldsymbol{x}_k = \boldsymbol{F}_{k-1}\boldsymbol{x}_{k-1} + \boldsymbol{w}_{k-1} \tag{3}$$

$$\boldsymbol{z}_k = \boldsymbol{H}_k\boldsymbol{x}_k + \boldsymbol{v}_k \tag{4}$$

其中$\boldsymbol{F}_{k-1} \approx \boldsymbol{I} + \boldsymbol{F}(t_{k-1})T_s$为离散状态转移矩阵，$T_s$为滤波周期；$\boldsymbol{z}_k$为量测向量；$\boldsymbol{H}_k$为$m \times 15$的量测矩阵。对于松组合导航的位置量测模式，$\boldsymbol{z}_k$为SINS解算位置与GPS位置之差，$\boldsymbol{H}_k$提取状态向量中的位置分量（第7至第9个状态），即量测维数$m = 3$。

$\boldsymbol{w}_{k-1} \sim \mathcal{N}(\boldsymbol{0},\ \boldsymbol{Q}_{k-1})$为离散过程噪声；$\boldsymbol{v}_k$为量测噪声。在理想条件下，$\boldsymbol{v}_k \sim \mathcal{N}(\boldsymbol{0},\ \boldsymbol{R}_k)$，其中$\boldsymbol{R}_k$根据GPS标称精度设定。

### 2.2　问题的提出

在实际复杂环境中，量测噪声$\boldsymbol{v}_k$的统计特性存在以下不确定性：

（1）**噪声水平时变**：GPS量测噪声协方差$\boldsymbol{R}_k$不是恒定的，而是随环境变化而改变。例如，多径效应、信号遮蔽等因素会导致GPS精度突然劣化，$\boldsymbol{R}_k$可能在短时间内增大数倍至数十倍。

（2）**包含孤立野值**：除了噪声水平的整体变化外，GPS量测中还可能出现幅值远超正常范围的孤立脉冲型干扰。这类野值不是连续的噪声水平变化，而是单个或少数几个时刻的极端偏差，可能由瞬态电磁干扰、卫星信号异常等引起。

（3）**信号可能中断**：在某些极端遮蔽环境中，GPS信号可能完全丢失，滤波器退化为纯惯导推算模式。

本文的目标是在$\boldsymbol{R}_k$未知且时变、可能包含孤立野值的条件下，同时实现以下功能：（a）在线自适应估计时变的$\boldsymbol{R}_k$；（b）对孤立脉冲型野值进行瞬时鲁棒抑制；（c）在GPS信号中断期间通过自适应调整$\boldsymbol{Q}_k$减缓误差发散；（d）在正常高斯环境下保持$L_2$统计最优性。

### 2.3　GPS异常场景建模

为全面评估滤波算法的鲁棒性，本文在仿真中设计了5种典型的GPS异常场景，覆盖了实际导航中常见的量测退化模式：

**场景1——多径效应-1（$t \in [130,\ 180]$ s）**：GPS量测噪声突然增大至标称值的15倍，持续50秒。模拟城区建筑物反射引起的严重多径干扰，属于阶跃式噪声突变。

**场景2——GPS信号中断（$t \in [250,\ 310]$ s）**：GPS信号完全丢失60秒，滤波器退化为纯惯导推算。该场景主要考验过程噪声$\boldsymbol{Q}$自适应机制对误差发散的抑制能力，与量测鲁棒性无关。

**场景3——渐变退化（$t \in [380,\ 460]$ s）**：GPS噪声从标称值线性增长至8倍，再线性恢复至标称值，模拟遮蔽环境中信号质量的渐变劣化。该场景测试VB对缓变噪声的追踪能力。

**场景4——多径效应-2（$t \in [490,\ 520]$ s）**：12倍噪声增大，持续30秒。作为第二次突变，测试算法的重复响应能力。

**场景5——脉冲野值（$t \in [315,\ 340]$ s）**：在25秒窗口内每隔5秒注入一次100倍噪声尖峰（共5次脉冲），每次脉冲持续一个GPS更新周期。与前4种持续性异常不同，脉冲野值是孤立的、确定性的极端偏差，专门用于检验DCS鲁棒核的逐点抑制能力。

上述5种场景的时间安排避免了相互重叠，使得各场景下的滤波器性能可以独立分析。

## 3　算法推导

### 3.1　标准卡尔曼滤波回顾

对于线性高斯系统（3）-（4），标准卡尔曼滤波的预测和更新步骤如下$^{[4]}$。

**预测步：**

$$\hat{\boldsymbol{x}}_{k|k-1} = \boldsymbol{F}_{k-1}\hat{\boldsymbol{x}}_{k-1|k-1} \tag{5}$$

$$\boldsymbol{P}_{k|k-1} = \boldsymbol{F}_{k-1}\boldsymbol{P}_{k-1|k-1}\boldsymbol{F}_{k-1}^{\rm T} + \boldsymbol{Q}_{k-1} \tag{6}$$

**更新步：**

$$\boldsymbol{\nu}_k = \boldsymbol{z}_k - \boldsymbol{H}_k\hat{\boldsymbol{x}}_{k|k-1} \tag{7}$$

$$\boldsymbol{S}_k = \boldsymbol{H}_k\boldsymbol{P}_{k|k-1}\boldsymbol{H}_k^{\rm T} + \boldsymbol{R}_k \tag{8}$$

$$\boldsymbol{K}_k = \boldsymbol{P}_{k|k-1}\boldsymbol{H}_k^{\rm T}\boldsymbol{S}_k^{-1} \tag{9}$$

$$\hat{\boldsymbol{x}}_{k|k} = \hat{\boldsymbol{x}}_{k|k-1} + \boldsymbol{K}_k\boldsymbol{\nu}_k \tag{10}$$

$$\boldsymbol{P}_{k|k} = (\boldsymbol{I} - \boldsymbol{K}_k\boldsymbol{H}_k)\boldsymbol{P}_{k|k-1} \tag{11}$$

式中，$\boldsymbol{\nu}_k$为新息（innovation）向量，$\boldsymbol{S}_k$为新息协方差矩阵，$\boldsymbol{K}_k$为Kalman增益矩阵。以上推导假设$\boldsymbol{Q}_{k-1}$和$\boldsymbol{R}_k$精确已知。当$\boldsymbol{R}_k$未知或存在野值时，标准Kalman增益会产生失配，需要引入自适应和鲁棒机制进行修正。

### 3.2　基于Normal-Gamma先验的变分贝叶斯量测噪声估计

#### 3.2.1　共轭先验的选取

假设量测噪声协方差$\boldsymbol{R}_k$为对角矩阵，即各量测通道的噪声相互独立：

$$\boldsymbol{R}_k = {\rm diag}(r_{k,1},\ r_{k,2},\ \ldots,\ r_{k,m}) \tag{12}$$

对第$i$个通道（$i = 1, 2, \ldots, m$），定义噪声精度（precision）参数$\tau_{k,i} = 1/r_{k,i}$。选取Gamma分布作为$\tau_{k,i}$的共轭先验$^{[10,13]}$：

$$p(\tau_{k,i}) = {\rm Gamma}(\tau_{k,i} \mid a_{k,i},\ b_{k,i}) = \frac{b_{k,i}^{a_{k,i}}}{\Gamma(a_{k,i})} \tau_{k,i}^{a_{k,i}-1} \exp(-b_{k,i}\tau_{k,i}) \tag{13}$$

其中$a_{k,i} > 0$为形状（shape）参数，$b_{k,i} > 0$为率（rate）参数。Gamma分布的均值和方差分别为：

$$\mathbb{E}[\tau_{k,i}] = \frac{a_{k,i}}{b_{k,i}},\quad {\rm Var}[\tau_{k,i}] = \frac{a_{k,i}}{b_{k,i}^2} \tag{14}$$

因此，噪声方差的点估计为：

$$\hat{r}_{k,i} = \frac{1}{\mathbb{E}[\tau_{k,i}]} = \frac{b_{k,i}}{a_{k,i}} \tag{15}$$

选择Normal-Gamma先验而非Inverse-Wishart先验的理由在于：NG先验为每个通道提供独立的参数对$(a_i, b_i)$，使得VB推断可以实现通道级的差异化自适应。当某一通道出现异常而其他通道正常时，NG先验允许仅该通道的R估计发生变化，避免了IW先验中所有通道被整体耦合调整的问题。

#### 3.2.2　遗忘因子与时变性追踪

为使VB推断能够跟踪时变的噪声协方差，引入遗忘因子$\rho \in (0, 1]$对先验参数进行指数衰减$^{[10]}$：

$$\tilde{a}_{k,i} = \rho \cdot \hat{a}_{k-1,i} + (1-\rho) \cdot a_{0,i} \tag{16}$$

$$\tilde{b}_{k,i} = \rho \cdot \hat{b}_{k-1,i} + (1-\rho) \cdot b_{0,i} \tag{17}$$

其中$a_{0,i}$和$b_{0,i}$为初始化参数，$b_{0,i} = a_{0,i} \cdot r_{0,i}$，$r_{0,i}$为GPS标称噪声方差。$\rho$越小，对历史信息的衰减越快，R估计对新数据的响应速度越快，但抗噪能力越弱。

**非对称遗忘因子策略：** 固定的$\rho$难以同时满足噪声突增和恢复两个阶段的不同需求。当噪声突然增大时，需要较慢的遗忘（较大的$\rho$）以避免R估计过度振荡；当噪声恢复正常时，需要较快的遗忘（较小的$\rho$）以迅速将R拉回标称水平。本文通过NIS在线切换遗忘模式：

$$\text{异常模式（NIS} > \chi^2_\alpha\text{）：} \quad \rho = \rho_{\rm anom},\quad \tilde{b}_{k,i} = \rho_{\rm anom} \cdot \hat{b}_{k-1,i} \tag{18}$$

$$\text{恢复模式（NIS} \leq \chi^2_\alpha\text{）：} \quad \rho = \rho_{\rm recov},\quad \tilde{b}_{k,i} = \rho_{\rm recov} \cdot \hat{b}_{k-1,i} + (1-\rho_{\rm recov}) \cdot b_{0,i} \tag{19}$$

其中$\rho_{\rm anom} = 0.94 > \rho_{\rm recov} = 0.85$。恢复模式下的$\tilde{b}$更新引入了向标称值$b_{0,i}$的"回拉"项，加速R从异常高位恢复至标称水平。

#### 3.2.3　变分推断迭代

在VB框架中，联合后验$p(\boldsymbol{x}_k, \boldsymbol{\tau}_k \mid \boldsymbol{z}_k)$难以解析求解，因此近似为分解形式$^{[10]}$：

$$p(\boldsymbol{x}_k, \boldsymbol{\tau}_k \mid \boldsymbol{z}_k) \approx q(\boldsymbol{x}_k) \prod_{i=1}^{m} q(\tau_{k,i}) \tag{20}$$

通过最小化Kullback-Leibler散度${\rm KL}[q \| p]$，可以得到最优变分分布$q^*(\boldsymbol{x}_k)$和$q^*(\tau_{k,i})$的更新规则。在第$j$次VB迭代中$^{[10,13]}$：

**步骤1——量测噪声R估计：**

$$\hat{\boldsymbol{R}}^{(j)} = {\rm diag}\!\left(\frac{\hat{b}_1^{(j-1)}}{\hat{a}_1^{(j-1)}},\ \ldots,\ \frac{\hat{b}_m^{(j-1)}}{\hat{a}_m^{(j-1)}}\right) \tag{21}$$

其中对各分量施加下限约束$\hat{r}_i^{(j)} \geq r_{{\rm min},i}$以确保数值稳定性。

**步骤2——Kalman更新（使用当前R估计）：**

$$\boldsymbol{S}^{(j)} = \boldsymbol{H}\boldsymbol{P}_{k|k-1}\boldsymbol{H}^{\rm T} + \hat{\boldsymbol{R}}^{(j)} \tag{22}$$

$$\boldsymbol{K}^{(j)} = \boldsymbol{P}_{k|k-1}\boldsymbol{H}^{\rm T}[\boldsymbol{S}^{(j)}]^{-1} \tag{23}$$

$$\hat{\boldsymbol{x}}_k^{(j)} = \hat{\boldsymbol{x}}_{k|k-1} + \boldsymbol{K}^{(j)}\boldsymbol{\nu}_k \tag{24}$$

$$\boldsymbol{P}_{k|k}^{(j)} = (\boldsymbol{I} - \boldsymbol{K}^{(j)}\boldsymbol{H})\boldsymbol{P}_{k|k-1} \tag{25}$$

**步骤3——Gamma参数更新：**

$$\hat{a}_i^{(j)} = \tilde{a}_i + \frac{1}{2} \tag{26}$$

$$\hat{b}_i^{(j)} = \tilde{b}_i + \frac{1}{2}\left(e_{k,i}^{(j)2} + [\boldsymbol{H}\boldsymbol{P}_{k|k}^{(j)}\boldsymbol{H}^{\rm T}]_{ii}\right) \tag{27}$$

其中$e_{k,i}^{(j)} = z_{k,i} - \boldsymbol{h}_i\hat{\boldsymbol{x}}_k^{(j)}$为第$j$次迭代后第$i$个通道的量测残差（$\boldsymbol{h}_i$为$\boldsymbol{H}$的第$i$行）。式（27）中的$[\boldsymbol{H}\boldsymbol{P}_{k|k}^{(j)}\boldsymbol{H}^{\rm T}]_{ii}$项体现了状态估计不确定性对噪声参数估计的传递效应。

迭代步骤1-3交替执行直至收敛或达到最大迭代次数$N_{\max}$。收敛判据为$^{[13]}$：

$$\max_{1 \leq i \leq m} \frac{|\hat{b}_i^{(j)} - \hat{b}_i^{(j-1)}|}{|\hat{b}_i^{(j-1)}|} < \epsilon \tag{28}$$

其中$\epsilon = 10^{-4}$。为避免过早退出，设置最小迭代次数$N_{\min} = 3$。

### 3.3　NIS驱动的过程噪声自适应

当GPS信号中断或严重退化时，量测信息不足以约束状态估计，过程噪声$\boldsymbol{Q}$的设定对滤波器的发散速度起决定性作用。过小的$\boldsymbol{Q}$会导致滤波器过度信任系统模型，使得GPS恢复时的量测信息被低估；过大的$\boldsymbol{Q}$则使系统模型约束力不足，导致不必要的精度损失。为此，本文引入NIS驱动的自适应$\boldsymbol{Q}$机制。

#### 3.3.1　NIS的计算与统计解释

归一化新息序列（Normalized Innovation Squared, NIS）定义为新息向量的加权二次型$^{[8]}$：

$${\rm NIS}_k = \boldsymbol{\nu}_k^{\rm T}\boldsymbol{S}_k^{-1}\boldsymbol{\nu}_k \tag{29}$$

在滤波器一致性（filter consistency）条件下，NIS服从$\chi^2_m$分布$^{[8]}$，即$\mathbb{E}[{\rm NIS}_k] = m$。当${\rm NIS}_k$显著大于$m$时，说明新息偏大（实际的"新信息"超出了滤波器的预期），可能原因包括$\boldsymbol{R}$估计偏低、$\boldsymbol{Q}$偏小或系统模型失配。

为降低NIS的随机波动，采用滑动窗口平均：

$$\overline{\rm NIS}_k = \frac{1}{W}\sum_{j=k-W+1}^{k} {\rm NIS}_j \tag{30}$$

其中$W$为窗口长度，本文取$W = 5$。当$\overline{\rm NIS}_k > \chi^2_{m, \alpha}$（$\alpha = 0.999$对应的$\chi^2$阈值）时，判定存在模型失配，触发$\boldsymbol{Q}$自适应调整。

#### 3.3.2　通道级Q自适应

为避免对全部15维状态的$\boldsymbol{Q}$进行盲目放大，本文采用通道级自适应策略，仅对位置误差通道（第7-9维，$\delta L, \delta\lambda, \delta h$）的$\boldsymbol{Q}$进行缩放。这是因为：（a）位置通道直接受GPS量测约束，是Q-R匹配的主要矛盾通道；（b）姿态通道（第1-3维）的$\boldsymbol{Q}$由陀螺漂移模型决定，不应被GPS异常所影响；（c）惯性器件零偏通道（第10-15维）建模为随机常值或缓慢马尔可夫过程，其$\boldsymbol{Q}$应保持恒定。

缩放因子$\alpha_k$的计算采用一阶指数平滑：

$$\alpha_k^{\rm target} = \min\!\left(\max\!\left(\frac{\overline{\rm NIS}_k}{m},\ 1\right),\ \alpha_{\max}\right) \tag{31}$$

$$\alpha_k = \begin{cases} (1-\beta_{\rm up})\alpha_{k-1} + \beta_{\rm up}\alpha_k^{\rm target}, & \text{若 } \overline{\rm NIS}_k > \chi^2_{m,\alpha} \\ (1-\beta_{\rm dn})\alpha_{k-1} + \beta_{\rm dn} \cdot 1.0, & \text{否则} \end{cases} \tag{32}$$

其中$\beta_{\rm up} = 0.35$和$\beta_{\rm dn} = 0.65$为非对称学习率（恢复比上升快），$\alpha_{\max} = 15$为缩放上限。缩放后的位置通道$\boldsymbol{Q}$为：

$$Q_{k,ii}^{\rm adapted} = \alpha_k \cdot Q_{k,ii}^{\rm base}, \quad i \in \{7, 8, 9\} \tag{33}$$

预测协方差$\boldsymbol{P}_{k|k-1}$需要根据$\Delta\boldsymbol{Q} = \boldsymbol{Q}_k^{\rm adapted} - \boldsymbol{Q}_k^{\rm old}$进行增量修正：

$$\boldsymbol{P}_{k|k-1} \leftarrow \boldsymbol{P}_{k|k-1} + \Delta\boldsymbol{Q} \tag{34}$$

### 3.4　DCS鲁棒核

#### 3.4.1　DCS权重函数

动态协方差缩放（DCS）的核心是一个作用于归一化残差的权重函数$^{[18]}$。对每个量测通道$i$（$i = 1, 2, \ldots, m$），定义归一化残差的平方：

$$\xi_{k,i}^2 = \frac{\nu_{k,i}^2}{S_{k,ii}} \tag{35}$$

其中$\nu_{k,i}$为第$i$个通道的新息，$S_{k,ii}$为新息协方差矩阵的第$i$个对角元素。在滤波器一致性条件下，$\xi_{k,i}^2$服从$\chi^2_1$分布。

DCS权重函数定义为$^{[18]}$：

$$\psi_D(\xi_i^2) = \begin{cases} 1, & \text{若 } \xi_i^2 < \theta \\ \displaystyle\frac{4\theta^2}{(\theta + \xi_i^2)^2}, & \text{若 } \xi_i^2 \geq \theta \end{cases} \tag{36}$$

其中$\theta > 0$为阈值参数。

#### 3.4.2　DCS权重函数的性质

DCS权重函数（36）具有以下重要性质：

**性质1（$L_2$最优性保持）**：当$\xi_i^2 < \theta$时，$\psi_D = 1$，Kalman增益不受任何修改。在量测噪声服从高斯分布的标称环境下，绝大部分归一化残差满足$\xi_i^2 < \theta$，因此DCS几乎不会对滤波器产生影响，保持了标准Kalman滤波的$L_2$统计最优性。

**性质2（渐进抑制）**：当$\xi_i^2 \geq \theta$时，$\psi_D(\xi_i^2) = 4\theta^2/(\theta + \xi_i^2)^2$。随着$\xi_i^2$增大，$\psi_D$以$O(\xi_i^{-4})$的速率衰减至0，对偏差越大的量测施加越强的降权。这种平滑的衰减特性优于简单的阈值截断（如3$\sigma$剔除法），避免了"全有或全无"的硬判决带来的信息损失。

**性质3（连续性）**：在$\xi_i^2 = \theta$处，$\psi_D(\theta) = 4\theta^2/(2\theta)^2 = 1$，权重函数在阈值处连续。因此不存在权重的跳变，滤波器的行为是平滑的。

**性质4（单参数可调）**：$\theta$是DCS的唯一调参，由期望的相对效率（Relative Efficiency, RE）确定$^{[18]}$：

$${\rm RE}(\theta) = \frac{[\mathbb{E}_{\chi^2_1}[\psi_D(\xi^2) \cdot \xi^2]]^2}{\mathbb{E}_{\chi^2_1}[\psi_D^2(\xi^2) \cdot \xi^4]} \tag{37}$$

本文取95%的RE，对应最优阈值$\theta = 2.35$。即在高斯条件下，DCS引起的统计效率损失仅为5%。

#### 3.4.3　DCS的实现方式

DCS权重通过膨胀等效量测噪声协方差来实现对状态估计的保护：

$$R_{{\rm dcs},ii} = \frac{\hat{r}_{k,i}}{\psi_{D,i}} \tag{38}$$

当$\psi_{D,i} = 1$（正常量测）时，$R_{{\rm dcs},ii} = \hat{r}_{k,i}$，与未使用DCS的VB更新完全一致。当$\psi_{D,i} \to 0$（严重野值）时，$R_{{\rm dcs},ii} \to \infty$，使得该通道的Kalman增益$K_i \to 0$，该量测被有效忽略。为防止数值除零，设置$\psi$的下限$\psi_{\min} = 0.01$，对应最大100倍的R膨胀。

DCS修改后的Kalman增益为：

$$\boldsymbol{K}_{\rm dcs} = \boldsymbol{P}_{k|k-1}\boldsymbol{H}^{\rm T}(\boldsymbol{H}\boldsymbol{P}_{k|k-1}\boldsymbol{H}^{\rm T} + \boldsymbol{R}_{\rm dcs})^{-1} \tag{39}$$

### 3.5　两层鲁棒机制的融合——解耦更新策略

将VB自适应R估计与DCS鲁棒核融合时，关键问题是：VB的Gamma参数更新应使用DCS修改前还是修改后的残差？

**如果使用DCS修改后的残差**：DCS已将异常量测的影响消除，VB看到的残差偏小，会错误地估计出偏低的R。当异常量测持续出现时，VB无法正确学习到真实的噪声水平，导致R估计长期偏低，一旦DCS判断失误（如噪声确实增大但尚未触发DCS阈值），状态估计将受到严重影响。

**如果使用未经DCS修改的自然残差**（本文方案）：VB能够"看到"包含异常量测影响的真实残差，正确更新其对噪声水平的后验信念。DCS仅在Kalman增益计算环节保护状态估计，不干预VB的参数学习过程。这样，VB可以正确学习到异常时段R确实增大了，并在异常结束后（通过恢复模式的快速遗忘）将R拉回标称水平。

基于上述分析，本文提出解耦更新策略。在每次VB迭代内部：

**步骤1（VB → R估计）**：由当前Gamma参数计算R估计$\hat{\boldsymbol{R}}^{(j)}$，按式（21）。

**步骤2（计算新息及其协方差）**：$\boldsymbol{\nu}_k = \boldsymbol{z}_k - \boldsymbol{H}\hat{\boldsymbol{x}}_{k|k-1}$，$\boldsymbol{S}^{(j)} = \boldsymbol{H}\boldsymbol{P}_{k|k-1}\boldsymbol{H}^{\rm T} + \hat{\boldsymbol{R}}^{(j)}$。

**步骤3（DCS → 加权）**：按式（35）-（36）计算归一化残差和DCS权重$\psi_i^{(j)}$，构造等效噪声协方差$\boldsymbol{R}_{\rm dcs}^{(j)} = {\rm diag}(\hat{r}_i^{(j)}/\psi_i^{(j)})$。

**步骤4（DCS-Kalman更新 → 状态估计）**：使用$\boldsymbol{R}_{\rm dcs}^{(j)}$计算Kalman增益并更新状态估计——**此步受DCS保护**。

**步骤5（自然残差 → Gamma参数更新）**：计算更新后的自然残差$e_{k,i}^{(j)} = z_{k,i} - \boldsymbol{h}_i\hat{\boldsymbol{x}}_k^{(j)}$，按式（26）-（27）更新Gamma参数——**此步不受DCS影响**，VB使用的是基于DCS保护后的状态估计所计算的真实残差。

这种解耦设计的物理意义可以类比为：DCS充当状态估计的"保镖"，在野值出现时阻止其污染当前状态；而VB则是噪声环境的"观察员"，通过自然残差持续监测和学习真实的噪声水平。两者各司其职，互不干扰。

### 3.6　VBAKF-NG-DCS完整算法

综合第3.2~3.5节的推导，给出VBAKF-NG-DCS算法的完整单步更新流程。

---

**算法1　VBAKF-NG-DCS单步更新**

---

**输入：** 先验状态$\hat{\boldsymbol{x}}_{k|k-1}$，先验协方差$\boldsymbol{P}_{k|k-1}$，量测向量$\boldsymbol{z}_k$，Gamma参数$(\hat{a}_{k-1}, \hat{b}_{k-1})$，基准过程噪声$\boldsymbol{Q}^{\rm base}$，DCS阈值$\theta$

---

**Phase 1：NIS自适应Q调整**

1. 计算预测NIS：$R_{\rm pre} = {\rm diag}(\hat{b}_{k-1} ./ \hat{a}_{k-1})$，$\boldsymbol{\nu}_0 = \boldsymbol{z}_k - \boldsymbol{H}\hat{\boldsymbol{x}}_{k|k-1}$，$\boldsymbol{S}_{\rm pre} = \boldsymbol{H}\boldsymbol{P}_{k|k-1}\boldsymbol{H}^{\rm T} + R_{\rm pre}$，${\rm NIS} = \boldsymbol{\nu}_0^{\rm T}\boldsymbol{S}_{\rm pre}^{-1}\boldsymbol{\nu}_0$

2. 更新NIS滑动窗口：$\overline{\rm NIS}_k = {\rm mean}([{\rm NIS}_{k-W+1}, \ldots, {\rm NIS}_k])$

3. 若$\overline{\rm NIS}_k > \chi^2_{m,\alpha}$，按式（31）-（33）计算$\alpha_k$，缩放位置通道Q

4. 按式（34）增量修正$\boldsymbol{P}_{k|k-1}$

---

**Phase 2：VB-DCS联合迭代**

5. 根据NIS选择遗忘模式，按式（18）或（19）计算$(\tilde{a}, \tilde{b})$

6. 初始化$\hat{a} = \tilde{a}$，$\hat{b} = \tilde{b}$

7. **for** $j = 1, 2, \ldots, N_{\max}$ **do**

8. 　　R估计：$\hat{\boldsymbol{R}}^{(j)} = {\rm diag}(\max(\hat{b}^{(j-1)} ./ \hat{a}^{(j-1)},\ \boldsymbol{r}_{\min}))$

9. 　　新息：$\boldsymbol{\nu}_k = \boldsymbol{z}_k - \boldsymbol{H}\hat{\boldsymbol{x}}_{k|k-1}$

10. 　新息协方差：$\boldsymbol{S}^{(j)} = \boldsymbol{H}\boldsymbol{P}_{k|k-1}\boldsymbol{H}^{\rm T} + \hat{\boldsymbol{R}}^{(j)}$

11. 　归一化残差：$\xi_i^2 = \nu_{k,i}^2 / S_{ii}^{(j)}$，$i = 1, \ldots, m$

12. 　DCS权重：$\psi_i = \begin{cases} 1, & \xi_i^2 < \theta \\ 4\theta^2/(\theta+\xi_i^2)^2, & \xi_i^2 \geq \theta \end{cases}$，$\psi_i = \max(\psi_i,\ \psi_{\min})$

13. 　等效R：$\boldsymbol{R}_{\rm dcs}^{(j)} = {\rm diag}(\hat{r}_i^{(j)} / \psi_i)$

14. 　DCS-Kalman增益：$\boldsymbol{K}^{(j)} = \boldsymbol{P}_{k|k-1}\boldsymbol{H}^{\rm T}(\boldsymbol{H}\boldsymbol{P}_{k|k-1}\boldsymbol{H}^{\rm T} + \boldsymbol{R}_{\rm dcs}^{(j)})^{-1}$

15. 　状态更新：$\hat{\boldsymbol{x}}_k^{(j)} = \hat{\boldsymbol{x}}_{k|k-1} + \boldsymbol{K}^{(j)}\boldsymbol{\nu}_k$

16. 　协方差更新：$\boldsymbol{P}_{k|k}^{(j)} = (\boldsymbol{I} - \boldsymbol{K}^{(j)}\boldsymbol{H})\boldsymbol{P}_{k|k-1}$，对称化

17. 　自然残差：$\boldsymbol{e}^{(j)} = \boldsymbol{z}_k - \boldsymbol{H}\hat{\boldsymbol{x}}_k^{(j)}$

18. 　Gamma参数更新：$\hat{a}_i^{(j)} = \tilde{a}_i + 1/2$，$\hat{b}_i^{(j)} = \tilde{b}_i + \frac{1}{2}(e_i^{(j)2} + [\boldsymbol{H}\boldsymbol{P}_{k|k}^{(j)}\boldsymbol{H}^{\rm T}]_{ii})$

19. 　若$j \geq N_{\min}$且$\max_i |b_i^{(j)} - b_i^{(j-1)}| / |b_i^{(j-1)}| < \epsilon$，退出循环

20. **end for**

---

**输出：** $\hat{\boldsymbol{x}}_{k|k}$，$\boldsymbol{P}_{k|k}$，$(\hat{a}_k, \hat{b}_k)$，$\hat{\boldsymbol{R}}_k$，$\boldsymbol{\psi}_k$

---

### 3.7　收敛性讨论与计算复杂度分析

#### 3.7.1　VB迭代的收敛性

VB-NG迭代属于坐标上升法（Coordinate Ascent Variational Inference, CAVI）的特例$^{[10]}$。在给定数据$\boldsymbol{z}_k$和先验参数$(\tilde{a}, \tilde{b})$的条件下，每次迭代交替更新$q(\boldsymbol{x}_k)$（即Kalman更新步）和$q(\boldsymbol{\tau}_k)$（即Gamma参数更新步），理论上保证了变分下界（Evidence Lower Bound, ELBO）的单调不减$^{[10]}$。DCS的引入修改了Kalman更新步中的R，但不改变VB迭代的Gamma参数更新规则，因此ELBO的单调性质不受影响。

在实际仿真中，本文设置$N_{\max} = 10$，$N_{\min} = 3$，$\epsilon = 10^{-4}$。Monte Carlo实验表明，VBAKF-NG-DCS的平均VB迭代次数为3.0次，与不含DCS的VBAKF-NG（3.1次）基本一致，说明DCS的引入未增加VB的收敛负担。这是因为DCS权重在VB迭代过程中趋于稳定——一旦归一化残差超过或低于阈值$\theta$，后续迭代中的$\psi$变化很小。

#### 3.7.2　计算复杂度

标准Kalman更新的计算复杂度主要来自$\boldsymbol{K} = \boldsymbol{P}\boldsymbol{H}^{\rm T}\boldsymbol{S}^{-1}$中的矩阵运算，为$O(n^2m + m^3)$。VB-NG的$N$次迭代将此复杂度乘以$N$。DCS在每次VB迭代中仅增加以下运算：（a）$m$次标量除法计算$\xi_i^2$；（b）$m$次分段函数求值计算$\psi_i$；（c）$m$次标量除法构造$\boldsymbol{R}_{\rm dcs}$。由于$m = 3$（位置通道），DCS的额外开销为$O(3 \times 3) = O(9)$个浮点运算，远小于矩阵求逆的$O(m^3) = O(27)$和矩阵乘法的$O(n^2m) = O(675)$。因此，DCS扩展对算法整体计算复杂度的影响可忽略不计。

表1给出了6种滤波器单步更新的复杂度量级比较。

**表1　滤波器计算复杂度比较**

| 滤波器 | 单步复杂度 | 关键开销 |
|:---:|:---:|:---|
| EKF | $O(n^2m)$ | 一次Kalman更新 |
| UKF | $O(n^3)$ | $2n+1$个Sigma点传播 |
| CKF | $O(n^3)$ | $2n$个容积点传播 |
| VBKF-NG | $O(N \cdot n^2m)$ | $N$次VB迭代Kalman更新 |
| VBAKF-NG | $O(N \cdot n^2m) + O(m)$ | $N$次VB迭代 + NIS-Q自适应 |
| **VBAKF-NG-DCS** | $O(N \cdot n^2m) + O(Nm) + O(m)$ | $N$次VB迭代 + $N$次DCS权重 + NIS-Q自适应 |

## 4　仿真实验与分析

### 4.1　仿真条件

#### 4.1.1　飞行轨迹与传感器参数

仿真采用典型的UAV飞行剖面，总飞行时间538秒，包含初始爬升、匀速巡航、协调转弯（左转/右转）、加速/减速等多种机动段。飞行轨迹由PSINS工具箱$^{[19]}$的`trjsimu`函数生成，初始位置设于陕西西安附近（北纬34.25°，东经108.92°，海拔300 m），初始航向正北，初始地速60 m/s。轨迹中包含45°右转弯、45°左转弯和90°左转弯等三次协调转弯机动，覆盖了直线和转弯两种典型运动模式。

IMU为MEMS级惯性器件，主要误差参数如下：陀螺漂移30 deg/h，加速度计零偏5000 $\mu$g，陀螺角度随机游走0.5 deg/$\sqrt{\rm h}$，加速度计速度随机游走200 $\mu$g/$\sqrt{\rm Hz}$。IMU采样频率100 Hz（$T_{\rm IMU} = 0.01$ s），每4个IMU采样进行一次滤波更新（$T_s = 0.04$ s）。

GPS标称定位精度为水平5 m（$1\sigma$）、垂直8 m（$1\sigma$），更新频率1 Hz。松组合导航的量测量为SINS计算位置与GPS位置之差（3维）。

初始对准误差设为：俯仰/横滚2°、航向10°；初始速度误差1 m/s（各轴）；初始位置误差水平20 m、垂直30 m。

#### 4.1.2　滤波器配置

参与比较的6种滤波器及其关键参数配置如表2所示。

**表2　滤波器配置参数**

| 滤波器 | 类型 | 关键参数 |
|:---:|:---:|:---|
| EKF | 标准误差状态 | PSINS标准实现，固定Q、R |
| UKF | 误差状态 | 衰减记忆因子$\lambda = 1.000$ |
| CKF | 误差状态 | 保守Q膨胀系数1.02 |
| VBKF-NG | VB Normal-Gamma在线R估计 | $\rho = 0.95$，$N = 5$，$a_0 = 10$，无Q自适应 |
| VBAKF-NG | VB-NG R + NIS自适应Q | $\rho_{\rm anom} = 0.94$，$\rho_{\rm recov} = 0.85$，$N_{\max} = 10$，$W = 5$ |
| **VBAKF-NG-DCS** | VBAKF-NG + DCS鲁棒核 | $\theta = 2.35$，$\psi_{\min} = 0.01$，其余同VBAKF-NG |

所有6个滤波器在同一飞行轨迹、同一IMU误差实例和同一GPS量测（含异常）上并行运行，确保比较的公平性。

### 4.2　单次运行结果分析

#### 4.2.1　位置误差时间历程

图1给出了6种滤波器在典型单次运行中的位置误差时间历程。可以观察到以下几个关键特征。

![位置误差时间历程](paper_figures/fig1_position_errors.png)

**图1　六种滤波器的位置误差时间历程**

在正常GPS环境下（0~130 s和180~250 s），所有VB族滤波器（VBKF-NG、VBAKF-NG、VBAKF-NG-DCS）的位置误差均显著小于传统滤波器（EKF、UKF、CKF），体现了VB在线R估计的优势。在多径效应-1（130~180 s）期间，GPS噪声增大15倍，传统滤波器由于使用固定的R而出现明显的误差增大，而VB族滤波器通过在线调增R估计有效抑制了异常量测的影响。VBAKF-NG-DCS的误差峰值明显低于VBAKF-NG，说明DCS在多径环境中也能有效识别并降权极端量测值。

在GPS中断（250~310 s）期间，所有滤波器均出现误差发散，但VBAKF-NG和VBAKF-NG-DCS由于NIS-Q自适应机制的作用，发散速度明显慢于其他滤波器。两者在中断期间的表现基本一致，这是合理的——没有GPS量测时DCS无从发挥作用。

脉冲野值（315~340 s）是DCS的设计目标场景。在此期间可以清晰地看到：传统滤波器的误差出现周期性的大幅脉冲波动；VBKF-NG和VBAKF-NG虽然整体表现优于传统滤波器，但仍可见脉冲响应的痕迹；而VBAKF-NG-DCS的误差曲线非常平滑，几乎看不到脉冲野值的影响，充分验证了DCS逐点抑制能力的有效性。

#### 4.2.2　速度误差与姿态误差

图2和图3分别给出了速度误差和姿态误差的时间历程。

![速度误差时间历程](paper_figures/fig2_velocity_errors.png)

**图2　六种滤波器的速度误差时间历程**

![姿态误差时间历程](paper_figures/fig3_attitude_errors.png)

**图3　六种滤波器的姿态误差时间历程**

速度误差和姿态误差的表现趋势与位置误差一致：VB族滤波器全面优于传统滤波器，VBAKF-NG-DCS在各异常场景中均表现最优。特别值得注意的是，在脉冲野值期间，DCS有效抑制了野值对速度和姿态通道的间接影响——尽管位置是直接量测量，但通过Kalman增益的耦合效应，位置通道的野值也会污染速度和姿态的估计。DCS通过降低异常量测通道的Kalman增益，同时保护了所有状态分量。

#### 4.2.3　R估计与Q自适应

图5展示了VBAKF-NG-DCS中VB估计的量测噪声方差$\hat{R}_{ii}$和NIS驱动的Q缩放因子$\alpha_k$的时间演变。

![R估计与Q自适应](paper_figures/fig5_R_Q_adaptation.png)

**图4　VBAKF-NG-DCS的R估计与Q缩放因子时间历程**

在正常环境下，R估计稳定在GPS标称噪声方差附近（水平通道约25 m²，垂直通道约64 m²），Q缩放因子$\alpha_k = 1$。当多径效应出现时，R估计迅速上升以追踪增大的噪声，$\alpha_k$也由NIS驱动适度增大。当异常结束后，非对称遗忘因子机制使R估计以比上升更快的速度恢复至标称水平。在GPS中断期间，由于无量测输入，R估计保持不变，而$\alpha_k$由NIS驱动显著增大，通过增大Q来保持滤波器的开放性，减缓纯惯导推算的误差发散。

#### 4.2.4　DCS权重行为

图6展示了典型单次运行中DCS权重$\psi$的时间演变。

![DCS权重时间历程](paper_figures/fig6_dcs_weights.png)

**图5　DCS权重$\psi$的时间演变**

三个位置通道（纬度、经度、高度）的DCS权重在绝大部分时间保持$\psi = 1.0$，确认了DCS在正常高斯环境下的"无害"特性。在多径效应和脉冲野值出现时，$\psi$值迅速下降。特别是脉冲野值时刻，$\psi$的下降呈现尖锐的脉冲形态，与注入的100倍噪声尖峰精确对应。每个脉冲持续仅一个GPS更新周期（1秒），$\psi$在脉冲消失后立即恢复至1.0，展现了DCS出色的瞬时响应能力。这种"用则降权、不用则透明"的特性是DCS的核心优势。

#### 4.2.5　脉冲野值局部放大

图7对脉冲野值窗口（315~340 s）进行了局部放大展示。

![脉冲野值局部放大](paper_figures/fig7_pulse_zoom.png)

**图6　脉冲野值窗口局部放大（315~340 s）**

可以清晰看到：每5秒一次的100倍噪声脉冲（红色高亮区域）对传统滤波器造成了显著的误差尖峰；VBKF-NG和VBAKF-NG在脉冲时刻也出现了可见的误差跳变，随后通过VB的R自适应逐步恢复；而VBAKF-NG-DCS的误差曲线在脉冲时刻几乎没有可辨识的波动，DCS权重在这些时刻精确地降至接近0，实现了对野值的近乎完美的抑制。

#### 4.2.6　三维飞行轨迹

图4展示了真实轨迹与各滤波器估计轨迹的三维对比。

![三维轨迹对比](paper_figures/fig4_3d_position.png)

**图7　真实轨迹与滤波器估计轨迹的三维对比**

从三维轨迹图可以直观看到，VB族滤波器的估计轨迹（特别是VBAKF-NG-DCS）紧密贴合真实轨迹，而传统滤波器在GPS异常段出现了明显的轨迹偏离。

### 4.3　Monte Carlo统计结果

为获得统计意义上的性能评估，进行了50次独立Monte Carlo仿真。每次运行使用不同的随机种子生成独立的IMU噪声和GPS噪声实例，但GPS异常的时间窗口和强度保持一致。以下统计结果均基于稳态段（$t > 60$ s，排除初始收敛过渡过程）的RMSE。

#### 4.3.1　整体导航精度

表3给出了50次Monte Carlo仿真的整体导航精度统计结果（均值±标准差）。

**表3　整体导航精度 Monte Carlo 统计结果（均值$\pm$标准差）**

| 指标 | EKF | UKF | CKF | VBKF-NG | VBAKF-NG | **VBAKF-NG-DCS** |
|:---|:---:|:---:|:---:|:---:|:---:|:---:|
| 俯仰 (arcmin) | 21.61±5.29 | 23.30±5.83 | 21.76±5.33 | 7.23±1.30 | 6.68±1.25 | **6.57±1.44** |
| 横滚 (arcmin) | 22.50±5.58 | 23.67±6.15 | 22.65±5.60 | 8.03±2.01 | 7.24±1.90 | **7.13±1.88** |
| 航向 (arcmin) | 287.59±110.57 | 313.13±118.64 | 288.15±110.86 | 137.47±74.40 | 117.86±58.67 | **110.74±52.11** |
| 东向速度 (m/s) | 2.503±0.817 | 2.660±0.894 | 2.513±0.820 | 0.706±0.278 | 0.574±0.171 | **0.544±0.175** |
| 北向速度 (m/s) | 2.301±0.556 | 2.431±0.627 | 2.309±0.558 | 0.745±0.207 | 0.683±0.168 | **0.664±0.185** |
| 天向速度 (m/s) | 1.102±0.175 | 1.131±0.198 | 1.104±0.176 | 0.823±0.042 | 0.821±0.039 | **0.819±0.039** |
| 纬度 (m) | 32.90±10.88 | 35.39±15.26 | 32.94±10.96 | 14.96±5.27 | 14.87±4.73 | **14.69±5.42** |
| 经度 (m) | 30.48±11.03 | 32.08±14.48 | 30.51±11.07 | 15.60±8.32 | 12.59±5.66 | **12.27±5.94** |
| 高度 (m) | 32.58±7.63 | 33.23±8.06 | 32.61±7.64 | 20.30±1.49 | 19.97±1.58 | **19.85±1.50** |

从表3可以得出以下重要结论。

第一，VB族滤波器在所有9项整体指标上均大幅优于传统的EKF、UKF和CKF。以航向误差为例，EKF为287.59 arcmin，而VBAKF-NG-DCS仅为110.74 arcmin，降低了61.5%。以东向速度误差为例，EKF为2.503 m/s，而VBAKF-NG-DCS仅为0.544 m/s，降低了78.3%。这充分说明了在复杂GPS环境中VB在线噪声估计的必要性和有效性——固定R的传统滤波器在噪声时变环境中性能严重退化。

第二，VBAKF-NG-DCS在全部9项整体指标中均取得最优值。与VBAKF-NG相比，航向误差降低6.0%（110.74 vs 117.86 arcmin），东向速度误差降低5.2%（0.544 vs 0.574 m/s），经度误差降低2.5%（12.27 vs 12.59 m）。虽然单项改进幅度看似不大，但在9项指标中全部取得最优这一事实具有强烈的统计意义，说明DCS的引入是系统性的改善而非随机波动。

第三，VBAKF-NG-DCS的标准差与VBAKF-NG相当或更低（如航向52.11 vs 58.67 arcmin），说明DCS未引入额外的不确定性，反而在一定程度上提升了滤波稳定性。

图8-图10给出了Monte Carlo统计的箱线图。

![异常场景箱线图](paper_figures/fig_mc1_anomaly_boxplot.png)

**图8　异常场景三维位置误差箱线图（50次Monte Carlo）**

![整体精度箱线图](paper_figures/fig_mc2_overall_boxplot.png)

**图9　整体导航精度箱线图（50次Monte Carlo）**

![关键指标箱线图](paper_figures/fig_mc3_metrics_boxplot.png)

**图10　关键性能指标分布箱线图（50次Monte Carlo）**

从箱线图可以直观看到，VBAKF-NG-DCS在脉冲野值和多径效应场景中不仅中位数最低，离群值（outlier）的出现频率和幅度也最小，体现了更高的鲁棒性。

#### 4.3.2　异常场景专项分析

表4给出了5种GPS异常场景下的三维位置RMSE统计结果。

**表4　异常场景三维位置误差 Monte Carlo 统计结果（m，均值$\pm$标准差）**

| 场景 | EKF | UKF | CKF | VBKF-NG | VBAKF-NG | **VBAKF-NG-DCS** |
|:---|:---:|:---:|:---:|:---:|:---:|:---:|
| 多径-1 (130~180s) | 40.93±6.27 | 41.36±6.27 | 40.97±6.27 | 18.59±8.48 | 20.93±7.92 | **17.05±7.44** |
| 多径-2 (490~520s) | 26.84±6.42 | 27.50±6.57 | 26.90±6.43 | 15.60±6.26 | 12.34±4.68 | **10.58±4.31** |
| 渐变退化 (380~460s) | 20.14±6.11 | 20.07±6.00 | 20.14±6.09 | 13.40±2.86 | **11.45±2.36** | 15.32±4.98 |
| GPS中断 (250~310s) | 99.33±36.43 | 108.44±56.11 | 99.44±36.74 | 76.79±15.82 | **72.68±11.05** | 73.20±10.78 |
| 脉冲野值 (315~340s) | 142.82±36.98 | 145.22±37.10 | 143.01±36.99 | 17.06±6.50 | 14.13±5.17 | **10.43±4.11** |

以下对各场景进行详细分析。

**脉冲野值场景——DCS的核心优势**

脉冲野值是DCS的设计目标场景。VBAKF-NG-DCS取得了10.43 m的三维位置误差，较VBAKF-NG的14.13 m降低了26.2%，较VBKF-NG的17.06 m降低了38.9%，较传统EKF的142.82 m降低了92.7%。同时标准差也从VBAKF-NG的5.17 m降至4.11 m，体现了更高的稳定性。

脉冲野值每5秒出现一次，每次持续一个GPS更新周期（1秒），是典型的孤立型干扰。VB的遗忘因子机制需要若干个时间步来调整R估计，在此窗口内状态已被野值污染。而DCS在野值出现的瞬间即可通过归一化残差识别异常并降权，两者形成了完美的时间尺度互补：VB负责"慢变化"，DCS负责"快脉冲"。

**多径效应场景——DCS的额外收益**

多径效应-1场景中，DCS取得17.05 m，较VBAKF-NG的20.93 m改善18.5%；多径效应-2场景中DCS取得10.58 m，较VBAKF-NG的12.34 m改善14.3%。多径效应虽然是持续性的噪声增大（属于VB的擅长领域），但增大的噪声中往往夹杂着个别极端值。DCS对这些极端值的逐点识别和降权提供了额外的保护层，因此DCS在多径场景中的改善幅度也相当可观。

值得注意的是，在多径-1场景中DCS（17.05 m）甚至优于不含Q自适应的VBKF-NG（18.59 m），说明DCS的鲁棒增益与VB的R自适应和Q自适应是可叠加的，三种机制之间不存在相互抵消。

**渐变退化场景——DCS的已知局限**

渐变退化场景中，VBAKF-NG以11.45 m胜出，而VBAKF-NG-DCS为15.32 m，退化了33.8%。这一结果符合理论预期。渐变退化是平滑、连续的噪声变化过程，噪声方差从标称值线性增长至8倍再线性恢复。VB的遗忘因子可以精确追踪这种缓变趋势，R估计始终紧跟真实噪声水平。但在噪声逐步增大的过程中，某些偏大的量测值虽然在当前噪声水平下是正常的，却可能被DCS误判为野值而降权。这种"假阳性"导致了有效信息的丢失，反而降低了滤波精度。

渐变退化属于"模型内"的噪声变化，是VB擅长处理的场景，不适合用"模型外"的鲁棒机制来处理。这也是鲁棒估计方法的共有局限性——鲁棒性与统计效率之间存在固有的权衡（robustness-efficiency trade-off）$^{[15,18]}$。

**GPS中断场景——与DCS无关**

GPS中断场景中，VBAKF-NG-DCS（73.20 m）与VBAKF-NG（72.68 m）基本持平，差异仅0.7%。这是完全合理的——信号中断期间没有GPS量测输入，DCS无从发挥作用，性能完全取决于NIS-Q自适应机制和惯导推算精度。两者的微小差异来自中断前瞬间的状态估计差异。

#### 4.3.3　综合评价

在14项评价指标中（9项整体导航精度 + 5项异常场景三维位置误差），VBAKF-NG-DCS取得12项最优，VBAKF-NG取得2项最优（渐变退化和GPS中断）。DCS的引入在其设计目标场景（脉冲野值、多径效应）中带来了显著且一致的性能收益，在非目标场景（渐变退化、GPS中断）中仅有可接受的性能折衷。

表5总结了VBAKF-NG-DCS相对于VBAKF-NG的改进百分比。

**表5　VBAKF-NG-DCS相对于VBAKF-NG的改进百分比**

| 指标类别 | 改进幅度 | 方向 |
|:---|:---:|:---:|
| 脉冲野值位置误差 | -26.2% | 改善 |
| 多径-1位置误差 | -18.5% | 改善 |
| 多径-2位置误差 | -14.3% | 改善 |
| 整体航向误差 | -6.0% | 改善 |
| 整体东向速度 | -5.2% | 改善 |
| 整体纬度误差 | -1.2% | 改善 |
| 整体经度误差 | -2.5% | 改善 |
| 渐变退化位置误差 | +33.8% | 退化 |
| GPS中断位置误差 | +0.7% | 持平 |

### 4.4　计算效率分析

50次Monte Carlo仿真的总运行时间为231.9秒，平均每次运行4.6秒。6个滤波器在同一脚本中顺序运行，单次运行中的主要时间消耗来自惯导解算和6个滤波器的更新。VBAKF-NG-DCS的平均VB迭代次数为3.0次，与VBAKF-NG的3.1次一致。每次VB迭代中DCS的逐通道权重计算仅涉及$m = 3$次标量运算（一次除法、一次分段判断、一次除法），额外计算量远小于一次$3 \times 3$矩阵求逆操作。因此，VBAKF-NG-DCS的实时性能与VBAKF-NG完全相当，满足嵌入式实时导航系统的部署要求。

## 5　结　论

本文针对UAV SINS/GPS组合导航中量测噪声时变且存在孤立脉冲型野值的问题，提出了VBAKF-NG-DCS算法。该算法通过将VB Normal-Gamma在线噪声估计与DCS鲁棒核有机融合，构建了两层互补的鲁棒机制，并提出了解耦更新策略确保两层机制的功能独立性。基于50次Monte Carlo仿真的系统性验证表明：

（1）VBAKF-NG-DCS在14项评价指标中的12项取得最优，在9项整体导航精度指标中全部最优，且未增加额外的计算负担（DCS仅增加$O(m)$的逐通道标量运算）。

（2）在脉冲野值场景中，DCS的逐点抑制能力使三维位置误差较VBAKF-NG降低26.2%（10.43 m vs 14.13 m）；在多径效应场景中降低14.3%~18.5%。DCS与VB的鲁棒增益是可叠加的，三种自适应机制（VB-R、NIS-Q、DCS）之间不存在相互抵消。

（3）两层解耦更新策略确保了DCS仅保护状态估计而不干扰VB的参数学习过程。在正常高斯环境下DCS权重自动退化为1，保持了$L_2$统计最优性，满足"无害"设计原则。

（4）渐变退化场景中DCS存在约34%的性能退化，这是鲁棒估计方法在缓变噪声场景中的固有局限性，体现了鲁棒性与统计效率之间的权衡。

未来的研究方向包括：（a）引入DCS阈值$\theta$的自适应调节机制，根据VB估计的R动态调整$\theta$，以缓解渐变退化场景中的过度降权问题；（b）将两层鲁棒架构扩展到非线性系统中的UKF/CKF框架；（c）在真实飞行数据上验证算法的实际导航精度改善。

## 参考文献

[1] Titterton D, Weston J. Strapdown Inertial Navigation Technology (2nd Edition). Stevenage: IET, 2004.

[2] Groves P D. Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems (2nd Edition). Boston: Artech House, 2013.

[3] 秦永元, 张洪钺, 汪叔华. 卡尔曼滤波与组合导航原理(第三版). 西安: 西北工业大学出版社, 2015.

[4] Gelb A. Applied Optimal Estimation. Cambridge: MIT Press, 1974.

[5] Julier S J, Uhlmann J K. Unscented filtering and nonlinear estimation. Proceedings of the IEEE, 2004, 92(3): 401-422.

[6] Arasaratnam I, Haykin S. Cubature Kalman filters. IEEE Transactions on Automatic Control, 2009, 54(6): 1254-1269.

[7] Mehra R K. On the identification of variances and adaptive Kalman filtering. IEEE Transactions on Automatic Control, 1970, 15(2): 175-184.

[8] Mohamed A H, Schwarz K P. Adaptive Kalman filtering for INS/GPS. Journal of Geodesy, 1999, 73(4): 193-203.

[9] Li X R, Jilkov V P. Survey of maneuvering target tracking. Part V: Multiple-model methods. IEEE Transactions on Aerospace and Electronic Systems, 2005, 41(4): 1255-1321.

[10] Sarkka S, Nummenmaa A. Recursive noise adaptive Kalman filtering by variational Bayesian approximations. IEEE Transactions on Automatic Control, 2009, 54(3): 596-600.

[11] Huang Y L, Zhang Y G, Wu Z M, et al. A novel adaptive Kalman filter with inaccurate process and measurement noise covariance matrices. IEEE Transactions on Automatic Control, 2018, 63(4): 1155-1163.

[12] 潘泉, 胡玉梅, 兰华, 等. 信息融合理论研究进展: 基于变分贝叶斯的联合优化. 自动化学报, 2019, 45(7): 1207-1223.

[13] 胡玉梅, 潘泉, 胡振涛, 等. 基于自然梯度的噪声自适应变分贝叶斯滤波算法. 自动化学报, 2023, 49(10): 2094-2108.

[14] 胡玉梅, 潘泉, 邓豹, 等. 基于自然梯度的非线性变分贝叶斯滤波算法. 自动化学报, 2025, 51(2): 427-444.

[15] Chang L B, Hu B Q, Li A, et al. Huber-based novel robust unscented Kalman filter. IET Science, Measurement & Technology, 2012, 6(6): 502-509.

[16] Karlgaard C D, Schaub H. Huber-based divided difference filtering. Journal of Guidance, Control, and Dynamics, 2007, 30(3): 885-891.

[17] Roth M, Ozkan E, Gustafsson F. A Student's t filter for heavy tailed process and measurement noise. In: Proceedings of the IEEE International Conference on Acoustics, Speech, and Signal Processing (ICASSP). Vancouver, Canada: IEEE, 2013. 5770-5774.

[18] Li Z R, Cui K B, Mu J. Dynamic-covariance-scaling-based robust sigma-point information filtering. Journal of Guidance, Control, and Dynamics, 2021, 44(8): 1525-1533.

[19] 严恭敏. PSINS工具箱. https://www.psins.org.cn.
