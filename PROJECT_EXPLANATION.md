# Physics-Informed Koopman Operator (PIKO) 项目详解

## 1. 项目简介 (Introduction)

本项目旨在解决非线性连续体机器人（Continuum Robot）的数据驱动控制问题。传统的 Koopman 算子方法虽然能够将非线性系统提升为线性系统，从而利用线性控制理论（如 MPC），但通常需要大量的实验数据来训练。

**PIKO (Physics-Informed Koopman Operator)** 通过引入已知物理模型（Physical Prior）作为先验知识，结合数据驱动的修正项，显著降低了对实验数据的需求，并提高了模型的泛化能力。本项目主要针对由人工肌肉（Pneumatic Artificial Muscles, PAMs）驱动的连续体机器人，利用静态 Cosserat 杆理论作为物理先验。

---

## 2. 数学原理 (Mathematical Principles)

### 2.1 Koopman 算子理论

对于一个非线性离散动力系统：
$$ x_{k+1} = F(x_k, u_k) $$
其中 $x_k \in \mathbb{R}^n$ 是状态，$u_k \in \mathbb{R}^m$ 是控制输入。

Koopman 算子理论的核心思想是将状态空间提升到一个更高维（甚至无限维）的函数空间。定义一组观测函数（Observables） $\psi: \mathbb{R}^n \to \mathbb{R}^N$。Koopman 算子 $\mathcal{K}$ 是一个无限维线性算子，它描述了观测函数随时间的演化：
$$ \psi(x_{k+1}) = \mathcal{K} \psi(x_k) $$

在实际应用中，我们通过有限维近似来截断这个算子，得到一个矩阵 $K \in \mathbb{R}^{N \times N}$。为了包含控制输入，我们使用 **EDMDc (Extended Dynamic Mode Decomposition with Control)**。

### 2.2 EDMDc (扩展动态模态分解与控制)

EDMDc 假设系统的演化可以写成如下线性形式：
$$ z_{k+1} = A z_k + B u_k $$
其中 $z_k = \psi(x_k)$ 是提升后的状态。

目标是找到矩阵 $A$ 和 $B$，使得预测误差最小化：
$$ \min_{A, B} \sum_{k} \| z_{k+1} - (A z_k + B u_k) \|_2^2 + \lambda \| [A, B] \|_F^2 $$

---

## 3. 物理约束与算子分裂 (Physics Constraints & Operator Splitting) - **核心分析**

本项目的核心创新在于如何将物理约束（Physics Constraints）加入到 Koopman 算子中。代码中实现了两种主要方法：**加法修正 (Additive Correction)** 和 **Strang 分裂 (Strang Splitting)**。

### 3.1 物理先验模型 (Physics Prior)

假设系统的动力学由两部分组成：
$$ \dot{x} = f(x, u) + g(x, u) $$
*   $f(x, u)$: **已知物理部分**（Known Physics）。在本项目中，这通常对应于 Cosserat 杆模型的静态解或简化动力学模型。
*   $g(x, u)$: **未知数据部分**（Unknown Data/Residual）。这部分包含摩擦、迟滞、非线性阻尼等难以建模的项。

### 3.2 方法一：加法修正 (Physics-Informed EDMDc / PI-EDMDc)

这种方法对应代码中的 `pi_edmdc.py` 和 `dpi_edmdc.py`。
它的核心思想是先计算已知物理部分的演化，然后学习一个修正项来补偿物理模型与真实数据之间的误差。

**步骤：**
1.  **物理演化 (Physics Evolution):**
    利用已知 PDE/ODE $\dot{x} = f(x, u)$，我们可以计算其对应的线性演化算子 $K_{phy}$。
    对于连续时间系统，如果 $f(x)$ 是线性的或通过泰勒展开线性化，我们可以得到：
    $$ K_{phy} = \exp(A_{phy} \Delta t) $$
    其中 $A_{phy}$ 是物理模型在观测空间中的投影矩阵。代码中通过最小二乘法拟合 $\dot{\psi}(x) \approx A_{phy} \psi(x)$ 来获得。

2.  **残差学习 (Residual Learning):**
    真实系统的演化为 $z_{k+1}$。我们定义残差为真实值与物理预测值的差：
    $$ \text{Residual} = z_{k+1} - K_{phy} z_k $$
    然后，我们学习一个控制矩阵 $K_{data}$ (或 $B$) 来拟合这个残差：
    $$ \text{Residual} \approx K_{data} [z_k, u_k] $$
    或者简化为 $B u_k$。

3.  **最终模型:**
    $$ z_{k+1} = K_{phy} z_k + K_{data} \text{features}(x_k, u_k) $$
    这种形式保证了当数据缺乏时，模型退化为已知的物理模型 $K_{phy}$，从而保证了物理一致性。

### 3.3 方法二：Strang 分裂 (Strang Splitting PI-EDMDc / SS-PI-EDMDc)

这种方法对应代码中的 `ss_pi_edmdc.py`。
它基于算子分裂理论（Operator Splitting），特别是 Strang Splitting，将总演化算子 $\mathcal{K}$ 分解为物理算子 $\mathcal{K}_1$ 和数据算子 $\mathcal{K}_2$ 的组合。

**原理：**
如果系统演化算子为 $\mathcal{K} = e^{(L_f + L_g)t}$，根据 Strang Splitting 公式：
$$ e^{(L_f + L_g)\Delta t} \approx e^{L_f \frac{\Delta t}{2}} e^{L_g \Delta t} e^{L_f \frac{\Delta t}{2}} $$
在离散形式下，我们近似为：
$$ \mathcal{K} \approx \mathcal{K}_1 \mathcal{K}_2 \mathcal{K}_1 $$
其中：
*   $\mathcal{K}_1$: 对应已知物理部分 $f(x, u)$ 的半步演化算子。
*   $\mathcal{K}_2$: 对应未知部分 $g(x, u)$ 的演化算子。

**训练步骤：**

1.  **训练 $\mathcal{K}_1$ (Physics Step):**
    *   使用数值积分器（如 Euler 或 RK4）模拟已知方程 $\dot{x} = f(x, u)$，生成由于纯物理作用产生的“虚拟”数据对 $(X_2, Y_2)$。
    *   利用这些数据训练线性算子 $K_1$，使得 $Y_2 \approx K_1 X_2$。这里 $K_1$ 捕捉了物理模型的特性。

2.  **训练 $\mathcal{K}_2$ (Data Correction Step):**
    *   使用真实实验数据 $(X_1, Y_1)$。
    *   我们希望 $Y_1 \approx K_1 K_2 K_1 X_1$。
    *   为了求解 $K_2$，我们将数据变换到“中间”空间：
        $$ \text{Input: } \tilde{X} = K_1 X_1 $$
        $$ \text{Target: } \tilde{Y} = K_1^{-1} Y_1 $$
    *   然后通过最小二乘法（或 Lasso/Ridge 回归）训练 $K_2$，使得 $\tilde{Y} \approx K_2 \tilde{X}$。

3.  **预测:**
    最终的预测步骤为：
    $$ z_{k+1} = K_1 (K_2 (K_1 z_k)) $$

**物理约束的体现：**
Strang 分裂强制模型的结构必须包含物理演化层 $K_1$。这意味着模型预测的基准是物理定律，而数据驱动层 $K_2$ 仅仅是在物理层之间进行修正。这比单纯的加法修正更深层次地嵌入了物理约束。

---

## 4. 物理模型详解 (Physics Model Details)

本项目使用的具体物理模型是 **Cosserat 杆理论 (Cosserat Rod Theory)**。

### 4.1 几何描述
连续体机器人被建模为一根细长的弹性杆。其状态由中心线位置 $p(s) \in \mathbb{R}^3$ 和截面姿态 $R(s) \in SO(3)$ 描述，其中 $s \in [0, L]$ 是弧长参数。

### 4.2 运动学方程
$$ \frac{d p}{d s} = R v, \quad \frac{d R}{d s} = R \hat{u} $$
其中 $v(s)$ 是线应变（Linear Strain），$u(s)$ 是角应变（Angular Strain/Curvature）。

### 4.3 力平衡方程 (Cosserat Equations)
根据动量守恒和角动量守恒，杆内部力 $n(s)$ 和力矩 $m(s)$ 满足：
$$ \frac{d n}{d s} + f_{ext} = 0, \quad \frac{d m}{d s} + \frac{d p}{d s} \times n + l_{ext} = 0 $$
结合本构方程（Constitutive Laws）：
$$ n = K_{se} (v - v^*), \quad m = K_{bt} (u - u^*) $$
其中 $K_{se}, K_{bt}$ 分别为剪切/拉伸刚度和弯曲/扭转刚度矩阵。

### 4.4 求解方法 (Shooting Method)
在 `Simulation/MuscleDrivenV2.py` 中，这是一个两点边值问题 (BVP)。
*   一端固定（$s=0$）：$p(0) = 0, R(0) = I$。
*   另一端自由或受力（$s=L$）：$n(L) = F_{tip}, m(L) = M_{tip}$。
*   通过 **Shooting Method (打靶法)**，迭代猜测初始应变或未知边界条件，直到满足末端边界条件。

### 4.5 肌肉模型
肌肉产生的压力 $P$ 被转化为分布力矩或改变杆的参考应变 $u^*, v^*$。代码中通过计算肌肉长度变化和压力产生的张力 $\tau$，将其作为外力 $f_{ext}, l_{ext}$ 施加在杆上。

---

## 5. 控制原理 (Control Principles)

一旦我们通过 PI-EDMDc 获得了准确的线性预测模型：
$$ z_{k+1} = A z_k + B u_k $$
我们就可以设计 **模型预测控制器 (MPC)**。

### 5.1 优化问题 formulation
在每个时刻 $t$，MPC 求解以下凸优化问题（QP）：

$$
\begin{aligned}
\min_{U} \quad & \sum_{k=0}^{H-1} \left( (z_{t+k} - z_{ref})^T Q (z_{t+k} - z_{ref}) + u_{t+k}^T R u_{t+k} \right) + (z_{t+H} - z_{ref})^T P (z_{t+H} - z_{ref}) \\
\text{s.t.} \quad & z_{t+k+1} = A z_{t+k} + B u_{t+k} \\
& u_{min} \le u_{t+k} \le u_{max} \quad (\text{物理输入约束，如压力限制}) \\
& z_{t} = \psi(x_{current})
\end{aligned}
$$

*   $H$: 预测时域 (Horizon)。
*   $Q, R$: 状态权重和控制权重矩阵。
*   $z_{ref}$: 目标状态（在特征空间中）。

由于 Koopman 算子将非线性动力学转化为线性形式，原本非凸的非线性 MPC 问题转化为了标准的 **二次规划 (Quadratic Programming, QP)** 问题，可以实现毫秒级的实时求解。
