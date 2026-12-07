# MuJoCo 约束和求解

> 来源：`多体动力学开源库-mujoco-理论算法整理 (已自动恢复).docx`（外部同步盘，不入 git）
> 姊妹篇：[`mujoco-theory-1-铰接体动力学.md`](mujoco-theory-1-铰接体动力学.md)
> 阅读顺序：建议先读 theory-1，再读本篇。执行器模型见本篇 **§3**。

## 1. 符号说明

| 符号 | 含义 |
|------|------|
| $J$, $\dot{J}$ | 约束 Jacobian 及其时间导数 |
| $R$, $a_{ref}$ | 约束阻抗对角阵、参考约束加速度 |
| solref, solimp | MuJoCo 约束求解参数（时间常数/阻尼比或刚度/阻尼） |
| $H$, $M$ | 广义质量矩阵（[theory-1 §6](mujoco-theory-1-铰接体动力学.md) CRBA） |
| $u_i$ / `ctrl` | 执行器控制输入（用户或策略给定） |
| $w_i$ / `act` | 执行器激活状态（有内部动力学时） |
| $p_k$ / `actuator_force` | 传动空间标量输出力 |
| $l_k$ / `actuator_length` | 传动标量长度 $l_k(q)$ |
| $\nabla l_k$ / `actuator_moment` | 长度对 $q$ 的梯度，即力臂（稀疏存储） |


## 2. 约束建模
无约束动力学方程：

$$M(q,t)\ddot{q} = Q(q,\dot{q},t),$$

无约束加速度$a$定义为：

$$\ddot{q} = M^{- 1}Q \equiv \alpha(q,\dot{q},t)$$

加速度级约束方程：

$$A(q,\dot{q},t)\ddot{q} = b(q,\dot{q},t)$$

引入$\ddot{r} = M^{\frac{1}{2}}\ddot{q}$，$AM^{- \frac{1}{2}}M^{\frac{1}{2}}\ddot{q} = b$

注意这里隐含$M^{- \frac{1}{2}}M^{\frac{1}{2}} = I$，这成立吗？

对于对称正定矩阵$M$，$M^{\frac{1}{2}}$表示其平方根，$M^{\frac{1}{2}}$必定存在、唯一、且同样是对称正定矩阵

$M^{- \frac{1}{2}}$表示其平方根的逆$\left( M^{\frac{1}{2}} \right)^{- 1}$
，在对称正定条件下，自然也是存在唯一的

将$AM^{- \frac{1}{2}}M^{\frac{1}{2}}\ddot{q} = b$视为Ax=b(x是$M^{\frac{1}{2}}\ddot{q}$)，可以写出通解：

$$\ddot{r} = (AM^{- \frac{1}{2}})^{+}b + Ry$$

其中：$R = I - (AM^{- \frac{1}{2}})^{+}(AM^{- \frac{1}{2}})$

$$M^{\frac{1}{2}}\ddot{q} = (AM^{- \frac{1}{2}})^{+}b + \left( I - \left( AM^{- \frac{1}{2}} \right)^{+}\left( AM^{- \frac{1}{2}} \right) \right)y$$

高斯最小拘束原理可以写为：

$$G = \ddot{q}$$

### 2.1. 经典约束建模和约束抑制
一般的约束方程$C = 0$，可以写出速度级和加速度级的约束方程：

$$C(q) = 0$$

$$\dot{C}(q) = Jv = 0$$

$$\ddot{C}(q) = J\dot{v} + \dot{J}v = 0$$

它们在数学上并不完全等效。

对于带约束的多体系统动力学系统建模，先考虑高斯最小拘束原理："**任何时刻，受约束系统的真实加速度，是所有可能加速度（即满足该时刻约束条件的加速度）中，使"拘束函数"（Constraint
Function）取最小值的那一个**"，而这里的拘束函数是"**约束力导致的系统加速度的惯性加权平方**"。

高斯最小拘束原理表示为一个优化问题（铰接多体系统广义坐标表达）：

$$\dot{v} = \arg\min_{x}\left. \parallel x - M^{- 1}\tau \right.\parallel_{M}^{2}$$

$$\text{subject to }Jx + \dot{J}v = 0$$

高斯最小拘束原理等效于（带约束的）多体系统拉格朗日方程，形式为：

$$M\dot{v} - \tau + J^{T}\lambda = 0$$

$$Jx + \dot{J}v = 0$$

这是增广法的标准系统方程。

为了在积分求解中抑制约束违约，保持解的稳定，一种办法是（见《计算动力学》）给加速度级约束方程引入反馈控制项，变为：

$$\dot{\omega} + B\omega + Kr = 0$$

$B\omega + Kr$是约束控制项，引入参考加速度$a_{ref} = - B\omega - Kr$（这正是mujoco文档中所述定义，要求$B > 0$，$K > 0$），写为

$$\dot{\omega} - a_{ref} = 0$$

我们考虑这个带$a_{ref}$的约束方程，如果约束时刻满足，$- B\omega - Kr = 0$，那与原始约束方程一致，控制项不起效；如果约束不满足，控制项$a_{ref} = - B\omega - Kr$使得数值解在精确解附近震荡，如果满足临界阻尼关系，数值解总能达到稳定。

那么高斯最小拘束原理表征的优化问题变为

$$\dot{v} = \arg\min_{x}\left. \parallel x - M^{- 1}\tau \right.\parallel_{M}^{2}$$

$$\text{subject to }\dot{\omega} - a_{ref} = 0$$

注意：1
mujoco文档中的优化问题约束为$J\dot{v} = a_{ref}$，与这里有轻微差别（猜测是少写了一项，不过对于一些约束，如关节限位，确实也满足$\dot{J}v = 0$，但毕竟mujoco后面的对偶问题动力学方程是有这一项的）；2
在约束方程中引入$a_{ref} = - B\omega - Kr$，不仅有保持约束的数值意义，也有表征铰约束界面处的接触刚度和阻尼的物理意义，毕竟现实中不存在约束完全满足的铰。

这个优化对应的动力学方程为：

$$M\dot{v} = \tau + J^{T}\lambda$$

$$\text{ }\dot{\omega} = a_{ref}$$

此处详细推导见子节。

##### 2.1.1. 从高斯最小拘束原理出发，推导经典约束建模动力学方程， 
从优化问题可以推导出等效的动力学方程。过程如下。

优化问题：

$$\begin{aligned}
 & \min_{x}\left. \parallel x - M^{- 1}\tau \right.\parallel_{M}^{2} \\
 & s.t.\dot{\omega} - a_{ref} = 0
\end{aligned}$$

这里$||$负号表示加权范数，$\left. \parallel a \right.\parallel_{B}^{2} = a^{T}Ba$

优化问题展开，这里添加了一个系数$1/2$（是为了求导方便，不影响结果），即为：

$$\begin{aligned}
 & \min_{x}\frac{1}{2}(x - M^{- 1}\tau)^{T}M(x - M^{- 1}\tau) \\
 & s.t.\dot{\omega} - a_{ref} = 0
\end{aligned}$$

应用拉氏乘子法处理该约束优化问题，引入​**​拉格朗日乘子向量 *λ*​**​，并构造拉格朗日函数$L(x,\lambda)$，

$$L(x,\lambda) = \frac{1}{2}(x - M^{- 1}\tau)^{T}M(x - M^{- 1}\tau) + \lambda^{T}(\dot{\omega} - a_{ref})$$

**驻点条件要求L的导数为0，**对优化变量x求导，

$$\frac{\partial L}{\partial x} = \left( x - M^{- 1}\tau \right)^{T}M + \lambda^{T}J = 0$$

$$M\left( x - M^{- 1}\tau \right) + J^{T}\lambda = 0$$

$$Mx - \tau + J^{T}\lambda = 0$$

这即为动力学方程。

对优化变量$\lambda$求导：

$$\frac{\partial L}{\partial\lambda} = \dot{\omega} - a_{ref} = 0$$

即为约束方程

$$\dot{\omega} - a_{ref} = 0$$

组集成方程组：

$$M\dot{v} = \tau + J^{T}\lambda$$

$$\dot{\omega} = a_{ref}$$

$$Mx - \tau + J^{T}\lambda = 0$$

$$\dot{\omega} - a_{ref} = 0$$

### 2.2. Mujoco的软化约束建模
Mujoco对优化问题引入软化条件，其优化问题修改为：

$$\left( \dot{v},\dot{\omega} \right) = \arg\min_{(x,y)}\left. \parallel x - M^{- 1}(\tau - c) \right.\parallel_{M}^{2} + \left. \parallel y - a_{ref} \right.\parallel_{R^{- 1}}^{Huber(\eta)}$$

$$\text{subject to }J_{\mathcal{E}}x_{\mathcal{E}} - y_{\mathcal{E}} = 0,J_{\mathcal{F}}x_{\mathcal{F}} - y_{\mathcal{F}} = 0,J_{\mathcal{C}}x_{\mathcal{C}} - y_{\mathcal{C}} \in \mathcal{K}^{*}$$

这里的软化是通过引入对角阵$R > 0$。

对于无摩擦问题，$Huber(\eta)$条件设定$\eta = + \infty$，与二次条件等效，优化问题为

$$\left( \dot{v},\dot{\omega} \right) = \arg\min_{(x,y)}\left. \parallel x - M^{- 1}(\tau - c) \right.\parallel_{M}^{2} + \left. \parallel y - a_{ref} \right.\parallel_{R^{- 1}}^{2}$$

$$\text{subject to }J_{\mathcal{E}}x_{\mathcal{E}} - y_{\mathcal{E}} = 0,J_{\mathcal{F}}x_{\mathcal{F}} - y_{\mathcal{F}} = 0,J_{\mathcal{C}}x_{\mathcal{C}} - y_{\mathcal{C}} \in \mathcal{K}^{*}$$

此时对应的动力学方程为(推导过程见小节)：

$$\begin{aligned}
M\dot{v} + c & = \tau + J^{T}f \\
\dot{\omega} & = a_{ref} - Rf
\end{aligned}$$

可见与经典方程的区别在于在约束方程中添加了软化项$Rf$

Mujoco文档中还紧凑表达为

$$\widetilde{M}\dot{\widetilde{v}} + \widetilde{c} = \widetilde{\tau} + {\widetilde{J}}^{T}f$$

$$\begin{aligned}
 & \widetilde{q} = \left[ \begin{array}{r}
q \\
z
\end{array} \right], & & \widetilde{v} = \left[ \begin{array}{r}
v \\
\omega
\end{array} \right], & & \widetilde{c} = \left[ \begin{array}{r}
c \\
0
\end{array} \right], \\
 & \widetilde{\tau} = \left[ \begin{array}{r}
\tau \\
R^{- 1}a_{ref}
\end{array} \right], & & \widetilde{M} = \begin{bmatrix}
M & 0 \\
0 & R^{- 1}
\end{bmatrix}, & & \widetilde{J} = \begin{bmatrix}
J & - I
\end{bmatrix}
\end{aligned}$$

其实都是一样的。

##### 2.2.1. 从软化约束的优化问题，推导软化约束的动力学方程
Mujoco的软化约束的优化问题为：

$$\left( \dot{v},\dot{\omega} \right) = \arg\min_{(x,y)}\left. \parallel x - M^{- 1}(\tau - c) \right.\parallel_{M}^{2} + \left. \parallel y - a_{ref} \right.\parallel_{R^{- 1}}^{Huber(\eta)}$$

$$\text{subject to }J_{\mathcal{E}}x_{\mathcal{E}} - y_{\mathcal{E}} = 0,J_{\mathcal{F}}x_{\mathcal{F}} - y_{\mathcal{F}} = 0,J_{\mathcal{C}}x_{\mathcal{C}} - y_{\mathcal{C}} \in \mathcal{K}^{*}$$

不考虑摩擦，只考虑一个标准的二次惩罚形式。那么将所有约束统一写作$Jx - y = 0$。再给目标函数添加系数$1/2$（后续便于求导，不影响结果），于是问题简化为：

$$\min_{(x,y)}\left( \frac{1}{2} \parallel x - M^{- 1}(\tau - c) \parallel_{M}^{2} + \frac{1}{2} \parallel y - a_{ref} \parallel_{R^{- 1}}^{2} \right)$$

$$subject\ to\ Jx - y = 0$$

引入拉氏乘子$\lambda$，构造拉格朗日函数：

$$L(x,y,f) = \frac{1}{2} \parallel x - M^{- 1}(\tau - c) \parallel_{M}^{2} + \frac{1}{2} \parallel y - a_{ref} \parallel_{R^{- 1}}^{2} + \lambda^{T}(Jx - y)$$

根据驻点条件，对x求偏导为0：

$$\frac{\partial L}{\partial x} = \left( x - M^{- 1}(\tau - c) \right)^{T}M + \lambda^{T}J = 0$$

$$M\left( x - M^{- 1}(\tau - c) \right) + J^{T}\lambda = 0$$

$$Mx - \tau + c + J^{T}\lambda = 0$$

注意到$x$就是最优加速度$\dot{v}$ ，所以这就是动力学方程：

$$M\dot{v} - \tau + c + J^{T}\lambda = 0$$

再对$y$求偏导为0：

$$\frac{\partial L}{\partial y} = \frac{1}{2}\frac{\partial \parallel y - a_{ref} \parallel_{R^{- 1}}^{2}}{\partial y} + \frac{\partial( - \lambda^{T}y)}{\partial y} = \left( y - a_{ref} \right)^{T}R^{- 1} - \lambda^{T} = 0$$

$$R^{- 1}\left( y - a_{ref} \right) - \lambda = 0$$

$$y = a_{ref} + R\lambda$$

注意到$y$就是最优的$\dot{w}$ ，所以：

$$\dot{w} = a_{ref} + R\lambda$$

这段说明，按照其文档中的优化问题描述，能得到动力学方程的形式是：

$$M\dot{v} - \tau + c + J^{T}\lambda = 0$$

$$\dot{w} = a_{ref} + R\lambda$$

注意到这里与mojoco文档的描述稍有不同，对比mujoco文档中的$\dot{w} = a_{ref} - Rf$，可知mujoco文档中的$f$与此处的$\lambda$正好差一个负号，$f = - \lambda$，写为$f$的形式为:

$$M\dot{v} - \tau + c - J^{T}f = 0$$

$$\dot{w} = a_{ref} - Rf$$

这就与mujoco文档完全一致了

进一步写出reduce形式的方程：

$$\left\{ \begin{array}{r}
M\dot{v} - \tau + c + J^{T}\lambda = 0 \\
\dot{w} = a_{ref} + R\lambda
\end{array} \right.$$

$$\left\{ \begin{array}{r}
M\dot{v} - \tau + c + J^{T}\lambda = 0 \\
R^{- 1}(\dot{w} - a_{ref}) = \lambda
\end{array} \right.$$

$$M\dot{v} - \tau + c + J^{T}R^{- 1}(\dot{w} - a_{ref}) = 0$$

用$f$描述的式子推导也会得到一样的结果。

### 2.3. Mujoco的软化约束建模的reduced形式
文档中提出对于软化约束的优化问题，可以将约束条件代入得到无约束优化问题。

从原始问题 (7) 出发，但暂时忽略 Huber 损失，使用标准的 L2
范数以简化推导，并将约束条件统一写为$J\dot{v} - \dot{\omega} = 0$，那么优化问题写为

$$\left( \dot{v},\dot{\omega} \right) = \arg\min_{(x,y)}\left. \parallel x - M^{- 1}(\tau - c) \right.\parallel_{M}^{2} + \left. \parallel y - a_{ref} \right.\parallel_{R^{- 1}}^{2}$$

$$s.t.Jx - y = 0$$

将约束条件代入优化目标函数，得到无约束优化问题

$$\dot{v} = arg\min_{x}\left. \parallel x - M^{- 1}(\tau - c) \right.\parallel_{M}^{2} + {\parallel Jx - a_{ref} \parallel}_{R^{- 1}}^{2}$$

Mujoco文档中写为

$$\dot{v} = arg\min_{x}\left. \parallel x - M^{- 1}(\tau - c) \right.\parallel_{M}^{2} + s\left( Jx - a_{ref} \right)$$

其中$s()$是一个函数，在不考虑摩擦约束时有

$$s(Jx - a_{ref}) = \parallel Jx - a_{ref} \parallel_{R^{- 1}}^{2}$$

此时，该无约束优化问题对应的系统动力学方程为：

$$M\dot{v} + c = \tau - J^{T}\nabla s\left( J\dot{v} - a_{ref} \right)$$

参考s的形式，即为

$$M\dot{v} + c = \tau - J^{T}R^{- 1}\left( J\dot{v} - a_{ref} \right)$$

其中有$\nabla s\left( J\dot{v} - a_{ref} \right) = \left( J\dot{v} - a_{ref} \right)^{T}R^{- 1}$，注意其是尺寸为$1 \times n_{c}$的行向量(s是个标量，求导自变量为$n_{c} \times 1$)

注意1：从无约束优化问题推导也能得到这个动力学方程吗？推导过程如下。

##### 2.3.1. 从无约束优化问题，推导软化的reduce的约束动力学方程
*无约束优化问题：*

$$\dot{v} = arg\min_{x}\left. \parallel x - M^{- 1}(\tau - c) \right.\parallel_{M}^{2} + s\left( Jx - a_{ref} \right)$$

目标函数应满足$\frac{\partial f}{\partial x} = 0$，则：

$$\frac{\partial f}{\partial x} = \left( x - M^{- 1}(\tau - c) \right)^{T}M + \nabla s\left( J\dot{v} - a_{ref} \right)J = 0$$

注意这里使用矩阵求导分子布局及其对应的链式法则。转置得到：

$$M\left( x - M^{- 1}(\tau - c) \right) + J^{T}\left( \nabla s\left( J\dot{v} - a_{ref} \right) \right)^{T} = 0$$

$$Mx - (\tau - c) + J^{T}\left( \nabla s\left( J\dot{v} - a_{ref} \right) \right)^{T} = 0$$

注意这里的形式与mujoco的文档中的形式，在$\nabla s$上差了一个转置

带入s和$\nabla s$的具体形式，则

*无约束优化问题为：*

$$\dot{v} = arg\min_{x}\left. \parallel x - M^{- 1}(\tau - c) \right.\parallel_{M}^{2} + {\parallel Jx - a_{ref} \parallel}_{R^{- 1}}^{2}$$

相应的动力学方程为

$$M\dot{v} - (\tau - c) + J^{T}R^{- 1}\left( J\dot{v} - a_{ref} \right) = 0$$

##### 2.3.2. 从软化约束动力学方程，推导软化的reduce的约束动力学方程
软化约束动力学方程：

$$\begin{aligned}
M\dot{v} + c & = \tau + J^{T}f \\
\dot{\omega} & = a_{ref} - Rf
\end{aligned}$$

对约束方程，有：

$$Rf = a_{ref} - \dot{\omega}$$

$$f = R^{- 1}(a_{ref} - \dot{\omega})$$

回代：

$$M\dot{v} + c = \tau + J^{T}R^{- 1}(a_{ref} - \dot{\omega})$$

$$M\dot{v} + c - \tau + J^{T}R^{- 1}(\dot{\omega} - a_{ref}) = 0$$

### 2.4. 原始优化问题的对偶优化问题：
Mujoco文档中列写的对偶优化问题：

$$f = \arg\min_{\lambda}\frac{1}{2}\lambda^{T}(A + R)\lambda + \lambda^{T}\left( a_{0} - a_{ref} \right)$$

$$\text{subject to }\lambda \in \Omega$$

其中$A = JM^{- 1}J^{T}$，$a_{0} = JM^{- 1}(\tau - c) + \dot{J}v$

如果取求导为0条件：$\frac{\partial f}{\partial\lambda} = 0$

$$\frac{\partial f}{\partial\lambda} = \lambda^{T}(A + R) + \left( a_{0} - a_{ref} \right)^{T} = 0$$

$$(A + R)\lambda + \left( a_{0} - a_{ref} \right) = 0$$

代入$A$和$a_{0}$，为

$$\left( JM^{- 1}J^{T} + R \right)\lambda + JM^{- 1}(\tau - c) + \dot{J}v - a_{ref} = 0$$

这应该就是对应的动力学方程。注意：原始问题的动力学方程是关于广义坐标空间下的广义力列写的，而对偶问题的动力学方程是关于约束空间的广义加速度列写的。

这个方程应该与原始问题reduce形式等效，推导如下

$$JM^{- 1}M\dot{v} + JM^{- 1}(c - \tau) + JM^{- 1}J^{T}R^{- 1}(\dot{\omega} - a_{ref}) = 0$$

$$J\dot{v} + JM^{- 1}(c - \tau) + JM^{- 1}J^{T}R^{- 1}(\dot{\omega} - a_{ref}) = 0$$

$$- J\dot{v} + JM^{- 1}(\tau - c) + JM^{- 1}J^{T}R^{- 1}(a_{ref} - \dot{\omega}) = 0$$

令$\lambda = R^{- 1}(a_{ref} - \dot{\omega})$

$$JM^{- 1}J^{T}\lambda + JM^{- 1}(\tau - c) - J\dot{v} = 0$$

其中，欲使得动力学方程等效，$J\dot{v}$应满足

$$- J\dot{v} = \dot{J}v - a_{ref} + R\lambda$$

$$a_{ref} = J\dot{v} + \dot{J}v + R\lambda$$

Which make total
sence，这正是原始约束方程$a_{ref} = J\dot{v} + \dot{J}v$的基础上叠加与约束力相关的软化项$R\lambda$

### 2.5. Mujoco约束建模方程总结（添加Jdt项）

下文各式中的 $\tau$ 表示**不含 bias 力 $c$** 的广义主动力。MuJoCo 实现中对应 `qfrc_smooth` 所汇总的 passive、applied、actuator 项（$c$ 单独为 `qfrc_bias`）；执行器如何产生 $\tau_{\text{actuator}}$ 见 **§3**。

经典的带反馈控制的约束问题：

$$\dot{v} = \arg\min_{x}\left. \parallel x - M^{- 1}\tau \right.\parallel_{M}^{2}$$

$$\text{subject to }\dot{\omega} = a_{ref}$$

对应的动力学方程

$$\begin{aligned}
M\dot{v} + c & = \tau + J^{T}f \\
\dot{\omega} & = a_{ref}
\end{aligned}$$

$a_{ref}$是反馈控制项。

Mujoco的软化约束问题：

$$\begin{aligned}
M\dot{v} + c & = \tau + J^{T}f \\
\dot{\omega} & = a_{ref} - Rf
\end{aligned}$$

软化约束问题的reduce格式：

使用$f = R^{- 1}(a_{ref} - \dot{\omega})$

$$M\dot{v} + c = \tau - J^{T}R^{- 1}\left( J\dot{v} + \dot{J}v - a_{ref} \right)$$

软化约束问题的对偶问题（广义力等式改为约束加速度等式）：

$$f = (A + R)^{- 1}(a_{ref} - a_{0})$$

代入两个变量得到：

$$\left( JM^{- 1}J^{T} + R \right)\lambda + JM^{- 1}(\tau - c) + \dot{J}v - a_{ref} = 0$$

这个方程应该与原始问题reduce形式等效，推导如下

$$JM^{- 1}M\dot{v} + JM^{- 1}(c - \tau) + JM^{- 1}J^{T}R^{- 1}(\dot{\omega} - a_{ref}) = 0$$

$$J\dot{v} + JM^{- 1}(c - \tau) + JM^{- 1}J^{T}R^{- 1}(\dot{\omega} - a_{ref}) = 0$$

$$- J\dot{v} + JM^{- 1}(\tau - c) + JM^{- 1}J^{T}R^{- 1}(a_{ref} - \dot{\omega}) = 0$$

令$\lambda = R^{- 1}(a_{ref} - \dot{\omega})$

$$JM^{- 1}J^{T}\lambda + JM^{- 1}(\tau - c) - J\dot{v} = 0$$

引入$a_{ref} = J\dot{v} + \dot{J}v + R\lambda$

$$\left( JM^{- 1}J^{T} + R \right)\lambda + JM^{- 1}(\tau - c) + \dot{J}v - a_{ref} = 0$$

这个式子是对的

Note：看代码，mujoco里面似乎真没计算$\dot{J}v$项。。。

+----------------------------------+---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------+-------------------------------------------------------------------------------------------+
| 动力学模型                       | 对应的优化问题                                                                                                                                                                                                | 对应的动力学方程                                                                          |
+==================================+===============================================================================================================================================================================================================+===========================================================================================+
| 标准约束系统动力学               | $$\dot{v} = \arg\min_{x}\left. \parallel x - M^{- 1}\tau \right.\parallel_{M}^{2}$$                                                                                                               | $$M\dot{v} - \tau + J^{T}\lambda = 0$$                                                    |
|                                  |                                                                                                                                                                                                               |                                                                                           |
|                                  | $$\text{subject to }Jx + \dot{J}v = 0$$                                                                                                                                                                       | $$Jx + \dot{J}v = 0$$                                                                     |
+----------------------------------+---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------+-------------------------------------------------------------------------------------------+
| 带反馈控制的约束系统动力学       | $$\dot{v} = \arg\min_{x}\left. \parallel x - M^{- 1}\tau \right.\parallel_{M}^{2}$$                                                                                                               | $$\begin{aligned} M\dot{v} + c & = \tau + J^{T}f \\ \dot{\omega} & = a_{ref} \end{aligned}$$ |
|                                  | $$\text{subject to }\dot{\omega} = a_{ref}$$                                                                                                                                                                  |                                                                                           |
+----------------------------------+---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------+-------------------------------------------------------------------------------------------+
| Mujoco的软化约束系统动力学       | $$\left( \dot{v},\dot{\omega} \right) = \arg\min_{(x,y)}\left. \parallel x - M^{- 1}(\tau - c) \right.\parallel_{M}^{2} + \left. \parallel y - a_{ref} \right.\parallel_{R^{- 1}}^{Huber(\eta)}$$ | $$M\dot{v} - \tau + c - J^{T}f = 0$$                                                      |
|                                  |                                                                                                                                                                                                               |                                                                                           |
|                                  | $$\text{subject to }J_{\mathcal{E}}x_{\mathcal{E}} - y_{\mathcal{E}} = 0,J_{\mathcal{F}}x_{\mathcal{F}} - y_{\mathcal{F}} = 0,J_{\mathcal{C}}x_{\mathcal{C}} - y_{\mathcal{C}} \in \mathcal{K}^{*}$$          | $$\dot{w} = a_{ref} - Rf$$                                                                |
+----------------------------------+---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------+-------------------------------------------------------------------------------------------+
| Mujoco的软化约束系统的reduce形式 | $$\dot{v} = arg\min_{x}\left. \parallel x - M^{- 1}(\tau - c) \right.\parallel_{M}^{2} + {\parallel Jx - a_{ref} \parallel}_{R^{- 1}}^{2}$$                                                       | $$M\dot{v} + c - \tau + J^{T}R^{- 1}(\dot{\omega} - a_{ref}) = 0$$                        |
+----------------------------------+---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------+-------------------------------------------------------------------------------------------+
| Mujoco软化约束系统的对偶问题形式 | $$f = \arg\min_{\lambda}\frac{1}{2}\lambda^{T}(A + R)\lambda + \lambda^{T}\left( a_{0} - a_{ref} \right)$$                                                                                        | $$\left( JM^{- 1}J^{T} + R \right)\lambda + JM^{- 1}(\tau - c) + \dot{J}v - a_{ref} = 0$$ |
|                                  |                                                                                                                                                                                                               |                                                                                           |
|                                  | $$\text{subject to }\lambda \in \Omega$$                                                                                                                                                                      |                                                                                           |
+----------------------------------+---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------+-------------------------------------------------------------------------------------------+

### 2.6. Mujoco中对R的软化效应的解释，以及R的计算
##### 2.6.1. 1 R矩阵软化约束效果，从加速度插值的角度理解
Mujoco文档中通过给出约束加速度的形式，可以对R的软化效应做出一个直观的解释。

对对偶问题对应的动力学方程

$$(A + R)\lambda + \left( a_{0} - a_{ref} \right) = 0$$

引入约束关系$a_{ref} = J\dot{v} + \dot{J}v + R\lambda$

$$(A + R)\lambda + a_{0} - (J\dot{v} + \dot{J}v + R\lambda) = 0$$

$$A\lambda + a_{0} - (J\dot{v} + \dot{J}v) = 0$$

$$a_{1} = J\dot{v} + \dot{J}v = a_{0} + A\lambda$$

再对对偶问题的动力学方程，两端同乘$(A + R)^{- 1}$并移项：

$$\lambda = (A + R)^{- 1}(a_{ref} - a_{0})$$

所以有

$$a_{1} = J\dot{v} + \dot{J}v = a_{0} + A\lambda = a_{0} + A(A + R)^{- 1}\left( a_{ref} - a_{0} \right) = a_{0} + A(A + R)^{- 1}a_{ref} - A(A + R)^{- 1}a_{0} = A(A + R)^{- 1}a_{ref} + (A + R)(A + R)^{- 1}a_{0} - A(A + R)^{- 1}a_{0} = A(A + R)^{- 1}a_{ref} + R(A + R)^{- 1}a_{0}$$

该式表明，$a_{1}$为$a_{ref}$与$a_{0}$之间的插值（矩阵意义上的）。

​**​R的大小决定了插值的权重​**​：

- 如果 R → 0（对角线元素接近0），则 a₁ →
  a_ref。这意味着约束是"​**​硬​**​"的，系统必须尽力满足参考加速度。

- 如果 R → ∞（对角线元素很大），则 a₁ →
  a₀。这意味着约束非常"​**​软​**​"甚至无效，系统行为几乎像没有约束一样。

- 通过调节 R，你可以在​**​完全硬​**​和​**​完全软​**​之间​**​平滑地过渡​**​。

##### 2.6.2. 2 R矩阵软化约束效果，从约束力的角度理解
另外，从对偶问题的动力学方程

$$\left( JM^{- 1}J^{T} + R \right)\lambda + JM^{- 1}(\tau - c) + \dot{J}v - a_{ref} = 0$$

也很好理解R的效果：

- 如果 R → 0，则方程接近原始对偶问题方程，没有进一步软化。

- 如果 R →
  ∞，则约束力$\lambda$可以无限接近0，这意味着约束非常"​**​软​**​"甚至无效，系统行为几乎像没有约束一样。

- 如果 R
  →A，则方程中约束力$\lambda$的系数加倍，意味着约束力软化为原来的一半。

##### 2.6.3. 3 R矩阵的计算，A与d
回顾R矩阵的物理意义，$\dot{\omega} = a_{ref} - Rf$，该式表明$Rf$是一个加速度相关量，所以$R$是一个与逆惯性$M^{- 1}$有关的量，同时$Rf$这个加速度是表达在约束空间下的，那约束空间下的逆惯性就是$A = JM^{- 1}J^{T}$，所以R矩阵与A有关，实际mujoco计算R，是令R等于A的对角近似$\widehat{A}$的缩放，R是一个对角阵：

$$R_{ii} = \frac{\left( 1\mathbf{-}di \right)}{di}\ {\widehat{A}}^{ii}$$

MuJoCo 使用初始姿态下各
body、关节、肌腱的"末端效应器惯性"来预先计算这个近似值。​**​为什么不用真正的 A？​**​
1.因为文档说了，为了效率（在正/逆动力学中避免计算 A以及它的逆）；2.
保证R是对角的，由此简化求逆，或许还有其他好处；3.
**稳定​**​： Â是常量，由它计算的 R的行为是稳定和可预测的，不会因姿态的微小变化而产生数值波动。

如果$A$碰巧是对角的，且对角近似$\widehat{A}$正好等于$A$，可以写出解耦的加速度插值关系：

$$a_{1,i} = d_{i}a_{ref,i} + (1 - d_{i})a_{0,i}$$

注意这只是一种近似理解，因以上两条基本都不成立。

**这里的d​**​：​**​阻抗参数​**​。它是一个矢量，每个约束对应一个值，范围在 (0,
1)之间。$\frac{\left( 1\mathbf{-}di \right)}{di}$为对$A$的缩放系数，

- d接近
  ​**​0​**​：$\frac{\left( 1\mathbf{-}di \right)}{di}$接近无穷大，$R_{ii} \rightarrow \ \infty$，表示**低阻抗​**​，对应​**​无限软约束​**​。

- d接近
  ​**​1​**​：$\frac{\left( 1\mathbf{-}di \right)}{di}$接近0，$R_{ii} \rightarrow \ 0$，表示​**​低阻抗​**​，对应​**​硬约束（不具备软化效应）**。

- d接近
  ​**​0.5​**​：$\frac{\left( 1\mathbf{-}di \right)}{di}$接近1，$R_{ii} \rightarrow \ \ {\widehat{A}}^{ii} \approx A^{ii}$，表示​中阻抗，约束**软化一半**。

​**​**

##### 2.6.4. 4 R矩阵的计算，Ahat
那么对角近似$\widehat{A}$如何计算呢？仿真时间迭代之前，在模型的参考配置（**qpos0**）下计算一些逆惯性近似量，后续约束涉及到相关量则直接取用。

###### 2.6.4.1. 刚体逆惯性body_invweight0：
逐body循环计算：

**1先计算inverse joint inertia: A = J\*inv(M)\*J。**

此处J分为平动和旋转部分，平动部分为每个body的质心位置对关节自由度的雅可比，
$J_{t} = \frac{\partial com}{\partial q}\$，尺寸为$(3 \times nv)$；旋转部分为体的全局旋转伪坐标对关节自由度的雅可比，$J_{r} = \frac{\partial\pi}{\partial q}$，这里$\partial\pi$是一个微小的旋转向量（参考全局系），$J$的两部分可以分别引用线速度和角速度递归关系计算。那么J为：

$$J = \left[ \begin{array}{r}
\ J_{t} \\
\ J_{r}
\end{array} \right] = \left[ \begin{array}{r}
\begin{matrix}
0 & S_{k(i)_{1}}^{P} & 0 & S_{k(i)_{2}}^{P} & \ldots & 0 & \ldots & S_{k(i)_{end - 1}}^{P} & 0 & S_{k(i)_{end}}^{P} & 0
\end{matrix} \\
\begin{matrix}
0 & S_{k(i)_{1}}^{r} & 0 & S_{k(i)_{2}}^{r} & \ldots & 0 & \ldots & S_{k(i)_{end - 1}}^{r} & 0 & S_{k(i)_{end}}^{r} & 0
\end{matrix}
\end{array} \right]$$

其尺寸为$(6 \times nv)$，注意这里的平动部分$S_{k(i)}^{P}$是参考体质心位置计算的。

那么对每个体可以计算出$A = JM^{- 1}J^{T}$，尺寸$6 \times 6$

**2 继续计算单个体的body_invweight0**

对$A$，分平动/旋转取对角元平均，计算平动对角均值为$a_{t} = \frac{\left( A_{11} + A_{22} + A_{33} \right)}{3}$，和旋转对角均值为$a_{r} = \frac{\left( A_{44} + A_{55} + A_{66} \right)}{3}$，$a_{t}$和$a_{r}$就构成该体的**body_invweight0**

最终得到所有体的**body_invweight0，**尺寸为$nbody \times 2$:

$$\mathbf{body\_ invweight0 =}\left[ \begin{array}{r}
\begin{matrix}
a_{t}^{1} & a_{t}^{2} & \ldots & a_{t}^{nbody}
\end{matrix} \\
\begin{matrix}
a_{r}^{1} & a_{r}^{2} & \ldots & a_{r}^{nbody}
\end{matrix}
\end{array} \right]$$

###### 2.6.4.2. 自由度逆惯性dof_invweight0：
先计算inverse joint inertia: A = J\*inv(M)\*J\'，

逐joint循环，这里的J对每一个joint，尺寸均为$6 \times nv$，其中joint对应的自由度为1，其余为0，若为6自由度mJJNT_FREE，J=

$$\begin{matrix}
0 & \ldots & 1 & 0 & 0 & 0 & 0 & 0 & \ldots & 0 \\
0 & \ldots & 0 & 1 & 0 & 0 & 0 & 0 & \ldots & 0 \\
0 & \ldots & 0 & 0 & 1 & 0 & 0 & 0 & \ldots & 0 \\
0 & \ldots & 0 & 0 & 0 & 1 & 0 & 0 & \ldots & 0 \\
0 & \ldots & 0 & 0 & 0 & 0 & 1 & 0 & \ldots & 0 \\
0 & \ldots & 0 & 0 & 0 & 0 & 0 & 1 & \ldots & 0
\end{matrix}$$

若为1自由度，J=

$$\begin{matrix}
0 & \ldots & 1 & 0 & 0 & 0 & 0 & 0 & \ldots & 0 \\
0 & \ldots & 0 & 0 & 0 & 0 & 0 & 0 & \ldots & 0 \\
0 & \ldots & 0 & 0 & 0 & 0 & 0 & 0 & \ldots & 0 \\
0 & \ldots & 0 & 0 & 0 & 0 & 0 & 0 & \ldots & 0 \\
0 & \ldots & 0 & 0 & 0 & 0 & 0 & 0 & \ldots & 0 \\
0 & \ldots & 0 & 0 & 0 & 0 & 0 & 0 & \ldots & 0
\end{matrix}$$

那么，$A = JM^{- 1}J^{T}$就相当于取$M^{- 1}$的对应joint自由度的对角元：

$$A = \begin{bmatrix}
M_{ii}^{- 1} & 0 & 0 & 0 & 0 & 0 \\
0 & M_{(i + 1)(i + 1)}^{- 1} & 0 & 0 & 0 & 0 \\
0 & 0 & M_{(i + 2)(i + 2)}^{- 1} & 0 & 0 & 0 \\
0 & 0 & 0 & M_{(i + 3)(i + 3)}^{- 1} & 0 & 0 \\
0 & 0 & 0 & 0 & M_{(i + 4)(i + 4)}^{- 1} & 0 \\
0 & 0 & 0 & 0 & 0 & M_{(i + 5)(i + 5)}^{- 1}
\end{bmatrix}$$

继续计算dof_invweight0，是分joint、分平动/旋转对对角元进行平均

$$dof_{invweight0(单个6自由度joint对应的块)} = \left[ \begin{array}{r}
\frac{M_{ii}^{- 1} + M_{(i + 1)(i + 1)}^{- 1} + M_{(i + 2)(i + 2)}^{- 1}}{3} \\
\frac{M_{ii}^{- 1} + M_{(i + 1)(i + 1)}^{- 1} + M_{(i + 2)(i + 2)}^{- 1}}{3} \\
\frac{M_{ii}^{- 1} + M_{(i + 1)(i + 1)}^{- 1} + M_{(i + 2)(i + 2)}^{- 1}}{3} \\
\frac{M_{(i + 3)(i + 3)}^{- 1} + M_{(i + 4)(i + 4)}^{- 1} + M_{(i + 5)(i + 5)}^{- 1}}{3} \\
\frac{M_{(i + 3)(i + 3)}^{- 1} + M_{(i + 4)(i + 4)}^{- 1} + M_{(i + 5)(i + 5)}^{- 1}}{3} \\
\frac{M_{(i + 3)(i + 3)}^{- 1} + M_{(i + 4)(i + 4)}^{- 1} + M_{(i + 5)(i + 5)}^{- 1}}{3}
\end{array} \right]$$

###### 2.6.4.3. 针对约束的逆惯性
约束中如果显含自由度，则使用dof_invweight0。

对于关节限位约束

直接取dof_invweight0的关节自由度对应的块，即为对应自由度的$\widehat{A}$的对角元。比如对于某个3自由度的ball
joint：

$$\widehat{A} = \left[ \begin{matrix}
 \ddots & \ldots & \ldots & \ldots & 0 \\
 \vdots & \frac{M_{ii}^{- 1} + M_{(i + 1)(i + 1)}^{- 1} + M_{(i + 2)(i + 2)}^{- 1}}{3} & 0 & 0 & 0 \\
0 & 0 & \frac{M_{ii}^{- 1} + M_{(i + 1)(i + 1)}^{- 1} + M_{(i + 2)(i + 2)}^{- 1}}{3} & 0 & 0 \\
0 & 0 & 0 & \frac{M_{ii}^{- 1} + M_{(i + 1)(i + 1)}^{- 1} + M_{(i + 2)(i + 2)}^{- 1}}{3} & 0 \\
0 & \ldots & \ldots & \ldots & \ldots
\end{matrix}\  \right]$$

对于joint等式约束，取dof_invweight0内对应的2个关节自由度的$a$的和。

对于connect和weld等式约束，取body_invweight0

### 2.7. 结合动力学方程对Mujoco中$\mathbf{a}_{\mathbf{ref}}$的控制效果的分析
考虑软化约束的reduce形式

  -----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------
  Mujoco的软化约束系统的reduce形式   $$\dot{v} = arg\min_{x}\left. \parallel x - M^{- 1}(\tau - c) \right.\parallel_{M}^{2} + {\parallel Jx - a_{ref} \parallel}_{R^{- 1}}^{2}$$   $$M\dot{v} + c - \tau + J^{T}R^{- 1}(\dot{\omega} - a_{ref}) = 0$$
  ---------------------------------- --------------------------------------------------------------------------------------------------------------------------------------------------------- --------------------------------------------------------------------

  -----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------

动力学方程为：

$$M\dot{v} + c - \tau + J^{T}R^{- 1}(\dot{\omega} - a_{ref}) = 0$$

考虑其耗散项，显然的，这里只有$a_{ref}$中有与速度有关的耗散项

### 2.8. 约束涉及的求解参数
主要参考mujoco文档的Modeling/Solver parameters部分。

从动力学方程：

$$M\dot{v} + c = \tau - J^{T}R^{- 1}\left( J\dot{v} + \dot{J}v - a_{ref} \right)$$

其中，$R_{ii} = \frac{\left( 1\mathbf{-}di \right)}{di}\ {\widehat{A}}^{ii}$，$a_{ref} = - B\omega - Kr$

方程中约束涉及的求解参数为$B$，$K$和R，控制了约束的行为。

Mujoco中的计算使得$R$是对角的，阻尼阵和刚度阵B、K也都是对角的，对每个约束使用用户设置的独立的参数（或默认值）计算的d、b和k。这里可以回顾之前的近似插值式来理解：

$$a_{1,i} = d_{i}a_{ref,i} + (1 - d_{i})a_{0,i}$$

对单个约束，则有

$$a_{1} + d \cdot (bv + kr) = (1 - d) \cdot a_{0}$$

后面的问题是如何给出$d$、b、和k的值。

##### 2.8.1. 阻抗d：
定义在区间 (0, 1)（内部实现中限定于 \[0.0001, 0.9999\]）。

MJCF 模型中，**每个约束的阻抗d通过对应约束的参数solimp**(solver
impedance)**属性​​设置, solimp它**是一个定义 d的五参数向量：(d₀, d_width,
width, midpoint,
power)，构造出一个函数**d(r)，**​**​**让d随约束违反量 r而动态变化。d(r)是一个关于 \|r\|的平滑
S 形函数，其形状由solimp控制：

- ​**​d₀​**​: r = 0（接触边界）时的阻抗值。

- ​**​d_width​**​: r = width时的阻抗值。

- ​**​width​**​: r从0变化到width，对应d从 d₀变化到 d_width。

- ​**​midpoint​**​: 定义函数拐点的位置（\[0,
  1\]），即变化最快的点。0.5表示对称变化。

- ​**​power​**​:
  定义多项式函数次数（？？）（≥1）。1为线性，值越大越接近阶跃函数。

![](mujoco-dynamics.assets/image7.png)

**常数阻抗模式：​**​若 d_width ==
d₀，则阻抗 d为常数，恒等于 d₀。这是一种简化情况，适用于大多数关节约束。

###### 2.8.1.1. 默认值
默认为0.9，0.95，0.001，0.5，2

##### 2.8.2. 阻尼b和刚度k
用户不直接设置 k和 b，而是通过 $solref = (a,b)$属性间接定义它们。solref提供两种格式，程序内根据输入值的符号自动判断。

**1 正数格式：(solref=\"timeconst dampratio\")​,**

如果输入的2个数均为正数，solref被解释为solref=\"timeconst
dampratio\"，这两参数的含义为：

- **​​timeconst(时间常数)​​：系统对扰动做出响应并趋于稳定的​​特征时间​​。值越小，响应越快，约束越"硬"。**

- **​​dampratio(阻尼比)​​：系统趋于稳定的​​方式​​。**

  - **= 1：临界阻尼（最快无超调地稳定）**

  - **\< 1：欠阻尼（会围绕平衡点振荡发散）**

  - **\> 1：过阻尼（缓慢无振荡地稳定）**

然后据此计算k和b：

$$b = \frac{2}{d_{width} \cdot timeconst}$$

$$k = \frac{d(r)}{d_{width}^{2} \cdot {timeconst}^{2} \cdot {dampratio}^{2}}$$

Note​​：MuJoCo 默认 (flag@refsafe=true) 强制要求 timeconst \> 2 \*
timestep，以防止数值不稳定。

**优点​​：**​​行为一致​​。同一组 solref设置对不同质量的物体能产生相似的动态响应，无需手动重新调参。

**2 负数格式： (solref=\"-stiffness -damping\")​**

如果输入的2个数均为负数，solref被解释为solref=\"-stiffness
-damping\"，得到两个正数stiffness和damping。[它们的量纲？？？]{.mark}

据此可以计算b和k：

$$\begin{array}{r}
b = \frac{damping}{d_{width}} \\
k = \frac{stiffness \cdot d(r)}{d_{width}^{2}}
\end{array}$$

- **优点**：

**1.**允许实现正数格式难以达到的效果，例如​**​完全弹性碰撞​**​（通过设置 damping
= 0）。

2.**系统辨识​**​：需要让仿真模型高精度匹配真实世界物理数据时，可直接拟合 stiffness和 damping参数。

- ​**​缺点​**​：参数效果与物体质量密切相关，为不同质量的物体寻找合适的参数需要大量手动调整。

###### 2.8.2.1. \"timeconst dampratio\"与\"stiffness damping\"的关系
$$b = \frac{2}{d_{width} \cdot timeconst} = \frac{damping}{d_{width}}$$

$$k = \frac{d(r)}{d_{width}^{2} \cdot {timeconst}^{2} \cdot {dampratio}^{2}} = \frac{stiffness \cdot d(r)}{d_{width}^{2}}$$

得到：

$$damping = \frac{2}{timeconst}$$

$$stiffness = \frac{1}{{timeconst}^{2} \cdot {dampratio}^{2}}$$

反向表达：

$$timeconst = \frac{2}{damping}$$

$$\frac{damping}{2\sqrt{stiffness}} = dampratio$$

###### 2.8.2.2. 默认值
默认为**\"timeconst
dampratio\"=**0.02，1，对应的$damping = \frac{2}{timeconst} = 100$，对应的$stiffness = \frac{1}{timeconst^{2} \bullet dampratio^{2}} = 2500$

如果\"timeconst dampratio\"=0.01,1，则对应的$damping = \frac{2}{timeconst} = 200$，对应的$stiffness = \frac{1}{timeconst^{2} \bullet dampratio^{2}} = 10000$，

如果\"timeconst dampratio\"=0.005,1，则对应的$damping = \frac{2}{timeconst} = 400$，对应的$stiffness = \frac{1}{timeconst^{2} \bullet dampratio^{2}} = 40000$，


如果\"timeconst dampratio\"=0.001,1，则对应的$damping = \frac{2}{timeconst} = 2000$，对应的$stiffness = \frac{1}{timeconst^{2} \bullet dampratio^{2}} = 1000000$，

### 2.9. 关节限位约束
##### 2.9.1. 单自由度，hinge和slide
关节限位约束是一个不等式约束，要求关节自由度满足一定范围。Mujoco文档中对此的原话是：从$q$位置到限位位置$q_{1}$或$q_{2}$的距离大于0，距离大于0，表示尚未到达限位；等于0，表示正好处于限位边界；小于0，表示超出限位，约束违约。

我的理解：这个范围的上下限表示为$q_{1}\sim q_{2}$。

对于平移铰和旋转铰，关节自由度为$q$，双边限位要求$q$满足：

$$q_{1} \leq q \leq q_{2}$$

统一写为$\leq 0$的不等式约束的形式（以便拉氏乘子法处理）：

$$C = q_{1} - q \leq 0$$

$$C = q - q_{2} \leq 0$$

理论上，不等式约束只有在超出约束范围时才需要激活。

但mujoco实现时限位约束并非在$C = 0$时才被激活。MuJoCo 使用一个
​**​margin​**​
（小的正值？）参数来定义一个"缓冲区域"。当关节位置进入这个区域时，约束力就会开始平滑地施加，从而避免在接触边界时产生突变的力。

Mujoco还要求双边的限位不能同时激活（实际上也不应出现此类情况，），因此margin不能太大（以至于超出了自由度范围，导致上下限限位同时激活）

使用拉格朗日乘子法处理不等式约束，需要计算$C_{q}$，那么

$$C_{q} = - 1,\ \ \ \ \ \ \ \ 下限约束$$

$$C_{q} = 1,\ \ \ \ \ \ \ \ \ \ \ 上限约束$$

并且需要满足$\lambda \geq 0$。这个$C_{q}$与mujoco的计算相反

##### 2.9.2. 球关节
对于球铰，要求转角$|\phi|$（取模的结果）满足范围$0\sim q_{2}$(range里设置0和$q_{2}$
)，所以

$$C = |\phi| - q_{2} \leq 0$$

求雅可比$C_{q}$：

$$C_{q} = \frac{\partial|\phi|}{\partial\pi} = \frac{1}{|\phi|}\phi^{T}\frac{\partial\phi}{\partial\pi}$$

这里使用了向量模的求导式。

这里，$\partial\pi$是伪坐标增量（随体还是全局的？还不知道），如果是随体伪坐标，有：

$$\frac{\partial\phi}{\partial\pi} = H^{- 1}(\phi)$$

$$H^{- 1}(\phi) = I + \left( 1 - \frac{|\phi|}{2\tan\left( \frac{|\phi|}{2} \right)} \right)\frac{{\widetilde{\phi}}^{2}}{|\phi|^{2}} - \frac{1}{2}\widetilde{\phi}$$

注意$H^{- 1}(\phi)$矩阵具备性质：$H^{- 1}(\phi)\phi = \phi$，推导如下

$$H^{- 1}(\phi)\phi = I\phi + \left( 1 - \frac{|\phi|}{2\tan\left( \frac{|\phi|}{2} \right)} \right)\frac{{\widetilde{\phi}}^{2}\phi}{|\phi|^{2}} - \frac{1}{2}\widetilde{\phi}\phi$$

其中后两项有因子$\widetilde{\phi}\phi = 0$（向量与自己叉乘结果为0），后两项为0，所以$H^{- 1}(\phi)\phi = \phi$。

考虑该性质的物理意义，$H^{- 1}(\phi)$矩阵可以将微旋转向量$\delta\pi$映射为旋转向量$\phi$的微增量$\delta\phi$：

$$\delta\phi = \frac{\partial\phi}{\partial\pi}\delta\pi = H^{- 1}\delta\pi$$

微增量可以被用于相加：

$$\phi^{new} = \phi + \delta\phi$$

当微旋转向量$\delta\pi$与原旋转向量$\phi$等向时，两者可直接相加，即$\delta\phi = \delta\pi$，$\phi^{new} = \phi + \delta\pi$

此时对于$H^{- 1}\delta\pi$，正好触发矩阵乘的后两项的零因子，所以
$H^{- 1}(\phi)\phi = \phi$

所以，回头看约束的雅可比：

$$C_{q} = \frac{1}{|\phi|}\phi^{T}H^{- 1}(\phi) = \frac{1}{|\phi|}\phi^{T}$$

这里的$C_{q}$与mujoco的计算的差一个负号，
mujoco中计算的efc_J，对于球关节限位约束，实际上等于$- C_{q}$。

对应的拉氏乘子的判定似乎需要补一个负号，那么原来的$\lambda \geq 0$条件应该变为$\lambda \leq 0$

### 2.10. 等式约束
等式约束，定义模型应满足的约束方程，其一般形式为$C(q) = 0$。

MuJoCo提供了五种类型的等式约束：

**1. connect（3维约束）**

​**​功能​**​：
将两个物体在一个点上连接起来，相当于在运动树之外创建了一个​**​球铰关节​**​。

​**​实现​**​：
在模型中指定两个要连接的物体以及各自局部坐标系中的连接点（锚点）。约束残差是这两个点在全局坐标系中的位置差。

**2. weld（6维约束）**

​**​功能​**​：
将两个物体完全"焊接"在一起，消除它们之间所有的相对运动自由度。

​**​实现​**​：
约束残差包括一个3维的位置分量（同 connect）和一个3维的姿态分量。姿态残差采用 sin(θ/2)(x,
y, z)的形式，以避免角度过大时的不连续性。

​**​3. joint（1维约束）**

​**​功能​**​：
针对标量关节（铰链、滑动），可将其锁定在某个位置，或通过四次多项式耦合两个关节。

​**4. tendon（1维约束）**

​**​功能​**​：
与 joint约束类似，但作用于肌腱的长度而非关节位置。可用于锁定肌腱长度或耦合两个肌腱。

​**​5. distance（1维约束）- ​​已移除​​**

下面分别写出前三种的约束方程（位置、速度、加速度级）以及雅可比

#### 2.10.1. 1. connect（3维约束）
Connect在2个体的2个点之间建立位置约束。令2个体为Bi和Bj，体上的约束点为Pi和Qj点，全局系下的位矢为：

$$x^{pi} = x^{i} + A^{i}x^{piL}$$

$$x^{pj} = x^{j} + A^{j}x^{pjL}$$

这里$x^{piL}$和$x^{pjL}$是体系下的位矢，在mujoco中由equality定义里的anchor定义，存储在d-\>eq_data中。

约束方程为：

$$C(q) = x^{pi} - x^{pj} = 0$$

求导计算速度级约束和雅可比：

$$\dot{C}(q) = C_{q}\dot{q} = {\dot{x}}^{pi} - {\dot{x}}^{pj} = 0$$

引入速度递推式：${\dot{x}}^{pi} = {\dot{x}}^{p\lambda(i)} + S_{i}^{P}v^{i}$，写成统一式：

$${\dot{x}}^{pi} = \sum_{l = k(i)} S_{l}^{P}{\dot{q}}_{l}$$

所以：

$$\dot{C}(q) = C_{q}\dot{q} = \sum_{m = k(i)} S_{m}^{P}{\dot{q}}_{m} - \sum_{n = k(j)} S_{n}^{P}{\dot{q}}_{n} = 0$$

写成矩阵乘形式：

$$\dot{C}(q) = C_{q}\dot{q} = C_{qi}\dot{q} - C_{qj}\dot{q} = \sum_{m = k(i)} S_{m}^{P}{\dot{q}}_{m} - \sum_{n = k(j)} S_{n}^{P}{\dot{q}}_{n} = \begin{bmatrix}
0 & S_{k(i)_{1}}^{P} & \ldots & 0 & \ldots & S_{k(i)_{2}}^{P} & \ldots & 0 & \ldots & S_{k(i)_{end}}^{P} & 0
\end{bmatrix}\dot{q} - \begin{bmatrix}
0 & S_{k(j)_{1}}^{P} & \ldots & 0 & \ldots & S_{k(j)_{2}}^{P} & \ldots & 0 & \ldots & S_{k(j)_{end}}^{P} & 0
\end{bmatrix}\dot{q}$$

其中，

$$C_{q} = \begin{bmatrix}
0 & S_{k(i)_{1}}^{P} & \ldots & 0 & \ldots & S_{k(i)_{2}}^{P} & \ldots & 0 & \ldots & S_{k(i)_{end}}^{P} & 0
\end{bmatrix} - \begin{bmatrix}
0 & S_{k(j)_{1}}^{P} & \ldots & 0 & \ldots & S_{k(j)_{2}}^{P} & \ldots & 0 & \ldots & S_{k(j)_{end}}^{P} & 0
\end{bmatrix}$$

注意雅可比的size：$\left( C_{q} \right)_{3 \times nv}$，而矩阵中每一块的size由对应关节的自由度决定，可能是$(3 \times 1)\sim(3 \times 6)$的块。

其中，$S^{p}$为关节子空间的位置部分：

$$S_{i}^{P} = \left\{ \begin{array}{r}
A^{\lambda(i)}A^{iL}jntaxis\  - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R} \\
A^{\lambda(i)}A^{iL}\widetilde{\left( A^{hi}\left( q^{i} \right)jntpos \right)}\ jntaxis - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R}\  \\
A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)\widetilde{jntpos}\  - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R}
\end{array} \right.$$

Mujoco中已经提前计算了每个运动链质心处的$S^{P}$，存储于cdof中，假设2个约束体所属运动链的质心为$x^{comAi},x^{comAj}$，对于$x^{comAi}$，该处的$S^{t}$为：

$$S_{comAi}^{t} = \left\{ \begin{array}{r}
S^{t1}\  - \widetilde{\left( x^{comAi} - x^{i} \right)}S^{R} \\
S^{t1} - \widetilde{\left( x^{comAi} - x^{i} \right)}S^{R}\  \\
S^{t1}\  - \widetilde{\left( x^{comAi} - x^{i} \right)}S^{R}
\end{array} \right.$$

其中前面的$S^{t1}$是与所选参考点无关的量；那么对于Bi体涉及的$S^{t}$，可以通过预计算的$S_{comAi}^{t}$叠加偏移量计算

$$S_{k(i)_{n}}^{P} = S^{t1}\  - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R} = S^{t1}\  - \widetilde{\left( x^{comAi} - x^{i} \right)}S^{R} - \widetilde{\left( x^{pi} - x^{comAi} \right)}S^{R} = S_{comAi}^{t} - \widetilde{\left( x^{pi} - x^{comAi} \right)}S^{R}$$

类似的，对于Bj体涉及的$S^{t}$

$$S_{k(j)_{n}}^{P} = S^{t1}\  - \widetilde{\left( x^{pj} - x^{j} \right)}S^{R} = S^{t1}\  - \widetilde{\left( x^{comAj} - x^{j} \right)}S^{R} - \widetilde{\left( x^{pj} - x^{comAj} \right)}S^{R} = S_{comAj}^{t} - \widetilde{\left( x^{pj} - x^{comAj} \right)}S^{R}$$

#### 2.10.2. 2. weld（6维约束）
weld在2个体的2个点之间建立位置和旋转约束。令2个体为Bi和Bj，体上的约束点为Pi和Qj点，全局系下的位矢为：

$$x^{pi} = x^{i} + A^{i}x^{piL}$$

$$x^{pj} = x^{j} + A^{j}x^{pjL}$$

3个位置约束方程与connect一致，为：

$$C(q) = x^{pi} - x^{pj} = 0$$

这里主要考察3个旋转方程，mujoco使用四元数表达旋转方程，假设初始时Bi和Bj间的姿态关系为：

$$Q^{i0} \times Q^{ij0} = Q^{j0}$$

其中，$Q^{ij0}$是Bj相对Bi旋转的四元数（表达在Bi的体系下），$Q^{ij0}$是建模量，可能是定义的，也可能是根据初始姿态计算的：$Q^{ij0} = Q^{i0*} \times Q^{j0}$，后续为常量。

那么为了约束旋转，应始终满足
$Q^{i} \times Q^{ij0} = Q^{j}$，所以约束方程可以写为（根据mujoco中的cpos计算）：

$$C(q) = Q^{j*} \times Q^{i} \times Q^{ij0} = \left[ \begin{array}{r}
1 \\
0 \\
0 \\
0
\end{array} \right]$$

这里$Q^{j*}$是$Q^{j}$的逆。其中mujoco取方程的后3列为weld的约束方程，由于四元数的冗余性，后三列足够表达对旋转的约束。

表达为矩阵形式：

$${\widetilde{Q}}^{j*}{\widetilde{Q}}^{i}Q^{ij0} = \left[ \begin{array}{r}
1 \\
0 \\
0 \\
0
\end{array} \right]$$

该式与mujoco中的约束违约的计算是一致的。

求导

$$\dot{C}(q) = {\dot{Q}}^{j*} \times Q^{i} \times Q^{ij0} + Q^{j*} \times {\dot{Q}}^{i} \times Q^{ij0} = \left[ \begin{array}{r}
0 \\
0 \\
0 \\
0
\end{array} \right]$$

引入

$$
{\dot{\mathbf{Q}}}^{*} = \frac{1}{2}Q^{*} \times \left[ \begin{array}{r}
0 \\
 - \mathbf{\omega}
\end{array} \right],\quad {\dot{\mathbf{Q}}} = \frac{1}{2}\left[ \begin{array}{r}
0 \\
\mathbf{\omega}
\end{array} \right] \times Q
$$

$$
\dot{C}(q) = \frac{1}{2}Q^{j*} \times \left[ \begin{array}{r}
0 \\
 - \mathbf{\omega}^{\mathbf{j}}
\end{array} \right] \times Q^{i} \times Q^{ij0} + Q^{j*} \times \frac{1}{2}\left[ \begin{array}{r}
0 \\
\mathbf{\omega}^{\mathbf{i}}
\end{array} \right] \times Q^{i} \times Q^{ij0} = \frac{1}{2}Q^{j*} \times \left[ \begin{array}{r}
0 \\
\mathbf{\omega}^{\mathbf{i}}
\end{array} \right] \times Q^{i} \times Q^{ij0} - \frac{1}{2}Q^{j*} \times \left[ \begin{array}{r}
0 \\
\mathbf{\omega}^{\mathbf{j}}
\end{array} \right] \times Q^{i} \times Q^{ij0} = \frac{1}{2}Q^{j*} \times (\left[ \begin{array}{r}
0 \\
\mathbf{\omega}^{\mathbf{i}}
\end{array} \right] - \left[ \begin{array}{r}
0 \\
\mathbf{\omega}^{\mathbf{j}}
\end{array} \right]) \times Q^{i} \times Q^{ij0}
$$

引入角速度递推式：

$$\omega^{i} = \omega^{\lambda(i)} + S^{R}v^{i}$$

$$S^{R} = \left\{ \begin{array}{r}
0_{(3 \times 1)},\ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ slide \\
A^{\lambda(i)}A^{iL}jntaxis,\ \ hinge \\
A^{\lambda(i)}A^{iL},\ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ ball\ \ \ 
\end{array} \right.$$

写为直接计算式：

$$\omega^{i} = \sum_{l = k(i)} S_{l}^{R}v^{l}$$

所以，

代回：

$$\dot{C}(q) = \frac{1}{2}Q^{j*} \times \left( \left[ \begin{array}{r}
0 \\
\sum_{l = k(i)} S_{l}^{R}v^{l}
\end{array} \right] - \left[ \begin{array}{r}
0 \\
\sum_{m = k(j)} S_{m}^{R}v^{m}
\end{array} \right] \right) \times Q^{i} \times Q^{ij0}$$

Mujoco实际计算时，雅可比就是使用上面$\dot{C}(q)$中的$\left[ \begin{array}{r} 0 \\ \sum_{l = k(i)} S_{l}^{R}v^{l} \end{array} \right] - \left[ \begin{array}{r} 0 \\ \sum_{m = k(j)} S_{m}^{R}v^{m} \end{array} \right]$，将其写为矩阵乘广义速度的形式后的系数矩阵的每一列做四元数乘：$\frac{1}{2}Q^{j*} \times () \times Q^{i} \times Q^{ij0}$

#### 2.10.3. 3 joint约束，关节耦合
Joint约束，在2个关节（仅对单自由度的slide或hinge）的自由度之间，建立4次多项式的耦合关系：

$$y - y_{0} = a_{0} + a_{1}\left( x - x_{0} \right) + a_{2}\left( x - x_{0} \right)^{2} + a_{3}\left( x - x_{0} \right)^{3} + a_{4}\left( x - x_{0} \right)^{4}$$

其中y，x分别为Joint1和joint2的自由度值，$y_{0}$、$x_{0}$为其自由度参考值（由初始配置决定），$a_{0}$\~$a_{4}$是定义参数，默认值为$"\text{0 1 0 0 0}"$，对应的耦合关系为：

$$y - y_{0} = a_{0} + \left( x - x_{0} \right)$$

约束方程可以表达为：

$$C = y - y_{0} - \left( a_{0} + a_{1}\left( x - x_{0} \right) + a_{2}\left( x - x_{0} \right)^{2} + a_{3}\left( x - x_{0} \right)^{3} + a_{4}\left( x - x_{0} \right)^{4} \right)$$

求导得到速度级约束和雅可比，这里y，x是关节自由度，那么只对这两个自由度有不为0的雅可比：

$$\dot{C} = \dot{y} - \left( a_{1}\dot{x} + 2a_{2}\left( x - x_{0} \right)\dot{x} + 3a_{3}\left( x - x_{0} \right)^{2}\dot{x} + 4a_{4}\left( x - x_{0} \right)^{3}\dot{x} \right)$$

$$C_{q1} = 1,\ \ 对y坐标$$

$$C_{q2} = - \left( a_{1} + 2a_{2}\left( x - x_{0} \right) + 3a_{3}\left( x - x_{0} \right)^{2} + 4a_{4}\left( x - x_{0} \right)^{3} \right),\ \ 对x坐标$$

### 2.11. Friction loss
这是一种特殊的摩擦类型，其摩擦力要求在一定范围内：

$$- floss < f < floss$$

其中$floss$是模型定义的摩擦力范围。

Friction loss可以对joint或者tendon定义，对于多自由度joint，如free
joint，Friction
loss对其每一个自由度独立生效（而不是对摩擦力向量的模生效！）：

$$- floss < f_{x} < floss$$

$$- floss < f_{y} < floss$$

$$- floss < f_{z} < floss$$

$$- floss < f_{rx} < floss$$

$$- floss < f_{ry} < floss$$

$$- floss < f_{rz} < floss$$

此时注意$floss$的限制既作用于平动摩擦力，也作用于转动摩擦力矩。

可见Friction
loss效果类似于与负载无关的 **"静摩擦"**​，即使没有运动，也可能会受到摩擦力，所以不能处理为阻尼，而被建模为约束。

Mojoco的文档强调，因摩擦力与位置无关，位置级约束违约被强制设为0（$r(q) = 0$）；而速度级约束违约被指定为对应joint自由度的速度（或者tendon速度）；约束雅可比在对应joint自由度上为1，其余为0。

### 2.12. 接触
#### 2.12.1. 点接触
MuJoCo使用点接触，由两个几何体之间的点和以该点为中心的空间frame几何定义，两者都以全局坐标表示。坐标系的第一个轴（x）是接触法线方向，而其余的轴（
y和
z）定义切平面。注意这与其他一些物理引擎定义z轴为法线不一样，MuJoCo支持仅使用法向轴的无摩擦接触，定义为第一个轴。与limit类似，当两个几何体分离时，接触距离为正，当它们接触时为零，当它们穿透时为负。接触点位于两接触面沿法向轴的重点（对于mesh，这可能是近似值）

#### 2.12.2. 无摩擦接触约束
约束方程：

$$\begin{bmatrix}
1 & 0 & 0
\end{bmatrix}A^{CT}\left( p_{1} - p_{0} \right) > - dist$$

注意其中发生嵌入时，$dist < 0$

移项：

$$C = \begin{bmatrix}
1 & 0 & 0
\end{bmatrix}A^{CT}\left( p_{1} - p_{0} \right) + dist > 0$$

$p_{1}$和$p_{0}$处于同一位置，所以$p_{1} - p_{0} = 0$，发生嵌入时，$dist < 0$，$C = dist < 0$，产生约束违约$C$

求导得到雅可比：其中$p_{1} - p_{0}$的求导参考connect约束，所以：

$$\dot{C}(q) = C_{q}\dot{q} = \begin{bmatrix}
1 & 0 & 0
\end{bmatrix}A^{CT}\left( \sum_{m = k(i)} S_{m}^{P}{\dot{q}}_{m} - \sum_{n = k(j)} S_{n}^{P}{\dot{q}}_{n} \right)$$

#### 2.12.3. 带摩擦的接触，Pyramidal，棱锥摩擦锥
#### 2.12.4. 带摩擦的接触，elliptical，椭圆摩擦锥
#### 2.12.5. 摩擦锥：
椭圆摩擦锥：

> $$\mathcal{K} =\left\{ f \in \mathbb{R}^{n}:f_{1} \geq 0,f_{1}^{2} \geq \sum_{i = 2}^{n}\frac{f_{i}^{2}}{\mu_{i - 1}^{2}}\  \right\}$$

容易理解，$f_{1}^{2} - \sum_{i = 2}^{n}\frac{f_{i}^{2}}{\mu_{i - 1}^{2}} = 0$是一个多维椭圆方程，$f_{1}^{2} - \sum_{i = 2}^{n}\frac{f_{i}^{2}}{\mu_{i - 1}^{2}} \geq 0$是表示需要在椭圆范围内

棱锥摩擦锥：

> $$\mathcal{K} =\left\{ f \in \mathbb{R}^{2(n - 1)}:f \geq 0 \right\}$$

棱力按对边成对出现。每对里法向分量和切向差如何拆开，见 §2.13.4。

### 2.13. NoSlip：摩擦维的硬约束后处理
NoSlip 不是另一种主求解器。Newton、CG 或 PGS 求出软约束力之后，它只重解摩擦维，并在这些维上令 $R = 0$。开关是 `noslip_iterations`（默认 0）。它用来压低软摩擦模型里的缓慢滑动。

#### 2.13.1. 软摩擦为什么会留下滑移
摩擦损耗以及椭圆摩擦锥的切向维没有位置残差，$r = 0$，刚度 $K = 0$（§2.8、§2.11）。参考加速度只剩阻尼：

$$a_{ref} = -B v_t$$

椭圆切向的 $B$ 可以由 `solreffriction` 单独给出，否则与该接触的 `solref` 相同。

§2.4 的对偶问题在锥内的解为

$$f = (A + R)^{-1}(a_{ref} - a_0), \qquad A = JM^{-1}J^T$$

代入 §2.6 的插值，约束加速度为

$$a_c = A(A + R)^{-1}a_{ref} + R(A + R)^{-1}a_0$$

$R > 0$ 时（对应阻抗 $d < 1$，最大为 $0.9999$）$a_c$ 到不了 $a_{ref}$。以斜面上的物块为例：没有摩擦时沿斜面的加速度就是切向 $a_0$。标量情形下（$A$ 退化为一个数，且对角近似等于它自己）插值写成

$$a_c = d\, a_{ref} + (1 - d)\, a_0 = d(-B v_t) + (1 - d)\, a_0.$$

速度还是 $0$ 时 $a_{ref} = 0$，于是 $a_c = (1 - d)\, a_0$。零速度下的摩擦力只消掉 $a_0$ 的比例 $d$，剩下的 $(1 - d)\, a_0$ 仍然往下拉，物块开始缓慢加速。速度起来以后 $a_{ref} = -B v_t$ 变负，摩擦力变大。速度不再增加的条件是净加速度为 $0$：

$$0 = d(-B v_t) + (1 - d)\, a_0, \qquad v_t = \frac{1 - d}{d B}\, a_0.$$

取 $a_0 = 2\,\mathrm{m/s^2}$、$d = 0.9$、默认 `solref` 时间常数 $0.02$ 因而 $B = 100\,\mathrm{s^{-1}}$，则 $v_t \approx 2.2\,\mathrm{mm/s}$。这个速度保持不变，但回不到 $0$：此时摩擦力已经把 $a_0$ 完全抵消，维持这份力所需要的滑移就是 $v_t$。$d$ 越接近 $1$ 或 $B$ 越大，爬行越慢。力往往还在摩擦锥内部。滑移来自正则项；把摩擦系数加大，只要所需的力仍在锥内，稳态滑移就还在。

`impratio` 把椭圆摩擦维的 $R$ 相对法向缩小为 $R_t = R_n / \mathtt{impratio}$。摩擦维更硬，滑移变慢，但 $R_t$ 仍为正，静止不是这条方程的解。

#### 2.13.2. 改解的硬约束问题
主求解器收敛后，等式、限位、无摩擦接触，以及接触的法向力保持不动。干摩擦和接触切向改解去掉 $R$ 之后的局部对偶：

$$\min_{f_t}\ \frac{1}{2} f_t^T A_c f_t + b_c^T f_t$$

$A_c$ 是 $A$ 在该摩擦块上的子矩阵。$b_c$ 吸收 $a_0 - a_{ref}$ 以及块外约束力经 $A$ 耦合进来的项。可行集仍是原来的摩擦锥，法向（或金字塔的法向分量）用软求解已经得到的值。

$R = 0$ 且解在锥内时，这些维满足硬约束

$$a_c = a_{ref} = -B v_t$$

连续时间下滑移按 $e^{-Bt}$ 衰减，时间常数是 $1/B$。`discrete` 积分器把摩擦行的参考加速度再除以 $1 + hB$（该行 $K = 0$），硬约束下下一步滑移速度为

$$v_t^+ = v_t + h a_c = \frac{v_t}{1 + hB}$$

$B$ 很大时 $v_t^+$ 接近 0。默认 `solref` 只是较快地衰减。

所需的力超出锥时，解停在锥边界上，大小是冻结法向所允许的最大摩擦，接触继续滑动。锥内的二次目标只有一个极小点，这个力把切向加速度配到 $a_{ref}$。

#### 2.13.3. 何时就是维持静止的静摩擦
$v_t = 0$ 时 $a_{ref} = 0$，锥内的硬约束变成切向加速度为 0：力要抵消该方向的 $a_0$。这个力落在锥内时，物体在加速度意义上保持静止，它就是静摩擦。抵消所需的力超出 $\mu f_n$ 时，NoSlip 给出锥边界上的动摩擦，物体开始或继续滑动。

法向 $f_n$ 来自前面的软求解，NoSlip 不重算它。摩擦预算 $\mu f_n$ 因此仍带有软接触的穿透和阻抗。

更新是 Gauss–Seidel：用当前全部约束力形成该块残差，改一块摩擦，再交给下一块。扫描次数不超过 `noslip_iterations`，常用 1 到 3 次。缩放后的代价下降小于 `noslip_tolerance` 时提前停止。这个容差约束的是对偶代价的下降，不是滑移速度。有限次迭代只是把 $a_c$ 往 $a_{ref}$ 推。

#### 2.13.4. 两类锥和干摩擦上冻结的量
椭圆锥（§2.12.5）的第一分量是法向 $f_n$，其余是切向。NoSlip 冻结 $f_n$，在椭球

$$\sum_j \frac{f_{t,j}^2}{\mu_j^2} \le f_n^2$$

内求解切向。$f_n \approx 0$ 时切向置零。

棱锥把每个摩擦方向写成一对对边 $f_0, f_1 \ge 0$。令

$$\mathrm{mid} = \frac{1}{2}(f_0 + f_1), \qquad y = \frac{1}{2}(f_0 - f_1)$$

$\mathrm{mid}$ 是这对边贡献的法向，$y$ 是切向。摩擦系数已经做进棱的方向，锥就是 $|y| \le \mathrm{mid}$，也就是两力保持非负。NoSlip 冻结 $\mathrm{mid}$，只在这个区间里最小化 $y$。§2.12.5 的 $\mathcal{K} = \{f \ge 0\}$ 就是这些棱力的非负约束。

Friction loss（§2.11）是标量盒约束 $|f| \le floss$。NoSlip 去掉该行的 $R$，再把无约束极小点截回这个区间。

#### 2.13.5. 与原凸问题、逆动力学的关系
软约束对偶是一个凸问题。逆动力学能够解析，是因为二次项里有正定的 $R$（§4.3）。NoSlip 在摩擦维上拿掉这个 $R$，法向仍用软解，两步优化不再是 §2.4 的同一个问题。摩擦维 $R \to 0$ 后，逆问题的二次项退化，不能再由运动学唯一恢复这些摩擦力。`fwdinv` 因此不再检验原来的那个凸问题。

复杂多接触里，后处理还可能破坏主求解器已经达到的平衡。减小滑移时，优先加大 `impratio`，并使用椭圆锥和 Newton；NoSlip 用于需要更强抑制的场合。前向流程里它排在主求解器之后，见 §5.3。

## 3. 执行器模型（Actuation）

> 主要参考：[MuJoCo Computation — Actuation model](https://mujoco.readthedocs.io/en/stable/computation/index.html#actuation-model)；实现见 `mj_transmission`（[`engine_core_smooth.c`](../../src/engine/engine_core_smooth.c)）、`mj_fwdActuation`（[`engine_forward.c`](../../src/engine/engine_forward.c)）。

执行器决定运动方程中的广义主动力$\tau$；程序里面，执行器力将被映射为广义力 `qfrc_actuator`，再与被动、外力项一并进入无约束加速度求解与约束求解。

### 3.1. 在动力学方程中的位置

官方连续时间运动方程（与 §2.5 第二式一致）可写为：

$$\begin{aligned}
M\dot{v} + c &= \tau + J^{T} f \\
\dot{\omega} &= a_{ref} - R f
\end{aligned}$$

$\tau$ 在实现中由 `qfrc_smooth` 汇总（再叠加笛卡尔外力投影）：

| 理论项 | `mjData` 字段 | 说明 |
|--------|---------------|------|
| $\tau_{\text{passive}}$ | `qfrc_passive` | 弹簧阻尼、流体等，仅依赖 $(q,v)$；流体力与 $\partial\tau/\partial v$ 见 [theory-1 **§8**、§8.7](mujoco-theory-1-铰接体动力学.md) |
| $-c$（bias） | `qfrc_bias` | 科氏、离心、重力（RNE） |
| $\tau_{\text{applied}}$ | `qfrc_applied` | 关节空间用户外力 |
| $\tau_{\text{actuator}}$ | `qfrc_actuator` | 本节：传动投影后的执行器广义力 |

[`mj_fwdAcceleration`](../../src/engine/engine_forward.c) 中,计算：

$$\texttt{qfrc\_smooth} = \texttt{qfrc\_passive} - \texttt{qfrc\_bias} + \texttt{qfrc\_applied} + \texttt{qfrc\_actuator}$$

然后qfc_smooth进入后续求解。

### 3.2. 三要素概览

MuJoCo 将每个执行器拆成三部分（可独立配置，也可用 XML shortcut 实例化常见类型）：

1. **传动（transmission）**：标量长度 $l_k(q)$ 及其梯度 $\nabla_k l_k(q)$（力臂）。
2. **激活动力学（activation）**：可选状态 $w_i$，一阶方程 $\dot{w}_i(u_i,w_i,l_i,\dot{l}_i)$。
3. **力生成（force generation）**：传动空间标量力 $p_k$。

计数：`nactuator`（执行器个数）、`nu`（控制维数 `ctrl`）、`nout`（传动空间力输出维数 `actuator_force`）。单输入单输出（SISO）时三者常相等；多输入伺服、多 DOF 传动时 `nu`、`nout` 可大于 `nactuator`。

SISO 且无激活时，官方仿射力公式（[Force generation](https://mujoco.readthedocs.io/en/stable/computation/index.html#force-generation)）为：

$$p_i = a\, u_i + b_0 + b_1 l_i + b_2 \dot{l}_i$$

有激活时用 $w_i$ 替代 $u_i$ 作为增益侧输入：$p_i = a\, w_i + b_0 + b_1 l_i + b_2 \dot{l}_i$。参数 $a$ 与 $b_0,b_1,b_2$ 分别由 `gaintype`/`gainprm` 与 `biastype`/`biasprm` 决定。

### 3.3. 传动 Transmission

传动把执行器锚在 `joint`、`tendon`、`jointinparent`、`slider-crank`、`site`（可选 `refsite`）、`body`（吸附）等对象上（[Transmission](https://mujoco.readthedocs.io/en/stable/computation/index.html#transmission)）。

- **长度**：$l_k(q)$ 存入 `actuator_length`（可能对 `gear` 缩放；ball 关节等为向量传动的一对一分量）。
- **力臂**：$\nabla l_k(q) \in \mathbb{R}^{nv}$ 为稀疏行，存入 `actuator_moment`（`moment_rownnz`、`moment_rowadr`、`moment_colind`）。
- **速度**：$\dot{l}_k = \nabla l_k^{T} v$，在 `mj_fwdVelocity` 中由 `actuator_moment` 乘 `qvel` 得到 `actuator_velocity`。

`mj_transmission` 在 **位置阶段**调用（`mj_fwdPosition` 内），只依赖 $q$。典型情形：滑动/铰链关节 $l = q_j \cdot \text{gear}$，$\nabla l$ 为对应 dof 上的 gear；腱传动长度为腱几何长度；带 `refsite` 的 site 传动长度为两 site 位姿差在参考系某一方向上的投影，便于笛卡尔末端位置伺服。

### 3.4. 力生成 Force generation

对每个输出 $k$，[`mj_fwdActuation`](../../src/engine/engine_forward.c) 先算 `act_dot`（§3.5），再算 `force[k]`，最后投影到关节空间（§3.6）。

**增益侧**（`gaintype`）常用类型：

| 类型 | 含义（概要） |
|------|----------------|
| `fixed` | 常数增益 $a = \texttt{gainprm[0]}$ |
| `affine` | $a = b_0 + b_1 l + b_2 \dot{l}$（与 bias 的 affine 参数角色类似，在增益侧） |
| `muscle` | 依长度、速度与 `lengthrange` 的肌肉主动增益 |
| `PID` | 多输入伺服：力由 setpoint/速度/ff 与积分状态组合（`biasprm` 为 $k_p,k_v$ 等） |
| `dcmotor` | 电机常数 $K$ 或 $K/R$（是否有电流状态） |
| `SO3` | 姿态误差（expmap/quat）× $k_p$ + 阻尼项，用于球关节/site 姿态伺服 |
| `user` | `mjcb_act_gain` |

**偏置侧**（`biastype`）：`none`、`affine`（$b_0 + b_1 l + b_2 \dot{l}$，位置/速度伺服的标准形式）、`muscle`、`dcmotor`（反电动势等）、`user`。

XML 中的 `motor` / `position` / `velocity` / `intvelocity` 等 **shortcut** 是 `general` 执行器在特定 `gaintype`/`biastype`/`dyntype` 下的预设；详见 [Modeling — Actuators](https://mujoco.readthedocs.io/en/stable/modeling.html#actuators)。

力限幅：`forcerange` 裁剪 `actuator_force`；多执行器作用于同一腱时还可按 `tendon_actfrclimited` 缩放；最终 `qfrc_actuator` 可按关节 `actuatorfrcrange` 裁剪。

### 3.5. 激活动力学 Activation

内部状态 $w$ 存放在 `act`（及 `act_dot`）。类型 `dyntype` 为 `none` 时无激活维；否则每个执行器有标量或向量状态，**彼此独立**。

| `dyntype` | 连续时间动力学（概要） |
|-----------|-------------------------|
| `integrator` | $\dot{w} = u$（控制可直接积分进状态） |
| `filter` / `filterexact` | $\dot{w} = (u - w) / \tau$；`filterexact` 在积分步用 $w_{i+1} = w_i + (u-w_i)(1-e^{-h/\tau})$ |
| `muscle` | 肌肉激活（依赖 $u,w,l,\dot{l}$，见 `mju_muscleDynamics`） |
| `PID` | 可含 setpoint 斜率限制、积分抗饱和等状态 |
| `dcmotor` | 电流、温度、LuGre 摩擦等可选状态 |
| `user` | `mjcb_act_dyn` |

含激活时系统名义为 **三阶**（$q,v,w$）。`actearly="true"` 时 `actuator_force` 用 $w_{i+1}$ 计算，使控制到力的延迟少一拍（官方说明：整体等效为二阶）。

### 3.6. 关节空间投影

所有传动输出的标量力组成向量 $\mathbf{p}$（`actuator_force`，维数 `nout`）。关节空间广义执行力：

$$\tau_{\text{actuator}} = \sum_k \nabla l_k(q)\, p_k \quad \Leftrightarrow \quad \texttt{qfrc\_actuator} = \texttt{moment}^{T}\, \texttt{force}$$

实现为稀疏矩阵转置乘向量（`mju_mulMatTVecSparse`）。

**与逆动力学**：官方指出，仿射力生成使逆问题中可由已知的 $\tau_{\text{actuator}}$ 与 moment 矩阵的伪逆推断控制/激活（单执行器 SISO 时直观）。MuJoCo 的 `qfrc_inverse` 在组装意义下给出「产生给定 $\dot{v}$ 所需的执行器 + 用户外力」，详见 §4.2，不在 RNE 内部反解各 `ctrl`。

### 3.7. 与 passive / bias / applied 的区分

- **bias**（`qfrc_bias`）：$M\dot{v}+c$ 中的 $c$，仅由运动学 $(q,v)$ 与外载几何决定，与 `ctrl` 无关。
- **passive**（`qfrc_passive`）：官方定义为只依赖 $(q,v)$、在前向与逆动力学中**相同**的力；关节/腱上的 `stiffness`/`damping` 在此，**不属于**执行器。
- **actuator**：前向依赖 `ctrl`（及 `act`）；写入 `qfrc_actuator`，不是 `qfrc_passive`。
- **applied**：`qfrc_applied` 与 `xfrc_applied`（后者经 Jacobian 投影进 `qfrc_smooth`）。

将弹簧阻尼同时写在关节与 `position` 执行器上会造成重复施力；建模时需把「被动物理」与「主动伺服」分开。

### 3.8. 对质量阵 $M$ 的副作用

执行器可在其上作用的 `joint` / `tendon` 上声明 `damping` 与 `armature`。它们通过 `mj_actuatorDamping`、`mj_actuatorArmature` 并入 `mj_makeM` 的对角惯量/阻尼，改变 $M$ 与隐式积分中的有效惯量（[theory-1 §7](mujoco-theory-1-铰接体动力学.md)）。这是执行器对 **惯性模型** 的修正，与 `qfrc_actuator` 中的广义力项不同。

### 3.9. 仿真管线中的调用顺序

与 [程序实现整理](../mujoco程序实现整理/mujoco程序实现整理.md) 一致，典型前向步：

```mermaid
flowchart LR
  trans["mj_transmission: length, moment"]
  vel["mj_fwdVelocity: actuator_velocity"]
  act["mj_fwdActuation: act_dot, force, qfrc_actuator"]
  acc["mj_fwdAcceleration: qfrc_smooth"]
  trans --> vel --> act --> acc
```

- **Position**：`mj_transmission`
- **Velocity**：`actuator_velocity = moment * qvel`
- **Actuation**：读入 `ctrl`（含 delay 缓冲、clamp）→ 更新 `act_dot` → `actuator_force` → `qfrc_actuator`
- **Acceleration**：组装 `qfrc_smooth`，再进入约束求解（§5）

`mjDISABLE_ACTUATION` 时 `qfrc_actuator` 置零；`mjDSBL_CLAMPCTRL` 关闭时不裁剪 `ctrl`。

### 3.10. 扩展类型速查

- **肌肉**：`gaintype=muscle`、`biastype=muscle`、`dyntype=muscle`，`lengthrange`/`acc0` 等；建模细节见 [Computation — Muscles](https://mujoco.readthedocs.io/en/stable/modeling.html#muscle-actuators) 与 `CMuscle`。
- **PID 伺服**：多输入 `ctrl`（位置/速度/前馈），`gaintype=PID`，`dyntype=PID`；旋转传动上对 setpoint 做周期 representatives。
- **DC 电机**：电气方程、反电动势、可选 LuGre/温升；`gaintype`/`biastype=dcmotor`。
- **SO3 伺服**：`gaintype=SO3`，用于 ball/site 姿态。
- **插件与回调**：`actuator_plugin`、`mjcb_act_dyn` / `mjcb_act_gain` / `mjcb_act_bias` 扩展不在仿射公式内。

---

## 4. 逆动力学
约束建模见 §2；执行器见 §3；前向求解见 §5。本节先介绍无约束铰接体系统的通用逆动力学（RNE，Featherstone），再说明 MuJoCo 在连续时间框架下如何计算逆动力学，包括有约束情形的解析 `mj_invConstraint`；侧重给定 $(q, v, \dot{v})$ 时如何反推广义力。

### 4.1. 无约束逆动力学：RNE（Featherstone）
无约束的铰接体系统满足动力学方程：

$$H(q)\ddot{q} + C(q,\dot{q},f^{x}) = \tau$$

逆动力学问题定义为：给定系统状态和外力 $(model,\mathbf{q},\dot{\mathbf{q}},\ddot{\mathbf{q}},\mathbf{f}^{x})$，计算出该状态下产生该加速度（$\ddot{\mathbf{q}}$）所需的铰驱动力 $\mathbf{\tau}$。该问题可以写为

$$\mathbf{\tau} = ID(model,\mathbf{q},\dot{\mathbf{q}},\ddot{\mathbf{q}},\mathbf{f}^{x})$$

The Recursive Newton-Euler Algorithm（RNE）是逆向动力学的核心流程。

RNE 的实现，是通过从叶到根递归，对每个体列写运动方程并求解，如下图所示：

![](mujoco-dynamics.assets/image6.png)

考察图中body $i$ 受到的力：$f_{i}$ 是受到的来自父体关节的力，$f_{j}$、$f_{k}$、$f_{l}$ 是施加于子体关节的作用力，则 $-f_{j}$、$-f_{k}$、$-f_{l}$ 是受到的来自子体关节的力，$f_{i}^{x}$ 是受到的外力，另外还有惯性力。列写运动方程为：

$$f_{i}^{x} + f_{i} - \sum_{j \in \mu(i)} f_{j} = I_{i} a_{i} + v_{i} \times^{*} \left( I_{i} v_{i} \right)$$

从叶到根递归，则只有 $f_{i}$ 是未知的，求解运动方程可以解得 $f_{i}$ 从而继续向基部递推。

总结整个逆动力学的计算流程为：

**Step1**：从根开始逐步计算每个体的位置、速度、加速度，

$$\mathbf{v}_{i} = \mathbf{v}_{\lambda(i)} + \mathbf{S}_{i}{\dot{\mathbf{q}}}_{i}$$

$$a_{i} = a_{\lambda(i)} + S_{i}{\ddot{q}}_{i} + {\dot{S}}_{i}{\dot{q}}_{i}$$

**Step2**：计算逆惯性力：

$$f_{i}^{B} = I_{i}a_{i} + v_{i} \times^{*} \left( I_{i}v_{i} \right)$$

**Step3**：从叶到根，逐步反向计算铰空间广义力：

$$f_{i} = f_{i}^{B} - f_{i}^{x} + \sum_{j \in \mu(i)} f_{j}$$

$$\tau_{i} = S_{i}^{T}f_{i}$$

本节为通用多体理论背景；MuJoCo 的具体实现分工见 §4.2。

### 4.2. MuJoCo 无约束逆动力学
MuJoCo 在连续时间下计算前向与逆动力学，积分器在仿真步将加速度推进状态。连续时间运动方程与 §2.5 一致：

$$M\dot{v} + c = \tau_{\text{passive}} + \tau_{\text{actuator}} + \tau_{\text{applied}} + J^{T} f$$

其中：

| 符号 / `mjData` 字段 | 含义 |
|----------------------|------|
| $M$ | 关节空间惯性矩阵（CRBA，[theory-1 §6](mujoco-theory-1-铰接体动力学.md)） |
| $c$，`qfrc_bias` | bias 力：科氏、离心、重力之和（RNE，`flg_acc=0`） |
| $\tau_{\text{passive}}$，`qfrc_passive` | 被动力：弹簧阻尼、流体等，仅依赖 $(q,v)$ |
| $\tau_{\text{actuator}}$，`qfrc_actuator` | 执行器广义力（**§3**） |
| $\tau_{\text{applied}}$，`qfrc_applied` | 用户施加的外力 |
| $f$，`efc_force` | 约束空间力 |
| $J^{T}f$，`qfrc_constraint` | 约束力 |

**逆动力学输出** `qfrc_inverse` 的物理含义是：产生给定加速度 $\dot{v}$ 所需的**净主动广义力**，即执行器力与用户外力之和，不含被动力与约束力。

MuJoCo 与 §4.1 纯 RNE 的分工不同：

- **RNE**（`mj_rne`，`flg_acc=0`）仅计算 bias 力 $c$，不在 RNE 内嵌 $\ddot{q}$ 项；
- **CRBA**（[theory-1 §6](mujoco-theory-1-铰接体动力学.md)，`mj_fwdMakeM`）计算 $M$，惯性项 $M\dot{v}$ 由质量阵与 `qacc` 的矩阵乘法单独完成。

无约束时（$nefc = 0$，$J^{T}f = 0$），由运动方程移项得：

$$\texttt{qfrc\_inverse} = \texttt{qfrc\_bias} + M \cdot \texttt{qacc} - \texttt{qfrc\_passive}$$

**注意**：不可在 `mj_rne(flg_acc=1)` 之后再加 $M \cdot \texttt{qacc}$，否则惯性项会被重复计入。

上述公式假设 `qacc` 为**连续时间**广义加速度 $\dot{v}$；若输入来自离散仿真步的有限差分 $(v_{t+h}-v_t)/h$，见 §4.4。

### 4.3. MuJoCo 有约束逆动力学
有约束时，运动方程在 §4.2 基础上增加约束力项。完整逆动力学公式为：

$$\texttt{qfrc\_inverse} = \texttt{qfrc\_bias} + M \cdot \texttt{qacc} - \texttt{qfrc\_passive} - \texttt{qfrc\_constraint}$$

其中 $\texttt{qfrc\_constraint} = J^{T} f$，$f$ 为约束空间力（`efc_force`）。

#### 约束力显式形式

MuJoCo 软化约束动力学方程（§2.5）第二式为：

$$\dot{\omega} = a_{ref} - Rf$$

逆动力学已知 $\dot{v}$，取 $\dot{\omega} = J\dot{v}$（实现中 $\dot{J}v$ 在加速度差分中相消，见 §2.5 Note），直接解出约束力：

$$f = R^{-1}\!\left(a_{ref} - J\dot{v}\right)$$

关节空间约束力为：

$$\texttt{qfrc\_constraint} = J^{T} f = J^{T} R^{-1}\!\left(a_{ref} - J\dot{v}\right)$$

与 `mjData` 字段对齐的等价写法（`mj_invConstraint` 调用 `mj_constraintUpdate` → `mj_constraintUpdate_impl`，见 `engine_core_constraint.c`）：

- $jar = J\dot{v} - a_{ref}$（`jar = efc_J * qacc - efc_aref`）
- $D = \mathrm{diag}(R)^{-1}$（`efc_D`，$D_i = 1/R_i$）

逐分量：

$$f_i = -D_i \cdot jar_i$$

$$\texttt{qfrc\_constraint} = -J^{T} (D \odot jar)$$

（$\odot$ 为逐元素乘；$R$、$D$ 均为对角阵。）

#### 与前向显式形式对照

| 方向 | 约束力显式形式 | 是否含 $A$ |
|------|----------------|------------|
| 前向（§2.5） | $f = (A + R)^{-1}(a_{ref} - a_0)$，$a_0 = JM^{-1}(\tau - c) + \dot{J}v$ | 是 |
| 逆（本节） | $f = R^{-1}(a_{ref} - J\dot{v})$ | 否 |

逆问题因 $\dot{v}$ 已知，$A$ 项在 KKT 条件中消失，二次项仅剩 $R$，故可解析求解。

#### 逆问题为何比前向简单

前向动力学中，约束力由 §2.4 的对偶优化问题求解，二次项权重为 $A + R$（$A = J M^{-1} J^{T}$），一般需牛顿法或共轭梯度迭代。逆动力学已知 $\dot{v}$，约束空间加速度为 $a_{c} = J\dot{v} + \dot{J}v$；实现中 $\dot{J}v$ 在加速度差分中相消，故用 $jar = J\dot{v} - a_{ref}$。

上述显式形式等价于 MuJoCo 官方文档中的逆问题优化表述：

$$f = \arg\min_{f} \;\frac{1}{2}f^{T} R f + f^{T} \left( J\dot{v} - a_{ref} \right)
\quad \text{s.t.} \; f \in \Omega$$

无约束 KKT 条件 $Rf + (J\dot{v} - a_{ref}) = 0$ 给出 $f = -R^{-1}(J\dot{v} - a_{ref})$，与上式显式形式一致。

与前向对偶问题相比，二次项仅含对角矩阵 $R$（见 §2.6），不含 $A$，因此标量约束可逐行解析求解，无需数值迭代。可行集 $\Omega$ 按约束类型解耦（等式、限位、接触等）。$R \to 0$（硬约束极限）时逆问题无定义——例如推墙不动无法仅从运动学恢复接触力；MuJoCo 软化约束模型（Todorov, 2011）的设计动机之一，即是使逆动力学具有唯一解析解。NoSlip（§2.13）在摩擦维上主动令 $R = 0$。开启后，这些维的逆动力学以及 `fwdinv` 不再对应 §2.4 的那个凸问题。

#### `mj_invConstraint` 解析规则

在显式公式 $f_i = -D_i \cdot jar_i$ 基础上，对 $f \in \Omega$ 做逐行投影。记 $D_i = 1/R_i$（`efc_D`），$jar_i = (J\dot{v})_i - a_{ref,i}$。对标 `mj_invConstraint` 的逐行规则：

| 约束类型 | 规则 |
|---------|------|
| 等式 | $f_i = -D_i \cdot jar_i$（始终施加二次型代价） |
| 关节限位 / 接触法向 / 金字塔摩擦 | $jar_i \geq 0 \Rightarrow f_i = 0$；$jar_i < 0 \Rightarrow f_i = -D_i \cdot jar_i$ |
| 椭圆摩擦锥 | 接触内二次约束二次规划（QCQP），MuJoCo 有解析处理（见官方论文） |
| 摩擦损耗 | 盒约束 $\|f\| \leq \eta$，投影求解 |

### 4.4. 离散时间逆动力学（InvDiscrete）
§4.2–§4.3 的逆动力学公式在连续时间下成立：`qacc` 被解释为瞬时广义加速度 $\dot{v}$。仿真一步后，用户常将有限差分

$$a_d = \frac{v_{t+h} - v_t}{h}$$

写入 `qacc` 并调用 `mj_inverse`。当积分器对 dof 阻尼做隐式处理时，正向有效方程为 $(M + hB')a = qfrc_{net}$，而非 $Ma = qfrc_{net}$；若直接把 $a_d$ 当作连续 $\dot{v}$ 代入 §4.2/§4.3 组装式，前向动力学（FD）与逆动力学（ID）将对不上。

`invdiscrete` 标志（`mjENBL_INVDISCRETE`）声明：调用 `mj_inverse` 时，输入 `qacc` 应按**离散时间**理解。内部函数 `mj_discreteAcc` 将 $a_d$ 转换为连续等效加速度 $a_c$，供后续 `mj_invConstraint` 与组装使用；计算结束后恢复用户原始 `qacc`。

| 项 | 说明 |
|----|------|
| 标志 | `mjENBL_INVDISCRETE` |
| 输入 | `qacc` 为步初 $(q_t, v_t)$ 下的离散加速度 $a_d = (v_{t+h}-v_t)/h$ |
| 处理 | `mj_discreteAcc`：$a_d \to a_c$，后续 ID 使用 $a_c$ |
| 恢复 | 计算结束后恢复用户原始 `qacc`（外部不可见副作用） |
| 无操作条件 | `eulerdamp` 关闭，或模型无 dof 阻尼：$a_d = a_c$，无需转换 |

#### 正向积分方程（Euler + dof 阻尼）

MuJoCo Euler 分支在 `eulerdamp` 开启时对 dof 粘性阻尼做隐式处理（MuJoCo 积分器）。第 $i$ 个 dof 的阻尼力（被动段，在当前 $v_i$ 处求值）为

$$f_i^{damp} = -v_i\,(a_i + b_i|v_i| + c_i v_i^2)$$

记 $B'_i = a_i + 2b_i|v_i| + 3c_i v_i^2 = \partial f_i^{damp}/\partial v_i$。块级隐式欧拉速度更新为

$$(M + h\,\mathrm{diag}(B'))\,a_c = qfrc_{smooth} + qfrc_{constraint}$$

$$v_{t+h} = v_t + h\,a_c$$

其中 $qfrc_{smooth} = qfrc_{passive} - qfrc_{bias} + qfrc_{actuator} + qfrc_{applied}$。有限差分加速度 $a_d = (v_{t+h}-v_t)/h$ 数值上等于积分解出的 $a_c$，但 ID 公式中的 $Ma$ 项对应**连续动力学**的惯性项；正向实际满足 $(M+hB')a_d = qfrc_{net}$，二者在存在阻尼时不等价。

#### 离散→连续换算推导

由正向方程：

$$qfrc_{net} = (M + hB')\,a_d$$

连续 ID 要求（§4.2/§4.3）：

$$M\,a_c = qfrc_{net}$$

联立得核心换算式：

$$M\,a_c = (M + hB')\,a_d \quad\Rightarrow\quad a_c = M^{-1}(M + hB')\,a_d$$

**验证**（代入 §4.2/§4.3 组装式）：

$$\texttt{qfrc\_inverse} = \texttt{qfrc\_bias} + Ma_c - \texttt{qfrc\_passive} - \texttt{qfrc\_constraint}$$

$$= (M+hB')a_d + \texttt{qfrc\_bias} - \texttt{qfrc\_passive} - \texttt{qfrc\_constraint}$$

$$= qfrc_{smooth} + qfrc_{constraint} + \texttt{qfrc\_bias} - \texttt{qfrc\_passive} - qfrc_{constraint}$$

$$= \tau_{actuator} + \tau_{applied}$$

与正向净主动力一致，故开启 `invdiscrete` 后 FD/ID 可对齐。

#### 算法步骤

`mj_discreteAcc`（`engine_inverse.c`）在 `mj_inverse` 管线中、**`mj_invConstraint` 之前**调用，按 `m->opt.integrator` 分支处理整段 `nv` 自由度。与本节前述公式对应的 **Euler + `eulerdamp`** 分支为：

```mermaid
flowchart LR
    ad["输入 a_d (用户 qacc)"]
    qfrc["qfrc = M*a_d + h*diag(B')*a_d"]
    solve["mj_solveM: a_c = M^{-1} qfrc"]
    id["后续 mj_invConstraint + mj_rne + 组装"]
    restore["恢复用户 qacc"]
    ad --> qfrc --> solve --> id --> restore
```

1. `mj_mulM` 计算 $qfrc = Ma_d$。
2. 对每个 dof $i$：由 `dof_damping`、`dof_dampingpoly` 及关节执行器阻尼在当前 $v_i$ 处求 $B'_i$，并累加 $qfrc_i \mathrel{+}= h B'_i a_{d,i}$（等价于 $(M + h\,\mathrm{diag}(B'))a_d$）。
3. `mj_solveM` 解 $a_c = M^{-1} qfrc$，结果写回 `d->qacc`。
4. `mj_inverse` 完成 `mj_invConstraint`、`mj_rne` 与组装后，恢复用户写入的原始 $a_d$。

积分器为 `mjINT_IMPLICIT` / `mjINT_IMPLICITFAST` 时：先 `mjd_smooth_vel` 得到 $\partial(M\dot v + c)/\partial\dot v$，构造稀疏的 $M - h\,\partial(\cdot)/\partial\dot v$ 再与 `qacc` 相乘得到 $qfrc$，同样经 `mj_solveM` 得到连续等效 $a_c$（实现细节见下文「适用范围」）。`mjINT_DISCRETE` 在无 IPC 时由逆动力学管线隐式处理，此处无额外换算；`mjINT_RK4` 不支持离散逆动力学。

$B'_i$ 在当前 $v_i$ 处求值，与正向 Euler 积分一致。

#### 与 `fwdinv` 互验的关系

`mj_compareFwdInv` 在 `mj_forward` 后用**连续约束解** `qacc` 做 ID。若同时开启 `fwdInv` 与 `invDiscrete` 且存在 dof 阻尼，`solver_fwdinv[1]`（主动力差）可能偏大，属预期行为。独立调用 `mj_inverse`、且 `qacc` 来自仿真有限差分 $(v_{t+h}-v_t)/h$ 时，应开启 `invDiscrete`；`fwdInv` 逐步诊断场景通常不开启 `invDiscrete`。

#### 适用范围与限制

- **支持**：Euler 积分器 + `eulerdamp` 开启 + 存在 dof 阻尼多项式。
- **无操作**：`eulerdamp` 关闭或无阻尼（$B'=0$，$a_c=a_d$）。
- **不支持**：RK4 积分器（MuJoCo 报错退出）。
- **本节公式侧重**：Euler + 块对角 $B'$。正向侧，三种速度隐式积分器的公共更新见 §5.4.2，Euler 的 $D$ 与无阻尼退回见 §5.4.3，discrete 的有效度量与 `qacc` 含义见 §5.4.4。本节给出逆问题侧的 $a_d \to a_c$ 换算。
- **其它积分器（实现）**：`mj_discreteAcc` 对 `mjINT_IMPLICIT` / `mjINT_IMPLICITFAST` 使用 $M - h\,\partial(M\dot{v}+c)/\partial\dot{v}$ 的稀疏形式（`mjd_smooth_vel`、`qDeriv`），不再展开逐式推导；程序实现对照见 [`mujoco程序实现整理.md`](../mujoco程序实现整理/mujoco程序实现整理.md)。

实现：`engine_inverse.c` 中的 `mj_discreteAcc`。

### 4.5. `mj_inverse` 计算管线
顶层函数 `mj_inverse` 在给定 `qpos`、`qvel` 及**调用方预先设置的** `qacc` 下，计算 `qfrc_inverse`。计算序列如下：

1. **`mj_invPosition`**（同 `mj_fwdPosition` 子集）：正向运动学、复合刚体惯性、组装 $M$、接触检测、约束 Jacobian 与残差
2. **`mj_invVelocity`**（同 `mj_fwdVelocity` 子集）：速度、被动力 `qfrc_passive`、参考约束加速度 $a_{ref}$
3. **可选 `INVDISCRETE`**：若 `mjENBL_INVDISCRETE` 开启且积分器非 RK4，按 §4.4 将离散时间 `qacc`（$a_d$）转换为连续等效加速度 $a_c$；计算结束后恢复用户原始 `qacc`
4. **`mj_invConstraint`**：按 §4.3 解析求约束力，**无迭代**
5. **`mj_rne`**：计算 `qfrc_bias`（`flg_acc=0`）
6. **组装**：`qfrc_inverse = qfrc_bias + M*qacc - qfrc_passive - qfrc_constraint`（第 3 步若已转换，此处 `qacc` 为 $a_c$）

```mermaid
flowchart TD
    input["输入: qpos, qvel, qacc"]
    pos["mj_invPosition: 运动学 + CRBA + 约束 Jacobian"]
    vel["mj_invVelocity: 速度 + qfrc_passive + aref"]
    disc["可选 mj_discreteAcc (§4.4)"]
    invC["mj_invConstraint: 解析求 f"]
    rne["mj_rne: qfrc_bias"]
    out["qfrc_inverse 组装"]
    input --> pos --> vel --> disc --> invC --> rne --> out
```

`mj_forward` 从力映射到加速度（约束求解为数值迭代），`mj_inverse` 从加速度映射到力（约束为解析）。二者在数学上互为逆，但前向求解器常提前终止，数值上未必严格互逆。MuJoCo 可通过 `fwdinv` 标志在每步末调用 `mj_compareFwdInv`，将差异记入 `solver_fwdinv`，用于诊断前向牛顿求解是否充分收敛。连续时间 ID 假设见 §4.2；离散仿真观测加速度的处理见 §4.4。

## 5. Mujoco文档中的前向动力学求解和积分
主要参考mujoco的文档，补充了一些不连贯或者有异议的内容。

#### 5.1. Mujoco的积分和求解流程总览
这里重点关注积分和求解涉及的部分，在某一个时刻$t$，已知系统状态$q_{t},\ \ v_{t}$，

**Step
0.无约束前向动力学，计算t时刻无约束加速度**${\dot{\mathbf{v}}}_{\mathbf{smooth}}$

无约束的动力学方程：

$$M\dot{v} + c = \tau$$

其中 $\tau$ 为进入约束求解前的净主动力（`qfrc_smooth`），分解见 **§3.1**（passive − bias + applied + actuator）。

是一个线性方程，直接线性求解${\dot{v}}_{smooth} = M^{- 1}(\tau - c)$

**Step
1.带约束的前向动力学，计算**$\mathbf{t}$**时刻加速度**$\dot{v}$**：**

列写并求解$t$时刻的系统动力学方程，此时位置和速度均已知，可解得未知的$a_{t}$。方程为：

$$M\dot{v} + c = \tau - J^{T}R^{- 1}\left( J\dot{v} + \dot{J}v - a_{ref} \right)$$

看形式这似乎是一个线性方程？那么为什么要用非线性求解器（Newton法和非线性cg法）呢？

猜测1：但是这个引入了约束reduce的线性方程，可能未必有解，使用优化方法可以确保求得最小二乘解。

猜测 2：针对带friction的模型，有hubort项，这是非线性代数方程？

**Step
2.积分，计算**$\mathbf{t + h}$**时刻的系统状态**$\mathbf{q}_{\mathbf{t + h}}\mathbf{,\ \ }\mathbf{v}_{\mathbf{t + h}}$**：**

对于隐式积分器，

$$M\dot{v} + c = \tau - J^{T}R^{- 1}\left( J\dot{v} + \dot{J}v - a_{ref} \right)$$

#### 5.2. Mujoco的无约束求解
在每个step中，无约束的动力学方程：

$$M\dot{v} + c = \tau$$

同上，$\tau$ 含执行器项 $\tau_{\text{actuator}}$（**§3.6**）及其与 passive、applied 的汇编（**§3.1**）。

是一个线性方程，直接线性求解得到${\dot{v}}_{smooth} = M^{- 1}(\tau - c)$。

如果系统无约束，该加速度即为此时刻的加速度：${\dot{v}}_{smooth} = \dot{v}$，并参与后续积分。如果有约束，${\dot{v}}_{smooth}$后续作为中间量使用。

#### 5.3. Mujoco的约束求解
mj_fwdConstraint函数实现约束求解，即在某一个时刻$t$，已知系统状态$q_{t},\ \ v_{t}$，进行（带约束下的）前向动力学，计算${\dot{v}}_{t}$。

Mujoco中支持newton和cg求解法，处理的是以下形式的方程：

t时刻的动力学方程

$$M\dot{v} + c = \tau - J^{T}R^{- 1}\left( J\dot{v} + \dot{J}v - a_{ref} \right)$$

即

$$f = M\dot{v} + c - \tau + J^{T}R^{- 1}\left( J\dot{v} + \dot{J}v - a_{ref} \right) = 0$$

对应的优化问题为：

$$\left( \dot{v},\dot{\omega} \right) = \arg\min_{(x,y)}\left. \parallel x - M^{- 1}(\tau - c) \right.\parallel_{M}^{2} + \left. \parallel y - a_{ref} \right.\parallel_{R^{- 1}}^{2}$$

$$\text{subject to }J_{\mathcal{E}}x_{\mathcal{E}} - y_{\mathcal{E}} = 0,J_{\mathcal{F}}x_{\mathcal{F}} - y_{\mathcal{F}} = 0,J_{\mathcal{C}}x_{\mathcal{C}} - y_{\mathcal{C}} \in \mathcal{K}^{*}$$

mujoco还支持pgs方法，处理的是对偶形式的优化问题和动力学方程。

NoSlip 不是第三种主求解器。`noslip_iterations` 为正时，Newton、CG 或 PGS 结束之后，按 §2.13 只重解摩擦维。随后用后处理得到的约束力改写关节空间的量，主求解器原先写出的加速度被这一步覆盖：

$$q_{\mathrm{frc}} = J^T f, \qquad \dot{v} = \dot{v}_{\mathrm{smooth}} + M^{-1} q_{\mathrm{frc}}$$

##### 5.3.1. 迭代初值选择warmstart
Mujoco中newton和cg求解法，需要设置迭代初值（warmstart()函数中实现），mujoco对无约束加速度${\dot{\mathbf{v}}}_{\mathbf{smooth}}$和上一步加速度$\dot{v} = {\dot{v}}_{warmstart}$，分别计算优化目标函数（高斯项），选择一个gauss较小的为初值

$$cost = \left. \parallel\dot{v} - M^{- 1}(\tau - c) \right.\parallel_{M}^{2} + \left. \parallel\dot{\omega} - a_{ref} \right.\parallel_{R^{- 1}}^{2} = \left( \dot{v} - M^{- 1}(\tau - c) \right)^{T}M\left( \dot{v} - M^{- 1}(\tau - c) \right) + \left( \dot{\omega} - a_{ref} \right)^{T}R^{- 1}\left( \dot{\omega} - a_{ref} \right)$$

注意对于高斯惯性项$\left( \dot{v} - M^{- 1}(\tau - c) \right)^{T}M\left( \dot{v} - M^{- 1}(\tau - c) \right)$，有${\dot{\mathbf{v}}}_{\mathbf{smooth}}\mathbf=}M^{- 1}(\tau - c)$（无约束加速度求解），所以${\dot{\mathbf{v}}}_{\mathbf{smooth}}$的高斯惯性项为0，只需要计算其高斯约束项。

##### 5.3.2. Newton迭代
用Newton法求解动力学方程$f = M\dot{v} + c - \tau + J^{T}R^{- 1}\left( J\dot{v} + \dot{J}v - a_{ref} \right) = 0$，$\dot{v}$为待求解变量，所以，其一阶导（优化目标函数的海森阵）为$H = \frac{\delta f}{\delta\dot{v}}$，

$$H = \frac{\delta f}{\delta\dot{v}} = M + J^{T}R^{- 1}J$$

注意方程$f = M\dot{v} + c - \tau + J^{T}R^{- 1}\left( J\dot{v} + \dot{J}v - a_{ref} \right) = 0$中$c$、$\dot{J}v$、$\tau$、$a_{ref}$、等均为常量（因为固定时间t），上面$H$的形式是精确的。

那么，根据牛顿迭代法，迭代式为：

$${\dot{v}}^{k + 1} = {\dot{v}}^{k} - H^{- 1}f({\dot{v}}^{k})$$

而mujuco中
实际上是阻尼牛顿法，在每一步迭代中，计算$search = - H^{- 1}f({\dot{v}}^{k})$作为初始线搜索方向，然后沿此方向搜索一个最优的步长$\alpha$，使得对应的${\dot{v}}^{k + 1} = {\dot{v}}^{k} - \alpha H^{- 1}f\left( {\dot{v}}^{k} \right) = {\dot{v}}^{k} + \alpha \bullet search$，能令原始优化目标函数$cost()$值最小，最接近最优值。所以迭代式为：

$${\dot{v}}^{k + 1} = {\dot{v}}^{k} - \alpha H^{- 1}f\left( {\dot{v}}^{k} \right) = {\dot{v}}^{k} + \alpha \bullet search$$

牛顿迭代的流程为：

1 **迭代前**：

1.1 计算迭代量：

计算铰空间约束力$R^{- 1}\left( J\dot{v} - a_{ref} \right)$、约束状态（摩擦一次or二次，单边约束生效or无效）、gauss项

计算海森阵$H = \frac{\delta f}{\delta\dot{v}} = M + J^{T}R^{- 1}J$

计算海森阵分解$L$，根据$H = LL^{T}$

计算梯度（方程残差）$f({\dot{v}}^{0}) = M\dot{v} + c - \tau + J^{T}R^{- 1}\left( J\dot{v} + \dot{J}v - a_{ref} \right)$，和增量（search方向）$search = - H^{- 1}f({\dot{v}}^{0})$

2 迭代：

2.1线搜索计算最优步长$\alpha$

2.2更新解${\dot{v}}^{k + 1} = {\dot{v}}^{k} + \alpha \bullet search$，及辅助量$M{\dot{v}}^{k + 1}$、$J{\dot{v}}^{k + 1} - a_{ref}$

2.3更新迭代量：

更新铰空间约束力$R^{- 1}\left( J{\dot{v}}^{k + 1} - a_{ref} \right)$、约束状态（摩擦一次/二次，不等式生效/无效）、gauss项

更新H矩阵的分解$H = LL^{T}$，计算 $L^{new}L^{newT} = LL^{T} \pm xx^{T}$

更新梯度（方程残差）$f({\dot{v}}^{k + 1}) = M{\dot{v}}^{k + 1} + c - \tau + J^{T}R^{- 1}\left( J{\dot{v}}^{k + 1} + \dot{J}v - a_{ref} \right)$，和增量（search方向）$search = - H^{- 1}f({\dot{v}}^{k + 1})$

2.4收敛判定：计算2次迭代的gauss项变化$improvement = scale \bullet (cost^{k} - cost^{k + 1})$，如果$improvement$收敛或梯度$f({\dot{v}}^{k + 1})$，则迭代收敛

注意：$H = M + J^{T}R^{- 1}J$，似乎是常量，为什么需要更新？因为约束的状态可能随着迭代求解值$\dot{v}$而改变，不等式约束可能起效或不起效（根据计算的λ），friction可能提供一次或二次贡献（根据huber函数）

##### 5.3.3. 线搜索
Mujoco通过线搜索确定最优的迭代步长$\alpha$。这是一个一维优化问题，优化变量为$\alpha$，目标函数为$G = \left. \parallel x - M^{- 1}(\tau - c) \right.\parallel_{M}^{2} + \left. \parallel y - a_{ref} \right.\parallel_{R^{- 1}}^{2}$，搜索还需要用到一阶、二阶导$\mathbf{deriv}\left[ \mathbf{0} \right]\mathbf=}\frac{\mathbf{dG}}{d\alpha}\mathbf{,\ \ }\mathbf{deriv}\left[ \mathbf{1} \right]\mathbf=}\frac{\mathbf{d}^{\mathbf{2}}\mathbf{G}}{d\alpha^{2}}$**。根据驻点条件，需要找一阶导方程**$\mathbf{deriv}\left[ \mathbf{0} \right]\mathbf= 0}$**的解，对收敛判定准则为**：$\mathbf{deriv}\left[ \mathbf{0} \right] < gtol$，$gtol$是一个接近0的容差。

线搜索的整体流程大概为：

1\. 初始 Newton 步：

在$\alpha = \mathbf{0}$（$\dot{v}$不更新）和一个牛顿步$\alpha = \mathbf{0}\  - \frac{\mathbf{deriv}\left[ \mathbf{0} \right]}{\mathbf{deriv}[\mathbf{1}]}$处评估cost和导数，并判定是否收敛

2\. 单侧搜索

Newton迭代$\alpha^{new} = \alpha^{old}\  - \frac{\mathbf{deriv}\left[ \mathbf{0} \right](\alpha^{old})}{\mathbf{deriv}[\mathbf{1}](\alpha^{old})}$，newton步将$\alpha$往导数$\mathbf{deriv}\left[ \mathbf{0} \right]$的零点方向移动，迭代直到导数$\mathbf{deriv}\left[ \mathbf{0} \right]$改变符号或满足收敛条件。

如果$\mathbf{deriv}\left[ \mathbf{0} \right]$变号，表明建立了包围最优点（$\mathbf{deriv}\left[ \mathbf{0} \right] = 0$）的区间 \[p1,
p2\] 

3\. 区间搜索(Bracketed search)

一旦找到包围区间\[p1,
p2\]，评估三个候选点:p1next（p1的下一个牛顿步，$\alpha^{1next} = \alpha^{1} - - \frac{\mathbf{deriv}\left[ \mathbf{0} \right](\alpha^{1})}{\mathbf{deriv}[\mathbf{1}](\alpha^{1})}$）、p2next (p1的下一个牛顿步)和中点 pmid，检查它们是否收敛
(导数 \< gtol)，并选择cost最小的一个。

如果不收敛，尝试缩小区间边界\[p1, p2\]  ，在updateBracket()中实现，

在3个候选点中查找，选择能缩小区间的点

如果当前边界点的导数为负,选择导数更接近零(更大)的候选点替换它

如果当前边界点的导数为正,选择导数更接近零(更小)的候选点替换它

如果无法更新区间，返回中点作为最佳近似 

###### 5.3.3.1. 容差计算
首先计算scale，用于后续线搜索的高斯项的（相对步长$\alpha$的）梯度的容差的计算。Scale取的是质量阵M的对角元的和的倒数：

$$scale = \frac{1}{M(1,1) + \ldots + M(nv,nv)}$$

后续在CGsearch部分计算线搜索的针对一阶导数的容差：

$$gtol = tolerance*lstolerance*\frac{|search|}{scale}$$

$tolerance$和$lstolerance$又option设置，一般为$tolerance = 1e^{- 8}$或$lstolerance = 1e^{- 2}$，代入scale：

$$\ gtol = 1e^{- 11}*|search|*\left( M(1,1) + \ldots + M(nv,nv) \right)$$

考虑：对$\alpha$的一阶导的量纲与高斯项量纲一致，那么加速度增量search越大、或者质量越大，迭代容差也越大，这似乎是合理的。

###### 5.3.3.2. Cost计算
线搜索过程中，对每一个步长$\alpha$，需要评估其目标函数（也就是高斯项）的大小，还需要评估其对$\alpha$的导数，用于方向判定。

原始优化问题为：

$$\left( \dot{v},\dot{\omega} \right) = \arg\min_{(x,y)}\left. \parallel x - M^{- 1}(\tau - c) \right.\parallel_{M}^{2} + \left. \parallel y - a_{ref} \right.\parallel_{R^{- 1}}^{2}$$

$$\text{subject to }J_{\mathcal{E}}x_{\mathcal{E}} - y_{\mathcal{E}} = 0,J_{\mathcal{F}}x_{\mathcal{F}} - y_{\mathcal{F}} = 0,J_{\mathcal{C}}x_{\mathcal{C}} - y_{\mathcal{C}} \in \mathcal{K}^{*}$$

其目标函数为：

$$cost = \left. \parallel\dot{v} - M^{- 1}(\tau - c) \right.\parallel_{M}^{2} + \left. \parallel\dot{\omega} - a_{ref} \right.\parallel_{R^{- 1}}^{2} = \left( \dot{v} - M^{- 1}(\tau - c) \right)^{T}M\left( \dot{v} - M^{- 1}(\tau - c) \right) + \left( \dot{\omega} - a_{ref} \right)^{T}R^{- 1}\left( \dot{\omega} - a_{ref} \right)$$

其中$\dot{\omega} = J\dot{v} + \dot{J}v$,所以：

$$cost = \left( \dot{v} - M^{- 1}(\tau - c) \right)^{T}M\left( \dot{v} - M^{- 1}(\tau - c) \right) + \left( J\dot{v} + \dot{J}v - a_{ref} \right)^{T}R^{- 1}\left( J\dot{v} + \dot{J}v - a_{ref} \right)$$

先考虑高斯惯性项部分（右端第一项），对于${\dot{v}}^{new} = {\dot{v}}^{old} + \alpha \bullet search$，其cost为：

$$\cos t_{1} = \left( \dot{v} - M^{- 1}(\tau - c) \right)^{T}M\left( \dot{v} - M^{- 1}(\tau - c) \right) = \left( {\dot{v}}^{old} - M^{- 1}(\tau - c) + \alpha \bullet search \right)^{T}M\left( {\dot{v}}^{old} - M^{- 1}(\tau - c) + \alpha \bullet search \right)$$

注意其中的待优化变量是$\alpha$，这是一个关于$\alpha$的二次多项式，展开为：

$$\left( {\dot{v}}^{old} - M^{- 1}(\tau - c) + \alpha \bullet search \right)^{T}M\left( {\dot{v}}^{old} - M^{- 1}(\tau - c) + \alpha \bullet search \right)$$

$$= \left( {\dot{v}}^{old} - M^{- 1}(\tau - c) \right)^{T}M\left( {\dot{v}}^{old} - M^{- 1}(\tau - c) \right) + \alpha \bullet search^{T}M\left( {\dot{v}}^{old} - M^{- 1}(\tau - c) \right) + \left( {\dot{v}}^{old} - M^{- 1}(\tau - c) \right)^{T}M\alpha \bullet search + \alpha^{2} \bullet search^{T}M \bullet search$$

$$= \left( {\dot{v}}^{old} - M^{- 1}(\tau - c) \right)^{T}M\left( {\dot{v}}^{old} - M^{- 1}(\tau - c) \right) + 2\alpha \bullet search^{T}M\left( {\dot{v}}^{old} - M^{- 1}(\tau - c) \right) + \alpha^{2} \bullet search^{T}M \bullet search$$

可以将多项式分为:

常数项$\left( {\dot{v}}^{old} - M^{- 1}(\tau - c) \right)^{T}M\left( {\dot{v}}^{old} - M^{- 1}(\tau - c) \right)$、

一次项$2\alpha \bullet search^{T}M\left( {\dot{v}}^{old} - M^{- 1}(\tau - c) \right)$

二次项$\alpha^{2} \bullet search^{T}M \bullet search$，

（mujoco计算的，相比这里的式子，多了系数0.5）

再考虑高斯约束项部分（右端第二项），与之前类似的引入${\dot{v}}^{new} = {\dot{v}}^{old} + \alpha \bullet search$，其cost为：

$$\cos t_{2} = \left( J\dot{v} + \dot{J}v - a_{ref} \right)^{T}R^{- 1}\left( J\dot{v} + \dot{J}v - a_{ref} \right) = \left( J{\dot{v}}^{old} + \dot{J}v - a_{ref} + \alpha J \bullet search \right)^{T}R^{- 1}\left( J{\dot{v}}^{old} + \dot{J}v - a_{ref} + \alpha J \bullet search \right)$$

这仍然是一个关于$\alpha$的二次多项式，展开为：

$$\left( J{\dot{v}}^{old} + \dot{J}v - a_{ref} + \alpha J \bullet search \right)^{T}R^{- 1}\left( J{\dot{v}}^{old} + \dot{J}v - a_{ref} + \alpha J \bullet search \right) = \left( J{\dot{v}}^{old} + \dot{J}v - a_{ref} \right)^{T}R^{- 1}\left( J{\dot{v}}^{old} + \dot{J}v - a_{ref} \right) + \alpha(J \bullet search)^{T}R^{- 1}\left( J{\dot{v}}^{old} + \dot{J}v - a_{ref} \right) + \left( J{\dot{v}}^{old} + \dot{J}v - a_{ref} \right)^{T}R^{- 1}\alpha J \bullet search + \alpha^{2}(J \bullet search)^{T}R^{- 1}J \bullet search$$

$$= \left( J{\dot{v}}^{old} + \dot{J}v - a_{ref} \right)^{T}R^{- 1}\left( J{\dot{v}}^{old} + \dot{J}v - a_{ref} \right) + 2\alpha(J \bullet search)^{T}R^{- 1}\left( J{\dot{v}}^{old} + \dot{J}v - a_{ref} \right) + \alpha^{2}(J \bullet search)^{T}R^{- 1}J \bullet search$$

将多项式分为:

常数项$\left( J{\dot{v}}^{old} + \dot{J}v - a_{ref} \right)^{T}R^{- 1}\left( J{\dot{v}}^{old} + \dot{J}v - a_{ref} \right)$

一次项$2\alpha(J \bullet search)^{T}R^{- 1}\left( J{\dot{v}}^{old} + \dot{J}v - a_{ref} \right)$

二次项$\alpha^{2}(J \bullet search)^{T}R^{- 1}J \bullet search$

（注意mujoco计算的，相比这里的式子，多了系数0.5）

在线搜索的每一步中，需要计算目标函数值，以评估当前$\alpha$的优劣。Mujoco在CGupdateConstraint和CGprepare中预先计算其中的一次、二次项的系数以及常数项（这些是常量），高斯惯性项和约束项的常量分别存储在quadGauss\[3\]和quad\[3\]中；

然后，mujoco在CGeval中将预计算的系数乘上$\alpha$，得到总高斯项的一次、二次和常数项，并放入quadGauss\[3\]；并将总高斯项、高斯项对$\alpha$的一阶
、二阶导放入mjCGpnt中。

###### 5.3.3.3. 备忘1 
为什么第一个牛顿迭代步，使用$\alpha_{1} = \alpha_{0} - \frac{deriv0[ 0]}{deriv0[ 1]}$？

高斯项对$\alpha$的一阶导：

$$2\alpha \bullet search^{T}M \bullet search + 2 \bullet search^{T}M\left( {\dot{v}}^{old} - M^{- 1}(\tau - c) \right) + 2\alpha(J \bullet search)^{T}R^{- 1}J \bullet search + 2(J \bullet search)^{T}R^{- 1}\left( J{\dot{v}}^{old} + \dot{J}v - a_{ref} \right)$$

高斯项对$\alpha$的二阶导：

$$2 \bullet search^{T}M \bullet search + 2(J \bullet search)^{T}R^{- 1}J \bullet search$$

所以，$\frac{deriv[ 0]}{deriv[ 1]}\  = \alpha + \frac{2 \bullet search^{T}M\left( {\dot{v}}^{old} - M^{- 1}(\tau - c) \right) + 2(J \bullet search)^{T}R^{- 1}\left( J{\dot{v}}^{old} + \dot{J}v - a_{ref} \right)}{2 \bullet search^{T}M \bullet search + 2(J \bullet search)^{T}R^{- 1}J \bullet search} = \alpha + \frac{search^{T}M\left( {\dot{v}}^{old} - M^{- 1}(\tau - c) \right) + (J \bullet search)^{T}R^{- 1}\left( J{\dot{v}}^{old} + \dot{J}v - a_{ref} \right)}{search^{T}M \bullet search + (J \bullet search)^{T}R^{- 1}J \bullet search}$

代入$search = - H^{- 1}f({\dot{v}}^{k})$

$$H = M + J^{T}R^{- 1}J$$

$$f({\dot{v}}^{k}) = M\dot{v} + c - \tau + J^{T}R^{- 1}\left( J\dot{v} + \dot{J}v - a_{ref} \right)$$

代入？有点复杂

###### 5.3.3.4. 备忘2
考虑高斯项对$\alpha$的二阶导：

$$derive[ 1] = 2 \bullet search^{T}M \bullet search + 2(J \bullet search)^{T}R^{- 1}J \bullet search$$

的物理意义

高斯项相对$\alpha$是一个二次函数，二阶导的正负性决定开口方向，若$derive[ 1] > 0$，表明斜率$derive[ 0]$在增加，开口向上；若$derive[ 1] < 0$，表明斜率$derive[ 0]$在减小，开口向下；

所以mujoco中有$derive[ 1] > 0$的判定

##### 5.3.4. 关节限位约束的Lambda正负性辨析
线搜索中，在计算高斯约束项贡献的同时，对于关节限位（因为是不等式约束），mujoco会检查拉氏乘子非负条件。新的步长$\alpha$对应的加速度解为${\dot{v}}^{new} = {\dot{v}}^{old} + \alpha \bullet search$，根据上面的推导$\lambda = R^{- 1}(\dot{w} - a_{ref})$，$R^{- 1} > 0$，所以拉氏乘子非负要求$\dot{w} - a_{ref} \geq 0$。

这里需要注意的是，mujoco中对关节限位约束，计算的$J$和$a_{ref}$都是加了一个负号的，对应这里式子中的$- J$和$- a_{ref}$，所以代码中的判定实际上是要求：

$$- (J{\dot{v}}^{old} - a_{ref} + \alpha J \bullet search) < 0$$

$$- (J({\dot{v}}^{old} + \alpha \bullet search) - a_{ref}) < 0$$

$$- (J{\dot{v}}^{new} - a_{ref}) < 0$$

只有满足该条件才需要累加相应高斯约束项。

同样的，在每一步迭代更新约束力和gauss项时，mujoco使用$Jaref = - (J{\dot{v}}^{new} - a_{ref})$判定正负，只有满足

$$Jaref = - (J{\dot{v}}^{new} - a_{ref})\  < 0$$

才应用约束力，并累加对应gauss项；否则约束力置0，gauss项无贡献

为什么mujoco中对关节限位约束，计算的d-\>efc_J、d-\>efc_aref、d-\>efc_pos与这里式子里的
$J$和$a_{ref}$和$r$是负号的关系？？我们这里从头梳理下：

动力学方程为：

$$M\dot{v} + c - \tau + J^{T}R^{- 1}\left( J\dot{v} + \dot{J}v - a_{ref} \right) = 0$$

隐含的约束条件是：

$$\dot{\omega} = a_{ref} - Rf$$

对于关节限位不等式约束，要求

$$q_{1} \leq q \leq q_{2}$$

$$C = q_{1} - q \leq 0$$

$$C = q - q_{2} \leq 0$$

所以

$$C_{q} = - 1,\ \ 下限约束$$

$$C_{q} = 1,\ \ 上限约束$$

Mujoco计算与此相反，所以mujoco计算的是$- J$。

而$a_{ref} = - B\omega - Kr$，这里需要用到约束违约$r$和约束一阶导$\omega$。约束违约为：

$$C = q_{1} - q,\ \ 下限约束$$

$$C = q - q_{2},\ \ 上限约束$$

而mujoco的计算是：

$$r = - \left( q_{1} - q \right)\ 下限约束$$

$$r = \left( q_{2} - q \right)\ 上限约束$$

与约束方程对比可知，mujoco计算$r = - C$，也是约束方程的负值。

由于mujoco计算的约束一阶导$\omega = J_{mujoco}q = - Jq$，自然$\omega$也是$\dot{C}$的负值。

所以需要注意，如果将关节限位不等式约束写为标准的$\leq$格式，mujoco对不等式约束计算的$J$和$a_{ref}$实际上都是加了一个负号的。

回头考虑动力学方程$M\dot{v} + c - \tau + J^{T}R^{- 1}\left( J\dot{v} + \dot{J}v - a_{ref} \right) = 0$，由于约束项$J^{T}R^{- 1}\left( J\dot{v} + \dot{J}v - a_{ref} \right)$中负号二次相乘抵消，不影响动力学方程中的结果。

回头考虑优化目标函数$cost = \left( \dot{v} - M^{- 1}(\tau - c) \right)^{T}M\left( \dot{v} - M^{- 1}(\tau - c) \right) + \left( J\dot{v} + \dot{J}v - a_{ref} \right)^{T}R^{- 1}\left( J\dot{v} + \dot{J}v - a_{ref} \right)$，这里的高斯约束项同样负号二次相乘抵消，也不影响结果。

但是在$J$、$a_{ref}$或者$r$被单独使用的时候，增加的负号就会有影响了，比如这里讨论的拉氏乘子非负条件$\lambda \geq 0$。

#### 5.4. Mujoco文档的数值积分部分

> 主要参考：[Computation — Numerical integration](https://mujoco.readthedocs.io/en/stable/computation/index.html#numerical-integration)；实现见 `mj_Euler`、`mj_implicit`、`mj_discrete`、`mj_RungeKutta`（[`engine_forward.c`](../../src/engine/engine_forward.c)）。

Mujoco 提供 5 类积分算法：Euler、implicit、implicitfast、discrete、RK4。前三种共用 §5.4.2 的速度隐式更新，差别只在导数矩阵 $D$ 收进哪些力；模型没有需要隐式处理的阻尼时，Euler 退回半隐式欧拉。`discrete` 把位置刚度也折进有效惯量，并和约束求解合成同一步。RK4 是显式四阶多步。

##### 5.4.1. 欧拉积分格式
显式欧拉积分：

$$\begin{aligned}
 & velocity:v_{t + h} = v_{t} + ha_{t}\\
 & position:q_{t + h} = q_{t} + hv_{t}
 \end{aligned}$$

这些格式里的 $q + hv$ 只适用于平动。球关节和自由关节的姿态是四元数，旋转向量要经指数映射叠上去，实现是 `mj_integratePos`。

将速度–位置关系改为用新速度更新位置，得到半隐式欧拉：

$$\begin{aligned}
 & v_{t + h} = v_{t} + ha_{t} \\
 & q_{t + h} = q_{t} + hv_{t + h}
\end{aligned}$$

再把加速度改到 $t+h$ 处求值，得到全隐式欧拉：

$$v_{t + h} = v_{t} + ha_{t + h}$$

$$q_{t + h} = q_{t} + hv_{t + h}$$

显式欧拉 MuJoCo 不实现。半隐式欧拉是 Euler 在没有隐式阻尼时的更新（§5.4.3）。全隐式的右端加速度在下一步，不能直接代入。Euler、implicit、implicitfast 都不迭代这个非线性方程，而是只对速度做一次牛顿步，得到 §5.4.2 的更新；三者的差别是 $D$ 里收进哪些力。

##### 5.4.2. 速度隐式欧拉

连续前向动力学（§5.2、§5.3）把加速度写成当前速度的函数。约束力记为 $f$，净广义力是 $\tau - c + J^{T}f$：

$$a(v) = M^{-1}\big(\tau(v) - c(v) + J^{T} f(v)\big)$$

速度隐式欧拉要满足

$$v_{t+h} = v_t + h\, a(v_{t+h})$$

位置仍用新速度，$q_{t+h} = q_t + h v_{t+h}$。线性化只对 $v$ 展开、不把 $q_{t+h}$ 代进去，所以叫做 *implicit-in-velocity*。转动只在最后积分位置时走指数映射。

定义力对速度的负导数。阻尼力随速度增大而更负，因此这份 $D$ 在阻尼上是正的：

$$D \equiv -\frac{\partial}{\partial v}\big(\tau(v) - c(v) + J^{T} f(v)\big)$$

$$\frac{\partial a}{\partial v} = -M^{-1} D$$

在 $v_t$ 做一阶展开，相当于牛顿法的一步：

$$\begin{aligned}
v_{t+h}
&= v_t + h\, a(v_{t+h}) \\
&\approx v_t + h\Big(a(v_t) + \frac{\partial a}{\partial v}(v_{t+h} - v_t)\Big) \\
&= v_t + h\, a(v_t) - h M^{-1} D\,(v_{t+h} - v_t)
\end{aligned}$$

左乘 $M$ 后整理，记 $\widehat{M} \equiv M + hD$：

$$(M + hD)\, v_{t+h} = (M + hD)\, v_t + h\, M a(v_t)$$

$$v_{t+h} = v_t + h\, \widehat{M}^{-1} M\, a(v_t)$$

$a(v_t)$ 就是本步前向动力学已经求出的加速度。$\widehat{M}$ 的分解发生在积分阶段；$M$ 在加速度阶段已经分解过，这是额外的一次分解。约束力 $J^{T}f$ 的导数目前不放进 $D$：可以算，但实现复杂，数值上收益不大。所以下面三种积分器的 $D$ 都只来自平滑力。

###### 5.4.2.1. 和残稿符号的对应

残稿把隐式方程写成以 $v_{t+h}$ 为未知量的残差

$$f(v) = M a - \big(\tau - c + \cdots\big) = 0, \qquad a = \frac{v - v_t}{h}$$

并令 $D_{\text{文}} = \partial(\tau - c + \cdots)/\partial v$，牛顿雅可比为 $J_n = M/h - D_{\text{文}}$，一步迭代写成

$$v_{t+h} = v_t - h(M - h D_{\text{文}})^{-1} f(v_t)$$

这和上面的更新是同一式，用的时候要卡准两个符号，否则会得到 $v_{t+h} = v_t$，残稿就是停在这里：

1. 展开点取 $v = v_t$ 时，差分加速度是 $0$，连续前向加速度 $a(v_t)$ 不在这个 $a$ 里面。因此 $f(v_t) = -(\tau_t - c_t + \cdots)$。连续方程成立时 $\tau_t - c_t + \cdots = M a(v_t)$，所以 $f(v_t) = -M a(v_t)$。残差里不能再写一份 $M\dot{v}_t$。
2. $D_{\text{文}} = -D$。阻尼为正时 $D_{\text{文}}$ 为负，于是 $M - h D_{\text{文}} = M + hD = \widehat{M}$。

代回去：

$$v_{t+h} = v_t + h\, \widehat{M}^{-1} M a(v_t)$$

下文的 $D$ 一律用官方的正号。实现里 `qDeriv` 存的是净平滑力对速度的导数，等于 $-D$；积分阶段组装的是 $M - h\,\texttt{qDeriv}$，也就是 $\widehat{M}$。

##### 5.4.3. Euler、implicit、implicitfast

这三种都用 §5.4.2 的更新，$D$ 解析计算。差别是 $D$ 的内容和分解：$L^{T}L$ 还是 $LU$。

###### Euler

$D$ 只有关节阻尼对速度的导数，而且是对角的。$\widehat{M} = M + h\,\mathrm{diag}(B')$ 对称，用 $L^{T}L$，因子在 `mjData.qH`。`mj_EulerSkip` 解

$$(M + h\,\mathrm{diag}(B'))\, a = \texttt{qfrc\_smooth} + \texttt{qfrc\_constraint}$$

再 $v_{t+h} = v_t + h a$。$B'$ 的定义，以及逆问题里 $a_d \to a_c$ 的换算，见 §4.4。

`eulerdamp`（`mjDSBL_EULERDAMP`）关闭，或者模型没有 dof 阻尼、阻尼多项式和关节执行器阻尼时，不再分解 $\widehat{M}$，直接用前向已经求出的 $a_t$ 做半隐式欧拉。

###### implicit

$D$ 含约束力以外的力对速度的导数，包括 RNE 的离心、科氏和陀螺项。稀疏模式限制成和 $M$ 相同，跨运动树支链的肌腱阻尼因此进不了 $D$。$D$ 不对称，不能做 Cholesky；它和 $M$ 同稀疏模式，逆序 $LU$ 没有 fill-in，因子在 `mjData.qLU`。

`mj_implicitSkip` 在 `mjINT_IMPLICIT` 下调用 `mjd_smooth_vel(m, d, flg_bias = 1)` 填 `qDeriv`，组装 $M - h\,\texttt{qDeriv}$，对 `qfrc_smooth + qfrc_constraint` 做稀疏 $LU$，再 `mj_advance`。

###### implicitfast

$D$ 含 implicit 所用的那些力的导数，去掉 RNE 的 $c(v)$。再对称化 $D \leftarrow (D + D^{T})/2$。RNE 导数最贵，而且只在高转速的复杂摆和自旋刚体上变得很快，那些情况用 RK4。去掉它们之后，$D$ 的主要不对称来源没有了，可以用 $L^{T}L$，因子在 `qH`。

同一函数里 `flg_bias = 0`，求解 $(M - h\,\texttt{qDeriv})\, a = qfrc$。独立自由刚体（free body，下面没有带关节的后代）的 `qDeriv` 行可能不对称：全局分解前先把这 6 行 $\widehat{M}$ 重置成 $M$，保证 $L^{T}L$ 有定义；全局求解后再用 `mjd_freeMhat` 把偏置力的精确导数装回 $6\times 6$ 块，做局部 $LU$（`mju_factorLU6`）。这 6 个自由度与系统其余部分解耦，改写这 6 行加速度不影响其它自由度。对这种刚体，implicitfast 和 implicit 的更新相同。

计算量和 Euler 接近。官方对多数模型的推荐是 implicitfast。

**流体项进入 `qDeriv`。** `mjd_smooth_vel` 在 `mjd_passive_vel` 中汇总被动力导数：对惯性盒体调 `mjd_inertiaBoxFluid`，对含椭球流体 geom 的刚体调 `mjd_ellipsoidFluid`（阻力、黏性阻力、Magnus、Kutta、加质量的速度耦合等均解析求导），再写入 `qDeriv`，等价于向 $D$ 叠加 $-\partial \tau_{\text{fluid}}/\partial v$。各力项在局部系的 Jacobian 及 $J^{T}BJ$ 的物理含义见 [theory-1 **§8.7**](mujoco-theory-1-铰接体动力学.md)。`implicitfast` 对流体块与执行器导数一同对称化；自由刚体 6 自由度若含椭球流体，与陀螺项一样可经局部非对称修正（上段）。

###### 自由刚体的陀螺导数

显式积分陀螺力时，惯量不对称的快旋自由刚体会能量增加并发散。上面的局部非对称求解把这份导数补回来。无力作用时动能不增；绕主轴的匀速自旋几乎守恒；翻滚按每步 $(h|\omega|)^{2}$ 的量级轻度耗散。需要长时间守住翻滚能量时用 RK4。`discrete` 对独立自由刚体做同一件事（§5.4.4，`mj_discreteGyro`）。

##### 5.4.4. discrete

前三种保持连续时间的分工：前向动力学算**连续时间**瞬时加速度，积分是后面单独的一步。`discrete` 放弃这一分工：约束求解与对速度、位置的隐式更新合成**一次**运算，方程的解就是本步的状态映射；`mj_discrete` 只调用 `mj_advance`，不再像 §5.4.3 那样在积分阶段另解一次 $\widehat{M}$。

```mermaid
flowchart LR
  subgraph eulerLike [Euler_implicit_implicitfast]
    FD1["mj_forward: 连续 Ma = qfrc"]
    CS1["约束求解 惯性度量 M"]
    INT1["mj_Euler / mj_implicit: 再解 M + hD"]
    FD1 --> CS1 --> INT1
  end
  subgraph discreteFlow [discrete]
    MET["mj_effBuild: 组装 M_hat"]
    CS2["mj_fwdAcceleration: M_hat 下约束与隐式一步"]
    ADV["mj_advance: 仅更新 q,v"]
    MET --> CS2 --> ADV
  end
```

###### 从 §5.4.2 的速度隐式到位置也隐式

§5.4.2 的 *implicit-in-velocity* 只把加速度对 $v_{t+h}$ 做一阶牛顿步；位置仍用半隐式关系 $q_{t+h} = q_t + h v_{t+h}$，**不**把 $q_{t+h}$ 代入平滑力的展开。`discrete` 在同样的一步牛顿近似下，还要求步末状态满足全隐式欧拉：

$$\begin{aligned}
v_{t+h} &= v_t + h\, a(q_{t+h}, v_{t+h}) \\
q_{t+h} &= q_t + h v_{t+h}
\end{aligned}$$

本积分器里的 $a$ 是**步映射加速度** $a \equiv (v_{t+h} - v_t)/h$（存入 `mjData.qacc`），不是连续时间的 $\dot{v}$；$h \to 0$ 时二者一致（见后文）。

**符号（与 §5.4.2 同号约定）**

| 符号 | 含义 | `mjData` / 备注 |
|------|------|-----------------|
| $f(q,v)$ | 不含约束力的平滑净广义力 $f \equiv \tau(q,v) - c(q,v)$ | $\tau$ 为 §2.5 的 `qfrc_smooth` 侧主动力；$c$ 为 `qfrc_bias` |
| $f_t$ | $f(q_t, v_t)$ | 步初求值 |
| $D$ | $-\partial f / \partial v$（只取能使 $\widehat{M}$ 正定的阻尼型部分） | 与 `qDeriv` 差一个负号，见 §5.4.2 |
| $K$ | $-\partial f / \partial q$（正刚度型部分） | 关节/肌腱/flex/执行器 $k_p$ 等 |
| $f_c$ | 约束空间力 | `efc_force`；$J^{T} f_c$ = `qfrc_constraint` |

约束力导数仍不进 $D$（与 §5.4.2 相同理由）。

###### 一阶展开推导

**Step A（步末动力学骨架）。** 若在 $(q_{t+h}, v_{t+h})$ 处成立带约束的瞬时方程，并用法速度表示加速度：

$$M a = f(q, v) + J^{T} f_c, \qquad a = \frac{v_{t+h} - v_t}{h}$$

右端 $f$ 在步末取值；下一步在 $(q_t, v_t)$ 处线性化。

**Step B（对 $q$、$v$ 同时泰勒展开）。** 记 $f_t \equiv f(q_t, v_t)$，在步初展开到一阶，并代入 $q_{t+h} = q_t + h v_{t+h}$、$v_{t+h} = v_t + h a$：

$$\begin{aligned}
f(q_{t+h}, v_{t+h})
&\approx f_t + \frac{\partial f}{\partial q}\big|_t (q_{t+h} - q_t) + \frac{\partial f}{\partial v}\big|_t (v_{t+h} - v_t) \\
&= f_t - K (q_{t+h} - q_t) - D (v_{t+h} - v_t) \\
&= f_t - h K v_{t+h} - h D a
\end{aligned}$$

其中用了 $\partial f / \partial q = -K$、$\partial f / \partial v = -D$。

**Step C（代入并整理）。**

$$\begin{aligned}
M a &\approx f_t - h K (v_t + h a) - h D a + J^{T} f_c \\
(M + h D + h^{2} K)\, a &= f_t - h K v_t + J^{T} f_c
\end{aligned}$$

记有效惯量 $\widehat{M} \equiv M + h D + h^{2} K$，即得上式 $\widehat{M} a = f_t - h K v_t + J^{T} f_c$。

**Step D（两项的物理含义）。**

- $h^{2} K$ 进入 $\widehat{M}$：弹簧类刚度像附加惯量一样参与隐式更新，后向欧拉在大步长下仍稳定（相对显式极限 $h \lesssim 2/\omega_{\max}$）。
- $-h K v_t$ 留在右端：把弹性力按「步末位置」评到一阶时，与 $v_t$ 有关的常数项；实现里对应 `efm_c`、`efm_ca` 一类平移（**见下文「实现」**）。

由上式整理得本步的离散更新：

$$\begin{aligned}
\widehat{M}\, a &= f(q_t, v_t) - h K v_t + J^{T} f_c \\
\widehat{M} &\equiv M + h D + h^{2} K \\
v_{t+h} &= v_t + h a, \qquad q_{t+h} = q_t + h v_{t+h}
\end{aligned}$$

###### 约束求解与度量的关系

§5.3 的高斯原理中，惯性项是 $\| \dot{v} - M^{-1}(\tau - c)\|_{M}^{2}$：约束在**质量阵 $M$** 的度量下求加速度。Euler / implicit / implicitfast 先按 $M$ 解出连续 $\dot{v}$，积分阶段再另解 $(M + hD)$ 做速度更新（§5.4.2–§5.4.3）。

`discrete` 不换优化问题的结构，只把惯性权重从 $M$ 换成 $\widehat{M}$：约束 Newton / CG 在**同一份有效惯量**下同时决定 $a$ 与 $f_c$，因此约束力正是相对「做本步速度更新的那份惯量」计算的；稀疏模式下 Hessian 含 $\widehat{M} + J^{T} D_c J$（$D_c$ 为约束阻抗对角，见官方 modeling 文档）。`efm_active` 时 `mj_fwdAcceleration` 输出的 `qacc` 已是上述 $a$，故 `mj_discrete` 无需再改加速度。

**与 §5.4.2.1 残差写法对照。** 亦可把未知量写成 $v_{t+h}$，残差 $r(v) = M \frac{v - v_t}{h} - f(q_t + h v, v) - J^{T} f_c$，并在 $q = q_t + h v$ 上对 $v$ 做一步牛顿迭代；代数上与 Step B–C 等价。注意展开点取 $v = v_t$ 时，差分加速度 $(v - v_t)/h$ 为 0，**不能**据此认为连续前向加速度 $a(v_t)$ 也为 0（陷阱见 §5.4.2.1）。

$D$ 和 $K$ 只保留能使 $\widehat{M}$ 正定的部分：阻尼型的速度导数，以及正的刚度型位置导数，每一项钳到耗散符号。离心力和科氏力的导数对称部分不定，不能进 $\widehat{M}$。因此 discrete 和 implicitfast 是同一类：科氏项留在显式侧。陀螺占主导的耦合机构更适合 implicit。独立自由刚体在求解后由 `mj_discreteGyro` 做局部修正（`mjd_freeMhat(..., flg_discrete = 1)`），性质与 §5.4.3 相同。

因 $\widehat{M}$ 含 $h^{2}K$（Step D），关节、肌腱、flex 的刚度以及执行器位置反馈在大于显式稳定极限 $h \lesssim 2/\omega_{\max}$ 的步长下仍可稳定；$\omega_{\max}$ 为模型最高固有频率。步长低于该极限时，比 implicitfast 略多一份阻尼，来自后向欧拉作用在弹簧上的耗散。

进入 $D$、$K$ 的项：关节阻尼和刚度，肌腱阻尼和刚度，执行器增益（钳到稳定符号），flex 弹性和阻尼，流体阻力里的耗散分量。

**流体力在 discrete 度量中的范围。** 组装 `efm_fluid` 时只取流体模型的**阻力 Jacobian**（Stokes + 二次 drag，`flg_dragonly`）：对称、按构造耗散，与 $M$ 同树状稀疏模式一并分解。Magnus、Kutta 升力及加质量的速度耦合**不**进入 $\widehat{M}$，避免非正定或不定对称块破坏求解器度量；这些力仍出现在右端 $f(q_t,v_t)$；在 `implicit`/`implicitfast` 的 `qDeriv` 路径中，其速度导数可一并进入 $D$。分力导数公式见 [theory-1 §8.7](mujoco-theory-1-铰接体动力学.md)。

落在 $M$ 稀疏模式内的项（关节对角、流体阻力块）并进树状分解，求解没有额外 fill-in。肌腱、执行器、flex 的耦合不组装成显式矩阵，在迭代求解器里做矩阵–向量积。求解器的差别是：

- CG 只需要和 $\widehat{M}$ 相乘，Newton 把度量并进 Hessian。
- 对偶 PGS 和 noslip 需要显式分解。PGS 下肌腱和执行器项被排除，这些力改为显式积分，和 implicit 丢掉跨支链肌腱阻尼是同一类限制。
- 主求解用 Newton 或 CG、再开 noslip 时，主求解用完整 $\widehat{M}$，后处理只用已经分解的那一部分近似 Delassus 算子，肌腱和执行器的耦合不在这份近似里。
- flex 太硬，不能改成显式。flex 弹性或被动 flex 接触配上 PGS 或 noslip，会在 `mj_checkDiscrete` 里报错。

约束行同样在步末求值。每一行的 `solref` 弹簧–阻尼折进该行的阻抗和参考加速度，因此任意 `solref`、任意步长下约束行都是稳定的。接触或限位的弹簧若硬到一个步长消不掉违约（`timeconst` $\times$ `dampratio` $< h$），撞击会反弹。`refsafe` 开启时，这种行被换成该步长下能消掉的、恢复系数为零、阻尼比仍用模型里给定值的最硬弹簧。`timeconst` $\times$ `dampratio` $\ge h$ 的行以及等式行保持原参数。关掉 `refsafe` 后，每一行都按给定参数执行，`timeconst` $\to 0$ 对应一个步长消掉违约。行的有效阻抗封顶在 `mjMAXIMP`，避免约束权重病态。代价是约束响应多一份阻尼，随 $h/\mathtt{timeconst}$ 增大；给定的阻尼比在 $h \to 0$ 时恢复。摩擦行 $K = 0$，参考加速度再除以 $1 + hB$，硬约束下下一步滑移速度就是 §2.13.2 的 $v_t^{+} = v_t / (1 + hB)$。

同一状态、不同 `timestep`，`qacc` 不同。$h \to 0$ 时它收敛到连续加速度。加速度级传感器（加速度计、力/力矩）报的是这个差分，对应物理传感器在一个步长上的平均。逆动力学解的是同一个关系，`fwdinv` 仍然可以对照，`invdiscrete` 被隐含，不再做 §4.4 里 Euler / implicit 那种额外的 $a_d \to a_c$。前向动力学的导数就是离散状态转移的导数。

**实现。** 有效度量在位置阶段由 `mj_effBuild` 组装（`mj_isMetric` 在积分器为 `mjINT_DISCRETE` 时为真），速度阶段 `mj_effShift` 刷新速度相关量。代码把 $hD + h^{2}K$ 编入度量：关节对角 `efm_diag` $= h B' + h^{2} k$，`efm_c` / `efm_ca` 实现右端 $-h K v_t$（与 Step D 一致）。`efm_active` 时 `mj_fwdAcceleration` 先解无约束平滑块（与上文 $f_t \equiv \tau - c$ 在同一组装侧；实现用 `qfrc_smooth` 与 $c$ 分开写入）：

$$(M + K_{\mathrm{code}})\, a_{\mathrm{smooth}} = \texttt{qfrc\_smooth} + c$$

再在同一 $\widehat{M}$ 下进入约束求解，得到含 $J^{T} f_c$ 的完整 $\widehat{M} a = f_t - h K v_t + J^{T} f_c$。

约束求解、无约束捷径和 warmstart 看到的是同一份度量。积分函数不再改加速度。

这个积分器从 2026 年 9 月起进入，官方标明仍在改。当前直接报错的组合：

- flex 弹性或被动 flex 接触，配 PGS 或 noslip
- flex 的边刚度或边阻尼（改用 elasticity，或边等式）
- 打开 sleep 但关掉 island（度量把树耦合在一起，整岛必须同时醒或睡）

近似仍在：PGS 下肌腱和执行器不进度量；Newton / CG 加 noslip 时，后处理只用骨干度量因子。

##### 5.4.5. RK4

连续时间公式可以直接换高阶积分器。Mujoco 实现固定步长四阶 Runge–Kutta（`mj_RungeKutta`，Butcher 表 `RK4_A`、`RK4_B`）。也可以自己反复调用 `mj_forward`，再对加速度做积分。

能量几乎守恒的系统上，RK4 的稳定性和精度都明显高于一步法；把一步法的步长缩到 $1/4$、计算量对齐，仍然如此。速度相关的力很大、而一步法已经把这些力隐式处理时，一步法可以更稳。

姿态不能把各阶段角速度直接累加到四元数上，那样球关节和自由关节只有二阶精度。实现用 RKMK：姿态写成 $q = q_0 \exp(\mathrm{rot})$，RK 积分的是向量空间上的旋转向量。$\mathrm{rot}$ 的速率是 $\mathrm{dexp}^{-1}_{-\mathrm{rot}}$ 作用在角速度上，不是角速度本身。`rkCorrectVel` 对球关节和自由关节的转动自由度调用 `mju_derivExpmap`，其余自由度不变。

`mj_step` 在 `mjINT_RK4` 下调用 `mj_RungeKutta`。`mj_step1` / `mj_step2` 把控制插在两段中间，RK4 的每个子步都要重算含反馈的整段动力学，这个接口做不到，因此 `mj_step2` 在 RK4 下退回 Euler。RK4 也不支持 §4.4 的离散逆动力学。

##### 5.4.6. 步长和积分器怎么选

减小 `timestep` 同时提高精度和稳定性，步数也线性增加。步长过大则发散，过小则多算了没有精度收益的步，合适区间取决于模型。

- **Euler**：和旧模型对齐时用。
- **implicitfast**：代价接近 Euler，稳定性更好，多数模型用这个。独立自由刚体上它和 implicit 一致。
- **implicit**：多出来的是耦合转动（多连杆摆）上离心力和科氏力的隐式积分。独立自由刚体没有额外收益。
- **discrete**：硬弹簧、位置伺服或强阻尼与接触缠在一起时用。求解器和积分器共用一份有效惯量，位置刚度在大步长下仍然稳定。步长低于显式稳定极限时，比 implicitfast 略多阻尼。`qacc` 是 $(v^{+} - v)/h$。
- **RK4**：能量守恒或几乎守恒的系统。复杂摆在 Euler 或 implicitfast 下很快发散，RK4 能守住能量；implicit 往往不发散，但会丢能量。
