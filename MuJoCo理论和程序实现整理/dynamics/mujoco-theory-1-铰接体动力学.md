# MuJoCo 铰接体动力学
> 来源：`多体动力学开源库-mujoco-理论算法整理 (已自动恢复).docx`（外部同步盘，不入 git）
> 姊妹篇：[`mujoco-theory-2-约束和求解.md`](mujoco-theory-2-约束和求解.md)（约束、**执行器 §3**、求解与积分）；本章 **§8** 为浸没介质中的流体（空气）被动力。

## 1. 符号说明

| 符号 | 含义 |
|------|------|
| $\widehat{v}_O$, $\widehat{f}_O$ | 参考点 $O$ 的空间速度、空间力（6 维） |
| $\times$, $\times^*$ | 空间叉乘算子及其对偶 |
| $\lambda(i)$, $\mu(i)$, $\kappa(i)$, $\nu(i)$ | 父体、子体、祖先链、影响链集合 |
| $S_i$, $\dot{S}_i$ | 关节 $i$ 的运动子空间及其时间导数 |
| $H$, $I_i^c$ | 广义质量矩阵、复合刚体空间惯性 |
| $\tau_{\text{actuator}}$ | 执行器在关节空间的广义力（[theory-2 §3](mujoco-theory-2-约束和求解.md)） |




## 2. 摘要

Mujoco相关的理论，结合了mujoco理论文档以及代码实现进行整理，补充了一些其中没明确说明的内容，补充了一些理论的来源和推导过程，补充了一些对物理和数值意义的理解。


## 3. 空间算子代数（spacial operator algebra）
Mujoco中使用到的空间算子操作：

空间算子叉乘，空间速度×motion

空间算子叉乘，空间速度×\*Force

空间惯性乘空间速度

### 3.1. 空间算子叉乘，空间速度$\mathbf{\times}$motion
定义，空间速度${\widehat{\mathbf{v}}}_{O} = \begin{bmatrix} \boldsymbol{\omega} \\ \mathbf{v}_{O} \end{bmatrix}$叉乘空间运动${\widehat{\mathbf{m}}}_{O} = \begin{bmatrix} m \\ m_{O} \end{bmatrix}$，叉乘算子$\times$为：

$${\widehat{\mathbf{v}}}_{O} \times = \left[ \begin{array}{r}
\mathbf{\omega} \\
\mathbf{v}_{O}
\end{array} \right] \times = \begin{bmatrix}
\mathbf{\omega} \times & \mathbf{0} \\
\mathbf{v}_{O} \times & \mathbf{\omega} \times 
\end{bmatrix}$$

那么

$$\left[ \begin{array}{r}
\omega \\
v_{O}
\end{array} \right] \times \left[ \begin{array}{r}
m \\
m_{O}
\end{array} \right] = \left[ \begin{array}{r}
\omega \times m \\
\omega \times m_{O} + v_{O} \times m
\end{array} \right]$$

### 3.2. 空间算子叉乘，空间速度$\mathbf{\times}^{\mathbf{*}}$Force
定义，空间速度${\widehat{\mathbf{v}}}_{O} = \begin{bmatrix} \boldsymbol{\omega} \\ \mathbf{v}_{O} \end{bmatrix}$叉乘空间力${\widehat{\mathbf{f}}}_{O} = \begin{bmatrix} f_{O} \\ f \end{bmatrix}$，叉乘算子$\times^{*}$为：

$${\widehat{\mathbf{v}}}_{O} \times^{*} = \left[ \begin{array}{r}
\mathbf{\omega} \\
\mathbf{v}_{O}
\end{array} \right] \times^{*} = \begin{bmatrix}
\mathbf{\omega} \times & \mathbf{v}_{O} \times \\
\mathbf{0} & \mathbf{\omega} \times 
\end{bmatrix} = - ({\widehat{\mathbf{v}}}_{O} \times )^{T}$$

注意到$\times^{*}$与$\times$算子之间是对偶的关系，类似反对称矩阵的转置相反。

那么：

$$\left[ \begin{array}{r}
\omega \\
v_{O}
\end{array} \right] \times^{*}\left[ \begin{array}{r}
f_{O} \\
f
\end{array} \right] = \left[ \begin{array}{r}
\omega \times f_{O} + v_{O} \times f \\
\omega \times f
\end{array} \right]$$

### 3.3. Spacial量的坐标变换
#### 3.3.1. 旋转变换
#### 3.3.2. 平动变换
令O和P为空间中2个点，2个方向相同的坐标系分别位于O和P点，那么，

#### 3.3.3. 一般变换
### 3.4. spacial速度变换
#### 3.4.1. 原始表达
体上O点处的速度为$v_{O}$，P点的速度为$v_{P}$，而体上点的角速度相同$\omega = \omega_{O} = \omega_{p}$，速度的变换可以写为：

$$v_{p} = v_{o} + \omega \times OP$$

### 3.5. 空间算子：空间惯性乘空间速度，得到（空间）动量
方向参考全局系、位置参考某点$O$表达的空间惯性阵：

$$\mathbf{I}_{O} = \begin{bmatrix}
{\overline{\mathbf{I}}}_{C} + m\mathbf{c} \times \mathbf{c} \times^{T} & m\mathbf{c} \times \\
m\mathbf{c} \times^{T} & m\mathbf{1}
\end{bmatrix} = \begin{bmatrix}
{\overline{\mathbf{I}}}_{o} & m\mathbf{c} \times \\
m\mathbf{c} \times^{T} & m\mathbf{1}
\end{bmatrix}$$

其中$\mathbf{c} = \overrightarrow{OC}$，为O点到质心C点的向量，表达在全局系下

其与O点处的空间速度$v_{o6} = \left[ \begin{array}{r}
w \\
v_{o}
\end{array} \right]$的空间乘及其矩阵乘形式写为：

$$h_{0} = I_{0}v_{o6} = \begin{bmatrix}
{\overline{\mathbf{I}}}_{C} + m\mathbf{c} \times \mathbf{c} \times^{T} & m\mathbf{c} \times \\
m\mathbf{c} \times^{T} & m\mathbf{1}
\end{bmatrix}\left[ \begin{array}{r}
\omega \\
v_{o}
\end{array} \right] = \left[ \begin{array}{r}
\left( {\overline{\mathbf{I}}}_{C} - m\widetilde{\mathbf{c}}\widetilde{\mathbf{c}} \right)\omega + m\ \widetilde{c}v_{0} \\
 - m\ \widetilde{\mathbf{c}}\omega + mv_{o}
\end{array} \right]$$

#### 3.5.1. 刚体的动量计算，一般表达式
刚体的线动量等于刚体的总质量和质心的速度相乘（此处认为参考全局系G表达，实际可以参考任意惯性系）

$$p = mv_{c}$$

刚体对空间任意一点$O$的角动量（$L_{o}$），由两部分叠加而成：

1.  **随质心平动的角动量（**$L_{OCt}$**）**：这部分可理解为，将刚体全部质量集中于质心C时，该质点相对于点O的角动量。计算式为$\mathbf{L}_{\text{OCt}} = \mathbf{r}_{C} \times m\mathbf{v}_{C}$
    ，其中$\mathbf{r}_{C}$是从点O指向质心C的位置矢量。

2.  **绕质心转动的角动量（**$L_{OCr}$**）**：这部分是刚体绕其自身质心C旋转所固有的角动量，计算公式为
    。其中，是刚体相对于其质心的转动惯量（或更一般的惯量张量），是刚体的角速度矢量。

## 4. 多体系统的图表示和编号规则
Mujoco的多体系统编号和图表示，主要参考featherstone的书rigid body
dynamics algorithm的chapter 4，另外也有少数与书中定义不一致的情况。

铰接的多体系统，用一个图表示：

1.点表示体，线表示joint，箭头表示joint连接方向；

2.体编号$0 - N_{B}$，其中base体用0表示，父体的编号必须小于子体

3.铰编号$1 - N_{j}$，

Featherstone规则：其中$1 - N_{B}$铰分别为$1 - N_{B}$体连接其父体的铰，其余铰任意编号

Mujoco规则：A.
mujoco支持体与其父体之间定义多个joint，每个joint提供一部分自由度，不存在类似featherstone的铰与体的编号关系；B.
父子体之间fix连接，对应mujoco中父子之间无joint，此时mujoco没有该joint（然而父子仍然分别为2个体）；C.
当不存在父子间多个joint或无joint的情况时，即父子间只有单个joint，此时mujoco的joint0连接body1与其父体，那么$0\sim(N_{B} - 1)$铰为$1 - N_{B}$体连接父体的关节）

如图所示：

![](mujoco-dynamics.assets/image1.png)

此外还可以用一些向量表示系统的连接关系，如下图

![](mujoco-dynamics.assets/image2.png)

​前接体数组$p$，后接体数组 $s$，父节点数组 λ：

$$\begin{aligned}
 & p = [ 0,1,1,4,3,4,4,4,2,6,5] \\
 & s = [ 1,2,3,0,5,6,7,8,5,3,7] \\
 & \lambda = [ 0,1,1,0,3,4,4,4]
\end{aligned}$$

支撑集 κ(i)，子集 μ(i)，子树集 ν(i)：

$$\begin{aligned}
 & \kappa(1) = \{ 1\} \\
\kappa(2) = \{ 1,2\} \\
\kappa(3) = \left\{ 1,3 \right\} \\
 \vdots \\
\kappa(8) = \{ 4,8\}
\end{aligned}\ \ \ \ \ \ \ \ \ \ \ \begin{aligned}
 & \mu(0) = \{ 1,4\} & & \\
\mu(1) = \{ 2,3\} \\
\mu(2) = \{\} \\
 \vdots \\
\mu(8) = \{\}
\end{aligned}\ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \begin{aligned}
 & \nu(0) = \{ 0,1,2,\ldots,8\} \\
\nu(1) = \{ 1,2,3,5\} \\
\nu(2) = \{ 2\} \\
 \vdots \\
\nu(8) = \{ 8\}
\end{aligned}$$

各个数组的解释：

​​1. 前接体数组 p(Predecessor Array)​​, p(i)=关节 i的​​前驱体编号​​

图示例值：$p = [ 0,1,1,4,3,4,4,4,2,6,5]$

p(1)=0：关节1的前驱是体0

p(11)=5：关节11的前驱是体5

​​2. 后接体数组 s(Successor Array)​​，​s(i)=关节 i的​​后继物体编号​​

​​图示例值​​：$s = [ 1,2,3,0,5,6,7,8,5,3,7]$

s(1)=1：关节1的后继是物体1

s(11)=7：关节11的后继是物体7

3\. 父节点数组 λ(Parent Array)​​，λ(i)= 物体 i的父节点编号

​​计算规则​​：λ(i)=min(p(i),s(i))

λ(1)=0（物体1的父节点是基座0）

λ(5)=3（物体5的父节点是物体3）

2\. 支撑集 κ(i)(Support Set)​​，从物体 i到基座路径上的​​树关节集合​​

​​图示例值​​：

κ(8)：链接体8→4→0，路径关节编号为 {4,8}

​​3. 子集 μ(i)(Child Set)​​，物体 i的​​直接子节点集合​​

$\mu(0) = \{ 1,4\}$，体(0)的子节点：体1和4

​​

4\. 子树集 ν(i)(Subtree Set)​​：

以体 i为根的子树中​​所有体的集合​​（含i自身）==体 i及其所有后代==所有被关节i支撑的体的集合

ν(1)：包含体1及其所有后代 {1,2,3,5}

### 4.1. 多体系统图示向量的关系
支撑集 κ(i)与子树集 ν(i)的对偶关系：j是i的支撑元等效于i是j子树元

$$j \in \kappa(i)\  \Rightarrow \ i \in \nu(j)$$

## 5. 铰接体系统的递推运动学关系
下面整理和推导mujoco程序计算中所使用的运动递推关系，涉及Mujoco中支持的4类关节类型：Free，Hinge，Slide，ball，以及无关节的情况。

### 5.1. Mujoco的关节运动建模和广义坐标选取
mujoco中没有使用CAE软件间流行的通用的关节连接关系（关节通过内接点I
marker与外接点J
marker进行通用连接），而是认为关节是属于子体的（为子体提供运动自由度），是直接在子体坐标系中建立关节的参数与运动自由度的表达。

初始配置下，体$B^{i}$的体坐标系（参考父体坐标系）为$(x^{iL},A^{iL})$,
为体$B^{i}$提供自由度的关节，其安装位置和方向用jnt_pos和jnt_axis来标识（这两个量参考体系）。这些是表征模型的量，分析中保持不变。

Mujoco的各类关节广义坐标和广义速度定义：

Ball：广义坐标为子体系相对初始配置的旋转四元数（表达在未发生关节运动的子体系下）；广义速度为（子体系下的）角速度

Hinge：广义坐标为子体绕jnt_axis（表达在本体系下）的单向旋转角度；广义速度为该角度的时间导数

Slide：广义坐标为子体系沿jnt_axis（表达在本体系下）的平动位置；广义速度为该位置的时间导数

Free：由于mujoco仅支持体与worldbody之间的连接使用free关节，free关节的父体必定为world，所以其广义坐标就是子体局部系的位置和四元数（四元数表达在父体系下）

mujoco中的还配置了各个关节自由度的初值$q0$:

Free关节，自由度初值为初始配置下的子体相对父体的位形$(x^{iL},A^{iL})$，后续似乎不使用

Ball关节，自由度初值为单位四元数$1\ 0\ 0\ 0$

hinge关节和slide关节，初值可以在建模时设置，通过"ref"设置，否则为0

### 5.2. 位置递推关系
#### 5.2.1. 无关节的情况
如果体i与父体之间无关节连接，则没有自由度，即为固定，那么对于体i的位形$x^{i},A^{i}$由父体的位形$(x^{\lambda(i)},A^{\lambda(i)})$和初始配置时其参考父体的位形$(x^{iL},A^{iL})$叠加得到：

$$x^{i} = x^{\lambda(i)} + A^{\lambda(i)}x^{iL}$$

$$A^{i} = A^{\lambda(i)}A^{iL}$$

![](mujoco-dynamics.assets/image3.png)

#### 5.2.2. Free关节
Free关节，仅可用于体与worldbody之间的直接连接，所以free关节连的父体必定为world，其自由度选取为子体局部系的位置和四元数，若子体编号为$i$，则自由度为$x^{i},q^{i}$，体局部系姿态为$A^{i}$，不需要递推关系

#### 5.2.3. Hinge，Slide，ball关节
而对于Hinge，Slide，ball关节，其关节运动关系如下图所示：

![](mujoco-dynamics.assets/image4.png)

这里的运动是

隐含，$A^{hi}(q^{i})$是相对子体系的旋转（表达在未发生关节运动的子体系下），$x^{hi}(q^{i})$是相对子体系的平动，表达在全局系下

##### 5.2.3.1. 姿态递推：
体坐标系的位形用$x^{i},A^{i}$表达。那么$B_{i}$的体坐标系的位形为：

$$A^{i} = A^{\lambda(i)}A^{iL}A^{hi}(q^{i})$$

物理意义：父体系姿态+joint无运动时子系随体旋转+
joint运动导致的随体旋转，注意是旋转随体叠加

对于slide，没有旋转，$A^{hi}\left( q^{i} \right) = I$

对于hinge，旋转为绕点$jntpos$和轴$jntaxis$转$q^{i}$，$A^{hi}\left( q^{i} \right) = A(jntaxis\ ,(q^{i} - q^{i0}))$，注意这里$jntaxis$表达在子体系下，所以得到的A也是在子体系下的

对于ball，与hinge一样，只是$q^{i}$不是转角而是相对子系的四元数，$A^{hi}\left( q^{i} \right) = A(q^{i})$。

$B_{i}$上的关节点的位置(参考全局系)为：

$$x^{hiG} = x^{\lambda(i)} + A^{\lambda(i)}x^{iL} + A^{\lambda(i)}A^{iL}$$

##### 5.2.3.2. 平动位置递推：
$$x^{i} = x^{\lambda(i)} + A^{\lambda(i)}x^{iL} + A^{\lambda(i)}A^{iL}x^{hi}(q^{i})$$

物理意义：父体系原点+joint无运动时子系原点+
joint运动导致的变化，注意是全局系向量相加，$x^{hi}(q^{i})$是表达在joint未运动的子体坐标系的位移。

对于slide，沿jnt_axis进行平移导致体系原点偏移量为：$x^{hi}\left( q^{i} \right) = jntaxis(q^{i} - q^{i0})$

对于hinge，绕jnt_pos进行单向旋转导致体系原点偏移量为：旋转后的系原点相对旋转点的位置（全局系下）-旋转前的系原点相对旋转点的位置（全局系下），等于负的旋转后的旋转点相对系原点的位置：$x^{hi}\left( q^{i} \right) = A^{hi}\left( q^{i} \right)( - jntpos) - ( - jntpos) = jntpos - A^{hi}\left( q^{i} \right)jntpos$

对于ball，与hinge类似地，也是绕jnt_pos进行旋转，只是$A^{hi}\left( q^{i} \right)$的形式有所不同，那么体系原点偏移量与上面形式一致：$x^{hi}\left( q^{i} \right) = jntpos - A^{hi}\left( q^{i} \right)jntpos$

##### 5.2.3.3. 位置递推总结
$$A^{i} = A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)$$

$$A^{hi}\left( q^{i} \right) = \left\{ \begin{array}{r}
I_{(3)},\ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ slide \\
A\left( jntaxis\ ,\left( q^{i} - q^{i0} \right) \right),\ \ hinge \\
A(q^{i}),\ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ ball\ \ \ 
\end{array} \right.$$

$$x^{i} = x^{\lambda(i)} + A^{\lambda(i)}x^{iL} + A^{\lambda(i)}A^{iL}x^{hi}\left( q^{i} \right)$$

$$x^{hi}\left( q^{i} \right) = \left\{ \begin{array}{r}
jntaxis(q^{i} - q^{i0}),\ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ slide \\
jntpos - A^{hi}\left( q^{i} \right)jntpos,\ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ hinge \\
x^{hi}\left( q^{i} \right) = jntpos - A^{hi}\left( q^{i} \right)jntpos,\ \ \ \ \ \ ball\ \ \ 
\end{array} \right.$$

### 5.3. 速度递推关系：
#### 5.3.1. Free关节
Mujoco中Free使用广义速度为$\left[ \begin{array}{r} v^{i} \\ \omega^{'i} \end{array} \right]$，角速度是在体系下表达的。

接下来考虑Bi上一点的速度和角速度：

Bi体的角速度为

$$\omega^{i} = A^{i}\omega^{'i}$$

考虑Bi上固结的任一点$P^{i} = x^{p}$(参考全局系)，若点Pi表达在体系的位置是$x^{piL}$(常量)，其全局位置与局部位置之间有关系

$$x^{pi} = x^{i} + A^{i}x^{piL}$$

则Bi上的p点的速度为

$${\dot{x}}^{pi} = v^{i} + {\dot{A}}^{i}x^{piL} = v^{i} + A^{i}{\widetilde{\omega}}^{'i}x^{piL} = v^{i} - A^{i}{\widetilde{x}}^{piL}\omega^{'i} = v^{i} - A^{i}{\widetilde{x}}^{piL}A^{iT}A^{i}\omega^{'i} = v^{i} - \widetilde{\left( {A^{i}x}^{piL} \right)}A^{i}\omega^{'i} = v^{i} - \widetilde{\left( {A^{i}x}^{piL} \right)}A^{i}\omega^{'i} = v^{i} - \widetilde{\left( x^{pi} - x^{i} \right)}A^{i}\omega^{'i}$$

角速度与速度联立写为：

$$\omega^{i} = \begin{bmatrix}
0 & A^{i}
\end{bmatrix}\left[ \begin{array}{r}
v^{i} \\
\omega^{'i}
\end{array} \right] = S^{R}\left[ \begin{array}{r}
v^{i} \\
\omega^{'i}
\end{array} \right],\ \ S^{R} = \begin{bmatrix}
0 & A^{i}
\end{bmatrix}$$

$${\dot{x}}^{pi} = \begin{bmatrix}
I & - A^{i}{\widetilde{x}}^{piL}
\end{bmatrix}\left[ \begin{array}{r}
v^{i} \\
\omega^{'i}
\end{array} \right] = \begin{bmatrix}
I & - \widetilde{\left( x^{pi} - x^{i} \right)}A^{i}
\end{bmatrix}\left[ \begin{array}{r}
v^{i} \\
\omega^{'i}
\end{array} \right] = S^{T}\left[ \begin{array}{r}
v^{i} \\
\omega^{'i}
\end{array} \right],\ \ S^{T} = \begin{bmatrix}
I & - A^{i}{\widetilde{x}}^{piL}
\end{bmatrix} = \begin{bmatrix}
I & - \widetilde{\left( x^{pi} - x^{i} \right)}A^{i}
\end{bmatrix}$$

#### 5.3.2. 关节速度关系
关节运动导致的位置改变为$\left( x^{hi}\left( q^{i} \right),A^{hi}\left( q^{i} \right) \right)$（都是参考未发生关节运动的体i的坐标系表达）如下：

姿态关系：

对于slide，没有旋转，$A^{hi}\left( q^{i} \right) = I$

对于hinge，旋转为绕点$jntpos$和轴$jntaxis$转$q^{i}$，$A^{hi}\left( q^{i} \right) = A(jntaxis\ ,(q^{i} - q^{i0}))$，注意这里$jntaxis$表达在子体系下，所以得到的A也是在子体系下的

对于ball，与hinge一样，只是$q^{i}$不是转角而是相对子系的四元数，$A^{hi}\left( q^{i} \right) = A(q^{i})$。

平移关系：

对于slide，沿jnt_axis进行平移导致体系原点偏移量为：$x^{hi}\left( q^{i} \right) = jntaxis(q^{i} - q^{i0})$

对于hinge，绕jnt_pos进行单向旋转导致体系原点偏移量为：旋转后的系原点相对旋转点的位置（全局系下）-旋转前的系原点相对旋转点的位置（全局系下），等于负的旋转后的旋转点相对系原点的位置：$x^{hi}\left( q^{i} \right) = A^{hi}\left( q^{i} \right)( - jntpos) - ( - jntpos) = jntpos - A^{hi}\left( q^{i} \right)jntpos$

对于ball，与hinge类似地，也是绕jnt_pos进行旋转，只是$A^{hi}\left( q^{i} \right)$的形式有所不同，那么体系原点偏移量与上面形式一致：$x^{hi}\left( q^{i} \right) = jntpos - A^{hi}\left( q^{i} \right)jntpos$

对它们求导就能得到关节运动导致的速度变换

##### 5.3.2.1. 旋转
求导：

Slide:

$${\dot{A}}^{hi}\left( q^{i} \right) = \dot{I} = 0$$

hinge:

$$A^{hi}\left( q^{i} \right) = A\left( jntaxis\ ,\left( q^{i} - q^{i0} \right) \right)$$

思路1，应用角速度关系${\dot{A}}^{hi}\left( q^{i} \right) = {\widetilde{\omega}}^{hi}A^{hi}\left( q^{i} \right)$，这里$\omega^{hi}$是关节运动导致的角速度（在未运动本体系的表达），可知$\omega^{hi} = jntaxis\ {\dot{q}}^{i}$可知${\widetilde{\omega}}^{hi} = \widetilde{jntaxis}\ {\dot{q}}^{i}$，所以${\dot{A}}^{hi}\left( q^{i} \right) = \widetilde{jntaxis}\ {\dot{q}}^{i}A^{hi}\left( q^{i} \right)$

思路2，应用罗德里德公式：

$$A^{hi}\left( q^{i} \right) = A\left( jntaxis\ ,\left( q^{i} - q^{i0} \right) \right) = I + \left( 1 - \cos\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{2} + \widetilde{jntaxis\ }\sin\left( q^{i} - q^{i0} \right)$$

$${\dot{A}}^{hi}\left( q^{i} \right) = - \dot{\left( \cos\left( q^{i} - q^{i0} \right) \right)}{\widetilde{jntaxis\ }}^{2} + \widetilde{jntaxis\ }\dot{\left( \sin\left( q^{i} - q^{i0} \right) \right)} = - \left( - \sin\left( q^{i} - q^{i0} \right){\dot{q}}^{i} \right){\widetilde{jntaxis\ }}^{2} + \widetilde{jntaxis\ }\left( \cos\left( q^{i} - q^{i0} \right){\dot{q}}^{i} \right) = {\dot{q}}^{i}\left( \left( \sin\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{2} + \widetilde{jntaxis}\left( \cos\left( q^{i} - q^{i0} \right) \right) \right) = {\dot{q}}^{i}\widetilde{jntaxis}\left( \left( \sin\left( q^{i} - q^{i0} \right) \right)\widetilde{jntaxis\ } + I\left( \cos\left( q^{i} - q^{i0} \right) \right) \right)$$

$${\dot{A}}^{hi}\left( q^{i} \right)A^{hiT}\left( q^{i} \right) = {\dot{q}}^{i}\left( \left( \sin\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{2} + \widetilde{jntaxis}\left( \cos\left( q^{i} - q^{i0} \right) \right) \right)\left( I + \left( 1 - \cos\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{2} - \widetilde{jntaxis\ }\sin\left( q^{i} - q^{i0} \right) \right)$$

$$= {\dot{q}}^{i}\left( \left( \sin\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{2} + \widetilde{jntaxis}\left( \cos\left( q^{i} - q^{i0} \right) \right) + \left( \sin\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{2}\left( 1 - \cos\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{2} + \widetilde{jntaxis}\left( \cos\left( q^{i} - q^{i0} \right) \right)\left( 1 - \cos\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{2} - \widetilde{jntaxis\ }\sin\left( q^{i} - q^{i0} \right)\left( \sin\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{2} - \widetilde{jntaxis\ }\sin\left( q^{i} - q^{i0} \right)\widetilde{jntaxis}\left( \cos\left( q^{i} - q^{i0} \right) \right) \right)$$

$$= {\dot{q}}^{i}\left( \left( \sin\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{2} + \widetilde{jntaxis}\left( \cos\left( q^{i} - q^{i0} \right) \right) + \left( \sin\left( q^{i} - q^{i0} \right) \right)\left( 1 - \cos\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{4} + \left( \cos\left( q^{i} - q^{i0} \right) \right)\left( 1 - \cos\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis}}^{3} - sin\left( q^{i} - q^{i0} \right)\sin\left( q^{i} - q^{i0} \right){\widetilde{jntaxis\ }}^{3} - {\widetilde{jntaxis}}^{2}\sin\left( q^{i} - q^{i0} \right)\cos\left( q^{i} - q^{i0} \right) \right)$$

$$= {\dot{q}}^{i}\left( \left( \sin\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{2} + \widetilde{jntaxis}\left( \cos\left( q^{i} - q^{i0} \right) \right) + \left( \sin\left( q^{i} - q^{i0} \right) \right)\left( 1 - \cos\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{4} + \left( \cos\left( q^{i} - q^{i0} \right) - cos\left( q^{i} - q^{i0} \right)\cos\left( q^{i} - q^{i0} \right) - sin\left( q^{i} - q^{i0} \right)\sin\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis}}^{3} - {\widetilde{jntaxis}}^{2}\sin\left( q^{i} - q^{i0} \right)\cos\left( q^{i} - q^{i0} \right) \right)$$

$$= {\dot{q}}^{i}\left( \left( \sin\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{2} + \widetilde{jntaxis}\left( \cos\left( q^{i} - q^{i0} \right) \right) + \left( \sin\left( q^{i} - q^{i0} \right) \right)\left( 1 - \cos\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{4} + \left( \cos\left( q^{i} - q^{i0} \right) - 1 \right){\widetilde{jntaxis}}^{3} - {\widetilde{jntaxis}}^{2}\sin\left( q^{i} - q^{i0} \right)\cos\left( q^{i} - q^{i0} \right) \right)$$

引入${\widetilde{e}}^{3} = - \widetilde{e},\ \ {\widetilde{e}}^{4} = - {\widetilde{e}}^{2}$

$$= {\dot{q}}^{i}\left( \left( \sin\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{2} + \widetilde{jntaxis}\left( \cos\left( q^{i} - q^{i0} \right) \right) + \left( \sin\left( q^{i} - q^{i0} \right) \right)\left( \cos\left( q^{i} - q^{i0} \right) - 1 \right){\widetilde{jntaxis\ }}^{2} + \left( 1 - cos\left( q^{i} - q^{i0} \right) \right)\widetilde{jntaxis} - {\widetilde{jntaxis}}^{2}\sin\left( q^{i} - q^{i0} \right)\cos\left( q^{i} - q^{i0} \right) \right)$$

$$= {\dot{q}}^{i}\left( \left( \sin\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{2} + \left( \sin\left( q^{i} - q^{i0} \right) \right)\left( \cos\left( q^{i} - q^{i0} \right) - 1 \right){\widetilde{jntaxis\ }}^{2} + \widetilde{jntaxis} - {\widetilde{jntaxis}}^{2}\sin\left( q^{i} - q^{i0} \right)\cos\left( q^{i} - q^{i0} \right) \right)$$

$$= {\dot{q}}^{i}\left( \left( \sin\left( q^{i} - q^{i0} \right) + \left( \sin\left( q^{i} - q^{i0} \right) \right)\left( \cos\left( q^{i} - q^{i0} \right) - 1 \right) - sin\left( q^{i} - q^{i0} \right)\cos\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{2} + \widetilde{jntaxis} \right)$$

$$= {\dot{q}}^{i}\left( \widetilde{jntaxis} \right)$$

$$\left( \left( \sin\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{2} + \widetilde{jntaxis}\left( \cos\left( q^{i} - q^{i0} \right) \right) \right)\left( I + \left( 1 - \cos\left( q^{i} - q^{i0} \right) \right){\widetilde{jntaxis\ }}^{2} - \widetilde{jntaxis\ }\sin\left( q^{i} - q^{i0} \right) \right)$$

与思路一结果一致，所以

$${\dot{A}}^{hi}\left( q^{i} \right) = \widetilde{jntaxis}\ {\dot{q}}^{i}A^{hi}\left( q^{i} \right)$$

Ball:

$$A^{hi}\left( q^{i} \right) = A(q^{i})$$

$${\dot{A}}^{hi}\left( q^{i} \right) = {\widetilde{\omega}}^{hi}A^{hi}\left( q^{i} \right) = A^{hi}\left( q^{i} \right){\widetilde{\omega}}^{hi'}$$

这里$\omega^{hi}$和$\omega^{hi'}$是关节运动导致的角速度（$\omega^{hi}$表达在未运动本体系下，$\omega^{hi'}$表达在本体系下）。后续我们使用的是后一个表达${\dot{A}}^{hi}\left( q^{i} \right) = A^{hi}\left( q^{i} \right){\widetilde{\omega}}^{hi'}$

结合3个关节的旋转速度关系，可以写出通用式：

$${\dot{A}}^{hi}\left( q^{i} \right) = \left\{ \begin{array}{r}
0 \\
\widetilde{jntaxis}\ A^{hi}\left( q^{i} \right){\dot{q}}^{i} \\
A^{hi}\left( q^{i} \right){\widetilde{\omega}}^{hi'}
\end{array} \right.$$

##### 5.3.2.2. 平动
让$x^{hi}\left( q^{i} \right)$表达在Bi未发生关节运动的体系下，并求导

slide：

$$x^{hi}\left( q^{i} \right) = jntaxis(q^{i} - q^{i0})$$

$${\dot{x}}^{hi}\left( q^{i} \right) = jntaxis\ {\dot{q}}^{i}$$

对于hinge，

$$x^{hi}\left( q^{i} \right) = jntpos - A^{hi}\left( q^{i} \right)jntpos$$

$${\dot{x}}^{hi}\left( q^{i} \right) = - {\dot{A}}^{hi}\left( q^{i} \right)jntpos$$

引入${\dot{A}}^{hi}\left( q^{i} \right) = \widetilde{jntaxis}\ {\dot{q}}^{i}A^{hi}\left( q^{i} \right)$

$${\dot{x}}^{hi}\left( q^{i} \right) = - \widetilde{jntaxis}\ {\dot{q}}^{i}A^{hi}\left( q^{i} \right)\ jntpos = - \widetilde{jntaxis}\ A^{hi}\left( q^{i} \right)\ jntpos\ {\dot{q}}^{i} = \widetilde{\left( A^{hi}\left( q^{i} \right)jntpos \right)}\ jntaxis\ {\dot{q}}^{i}$$

对于ball，与hinge一样

$$x^{hi}\left( q^{i} \right) = jntpos - A^{hi}\left( q^{i} \right)jntpos$$

$${\dot{x}}^{hi}\left( q^{i} \right) = - {\dot{A}}^{hi}\left( q^{i} \right)jntpos = - A^{hi}\left( q^{i} \right){\widetilde{\omega}}^{hi'}jntpos = A^{hi}\left( q^{i} \right)\widetilde{jntpos}\ \omega^{hi'}$$

写成通用表达式为：

$${\dot{x}}^{hi}\left( q^{i} \right) = \left\{ \begin{array}{r}
jntaxis\ {\dot{q}}^{i} \\
\widetilde{\left( A^{hi}\left( q^{i} \right)jntpos \right)}\ jntaxis\ {\dot{q}}^{i} \\
A^{hi}\left( q^{i} \right)\widetilde{jntpos}\ \omega^{hi'}
\end{array} \right.$$

#### 5.3.3. 体的角速度递推式
位置递推关系为：

$$A^{i} = A^{\lambda(i)}A^{iL}A^{hi}(q^{i})$$

$$x^{i} = x^{\lambda(i)} + A^{\lambda(i)}x^{iL} + A^{\lambda(i)}A^{iL}x^{hi}(q^{i})$$

可以求导得到系的速度递推关系。

姿态

对姿态求导：

$${\dot{A}}^{i} = {\dot{A}}^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) + A^{\lambda(i)}A^{iL}{\dot{A}}^{hi}\left( q^{i} \right)$$

对${\dot{A}}^{i}$，如果引入系的随体角速度得到

$$A^{i}{\widetilde{\omega}}^{i'} = A^{\lambda(i)}{\widetilde{\omega}}^{\lambda(i)'}A^{iL}A^{hi}\left( q^{i} \right) + A^{\lambda(i)}A^{iL}{\dot{A}}^{hi}\left( q^{i} \right)$$

$${\widetilde{\omega}}^{i'} = \left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) \right)^{T}A^{\lambda(i)}{\widetilde{\omega}}^{\lambda(i)'}A^{iL}A^{hi}\left( q^{i} \right) + \left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) \right)^{T}A^{\lambda(i)}A^{iL}{\dot{A}}^{hi}\left( q^{i} \right)$$

$$= A^{hiT}\left( q^{i} \right)A^{iLT}A^{\lambda(i)T}A^{\lambda(i)}{\widetilde{\omega}}^{\lambda(i)'}A^{iL}A^{hi}\left( q^{i} \right) + A^{hiT}\left( q^{i} \right)A^{iLT}A^{\lambda(i)T}A^{\lambda(i)}A^{iL}{\dot{A}}^{hi}\left( q^{i} \right)$$

$$= A^{hiT}\left( q^{i} \right)A^{iLT}{\widetilde{\omega}}^{\lambda(i)'}A^{iL}A^{hi}\left( q^{i} \right) + A^{hiT}\left( q^{i} \right){\dot{A}}^{hi}\left( q^{i} \right)$$

对${\dot{A}}^{i}$，如果引入系的全局角速度得到

$${\widetilde{\omega}}^{i}A^{i} = {\widetilde{\omega}}^{\lambda(i)}A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) + A^{\lambda(i)}A^{iL}{\dot{A}}^{hi}\left( q^{i} \right)$$

$${\widetilde{\omega}}^{i} = {\widetilde{\omega}}^{\lambda(i)}A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)\left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) \right)^{T} + A^{\lambda(i)}A^{iL}{\dot{A}}^{hi}\left( q^{i} \right)\left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) \right)^{T}$$

$${\widetilde{\omega}}^{i} = {\widetilde{\omega}}^{\lambda(i)} + A^{\lambda(i)}A^{iL}{\dot{A}}^{hi}\left( q^{i} \right)\left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) \right)^{T} = {\widetilde{\omega}}^{\lambda(i)} + A^{\lambda(i)}A^{iL}{\dot{A}}^{hi}\left( q^{i} \right)A^{hiT}\left( q^{i} \right)A^{iLT}A^{\lambda(i)T}$$

引入上面的关节速度关系通用式：
$${\dot{A}}^{hi}\left( q^{i} \right) = \left\{ \begin{array}{r}
0 \\
\widetilde{jntaxis}\ A^{hi}\left( q^{i} \right){\dot{q}}^{i} \\
A^{hi}\left( q^{i} \right){\widetilde{\omega}}^{hi'}
\end{array} \right.$$

$${\widetilde{\omega}}^{i} = \left\{ \begin{array}{r}
{\widetilde{\omega}}^{\lambda(i)} + 0 \\
{\widetilde{\omega}}^{\lambda(i)} + A^{\lambda(i)}A^{iL}\widetilde{jntaxis}\ A^{hi}\left( q^{i} \right)A^{hiT}\left( q^{i} \right)A^{iLT}A^{\lambda(i)T}{\dot{q}}^{i} \\
{\widetilde{\omega}}^{\lambda(i)} + A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right){\widetilde{\omega}}^{hi'}A^{hiT}\left( q^{i} \right)A^{iLT}A^{\lambda(i)T}
\end{array} \right.\  = \left\{ \begin{array}{r}
{\widetilde{\omega}}^{\lambda(i)} \\
{\widetilde{\omega}}^{\lambda(i)} + A^{\lambda(i)}A^{iL}\widetilde{jntaxis}A^{iLT}A^{\lambda(i)T}{\dot{q}}^{i} \\
{\widetilde{\omega}}^{\lambda(i)} + \widetilde{\left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)\omega^{hi'} \right)}
\end{array} \right.\  = \left\{ \begin{array}{r}
{\widetilde{\omega}}^{\lambda(i)} \\
{\widetilde{\omega}}^{\lambda(i)} + \widetilde{\left( A^{\lambda(i)}A^{iL}\ jntaxis{\ \dot{q}}^{i} \right)} \\
{\widetilde{\omega}}^{\lambda(i)} + \widetilde{\left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)\omega^{hi'} \right)}
\end{array} \right.$$

写为运动子空间S乘广义速度的形式：

$$\omega^{i} = \omega^{\lambda(i)} + S^{R}v^{i}$$

其中广义速度
$$v^{i} = \left\{ \begin{array}{r}
{\dot{q}}^{i},\ \ \ \ \ \ \ slide \\
{\dot{q}}^{i},\ \ \ \ \ \ \ \ hinge \\
\omega^{hi'},\ \ \ ball\ \ \ 
\end{array} \right.$$
，注意ball关节存储的角速度，是参考本体系的

运动子空间为：

$$S^{R} = \left\{ \begin{array}{r}
0_{(3 \times 1)},\ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ slide \\
A^{\lambda(i)}A^{iL}jntaxis,\ \ hinge \\
A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right),\ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ ball\ \ \ 
\end{array} \right.\ \ \ \ \ \$$

#### 5.3.4. P点的速度递推
考虑Bi上固结的任一点$P^{i} = x^{p}$(参考全局系)，若点Pi表达在体系的位置是$x^{piL}$，其全局位置与局部位置之间有关系

$$x^{pi} = x^{i} + A^{i}x^{piL}$$

而Bi的父体上同位置的点$P^{\lambda(i)} = x^{p}$（参考全局系），点$P^{\lambda(i)}$是固定在Bi-1上的，所以

$$x^{p\lambda(i)} = x^{\lambda(i)} + A^{\lambda(i)}x^{p\lambda(i)L}$$

$x^{pi}$和$x^{p\lambda(i)}$相等，但只是瞬时相等，其速度并不等。根据位置相等关系：

$$x^{\lambda(i)} + A^{\lambda(i)}x^{p\lambda(i)L} = x^{i} + A^{i}x^{piL}$$

$$x^{\lambda(i)} - x^{i} + A^{\lambda(i)}x^{p\lambda(i)L} = A^{i}x^{piL}$$

$$x^{piL} = A^{iT}x^{\lambda(i)} - A^{iT}x^{i} + A^{iT}A^{\lambda(i)}x^{p\lambda(i)L}$$

求导计算点pi处的速度：

$${\dot{x}}^{pi} = {\dot{x}}^{i} + {\dot{A}}^{i}x^{piL}$$

推导思路：

$${\dot{x}}^{pi} = {\dot{x}}^{i} + {\dot{A}}^{i}x^{piL} = {\dot{x}}^{i} + {\widetilde{\omega}}^{i}A^{i}x^{piL} = {\dot{x}}^{i} + {\widetilde{\omega}}^{i}\left( x^{pi} - x^{i} \right)$$

引入旋转递推关系：$\omega^{i} = \omega^{\lambda(i)} + S^{R}v^{i}$

$$= {\dot{x}}^{i} + \widetilde{\left( \omega^{\lambda(i)} + S^{R}v^{i} \right)}\left( x^{pi} - x^{i} \right) = {\dot{x}}^{i} + {\widetilde{\omega}}^{\lambda(i)}\left( x^{pi} - x^{i} \right) + \widetilde{\left( S^{R}v^{i} \right)}\left( x^{pi} - x^{i} \right)}$$

对于中间项${\widetilde{\omega}}^{\lambda(i)}\left( x^{pi} - x^{i} \right)$，引入关系：$x^{pi} = x^{p\lambda(i)} = x^{\lambda(i)} + A^{\lambda(i)}x^{p\lambda(i)L}$

$$= {\dot{x}}^{i} + {\widetilde{\omega}}^{\lambda(i)}\left( x^{\lambda(i)} + A^{\lambda(i)}x^{p\lambda(i)L} - x^{i} \right) + \widetilde{\left( S^{R}v^{i} \right)}\left( x^{pi} - x^{i} \right) = {\dot{x}}^{i} + {\widetilde{\omega}}^{\lambda(i)}(x^{\lambda(i)} - x^{i}) + {\widetilde{\omega}}^{\lambda(i)}A^{\lambda(i)}x^{p\lambda(i)L} + \widetilde{\left( S^{R}v^{i} \right)}\left( x^{pi} - x^{i} \right) = {\dot{x}}^{i} + {\widetilde{\omega}}^{\lambda(i)}(x^{\lambda(i)} - x^{i}) + {\dot{A}}^{\lambda(i)}x^{p\lambda(i)L} + \widetilde{\left( S^{R}v^{i} \right)}\left( x^{pi} - x^{i} \right)}$$

后面的项处理完了，下面处理前面的项${\dot{x}}^{i}$，引入关系：$x^{i} = x^{\lambda(i)} + A^{\lambda(i)}x^{iL} + A^{\lambda(i)}A^{iL}x^{hi}(q^{i})$

$${\dot{x}}^{i} = {\dot{x}}^{\lambda(i)} + {\dot{A}}^{\lambda(i)}x^{iL} + {\dot{A}}^{\lambda(i)}A^{iL}x^{hi}\left( q^{i} \right) + A^{\lambda(i)}A^{iL}{\dot{x}}^{hi}\left( q^{i} \right) = {\dot{x}}^{\lambda(i)} + \omega^{\lambda(i)}A^{\lambda(i)}x^{iL} + \omega^{\lambda(i)}A^{\lambda(i)}A^{iL}x^{hi}\left( q^{i} \right) + A^{\lambda(i)}A^{iL}{\dot{x}}^{hi}\left( q^{i} \right) = {\dot{x}}^{\lambda(i)} + \omega^{\lambda(i)}\left( A^{\lambda(i)}x^{iL} + A^{\lambda(i)}A^{iL}x^{hi}\left( q^{i} \right) \right) + A^{\lambda(i)}A^{iL}{\dot{x}}^{hi}\left( q^{i} \right)$$

其中高亮部分可以还原为位置关系：$x^{i} - x^{\lambda(i)} = A^{\lambda(i)}x^{iL} + A^{\lambda(i)}A^{iL}x^{hi}\left( q^{i} \right)$,
，所以

$${\dot{x}}^{i} = {\dot{x}}^{\lambda(i)} + \omega^{\lambda(i)}\left( x^{i} - x^{\lambda(i)} \right) + A^{\lambda(i)}A^{iL}{\dot{x}}^{hi}\left( q^{i} \right)$$

代回：

$$= {\dot{x}}^{\lambda(i)} + \omega^{\lambda(i)}\left( x^{i} - x^{\lambda(i)} \right) + A^{\lambda(i)}A^{iL}{\dot{x}}^{hi}\left( q^{i} \right) + {\widetilde{\omega}}^{\lambda(i)}(x^{\lambda(i)} - x^{i}) + {\dot{A}}^{\lambda(i)}x^{p\lambda(i)L} + \widetilde{\left( S^{R}v^{i} \right)}\left( x^{pi} - x^{i} \right) = {\dot{x}}^{\lambda(i)} + A^{\lambda(i)}A^{iL}{\dot{x}}^{hi}\left( q^{i} \right) + {\dot{A}}^{\lambda(i)}x^{p\lambda(i)L} + \widetilde{\left( S^{R}v^{i} \right)}\left( x^{pi} - x^{i} \right) = {\dot{x}}^{\lambda(i)} + {\dot{A}}^{\lambda(i)}x^{p\lambda(i)L} + A^{\lambda(i)}A^{iL}{\dot{x}}^{hi}\left( q^{i} \right) + \widetilde{\left( S^{R}v^{i} \right)}\left( x^{pi} - x^{i} \right)}$$

其中高亮部分满足${\dot{x}}^{p\lambda(i)} = {\dot{x}}^{\lambda(i)} + {\dot{A}}^{\lambda(i)}x^{p\lambda(i)L}$：

所以

$${\dot{x}}^{pi} = {\dot{x}}^{p\lambda(i)} + A^{\lambda(i)}A^{iL}{\dot{x}}^{hi}\left( q^{i} \right) + \widetilde{\left( S^{R}v^{i} \right)}\left( x^{pi} - x^{i} \right)$$

稍微变换：

$${\dot{x}}^{pi} = {\dot{x}}^{p\lambda(i)} + A^{\lambda(i)}A^{iL}{\dot{x}}^{hi}\left( q^{i} \right) - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R}v^{i}$$

引入${\dot{x}}^{hi}\left( q^{i} \right)$的形式：

$${\dot{x}}^{hi}\left( q^{i} \right) = \left\{ \begin{array}{r}
jntaxis\ {\dot{q}}^{i} \\
\widetilde{\left( A^{hi}\left( q^{i} \right)jntpos \right)}\ jntaxis\ {\dot{q}}^{i} \\
\widetilde{\left( A^{hi}\left( q^{i} \right)jntpos \right)}\omega^{hi}
\end{array} \right.$$

得到：

$${\dot{x}}^{pi} = {\dot{x}}^{p\lambda(i)} + A^{\lambda(i)}A^{iL}S^{TL}v^{i} - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R}v^{i} = {\dot{x}}^{p\lambda(i)} + \left( A^{\lambda(i)}A^{iL}S^{TL} - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R} \right)v^{i} = = {\dot{x}}^{p\lambda(i)} + S^{T}v^{i}$$

$$S^{T} = A^{\lambda(i)}A^{iL}S^{TL} - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R} = \left\{ \begin{array}{r}
A^{\lambda(i)}A^{iL}jntaxis\  - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R} \\
A^{\lambda(i)}A^{iL}\widetilde{\left( A^{hi}\left( q^{i} \right)jntpos \right)}\ jntaxis - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R}\  \\
A^{\lambda(i)}A^{iL}\widetilde{\left( A^{hi}\left( q^{i} \right)jntpos \right)} - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R}
\end{array} \right.$$

另一种球关节的形式：

$$S^{T} = A^{\lambda(i)}A^{iL}S^{TL} - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R} = \left\{ \begin{array}{r}
A^{\lambda(i)}A^{iL}jntaxis\  - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R} \\
A^{\lambda(i)}A^{iL}\widetilde{\left( A^{hi}\left( q^{i} \right)jntpos \right)}\ jntaxis - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R}\  \\
A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)\widetilde{jntpos}\  - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R}
\end{array} \right.$$

对于hinge：

$$S^{T} = A^{\lambda(i)}A^{iL}\widetilde{\left( A^{hi}\left( q^{i} \right)jntpos \right)}\ jntaxis - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R} = - A^{\lambda(i)}A^{iL}\widetilde{(jntaxis)}\ A^{hi}\left( q^{i} \right)jntpos + \widetilde{S^{R}}\left( x^{pi} - x^{i} \right) = - A^{\lambda(i)}A^{iL}\widetilde{(jntaxis)}\ A^{hi}\left( q^{i} \right)jntpos + \widetilde{\left( A^{\lambda(i)}A^{iL}jntaxis \right)}\left( x^{pi} - x^{i} \right) = - \widetilde{\left( A^{\lambda(i)}A^{iL}\ jntaxis \right)}A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)jntpos + \widetilde{\left( A^{\lambda(i)}A^{iL}jntaxis \right)}\left( x^{pi} - x^{i} \right) = \widetilde{\left( A^{\lambda(i)}A^{iL}\ jntaxis \right)}\left( - A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)jntpos + \left( x^{pi} - x^{i} \right) \right) = \widetilde{\left( A^{\lambda(i)}A^{iL}\ jntaxis \right)}\left( x^{pi} - (x^{i} + A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)jntpos) \right)$$

其中$(x^{i} + A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)jntpos)$正是关节点的全局位置

对于ball，按照另一种球关节的形式推导，$S^{R} = A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)$，

$$S^{T} = A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)\widetilde{jntpos}\  - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R} = A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)\widetilde{jntpos} - \widetilde{\left( x^{pi} - x^{i} \right)}A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) = A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)\widetilde{jntpos} - (A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right))\left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) \right)^{T}\widetilde{\left( x^{pi} - x^{i} \right)}A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) = A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)\widetilde{jntpos} - \left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) \right)\widetilde{\left( \left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) \right)^{T}\left( x^{pi} - x^{i} \right) \right)} = A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)\left( \widetilde{jntpos} - \widetilde{\left( \left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) \right)^{T}\left( x^{pi} - x^{i} \right) \right)} \right)$$

对于ball，按照另一种球关节的形式推导，另一种路径$S^{R} = A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)$

$$S^{T} = A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)\widetilde{jntpos}\  - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R} = A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)\widetilde{jntpos}\left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) \right)^{T}\left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) \right) - \widetilde{\left( x^{pi} - x^{i} \right)}A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) = \widetilde{\left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)jntpos \right)}\left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) \right) - \widetilde{\left( x^{pi} - x^{i} \right)}A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) = \left( \widetilde{\left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)jntpos \right)} - \widetilde{\left( x^{pi} - x^{i} \right)} \right)A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) = \widetilde{\left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)jntpos - \left( x^{pi} - x^{i} \right) \right)}A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) = - \widetilde{\left( x^{pi} - \left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)jntpos + x^{i} \right) \right)}A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)$$

$${\dot{x}}^{pi} = {\dot{x}}^{p\lambda(i)} + S^{T}v^{i}$$

$$S^{T} = \left\{ \begin{array}{r}
A^{\lambda(i)}A^{iL}jntaxis\  - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R} \\
A^{\lambda(i)}A^{iL}\widetilde{\left( A^{hi}\left( q^{i} \right)jntpos \right)}\ jntaxis - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R}\  \\
A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)\widetilde{jntpos}\  - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R}
\end{array} \right.\  = \left\{ \begin{array}{r}
A^{\lambda(i)}A^{iL}jntaxis\ \ \ \ \ \ \ \ \ \  \\
\widetilde{\left( A^{\lambda(i)}A^{iL}\ jntaxis \right)}\left( x^{pi} - (x^{i} + A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)jntpos) \right)\  \\
 - \widetilde{\left( x^{pi} - \left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)jntpos + x^{i} \right) \right)}A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)
\end{array} \right.$$

#### 5.3.5. Mujoco的速度递推总结：
角速度递推，

$$\omega^{i} = \omega^{\lambda(i)} + S^{R}v^{i}$$

$$S^{R} = \left\{ \begin{array}{r}
0_{(3 \times 1)},\ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ slide\  \\
A^{\lambda(i)}A^{iL}jntaxis,\ \ \ \ \ \ hinge \\
A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right),\ \ \ \ \ \ \ ball\ \ \ 
\end{array} \right.$$

线速度递推（各个体上，处于全局系下P点处的点的速度）：

$${\dot{x}}^{pi} = {\dot{x}}^{p\lambda(i)} + S^{T}v^{i}$$

$$S^{T} = \left\{ \begin{array}{r}
A^{\lambda(i)}A^{iL}jntaxis\  - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R},\ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ slide\ \  \\
A^{\lambda(i)}A^{iL}\widetilde{\left( A^{hi}\left( q^{i} \right)jntpos \right)}\ jntaxis - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R},\ \ \ \ \ hinge\  \\
A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)\widetilde{jntpos}\  - \widetilde{\left( x^{pi} - x^{i} \right)}S^{R},\ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ ball\ \ \ \ 
\end{array} \right.\  = \left\{ \begin{array}{r}
A^{\lambda(i)}A^{iL}jntaxis\ \ \ \ \ \ \ \ \ \  \\
\widetilde{\left( A^{\lambda(i)}A^{iL}\ jntaxis \right)}\left( x^{pi} - (x^{i} + A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)jntpos) \right)\  \\
 - \widetilde{\left( x^{pi} - \left( A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)jntpos + x^{i} \right) \right)}A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right)
\end{array} \right.$$

分别是对slide，hinge和ball

### 5.4. 加速度递推关系
#### 5.4.1. Free关节
Mujoco中Free使用广义加速度为$\left[ \begin{array}{r} a^{i} \\ \varepsilon^{'i} \end{array} \right]$，角加速度是在体系下表达的。

考虑Bi上一点P的速度与角速度：

$$\omega^{i} = \begin{bmatrix}
0 & A^{i}
\end{bmatrix}\left[ \begin{array}{r}
v^{i} \\
\omega^{'i}
\end{array} \right] = S^{R}\left[ \begin{array}{r}
v^{i} \\
\omega^{'i}
\end{array} \right],\ \ S^{R} = \begin{bmatrix}
0 & A^{i}
\end{bmatrix}$$

$${\dot{x}}^{pi} = \begin{bmatrix}
I & - A^{i}{\widetilde{x}}^{piL}
\end{bmatrix}\left[ \begin{array}{r}
v^{i} \\
\omega^{'i}
\end{array} \right] = \begin{bmatrix}
I & - \widetilde{\left( x^{pi} - x^{i} \right)}A^{i}
\end{bmatrix}\left[ \begin{array}{r}
v^{i} \\
\omega^{'i}
\end{array} \right] = S^{T}\left[ \begin{array}{r}
v^{i} \\
\omega^{'i}
\end{array} \right],\ \ S^{T} = \begin{bmatrix}
I & - A^{i}{\widetilde{x}}^{piL}
\end{bmatrix} = \begin{bmatrix}
I & - \widetilde{\left( x^{pi} - x^{i} \right)}A^{i}
\end{bmatrix}$$

考虑Bi上一点P的加速度和角加速度：

$${\dot{\omega}}^{i} = S^{R}\left[ \begin{array}{r}
{\dot{v}}^{i} \\
{\dot{\omega}}^{'i}
\end{array} \right] + {\dot{S}}^{R}\left[ \begin{array}{r}
v^{i} \\
\omega^{'i}
\end{array} \right]$$

$${\ddot{x}}^{pi} = S^{T}\left[ \begin{array}{r}
{\dot{v}}^{i} \\
{\dot{\omega}}^{'i}
\end{array} \right] + {\dot{S}}^{T}\left[ \begin{array}{r}
v^{i} \\
\omega^{'i}
\end{array} \right]$$

感觉freejoint这样推有点蠢

$${\dot{S}}^{R} = \begin{bmatrix}
0 & {\dot{A}}^{i}
\end{bmatrix} = \begin{bmatrix}
0 & \widetilde{\omega}A^{i}
\end{bmatrix}$$

$${\dot{S}}^{T} = \begin{bmatrix}
0 & - \widetilde{\left( {\dot{x}}^{pi} - {\dot{x}}^{i} \right)}A^{i} - \widetilde{\left( x^{pi} - x^{i} \right)}{\dot{A}}^{i}
\end{bmatrix} = \begin{bmatrix}
0 & - \widetilde{\left( {\dot{x}}^{pi} - {\dot{x}}^{i} \right)}A^{i} - \widetilde{\left( x^{pi} - x^{i} \right)}{\dot{A}}^{i}
\end{bmatrix}$$

Bi体的角加速度为

$$\varepsilon^{i} = A^{i}\varepsilon^{'i}$$

考虑Bi上固结的任一点$P^{i} = x^{p}$(参考全局系)，若点Pi表达在体系的位置是$x^{piL}$(常量)，其全局位置与局部位置之间有关系

$$x^{pi} = x^{i} + A^{i}x^{piL}$$

则Bi上的p点的速度为

$${\dot{x}}^{pi} = v^{i} + {\dot{A}}^{i}x^{piL} = v^{i} + A^{i}{\widetilde{\omega}}^{'i}x^{piL} = v^{i} - A^{i}{\widetilde{x}}^{piL}\omega^{'i}$$

加速度为：

$${\ddot{x}}^{pi} = S^{T}\left[ \begin{array}{r}
{\dot{v}}^{i} \\
{\dot{\omega}}^{'i}
\end{array} \right] + {\dot{S}}^{T}\left[ \begin{array}{r}
v^{i} \\
\omega^{'i}
\end{array} \right]$$

#### 5.4.2. 其他关节
对速度递推关系

$$\omega^{i} = \omega^{\lambda(i)} + S^{R}v^{i}$$

$${\dot{x}}^{pi} = {\dot{x}}^{p\lambda(i)} + S^{T}v^{i}$$

求导，得到加速度递推关系：

$$\varepsilon^{i} = \varepsilon^{\lambda(i)} + S^{R}{\dot{v}}^{i} + {\dot{S}}^{R}v^{i}$$

$${\ddot{x}}^{pi} = {\ddot{x}}^{p\lambda(i)} + S^{T}{\dot{v}}^{i} + {\dot{S}}^{T}v^{i}$$

这里，${\dot{v}}^{i}$是广义加速度。${\dot{S}}^{R}$和${\dot{S}}^{T}$是运动子空间的导数。

#### 5.4.3. 运动子空间的时间导数
Mujoco中还计算了cdofdot，即为运动子空间的时间导数，

转动：

$$S^{R} = \left\{ \begin{array}{r}
0_{(3 \times 1)},\ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ \ slide\  \\
A^{\lambda(i)}A^{iL}jntaxis,\ \ \ \ \ \ hinge \\
A^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right),\ \ \ \ \ \ \ ball\ \ \ 
\end{array} \right.$$

求导：

对于slide

$${\dot{S}}^{R} = 0_{(3 \times 1)}$$

对于hinge：

$${\dot{S}}^{R} = {\dot{A}}^{\lambda(i)}A^{iL}jntaxis$$

考虑

对于ball：

$${\dot{S}}^{R} = {\dot{A}}^{\lambda(i)}A^{iL}A^{hi}\left( q^{i} \right) + A^{\lambda(i)}A^{iL}{\dot{A}}^{hi}\left( q^{i} \right)$$

Mujoco使用的计算式：

$$\dot{S} = cvel \times S$$

## 6. 前向动力学Forward Dynamics ，The Composite-Rigid-Body Algorithm
The Composite-Rigid-Body method计算Forward
Dynamics，先构造系统的动力学方程，然后求解$H\ddot{q} + C = \tau$。算法时间复杂度为$O(n^{3})$。这部分参考featherstone的书中的chapter
6，同时对mujoco中对此算法的实现进行说明。

### 6.1. CRB算法
复合刚体算法，CRB，用于计算铰接多刚体系统的铰空间的质量矩阵。其推导与笛卡尔空间质量阵的推导类似，可以从动能开始，考虑一个树状铰接体系统，系统动能为每个体的动能和：

$$T = \frac{1}{2}\sum_{k = 1}^{N_{B}}\mathbf{v}_{k}^{T}\mathbf{I}_{k}\mathbf{v}_{k}.$$

该式是spatial
vector表达的，其中的$\mathbf{I}_{k}$是spatial惯性（6×6），$\mathbf{v}_{k}$是spatial速度（6×1），

这里可以认为$I_{k}$是参考全局系原点的、$v_{k}$是参考全局系的刚体的速度（全局系的速度匹配全局系的惯性）。这个spatial
vector式使用矩阵表达为：

$$T = \frac{1}{2}\sum_{k = 1}^{N_{B}}\mathbf{v}_{k}^{T}\mathbf{I}_{k}\mathbf{v}_{k}$$

$$\mathbf{v}_{k} = \begin{bmatrix} \boldsymbol{\omega} \\ \mathbf{v}_{p} \end{bmatrix}$$

$$\mathbf{I}_{k} = \begin{bmatrix} \mathbf{I}_{p} & \mathbf{0} \\ \mathbf{0} & m\mathbf{I}_{33} \end{bmatrix}$$

（空间惯性阵的完整6×6形式见 §3.5；当参考点选在质心c时，非对角项消失，$\mathbf{I}_{p}$即为$\overline{\mathbf{I}}_{C}$。）

此处的$\mathbf{v}_{k}$和$\mathbf{I}_{k}$表达式中，$\mathbf{\omega}$**和**$m\mathbf{I}_{\mathbf{33}}$**与位置无关，**$\mathbf{v}_{\mathbf{p}}$**和**$\mathbf{I}_{p}$与位置有关，这里应该指的是质心处的速度（$\mathbf{v}_{\mathbf{c}}$）和质量对质心取矩（$\mathbf{I}_{C}$），但选取其他位置也成立。

其中k体的速度$\mathbf{v}_{k}$，可以从根结点的速度开始，逐铰接链累加速度得到：

$$\mathbf{v}_{k} = \sum_{i \in \kappa(k)}^{}\mathbf{S}_{i}{\dot{\mathbf{q}}}_{i}$$

其中$\kappa(k)$是第k个刚体的支撑集，也就是从base体到k体路径上的所有体。

将上面的速度条件代入动能式：

$$T = \frac{1}{2}\sum_{k = 1}^{N_{B}} \left( \sum_{i \in \kappa(k)} S_{i} \dot{q}_{i} \right)^{T} I_{k} \left( \sum_{j \in \kappa(k)} S_{j} \dot{q}_{j} \right)$$

内部求和$\sum_{i \in \kappa(k)}^{}$和$\sum_{j \in \kappa(k)}^{}$可以扩张到对整个乘项求和：

$$T = \frac{1}{2}\sum_{k = 1}^{N_{B}}\sum_{i \in \kappa(k)}^{}\sum_{j \in \kappa(k)} \dot{q}_{i}^{T}S_{i}^{T}I_{k}S_{j}\dot{q}_{j}$$

上式可以等效为：

$$T = \frac{1}{2}\sum_{i = 1}^{N_{B}}\sum_{j = 1}^{N_{B}}\sum_{k \in \nu(i) \cap \nu(j)} \dot{q}_{i}^{T}S_{i}^{T}\mathbf{I}_{k}\mathbf{S}_{j}\dot{q}_{j}$$

为什么他俩等效？

第一式表示，遍历体k和铰i、j，当体k同时被铰i、j支撑时计算乘项并求和

第二式也表示，遍历铰i、j和体k，当体k同时被铰i、j支撑（k同时是体i、j的子树）时计算乘项并求和。

这里子树求交满足：

$$\nu(i) \cap \nu(j) = \begin{cases}
\nu(i) & \text{if } i \in \nu(j)，即i体在j子树下 \\
\nu(j) & \text{if } j \in \nu(i)，即j体在i子树下 \\
\varnothing & \text{otherwise}，即i、j属不同分支
\end{cases}$$

基于铰空间惯性阵$H$和广义速度$\dot{q}$计算动能的一般形式为：

$$T = \frac{1}{2}{\dot{q}}^{T}\mathbf{H}\dot{\mathbf{q}} = \frac{1}{2}\sum_{i = 1}^{N_{B}}\sum_{j = 1}^{N_{B}}{\dot{\mathbf{q}}}_{i}^{T}\mathbf{H}_{ij}{\dot{\mathbf{q}}}_{j}$$

与上面的动能式比较可知：

$$\mathbf{H}_{ij} = \sum_{k \in \nu(i) \cap \nu(j)}^{}\mathbf{S}_{i}^{T}\mathbf{I}_{k}\mathbf{S}_{j} = \mathbf{S}_{i}^{T}\left( \sum_{k \in \nu(i) \cap \nu(j)}^{}\mathbf{I}_{k} \right)\mathbf{S}_{j}$$

代入$\nu(i) \cap \nu(j)$的形式，有：

$$\mathbf{H}_{ij} = \begin{cases}
\mathbf{S}_{i}^{T}\left( \sum_{k \in \nu(i)}\mathbf{I}_{k} \right)\mathbf{S}_{j} & \text{if } i \in \nu(j) \\
\mathbf{S}_{i}^{T}\left( \sum_{k \in \nu(j)}\mathbf{I}_{k} \right)\mathbf{S}_{j} & \text{if } j \in \nu(i) \\
\mathbf{0} & \text{otherwise}
\end{cases}$$

考虑到H中有子树惯性项$\sum_{k \in \nu(i)}^{}\mathbf{I}_{k}$，可以定义复合刚体惯性（composite
rigid body inertial）：

$$I_{i}^{c} = \sum_{j \in \nu(i)} I_{j}$$

递推表示为：

$$I_{i}^{c} = I_{i} + \sum_{j \in \mu(i)} I_{j}^{c}$$

那么广义质量阵写为：

$$\mathbf{H}_{ij} = \begin{cases}
\mathbf{S}_{i}^{T}\mathbf{I}_{i}^{c}\mathbf{S}_{j} & \text{if } i \in \nu(j) \\
\mathbf{S}_{i}^{T}\mathbf{I}_{j}^{c}\mathbf{S}_{j} & \text{if } j \in \nu(i) \\
\mathbf{0} & \text{otherwise}
\end{cases}$$

### 6.2. H矩阵的分解和回代
对H进行预分解，有助于后续的求逆和加速度计算，由于H的分支诱导稀疏性质，可以设计特殊的高效的分解算法。根据H的形式

$$\mathbf{H}_{ij} = \begin{cases}
\mathbf{S}_{i}^{T}\mathbf{I}_{i}^{c}\mathbf{S}_{j} & \text{if } i \in \nu(j)，即i体在j子树下 \\
\mathbf{S}_{i}^{T}\mathbf{I}_{j}^{c}\mathbf{S}_{j} & \text{if } j \in \nu(i)，即j体在i子树下 \\
\mathbf{0} & \text{otherwise}，即i、j属不同分支
\end{cases}$$

可知只有i、j体属于同一支的情况下，$H_{ij}$不为0，这就是分支诱导稀疏性。而i、j体是否属于同一支可以通过父节点数组$\lambda()$表达

这种稀疏性对于H矩阵的影响可以表达为：

在H的每一行k中，主对角线以下的非零元只出现在列$\lambda(k)$、$\lambda(\lambda(k))$、$\lambda(\lambda(k))$、、、、

![](mujoco-dynamics.assets/image5.png)

利用这种稀疏性，书里提供了两类分解算法：

$$H = L^{T}DL$$

$$H = L^{T}L$$

其中mujoco使用$H = L^{T}DL$。

## 7. 广义主动力中的执行器（与 CRBA/RNE 的分工）

本书 §6 的 CRB 算法给出广义质量矩阵 $H$（MuJoCo 字段 `qM` / $M$），用于 $M\dot{v}$ 项。递归牛顿–欧拉（RNE）在 `flg_acc=0` 下给出 bias 力 $c$（`qfrc_bias`：科氏、离心、重力）。二者均**不**包含用户控制或执行器输出。

MuJoCo 连续时间运动方程（[theory-2 §2.5、§3.1](mujoco-theory-2-约束和求解.md)）可概括为：

$$M\dot{v} + c = \tau_{\text{passive}} + \tau_{\text{actuator}} + \tau_{\text{applied}} + J^{T} f$$

执行器广义力 $\tau_{\text{actuator}}$ 由传动梯度（力臂）与传动空间标量力线性组合得到：$\tau_{\text{actuator}} = \sum_k \nabla l_k\, p_k$，在代码中为 `qfrc_actuator = moment^T * actuator_force`。传动、控制、激活状态与力生成的完整定义见 [theory-2 **§3**](mujoco-theory-2-约束和求解.md)。

执行器 XML 上的 `armature` / `damping` 会改变 $M$ 的对角元（经 `mj_makeM`），属于对惯量模型的修正，而非 $c$ 或 $\tau_{\text{passive}}$ 的一部分（theory-2 §3.8）。

同一运动方程中的 $\tau_{\text{passive}}$ 还可包含弹簧阻尼，以及在浸没介质中受到的流体阻力、升力与加质量效应；后者只依赖 $(q,v)$，理论见 **§8**。

## 8. 流体与空气力

MuJoCo 不求解 Navier–Stokes 方程，而是在刚体局部坐标系里用**无状态**阻力–升力模型给出与速度相关的力 $\mathbf{f}$、力矩 $\mathbf{g}$，用来模拟飞行、游泳等情形。流体介质用密度 $\rho$ 与运动黏度 $\beta$ 描述，周围流体本身没有额外动力学状态。公式体系与 [Fluid forces](https://mujoco.readthedocs.io/en/stable/computation/fluid.html) 一致；下文按物理线索整理。

默认按**整个刚体**用一个与主惯轴对齐的**惯性盒**估计外形；若要对翼面、躯干等分别设系数并考虑升力与加质量，则对每个 geom 用**椭球**近似。同一刚体上只要有一个 geom 启用椭球流体模型，该刚体的惯性盒流体计算就会关掉，改为对各椭球 geom 的贡献求和。

### 8.0. 本节符号

| 符号 | 含义 |
|------|------|
| $\rho,\beta$ | 流体密度、运动黏度 |
| $\mathbf{v},\boldsymbol{\omega}$ | 流体计算采用的局部系线速度、角速度 |
| $r_x,r_y,r_z$ | 惯性盒半边长或椭球半轴 |
| $C_{D,\text{blunt}},C_{D,\text{slender}},C_{D,\text{angular}}$ | 钝体、细长、角向阻力系数 |
| $C_K,C_M$ | Kutta、Magnus 升力系数 |
| $\mathbf{m}_A,\mathbf{I}_A$ | 主轴方向的加质量、加转动惯量 |

### 8.1. 假设与选用

设 $\rho>0$ 和/或 $\beta>0$ 即开启流体力；$\beta$ 也可单独使用以增加黏性阻尼而不引入惯性阻力。有全局来流 $\mathbf{w}$ 时，阻力使用相对速度 $\mathbf{v}_{\mathrm{rel}}=\mathbf{v}-\mathbf{w}$（在相应参考系中写出），角速度仍取体固连系的 $\boldsymbol{\omega}$；下文公式中的 $\mathbf{v}$ 在需要时即指已减去来流后的量。

模型同时含 $|v|v$ 型二次阻力（高 Reynolds 数 $Re\sim ul/\beta$）与 Stokes 型线性黏性项；具体哪一项占优由速度与特征尺度决定。因力多依赖速度，步进仿真时宜用隐式或 implicitfast 积分器；$\partial\tau/\partial v$ 如何进入有效惯量见 **§8.7** 与 [theory-2 §5.4](mujoco-theory-2-约束和求解.md)。

### 8.2. 惯性盒模型

由质量 $\mathcal{M}$ 与主轴惯量 $\mathcal{I}_{xx},\mathcal{I}_{yy},\mathcal{I}_{zz}$ 可反推等效惯性盒半边长（与可视化中的等效惯性盒相同）：

$$
\begin{aligned}
r_x &= \sqrt{\frac{3}{2\mathcal{M}}\left(\mathcal{I}_{yy}+\mathcal{I}_{zz}-\mathcal{I}_{xx}\right)},\\
r_y &= \sqrt{\frac{3}{2\mathcal{M}}\left(\mathcal{I}_{zz}+\mathcal{I}_{xx}-\mathcal{I}_{yy}\right)},\\
r_z &= \sqrt{\frac{3}{2\mathcal{M}}\left(\mathcal{I}_{xx}+\mathcal{I}_{yy}-\mathcal{I}_{zz}\right)}.
\end{aligned}
$$

流体载荷分解为二次阻力 $\mathbf{f}_D,\mathbf{g}_D$ 与线性黏性 $\mathbf{f}_V,\mathbf{g}_V$：

$$
\mathbf{f}_{\text{inertia}}=\mathbf{f}_D+\mathbf{f}_V,\qquad
\mathbf{g}_{\text{inertia}}=\mathbf{g}_D+\mathbf{g}_V.
$$

在盒坐标下（下标 $i,j,k$ 轮替 $x,y,z$），二次项为

$$
\begin{aligned}
f_{D,i} &= -2\rho\, r_j r_k\, |v_i|\, v_i,\\
g_{D,i} &= -\frac{1}{2}\rho\, r_i\left(r_j^4+r_k^4\right)|\omega_i|\,\omega_i,
\end{aligned}
$$

可粗看为迎风面积 $\propto r_j r_k$ 上的 $|v|v$ 阻力，以及转动引起的类似力矩。线性黏性取 $r_{\mathrm{eq}}=(r_x+r_y+r_z)/3$，在盒坐标下

$$
f_{V,i}=-6\beta\pi r_{\mathrm{eq}}\, v_i,\qquad
g_{V,i}=-8\beta\pi r_{\mathrm{eq}}^3\, \omega_i.
$$

该模型**没有** Magnus、Kutta 升力和加质量；若要扑翼、旋翼一类效应，需用下文椭球模型。

### 8.3. 椭球几何与迎风投影

椭球模型将 geom 近似为半轴 $\mathbf{r}=\{r_x,r_y,r_z\}$、体积 $V=\frac{4\pi}{3}r_x r_y r_z$，主轴随体运动。相对来流单位方向 $\mathbf{u}$ 下，椭球在法向为 $\mathbf{u}$ 的平面上的正投影面积为

$$
A^{\mathrm{proj}}_{\mathbf{u}}
=\pi\sqrt{
\frac{r_y^4 r_z^4 u_x^2 + r_z^4 r_x^4 u_y^2 + r_x^4 r_y^4 u_z^2}
     {r_y^2 r_z^2 u_x^2 + r_z^2 r_x^2 u_y^2 + r_x^2 r_y^2 u_z^2}
}.
$$

这是曲面外轮廓面积，不是简单圆柱投影；三轴相等时退化为 $\pi r^2$。记 $r_{\max},r_{\mathrm{mid}}$ 为半轴的最大值与中间值，另取参考面积 $A_{\max}=\pi r_{\max} r_{\mathrm{mid}}$，后续阻力将把 $A^{\mathrm{proj}}_{\mathbf{v}}$ 与 $(A_{\max}-A^{\mathrm{proj}}_{\mathbf{v}})$ 加权组合，以兼顾钝体迎风面与细长部分的表皮阻力。

### 8.4. 加质量

加速运动要带动周围流体，其效果像附加在物体上的惯性；势流里即使无黏也如此。在对称假设下，流体动能写成

$$
2\mathcal{T}=m_{A,x}v_x^2+m_{A,y}v_y^2+m_{A,z}v_z^2
+I_{A,x}\omega_x^2+I_{A,y}\omega_y^2+I_{A,z}\omega_z^2,
$$

由 $\mathcal{T}$ 对 $\mathbf{v},\boldsymbol{\omega}$ 的变分得到（$\circ$ 为逐分量积）

$$
\begin{aligned}
\mathbf{f}_A &= -\mathbf{m}_A\circ\dot{\mathbf{v}}
+\left(\mathbf{m}_A\circ\mathbf{v}\right)\times\boldsymbol{\omega},\\
\mathbf{g}_A &= -\mathbf{I}_A\circ\dot{\boldsymbol{\omega}}
+\left(\mathbf{m}_A\circ\mathbf{v}\right)\times\mathbf{v}
+\left(\mathbf{I}_A\circ\boldsymbol{\omega}\right)\times\boldsymbol{\omega}.
\end{aligned}
$$

加速项 $-\mathbf{m}_A\circ\dot{\mathbf{v}}$ 即熟悉的 $-m_{\mathrm{add}}\mathbf{a}$；匀速、无转动时该项为零，但平动–转动的叉乘耦合仍可存在。椭球上 $m_{A,i}=\rho V\,\kappa_i/(2-\kappa_i)$，$\kappa_i$ 由半轴确定的椭圆积分；虚拟转动惯量 $I_{A,i}$ 有相应闭式。加质量只由几何决定，不能像阻力系数那样随意缩放。

### 8.5. 椭球上的阻力与合力

高 $Re$ 下椭球线阻力取

$$
\mathbf{f}_D=-\rho\left[
C_{D,\text{blunt}}\,A^{\mathrm{proj}}_{\mathbf{v}}
+C_{D,\text{slender}}\left(A_{\max}-A^{\mathrm{proj}}_{\mathbf{v}}\right)\right]
\|\mathbf{v}\|\,\mathbf{v},
$$

角向二次阻力用参考惯量 $I_{D,ii}=\frac{8\pi}{15}\, r_i\,\max(r_j,r_k)^4$，令 $\mathbf{I}_{\max}$ 为各分量皆等于 $\max_k I_{D,kk}$ 的向量，则

$$
\mathbf{g}_D=-\rho\,\boldsymbol{\omega}\circ\left[
C_{D,\text{angular}}\,\mathbf{I}_D
+C_{D,\text{slender}}\left(\mathbf{I}_{\max}-\mathbf{I}_D\right)\right].
$$

线性与二次黏性在同一速度方向上合成等效阻尼；等效球半径 $r_D=(r_x+r_y+r_z)/3$ 时

$$
\mathbf{f}_V=-6\pi r_D\,\beta\,\mathbf{v},\qquad
\mathbf{g}_V=-8\pi r_D^3\,\beta\,\boldsymbol{\omega}.
$$

常温空气中 Stokes 式仅在 $u\cdot l\lesssim 2\times 10^{-4}\,\mathrm{m^2/s}$ 量级较准，仿真里常与 $|v|v$ 项并存。惯性盒一节中的 $f_{V,i},g_{V,i}$ 即同一 Stokes 思想在盒坐标下的写法，此处不再重复。

椭球所受流体合力、力矩为

$$
\begin{aligned}
\mathbf{f}_{\text{ellipsoid}} &= \mathbf{f}_A+\mathbf{f}_D+\mathbf{f}_M+\mathbf{f}_K+\mathbf{f}_V,\\
\mathbf{g}_{\text{ellipsoid}} &= \mathbf{g}_A+\mathbf{g}_D+\mathbf{g}_V.
\end{aligned}
$$

Magnus 与 Kutta 只出现在 $\mathbf{f}$ 中；$\mathbf{g}$ 一侧为加质量、角阻力与角黏性。

### 8.6. 升力

#### Magnus

旋转体在黏性流体中带动近壁环流，受到与 $\boldsymbol{\omega}\times\mathbf{v}$ 成正比的侧向力，写成

$$
\mathbf{f}_M=C_M\,\rho\, V\,\boldsymbol{\omega}\times\mathbf{v},
$$

$C_M$ 常取 $1$。同一 $(\mathbf{v},\boldsymbol{\omega})$ 下 Magnus 项可能与加质量耦合力反号，调扑翼参数时需一并考虑。

#### Kutta

二维定常流中 Kutta–Joukowski 定理给出 $L=\rho u\Gamma$（$\Gamma$ 为环量）。有尖尾缘的物体会调整环量，使后驻点留在尾缘，从而出现升力。三维椭球上先构造与迎风截面有关的法向 $\mathbf{n}_{s,\mathbf{v}}$，单位化后将速度分解，得到

$$
\mathbf{f}_K=\frac{C_K\,\rho\, A^{\mathrm{proj}}_{\mathbf{v}}}{\|\mathbf{v}\|}
\left(\mathbf{v}\times\mathbf{v}_\parallel\right)\times\mathbf{v}
=C_K\,\rho\, A^{\mathrm{proj}}_{\mathbf{v}}
\left(\hat{\mathbf{v}}\cdot\hat{\mathbf{n}}_{s,\mathbf{v}}\right)
\left(\hat{\mathbf{n}}_{s,\mathbf{v}}\times\mathbf{v}\right)\times\mathbf{v},
$$

其中

$$
\mathbf{n}_{s,\mathbf{v}}=\left\{\frac{r_y r_z}{r_x}v_x,\,\frac{r_z r_x}{r_y}v_y,\,\frac{r_x r_y}{r_z}v_z\right\}.
$$

球体上 $\mathbf{f}_K=\mathbf{0}$；扁椭球在盘面内平动时 Kutta 环量消掉，沿法向分量运动时环量主要在薄轴方向——钝面上难形成升力，薄片迎风才显著。

![](mujoco-dynamics.assets/kutta_cond_plate.svg)

*薄板尾缘：驻点、分裂流线与分离区产生环量与升力（示意）。*

### 8.7. 流体力对速度与广义速度的导数

浸没介质中的力 $\mathbf{f}(\mathbf{v},\boldsymbol{\omega})$ 随速度变快（二次阻力、升力等）。若时间步进只把该力当常数，大步长易数值发散。MuJoCo 在 `implicit` / `implicitfast` 积分中对光滑主动力做一阶 Taylor 展开，引入阻尼矩阵 $D$，有效惯量 $\widehat{M}=M+hD$，其中 $D$ 包含 $-\partial \tau_{\text{fluid}}/\partial v$。更新式与符号约定见 [theory-2 **§5.4**](mujoco-theory-2-约束和求解.md)。

在体或 geom 的局部系，把线速度、角速度写成六维空间速度 $\hat{\mathbf{v}}_6=[\boldsymbol{\omega};\mathbf{v}]$，流体对该点的广义力亦为六维 $\hat{\mathbf{f}}_6=[\mathbf{g};\mathbf{f}]$。小扰动 $\delta\hat{\mathbf{v}}_6$ 下 $\delta\hat{\mathbf{f}}_6\approx B\,\delta\hat{\mathbf{v}}_6$，$B=\partial \hat{\mathbf{f}}_6/\partial \hat{\mathbf{v}}_6$（$6\times 6$）。再经该作用点的运动雅可比 $J$（§5 递推运动学得到的 $\partial \hat{\mathbf{v}}_6/\partial \dot{q}$）映射到关节空间：

$$\frac{\partial \tau_{\text{fluid}}}{\partial v}\approx J^{T} B J.$$

为与质量矩阵 $M$ 同稀疏结构，实现中只保留沿运动树链的列，与关节惯量分解相容。各 geom 椭球的贡献按体累加。

按 §8.2–§8.6 各项，对 $\mathbf{v}$、$\boldsymbol{\omega}$ 的偏导结构如下（在局部笛卡尔块内写；$B$ 可兼有耦合力矩块与力块）。

线性黏性（Stokes）$\mathbf{f}_V=-6\pi r_D\beta\mathbf{v}$、$\mathbf{g}_V=-8\pi r_D^3\beta\boldsymbol{\omega}$ 给出常数负对角：$\partial \mathbf{f}_V/\partial \mathbf{v}=-6\pi r_D\beta\, I$，$\partial \mathbf{g}_V/\partial \boldsymbol{\omega}=-8\pi r_D^3\beta\, I$，纯阻尼，有利于 $\widehat{M}$ 正定。

二次阻力 $\mathbf{f}_D\propto-\rho A\|\mathbf{v}\|\mathbf{v}$ 对第 $i$ 分量有 $\partial f_{D,i}/\partial v_j \propto -\rho A(\|\mathbf{v}\|\delta_{ij}+v_i v_j/\|\mathbf{v}\|)$（$A$ 含 §8.5 的钝体/细长组合）。角向 $\mathbf{g}_D$ 对 $\boldsymbol{\omega}$ 同样有 $\|\boldsymbol{\omega}\|$ 与外积项。惯性盒模型 $f_{D,i}=-2\rho r_j r_k|v_i|v_i$ 按轴解耦：$\partial f_{D,i}/\partial v_i=-2\rho r_j r_k(|v_i|+v_i\,\mathrm{sign}(v_i))$（其它偏导为零）。

Magnus 力 $\mathbf{f}_M=C_M\rho V\,\boldsymbol{\omega}\times\mathbf{v}$ 对 $\mathbf{v}$、$\boldsymbol{\omega}$ 皆为线性叉乘算子（反对称块）；加质量里不含 $\dot{\mathbf{v}}$ 的耦合项 $(\mathbf{m}_A\circ\mathbf{v})\times\boldsymbol{\omega}$ 等同理对 $\mathbf{v},\boldsymbol{\omega}$ 线性。含 $\dot{\mathbf{v}}$ 的 $-\mathbf{m}_A\circ\dot{\mathbf{v}}$ 属于加速度响应；标准被动阶段算力时不带 $\dot{\mathbf{v}}$，其导数在积分里按当前 $a$ 的处理方式并入（与加速度级项一致）。

Kutta 升力 $\mathbf{f}_K(\mathbf{v})$ 非线性，还依赖 $A^{\mathrm{proj}}_{\mathbf{v}}$、$\hat{\mathbf{n}}_{s,\mathbf{v}}$ 对 $\mathbf{v}$ 的变分；MuJoCo 有完整解析 Jacobian，形式不再展开。

完整 $B$ 往往不对称。`implicitfast` 对进入 $D$ 的块做对称化 $(B+B^{T})/2$ 以便 Cholesky；二次阻力的主要对称部分对应耗散型 $v|v|$ 阻尼（与关节阻尼多项式的反对称偶次项同一思路）。`discrete` 积分里为保扩展度量正定，**只**把流体**阻力**（线性+二次黏性阻力）的耗散导数并入 $D$；Magnus、Kutta、加质量的速度导数**不**进入该度量，力本身仍按当前 $v$ 计算，详见 [theory-2 §5.4.4](mujoco-theory-2-约束和求解.md)。

### 8.8. 与铰接体方程的衔接

在局部系算出的 $(\mathbf{f},\mathbf{g})$ 经空间力并到质心（§3.2）后成为 $\tau_{\text{passive}}$ 的一部分，不改变 §6 的 $M$ 与 RNE 的 $c$，但会进入 $\dot{v}$ 的驱动项。多 geom 椭球在同一刚体上时在关节空间线性叠加。时间步进时 $\partial\tau_{\text{fluid}}/\partial v$ 如何进入 $\widehat{M}$ 见 **§8.7** 与 theory-2。**文献：** 椭球升力与投影可参 Andersen 等；加质量见 Lamb, *Hydrodynamics*。

