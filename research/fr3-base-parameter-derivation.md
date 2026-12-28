# FR3 标准参数回归与最小基参数映射

## 目标与适用范围

该记录给出当前七自由度 FR3 MuJoCo 模型的 91 维标准逆动力学参数向量、数值列空间秩，以及 62 个固定独立回归列对应的线性基参数。它参考 Indy7 附录 A1 的表达方式，但所有系数都由本地 FR3 模型的几何和回归器计算，未沿用 Indy7 系数。

这里的“最小”指当前标准回归矩阵列空间的数值维数为 62。具体基底不唯一。下面列出的 62 个 β 由确定性列主元秩揭示算法选出，因此它们是当前模型下固定的一组基坐标。列相关性经独立状态验证，尚未化为关于 FR3 关节几何的符号化有理数证明。小数系数应按数值推导结果理解。

## 逆动力学线性参数化

RNEA 对给定关节状态 $(q,\dot q,\ddot q)$ 计算逆动力学力矩。刚体惯性参数对刚体力和力矩是线性的，关节转子惯量与线性摩擦项也可并入参数向量，因此

\[
\tau = W(q,\dot q,\ddot q)\,p, \qquad W\in\mathbb{R}^{7\times91}.
\]

每根活动连杆的十项标准惯性参数顺序为

\[
p_i=[m_i,h_{xi},h_{yi},h_{zi},I_{xx,i},I_{yy,i},I_{zz,i},I_{xy,i},I_{xz,i},I_{yz,i}]^\mathsf T,
\]

其中 $h_i=m_ic_i$ 是关于 MuJoCo 连杆局部坐标原点表达的一阶质量矩，$I_i$ 是同一局部原点的惯量张量分量。随后每个关节按 $[I_{a,i},F_{v,i},F_{c,i}]$ 排列，分别对应 MuJoCo armature、速度线性项和 frictionloss 符号项。标准列数为 $7(10+3)=91$。本模型约定不含 Indy7 表中的常值摩擦偏置 $F_o$。

将 1500 个确定性随机状态的七行回归数据叠加，按列范数归一化后使用带列主元的改进 Gram–Schmidt，阈值为 $10^{-9}$，得到秩 62 和固定列索引。记这些独立列组成 $W_B\in\mathbb{R}^{7N\times62}$。对全部标准列求其在该基底中的最小二乘坐标，得到 $C\in\mathbb{R}^{62\times91}$，满足

\[
W = W_B C, \qquad \beta=Cp, \qquad \tau=W_B\beta.
\]

因此，每个基参数的定义是 $\beta_j=\sum_{k=1}^{91}C_{jk}p_k$。基参数是可辨识组合，不应称为单个连杆惯性参数。

## FR3 基参数表达式

列编号为 1-based 标准回归列编号。系数为 1 的项省略系数。

\begin{aligned}
\beta_{1} &= 2.60416667\,h_{y4} + m_5 + 2.60416667\,h_{z5} + m_6 + m_7 \quad (\text{pivot column } 41) \\
\beta_{2} &= I_{a5} \quad (\text{pivot column } 83) \\
\beta_{3} &= I_{a6} \quad (\text{pivot column } 86) \\
\beta_{4} &= F_{c7} \quad (\text{pivot column } 91) \\
\beta_{5} &= I_{yz,2} \quad (\text{pivot column } 20) \\
\beta_{6} &= F_{v4} \quad (\text{pivot column } 81) \\
\beta_{7} &= F_{v3} \quad (\text{pivot column } 78) \\
\beta_{8} &= F_{v6} \quad (\text{pivot column } 87) \\
\beta_{9} &= F_{c2} \quad (\text{pivot column } 76) \\
\beta_{10} &= I_{yz,5} \quad (\text{pivot column } 50) \\
\beta_{11} &= F_{v5} \quad (\text{pivot column } 84) \\
\beta_{12} &= I_{a7} \quad (\text{pivot column } 89) \\
\beta_{13} &= I_{xy,6} + 0.0880000000\,h_{z7} \quad (\text{pivot column } 58) \\
\beta_{14} &= I_{zz,1} + I_{yy,2} + I_{a1} \quad (\text{pivot column } 16) \\
\beta_{15} &= − h_{y3} + h_{z4} \quad (\text{pivot column } 34) \\
\beta_{16} &= I_{xz,5} \quad (\text{pivot column } 49) \\
\beta_{17} &= I_{xy,2} \quad (\text{pivot column } 18) \\
\beta_{18} &= I_{xz,2} \quad (\text{pivot column } 19) \\
\beta_{19} &= I_{xy,5} \quad (\text{pivot column } 48) \\
\beta_{20} &= I_{a3} \quad (\text{pivot column } 77) \\
\beta_{21} &= h_{y7} \quad (\text{pivot column } 63) \\
\beta_{22} &= I_{a4} \quad (\text{pivot column } 80) \\
\beta_{23} &= F_{c1} \quad (\text{pivot column } 73) \\
\beta_{24} &= h_{x7} \quad (\text{pivot column } 62) \\
\beta_{25} &= I_{xy,7} \quad (\text{pivot column } 68) \\
\beta_{26} &= I_{zz,2} + 0.0998560000\,m_3 + 0.632000000\,h_{z3} + I_{xx,3} − I_{zz,3} + 0.0930497500\,m_4 − 0.242317057\,h_{y4} − 0.242317057\,h_{z5} + I_{a2} \quad (\text{pivot column } 25) \\
\beta_{27} &= I_{yz,7} \quad (\text{pivot column } 70) \\
\beta_{28} &= 0.0825000000\,h_{y3} + I_{xy,3} \quad (\text{pivot column } 28) \\
\beta_{29} &= I_{xz,7} \quad (\text{pivot column } 69) \\
\beta_{30} &= h_{x2} \quad (\text{pivot column } 12) \\
\beta_{31} &= I_{zz,2} + 0.0998560000\,m_3 + 0.632000000\,h_{z3} + I_{yy,3} + 0.106662250\,m_4 − 0.277766276\,h_{y4} − 0.277766276\,h_{z5} + I_{a2} \quad (\text{pivot column } 26) \\
\beta_{32} &= I_{xz,4} \quad (\text{pivot column } 39) \\
\beta_{33} &= I_{xz,3} \quad (\text{pivot column } 29) \\
\beta_{34} &= I_{zz,6} + 0.00774400000\,m_7 + I_{yy,7} \quad (\text{pivot column } 66) \\
\beta_{35} &= h_{x5} \quad (\text{pivot column } 42) \\
\beta_{36} &= − 0.0825000000\,h_{y4} + I_{xy,4} \quad (\text{pivot column } 38) \\
\beta_{37} &= I_{zz,5} + I_{yy,6} + 0.00774400000\,m_7 \quad (\text{pivot column } 56) \\
\beta_{38} &= h_{y5} − h_{z6} \quad (\text{pivot column } 43) \\
\beta_{39} &= − 0.401724609\,h_{y4} + I_{zz,4} + 0.366275391\,h_{z5} + I_{yy,5} \quad (\text{pivot column } 46) \\
\beta_{40} &= I_{xz,6} \quad (\text{pivot column } 59) \\
\beta_{41} &= h_{y6} − h_{z7} \quad (\text{pivot column } 53) \\
\beta_{42} &= I_{yz,6} \quad (\text{pivot column } 60) \\
\beta_{43} &= I_{yz,4} \quad (\text{pivot column } 40) \\
\beta_{44} &= h_{x6} + 0.0880000000\,m_7 \quad (\text{pivot column } 52) \\
\beta_{45} &= I_{zz,1} + I_{xx,2} − I_{zz,2} + I_{a1} − I_{a2} \quad (\text{pivot column } 15) \\
\beta_{46} &= h_{x4} + 0.214843750\,h_{y4} + 0.214843750\,h_{z5} \quad (\text{pivot column } 32) \\
\beta_{47} &= I_{zz,6} + 0.00774400000\,m_7 + I_{xx,7} \quad (\text{pivot column } 65) \\
\beta_{48} &= I_{yz,3} \quad (\text{pivot column } 30) \\
\beta_{49} &= I_{zz,3} + 0.00680625000\,m_4 − 0.0354492188\,h_{y4} + I_{yy,4} − 0.0354492188\,h_{z5} \quad (\text{pivot column } 36) \\
\beta_{50} &= h_{x3} + 0.0825000000\,m_4 − 0.214843750\,h_{y4} − 0.214843750\,h_{z5} \quad (\text{pivot column } 22) \\
\beta_{51} &= h_{y2} − 0.316000000\,m_3 − h_{z3} − 0.316000000\,m_4 + 0.822916667\,h_{y4} + 0.822916667\,h_{z5} \quad (\text{pivot column } 13) \\
\beta_{52} &= I_{zz,7} \quad (\text{pivot column } 67) \\
\beta_{53} &= − 0.401724609\,h_{y4} + I_{zz,4} + 0.366275391\,h_{z5} + I_{xx,5} − I_{zz,5} \quad (\text{pivot column } 45) \\
\beta_{54} &= I_{zz,5} + I_{xx,6} − I_{zz,6} − 0.00774400000\,m_7 \quad (\text{pivot column } 55) \\
\beta_{55} &= I_{zz,3} + 0.00680625000\,m_4 + I_{xx,4} − I_{zz,4} \quad (\text{pivot column } 35) \\
\beta_{56} &= F_{v7} \quad (\text{pivot column } 90) \\
\beta_{57} &= F_{c5} \quad (\text{pivot column } 85) \\
\beta_{58} &= F_{c6} \quad (\text{pivot column } 88) \\
\beta_{59} &= F_{v1} \quad (\text{pivot column } 72) \\
\beta_{60} &= F_{c3} \quad (\text{pivot column } 79) \\
\beta_{61} &= F_{c4} \quad (\text{pivot column } 82) \\
\beta_{62} &= F_{v2} \quad (\text{pivot column } 75)
\end{aligned}

## 数值推导与验证

- 模型：`browser-check/public/fr3-browser.xml`，FR3 七轴、无夹爪。
- XML SHA-256：8a2d8fdc9dd73b1226ca34de5517e7c7eb08b850b68c3d36d9e93b1b183b9b86。
- 标准参数数：91。
- 基参数数：62。
- 基底列索引（0-based）：[40,82,85,90,19,80,77,86,75,49,83,88,57,15,33,48,17,18,47,76,62,79,72,61,67,24,69,27,68,11,25,38,28,65,41,37,55,42,45,58,52,59,39,51,14,31,64,29,35,21,12,66,44,54,34,89,84,87,71,78,81,74]。
- 秩相对阈值：1e-9。
- 独立验证集：300 组新随机状态，未用于映射拟合。
- 最大绝对回归矩阵重构误差：2.7995e-12。
- 最大尺度归一化误差：1.3323e-12。

自动测试 `browser-check/test/fr3-parameter-set.test.js` 会在独立状态上检查 $W=W_BC$。离线拟合显式使用此固定 62 列，而不是每条轨迹重新选择列。若给定轨迹本身激励不足，固定基底在该轨迹上可能秩亏，此时应报告不可辨识，不应换一套 β 定义。

## 物理解释与对照边界

MuJoCo XML 的质量、质心和惯量来自官方 FR3 惯性参数的坐标变换，来源核对见 `research/fr3-parameter-source-audit.md`。网页的“MuJoCo 模型基准”通过同一个 $C$ 映射标准参数得到，因此它与最小二乘估计使用相同坐标。它不是官方发布的基参数表，也不是实机摩擦辨识结果。

要与官方逐连杆质量、质心、惯量直接比较，需要额外做带物理一致性约束的标准参数估计，例如正质量、惯量矩阵半正定和伪惯性矩阵约束。仅凭 62 个可辨识组合不能唯一恢复 70 个刚体惯性参数。此处不把 62 个 β 反算成唯一的 70 项惯性参数。

线性摩擦项采用 $F_v\dot q+F_c\operatorname{sgn}(\dot q)$。MuJoCo XML 的关节参数来自该模型配置，与 Franka `dynamics.yaml` 的电机侧参数定义不同，不能未经换算逐项等同。
