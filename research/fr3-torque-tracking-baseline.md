# FR3 七轴直接力矩跟踪基线

## 目的

本实验先验证参数辨识所需的数据通路。它检查三件事：MuJoCo 的执行器输入能否直接表示关节力矩，闭环力矩控制能否跟踪给定的关节轨迹，以及实际执行器广义力能否和同一状态下的逆动力学结果对上。

这还不是 FR3 最小惯性参数辨识实验。当前步骤只验证状态、力矩和逆动力学的符号、索引、单位及仿真模型边界。

## 量和约定

- (q\in\mathbb R^7)、\(\dot q\in\mathbb R^7\)、\(\ddot q\in\mathbb R^7\) 分别是七个转动关节的位置、速度和加速度。
- \(\tau_{act}\in\mathbb R^7\) 是执行器映射到关节空间的广义力矩。在本模型中，七个关节各有一个 unit-gear motor，因此其分量单位为 N·m。
- `data.actuator_force` 是 actuator/transmission 空间的输出力，`data.qfrc_actuator` 是映射到关节空间的执行器广义力。因为每个电机 gear=1 且直接连一个转动关节，两组数在此模型中相同。
- `data.qfrc_inverse` 是 MuJoCo 逆动力学给出的净外部广义力。官方数据结构说明其应等于 `qfrc_applied + Jᵀ xfrc_applied + qfrc_actuator`。因此它是力矩平衡的校验量，不能在有额外外力或接触时不加区分地称为电机力矩。

MuJoCo 正向动力学可概括为

\[
M(q)\ddot q + c(q,\dot q) = \tau_{act} + \tau_{passive} + \tau_{applied} + \tau_{constraint}.
\]

符号表达用于说明各力来源。MuJoCo 具体把被动力、应用力和约束力分开存放。逆动力学以已知的 \((q,\dot q,\ddot q)\) 计算为满足该运动所需的净外部广义力。无外力、无接触时，可用实际执行器广义力与逆动力学量相互核验。

## 模型处理

原始 `/browser-check/public/fr3-browser.xml` 继续服务网页里的位置滑块。本实验读入同一 XML 后，在内存中把七个位置伺服转换为 `<motor>`。每个 motor 的 gear 设为 1，控制范围和电机力范围使用原模型的位置执行器 `forcerange`。

因此控制输入的语义从目标角度变成 N·m。FR3 关节 1–4 的力矩边界为 ±87 N·m，关节 5–7 为 ±12 N·m。关节阻尼、armature、frictionloss、惯性与碰撞模型保留原值。该模型是项目当前的 MuJoCo 模型，不代表已验证的 FR3 实机驱动器或摩擦特性。

## 轨迹与控制律

第 \(i\) 个关节参考轨迹取

\[
q_{d,i}(t)=q_{home,i}+A_i(1-\cos(\omega_i t)),\quad
\dot q_{d,i}(t)=A_i\omega_i\sin(\omega_i t),\quad
\ddot q_{d,i}(t)=A_i\omega_i^2\cos(\omega_i t),
\]

其中 \(\omega_i=2\pi f_i\)。每个关节的幅值和频率在脚本配置中固定。相位从 home 开始，避免初始位置和速度跳变。当前这组轨迹用于低风险的力矩跟踪验证，尚未按参数可辨识性目标优化。

控制器采用逆动力学前馈与 PD 误差反馈：

\[
\tau_{cmd}=\tau_{ID}(q,\dot q,\ddot q_d)
+K_p(q_d-q)+K_d(\dot q_d-\dot q).
\]

每个仿真步先用 MuJoCo 逆动力学在当前实际 \(q,\dot q\) 和参考 \(\ddot q_d\) 上计算前馈力矩，再加上反馈项，并按关节力矩界限饱和。这样前馈量随当前实际构型更新，反馈项补偿离散步进和跟踪误差。

## 采样与一致性检查

在每个时间步中，脚本先计算受限后的 `ctrl`，再调用 `mj_forward` 更新该状态的执行器和加速度量。此后读取实际 `qfrc_actuator`，并把 `qacc` 设为刚计算得到的实际加速度，调用 `mj_inverse`。这保证对照使用同一个状态点，避免把积分前的力矩和积分后的关节状态错位比较。

检查指标包括：

1. home 静态重力保持力矩和加速度。
2. 每关节位置跟踪 RMS 与最大绝对误差。
3. 饱和步数、接触步数和每关节峰值执行器力矩。
4. `actuator_force` 到 `qfrc_actuator` 的映射误差。
5. 同状态下 `qfrc_inverse` 与实际 `qfrc_actuator` 的 RMS 和最大绝对差。

## 当前仿真结果

在项目 MuJoCo WASM 模型、2 ms 步长、6 s 仿真时长下，当前基线通过以下判据：

- 七关节、七自由度、七个执行器，关节索引按 `fr3_joint1` 至 `fr3_joint7` 映射。
- home 重力保持力矩约为 \([0,-26.000,0,19.033,0.831,1.663,0]\) N·m，均在执行器力矩范围内；代入该力矩后的最大关节加速度为 0 rad/s²。
- 轨迹跟踪无力矩饱和、无碰撞；每关节 RMS 位置误差小于 0.03°。
- 对同一个正向动力学状态，`qfrc_inverse` 与 `qfrc_actuator` 的差在双精度舍入误差范围内，峰值低于 \(10^{-11}\) N·m；unit-gear `actuator_force` 与 `qfrc_actuator` 也一致。

运行完整数值摘要：

```bash
npm run experiment:fr3-torque
```

运行回归测试：

```bash
npm test
```

## 结论和边界

这组验证说明可以从 MuJoCo 直接读取七轴执行器关节力矩，并可用逆动力学独立检查它。当前采到的是仿真器中的执行器广义力，不是 FR3 实机力矩传感器、电机电流或 libfranka 状态量。

闭环实验使用与仿真植物相同的模型生成逆动力学前馈，所以跟踪误差较小并不说明参数能由数据辨识。下一步要使用这条已验证的数据通路设计更有信息量的轨迹，检查回归矩阵秩，并区分可辨识基参数、阻尼/摩擦和测量噪声。随后再比较模型内生成力矩、逆动力学力矩和含已知失配的辨识数据。

## 参考

- MuJoCo `mjData` 字段定义，包含 `actuator_force`、`qfrc_actuator` 和 `qfrc_inverse`：<https://mujoco.readthedocs.io/en/stable/APIreference/APItypes.html>
- MuJoCo 计算与正逆动力学说明：<https://mujoco.readthedocs.io/en/stable/computation.html>
- MuJoCo motor actuator 模型与 actuator force/control limits：<https://mujoco.readthedocs.io/en/stable/modeling.html>
