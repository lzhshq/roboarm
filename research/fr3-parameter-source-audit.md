# FR3 动力学参数来源核对

## 核对结论

本地 `browser-check/public/fr3-browser.xml` 的七个活动连杆质量、质心和惯量，与 Franka 官方 `fr3/inertials.yaml` 一致到 MuJoCo XML 的显示精度。MuJoCo XML 将官方在连杆坐标系中给出的完整惯量张量，转换成质心惯量主轴坐标系中的对角惯量和旋转四元数。因此，单独看 XML 的 `diaginertia` 数值时，不能把它逐项当成官方坐标系里的 `Ixx`、`Iyy`、`Izz`。

官方参数量级如下。数值来自官方惯性张量的特征值，按从小到大排列，单位为 kg·m²。

| 连杆 | 质量 kg | 主惯量特征值 kg·m² |
|---|---:|---|
| link1 | 2.9275 | 0.006106、0.022725、0.023929 |
| link2 | 2.9355 | 0.024637、0.041192、0.062957 |
| link3 | 2.2449 | 0.017159、0.018987、0.026741 |
| link4 | 2.6156 | 0.016005、0.037272、0.051390 |
| link5 | 2.3271 | 0.013063、0.044914、0.057933 |
| link6 | 1.8170 | 0.001935、0.016112、0.017504 |
| link7 | 0.6271 | 0.000000564、0.000223642、0.000223836 |

所以末端 link7 出现约 `1e-4 kg·m²` 的惯量并不反常。它质量较小，沿最细轴的惯量还会更小。

## 当前辨识表为什么不能直接和官方参数对比

标准回归矩阵有 91 列，但当前轨迹只达到 62 阶。代码通过列主元选择一组独立回归列，再拟合这 62 个列基底系数。拟合目标是力矩，模型可达到很小残差；然而这些系数是多个标准动力学参数在该基底下的组合，不等于表中来源列对应的某个单连杆质量、质心一阶矩或惯量分量。

例如，显示为 `fr3_link4 · Ixx` 的条目，现阶段只表示它选用了原始回归矩阵中来自该列的向量作为基底方向。估计出来的系数并不保证等于 link4 的真实 `Ixx`，甚至可能出现负值或超出物理范围。低训练/验证残差只能说明所选基底能解释这段力矩数据，不能证明恢复了真实物理参数。

网页现已把表格改为基底系数 `β`，并明确标出“回归列来源”，避免把它冒充为官方单连杆参数。要展示与官方参数逐项可比的辨识值，需要另外做带物理一致性约束的标准参数估计，或推导并公布每个最小参数对标准参数的线性组合。

## 摩擦与转子惯量的来源要分开

官方 `dynamics.yaml` 列出阻尼、摩擦、库仑/黏性摩擦系数、转子惯量和齿轮比。这些量的定义和所在侧与 MuJoCo 的 `damping`、`frictionloss`、`armature` 并非一一同名对应，尤其不能把电机侧惯量或摩擦系数不经齿轮比换算直接写成关节侧参数。

Franka 官方 `dynamics.yaml` 列出 `damping=0.003`、`friction=0.2`、`mu_coulomb=0`、`mu_viscous=16`、转子惯量和齿轮比。它们的定义和所在侧与 MuJoCo 的 `damping`、`frictionloss`、`armature` 并非一一同名对应，尤其不能把电机侧惯量或摩擦系数不经齿轮比换算直接写成关节侧参数。

本地 XML 使用的 `damping=0.21`、`armature=0.195`、`frictionloss=1.137` 默认组合与 MuJoCo Menagerie 的公开 FR3 MuJoCo 模型一致，关节 5–7 也有对应覆盖值。因此它们属于该 MuJoCo 模型采用的关节侧动力学参数，不能说成 Franka `dynamics.yaml` 的原值。后续做摩擦辨识时要明确模型来源和参数侧定义。

## 验证边界

- 已验证官方每个连杆的质量、质心和主惯量与本地 MuJoCo XML 一致到约 `1e-5` 量级或更好。
- 已验证 RNEA 回归器在独立状态下重现当前 MuJoCo 模型的逆动力学力矩。
- 这两项验证证明 XML 惯性转换和回归计算相互一致，不证明官方参数等于实机精确参数，也不证明当前最小基底系数是可直接解释的物理参数。

## 来源

- [Franka 官方 FR3 惯性参数](https://raw.githubusercontent.com/frankarobotics/franka_description/main/robots/fr3/inertials.yaml)
- [Franka 官方 FR3 动力学配置](https://raw.githubusercontent.com/frankarobotics/franka_description/main/robots/fr3/dynamics.yaml)
- [MuJoCo Menagerie 的 Franka FR3 模型](https://github.com/google-deepmind/mujoco_menagerie/tree/main/franka_fr3)
- [MuJoCo Menagerie FR3 MuJoCo XML](https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/main/franka_fr3/fr3.xml)
