import fs from 'node:fs/promises';

const map = JSON.parse(await fs.readFile(new URL('./fr3-base-parameter-map.json', import.meta.url), 'utf8'));
const symbols = (label) => {
  const joint = Number(label.body.match(/\d+$/)?.[0] ?? 0);
  const symbol = ({
    m: `m_${joint}`, hx: `h_{x${joint}}`, hy: `h_{y${joint}}`, hz: `h_{z${joint}}`,
    Ixx: `I_{xx,${joint}}`, Iyy: `I_{yy,${joint}}`, Izz: `I_{zz,${joint}}`,
    Ixy: `I_{xy,${joint}}`, Ixz: `I_{xz,${joint}}`, Iyz: `I_{yz,${joint}}`,
    armature: `I_{a${joint}}`, viscous: `F_{v${joint}}`, coulomb: `F_{c${joint}}`,
  })[label.parameter];
  if (!symbol) throw new Error(`No mathematical symbol for ${label.body}.${label.parameter}`);
  return symbol;
};
const equations = map.baseParameters.map((base) => {
  const terms = base.terms.map(({ standardColumn, coefficient }) => (
    `${coefficient < 0 ? '−' : '+'} ${Math.abs(coefficient) === 1 ? '' : `${Math.abs(coefficient).toPrecision(9)}\\,`}${symbols(map.standardLabels[standardColumn])}`
  )).join(' ');
  return `\\beta_{${base.index}} &= ${terms.replace(/^\+\s*/, '')} \\quad (\\text{pivot column } ${base.pivotColumn + 1})`;
}).join(String.fromCharCode(32, 92, 92, 10));

const document = `# FR3 标准参数回归与最小基参数映射

## 目标与适用范围

该记录给出当前七自由度 FR3 MuJoCo 模型的 91 维标准逆动力学参数向量、数值列空间秩，以及 62 个固定独立回归列对应的线性基参数。它参考 Indy7 附录 A1 的表达方式，但所有系数都由本地 FR3 模型的几何和回归器计算，未沿用 Indy7 系数。

这里的“最小”指当前标准回归矩阵列空间的数值维数为 62。具体基底不唯一。下面列出的 62 个 β 由确定性列主元秩揭示算法选出，因此它们是当前模型下固定的一组基坐标。列相关性经独立状态验证，尚未化为关于 FR3 关节几何的符号化有理数证明。小数系数应按数值推导结果理解。

## 逆动力学线性参数化

RNEA 对给定关节状态 $(q,\\dot q,\\ddot q)$ 计算逆动力学力矩。刚体惯性参数对刚体力和力矩是线性的，关节转子惯量与线性摩擦项也可并入参数向量，因此

\\[
\\tau = W(q,\\dot q,\\ddot q)\\,p, \\qquad W\\in\\mathbb{R}^{7\\times91}.
\\]

每根活动连杆的十项标准惯性参数顺序为

\\[
p_i=[m_i,h_{xi},h_{yi},h_{zi},I_{xx,i},I_{yy,i},I_{zz,i},I_{xy,i},I_{xz,i},I_{yz,i}]^\\mathsf T,
\\]

其中 $h_i=m_ic_i$ 是关于 MuJoCo 连杆局部坐标原点表达的一阶质量矩，$I_i$ 是同一局部原点的惯量张量分量。随后每个关节按 $[I_{a,i},F_{v,i},F_{c,i}]$ 排列，分别对应 MuJoCo armature、速度线性项和 frictionloss 符号项。标准列数为 $7(10+3)=91$。本模型约定不含 Indy7 表中的常值摩擦偏置 $F_o$。

将 1500 个确定性随机状态的七行回归数据叠加，按列范数归一化后使用带列主元的改进 Gram–Schmidt，阈值为 $10^{-9}$，得到秩 62 和固定列索引。记这些独立列组成 $W_B\\in\\mathbb{R}^{7N\\times62}$。对全部标准列求其在该基底中的最小二乘坐标，得到 $C\\in\\mathbb{R}^{62\\times91}$，满足

\\[
W = W_B C, \\qquad \\beta=Cp, \\qquad \\tau=W_B\\beta.
\\]

因此，每个基参数的定义是 $\\beta_j=\\sum_{k=1}^{91}C_{jk}p_k$。基参数是可辨识组合，不应称为单个连杆惯性参数。

## FR3 基参数表达式

列编号为 1-based 标准回归列编号。系数为 1 的项省略系数。

\\begin{aligned}
${equations}
\\end{aligned}

## 数值推导与验证

- 模型：\`browser-check/public/fr3-browser.xml\`，FR3 七轴、无夹爪。
- XML SHA-256：${map.modelXmlSha256}。
- 标准参数数：${map.standardParameterCount}。
- 基参数数：${map.baseParameterCount}。
- 基底列索引（0-based）：${JSON.stringify(map.selectedColumns)}。
- 秩相对阈值：${map.rankTolerance}。
- 独立验证集：${map.validation.independentRandomStates} 组新随机状态，未用于映射拟合。
- 最大绝对回归矩阵重构误差：${map.validation.maximumAbsoluteRegressorFactorizationError.toExponential(4)}。
- 最大尺度归一化误差：${map.validation.maximumScaledRegressorFactorizationError.toExponential(4)}。

自动测试 \`browser-check/test/fr3-parameter-set.test.js\` 会在独立状态上检查 $W=W_BC$。离线拟合显式使用此固定 62 列，而不是每条轨迹重新选择列。若给定轨迹本身激励不足，固定基底在该轨迹上可能秩亏，此时应报告不可辨识，不应换一套 β 定义。

## 物理解释与对照边界

MuJoCo XML 的质量、质心和惯量来自官方 FR3 惯性参数的坐标变换，来源核对见 \`research/fr3-parameter-source-audit.md\`。网页的“MuJoCo 模型基准”通过同一个 $C$ 映射标准参数得到，因此它与最小二乘估计使用相同坐标。它不是官方发布的基参数表，也不是实机摩擦辨识结果。

要与官方逐连杆质量、质心、惯量直接比较，需要额外做带物理一致性约束的标准参数估计，例如正质量、惯量矩阵半正定和伪惯性矩阵约束。仅凭 62 个可辨识组合不能唯一恢复 70 个刚体惯性参数。此处不把 62 个 β 反算成唯一的 70 项惯性参数。

线性摩擦项采用 $F_v\\dot q+F_c\\operatorname{sgn}(\\dot q)$。MuJoCo XML 的关节参数来自该模型配置，与 Franka \`dynamics.yaml\` 的电机侧参数定义不同，不能未经换算逐项等同。
`;

await fs.writeFile(new URL('../research/fr3-base-parameter-derivation.md', import.meta.url), document);
