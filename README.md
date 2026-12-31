# RoboArm · FR3 统一仿真平台

[打开在线仿真](https://lzhshq.github.io/roboarm/) · [旧版学习站](https://lzhshq.github.io/roboarm/legacy/) · [实验操作](使用入口.md) · [学习路线](docs/学习路线.md)

接手或换机：[项目约定](AGENTS.md) · [当前状态](PROJECT_STATUS.md) · [路线图](ROADMAP.md) · [架构](ARCHITECTURE.md) · [Codex 交接与验收](CODEX_HANDOFF.md)

用一台七轴 Franka Research 3 学习机械臂控制。MuJoCo WASM 负责步进，Three.js 绘制模型。在线版用一个画布切换实验，切出时暂停并保留同一标签内的进度。刷新会重新加载当前实验。

| 内容 | 当前能力 |
| --- | --- |
| 运动学 | 2 ms 位置伺服关节操控；连杆点选、目标拖动、运行、单步和复位 |
| 动力学与阻抗 | 1 ms FR3 力矩模型、重力补偿、七轴关节阻抗、笛卡尔阻抗（位置、方向、姿态柔顺） |
| 导纳 | 外力输入、虚拟质量与阻尼、虚拟弹性面接触，以及固定目标阻抗和导纳外环的对照 |
| 参数辨识 | 浏览器可跑傅里叶采集、七轴 Stribeck 扫速、查看历史汇总；联合线性、两步法和三条留出轨迹验证需本地 Python 服务 |
| 规划 | 正运动学教学、Jacobian 与奇异性、IK、零空间及其余未开放项 |

力矩实验共用 Stribeck。接触实验用实际法兰位置和速度计算虚拟反力。所有控制结果来自仿真，不能直接用作实机控制参数或控制器优劣排名。

## 换机启动

以下命令按 Linux x86_64 验证。安装 Git、Node 24.21.0（见 `.nvmrc`）和 Chrome/Chromium 浏览器。Node 依赖由 `package-lock.json` 锁定。

```bash
git clone https://github.com/lzhshq/roboarm.git
cd roboarm
npm ci
npm run dev
```

打开终端显示的本地 URL（默认 `http://localhost:5173/`）。仅使用仿真、采集、扫速和旧课件不需要 Python。使用完整辨识时，停止单独的 Vite，再安装 CPython 3.10.12 和 uv：

```bash
uv venv --python 3.10.12
uv pip sync services/identification/requirements-linux-py310.lock.txt
npm run platform
```

启动器默认从 `.venv` 找 Python。可用 `ROBOARM_PYTHON` 指定解释器，用 `ROBOARM_PORT`（默认 5173）和 `ROBOARM_ID_PORT`（默认 8766）避开端口冲突。其他系统可在独立环境尝试安装 `services/identification/requirements.txt`；本轮未验证其 wheel 和求解结果。网页和计算服务只监听本机，Vite 同源代理转发请求；当前采集和拟合缓存保存在内存中。安装服务不需要任何实机数据下载、本机缓存或旧实验结果。

## 验证、部署与回退

- `npm test` 核对模型、辨识及控制数值。启动本地网页后，`npx playwright test` 跑浏览器回归；若 Chrome 不在默认的 `/usr/bin/google-chrome`，设置 `CHROME_PATH`。启动完整辨识服务后，`node scripts/verify-unified.mjs` 运行真实拟合和留出验证。
- `npm run build` 生成普通本地预览，可用 `npm run platform -- --preview` 连本地辨识服务。 `npm run build:pages` 生成根入口与历史站的静态产物，仅读取当前完整 Git 克隆和 npm 依赖。
- GitHub Actions 从 `main` 构建并只上传 `browser-check/dist/`。Pages 使用项目子路径 `/roboarm/`，刷新实验 hash 和旧 HTML 直链仍可访问。在线页面不会请求本地 Python。
- 历史站由源提交 `b9e33e812e51ae0121c8f9faae7c64cf4835c94a` 独立构建。需要把站点退回旧版时，在当前 `main` 上创建反向提交，再由 Actions 正常部署；保留发布历史。

## 源码与资料

- `browser-check/`：平台、旧教学页和浏览器测试；`simulator/`：模型步进与摩擦配置。
- `services/identification/`：本地拟合及留出验证；`experiments/`：独立复算和历史研究脚本。研究脚本若要求外部输入，应按来源授权自行取得；主平台与本地服务不依赖这些输入。
- FR3 几何来自 [MuJoCo Menagerie FR3](https://github.com/google-deepmind/mujoco_menagerie/tree/main/franka_fr3)，许可 [Apache 2.0](browser-check/MODEL-LICENSE.txt)；动力学整理参见[参数来源核对](research/fr3-parameter-source-audit.md)和 [FrankaTwin](https://tsrobcvai.github.io/frankatwin/sysid.html#which-trajectories-to-fit-on)。实测教学页只引用 [ScienceDB 10.57760/sciencedb.018e2](https://doi.org/10.57760/sciencedb.018e2) 的项目历史评估指标，不附原始数据。
