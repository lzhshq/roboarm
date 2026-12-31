# RoboArm 当前状态

状态快照：2026-12-31。对应已经部署和复验的应用提交 `23598cb70d3f6888c83145d6db7d54ed4a09ab13`。开发与换机从公开仓库的正式 `main` 开始；本页的提交号用于定位这批验收证据。

- [统一平台首页](https://lzhshq.github.io/roboarm/)默认进入关节操控。旧的 `fr3-model.html` 与实验 hash 仍可直接打开。
- [旧版学习站](https://lzhshq.github.io/roboarm/legacy/)用上一版代码独立构建；旧首页的 `#roadmap` 等课程锚点继续工作。回退标签为 `pages-before-unified-2026-12-31`。
- **运动学扩展和零空间暂缓。** 已有的关节操控可照常使用。本轮只做换机交接；其余建议按后续用户任务推进，见 [路线图](ROADMAP.md)。

## 已交付

| 阶段 | 在哪体验 | 已实现的行为 |
| --- | --- | --- |
| P0 关节操控 | [关节操控](https://lzhshq.github.io/roboarm/#joint-control) | 独立 2 ms 位置伺服；点选连杆、目标环和滑块、运行、单步、复位 |
| 柔顺 P0/P1 | [重力补偿](https://lzhshq.github.io/roboarm/#gravity) / [关节阻抗](https://lzhshq.github.io/roboarm/#joint-impedance) | 1 ms 力矩仿真；鼠标与定量施力、松手撤力；七轴阻抗、阶跃、扰动和 J2 刚度 A/B |
| 统一参数辨识 | [傅里叶激励](https://lzhshq.github.io/roboarm/#id-fourier) / [摩擦辨识](https://lzhshq.github.io/roboarm/#id-friction) | 当前标签内跨实验续跑；20 s 傅里叶采集、七轴扫速。联合线性、两步法和三条留出轨迹验证需本地 Python；实测验证页是只读历史报告 |
| P2.1–P2.3 | [笛卡尔阻抗](https://lzhshq.github.io/roboarm/#cartesian-impedance) | 末端推力与目标阶跃、方向柔顺和等能椭球、姿态柔顺和纯力偶 |
| P3.1–P3.3 | [外力输入](https://lzhshq.github.io/roboarm/#admittance) / [质量与阻尼 A/B](https://lzhshq.github.io/roboarm/#admittance-compare) / [接触与跟踪](https://lzhshq.github.io/roboarm/#admittance-contact) | 单轴导纳跟踪、同力 A/B、单侧虚拟弹性面；曲线区分历史游标与当前状态 |
| P4 | [阻抗与导纳对照](https://lzhshq.github.io/roboarm/#admittance-controllers) | 相同外推和内环设置下运行固定目标阻抗与导纳外环；自由空间及同一虚拟面分别比较 |

平台共用六主题选择器、单一 WebGL 画布和流程/曲线浮窗。切出实验会暂停并清除交互外力，回到同一标签需手动继续；刷新会重建状态。窄屏在两个底窗间切换。操作步骤见 [使用入口](使用入口.md)，未开放项在选择器内标为「规划中」。

## 可复验基线

| 检查 | 已确认结果 |
| --- | --- |
| 公开部署 | [Actions 构建与部署成功](https://github.com/lzhshq/roboarm/actions/runs/52924567730)。根入口、实验 hash 刷新、旧站、六条旧 HTML 直链和模型/WASM 已实测 |
| 干净克隆 | Linux x86_64、Node 24.21.0：`npm ci`、21 项 Node 测试和 Pages 构建通过 |
| 静态浏览器 | 2 ms 单步；20,000 步傅里叶采集跨模块续跑；七轴扫速；P4 弹性面 A/B 7,000 步；旧模型七轴；77 个相关资产，应用请求失败和页面异常均为 0 |
| 本地完整辨识 | Linux x86_64、CPython 3.10.12：20,000 步采集、111,762 条有效滑动关节方程；联合线性重试后与两步法均为 `optimal`；96 行留出评分 |
| 虚拟弹性面 | P3.3 首次接触取步前状态：`k=762`、反力约 −0.827148 N、合力约 +9.172852 N。撤推发生在 `k=1500`，此时仍可能压入；不能把撤推记作分离 |

## 已知边界与待查项

- Pages 不提供 Python。静态版能运行控制、采集、扫速并看历史报告；拟合、留出验证和新一轮评分在本地完成。拟合缓存不跨服务重启。界面只在已有功能中提供记录下载；不假定每个实验都有导出按钮。
- 低速静摩擦可使小阶跃停在目标外，也可使方向柔顺的横向实测位移接近零。图上应区分理论位移、参考轨迹、实际轨迹和控制器输出。P4 仅对照本实验条件，不做控制器排名。
- 某些独立 Chrome 扩展 MCP 测量出现约 1 s 的帧回调间隔；成因尚未确认。自动化软件 WebGL 测试能验证功能，不能代表实际屏幕/GPU 帧率。复测方法见 [换机交接](CODEX_HANDOFF.md#故障排查)。
- 完整 Python 锁与求解结果只在上述 Linux 环境验过。历史第三方数据不随公开仓库分发，日常仿真和本地拟合无需下载这些数据。可选的私有历史快照不是恢复正式版的前提。
