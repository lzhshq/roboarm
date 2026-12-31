# RoboArm 架构

## 入口与会话

开发根路径和 `fr3-model.html` 共用 [平台页面](browser-check/fr3-model.html)。生产根入口由 [Vite 配置](vite.config.js) 生成；[统一入口脚本](browser-check/src/unified-main.js) 负责选择器、相机、浮窗、播放循环和切换。 [实验目录](browser-check/src/experiment-catalog.js) 定义六主题、入口和占位。没有实验 key 的项目仍是规划项。

| hash（在根路径或 `fr3-model.html` 后） | 会话与主要实现 |
| --- | --- |
| `#joint-control`（默认） | [platform-models.js](browser-check/src/platform-models.js) 的 PositionSession 使用 [p0-runtime.js](browser-check/src/p0-runtime.js) 的 2 ms 位置伺服；模型 [fr3-browser.xml](browser-check/public/fr3-browser.xml) |
| `#gravity`、`#joint-impedance` | 两个独立会话，共用 [stribeck-runtime.js](browser-check/src/stribeck-runtime.js)，支持重力补偿、定量/交互力、七轴阻抗及阶跃/扰动 |
| `#cartesian-impedance` | [cartesian-runtime.js](browser-check/src/cartesian-runtime.js) 和 [cartesian-controller.js](browser-check/src/cartesian-controller.js)；页面内切换推动末端、方向柔顺、姿态柔顺 |
| `#admittance`、`#admittance-compare` | [admittance-runtime.js](browser-check/src/admittance-runtime.js) 的单轴外力输入；[admittance-compare-runtime.js](browser-check/src/admittance-compare-runtime.js) 串行质量/阻尼 A/B |
| `#admittance-contact`、`#admittance-controllers` | [admittance-contact-runtime.js](browser-check/src/admittance-contact-runtime.js) 的虚拟面反力；[compliance-pair-runtime.js](browser-check/src/compliance-pair-runtime.js) 复用接触计算，比较同内环的固定目标与导纳目标 |
| `#id-fourier`、`#id-friction`、`#id-fit`、`#id-validation`、`#id-measured` | 共用一个 [辨识会话](browser-check/src/identification/session.js)；[辨识界面](browser-check/src/identification/ui.js) 切换视图，历史实测数据来自 [offline.json](browser-check/src/identification/offline.json) |

切换时暂停当前会话、清除手动施力，再切换数据与当前面板；同标签内保留实验进度和可用记录。刷新或重开标签会新建会话。暂停允许重绘相机，不能推进物理步。浏览器失焦或页面隐藏时停止播放；鼠标释放、取消或丢失捕获时清除手动施力。程序化预设由自己的步号决定输入，暂停并不是跳过预设剩余步。

## 控制与显示

1. 交互、数值输入或预设先更新**目标或外力**。关节操控写位置执行器目标；任务空间控制由目标位姿及实际法兰位姿、速度计算六维控制量，经法兰 Jacobian 转成关节力矩。外加力及纯力偶与控制器输出分开记录。
2. 柔顺控制使用 [fr3-torque.xml](browser-check/public/fr3-torque.xml)、[模型约定](browser-check/public/fr3-torque-verification.json) 和 [Stribeck 步进](simulator/stribeck-plant.js)。固定 1 ms，执行器命令延迟三步、受力按当步作用；重力补偿和力矩限幅沿用同一模型。不要用直接写关节状态实现跟踪。
3. 七轴 [摩擦配置](simulator/friction-config.json) 是柔顺控制与辨识参考机器人共用的 Stribeck 配置，特征速度 0.15 rad/s、指数 2。它们共用 [摩擦计算入口](simulator/friction.js)，不共用控制会话：柔顺控制经 `stribeck-plant.js` 步进，辨识通过 `capture.mjs`、`friction.mjs` 独立采集及扫速。按步前速度或给定扫速速度更新干摩擦上限，黏性阻尼只计一次。[Python 参考](simulator/reference_stribeck.py) 用相同规律复算。独立位置伺服及历史旧站不迁移到该模型。
4. 导纳外环读取有符号的外力或合力，积分出参考位移，由同一类笛卡尔内环跟踪。虚拟面只对实际法兰点计算单侧力；合力只向物理施加一次，场景网格不参与墙体碰撞。P4 两组共用外推步序，各自计算反力。撤推、反力归零、分离与历史游标是不同事件或状态。
5. MuJoCo WASM 按固定步长更新状态；Three.js 从仿真几何更新单画布；曲线从记录读值。屏幕帧率可低于物理采样率，图表显示与原始数值记录须区分。高 DPI 下按画布实际大小分配缓冲并有上限。性能诊断先量实际帧、物理和重绘开销，再决定修改。

## 辨识数据流

- **采集**：[capture.mjs](browser-check/src/identification/capture.mjs) 从模拟 FR3 收集 20,000 步、每步 35 个数。传输为小端 Float64，按七轴的 `q`、`dq`、`qdd`、电机力矩、滑动标记排列。滑动判据为 `|dq| ≥ 0.05 rad/s`。
- **拟合**：[friction.mjs](browser-check/src/identification/friction.mjs) 计算扫速候选；浏览器向同源 `/fit` 发送采集，按路线附参数。 [本地服务](services/identification/本地辨识服务.py) 使用已提交的 [几何模板](research/results/fr3-blind-two-step/geometry_template.xml)。联合线性估计惯性和库仑/黏性项，保留求解器重试及真实终态；两步法用扫速估计的 Stribeck 参数再拟合惯性。各自保留候选模型，参考真值不作为估计器输入。
- **留出验证**：`/validate` 根据两条成功拟合的缓存 ID，检查它们来自同一份采集，再用三条未训练轨迹比较同态预测和闭环表现。96 行评分来自原始分辨率；部分回看序列降采样只用于显示。新采集或服务重启可使现有拟合失效。 `/health` 只检查服务连通，不能证明求解成功。
- **运行方式**：[启动器](scripts/start-platform.mjs) 启动本机 Vite 和 Python，同源代理转发三个接口，Python 仅监听 loopback。普通 `npm run dev` 无 Python；`npm run platform` 提供拟合与验证。不要将研究脚本的外部数据路径加入日常启动依赖。

## 发布与历史

[Pages workflow](.github/workflows/pages.yml) 调用 [构建脚本](scripts/build-pages.mjs)，上传 `browser-check/dist/`。相对资源路径支持 `/roboarm/`；根 hash 由平台处理，指定旧课程锚点才跳转 `legacy/`。构建脚本从固定公开提交重建旧站，故构建须使用包含该历史的 Git 克隆。静态模式不调用 `/health`、`/fit` 或 `/validate`，只禁用需要服务的操作；静态服务器只需能返回原始 HTML 和资源。

[fr3-joint-legacy.html](browser-check/fr3-joint-legacy.html) 和 [fr3-torque.html](browser-check/fr3-torque.html) 分别保留旧版位置和静动摩擦柔顺页，旧辨识直链也保留。历史测试入口与统一入口的诊断对象不同；用统一脚本测试当前平台，用旧页测试旧行为。
