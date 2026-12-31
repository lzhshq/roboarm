# RoboArm 换机与 Codex 交接

正式基线是公开仓库最新 `main`。从干净克隆直接接手，不需要旧对话、旧电脑文件或私有资料。推荐先读 [AGENTS.md](AGENTS.md)、[PROJECT_STATUS.md](PROJECT_STATUS.md)、[ARCHITECTURE.md](ARCHITECTURE.md)、[ROADMAP.md](ROADMAP.md)，再按 [实验操作](使用入口.md) 亲手跑一遍目标路径。

如另有授权取得的私有历史快照，只在独立目录按其说明恢复，用于复查旧设计、实验记录或研究版本。快照不覆盖公开 `main`，也不是构建、运行或测试正式平台的依赖。

## 换机启动

在 Linux x86_64 验证过。准备 Git、Chrome/Chromium、与 [.nvmrc](.nvmrc) 一致的 Node 24.21.0。下面命令从任意工作目录开始；保留完整 Git 历史，Pages 构建需要旧版源提交。

```bash
git clone https://github.com/lzhshq/roboarm.git
cd roboarm
git status --short --branch
git rev-parse HEAD
node --version
npm ci
npm run dev
```

打开终端显示的 URL（通常是 http://localhost:5173/），应看到七轴 FR3 和顶部实验选择器。右侧「流程」、左下「曲线」可开关；窄屏一次显示一个底窗。关节操控初始暂停，点「单步」从 `0.000 s` 到 `0.002 s`，复位回 `0.000 s`。正式网页和本地实验均不要求注册课程账号；讲义放飞书，仿真平台负责实验、曲线和必要的操作说明。已有课程讲义或私有原件均不影响启动。

只做仿真、傅里叶采集和扫速，到此即可。如要从新数据拟合并验证，先结束上面的 Vite，安装 uv 并确认 `uv --version` 可运行，再用下列命令准备 [Python 3.10.12](.python-version) 环境：

```bash
uv venv --python 3.10.12
uv pip sync services/identification/requirements-linux-py310.lock.txt
npm run platform
```

在**另一个终端**从同源检查服务：`curl -fsS http://localhost:5173/health`。预期返回 `connected: true` 和 `fr3-stribeck-v1`。解释器可用 `ROBOARM_PYTHON` 指定；UI/计算服务端口可用 `ROBOARM_PORT` 和 `ROBOARM_ID_PORT` 改，默认分别为 5173、8766。执行 `npm run build` 后用 `npm run platform -- --preview` 验普通构建版，UI 默认 4173。完整启动器使用 Ctrl+C 结束两个进程。macOS、Windows 或不同架构可尝试按 [README](README.md#换机启动) 创建环境，不能预先承诺相同依赖和求解结果。

## 分层验收

在仓库根目录运行。服务保持在一个终端，测试在另一个终端运行。下列检查按改动范围选择；需要对浏览器性能取证时串行跑，避免测试互相影响。如果 Chrome 不在默认的 `/usr/bin/google-chrome`，给相应命令设置 `CHROME_PATH`。

1. **依赖与数值**：`npm test`，当前基线预期 21 项通过。核对步长、关节限位、保护、模型和 RNEA 回归。接触、姿态或对照涉及逐步记录时，按 [使用入口的顺序](使用入口.md#数值复算) 运行 `verify-*.mjs`；后续复算读取前序生成结果。Python 与 WASM 摩擦对照用已安装本地 Python 依赖的环境，在 Bash 执行 `PATH="$PWD/.venv/bin:$PATH" node scripts/verify-stribeck.mjs`，以便脚本调用同一环境的 `python3`。
2. **真实页面**：启动 `npm run dev` 或 `npm run platform` 后，执行下列定向回归。覆盖 J1 点选、目标环、松手或取消撤力、窄屏单底窗、图例归属及 P4 完成、中断和独立续跑。若 UI 用其他端口，设置 `P0_BASE_URL`（Playwright）或 `BASE_URL`（独立辨识脚本）。

   ```bash
   npx playwright test browser-check/e2e/unified-controls.spec.js browser-check/e2e/compliance-pair.spec.js
   ```

3. **完整辨识**：保持 `npm run platform` 运行，再单独执行 `node scripts/verify-unified.mjs`。预期 20,000 步、111,762 条有效滑动方程，两条路线最终 `optimal`，96 行验证结果。脚本还会模拟断连并恢复、检查换实验后的原数据和过期拟合状态。只验证静态版时不用该脚本。
4. **静态部署**：`npm run build:pages` 后，从下列方式选择其一。预期根入口、实验 hash 刷新、采集续跑、七轴扫速、P4、旧站和直链通过；静态版不应请求本地辨识 API。线上复验以 Actions 中实际部署的 SHA 为准。

本地模拟 Pages 项目子路径（另开测试终端运行静态校验，保持静态服务器运行）：

```bash
npm run build:pages
pages_root="$(mktemp -d)"
ln -s "$PWD/browser-check/dist" "$pages_root/roboarm"
python3 -m http.server 4188 --bind 127.0.0.1 --directory "$pages_root"
```

```bash
PAGES_URL=http://127.0.0.1:4188/roboarm/ node scripts/verify-pages.mjs
# 发布后，使用同一脚本验正式 Pages：
PAGES_URL=https://lzhshq.github.io/roboarm/ node scripts/verify-pages.mjs
```

验收输出通常写入 Git 忽略的 `evidence/`，可用对应脚本的 `EVIDENCE_DIR` 分开存放。报告写清 **SHA、入口和 hash、环境、用例、实测结果、证据位置与未测项**。预设逐步结果与真实用户交互分开记录；手动核验用独立浏览器标签，覆盖桌面及 390×844、360×800。若任务指定 Chrome 扩展 MCP，优先在独立标签实测并标明使用方式；插件不可用时说明阻碍，用独立有头 Chrome 或 Playwright 补证，明确各自覆盖范围。不要刷新、关闭或压测用户正在用的标签。

## 故障排查

| 现象 | 先检查 |
| --- | --- |
| Node 或构建报错 | `node --version` 与 `.nvmrc`；用 `npm ci` 装锁定依赖。Pages 找不到旧提交时检查 `git rev-parse --is-shallow-repository`，拿到完整历史再构建 |
| 静态页白屏、模型或 WASM 404 | 查看 Network，核对根路径、WASM、模型 XML、网格。用 HTTP 服务访问，且在 `/roboarm/` 子路径复验；旧站资源也应从自身子路径加载 |
| 拟合按钮不可用或返回错误 | 先区分静态版禁用、同源代理断开、采集不完整和拟合失效。启动完整服务后看 `/health`、终端错误与请求响应；`403` 查同源主机/端口和请求类型，`422` 查采集、扫速和缓存错误。重启服务后重新计算两条拟合；服务可连通不等于求解成功 |
| Playwright 等不到诊断对象 | 查页面是否加载完成、使用对应入口和 `?test`，排除编辑引起的热更新。统一版用 `__platform`；旧关节页用 `__P0`；旧力矩测试用旧入口。不要把诊断对象丢失当成点选未命中 |
| 按钮响应正常但运动卡顿、画面模糊或跳变 | 在独立标签原样复现并记录 URL、缩放、焦点、可见性、顶层/框内、CSS 和绘制缓冲尺寸、DPR、实际 WebGL 渲染器。串行比较同视口暂停与运行，记录 rAF、实际绘制、低频定时器、帧内耗时及仿真时间/墙钟；分别跑前台无持续观察和 MCP 观察条件。先排并发回归、热更新、软件渲染和积压，勿改 1 ms/2 ms 步长或降清晰度掩盖问题 |
| 曲线与三维读数不一致 | 区分当前状态、游标回看和参考值。接触反力按步前状态算；历史事件定位不移动当前 3D 实体。检查当前可见面板的单位与图例，切模块后复核 |
| 旧测试通过但统一页失败 | 两套入口和实现不同。旧关节与旧力矩回归分别以 `fr3-joint-legacy.html`、`fr3-torque.html` 为默认入口；用 `unified-controls.spec.js` 复证当前统一行为 |

## 给新会话的指令

若未分配开发任务，首轮可直接发送：

> 请先从干净克隆阅读 RoboArm 交接文档，核对 Git 基线、依赖、运行入口和已交付进度，报告通过、失败和未测项；未指定功能前不改源码、不推送。

**设计审批会话**（先审方案和候选，开发由搭建会话执行）：

```text
接手 RoboArm 设计与验收。先只读正式 main 的 AGENTS.md、PROJECT_STATUS.md、ROADMAP.md、ARCHITECTURE.md 和 CODEX_HANDOFF.md，再读取本轮用户任务。按入口、实验流程、模型与数据、桌面/窄屏、失败态列验收清单，明确范围、非目标和判据。保持参数辨识风格、无常驻左栏、单画布浮窗；课程讲义放飞书，仿真实验不依赖课程登录。运动学扩展和零空间目前暂缓，其余工作按用户下一项明确任务安排。审查搭建会话提交的具体 SHA、差异和实测证据；发布批准绑定候选，候选或远端基线变化时重新审查。此会话不直接改应用或推送 main。
```

**搭建执行会话**（实现、复验和已授权的发布）：

```text
接手 RoboArm 仿真平台搭建。先读项目交接五文档和本轮验收要求，确认远端 main 的 SHA、本地 git 状态与依赖；从干净基线独立实施，不覆盖已有未提交改动。保留统一入口、六主题、单画布、同页进度、2 ms 位置伺服和 1 ms 力矩模型/Stribeck。按本轮范围做必要改动：优先跑通主路径，用独立浏览器标签分层复验，按需跑本地服务和 Pages 子路径。提交候选 SHA、差异、复现命令、证据与未测项，取得本轮所需的发布批准后，由你普通快进发布，再核对部署 SHA、正式根入口、实验 hash 和旧站。运动学扩展和零空间未经用户解除暂缓时不启动；不要沿用旧会话的临时路径或把归档当成正式版依赖。
```
