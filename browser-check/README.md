# FR3 浏览器仿真

环境、启动和部署见[仓库说明](../README.md)；入口和各预设用法见[实验操作](../使用入口.md)。

- `fr3-model.html`：统一页，与网站根入口运行相同代码。
- `fr3-joint-legacy.html`：保留 2 ms 关节教学页；`fr3-torque.html`：早期力矩入口。
- `fr3-identification.html`、`parameter-identification.html`、`identifiability.html`：历史辨识和理论直链。
- `webgl-check.html`：检测 WebGL 可用性。WebGL 被禁用或软件绘制过慢时可用于排查。
- `npm test` 运行数值验证；启动本地站点后用 `npm run test:browser` 回归。历史验收指标的便携夹具见 `e2e/fixtures/`，原始记录可用对应 `experiments/verify-*.mjs` 复算。

模型来源为 [MuJoCo Menagerie FR3](https://github.com/google-deepmind/mujoco_menagerie/tree/main/franka_fr3)，见 [MODEL-LICENSE.txt](MODEL-LICENSE.txt)；WASM 使用 [MuJoCo 官方绑定](https://github.com/google-deepmind/mujoco/tree/main/wasm)。
