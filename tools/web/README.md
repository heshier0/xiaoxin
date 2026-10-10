# Web 地图编辑器

这是 `map_editor` 的无依赖浏览器版。把整个 `web/` 目录复制到部署客户端，用任意静态 Web 服务器打开 `index.html`；不需要 Python、ROS2、Node 或 npm。

点击“**一次选择地图目录**”，选择包含地图的目录即可；网页会自动匹配 YAML 中指定的 PGM，并自动读取同名 JSON 工位文件。工位文件兼容原来的 `{ "timestamp": ..., "points": [...] }` JSON 格式；保存时浏览器会下载同格式文件。PGM 修改后分别下载 PGM 和 YAML。

点击“**同步机器人地图到本机**”可不经 SCP 下载机器人地图目录中的 YAML、PGM、PBstream、JSON。Chrome / Edge 会要求选择一次本机目标目录后自动写入并加载；其他浏览器会下载这些文件。机器人端只开放上述四种地图后缀，不能经此接口访问其他文件。

输入机器人 IP 后点击“连接实时地图”，会通过 rosbridge 订阅 `/map`；同时每 200 ms 从 HTTP `/current_scan` 获取激光数据，在地图上显示实时红点。状态栏会显示有效红点数量，以及每秒刷新一次的 `Depth: Ready / False Obstacle / Stale / Not Ready` 深度相机状态；悬停 Depth 状态可查看 pipeline 与输入输出频率等详情。机器人控制仍调用既有 HTTP API（默认 `2333`）；服务端已经启用了 CORS，所以网页可以部署在任意静态站点，或从本地浏览器打开。

键盘 `W/S/A/D` 或方向键会向 rosbridge 发布 `/cmd_vel`，松键和窗口失焦会立即发送零速度。

网页会将本地加载或编辑后的地图和工位保存到浏览器本机的 IndexedDB。按 F5 后会自动恢复，并在同一浏览会话内自动重连机器人；实时地图与状态仍按接口的最新数据刷新。

开发自检：浏览器打开 `index.html?self-test`，状态栏会显示 `PGM 自检通过`。
