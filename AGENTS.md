# 项目运行环境

- xiaoxin 机器人的固定地址是 `192.168.42.1`，远程用户名是 `user`。
- 涉及部署、服务检查或实机验收时，默认通过 SSH 连接 `user@192.168.42.1`。

# 构建与部署

- 发布构建必须使用 `colcon build --merge-install`，禁止 `--symlink-install`。
- 运行中的 `install/` 不允许符号链接或 Python `.egg-link`；程序和配置必须实际安装于该目录，不能依赖 `src/` 或 `build/`。
