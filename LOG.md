# 项目变更记录

## 2026-10-22 — Episode 标签与统一索引（开发分支）

- 基线：`06e304c4`，分支 `feat/episode-tags-20261022`；未提交、未推送。
- 新增 `episode_tags.py`：默认快照、人工覆盖与 revision 检查、历史非人工字段补齐、相对路径索引和错误报告。`success` 默认 true，旧 `annotations.success` 布尔值保留。
- Recording Web 增加默认标签、单条编辑、typed 自定义值、来源与完成度、筛选；API 返回部分成功状态以提示索引修复。
- Session 创建时绑定默认快照，finalize/导出后的索引更新不阻塞录制；历史 Manifest 迁移仅显式执行。
- 在隔离 worktree 上验证：`python3 -m compileall -q src/recording`、`docker compose config --quiet`、`git diff --check` 均通过；`./rm65 status` 显示 camera stopped，未启动或控制机器人。
- ROS Humble 测试容器先从当前源码构建 `realman_recording_msgs`，再运行 `python3 -m pytest -q src/recording/realman_recording/test/`：193 passed、8 skipped，包含索引写入失败后的部分成功反馈和重建恢复。初次直接使用旧镜像时有 5 条测试因预装消息类型缺少 `ADOPT_ALL` 失败；重建消息包后全部通过。
- `npm run build:recording`、文档站 `npm run build` 通过；用部署机已有 Chrome 运行 `npx playwright test --config ../config/recording/playwright.config.mjs`：桌面与窄屏共 6 passed。录制 Web 旧测试中的页面控件和 API mock 已对齐当前实现。最初在线下载 Playwright Chromium 因 TLS 连接中断，改用部署机已有浏览器验证。
- `colcon build --packages-select realman_recording_msgs realman_recording` 通过；安装目录包含新的 `static/index.html` 与带哈希的 CSS/JS。构建产生现有 CMake policy、setuptools `tests_require` 警告，无构建失败。
- 改动已同步到 `administrator@192.168.31.224:/home/administrator/realman_pi_episode_tags` 独立分支工作副本，并将静态构建产物取回本地副本。此时尚未部署到生产；后续部署见下文。未提交、未推送。
- 随后对生产 `recordings/` 做只读容器挂载核对：343 条 finalized Manifest；342 条 `ADOPTED + SUCCEEDED`、1 条 `ADOPTED + FAILED`。使用当前索引器只读运行并禁用写函数，得到 343 条记录、0 个索引错误；342 个训练候选的 receipt index 为 0–341 且唯一，对应的 `meta/episodes` 与 `data` Parquet 文件均存在。此时尚未生成生产索引；后续部署状态见下文。

## 2026-10-22 — 原项目录制服务部署

- 用户授权更新原项目并重启 launch。部署前确认 `/home/administrator/realman_pi` 的 `src/recording` 干净；原有 `config/ros/recording.yaml` 修改予以保留，`website` 未改动。生产 `src/recording` 已备份至 `/home/administrator/realman_pi_recording_before_episode_tags_20261022.tar.gz`。
- 只将录制模块源码、测试、README 与静态构建产物同步到原项目 `src/recording`。未修改生产项目的其他源码或配置，未执行 `git add`、`git commit`、`git push`。
- 基于旧录制镜像构建 `rm65-recording:episode-tags-20261022`，完整测试为 `200 passed, 1 skipped`；只重建 `realman_recording` 容器。其他运行容器未重启，未触发机器人 Action。
- 为让后续常规 `./rm65 up` 继续使用新版，基于原共享镜像叠加同一份 `src/recording`，构建 `rm65-recording:episode-tags-shared-20261022` 并标记为 `rm65-humble-rviz:local`；该镜像完整测试同为 `200 passed, 1 skipped`。原镜像保留为 `rm65-humble-rviz:pre-episode-tags-20261022`，原录制镜像保留为 `rm65-recording:pre-episode-tags-20261022`。
- 随后直接使用原项目的常规 Compose 配置（不带临时 override）仅重建 `realman_recording`。容器实际镜像 ID 与新版 `rm65-humble-rviz:local` 一致；Web 控制与 bringup 容器 ID 未变。
- 访问 `http://192.168.31.224:8770/` 返回含标签默认值入口的新版页面，JS 资源 HTTP 200。`GET /api/recording/tag-defaults` 返回默认 `success=true`、其余标签为空；`GET /api/recording/episode-meta` 返回 343 条 episode、0 个索引错误，其中 342 条为前述训练候选。索引器在录制目录生成 `episode_meta.json` 与 `.episode_tags.lock`，未批量改写历史 Manifest。

## 2026-10-22 — 标签筛选默认值与间距修正

- 问题：侧栏“精确值”是独立筛选输入，原先不会读取已保存的默认标签；选择 `success` 后留空还会筛选 `null`，造成列表为空。
- 选择标签字段时从当前默认标签自动填入对应精确值；保存默认标签后同步当前字段的精确值，仍允许手动改写筛选条件，5 秒轮询不会覆盖手工输入。新增默认自定义标签也会进入筛选字段列表。默认值仍只用于未来录制，历史 Episode 需显式补齐。
- 筛选两列 CSS 间距从 6px 调整到 14px，右侧精确值输入分配更宽的列，并补充说明提示。改动只涉及录制前端源码和其静态构建产物。
- `npm run build:recording` 通过；使用部署机 Chrome 的 CDP 针对性验证：选择 `success` 自动填入 `true`、保存默认 `false` 后自动显示 `false`、手动筛选仍可找到历史 `true` Episode，两列实测间距 14px。完整 Playwright 套件在 Node 测试容器内因缺少 Chrome 系统依赖未启动；该失败与页面断言无关。
- 原项目录制源码更新前再次确认没有并发修改，备份至 `/home/administrator/realman_pi_recording_before_filter_fix_20261022.tar.gz`。新镜像 `rm65-recording:filter-ui-20261022` 构建通过，Python 测试 `200 passed, 1 skipped`；原共享镜像保留为 `rm65-humble-rviz:pre-filter-ui-20261022`。只重建 `realman_recording`，其他服务容器未重启。生产页面和新哈希 JS 返回 HTTP 200，原有默认设置 `success=true, arm=right, lighting_level=1` 保留。

## 2026-10-22 — 指定任务 Episode 批量标签

- 用户要求按精确 task 名批量补标。线上只读审计得到 `pick_only_light-weak_1021` 112 条、`pick_only` 108 条，均为已转换 Episode；待转换和隐藏列表中无同名条目。220 条原有 `success=true`，`arm` 与 `lighting_level` 均为空，三个字段来源均为默认、revision 0，无需覆盖人工标签。执行时录制状态为 IDLE。
- 在共享文件锁下再次核对 220 个 Session ID、task、ADOPTED/SUCCEEDED 状态和原标签后，先备份这些 `manifest.json` 及原 `episode_meta.json` 至 `/home/administrator/episode_tag_backups/episode_tags_before_task_batch_20261022.tar.gz`，再按 task 更新每条 Session 的默认快照：前一组 `success=true, arm=right, lighting_level=2`，后一组 `success=true, arm=right, lighting_level=1`；保留其他标签、人工覆盖与录制文件。未改全局默认设置、未重启服务或触发机器人 Action。
- 统一索引只重建一次。通过线上 API 独立核对：112/108 条目标 Episode 的三个值和 `default` 来源正确、revision 均为 1；索引仍为 343 条、0 错误；备份索引中的其余 123 条记录与更新后逐条一致。未执行 Git add/commit/push。

## 2026-10-22 — 仅录制源码推送

- 根据用户后续明确要求，从最新 `origin/main` 建立独立分支 `feat/recording-only-episode-tags-20261022`，复制与线上一致的 `src/recording` 源码及静态资源。未纳入生产原有 `.env`、`config/` 修改，也未纳入开发副本的 `website/` 和本日志。
- 提交 `8aec8a97a74849d5b882bedcf74c875df349c2b6` 已推送到 GitHub 同名分支；相对远端 `main` 仅改动 `src/recording/` 下 17 个文件，推送工作区干净。运行数据中的 220 条批量标签和 `episode_meta.json` 不属于源码提交，保留在部署机录制目录及其备份中。原生产工作副本仍保留其未提交状态。
