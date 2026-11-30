# Web Control 双相机预览

三维姿态下方并排显示全局相机与右腕相机；原坐标与运行反馈面板保留在其下方。浏览器每路最多每秒请求五次，隐藏页面暂停请求，超过一秒没有新相机消息时清除旧画面并显示不可用。

只读 JPEG 接口：`GET /api/cameras/global.jpg`、`GET /api/cameras/right_wrist.jpg`。对应 ROS 话题为 `/camera_global/d435/color/image_raw` 和 `/camera_right/color/image_raw`，订阅采用 best-effort、深度 1。ROS 回调只保存最新消息；JPEG 在 HTTP 线程按需编码，按相机共享缓存，不占用运动命令 WebSocket。输出最大 640×480、JPEG quality 70。响应禁止缓存，并带有基于本机接收时间的 `X-Frame-Age-Ms`；它不是传感器曝光时间。无画面、过期或不支持的编码返回 503，未知相机名返回 404。

网页构建：在 `website` 安装 Node 依赖后执行 `npm run build:web-control`。构建产物随源码提交。已有机器人基础镜像就绪时，在仓库根目录执行：

```sh
docker build -f config/docker/web-camera-preview.Dockerfile \
  -t realman-web-control:camera-preview-20261130 src/driver/realman_web_control
docker compose up -d --no-deps --no-build --pull never realman_web_control
```

2026-11-30 已在工控机部署，其他服务未重启，没有触发机器人动作。基于运行容器的源码构建，避免使用落后的宿主机 Web 源码。27 项后端测试通过，两路实际 JPEG 接口均返回 200，浏览器截图确认两个画面已显示。测试命令：

```sh
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q \
  src/driver/realman_web_control/test/test_camera_preview.py \
  src/driver/realman_web_control/test/test_web_server.py
```

此次提交仅包含相机预览相关文件，没有包含工作区其他未提交的行为树、夹爪或物料检测修改。部署前配置与旧网页备份在工控机 `/home/administrator/web-camera-preview-20261130/`。
