# Lite2 轻量控制台

静态页面由 Xavier 的 HTTP 服务直接托管，默认地址为 `http://192.168.1.103:8720`。页面只使用同源 REST API，不需要在 Windows 上运行 Python、npm、ROS 或本地 Web 服务。

## 文件

- `index.html` 页面结构
- `app.js` API 轮询、地图坐标变换、交互和指令发送
- `style.css` 1080P 优先的响应式界面
- `windows/Open-Lite2.cmd` 用默认浏览器打开机载地址
- `windows/Create-DesktopShortcut.ps1` 创建当前用户桌面快捷方式

## Windows 一键启动

在资源管理器中进入 `lite2_console\windows`，右键 `Create-DesktopShortcut.ps1` 选择“使用 PowerShell 运行”。如系统策略阻止脚本，可在 PowerShell 中执行：

```powershell
powershell -ExecutionPolicy Bypass -File .\Create-DesktopShortcut.ps1
# 也可以在任意目录使用仓库绝对路径
powershell -ExecutionPolicy Bypass -File F:\airace_clean\lite2_console\windows\Create-DesktopShortcut.ps1
```

脚本优先使用系统桌面目录，也兼容 OneDrive 重定向。创建成功后双击桌面的“Lite2控制台”即可打开页面。它不会安装服务，也不需要管理员权限。

## API 契约

页面调用同源 `GET /api/health`（预留健康检查）、`GET /api/status`、`GET /api/map`、`GET /api/path`、`POST /api/goto` 和 `POST /api/stop`。所有请求有超时，断开后状态显示 OFFLINE 并清除旧状态，连接恢复后自动轮询。

地图按 ROS OccupancyGrid 语义绘制。`origin` 支持位置加四元数、位置加 yaw 或 `[x,y,yaw]`，会应用 origin yaw、resolution、宽高和 Canvas y 轴反向。点击地图产生 map 坐标，发送格式为：

```json
{"x":1.0,"y":2.0,"yaw":0.0,"frame_id":"map"}
```

GOTO 只有在后端报告 connected、ROS 正常、定位可用、`safety.motion_enabled=true` 且已选目标时启用。缺失字段显示 UNKNOWN 并保持禁用。STOP 仅显示请求发送结果，停车确认仍以后端状态为准。网络断开时页面明确提示使用现场物理急停。

## 当前验收边界

已完成本地静态文件、脚本语法和 API 契约实现。需要在 Xavier HTTP 服务上线后进行真实接口联调，确认实际字段形状、地图负值编码、路径消息格式以及后端停车确认字段。当前仓库没有可用的 Xavier `/api/*` 服务凭据或在线连通性证明，因此不能把 mock 或离线检查写成实机通过。

暂未实现摄像头、深度图、建图启停、初始位姿设置和完整任务历史，这些不在本次轻量控制台核心范围内。

