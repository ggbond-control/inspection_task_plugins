# inspection_task_plugins

启动 `inspection_task_hub` 前加载包含此包的 ROS 2 overlay。节点通过 pluginlib 自动发现并加载已安装的插件。标准巡检部署需要同时安装两个包。站立、趴下、运动设置、云台控制、告警灯、障碍快照、抓拍录像、算法任务与六类传感器监控由此包加载，沿用原有路线类型、参数和 ROS 接口。升级插件契约时先构建两个包，后续仅修改插件实现可以单独重编此包。

```bash
cd ~/Workspace/task_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon build --packages-select inspection_task_plugins
source install/local_setup.bash
colcon test --packages-select inspection_task_hub inspection_task_plugins --return-code-on-test-failure
```

## 平台输出

节点默认自动发现并加载所有 `IPlatformSink` 插件。用节点参数 `platform_sinks` 指定启用的类名，设为 `[none]` 关闭全部输出。动作和传感器插件仍按原方式加载。

| 类名 | 输出 |
| --- | --- |
| `inspection_task_plugins/PlatformEvents` | `/platform/action_events` |
| `inspection_task_plugins/InspectionReport` | 本地巡检报告、媒体和事件记录 |
| `inspection_task_plugins/EnergyUsage` | 路线和导航段能耗 JSONL、运行中 checkpoint |

例如，仅启用本地报告可设置 `platform_sinks: [inspection_task_plugins/InspectionReport]`。现有报告和能耗参数由各自插件声明。客户端可通过 `python3 scripts/fetch_inspection_reports.py` 拉取报告并在本机生成 PDF。

实现新输出时，继承 `plugins/platform_sink.hpp` 中的 `IPlatformSink`，在 `plugins.xml` 中注册，并链接 `inspection_task_hub::task_hub_plugin_api`。

## 健康监控与云台标定

- `LocalizationHealth` 订阅 `localization_health_topic`（默认 `/localization_health`）。`localization_health_timeout_seconds`（默认 `0.5`）限制报告时间戳的有效期和连续报告之间的间隔。有效的定位丢失报告持续至少 2 秒时，停止当前运行或暂停的路线。
- `ModuleHeartbeat` 根据节点参数 `heartbeat_modules`（默认 `[navigation, gimbal]`）创建订阅。每个模块可设置 `<模块名>_heartbeat_topic`，默认为 `/inspection_task_hub/heartbeat/<模块名>`。例如，添加 `payload` 可将模块列表设为 `[navigation, gimbal, payload]`，并按需配置 `payload_heartbeat_topic`。核心用 `heartbeat_timeout_seconds`（默认 `3.0`）检查已注册模块。
- `GimbalTask` 声明 `device_calibration_file`，默认使用此包安装的 `config/device_calibration/d1m.yaml`。手动对焦标定表和拟合说明也随源码维护。 [自动手动对焦](docs/manual_focus_auto.md)

## 路线配置

以下任务可放入现有路线的 `route.waypoints[].tasks`。

```yaml
- id: 11
  type: service_topic
  timeout: 5
  max_retry: 1
  data:
    service: /example/trigger
- id: 12
  type: service_topic
  timeout: 5
  data:
    topic: /example/command
    message: inspect
- id: 13
  type: diagnostic_sensor
  timeout: 15
  trigger_timeout_seconds: 10
  data:
    topic: /example/status
    alarm_level: 2
```

`service_topic` 支持 `std_srvs/srv/Trigger` 服务和 `std_msgs/msg/String` 话题。服务以响应中的 `success` 为准。话题发送前等待至少一个订阅者，发布成功即结束任务。等待和服务响应计入任务超时。路线文件可选择 ROS 服务或话题，部署时应只加载可信路线。

`diagnostic_sensor` 订阅 `diagnostic_msgs/msg/DiagnosticStatus`，支持 WARN（1）和 ERROR（2，默认）。活跃检测时向 `/task_hub/properties` 上报 `diagnostic_sensor` 字段，告警沿用平台事件通道，标识符为 `alert.diagnostic_sensor`。在任务中加上 `end_waypoint_id` 可持续检测到指定航点。每种监控类型同时占用一个会话。

## C++ 扩展

实现 `plugins/task_plugin.hpp` 中的 `ITaskPlugin`，在 `initialize()` 中按需注册配置解析器、执行器、监控或属性提供者。通过 `PLUGINLIB_EXPORT_CLASS` 导出，在 `plugins.xml` 声明类，并把源文件加入 CMake 目标。插件链接 `inspection_task_hub::task_hub_plugin_api`。

使用命令中的 `raw_config` 读取自定义 YAML。保存路线时可通过 `TaskConfigOptions::serialize` 覆盖自定义字段。执行器应使用原命令和 `task_result_callback()` 回传结果，以便底座识别过期执行。跨航点执行器需要确认停止，启动失败也通过同一个回调上报。监控通过当前会话的 `ReportSample` 回传有效采样，停止时释放订阅或设备资源。
