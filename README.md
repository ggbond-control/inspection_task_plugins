# inspection_task_plugins

`inspection_task_plugins` 是 `inspection_task_hub` 的标准 `pluginlib` 插件聚合包，负责承载可按机型或业务演进的动作执行器、传感器监控、硬件标定、健康检查与平台输出模块。

## 模块特点

- **独立演进与按需裁剪**：与调度底座解耦，修改插件实现时可单独重编本包；平台输出支持通过 `platform_sinks` 参数按需启用或禁用。
- **单包聚合管理**：同一包内通过 `plugins.xml` 统一导出多类 `ITaskPlugin` 与 `IPlatformSink`，避免大量零散 ROS 包带来的维护开销。
- **配置与执行闭环**：插件自行注册 YAML 解析、校验、执行器、属性提供者与监控会话，不污染底座核心数据结构。

## 已内置插件清单

### 1. 动作与控制类（`ITaskPlugin`）

| 插件名（`inspection_task_plugins/...`） | 功能说明 |
| --- | --- |
| `TriggerTask` | 站立（`stand`）、趴下（`lie`）等标准触发动作 |
| `MotionCommand` | 路线模式、限速（`set_speed_limit`）、步态（`set_gait`）控制 |
| `TrafficControl` | 独立区域观测、窄路有主暂停、停车确认、运行时插点、traffic_wait 授权及完成前出区检查。默认启用，设定启动参数 `traffic_control_enabled:=false` 可关闭。 |
| `GimbalTask` | 云台轨迹控制、相机参数设置及双坐标/手动对焦标定（默认标定文件 `config/device_calibration/d1m.yaml`） |
| `MediaTasks` | 抓拍录像（`capture`）、算法会话启停与告警抓拍 |
| `LiveStreamPolicy` | 在航点设置外部视频推流策略（`set_live_stream_policy`） |
| `AlarmLight` | 声光告警灯控制 |
| `ServiceTopic` | 通用 `service_topic` 任务，支持 `std_srvs/srv/Trigger` 服务与 `std_msgs/msg/String` 话题 |

`TrafficControl` 提供 `/task_hub/traffic/capabilities`、`/task_hub/traffic/control` 和 `/task_hub/traffic/state`。插件关闭或未安装时，底座会拒绝包含 `route.traffic_control` 的路线。

### 2. 传感器、属性与健康监控类（`ITaskPlugin`）

| 插件名（`inspection_task_plugins/...`） | 功能说明 |
| --- | --- |
| `SensorMonitor` | 标准巡检传感器监控会话 |
| `SensorProperties` | 气体、气象、声学等设备属性采集并上报至 `/task_hub/properties` |
| `DiagnosticSensor` | 订阅 `diagnostic_msgs/msg/DiagnosticStatus`，支持属性上报、告警及跨航点持续检测 |
| `ObstacleSnapshot` | 巡检过程中记录障碍物事件与可选可见光抓拍 |
| `LocalizationHealth` | 订阅 `/localization_health`，定位持续丢失达阈值后通过 `HealthHooks` 终止活动路线 |
| `ModuleHeartbeat` | 按 `heartbeat_modules` 参数（默认 `[navigation, gimbal]`）动态订阅并监控各模块心跳 |

### 3. 平台与业务输出类（`IPlatformSink`）

| 插件名（`inspection_task_plugins/...`） | 功能说明 |
| --- | --- |
| `PlatformEvents` | 发布 `/platform/action_events` 标准动作与告警事件 |
| `InspectionReport` | 生成本地巡检报告与媒体事件归档（支持 `scripts/fetch_inspection_reports.py` 拉取与生成 PDF） |
| `EnergyUsage` | 记录路线与导航段能耗统计（JSONL）及运行中 checkpoint |

## 平台事件中的航点身份

平台输出插件统一从事件对应的航点读取可选 `waypoint_uid`、`name`。原有 `waypoint_id` 保留数字执行编号，导航开始／完成／失败、动作、告警、暂停／取消和相关异常事件额外携带 `waypoint_uid`；未配置、编号为0或临时点时为空字符串，不根据名称或当前目标猜测历史事件的归属。非空名称作为字段 `name` 输出，MQTT中位于 data.name，消息外层 name 仍是事件名称。

普通算法结果走独立发布分支，也使用同一身份补充逻辑；报告事件保留同样的航点元数据。Bridge将 EventField 原样转换，task.status 从 RouteStatus.current_waypoint_uid 取得对应标识，媒体上传失败保留原事件UID。底座只增加航点可选元数据的解析／保存及状态字段，调度仍使用原数字编号。

## 目录约定

- `src/config/` 存放任务配置解析和设备标定实现。
- `src/executors/` 存放动作插件、执行器及辅助实现。
- `src/monitoring/` 存放传感器监控、设备属性与健康检查。
- `src/platform/` 存放平台上报、巡检报告与能耗统计。
- `test/unit/` 存放 C++ 测试、共享测试头文件与报告工具测试。
- `test/chain/` 存放 Python 链路测试。

## 构建与测试

仅修改插件实现时可单独编译本包；若修改了 `inspection_task_hub` 插件契约，需先编译两个包：

```bash
cd ~/Workspace/task_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

colcon build --packages-select inspection_task_plugins
source install/local_setup.bash

colcon test --packages-select inspection_task_plugins --ctest-args " --output-on-failure"
colcon test-result --verbose
```

## 如何添加新插件

### 添加新动作 / 传感器 / 健康监控（`ITaskPlugin`）

1. **实现插件类**：在 `src/`（及按需在 `include/`）中新建类并继承 `inspection_task_hub::ITaskPlugin`（头文件 `<plugins/task_plugin.hpp>`），在 `initialize(TaskPluginContext& ctx)` 中完成注册：
   - **新动作**：实现 `ITaskExecutor`，调用 `ctx.register_config(type, parser, options)` 与 `ctx.register_executor(executor)`。自定义 YAML 字段从 `raw_config` 读取并存入 `TaskDef::plugin_payload`（路线级配置可配合 `register_route_config` 存入 `RouteDef::plugin_config`）。执行完成时必须使用原始 `Event` 命令调用 `ctx.task_result_callback()` 回传结果，以便底座过滤过期执行；跨航点任务需正确响应停止命令。
   - **新传感器监控**：实现 `IMonitor`，通过 `ctx.register_monitor(...)` 或 `ctx.register_sensor_monitor(...)` 注册；使用当前会话的 `ReportSample` 上报采样，并在 `stop()` 中释放订阅或工作线程。若需扩展 `/task_hub/properties` 字段，可调用 `ctx.register_property(field, provider)`。
   - **新健康检查**：通过 `ctx.health_hooks()` 调用 `register_module`、`report_module_health` 或在严重异常时调用 `fail_route(...)`。
2. **导出与声明**：在源文件末尾使用 `PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::YourPlugin, inspection_task_hub::ITaskPlugin)` 导出，并在 `plugins.xml` 中新增 `<class>` 条目。
3. **加入编译与测试**：将新源文件加入 `CMakeLists.txt`（默认已链接 `inspection_task_hub::task_hub_plugin_api`），并在 `test/` 中补充单元测试或链路测试。
4. **并发与回调组底线（避免阻塞协调器或自死锁）**：
   - **禁止在 `execute()` / `poll()` 中同步阻塞**：`task_hub` 调度器调用 `execute()` / `poll()` / `cancel()` 时会持有协调器路线锁（耗时超过 `200ms` 会触发 `Slow task executor` 告警）。需要等待外部服务或结果的动作，请采用 `execute()` 异步发送（推荐复用 `RouteServiceFuture`）+ `poll()` 非阻塞检查（`wait_for(0s)`）+ `cancel()` / `on_pause()` 清理的模式（参考 `TriggerTask`、`ServiceTopic`、`MotionCommand`），或放入插件自有后台工作线程，避免占用协调器锁与 executor 线程。
   - **避免使用节点默认互斥回调组**：插件创建 ROS 客户端或订阅时，应通过 `ctx.reentrant_callback_group()`（或插件自建 `Reentrant` 回调组）绑定回调组，禁止在默认 `MutuallyExclusive` 回调组上同步 `wait_for`，防止自身或其它同组回调无法被调度而死锁。

### 添加新平台输出（`IPlatformSink`）

1. 继承 `inspection_task_hub::IPlatformSink`（头文件 `<plugins/platform_sink.hpp>`），在 `initialize(rclcpp::Node&, const PlatformSinkContext&)` 中初始化发布器或文件句柄，按需覆写路线生命周期、动作事件、告警与状态回调。
2. 使用 `PLUGINLIB_EXPORT_CLASS(inspection_task_plugins::YourSink, inspection_task_hub::IPlatformSink)` 导出，并在 `plugins.xml` 注册。
3. 将源文件加入 `CMakeLists.txt` 后重新编译，节点可通过 `platform_sinks` 参数自动发现或按类名启用该输出插件。
