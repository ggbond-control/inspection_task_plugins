# 可选窄路交通控制

## 分层及兼容

PC `map_studio` 离线生成地图包顶层 `map_regions.json` 的 `corridors` 图层；用户手动复制到开发板。设备 Agent 加载 `coordination_robot_traffic` 识别区域，Server 的 `coordination_server_traffic` 排队并持久化占用。TaskHub 通过 `inspection_task_plugins/TrafficControl` 插件提供已有暂停／恢复机制的有主控制入口，以及自身执行状态和已有里程计的副本；不读取地图包或 map_regions.json，不直接参与几何判断。

没有地图包、没有标注或合法空通道列表时，Agent 不查询交通能力，不标记路线；TaskHub 不发布交通状态，不等待交通控制。原 `/start_route`、`/cancel_route`、`/pause_route`、`/resume_route` 及普通 YAML 的行为保留。无需修改 Bringup、导航源码、参数、Action 或话题映射。交通功能只对带 `route.traffic_control` 的协同路线启用。

## ROS 原生入口

除原四个服务外，新增一个控制入口和只读能力／状态接口；不增加自定义消息类型：

| 接口 | 标准类型 | 用途 |
| --- | --- | --- |
| `/task_hub/traffic/capabilities` | `std_srvs/srv/Trigger` | 返回 owned_pause=true、runtime_insertion=true 及本次启动唯一的 instance_id |
| `/task_hub/traffic/control` | `rcl_interfaces/srv/SetParametersAtomically` | 原子提交有主暂停、恢复、插点、授权等待和完成确认 |
| `/task_hub/traffic/state` | `std_msgs/msg/String` | 带身份的一致状态 JSON，仅受控路线以 10Hz 发布 |

本功能只维护当前接口，不携带固定协议版本号，也不做版本协商。`revision` 表示任务计划修订，`sequence`、`command_sequence` 和 `pause_generation` 用于消息排序及隔离迟到控制；这些字段用于执行一致性校验。

所有控制请求均须提供九个公共参数：字符串 command、route_name、execution_id、instance_id、owner；int64 command_sequence、pause_generation、issued_ns、valid_until_ns。command_sequence 严格递增，相同序号只接受完全相同的重复请求。命令时间在同一开发板的 Agent 与 TaskHub 之间校验，最多落后 2s、超前 250ms；resume 和 authorize_wait 的 valid_until_ns 必须仍有效且不超过当前时间 1s。身份、执行实例或暂停世代不符均拒绝。回复使用标准 result.successful／reason。未知、重复、类型不符或不适用的参数均拒绝。

| command | 额外参数 | 用途 |
| --- | --- | --- |
| pause / resume / release / keepalive | 无 | 有主暂停、恢复、仅释放暂停所有权、观察者保活 |
| insert | string operation_id、string waypoints | 同一执行实例内插入 1～2 个交通航点 |
| authorize_wait | int64 task_id | 解除指定活动 traffic_wait 动作，重试不重复完成 |
| complete | 无 | 路线到尾且无待执行航点后，允许交通路线封存 |

`waypoints` 为 JSON 字符串数组，每项含 `map_id`、三维 `position`、单位四元数 `orientation: [qx, qy, qz, qw]` 和可选布尔 `wait`。例如：

```json
[
  {"map_id": "map_000", "position": [4.5, 1, 0], "orientation": [0, 0, 0.7071067811865476, 0.7071067811865476], "wait": true}
]
```

`insert` 成功时 reason 是 JSON：`{"waypoint_ids":[6],"wait_task_ids":[201]}`。operation_id 在同一路线内幂等，同 ID 不同内容拒绝；响应丢失后用相同 operation_id 重试，不能重复插点。authorize_wait 在当前路线内按 task_id 幂等；有效授权期限仍需校验。新路线清空这些缓存。当前协同只插入 wait=true 的停车位，使用 precise 并保持地图配置四元数；不再插入入口／出口目标。底层通用插点能力仍允许 wait=false 并使用 position_only，协同不使用这一分支。普通路线及业务点 arrival_mode 不变，不新增命令字段。插点 position 必须是三个有限数值；orientation 必须是四个有限数值组成的单位四元数，允许长度误差 1e-5，不接受 yaw。

交通控制和观察者失联后的暂停，共用原路线服务的控制工作线程，保留优先取消；ROS回调不等待导航停止。其他控制正在执行时，立即返回 `Task control busy; retry later`，Agent稍后重试，持续忙碌超过本地重试期限则报交通失败，不据此放行运动；原有许可及位姿失鲜保护继续生效。

`pause` 复用路线暂停、处理线程停止及现有 Action 取消确认，未确认停止不能申请通道。`resume` 仅能恢复相同 owner 和世代的交通暂停，重新执行原目标；不清除报警或人工暂停。`release` 仅解除本控制器的暂停所有权，保持暂停。`keepalive` 维持观察者存活；受控路线首次 3s、后续 2s 无有效控制时 TaskHub 暂停并确认导航停止。重复旧命令不延长存活期限。

状态包含 instance_id、context、execution_id、route_name、sequence、stamp_ns，以及数字 route_state／waypoint_state、owner、pause_generation、other_pause、pause_confirmed、navigation_stopped、alarm_active。新鲜里程计可用时提供 pose={map_id,position:[x,y,z],sequence,stamp_ns}；不提供新鲜位姿时设备不得申请通行。pose 使用已有 `/odometry_multi_maps` 的地图坐标，不推测地图变换。交通 pose 的 sequence／stamp_ns 来自 TaskHub 本机单调接收时刻，用于去重及同源采样间隔；不能将其与其他机器的绝对时间比较。

状态另含 `target`（内部 id、map_id、XYZ position、temporary）、`route_tail`、`waiting_task_id`、`reached_waypoint_ids` 和 `completion_authorized`。等待授权动作保持 RUNNING，waiting_task_id 指示当前阻塞动作；普通 resume 不会完成它。

累计导航快照追加 `waypoint_ids`，有临时点时另带 `inserted_waypoint_ids`。原航点不重编号，原任务结果及 execution_id 保持；Agent 按显式内部航点 ID 映射业务字符串 ID，临时点不完成业务任务。

受控路线示意（不含地图数据）：

```yaml
route:
  name: round.r001
  traffic_control:
    required: true
    config_digest: <标注SHA256>
    context:
      round_id: round
      request_id: round.r001
      revision: 1
      reset_id: reset
      robot: X30-A
      session: <Agent会话>
      taskhub_instance: <能力查询的instance_id>
      owner: <本路线唯一控制者>
  waypoints: # 保留原任务目标及挂载任务
    - {id: 1, frame_id: map_000, position: [10, 0, 0]}
```

原 `/pause_route` 对受控路线仍可添加人工暂停；`/resume_route` 确认人工暂停后，若交通所有权仍在，不越过交通授权直接恢复。只有交通暂停时，人工 resume 被拒绝。无交通标记的原服务分支不受这些约束。正常导航失败仍沿原 TaskHub 重试／跳点策略；交通取消不登记为导航失败或到达。

定位丢失和导航停车未确认仍沿原路线失败入口生成 `task.error` 及终态 `task.status`，交通恢复不能解除这些失败。交通停止证据同时检查导航在途目标、结果回调和原有停车未确认标记。总体 `inspection_task_id`、状态快照和终态保留逻辑均由原接口维护，参见 [任务状态上报](../../inspection_task_hub/docs/route_status.md) 与 [失败与取消事件](../../inspection_task_hub/docs/route_failure_handling.md)。

## 仲裁与现场要求

Agent 使用现有 execution_status／mission_control 通道传输 traffic_request／traffic_status；平台任务事件外层不变。请求绑定轮次、revision、reset、Agent会话、TaskHub实例、执行实例、标注摘要和 exchange_id。空闲且已预留出区车位时直接通行；有冲突时由 TaskHub 只插入等待车位，在车位到达并上报 ready 后等待 FIFO 授权。有效回包只短期允许恢复，不使物理占用到期。

Server 以新鲜连续位姿判断中心穿过有限入口和出口，正常过口后还须收到当前 TaskHub 执行实例的预留车位到达证明才释放。边界停留不释放；侧边越界、跳变、失鲜、重启和通道内取消／结束保留 UNKNOWN。Server 按本机单调接收时间判鲜、按同源采样间隔核对过口，无需跨设备绝对时钟同步；专用流负责过口证据，心跳用于区域在场跟踪。入口和出口须位于开阔区域；approach_distance_m 未提供时默认 2m（显式配置允许 0m 及任意有限非负值），现场必须按速度和最坏停车距离标定。该策略不审批导航路径，不能替代定位可靠性、底盘避障或现场安全措施。

每次有效首次新任务或显式 reset 都会归档旧交通状态，重新根据新观测登记占用。离线设备的旧占用不会继承；这不代表通道实际已经清空。普通重分配和同轮重启不清锁。入口连续等待默认 60 秒后整轮 FAILED，本轮不按超时放行。

需要在当前轮恢复单个通道时，可人工确认物理空闲后调用 Server 标准服务：

```bash
ros2 service call /mission_dispatch/traffic/reconcile rcl_interfaces/srv/SetParametersAtomically '
{parameters: [
  {name: map_package, value: {type: 4, string_value: "/home/cat/Workspace/Maps/company2"}},
  {name: config_digest, value: {type: 4, string_value: "<配置SHA256>"}},
  {name: resource, value: {type: 4, string_value: "narrow_1"}},
  {name: expected_holder, value: {type: 4, string_value: "<当前holder；无holder为空>"}},
  {name: reason, value: {type: 4, string_value: "现场已核查通道和两端空闲"}},
  {name: confirmed_empty, value: {type: 1, bool_value: true}}
]}'
```

核查须匹配持久化上下文和原占用；已观测到的设备不能仍在通道内；离线设备由操作员的明确空闲确认兜底。接口和路线字段扩展集中在插件的 `src/traffic/traffic_control.cpp`；底座通过 `TaskPluginContext::ControlPlaneHooks` 提供控制和位姿观测。位姿与本机单调接收时刻在同一锁下复制，500ms 内有效，不修改源里程计时间戳。导航中插点先复用原暂停和取消确认；当前点动作执行中则把插入段放到当前点之后，不中断或重跑动作。人工暂停保持暂停。重复路线、充电或返安全点阶段拒绝插入，不隐式修改这些单机功能。

有交通标记的路线在完成前由插件检查，只有出区闭环完成才允许封存。区域内最后业务点追加出区段，仍是同一个 execution_id；正常穿行使用出区侧车位，区域内终点返回申请侧预留车位，初始进入侧未知则 A 侧优先、无空位用 B 侧。出区段只含预留车位和等待动作；授权出区车位到达后该等待动作结束。没有交通标记时完成检查直接放行，原单机完成流程保持。

部署前应完成本地模拟，再以低速、单通道实测停车距离。测试记录见 Server TEST_LOG。

完成确认成功后，设备停止交通运动控制，避免 TaskHub 监控关闭导致终态延迟时基于旧状态发出暂停。已失败或取消的路线不再重复发送暂停；Server 对未结算占用的处理保持不变。
