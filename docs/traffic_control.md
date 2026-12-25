# 可选窄路交通控制

## 职责与启用

TaskHub的TrafficControl插件独立读取当前导航地图包的map_regions.json和定位信息，确认实际区域占用；Agent转发确认结果并执行等待插点，Server维护独占许可、队列和共享车位。Agent和Server不再根据实测坐标重复判断进出。

插件默认启用，导航定位可用时持续观测，与是否存在任务路线无关。无标注或合法空窄路列表时，区域集合为空；普通路线无需交通标记、不等待交通授权。原四个路线服务及单机导航执行行为保持。

插件每秒异步复用 `/navigation_supervisor/health` 查询，响应map_package提供当前导航地图包；navigation模块不可用、地图错误或定位过期时只报告观测无效。文件更新后重新加载并重新确认。测试／离线运行可显式设置 `traffic_map_package` 参数，此时调用方负责提供正确地图包。

## ROS 原生入口

除原四个服务外，新增一个控制入口和只读能力／状态接口；不增加自定义消息类型：

| 接口 | 标准类型 | 用途 |
| --- | --- | --- |
| `/task_hub/traffic/capabilities` | `std_srvs/srv/Trigger` | 返回 owned_pause=true、runtime_insertion=true、region_observation=true 及本次启动唯一的 instance_id |
| `/task_hub/traffic/control` | `rcl_interfaces/srv/SetParametersAtomically` | 原子提交有主暂停、恢复、插点、授权等待和完成确认 |
| `/task_hub/traffic/state` | `std_msgs/msg/String` | 区域观测及路线状态JSON，空闲和执行期间均以10Hz发布 |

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

`pause` 复用路线暂停、处理线程停止及现有 Action 取消确认。`resume` 仅能恢复相同 owner 和世代的交通暂停，重新执行原目标；不清除报警或人工暂停。`release` 仅解除本控制器的暂停所有权，保持暂停。`keepalive` 维持观察者存活；受控路线首次 3s、后续 2s 无有效控制时 TaskHub 暂停并确认导航停止。重复旧命令不延长存活期限。

状态包含 instance_id、context、execution_id、route_name、sequence、stamp_ns，以及数字 route_state／waypoint_state、owner、pause_generation、other_pause、pause_confirmed、navigation_stopped、alarm_active。新鲜里程计可用时提供 pose={map_id,position:[x,y,z],sequence,stamp_ns}；不提供新鲜位姿时设备不得申请通行。pose 使用已有 `/odometry_multi_maps` 的地图坐标，不推测地图变换。交通 pose 的 sequence／stamp_ns 来自 TaskHub 本机单调接收时刻，用于去重及同源采样间隔；不能将其与其他机器的绝对时间比较。

区域观测位于observation，核心字段示例（完整ROS消息另含config）：

```json
{"map_package":"/maps/site","generation":1,"valid":true,
 "regions":{"corridors_1":false}}
```

config为插件读取的地图／窄路投影；Agent规范化并计算配置摘要，转发时省略config。generation在地图包或标注变更时递增。pose.sequence来自本机单调接收时刻；状态sequence只用于消息排序，不能将定时器重复发布当成新定位。有效性要求地图、定位和各区确认结果均可用。路线未启动时execution_id为空，区域监测仍可使用。

区域进出使用对称的连续3个新采样确认。新鲜定位下切换子地图只重启候选计数，保留确认结果及有效性，避免正常换图引发路线暂停；占用改变仍需3个采样，不按地图名立即释放。定位间断超过500ms、导航不可用、地图包或标注变更后，观测失效并重新确认。Agent只根据插件上报的区域事实控制交通；没有申请或确认占用且当前地图无窄路时，不因区域重确认取消业务导航。真实定位／状态流超时、相关区域观测无效及许可失效的保护保留。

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

Server直接采用插件确认的区域布尔结果。插件对称使用连续3个新定位采样确认进入或离开，检测整个多边形及任意边的进入；边界保持最后确认结果并重置候选计数。500ms内无新定位时失效并重新确认；新鲜定位下子地图变化保留已确认状态和有效性，只重启候选计数；重复发布不计数。最后确认占用与观测有效性分开保存，失效不代表已经离开。

通行许可只有WAITING、GRANTED、CLOSED；ready记录等待车位就绪、entered记录已确认入区。短暂观测或通信失效暂停并保留占用，恢复后重新评估，不产生永久UNKNOWN。位姿坐标仅用于路径查询和车位距离复核；心跳不再作为第二个占用来源。普通通行由Agent在TaskHub有效确认离区后发送departed，无需新增插件命令或额外车位；路线结束时仍在区内才追加出区车位。到达预留车位仍须TaskHub到达证明、有效区外确认和距离复核。

approach_distance_m缺省2m，允许显式0及有限非负数；仅通行口提前暂停，其他边按0m保护。具体行驶路线、制动距离和实体避障由定位导航处理。

每次有效首次新任务或显式 reset 都会归档旧交通状态，重新根据新观测登记占用。离线设备的旧占用不会继承；这不代表通道实际已经清空。普通重分配和同轮重启不清锁。Server默认60秒无业务进展判定停滞，局部停滞保留保护、无关路线继续，全部剩余路线均受阻才整轮FAILED，本轮不按超时放行。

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

核查须匹配持久化上下文和原占用；仍有有效区内观测时拒绝，离线或无观测设备由操作员的明确空闲确认兜底。接口和路线字段扩展集中在插件的 `src/traffic/traffic_control.cpp`；底座通过 `TaskPluginContext::ControlPlaneHooks` 提供控制和位姿观测。位姿与本机单调接收时刻在同一锁下复制，500ms 内有效，不修改源里程计时间戳。导航中插点先复用原暂停和取消确认；当前点动作执行中则把插入段放到当前点之后，不中断或重跑动作。人工暂停保持暂停。重复路线、充电或返安全点阶段拒绝插入，不隐式修改这些单机功能。

有交通标记的路线在完成前由插件检查，只有出区闭环完成才允许封存。区域内最后业务点追加出区段，仍是同一个 execution_id；等待和出区统一从区域共享车位池按可达路径选位，不按入口绑定。出区段只含预留车位和等待动作；授权出区车位到达后该等待动作结束。没有交通标记时完成检查直接放行，原单机完成流程保持。

部署前应完成本地模拟，再以低速、单通道实测停车距离。测试记录见 Server TEST_LOG。

完成确认成功后，设备停止交通运动控制，避免 TaskHub 监控关闭导致终态延迟时基于旧状态发出暂停。已失败或取消的路线不再重复发送暂停；Server 对未结算占用的处理保持不变。

### 车位到达上报与平台事件

Agent复用现有reached_waypoint_ids、waiting_task_id、navigation_stopped与pose构造Server车位到达证明，不新增TaskHub命令。Server的traffic_parking_arrival_tolerance_m（默认0.5米）仅用于已确认到达后的位姿复核，不更改precise导航策略。已有有效本机交通暂停与停车确认时，Agent不反复发送pause；确认失效或状态过期时保留重试。

平台输出插件为不在静态业务路线中的临时车位保存实际发送的导航目标，move.complete透传该目标的XYZ、子地图与四元数对应Yaw；坐标含义与普通航点一致，均为到达目标坐标，不是实测停车坐标。临时点waypoint_uid保持空，不冒充业务点。
