# 自动手动对焦

运行时只依赖C++/yaml-cpp，不依赖Python/scipy。

当 `focus_mode: manual` 且 `manual_focus_position` 缺失、null、空字符串或0时，在每次云台动作下发前按照 `/odometry_horizon` 实时位姿与目标的XY距离计算焦点值。正整数保持优先；空对焦模式仍跳过整个配置。自动计算要求 dual_coordinate、显式目标位置、地图米制坐标、已标定倍率；距离超出标定范围时仍按该倍率拟合模型外推；无效目标坐标或未标定倍率拒绝加载路线；执行时距离无效、计算结果非正/溢出或位姿缺失/过期会让该次任务尝试失败。机器人位姿取 `nav_msgs/msg/Odometry.pose.pose`，要求 `header.frame_id: world`、`child_frame_id: horizon`。目标默认 `target_frame_id: world`（也接受 `ROOT`）；显式子地图目标通过导航同一份 `map_relations.csv` 的ROOT偏移转换到world。距离不使用YAML点位、z或相机偏移。

标定表：`config/manual_focus_calibration.yaml`。重新拟合：`python3 tools/fit_manual_focus.py`（numpy/scipy/PyYAML），比较结果见 `manual_focus_model_comparison.md`。按留一验证误差选择模型并检查标定区间内单调性。标定范围外的结果是外推估计，清晰度需实拍验证。焦点值使用std::lround取整；系数保留浮点精度。

平台任务示例：
```yaml
id: 101
type: gimbal
timing: after_arrival
timeout: 30
max_retry: 1
data:
  command_type: dual_coordinate
  target_position: [3.0, 0.0, 1.2]
  target_frame_id: world
  zoom_level: 5
  focus_mode: manual
  manual_focus_position: 0
  command_timeout_seconds: 15
```

实时本体位置为[0,0,0]时XY距离3m，计算值45049。后续capture倍率应保持5倍。计算结果在动作下发前已经解析为正整数，沿用云台现有MANUAL切换、写入和设备读回确认逻辑。自动计算的来源、距离、倍率和焦点值进入实时/event_log及任务事件文件；动作参数也记录最终值。保存路线保留自动值0，重试、恢复和重复执行重新取位姿计算；运行时结果不写回路线。

位置订阅参数：`gimbal_odometry_topic` 默认 `/odometry_horizon`，`gimbal_odometry_timeout_seconds` 默认1秒，同时检查消息时间与接收间隔；`gimbal_map_relations_file` 默认空，仅显式子地图目标需要配置成导航使用的CSV路径。该订阅独立于其他业务的 `odometry_topic`，没有导航反馈、YAML点位或原点兜底。双坐标和自动对焦共用同一位姿快照。

失败处理：配置错误拒绝加载；实时位姿、距离计算或设备对焦失败走既有重试/skip/return_to_safety策略。skip可能继续拍照，不保证该照片对焦成功。建议云台command_timeout_seconds至少15秒；示例不修改其他已配置任务的超时或倍率。
