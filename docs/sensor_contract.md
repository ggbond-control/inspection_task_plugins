# Official-Message Sensor Contract v1

This document specifies the **Official-Message Sensor Contract v1** used by
`inspection_task_plugins/GenericSensor` (`GenericSensorPlugin`) to integrate
new sensors into `inspection_task_hub` without writing custom C++ plugin code
or custom ROS message/service types.

All communication uses **standard ROS 2 official interfaces** only:
- `std_srvs/srv/Trigger`
- `rcl_interfaces/srv/SetParameters`
- `diagnostic_msgs/msg/DiagnosticStatus`
- `std_msgs/msg/String`

---

## 1. Namespace & Endpoints

Each sensor exposes a consistent prefix (default `/monitor/<id>`, trailing
slashes stripped):

| Endpoint | Kind | Type | QoS | Required | Description |
|---|---|---|---|---|---|
| `<prefix>/start` | Service | `std_srvs/srv/Trigger` | Default services | Yes | Start monitoring session. Return `success=true` when ready. |
| `<prefix>/stop` | Service | `std_srvs/srv/Trigger` | Default services | Yes | Stop monitoring session and release resources. |
| `<prefix>/status` | Topic | `diagnostic_msgs/msg/DiagnosticStatus` | `KeepLast(10)`, `BEST_EFFORT` | Yes | Periodic status & alarm state envelope. |
| `<prefix>/properties` | Topic | `std_msgs/msg/String` | `KeepLast(10)`, `BEST_EFFORT` | Recommended | Valid JSON payload forwarded verbatim as device property. |
| `<prefix>/descriptor` | Topic | `std_msgs/msg/String` | `KeepLast(1)`, `RELIABLE`, `TRANSIENT_LOCAL` | Recommended | Latched JSON descriptor advertising sensor metadata & contract version. |
| `<prefix>/set_parameters` | Service | `rcl_interfaces/srv/SetParameters` | Default services | Required if task config is used | Accepts `task_config_json` (`STRING`) and `restore_defaults` (`BOOL`). |

---

## 2. `<prefix>/status` Envelope (`diagnostic_msgs/msg/DiagnosticStatus`)

- `level`:
  - `0` (`OK`): Normal, healthy.
  - `1` (`WARN`): Warning / degraded (still healthy for module heartbeat).
  - `2` (`ERROR`): Alarm or error (unhealthy for module heartbeat).
  - `3` (`STALE`): No valid sample; ignored by `GenericSensorMonitor` alarm evaluation and treated as unhealthy for module heartbeat.
- `name`: Sensor display name or ID. If empty, `GenericSensorMonitor` falls back to `sensor_id`.
- `message`: Human-readable status or alarm summary.
- `values` (key-value envelope):
  - `alarm_active`: `"true"` or `"false"`. When present with one of these exact values, it takes precedence over the numeric `level` threshold when evaluating alarms.
  - If `alarm_active` is absent (or neither `"true"` nor `"false"`), `GenericSensorMonitor` falls back to `status.level >= effective_alarm_level` (default `2` = `ERROR`, configurable to `1` = `WARN` or `2` = `ERROR`).
  - Additional recommended keys (informational / diagnostics):
    - `sensor_id`: Stable sensor identifier.
    - `contract_version`: `"1"`.
    - `monitoring_active`: `"true"` or `"false"`.

---

## 3. `<prefix>/properties` Payload (`std_msgs/msg/String`)

- Payload MUST be a valid UTF-8 JSON value (object or array), validated via `nlohmann::json::accept`.
- Invalid JSON payloads are dropped with a throttled warning.
- `GenericSensorPlugin` caches the last valid payload with a local `steady_clock` timestamp.
- When `now - last_updated < property_timeout_sec` (default `15.0`), the cached JSON is returned to the property aggregator.
- Otherwise, `offline_property_json` is returned (default `""`, which omits the property field).

Example payload:

```json
{
  "online": true,
  "pm25": 18.4,
  "unit": "ug/m3"
}
```

---

## 4. `<prefix>/descriptor` Payload (`std_msgs/msg/String`, latched)

Published once with `TRANSIENT_LOCAL` durability (`RELIABLE`, `KeepLast(1)`).
Payload MUST be a valid JSON object validated via `inspection_sensor_sdk::parse_and_validate_descriptor`. Recommended fields:

```json
{
  "contract_version": "1",
  "id": "dust",
  "name": "Dust Sensor",
  "prefix": "/monitor/dust",
  "capabilities": {
    "monitor": true,
    "properties": true,
    "configure": true,
    "task_config_json": true,
    "restore_defaults": true
  }
}
```

### Descriptor Startup Gate

`GenericSensorPlugin` subscribes to `<prefix>/descriptor` (`KeepLast(1)`, `RELIABLE`, `TRANSIENT_LOCAL`) for every configured sensor and validates incoming descriptors against the expected `sensor_id`, `prefix`, and `properties` capability (when `property_key` is non-empty).

When `GenericSensorMonitor::start()` is called for a configured sensor:
- If `require_descriptor` is `true` (default):
  - Waits up to `min(trigger_service_timeout_seconds, 2.0s)` for the latched descriptor if not yet received.
  - Rejects startup (logs `ERROR` and emits a `sensor_contract_error` event without calling `<prefix>/start`) if the descriptor is missing or fails validation (e.g., `contract_version` mismatch, `sensor_id` mismatch, `prefix` mismatch, missing `properties` capability).
  - Also rejects startup with `sensor_contract_error` if the task provides `data.config` or `data.thresholds` while the descriptor reports `capabilities.configure == false`.
- If `require_descriptor` is `false`:
  - Logs a `WARN` if the descriptor is missing or invalid and allows startup to proceed for backward compatibility with legacy sensors.

When both `register_health` and `require_descriptor` are `true`:
- Module health is reported as `(status.level < ERROR) && descriptor_valid`.
- Receiving an invalid descriptor immediately reports `false` (unhealthy) to hub health hooks.

---

## 5. `<prefix>/set_parameters` Contract (`rcl_interfaces/srv/SetParameters`)

`GenericSensorMonitor` uses two well-known parameters:

1. **`task_config_json`** (`PARAMETER_STRING`):
   - Sent immediately after `<prefix>/start` succeeds when route task YAML provides `data.config` (or `data.thresholds`).
   - The YAML value (map, sequence, or scalar) is converted to a JSON string and passed as `task_config_json`.
   - The sensor must respond with `results.size() == 1` and `results[0].successful == true`.
   - If this call fails or times out, `GenericSensorMonitor` calls `<prefix>/stop` and fails the monitor start.

2. **`restore_defaults`** (`PARAMETER_BOOL = true`):
   - Sent best-effort during `stop()` if `task_config_json` was applied during that session.
   - Failure logs a warning and does not prevent `<prefix>/stop` from running.

---

## 6. Hub Configuration: `generic_sensors_json`

`GenericSensorPlugin` declares the ROS parameter `generic_sensors_json` (default `"[]"`).
It must be a JSON array of sensor spec objects:

| Field | Type | Required | Default | Validation / Behavior |
|---|---|---|---|---|
| `id` | string | Yes | — | Non-empty, unique across array. |
| `name` | string | No | `id` | Display name. |
| `prefix` | string | No | `"/monitor/" + id` | Trailing slashes stripped; must remain non-empty. |
| `property_key` | string | No | `id` | If non-empty, registers property provider fed by `<prefix>/properties`. Set to `""` to disable. |
| `task_type` | string | No | `""` | If non-empty and not `"sensor_monitor"`, registers a dedicated config parser & monitor alias bound to this sensor. Must be unique. |
| `alarm_level` | uint8 | No | `2` | Must be `1` (`WARN`) or `2` (`ERROR`). |
| `property_timeout_sec` | double | No | `15.0` | Must be finite and `> 0`. |
| `offline_property_json` | string | No | `""` | If non-empty, must be valid JSON. |
| `register_health` | bool | No | `false` | When `true`, registers module `id` with hub health hooks and reports health from `<prefix>/status` (combined with descriptor validity when `require_descriptor` is `true`). |
| `requires_rearm` | bool | No | `true` | Passed to `register_monitor` for the alias `task_type`. |
| `require_descriptor` | bool | No | `true` | When `true`, enforces the `<prefix>/descriptor` startup gate (Contract v1 validation + `configure` capability check when task provides `config`/`thresholds`) and requires a valid descriptor for healthy module status. Set to `false` only to tolerate legacy unmigrated sensors with warning logs. |

Example:

```json
[
  {
    "id": "dust",
    "name": "Dust Sensor",
    "prefix": "/monitor/dust",
    "property_key": "dust_sensor",
    "task_type": "dust_alarm",
    "alarm_level": 2,
    "property_timeout_sec": 15.0,
    "offline_property_json": "{\"online\":false}",
    "register_health": true,
    "requires_rearm": true
  }
]
```

---

## 7. Route YAML Usage

### Generic `sensor_monitor` task type

Always registered by `GenericSensorPlugin`:

```yaml
- type: sensor_monitor
  data:
    sensor_id: dust          # Required unless data.prefix is provided
    # prefix: /monitor/dust  # Optional override or standalone target
    alarm_level: 2           # Optional override (1 or 2)
    config:                  # Optional; serialized to task_config_json
      max_pm25: 50.0
```

### Dedicated alias `task_type`

When `task_type: "dust_alarm"` is configured in `generic_sensors_json`:

```yaml
- type: dust_alarm
  data:
    alarm_level: 1           # Optional override (1 or 2)
    config:                  # Optional; serialized to task_config_json
      max_pm25: 35.0
```

---

## 8. Contract Validation Script

Validate any live sensor node implementing Contract v1 using:

```bash
python3 scripts/validate_sensor_contract.py --prefix /monitor/dust
```

Or after installation:

```bash
ros2 run inspection_task_plugins validate_sensor_contract.py --prefix /monitor/dust
```

Use `--timeout <seconds>` to adjust per-check timeouts (default `5.0`) and
`--skip-descriptor` / `--skip-properties` / `--skip-restore-defaults` only for
diagnostic runs against partial implementations.
