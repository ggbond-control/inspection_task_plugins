#!/usr/bin/env python3
"""Validate a live ROS 2 sensor node against Official-Message Sensor Contract v1."""

import argparse
import json
import sys
import time

from diagnostic_msgs.msg import DiagnosticStatus
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger


def normalize_prefix(prefix: str) -> str:
    return prefix.rstrip('/')


def wait_for_future(node: Node, future, timeout_sec: float) -> bool:
    deadline = time.monotonic() + timeout_sec
    while not future.done() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    return future.done()


class ContractValidator(Node):
    def __init__(self, prefix: str, timeout_sec: float) -> None:
        super().__init__('sensor_contract_validator')
        self.prefix = normalize_prefix(prefix)
        self.timeout_sec = timeout_sec
        self.descriptor_msg = None
        self.status_msg = None
        self.properties_msg = None

        descriptor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.create_subscription(
            String, f'{self.prefix}/descriptor', self._on_descriptor, descriptor_qos
        )
        self.create_subscription(
            DiagnosticStatus, f'{self.prefix}/status', self._on_status, sensor_qos
        )
        self.create_subscription(
            String, f'{self.prefix}/properties', self._on_properties, sensor_qos
        )

        self.start_client = self.create_client(Trigger, f'{self.prefix}/start')
        self.stop_client = self.create_client(Trigger, f'{self.prefix}/stop')
        self.params_client = self.create_client(SetParameters, f'{self.prefix}/set_parameters')

    def _on_descriptor(self, msg: String) -> None:
        self.descriptor_msg = msg

    def _on_status(self, msg: DiagnosticStatus) -> None:
        self.status_msg = msg

    def _on_properties(self, msg: String) -> None:
        self.properties_msg = msg

    def spin_until(self, predicate, timeout_sec: float) -> bool:
        deadline = time.monotonic() + timeout_sec
        while time.monotonic() < deadline:
            if predicate():
                return True
            rclpy.spin_once(self, timeout_sec=0.05)
        return predicate()

    def check_descriptor(self) -> tuple[bool, str]:
        if not self.spin_until(lambda: self.descriptor_msg is not None, self.timeout_sec):
            return False, f'no latched message received on {self.prefix}/descriptor'
        try:
            payload = json.loads(self.descriptor_msg.data)
        except json.JSONDecodeError as exc:
            return False, f'descriptor is invalid JSON: {exc}'
        if not isinstance(payload, dict):
            return False, 'descriptor JSON must be an object'
        return True, f'valid descriptor JSON with keys={sorted(payload.keys())}'

    def call_trigger(self, client, label: str) -> tuple[bool, str]:
        if not client.wait_for_service(timeout_sec=self.timeout_sec):
            return False, f'service {label} unavailable'
        future = client.call_async(Trigger.Request())
        if not wait_for_future(self, future, self.timeout_sec):
            return False, f'service {label} timed out'
        response = future.result()
        if response is None:
            return False, f'service {label} returned None'
        if not response.success:
            return False, f'service {label} returned success=false ({response.message})'
        return True, f'success=true ({response.message})'

    def check_status(self) -> tuple[bool, str]:
        self.status_msg = None
        if not self.spin_until(lambda: self.status_msg is not None, self.timeout_sec):
            return False, f'no message received on {self.prefix}/status'
        msg = self.status_msg
        level = int.from_bytes(msg.level, byteorder='little') if isinstance(msg.level, (bytes, bytearray)) else int(msg.level)
        if level not in (0, 1, 2, 3):
            return False, f'unexpected DiagnosticStatus level={level}'
        kv = {entry.key: entry.value for entry in msg.values}
        issues = []
        if 'alarm_active' in kv and kv['alarm_active'] not in ('true', 'false'):
            issues.append(f"alarm_active must be 'true' or 'false', got {kv['alarm_active']!r}")
        if issues:
            return False, '; '.join(issues)
        alarm_note = f"alarm_active={kv['alarm_active']}" if 'alarm_active' in kv else 'alarm_active absent (level fallback)'
        return True, f'level={level}, name={msg.name!r}, {alarm_note}, keys={sorted(kv.keys())}'

    def check_properties(self) -> tuple[bool, str]:
        self.properties_msg = None
        if not self.spin_until(lambda: self.properties_msg is not None, self.timeout_sec):
            return False, f'no message received on {self.prefix}/properties'
        try:
            payload = json.loads(self.properties_msg.data)
        except json.JSONDecodeError as exc:
            return False, f'properties is invalid JSON: {exc}'
        if not isinstance(payload, (dict, list)):
            return False, f'properties JSON should be object or array, got {type(payload).__name__}'
        return True, f'valid properties JSON ({type(payload).__name__})'

    def check_restore_defaults(self) -> tuple[bool, str]:
        if not self.params_client.wait_for_service(timeout_sec=self.timeout_sec):
            return False, f'service {self.prefix}/set_parameters unavailable'
        req = SetParameters.Request()
        req.parameters = [
            Parameter(
                name='restore_defaults',
                value=ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=True),
            )
        ]
        future = self.params_client.call_async(req)
        if not wait_for_future(self, future, self.timeout_sec):
            return False, f'service {self.prefix}/set_parameters timed out'
        response = future.result()
        if response is None or len(response.results) != 1:
            return False, 'set_parameters returned unexpected result count'
        res = response.results[0]
        if not res.successful:
            return False, f'restore_defaults rejected: {res.reason}'
        return True, 'restore_defaults accepted'


def main() -> int:
    parser = argparse.ArgumentParser(
        description='Validate a live sensor node against Official-Message Sensor Contract v1.'
    )
    parser.add_argument('--prefix', required=True, help='Sensor ROS prefix (e.g. /monitor/dust)')
    parser.add_argument('--timeout', type=float, default=5.0, help='Per-check timeout in seconds')
    parser.add_argument('--skip-descriptor', action='store_true', help='Skip descriptor check')
    parser.add_argument('--skip-properties', action='store_true', help='Skip properties check')
    parser.add_argument(
        '--skip-restore-defaults', action='store_true', help='Skip set_parameters restore_defaults check'
    )
    args = parser.parse_args()

    prefix = normalize_prefix(args.prefix)
    if not prefix:
        print('ERROR: --prefix must be non-empty', file=sys.stderr)
        return 2

    rclpy.init()
    validator = ContractValidator(prefix, args.timeout)
    results: list[tuple[str, bool, str]] = []
    started = False
    try:
        if not args.skip_descriptor:
            ok, detail = validator.check_descriptor()
            results.append(('descriptor', ok, detail))

        ok, detail = validator.call_trigger(validator.start_client, f'{prefix}/start')
        started = ok
        results.append(('start', ok, detail))

        ok, detail = validator.check_status()
        results.append(('status', ok, detail))

        if not args.skip_properties:
            ok, detail = validator.check_properties()
            results.append(('properties', ok, detail))

        if not args.skip_restore_defaults:
            ok, detail = validator.check_restore_defaults()
            results.append(('restore_defaults', ok, detail))

        ok, detail = validator.call_trigger(validator.stop_client, f'{prefix}/stop')
        started = False
        results.append(('stop', ok, detail))
    finally:
        if started:
            try:
                validator.call_trigger(validator.stop_client, f'{prefix}/stop')
            except Exception:
                pass
        validator.destroy_node()
        rclpy.shutdown()

    failed = 0
    for name, ok, detail in results:
        tag = 'PASS' if ok else 'FAIL'
        print(f'[{tag}] {name}: {detail}')
        if not ok:
            failed += 1

    print(f'Summary: {len(results) - failed}/{len(results)} checks passed for {prefix}')
    return 0 if failed == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
