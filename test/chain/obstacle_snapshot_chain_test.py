#!/usr/bin/env python3
from rcl_interfaces.msg import SetParametersResult
from rcl_interfaces.srv import SetParameters, SetParametersAtomically
"""Real planner + TaskHub, synthetic terrain and local camera/navigation mocks only."""
import argparse
import copy
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--planner-binary', type=Path, required=True)
    parser.add_argument('--hub-binary', type=Path, required=True)
    parser.add_argument('--planner-package', type=Path,
                        default=Path('/home/jazzy/nav_t_ws/src/local_planner'))
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--domain-id', type=int, default=219)
    args = parser.parse_args()
    os.environ.update(ROS_DOMAIN_ID=str(args.domain_id),
                      ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                      RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
    import rclpy
    sys_path = __import__("sys").path
    sys_path.insert(0, str(args.planner_package / "scripts"))
    from localization_health_message import health_message
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.task import Future
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry, Path as RosPath
    from nav2_msgs.action import NavigateToPose
    from control_msgs.action import FollowJointTrajectory
    from sensor_msgs.msg import PointCloud2, PointField
    from std_srvs.srv import Trigger
    from inspection_interfaces.action import CaptureMedia
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from inspection_interfaces.srv import LocalPlannerConfigure, NavigationTask, StartRoute, ValidateRouteWaypoints
    from rclpy.parameter import Parameter

    args.output.mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('obstacle_snapshot_chain_mock')
    node.create_service(SetParameters, '/next_goal_policy',
        lambda request, response: _accept_navigation_policy(request, response))
    state = dict(points=[(0., 0., 0., 1.)], mode='success', nav=None, capture=None,
                 camera_cancellations=0)
    events, requests, paths, checks, processes, logs = [], [], [], [], [], []
    image = args.output / 'mock_camera.jpg'
    # A valid image, so the generated report can also be opened for visual inspection.
    import cv2
    import numpy as np
    cv2.imwrite(str(image), np.full((120, 180, 3), 180, dtype=np.uint8))

    def spin(seconds=.1):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.01)

    def until(predicate, message, timeout=12):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)
        assert predicate(), message

    def check(name, condition):
        assert condition, name
        checks.append(name)
        print('PASS', name, flush=True)

    def call(client, request):
        future = client.call_async(request)
        until(future.done, 'service response timeout')
        response = future.result()
        assert response.success, response.message
        return response

    def launch(binary, extra, log_name):
        log = (args.output / log_name).open('w')
        logs.append(log)
        process = subprocess.Popen([str(binary), '--ros-args', *extra], stdout=log,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(process)
        return process

    def stop(process):
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            process.wait(timeout=10)

    async def navigate(handle):
        gate = Future()
        state['nav'] = (handle, gate)
        await gate
        if handle.is_cancel_requested:
            handle.canceled()
        else:
            handle.succeed()
        return NavigateToPose.Result()

    def cancel_nav(handle):
        if state['nav'] and not state['nav'][1].done():
            state['nav'][1].set_result(True)
        return CancelResponse.ACCEPT

    def gimbal(handle):
        handle.succeed()
        return FollowJointTrajectory.Result(error_code=0)

    def capture_goal(goal):
        requests.append(goal)
        return GoalResponse.REJECT if state['mode'] == 'reject' else GoalResponse.ACCEPT

    async def capture(handle):
        mode = state['mode']
        if mode in ('hold', 'late'):
            gate = Future()
            state['capture'] = (handle, gate)
            await gate
        if handle.is_cancel_requested:
            handle.canceled()
            return CaptureMedia.Result(success=False, error_message='canceled')
        if mode == 'fail':
            handle.abort()
            return CaptureMedia.Result(success=False, error_message='mock_camera_failed')
        handle.succeed()
        return CaptureMedia.Result(success=True, media_uris=[str(image)])

    def cancel_capture(handle):
        state['camera_cancellations'] += 1
        if state['mode'] != 'late' and state['capture'] and not state['capture'][1].done():
            state['capture'][1].set_result(True)
        return CancelResponse.ACCEPT

    def ok(request, response):
        response.success = True
        response.message = 'mock ok'
        return response

    group = ReentrantCallbackGroup()
    servers = [ActionServer(node, NavigateToPose, '/multi_map_navigate_to_pose', navigate,
                            cancel_callback=cancel_nav, callback_group=group),
               ActionServer(node, FollowJointTrajectory, '/follow_joint_trajectory', gimbal),
               ActionServer(node, CaptureMedia, '/capture_media', capture,
                            goal_callback=capture_goal, cancel_callback=cancel_capture,
                            callback_group=group)]
    node.create_service(ValidateRouteWaypoints, '/validate_route_waypoints', ok)
    for source in ('gas', 'thermal_camera', 'smoke', 'ultrahigh', 'acoustic', 'atmospheric'):
        node.create_service(Trigger, f'/monitor/{source}/stop', ok)
    health_pub = node.create_publisher(DiagnosticArray, "/localization_health", 1)
    odom_pub = node.create_publisher(Odometry, '/odometry_horizon', qos_profile_sensor_data)
    hub_odom = node.create_publisher(Odometry, '/odometry_multi_maps', 10)
    cloud_pub = node.create_publisher(PointCloud2, '/terrain_map', qos_profile_sensor_data)
    plan_pub = node.create_publisher(RosPath, '/plan', 5)
    event_pub = node.create_publisher(DiagnosticArray, '/local_planner/obstacle_event', 10)
    node.create_subscription(DiagnosticArray, '/local_planner/obstacle_event', events.append, 10)
    node.create_subscription(RosPath, '/local_path', paths.append, 5)

    def feed():
        stamp = node.get_clock().now().to_msg()
        health_pub.publish(health_message(1, stamp))
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id = stamp, 'map_000'
        odom.child_frame_id = 'horizon'
        odom.pose.pose.orientation.w = 1.
        odom_pub.publish(odom)
        hub_odom.publish(odom)
        plan = RosPath()
        plan.header.stamp, plan.header.frame_id = stamp, 'map_000'
        for i in range(101):
            pose = PoseStamped()
            pose.pose.position.x = i * .05
            pose.pose.orientation.w = 1.
            plan.poses.append(pose)
        plan_pub.publish(plan)
        cloud = PointCloud2()
        cloud.header.stamp, cloud.header.frame_id = stamp, 'horizon'
        cloud.height, cloud.width = 1, len(state['points'])
        cloud.fields = [PointField(name=n, offset=i*4, datatype=PointField.FLOAT32, count=1)
                        for i, n in enumerate(('x', 'y', 'z', 'intensity'))]
        cloud.point_step, cloud.row_step = 16, 16 * cloud.width
        cloud.data = b''.join(struct.pack('ffff', *p) for p in state['points'])
        cloud_pub.publish(cloud)

    node.create_timer(.05, feed)
    start = node.create_client(StartRoute, '/start_route')
    cancel = node.create_client(Trigger, '/cancel_route')
    configure = node.create_client(LocalPlannerConfigure, '/local_planner/configure')
    route = args.output / 'route.yaml'
    route.write_text(json.dumps({'route': {'name': 'obstacle_validation', 'waypoints': [
        {'id': 1, 'frame_id': 'map_000', 'position': [5, 0, 0], 'tasks': []}]}}))

    def start_hub(enabled, name, photo_enabled=None):
        root = args.output / name
        root.mkdir(exist_ok=True)
        switches = []
        if enabled is not None:
            switches += ['-p', f'obstacle_snapshot_enabled:={str(enabled).lower()}']
        if photo_enabled is not None:
            switches += ['-p', f'obstacle_photo_enabled:={str(photo_enabled).lower()}']
        process = launch(args.hub_binary, ['-p', f'runtime_log_directory:={root}', *switches,
            '-p', 'obstacle_snapshot_timeout_seconds:=0.7',
            '-p', 'energy_usage_recording_enabled:=false'], name + '.log')
        assert start.wait_for_service(timeout_sec=15), 'hub startup failed'
        spin(.7)
        return process, root

    def begin(root):
        before = set(root.glob('inspection_*'))
        state['nav'] = None
        call(start, StartRoute.Request(route_config_path=str(route)))
        until(lambda: state['nav'] is not None, 'navigation goal not received')
        spin(.25)
        created = set(root.glob('inspection_*')) - before
        assert len(created) == 1, 'report session missing'
        return created.pop()

    def records(directory):
        return [json.loads(line) for line in (directory / 'events.jsonl').read_text().splitlines()]

    def outcome(directory, event_id, message):
        return any(r['identifier'] == 'obstacle.snapshot' and
                   r['fields'].get('event_id') == event_id and
                   r['fields'].get('message', '').startswith(message) for r in records(directory))

    def field(event, key):
        return next(value.value for value in event.status[0].values if value.key == key)

    def make_event(name, state_value='started'):
        event = DiagnosticArray()
        event.header.stamp, event.header.frame_id = node.get_clock().now().to_msg(), 'horizon'
        event.status = [DiagnosticStatus(level=DiagnosticStatus.OK,
            name='local_planner/obstacle_event', message='test event', values=[
                KeyValue(key=key, value=value) for key, value in {
                    'event_id': name, 'state': state_value, 'navigation_task_id': '100',
                    'segment_id': '1', 'obstacle_x': '1.5', 'obstacle_y': '0.0',
                    'obstacle_z': '0.0', 'path_distance': '1.5'}.items()])]
        return event

    def inject(name, state_value='started'):
        event = make_event(name, state_value)
        event_pub.publish(event)
        return event

    def start_planner(enabled, log_name):
        switches = [] if enabled is None else [
            '-p', f'localPlanner:obstacle_snapshot_enabled:={str(enabled).lower()}']
        process = launch(args.planner_binary, ['--params-file', str(args.planner_package/'config/d1m.yaml'),
            '-p', f'pathFolder:={args.planner_package / "paths"}', *switches,
            '-p', 'localPlanner:gaitSwitchEn:=false',
            '-p', 'localPlanner:motionBlockEn:=false'], log_name)
        until(lambda: configure.service_is_ready() or process.poll() is not None,
              'planner service discovery timed out', timeout=20)
        assert process.poll() is None, 'planner exited during startup'
        spin(.7)
        return process

    try:
        planner = start_planner(True, 'planner.log')
        call(configure, LocalPlannerConfigure.Request(task_id=1, segment_id=1,
             reset_task_state=True, terminal_xy_tolerance=.1))
        hub, root = start_hub(True, 'enabled', True)
        inject('outside_route')
        spin(.3)
        check('ignore events without active inspection', not requests)
        report = begin(root)
        spin(.7)
        check('free route produces no avoidance event', not events or
              all(field(e, 'event_id') == 'outside_route' for e in events))
        base = len(events)
        state['points'] = [(0., 0., 0., 1.)] + [
            (x/10., 2.8, .1, 0.) for x in range(10, 20)]
        spin(.7)
        check('off-path obstacle does not trigger', len(events) == base)
        box = [(x/10., y/10., z/10., 0.) for x in range(14, 19)
               for y in range(-3, 4) for z in (1, 3)]
        state['points'] = box
        spin(.3)
        state['points'] = [(0., 0., 0., 1.)]
        spin(.6)
        check('single brief obstacle does not trigger', len(events) == base)
        state['points'] = box
        until(lambda: any(field(e, 'state') == 'started' and field(e, 'navigation_task_id') == '1'
                          for e in events),
              'box did not trigger real planner avoidance')
        event = next(e for e in events if field(e, 'state') == 'started' and
                     field(e, 'navigation_task_id') == '1')
        event_id = field(event, 'event_id')
        until(lambda: outcome(report, event_id, 'success'), 'photo not attached to report')
        check('real planner -> hub -> camera -> report', len(requests) == 1)
        check('standard diagnostic contract preserves event and observation fields',
              len(event.status) == 1 and event.status[0].name == 'local_planner/obstacle_event' and
              event.status[0].level == DiagnosticStatus.OK and event.header.frame_id == 'horizon' and
              field(event, 'segment_id') == '1' and float(field(event, 'path_distance')) > 0 and
              float(field(event, 'obstacle_x')) > 0 and
              dict(node.get_topic_names_and_types()).get('/local_planner/obstacle_event') ==
              ['diagnostic_msgs/msg/DiagnosticArray'])
        check('pose-preserving single visible snapshot', requests[0].camera_type ==
              'alarm_snapshot:visible' and requests[0].photo_count == 1 and requests[0].zoom_level == 0)
        event_pub.publish(event)
        spin(.7)
        check('duplicate and persistent obstacle capture once', len(requests) == 1)
        check('detour path is published', any(path.poses for path in paths[-10:]))
        detour_path = paths[-1]
        for _ in range(2):
            state['points'] = [(0., 0., 0., 1.)]
            spin(1.)
            state['points'] = box
            spin(.8)
        check('brief clear periods retain one event and one photo',
              not any(field(e, 'state') == 'cleared' for e in events) and
              {field(e, 'event_id') for e in events if field(e, 'navigation_task_id') == '1'} == {event_id} and
              len(requests) == 1)
        state['points'] = [(0., 0., 0., 1.)]
        spin(2.)
        check('two seconds clear does not finish avoidance',
              not any(field(e, 'event_id') == event_id and field(e, 'state') == 'cleared' for e in events))
        until(lambda: any(field(e, 'event_id') == event_id and field(e, 'state') == 'cleared' for e in events),
              'clear event missing')
        until(lambda: any(r['identifier'] == 'obstacle.clear' for r in records(report)),
              'clear not recorded')
        check('clear event does not take another photo', len(requests) == 1)
        snapshot = next(r for r in records(report) if r['identifier'] == 'obstacle.snapshot' and
                        r['fields']['event_id'] == event_id)
        check('report retains original observation time and coordinates',
              snapshot['fields']['observation_stamp_ns'] == str(
                  event.header.stamp.sec * 1000000000 + event.header.stamp.nanosec) and
              float(snapshot['fields']['obstacle_x']) == float(field(event, 'obstacle_x')) and
              float(snapshot['fields']['path_distance']) == float(field(event, 'path_distance')))
        check('photo copied into report directory', bool(snapshot['report_media']) and
              (report / snapshot['report_media'][0]).is_file())
        base = len(events)
        state['points'] = [(x/10., y/10., .1, 0.) for x in range(-6, 31)
                           for y in range(-30, 31)]
        spin(.7)
        check('no feasible path is not mislabeled as a detour', len(events) == base and
              paths and not paths[-1].poses)
        state['points'] = box
        spin(.3)
        check('prolonged blockage still requires a continuous confirmed detour',
              len(events) == base)
        until(lambda: any(field(e, 'state') == 'started' for e in events[base:]), 'second box event missing')
        second = next(e for e in events[base:] if field(e, 'state') == 'started')
        until(lambda: outcome(report, field(second, 'event_id'), 'success'), 'second box photo missing')
        quiesce = node.create_client(NavigationTask, '/local_planner/quiesce')
        assert quiesce.wait_for_service(timeout_sec=5)
        call(quiesce, NavigationTask.Request(task_id=1))
        policy_client = node.create_client(SetParametersAtomically, '/navigation/set_obstacle_policy')
        assert policy_client.wait_for_service(timeout_sec=5)
        policy_future = policy_client.call_async(SetParametersAtomically.Request(parameters=[
            Parameter('policy', value='stop').to_parameter_msg(),
            Parameter('command_id', value='snapshot-stop').to_parameter_msg()]))
        until(policy_future.done, 'independent stop policy timed out')
        assert policy_future.result().result.successful
        call(configure, LocalPlannerConfigure.Request(task_id=2, segment_id=1,
             reset_task_state=True, terminal_xy_tolerance=.1))
        until(lambda: any(field(e, 'event_id') == field(second, 'event_id') and
                          field(e, 'state') == 'interrupted' for e in events),
              'task switch did not interrupt event')
        base = len(events)
        spin(.7)
        check('task switch interrupts event and stop policy emits no detour', len(events) == base)
        stop(planner)
        spin(.5)
        state['points'] = [(0., 0., 0., 1.)]
        before_requests, before_records = len(requests), len(records(report))
        malformed = []
        for key, value in [('state', 'unknown'), ('navigation_task_id', '-1'),
                           ('navigation_task_id', '18446744073709551616'),
                           ('segment_id', '1x'), ('obstacle_x', 'nan'),
                           ('obstacle_y', 'inf'), ('obstacle_z', 'broken'),
                           ('path_distance', '-0.1'), ('path_distance', '1.5junk'),
                           ('event_id', '')]:
            bad = make_event('invalid_' + str(len(malformed)))
            next(v for v in bad.status[0].values if v.key == key).value = value
            malformed.append(bad)
        bad = make_event('missing_coordinate')
        bad.status[0].values = [v for v in bad.status[0].values if v.key != 'obstacle_x']
        malformed.append(bad)
        bad = make_event('duplicate_key')
        bad.status[0].values.append(KeyValue(key='state', value='started'))
        malformed.append(bad)
        bad = make_event('wrong_name')
        bad.status[0].name = 'unrelated_diagnostic'
        malformed.append(bad)
        bad = make_event('wrong_level')
        bad.status[0].level = DiagnosticStatus.ERROR
        malformed.append(bad)
        bad = make_event('missing_frame')
        bad.header.frame_id = ''
        malformed.append(bad)
        bad = make_event('bad_timestamp')
        bad.header.stamp.nanosec = 1000000000
        malformed.append(bad)
        malformed.append(DiagnosticArray())
        bad = make_event('multiple_statuses')
        bad.status.append(copy.deepcopy(bad.status[0]))
        malformed.append(bad)
        for bad in malformed:
            event_pub.publish(bad)
            spin(.03)
        spin(.3)
        check('malformed standard messages are ignored without recording or capture',
              len(requests) == before_requests and len(records(report)) == before_records and
              state['nav'][0].is_active and hub.poll() is None)
        precise = make_event('uint64_precision')
        next(v for v in precise.status[0].values if v.key == 'navigation_task_id').value = '18446744073709551615'
        next(v for v in precise.status[0].values if v.key == 'segment_id').value = '9007199254740993'
        event_pub.publish(precise)
        until(lambda: outcome(report, 'uint64_precision', 'success'), 'uint64 event missing')
        precise_record = next(r for r in records(report) if r['identifier'] == 'obstacle.start' and
                              r['fields']['event_id'] == 'uint64_precision')
        check('uint64 task and segment IDs are preserved exactly',
              precise_record['fields']['navigation_task_id'] == '18446744073709551615' and
              precise_record['fields']['segment_id'] == '9007199254740993')
        for mode, expected in [('reject', 'rejected'), ('fail', 'failed: mock_camera_failed')]:
            state['mode'] = mode
            inject(mode)
            until(lambda: outcome(report, mode, expected), expected + ' not recorded')
            check('capture ' + mode + ' is recorded without aborting route', True)
        state['mode'] = 'hold'
        previous_cancellations = state['camera_cancellations']
        inject('timeout')
        until(lambda: state['capture'] is not None, 'held camera goal missing')
        inject('busy')
        until(lambda: outcome(report, 'busy', 'busy'), 'busy not recorded')
        until(lambda: outcome(report, 'timeout', 'timeout'), 'timeout not recorded')
        spin(.2)
        check('busy skipped and timeout canceled without queue',
              state['camera_cancellations'] > previous_cancellations)

        state['mode'], state['capture'] = 'late', None
        inject('late_photo')
        until(lambda: state['capture'] is not None, 'late camera goal missing')
        call(cancel, Trigger.Request())
        new_report = begin(root)
        state['capture'][1].set_result(True)
        spin(.5)
        check('late photo cannot enter next inspection', all(
            r['fields'].get('event_id') != 'late_photo' for r in records(new_report)))
        call(cancel, Trigger.Request())
        check('finished Markdown contains obstacle and photo', '障碍快照' in
              next(report.glob('*.md')).read_text() and bool(list(report.glob('*.jpg'))))
        stop(hub)
        spin(.5)

        state['mode'] = 'success'
        for enabled, photo, name in [(None, None, 'defaults'),
                                     (False, False, 'disabled'),
                                     (False, True, 'disabled_photo_on'),
                                     (True, None, 'text_default_photo'),
                                     (True, False, 'text_only')]:
            hub, root = start_hub(enabled, name, photo)
            report = begin(root)
            before = len(requests)
            inject(name)
            if enabled:
                until(lambda: any(r['identifier'] == 'obstacle.start' for r in records(report)),
                      'text event missing')
                inject(name, 'cleared')
                until(lambda: any(r['identifier'] == 'obstacle.clear' for r in records(report)),
                      'text clear missing')
            spin(.5)
            obstacle_records = [r for r in records(report) if r['identifier'].startswith('obstacle.')]
            check(name + ': expected text records and no photo request',
                  len(requests) == before and
                  [r['identifier'] for r in obstacle_records] ==
                  (['obstacle.start', 'obstacle.clear'] if enabled else []))
            call(cancel, Trigger.Request())
            stop(hub)
            spin(.5)
            check(name + ': disabled photography produces no snapshot or disabled log',
                  '[障碍记录]' not in (args.output / (name + '.log')).read_text() if not enabled else
                  '障碍快照' not in (args.output / (name + '.log')).read_text())

        state['points'] = box
        for enabled, name in [(None, 'planner_default'), (False, 'planner_disabled')]:
            base, path_base = len(events), len(paths)
            planner = start_planner(enabled, name + '.log')
            call(configure, LocalPlannerConfigure.Request(task_id=101, segment_id=1,
                 reset_task_state=True, terminal_xy_tolerance=.1))
            spin(1.5)
            check(name + ': no events while detour path remains unchanged',
                  len(events) == base and len(paths) > path_base and
                  any([pose.pose for pose in p.poses] == [pose.pose for pose in detour_path.poses]
                      for p in paths[path_base:] if p.poses))
            stop(planner)
            check(name + ': no avoidance event logs',
                  '[避障' not in (args.output / (name + '.log')).read_text())
            spin(.5)
        state['points'] = [(0., 0., 0., 1.)]

        hub, root = start_hub(True, 'unavailable', True)
        report = begin(root)
        servers[-1].destroy()
        spin(1.)
        inject('unavailable')
        until(lambda: outcome(report, 'unavailable', 'server_unavailable'), 'unavailable not recorded')
        check('unavailable camera does not abort route', state['nav'][0].is_active)
        call(cancel, Trigger.Request())
        (args.output / 'report.json').write_text(json.dumps(
            {'passed': True, 'checks': checks, 'ros_domain_id': args.domain_id,
             'scope': 'real planner/task_hub; synthetic terrain; mock navigation/camera'},
            ensure_ascii=False, indent=2) + '\n')
    finally:
        for process in reversed(processes):
            stop(process)
        for log in logs:
            log.close()
        node.destroy_node()
        rclpy.shutdown()




def _accept_navigation_policy(request, response):
    response.results = [SetParametersResult(successful=True) for _ in request.parameters]
    return response

if __name__ == '__main__':
    main()
