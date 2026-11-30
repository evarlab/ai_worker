#!/usr/bin/env python3
"""Measure the real Cyclo IK with synthetic feedback on an isolated ROS domain.

No hardware/bridge node is launched. Every command/feedback topic is prefixed
with /frequency_bench, and domain 0 is forbidden. Results measure computation
and ROS scheduling, not the tracking latency of a physical robot.
"""
import argparse
import copy
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time


def cpu_seconds(pid):
    fields = Path(f'/proc/{pid}/stat').read_text().split(') ', 1)[1].split()
    return (int(fields[11])+int(fields[12]))/os.sysconf('SC_CLK_TCK')


def run_case(args, rate, initial):
    import numpy as np
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Bool, String
    from trajectory_msgs.msg import JointTrajectory
    from scipy.spatial.transform import Rotation

    prefix = '/frequency_bench'
    params = dict(control_frequency=float(rate), time_step=1./rate,
        urdf_path=args.urdf, srdf_path=args.srdf, joint_states_topic=prefix+'/joint_states',
        r_goal_pose_topic=prefix+'/right/goal', l_goal_pose_topic=prefix+'/left/goal',
        r_gripper_pose_topic=prefix+'/right/state', l_gripper_pose_topic=prefix+'/left/state',
        right_traj_topic=prefix+'/right/command', left_traj_topic=prefix+'/left/command',
        reactivate_topic=prefix+'/active', lift_topic=prefix+'/unused/lift',
        right_raw_traj_topic=prefix+'/unused/right', left_raw_traj_topic=prefix+'/unused/left')
    command = [args.executable, '--ros-args', '--params-file', args.config,
               '-r', '/reference_diverged:='+prefix+'/reference_diverged']
    for key, value in params.items():
        command.extend(['-p', f'{key}:={value}'])
    environment = dict(os.environ, ROS_DOMAIN_ID=str(args.domain),
                       ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
    log = Path(args.output).with_suffix(f'.{rate:g}hz.log')
    with log.open('w') as output:
        process = subprocess.Popen(command, env=environment, stdout=output, stderr=subprocess.STDOUT)
    rclpy.init(domain_id=args.domain)
    node = Node('frequency_bench_driver')
    q, states, arrivals, errors = dict(initial), {}, {'left': [], 'right': []}, []
    measured_start = None
    def receive(msg, side):
        if len(msg.points) != 1:
            return
        values = msg.points[0].positions
        if len(values) != len(msg.joint_names) or not all(math.isfinite(v) for v in values):
            return
        q.update(zip(msg.joint_names, values))  # ideal simulated follower, never hardware
        arrivals[side].append(time.monotonic())
    joint_pub = node.create_publisher(JointState, prefix+'/joint_states', 1)
    active_pub = node.create_publisher(Bool, prefix+'/active', 1)
    goals = {}
    for side in arrivals:
        node.create_subscription(PoseStamped, prefix+f'/{side}/state',
            lambda msg, s=side: states.setdefault(s, copy.deepcopy(msg)), 1)
        node.create_subscription(JointTrajectory, prefix+f'/{side}/command',
            lambda msg, s=side: receive(msg, s), 1)
        goals[side] = node.create_publisher(PoseStamped, prefix+f'/{side}/goal', 1)
    node.create_subscription(String, '/vr_controller/controller_error',
                             lambda msg: errors.append(msg.data), 10)
    started, next_joint, next_goal, next_active = time.monotonic(), 0., 0., 0.
    cpu_start = None
    try:
        while True:
            now = time.monotonic()
            if process.poll() is not None:
                raise RuntimeError('IK exited: '+log.read_text()[-1500:])
            if now-started > args.seconds+25:
                raise RuntimeError('IK did not start producing commands: '+log.read_text()[-1500:])
            if now >= next_joint:
                next_joint = now+.01
                msg = JointState(name=list(q), position=list(q.values()), velocity=[0.]*len(q))
                msg.header.stamp = node.get_clock().now().to_msg()
                joint_pub.publish(msg)
            if len(states) == 2 and now >= next_goal:
                next_goal = now+1./rate
                elapsed = 0. if measured_start is None else now-measured_start
                for side, reference in states.items():
                    msg = copy.deepcopy(reference)
                    msg.header.stamp = node.get_clock().now().to_msg()
                    msg.pose.position.x += .01*math.sin(2*math.pi*.3*elapsed)
                    quat = msg.pose.orientation
                    rotation = Rotation.from_euler('z', .03*math.sin(2*math.pi*.2*elapsed)) * Rotation.from_quat(
                        [quat.x, quat.y, quat.z, quat.w])
                    quat.x, quat.y, quat.z, quat.w = rotation.as_quat().tolist()
                    goals[side].publish(msg)
                if now >= next_active:
                    active_pub.publish(Bool(data=True))
                    next_active = now+.1
            rclpy.spin_once(node, timeout_sec=.001)
            if measured_start is None and all(len(v) >= 3 for v in arrivals.values()):
                measured_start = time.monotonic()
                cpu_start = cpu_seconds(process.pid)
                arrivals = {s: [] for s in arrivals}
            if measured_start is not None and now-measured_start >= args.seconds:
                duration = now-measured_start
                result = dict(requested_hz=rate, duration_s=duration,
                    node_cpu_percent=100*(cpu_seconds(process.pid)-cpu_start)/duration,
                    errors=errors[-5:], log=str(log), sides={})
                for side, stamps in arrivals.items():
                    gaps = np.diff(stamps)*1000
                    result['sides'][side] = dict(frames=len(stamps), hz=len(stamps)/duration,
                        interval_ms_p50=float(np.percentile(gaps, 50)),
                        interval_ms_p95=float(np.percentile(gaps, 95)),
                        interval_ms_max=float(max(gaps)), gaps_over_2_periods=int(sum(gaps>2000/rate)))
                return result
    finally:
        active_pub.publish(Bool(data=False))
        node.destroy_node()
        rclpy.shutdown()
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--joint-state', required=True, help='JSON with joints: {name: radians}')
    parser.add_argument('--urdf', required=True)
    parser.add_argument('--srdf', required=True)
    parser.add_argument('--config', required=True)
    parser.add_argument('--executable', default='/root/ros2_ws/install/cyclo_motion_controller_ros/lib/cyclo_motion_controller_ros/vr_controller_node')
    parser.add_argument('--rates', default='30,60,100')
    parser.add_argument('--seconds', type=float, default=8.)
    parser.add_argument('--domain', type=int, default=143)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    if not 1 <= args.domain <= 230 or not math.isfinite(args.seconds) or args.seconds < 3:
        parser.error('Use an isolated nonzero domain and >=3 seconds of measurement')
    rates = [float(v) for v in args.rates.split(',')]
    if not rates or any(not math.isfinite(v) or not 1 <= v <= 200 for v in rates):
        parser.error('Rates must be finite and in [1, 200] Hz')
    initial = json.loads(Path(args.joint_state).read_text())['joints']
    if len(initial) != 67 or not all(math.isfinite(v) for v in initial.values()):
        parser.error('Expected a finite 67-joint snapshot')
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    Path(args.output).parent.mkdir(parents=True, exist_ok=True)
    results = []
    for rate in rates:
        result = run_case(args, rate, initial)
        results.append(result)
        Path(args.output).write_text(json.dumps(results, indent=2))
        print(json.dumps(result), flush=True)


if __name__ == '__main__':
    main()
