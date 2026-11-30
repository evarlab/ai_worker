"""Sharpa fingertip force -> ContactGlove v2 whole-glove vibration.

Uses the existing official ROS bridge's authorized DivingStation session. No
second SDK connection and no robot joint commands are created here.
"""
import math
import time

from contact_glove_msgs.msg import GloveData, HapticsBody
from diagnostic_msgs.msg import DiagnosticArray
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32MultiArray


def contact_amplitude(data, elapsed, timeout, deadband, full_force, maximum):
    """50 values: thumb..pinky rows of fx,fy,fz,tx,ty,tz,cx,cy,cz,age.

    Age is relative to receipt, not wall time (robot and PC clocks can differ).
    Invalid or stale fingers contribute no vibration; never reuse old force.
    """
    if len(data) != 50 or not 0 <= elapsed <= timeout:
        return 0.0
    force = 0.0
    for start in range(0, 50, 10):
        row = data[start:start + 10]
        if not all(math.isfinite(v) for v in row):
            continue
        if 0 <= row[9] and row[9] + elapsed <= timeout:
            force = max(force, math.hypot(*row[:3]))
    return maximum * max(0.0, min(1.0, (force - deadband) / (full_force - deadband)))


class ContactGloveHaptics:
    def __init__(self, node, clock=time.monotonic):
        self.node, self.clock = node, clock
        defaults = dict(haptics_rate=20.0, haptics_frequency=200.0,
                        haptics_duration=0.06, haptics_timeout=0.15,
                        haptics_deadband=0.6, haptics_full_force=5.0,
                        haptics_max_amplitude=0.5)
        self.p = {k: node.declare_parameter(k, v).value for k, v in defaults.items()}
        p = self.p
        if not all(math.isfinite(v) for v in p.values()):
            raise ValueError('Haptics parameters must be finite')
        if not (1 <= p['haptics_rate'] <= 50 and 100 <= p['haptics_frequency'] <= 500
                and 0.001 <= p['haptics_duration'] <= 0.1
                and 0 < p['haptics_timeout'] <= 0.5
                and 0 <= p['haptics_deadband'] < p['haptics_full_force']
                and 0 <= p['haptics_max_amplitude'] <= 1):
            raise ValueError('Invalid haptics rate/frequency/duration/force/amplitude limits')
        self.frames, self.devices, self.faults = {}, {}, {}
        self.amplitudes = {side: 0.0 for side in node.sides}
        self.reasons = {side: 'waiting for tactile/device data' for side in node.sides}
        self.publishers = {}
        sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        metadata = QoSProfile(depth=16, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for side in node.sides:
            topic = node.p['glove_namespace'].rstrip('/') + '/' + side
            self.publishers[side] = node.create_publisher(HapticsBody, topic + '/haptics_body', 1)
            node.create_subscription(GloveData, topic + '/glove_data',
                                     lambda msg, s=side: self.on_device(s, msg), metadata)
            node.create_subscription(Float32MultiArray, f'/sharpa/{side}_hand/tactile',
                                     lambda msg, s=side: self.on_tactile(s, msg), sensor)
        node.create_subscription(DiagnosticArray, '/diagnostics', self.on_diagnostics, sensor)
        node.create_timer(1.0 / p['haptics_rate'], self.tick)
        node.get_logger().info('Haptics: strongest fingertip force -> same-side whole-glove vibration; '
                               'active only while finger following is enabled')

    def on_device(self, side, msg):
        if msg.id == self.node.p[f'{side}_glove_id']:
            self.devices[side] = (msg.is_haptics and msg.is_left == (side == 'left')
                                  and msg.connected_state == GloveData.CONNECTED_STATE_CONNECTED)

    def on_tactile(self, side, msg):
        # Require the driver's exact schema; a different array must not drive haptics.
        dims = msg.layout.dim
        valid = (msg.layout.data_offset == 0 and len(dims) == 2
                 and (dims[0].size, dims[0].stride) == (5, 50)
                 and (dims[1].size, dims[1].stride) == (10, 10)
                 and dims[1].label == 'fx,fy,fz,tx,ty,tz,cx,cy,cz,age')
        self.frames[side] = (list(msg.data) if valid else [], self.clock())

    def on_diagnostics(self, msg):
        for status in msg.status:
            for side in self.node.sides:
                if status.name == f'sharpa_wave: {side} hand':
                    values = {v.key: v.value for v in status.values}
                    self.faults[side] = (values.get('tactile_ready') == 'true'
                                        and values.get('tactile_fault') == 'none', self.clock())

    def send(self, side, amplitude):
        glove_id = self.node.p[f'{side}_glove_id']
        self.publishers[side].publish(HapticsBody(
            id=glove_id, frequency=self.p['haptics_frequency'],
            amplitude=float(amplitude), duration=self.p['haptics_duration']))
        self.amplitudes[side] = amplitude

    def stop(self):
        for side in self.node.sides:
            if self.amplitudes[side] > 0:
                self.send(side, 0.0)

    def tick(self):
        now = self.clock()
        active = self.node.enabled and not self.node.p['dry_run'] and self.node.ready(now)
        for side in self.node.sides:
            healthy, stamp = self.faults.get(side, (False, -math.inf))
            if not active:
                reason = 'following disabled/not ready'
            elif not self.devices.get(side, False):
                reason = 'glove disconnected or haptics unavailable'
            elif not healthy or now - stamp > 2.5:
                reason = 'tactile diagnostics unavailable/fault'
            else:
                reason = ''
            data, received = self.frames.get(side, ([], -math.inf))
            amp = 0.0 if reason else contact_amplitude(
                data, now - received, self.p['haptics_timeout'],
                self.p['haptics_deadband'], self.p['haptics_full_force'],
                self.p['haptics_max_amplitude'])
            if not reason and (len(data) != 50 or now - received > self.p['haptics_timeout']):
                reason = 'tactile data missing/stale/malformed'
            if active and reason and reason != self.reasons[side]:
                self.node.get_logger().warning(f'{side} haptics stopped: {reason}')
            self.reasons[side] = reason
            # Immediately clear an active pulse on loss/release. Finite pulses
            # also expire independently if this process or the link disappears.
            if amp > 0 or self.amplitudes[side] > 0:
                self.send(side, amp)

    def status(self):
        return dict(enabled=True, amplitudes=dict(self.amplitudes), reasons=dict(self.reasons), parameters=self.p)
