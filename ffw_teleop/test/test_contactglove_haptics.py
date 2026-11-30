"""Force mapping and real ROS output on an isolated domain, without devices."""
import math
import time

import pytest

pytest.importorskip('rclpy')
from contact_glove_msgs.msg import GloveData, HapticsBody
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray, MultiArrayDimension

from ffw_teleop.contactglove_haptics import ContactGloveHaptics, contact_amplitude


def tactile(forces=(0., 0., 0., 0., 0.), age=0.):
    msg = Float32MultiArray()
    msg.layout.dim = [MultiArrayDimension(label='finger', size=5, stride=50),
                     MultiArrayDimension(label='fx,fy,fz,tx,ty,tz,cx,cy,cz,age', size=10, stride=10)]
    msg.data = [x for force in forces for x in (0., 0., force, 0., 0., 0., 0., 0., 0., age)]
    return msg


def amplitude(data, elapsed=0.):
    return contact_amplitude(data, elapsed, .15, .6, 5., .5)


def test_force_deadband_strongest_finger_saturation_and_sign():
    assert amplitude(tactile((.5, .1, 0., 0., 0.)).data) == 0
    assert amplitude(tactile((1., -2.8, 1., 0., 0.)).data) == pytest.approx(.25)
    assert amplitude(tactile((1., 1., 1., 1., 1.)).data) < .05  # max, not sum
    assert amplitude(tactile((0., 0., 0., 50., 0.)).data) == .5
    data = list(tactile().data)
    data[:3] = [1.68, 2.24, 0.]
    assert amplitude(data) == pytest.approx(.25)  # vector magnitude = 2.8 N


def test_sensor_and_receiver_age_both_expire_and_bad_values_are_ignored():
    data = tactile((5., 0., 0., 0., 0.), age=.1).data
    assert amplitude(data, .04) == .5
    assert amplitude(data, .06) == 0
    assert amplitude(data, .16) == 0
    assert amplitude(data, -1.) == 0
    for bad in (math.nan, math.inf, -math.inf):
        data[0] = bad
        assert amplitude(data) == 0
    assert amplitude([1.] * 49) == 0
    assert amplitude(tactile((5.,) * 5, age=-1.).data) == 0


@pytest.fixture
def relay():
    rclpy.init(domain_id=96)
    n = Node('haptics_test_owner')
    n.sides = ('left', 'right')
    n.p = dict(glove_namespace='/contact_glove', left_glove_id='L', right_glove_id='R', dry_run=False)
    n.enabled = True
    n.ready = lambda _: True
    clock = [100.]
    h = ContactGloveHaptics(n, clock=lambda: clock[0])
    peer = Node('haptics_test_receiver')
    outputs = {'left': [], 'right': []}
    for side in n.sides:
        peer.create_subscription(HapticsBody, f'/contact_glove/{side}/haptics_body',
                                 lambda msg, s=side: outputs[s].append(msg), 10)
        h.on_device(side, GloveData(id=n.p[f'{side}_glove_id'], is_left=side == 'left',
                                    is_haptics=True, connected_state=1))
    h.on_diagnostics(DiagnosticArray(status=[DiagnosticStatus(
        name=f'sharpa_wave: {s} hand', values=[KeyValue(key='tactile_ready', value='true'),
                                             KeyValue(key='tactile_fault', value='none')]) for s in n.sides]))
    deadline = time.monotonic() + 3
    while any(pub.get_subscription_count() == 0 for pub in h.publishers.values()):
        rclpy.spin_once(peer, timeout_sec=.01)
        assert time.monotonic() < deadline
    # Spin the receiver only; drive relay time/ticks deterministically.
    def receive():
        end = time.monotonic() + .12
        while time.monotonic() < end:
            rclpy.spin_once(peer, timeout_sec=.01)
    yield n, h, clock, outputs, receive
    h.stop()
    peer.destroy_node()
    n.destroy_node()
    rclpy.shutdown()


def test_same_side_output_and_zero_on_release_or_missing_stream(relay):
    _, h, clock, out, receive = relay
    h.on_tactile('left', tactile((2.8, 0., 0., 0., 0.)))
    h.on_tactile('right', tactile())
    h.tick(); receive()
    assert len(out['left']) == 1 and not out['right']
    msg = out['left'][-1]
    assert msg.id == 'L' and msg.amplitude == pytest.approx(.25)
    assert msg.frequency == 200 and msg.duration == pytest.approx(.06)
    clock[0] += .16
    h.tick(); receive()
    assert out['left'][-1].amplitude == 0
    h.on_tactile('right', tactile((5., 0., 0., 0., 0.)))
    clock[0] += .06
    h.tick(); receive()
    assert out['right'][-1].id == 'R' and out['right'][-1].amplitude == .5
    h.on_tactile('right', tactile())
    h.tick(); receive()
    assert out['right'][-1].amplitude == 0


@pytest.mark.parametrize('failure', ['disable', 'dry_run', 'not_ready', 'disconnect', 'capability',
                                      'fault', 'malformed', 'stop'])
def test_output_clears_on_every_stop_condition(relay, failure):
    n, h, clock, out, receive = relay
    h.on_tactile('left', tactile((5., 0., 0., 0., 0.)))
    h.tick(); receive()
    assert out['left'][-1].amplitude == .5
    if failure == 'disable': n.enabled = False
    elif failure == 'dry_run': n.p['dry_run'] = True
    elif failure == 'not_ready': n.ready = lambda _: False
    elif failure in ('disconnect', 'capability'):
        h.on_device('left', GloveData(id='L', is_left=True,
                    is_haptics=failure != 'capability', connected_state=2 if failure == 'disconnect' else 1))
    elif failure == 'fault': h.on_diagnostics(DiagnosticArray(status=[DiagnosticStatus(
        name='sharpa_wave: left hand', values=[KeyValue(key='tactile_fault', value='failed')])]))
    elif failure == 'malformed': h.on_tactile('left', Float32MultiArray(data=[5.] * 50))
    elif failure == 'stop': h.stop()
    clock[0] += .01
    if failure != 'stop': h.tick()
    receive()
    assert out['left'][-1].amplitude == 0


def test_wrong_id_never_authorizes_device(relay):
    _, h, _, out, receive = relay
    h.devices.clear()
    h.on_device('left', GloveData(id='OTHER', is_left=True, is_haptics=True, connected_state=1))
    h.on_tactile('left', tactile((5.,) * 5))
    h.tick(); receive()
    assert not out['left']


def test_parent_wires_haptics_and_stop_lifecycle():
    from ffw_teleop.contactglove_sharpa import ContactGloveSharpa
    rclpy.init(domain_id=96, args=['--ros-args', '-p', 'input_mode:=ros',
                                 '-p', 'haptics_enabled:=true'])
    node = ContactGloveSharpa()
    try:
        assert node.haptics is not None
        assert node.p['dry_run'] and not node.enabled
        # Even when a preview is enabled, no physical haptic command is allowed.
        node.haptics.on_device('right', GloveData(id='', is_haptics=True, connected_state=1))
        node.haptics.on_tactile('right', tactile((5.,) * 5))
        node.enabled = True
        node.haptics.tick()
        assert node.haptics.amplitudes['right'] == 0
        node.haptics.amplitudes['right'] = .5
        node.stop()
        assert node.haptics.amplitudes['right'] == 0
        assert not node.enabled
    finally:
        node.close()
        node.destroy_node()
        rclpy.shutdown()
