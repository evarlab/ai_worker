"""Real ROS services in a private domain; never connected to the robot."""
import json
import threading

import pytest

rclpy = pytest.importorskip('rclpy')
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from std_srvs.srv import Trigger
from ffw_teleop.following_status import FollowingStatus


@pytest.mark.parametrize('arm,fingers,expected', [
    (False,False,False), (True,False,True), (False,True,True),
    (None,False,False), (None,None,None), ('malformed',False,None)])
def test_reports_enabled_state_not_readiness_or_process_liveness(arm,fingers,expected):
    context = Context()
    rclpy.init(context=context, domain_id=96)
    node = rclpy.create_node('fake_command_gates', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    def callback(value, key):
        def respond(request, response):
            # ready=false is intentional: a stopped watchdog may report unready.
            response.success = False
            response.message = ('bad json' if value == 'malformed' else
                                json.dumps({key:value,'ready':False}))
            return response
        return respond
    for value,key,topic in [(arm,'active','/sharpa_vr_bridge/status'),
                            (fingers,'enabled','/contactglove_sharpa/status')]:
        if value is not None:node.create_service(Trigger,topic,callback(value,key))
    done = threading.Event()
    def spin():
        while not done.is_set():executor.spin_once(timeout_sec=.02)
    thread = threading.Thread(target=spin)
    thread.start()
    status = FollowingStatus(domain=96)
    try:
        assert status.query(timeout=2.) is expected
    finally:
        status.close()
        done.set();thread.join(timeout=2.)
        executor.remove_node(node);executor.shutdown()
        node.destroy_node();rclpy.try_shutdown(context=context)


@pytest.mark.parametrize('local,remote,expected', [(3,0,True),(4,0,True),
    (0,0,False),(3,10,False),(3,1,False),(3,255,False)])
def test_absent_gates_are_distinct_from_running_or_unreachable_gates(monkeypatch,local,remote,expected):
    from types import SimpleNamespace
    from ffw_teleop import following_status as module
    commands=[]
    def run(args, **kwargs):
        commands.append(args)
        return SimpleNamespace(returncode=local if args[0]=='systemctl' else remote)
    monkeypatch.setattr(module.subprocess,'run',run)
    assert module.gates_confirmed_absent() is expected
    assert len(commands)==(1 if local==0 else 2)
