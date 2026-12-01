"""Read command-gate state without starting, stopping or moving the robot."""
import json
import os
import subprocess
import time


def gates_confirmed_absent():
    """Normal stop exits both gates. Verify absence instead of guessing from DDS."""
    try:
        local = subprocess.run(['systemctl', '--user', 'is-active', '--quiet',
                                'contactglove-sharpa.service'], timeout=1.,
                               capture_output=True)
        if local.returncode not in (3, 4):
            return False
        # The robot command only reads process arguments. A unique exit status
        # distinguishes a running gate from Docker/SSH failure.
        code = ('import pathlib,sys; '
                'needle=b"/lib/ffw_teleop/sharpa_vr_bridge"; '
                'alive=any(any(a.endswith(needle) for a in p.read_bytes().split(bytes([0]))) '
                'for p in pathlib.Path("/proc").glob("[0-9]*/cmdline")); '
                'replay=any(b"ffw_teleop.replay_rosbag" in p.read_bytes().split(bytes([0])) and '
                'b"--real" in p.read_bytes().split(bytes([0])) '
                'for p in pathlib.Path("/proc").glob("[0-9]*/cmdline")); '
                'sys.exit(10 if alive or replay else 0)')
        import shlex
        remote = subprocess.run(['ssh', '-S', os.environ.get('AI_WORKER_SSH_SOCKET',
            '/tmp/contactglove-aiworker-ssh'), '-o', 'BatchMode=yes', '-o', 'ConnectTimeout=2',
            os.environ.get('AI_WORKER_SSH_HOST', 'robotis@ffw-snpr48a1130.local'),
            'docker exec ai_worker /usr/bin/python3 -c '+shlex.quote(code)],
            timeout=3., capture_output=True)
        return remote.returncode == 0
    except (OSError, subprocess.TimeoutExpired):
        return False


class FollowingStatus:
    def __init__(self, domain=0):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from std_srvs.srv import Trigger
        self.context = Context()
        rclpy.init(context=self.context, domain_id=domain)
        self.node = rclpy.create_node('pedal_following_status', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.clients = [self.node.create_client(Trigger, topic) for topic in
                        ('/sharpa_vr_bridge/status', '/contactglove_sharpa/status')]

    def query(self, timeout=1.0):
        import rclpy
        from std_srvs.srv import Trigger
        pending, values = {}, []
        deadline = time.monotonic() + timeout
        try:
            while time.monotonic() < deadline:
                for client in self.clients:
                    if client not in pending and client.service_is_ready():
                        pending[client] = client.call_async(Trigger.Request())
                self.executor.spin_once(timeout_sec=.02)
                for client, future in list(pending.items()):
                    if future is None or not future.done():
                        continue
                    state = json.loads(future.result().message)
                    active = state.get('active', state.get('enabled'))
                    if not isinstance(active, bool):
                        raise ValueError('Missing following state')
                    values.append(active)
                    pending[client] = None
                if any(values):
                    return True
                if len(values) == len(self.clients):
                    return False
            # A stopped arm gate is normally absent; the finger gate can remain
            # alive but disabled. Process liveness must never mean following.
            return False if values else None
        except (ValueError, TypeError, AttributeError, RuntimeError):
            return None
        finally:
            for future in pending.values():
                if future is not None and not future.done():
                    future.cancel()

    def close(self):
        import rclpy
        self.executor.remove_node(self.node)
        self.executor.shutdown()
        self.node.destroy_node()
        rclpy.try_shutdown(context=self.context)
