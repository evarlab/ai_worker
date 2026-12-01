"""Three-pedal controls; USB events are exclusive and independent of window focus."""
import argparse
from datetime import datetime
import fcntl
import errno
import os
from pathlib import Path
import select
import signal
import subprocess
import time


DEFAULT_KEYS = {30: 'teleop', 48: 'record', 46: 'home'}  # observed left A, middle B, right C


class PedalEdges:
    def __init__(self, mapping=None):
        self.mapping = dict(DEFAULT_KEYS if mapping is None else mapping)
        self.held = set()
        self.last = {}

    def feed(self, device, code, value, now=None):
        key = (device, code)
        now = time.monotonic() if now is None else now
        if value == 0:
            self.held.discard(key)
            return None
        if value != 1 or key in self.held:
            return None
        self.held.add(key)
        action = self.mapping.get(code)
        if action is None or now-self.last.get(action, -float('inf')) < .4:
            return None
        self.last[action] = now
        return action


class PedalActions:
    def __init__(self, repo, log_dir, dry_run=False):
        self.repo, self.log_dir, self.dry_run = Path(repo), Path(log_dir), dry_run
        self.motion = None
        self.motion_kind = None
        self.record = None
        self.record_stop = None
        self.following = False
        self.pending_home = False
        self._following_status = None
        self.generation_file = Path(os.environ.get('XDG_CACHE_HOME', str(Path.home()/'.cache')))/'ai_worker/stop-generation'
        self.generation = self.read_generation()

    def read_generation(self):
        return self.generation_file.read_text() if self.generation_file.exists() else ''

    def following_service(self):
        try:
            if self._following_status is None:
                from .following_status import FollowingStatus
                self._following_status = FollowingStatus()
            state = self._following_status.query()
            if state is None:
                from .following_status import gates_confirmed_absent
                return False if gates_confirmed_absent() else None
            return state
        except (ImportError, OSError, RuntimeError):
            return None

    def launch(self, script, *args):
        logfile = self.log_dir/f'{datetime.now():%Y%m%d-%H%M%S-%f}-{Path(script).stem}.log'
        with logfile.open('ab') as output:
            process = subprocess.Popen(['bash', str(self.repo/script), *args],
                stdin=subprocess.PIPE, stdout=output, stderr=subprocess.STDOUT,
                env={**os.environ, 'AI_WORKER_SESSION_LOG_ACTIVE': '1'}, start_new_session=True)
        print(f'{script} {" ".join(args)} → {logfile}', flush=True)
        return process

    @staticmethod
    def interrupt(process):
        if process is not None and process.poll() is None:
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass

    def stop_motion(self, then_home=False):
        self.pending_home = then_home
        if self.motion_kind == 'stop' and self.motion is not None:
            return
        self.interrupt(self.motion)
        self.motion = self.launch('stop_teleop.sh')
        self.motion_kind = 'stop'
        self.following = False

    def press(self, action):
        if self.dry_run:
            print('DRY-RUN: '+action+'（指令なし）', flush=True)
            return
        self.poll()
        if action == 'teleop':
            if self.motion is not None or self.following_service() is not False:
                print('左ペダル: 腕・指の追従を停止します。', flush=True)
                self.stop_motion()
            else:
                print('左ペダル: 基準姿勢へ低速移動 → VR基準登録 → 腕・指の追従を再開します。', flush=True)
                self.motion = self.launch('resume_teleop.sh')
                self.motion_kind = 'start'
        elif action == 'home':
            if self.motion_kind == 'home':
                self.stop_motion()
            elif self.motion is not None:
                self.stop_motion(then_home=True)
            else:
                self.following = False
                self.motion = self.launch('home_teleop.sh')
                self.motion_kind = 'home'
        elif action == 'record':
            if self.record_stop is not None:
                print('記録を保存中です。', flush=True)
            elif self.record is not None:
                self.record_stop = self.launch('record_rosbag.sh', '--stop')
            else:
                self.record = self.launch('record_rosbag.sh', '--toggle')

    def poll(self):
        generation = self.read_generation()
        if generation != self.generation:
            self.following = False
            self.generation = generation
        if self.motion is not None and self.motion.poll() is not None:
            code, kind = self.motion.returncode, self.motion_kind
            print(f'{kind} 終了コード={code}', flush=True)
            self.following = kind == 'start' and code == 0
            self.motion = self.motion_kind = None
            if self.pending_home:
                self.pending_home = False
                if code == 0:
                    self.motion = self.launch('home_teleop.sh')
                    self.motion_kind = 'home'
        for name in ('record', 'record_stop'):
            process = getattr(self, name)
            if process is not None and process.poll() is not None:
                print(f'{name} 終了コード={process.returncode}', flush=True)
                if process.stdin:
                    process.stdin.close()
                setattr(self, name, None)

    def shutdown(self):
        if self.dry_run:
            return
        pending = []
        if self.motion is not None or self.following or self.following_service() is not False:
            self.interrupt(self.motion)
            pending.append(self.launch('stop_teleop.sh'))
        if self.record is not None or self.record_stop is not None:
            pending.append(self.record_stop or self.launch('record_rosbag.sh', '--stop'))
        for process in pending:
            try:
                process.wait(timeout=30.)
            except subprocess.TimeoutExpired:
                print('終了応答がありません。各アクションのログを確認してください。', flush=True)
        if self._following_status is not None:
            self._following_status.close()
            self._following_status = None


class HumanPedalActions:
    """Collector HTTP only: never launches robot scripts or ROS publishers."""
    def __init__(self, task='human_demo', dry_run=False, request=None):
        from .human_demo_client import request as collector_request
        self.request = request or collector_request
        self.task, self.dry_run = task, dry_run

    def press(self, action):
        commands = {'teleop': dict(action='follow-toggle'),
                    'record': dict(action='toggle', task=self.task, outcome='success'),
                    'home': dict(action='stop', outcome='failure')}
        data = commands[action]
        if self.dry_run:
            print('DRY-RUN human: '+str(data), flush=True)
            return
        try:
            result = self.request(data)
            status = result['status']
            print(f"人間収集: {data['action']} | 追従={status['following']} 記録={status['recording']} | {result.get('result')}", flush=True)
        except (OSError, ValueError, RuntimeError) as error:
            print('収集操作エラー: '+str(error), flush=True)

    def poll(self):
        pass

    def shutdown(self):
        if not self.dry_run:
            try:
                self.request(dict(action='follow-stop'))
            except (OSError, ValueError, RuntimeError) as error:
                print('収集停止を確認できません: '+str(error), flush=True)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--human', action='store_true', help='Quest＋グローブの人間実演収集だけを操作')
    parser.add_argument('--task', default='human_demo')
    parser.add_argument('--repo', type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument('--dry-run', action='store_true', help='入力表示のみ、実機・記録の操作なし')
    options = parser.parse_args(args)
    import evdev
    state = Path(os.environ.get('XDG_STATE_HOME', str(Path.home()/'.local/state')))/'ai_worker'
    state.mkdir(parents=True, exist_ok=True)
    lock = (state/'foot-pedal.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        parser.error('フットペダル操作は既に起動しています')
    log_dir = state/'foot-pedal'
    log_dir.mkdir(exist_ok=True)
    stopping = [False]
    old = {sig: signal.signal(sig, lambda *_: stopping.__setitem__(0, True))
           for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    waiting = False
    try:
        while not stopping[0]:
            devices = []
            manager = None
            try:
                for path in evdev.list_devices():
                    device = evdev.InputDevice(path)
                    # Register immediately so acquisition failures also close it.
                    devices.append(device)
                    if device.info.vendor == 0x3553 and device.info.product == 0xb001 and evdev.ecodes.EV_KEY in device.capabilities():
                        device.grab()
                    else:
                        device.close()
                        devices.remove(device)
                if not devices:
                    if not waiting:
                        print('ペダル未接続。USBの再接続を待っています。', flush=True)
                    waiting = True
                    select.select([], [], [], 1.)
                    continue
                edges = PedalEdges()
                for device in devices:
                    edges.held.update((device.path, code) for code in device.active_keys())
                manager = (HumanPedalActions(options.task, options.dry_run) if options.human else
                           PedalActions(options.repo, log_dir, options.dry_run))
                waiting = False
                print(('左: 頭の基準設定・追従開始/停止 | 中央: 人間データ記録開始/成功保存 | 右: 失敗として保存終了'
                       if options.human else
                       '左: 追従停止 / 基準姿勢へ戻って再開（移動中は中止） | 中央: rosbag 開始/保存終了 | 右: 両腕の初期姿勢へ低速移動（再度で中止）'), flush=True)
                print('ペダル接続済み。押されているペダルは一度離してください。終了: Ctrl+C。', flush=True)
                while not stopping[0]:
                    ready, _, _ = select.select(devices, [], [], .1)
                    for device in ready:
                        for event in device.read():
                            if event.type == evdev.ecodes.EV_SYN and event.code == evdev.ecodes.SYN_DROPPED:
                                raise OSError(errno.ENODEV, 'ペダル入力が欠落しました')
                            if event.type == evdev.ecodes.EV_KEY:
                                action = edges.feed(device.path, event.code, event.value)
                                if action:
                                    manager.press(action)
                    manager.poll()
            except OSError as error:
                if error.errno not in (errno.ENODEV, errno.ENOENT):
                    raise
                print('ペダル切断。追従と記録を停止して再接続を待ちます。', flush=True)
                waiting = True
            finally:
                try:
                    if manager is not None:
                        manager.shutdown()
                finally:
                    for device in devices:
                        try:
                            device.ungrab()
                        except OSError:
                            pass  # Already disconnected or not yet grabbed.
                        finally:
                            device.close()
            if waiting and not stopping[0]:
                select.select([], [], [], 1.)
    except (OSError, RuntimeError) as error:
        print(str(error), flush=True)
        return 1
    finally:
        for sig, previous in old.items():
            signal.signal(sig, previous)
        lock.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
