"""Read actual WebXR input-source/tracking state; never command the robot.

The Vuer controller stream can retain a controller pose while Quest switches to
hands. Check the headset's XRSession itself over the USB debugging connection.
"""
import argparse
import asyncio
import fcntl
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from urllib.request import urlopen

from .quest_browser import is_teleop_page


def invalid_reason(state):
    if not isinstance(state, dict):
        return 'Quest XR state unavailable'
    if state.get('visibility') not in ('visible', 'visible-blurred'):
        return 'Quest XR is not visible/tracking; Enter VR'
    for side in ('left', 'right'):
        devices = [s for s in state.get('sources', []) if s.get('side') == side]
        if len(devices) != 1:
            return f'{side} physical controller missing; wake both controllers'
        device = devices[0]
        if device.get('hand') or any('hand' in p for p in device.get('profiles', [])):
            return f'{side}: Quest is using hand tracking; switch to physical controllers'
        if not device.get('gamepad') or not device.get('grip'):
            return f'{side} is not a tracked controller'
        if not device.get('tracked') or device.get('emulated'):
            return f'{side} controller pose unavailable/emulated; check controller tracking'
    return ''


# Called on an array of native XRSession wrappers. Only a *new XR frame* may
# validate devices. A frozen/ended session must not refresh a ROS watchdog.
FRAME_STATE = r'''async function(){
  const s=this.find(s=>['visible','visible-blurred'].includes(s.visibilityState) && s.inputSources.length>0);
  if(!s)return {visibility:'missing',viewer:false,sources:[]};
  try {
    const space=await s.requestReferenceSpace('local');
    return await new Promise(resolve=>{
      const timeout=setTimeout(()=>resolve({visibility:'frame-timeout',viewer:false,sources:[]}),350);
      s.requestAnimationFrame((t,f)=>{
        clearTimeout(timeout);
        try {resolve({visibility:s.visibilityState,viewer:!!f.getViewerPose(space),frame_time:t,
          sources:[...s.inputSources].map(i=>{let p=i.gripSpace?f.getPose(i.gripSpace,space):null;
            return {side:i.handedness,profiles:i.profiles,hand:!!i.hand,gamepad:!!i.gamepad,
              grip:!!i.gripSpace,tracked:!!p,emulated:p?!!p.emulatedPosition:true};})});
        } catch(e){resolve({visibility:'pose-error',viewer:false,sources:[]});}
      });
    });
  }catch(e){return {visibility:'session-ended',viewer:false,sources:[]};}
}'''


async def monitor(root, send, stopping, reconnect=None):
    import aiohttp
    async with aiohttp.ClientSession() as client:
        while not stopping[0]:
            try:
                with urlopen(root+'/json/list', timeout=2.) as response:
                    pages = [p for p in json.load(response) if is_teleop_page(p)]
                if len(pages) != 1:
                    raise RuntimeError('Open exactly one Quest teleop page')
                async with client.ws_connect(pages[0]['webSocketDebuggerUrl']) as ws:
                    seq, objects, refresh = 0, None, False
                    async def call(method, params):
                        nonlocal seq
                        seq += 1
                        await ws.send_json(dict(id=seq, method=method, params=params))
                        while True:
                            message = await ws.receive_json(timeout=2.)
                            if message.get('id') == seq:
                                if 'error' in message:
                                    raise RuntimeError(str(message['error']))
                                return message['result']
                    proto = (await call('Runtime.evaluate', dict(expression='XRSession.prototype')))['result']['objectId']
                    while not stopping[0]:
                        # queryObjects can force a full browser heap traversal/GC.
                        # Do it once per XR session, never periodically during XR.
                        if objects is None or refresh:
                            if objects:
                                await call('Runtime.releaseObject', dict(objectId=objects))
                            objects = (await call('Runtime.queryObjects', dict(prototypeObjectId=proto)))['objects']['objectId']
                            refresh = False
                        result = await call('Runtime.callFunctionOn', dict(objectId=objects,
                            functionDeclaration=FRAME_STATE, returnByValue=True, awaitPromise=True))
                        state = result['result'].get('value', {})
                        refresh = state.get('visibility') in (
                            'missing', 'session-ended', 'frame-timeout', 'pose-error')
                        reason = invalid_reason(state)
                        send(dict(valid=not reason, reason=reason, state=state))
                        await asyncio.sleep(.1)
            except (OSError, ValueError, TypeError, RuntimeError, KeyError,
                    asyncio.TimeoutError, aiohttp.ClientError) as error:
                reason = 'Quest input validation unavailable: '+str(error)
                if reconnect is not None:
                    try:
                        reconnect()
                    except (OSError, RuntimeError, subprocess.SubprocessError):
                        reason = 'Quest USB/debug connection missing; reconnect USB'
                send(dict(valid=False, reason=reason))
                await asyncio.sleep(.5)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--adb', required=True)
    options = parser.parse_args(args)
    cache = Path(os.environ.get('XDG_CACHE_HOME', str(Path.home()/'.cache')))/'ai_worker'
    cache.mkdir(parents=True, exist_ok=True)
    lock = (cache/'quest-input-guard.lock').open('w')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print('Quest入力監視は既に起動しています。', flush=True)
        return 0
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('quest_input_guard')
    pub = node.create_publisher(String, '/vr/input/controller_validation', 1)
    previous, stopping, port = [None], [False], None
    def send(value):
        pub.publish(String(data=json.dumps(value)))
        reason = value['reason'] or '左右の実コントローラー・頭部追跡を確認しました（追従開始は左ペダル）'
        if reason != previous[0]:
            print('Quest入力: '+reason, flush=True)
            previous[0] = reason
    old = {s: signal.signal(s, lambda *_: stopping.__setitem__(0, True))
           for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    try:
        while not stopping[0]:
            try:
                port = subprocess.check_output([options.adb, 'forward', 'tcp:0',
                    'localabstract:chrome_devtools_remote'], text=True, timeout=5.,
                    stderr=subprocess.PIPE).strip()
                break
            except (OSError, subprocess.SubprocessError):
                send(dict(valid=False, reason='Quest USB/debug connection missing; reconnect USB'))
                time.sleep(.5)
        if stopping[0]:
            return 0
        if not port.isdecimal():
            raise RuntimeError('Invalid USB debug port')
        def reconnect():
            subprocess.run([options.adb, 'forward', 'tcp:'+port,
                'localabstract:chrome_devtools_remote'], check=True, capture_output=True, timeout=3.)
            subprocess.run([options.adb, 'reverse', 'tcp:8012', 'tcp:8012'],
                check=True, capture_output=True, timeout=3.)
        asyncio.run(monitor('http://127.0.0.1:'+port, send, stopping, reconnect=reconnect))
    finally:
        send(dict(valid=False, reason='Quest input monitor stopped'))
        if port and port.isdecimal():
            subprocess.run([options.adb, 'forward', '--remove', 'tcp:'+port], timeout=3., check=False)
        node.destroy_node()
        rclpy.shutdown()
        for sig, handler in old.items():
            signal.signal(sig, handler)
        lock.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
