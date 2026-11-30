"""A live XR session must not trigger repeated browser heap scans."""
import asyncio
import io
import json
import sys
from types import SimpleNamespace

from ffw_teleop.quest_input_guard import monitor


def test_monitor_reuses_the_live_session_without_periodic_heap_scans(monkeypatch):
    calls = []
    stopping = [False]
    sent = []
    class Socket:
        async def send_json(self, request):
            self.request = request
            calls.append(request['method'])
        async def receive_json(self, **kwargs):
            request = self.request
            method = request['method']
            if method == 'Runtime.evaluate': result = {'result': {'objectId': 'prototype'}}
            elif method == 'Runtime.queryObjects': result = {'objects': {'objectId': 'sessions'}}
            elif method == 'Runtime.callFunctionOn':
                result = {'result': {'value': {'visibility': 'visible', 'viewer': True,
                    'sources': [dict(side=s, profiles=['meta-quest-touch-pro'], hand=False,
                        grip=True, tracked=True, emulated=False, gamepad=True) for s in ('left','right')]}}}
            else: result = {}
            return {'id': request['id'], 'result': result}
    class Context:
        def __init__(self, value): self.value = value
        async def __aenter__(self): return self.value
        async def __aexit__(self, *args): pass
    class Client:
        def ws_connect(self, *args, **kwargs): return Context(Socket())
    monkeypatch.setitem(sys.modules, 'aiohttp', SimpleNamespace(
        ClientSession=lambda: Context(Client()), ClientError=OSError))
    pages = [dict(type='page', id='one', url='https://127.0.0.1:8012/', webSocketDebuggerUrl='ws://test')]
    monkeypatch.setattr('ffw_teleop.quest_input_guard.urlopen',
                        lambda *a, **kw: io.BytesIO(json.dumps(pages).encode()))
    def send(state):
        sent.append(state)
        if len(sent) >= 15: stopping[0] = True
    asyncio.run(monitor('http://test', send, stopping))
    assert len(sent) == 15 and all(s['valid'] for s in sent)
    assert calls.count('Runtime.queryObjects') == 1
