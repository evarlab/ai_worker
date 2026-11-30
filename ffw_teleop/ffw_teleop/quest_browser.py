"""Open only the local teleop URL; do not enter XR or enable robot control."""
import argparse
import asyncio
import json
import shlex
import subprocess
import time
from urllib.request import Request, urlopen
from urllib.parse import urlsplit

URL = 'https://127.0.0.1:8012/?ws=wss://127.0.0.1:8012'


def is_teleop_page(page):
    try:
        url = urlsplit(page.get('url', ''))
        return (page.get('type') == 'page' and url.scheme == 'https'
                and url.hostname in ('127.0.0.1', 'localhost') and url.port == 8012)
    except ValueError:
        return False


def single_page(root, pages):
    """Keep one teleop tab; leave collection pages and other browsing alone."""
    matches = [p for p in pages if is_teleop_page(p)]
    if matches:
        page = matches[0]
        for extra in matches[1:]:
            with urlopen(root+'/json/close/'+extra['id'], timeout=3.) as response:
                response.read()
    else:
        with urlopen(Request(root+'/json/new?'+URL, method='PUT'), timeout=3.) as response:
            page = json.load(response)
    with urlopen(root+'/json/activate/'+page['id'], timeout=3.) as response:
        response.read()
    return page


async def navigate(page):
    import aiohttp
    async with aiohttp.ClientSession() as client:
        async with client.ws_connect(page['webSocketDebuggerUrl']) as ws:
            await ws.send_json(dict(id=1, method='Page.navigate', params=dict(url=URL)))
            while True:
                message = await ws.receive_json(timeout=5.)
                if message.get('id') == 1:
                    if 'error' in message:
                        raise RuntimeError(message['error'])
                    return


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--adb', required=True)
    options = parser.parse_args(args)
    port = None
    success = False
    try:
        # Activating a DevTools tab alone does not bring the Quest browser panel
        # to the foreground. Open the app, then consolidate any duplicate tab.
        subprocess.run([options.adb, 'shell', 'am', 'start', '-a', 'android.intent.action.VIEW',
            '-p', 'com.oculus.browser', '-d', shlex.quote(URL)], check=True, timeout=8.)
        time.sleep(.3)
        # Quest Browser may show only New Tab on its first VIEW intent.
        port = subprocess.check_output([options.adb, 'forward', 'tcp:0',
            'localabstract:chrome_devtools_remote'], text=True, timeout=5.).strip()
        if not port.isdecimal():
            raise RuntimeError('Unexpected ADB forward port')
        root = f'http://127.0.0.1:{port}'
        try:
            with urlopen(root+'/json/list', timeout=3.) as response:
                pages = json.load(response)
        except OSError:
            time.sleep(.5)
            with urlopen(root+'/json/list', timeout=3.) as response:
                pages = json.load(response)
        page = single_page(root, pages)
        asyncio.run(navigate(page))  # end the old XR session before registering a new one
        success = True
        print('Quest Browserのteleopページを1枚に整理し、古いXRセッションをリセットしました。', flush=True)
    except Exception as error:
        print('Questの起動準備に失敗しました。追従を開始しないでください: '+str(error), flush=True)
    finally:
        if port is not None and port.isdecimal():
            subprocess.run([options.adb, 'forward', '--remove', 'tcp:'+port], timeout=3., check=False)
    print('Quest Browser: '+URL, flush=True)
    print('初回の証明書警告を承認し、Enter VRを押してください。実機追従の開始は7番です。', flush=True)
    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
