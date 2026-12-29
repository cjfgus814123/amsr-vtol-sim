"""브라우저 3D 화면용 로컬 서버. 이 PC에서만 열리고(127.0.0.1) 인터넷이 필요 없다."""
import json
import os
import re
import threading
import time
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

WEB = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'web')
TYPES = {'.html': 'text/html; charset=utf-8', '.js': 'text/javascript', '.json': 'application/json', '.bin': 'application/octet-stream'}
KEEP = 't n e h phi the psi va vt P E m1 m2 m3 m4 push ailL ailR tL tR wn we'.split()


class Viewer:
    """meta: 이름, 지점, 계획 경로, 모터 기울임. 기록은 frames에 쌓고 연결된 화면으로 계속 보낸다."""

    def __init__(self, meta, port=8765):
        self.meta, self.frames, self.events, self.done = meta, [], [], False
        self.gen = 0
        self.connected = threading.Event()
        view = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _head(self, kind, size=None):
                self.send_response(200)
                self.send_header('Content-Type', kind)
                self.send_header('Cache-Control', 'no-store')
                if size is not None:
                    self.send_header('Content-Length', str(size))
                self.end_headers()

            def do_GET(self):
                p = self.path.split('?')[0]
                try:
                    if p == '/stream':
                        return self._stream()
                    p = 'index.html' if p == '/' else p[1:]
                    if not re.fullmatch(r'[\w.-]+', p) or not os.path.isfile(os.path.join(WEB, p)):
                        return self.send_error(404)
                    b = open(os.path.join(WEB, p), 'rb').read()
                    self._head(TYPES.get(os.path.splitext(p)[1], 'text/plain'), len(b))
                    self.wfile.write(b)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def _stream(self):
                self._head('text/event-stream')
                self._send(dict(meta=view.meta, cols=KEEP))
                view.connected.set()
                i = j = 0
                gen = view.gen
                while True:
                    if view.gen != gen:
                        return self._send(dict(restart=True))
                    a, b, done = len(view.frames), len(view.events), view.done
                    if a > i or b > j:
                        self._send(dict(f=view.frames[i:a], ev=view.events[j:b]))
                        i, j = a, b
                    if done:
                        return self._send(dict(done=True))
                    time.sleep(.04)

            def _send(self, d):
                self.wfile.write(b'data: ' + json.dumps(d, ensure_ascii=False, separators=(',', ':')).encode() + b'\n\n')
                self.wfile.flush()

        for q in range(port, port + 20):
            try:
                self.srv = ThreadingHTTPServer(('127.0.0.1', q), Handler)
                break
            except OSError:
                continue
        else:
            raise OSError('3D 화면에 쓸 빈 포트가 없습니다.')
        self.srv.daemon_threads = True
        self.url = f'http://127.0.0.1:{self.srv.server_port}/'
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()

    def open(self, wait=20.):
        print(f'3D 화면: {self.url}  (자동으로 열리지 않으면 브라우저 주소창에 붙여 넣으세요)')
        threading.Thread(target=webbrowser.open, args=(self.url,), daemon=True).start()
        if wait and not self.connected.wait(wait):
            print('화면이 아직 연결되지 않았지만 시뮬을 시작합니다. 나중에 열어도 처음부터 볼 수 있습니다.')

    def add(self, row):
        """row: fly.COL 이름 -> 값"""
        self.frames.append([round(float(row[k]), 3) for k in KEEP])

    def restart(self):
        """시뮬을 처음부터 다시 시작할 때 기록을 비우고 열린 화면을 새로 고친다."""
        self.frames, self.events = [], []
        self.gen += 1

    def hold(self):
        """비행이 끝난 뒤 Ctrl+C를 누를 때까지 다시 보기용으로 켜 둔다."""
        self.done = True
        print('3D 화면에서 다시 볼 수 있습니다. 끝내려면 Ctrl+C')
        try:
            while True:
                time.sleep(1)
        except KeyboardInterrupt:
            print()


def meta(name, opt):
    items, pts = opt['items'], opt.get('points') or {}
    return dict(name=name, points=pts, tilt=opt.get('lat', [0])[0], kind=opt.get('kind'),
                path=[[i[1], i[2], i[3]] for i in items if i[1] is not None])


def replay(out, cols):
    """끝난 비행(results/이름)을 다시 보여 준다."""
    o = json.load(open(out + '.json'))
    a = np.load(out + '.npz')['a']
    v = Viewer(meta(os.path.basename(out), o['opt']))
    v.frames = np.round(a[:, [cols.index(k) for k in KEEP]], 3).tolist()
    v.events = o['ev']
    v.done = True
    v.open(0)
    v.hold()
