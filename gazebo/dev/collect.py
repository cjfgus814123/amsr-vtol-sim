#!/usr/bin/env python3
"""Gazebo 카메라로 상자·초록 판·홈 마커 영상을 모으고 OBB 라벨을 만든다. (클래스: 0 aruco, 1 basket, 2 vertiport)
사용법: collect.py 저장폴더 train|val 장면번호 영상수"""
import math, os, re, signal, subprocess, sys, time
import cv2, numpy as np
from gz.transport13 import Node
from gz.msgs10.image_pb2 import Image
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.world_control_pb2 import WorldControl

out, split, scene, count = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
rng = np.random.default_rng(1000 * (split == 'val') + scene)
H = os.path.expanduser('~'); PX4 = H + '/PX4-1.17.0'; FUEL = os.path.dirname(os.path.dirname(os.path.abspath(__file__))) + '/fuel_models'
plain = scene % 3 == 0    # 세 장면 중 하나는 비행 시뮬과 같은 기본 바닥·조명
g = [.5] * 3 if plain else list(np.clip(rng.uniform(.2, .75) + rng.normal(0, .07, 3), .05, .95))
amb = .4 if plain else rng.uniform(.25, .7); sun = .904 if plain else rng.uniform(.4, 1)
el, az = rng.uniform(.5, 1.45), rng.uniform(0, 2 * math.pi)
d = '0.001 0.625 -0.78' if plain else f'{math.cos(el)*math.cos(az)} {math.cos(el)*math.sin(az)} {-math.sin(el)}'
shadow = 'false' if plain or rng.random() < .4 else 'true'

V = np.array(re.search(r'positions-array"[^>]*>([^<]*)<', open(FUEL + '/box/meshes/basket.dae').read())[1].split(), float).reshape(-1, 3) / 1000
C = np.array([.11, .06, 0])

def static(name): return re.sub(r'<static>\w+</static>', '<static>true</static>', open(f'{FUEL}/{name}/model.sdf').read()).split('<sdf version="1.6">')[1].rsplit('</sdf>', 1)[0]
def rename(s, n): return re.sub(r'<model name="[^"]*">', f'<model name="{n}">', s, count=1)
def at(s, x, y, z=0): return s.replace('<static>true</static>', f'<static>true</static><pose>{x} {y} {z} 0 0 0</pose>', 1)
P = {'A': (0, 0), 'D': (60, 0), 'E': (0, 60), 'M': (60, 60), 'G': (120, 120)}   # 판+상자, 바닥+상자, 빈 판, 홈 마커, 빈 바닥
world = f'''<sdf version="1.9"><world name="cap"><physics type="ode"><max_step_size>0.004</max_step_size><real_time_factor>0</real_time_factor></physics>
<scene><grid>false</grid><ambient>{amb} {amb} {amb} 1</ambient><background>0.7 0.7 0.7 1</background><shadows>{shadow}</shadows></scene>
<model name="ground_plane"><static>true</static><link name="link"><visual name="v"><geometry><plane><normal>0 0 1</normal><size>500 500</size></plane></geometry>
<material><ambient>{g[0]} {g[1]} {g[2]} 1</ambient><diffuse>{g[0]} {g[1]} {g[2]} 1</diffuse><specular>0.1 0.1 0.1 1</specular></material></visual></link></model>
<light name="sun" type="directional"><pose>0 0 500 0 0 0</pose><cast_shadows>{shadow}</cast_shadows><intensity>1</intensity><direction>{d}</direction><diffuse>{sun} {sun} {sun} 1</diffuse><specular>0.271 0.271 0.271 1</specular></light>
{at(rename(static('box'), 'boxA'), 0, 0)}{at(rename(static('box'), 'boxD'), 60, 0)}{at(rename(static('land_marker'), 'plateA'), 0, 0)}{at(rename(static('land_marker'), 'plateE'), 0, 60)}{at(rename(static('v_marker'), 'home'), 60, 60)}
<model name="cam"><static>true</static><pose>0 0 5 0 1.57 0</pose><include merge="true"><uri>model://mono_cam</uri></include></model></world></sdf>'''
W = f'{out}/cap_{split}{scene}.sdf'
open(W, 'w').write(world)
os.environ['GZ_PARTITION'] = f'cap{split}{scene}'; os.environ['GZ_IP'] = '127.0.0.1'; os.environ.pop('GZ_SIM_RESOURCE_PATH', None)
srv = subprocess.Popen(['bash', '-c', f'. {PX4}/build/px4_sitl_default/rootfs/gz_env.sh; exec gz sim -s -v1 "{W}"'], start_new_session=True, stdout=subprocess.DEVNULL, stderr=open(f'{out}/gz_{split}{scene}.log', 'w'))

def R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr], [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])
def quat(m):
    w = math.sqrt(max(0, 1+m[0, 0]+m[1, 1]+m[2, 2]))/2; x = math.copysign(math.sqrt(max(0, 1+m[0, 0]-m[1, 1]-m[2, 2]))/2, m[2, 1]-m[1, 2])
    y = math.copysign(math.sqrt(max(0, 1-m[0, 0]+m[1, 1]-m[2, 2]))/2, m[0, 2]-m[2, 0]); z = math.copysign(math.sqrt(max(0, 1-m[0, 0]-m[1, 1]+m[2, 2]))/2, m[1, 0]-m[0, 1]); return x, y, z, w
MOUNT = R(3.14159, 1.5708, 0); node = Node(); got = [None]
def on(m): got[0] = m
def req(s, m, t):
    for _ in range(40):
        try: ok, r = node.request(s, m, t, Boolean, 1000)
        except Exception: ok = False
        if ok: return
        time.sleep(.25)
    raise RuntimeError(s)
def pose(name, p, m):
    q = Pose(); q.name = name; q.position.x, q.position.y, q.position.z = map(float, p); q.orientation.x, q.orientation.y, q.orientation.z, q.orientation.w = map(float, quat(m)); req('/world/cap/set_pose', q, Pose)
T = [0.]
def shot():
    # 멈춘 상태에서 자세를 바꾸고 30스텝(120 ms)을 돌린 뒤, 바뀐 다음에 찍힌 영상(시각으로 확인)만 받는다
    t0 = T[0]; w = WorldControl(); w.pause = True; w.multi_step = 30; req('/world/cap/control', w, WorldControl); T[0] = t0 + .12; end = time.time() + 5
    while time.time() < end:
        m = got[0]
        if m is not None and m.header.stamp.sec + m.header.stamp.nsec * 1e-9 > t0 + .05:
            return cv2.cvtColor(np.frombuffer(m.data, np.uint8).reshape(m.height, m.width, 3), cv2.COLOR_RGB2BGR)
        time.sleep(.002)
    raise RuntimeError('영상 없음')
F = 640 / math.tan(1.74 / 2)
def label(cls, pts, cam, Rc, minpx=7, vis=.45):
    q = (pts - cam) @ Rc
    if (q[:, 0] < .05).any(): return None
    uv = np.stack([(640 - F*q[:, 1]/q[:, 0])*.8, (480 - F*q[:, 2]/q[:, 0])*1024/960], 1).astype(np.float32)   # 추적기와 같은 1024x1024
    h = cv2.convexHull(uv); a = cv2.contourArea(h); ia, c = cv2.intersectConvexConvex(h, np.float32([[0, 0], [1024, 0], [1024, 1024], [0, 1024]]))
    if a <= 0 or ia / a < vis: return None
    r = cv2.minAreaRect(c)
    if max(r[1]) < minpx: return None
    return cls, np.clip(cv2.boxPoints(r) / 1024, 0, 1)
try:
    time.sleep(6); node.subscribe(Image, '/world/cap/model/cam/link/camera_link/sensor/imager/image', on)
    os.makedirs(f'{out}/images/{split}', exist_ok=True); os.makedirs(f'{out}/labels/{split}', exist_ok=True)
    corner = lambda s, z: np.array([[s, s, z], [s, -s, z], [-s, -s, z], [-s, s, z]])
    for i in range(count):
        k = rng.choice(['A', 'D', 'E', 'M', 'G'], p=[.52, .13, .12, .17, .06]); base = np.array([*P[k], 0.]); objs = []
        if k in 'AD':
            yaw = rng.uniform(-math.pi, math.pi); m = R(0, 0, yaw); off = np.array([*(rng.uniform(-.45, .45, 2) if k == 'A' else (0, 0)), .005 if k == 'A' else 0]); o = base + off
            pose('box' + k, o, m); pts = V @ m.T + o; objs.append((1, pts)); tgt = o + m @ C
            if k == 'A': pose('plateA', base, R(0, 0, rng.uniform(-math.pi, math.pi)))
        elif k == 'M':
            m = R(0, 0, rng.uniform(-math.pi, math.pi)); pose('home', base, m); tgt = base
            objs += [(2, corner(1.5, .005) @ m.T + base), (0, (corner(.255, .005) + [0, 0, 0]) @ m.T + base)]
        else: tgt = base
        z = math.exp(rng.uniform(math.log(.3), math.log(12.5))); r, p = rng.normal(0, math.radians(5), 2).clip(-.35, .35); y = rng.uniform(-math.pi, math.pi)
        ex, ey = rng.uniform(-.95, .95, 2) if rng.random() < .75 else rng.uniform(-1.3, 1.3, 2)
        Rb = R(r, p, y); Rc = Rb @ MOUNT; ray = Rc @ np.array([1, -ex * 640 / F, -ey * 480 / F])
        if ray[2] > -.2: continue
        cam = tgt - ray * (z / -ray[2]); cam[2] = z
        pose('cam', cam, Rc); im = shot(); L = [l for l in (label(c, q, cam, Rc, 22 if c == 0 else 7) for c, q in objs) if l]
        n = f'{split}{scene:02d}_{i:04d}_{k}_{z:05.2f}'; cv2.imwrite(f'{out}/images/{split}/{n}.jpg', cv2.resize(im, (1024, 1024)), [cv2.IMWRITE_JPEG_QUALITY, 95])
        open(f'{out}/labels/{split}/{n}.txt', 'w').write(''.join(f'{c} ' + ' '.join(f'{v:.6f}' for v in b.ravel()) + '\n' for c, b in L))
finally:
    os.killpg(srv.pid, signal.SIGTERM); time.sleep(1)
    try: os.killpg(srv.pid, signal.SIGKILL)
    except ProcessLookupError: pass
