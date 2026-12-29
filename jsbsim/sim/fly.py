"""PX4 SITL과 JSBSim을 락스텝으로 연결해 미션 한 번을 날린다.

매 0.004초마다: 기체 모델 한 스텝 -> 센서값(HIL_SENSOR, HIL_GPS)을 PX4에 전송 -> PX4의 모터·서보 명령
(HIL_ACTUATOR_CONTROLS)을 받을 때까지 대기. 그래서 계산 속도와 관계없이 시간 간격이 항상 같다.
"""
import json
import os
import shutil
import socket
import subprocess
import time

import numpy as np
from pymavlink import mavutil
from pymavlink.dialects.v20 import common as M

import gen_model
from course import M_PER_DEG, ZURICH, describe, magnetic_field
from plant import FT, Plant, WORK

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PX4 = os.environ.get('AMSR_PX4') or next((p for p in (os.path.join(ROOT, 'PX4-Autopilot'), os.path.expanduser('~/PX4-1.17.0'))
                                          if os.path.isdir(p)), os.path.join(ROOT, 'PX4-Autopilot'))
BUILD = os.path.join(PX4, 'build', 'px4_sitl_default')
AIRFRAME = '1085_jsbsim_amsr_vtol'
RESULTS = os.path.join(ROOT, 'results')
VTOL = {1: '고정익 천이 시작', 2: '회전익 역천이 시작', 3: '회전익 비행', 4: '고정익 비행'}

# results/*.npz, *.csv의 열 이름
COL = ('t n e h phi the psi p q r va al be vn ve vd phi_sp the_sp thr vt seq P E m1 m2 m3 m4 push '
       'ailL ailR tL tR T wn we psi_sp psi_est r_sp').split()


class SimError(RuntimeError):
    pass


class AirspeedStuck(SimError):
    """PX4의 대기속도 값이 멈춤. 그대로 날리면 천이가 시간 초과로 중단된다."""


def run(name, o, log=print, view=None, tries=3):
    """옵션 o로 비행하고 results/<이름>.npz(25 Hz 기록), .json(이벤트, PX4 메시지), .px4.log를 만든다.

    view: 3D 화면(viewer.Viewer). 있으면 기록을 실시간으로 넘긴다.
    """
    for i in range(tries):
        try:
            return _run(name, o, log, view)
        except AirspeedStuck as e:
            if i == tries - 1:
                raise SimError(f'{e} {tries}번 모두 같은 문제가 생겨 중단했습니다.')
            log(f'  {e} 처음부터 다시 시작합니다. ({i + 2}/{tries})')
            if view:
                view.restart()


def _run(name, o, log, view):
    if not os.path.exists(BUILD + '/bin/px4'):
        raise SimError(f'PX4 빌드가 없습니다: {BUILD}\n먼저 ./setup.sh 를 실행하세요.')
    inst = o.get('inst', 5)
    wd = os.path.join(WORK, f'run{inst}')
    etc = os.path.join(WORK, f'etc{inst}')
    for d in (wd, etc):
        shutil.rmtree(d, ignore_errors=True)
    os.makedirs(wd)

    # airframe 파일 뒤에 실행되는 .post에 파라미터를 써서 airframe 기본값보다 우선하게 한다
    shutil.copytree(BUILD + '/etc', etc)
    data = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data', AIRFRAME)
    dst = f'{etc}/init.d-posix/airframes/{AIRFRAME}'
    shutil.copy(data, dst)
    with open(dst + '.post', 'w') as f:
        f.writelines(f'param set {k} {v}\n' for k, v in o.get('param', {}).items())

    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    try:
        srv.bind(('127.0.0.1', 4560 + inst))
    except OSError:
        raise SimError(f'포트 {4560 + inst}를 이미 쓰고 있습니다. --inst 로 다른 번호(0~9)를 주세요.')
    srv.listen(1)
    srv.settimeout(30)

    # 다른 PX4 작업에서 설정한 환경 변수가 섞이지 않게 한다
    env = {k: v for k, v in os.environ.items() if not k.startswith('PX4_')}
    env.update(PX4_SYS_AUTOSTART='1085', PX4_SIMULATOR='jsbsim', PX4_SIM_MODEL='amsr_vtol')
    with open(wd + '/px4.log', 'w') as lg:
        px4 = subprocess.Popen([BUILD + '/bin/px4', '-i', str(inst), '-d', etc], cwd=wd, env=env,
                               stdin=subprocess.DEVNULL, stdout=lg, stderr=subprocess.STDOUT)
        try:
            return _loop(name, o, inst, srv, log, view)
        except (socket.timeout, ConnectionError):
            raise SimError(f'PX4와 연결이 끊겼습니다. {wd}/px4.log 를 확인하세요.')
        finally:
            px4.terminate()
            try:
                px4.wait(10)
            except subprocess.TimeoutExpired:
                px4.kill()
            srv.close()
            os.makedirs(RESULTS, exist_ok=True)
            shutil.copy(wd + '/px4.log', os.path.join(RESULTS, name + '.px4.log'))


def _sensors(mv, p, s, rng, k, asp_bias, alt0, field):
    """기체의 참값에 잡음을 더해 PX4용 센서 메시지로 만든다."""
    acc = p.acc() + rng.normal(0, .08, 3)
    gyro = np.array([s['p'], s['q'], s['r']]) + rng.normal(0, .003, 3)
    ph, th, ps = np.radians([s['phi'], s['the'], s['psi']])
    cp, sp, ct, st, cy, sy = np.cos(ph), np.sin(ph), np.cos(th), np.sin(th), np.cos(ps), np.sin(ps)
    R = np.array([[ct * cy, ct * sy, -st],
                  [sp * st * cy - cp * sy, sp * st * sy + cp * cy, sp * ct],
                  [cp * st * cy + sp * sy, cp * st * sy - sp * cy, cp * ct]])
    mag = R @ field + rng.normal(0, .002, 3)
    H = alt0 + s['h'] - .26
    baro = 1013.25 * (1 - 2.25577e-5 * H) ** 5.25588 + rng.normal(0, .01)
    u = max(0, p.f['velocities/u-aero-fps'] * FT)
    dp = .5 * 1.225 * u * u * .01 + rng.normal(0, .01) + asp_bias * .01  # hPa
    us = int(1e6 * (p.t + 1))
    buf = mv.hil_sensor_encode(us, *map(float, acc), *map(float, gyro), *map(float, mag), float(baro), float(dp),
                               float(H + rng.normal(0, .1)), 20., 0x1fff, 0).pack(mv)
    if k % 25 == 0:  # GPS 10 Hz
        v = np.array([s['vn'], s['ve'], s['vd']]) * 100
        cog = int(np.degrees(np.arctan2(v[1], v[0])) % 360 * 100)
        buf += mv.hil_gps_encode(us, 3, int(s['lat'] * 1e7), int(s['lon'] * 1e7), int(H * 1000), 70, 110,
                                 int(np.hypot(v[0], v[1])), *map(int, v), cog, 14, 0, 0).pack(mv)
    return buf


def _send_item(gc, target, seq, item, home):
    """미션 항목 [MAV_CMD, 북 m, 동 m, 고도 m, [param1~4]] 하나를 PX4에 보낸다."""
    cmd, n, e, h = item[:4]
    prm = list(item[4]) if len(item) > 4 else []
    prm += [0] * (4 - len(prm))
    if cmd != 3000 and not (cmd == 16 and prm[3]):
        prm[3] = float('nan')  # 기수 방향을 정하지 않음
    la, lo = (home[0] + n / M_PER_DEG, home[1] + e / (M_PER_DEG * np.cos(np.radians(home[0])))) if n is not None else (0, 0)
    gc.mav.mission_item_int_send(target, 1, seq, 6 if n is not None else 2, cmd, int(seq == 0), 1, *prm,
                                 int(la * 1e7), int(lo * 1e7), h)


def _loop(name, o, inst, srv, log, view):
    c, _ = srv.accept()
    c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    c.settimeout(1.)
    mv = M.MAVLink(None, 1, 200)
    mv.robust_parsing = True
    gc = mavutil.mavlink_connection(f'udpin:127.0.0.1:{14540 + inst}', dialect='common', source_system=255)
    gc.mav.srcComponent = 190
    sysid = inst + 1

    home = o.get('home', ZURICH)  # 원점의 위도, 경도, 해발고도
    cos_lat = np.cos(np.radians(home[0]))
    field = magnetic_field(home[0], home[1])
    gen_model.IK = o.get('ik', 1.)  # 관성 배율
    gen_model.CK = o.get('ck', 1.)  # 에일러론 효과 배율
    p = Plant(o.get('kind', 'new'), o.get('m', 7.8), o.get('xcg', .082), thr_max=o.get('tm', .9),
              seed=o.get('seed', 1), cal=o.get('cal', (1., 1., 1.)), lat_tilt=np.array(o.get('lat', (0.,) * 4)),
              lat=home[0], lon=home[1], alt0=home[2])
    rng = np.random.default_rng(7)
    items = o['items']
    points = o.get('points') or {'L': (0, 0)}
    wind = np.r_[o.get('wind', [0, 0]), 0.]
    speed = o.get('speed', 0)

    act = np.zeros(9)
    rec, ev, msg = [], [], []
    k = miss = vt = landed = nav = spt = rsp = yaw_est = 0
    seq, stage, armed, t_try = -1, 'boot', False, -9
    q = [1, 0, 0, 0]
    wall = time.time()

    def event(s):
        ev.append((round(p.t, 2), s))
        if view:
            view.events.append(ev[-1])
        log(f'  {p.t:6.1f}초  {s}')

    while p.t < o.get('tmax', 330):
        k += 1
        p.step(np.clip(act[:5], 0, 1), act[5:9])
        if p.t > 25:  # 바람은 25초부터 5초 동안 서서히 분다
            a = min(1, (p.t - 25) / 5)
            p.wind = wind * a
            p.gust = o.get('gust', 0.) * a
        s = p.state()
        c.sendall(_sensors(mv, p, s, rng, k, o.get('asp_bias', 0.), home[2], field))

        got = False
        while not got:
            try:
                d = c.recv(4096)
            except socket.timeout:
                miss += 1
                break
            if not d:
                raise ConnectionError
            for m in mv.parse_buffer(d) or []:
                if m.get_type() == 'HIL_ACTUATOR_CONTROLS':
                    act = np.array(m.controls[:9])
                    got = True
                    armed = bool(m.mode & 128)
        if miss > 20:
            raise SimError('PX4가 응답하지 않습니다. work/run*/px4.log 를 확인하세요.')
        if speed:  # 화면으로 볼 때: 실제 시간의 speed배로 늦춘다
            time.sleep(max(0, wall + p.t / speed - time.time()))
        if k % 5:
            continue

        while (m := gc.recv_msg()) is not None:
            T = m.get_type()
            if T == 'STATUSTEXT':
                msg.append((round(p.t, 2), m.text))
                if p.t > 10 and 'Airspeed selector module down' in m.text:  # 부팅 중(1.5초)에 한 번 나오는 것은 정상
                    raise AirspeedStuck(f'{p.t:.1f}초에 PX4의 대기속도 값이 멈췄습니다.')
            elif T == 'MISSION_CURRENT' and m.seq != seq:
                seq = m.seq
                event(f'{seq + 1}. {describe(items[seq], points)}' if seq < len(items) else f'미션 항목 {seq + 1}')
            elif T == 'EXTENDED_SYS_STATE':
                if m.vtol_state != vt:
                    vt = m.vtol_state
                    event(VTOL.get(vt, str(vt)))
                if landed == 0 and m.landed_state == 2:
                    landed = 1
                if landed == 1 and m.landed_state == 1 and p.t > 60:
                    landed = 2
                    event('착지')
            elif T == 'ATTITUDE_TARGET':
                q, spt, rsp = m.q, m.thrust, m.body_yaw_rate
            elif T == 'ATTITUDE':
                yaw_est = np.degrees(m.yaw)
            elif T in ('MISSION_REQUEST', 'MISSION_REQUEST_INT'):
                _send_item(gc, sysid, m.seq, items[m.seq], home)
            elif T == 'MISSION_ACK' and stage == 'up':
                stage = 'ready' if m.type == 0 else 'boot'
                if m.type:
                    event(f'미션 거부 {m.type}')
            elif T == 'COMMAND_ACK' and m.result:
                event(f'명령 거부 {m.command}:{m.result}')
            elif T == 'HEARTBEAT' and m.get_srcComponent() == 1:
                n = (m.custom_mode >> 16 & 255, m.custom_mode >> 24)
                if n != nav:
                    nav = n
                    if n == (4, 5):
                        event('RTL(자동 복귀)로 전환')

        # 미션 전송 -> 시동
        if k % 250 == 0:
            gc.mav.heartbeat_send(6, 8, 0, 0, 0)
        if p.t > 14 and stage == 'boot' and p.t - t_try > 3:
            t_try, stage = p.t, 'up'
            for mid, us in ((83, 50000), (245, 100000)):  # 목표 자세, VTOL 상태를 자주 받기
                gc.mav.command_long_send(sysid, 1, 511, 0, mid, us, 0, 0, 0, 0, 0)
            gc.mav.mission_count_send(sysid, 1, len(items), 0)
        if stage == 'up' and p.t - t_try > 5:
            stage = 'boot'
        if stage == 'ready' and p.t > 18 and p.t - t_try > 2 and not armed:
            t_try = p.t
            gc.mav.command_long_send(sysid, 1, 176, 0, 1, 4, 4, 0, 0, 0, 0)  # 미션 모드
            gc.mav.command_long_send(sysid, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0)  # 시동
        if armed and stage == 'ready':
            stage = 'fly'
            event('시동')

        if k % 10 == 0:
            rec.append([p.t, (s['lat'] - home[0]) * M_PER_DEG, (s['lon'] - home[1]) * M_PER_DEG * cos_lat, s['h'],
                        s['phi'], s['the'], s['psi'], s['p'], s['q'], s['r'], s['va'], s['al'], s['be'],
                        s['vn'], s['ve'], s['vd'],
                        np.degrees(np.arctan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] ** 2 + q[2] ** 2))),
                        np.degrees(np.arcsin(np.clip(2 * (q[0] * q[2] - q[3] * q[1]), -1, 1))),
                        spt, vt, seq, p.P, p.E, *act, p.Tp, *p.wind[:2],
                        np.degrees(np.arctan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))),
                        yaw_est, rsp])
            if view:
                view.add(dict(zip(COL, rec[-1])))
            if armed and s['h'] < .1 and (abs(s['phi']) > 45 or abs(s['the']) > 45):
                event('추락')
                break
        if landed == 2 and not armed:
            event('시동 꺼짐')
            break

    os.makedirs(RESULTS, exist_ok=True)
    out = os.path.join(RESULTS, name)
    np.savez_compressed(out + '.npz', a=np.array(rec))
    with open(out + '.json', 'w') as f:
        json.dump(dict(opt=o, ev=ev, msg=msg, wall=time.time() - wall, sim=p.t, miss=miss), f,
                  ensure_ascii=False, indent=1)
    return out
