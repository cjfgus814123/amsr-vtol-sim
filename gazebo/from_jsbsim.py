#!/usr/bin/env python3
"""JSBSim 기체(../jsbsim/sim)의 공력·모터 값을 Gazebo 플러그인 계수로 바꿔 craft.json에 쓴다. Gazebo는 켜지 않는다.
사용법: ../jsbsim/venv/bin/python from_jsbsim.py    (gen_model.py, plant.py, params.json을 고쳤으면 다시 실행)
  now = 지금 기체(기존 조종면, 모터 똑바로),  mod = 수정 기체(확대 조종면, 모터 바깥 5도). jsbsim/run.py의 두 묶음과 같다.
공력은 AdvancedLiftDrag 하나(계수 방식)와 옆미끄럼용 LiftDrag 하나. 옆미끄럼을 나눈 까닭: AdvancedLiftDrag는
옆미끄럼각을 atan2(옆, 앞)으로 구해, 수직으로 뜨고 내릴 때 요 토크가 멋대로 생긴다."""
import json, os, sys, tempfile, xml.etree.ElementTree as ET
import numpy as np
H = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, H + '/../jsbsim/sim')
import gen_model, plant  # noqa: E402

RHO, S, B, C = 1.2041, gen_model.S, gen_model.B, gen_model.C
M, XCG = 7.8, .082
CAL, THR_MAX = (.87, .5, .75), .9          # jsbsim/run.py, fly.py의 값 (log_55에 맞춘 배율, 모터 명령 상한)
W_LIFT, W_PUSH = 800., 2000.               # 최대 회전수 rad/s. 추력은 motorConstant로 맞추므로 크기 자체는 의미가 없다
R = np.radians


def tables(kind):
    x = ET.fromstring(gen_model.make(kind, M, XCG, tempfile.mkdtemp())); t, v = {}, {}
    for f in x.iter('function'):
        n = f.get('name')[5:]; d = f.find('.//tableData')
        if d is not None: t[n] = np.array(d.text.split(), float).reshape(-1, 2).T
        v[n] = [float(e.text) for e in f.findall('product/value')]
    I = [float(x.findtext('mass_balance/' + k)) for k in ('ixx', 'iyy', 'izz')]
    return t, v, I


def sigma(a, st, m=15.):
    p, q = np.exp(-m * (a - st)), np.exp(m * (a + st)); return (1 + p + q) / ((1 + p) * (1 + q))


def cl(a, k): s = sigma(a, k['alpha_stall']); return (1 - s) * (k['CL0'] + k['CLa'] * a) + s * 2 * np.sign(a) * np.sin(a)**2 * np.cos(a)


def cd(a, k, c=None):
    s, ar = sigma(a, k['alpha_stall']), k['AR']; c = cl(a, k) if c is None else c
    return (1 - s) * (k['CD0'] + c * c / (np.pi * ar * k['eff'])) + s * 2 / (1 + np.exp(-.224 - .115 * ar)) * np.sin(a)**2


def cm(a, k):
    st = k['alpha_stall']; return k['Cem0'] + k['Cema'] * np.clip(a, -st, st) + k['Cema_stall'] * (a - np.clip(a, -st, st))


def lift(u): return W_LIFT_K * (W_MIN + np.clip(u, 0, 1) * (W_LIFT - W_MIN))**2


def lift_jsb(u): return np.interp(np.asarray(u) * THR_MAX, plant.THR, plant.TH) * CAL[0] * (1 - .068)      # 호버


def push_jsb(V, u): return plant.bilinear(plant.PT, V, u) * CAL[2] * (1 - .0964 * min(1, V / 20))


# 리프트 모터: 추력 = k*w^2, w = 최소 + 명령*(최대-최소)
u = np.linspace(.4, 1, 25); b, a = np.polyfit(u, np.sqrt(lift_jsb(u)), 1); W_MIN = W_LIFT * max(a, 0) / (a + b); W_LIFT_K = ((a + b) / W_LIFT)**2
hover = M * 9.80665 / 4; w_h = np.sqrt(hover / W_LIFT_K)
# 푸셔: 추력 = K*min(명령/u0, 1)^2 - c*V^2. Gazebo 모터는 속도가 빨라져도 추력이 줄지 않으므로 c는 기체 항력에 더한다
V, U = (x.ravel() for x in np.meshgrid(np.arange(0, 25, 3.), np.arange(.4, 1.01, .05))); T = np.array([push_jsb(*p) for p in zip(V, U)]); best = None
for u0 in np.arange(.7, 1.001, .01):
    A = np.c_[np.minimum(U / u0, 1)**2, -V * V]; x, *_ = np.linalg.lstsq(A, T, rcond=None); e = np.sum((A @ x - T)**2)
    if best is None or e < best[0]: best = e, u0, *x
_, U0, PK, PC = best
i = plant.PT[:7, 8:] > 3; pq = float(np.median((plant.PQ[:7, 8:] / plant.PT[:7, 8:])[i])) / CAL[2]


# 로터 항력: JSBSim은 추력에, Gazebo는 회전수에 비례한다. 천이가 맞도록 호버 추력의 절반에서 같게 둔다


def craft(kind, tilt, params):
    t, v, I = tables(kind); a = R(np.arange(-10, 20.1, .5)); w = np.where(np.degrees(a) < -4, .3, np.where(np.degrees(a) <= 10, 3, 1.))
    L = np.interp(np.degrees(a), *t['L0']); best = None
    for st in np.arange(.2, .45, .005):
        s = sigma(a, st); X = np.c_[1 - s, (1 - s) * a]; y = L - s * 2 * np.sign(a) * np.sin(a)**2 * np.cos(a)
        x, *_ = np.linalg.lstsq(X * w[:, None], y * w, rcond=None); e = np.sum(((X @ x - y) * w)**2)
        if best is None or e < best[0]: best = e, st, *x
    k = dict(alpha_stall=best[1], CL0=best[2], CLa=best[3], AR=B * B / S, mac=C)
    g = R(np.arange(-4, 10.1, .5)); Z = cl(g, k); s = sigma(g, k['alpha_stall']); fp = 2 / (1 + np.exp(-.224 - .115 * k['AR']))
    x, *_ = np.linalg.lstsq(np.c_[1 - s, (1 - s) * Z * Z], np.interp(np.degrees(g), *t['D0']) - s * fp * np.sin(g)**2, rcond=None)
    k.update(CD0=x[0], eff=1 / (np.pi * k['AR'] * x[1])); jsb_cd0 = k['CD0']
    k['Cema'], k['Cem0'] = np.polyfit(g, np.interp(np.degrees(g), *t['m0']), 1)
    k['Cema_stall'] = -(k['Cem0'] + k['Cema'] * k['alpha_stall']) / (np.pi - k['alpha_stall'])
    sl = lambda n: float(t[n][0] @ t[n][1] / (t[n][0] @ t[n][0])) if n in t else v[n][0]      # 1도당 기울기(원점을 지나는 직선)
    beta = lambda n: float(np.degrees(np.interp(10, *t[n]) / 10))
    # 조종면 네 장: 관절 각(도)당 계수. da=(오-왼)/2, de=-(왼+오)/2, dr=(오-왼)/2 (plant.py와 같음)
    z = dict(CL=0, CY=0, Cell=0, Cem=0, Cen=0); srf = {}
    for n, sg in (('left', -.5), ('right', .5)):
        srf[n + '_aileron_joint'] = {**z, 'Cell': sg * sl('lda'), 'Cen': sg * sl('nda')}
        srf[n + '_rudder_joint'] = dict(CL=-.5 * sl('Lde'), CY=sg * sl('Ydr'), Cell=sg * sl('ldr'), Cem=-.5 * sl('mde'), Cen=sg * sl('ndr'))
    # 옆미끄럼: 가상의 수직판 하나. 면적은 옆힘, 위치는 요와 롤 모멘트에 맞춘다
    cy, cn, ce = beta('Yb'), beta('nb'), beta('lb'); fin = dict(area=S, cla=-cy, x=cn * B / cy, z=ce * B / cy)
    k.update(CLq=v['Lq'][0], Cemq=v['mq'][0], Cellp=v['lp'][0], Cellr=v['lr'][0], Cenp=v['np'][0], Cenr=v['nr'][0] - 2 * cy * (fin['x'] / B)**2)
    k['CD0'] += PC / (.5 * RHO * S)
    P = json.load(open(H + '/../jsbsim/sim/data/params.json')); p = {**P['log55'], 'VT_F_TR_OL_TM': 15, 'WV_EN': 0} if params == 'now' else dict(P[params])
    p.update(CA_SV_CS2_TRQ_Y=-.5, CA_SV_CS3_TRQ_Y=.5)          # 1984 설정은 꼬리의 요 부호가 반대다
    for i in (1, 2, 3, 4): p.update({f'SIM_GZ_EC_MIN{i}': round(W_MIN), f'SIM_GZ_EC_MAX{i}': round(W_LIFT), f'SIM_GZ_SV_MAXA{i}': 25, f'SIM_GZ_SV_MINA{i}': -25})
    p.update(SIM_GZ_EC_MIN5=0, SIM_GZ_EC_MAX5=round(W_PUSH / U0))
    pl = plant.Plant(kind, M, XCG)
    out = dict(mass=M, inertia=I, xcg=XCG, rotors=pl.R.tolist(), tilt=tilt, aero=k, surfaces=srf, fin=fin, air_density=RHO,
               lift=dict(motorConstant=W_LIFT_K, maxRotVelocity=W_LIFT, momentConstant=float(np.interp(.68, plant.THR, plant.TQ) * CAL[1] / (np.interp(.68, plant.THR, plant.TH) * CAL[0])),
                         rotorDragCoefficient=.012 * hover / w_h * .5**.5, timeConstantUp=.06, timeConstantDown=.06),
               pusher=dict(motorConstant=PK / W_PUSH**2, maxRotVelocity=W_PUSH, momentConstant=pq, rotorDragCoefficient=0, timeConstantUp=.12, timeConstantDown=.12),
               params=p)
    return out, t, jsb_cd0


def check(name, c, t, cd0):
    """JSBSim 표와 Gazebo 식을 나란히 출력하고, 비행 구간에서 벗어나면 멈춘다."""
    k = {**c['aero'], 'CD0': cd0}; print(f'\n[{name}] 받음각   CL J/G        CD J/G          Cm J/G')
    for d in (-4, 0, 2, 4, 6, 8, 10, 12, 14, 18, 25):
        j = [np.interp(d, *t[n]) for n in ('L0', 'D0', 'm0')]; g = [f(R(d), k) for f in (cl, cd, cm)]
        print(f'  {d:4d}  {j[0]:6.3f} {g[0]:6.3f}   {j[1]:6.4f} {g[1]:6.4f}   {j[2]:6.3f} {g[2]:6.3f}')
        if 0 <= d <= 10: assert abs(j[0] - g[0]) < .08 and abs(j[1] - g[1]) < .012 and abs(j[2] - g[2]) < .04, d
    s = c['surfaces']
    for tab, key, jn, div in (('lda', 'Cell', 'right_aileron_joint', 2), ('mde', 'Cem', 'right_rudder_joint', -2), ('ndr', 'Cen', 'right_rudder_joint', 2)):
        print(f'  {tab}: ' + ', '.join(f'{d}도 {np.interp(d, *t[tab]):.4f}/{s[jn][key] * div * d:.4f}' for d in (5, 15, 25)))


if __name__ == '__main__':
    out = {}
    for n, kind, tilt in (('now', 'old', 0.), ('mod', 'new', 5.)): out[n], t, c0 = craft(kind, tilt, n); check(n, out[n], t, c0)
    print('\n리프트 추력 N (JSBSim 호버/Gazebo): ' + ', '.join(f'{x:.1f} {lift_jsb(x):.1f}/{lift(x):.1f}' for x in (.4, .6, .7, .8, .9, 1.)))
    print(f'푸셔 추력 N (JSBSim/Gazebo, Gazebo는 항력에 더한 {PC:.4f}*V^2을 뺀 값)')
    for x in (.4, .6, .7, .8, 1.): print(f'  명령 {x}: ' + ', '.join(f'{int(s)} m/s {push_jsb(s, x):.1f}/{PK * min(x / U0, 1)**2 - PC * s * s:.1f}' for s in (0, 9, 15, 20, 24)))
    r = lambda o: {k: r(x) for k, x in o.items()} if isinstance(o, dict) else [r(x) for x in o] if isinstance(o, list) else float(f'{o:.6g}') if isinstance(o, float) else o
    json.dump(r(out), open(H + '/craft.json', 'w'), ensure_ascii=False, indent=1); print('\n저장: craft.json')
