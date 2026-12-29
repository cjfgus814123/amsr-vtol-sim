#!/usr/bin/env python3
"""JSBSim과 Gazebo 비행의 3차원 궤적을 목표 경로와 겹쳐 RViz로 보고, 유도·제어 오차를 계산한다.

  ./trajectory.py                       가장 최근 Gazebo 비행과 가장 최근 JSBSim 비행
  ./trajectory.py 1229_235052_0 krac24_mod   비행을 직접 고르기 (한 개나 세 개 이상도 됨)
  ./trajectory.py --no-rviz             표와 그래프(analysis/out/*.png)만

비행 이름: gazebo/logs 의 폴더, jsbsim/results 의 이름, 또는 .ulg / .npz 파일 경로(실기체 PX4 로그 포함)
"""
import argparse, glob, json, os, signal, subprocess, sys
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
GZ, JS = ROOT + '/gazebo/logs', ROOT + '/jsbsim/results'
sys.path.insert(0, ROOT + '/jsbsim/sim')
from course import to_ne  # noqa: E402

DT = .05
NEAR = 8       # m, 이보다 가까운 목표점은 하나로 본다
ON = 3         # m, 옆 오차가 이 안에 들어와 머물면 경로에 붙은 것으로 본다
COLORS = ['#2a78d6', '#eb6834', '#1baf7a', '#eda100']
NAN3 = np.full(3, np.nan)


# ---------- 기록 읽기: 두 시뮬을 같은 모양(20 Hz, 동·북·고도 m, 각도 도)으로 만든다 ----------
def euler(q):
    w, x, y, z = q
    return [np.degrees(v) for v in (np.arctan2(2*(w*x+y*z), 1-2*(x*x+y*y)), np.arcsin(np.clip(2*(w*y-z*x), -1, 1)), np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z)))]


def hold(t, ts, v):
    """계단형 신호: t 시각에 유효한 마지막 값"""
    return np.asarray(v)[np.clip(np.searchsorted(ts, t, side='right') - 1, 0, None)]


def load_ulg(path, name):
    from pyulog import ULog
    names = ['vehicle_local_position_groundtruth', 'vehicle_local_position', 'vehicle_attitude', 'vehicle_attitude_setpoint',
             'airspeed_validated', 'vtol_vehicle_status', 'vehicle_status', 'position_setpoint_triplet', 'home_position']
    u = ULog(path, names)
    D = {d.name: d.data for d in u.data_list if d.multi_id == 0}
    if 'vehicle_local_position' not in D or 'vehicle_status' not in D: sys.exit(f'{path}: 위치 기록이 없습니다.')
    T = lambda n: D[n]['timestamp'].astype(np.int64) / 1e6
    st = D['vehicle_status']; arm = np.flatnonzero(st['arming_state'] == 2)
    if not len(arm): sys.exit(f'{name}: 시동이 걸리지 않은 비행입니다.')
    off = np.flatnonzero((st['arming_state'] != 2) & (np.arange(len(st['arming_state'])) > arm[0]))
    t = np.arange(T('vehicle_status')[arm[0]], T('vehicle_status')[off[0]] if len(off) else T('vehicle_local_position')[-1], DT)
    src = 'vehicle_local_position_groundtruth' if 'vehicle_local_position_groundtruth' in D else 'vehicle_local_position'   # 시뮬은 참값, 실기체는 추정값
    I = lambda n, k: np.interp(t, T(n), D[n][k].astype(float))
    h = D['home_position']; home = (float(h['lat'][-1]), float(h['lon'][-1])); halt = float(h['alt'][-1])
    dn, de = to_ne(float(D[src]['ref_lat'][-1]), float(D[src]['ref_lon'][-1]), home)
    up = -I(src, 'z')
    f = dict(name=name, sim='Gazebo' if src.endswith('truth') else 'PX4', home=home, t=t - t[0], e=I(src, 'y') + de, n=I(src, 'x') + dn, h=up - up[0])
    f['vt'] = hold(t, T('vtol_vehicle_status'), D['vtol_vehicle_status']['vehicle_vtol_state'])
    f['va'] = I('airspeed_validated', 'calibrated_airspeed_m_s') if 'airspeed_validated' in D else np.full(len(t), np.nan)
    f['phi'], f['the'], f['psi'] = euler([I('vehicle_attitude', f'q[{i}]') for i in range(4)])
    f['phi_sp'], f['the_sp'], _ = euler([hold(t, T('vehicle_attitude_setpoint'), D['vehicle_attitude_setpoint'][f'q_d[{i}]']) for i in range(4)])
    # PX4가 실제로 따라간 구간: 이전 목표점 -> 현재 목표점 (미션 모드 3, 위치 목표만)
    p = D['position_setpoint_triplet']; ts = T('position_setpoint_triplet')
    def point(k):
        n, e = to_ne(p[k + '.lat'], p[k + '.lon'], home); q = np.c_[e, n, p[k + '.alt'] - halt]; q[(p[k + '.valid'] == 0) | (p[k + '.type'] != 0)] = np.nan
        return hold(t, ts, q)
    mission = hold(t, T('vehicle_status'), st['nav_state']) == 3
    f['prev'], f['cur'] = point('previous'), point('current')
    f['prev'][~mission] = np.nan; f['cur'][~mission] = np.nan
    f['trim'] = float(u.initial_parameters.get('FW_AIRSPD_TRIM', np.nan))
    return f


def load_npz(path, name):
    from course import ZURICH
    a = np.load(path)['a'].T; J = json.load(open(path[:-4] + '.json')); o = J['opt']
    col = ('t n e h phi the psi p q r va al be vn ve vd phi_sp the_sp thr vt seq').split()   # fly.COL의 앞부분
    d = dict(zip(col, a)); t0 = next((x for x, s in J['ev'] if s == '시동'), None)
    if t0 is None: sys.exit(f'{name}: 시동이 걸리지 않은 비행입니다.')
    t = np.arange(t0, d['t'][-1], DT); I = lambda k: np.interp(t, d['t'], d[k])
    f = dict(name=name, sim='JSBSim', home=tuple(o.get('home', ZURICH)[:2]), t=t - t0, e=I('e'), n=I('n'), h=I('h') - d['h'][0], trim=float(o['param'].get('FW_AIRSPD_TRIM', np.nan)))
    f.update({k: I(k) for k in ('phi', 'the', 'va', 'phi_sp', 'the_sp')}); f['psi'] = hold(t, d['t'], d['psi']); f['vt'] = hold(t, d['t'], d['vt']).astype(int)
    P = [np.array([i[2], i[1], i[3]], float) if i[0] in (16, 19, 84) else None for i in o['items']]     # 이륙 천이, 이동, 대기만 목표점
    prev = [next((q for q in P[:k][::-1] if q is not None), None) for k in range(len(P))]
    seq = np.clip(hold(t, d['t'], d['seq']).astype(int), 0, len(P) - 1)
    f['cur'] = np.array([NAN3 if P[s] is None else P[s] for s in seq]); f['prev'] = np.array([NAN3 if P[s] is None or prev[s] is None else prev[s] for s in seq])
    return f


def find(x):
    if os.path.isdir(os.path.join(GZ, x)): x = os.path.join(GZ, x)
    if os.path.isdir(x):
        u = sorted(glob.glob(x + '/**/*.ulg', recursive=True))
        if not u: sys.exit(f'PX4 로그(.ulg)가 없습니다: {x}')
        return u[-1], os.path.basename(os.path.normpath(x))
    for p in (x, os.path.join(JS, x + '.npz')):
        if os.path.isfile(p) and p.endswith(('.ulg', '.npz')): return p, os.path.basename(p)[:-4]
    sys.exit(f'비행을 찾지 못했습니다: {x}\n  Gazebo: {GZ}\n  JSBSim: {JS}')


def latest():
    g = sorted((p for p in glob.glob(GZ + '/*/result.txt')), key=os.path.getmtime); j = sorted(glob.glob(JS + '/*.npz'), key=os.path.getmtime)
    r = ([os.path.dirname(g[-1])] if g else []) + ([j[-1]] if j else [])
    if not r: sys.exit('비행 기록이 없습니다.')
    return r


# ---------- 오차 ----------
def runs(m):
    i = np.flatnonzero(np.diff(np.r_[0, np.asarray(m, int), 0])); return list(zip(i[::2], i[1::2]))


def errors(f):
    """옆 오차(+는 진행 방향의 오른쪽), 고도 오차, 고정익 구간 나누기"""
    a, b = f['prev'][:, :2], f['cur'][:, :2]; d = b - a; L = np.hypot(*d.T); d = d / np.where(L > 3, L, np.nan)[:, None]
    r = np.c_[f['e'], f['n']] - a; f['xte'] = r[:, 0] * d[:, 1] - r[:, 1] * d[:, 0]; f['alt_err'] = f['h'] - f['cur'][:, 2]
    fw = (f['vt'] == 4) & np.isfinite(f['xte']); f['legs'] = []
    key = np.nan_to_num(np.c_[a, b]); cut = np.r_[True, np.any(abs(np.diff(key, axis=0)) > 1, axis=1)]
    for i, j in runs(fw):
        s = [i, *(k for k in range(i + 1, j) if cut[k]), j]
        f['legs'] += [(p, q) for p, q in zip(s, s[1:]) if q - p > 1 / DT and L[p] > 20]
    return f


def points(fs):
    """목표점에 번호를 붙인다. 가까이 겹친 점은 하나로 본다. L은 출발점"""
    P = [np.zeros(3)]
    for f in fs:
        for c in f['cur']:
            if np.isfinite(c[0]) and min(np.hypot(*(p - c)[:2]) for p in P) > NEAR: P.append(c)
    return P


def label(P, c):
    k = int(np.argmin([np.hypot(*(p - c)[:2]) for p in P])); return 'L' if k == 0 else str(k)


rms = lambda v: float(np.sqrt(np.nanmean(np.square(v)))) if np.isfinite(v).any() else float('nan')


def settle(f, i, j):
    """구간 i~j에서 경로에 붙은 뒤 끝까지 머문 시작 번호. 끝까지 못 붙으면 j"""
    bad = np.flatnonzero(abs(f['xte'][i:j]) > ON); return i + (bad[-1] + 1 if len(bad) else 0)


def aim(f, i):
    """전진천이 시작 때 기수와 다음 목표점(20 m보다 먼 첫 점) 방향의 차이(도), 그 점까지 거리(m)"""
    for c in f['cur'][i:]:
        d = c[:2] - [f['e'][i], f['n'][i]]
        if np.hypot(*d) > 20: return (f['psi'][i] - np.degrees(np.arctan2(*d)) + 180) % 360 - 180, np.hypot(*d)
    return np.nan, np.nan


def separation(f, g, P):
    """출발점과 도착점이 같은 고정익 구간끼리(나온 순서대로), f의 각 점에서 g의 궤적까지 수평 거리와 그 점의 고도 차"""
    H, V, rest = [], [], list(g['legs']); name = lambda f, i: (label(P, f['prev'][i]), label(P, f['cur'][i]))
    for i, j in f['legs']:
        mate = next((l for l in rest if name(g, l[0]) == name(f, i)), None)
        if mate is None: continue
        rest.remove(mate); k, m = mate
        x = np.linspace(k, m - 1, (m - k) * 5); G = np.array([np.interp(x, np.arange(k, m), g[c][k:m]) for c in 'enh'])
        for e, n, h in zip(f['e'][i:j], f['n'][i:j], f['h'][i:j]):
            r = np.hypot(G[0] - e, G[1] - n); q = r.argmin()
            if 0 < q < len(r) - 1: H.append(r[q]); V.append(h - G[2][q])      # 끝점에 걸린 것은 구간 밖
    return np.array(H), np.array(V)


def same_route(fs):
    A = points(fs[:1]); near = lambda X, Y: all(min(np.hypot(*(p - q)[:2]) for q in Y) < NEAR for p in X)
    return all(np.hypot(*to_ne(*f['home'], fs[0]['home'])) < 20 and near(points([f]), A) and near(A, points([f])) for f in fs[1:])


def report(fs, P):
    for f in fs:
        fw, mc = f['vt'] == 4, (f['vt'] == 3) & (f['h'] > 2); rp = lambda m: (rms((f['phi'] - f['phi_sp'])[m]), rms((f['the'] - f['the_sp'])[m]))
        print(f"\n== {f['sim']}  {f['name']}  ({f['t'][-1]:.0f}초) ==")
        print(f'  유도: 고정익 구간별 경로 오차 (붙음 = 옆 오차가 {ON} m 안에 들어와 머묾)')
        for i, j in f['legs']:
            m = settle(f, i, j); on = f"{(m-i)*DT:4.1f}초 뒤 붙음, 그 뒤 RMS {rms(f['xte'][m:j]):.1f} m" if j - m > .5 / DT else '구간이 끝날 때까지 못 붙음'
            print(f"    {label(P, f['prev'][i]):>2} -> {label(P, f['cur'][i]):<2} {(j-i)*DT:5.1f}초  옆으로 최대 {abs(f['xte'][i:j]).max():5.1f} m, {on} | 고도 {f['alt_err'][i:j].min():+.1f}~{f['alt_err'][i:j].max():+.1f} m")
        if fw.any():
            print('  제어: 고정익 목표 자세와의 차이 RMS 롤 %.1f도, 피치 %.1f도' % rp(fw) + f" | 속도 중앙값 {np.nanmedian(f['va'][fw]):.1f} m/s (목표 {f['trim']:.1f})")
        if mc.any(): print('  제어: 회전익 목표 자세와의 차이 RMS 롤 %.1f도, 피치 %.1f도' % rp(mc))
        for i, j in runs((f['vt'] == 1) | (f['vt'] == 2)):
            k = min(j + int(5 / DT), len(f['t'])); print(f"  {'전진' if f['vt'][i] == 1 else '역'}천이 {(j-i)*DT:4.1f}초, 고도 변화 {(f['h'][i:k]-f['h'][i]).min():+.1f} / {(f['h'][i:k]-f['h'][i]).max():+.1f} m" + (', 시작할 때 기수가 다음 목표점(%.0f m 앞)에서 %.0f도 벗어남' % (aim(f, i)[1], abs(aim(f, i)[0])) if f['vt'][i] == 1 else ''))
    if len(fs) < 2: return
    if not same_route(fs):
        print('\n주의: 비행한 경로(목표점)가 서로 다릅니다. 궤적이 다른 것은 시뮬 차이가 아니라 경로 차이입니다.'); return
    for g in fs[1:]:
        f = fs[0]; H, V = separation(g, f, P)
        if len(H): print(f"\n두 궤적의 차이 ({f['sim']} {f['name']} 과 {g['sim']} {g['name']}, 같은 고정익 구간): 옆으로 중앙값 {np.median(H):.1f} m, 95% {np.percentile(H, 95):.1f} m, 최대 {H.max():.1f} m | 고도 차이 최대 {abs(V).max():.1f} m")


def plot(fs, P, png):
    import matplotlib, mpl_toolkits; matplotlib.use('Agg')
    mpl_toolkits.__path__ = [os.path.join(os.path.dirname(os.path.dirname(matplotlib.__file__)), 'mpl_toolkits')]     # apt와 pip의 matplotlib이 함께 있으면 3D가 빠진다
    import matplotlib.pyplot as plt
    from matplotlib import font_manager as fm
    plt.rcParams['font.family'] = next((n for n in ('NanumGothic', 'NanumSquare', 'Noto Sans CJK KR', 'Noto Sans CJK JP') if n in {x.name for x in fm.fontManager.ttflist}), 'DejaVu Sans')
    plt.rcParams['axes.unicode_minus'] = False
    F = plt.figure(figsize=(17, 11), dpi=110, layout='constrained'); n = len(fs); G = F.add_gridspec(3 + n, 2, width_ratios=[1, 1.35])
    a3 = F.add_subplot(G[:(3+n+1)//2, 0], projection='3d'); top = F.add_subplot(G[(3+n+1)//2:, 0]); ax = [F.add_subplot(G[i, 1]) for i in range(3 + n)]
    for f, c in zip(fs, COLORS):
        s = f"{f['sim']} {f['name']}"; a3.plot(f['e'], f['n'], f['h'], c=c, lw=1.8, label=s); top.plot(f['e'], f['n'], c=c, lw=1.6, label=s)
        ax[0].plot(f['t'], f['h'], c=c, lw=1.4); fw = np.where(f['vt'] == 4, 1, np.nan)
        ax[1].plot(f['t'], f['xte'] * fw, c=c, lw=1.4); ax[2].plot(f['t'], f['va'], c=c, lw=1.4)
        for i, j in f['legs']:
            q = np.array([f['prev'][i], f['cur'][i]]); a3.plot(*q.T, c='#52514e', ls='--', lw=1); top.plot(*q[:, :2].T, c='#52514e', ls='--', lw=1)
    ax[0].plot(fs[0]['t'], fs[0]['cur'][:, 2], c='#898781', ls='--', lw=1); ax[1].axhline(0, c='#898781', ls='--', lw=1); ax[2].axhline(fs[0]['trim'], c='#898781', ls='--', lw=1)
    for a in ax: a.set_xlim(0, max(f['t'][-1] for f in fs))
    for k, p in enumerate(P): top.plot(*p[:2], 'k^' if k == 0 else 'ko', ms=6); top.annotate(label(P, p), p[:2], (7, 5), textcoords='offset points', fontsize=13)
    for a, f, c in zip(ax[3:], fs, COLORS):
        a.plot(f['t'], f['phi'], c=c, lw=1.4, label='실제'); a.plot(f['t'], f['phi_sp'], c='#52514e', ls='--', lw=.9, label='목표'); a.set_ylabel(f"{f['sim']}\n롤 (도)"); a.legend(frameon=False, loc='upper right', ncols=2)
    for a, y in zip(ax, ('고도 (m)', '고정익 옆 오차 (m)', '대기속도 (m/s)')): a.set_ylabel(y)
    ax[0].set_title('점선은 목표'); ax[-1].set_xlabel('시동 뒤 시간 (초)'); top.set_aspect('equal'); top.set(xlabel='동쪽 (m)', ylabel='북쪽 (m)', title='위에서 본 경로 (L: 출발점, 숫자: 목표점)')
    a3.set(xlabel='동 (m)', ylabel='북 (m)', zlabel='고도 (m)'); a3.set_zlim(0, None); a3.view_init(30, -60); a3.legend(frameon=False, loc='upper left')
    for a in [top, *ax]: a.grid(c='#e1e0d9', lw=.7); a.spines[['top', 'right']].set_visible(False)
    os.makedirs(os.path.dirname(png), exist_ok=True); F.savefig(png); print(f'\n그래프: {png}')


# ---------- RViz ----------
def sync(fs):
    """모든 비행이 같은 순간에 천이를 시작하도록 재생 시계를 맞춘다. 먼저 끝난 쪽은 기다린다. -> (전체 길이, 시계 -> 번호 함수들)"""
    C = [np.r_[0, np.flatnonzero(np.diff(f['vt'])) + 1] for f in fs]
    if len({tuple(f['vt'][c]) for f, c in zip(fs, C)}) > 1: C = [np.array([0]) for _ in fs]      # 비행 순서가 다르면 시동 시각만 맞춘다
    C = [np.r_[c, len(f['t']) - 1] for f, c in zip(fs, C)]; D = np.array([np.diff(c) for c in C]); S = np.r_[0, np.cumsum(D.max(0))]
    def at(c, d):
        def g(k): i = min(np.searchsorted(S, k, side='right') - 1, len(d) - 1); return int(c[i] + min(k - S[i], d[i]))
        return g
    return int(S[-1]), [at(c, d) for c, d in zip(C, D)]


def rviz(fs, P, speed):
    import rclpy
    from geometry_msgs.msg import Point, TransformStamped
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import ColorRGBA
    from tf2_ros import StaticTransformBroadcaster
    from visualization_msgs.msg import Marker, MarkerArray
    rgb = lambda h, a=1.: ColorRGBA(r=int(h[1:3], 16) / 255, g=int(h[3:5], 16) / 255, b=int(h[5:7], 16) / 255, a=a)
    pt = lambda p: Point(x=float(p[0]), y=float(p[1]), z=float(p[2]))
    def mk(ns, i, kind, color, size, **k):
        m = Marker(type=kind, id=i, ns=ns, color=color); m.header.frame_id = 'map'; m.pose.orientation.w = 1.; m.scale.x, m.scale.y, m.scale.z = map(float, size)
        for a, v in k.items(): setattr(m, a, v)
        return m
    def text(ns, i, p, s, c, size=9): m = mk(ns, i, Marker.TEXT_VIEW_FACING, c, (0, 0, size), text=s); m.pose.position = pt(p); return m
    names = [f"{f['sim']} {f['name']}" for f in fs]; ink = rgb('#e8e7e2'); still, err = [], []
    legs = {tuple(np.round(np.r_[f['prev'][i], f['cur'][i]])): (f['prev'][i], f['cur'][i]) for f in fs for i, _ in f['legs']}
    dash = [pt(a + (b - a) * x) for a, b in legs.values() for x in np.linspace(0, 1, max(2, int(np.hypot(*(b - a)[:2]) / 5) // 2 * 2))]
    still.append(mk('목표 경로', 0, Marker.LINE_LIST, ink, (.7, 0, 0), points=dash))
    for k, p in enumerate(P):
        m = mk('목표점', 2 * k, Marker.SPHERE, ink, (5, 5, 5)); m.pose.position = pt(p); still += [m, text('목표점', 2 * k + 1, p + [0, 0, 9], 'WP ' + label(P, p) if k else 'HOME', ink)]
    for k, f in enumerate(fs):
        Q = np.c_[f['e'], f['n'], f['h']]; s = slice(None, None, 4); c = rgb(COLORS[k % 4])
        still.append(mk(f'궤적 {names[k]}', 0, Marker.LINE_STRIP, c, (1.2, 0, 0), points=[pt(p) for p in Q[s]]))
        still.append(mk(f'그림자 {names[k]}', 0, Marker.LINE_STRIP, rgb(COLORS[k % 4], .3), (.6, 0, 0), points=[pt((e, n, 0)) for e, n, _ in Q[s]]))
        for i, (a, b) in enumerate(f['legs']):      # 경로 오차 색: 초록 0 m -> 빨강 5 m 이상
            x = np.clip(abs(f['xte'][a:b][s]) / 5, 0, 1)
            err.append(mk(f'오차색 {names[k]}', i, Marker.LINE_STRIP, ink, (2.4, 0, 0), points=[pt(p) for p in Q[a:b][s]], colors=[ColorRGBA(r=float(min(1, 2*v)), g=float(min(1, 2-2*v)), b=.1, a=1.) for v in x]))
    rclpy.init(); node = rclpy.create_node('amsr_trajectory'); latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    ps, pe = (node.create_publisher(MarkerArray, '/analysis/' + n, latched) for n in ('path', 'error')); pm = node.create_publisher(MarkerArray, '/analysis/now', 10)
    ps.publish(MarkerArray(markers=still)); pe.publish(MarkerArray(markers=err)); tf = TransformStamped(child_frame_id='base'); tf.header.frame_id = 'map'; tf.transform.rotation.w = 1.
    st = StaticTransformBroadcaster(node); st.sendTransform(tf)     # map 틀이 있어야 RViz가 경고를 띄우지 않는다
    total, at = sync(fs); clock = [0.]; mesh = 'file://' + ROOT + '/px4/models/amsr_vtol/meshes/base_link.dae'
    def tick():
        clock[0] = (clock[0] + .05 * speed / DT) % (total + 3 * speed / DT); out = []      # 끝에서 3초 멈춘 뒤 다시
        for k, f in enumerate(fs):
            i = at[k](min(clock[0], total)); p = np.array([f['e'][i], f['n'][i], f['h'][i]]); c = rgb(COLORS[k % 4]); ns = f'기체 {names[k]}'
            m = mk(ns, 0, Marker.MESH_RESOURCE, c, (.008,) * 3, mesh_resource=mesh); m.pose.position = pt(p)      # mm 모델을 8배로 크게 그린다
            r, q, y = np.radians([f['phi'][i], -f['the'][i], 90 - f['psi'][i] + 180]) / 2      # 북동하 -> 동북상, 메시는 뒤를 본다
            r, q = -r, -q; cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(q), np.sin(q), np.cos(y), np.sin(y); o = m.pose.orientation
            o.w, o.x, o.y, o.z = map(float, (cr*cp*cy+sr*sp*sy, sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy)); out.append(m)
            s = f"{f['sim']}  alt {p[2]:.0f} m  {f['va'][i]:.0f} m/s" + (f"  XTE {f['xte'][i]:+.1f} m" if np.isfinite(f['xte'][i]) and f['vt'][i] == 4 else '')
            out.append(text(ns, 1, p + [0, 0, 12 + 14 * k], s, c, 8))
            if np.isfinite(f['cur'][i][0]): out.append(mk(ns, 2, Marker.LINE_LIST, rgb(COLORS[k % 4], .6), (.4, 0, 0), points=[pt(p), pt(f['cur'][i])]))
            else: out.append(mk(ns, 2, Marker.LINE_LIST, c, (.4, 0, 0), action=Marker.DELETE))
        pm.publish(MarkerArray(markers=out))
    node.create_timer(.05, tick)
    print(f'RViz를 켭니다 ({speed:g}배속 반복 재생). 왼쪽 목록에서 Error color를 켜면 경로 오차가 색으로 보입니다(초록 0 m, 빨강 5 m 이상). 창을 닫으면 끝납니다.', flush=True)
    p = subprocess.Popen(['rviz2', '-d', ROOT + '/analysis/trajectory.rviz'], stderr=subprocess.DEVNULL, stdout=subprocess.DEVNULL)
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
    try:
        while p.poll() is None: rclpy.spin_once(node, timeout_sec=.1)
    except KeyboardInterrupt: pass
    finally: p.terminate()


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('flights', nargs='*'); ap.add_argument('--no-rviz', action='store_true'); ap.add_argument('--speed', type=float, default=4, help='재생 배속 (기본 4)')
    A = ap.parse_args()
    if not A.no_rviz:       # ROS 환경이 아니면 불러와서 다시 실행한다
        try: import rclpy  # noqa: F401
        except ImportError:
            if os.environ.get('AMSR_ROS'): sys.exit('ROS 2 Humble을 불러오지 못했습니다. --no-rviz 로 그래프만 볼 수 있습니다.')
            os.execvpe('bash', ['bash', '-c', 'source /opt/ros/humble/setup.bash; exec python3 "$@"', '_', os.path.abspath(__file__), *sys.argv[1:]], {**os.environ, 'AMSR_ROS': '1'})
    fs = []
    for x in A.flights or latest():
        p, name = find(x); print(f'읽는 중: {name}', flush=True); fs.append(errors((load_ulg if p.endswith('.ulg') else load_npz)(p, name)))
    for f in fs[1:]:        # 같은 장소면 출발점의 작은 차이를 맞춘다
        dn, de = to_ne(*f['home'], fs[0]['home'])
        if np.hypot(dn, de) < 20: f['e'] += de; f['n'] += dn; f['cur'][:, :2] += [de, dn]; f['prev'][:, :2] += [de, dn]
    P = points(fs); report(fs, P); plot(fs, P, f"{ROOT}/analysis/out/{'_'.join(f['name'] for f in fs)}.png")
    if not A.no_rviz: rviz(fs, P, A.speed)


if __name__ == '__main__':
    main()
