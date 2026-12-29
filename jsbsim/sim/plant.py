"""기체 모델: JSBSim 강체·공력 + 리프트 로터 4개 + 푸셔 + 서보. PX4 없이도 쓸 수 있다.

힘과 모멘트는 기체 좌표(x 앞, y 오른쪽, z 아래), CG 기준으로 계산해 JSBSim에 외력으로 넣는다.
"""
import os
import tempfile

import jsbsim
import numpy as np

import gen_model
import propulsion as pr

HERE = os.path.dirname(os.path.abspath(__file__))
WORK = os.path.join(os.path.dirname(HERE), 'work')
FT = .3048
LB = 4.4482216
G = 9.80665

# 리프트 모터 1개: 명령(0~1) -> 추력 N, 반토크 N·m, 전력 W
THR = np.r_[0, 20, 30, pr.THR] / 100
TH = np.r_[0, 230, 520, pr.T_G] / 1e3 * G
TQ = np.r_[0, .045, .10, pr.TQ]
PW = np.r_[0, 14, 38, pr.PW]

# 푸셔: 전진 속도 x 명령 표
PV = np.arange(0, 31, 3.)
PU = np.linspace(0, 1, 21)


def _pusher_table():
    """푸셔 추력·토크·전력 표. 처음 한 번만 계산하고 work/에 저장한다."""
    path = os.path.join(WORK, 'pusher_tab.npz')
    if os.path.exists(path):
        d = np.load(path)
        return d['T'], d['Q'], d['P']
    T = np.zeros((len(PV), len(PU)))
    Q = T.copy()
    P = T.copy()
    for i, V in enumerate(PV):
        n, t, q = pr._col(V)
        vm, cur = pr.motor(q / .95, n)
        for j, u in enumerate(PU):
            ok = np.flatnonzero((vm <= u * 22.) & (cur <= 40))
            if len(ok) and u > .1:
                k = ok[-1]
                T[i, j], Q[i, j], P[i, j] = t[k], q[k], vm[k] * cur[k] / .95
    os.makedirs(WORK, exist_ok=True)
    np.savez(path, T=T, Q=Q, P=P)
    return T, Q, P


PT, PQ, PP = _pusher_table()


def bilinear(table, V, u):
    a = min(max(V, 0) / 3., len(PV) - 1.001)
    b = min(max(u, 0) * 20, 19.999)
    i, j = int(a), int(b)
    a -= i
    b -= j
    return ((table[i, j] * (1 - b) + table[i, j + 1] * b) * (1 - a)
            + (table[i + 1, j] * (1 - b) + table[i + 1, j + 1] * b) * a)


class Plant:
    """
    kind      old=기존 조종면(300~463 mm), new=확대 조종면(228~530 mm), new40=확대 + 꼬리 40도
    m, xcg    질량 kg, 날개 앞전에서 CG까지 거리 m
    thr_max   리프트 모터 최대 명령
    cal       log_55 실비행에 맞춘 배율 (리프트 추력, 로터 요 토크, 푸셔 추력)
    lat_tilt  리프트 모터 4개의 바깥 기울임 각도(도)
    """

    def __init__(self, kind='new', m=7.8, xcg=.082, dt=.004, thr_max=1., lat=47.397971,
                 lon=8.5461637, alt0=488., seed=1, sub=2, cal=(1., 1., 1.), lat_tilt=(0.,) * 4):
        self.sin_tilt = np.sin(np.radians(lat_tilt))
        self.cos_tilt = np.cos(np.radians(lat_tilt))
        self.cal = cal
        self.dt, self.sub, self.m = dt, sub, m

        root = tempfile.mkdtemp(prefix='amsr_')
        os.makedirs(root + '/aircraft/amsr')
        gen_model.make(kind, m, xcg, root + '/aircraft/amsr')
        jsbsim.FGJSBBase().debug_lvl = 0
        f = self.f = jsbsim.FGFDMExec(root)
        f.set_debug_level(0)
        f.set_aircraft_path('aircraft')
        assert f.load_model('amsr')
        f.set_dt(dt / sub)
        for k, v in {'ic/lat-geod-deg': lat, 'ic/long-gc-deg': lon, 'ic/terrain-elevation-ft': alt0 / FT,
                     'ic/h-agl-ft': .26 / FT, 'ic/psi-true-deg': 0, 'ic/theta-deg': 0, 'ic/phi-deg': 0,
                     'ic/u-fps': 0}.items():
            f[k] = v
        f.run_ic()

        # 모터 위치(CG 기준, 앞·오른쪽·아래 m): 1 앞오른쪽, 2 뒤왼쪽, 3 앞왼쪽, 4 뒤오른쪽
        # PX4 gz 모델 amsr_vtol의 프로펠러 위치. 앞은 붐 위, 뒤는 붐 아래. 앞 모터 높이는 좌우(20 mm 차이) 평균
        self.R = np.array([[.3526, .502, -.0469], [-.3194, -.502, .034],
                           [.3526, -.502, -.0469], [-.3194, .502, .034]])
        self.R[:, 0] += xcg - .082
        self.spin = np.array([1, 1, -1, -1.])
        self.limit = np.r_[[thr_max] * 4, 1.]
        self.lag = dt / np.array([.06] * 4 + [.12])  # 모터 시정수: 리프트 0.06초, 푸셔 0.12초

        self.u = np.zeros(5)      # 모터 실제 출력
        self.servo = np.zeros(4)  # 서보 실제 위치
        self.wind = np.zeros(3)   # 바람이 불어 가는 방향 (북, 동, 아래) m/s
        self.gust = 0.            # 돌풍 표준편차 m/s
        self._g = np.zeros(3)
        self.rng = np.random.default_rng(seed)
        self.t = self.E = self.P = self.Tp = self.va = 0.

    def step(self, motor, servo):
        """motor: 리프트 4개 + 푸셔(0~1), servo: 왼/오른 에일러론, 왼/오른 꼬리(-1~1)"""
        f, h = self.f, self.dt

        # 모터 지연, 서보 지연과 속도 제한
        self.u += (np.minimum(np.maximum(motor, 0), 1) * self.limit - self.u) * self.lag
        d = np.minimum(np.maximum(servo, -1), 1) - self.servo
        self.servo += np.minimum(np.maximum(d * h / .03, -h * 10), h * 10)
        sv = self.servo
        f['fcs/da-deg'] = (sv[1] - sv[0]) * 12.5
        f['fcs/de-deg'] = -(sv[2] + sv[3]) * 12.5
        f['fcs/dr-deg'] = (sv[3] - sv[2]) * 12.5

        # 바람
        if self.gust:
            a = np.exp(-h / 1.5)
            self._g = a * self._g + self.gust * np.sqrt(1 - a * a) * self.rng.standard_normal(3) * np.array([1, 1, .5])
        for n, v in zip(('north', 'east', 'down'), self.wind + self._g):
            f[f'atmosphere/wind-{n}-fps'] = float(v) / FT

        u, v, w = (f[f'velocities/{x}-aero-fps'] * FT for x in 'uvw')
        p, q, r = (f[f'velocities/{x}-rad_sec'] for x in 'pqr')
        va = (u * u + v * v + w * w) ** .5

        # 리프트 로터: 각 로터 위치의 유속에 따른 추력 변화, 수평 항력, 몸체 하향풍 손실
        X, Y, Z = self.R.T
        vx = u + q * Z - r * Y
        vy = v + r * X - p * Z
        vz = w + p * Y - q * X
        hz = np.sqrt(vx * vx + vy * vy)
        T0 = np.interp(self.u[:4], THR, TH) * self.cal[0]
        T = T0 * np.minimum(np.maximum(1 + .068 * vz * np.minimum(1, T0 / 8) + .012 * np.minimum(hz, 12), .2), 1.35)
        loss = .068 * max(0, 1 - va / 8)
        fx = -.012 * T * vx
        fy = -.012 * T * vy + T * self.sin_tilt * np.sign(Y)
        fz = -T * (1 - loss) * self.cos_tilt

        # 푸셔
        Tp = self.Tp = bilinear(PT, u, self.u[4]) * self.cal[2]

        F = (fx.sum() + Tp * (1 - .0964 * min(1, max(u, 0) / 20)), fy.sum(), fz.sum())
        M = ((Y * fz - Z * fy).sum() + bilinear(PQ, u, self.u[4]),
             (Z * fx - X * fz).sum(),
             (X * fy - Y * fx).sum() + (self.spin * np.interp(self.u[:4], THR, TQ)).sum() * self.cal[1])
        for i, n in enumerate('xyz'):
            f[f'external_reactions/F{n}/magnitude'] = float(F[i]) / LB
            f[f'external_reactions/M{n}/magnitude-lbsft'] = float(M[i]) / LB / FT

        self.P = np.interp(self.u[:4], THR, PW).sum() + bilinear(PP, u, self.u[4]) + 30  # 전장 30 W
        self.E += self.P * h / 3600
        self.t += h
        for _ in range(self.sub):
            f.run()
        self.va = va

    def state(self):
        g = self.f
        return dict(t=self.t, phi=g['attitude/phi-deg'], the=g['attitude/theta-deg'], psi=g['attitude/psi-deg'],
                    p=g['velocities/p-rad_sec'], q=g['velocities/q-rad_sec'], r=g['velocities/r-rad_sec'],
                    h=g['position/h-agl-ft'] * FT, lat=g['position/lat-geod-deg'], lon=g['position/long-gc-deg'],
                    vn=g['velocities/v-north-fps'] * FT, ve=g['velocities/v-east-fps'] * FT,
                    vd=g['velocities/v-down-fps'] * FT, va=self.va, al=g['aero/alpha-deg'], be=g['aero/beta-deg'])

    def acc(self):
        """가속도계 값(중력 제외) m/s^2"""
        return np.array([self.f[f'forces/fb{a}-total-lbs'] for a in 'xyz']) * LB / self.m
