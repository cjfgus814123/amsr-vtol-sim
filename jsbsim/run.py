#!/usr/bin/env python3
"""24회 A-tail VTOL 시뮬레이션 실행. 사용법: ./run.py --help, 설명은 README.md"""
import argparse
import json
import os
import re
import sys
import time

ROOT = os.path.dirname(os.path.abspath(__file__))
VENV = os.path.join(ROOT, 'venv')
if os.path.realpath(sys.prefix) != os.path.realpath(VENV) and os.path.exists(VENV + '/bin/python'):
    env = {k: v for k, v in os.environ.items() if k != 'PYTHONPATH'}
    os.execve(VENV + '/bin/python', [VENV + '/bin/python', *sys.argv], env)
sys.path.insert(0, os.path.join(ROOT, 'sim'))

import numpy as np  # noqa: E402

import course  # noqa: E402

DATA = os.path.join(ROOT, 'sim', 'data')
KRAC24 = os.path.join(ROOT, '..', 'ros2_ws', 'src', 'krac_control', 'src', 'krac24.plan')  # Gazebo와 같은 미션
CRAFT = {'current': 'old', 'big': 'new', 'big40': 'new40'}
PRESET = {
    'now': dict(craft='current', tilt=0., params='now', mission='course'),
    'mod': dict(craft='big', tilt=5., params='mod', mission='course'),
}
BATTERY = {10: (7.8, .082), 16: (8.49, .064)}  # 용량 Ah: (이륙 질량 kg, CG m)
HOVER = [[22, 0, 0, 25], [16, 3, 3, 25, [70, 0, 0, 135]], [21, 3, 3, 0, []]]


def read_params(name):
    """묶음 이름이면 그 묶음, 'param set 이름 값' 형식의 파일이면 now 값 위에 파일의 값을 덮어쓴 것"""
    P = json.load(open(DATA + '/params.json'))
    # now: 실기체 값(log55)에서 두 개만 바꾼 것. 그대로 두면 시뮬에서 천이가 중단되어 비교할 수 없다
    P['now'] = {**P['log55'], 'VT_F_TR_OL_TM': 15, 'WV_EN': 0}
    if os.path.isfile(name):
        found = re.findall(r'^\s*param\s+set(?:-default)?\s+(\w+)\s+(-?[\d.]+(?:[eE][-+]?\d+)?)', open(name).read(), re.M)
        if not found:
            sys.exit(f'{name}에 "param set 이름 값" 줄이 없습니다.')
        return {**P['now'], **{k: number(v) for k, v in found}}
    if name not in P:
        sys.exit(f'파라미터 묶음 "{name}"이 없습니다. 쓸 수 있는 이름: {", ".join(P)} 또는 파일 경로')
    return P[name]


def number(s):
    return float(s) if '.' in s or 'e' in s.lower() else int(s)


def main():
    a = argparse.ArgumentParser(description='A-tail VTOL PX4 + JSBSim 시뮬레이션', formatter_class=argparse.RawTextHelpFormatter)
    a.add_argument('preset', choices=PRESET, help='now: 지금 기체와 실기체 파라미터\nmod: 추천 수정안(조종면 확대, 모터 바깥 5도, 수정 파라미터)')
    a.add_argument('--name', help='결과 파일 이름 (기본: 묶음 이름과 시각)')
    a.add_argument('--mission', help='course(기본), krac24(Gazebo와 같은 미션), route, route2, hover 또는 미션 .json, .plan 파일')
    a.add_argument('--params', help='파라미터 묶음 이름 또는 "param set" 형식 파일')
    a.add_argument('--set', action='append', default=[], metavar='이름=값', help='PX4 파라미터 하나를 바꿈 (여러 번 가능)')
    a.add_argument('--craft', choices=CRAFT, help='current: 기존 조종면, big: 확대 조종면, big40: 확대 + 꼬리 40도')
    a.add_argument('--tilt', type=float, help='리프트 모터를 바깥으로 기울인 각도(도)')
    a.add_argument('--battery', type=int, choices=BATTERY, default=10, help='배터리 Ah. 질량과 CG가 함께 바뀜')
    a.add_argument('--mass', type=float, help='이륙 질량 kg')
    a.add_argument('--cg', type=float, help='날개 앞전에서 CG까지 거리 m')
    a.add_argument('--inertia', type=float, default=1., help='관성 배율 (예: 1.3)')
    a.add_argument('--wind', type=float, nargs=2, default=(0, 0), metavar=('풍속', '방위'), help='풍속 m/s와 바람이 불어오는 방위(북 0, 동 90)')
    a.add_argument('--gust', type=float, default=0., help='돌풍 세기(표준편차) m/s')
    a.add_argument('--view', action='store_true', help='브라우저 3D 화면으로 실시간으로 보기')
    a.add_argument('--speed', type=float, help='1이면 실제 시간 속도, 2면 두 배, 0이면 최대한 빠르게\n(기본: --view 가 있으면 1, 없으면 0)')
    a.add_argument('--tmax', type=float, help='최대 시뮬 시간(초)')
    a.add_argument('--inst', type=int, default=5, choices=range(10), help='PX4 인스턴스 번호. 동시에 여러 개 돌릴 때 다르게')
    v = a.parse_args()

    pre = PRESET[v.preset]
    mission = v.mission or pre['mission']
    if mission == 'hover':
        items, home, points = HOVER, course.ZURICH, {'L': (0, 0)}
    else:
        path = mission if os.path.exists(mission) else KRAC24 if mission == 'krac24' else f'{DATA}/{mission}.json'
        if not os.path.exists(path):
            a.error(f'미션 파일이 없습니다: {mission}')
        try:
            items, home, points = course.load(path)
        except (course.MissionError, KeyError, TypeError) as e:
            sys.exit(f'미션 파일 오류: {e}')
    param = read_params(v.params or pre['params'])
    for kv in v.set:
        k, eq, x = kv.partition('=')
        try:
            param[k.strip()] = number(x)
        except ValueError:
            a.error(f'--set 은 이름=숫자 형식입니다: {kv}')
    m, cg = BATTERY[v.battery]
    w, az = v.wind[0], np.radians(v.wind[1])
    opt = dict(items=items, home=home, points=points, param=param, kind=CRAFT[v.craft or pre['craft']],
               lat=[pre['tilt'] if v.tilt is None else v.tilt] * 4, m=v.mass or m, xcg=v.cg or cg, ik=v.inertia,
               wind=[-w * np.cos(az), -w * np.sin(az)], gust=v.gust, cal=[.87, .5, .75], speed=(1. if v.view else 0.) if v.speed is None else v.speed, inst=v.inst,
               tmax=v.tmax or (91 if mission == 'hover' else 600))
    name = v.name or f'{v.preset}_{time.strftime("%m%d_%H%M%S")}'

    import fly
    import report
    view = None
    if v.view:
        import viewer
        view = viewer.Viewer(viewer.meta(name, opt))
        view.open()
    print(f'[{name}] 시뮬레이션 시작 (미션 {mission}, {opt["m"]} kg, 바람 {w:g} m/s)')
    try:
        out = fly.run(name, opt, view=view)
    except fly.SimError as e:
        sys.exit(f'오류: {e}')
    except KeyboardInterrupt:
        sys.exit('\n중단했습니다. 결과는 저장하지 않았습니다.')
    report.summary(out)
    report.csv(out)
    report.plot([out], out + '.png')
    print(f'\n결과: {out}.png (그래프), .csv (초당 25번 기록), .json (이벤트)')
    if view:
        view.hold()


if __name__ == '__main__':
    main()
