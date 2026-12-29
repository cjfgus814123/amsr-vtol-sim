"""미션 파일 읽기. QGroundControl .plan, 위경도 형식(course.json)과 버티포트 기준 미터 형식(route.json)을 모두 읽는다."""
import json
import os

import numpy as np

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'data')
M_PER_DEG = 111194.9
ZURICH = (47.397971, 8.5461637, 488.)  # PX4 기본 위치. 미터 형식 미션의 원점
CMD = {'takeoff': 22, 'goto': 16, 'hold': 19, 'to_fw': 3000, 'to_mc': 3000, 'land': 21}


class MissionError(ValueError):
    pass


def to_ne(lat, lon, home):
    return (lat - home[0]) * M_PER_DEG, (lon - home[1]) * M_PER_DEG * np.cos(np.radians(home[0]))


def load(path):
    """-> (항목 [명령, 북 m, 동 m, 고도 m, [param]], 원점 (위도, 경도, 해발고도), 지점 {이름: (북, 동)})"""
    try:
        d = json.load(open(path))
    except json.JSONDecodeError as e:
        raise MissionError(f'{path}: json 형식 오류, {e.lineno}번째 줄')
    if isinstance(d.get('mission') if isinstance(d, dict) else None, dict):
        return load_plan(d['mission'], path)
    if isinstance(d, list):
        # QGroundControl과 같은 번호: 항목 순서 + 1. 같은 자리의 뒤 항목은 뺀다
        pts, seen = {'L': (0, 0)}, {(0, 0)}
        for i, it in enumerate(d):
            if it[1] is not None and (it[1], it[2]) not in seen:
                seen.add((it[1], it[2]))
                pts[str(i + 1)] = (it[1], it[2])
        return d, ZURICH, pts

    ll = d['points']
    if 'L' not in ll:
        raise MissionError(f'{path}: points에 이착륙 지점 "L"이 있어야 합니다.')
    home = (*ll['L'], float(d.get('home_alt', 0)))
    pts = {}
    for k, (lat, lon) in ll.items():
        n, e = to_ne(lat, lon, home)
        if np.hypot(n, e) > 5000:
            raise MissionError(f'{path}: {k}번이 L지점에서 {np.hypot(n, e) / 1000:.0f} km 떨어져 있습니다. 위도와 경도 순서를 확인하세요.')
        pts[k] = (round(n, 2), round(e, 2))
    items = []
    for i, s in enumerate(d['mission'], 1):
        do, at = s.get('do'), s.get('at')
        if do not in CMD:
            raise MissionError(f'{path}: mission {i}번째 줄의 do "{do}"를 알 수 없습니다. 쓸 수 있는 값: {", ".join(CMD)}')
        if do in ('to_fw', 'to_mc'):
            items.append([3000, None, None, 0, [4 if do == 'to_fw' else 3]])
            continue
        if at not in pts:
            raise MissionError(f'{path}: mission {i}번째 줄의 지점 "{at}"이 points에 없습니다.')
        items.append([CMD[do], *pts[at], s.get('alt', 0), [s.get('sec', 0)] if do == 'hold' else []])
    if items[0][0] != 22 or items[-1][0] != 21:
        raise MissionError(f'{path}: mission은 takeoff로 시작하고 land로 끝나야 합니다.')
    return items, home, pts


def load_plan(m, path):
    """QGroundControl .plan (Gazebo와 같은 미션). 비전 착륙은 없으므로 역천이 다음 지점에서 15초 대기, 마지막 지점에 착륙한다."""
    home, items, pts, mc = tuple(m['plannedHomePosition']), [], {'L': (0, 0)}, False
    for i, x in enumerate(m['items']):
        p = x['params']
        if x['command'] == 3000:
            items.append([3000, None, None, 0, [p[0]]])
            mc = p[0] == 3
            continue
        if x['command'] not in (16, 84):
            raise MissionError(f'{path}: {i + 1}번째 항목의 명령 {x["command"]}은 지원하지 않습니다 (16, 84, 3000만).')
        n, e = to_ne(p[4], p[5], home)
        items.append([x['command'], n, e, p[6]])
        if mc and i < len(m['items']) - 1:
            items.append([19, n, e, p[6], [15]])
        mc = False
        if min(np.hypot(n - a, e - b) for a, b in pts.values()) > 8:
            pts[str(len(pts))] = (n, e)
    items.append([21, n, e, 0])
    return items, home, pts


def describe(item, points):
    """화면에 보여 줄 항목 설명"""
    cmd, n, e, h = item[:4]
    if cmd == 3000:
        return '고정익으로 천이' if item[4][0] == 4 else '회전익으로 역천이'
    at = next((k for k, p in points.items() if abs(p[0] - n) < .5 and abs(p[1] - e) < .5), None)
    at = '경로점' if at is None else 'L지점' if at == 'L' else f'{at}번'
    if cmd == 22:
        return f'{h:g} m까지 이륙'
    if cmd == 19:
        return f'{at}에서 {item[4][0]:g}초 대기'
    return f'{at}에 착륙' if cmd == 21 else f'{at}으로 이동 ({h:g} m)'


def magnetic_field(lat, lon):
    """그 위치의 지구 자기장(북, 동, 아래) 가우스. PX4 v1.17.0의 표(10도 간격)를 PX4와 같이 보간한다."""
    T = json.load(open(DATA + '/magnetic_field.json'))
    y, x = (lat + 90) / 10, (lon + 180) / 10
    i, j = min(int(y), 17), min(int(x), 35)
    a, b = y - i, x - j

    def at(t):
        t = T[t]
        return (t[i][j] * (1 - b) + t[i][j + 1] * b) * (1 - a) + (t[i + 1][j] * (1 - b) + t[i + 1][j + 1] * b) * a
    D, I, F = np.radians(at('declination')), np.radians(at('inclination')), at('totalintensity') * 1e-5
    return np.array([np.cos(I) * np.cos(D), np.cos(I) * np.sin(D), np.sin(I)]) * F
