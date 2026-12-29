"""python3 test_trajectory.py : 옆 오차 부호, 경로에 붙는 시각, krac24.plan 읽기 확인"""
import os
import numpy as np
import trajectory as T
from course import load

n = 400; f = dict(e=np.linspace(0, 200, n), n=np.r_[np.linspace(10, 0, 200), np.zeros(200)] * -1, h=np.full(n, 31.), vt=np.full(n, 4),
                  prev=np.tile([0., 0, 30], (n, 1)), cur=np.tile([200., 0, 30], (n, 1)))
T.errors(f)     # 동쪽으로 가는데 남쪽(오른쪽)에 있으면 +
assert abs(f['xte'][0] - 10) < 1e-9 and np.allclose(f['alt_err'], 1) and f['legs'] == [(0, n)]
assert 130 < T.settle(f, 0, n) < 150
items, home, pts = load(os.path.join(T.ROOT, 'ros2_ws/src/krac_control/src/krac24.plan'))
assert [i[0] for i in items] == [84, 16, 16, 16, 16, 3000, 16, 19, 16, 3000, 16, 16, 16, 3000, 16, 21] and len(pts) == 5, (items, pts)
print('통과')
